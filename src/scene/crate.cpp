module;
#include <lz4.h>

module worldforge.layer;

import std;

namespace wf::usd {

namespace {

[[noreturn]] void corrupt() { throw std::runtime_error("corrupt binary file"); }

using Compressed = std::string_view;

// LZ4 blocks behind a count byte; 0 for a single block without a size.
void unpack(Compressed in, char* out, std::size_t size) {
    if (in.empty()) corrupt();
    int chunks = in[0];
    in.remove_prefix(1);
    const bool sized = chunks != 0;
    for (chunks = std::max(chunks, 1); chunks > 0; --chunks) {
        std::int32_t n = std::int32_t(in.size());
        if (sized) {
            if (in.size() < sizeof n) corrupt();
            std::memcpy(&n, in.data(), sizeof n);
            in.remove_prefix(sizeof n);
        }
        if (n < 0 || std::size_t(n) > in.size()) corrupt();
        const int got = LZ4_decompress_safe(in.data(), out, n, int(std::min<std::size_t>(size, LZ4_MAX_INPUT_SIZE)));
        if (got < 0) corrupt();
        in.remove_prefix(n);
        out += got;
        size -= got;
    }
    if (size) corrupt();
}

struct Cursor {
    std::string_view bytes;
    std::size_t at = 0;

    std::string_view take(std::uint64_t n) {
        if (at > bytes.size() || n > bytes.size() - at) corrupt();
        return bytes.substr(std::exchange(at, at + n), n);
    }
    template <class T>
    T read() {
        T x;
        std::memcpy(&x, take(sizeof x).data(), sizeof x);
        return x;
    }
    // A count of things that take at least `size` bytes each, or bits for packed integers.
    std::size_t count(std::uint64_t n, std::uint64_t per_byte = 1) const {
        if (n / per_byte > bytes.size()) corrupt();
        return n;
    }
    template <class T>
    std::vector<T> array(std::uint64_t n) {
        std::vector<T> out(count(n));
        const auto from = take(n * sizeof(T));
        std::memcpy(out.data(), from.data(), from.size());
        return out;
    }
    // Differences to the previous integer: the commonest one, two bits each to say how wide, then the others.
    template <class T>
    std::vector<T> packed(std::uint64_t n) {
        const auto in = take(read<std::uint64_t>());
        // LZ4 expands at most 255 times, and four integers take a byte.
        if (n / 4 / 256 > in.size()) corrupt();
        std::vector<T> out(n);
        if (!n) return out;
        const std::size_t codes = (n + 3) / 4;
        std::string plain(4 + codes + 4 * n, '\0');
        plain.resize(unpack_some(in, plain));
        Cursor values{plain};
        const auto common = values.read<std::int32_t>();
        const auto code = values.take(codes);
        std::uint32_t x = 0;
        for (std::size_t i = 0; i < n; ++i) {
            switch (code[i / 4] >> (i % 4 * 2) & 3) {
                case 0:
                    x += common;
                    break;
                case 1:
                    x += values.read<std::int8_t>();
                    break;
                case 2:
                    x += values.read<std::int16_t>();
                    break;
                case 3:
                    x += values.read<std::int32_t>();
                    break;
            }
            out[i] = std::bit_cast<T>(x);
        }
        return out;
    }

   private:
    // Encoded integers fit one LZ4 block unless there are more than 400 million.
    static std::size_t unpack_some(Compressed in, std::string& out) {
        if (in.empty() || in[0] != 0) corrupt();
        const int got = LZ4_decompress_safe(in.data() + 1, out.data(), int(in.size() - 1),
                                            int(std::min<std::size_t>(out.size(), LZ4_MAX_INPUT_SIZE)));
        if (got < 0) corrupt();
        return got;
    }
};

// The value types `wf` reads, by their number in a file.
constexpr std::pair<int, std::string_view> types[] = {
    {1, "bool"},     {3, "int"},     {7, "half"},        {8, "float"},     {9, "double"},    {10, "string"},
    {11, "token"},   {12, "asset"},  {13, "matrix2d"},   {14, "matrix3d"}, {15, "matrix4d"}, {16, "quatd"},
    {17, "quatf"},   {18, "quath"},  {19, "double2"},    {20, "float2"},   {21, "half2"},    {22, "int2"},
    {23, "double3"}, {24, "float3"}, {25, "half3"},      {26, "int3"},     {27, "double4"},  {28, "float4"},
    {29, "half4"},   {30, "int4"},   {31, "dictionary"}, {51, blocked}};

struct Rep {
    std::uint64_t bits;
    bool array() const { return bits >> 63; }
    bool inlined() const { return bits >> 62 & 1; }
    bool compressed() const { return bits >> 61 & 1; }
    bool edit() const { return bits >> 60 & 1; }
    int type() const { return bits >> 48 & 0xff; }
    std::uint64_t payload() const { return bits & ((1ull << 48) - 1); }
};

// The binary form of a layer, documented by OpenUSD's pxr/usd/sdf/crateFile.cpp. All that OpenUSD 26.11 reads.
class Crate {
   public:
    explicit Crate(std::string_view bytes) : bytes_(bytes) {}

    Layer parse() {
        Cursor in{bytes_, 8};
        const auto version = in.take(8);
        version_ = version[0] * 10000 + version[1] * 100 + version[2];
        if (version_ < 400 || version_ >= 1700) throw std::runtime_error("unsupported binary version");
        in.at = in.read<std::uint64_t>();
        std::map<std::string, std::uint64_t> sections;
        for (auto n = in.count(in.read<std::uint64_t>()); n > 0; --n) {
            const std::string name(in.take(16).data());
            sections[name] = in.read<std::uint64_t>();
            in.read<std::uint64_t>();
        }
        auto section = [&](const char* name) {
            const auto found = sections.find(name);
            if (found == sections.end()) corrupt();
            return Cursor{bytes_, found->second};
        };

        in = section("TOKENS");
        const auto tokens = in.count(in.read<std::uint64_t>(), 256);
        const auto size = in.read<std::uint64_t>();
        const auto packed = in.take(in.read<std::uint64_t>());
        if (size / 256 > packed.size()) corrupt();
        std::string text(size, '\0');
        unpack(packed, text.data(), size);
        for (std::size_t at = 0; tokens_.size() < tokens; at += tokens_.back().size() + 1) {
            if (at >= size) corrupt();
            tokens_.emplace_back(text.c_str() + at);
        }

        in = section("STRINGS");
        strings_ = in.array<std::uint32_t>(in.read<std::uint64_t>());

        in = section("FIELDS");
        const auto fields = in.count(in.read<std::uint64_t>(), 1024);
        const auto names = in.packed<std::uint32_t>(fields);
        std::vector<Rep> reps(fields);
        unpack(in.take(in.read<std::uint64_t>()), reinterpret_cast<char*>(reps.data()), fields * sizeof(Rep));

        in = section("FIELDSETS");
        const auto field_sets = in.packed<std::uint32_t>(in.read<std::uint64_t>());

        in = section("PATHS");
        read_paths(in);

        in = section("SPECS");
        const auto specs = in.count(in.read<std::uint64_t>(), 1024);
        const auto paths = in.packed<std::uint32_t>(specs);
        const auto sets = in.packed<std::uint32_t>(specs);
        const auto kinds = in.packed<std::uint32_t>(specs);

        Layer layer;
        for (std::size_t i = 0; i < specs; ++i) {
            enum { attribute = 1, prim = 6, root = 7, relationship = 8, variant = 10 };
            const auto kind = kinds[i];
            if (kind != attribute && kind != prim && kind != root && kind != relationship && kind != variant) continue;
            const auto& path = paths_.at(paths[i]);
            const bool is_property = kind == attribute || kind == relationship;
            if (is_property && !path.property) continue;  // of a relationship's target
            auto& owner = spec(layer, is_property ? path.parent : int(paths[i]));
            auto* property = is_property ? &owner.properties[path.name] : nullptr;
            for (std::size_t f = sets[i]; field_sets.at(f) != ~0u; ++f) {
                const auto& name = token(names.at(field_sets[f]));
                const auto rep = reps.at(field_sets[f]);
                if (property)
                    property_field(*property, name, rep);
                else
                    prim_field(layer, owner, name, rep);
            }
        }
        return layer;
    }

   private:
    struct Path {
        int parent = -1;
        std::string name;
        bool property = false;
        PrimSpec* spec = nullptr;
    };

    const std::string& token(std::uint32_t i) const { return tokens_.at(i); }
    const std::string& string(std::uint32_t i) const { return token(strings_.at(i)); }
    std::string path_text(std::uint32_t i) const {
        const auto& p = paths_.at(i);
        if (p.parent < 0) return "";
        if (p.name.starts_with('{')) return path_text(p.parent);  // variants share the prim's path
        return path_text(p.parent) + (p.property ? "." : "/") + p.name;
    }

    // Depth first: a jump of -1 is a child only, 0 a sibling only, -2 neither, else both with the sibling that far on.
    void read_paths(Cursor& in) {
        paths_.resize(in.count(in.read<std::uint64_t>(), 1024));
        const auto n = in.read<std::uint64_t>();
        const auto index = in.packed<std::uint32_t>(n);
        const auto element = in.packed<std::int32_t>(n);
        const auto jump = in.packed<std::int32_t>(n);
        std::vector<int> parent(n, -1);
        for (std::size_t i = 0; i < n; ++i) {
            auto& path = paths_.at(index[i]);
            if (i) {
                if (parent[i] < 0 || path.parent >= 0) corrupt();
                path = {parent[i], token(std::abs(element[i])), element[i] < 0};
            }
            const bool child = jump[i] > 0 || jump[i] == -1, sibling = jump[i] >= 0;
            if (child && i + 1 < n) parent[i + 1] = int(index[i]);
            if (sibling && i) {
                const auto next = i + std::max(jump[i], 1);
                if (next >= n) corrupt();
                parent[next] = parent[i];
            }
        }
    }

    PrimSpec& spec(Layer& layer, int i) {
        auto& path = paths_.at(i);
        if (path.spec) return *path.spec;
        if (path.parent < 0) return *(path.spec = &layer.root);
        auto& parent = spec(layer, path.parent);
        if (!path.name.starts_with('{')) return *(path.spec = &parent.children[path.name]);
        const auto equals = path.name.find('=');
        if (equals == path.name.npos) corrupt();
        return *(path.spec = &parent.variants[path.name.substr(1, equals - 1)]
                                             [path.name.substr(equals + 1, path.name.size() - equals - 2)]);
    }

    Cursor at(Rep rep) const { return {bytes_, rep.payload()}; }

    Value value(Rep rep, int depth = 0) const {
        if (rep.edit()) return {array_edit, {}};
        const auto known = std::ranges::find(types, rep.type(), [](const auto& t) { return t.first; });
        if (known == std::end(types)) return {};
        const auto type = known->second;
        if (type == blocked) return {blocked, {}};
        if (type == "dictionary") {
            auto in = at(rep);
            return {"dictionary", rep.inlined() ? std::map<std::string, Value>() : dictionary(in, depth)};
        }
        Value out{std::string(type) + (rep.array() ? "[]" : ""), {}};
        const int size = components(type);
        const bool halves = type.starts_with("half") || type == "quath";
        if (type == "string" || type == "token" || type == "asset")
            out.data = rep.array() ? texts(rep, type == "token")
                                   : std::vector{type == "string" ? string(rep.payload()) : token(rep.payload())};
        else if (type == "bool") {
            const auto b = rep.array() ? numbers<std::uint8_t>(rep, 1) : std::vector{std::uint8_t(rep.payload())};
            out.data = std::vector<int>(b.begin(), b.end());
        } else if (halves) {
            const auto h = !rep.array() && size == 1
                               ? std::vector{std::bit_cast<_Float16>(std::uint16_t(rep.payload()))}
                               : numbers<_Float16>(rep, size);
            out.data = std::vector<float>(h.begin(), h.end());
        } else if (type.starts_with("int"))
            out.data = numbers<int>(rep, size);
        else if (type.starts_with("float") || type == "quatf")
            out.data = numbers<float>(rep, size);
        else
            out.data = numbers<double>(rep, size);
        if (type.starts_with("quat"))  // stored with the real part last
            std::visit(
                [](auto& v) {
                    if constexpr (requires {
                                      v.begin();
                                      v[0] * 1.;
                                  })
                        for (std::size_t i = 0; i + 3 < v.size(); i += 4)
                            std::ranges::rotate(v.begin() + i, v.begin() + i + 3, v.begin() + i + 4);
                },
                out.data);
        return out;
    }
    std::uint64_t array_size(Cursor& in) const {
        if (version_ < 500) in.read<std::uint32_t>();  // number of dimensions
        return version_ < 700 ? in.read<std::uint32_t>() : in.read<std::uint64_t>();
    }
    std::vector<std::string> texts(Rep rep, bool tokens) const {
        std::vector<std::string> out;
        if (!rep.payload()) return out;
        auto in = at(rep);
        for (auto i : in.array<std::uint32_t>(array_size(in))) out.push_back(tokens ? token(i) : string(i));
        return out;
    }
    template <class T>
    std::vector<T> numbers(Rep rep, int size) const {
        auto in = at(rep);
        if (rep.array()) {
            if (!rep.payload()) return {};
            const auto n = array_size(in);
            constexpr std::uint64_t smallest_compressed = 16;
            if (size > 1 || !rep.compressed() || n < smallest_compressed) return in.array<T>(in.count(n) * size);
            if constexpr (std::same_as<T, int>)
                return in.packed<int>(n);
            else {
                const char coding = in.read<char>();
                std::vector<T> out;
                if (coding == 'i') {
                    const auto whole = in.packed<std::int32_t>(n);
                    out.assign(whole.begin(), whole.end());
                } else if (coding == 't') {
                    const auto table = in.array<T>(in.read<std::uint32_t>());
                    for (auto i : in.packed<std::uint32_t>(n)) out.push_back(table.at(i));
                } else
                    corrupt();
                return out;
            }
        }
        if (!rep.inlined() && !(size == 1 && sizeof(T) <= 4)) return in.array<T>(size);
        const auto bits = std::uint32_t(rep.payload());
        if constexpr (std::same_as<T, int>)
            if (size == 1) return {std::bit_cast<int>(bits)};
        if (size == 1) return {T(std::bit_cast<float>(bits))};
        const auto small = std::bit_cast<std::array<std::int8_t, 4>>(bits);
        std::vector<T> out(size);
        const int rows = size == 9 ? 3 : size == 16 ? 4 : 0;
        for (int i = 0; i < (rows ? rows : std::min(size, 4)); ++i) out[rows ? i * (rows + 1) : i] = T(small[i]);
        return out;
    }
    std::map<std::string, Value> dictionary(Cursor& in, int depth = 0) const {
        if (depth > 64) corrupt();
        std::map<std::string, Value> out;
        for (auto n = in.count(in.read<std::uint64_t>()); n > 0; --n) {
            const auto& key = string(in.read<std::uint32_t>());
            const auto from = in.at;
            in.at = from + in.read<std::int64_t>();
            out[key] = value(in.read<Rep>(), depth + 1);
        }
        return out;
    }

    template <class T>
    ListOp<T> list_op(Rep rep, auto&& item) const {
        auto in = at(rep);
        const auto has = in.read<std::uint8_t>();
        auto list = [&](int bit) {
            std::vector<T> out;
            if (has >> bit & 1)
                for (auto n = in.count(in.read<std::uint64_t>()); n > 0; --n) out.push_back(item(in));
            return out;
        };
        ListOp<T> op;
        op.is_explicit = has & 1;
        op.items = list(1);
        op.added = list(2);
        op.prepended = list(5);
        op.appended = list(6);
        op.deleted = list(3);
        if (!list(4).empty()) throw std::runtime_error("reordered lists are unsupported");
        return op;
    }
    ListOp<std::string> paths(Rep rep) const {
        return list_op<std::string>(rep, [&](Cursor& in) { return path_text(in.read<std::uint32_t>()); });
    }
    Arc arc(Cursor& in, bool reference) const {
        Arc a;
        a.asset = string(in.read<std::uint32_t>());
        a.path = path_text(in.read<std::uint32_t>());
        if (reference || version_ >= 800) in.take(2 * sizeof(double));  // time offset and scale
        if (reference) dictionary(in);
        return a;
    }

    void property_field(Property& p, const std::string& name, Rep rep) const {
        if (name == "default") {
            constexpr int animation_block = 60;  // leaves the default unset
            if (rep.type() != animation_block) p.value = value(rep);
        } else if (name == "targetPaths" || name == "connectionPaths")
            p.targets = paths(rep);
        else if (name == "interpolation" || name == "elementSize" || name == "bindMaterialAs")
            p.metadata[name] = value(rep);
    }
    void prim_field(Layer& layer, PrimSpec& prim, const std::string& name, Rep rep) const {
        if (name == "specifier")
            prim.specifier = rep.payload() == 0 ? "def" : rep.payload() == 1 ? "over" : "class";
        else if (name == "typeName")
            prim.type = token(rep.payload());
        else if (name == "references")
            prim.references = list_op<Arc>(rep, [&](Cursor& in) { return arc(in, true); });
        else if (name == "payload") {
            constexpr int single = 47;
            if (rep.type() == single) {
                auto in = at(rep);
                prim.payload.is_explicit = true;
                prim.payload.items = {arc(in, false)};
            } else
                prim.payload = list_op<Arc>(rep, [&](Cursor& in) { return arc(in, false); });
        } else if (name == "inheritPaths" || name == "specializes") {
            const auto op = paths(rep);
            prim.has_classes |= !(op.items.empty() && op.added.empty() && op.prepended.empty() && op.appended.empty());
        } else if (name == "variantSetNames")
            prim.variant_sets = list_op<std::string>(rep, [&](Cursor& in) { return string(in.read<std::uint32_t>()); });
        else if (name == "variantSelection") {
            auto in = at(rep);
            for (auto n = in.count(in.read<std::uint64_t>()); n > 0; --n) {
                const auto& set = string(in.read<std::uint32_t>());
                prim.selection[set] = string(in.read<std::uint32_t>());
            }
        } else if (name == "subLayers") {
            auto in = at(rep);
            for (auto n = in.count(in.read<std::uint64_t>()); n > 0; --n)
                layer.sublayers.push_back(string(in.read<std::uint32_t>()));
        } else if (name == "relocates" || name == "layerRelocates")
            layer.has_relocates = true;
        else
            prim.metadata[name] = value(rep);
    }

    std::string_view bytes_;
    int version_ = 0;  // 10000 major + 100 minor + patch
    std::vector<std::string> tokens_;
    std::vector<std::uint32_t> strings_;  // tokens
    std::vector<Path> paths_;
};

}

Layer parse_crate(std::string_view bytes) {
    try {
        return Crate(bytes).parse();
    } catch (const std::out_of_range&) {
        corrupt();
    }
}

}
