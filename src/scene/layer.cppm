export module worldforge.layer;

import std;

export namespace wf::usd {

struct Blocked {};    // explicitly no value
struct ArrayEdit {};  // changes to a weaker array, which are not read

struct Value {
    // The element type without its role (point3f is float3), with [] for arrays. Empty: none, or one `wf` never reads.
    std::string type;
    // Flat components; quaternions real part first, halves widened, bools as int.
    std::variant<std::monostate, std::vector<int>, std::vector<float>, std::vector<double>, std::vector<std::string>,
                 std::map<std::string, Value>, Blocked, ArrayEdit>
        data;
};

// The first component; null if there is no value, or one stored as another type.
template <class T>
const T* first(const Value* value) {
    const auto* data = value ? std::get_if<std::vector<T>>(&value->data) : nullptr;
    return data && !data->empty() ? &data->front() : nullptr;
}
// Null if there is none.
template <class T>
const T* lookup(const std::map<std::string, T>& map, const std::string& key) {
    const auto found = map.find(key);
    return found == map.end() ? nullptr : &found->second;
}

template <class T>
struct ListOp {
    bool is_explicit = false;
    std::vector<T> items, deleted, added, prepended, appended;

    void each_list(auto&& f) {
        for (auto* list : {&items, &deleted, &added, &prepended, &appended}) f(*list);
    }
    bool adds() const { return !(items.empty() && added.empty() && prepended.empty() && appended.empty()); }
    void apply(std::vector<T>& to) const {
        if (is_explicit) {
            to = items;
            return;
        }
        auto erase = [&](const std::vector<T>& gone) {
            std::erase_if(to, [&](const T& x) { return std::ranges::contains(gone, x); });
        };
        erase(deleted);
        for (const auto& x : added)
            if (!std::ranges::contains(to, x)) to.push_back(x);
        erase(prepended);
        to.insert(to.begin(), prepended.begin(), prepended.end());
        erase(appended);
        to.insert(to.end(), appended.begin(), appended.end());
    }
};

// A reference or payload. No asset: the same layer stack. No path: the layer's default prim.
struct Arc {
    std::string asset, path;
    bool operator==(const Arc&) const = default;
};

struct Property {
    std::optional<Value> value;  // the default; time samples are not read
    std::map<std::string, Value> metadata;
    ListOp<std::string> targets;  // absolute paths: a relationship's targets or an attribute's connections
};

struct PrimSpec {
    std::string specifier, type;
    std::map<std::string, Value> metadata;
    std::map<std::string, Property> properties;
    std::map<std::string, PrimSpec> children;
    ListOp<Arc> references, payload;
    bool has_classes = false;  // inherits or specializes
    ListOp<std::string> variant_sets;
    std::map<std::string, std::string> selection;
    std::map<std::string, std::map<std::string, PrimSpec>> variants;
};

struct Layer {
    std::filesystem::path file;
    PrimSpec root;  // its metadata is the layer's
    std::vector<std::string> sublayers;
    bool has_relocates = false;
};

// Reads .usda text and .usdc binary by content. Throws for anything else, or a malformed file.
Layer read_layer(const std::filesystem::path& file);

// Components of one element of a plain type.
int components(std::string_view type);

}

namespace wf::usd {
Layer parse_crate(std::string_view bytes);
}
