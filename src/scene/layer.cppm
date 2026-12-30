export module worldforge.layer;

import std;

export namespace wf::usd {

struct Value {
    // The element type without its role (point3f is float3), with [] for arrays. Empty: a type `wf` never reads.
    std::string type;
    // Flat components; quaternions real part first, halves widened, bools as int.
    std::variant<std::monostate, std::vector<int>, std::vector<float>, std::vector<double>, std::vector<std::string>,
                 std::map<std::string, Value>>
        data;
};
constexpr const char *blocked = "None", *array_edit = "array edit";  // special values of Value::type

template <class T>
struct ListOp {
    bool is_explicit = false;
    std::vector<T> items, deleted, added, prepended, appended;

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

// "float3" and so on for a scene description type such as "point3f"; empty for one `wf` never reads.
std::string plain_type(std::string_view name);
// Components of one element of a plain type.
int components(std::string_view type);

Layer parse_text(std::string_view text);
Layer parse_crate(std::string_view bytes);

}
