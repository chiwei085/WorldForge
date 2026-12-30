export module worldforge.stage;

import std;
export import worldforge.layer;

export namespace wf::usd {

// How a reference renames the paths of what it brings in.
struct Renaming {
    std::string from, to;
    bool keeps_others = false;  // paths outside `from` stay valid, for references within a layer stack
};

// One layer's description of a prim.
struct Opinion {
    const PrimSpec* spec;
    const Layer* layer;
    std::vector<Renaming> renamings;  // to the stage's paths, in order
};

// A prim as all layers together describe it.
struct Prim {
    std::string path;
    std::vector<Opinion> opinions;  // strongest first

    explicit operator bool() const { return !opinions.empty(); }
    std::string type() const;
    bool defined() const;  // by def, not only by over or class
    bool has(const std::string& property) const;
    const Value* metadata(const std::string& key) const;
    const Value* metadata(const std::string& property, const std::string& key) const;
    // The strongest default value, which may be `blocked`, and its layer; null if there is none.
    std::pair<const Value*, const Layer*> value(const std::string& property) const;
    // A relationship's targets or an attribute's connections.
    std::vector<std::string> targets(const std::string& property) const;
    std::vector<std::string> children() const;
};

// The layers a file names, composed as OpenUSD does: sublayers, references, payloads and variants.
// Unreadable layers are skipped with a warning. Throws for what is not supported: inherits, specializes and relocates.
class Stage {
   public:
    explicit Stage(const std::filesystem::path& file);
    const PrimSpec& root() const { return stack_->front()->root; }
    // Invalid if there is none or a parent is inactive.
    Prim find(const std::string& path) const;
    // The file an asset path in `layer` names; empty if there is none.
    std::string resolve(const std::string& asset, const Layer& layer) const;

   private:
    struct Node;
    using LayerStack = std::vector<const Layer*>;  // strongest first
    const LayerStack& open(const std::string& file) const;
    // As resolve(), but where the file should have been if there is none, for the warning.
    std::string locate(const std::string& asset, const Layer& layer) const;
    void add(LayerStack& to, const std::string& file, std::vector<std::string>& above) const;
    Node build(const LayerStack& stack, const std::string& path, int depth) const;
    void add_arcs(Node& node, int depth) const;
    void add_variants(Node& root, int depth) const;

    std::filesystem::path directory_;
    mutable std::map<std::string, LayerStack> stacks_;  // by the file of the strongest layer
    mutable std::map<std::string, std::unique_ptr<const Layer>> layers_;
    const LayerStack* stack_ = nullptr;
};

}
