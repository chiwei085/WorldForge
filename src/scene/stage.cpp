module worldforge.stage;

import std;

namespace wf::usd {

namespace {

void warn(const std::string& what) { std::println(std::cerr, "wf: warning: {}", what); }

bool is_false(const Value* v) {
    const auto* b = v ? std::get_if<std::vector<int>>(&v->data) : nullptr;
    return b && !b->empty() && !b->front();
}
bool is_true(const Value* v) {
    const auto* b = v ? std::get_if<std::vector<int>>(&v->data) : nullptr;
    return b && !b->empty() && b->front();
}

std::optional<std::string> rename(std::string path, const std::vector<Renaming>& renamings) {
    for (const auto& [from, to, keeps_others] : renamings) {
        if (path.starts_with(from) &&
            (path.size() == from.size() || path[from.size()] == '/' || path[from.size()] == '.'))
            path.replace(0, from.size(), to);
        else if (!keeps_others)
            return {};
    }
    return path;
}

}

// The sites that describe one prim, as a tree: what a site brings in is weaker than itself and than what precedes it.
struct Stage::Node {
    enum Kind { local, variant, reference, payload };  // strongest first

    const LayerStack* stack = nullptr;
    std::string path;  // in the stack
    Kind kind = local;
    Renaming renaming;
    std::vector<std::pair<const Layer*, const PrimSpec*>> specs;
    std::vector<Node> arcs;
    bool variants_added = false;
    bool inherited = false;  // from an arc of a parent

    Node child(const std::string& name) const {
        Node out{stack, path + '/' + name, kind, renaming, {}, {}};
        for (const auto& [layer, spec] : specs)
            if (const auto found = spec->children.find(name); found != spec->children.end())
                out.specs.emplace_back(layer, &found->second);
        for (const auto& arc : arcs)
            if (auto node = arc.child(name); !node.specs.empty() || !node.arcs.empty()) {
                node.inherited = true;
                out.arcs.push_back(std::move(node));
            }
        return out;
    }
    void visit(auto&& f) const {
        f(*this);
        for (const auto& arc : arcs) arc.visit(f);
    }
    // Arcs of the prim itself are stronger than those of its parents.
    void add(std::vector<Node> direct) {
        std::ranges::move(arcs, std::back_inserter(direct));
        arcs = std::move(direct);
        std::ranges::stable_sort(arcs, {}, &Node::kind);
    }
    // Below an instance only its own arcs count, so that all instances of them can share their children.
    void share_children() {
        Prim prim;
        collect(prim.opinions, {});
        if (!is_true(prim.metadata("instanceable")) || std::ranges::all_of(arcs, &Node::inherited)) return;
        specs.clear();
        std::erase_if(arcs, [](const Node& arc) { return arc.inherited; });
    }
    void collect(std::vector<Opinion>& out, std::vector<Renaming> renamings) const {
        if (kind == reference || kind == payload) renamings.insert(renamings.begin(), renaming);
        for (const auto& [layer, spec] : specs) out.push_back({spec, layer, renamings});
        for (const auto& arc : arcs) arc.collect(out, renamings);
    }
};

std::string Prim::type() const {
    for (const auto& o : opinions)
        if (!o.spec->type.empty()) return o.spec->type;
    return {};
}
bool Prim::defined() const {
    for (const auto& o : opinions)
        if (o.spec->specifier != "over" && !o.spec->specifier.empty()) return o.spec->specifier == "def";
    return false;
}
bool Prim::has(const std::string& property) const {
    return std::ranges::any_of(opinions, [&](const auto& o) { return o.spec->properties.contains(property); });
}
const Value* Prim::metadata(const std::string& key) const {
    for (const auto& o : opinions)
        if (const auto found = o.spec->metadata.find(key); found != o.spec->metadata.end()) return &found->second;
    return nullptr;
}
const Value* Prim::metadata(const std::string& property, const std::string& key) const {
    for (const auto& o : opinions)
        if (const auto p = o.spec->properties.find(property); p != o.spec->properties.end())
            if (const auto found = p->second.metadata.find(key); found != p->second.metadata.end())
                return &found->second;
    return nullptr;
}
std::pair<const Value*, const Layer*> Prim::value(const std::string& property) const {
    for (const auto& o : opinions)
        if (const auto p = o.spec->properties.find(property); p != o.spec->properties.end() && p->second.value)
            return {&*p->second.value, o.layer};
    return {};
}
std::vector<std::string> Prim::targets(const std::string& property) const {
    std::vector<std::string> out;
    for (const auto& o : opinions | std::views::reverse) {
        const auto p = o.spec->properties.find(property);
        if (p == o.spec->properties.end()) continue;
        auto op = p->second.targets;
        for (auto* list : {&op.items, &op.deleted, &op.added, &op.prepended, &op.appended}) {
            std::vector<std::string> renamed;
            for (auto& target : *list)
                if (auto r = rename(std::move(target), o.renamings)) renamed.push_back(std::move(*r));
            *list = std::move(renamed);
        }
        op.apply(out);
    }
    return out;
}
std::vector<std::string> Prim::children() const {
    std::vector<std::string> out;
    for (const auto& o : opinions)
        for (const auto& [name, child] : o.spec->children)
            if (!std::ranges::contains(out, name)) out.push_back(name);
    return out;
}

Stage::Stage(const std::filesystem::path& file) : directory_(std::filesystem::absolute(file).parent_path()) {
    const auto root = std::filesystem::absolute(file).lexically_normal().string();
    layers_[root] = std::make_shared<const Layer>(read_layer(root));  // throws, where open() only warns
    stack_ = open(root);
}
Stage::~Stage() = default;

std::string Stage::resolve(const std::string& asset, const Layer& layer) const {
    namespace fs = std::filesystem;
    if (asset.starts_with('`')) throw std::runtime_error("expressions in asset paths are unsupported: " + asset);
    if (asset.empty()) return {};
    std::vector<fs::path> from{layer.file.parent_path()};
    if (!asset.starts_with("./") && !asset.starts_with("../")) {  // OpenUSD's search path
        from.push_back(fs::current_path());
        from.push_back(directory_);
        if (const char* more = std::getenv("PXR_AR_DEFAULT_SEARCH_PATH"))
            for (auto part : std::string_view(more) | std::views::split(':'))
                if (!part.empty()) from.emplace_back(std::string_view(part));
    }
    std::error_code error;
    for (const auto& directory : from)
        if (const auto file = directory / asset; fs::exists(file, error))
            return fs::absolute(file).lexically_normal().string();
    return {};
}

const LayerStack* Stage::open(const std::string& file) const {
    auto& stack = stacks_[file];
    if (!stack) {
        stack = std::make_unique<LayerStack>();
        std::vector<std::string> above;
        add(*stack, file, above);
    }
    return stack.get();
}

void Stage::add(LayerStack& to, const std::string& file, std::vector<std::string>& above) const {
    if (std::ranges::contains(above, file)) return warn("sublayers form a cycle: " + file);
    auto& layer = layers_[file];
    if (!layer) try {
            layer = std::make_shared<const Layer>(read_layer(file));
        } catch (const std::exception& e) {
            return warn(e.what());
        }
    if (layer->has_relocates) throw std::runtime_error("relocates are unsupported: " + file);
    to.layers.push_back(layer);
    above.push_back(file);
    for (const auto& asset : layer->sublayers) {
        const auto sublayer = resolve(asset, *layer);
        add(to, sublayer.empty() ? (layer->file.parent_path() / asset).string() : sublayer, above);
    }
    above.pop_back();
}

// `variants`: whether to choose the last prim's own, which depends on who refers to it.
Stage::Node Stage::build(const LayerStack& stack, const std::string& path, bool variants, int depth) const {
    if (depth > 64) throw std::runtime_error("references form a cycle at " + path);
    Node node{&stack, "", Node::local, {}, {}, {}};
    for (const auto& layer : stack.layers) node.specs.emplace_back(layer.get(), &layer->root);
    for (std::size_t from = 1; from < path.size();) {
        const auto to = std::min(path.find('/', from), path.size());
        node = node.child(path.substr(from, to - from));
        add_arcs(node, depth);
        if (variants || to < path.size()) add_variants(node, depth);
        if (depth == 0 && to < path.size()) node.share_children();
        from = to + 1;
    }
    return node;
}

void Stage::add_arcs(Node& node, int depth) const {
    for (auto& arc : node.arcs) add_arcs(arc, depth);
    std::vector<Node> direct;
    for (const auto& [kind, member] :
         {std::pair{Node::reference, &PrimSpec::references}, std::pair{Node::payload, &PrimSpec::payload}}) {
        std::vector<Arc> composed;
        for (const auto& [layer, spec] : node.specs | std::views::reverse) {
            if (spec->has_classes) throw std::runtime_error("inherits and specializes are unsupported: " + node.path);
            auto op = spec->*member;
            for (auto* list : {&op.items, &op.deleted, &op.added, &op.prepended, &op.appended})
                for (auto& arc : *list) {
                    if (arc.asset.empty()) continue;
                    const auto file = resolve(arc.asset, *layer);
                    arc.asset = file.empty() ? (layer->file.parent_path() / arc.asset).string() : file;
                }
            op.apply(composed);
        }
        for (const auto& arc : composed) {
            const bool internal = arc.asset.empty();
            const auto& stack = internal ? *node.stack : *open(arc.asset);
            if (stack.layers.empty()) continue;
            auto path = arc.path;
            if (path.empty()) {
                const auto& metadata = stack.layers.front()->root.metadata;
                const auto found = metadata.find("defaultPrim");
                const auto* name =
                    found == metadata.end() ? nullptr : std::get_if<std::vector<std::string>>(&found->second.data);
                if (!name || name->empty()) {
                    warn("no default prim in " + stack.layers.front()->file.string());
                    continue;
                }
                path = name->front().starts_with('/') ? name->front() : '/' + name->front();
            }
            auto target = build(stack, path, false, depth + 1);
            if (target.specs.empty() && target.arcs.empty()) {
                warn(std::format("no prim {} to reference in {}", path, stack.layers.front()->file.string()));
                continue;
            }
            target.kind = kind;
            target.renaming = {path, node.path, internal};
            direct.push_back(std::move(target));
        }
    }
    node.add(std::move(direct));
}

void Stage::add_variants(Node& root, int depth) const {
    auto next = [](this auto&& self, Node& node) -> Node* {
        if (!node.variants_added &&
            std::ranges::any_of(node.specs, [](const auto& s) { return !s.second->variants.empty(); }))
            return &node;
        for (auto& arc : node.arcs)
            if (auto* found = self(arc)) return found;
        return nullptr;
    };
    while (Node* node = next(root)) {
        node->variants_added = true;
        std::vector<std::string> sets;
        for (const auto& [layer, spec] : node->specs | std::views::reverse) spec->variant_sets.apply(sets);
        std::vector<Node> direct;
        for (const auto& set : sets) {
            std::optional<std::string> selected;
            root.visit([&](const Node& n) {
                for (const auto& [layer, spec] : n.specs)
                    if (const auto found = spec->selection.find(set); !selected && found != spec->selection.end())
                        selected = found->second;
            });
            if (!selected) continue;
            Node variant{node->stack, node->path, Node::variant, {}, {}, {}};
            for (const auto& [layer, spec] : node->specs)
                if (const auto s = spec->variants.find(set); s != spec->variants.end())
                    if (const auto v = s->second.find(*selected); v != s->second.end())
                        variant.specs.emplace_back(layer, &v->second);
            if (variant.specs.empty()) continue;
            add_arcs(variant, depth);
            direct.push_back(std::move(variant));
        }
        node->add(std::move(direct));
    }
}

Prim Stage::find(const std::string& path) const {
    for (auto end = path.find('/', 1); end != path.npos; end = path.find('/', end + 1)) {
        Prim parent;
        build(*stack_, path.substr(0, end), true, 0).collect(parent.opinions, {});
        if (is_false(parent.metadata("active"))) return {};
    }
    Prim out{path, {}};
    build(*stack_, path, true, 0).collect(out.opinions, {});
    return out;
}

}
