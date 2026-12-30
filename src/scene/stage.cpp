module worldforge.stage;

import std;

namespace wf::usd {

namespace {

void warn(const std::string& what) { std::println(std::cerr, "wf: warning: {}", what); }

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
            if (const auto* found = lookup(spec->children, name)) out.specs.emplace_back(layer, found);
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
        if (std::ranges::all_of(arcs, &Node::inherited)) return;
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
        if (const auto* found = lookup(o.spec->metadata, key)) return found;
    return nullptr;
}
const Value* Prim::metadata(const std::string& property, const std::string& key) const {
    for (const auto& o : opinions)
        if (const auto* p = lookup(o.spec->properties, property))
            if (const auto* found = lookup(p->metadata, key)) return found;
    return nullptr;
}
std::pair<const Value*, const Layer*> Prim::value(const std::string& property) const {
    for (const auto& o : opinions)
        if (const auto* p = lookup(o.spec->properties, property); p && p->value) return {&*p->value, o.layer};
    return {};
}
std::vector<std::string> Prim::targets(const std::string& property) const {
    std::vector<std::string> out;
    for (const auto& o : opinions | std::views::reverse) {
        const auto* p = lookup(o.spec->properties, property);
        if (!p) continue;
        auto op = p->targets;
        op.each_list([&](auto& list) {
            std::vector<std::string> renamed;
            for (auto& target : list)
                if (auto r = rename(std::move(target), o.renamings)) renamed.push_back(std::move(*r));
            list = std::move(renamed);
        });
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
    layers_[root] = std::make_unique<const Layer>(read_layer(root));  // throws, where open() only warns
    stack_ = &open(root);
}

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

std::string Stage::locate(const std::string& asset, const Layer& layer) const {
    const auto file = resolve(asset, layer);
    return file.empty() ? (layer.file.parent_path() / asset).string() : file;
}

const Stage::LayerStack& Stage::open(const std::string& file) const {
    const auto [entry, added] = stacks_.try_emplace(file);
    if (added) {
        std::vector<std::string> above;
        add(entry->second, file, above);
    }
    return entry->second;
}

void Stage::add(LayerStack& to, const std::string& file, std::vector<std::string>& above) const {
    if (std::ranges::contains(above, file)) return warn("sublayers form a cycle: " + file);
    auto& layer = layers_[file];
    if (!layer) try {
            layer = std::make_unique<const Layer>(read_layer(file));
        } catch (const std::exception& e) {
            return warn(e.what());
        }
    if (layer->has_relocates) throw std::runtime_error("relocates are unsupported: " + file);
    to.push_back(layer.get());
    above.push_back(file);
    for (const auto& asset : layer->sublayers) add(to, locate(asset, *layer), above);
    above.pop_back();
}

// `depth`: how many arcs lead here. What an arc brings in leaves its own variants to be chosen by who refers to it.
// Empty below an inactive prim.
Stage::Node Stage::build(const LayerStack& stack, const std::string& path, int depth) const {
    if (depth > 64) throw std::runtime_error("references form a cycle at " + path);
    Node node{&stack, "", Node::local, {}, {}, {}};
    for (const auto* layer : stack) node.specs.emplace_back(layer, &layer->root);
    for (std::size_t from = 1; from < path.size();) {
        const auto to = std::min(path.find('/', from), path.size());
        node = node.child(path.substr(from, to - from));
        add_arcs(node, depth);
        const bool last = to == path.size();
        if (depth == 0 || !last) add_variants(node, depth);
        if (depth == 0 && !last) {
            Prim parent;
            node.collect(parent.opinions, {});
            if (const auto* active = first<int>(parent.metadata("active")); active && !*active) return {};
            if (const auto* shared = first<int>(parent.metadata("instanceable")); shared && *shared)
                node.share_children();
        }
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
            op.each_list([&](auto& list) {
                for (auto& arc : list)
                    if (!arc.asset.empty()) arc.asset = locate(arc.asset, *layer);
            });
            op.apply(composed);
        }
        for (const auto& arc : composed) {
            const bool internal = arc.asset.empty();
            const auto& stack = internal ? *node.stack : open(arc.asset);
            if (stack.empty()) continue;
            auto path = arc.path;
            if (path.empty()) {
                const auto* name = first<std::string>(lookup(stack.front()->root.metadata, "defaultPrim"));
                if (!name) {
                    warn("no default prim in " + stack.front()->file.string());
                    continue;
                }
                path = name->starts_with('/') ? *name : '/' + *name;
            }
            auto target = build(stack, path, depth + 1);
            if (target.specs.empty() && target.arcs.empty()) {
                warn(std::format("no prim {} to reference in {}", path, stack.front()->file.string()));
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
                    if (const auto* found = lookup(spec->selection, set); found && !selected) selected = *found;
            });
            if (!selected) continue;
            Node variant{node->stack, node->path, Node::variant, {}, {}, {}};
            for (const auto& [layer, spec] : node->specs)
                if (const auto* choices = lookup(spec->variants, set))
                    if (const auto* chosen = lookup(*choices, *selected)) variant.specs.emplace_back(layer, chosen);
            if (variant.specs.empty()) continue;
            add_arcs(variant, depth);
            direct.push_back(std::move(variant));
        }
        node->add(std::move(direct));
    }
}

Prim Stage::find(const std::string& path) const {
    Prim out{path, {}};
    build(*stack_, path, 0).collect(out.opinions, {});
    return out;
}

}
