module worldforge.layer;

import std;

namespace wf::usd {

namespace {

constexpr std::string_view scalars[] = {"bool", "int", "half", "float", "double", "string", "token", "asset"};

// The text form of a layer: https://openusd.org/release/spec_usda.html. Accepts some files that OpenUSD rejects.
class Text {
   public:
    explicit Text(std::string_view text) : text_(text) {}

    Layer parse() {
        if (!text_.starts_with("#usda 1.") && !text_.starts_with("#sdf 1.")) fail("not a USD text file");
        Layer layer;
        if (take('(')) metadata([&](const std::string& op, const std::string& key) { layer_field(layer, op, key); });
        while (!done()) prim_or_order(layer.root, "");
        return layer;
    }

   private:
    [[noreturn]] void fail(const std::string& what) const {
        const auto line = 1 + std::ranges::count(text_.substr(0, at_), '\n');
        throw std::runtime_error(std::format("line {}: {}", line, what));
    }
    char look(std::size_t ahead = 0) const { return at_ + ahead < text_.size() ? text_[at_ + ahead] : '\0'; }
    void space() {
        for (;; ++at_) {
            const char c = look();
            if (c == '#' || (c == '/' && look(1) == '/')) {
                at_ = std::min(text_.find('\n', at_), text_.size());
            } else if (c == '/' && look(1) == '*') {
                at_ = text_.find("*/", at_ + 2);
                if (at_ == text_.npos) at_ = text_.size(), fail("unfinished comment");
                ++at_;
            } else if (c != ' ' && c != '\n' && c != '\t' && c != '\r')
                return;
            if (at_ >= text_.size()) return;
        }
    }
    bool done() {
        space();
        return at_ >= text_.size();
    }
    bool peek(char c) {
        space();
        return look() == c;
    }
    bool take(char c) {
        if (!peek(c)) return false;
        ++at_;
        return true;
    }
    void expect(char c) {
        if (!take(c)) fail(std::format("expected '{}'", c));
    }
    static bool name_char(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c < 0; }

    // With the colons of a namespaced name.
    std::string name() {
        space();
        const auto from = at_;
        while (name_char(look()) || (look() == ':' && at_ > from && name_char(look(1)))) ++at_;
        if (at_ == from) fail("expected a name");
        return std::string(text_.substr(from, at_ - from));
    }
    std::string string() {
        space();
        const char quote = look();
        if (quote != '"' && quote != '\'') fail("expected a string");
        const std::size_t width = look(1) == quote && look(2) == quote ? 3 : 1;
        const std::string end(width, quote);
        at_ += width;
        std::string out;
        while (text_.substr(at_, width) != end) {
            if (at_ >= text_.size() || (width == 1 && look() == '\n')) fail("unfinished string");
            if (look() != '\\') {
                out += text_[at_++];
                continue;
            }
            const char c = look(1);
            at_ += 2;
            constexpr std::string_view from = "abfnrtv", to = "\a\b\f\n\r\t\v";
            auto digits = [&](int base, std::size_t most) {
                int value = 0;
                const auto* first = text_.data() + at_;
                const auto end = std::from_chars(first, first + std::min(most, text_.size() - at_), value, base).ptr;
                at_ += end - first;
                out += char(value);
            };
            if (const auto i = from.find(c); i != from.npos)
                out += to[i];
            else if (c == 'x')
                digits(16, 2);
            else if (c >= '0' && c <= '7')
                --at_, digits(8, 3);
            else
                out += c;
        }
        at_ += width;
        return out;
    }
    std::string asset() {
        expect('@');
        const std::string end(look() == '@' && look(1) == '@' ? 3 : 1, '@');
        at_ += end.size() - 1;
        std::string out;
        for (;; ++at_) {
            if (at_ >= text_.size()) fail("unfinished asset path");
            if (end.size() == 3 && text_.substr(at_).starts_with("\\@@@")) {
                out += end;
                at_ += 3;
            } else if (text_.substr(at_).starts_with(end)) {
                // More than three: the path itself ends in @.
                while (end.size() == 3 && look(3) == '@') out += '@', ++at_;
                at_ += end.size();
                return out;
            } else
                out += look();
        }
    }
    // Absolute, or relative to the prim at `anchor`.
    std::string path(const std::string& anchor) {
        expect('<');
        const auto end = text_.find('>', at_);
        if (end == text_.npos) fail("unfinished path");
        std::string p(text_.substr(at_, end - at_));
        at_ = end + 1;
        if (p.empty() || p[0] == '/') return p;
        std::string base = anchor;
        while (p.starts_with("..")) {
            base.resize(base.empty() ? 0 : base.rfind('/'));
            p.erase(0, p.starts_with("../") ? 3 : 2);
        }
        if (p == ".") p.clear();
        return base + (p.empty() || p[0] == '.' ? "" : "/") + p;
    }

    double number() {
        space();
        const auto* first = text_.data() + at_;
        const auto* last = text_.data() + text_.size();
        double x = 0;
        auto [end, error] = std::from_chars(first, last, x);
        if (error == std::errc::result_out_of_range)
            x = std::strtod(std::string(first, end).c_str(), nullptr);
        else if (error != std::errc())
            fail("expected a number");
        at_ += end - first;
        return x;
    }
    int integer() {
        space();
        const auto* first = text_.data() + at_;
        int x = 0;
        const auto [end, error] = std::from_chars(first, text_.data() + text_.size(), x);
        if (error != std::errc() || (end < text_.data() + text_.size() && (*end == '.' || name_char(*end))))
            fail("expected a 32-bit integer");
        at_ += end - first;
        return x;
    }
    int boolean() {
        if (peek('0') || peek('1')) return integer();
        const auto word = name();
        if (word == "true" || word == "True") return 1;
        if (word != "false" && word != "False") fail("expected true or false");
        return 0;
    }

    // Any value, unread.
    void skip() {
        int depth = 0;
        do {
            space();
            const char c = look();
            if (at_ >= text_.size()) fail("unfinished value");
            if (c == '"' || c == '\'')
                string();
            else if (c == '@')
                asset();
            else if (c == '<')
                path("");
            else if (c == '(' || c == '[' || c == '{')
                ++depth, ++at_;
            else if (c == ')' || c == ']' || c == '}') {
                if (--depth < 0) fail("expected a value");
                ++at_;
            } else if (depth && (c == ',' || c == ':' || c == '=' || c == ';'))
                ++at_;
            else {
                const auto from = at_;
                while (name_char(look()) || look() == '-' || look() == '+' || look() == '.' || look() == ':') ++at_;
                if (at_ == from) fail("expected a value");
            }
        } while (depth);
    }

    void elements(char open, char close, auto&& element) {
        expect(open);
        while (!take(close)) {
            element();
            if (!take(',')) {
                expect(close);
                return;
            }
        }
    }
    // One element's components, nested in as many parentheses as its type has dimensions.
    void element(std::string_view type, int size, auto&& scalar) {
        const int rows = type.starts_with("matrix") ? type[6] - '0' : 1;
        auto row = [&] {
            if (size == 1) return scalar();
            expect('(');
            for (int i = 0; i < size / rows; ++i) {
                if (i) expect(',');
                scalar();
            }
            expect(')');
        };
        if (rows == 1) return row();
        expect('(');
        for (int i = 0; i < rows; ++i) {
            if (i) expect(',');
            row();
        }
        expect(')');
    }

    // The value of an attribute or dictionary entry declared as `declared`; none if it leaves the default unset.
    std::optional<Value> value(std::string declared) {
        if (peek('N') || peek('A')) {
            const auto from = at_;
            const auto word = name();
            if (word == "None") return Value{blocked, {}};
            if (word == "AnimationBlock") return {};
            at_ = from;
        }
        if (declared == "dictionary") return Value{"dictionary", dictionary()};
        const bool array = declared.ends_with("[]");
        if (array) declared.resize(declared.size() - 2);
        const auto type = plain_type(declared);
        if (type.empty()) {
            skip();
            return Value{};
        }
        Value out{type + (array ? "[]" : ""), {}};
        auto read = [&]<class T>(std::vector<T> to, auto&& scalar) {
            const int size = components(type);
            auto one = [&] { element(type, size, [&] { to.push_back(scalar()); }); };
            if (array)
                elements('[', ']', one);
            else
                one();
            out.data = std::move(to);
        };
        if (type == "string" || type == "token")
            read(std::vector<std::string>(), [&] { return string(); });
        else if (type == "asset")
            read(std::vector<std::string>(), [&] { return asset(); });
        else if (type == "bool")
            read(std::vector<int>(), [&] { return boolean(); });
        else if (type.starts_with("int"))
            read(std::vector<int>(), [&] { return integer(); });
        else if (type.starts_with("half") || type == "quath")
            read(std::vector<float>(), [&] { return float(_Float16(float(number()))); });
        else if (type.starts_with("float") || type == "quatf")
            read(std::vector<float>(), [&] { return float(number()); });
        else
            read(std::vector<double>(), [&] { return number(); });
        return out;
    }
    std::map<std::string, Value> dictionary() {
        std::map<std::string, Value> out;
        expect('{');
        while (!take('}')) {
            auto type = name();
            if (take('[')) expect(']'), type += "[]";
            const auto key = peek('"') || peek('\'') ? string() : name();
            expect('=');
            if (auto v = value(type)) out[key] = std::move(*v);
            while (take(';') || take(',')) {
            }
        }
        return out;
    }
    // Metadata carries no type of its own.
    Value untyped() {
        space();
        const char c = look();
        if (c == '"' || c == '\'') return {"string", std::vector{string()}};
        if (c == '@') return {"asset", std::vector{asset()}};
        if (c == '-' || c == '.' || std::isdigit(static_cast<unsigned char>(c)))
            return {"double", std::vector{number()}};
        if (!name_char(c)) {
            skip();
            return {};
        }
        const auto word = name();
        if (word == "None") return {blocked, {}};
        if (word == "true" || word == "false") return {"bool", std::vector{int(word == "true")}};
        return {"token", std::vector{word}};
    }

    template <class T>
    void list_op(ListOp<T>& to, const std::string& op, auto&& item) {
        std::vector<T> items;
        if (peek('N')) {
            if (name() != "None") fail("expected a list");
        } else if (peek('['))
            elements('[', ']', [&] { items.push_back(item()); });
        else
            items.push_back(item());
        if (op.empty()) to.is_explicit = true;
        if (op == "reorder" && !items.empty()) fail("reordered lists are unsupported");
        (op == "delete"    ? to.deleted
         : op == "add"     ? to.added
         : op == "prepend" ? to.prepended
         : op == "append"  ? to.appended
                           : to.items) = std::move(items);
    }
    static bool is_list_op(std::string_view word) {
        return word == "delete" || word == "add" || word == "prepend" || word == "append" || word == "reorder";
    }
    // The fields up to the closing parenthesis; `field` reads the value of each.
    void metadata(auto&& field) {
        while (!take(')')) {
            if (take(';') || take(',')) continue;
            if (peek('"') || peek('\'')) {  // a comment
                string();
                continue;
            }
            std::string op, key = name();
            if (is_list_op(key) && !peek('=')) op = std::exchange(key, name());
            expect('=');
            field(op, key);
        }
    }
    void layer_field(Layer& layer, const std::string& op, const std::string& key) {
        if (key == "subLayers")
            elements('[', ']', [&] {
                layer.sublayers.push_back(asset());
                if (peek('(')) skip();
            });
        else if (key == "customLayerData")
            layer.root.metadata[key] = {"dictionary", dictionary()};
        else if (key == "relocates")
            layer.has_relocates = true, skip();
        else if (op.empty())
            layer.root.metadata[key] = untyped();
        else
            skip();
    }
    void prim_field(PrimSpec& prim, const std::string& at, const std::string& op, const std::string& key) {
        auto arc = [&] {
            Arc a;
            if (peek('@')) a.asset = asset();
            if (peek('<')) a.path = path(at);
            if (peek('(')) skip();  // time offset and custom data
            return a;
        };
        if (key == "references")
            list_op(prim.references, op, arc);
        else if (key == "payload")
            list_op(prim.payload, op, arc);
        else if (key == "inherits" || key == "specializes") {
            ListOp<std::string> classes;
            list_op(classes, op, [&] { return path(at); });
            prim.has_classes |= !(classes.items.empty() && classes.added.empty() && classes.prepended.empty() &&
                                  classes.appended.empty());
        } else if (key == "variantSets")
            list_op(prim.variant_sets, op, [&] { return string(); });
        else if (key == "variants") {
            for (auto& [set, selected] : dictionary())
                if (auto* s = std::get_if<std::vector<std::string>>(&selected.data)) prim.selection[set] = s->at(0);
        } else if (op.empty())
            prim.metadata[key] = untyped();
        else
            skip();
    }

    void prim_or_order(PrimSpec& parent, const std::string& at) {
        auto specifier = name();
        if (specifier == "reorder") {
            name();
            expect('=');
            return skip();
        }
        if (specifier != "def" && specifier != "over" && specifier != "class") fail("expected a prim");
        prim(parent, at, std::move(specifier));
    }
    void prim(PrimSpec& parent, const std::string& at, std::string specifier) {
        PrimSpec p;
        p.specifier = std::move(specifier);
        if (!peek('"') && !peek('\'')) p.type = name();
        const auto id = string();
        const auto path = at + '/' + id;
        if (take('(')) metadata([&](const std::string& op, const std::string& key) { prim_field(p, path, op, key); });
        expect('{');
        body(p, path);
        if (!parent.children.try_emplace(id, std::move(p)).second) fail("duplicate prim " + path);
    }
    void body(PrimSpec& prim_spec, const std::string& at) {
        while (!take('}')) {
            if (take(';')) continue;
            auto word = name();
            if (word == "def" || word == "over" || word == "class")
                prim(prim_spec, at, std::move(word));
            else if (word == "variantSet")
                variant_set(prim_spec, at);
            else if (word == "reorder" && !peek('r')) {  // children or properties, not a relationship
                name();
                expect('=');
                skip();
            } else
                property(prim_spec, at, std::move(word));
        }
    }
    void variant_set(PrimSpec& prim_spec, const std::string& at) {
        auto& set = prim_spec.variants[string()];
        expect('=');
        expect('{');
        while (!take('}')) {
            auto& v = set[string()];
            if (take('(')) metadata([&](const std::string& op, const std::string& key) { prim_field(v, at, op, key); });
            expect('{');
            body(v, at);
        }
    }
    void property(PrimSpec& prim_spec, const std::string& at, std::string word) {
        std::string op;
        for (; word == "custom" || word == "uniform" || word == "varying" || word == "config" || is_list_op(word);
             word = name())
            if (is_list_op(word)) op = word;
        if (take('[')) expect(']'), word += "[]";
        auto& p = prim_spec.properties[name()];
        std::string part;
        if (look() == '.') ++at_, part = name();
        if (take('=')) {
            if ((word == "rel" && part.empty()) || part == "connect")
                list_op(p.targets, op, [&] { return path(at); });
            else if (part.empty())
                p.value = value(word);
            else
                skip();  // time samples or a spline
        }
        if (take('('))
            metadata([&](const std::string& field_op, const std::string& key) {
                if (field_op.empty())
                    p.metadata[key] = untyped();
                else
                    skip();
            });
    }

    std::string_view text_;
    std::size_t at_ = 0;
};

}

std::string plain_type(std::string_view name) {
    if (std::ranges::contains(scalars, name)) return std::string(name);
    constexpr std::pair<std::string_view, std::string_view> letters[] = {
        {"h", "half"}, {"f", "float"}, {"d", "double"}};
    if (name == "quath" || name == "quatf" || name == "quatd") return std::string(name);
    if (name == "matrix2d" || name == "matrix3d" || name == "matrix4d") return std::string(name);
    if (name == "frame4d") return "matrix4d";
    for (std::string_view base : {"int", "half", "float", "double"})
        if (name.size() == base.size() + 1 && name.starts_with(base) && name.back() >= '2' && name.back() <= '4')
            return std::string(name);
    for (std::string_view role : {"point3", "normal3", "vector3", "color3", "color4", "texCoord2", "texCoord3"})
        for (const auto& [letter, base] : letters)
            if (name.size() == role.size() + 1 && name.starts_with(role) && name.ends_with(letter))
                return std::string(base) + role.back();
    return {};
}

int components(std::string_view type) {
    if (type.starts_with("matrix")) return (type[6] - '0') * (type[6] - '0');
    if (type.starts_with("quat")) return 4;
    return type.back() >= '2' && type.back() <= '4' ? type.back() - '0' : 1;
}

Layer parse_text(std::string_view text) { return Text(text).parse(); }

Layer read_layer(const std::filesystem::path& file) {
    std::string bytes;
    {
        std::ifstream in(file, std::ios::binary);
        std::error_code error;
        const auto size = std::filesystem::file_size(file, error);
        if (!in || error) throw std::runtime_error("cannot read " + file.string());
        bytes.resize_and_overwrite(size, [&](char* to, std::size_t n) {
            in.read(to, std::streamsize(n));
            return std::size_t(in.gcount());
        });
    }
    try {
        auto layer = bytes.starts_with("PXR-USDC") ? parse_crate(bytes) : parse_text(bytes);
        layer.file = file;
        return layer;
    } catch (const std::exception& e) {
        throw std::runtime_error(std::format("cannot read {} as USD: {}", file.string(), e.what()));
    }
}

}
