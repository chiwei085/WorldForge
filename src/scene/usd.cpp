module worldforge.usd;

import std;
import worldforge.stage;

namespace wf {

namespace {

using usd::Prim, usd::Stage;

void require(bool ok, const std::string& what) {
    if (!ok) throw std::runtime_error(what);
}

// Empty when the property has no default value, a blocked one or one of another type, as in OpenUSD.
template <class T>
std::vector<T> get(const Prim& prim, const std::string& property, std::string_view type) {
    const auto* value = prim.value(property).first;
    if (!value) return {};
    require(value->type != usd::array_edit, "array edits are unsupported: " + prim.path + '.' + property);
    const auto* data = value->type == type ? std::get_if<std::vector<T>>(&value->data) : nullptr;
    return data ? *data : std::vector<T>();
}
std::string token(const Prim& prim, const std::string& property, const std::string& fallback = "") {
    if (!prim.value(property).first) return fallback;
    const auto value = get<std::string>(prim, property, "token");
    return value.empty() ? "" : value.front();
}
std::string text(const usd::Value* metadata, const std::string& fallback = "") {
    const auto* s = metadata ? std::get_if<std::vector<std::string>>(&metadata->data) : nullptr;
    return s && !s->empty() ? s->front() : fallback;
}
double number(const usd::Value* metadata, double fallback) {
    if (!metadata) return fallback;
    if (const auto* d = std::get_if<std::vector<double>>(&metadata->data); d && !d->empty()) return d->front();
    if (const auto* i = std::get_if<std::vector<int>>(&metadata->data); i && !i->empty()) return i->front();
    return fallback;
}
const usd::Value* find(const std::map<std::string, usd::Value>& metadata, const std::string& key) {
    const auto found = metadata.find(key);
    return found == metadata.end() ? nullptr : &found->second;
}

template <class To, class From>
std::vector<To> copy(const std::vector<From>& from) {
    static_assert(sizeof(To) % sizeof(From) == 0 && std::is_trivially_copyable_v<To>);
    std::vector<To> to(from.size() * sizeof(From) / sizeof(To));
    std::memcpy(to.data(), from.data(), to.size() * sizeof(To));
    return to;
}

bool finite(const auto& tuples) {
    return std::ranges::all_of(
        tuples, [](const auto& t) { return std::ranges::all_of(t, [](float x) { return std::isfinite(x); }); });
}

// Row vectors: p' = p M, and A B applies A first. The arithmetic follows OpenUSD's Gf to the bit, except inverses.
struct Matrix {
    std::array<std::array<double, 4>, 4> m{{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};

    bool operator==(const Matrix&) const = default;
    Matrix operator*(const Matrix& b) const {
        Matrix out;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                out.m[i][j] = m[i][0] * b.m[0][j] + m[i][1] * b.m[1][j] + m[i][2] * b.m[2][j] + m[i][3] * b.m[3][j];
        return out;
    }
    // Of the rows and columns other than `row` and `column`.
    double minor(int row, int column) const {
        std::array<int, 3> r, c;
        for (int i = 0, a = 0, b = 0; i < 4; ++i) {
            if (i != row) r[a++] = i;
            if (i != column) c[b++] = i;
        }
        const auto at = [&](int i, int j) { return m[r[i]][c[j]]; };
        return at(0, 0) * at(1, 1) * at(2, 2) + at(0, 1) * at(1, 2) * at(2, 0) + at(0, 2) * at(1, 0) * at(2, 1) -
               at(0, 0) * at(1, 2) * at(2, 1) - at(0, 1) * at(1, 0) * at(2, 2) - at(0, 2) * at(1, 1) * at(2, 0);
    }
    double determinant() const {
        return -m[0][3] * minor(0, 3) + m[1][3] * minor(1, 3) - m[2][3] * minor(2, 3) + m[3][3] * minor(3, 3);
    }
    Matrix inverse() const {
        const double d = determinant();
        require(d != 0, "singular transform cannot be inverted");
        Matrix out;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) out.m[j][i] = ((i + j) % 2 ? -1 : 1) * minor(i, j) / d;
        return out;
    }
    Vec3 operator()(const Vec3& p) const {
        std::array<double, 4> out;
        for (int j = 0; j < 4; ++j) out[j] = p[0] * m[0][j] + p[1] * m[1][j] + p[2] * m[2][j] + m[3][j];
        const double scale = out[3] != 0 ? 1 / out[3] : 1;
        return {float(scale * out[0]), float(scale * out[1]), float(scale * out[2])};
    }
};

Matrix rotation(const std::array<double, 3>& axis, double degrees) {
    const double half = degrees * (std::numbers::pi / 180) / 2, s = std::sin(half);
    std::array<double, 3> i{axis[0] * s, axis[1] * s, axis[2] * s};
    double r = std::cos(half);
    const double length = std::sqrt(r * r + (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]));
    r /= length;
    for (double& x : i) x /= length;
    Matrix out;
    out.m[0] = {1 - 2 * (i[1] * i[1] + i[2] * i[2]), 2 * (i[0] * i[1] + i[2] * r), 2 * (i[2] * i[0] - i[1] * r), 0};
    out.m[1] = {2 * (i[0] * i[1] - i[2] * r), 1 - 2 * (i[2] * i[2] + i[0] * i[0]), 2 * (i[1] * i[2] + i[0] * r), 0};
    out.m[2] = {2 * (i[2] * i[0] + i[1] * r), 2 * (i[1] * i[2] - i[0] * r), 1 - 2 * (i[1] * i[1] + i[0] * i[0]), 0};
    return out;
}

// One xformOp, such as xformOp:rotateXYZ:pivot. The identity if its value does not suit it.
Matrix transform(const std::string& op, const usd::Value& value, bool inverse) {
    std::vector<double> v;
    if (const auto* d = std::get_if<std::vector<double>>(&value.data)) v = *d;
    if (const auto* f = std::get_if<std::vector<float>>(&value.data)) v.assign(f->begin(), f->end());
    const auto name = op.substr(0, op.find(':'));
    Matrix out;
    if (name == "transform") {
        if (value.type != "matrix4d") return out;
        out.m = std::bit_cast<decltype(out.m)>(*reinterpret_cast<const std::array<double, 16>*>(v.data()));
        return inverse ? out.inverse() : out;
    }
    if (name == "orient") {
        if (!value.type.starts_with("quat")) return out;
        const double length = std::sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3]);
        if (!(length > 1e-10)) return out;
        const double angle = 2 * (std::acos(std::clamp(v[0], -1., 1.)) * (180 / std::numbers::pi));
        return rotation({v[1] / length, v[2] / length, v[3] / length}, inverse ? -angle : angle);
    }
    const bool rotates = name.starts_with("rotate"), scales = name.starts_with("scale");
    if (!rotates && !scales && !name.starts_with("translate")) return out;
    const auto axes = name.substr(rotates ? 6 : scales ? 5 : 9);
    if (value.type.starts_with("quat") || value.type.starts_with("matrix")) return out;
    if (v.size() != (axes.size() == 1 ? 1 : 3)) return out;
    if (rotates) {
        // Named in the order applied.
        std::vector<Matrix> turns;
        for (char axis : axes) {
            std::array<double, 3> unit{};
            unit.at(axis - 'X') = 1;
            const double angle = v[axes.size() == 1 ? 0 : axis - 'X'];
            turns.push_back(rotation(unit, inverse ? -angle : angle));
        }
        if (inverse) std::ranges::reverse(turns);
        for (const auto& turn : turns) out = &turn == turns.data() ? turn : out * turn;
        return out;
    }
    for (std::size_t i = 0; i < v.size(); ++i) {
        const int axis = axes.size() == 1 ? axes[0] - 'X' : int(i);
        if (scales)
            out.m[axis][axis] = inverse ? 1 / v[i] : v[i];
        else
            out.m[3][axis] = inverse ? -v[i] : v[i];
    }
    return out;
}

Matrix world_from(const Stage& stage, const std::string& path) {
    if (path.empty()) return {};
    const auto prim = stage.find(path);
    const auto parent = path.substr(0, path.rfind('/'));
    Matrix out;
    if (prim.type().empty() || prim.type() == "Scope") return world_from(stage, parent);  // these have no transform
    auto order = get<std::string>(prim, "xformOpOrder", "token[]");
    const auto reset = std::ranges::find_last(order, "!resetXformStack!");
    const bool resets = !reset.empty();
    if (resets) order.erase(order.begin(), reset.begin() + 1);
    constexpr std::string_view inverted = "!invert!", prefix = "xformOp:";
    for (std::size_t i = order.size(); i-- > 0;) {
        const auto& op = order[i];
        if (i && (op == std::string(inverted) + order[i - 1] || std::string(inverted) + op == order[i - 1])) {
            --i;
            continue;
        }
        const bool inverse = op.starts_with(inverted);
        const auto name = op.substr(inverse ? inverted.size() : 0);
        const auto* value = prim.value(name).first;
        if (!value || !name.starts_with(prefix)) continue;
        const auto step = transform(name.substr(prefix.size()), *value, inverse);
        if (step != Matrix()) out = out * step;
    }
    return resets ? out : out * world_from(stage, parent);
}

struct Polygons {
    Prim prim;
    std::vector<Vec3> points;  // in the stage's frame
    std::vector<int> indices;
};
Polygons polygons(const Stage& stage, const std::string& name, int corners) {
    Polygons out{stage.find("/World/" + name), {}, {}};
    const auto& prim = out.prim;
    require(prim.type() == "Mesh", "missing WorldForge mesh: " + name);
    require((name != "Scene" || token(prim, "subdivisionScheme", "catmullClark") == "none") &&
                token(prim, "orientation", "rightHanded") == "rightHanded",
            "unsupported mesh subdivision or orientation: " + name);
    require(get<int>(prim, "holeIndices", "int[]").empty(), "mesh holes are unsupported: " + name);
    out.points = copy<Vec3>(get<float>(prim, "points", "float3[]"));
    out.indices = get<int>(prim, "faceVertexIndices", "int[]");
    const auto counts = get<int>(prim, "faceVertexCounts", "int[]");
    require(std::ranges::fold_left(counts, 0ll, std::plus()) == std::ssize(out.indices),
            "face vertex counts do not add up to the indices in mesh: " + name);
    require(std::ranges::all_of(out.indices, [&](int i) { return i >= 0 && i < std::ssize(out.points); }),
            "face vertex index out of range in mesh: " + name);
    require(std::ranges::all_of(counts, [&](int n) { return n == corners; }), "unexpected polygon in mesh: " + name);
    const auto transform = world_from(stage, prim.path);
    if (transform != Matrix()) {
        require(transform.determinant() > 0, "reflected or singular mesh transform: " + name);
        for (auto& p : out.points) p = transform(p);
    }
    require(finite(out.points), "nonfinite USD point");
    return out;
}

std::vector<FaceKind> evidence(const Stage& stage, const Prim& mesh, std::size_t faces) {
    const auto family = token(mesh, "subsetFamily:evidence:familyType", "unrestricted");
    std::vector<std::optional<FaceKind>> kind(faces);
    for (const auto& name : mesh.children()) {
        const auto subset = stage.find(mesh.path + '/' + name);
        const auto* active = subset.metadata("active");
        if (subset.type() != "GeomSubset" || !subset.defined() || !number(active, 1) ||
            token(subset, "familyName") != "evidence")
            continue;
        require(token(subset, "elementType", "face") == "face", "evidence labels something other than faces");
        const auto found = std::ranges::find(kinds, name, [](const auto& k) { return std::string(std::get<1>(k)); });
        require(found != std::end(kinds), "unknown evidence label");
        for (int i : get<int>(subset, "indices", "int[]")) {
            require(i >= 0 && i < std::ssize(kind), "evidence label for a face out of range");
            require(!kind[i], "face with two evidence labels");
            kind[i] = std::get<0>(*found);
        }
    }
    require(faces && std::ranges::all_of(kind, [](const auto& k) { return k.has_value(); }), "missing evidence labels");
    require(family == "partition" || family == "nonOverlapping" || family == "unrestricted", "invalid evidence family");
    std::vector<FaceKind> out;
    for (const auto& k : kind) out.push_back(*k);
    return out;
}

// The path of the material that applies to `prim`, bound to it or a parent; empty if none.
std::string bound_material(const Stage& stage, const std::string& path) {
    std::string bound;
    for (auto at = path; !at.empty(); at.resize(at.rfind('/'))) {
        const auto prim = stage.find(at);
        for (const auto& o : prim.opinions)
            for (const auto& [name, property] : o.spec->properties)
                require(!name.starts_with("material:binding:collection:"),
                        "materials bound to collections are unsupported");
        const auto targets = prim.targets("material:binding");
        const bool overrides = text(prim.metadata("material:binding", "bindMaterialAs")) == "strongerThanDescendants";
        if (prim.has("material:binding") && (bound.empty() || overrides))
            bound = targets.size() == 1 && !targets[0].contains('.') ? targets[0] : "";
    }
    return bound;
}

// The prim and name of each attribute that `property` is connected to.
std::vector<std::pair<Prim, std::string>> sources(const Stage& stage, const Prim& prim, const std::string& property) {
    std::vector<std::pair<Prim, std::string>> out;
    for (const auto& target : prim.targets(property)) {
        const auto dot = target.find('.');
        if (dot == target.npos) continue;
        auto source = stage.find(target.substr(0, dot));
        auto name = target.substr(dot + 1);
        if (source.has(name) && (name.starts_with("inputs:") || name.starts_with("outputs:")))
            out.emplace_back(std::move(source), std::move(name));
    }
    return out;
}

// The shader behind `property`, through any node graphs.
Prim shader_behind(const Stage& stage, const Prim& prim, const std::string& property, int depth = 0) {
    require(depth < 64, "material connections form a cycle");
    for (const auto& [source, name] : sources(stage, prim, property)) {
        const auto type = source.type();
        if (type == "NodeGraph" || type == "Material") {
            if (auto found = shader_behind(stage, source, name, depth + 1)) return found;
        } else if (name.starts_with("outputs:"))
            return source;
    }
    return {};
}

std::string albedo(const Stage& stage, const Prim& mesh) {
    const auto material = stage.find("/World/Looks/Albedo");
    require(bound_material(stage, mesh.path) == material.path && material.type() == "Material",
            "missing WorldForge material");
    const auto is = [](const Prim& prim, const char* id) {
        return prim.type() == "Shader" && token(prim, "info:id") == id;
    };
    const auto shader = shader_behind(stage, material, "outputs:surface");
    require(is(shader, "UsdPreviewSurface"), "unsupported WorldForge surface shader");
    const auto diffuse = sources(stage, shader, "inputs:diffuseColor");
    require(!diffuse.empty() && diffuse[0].second.substr(diffuse[0].second.find(':') + 1) == "rgb",
            "missing diffuse texture connection");
    const auto& sampler = diffuse[0].first;
    require(is(sampler, "UsdUVTexture"), "unsupported diffuse sampler");
    const auto [value, layer] = sampler.value("inputs:file");
    const auto file = value && value->type == "asset" ? stage.resolve(text(value), *layer) : "";
    require(!file.empty(), "unresolved albedo texture");
    return file;
}

// A primvar's elements, with any indices applied.
std::vector<float> flattened(const Prim& prim, const std::string& primvar, std::string_view type) {
    auto values = get<float>(prim, primvar, type);
    if (const auto* indices = prim.value(primvar + ":indices").first; !indices || indices->type == usd::blocked)
        return values;
    const std::size_t size =
        usd::components(type.substr(0, type.size() - 2)) * number(prim.metadata(primvar, "elementSize"), 1);
    std::vector<float> out;
    if (values.empty()) return out;
    for (int i : get<int>(prim, primvar + ":indices", "int[]")) {
        const bool inside = i >= 0 && (i + 1) * size <= values.size();
        for (std::size_t k = 0; k < size; ++k) out.push_back(inside ? values[i * size + k] : 0);
    }
    return out;
}

}

SavedScene read_usd(const std::filesystem::path& path) {
    require(std::filesystem::is_regular_file(path), "no such file: " + path.string());
    const Stage stage(path);
    const auto& metadata = stage.root().metadata;
    require(text(find(metadata, "upAxis")) == "Z" && number(find(metadata, "metersPerUnit"), .01) == 1,
            "expected a WorldForge USD stage in metres with Z up");
    SavedScene out;
    auto& s = out.scene;

    auto visual = polygons(stage, "Scene", 3);
    s.visual = {std::move(visual.points), copy<std::array<int, 3>>(visual.indices), {}};
    const auto faces = s.visual.triangles.size();
    s.visual.kind = evidence(stage, visual.prim, faces);
    out.texture = albedo(stage, visual.prim);

    const auto interpolation = [&](const char* primvar) {
        return text(visual.prim.metadata(primvar, "interpolation"), "constant");
    };
    require(visual.prim.has("primvars:st") && interpolation("primvars:st") == "faceVarying",
            "expected face-varying UVs");
    const auto uv = flattened(visual.prim, "primvars:st", "float2[]");
    require(uv.size() == 6 * faces, "invalid UV count");
    s.uv = copy<std::array<std::array<float, 2>, 3>>(uv);
    require(std::ranges::all_of(s.uv, [](const auto& corners) { return finite(corners); }), "nonfinite USD UV");
    s.precision = flattened(visual.prim, "primvars:wfPrecision", "float[]");
    require(
        s.precision.empty() || (interpolation("primvars:wfPrecision") == "uniform" && s.precision.size() == faces &&
                                std::ranges::all_of(s.precision, [](float x) { return std::isfinite(x) && x > 0; })),
        "invalid face precision");

    auto collider = polygons(stage, "Collision", 3);
    s.collision = {std::move(collider.points), copy<std::array<int, 3>>(collider.indices), {}};
    if (stage.find("/World/Ground")) {
        const auto ground = polygons(stage, "Ground", 4);
        require(ground.indices.size() == 4, "expected one ground polygon");
        for (int i : ground.indices) s.ground.push_back(ground.points[i]);
    }

    if (const auto* custom = find(metadata, "customLayerData"))
        if (const auto* data = std::get_if<std::map<std::string, usd::Value>>(&custom->data))
            if (const auto* provenance = find(*data, "worldforge")) {
                require(provenance->type == "string", "invalid WorldForge provenance");
                s.provenance = text(provenance);
            }
    return out;
}

}
