module;
#include <pxr/base/plug/registry.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/metrics.h>
#include <pxr/usd/usdGeom/primvarsAPI.h>
#include <pxr/usd/usdGeom/subset.h>
#include <pxr/usd/usdGeom/xformCache.h>
#include <pxr/usd/usdShade/material.h>
#include <pxr/usd/usdShade/materialBindingAPI.h>
#include <pxr/usd/usdShade/shader.h>

module worldforge.usd;

import std;

namespace wf {

using namespace pxr;

namespace {

void require(bool ok, const std::string& what) {
    if (!ok) throw std::runtime_error(what);
}

template <class T>
T get(const UsdAttribute& attribute) {
    T value{};
    if (attribute) attribute.Get(&value);
    return value;
}

template <class To, class From>
std::vector<To> copy(const VtArray<From>& from) {
    static_assert(sizeof(To) % sizeof(From) == 0 && std::is_trivially_copyable_v<To>);
    std::vector<To> to(from.size() * sizeof(From) / sizeof(To));
    std::memcpy(to.data(), from.cdata(), to.size() * sizeof(To));
    return to;
}

bool finite(const auto& tuples) {
    return std::ranges::all_of(
        tuples, [](const auto& t) { return std::ranges::all_of(t, [](float x) { return std::isfinite(x); }); });
}

struct Polygons {
    UsdGeomMesh mesh;
    std::vector<Vec3> points;  // in the stage's frame
    VtIntArray indices;
};
Polygons polygons(const UsdStageRefPtr& stage, const std::string& name, int corners) {
    const UsdGeomMesh mesh(stage->GetPrimAtPath(SdfPath("/World/" + name)));
    require(bool(mesh), "missing WorldForge mesh: " + name);
    require((name != "Scene" || get<TfToken>(mesh.GetSubdivisionSchemeAttr()) == UsdGeomTokens->none) &&
                get<TfToken>(mesh.GetOrientationAttr()) == UsdGeomTokens->rightHanded,
            "unsupported mesh subdivision or orientation: " + name);
    require(get<VtIntArray>(mesh.GetHoleIndicesAttr()).empty(), "mesh holes are unsupported: " + name);
    auto points = get<VtVec3fArray>(mesh.GetPointsAttr());
    const auto counts = get<VtIntArray>(mesh.GetFaceVertexCountsAttr());
    const auto indices = get<VtIntArray>(mesh.GetFaceVertexIndicesAttr());
    std::string why;
    require(UsdGeomMesh::ValidateTopology(indices, counts, points.size(), &why), why);
    require(std::ranges::all_of(counts, [&](int n) { return n == corners; }), "unexpected polygon in mesh: " + name);
    const auto transform = UsdGeomXformCache().GetLocalToWorldTransform(mesh.GetPrim());
    if (transform != GfMatrix4d(1)) {
        require(transform.GetDeterminant() > 0, "reflected or singular mesh transform: " + name);
        for (auto& p : points) p = GfVec3f(transform.Transform(GfVec3d(p)));
    }
    Polygons out{mesh, copy<Vec3>(points), indices};
    require(finite(out.points), "nonfinite USD point");
    return out;
}

std::vector<FaceKind> evidence(const UsdGeomMesh& mesh, std::size_t faces) {
    const TfToken family("evidence");
    std::string why;
    require(UsdGeomSubset::ValidateFamily(mesh, UsdGeomTokens->face, family, &why), why);
    std::vector<FaceKind> kind(faces);
    std::size_t labelled = 0;  // the family is a partition, so no face counts twice
    for (const auto& subset : UsdGeomSubset::GetGeomSubsets(mesh, UsdGeomTokens->face, family)) {
        const auto name = subset.GetPrim().GetName().GetString();
        const auto found = std::ranges::find(kinds, name, [](const auto& k) { return std::string(std::get<1>(k)); });
        require(found != std::end(kinds), "unknown evidence label");
        for (int i : get<VtIntArray>(subset.GetIndicesAttr())) {
            kind.at(i) = std::get<0>(*found);
            ++labelled;
        }
    }
    require(labelled == faces, "missing evidence labels");
    return kind;
}

std::string albedo(const UsdGeomMesh& mesh) {
    const auto material = UsdShadeMaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial();
    require(material && material.GetPath() == SdfPath("/World/Looks/Albedo"), "missing WorldForge material");
    const auto is = [](const UsdShadeShader& shader, const char* id) {
        return shader && get<TfToken>(shader.GetIdAttr()) == id;
    };
    const auto shader = material.ComputeSurfaceSource();
    require(is(shader, "UsdPreviewSurface"), "unsupported WorldForge surface shader");
    const auto diffuse = shader.GetInput(TfToken("diffuseColor"));
    const auto sources = diffuse ? diffuse.GetConnectedSources() : UsdShadeSourceInfoVector();
    require(!sources.empty() && sources[0].sourceName == "rgb", "missing diffuse texture connection");
    const UsdShadeShader sampler(sources[0].source.GetPrim());
    require(is(sampler, "UsdUVTexture"), "unsupported diffuse sampler");
    SdfAssetPath file;
    if (const auto input = sampler.GetInput(TfToken("file"))) input.Get(&file);
    require(!file.GetResolvedPath().empty(), "unresolved albedo texture");
    return file.GetResolvedPath();
}

// OpenUSD looks for its schemas in usd/ beside the executable, which in a packed program is the bundled loader.
void find_schemas() {
    if (const char* bundle = std::getenv("MCPP_BUNDLE_DIR"))
        PlugRegistry::GetInstance().RegisterPlugins((std::filesystem::path(bundle) / "bin" / "usd").string());
}

}

SavedScene read_usd(const std::filesystem::path& path) {
    require(std::filesystem::is_regular_file(path), "no such file: " + path.string());
    find_schemas();
    const auto stage = UsdStage::Open(std::filesystem::absolute(path).string());
    require(bool(stage), "OpenUSD could not read " + path.string());
    require(UsdGeomGetStageUpAxis(stage) == UsdGeomTokens->z && UsdGeomGetStageMetersPerUnit(stage) == 1,
            "expected a WorldForge USD stage in metres with Z up");
    SavedScene out;
    auto& s = out.scene;

    auto visual = polygons(stage, "Scene", 3);
    s.visual = {std::move(visual.points), copy<std::array<int, 3>>(visual.indices), {}};
    const auto faces = s.visual.triangles.size();
    s.visual.kind = evidence(visual.mesh, faces);
    out.texture = albedo(visual.mesh);

    const UsdGeomPrimvarsAPI primvars(visual.mesh);
    const auto st = primvars.GetPrimvar(TfToken("st"));
    require(st && st.GetInterpolation() == UsdGeomTokens->faceVarying, "expected face-varying UVs");
    VtVec2fArray uv;
    st.ComputeFlattened(&uv);
    require(uv.size() == 3 * faces, "invalid UV count");
    s.uv = copy<std::array<std::array<float, 2>, 3>>(uv);
    require(std::ranges::all_of(s.uv, [](const auto& corners) { return finite(corners); }), "nonfinite USD UV");
    if (const auto precision = primvars.GetPrimvar(TfToken("wfPrecision"))) {
        VtFloatArray values;
        precision.ComputeFlattened(&values);
        require(values.empty() || (precision.GetInterpolation() == UsdGeomTokens->uniform && values.size() == faces &&
                                   std::ranges::all_of(values, [](float x) { return std::isfinite(x) && x > 0; })),
                "invalid face precision");
        s.precision = copy<float>(values);
    }

    auto collider = polygons(stage, "Collision", 3);
    s.collision = {std::move(collider.points), copy<std::array<int, 3>>(collider.indices), {}};
    if (stage->GetPrimAtPath(SdfPath("/World/Ground"))) {
        const auto ground = polygons(stage, "Ground", 4);
        require(ground.indices.size() == 4, "expected one ground polygon");
        for (int i : ground.indices) s.ground.push_back(ground.points[i]);
    }

    const auto custom = stage->GetRootLayer()->GetCustomLayerData();
    if (const auto* provenance = custom.GetValueAtPath("worldforge")) {
        require(provenance->IsHolding<std::string>(), "invalid WorldForge provenance");
        s.provenance = provenance->UncheckedGet<std::string>();
    }
    return out;
}

}
