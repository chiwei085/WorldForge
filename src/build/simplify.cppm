export module worldforge.simplify;

import std;
import worldforge.geometry;
import worldforge.mesh;
import worldforge.evidence;

export namespace wf {

// Contract edges only where the evidence resolution permits it, preserving mesh topology and face labels.
void coarsen(Mesh& m, const EvidenceField& f) {
    auto& [vertices, triangles, labels] = m;
    const bool labelled = !labels.empty();
    if (triangles.empty()) return;
    std::vector<float> scale, radius(vertices.size());
    scale.reserve(vertices.size());
    for (const auto& p : vertices) scale.push_back(f.precision_at(p));
    const float finest = f.params().voxel_size;
    const float max_span = f.size(EvidenceField::max_surface_level);
    auto normal = [](const Vec3& a, const Vec3& b, const Vec3& c) { return cross(sub(b, a), sub(c, a)); };
    // Error is the largest distance to any original plane a vertex stands for (Ronfard and Rossignac 1996). An
    // average would let large faces outvote a small one and carry the surface past it.
    using Plane = std::array<float, 4>;
    std::vector<std::vector<Plane>> planes(vertices.size());
    for (const auto& t : triangles) {
        const auto n = normal(vertices[t[0]], vertices[t[1]], vertices[t[2]]);
        const float l = norm(n);
        if (l > 0)
            for (int v : t) planes[v].push_back({n[0] / l, n[1] / l, n[2] / l, -dot(n, vertices[t[0]]) / l});
    }
    for (auto& p : planes) std::ranges::sort(p);
    auto error = [&](int v, const Vec3& p) {
        float e = 0;
        for (const auto& q : planes[v]) e = std::max(e, std::abs(q[0] * p[0] + q[1] * p[1] + q[2] * p[2] + q[3]));
        return e;
    };
    struct Contraction {
        float error, length;
        int a, b;
        auto operator<=>(const Contraction&) const = default;
    };
    std::vector<Contraction> contractions;
    std::vector<Plane> merged;
    for (int round = 0; round < 6 * EvidenceField::max_surface_level; ++round) {
        std::vector<std::size_t> offsets(vertices.size() + 1);
        for (const auto& t : triangles)
            for (int v : t) ++offsets[v + 1];
        std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
        std::vector<int> faces(offsets.back());
        auto cursor = offsets;
        for (std::size_t i = 0; i < triangles.size(); ++i)
            for (int v : triangles[i]) faces[cursor[v]++] = int(i);
        auto incident = [&](int v) {
            return std::span<const int>{faces.data() + offsets[v], offsets[v + 1] - offsets[v]};
        };
        auto middle = [&](int a, int b) {
            const auto &p = vertices[a], &q = vertices[b];
            return Vec3{(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2};
        };
        auto movement = [&](int a, int b, const Vec3& mid) {
            return std::max(radius[a] + norm(sub(vertices[a], mid)), radius[b] + norm(sub(vertices[b], mid)));
        };
        auto kind_at = [&](int v) { return labelled ? labels[incident(v).front()] : FaceKind::observed; };
        std::vector<std::uint8_t> claimed(vertices.size());
        std::vector<int> replace(vertices.size());
        std::iota(replace.begin(), replace.end(), 0);
        bool changed = false;
        std::vector<int> ra, rb, common;
        auto ring = [&](int v, std::vector<int>& out) {
            out.clear();
            for (int i : incident(v))
                for (int j : triangles[i])
                    if (j != v) out.push_back(j);
            std::ranges::sort(out);
        };
        // Least error first, as in Garland and Heckbert (1997): taking edges as they come lets errors run along a
        // strip and makes the result depend on face order.
        contractions.clear();
        for (const auto& triangle : triangles)
            for (int j = 0; j < 3; ++j) {
                const int a = triangle[j], b = triangle[(j + 1) % 3];
                if (a >= b || (planes[a].empty() && planes[b].empty())) continue;
                const auto mid = middle(a, b);
                if (movement(a, b, mid) > max_span / 2) continue;
                const float h = std::min(scale[a], scale[b]);
                const float tolerance = kind_at(a) == FaceKind::inferred ? std::max(h / 4, finest / 2) : h / 4;
                const float e = std::max(error(a, mid), error(b, mid));
                if (e <= tolerance) contractions.push_back({e, norm(sub(vertices[a], vertices[b])), a, b});
            }
        std::ranges::sort(contractions);
        for (const auto& [e, length, a, b] : contractions) {
            if (claimed[a] || claimed[b]) continue;
            const auto mid = middle(a, b);
            const auto kind = kind_at(a);
            ring(a, ra);
            ring(b, rb);
            auto manifold_ring = [](const std::vector<int>& r) {
                if (r.size() % 2) return false;
                for (std::size_t i = 0; i < r.size(); i += 2)
                    if (r[i] != r[i + 1] || (i && r[i] == r[i - 1])) return false;
                return true;
            };
            if (!manifold_ring(ra) || !manifold_ring(rb)) continue;
            ra.erase(std::ranges::unique(ra).begin(), ra.end());
            rb.erase(std::ranges::unique(rb).begin(), rb.end());
            if (std::ranges::any_of(ra, [&](int v) { return claimed[v]; }) ||
                std::ranges::any_of(rb, [&](int v) { return claimed[v]; }))
                continue;
            common.clear();
            std::ranges::set_intersection(ra, rb, std::back_inserter(common));
            if (common.size() != 2) continue;  // link condition for contraction of a manifold interior edge
            auto link_edge = [&](int v) {
                return std::ranges::any_of(incident(v), [&](int i) {
                    const auto& t = triangles[i];
                    return std::ranges::find(t, common[0]) != t.end() && std::ranges::find(t, common[1]) != t.end();
                });
            };
            if (link_edge(a) && link_edge(b)) continue;  // contraction would duplicate the opposite face
            auto valid = [&](int i) {
                if (labelled && labels[i] != kind) return false;
                const auto& t = triangles[i];
                if (std::ranges::find(t, a) != t.end() && std::ranges::find(t, b) != t.end()) return true;
                const auto old = normal(vertices[t[0]], vertices[t[1]], vertices[t[2]]);
                auto point = [&](int v) -> const Vec3& { return v == a || v == b ? mid : vertices[v]; };
                const auto next = normal(point(t[0]), point(t[1]), point(t[2]));
                return dot(old, next) > .1f * norm(old) * norm(next);
            };
            if (!std::ranges::all_of(incident(a), valid) || !std::ranges::all_of(incident(b), valid)) continue;
            // Disjoint one-rings keep all accepted contractions valid until the faces are remapped.
            for (int v : ra) claimed[v] = true;
            for (int v : rb) claimed[v] = true;
            claimed[a] = claimed[b] = true;
            radius[a] = movement(a, b, mid);
            scale[a] = std::min(scale[a], scale[b]);
            merged.clear();
            std::ranges::set_union(planes[a], planes[b], std::back_inserter(merged));
            planes[a] = merged;
            planes[b] = {};
            vertices[a] = mid;
            replace[b] = a;
            changed = true;
        }
        if (!changed) break;
        std::size_t n = 0;
        for (std::size_t i = 0; i < triangles.size(); ++i) {
            auto t = triangles[i];
            for (int& v : t) v = replace[v];
            if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) continue;
            triangles[n] = t;
            if (labelled) labels[n] = labels[i];
            ++n;
        }
        triangles.resize(n);
        if (labelled) labels.resize(n);
    }
    std::vector<int> remap(vertices.size(), -1);
    std::vector<Vec3> kept;
    for (auto& t : triangles)
        for (int& v : t) {
            if (remap[v] < 0) remap[v] = int(kept.size()), kept.push_back(vertices[v]);
            v = remap[v];
        }
    vertices = std::move(kept);
}

}
