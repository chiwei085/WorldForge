export module worldforge.inspection;

import std;
import worldforge.geometry;
import worldforge.mesh;

export namespace wf {

// World bounds xmin, ymin, zmin, xmax, ymax, zmax in metres; selects triangles whose bounds overlap it.
using Region = std::optional<std::array<float, 6>>;

struct MeshStats {
    static constexpr std::size_t max_examples = 8;
    std::size_t vertices = 0, triangles = 0, observed = 0;
    double area = 0, observed_area = 0;  // m2
    std::size_t degenerate = 0, boundary_edges = 0, nonmanifold_edges = 0;
    Vec3 lo{}, hi{};  // of the whole mesh, whatever the region
    std::vector<Vec3> degenerate_examples;
    std::vector<std::array<Vec3, 2>> boundary_examples, nonmanifold_examples;
};

MeshStats inspect(const Mesh& m, const Region& region = {}) {
    const auto& [points, triangles, labels] = m;
    MeshStats s;
    std::tie(s.lo, s.hi) = bounds(points);
    std::vector<std::uint64_t> edges;  // one entry per incident face
    edges.reserve(3 * triangles.size());
    std::vector<std::uint8_t> selected(region ? points.size() : 0);
    for (std::size_t i = 0; i < triangles.size(); ++i) {
        const auto& t = triangles[i];
        const auto &a = points[t[0]], &b = points[t[1]], &c = points[t[2]];
        if (region) {
            bool outside = false;
            for (int k = 0; k < 3; ++k)
                outside |=
                    std::max({a[k], b[k], c[k]}) < (*region)[k] || std::min({a[k], b[k], c[k]}) > (*region)[k + 3];
            if (outside) continue;
            for (int vertex : t) selected[vertex] = true;
        }
        ++s.triangles;
        const double surface = .5 * norm(cross(sub(b, a), sub(c, a)));
        s.area += surface;
        if (surface == 0) {
            ++s.degenerate;
            if (s.degenerate_examples.size() < s.max_examples) s.degenerate_examples.push_back(a);
        }
        if (!labels.empty() && labels[i] == FaceKind::observed) ++s.observed, s.observed_area += surface;
        for (int j = 0; j < 3; ++j) {
            const auto [x, y] = std::minmax({t[j], t[(j + 1) % 3]});
            edges.push_back((std::uint64_t(x) << 32) | std::uint32_t(y));
        }
    }
    s.vertices = region ? std::size_t(std::ranges::count(selected, true)) : points.size();
    std::ranges::sort(edges);
    for (const auto& same : edges | std::views::chunk_by(std::equal_to{})) {
        const auto n = same.size();
        if (n == 2) continue;
        const auto key = same.front();
        ++(n == 1 ? s.boundary_edges : s.nonmanifold_edges);
        auto& examples = n == 1 ? s.boundary_examples : s.nonmanifold_examples;
        if (examples.size() < s.max_examples) examples.push_back({points[key >> 32], points[std::uint32_t(key)]});
    }
    return s;
}

}
