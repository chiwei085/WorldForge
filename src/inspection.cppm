export module worldforge.inspection;

import std;
import worldforge.observation;
import worldforge.reconstruction;

export namespace wf {

std::pair<Vec3, Vec3> bounds(std::span<const Vec3> points) {
    if (points.empty()) return {};
    auto lo = points.front(), hi = lo;
    for (const auto& p : points)
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
    return {lo, hi};
}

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

MeshStats inspect(std::span<const Vec3> points, std::span<const std::array<int, 3>> triangles,
                  std::span<const FaceKind> labels = {}, const Region& region = {}) {
    MeshStats s;
    std::tie(s.lo, s.hi) = bounds(points);
    std::unordered_map<std::uint64_t, unsigned> edges;
    std::vector<bool> selected(region ? points.size() : 0);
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
            ++edges[(std::uint64_t(x) << 32) | std::uint32_t(y)];
        }
    }
    s.vertices = region ? std::size_t(std::ranges::count(selected, true)) : points.size();
    for (const auto& [key, n] : edges) {
        if (n == 2) continue;
        ++(n == 1 ? s.boundary_edges : s.nonmanifold_edges);
        auto& examples = n == 1 ? s.boundary_examples : s.nonmanifold_examples;
        if (examples.size() < s.max_examples) examples.push_back({points[key >> 32], points[std::uint32_t(key)]});
    }
    return s;
}

}
