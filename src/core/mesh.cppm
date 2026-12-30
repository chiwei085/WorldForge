export module worldforge.mesh;

import std;
import worldforge.geometry;

export namespace wf {

enum class FaceKind : std::uint8_t {
    observed,  // against measured surface
    inferred,  // closes off space no sensor saw
};

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 3>> triangles;  // counter-clockwise seen from the free side
    std::vector<FaceKind> kind;                 // per triangle; empty for colliders
};

// Unit normals, toward the free side; zero for degenerate triangles.
std::vector<Vec3> face_normals(const Mesh& m) {
    const auto& [vertices, triangles, kind] = m;
    std::vector<Vec3> n(triangles.size());
    for (std::size_t i = 0; i < n.size(); ++i) {
        const auto& a = vertices[triangles[i][0]];
        const Vec3 x = cross(sub(vertices[triangles[i][1]], a), sub(vertices[triangles[i][2]], a));
        const float len = norm(x);
        for (int k = 0; k < 3; ++k) n[i][k] = len > 0 ? x[k] / len : 0;
    }
    return n;
}

std::vector<Vec3> face_centers(const Mesh& m) {
    std::vector<Vec3> center(m.triangles.size());
    for (std::size_t i = 0; i < center.size(); ++i)
        for (int j : m.triangles[i])
            for (int k = 0; k < 3; ++k) center[i][k] += m.vertices[j][k] / 3;
    return center;
}

// Per vertex, a vertex that stands for its connected piece; pieces that share a vertex are one.
std::vector<int> components(const Mesh& m) {
    std::vector<int> root(m.vertices.size());
    std::iota(root.begin(), root.end(), 0);
    auto find = [&](int x) {
        while (root[x] != x) x = root[x] = root[root[x]];
        return x;
    };
    for (const auto& t : m.triangles) root[find(t[1])] = find(t[0]), root[find(t[2])] = find(t[0]);
    for (int i = 0; i < std::ssize(root); ++i) root[i] = find(i);
    return root;
}

// Keeps the triangles whose index `keep` accepts, and their vertices.
void keep_triangles(Mesh& m, auto&& keep) {
    Mesh out;
    std::vector<int> remap(m.vertices.size(), -1);
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        if (!keep(i)) continue;
        auto t = m.triangles[i];
        for (int& v : t) {
            if (remap[v] < 0) remap[v] = int(out.vertices.size()), out.vertices.push_back(m.vertices[v]);
            v = remap[v];
        }
        out.triangles.push_back(t);
        if (!m.kind.empty()) out.kind.push_back(m.kind[i]);
    }
    m = std::move(out);
}

}
