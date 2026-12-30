import std;
import worldforge;
#include "support.hpp"

namespace {
float area(const wf::Mesh& m, std::size_t i) {
    const auto &a = m.vertices[m.triangles[i][0]], &b = m.vertices[m.triangles[i][1]],
               &c = m.vertices[m.triangles[i][2]];
    return wf::norm(wf::cross(wf::sub(b, a), wf::sub(c, a))) / 2;
}

// Divergence theorem: negative when the faces point into what they enclose.
float signed_volume(const wf::Mesh& m) {
    double v = 0;
    for (const auto& t : m.triangles) {
        const auto &a = m.vertices[t[0]], &b = m.vertices[t[1]], &c = m.vertices[t[2]];
        v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
              a[2] * (b[0] * c[1] - b[1] * c[0])) /
             6;
    }
    return float(v);
}

// Where the vertical line through (x, y) meets the mesh: height and face, highest first.
std::vector<std::pair<float, std::size_t>> crossings(const wf::Mesh& m, float x, float y) {
    std::vector<std::pair<float, std::size_t>> out;
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        const auto &a = m.vertices[m.triangles[i][0]], &b = m.vertices[m.triangles[i][1]],
                   &c = m.vertices[m.triangles[i][2]];
        const float d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if (d == 0) continue;
        const float u = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / d,
                    v = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / d;
        if (u >= 0 && v >= 0 && u + v <= 1) out.emplace_back(a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]), i);
    }
    std::ranges::sort(out, std::greater{});
    return out;
}
float ceiling_at(const wf::Mesh& m, float x, float y) {
    const auto hits = crossings(m, x, y);
    return hits.empty() ? -std::numeric_limits<float>::infinity() : hits.front().first;
}

// Only the wall near x = 0 is reachable from the supplied camera; the wall at x = 10 m is orphaned.
wf::Reconstruction walls() {
    const auto s = fuse({camera({.05f, .05f, .05f}, forward, 2), camera({10.05f, .05f, .05f}, forward, 2)});
    return wf::reconstruct(s.field, std::span(s.cameras).first(1));
}

// A wall at z 1.53 m, 2 cm before the centre of voxel layer 15, filling a 40x40 camera's view.
wf::Mesh dense_wall() {
    const auto s = fuse({camera({.05f, .05f, .05f}, forward, 1.48f)});
    return wf::reconstruct(s.field, s.cameras).mesh;
}

// Observed faces on the wall's central square, clear of the rim where it meets the frustum's sides.
std::vector<std::size_t> wall_centre(const wf::Mesh& m) {
    std::vector<std::size_t> out;
    const auto centers = wf::face_centers(m);
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        const auto& c = centers[i];
        if (m.kind[i] == wf::FaceKind::observed && c[2] > 1.4f && std::abs(c[0]) < .5f && std::abs(c[1]) < .5f)
            out.push_back(i);
    }
    return out;
}

void orphaned_space() {
    const auto r = walls();
    check(!r.mesh.triangles.empty() && r.mesh.triangles.size() == r.mesh.kind.size(), "mesh has labelled triangles");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[0] < 5; }), "orphaned space yields no geometry");
}

void closed_mesh() {
    check(closed_oriented(dense_wall().triangles), "mesh is a closed, consistently oriented 2-manifold");
    check(closed_oriented(walls().mesh.triangles), "so is one of several views");
    // A cube with every face twice: each edge joins four faces, yet the edge set equals its reverse.
    const std::vector<std::array<int, 4>> cube{{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                               {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    auto doubled = cube;
    for (auto q : cube) doubled.push_back(q);
    check(closed_oriented(cube) && !closed_oriented(doubled), "the check rejects edges shared by four faces");
}

// With a closed, consistently oriented mesh, one global sign fixes every face's side.
void faces_toward_free_side() {
    const auto m = dense_wall();
    check(signed_volume(m) < 0, std::format("faces point into the open space they enclose ({})", signed_volume(m)));
    const auto n = wf::face_normals(m);
    const auto wall = wall_centre(m);
    const auto toward = std::ranges::count_if(wall, [&](auto i) { return n[i][2] < 0; });
    for (auto i : wall)
        check(!wall.empty() && toward == std::ssize(wall),
              std::format("wall faces look back at the camera ({} of {})", toward, wall.size()));
    const wf::Mesh flat{{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {0, 1, 0}}, {{0, 1, 2}, {0, 1, 3}}, {}};
    const auto fn = wf::face_normals(flat);
    check(fn[0] == wf::Vec3{} && near(fn[1][2], 1, 1e-6f), "unit normals by the right-hand rule; zero if degenerate");
}

// Rays pass beside voxel centres, so single vertices stray up to 2 cm (as in the collision test); their mean
// does not. The midpoint between voxel centres would put every one at 1.50.
void surface_at_distance_zero() {
    const auto m = dense_wall();
    double sum = 0;
    int n = 0, within = 0;
    for (auto i : wall_centre(m))
        for (int j : m.triangles[i]) sum += m.vertices[j][2], ++n, within += near(m.vertices[j][2], 1.53f, .02f);
    const double mean = n ? sum / n : 0;
    check(n > 100 && within == n && std::abs(mean - 1.53) < .005,
          std::format("wall vertices at the distance's zero (mean z {}, {} of {} within 2 cm)", mean, within, n));
}

void observed_faces() {
    const auto m = dense_wall();
    const auto observed = std::ranges::count(m.kind, wf::FaceKind::observed);
    check(observed > 0, "faces against the wall are observed");
    check(observed < std::ssize(m.kind), "unseen sides are closed by inferred faces");
}

// Reflections punch through the floor at z = 0.02 m; the model treats them as evidence of that floor.
void shiny_floor() {
    auto down_view = camera({.05f, .05f, 1.05f}, down, 1.03f);
    auto mirror = down_view;
    std::ranges::fill(mirror.depth.pixels, 0.f);
    mirror.depth.pixels[20 * 40 + 20] = 1.5f;  // straight down column (0, 0)

    const auto [f, cam] = fuse({down_view, mirror, mirror});
    check(
        f.state(wf::Voxel{3, 0, -1}) == wf::Occupancy::occupied && f.state(wf::Voxel{0, 0, -1}) == wf::Occupancy::free,
        "setup: reflections punch through the floor");

    const auto r = wf::reconstruct(f, cam);
    check(r.floor && std::abs(*r.floor) < 1e-4f, "floor found to within half a voxel");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[2] >= 0; }), "nothing is built below the floor");
    const auto over_hole = crossings(r.mesh, .06f, .04f);  // the punched-through column, off its lattice lines
    check(!over_hole.empty() && near(over_hole.back().first, 0, .05f) &&
              r.mesh.kind[over_hole.back().second] == wf::FaceKind::observed,
          std::format("the hole is closed by observed floor (z {})", over_hole.empty() ? -1 : over_hole.back().first));
}

void floor_histogram() {
    const std::array<wf::Vec3, 1> cam{{{0, 0, 1.05f}}};
    check(!wf::floor_layer(wf::EvidenceField(noiseless), cam), "no occupied layers means no floor");
    // surfaces at z = 0.02 and 0.12
    const auto f =
        fuse({camera({.05f, .05f, 1.05f}, down, 1.03f, 1), camera({1.05f, .05f, 1.05f}, down, .93f, 1)}).field;
    check(wf::floor_layer(f, cam) == -1, "equal floor counts choose the lower layer");
    std::vector views{camera({0, 0, 1.05f}, down, 1.03f)};
    for (int i = 0; i < 6; ++i) views.push_back(camera({3.05f + i, 0, 1.05f}, down, .5f));
    const auto tables = fuse(views).field;
    const auto open = [&](int z) {
        return std::ranges::count_if(tables.cells(), [&](const auto& c) {
            const auto& [v, e] = c;
            return v[2] == z && tables.state(e) == wf::Occupancy::occupied;
        });
    };
    check(open(5) > open(-1), std::format("setup: more table than floor is seen ({} > {})", open(5), open(-1)));
    check(wf::floor_layer(tables, cam) == -1, "tables larger than the floor are not the floor");
    check(!wf::floor_layer(f, {}), "no cameras means no floor");
    const std::array<wf::Vec3, 2> low{{{0, 0, 1.05f}, {1, 0, -.5f}}};
    check(!wf::floor_layer(f, low), "surfaces above the lowest camera are not floor");
}

// At the wall, the slit is 15 cm wide (under three voxels); the 0.9 m window must stay open.
void gap_closing() {
    auto v = camera({.05f, .05f, .05f}, forward, 1.48f);
    for (int y : {19, 20})
        for (int x : {19, 20}) v.depth.pixels[y * 40 + x] = 3;
    for (int y = 14; y < 26; ++y)
        for (int x = 26; x < 38; ++x) v.depth.pixels[y * 40 + x] = 3;
    const auto [f, cam] = fuse({v});
    auto beyond_slit = [](const wf::Mesh& m) {  // the slit's rays stay within 0.2 m of x = 0
        float z = 0;
        for (const auto& p : m.vertices)
            if (std::abs(p[0]) < .3f) z = std::max(z, p[2]);
        return z;
    };
    check(f.state(wf::Voxel{0, 0, 22}) == wf::Occupancy::free, "setup: the slit is free space");
    const auto r = wf::reconstruct(f, cam);
    check(beyond_slit(r.mesh) < 1.53f + .1f,  // no deeper than one voxel past the wall
          std::format("the slit is closed at the wall (far z {})", beyond_slit(r.mesh)));
    check(top(r.mesh) > 2.5f, std::format("the window stays open (far z {})", top(r.mesh)));
}

void no_ceiling_seen() {
    const auto [f, cam] = fuse({camera({.05f, .05f, 1.05f}, down, 1.03f)});
    check(top(wf::reconstruct(f, cam).mesh) < 1.2f, "no ceiling seen: nothing is invented above the seen space");
}

// Ceiling observations at z = 2.43 m and 1.93 m seed completion; intervening columns use the nearer one.
void nearest_ceiling() {
    const auto [f, cams] =
        fuse({camera({.05f, .05f, 1.05f}, down, 1.03f), camera({1.85f, .05f, 1.05f}, down, 1.03f),
              camera({.05f, .05f, 1.05f}, forward, 1.38f, 8), camera({1.85f, .05f, 1.05f}, forward, .88f, 8)});
    const auto r = wf::reconstruct(f, cams);
    const float a = ceiling_at(r.mesh, .66f, .04f), b = ceiling_at(r.mesh, 1.36f, .04f);
    check(near(a, 2.4f, .06f) && near(b, 1.9f, .06f),
          std::format("columns take the nearest ceiling (near A {}, near B {})", a, b));
    check(top(r.mesh) < 2.5f, std::format("nothing is built above the seen ceilings (top {})", top(r.mesh)));
}

void explicit_ceiling() {
    const auto [f, cam] = fuse({camera({.05f, .05f, 1.05f}, down, 1.03f)});
    const auto r = wf::reconstruct(f, cam, 1.5f);
    check(near(top(r.mesh), 1.5f, 1e-4f), "explicit ceiling height is honoured");
    // The floor seen is 2.06 m square; gap closing and the lattice of voxel centres trim up to 0.2 m a side.
    for (float x = -.76f; x < .85f; x += .1f)
        for (float y = -.74f; y < .85f; y += .1f) {
            const auto hits = crossings(r.mesh, x, y);
            // simplification may move an inferred face by half a voxel
            check(!hits.empty() && near(hits.front().first, 1.5f, .05f) &&
                      r.mesh.kind[hits.front().second] == wf::FaceKind::inferred,
                  std::format("an inferred ceiling closes the footprint at {} {}", x, y));
        }
}

// Two crossed cameras with the same dead pixels leave a pocket in mid-air that no ray enters.
void unseen_pocket() {
    constexpr std::array<float, 9> leftward{0, 0, -1, 0, 1, 0, 1, 0, 0};
    auto pieces = [&](float front_depth, float side_depth) {
        auto front = camera({.05f, .05f, .05f}, forward, 2.48f), side = camera({.85f, .05f, 1.25f}, leftward, 1.48f);
        for (int y = 18; y < 23; ++y)
            for (int x = 18; x < 23; ++x) {
                front.depth.pixels[y * 40 + x] = front_depth;
                side.depth.pixels[y * 40 + x] = side_depth;
            }
        const auto [f, cam] = fuse({front, side});
        auto c = wf::components(wf::reconstruct(f, cam).mesh);
        std::ranges::sort(c);
        return std::ranges::unique(c).begin() - c.begin();
    };
    const auto unseen = pieces(0, 0), measured = pieces(1.1f, .7f);
    check(unseen == 1, std::format("a pocket that nothing measured is not built ({} pieces)", unseen));
    check(measured == 2, std::format("an object there is ({} pieces)", measured));
}

void any_thread_count() {
    std::vector<wf::View> views;  // more than one batch either way
    for (int i = 0; i < 9; ++i) views.push_back(camera({.05f + .13f * i, .05f, .05f}, forward, 1.4f + .03f * i));
    const auto all = std::exchange(wf::max_threads, 1);
    const auto one = fuse(views);
    wf::max_threads = 4;
    const auto four = fuse(views);
    wf::max_threads = all;
    const auto a = wf::reconstruct(one.field, one.cameras).mesh, b = wf::reconstruct(four.field, four.cameras).mesh;
    check(!a.triangles.empty() && a.vertices == b.vertices && a.triangles == b.triangles,
          "one thread and four make the same mesh");
}

// A 4 cm bump on a flat sheet, where contractions may move the surface 2.5 cm. The bump's faces lean 39 degrees, so
// 0.8 cm of it must stay; averaged over the sheet's area it would count for nothing.
void any_face_order() {
    const auto f = fuse({camera({.05f, .05f, .05f}, forward, 1.02f)}).field;
    constexpr int n = 25;
    constexpr float sheet = 1.07f;
    wf::Mesh dense;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x)
            dense.vertices.push_back(
                {.05f * (x - n / 2), .05f * (y - n / 2), x == n / 2 && y == n / 2 ? sheet + .04f : sheet});
    for (int y = 0; y + 1 < n; ++y)
        for (int x = 0; x + 1 < n; ++x) {
            const int a = y * n + x;
            dense.triangles.push_back({a, a + 1, a + n + 1});
            dense.triangles.push_back({a, a + n + 1, a + n});
        }
    std::mt19937 random(0);
    float lowest = sheet + .04f;
    std::size_t most = 0;
    for (int i = 0; i < 50; ++i) {
        std::ranges::shuffle(dense.triangles, random);
        auto m = dense;
        wf::coarsen(m, f);
        lowest = std::min(lowest, top(m));
        most = std::max(most, m.triangles.size());
    }
    check(most < dense.triangles.size() / 2, std::format("the sheet gets simpler ({} triangles)", most));
    check(lowest > sheet + .005f, std::format("the bump stays whatever the face order ({} m)", lowest - sheet));
}
}

int main(int argc, char** argv) {
    return run({{"orphaned_space", orphaned_space},
                {"closed_mesh", closed_mesh},
                {"faces_toward_free_side", faces_toward_free_side},
                {"surface_at_distance_zero", surface_at_distance_zero},
                {"observed_faces", observed_faces},
                {"shiny_floor", shiny_floor},
                {"floor_histogram", floor_histogram},
                {"gap_closing", gap_closing},
                {"no_ceiling_seen", no_ceiling_seen},
                {"nearest_ceiling", nearest_ceiling},
                {"explicit_ceiling", explicit_ceiling},
                {"unseen_pocket", unseen_pocket},
                {"any_thread_count", any_thread_count},
                {"any_face_order", any_face_order}},
               argc, argv);
}
