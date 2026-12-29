import std;
import worldforge;
#include "support.hpp"

namespace {
wf::EvidenceField noiseless() { return wf::EvidenceField({.voxel_size = .1f, .depth_noise = 0}); }

wf::Vec3 centroid(const wf::Mesh& m, std::size_t i) {
    wf::Vec3 c{};
    for (int j : m.triangles[i])
        for (int k = 0; k < 3; ++k) c[k] += m.vertices[j][k] / 3;
    return c;
}

float area(const wf::Mesh& m, std::size_t i) {
    const auto &a = m.vertices[m.triangles[i][0]], &b = m.vertices[m.triangles[i][1]],
               &c = m.vertices[m.triangles[i][2]];
    const wf::Vec3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, w{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    return std::hypot(u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]) / 2;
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

// The largest z among vertices over the column x0 <= x <= x0 + 0.1, 0 <= y <= 0.1.
float column_top(const wf::Mesh& m, float x0) {
    float z = -std::numeric_limits<float>::infinity();
    for (const auto& p : m.vertices)
        if (p[0] >= x0 - 1e-4f && p[0] <= x0 + .1f + 1e-4f && p[1] >= -1e-4f && p[1] <= .1f + 1e-4f)
            z = std::max(z, p[2]);
    return z;
}

// Only the wall near x = 0 is reachable from the supplied camera; the wall at x = 10 m is orphaned.
wf::Reconstruction walls() {
    auto f = noiseless();
    f.integrate(camera({.05f, .05f, .05f}, forward, 2, 5, 5));
    f.integrate(camera({10.05f, .05f, .05f}, forward, 2, 5, 5));
    const std::array<wf::Vec3, 1> seen{{{.05f, .05f, .05f}}};
    return wf::reconstruct(f, seen, {.close_gaps = false});  // sparse rays: keep them
}

// A wall at z 1.53 m, 2 cm before the centre of voxel layer 15, filling a 40x40 camera's view.
wf::Mesh dense_wall() {
    auto f = noiseless();
    f.integrate(camera({.05f, .05f, .05f}, forward, 1.48f));
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    return wf::reconstruct(f, cam).mesh;
}

// Observed faces on the wall's central square, clear of the rim where it meets the frustum's sides.
std::vector<std::size_t> wall_centre(const wf::Mesh& m) {
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        const auto c = centroid(m, i);
        if (m.kind[i] == wf::FaceKind::observed && c[2] > 1.4f && std::abs(c[0]) < .5f && std::abs(c[1]) < .5f)
            out.push_back(i);
    }
    return out;
}

void orphaned_space() {
    const auto r = walls();
    check(!r.mesh.triangles.empty() && r.mesh.triangles.size() == r.mesh.kind.size(), "mesh has labelled triangles");
    check(r.orphaned > 0 && r.orphaned < r.free, "free space away from the viewpoints is orphaned");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[0] < 5; }), "orphaned space yields no geometry");
}

void closed_mesh() {
    check(closed_oriented(dense_wall().triangles), "mesh is a closed, consistently oriented 2-manifold");
    check(closed_oriented(walls().mesh.triangles), "so is the mesh of sparse rays kept open");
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
    const auto toward = std::ranges::count_if(wall, [&](auto i) { return n[i][2] < -.9f; });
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
    check(n > 300 && within == n && std::abs(mean - 1.53) < .005,
          std::format("wall vertices at the distance's zero (mean z {}, {} of {} within 2 cm)", mean, within, n));
}

// Ripples of a tenth of a voxel on a closed box must fade while the box keeps its size.
void smoothing() {
    auto m = dense_wall();
    const float volume = std::abs(signed_volume(m));
    for (std::size_t i = 0; i < m.vertices.size(); ++i) m.vertices[i][2] += i % 2 ? .01f : -.01f;
    auto roughness = [](const wf::Mesh& mesh) {
        double sum = 0;
        int n = 0;
        for (auto i : wall_centre(mesh))
            for (int j : mesh.triangles[i]) sum += std::abs(mesh.vertices[j][2] - 1.53f), ++n;
        return sum / n;
    };
    const double before = roughness(m);
    wf::smooth(m);
    check(roughness(m) < before / 2, std::format("ripples fade ({} -> {})", before, roughness(m)));
    check(std::abs(std::abs(signed_volume(m)) / volume - 1) < .03f, "the volume stays");
    check(closed_oriented(m.triangles), "the mesh stays closed");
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

    auto f = noiseless();
    f.integrate(down_view), f.integrate(mirror), f.integrate(mirror);
    check(
        f.state(wf::Voxel{3, 0, -1}) == wf::Occupancy::occupied && f.state(wf::Voxel{0, 0, -1}) == wf::Occupancy::free,
        "setup: reflections punch through the floor");

    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}};
    const auto r = wf::reconstruct(f, cam, {.close_gaps = false});
    check(r.floor && std::abs(*r.floor) < 1e-4f, "floor found to within half a voxel");
    check(r.below_floor > 0, "reflected free space is counted");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[2] >= 0; }), "nothing is built below the floor");
    int hole = 0, hole_observed = 0;  // faces over the punched-through column
    for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i) {
        const auto c = centroid(r.mesh, i);
        if (c[2] < .05f && c[0] >= 0 && c[0] <= .1f && c[1] >= 0 && c[1] <= .1f)
            ++hole, hole_observed += r.mesh.kind[i] == wf::FaceKind::observed;
    }
    check(hole > 0 && hole_observed == hole,
          std::format("the hole is closed by observed floor ({} of {})", hole_observed, hole));
}

void floor_histogram() {
    auto f = noiseless();
    const std::array<wf::Vec3, 1> cam{{{0, 0, 1.05f}}};
    check(!wf::floor_layer(f, cam), "no occupied layers means no floor");
    for (int i = 0; i < 2; ++i)  // surfaces at z = 0.02 and 0.12
        f.integrate(camera({i + .05f, .05f, 1.05f}, down, 1.03f - i * .1f, 1, 1));
    check(wf::floor_layer(f, cam) == -1, "equal floor counts choose the lower layer");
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
    auto f = noiseless();
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    auto beyond_slit = [](const wf::Mesh& m) {  // the slit's rays stay within 0.2 m of x = 0
        float z = 0;
        for (const auto& p : m.vertices)
            if (std::abs(p[0]) < .3f) z = std::max(z, p[2]);
        return z;
    };
    const auto open = wf::reconstruct(f, cam, {.close_gaps = false}).mesh;
    check(beyond_slit(open) > 2.5f, "setup: the slit is free space");
    const auto r = wf::reconstruct(f, cam);
    check(r.gaps > 0 && beyond_slit(r.mesh) < 1.53f + .1f,  // no deeper than one voxel past the wall
          std::format("the slit is closed at the wall (gaps {}, far z {})", r.gaps, beyond_slit(r.mesh)));
    check(top(r.mesh) > 2.5f, std::format("the window stays open (far z {})", top(r.mesh)));
}

void no_ceiling_seen() {
    auto f = noiseless();
    f.integrate(camera({.05f, .05f, 1.05f}, down, 1.03f));
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}};
    const auto r = wf::reconstruct(f, cam);
    check(!r.ceiling && r.completed == 0, "no ceiling seen: nothing is invented above the seen space");
}

// Ceiling observations at z = 2.43 m and 1.93 m seed completion; intervening columns use the nearer one.
void nearest_ceiling() {
    auto f = noiseless();
    for (float x : {.05f, 1.85f}) f.integrate(camera({x, .05f, 1.05f}, down, 1.03f));
    f.integrate(camera({.05f, .05f, 1.05f}, forward, 1.38f, 8));
    f.integrate(camera({1.85f, .05f, 1.05f}, forward, .88f, 8));
    const std::array<wf::Vec3, 2> cams{{{.05f, .05f, 1.05f}, {1.85f, .05f, 1.05f}}};
    const auto r = wf::reconstruct(f, cams);
    check(r.ceiling && (near(*r.ceiling, 2.4f, 1e-4f) || near(*r.ceiling, 1.9f, 1e-4f)),
          std::format("default ceiling: an overhead surface seen (got {})", r.ceiling.value_or(0)));
    check(r.completed > 0, "unknown space under the seen ceilings is completed");
    const float a = column_top(r.mesh, .6f), b = column_top(r.mesh, 1.3f);
    check(near(a, 2.4f, .06f) && near(b, 1.9f, .06f),
          std::format("columns take the nearest ceiling (near A {}, near B {})", a, b));
    check(top(r.mesh) < 2.5f, std::format("nothing is built above the seen ceilings (top {})", top(r.mesh)));
}

void explicit_ceiling() {
    auto f = noiseless();
    f.integrate(camera({.05f, .05f, 1.05f}, down, 1.03f));
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}};
    const auto r = wf::reconstruct(f, cam, {.ceiling = 1.5f});
    check(near(top(r.mesh), 1.5f, 1e-4f), "explicit ceiling height is honoured");
    float lid = 0;
    int lid_observed = 0;
    for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i)
        if (std::ranges::all_of(r.mesh.triangles[i], [&](int j) { return near(r.mesh.vertices[j][2], 1.5f, 1e-4f); }))
            lid += area(r.mesh, i), lid_observed += (r.mesh.kind[i] == wf::FaceKind::observed);
    // The floor seen is 2.06 m square; gap closing and the lattice of voxel centres trim up to 0.2 m a side.
    check(lid > 1.66f * 1.66f, std::format("ceiling closes the whole footprint (got {} m2)", lid));
    check(lid_observed == 0, "the completed ceiling is labelled inferred");
}
}

int main(int argc, char** argv) {
    return run({{"orphaned_space", orphaned_space},
                {"closed_mesh", closed_mesh},
                {"faces_toward_free_side", faces_toward_free_side},
                {"surface_at_distance_zero", surface_at_distance_zero},
                {"smoothing", smoothing},
                {"observed_faces", observed_faces},
                {"shiny_floor", shiny_floor},
                {"floor_histogram", floor_histogram},
                {"gap_closing", gap_closing},
                {"no_ceiling_seen", no_ceiling_seen},
                {"nearest_ceiling", nearest_ceiling},
                {"explicit_ceiling", explicit_ceiling}},
               argc, argv);
}
