// Include after `import std;` and `import worldforge;`.
#pragma once

inline std::string_view current_case;
inline int failures = 0;

inline void check(bool ok, std::string_view what, std::source_location at = std::source_location::current()) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL {} (line {}): {}", current_case, at.line(), what);
}

inline bool near(float a, float b, float tol) { return std::abs(a - b) <= tol; }

struct Case {
    std::string_view name;
    void (*run)();
};

// `mcpp test <program> -- <case>...` selects cases; no arguments runs all in declaration order.
inline int run(std::initializer_list<Case> cases, int argc, char** argv) {
    const std::vector<std::string_view> only(argv + 1, argv + argc);
    for (auto name : only)
        if (std::ranges::find(cases, name, &Case::name) == cases.end()) {
            std::println(std::cerr, "no case {}", name);
            return 2;
        }
    for (const auto& [name, fn] : cases) {
        if (!only.empty() && std::ranges::find(only, name) == only.end()) continue;
        current_case = name;
        const int before = failures;
        fn();
        std::println("{} {}", failures == before ? "ok  " : "FAIL", name);
    }
    return failures != 0;
}

// Row-major world_from_camera rotations: forward looks along world +z, down along world -z.
constexpr std::array<float, 9> forward{1, 0, 0, 0, 1, 0, 0, 0, 1}, down{1, 0, 0, 0, -1, 0, 0, 0, -1};

// Uniform optical-z depth; principal point at integer pixel n / 2.
inline wf::View camera(wf::Vec3 at, std::array<float, 9> r, float depth, int n = 40, float focal = 20) {
    wf::View v;
    v.intrinsics = {focal, focal, float(n / 2), float(n / 2), n, n};
    v.depth = {n, n, 1, std::vector<float>(std::size_t(n) * n, depth)};
    v.world_from_camera.m = {r[0], r[1], r[2], at[0], r[3], r[4], r[5], at[1], r[6], r[7], r[8], at[2]};
    return v;
}

constexpr wf::EvidenceParams noiseless{.voxel_size = .1f, .depth_noise = 0};

// `views` must outlive the result.
inline std::function<std::generator<wf::View>()> replay(const std::vector<wf::View>& views) {
    return [&views]() -> std::generator<wf::View> {
        for (const auto& v : views) co_yield v;
    };
}

struct Fusion {
    wf::EvidenceField field;
    std::vector<wf::Vec3> cameras;
};
inline Fusion fuse(const std::vector<wf::View>& views, const wf::EvidenceParams& p = noiseless) {
    Fusion s{wf::EvidenceField(p), {}};
    s.cameras = s.field.fuse(replay(views));
    return s;
}

inline float top(const auto& mesh) {
    return std::ranges::max(mesh.vertices | std::views::transform([](auto& p) { return p[2]; }));
}

// Reverse directed-edge counts must match; `manifold` also rejects edges shared by more than two faces.
inline bool closed_oriented(const auto& faces, bool manifold = true) {
    std::vector<std::pair<int, int>> edges, reversed;
    for (const auto& f : faces)
        for (std::size_t i = 0; i < f.size(); ++i) {
            edges.emplace_back(f[i], f[(i + 1) % f.size()]);
            reversed.emplace_back(f[(i + 1) % f.size()], f[i]);
        }
    std::ranges::sort(edges);
    std::ranges::sort(reversed);
    return edges == reversed && (!manifold || std::ranges::adjacent_find(edges) == edges.end());
}
