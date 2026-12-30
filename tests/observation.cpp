import std;
import worldforge.observation;
import worldforge.source_config;
#include "support.hpp"

namespace {
void backprojection() {
    wf::View v;
    v.intrinsics = {2, 2, 1, 1, 3, 3};
    v.depth = {3, 3, 1, std::vector<float>(9, 0.f)};
    v.depth.pixels[2 * 3 + 2] = 4;
    v.world_from_camera.m = {0, 0, 1, 10, 1, 0, 0, 0, 0, 1, 0, 0};  // camera z -> world x, offset 10
    const auto p = v.point(2, 2);
    check(p && near((*p)[0], 14, 1e-5f) && near((*p)[1], 2, 1e-5f) && near((*p)[2], 2, 1e-5f), "back-projection");
    check(!v.point(0, 0), "no measurement -> no point");
    v.max_depth = 3;
    check(!v.point(2, 2), "out-of-range depth cannot produce a landmark");
    v.depth_noise = .002f;
    wf::DepthCalibration{.scale = .5f}.apply(v);
    check(v.depth_noise == .004f && v.max_depth == 1.5f && !v.point(2, 2),
          "inherited range and quadratic noise are transformed with the depth units");
}

// A quarter turn about z, then a shift by (1, 2, 3).
void pose_transform() {
    const wf::Pose p{{0, -1, 0, 1, 1, 0, 0, 2, 0, 0, 1, 3}};
    const auto q = p * wf::Vec3{1, 0, 0};
    check(near(q[0], 1, 1e-6f) && near(q[1], 3, 1e-6f) && near(q[2], 3, 1e-6f), "rotate, then translate");
    const auto back = p.inverse() * q;
    check(near(back[0], 1, 1e-6f) && near(back[1], 0, 1e-6f) && near(back[2], 0, 1e-6f), "inverse undoes the pose");
    const auto twice = p * p * wf::Vec3{1, 0, 0}, again = p * q;
    for (int k = 0; k < 3; ++k) check(near(twice[k], again[k], 1e-6f), "composition applies the right pose first");
    const auto t = p.inverse().translation();
    check(near(t[0], -2, 1e-6f) && near(t[1], 1, 1e-6f) && near(t[2], -3, 1e-6f), "inverse translation is -R^T t");
}

void observation_sources() {
    wf::ObservationSource source;
    source.read = []() -> std::generator<wf::View> {
        for (int i = 0; i < 2; ++i) {
            auto v = camera({1, 0, 0}, forward, 2, 3, 2);
            v.camera = i;
            v.node_id = 7;
            v.depth.pixels[0] = std::numeric_limits<float>::infinity();
            co_yield v;
        }
    };
    source.calibration = {.max_depth = 1.5f, .noise = .001f};
    source.cameras[1] = {.scale = .5f, .max_depth = 4, .noise = .003f};
    source.world_from_source.m[3] = 3;
    wf::Observations observations;
    observations.sources.assign(40, source);
    for (int replay = 0; replay < 2; ++replay) {
        std::size_t count = 0;
        for (const auto& v : observations.views()) {
            check(v.source == count / 2 && v.camera == int(count % 2), "identity includes source and camera");
            check(v.world_from_camera.translation()[0] == 4, "world transform applied once");
            check(v.depth.pixels[0] == 0 && v.depth.pixels[1] == (v.camera ? 1 : 0), "calibrated depth and range");
            check(v.depth_noise == (v.camera ? .003f : .001f), "camera noise follows the observation");
            ++count;
        }
        check(count == 80, "arbitrary recordings and replay");
    }
    std::size_t sampled = 0;
    for (const auto& v : observations.sampled(3)) {
        check(v.source == sampled / 2, "every recording contributes its first node");
        ++sampled;
    }
    check(sampled == 80, "all cameras of each sampled node");
}

void source_config() {
    const auto path = std::filesystem::temp_directory_path() / std::format("wf-sources-{}", std::random_device{}());
    std::vector<wf::ObservationSource> sources(2);
    std::vector<std::optional<wf::Pose>> known(2);
    auto read = [&](std::string_view text) {
        std::ofstream(path) << text;
        try {
            wf::configure_sources(path, sources, known);
        } catch (const std::runtime_error&) {
            return false;
        }
        return true;
    };
    check(read("# rig\ncamera 1 0 1.02 0.002 inf  # unbounded\npose 1 0 -1 0 2.5  1 0 0 -1  0 0 1 0.2\n"),
          "valid file");
    const auto& c = sources[1].cameras.at(0);
    check(c.scale == 1.02f && c.noise == .002f && std::isinf(*c.max_depth), "camera calibration");
    check(!known[0] && known[1] && known[1]->translation() == wf::Vec3{2.5f, -1, .2f}, "pose of its recording only");
    check(!read("pose 1 -1 0 0 0  0 1 0 0  0 0 1 0"), "a reflection is not a rigid pose");
    check(!read("pose 1 2 0 0 0  0 1 0 0  0 0 1 0"), "nor is a scaling");
    check(!read("camera 2 0 1 0.002 8"), "unknown recording");
    check(!read("camera 0 0 1 0.002 8 9"), "trailing field");
    std::filesystem::remove(path);
}
}

int main(int argc, char** argv) {
    return run({{"backprojection", backprojection},
                {"pose_transform", pose_transform},
                {"observation_sources", observation_sources},
                {"source_config", source_config}},
               argc, argv);
}
