import std;
import worldforge.observation;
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
}

// A quarter turn about z, then a shift by (1, 2, 3).
void pose_transform() {
    const wf::Pose p{{0, -1, 0, 1, 1, 0, 0, 2, 0, 0, 1, 3}};
    const auto q = p * wf::Vec3{1, 0, 0};
    check(near(q[0], 1, 1e-6f) && near(q[1], 3, 1e-6f) && near(q[2], 3, 1e-6f), "rotate, then translate");
    const auto back = p.inverse() * q;
    check(near(back[0], 1, 1e-6f) && near(back[1], 0, 1e-6f) && near(back[2], 0, 1e-6f), "inverse undoes the pose");
    const auto t = p.inverse().translation();
    check(near(t[0], -2, 1e-6f) && near(t[1], 1, 1e-6f) && near(t[2], -3, 1e-6f), "inverse translation is -R^T t");
}
}

int main(int argc, char** argv) {
    return run({{"backprojection", backprojection}, {"pose_transform", pose_transform}}, argc, argv);
}
