export module worldforge.scene;

import std;
import worldforge.geometry;
import worldforge.mesh;

export namespace wf {

// What a scene file holds: metres, z up.
struct Scene {
    Mesh visual;
    std::vector<std::array<std::array<float, 2>, 3>> uv;  // per visual triangle corner; origin bottom-left
    std::vector<float> precision;                         // m, per visual triangle: the evidence's resolution there
    Mesh collision;
    std::vector<Vec3> ground;  // corners of the floor collider, counter-clockwise from above; empty: none
    std::string provenance;    // JSON; empty in scenes from elsewhere

    Mesh ground_mesh() const {
        if (ground.empty()) return {};
        return {ground, {{0, 1, 2}, {0, 2, 3}}, {}};
    }
};

}
