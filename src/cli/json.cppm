module;
#include <boost/json.hpp>

export module worldforge.cli.json;

import std;
import worldforge.observation;

export namespace wf::cli {

using Json = boost::json::value;
using Object = boost::json::object;
using Array = boost::json::array;

Json number(float x) { return std::isfinite(x) ? Json(x) : Json(); }
Json number(double x) { return std::isfinite(x) ? Json(x) : Json(); }

template <class T>
Array array(const T& v) {
    Array a;
    for (auto x : v) a.emplace_back(x);
    return a;
}

double numeric(const Json& v) {
    if (v.is_double()) return v.as_double();
    if (v.is_int64()) return double(v.as_int64());
    if (v.is_uint64()) return double(v.as_uint64());
    throw std::runtime_error("expected numeric provenance value");
}
float real(const Json& v) {
    const float x = float(numeric(v));
    if (!std::isfinite(x)) throw std::runtime_error("nonfinite provenance value");
    return x;
}
std::string str(const Json& v) { return std::string(v.as_string()); }

template <std::size_t N>
std::array<float, N> floats(const Json& v) {
    const auto& a = v.as_array();
    if (a.size() != N) throw std::runtime_error("invalid coordinate array length");
    std::array<float, N> out;
    for (std::size_t i = 0; i < N; ++i) out[i] = real(a[i]);
    return out;
}

Object camera_json(const View& v) {
    const auto& k = v.intrinsics;
    return {{"source", v.source},
            {"node", v.node_id},
            {"camera", v.camera},
            {"pose", array(v.world_from_camera.m)},
            {"intrinsics", Array{k.fx, k.fy, k.cx, k.cy, k.width, k.height}}};
}
View camera_json(const Json& j) {
    const auto& o = j.as_object();
    View v;
    v.world_from_camera.m = floats<12>(o.at("pose"));
    if (auto* source = o.if_contains("source")) v.source = std::size_t(numeric(*source));
    if (auto* node = o.if_contains("node")) v.node_id = int(numeric(*node));
    if (auto* camera = o.if_contains("camera")) v.camera = int(numeric(*camera));
    const auto k = floats<6>(o.at("intrinsics"));
    if (!(k[0] > 0 && k[1] > 0 && k[4] >= 1 && k[4] <= 16384 && k[5] >= 1 && k[5] <= 16384))
        throw std::runtime_error("invalid preview camera intrinsics");
    v.intrinsics = {k[0], k[1], k[2], k[3], int(k[4]), int(k[5])};
    return v;
}

void save_json(const std::filesystem::path& p, const Json& j) {
    std::ofstream out(p);
    out << boost::json::serialize(j) << '\n';
    if (!out) throw std::runtime_error("cannot write " + p.string());
}
Json load_json(const std::filesystem::path& p) {
    std::ifstream in(p);
    if (!in) throw std::runtime_error("cannot read " + p.string());
    return boost::json::parse(std::string(std::istreambuf_iterator<char>(in), {}));
}

}
