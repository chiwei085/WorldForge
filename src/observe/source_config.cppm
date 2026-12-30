export module worldforge.source_config;

import std;
import worldforge.observation;

export namespace wf {

// Reads per-recording camera calibration and poses (format: docs/how-it-works.md) over the shared rig defaults.
void configure_sources(const std::string& path, std::vector<ObservationSource>& sources,
                       std::vector<std::optional<Pose>>& known) {
    if (path.empty()) return;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot read source config: " + path);
    std::set<std::pair<std::size_t, int>> cameras;
    std::set<std::size_t> poses;
    std::string line;
    for (int number = 1; std::getline(file, line); ++number) {
        std::istringstream row(line.substr(0, line.find('#')));
        std::string kind, extra;
        if (!(row >> kind)) continue;
        auto invalid = [&] { return std::runtime_error(std::format("{}:{}: invalid source metadata", path, number)); };
        std::size_t source;
        if (!(row >> source) || source >= sources.size()) throw invalid();
        if (kind == "camera") {
            int camera;
            float noise;
            std::string range;
            DepthCalibration c;
            if (!(row >> camera >> c.scale >> noise >> range) || camera < 0 || !cameras.emplace(source, camera).second)
                throw invalid();
            float limit;
            const auto [end, ec] = std::from_chars(range.data(), range.data() + range.size(), limit);
            if (ec != std::errc{} || end != range.data() + range.size()) throw invalid();
            c.max_depth = limit;
            c.noise = noise;
            c.validate();
            sources[source].cameras[camera] = c;
        } else if (kind == "pose") {
            Pose p;
            if (!poses.insert(source).second) throw invalid();
            for (float& x : p.m)
                if (!(row >> x) || !std::isfinite(x)) throw invalid();
            const auto& m = p.m;
            const std::array<Vec3, 3> r{{{m[0], m[1], m[2]}, {m[4], m[5], m[6]}, {m[8], m[9], m[10]}}};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (std::abs(dot(r[i], r[j]) - float(i == j)) > 1e-4f) throw invalid();
            if (std::abs(dot(r[0], cross(r[1], r[2])) - 1) > 1e-4f) throw invalid();
            known[source] = p;
        } else
            throw invalid();
        if (row >> extra) throw invalid();
    }
    if (file.bad()) throw std::runtime_error("cannot read source config: " + path);
}

}
