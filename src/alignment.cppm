module;
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

export module worldforge.alignment;

import std;
import worldforge.observation;

export namespace wf {

// Image features with the map position their depth reading gives them.
struct Landmarks {
    cv::Mat descriptors;  // one row per point
    std::vector<Vec3> points;
};

Landmarks landmarks(std::generator<View> views, float resolution = .05f) {
    Landmarks l;
    auto sift = cv::SIFT::create(220);
    for (const View& v : views) {
        if (v.color.empty() || v.depth.empty()) continue;
        const float far = std::sqrt(resolution / v.depth_noise.value_or(.002f));
        const cv::Mat img(v.color.height, v.color.width, v.color.channels == 3 ? CV_8UC3 : CV_8UC1,
                          const_cast<std::uint8_t*>(v.color.pixels.data()));
        cv::Mat gray = img, descriptors;
        if (img.channels() == 3) cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::KeyPoint> keys;
        sift->detectAndCompute(gray, cv::noArray(), keys, descriptors);
        for (int j = 0; j < int(keys.size()); ++j) {
            const int x = int(std::lround(keys[j].pt.x)), y = int(std::lround(keys[j].pt.y));
            if (x < 0 || y < 0 || x >= v.depth.width || y >= v.depth.height) continue;
            const auto p = v.point(x, y);
            if (!p || v.depth.at(x, y) > far) continue;
            l.points.push_back(*p);
            l.descriptors.push_back(descriptors.row(j));
        }
    }
    return l;
}

struct Alignment {
    Pose to_from;  // a turn about z and a translation
    int inliers = 0;
    float rms = 0;  // m, over the inliers
    int matches = 0;
    Vec3 centre{};     // inlier centre in the source frame
    float extent = 0;  // m, greatest horizontal distance from that centre

    int sites = 0;      // distinct spatial support in both recordings
    int competing = 0;  // inliers of the strongest geometrically different transform

    bool reliable(float tolerance) const {
        return sites >= 12 && rms <= .75f * tolerance && extent >= tolerance && competing < .85f * inliers;
    }
};

// Pairs (from, to) of the same points in two maps; tolerance in metres. RANSAC, then least squares.
Alignment fit_planar(std::span<const std::pair<Vec3, Vec3>> pairs, float tolerance = .15f) {
    Alignment best;
    if (pairs.size() < 2) return best;
    auto pose = [](double yaw, const Vec3& a, const Vec3& b) {
        const float c = float(std::cos(yaw)), s = float(std::sin(yaw));
        return Pose{{c, -s, 0, b[0] - c * a[0] + s * a[1], s, c, 0, b[1] - s * a[0] - c * a[1], 0, 0, 1, b[2] - a[2]}};
    };
    auto near = [&](const Pose& t, const std::pair<Vec3, Vec3>& m) {
        const Vec3 p = t * m.first;
        const float e = std::hypot(p[0] - m.second[0], p[1] - m.second[1], p[2] - m.second[2]);
        return e < tolerance ? std::optional{e} : std::nullopt;
    };
    auto score = [&](const Pose& t) {
        Alignment a{t};
        a.matches = int(pairs.size());
        double sum = 0;
        for (const auto& m : pairs)
            if (const auto e = near(t, m)) ++a.inliers, sum += *e * *e;
        a.rms = a.inliers ? float(std::sqrt(sum / a.inliers)) : 0;
        return a;
    };
    std::mt19937 rng(42);  // the same maps always align the same way
    std::uniform_int_distribution<std::size_t> pick(0, pairs.size() - 1);
    std::uniform_int_distribution<std::size_t> likely(0, std::max(std::size_t(2), pairs.size() / 4) - 1);
    std::vector<Alignment> hypotheses;
    int trials = 6000;
    for (int i = 0; i < trials; ++i) {
        // Descriptor matches are quality-ranked by align(); retain uniform sampling for arbitrary pair order.
        const auto& [a, b] = pairs[i % 4 ? pick(rng) : likely(rng)];
        const auto& [c, d] = pairs[i % 4 ? pick(rng) : likely(rng)];
        const double ux = c[0] - a[0], uy = c[1] - a[1], vx = d[0] - b[0], vy = d[1] - b[1];
        const double u = std::hypot(ux, uy), v = std::hypot(vx, vy);
        if (u < 3 * tolerance || std::abs(u - v) > 2 * tolerance) continue;
        const auto s = score(pose(std::atan2(vy, vx) - std::atan2(uy, ux), a, b));
        if (s.inliers >= 12) hypotheses.push_back(s);
        if (s.inliers > best.inliers || (s.inliers == best.inliers && s.rms < best.rms)) {
            best = s;
            const double share = double(best.inliers) / pairs.size();
            if (share > .1)
                trials = std::min(trials, std::max(64, int(std::ceil(std::log(.001) / std::log1p(-share * share)))));
        }
    }
    for (int i = 0; i < 4 && best.inliers >= 2; ++i) {
        Vec3 a{}, b{};
        for (const auto& m : pairs)
            if (near(best.to_from, m))
                for (int k = 0; k < 3; ++k) a[k] += m.first[k] / best.inliers, b[k] += m.second[k] / best.inliers;
        double dot = 0, cross = 0;
        for (const auto& m : pairs)
            if (near(best.to_from, m)) {
                const double x = m.first[0] - a[0], y = m.first[1] - a[1], u = m.second[0] - b[0],
                             v = m.second[1] - b[1];
                dot += x * u + y * v, cross += x * v - y * u;
            }
        const auto refined = score(pose(std::atan2(cross, dot), a, b));
        if (refined.inliers < best.inliers || (refined.inliers == best.inliers && refined.rms >= best.rms)) break;
        best = refined;
    }
    if (!best.inliers) return best;
    for (const auto& m : pairs)
        if (near(best.to_from, m))
            for (int k = 0; k < 3; ++k) best.centre[k] += m.first[k] / best.inliers;
    for (const auto& m : pairs)
        if (near(best.to_from, m))
            best.extent = std::max(best.extent, std::hypot(m.first[0] - best.centre[0], m.first[1] - best.centre[1]));
    auto bin = [tolerance](const Vec3& p) {
        return std::array{int(std::floor(p[0] / tolerance)), int(std::floor(p[1] / tolerance)),
                          int(std::floor(p[2] / tolerance))};
    };
    std::set<std::array<int, 3>> from, to;
    for (const auto& m : pairs)
        if (near(best.to_from, m)) from.insert(bin(m.first)), to.insert(bin(m.second));
    best.sites = int(std::min(from.size(), to.size()));
    for (const auto& h : hypotheses) {
        if (h.inliers <= best.competing || h.inliers < .85f * best.inliers) continue;
        for (auto p : {best.centre, Vec3{best.centre[0] + best.extent, best.centre[1], best.centre[2]},
                       Vec3{best.centre[0], best.centre[1] + best.extent, best.centre[2]}}) {
            const auto a = best.to_from * p, b = h.to_from * p;
            if (std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) > 2 * tolerance) {
                // Two fits to mostly the same observations are one consensus, even with map drift.
                const auto shared = std::ranges::count_if(
                    pairs, [&](const auto& m) { return near(best.to_from, m) && near(h.to_from, m); });
                if (shared < .5f * h.inliers) best.competing = h.inliers;
                break;
            }
        }
    }
    return best;
}

// Both recordings must be gravity-aligned. A rigid match cannot undo drift inside either recording.
Alignment align(const Landmarks& from, const Landmarks& to, float tolerance = .15f) {
    if (from.points.empty() || to.points.size() < 2) return {};
    std::vector<std::vector<cv::DMatch>> matches;
    cv::FlannBasedMatcher().knnMatch(from.descriptors, to.descriptors, matches, std::min(16, to.descriptors.rows));
    std::vector<std::tuple<float, Vec3, Vec3>> ranked;
    std::set<std::pair<std::array<int, 3>, std::array<int, 3>>> locations;
    auto bin = [tolerance](const Vec3& p) {
        return std::array{int(std::floor(p[0] / tolerance)), int(std::floor(p[1] / tolerance)),
                          int(std::floor(p[2] / tolerance))};
    };
    for (const auto& m : matches) {
        if (m.size() < 2) continue;
        const auto &a = from.points[m[0].queryIdx], &b = to.points[m[0].trainIdx];
        // Repeated images of the same feature are not competing spatial matches.
        const auto other = std::ranges::find_if(m | std::views::drop(1), [&](const auto& match) {
            const auto& p = to.points[match.trainIdx];
            return std::hypot(p[0] - b[0], p[1] - b[1], p[2] - b[2]) > tolerance;
        });
        if (other == m.end() || m[0].distance >= .8f * other->distance) continue;
        ranked.emplace_back(m[0].distance / other->distance, a, b);
    }
    std::ranges::sort(ranked);
    std::vector<std::pair<Vec3, Vec3>> pairs;
    for (const auto& [quality, a, b] : ranked)
        if (locations.emplace(bin(a), bin(b)).second) pairs.emplace_back(a, b);
    return fit_planar(pairs, tolerance);
}

struct SessionMatch {
    std::size_t from, to;
    Alignment alignment;
};

// Anchor recordings with known transforms, then follow the strongest reliable overlap to every other source.
std::expected<std::vector<Pose>, std::string> place_sources(std::vector<std::optional<Pose>> known,
                                                            std::span<const SessionMatch> matches, float tolerance) {
    if (known.empty()) return std::vector<Pose>{};
    for (const auto& m : matches)
        if (m.from >= known.size() || m.to >= known.size() || m.from == m.to)
            return std::unexpected("invalid recording overlap");
    if (std::ranges::none_of(known, [](const auto& p) { return p.has_value(); })) known[0] = Pose{};
    while (std::ranges::any_of(known, [](const auto& p) { return !p; })) {
        const SessionMatch* best = nullptr;
        for (const auto& m : matches) {
            if (bool(known[m.from]) == bool(known[m.to]) || !m.alignment.reliable(tolerance)) continue;
            if (!best || m.alignment.inliers > best->alignment.inliers ||
                (m.alignment.inliers == best->alignment.inliers && m.alignment.rms < best->alignment.rms))
                best = &m;
        }
        if (!best) return std::unexpected("recordings have no reliable connected alignment");
        const auto& [from, to, a] = *best;
        if (known[to])
            known[from] = *known[to] * a.to_from;
        else
            known[to] = *known[from] * a.to_from.inverse();
    }
    for (const auto& m : matches) {
        if (!m.alignment.reliable(tolerance)) continue;
        const Pose predicted = known[m.to]->inverse() * *known[m.from];
        const auto& a = m.alignment;
        for (auto offset : {Vec3{}, Vec3{a.extent, 0, 0}, Vec3{0, a.extent, 0}}) {
            for (int k = 0; k < 3; ++k) offset[k] += a.centre[k];
            const auto p = predicted * offset, q = a.to_from * offset;
            if (std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) > 2 * tolerance)
                return std::unexpected(
                    std::format("inconsistent alignment between recordings {} and {}", m.from, m.to));
        }
    }
    std::vector<Pose> out;
    for (const auto& p : known) out.push_back(*p);
    return out;
}

// Resolve source frames without assuming an input order or a particular database adapter.
std::expected<std::vector<SessionMatch>, std::string> align_sources(Observations& observations,
                                                                    std::vector<std::optional<Pose>> known,
                                                                    float resolution) {
    auto& sources = observations.sources;
    if (!std::isfinite(resolution) || resolution <= 0) return std::unexpected("invalid alignment resolution");
    if (known.size() != sources.size()) return std::unexpected("each recording needs an optional pose");
    if (std::ranges::all_of(known, [](const auto& pose) { return pose.has_value(); })) {
        for (std::size_t i = 0; i < sources.size(); ++i) sources[i].world_from_source = *known[i];
        return std::vector<SessionMatch>{};
    }
    const float tolerance = 2 * resolution;
    std::vector<Landmarks> sets;
    for (std::size_t i = 0; i < sources.size(); ++i) {
        auto local = sources[i];
        local.world_from_source = {};
        sets.push_back(landmarks(local.views(i), resolution));
    }
    std::vector<SessionMatch> matches;
    for (std::size_t i = 0; i < sources.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            if (known[i] && known[j]) continue;
            const auto a = align(sets[i], sets[j], tolerance);
            matches.push_back({i, j, a});
        }
    auto poses = place_sources(std::move(known), matches, tolerance);
    if (!poses) {
        std::string detail = poses.error();
        for (const auto& [i, j, a] : matches)
            detail += std::format("; {}-{}: {}/{} inliers, {} sites, rms {:.3f} m, competing {}", i, j, a.inliers,
                                  a.matches, a.sites, a.rms, a.competing);
        return std::unexpected(std::move(detail));
    }
    for (std::size_t i = 0; i < sources.size(); ++i) sources[i].world_from_source = (*poses)[i];
    std::erase_if(matches, [tolerance](const auto& m) { return !m.alignment.reliable(tolerance); });
    return matches;
}

}
