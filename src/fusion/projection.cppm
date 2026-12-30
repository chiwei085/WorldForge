export module worldforge.projection;

import std;
import worldforge.observation;

export namespace wf {

namespace detail {

struct DepthSpan {
    float lo = std::numeric_limits<float>::infinity(), hi = 0, safe = std::numeric_limits<float>::infinity();
    bool complete = false;
};

// Conservative min/max queries; a tile intersecting the rectangle may include extra pixels.
class DepthPyramid {
   public:
    DepthPyramid(const View& v, float far, float clear_far, float noise, auto valid) {
        Level base{v.depth.width, v.depth.height, {}};
        base.data.resize(std::size_t(base.w) * base.h);
        for (int y = 0; y < base.h; ++y)
            for (int x = 0; x < base.w; ++x) {
                const float z = v.depth.at(x, y);
                if (valid(z)) {
                    const float d = z <= far ? z : clear_far;
                    base.data[std::size_t(y) * base.w + x] = {d, d, d - 2 * noise * d * d, true};
                }
            }
        const int stride = base.w + 1;
        invalid_.resize(std::size_t(stride) * (base.h + 1));
        for (int y = 0; y < base.h; ++y) {
            std::uint32_t row = 0;
            for (int x = 0; x < base.w; ++x) {
                row += !base.data[std::size_t(y) * base.w + x].complete;
                invalid_[std::size_t(y + 1) * stride + x + 1] = invalid_[std::size_t(y) * stride + x + 1] + row;
            }
        }
        levels_.push_back(std::move(base));
        while (levels_.back().w > 1 || levels_.back().h > 1) {
            const auto& prev = levels_.back();
            Level next{(prev.w + 1) / 2, (prev.h + 1) / 2, {}};
            next.data.resize(std::size_t(next.w) * next.h);
            for (int y = 0; y < next.h; ++y)
                for (int x = 0; x < next.w; ++x) {
                    auto& d = next.data[std::size_t(y) * next.w + x];
                    d.complete = true;
                    for (int j = 0; j < 2; ++j)
                        for (int i = 0; i < 2; ++i) {
                            const int u = 2 * x + i, w = 2 * y + j;
                            if (u < prev.w && w < prev.h) merge(d, prev.data[std::size_t(w) * prev.w + u]);
                        }
                }
            levels_.push_back(std::move(next));
        }
    }

    float farthest() const { return levels_.back().data.empty() ? 0 : levels_.back().data.front().hi; }

    DepthSpan query(int x0, int y0, int x1, int y1) const {
        const int span = std::min(x1 - x0 + 1, y1 - y0 + 1);
        int level = std::min(int(levels_.size()) - 1, int(std::bit_width(unsigned(span))) - 1);
        const auto& l = levels_[level];
        DepthSpan out;
        for (int y = y0 >> level; y <= y1 >> level; ++y)
            for (int x = x0 >> level; x <= x1 >> level; ++x) merge(out, l.data[std::size_t(y) * l.w + x]);
        const int stride = levels_.front().w + 1;
        auto prefix = [&](int x, int y) { return invalid_[std::size_t(y) * stride + x]; };
        out.complete = prefix(x1 + 1, y1 + 1) + prefix(x0, y0) == prefix(x0, y1 + 1) + prefix(x1 + 1, y0);
        return out;
    }

   private:
    struct Level {
        int w, h;
        std::vector<DepthSpan> data;
    };
    static void merge(DepthSpan& a, const DepthSpan& b) {
        a.lo = std::min(a.lo, b.lo), a.hi = std::max(a.hi, b.hi), a.safe = std::min(a.safe, b.safe),
        a.complete &= b.complete;
    }
    std::vector<Level> levels_;
    std::vector<std::uint32_t> invalid_;
};

struct BoxObservation {
    float near_z, far_z;
    DepthSpan depth;
};

struct ProjectedView {
    const View& view;
    Pose camera_from_world;
    DepthPyramid pyramid;

    std::optional<BoxObservation> box(const Vec3& lower, float side) const {
        float z0 = std::numeric_limits<float>::infinity(), z1 = -z0, x0 = z0, x1 = -z0, y0 = z0, y1 = -z0;
        const auto& k = view.intrinsics;
        for (int i = 0; i < 8; ++i) {
            const auto p = camera_from_world * Vec3{lower[0] + (i & 1) * side, lower[1] + (i >> 1 & 1) * side,
                                                    lower[2] + (i >> 2 & 1) * side};
            z0 = std::min(z0, p[2]), z1 = std::max(z1, p[2]);
            if (p[2] <= 0) continue;
            const float x = k.fx * p[0] / p[2] + k.cx, y = k.fy * p[1] / p[2] + k.cy;
            x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
        }
        if (z1 <= 0) return std::nullopt;
        const int w = view.depth.width, h = view.depth.height;
        if (z0 <= 0) x0 = y0 = -.5f, x1 = w - .5f, y1 = h - .5f;
        if (x1 < -.5f || y1 < -.5f || x0 > w - .5f || y0 > h - .5f) return std::nullopt;
        const bool complete = z0 > 0 && x0 >= -.5f && y0 >= -.5f && x1 <= w - .5f && y1 <= h - .5f;
        const int u0 = int(std::clamp(x0 + .5f, 0.f, float(w - 1))), u1 = int(std::clamp(x1 + .5f, 0.f, float(w - 1))),
                  v0 = int(std::clamp(y0 + .5f, 0.f, float(h - 1))), v1 = int(std::clamp(y1 + .5f, 0.f, float(h - 1)));
        auto d = pyramid.query(u0, v0, u1, v1);
        if (d.hi == 0) return std::nullopt;
        d.complete &= complete;
        return BoxObservation{z0, z1, d};
    }
};

}

}
