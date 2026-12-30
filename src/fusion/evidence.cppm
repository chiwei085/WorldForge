module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.evidence;

import std;
import worldforge.observation;
export import worldforge.sensor;
import worldforge.projection;
import worldforge.parallel;
export import worldforge.octree;

export namespace wf {

enum class Occupancy { unknown, free, occupied };

// Free, occupied and unknown space with signed distances, fused from depth views.
class EvidenceField : public SensorModel, private Octree {
   public:
    using SensorModel::max_level;
    using SensorModel::SensorModel;

    // Integrates a complete replayable observation set into an empty field; returns the camera positions.
    // `views` is called four times and must yield the same views in the same order.
    std::vector<Vec3> fuse(const std::function<std::generator<View>()>& views) {
        if (view_ || !roots_.empty()) throw std::invalid_argument("fusion requires an empty evidence field");
        auto cameras = allocate(views);
        integrate(views);
        estimate();
        refine(views);
        compact_evidence();
        return cameras;
    }

    Evidence evidence(const Voxel& v) const {
        const auto loc = locate(v);
        return loc.index == invalid ? Evidence{} : interpolate(read(read_data(loc.index), loc.level), loc.origin, v);
    }
    int level_at(const Voxel& v) const {
        const auto loc = locate(v);
        return loc.index == invalid || !measured(read_data(loc.index).e) ? 0 : loc.level;
    }
    int resolution_level_at(const Vec3& p) const {
        const auto v = voxel_of(p);
        const auto loc = locate(v);
        if (loc.index != invalid && measured(read_data(loc.index).e)) return std::min(loc.level, max_surface_level);
        int level = max_surface_level + 1;
        for (int i = 0; i < 3; ++i)
            for (int sign : {-1, 1}) {
                auto next = v;
                next[i] += sign;
                const auto neighbour = locate(next);
                if (neighbour.index != invalid && measured(read_data(neighbour.index).e))
                    level = std::min(level, std::min(neighbour.level, max_surface_level));
            }
        return level <= max_surface_level ? level : 0;
    }
    int precision_level_at(const Vec3& p) const {
        const auto loc = locate(voxel_of(p));
        if (loc.index != invalid && read_data(loc.index).e.interpolated) return 0;
        return resolution_level_at(p);
    }
    float precision_at(const Vec3& p) const { return size(precision_level_at(p)); }
    bool surface_supported(const Evidence& e) const {
        return e.surface >= 1 && e.surface > e.clear && e.span >= size(e.level);
    }
    Occupancy state(const Evidence& e) const {
        if (surface_supported(e)) return Occupancy::occupied;
        if (e.front + e.behind < .5f) return Occupancy::unknown;
        return e.sdf_weight == 0 || e.sdf > 0 ? Occupancy::free : Occupancy::occupied;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }
    std::optional<float> distance(const Evidence& e) const {
        // shortcut: an off-centre surface occupies its leaf; use a finer target to represent its exact extent.
        if (surface_supported(e)) return -size(e.level) / 2;
        if (e.sdf_weight > 0) return e.sdf;
        if (state(e) == Occupancy::free) return truncation(e.level);
        return std::nullopt;
    }
    std::optional<float> distance(const Voxel& v) const { return distance(evidence(v)); }

    std::size_t observed() const { return observed_; }
    std::size_t supported_surfaces() const { return supported_; }
    int views() const { return view_; }

    // Cache only finished evidence, in a checked leaf representation independent of node layout.
    void save(std::ostream& out) const {
        auto write = [&](const auto& value) { out.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
        write(view_);
        write(std::uint64_t(observed_));
        for (const auto& [v, e] : cells()) {
            const auto loc = locate(v);
            const auto& raw = read_data(loc.index).e;
            write(v);
            write(std::int32_t(e.level));
            write(std::array<float, 10>{raw.front, raw.behind, raw.sdf, raw.sdf_weight, raw.surface, raw.clear,
                                        raw.span, raw.gradient[0], raw.gradient[1], raw.gradient[2]});
            write(std::uint8_t(raw.interpolated));
        }
        if (!out) throw std::runtime_error("cannot write fusion cache");
    }

    static EvidenceField restore(EvidenceParams p, std::istream& in, std::uint64_t bytes) {
        EvidenceField f(p);
        auto read = [&](auto& value) {
            if (!in.read(reinterpret_cast<char*>(&value), sizeof(value)))
                throw std::runtime_error("truncated fusion cache");
        };
        std::uint64_t count;
        read(f.view_);
        read(count);
        constexpr auto record_size = sizeof(Voxel) + sizeof(std::int32_t) + sizeof(std::array<float, 10>) + 1;
        if (f.view_ < 0 || count > bytes / record_size) throw std::runtime_error("invalid fusion cache size");
        for (std::uint64_t i = 0; i < count; ++i) {
            Voxel v;
            std::int32_t level;
            std::array<float, 10> raw;
            std::uint8_t interpolated;
            read(v);
            read(level);
            read(raw);
            read(interpolated);
            if (level < 0 || level > max_level || interpolated > 1 ||
                !std::ranges::all_of(raw, [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("invalid fusion cache cell");
            for (int x : v)
                if (x < -(1 << 25) || x >= (1 << 25) || x % (1 << level))
                    throw std::runtime_error("invalid fusion cache coordinate");
            const auto old = f.locate(v);
            if (old.index != invalid && (old.level < level || measured(f.read_data(old.index).e)))
                throw std::runtime_error("overlapping fusion cache cells");
            const auto index = f.ensure(v, level);
            auto& e = f.write_data(index).e;
            e = {raw[0], raw[1],
                 raw[2], raw[3],
                 raw[4], raw[5],
                 raw[6], {raw[7], raw[8], raw[9]},
                 level,  bool(interpolated)};
            if (!measured(e)) throw std::runtime_error("unmeasured fusion cache cell");
            f.supported_ += e.surface > 0;
            ++f.observed_;
        }
        return f;
    }

    // Actual observed leaves, identified by their finest-grid origin and evidence level.
    std::generator<std::tuple<Voxel, Evidence>> cells() const {
        // Stable spatial order keeps downstream meshing independent of cache insertion order.
        std::vector<std::uint64_t> keys;
        keys.reserve(roots_.size());
        for (const auto& [key, index] : roots_) keys.push_back(key);
        std::ranges::sort(keys);
        for (auto key : keys)
            for (const auto& e : leaves(roots_.at(key), scaled(voxel_unkey(key), max_level), max_level)) co_yield e;
    }
    // shortcut: sample the hierarchy on the finest lattice for the existing watertight topology and
    // Marching Cubes algorithms; replace with hierarchical topology/contouring for large fine-grid scenes.
    std::generator<std::tuple<Voxel, Evidence>> samples(bool surface_only = false) const {
        for (const auto& [origin, e] : cells()) {
            if (surface_only && !e.sdf_weight && !surface_supported(e)) continue;
            const int n = 1 << e.level;
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y)
                    for (int z = 0; z < n; ++z) {
                        const Voxel v{origin[0] + x, origin[1] + y, origin[2] + z};
                        co_yield std::tuple{v, interpolate(e, origin, v)};
                    }
        }
    }

   private:
    // Decoding is sequential, so views are read a batch at a time and shared out from there.
    static std::generator<std::vector<View>&> batches(const std::function<std::generator<View>()>& views) {
        std::vector<View> batch;
        for (View&& v : views()) {
            batch.push_back(std::move(v));
            if (batch.size() < max_threads) continue;
            co_yield batch;
            batch.clear();
        }
        if (!batch.empty()) co_yield batch;
    }

    // Plan all leaf sizes before integrating, so recording order cannot change the spatial partition.
    std::vector<Vec3> allocate(const std::function<std::generator<View>()>& views) {
        struct Tree {
            Voxel root;
            std::vector<Node> nodes = std::vector<Node>(1);
            std::vector<std::pair<const detail::ProjectedView*, detail::BoxObservation>> seen;  // in this batch
        };
        std::vector<Tree> trees;
        boost::unordered_flat_map<std::uint64_t, std::size_t> tree_at;
        std::vector<Vec3> cameras;
        std::vector<Voxel> seeds;
        for (const auto& batch : batches(views)) {
            std::vector<std::optional<detail::ProjectedView>> projected(batch.size());
            std::vector<std::vector<std::pair<Voxel, detail::BoxObservation>>> found(batch.size());
            parallel_for(batch.size(), [&](std::size_t i) {
                if (batch[i].depth.empty()) return;
                const auto& p = projected[i].emplace(project(batch[i]));
                if (p.pyramid.farthest() == 0) return projected[i].reset();
                const auto [lo, hi] = root_bounds(p);
                for (int x = lo[0]; x <= hi[0]; ++x)
                    for (int y = lo[1]; y <= hi[1]; ++y)
                        for (int z = lo[2]; z <= hi[2]; ++z) {
                            const auto b = p.box(lower(scaled({x, y, z}, max_level)), size(max_level));
                            if (b && !outside(batch[i], *b)) found[i].push_back({{x, y, z}, *b});
                        }
            });
            std::vector<std::size_t> touched;
            for (std::size_t i = 0; i < batch.size(); ++i) {
                if (!projected[i]) continue;
                for (const auto& [root, b] : found[i]) {
                    const auto [it, fresh] = tree_at.try_emplace(voxel_key(root), trees.size());
                    if (fresh) trees.push_back({root});
                    auto& seen = trees[it->second].seen;
                    if (seen.empty()) touched.push_back(it->second);
                    seen.emplace_back(&*projected[i], b);
                }
                cameras.push_back(batch[i].world_from_camera.translation());
                seed_ray(batch[i], [&](const Voxel& cell) { seeds.push_back(cell); });
            }
            parallel_for(touched.size(), [&](std::size_t i) {
                auto& t = trees[touched[i]];
                for (const auto& [p, b] : t.seen) plan(t.nodes, *p, 0, scaled(t.root, max_level), max_level, b);
                t.seen.clear();
            });
        }
        for (auto& t : trees) {
            append_tree(t.root, t.nodes);
            t.nodes = {};
        }
        for (const auto& cell : seeds) ensure(cell, 0);
        compact_plan();
        return cameras;
    }

    // Signed distances within the band, for the cells that have any; zero is a bin boundary.
    static constexpr int bins = 8;
    struct Bin {
        float weight = 0, sum = 0;
    };
    Shards<std::array<Bin, bins>> readings_;

    // One view's reading of a leaf.
    struct Reading {
        float off = std::numeric_limits<float>::infinity();  // m2: squared distance of the ray from the centre
        float sd = 0, w = 0;
        Vec3 gradient{};
        int level = 0;
        bool fallback = true;
    };

    // Each view picks its reading of every leaf on its own; each shard then takes the views in their order, so
    // the sums do not depend on the number of threads.
    void integrate(const std::function<std::generator<View>()>& views) {
        for (const auto& batch : batches(views)) {
            std::vector<Shards<std::pair<std::uint32_t, Reading>>> readings(batch.size());
            parallel_for(batch.size(), [&](std::size_t i) {
                if (batch[i].depth.empty()) return;
                for (const auto& [node, r] : read_view(batch[i])) readings[i][shard(node)].emplace_back(node, r);
            });
            parallel_for(shards, [&](std::size_t s) {
                for (const auto& view : readings)
                    for (const auto& [node, r] : view[s]) add(write_data(node), readings_[s], r);
            });
            view_ += int(batch.size());
        }
        for (const auto& data : data_) observed_ += data.size();
    }

    // Keep one ray per leaf; the nearest to its centre best represents it.
    std::vector<std::pair<std::uint32_t, Reading>> read_view(const View& v) const {
        struct Seen {
            Reading reading;
            std::optional<bool> clear;  // whether the view sees all of a coarse leaf free
        };
        boost::unordered_flat_map<std::uint32_t, Seen> seen;
        const auto p = project(v);
        const auto eye = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        const float n = noise(v), nyquist = size() * std::min(k.fx, k.fy) / 2;
        for (int y = 0; y < v.depth.height; ++y)
            for (int x = 0; x < v.depth.width; ++x) {
                const float z = v.depth.at(x, y);
                if (!valid_depth(v, z)) continue;
                const int stride = int(std::min(nyquist / z, float(std::max(v.depth.width, v.depth.height) + 1)));
                if (stride > 1 && (x % stride || y % stride)) continue;
                const bool trusted = z <= max_range(v);
                const int native = measurement_level(v, trusted ? z : max_range(v, 0));
                const float far = trusted ? max_range(v, native) : max_range(v, 0);
                const bool surface = trusted && z <= far;
                const float zc = surface ? z : far;
                const auto endpoint = v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc};
                Vec3 dir{endpoint[0] - eye[0], endpoint[1] - eye[1], endpoint[2] - eye[2]};
                const float len = std::hypot(dir[0], dir[1], dir[2]);
                if (!(len > 0)) continue;
                for (float& d : dir) d /= len;
                const float reach = surface ? len + truncation(native) : len;
                std::optional<Vec3> gradient;
                std::array<float, max_level + 1> weights;
                for (int l = 0; l <= max_level; ++l) weights[l] = weight(zc, n, std::max(l, native));
                walk_leaves(
                    *this, eye, Vec3{eye[0] + dir[0] * reach, eye[1] + dir[1] * reach, eye[2] + dir[2] * reach},
                    [&](const Location& loc) {
                        if (loc.index == invalid || (!nodes_[loc.index].active && loc.level)) return;
                        const Vec3 c = center(loc.origin, loc.level), d{c[0] - eye[0], c[1] - eye[1], c[2] - eye[2]};
                        const float along = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
                        const float tau = truncation(loc.level), delta = len - along;
                        if (surface && native > loc.level &&
                            delta < -tau - std::numbers::sqrt3_v<float> * size(loc.level) / 2)
                            return;
                        const float sd = surface ? std::clamp(delta, -tau, tau) : tau;
                        const bool fallback =
                            native > loc.level && !(delta > tau + 2 * n * zc * zc &&
                                                    footprint_level(v, std::max(0.f, along * zc / len)) <= loc.level);
                        const float off = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along;
                        const float w = weights[loc.level];
                        if (!(w > 0)) return;
                        auto& [best, clear] = seen[loc.index];
                        if (fallback == best.fallback ? off >= best.off : fallback) return;
                        if (loc.level && sd >= tau) {
                            if (!clear) {
                                const auto b = p.box(lower(loc.origin), size(loc.level));
                                clear = b && b->depth.complete;
                            }
                            if (!*clear) return;
                        }
                        if (loc.level && surface && sd < tau && !gradient)
                            gradient = depth_gradient(v, x, y, z, native, len / zc);
                        best = {off, sd, w, loc.level && gradient ? *gradient : Vec3{}, loc.level, fallback};
                    });
            }
        std::vector<std::pair<std::uint32_t, Reading>> out;
        out.reserve(seen.size());
        for (const auto& [node, s] : seen)
            if (s.reading.w > 0) out.emplace_back(node, s.reading);
        return out;
    }

    // How far a reading at depth z may lie from a surface in a cell of size s and still be a reading of it.
    static float tolerance(float noise, float z, float s) { return std::clamp(2 * noise * z * z, s / 4, s / 2); }

    // Whether the fused surface already passes within tol of a reading. Noise carries readings of a wall into the
    // voxel before it; those are no evidence of a second surface there.
    bool explained(const Vec3& p, float tol) const {
        const Voxel v = voxel_of({p[0] - size() / 2, p[1] - size() / 2, p[2] - size() / 2});
        const Vec3 low = center(v);
        float sum = 0;  // trilinear between the voxel centres, where Marching Cubes places the surface
        for (int corner = 0; corner < 8; ++corner) {
            Voxel u = v;
            float w = 1;
            for (int k = 0; k < 3; ++k) {
                const float t = (p[k] - low[k]) / size();
                const bool up = corner >> k & 1;
                u[k] += up;
                w *= up ? t : 1 - t;
            }
            const auto d = distance(u);
            if (!d) return false;
            sum += w * *d;
        }
        return std::abs(sum) <= tol;
    }

    // Test measured surface locations inside voxels whose centres are free or unknown. Replay the views to
    // count both support and contradiction at the same location, including views recorded before it.
    void refine(const std::function<std::generator<View>()>& views) {
        struct Candidate {
            Vec3 point{}, mean_eye{};
            float offset = std::numeric_limits<float>::infinity();
            float support = 0, clear = 0, variance = 0;
            int level = 0;
        };
        using Proposals = boost::unordered_flat_map<std::uint64_t, Candidate>;  // by half-voxel cell
        // The best point does not depend on the order they are compared in.
        auto propose = [](Proposals& to, std::uint64_t key, const Candidate& c) {
            auto& best = to[key];
            if (std::tie(c.offset, c.point) < std::tie(best.offset, best.point)) best = c;
        };
        auto read_view = [&](const View& v) {
            Proposals out;
            const float n = noise(v);
            for (int y = 0; y < v.depth.height; ++y)
                for (int x = 0; x < v.depth.width; ++x) {
                    const float z = v.depth.at(x, y);
                    if (!valid_depth(v, z) || z > max_range(v)) continue;
                    const Vec3 p = *v.point(x, y);
                    const auto loc = locate(voxel_of(p));
                    if (loc.index == invalid) continue;
                    std::atomic_ref(nodes_[loc.index].surface_near).store(true, std::memory_order_relaxed);
                    const float s = size(loc.level), half = s / 2;
                    if (n * z * z > half || measurement_level(v, z) > loc.level) continue;
                    const auto e = read(read_data(loc.index), loc.level);
                    if (state(e) == Occupancy::occupied || (e.sdf_weight > 0 && e.sdf <= half)) continue;
                    if (explained(p, tolerance(n, z, s))) continue;
                    const auto centre = center(loc.origin, loc.level);
                    const int stride = 1 << loc.level;
                    Voxel sub{};
                    Vec3 middle{};
                    for (int k = 0; k < 3; ++k) {
                        const bool upper = p[k] >= centre[k];
                        sub[k] = 2 * loc.origin[k] + (upper ? stride : 0);
                        middle[k] = centre[k] + (upper ? s / 4 : -s / 4);
                    }
                    const float off = std::hypot(p[0] - middle[0], p[1] - middle[1], p[2] - middle[2]);
                    Candidate c;
                    c.point = p, c.offset = off, c.level = loc.level;
                    propose(out, voxel_key(sub), c);
                }
            return out;
        };
        Proposals proposed;
        for (const auto& batch : batches(views)) {
            std::vector<Proposals> found(batch.size());
            parallel_for(batch.size(), [&](std::size_t i) { found[i] = read_view(batch[i]); });
            for (const auto& view : found)
                for (const auto& [key, c] : view) propose(proposed, key, c);
        }
        if (proposed.empty()) return;
        // Grouped by root, so a view skips whole roots outside its frustum.
        std::vector<std::pair<std::uint64_t, Candidate>> candidates;
        candidates.reserve(proposed.size());
        for (const auto& [key, c] : proposed) candidates.emplace_back(voxel_key(root_of(voxel_of(c.point))), c);
        proposed = {};
        std::ranges::sort(candidates, {}, [](const auto& c) { return std::tie(c.first, c.second.point); });
        auto vote = [&](const View& v, std::span<std::pair<std::uint64_t, Candidate>> group) {
            if (v.depth.empty()) return;
            const auto camera_from_world = v.world_from_camera.inverse();
            const auto eye = v.world_from_camera.translation();
            const auto& k = v.intrinsics;
            const float n = noise(v);
            std::array<float, max_level + 1> ranges;
            for (int l = 0; l <= max_level; ++l) ranges[l] = std::min(max_range(v, l), std::sqrt(size(l) / 2 / n));
            const float right = v.depth.width - .5f, bottom = v.depth.height - .5f;
            // Inward normals of the image's side planes, through the optical centre.
            const std::array<Vec3, 4> sides{
                {{k.fx, 0, k.cx + .5f}, {-k.fx, 0, right - k.cx}, {0, k.fy, k.cy + .5f}, {0, -k.fy, bottom - k.cy}}};
            const float radius = std::numbers::sqrt3_v<float> * size(max_level) / 2;
            const auto middle =
                camera_from_world * center(scaled(voxel_unkey(group.front().first), max_level), max_level);
            if (middle[2] <= -radius || middle[2] >= ranges[max_level] + radius ||
                std::ranges::any_of(sides, [&](const Vec3& n) { return dot(n, middle) <= -radius * norm(n); }))
                return;
            for (auto& [root, c] : group) {
                const auto p = camera_from_world * c.point;
                const float s = size(c.level), half = s / 2;
                const float far = ranges[c.level];
                if (p[2] <= 0 || p[2] > far || measurement_level(v, p[2]) > c.level) continue;
                const float u = k.fx * p[0] / p[2] + k.cx, w = k.fy * p[1] / p[2] + k.cy;
                if (u <= -.5f || w <= -.5f || u >= right || w >= bottom) continue;
                const int x = int(std::lround(u)), y = int(std::lround(w));
                if (std::hypot((x - u) * p[2] / k.fx, (y - w) * p[2] / k.fy) > half) continue;
                const float z = v.depth.at(x, y);
                if (!valid_depth(v, z)) continue;
                const float delta = z - p[2], tol = tolerance(n, p[2], s);
                const float confidence = weight(p[2], n, c.level);
                if (delta > tol)
                    c.clear += confidence;
                else if (std::abs(delta) <= tol && z <= far && !explained(*v.point(x, y), tol)) {
                    const float total = c.support + confidence;
                    // Weighted spatial variance discounts repeated measurements from the same location.
                    for (int k = 0; k < 3; ++k) {
                        const float delta = eye[k] - c.mean_eye[k];
                        c.variance += confidence * c.support / total * delta * delta;
                        c.mean_eye[k] += delta * confidence / total;
                    }
                    c.support = total;
                }
            }
        };
        std::vector<std::span<std::pair<std::uint64_t, Candidate>>> groups;
        for (auto group :
             candidates | std::views::chunk_by([](const auto& a, const auto& b) { return a.first == b.first; }))
            groups.emplace_back(group);
        for (const auto& batch : batches(views))
            parallel_for(groups.size(), [&](std::size_t i) {
                for (const View& v : batch) vote(v, groups[i]);
            });
        for (const auto& [key, c] : candidates) {
            if (c.support < 1 || c.support <= c.clear) continue;
            const float span = 2 * std::sqrt(c.variance / c.support);
            if (span < size(c.level)) continue;
            const auto index = ensure(voxel_of(c.point), c.level);
            auto& e = write_data(index).e;
            if (c.support - c.clear <= e.surface - e.clear) continue;
            if (e.surface == 0) {
                ++supported_;
                if (!measured(e)) ++observed_;
            }
            e.surface = c.support, e.clear = c.clear, e.span = span;
        }
    }

    // Coarsen only where the complete finest-grid classification and signed distances remain valid.
    void compact_evidence() {
        for (const auto& [key, index] : roots_) merge_evidence(index, scaled(voxel_unkey(key), max_level), max_level);
        std::vector<std::uint64_t> empty_roots;
        for (const auto& [key, index] : roots_)
            if (!prune_unmeasured(index)) empty_roots.push_back(key);
        for (auto key : empty_roots) roots_.erase(key);
        compact_storage(true);
    }

    static Evidence read(const Cell& c, int level) {
        Evidence e = c.e;
        e.level = level;
        if (e.sdf_weight > 0) {
            e.sdf /= e.sdf_weight;
            for (auto& g : e.gradient) g /= e.sdf_weight;
        }
        return e;
    }
    detail::ProjectedView project(const View& v) const {
        return {v, v.world_from_camera.inverse(),
                detail::DepthPyramid(v, max_range(v), max_range(v, 0), noise(v),
                                     [&](float z) { return valid_depth(v, z); })};
    }
    std::pair<Voxel, Voxel> root_bounds(const detail::ProjectedView& p) const {
        const auto& v = p.view;
        const auto& k = v.intrinsics;
        const float far = p.pyramid.farthest() + truncation(max_surface_level);
        Vec3 a = v.world_from_camera.translation(), b = a;
        for (float x : {-.5f, v.depth.width - .5f})
            for (float y : {-.5f, v.depth.height - .5f}) {
                const auto q = v.world_from_camera * Vec3{(x - k.cx) * far / k.fx, (y - k.cy) * far / k.fy, far};
                for (int i = 0; i < 3; ++i) a[i] = std::min(a[i], q[i]), b[i] = std::max(b[i], q[i]);
            }
        return {root_of(voxel_of(a)), root_of(voxel_of(b))};
    }
    bool outside(const View& v, const detail::BoxObservation& b) const {
        return b.near_z > b.depth.hi + truncation(measurement_level(v, b.depth.hi));
    }
    bool fully_free(const View& v, const detail::BoxObservation& b) const {
        return b.depth.complete && b.far_z + truncation(measurement_level(v, b.depth.lo)) < b.depth.safe;
    }
    void plan(std::vector<Node>& nodes, const detail::ProjectedView& p, std::uint32_t index, const Voxel& origin,
              int level, const detail::BoxObservation& b) {
        nodes[index].active = true;
        if (fully_free(p.view, b)) {
            nodes[index].free_proven = true;
            return;
        }
        const bool near = b.far_z >= b.depth.lo - truncation(measurement_level(p.view, b.depth.lo));
        if (nodes[index].free_proven && !near) return;
        int desired = measurement_level(p.view, b.depth.lo);
        if (!b.depth.complete || b.depth.hi - b.depth.lo > size(level) + 2 * noise(p.view) * b.depth.hi * b.depth.hi)
            desired = std::min(desired, footprint_level(p.view, std::max(size(), b.near_z)));
        if (level <= desired) {
            nodes[index].surface_near |= near;
            return;
        }
        const auto first = split(nodes, index);
        for (int i = 0; i < 8; ++i) {
            const auto o = child_origin(origin, level - 1, i);
            const auto child = p.box(lower(o), size(level - 1));
            if (child && !outside(p.view, *child)) plan(nodes, p, first + i, o, level - 1, *child);
        }
    }

    // A complete free-space observation resolves partial visibility from other views, unless a surface
    // somewhere below the node calls for detail. Prune before any measurements are integrated.
    bool prune(std::uint32_t index, bool inherited_free = false) {
        auto& node = nodes_[index];
        const bool free = inherited_free || node.free_proven;
        bool surface = node.surface_near;
        if (node.children)
            for (int i = 0; i < 8; ++i) surface |= prune(node.children + i, free);
        if (free && !surface) node.children = 0;
        return surface;
    }
    void compact_plan() {
        for (const auto& [key, index] : roots_) prune(index);
        compact_storage(false);
    }
    bool prune_unmeasured(std::uint32_t index) {
        auto& node = nodes_[index];
        bool any = measured(read_data(index).e);
        if (node.children)
            for (int i = 0; i < 8; ++i) any |= prune_unmeasured(node.children + i);
        if (!any) node.children = 0;
        node.active = any;
        return any;
    }
    void merge_evidence(std::uint32_t index, const Voxel& origin, int level) {
        const auto first = nodes_[index].children;
        if (!first) return;
        bool leaf_children = true, all_free = true, plane = level <= max_surface_level, surface = false;
        std::array<Evidence, 8> children;
        for (int i = 0; i < 8; ++i) {
            merge_evidence(first + i, child_origin(origin, level - 1, i), level - 1);
            const auto& child = nodes_[first + i];
            leaf_children &= !child.children;
            surface |= child.surface_near;
            auto& e = children[i];
            e = read(read_data(first + i), level - 1);
            const auto occupancy = state(e);
            all_free &= occupancy == Occupancy::free && e.sdf_weight == 0 && e.surface == 0;
            plane &= e.sdf_weight > 0 && e.surface == 0 && occupancy != Occupancy::unknown &&
                     (occupancy == Occupancy::occupied) == (e.sdf <= 0);
        }
        auto& node = nodes_[index];
        node.surface_near |= surface;
        if (!leaf_children) return;
        Evidence parent;
        parent.level = level;
        if (all_free && !node.surface_near) {
            // The entire parent is confirmed free; retain the weakest child confidence.
            parent.front = std::numeric_limits<float>::infinity();
            for (const auto& e : children) parent.front = std::min(parent.front, e.front);
        } else if (plane) {
            for (int i = 0; i < 8; ++i) {
                const auto& e = children[i];
                parent.front += e.front / 8, parent.behind += e.behind / 8;
                parent.sdf += e.sdf / 8, parent.sdf_weight += e.sdf_weight / 8;
                for (int k = 0; k < 3; ++k) parent.gradient[k] += (i >> k & 1 ? 1 : -1) * e.sdf / (4 * size(level - 1));
            }
            parent.interpolated = true;
            // Affine SDF restriction. Preserve all finest sample signs and bound their residual.
            const int n = 1 << (level - 1);
            for (int i = 0; i < 8; ++i) {
                const auto o = child_origin(origin, level - 1, i);
                for (int x = 0; x < n; ++x)
                    for (int y = 0; y < n; ++y)
                        for (int z = 0; z < n; ++z) {
                            const Voxel v{o[0] + x, o[1] + y, o[2] + z};
                            const auto a = interpolate(children[i], o, v), b = interpolate(parent, origin, v);
                            if (state(a) != state(b) || std::abs(a.sdf - b.sdf) > size() / 4) return;
                        }
            }
            parent.sdf *= parent.sdf_weight;
            for (auto& g : parent.gradient) g *= parent.sdf_weight;
        } else
            return;
        node.children = 0;
        write_data(index).e = parent;
        observed_ -= 7;
    }

    Vec3 depth_gradient(const View& v, int x, int y, float z, int native, float ray_length) const {
        const float threshold = 2 * std::max(size(native), noise(v) * z * z);
        auto slope = [&](int dx, int dy) {
            float sum = 0;
            int count = 0;
            for (int sign : {-1, 1}) {
                const int a = x + dx * sign, b = y + dy * sign;
                if (a < 0 || b < 0 || a >= v.depth.width || b >= v.depth.height) continue;
                const float d = v.depth.at(a, b);
                if (!valid_depth(v, d) || std::abs(d - z) > threshold) continue;
                sum += sign * (d - z), ++count;
            }
            return count ? sum / count : 0.f;
        };
        const auto& k = v.intrinsics;
        const float du = slope(1, 0), dv = slope(0, 1);
        const Vec3 g{ray_length * du * k.fx / z, ray_length * dv * k.fy / z,
                     -ray_length * (1 + (du * (x - k.cx) + dv * (y - k.cy)) / z)};
        Vec3 world{};
        const auto& R = v.world_from_camera.m;
        for (int i = 0; i < 3; ++i) world[i] = R[4 * i] * g[0] + R[4 * i + 1] * g[1] + R[4 * i + 2] * g[2];
        return world;
    }

    Evidence interpolate(Evidence e, const Voxel& origin, const Voxel& sample) const {
        if (!e.level || !e.sdf_weight || surface_supported(e) || state(e) == Occupancy::unknown) return e;
        const bool occupied = state(e) == Occupancy::occupied;
        if (occupied != (e.sdf <= 0)) return e;
        const auto a = center(origin, e.level), b = center(sample);
        for (int i = 0; i < 3; ++i) e.sdf += e.gradient[i] * (b[i] - a[i]);
        e.sdf = std::clamp(e.sdf, -truncation(e.level), truncation(e.level));
        e.interpolated = true;
        return e;
    }
    std::generator<std::tuple<Voxel, Evidence>> leaves(std::uint32_t index, Voxel origin, int level) const {
        if (const auto first = nodes_[index].children) {
            for (int i = 0; i < 8; ++i)
                for (const auto& e : leaves(first + i, child_origin(origin, level - 1, i), level - 1)) co_yield e;
        } else if (measured(read_data(index).e))
            co_yield std::tuple{origin, read(read_data(index), level)};
    }
    // Connect the optical centre to projectively measured cells using an actual free ray.
    void seed_ray(const View& v, auto visit) const {
        const auto eye = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        float best = std::numeric_limits<float>::infinity();
        Vec3 point = eye;
        const int cx = int(std::clamp(k.cx, 0.f, float(v.depth.width - 1))),
                  cy = int(std::clamp(k.cy, 0.f, float(v.depth.height - 1)));
        if (valid_depth(v, v.depth.at(cx, cy)))
            point = *v.point(cx, cy);
        else
            for (int y = 0; y < v.depth.height; ++y)
                for (int x = 0; x < v.depth.width; ++x) {
                    const float off = (x - k.cx) * (x - k.cx) + (y - k.cy) * (y - k.cy);
                    if (off >= best || !valid_depth(v, v.depth.at(x, y))) continue;
                    best = off;
                    point = *v.point(x, y);
                }
        const Vec3 d{point[0] - eye[0], point[1] - eye[1], point[2] - eye[2]};
        const float len = std::hypot(d[0], d[1], d[2]);
        const float t = len > 0 ? std::clamp((len - truncation()) / len, 0.f, 4 * size() / len) : 0;
        walk(eye, Vec3{eye[0] + t * d[0], eye[1] + t * d[1], eye[2] + t * d[2]}, visit);
    }

    // Coarse readings of a fine leaf only count until a compatible one arrives.
    void add(Cell& c, std::vector<std::array<Bin, bins>>& readings, const Reading& r) const {
        if (measured(c.e) && c.fallback != r.fallback) {
            if (r.fallback) return;
            c.e = {};
            if (c.readings != invalid) readings[c.readings] = {};
        }
        c.fallback = r.fallback;
        const float tau = truncation(r.level);
        (r.sd > 0 ? c.e.front : c.e.behind) += r.w;
        if (r.sd >= tau) return;
        if (c.readings == invalid) {
            c.readings = std::uint32_t(readings.size());
            readings.emplace_back();
        }
        auto& bin = readings[c.readings][std::clamp(int((r.sd / tau + 1) * bins / 2), 0, bins - 1)];
        bin.weight += r.w, bin.sum += r.w * r.sd;
        c.e.sdf_weight += r.w;
        for (int k = 0; k < 3; ++k) c.e.gradient[k] += r.w * r.gradient[k];
    }

    // The weighted median is the distance that minimises the views' weighted absolute error. Occupancy is its
    // sign, so a surface exists exactly where it can be placed. A mean would let a few views that saw past the
    // band, or readings that overshot, move or erase it.
    void estimate() {
        for (const auto& [key, root] : roots_) estimate(root, max_level);
        readings_ = {};
    }
    void estimate(std::uint32_t index, int level) {
        if (const auto first = nodes_[index].children) {
            for (int i = 0; i < 8; ++i) estimate(first + i, level - 1);
            return;
        }
        if (nodes_[index].cell == invalid) return;
        auto& c = write_data(index);
        const float total = c.e.front + c.e.behind;
        float median = truncation(level), below = 0;
        if (c.readings != invalid)
            for (int i = 0; i < bins; ++i) {
                const auto& bin = readings_[shard(index)][c.readings][i];
                below += bin.weight;
                if (below < total / 2 || !(bin.weight > 0)) continue;
                median = bin.sum / bin.weight;
                break;
            }
        c.e.sdf = median * c.e.sdf_weight;
    }

    std::size_t supported_ = 0;
    std::size_t observed_ = 0;
    int view_ = 0;
};

// Assumes one horizontal floor below every camera; ramps and multiple levels are unsupported.
// Returns the lowest peak in open surface (occupied, free above) per layer that has at least half as much as the
// highest, or nullopt without any. The highest may be a table's or a sofa's; reflections below a floor spread thinly
// over many layers.
// shortcut: half is a peak's usual width, not derived; weigh the views if less floor than that is seen.
std::optional<int> floor_layer(const EvidenceField& f, std::span<const Vec3> cameras) {
    if (cameras.empty()) return std::nullopt;
    const int lo = f.voxel_of(*std::ranges::min_element(cameras, {}, [](const Vec3& c) { return c[2]; }))[2];
    std::map<int, std::size_t> layers;
    for (auto [v, e] : f.samples(true))
        if (v[2] < lo && f.state(e) == Occupancy::occupied && f.state(Voxel{v[0], v[1], v[2] + 1}) == Occupancy::free)
            ++layers[v[2]];
    if (layers.empty()) return std::nullopt;
    const auto most = std::ranges::max(layers | std::views::values);
    auto peak = std::ranges::find_if(layers, [&](const auto& l) { return 2 * l.second >= most; });
    for (auto next = std::next(peak); next != layers.end() && next->second > peak->second; ++next) peak = next;
    return peak->first;
}

}
