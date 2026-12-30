module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.octree;

import std;
import worldforge.geometry;
import worldforge.sensor;

export namespace wf {

// Each view contributes at most one probability-weighted vote per voxel centre.
struct Evidence {
    float front = 0;       // views that saw the centre in front of their surface
    float behind = 0;      // views that saw it at or behind their surface, within the band
    float sdf = 0;         // m: weighted median over all views, those seeing past the band counting as +truncation
    float sdf_weight = 0;  // weighted views that had it within the band; 0: none
    float surface = 0;     // weighted views measuring a surface inside the voxel, away from its centre
    float clear = 0;       // weighted views seeing through that surface's location
    float span = 0;        // m: spread of the supporting camera positions
    Vec3 gradient{};       // derivative of the signed distance in world coordinates
    int level = 0;         // leaf edge = 2^level finest voxels
    bool interpolated = false;
};

// Sparse forest of dyadic octrees; roots are keyed by their coordinates in units of the largest cell. Nodes hold
// compact indices, and only measured leaves hold a cell of evidence.
class Octree {
   protected:
    static constexpr int max_level = Lattice::max_level;
    static constexpr std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();
    struct Cell {
        Evidence e;  // sdf and gradient hold weighted sums until read
        std::uint32_t readings = invalid;
        bool fallback = false;
    };
    struct Node {
        std::uint32_t cell = invalid;
        std::uint32_t children = 0;  // eight consecutive nodes; zero denotes a leaf
        bool free_proven = false;
        bool surface_near = false;
        bool active = false;
    };
    struct Location {
        std::uint32_t index;
        Voxel origin;
        int level;
    };

    // Cells are stored apart by node, so threads that keep to their own shards can write without locks. Runs of
    // nodes stay together for locality.
    static constexpr std::size_t shards = 256;
    inline static std::size_t shard(std::uint32_t index) { return index / 1024 % shards; }
    template <class T>
    using Shards = std::array<std::vector<T>, shards>;

    inline static bool measured(const Evidence& e) { return e.front + e.behind + e.surface > 0; }
    inline static Voxel scaled(const Voxel& v, int level) {
        const int n = 1 << level;
        return {v[0] * n, v[1] * n, v[2] * n};
    }
    inline static Voxel root_of(const Voxel& v) { return {v[0] >> max_level, v[1] >> max_level, v[2] >> max_level}; }
    inline static Voxel child_origin(const Voxel& v, int level, int i) {
        const int n = 1 << level;
        return {v[0] + (i & 1) * n, v[1] + (i >> 1 & 1) * n, v[2] + (i >> 2 & 1) * n};
    }
    inline static int child_at(const Voxel& v, int level) {
        return (v[0] >> level & 1) | (v[1] >> level & 1) << 1 | (v[2] >> level & 1) << 2;
    }
    inline std::uint32_t root_node(const Voxel& root) {
        if (nodes_.size() >= invalid - 8) throw std::length_error("adaptive evidence node limit reached");
        auto [it, fresh] = roots_.try_emplace(voxel_key(root), std::uint32_t(nodes_.size()));
        if (fresh) nodes_.emplace_back();
        return it->second;
    }
    inline static std::uint32_t split(std::vector<Node>& nodes, std::uint32_t index) {
        if (!nodes[index].children) {
            if (nodes.size() >= invalid - 8) throw std::length_error("adaptive evidence node limit reached");
            const auto n = std::uint32_t(nodes.size());
            nodes[index].children = n;
            nodes.resize(nodes.size() + 8);
        }
        return nodes[index].children;
    }
    // Adds a root whose tree was built apart, with its root node first.
    void append_tree(const Voxel& root, const std::vector<Node>& tree) {
        if (nodes_.size() + tree.size() >= invalid - 8) throw std::length_error("adaptive evidence node limit reached");
        const auto offset = std::uint32_t(nodes_.size());
        roots_.emplace(voxel_key(root), offset);
        for (auto node : tree) {
            if (node.children) node.children += offset;
            nodes_.push_back(node);
        }
    }
    inline Location locate(const Voxel& v) const {
        const auto root = root_of(v);
        const auto it = roots_.find(voxel_key(root));
        if (it == roots_.end()) return {invalid, v, 0};
        Location loc{it->second, scaled(root, max_level), max_level};
        while (nodes_[loc.index].children) {
            const int child = child_at(v, --loc.level);
            loc.origin = child_origin(loc.origin, loc.level, child);
            loc.index = nodes_[loc.index].children + child;
        }
        return loc;
    }
    inline std::uint32_t ensure(const Voxel& v, int level) {
        auto index = root_node(root_of(v));
        nodes_[index].active = true;
        for (int l = max_level - 1; l >= level; --l) {
            index = split(nodes_, index) + child_at(v, l);
            nodes_[index].active = true;
        }
        return index;
    }
    inline const Cell& read_data(std::uint32_t index) const {
        static const Cell empty;
        const auto at = nodes_[index].cell;
        return at == invalid ? empty : data_[shard(index)][at];
    }
    inline Cell& write_data(std::uint32_t index) {
        auto& at = nodes_[index].cell;
        auto& data = data_[shard(index)];
        if (at == invalid) {
            at = std::uint32_t(data.size());
            data.emplace_back();
        }
        return data[at];
    }

    // Drops unreachable nodes, and all evidence unless it is kept.
    void compact_storage(bool keep_evidence) {
        std::vector<Node> packed;
        Shards<Cell> packed_data;
        auto copy = [&](auto&& self, std::uint32_t old, std::uint32_t fresh) -> void {
            packed[fresh].active = nodes_[old].active;
            if (keep_evidence && measured(read_data(old).e)) {
                auto& data = packed_data[shard(fresh)];
                packed[fresh].cell = std::uint32_t(data.size());
                data.push_back(read_data(old));
                packed[fresh].surface_near = nodes_[old].surface_near;
            }
            if (const auto children = nodes_[old].children) {
                const auto next = std::uint32_t(packed.size());
                packed[fresh].children = next;
                packed.resize(packed.size() + 8);
                for (int i = 0; i < 8; ++i) self(self, children + i, next + i);
            }
        };
        for (auto& [key, index] : roots_) {
            const auto fresh = std::uint32_t(packed.size());
            packed.emplace_back();
            copy(copy, index, fresh);
            index = fresh;
        }
        nodes_.swap(packed);
        data_.swap(packed_data);
    }

    // Traverse dyadic leaves along the original measurement ray. Reuse the common octree path between
    // consecutive leaves; empty roots are traversed at their full extent.
    void walk_leaves(const Lattice& lattice, const Vec3& a, const Vec3& b, auto&& visit) const {
        Voxel v = lattice.voxel_of(a), previous = v, last_root{};
        const auto end = lattice.voxel_of(b);
        const std::array<double, 3> d{double(b[0]) - a[0], double(b[1]) - a[1], double(b[2]) - a[2]};
        const double h = lattice.size();
        std::array<std::uint32_t, max_level + 1> path{};
        Location last{invalid, v, max_level};
        bool first = true;
        double t = 0;
        for (;;) {
            const auto root = root_of(v);
            Location loc{invalid, scaled(root, max_level), max_level};
            if (first || root != last_root) {
                if (const auto it = roots_.find(voxel_key(root)); it != roots_.end()) loc.index = it->second;
                path[max_level] = loc.index;
            } else if (last.index != invalid) {
                const unsigned diff =
                    unsigned(v[0] ^ previous[0]) | unsigned(v[1] ^ previous[1]) | unsigned(v[2] ^ previous[2]);
                loc.level = std::max(last.level, int(std::bit_width(diff)));
                loc.index = path[loc.level];
                const int n = 1 << loc.level;
                loc.origin = {v[0] & -n, v[1] & -n, v[2] & -n};
            }
            if (loc.index != invalid) {
                while (nodes_[loc.index].children) {
                    const int child = child_at(v, --loc.level);
                    loc.origin = child_origin(loc.origin, loc.level, child);
                    loc.index = nodes_[loc.index].children + child;
                    path[loc.level] = loc.index;
                }
                visit(loc);
            }
            previous = v, last = loc, last_root = root, first = false;
            const int n = 1 << loc.level;
            if (end[0] >= loc.origin[0] && end[0] < loc.origin[0] + n && end[1] >= loc.origin[1] &&
                end[1] < loc.origin[1] + n && end[2] >= loc.origin[2] && end[2] < loc.origin[2] + n)
                break;
            double exit = std::numeric_limits<double>::infinity();
            int axis = 0;
            for (int i = 0; i < 3; ++i) {
                if (d[i] == 0) continue;
                const double boundary = (loc.origin[i] + (d[i] > 0 ? n : 0)) * h;
                const double next = (boundary - a[i]) / d[i];
                if (next < exit) exit = next, axis = i;
            }
            if (exit > 1) {
                const auto loc_end = locate(end);
                if (loc_end.index != invalid && loc_end.index != loc.index) visit(loc_end);
                break;
            }
            t = std::max(t, exit);
            for (int i = 0; i < 3; ++i) {
                if (i == axis)
                    v[i] = loc.origin[i] + (d[i] > 0 ? n : -1);
                else
                    v[i] = std::clamp(int(std::floor((a[i] + d[i] * t) / h)), loc.origin[i], loc.origin[i] + n - 1);
            }
        }
    }

    boost::unordered_flat_map<std::uint64_t, std::uint32_t> roots_;
    std::vector<Node> nodes_;
    Shards<Cell> data_;
};

}
