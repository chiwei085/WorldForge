// RTAB-Map input backend: reads a rtabmap.db through rtabmap's own library (corelib).
// Interface is rtabmap-free; the library is confined to the implementation unit.
export module worldforge.ingest.rtabmap;

import std;
import worldforge.observation;

export namespace wf::ingest {

struct RtabmapStats {
    int nodes = 0;    // all nodes in the database
    int posed = 0;    // nodes with an optimized pose: the ones views() yields
    int invalid = 0;  // weight -9: merged/removed by rtabmap, no place in the graph
    int unposed = 0;  // valid nodes without an optimized pose (e.g. map not optimized at close)
};

class RtabmapDb {
public:
    static std::expected<RtabmapDb, std::string> open(const std::filesystem::path& db);

    RtabmapDb(RtabmapDb&&) noexcept;
    RtabmapDb& operator=(RtabmapDb&&) noexcept;
    ~RtabmapDb();

    const RtabmapStats& stats() const;

    // Every camera view of every posed node, in node id order, decoded on demand.
    // Throws std::runtime_error for data this backend does not support yet (e.g. stereo).
    std::generator<View> views() const;

private:
    struct Impl;
    explicit RtabmapDb(std::unique_ptr<Impl>);
    std::unique_ptr<Impl> impl_;
};

}  // namespace wf::ingest
