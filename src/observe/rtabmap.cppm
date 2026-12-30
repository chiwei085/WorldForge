export module worldforge.rtabmap;

import std;
import worldforge.observation;

export namespace wf::ingest {

struct RtabmapStats {
    int nodes = 0;
    int posed = 0;    // optimized pose available
    int invalid = 0;  // RTAB-Map weight -9: merged or removed
    int unposed = 0;  // valid node without an optimized pose
};

class RtabmapDb {
   public:
    static std::expected<RtabmapDb, std::string> open(const std::filesystem::path& db);

    RtabmapDb(RtabmapDb&&) noexcept;
    RtabmapDb& operator=(RtabmapDb&&) noexcept;
    ~RtabmapDb();

    const RtabmapStats& stats() const;

    // Lazy, in node-id order; throws std::runtime_error for unsupported data. Skipped nodes are not decoded.
    std::generator<View> views(int every = 1) const;
    // Calibration and poses only; does not decompress RGB or depth.
    std::generator<View> camera_views() const;

   private:
    struct Impl;
    explicit RtabmapDb(std::unique_ptr<Impl>);
    std::unique_ptr<Impl> impl_;
};

}
