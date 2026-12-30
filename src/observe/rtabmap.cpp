module;
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Transform.h>
#include <rtabmap/utilite/ULogger.h>
#include <opencv2/core.hpp>

module worldforge.rtabmap;

import std;
import worldforge.observation;

namespace wf::ingest {

struct RtabmapDb::Impl {
    std::unique_ptr<rtabmap::DBDriver> db{rtabmap::DBDriver::create()};
    std::vector<std::tuple<int, rtabmap::Transform>> poses;  // optimized, node-id order, map frame
    RtabmapStats stats;
    ~Impl() { db->closeConnection(false); }
};

namespace {

Pose to_pose(const rtabmap::Transform& t) {
    Pose p;
    std::copy_n(t.data(), 12, p.m.begin());
    return p;
}

template <class T>
Image<T> to_image(const cv::Mat& m) {
    Image<T> img{m.cols, m.rows, m.channels(), {}};
    img.pixels.resize(m.total() * m.channels());
    cv::Mat dst(m.rows, m.cols, m.type(), img.pixels.data());
    m.copyTo(dst);  // m may be a non-contiguous ROI
    return img;
}

Image<float> depth_metres(const cv::Mat& d) {
    cv::Mat m;
    if (d.type() == CV_16UC1) {  // millimetres; 0 and 65535 (saturation) both mean "no reading"
        d.convertTo(m, CV_32F, 0.001);
        m.setTo(0.f, d == std::numeric_limits<std::uint16_t>::max());
    } else if (d.type() == CV_32FC1)
        m = d;
    else
        throw std::runtime_error(std::format("unsupported depth type {}", d.type()));
    auto img = to_image<float>(m);
    for (float& z : img.pixels)
        if (!std::isfinite(z) || z < 0) z = 0;
    return img;
}

}

std::expected<RtabmapDb, std::string> RtabmapDb::open(const std::filesystem::path& path) {
    ULogger::setLevel(ULogger::kError);
    if (!std::filesystem::is_regular_file(path)) return std::unexpected("no such file: " + path.string());
    auto impl = std::make_unique<Impl>();
    if (!impl->db->openConnection(path.string(), false, /*readOnly=*/true))
        return std::unexpected("rtabmap could not open " + path.string());

    {
        auto poses = impl->db->loadOptimizedPoses();
        impl->poses.reserve(poses.size());
        for (auto& [id, pose] : poses) impl->poses.emplace_back(id, std::move(pose));
    }
    std::set<int> ids;
    impl->db->getAllNodeIds(ids);
    auto& s = impl->stats;
    s.nodes = int(ids.size());
    for (int id : ids) {
        if (std::ranges::binary_search(impl->poses, id, {}, [](const auto& pose) { return std::get<0>(pose); })) {
            ++s.posed;
            continue;
        }
        rtabmap::Transform pose, gt;
        int map_id = 0, weight = 0;
        std::string label;
        double stamp = 0;
        std::vector<float> vel;
        rtabmap::GPS gps;
        rtabmap::EnvSensors env;
        impl->db->getNodeInfo(id, pose, map_id, weight, label, stamp, gt, vel, gps, env);
        ++(weight == -9 ? s.invalid : s.unposed);
    }
    return RtabmapDb(std::move(impl));
}

RtabmapDb::RtabmapDb(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
RtabmapDb::RtabmapDb(RtabmapDb&&) noexcept = default;
RtabmapDb& RtabmapDb::operator=(RtabmapDb&&) noexcept = default;
RtabmapDb::~RtabmapDb() = default;

const RtabmapStats& RtabmapDb::stats() const { return impl_->stats; }

std::generator<View> RtabmapDb::camera_views() const {
    for (const auto& [id, node_pose] : impl_->poses) {
        std::vector<rtabmap::CameraModel> models;
        std::vector<rtabmap::StereoCameraModel> stereo;
        if (!impl_->db->getCalibration(id, models, stereo)) continue;
        if (!stereo.empty()) throw std::runtime_error(std::format("node {}: stereo rigs are not supported yet", id));
        for (int i = 0; i < int(models.size()); ++i) {
            const auto& cam = models[i];
            View v;
            v.node_id = id;
            v.camera = i;
            v.world_from_camera = to_pose(node_pose * cam.localTransform());
            v.intrinsics = {float(cam.fx()), float(cam.fy()),  float(cam.cx()),
                            float(cam.cy()), cam.imageWidth(), cam.imageHeight()};
            co_yield v;
        }
    }
}

std::generator<View> RtabmapDb::views(int every) const {
    std::size_t node = 0;
    for (const auto& [id, node_pose] : impl_->poses) {
        if (every > 1) {
            std::vector<rtabmap::CameraModel> calibrated;
            std::vector<rtabmap::StereoCameraModel> stereo;
            impl_->db->getCalibration(id, calibrated, stereo);
            if (stereo.empty() && (calibrated.empty() || node++ % every)) continue;
        }
        rtabmap::SensorData data;
        impl_->db->getNodeData(id, data, /*images=*/true, /*scan=*/false, /*user=*/false, /*occupancy=*/false);
        if (!data.stereoCameraModels().empty())
            throw std::runtime_error(std::format("node {}: stereo rigs are not supported yet", id));
        const auto& models = data.cameraModels();
        if (models.empty()) continue;

        cv::Mat rgb, depth;
        data.uncompressData(&rgb, &depth);
        if (!rgb.empty() && !depth.empty() && rgb.size() != depth.size())
            throw std::runtime_error(
                std::format("node {}: color {}x{} != depth {}x{}", id, rgb.cols, rgb.rows, depth.cols, depth.rows));

        // RTAB-Map stores rig images side by side.
        const int n = int(models.size());
        for (int i = 0; i < n; ++i) {
            const auto& cam = models[i];
            View v;
            v.node_id = id;
            v.camera = i;
            v.world_from_camera = to_pose(node_pose * cam.localTransform());
            auto slice = [&](const cv::Mat& m) { return m(cv::Rect(i * m.cols / n, 0, m.cols / n, m.rows)); };
            if (!rgb.empty()) v.color = to_image<std::uint8_t>(slice(rgb));
            if (!depth.empty()) v.depth = depth_metres(slice(depth));
            const auto& img = depth.empty() ? rgb : depth;  // calibration may omit the image size
            v.intrinsics = {float(cam.fx()),
                            float(cam.fy()),
                            float(cam.cx()),
                            float(cam.cy()),
                            img.empty() ? cam.imageWidth() : img.cols / n,
                            img.empty() ? cam.imageHeight() : img.rows};
            co_yield std::move(v);
        }
    }
}

}
