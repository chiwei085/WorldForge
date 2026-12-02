// Step-0 smoke: drive rtabmap corelib as a library (no rtabmap processes).
//   smoke            -> create an empty DB, reopen it, expect 0 nodes
//   smoke <map.db>   -> read every node: pose, calibration, decoded RGB/depth;
//                       first node also goes depth -> PCL cloud -> voxel grid (util3d + PCL path)
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/StereoCameraModel.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <cstdio>
#include <filesystem>
#include <print>
#include <memory>

int main(int argc, char** argv) {
    std::string path = argc > 1 ? argv[1]
        : (std::filesystem::temp_directory_path() / "wf_smoke.db").string();
    if (argc == 1) {
        std::unique_ptr<rtabmap::DBDriver> w(rtabmap::DBDriver::create());
        if (!w->openConnection(path, /*overwritten=*/true)) return std::println("create failed"), 1;
        w->closeConnection(false);
    }
    std::unique_ptr<rtabmap::DBDriver> db(rtabmap::DBDriver::create());
    if (!db->openConnection(path, false, /*readOnly=*/true)) return std::println("open failed: {}", path), 1;

    std::set<int> ids;
    db->getAllNodeIds(ids);
    auto optimized = db->loadOptimizedPoses();
    std::println("db={} nodes={} optimized_poses={}", path, ids.size(), optimized.size());

    std::size_t decoded = 0;
    for (int id : ids) {
        rtabmap::SensorData data;
        db->getNodeData(id, data, /*images=*/true, /*scan=*/false, false, false);
        cv::Mat rgb, depth;
        data.uncompressData(&rgb, &depth);
        std::vector<rtabmap::CameraModel> models;
        std::vector<rtabmap::StereoCameraModel> stereo;
        db->getCalibration(id, models, stereo);
        if (!rgb.empty() && !depth.empty()) ++decoded;
        if (id == *ids.begin()) {
            auto cloud = rtabmap::util3d::cloudFromSensorData(data, /*decimation=*/4);
            auto voxel = rtabmap::util3d::voxelize(cloud, 0.05f);
            std::println("first node cloud: {} pts, voxelized(5cm): {} pts", cloud->size(), voxel->size());
        }
        if (id == *ids.begin())
            std::println("first node {}: rgb {}x{} depth {}x{} type={} cams={} fx={}", id,
                rgb.cols, rgb.rows, depth.cols, depth.rows, depth.type(), models.size(),
                models.empty() ? 0.0 : models[0].fx());
    }
    std::println("decoded rgb+depth for {}/{} nodes", decoded, ids.size());
    db->closeConnection(false);
    return argc == 1 ? !ids.empty() : 0;
}
