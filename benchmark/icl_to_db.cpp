// Usage: icl_to_db <sequence dir> <poses.txt> <out.db> true|slam
// Stores an ICL-NUIM sequence as RTAB-Map would record it, one frame per second: with the true poses, or from the true
// first pose on with those of RTAB-Map's own odometry and loop closures. Prints the poses of the finished map.
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/utilite/UFile.h>
#include <rtabmap/utilite/ULogger.h>
#include <array>
#include <fstream>
#include <iostream>
#include <memory>
#include <opencv2/imgcodecs.hpp>

int main(int argc, char** argv) {
    if (argc != 5) return std::cerr << "usage: icl_to_db <sequence dir> <poses.txt> <out.db> true|slam\n", 2;
    const std::string dir = argv[1], db = argv[3];
    const bool slam = argv[4] == std::string("slam");
    ULogger::setType(ULogger::kTypeConsole);
    ULogger::setLevel(ULogger::kError);

    using P = rtabmap::Parameters;
    rtabmap::ParametersMap parameters;
    if (!slam)  // no features: nothing can move a pose
        parameters = {
            {P::kKpMaxFeatures(), "-1"}, {P::kMemRehearsalSimilarity(), "1"}, {P::kRGBDProximityBySpace(), "false"}};
    UFile::erase(db);
    rtabmap::Rtabmap map;
    map.init(parameters, db);
    const std::unique_ptr<rtabmap::Odometry> odometry(slam ? rtabmap::Odometry::create() : nullptr);

    std::ifstream poses(argv[2]);
    if (!poses) return std::cerr << "cannot read " << argv[2] << '\n', 1;
    std::map<int, int> frame_of;  // map node to frame
    std::array<float, 12> m;      // world from camera, row by row
    for (int index, count = 0; poses >> index; ++count) {
        for (float& x : m) poses >> x;
        const bool mapped = count % 30 == 0;
        if (!mapped && !slam) continue;
        const std::string name = "/" + std::to_string(index) + ".png";
        const cv::Mat color = cv::imread(dir + "/rgb" + name),
                      raw = cv::imread(dir + "/depth" + name, cv::IMREAD_ANYDEPTH);
        if (color.empty() || raw.type() != CV_16UC1) return std::cerr << "cannot read frame " << index << '\n', 1;
        cv::Mat depth;
        raw.convertTo(depth, CV_16U, 1 / 5.);  // 5000 per metre to millimetres, RTAB-Map's unit
        rtabmap::Transform pose(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
        const rtabmap::CameraModel camera(481.2, 480, 319.5, 239.5, rtabmap::Transform::getIdentity(), 0, color.size());
        rtabmap::SensorData data(color, depth, camera, 0, index / 30.);
        cv::Mat covariance = cv::Mat::eye(6, 6, CV_64FC1);
        if (slam) {
            if (count == 0) odometry->reset(pose);
            rtabmap::OdometryInfo info;
            pose = odometry->process(data, &info);
            if (pose.isNull()) return std::cerr << "odometry lost at frame " << index << '\n', 1;
            covariance = info.reg.covariance;
        }
        if (mapped && map.process(data, pose, covariance)) frame_of[map.getLastLocationId()] = index;
    }
    for (const auto& [node, pose] : map.getLocalOptimizedPoses()) {
        if (!frame_of.count(node)) continue;
        std::cout << frame_of[node];
        for (int i = 0; i < 12; ++i) std::cout << ' ' << pose.data()[i];
        std::cout << '\n';
    }
    map.close(true);
}
