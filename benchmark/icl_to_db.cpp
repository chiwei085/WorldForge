// Usage: icl_to_db <sequence dir> <poses.txt> <out.db>
// Stores an ICL-NUIM sequence as RTAB-Map would record it, but with the true poses: no odometry, no loop closures.
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/utilite/UFile.h>
#include <rtabmap/utilite/ULogger.h>
#include <array>
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>

int main(int argc, char** argv) {
    if (argc != 4) return std::cerr << "usage: icl_to_db <sequence dir> <poses.txt> <out.db>\n", 2;
    const std::string dir = argv[1], db = argv[3];
    ULogger::setType(ULogger::kTypeConsole);
    ULogger::setLevel(ULogger::kError);

    using P = rtabmap::Parameters;
    rtabmap::ParametersMap parameters{{P::kKpMaxFeatures(), "-1"},  // no features: nothing can move a pose
                                      {P::kMemRehearsalSimilarity(), "1"},
                                      {P::kRGBDProximityBySpace(), "false"}};
    UFile::erase(db);
    rtabmap::Rtabmap map;
    map.init(parameters, db);

    std::ifstream poses(argv[2]);
    if (!poses) return std::cerr << "cannot read " << argv[2] << '\n', 1;
    int stored = 0;
    std::array<float, 12> m;  // world from camera, row by row
    for (int index; poses >> index;) {
        for (float& x : m) poses >> x;
        const std::string name = "/" + std::to_string(index) + ".png";
        const cv::Mat color = cv::imread(dir + "/rgb" + name),
                      raw = cv::imread(dir + "/depth" + name, cv::IMREAD_ANYDEPTH);
        if (color.empty() || raw.type() != CV_16UC1) return std::cerr << "cannot read frame " << index << '\n', 1;
        cv::Mat depth;
        raw.convertTo(depth, CV_16U, 1 / 5.);  // 5000 per metre to millimetres, RTAB-Map's unit
        const rtabmap::Transform world_from_camera(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10],
                                                   m[11]);
        const rtabmap::CameraModel camera(481.2, 480, 319.5, 239.5, rtabmap::Transform::getIdentity(), 0, color.size());
        if (map.process(rtabmap::SensorData(color, depth, camera, 0, index / 30.), world_from_camera)) ++stored;
    }
    map.close(true);
    std::cout << stored << " frames\n";
    return stored ? 0 : 1;
}
