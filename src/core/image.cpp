module;
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

module worldforge.image;

import std;

namespace wf {

Image<std::uint8_t> read_image(const std::filesystem::path& path) {
    auto m = cv::imread(path.string(), cv::IMREAD_COLOR);
    if (m.empty()) throw std::runtime_error("could not read " + path.string());
    return {m.cols, m.rows, 3, {m.data, m.data + m.total() * 3}};
}

void write_image(const std::filesystem::path& path, const Image<std::uint8_t>& img) {
    const cv::Mat m(img.height, img.width, CV_8UC(img.channels), const_cast<std::uint8_t*>(img.pixels.data()));
    if (!cv::imwrite(path.string(), m)) throw std::runtime_error("could not write " + path.string());
}

}
