module;
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

module worldforge.io;

import std;

namespace wf {

void write_image(const std::filesystem::path& path, const Image<std::uint8_t>& img) {
    const cv::Mat m(img.height, img.width, CV_8UC(img.channels), const_cast<std::uint8_t*>(img.pixels.data()));
    if (!cv::imwrite(path.string(), m)) throw std::runtime_error("could not write " + path.string());
}

}
