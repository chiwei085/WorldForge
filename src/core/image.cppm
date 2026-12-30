export module worldforge.image;

import std;

export namespace wf {

// Row-major, channel-interleaved.
template <class T>
struct Image {
    int width = 0, height = 0, channels = 1;
    std::vector<T> pixels;

    bool empty() const { return pixels.empty(); }
    const T& at(int x, int y, int c = 0) const { return pixels[(std::size_t(y) * width + x) * channels + c]; }
};

// Format follows the extension; pixels are BGR or gray.
void write_image(const std::filesystem::path& path, const Image<std::uint8_t>& img);
Image<std::uint8_t> read_image(const std::filesystem::path& path);

}
