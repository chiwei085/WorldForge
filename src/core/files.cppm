module;
#include <boost/hash2/sha2.hpp>

export module worldforge.files;

import std;

export namespace wf {

// Creates an empty file at `prefix` plus a random suffix; removed on destruction unless renamed away.
struct TempFile {
    std::string path;
    explicit TempFile(const std::string& prefix) {
        std::random_device random;
        path = std::format("{}.{:08x}{:08x}", prefix, random(), random());
        if (!std::ofstream(path, std::ios::noreplace)) throw std::runtime_error("cannot create temporary file " + path);
        using enum std::filesystem::perms;
        std::filesystem::permissions(path, owner_read | owner_write);
    }
    TempFile(const TempFile&) = delete;
    ~TempFile() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

// SHA-256 of a file's first `bytes` bytes, in lowercase hex.
std::string digest(const std::filesystem::path& p, std::uint64_t bytes = std::numeric_limits<std::uint64_t>::max()) {
    std::ifstream in(p, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + p.string());
    boost::hash2::sha2_256 hash;
    std::vector<char> buffer(1024 * 1024);
    while (bytes) {
        in.read(buffer.data(), std::min<std::uint64_t>(buffer.size(), bytes));
        const auto n = in.gcount();
        if (!n) break;
        hash.update(buffer.data(), n);
        bytes -= n;
    }
    if (in.bad()) throw std::runtime_error("cannot hash " + p.string());
    return to_string(hash.result());
}
// Seeds the hash with the text, so this is not its plain SHA-256; saved scenes identify their frame by this value.
std::string digest_text(std::string_view s) {
    boost::hash2::sha2_256 hash(s.data(), s.size());
    return to_string(hash.result());
}

}
