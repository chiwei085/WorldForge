module;
#include <boost/hash2/sha2.hpp>

export module worldforge.fusion_cache;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.io;

export namespace wf {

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

struct Fused {
    EvidenceField field;
    std::vector<Vec3> cameras;
    std::string metadata;  // the caller's, returned as it was saved
};

// The latest fusion, valid for one key. File: key line, metadata, cameras, field, then a digest of all before it.
class FusionCache {
   public:
    FusionCache(std::filesystem::path path, std::string key) : path_(std::move(path)), key_(std::move(key)) {}

    // Empty when the cache is missing, of another key or damaged.
    std::optional<Fused> load(const EvidenceParams& params) const {
        if (!std::filesystem::is_regular_file(path_)) return {};
        try {
            auto bytes = std::filesystem::file_size(path_);
            if (bytes < digest_size) return {};
            bytes -= digest_size;
            std::ifstream in(path_, std::ios::binary);
            std::string stored;
            std::getline(in, stored);
            if (stored != key_) return {};
            const auto body = in.tellg();
            in.seekg(bytes);
            std::string checksum(digest_size, '\0');
            in.read(checksum.data(), digest_size);
            if (digest(path_, bytes) != checksum) return {};
            in.seekg(body);
            std::string metadata;
            read(in, metadata, bytes);
            std::vector<Vec3> cameras;
            read(in, cameras, bytes);
            auto field = EvidenceField::restore(params, in, bytes - std::uint64_t(in.tellg()));
            if (std::uint64_t(in.tellg()) != bytes) return {};
            return Fused{std::move(field), std::move(cameras), std::move(metadata)};
        } catch (const std::exception& e) {
            std::println(std::cerr, "ignoring fusion cache: {}", e.what());
            return {};
        }
    }

    // Replaces the file atomically.
    void save(const Fused& fused) const {
        const TempFile tmp(path_.string());
        auto append = [&](auto&& body) {
            std::ofstream out(tmp.path, std::ios::binary | std::ios::app);
            body(out);
            out.close();
            if (!out) throw std::runtime_error("cannot write fusion cache");
        };
        append([&](std::ostream& out) {
            out << key_ << '\n';
            write(out, fused.metadata);
            write(out, fused.cameras);
            fused.field.save(out);
        });
        const auto checksum = digest(tmp.path);
        append([&](std::ostream& out) { out << checksum; });
        std::filesystem::rename(tmp.path, path_);
    }

   private:
    static constexpr std::size_t digest_size = 64;

    static void write(std::ostream& out, const auto& values) {
        const std::uint64_t n = values.size();
        out.write(reinterpret_cast<const char*>(&n), sizeof(n));
        out.write(reinterpret_cast<const char*>(values.data()), n * sizeof(values[0]));
    }
    static void read(std::istream& in, auto& values, std::uint64_t limit) {
        std::uint64_t n = 0;
        in.read(reinterpret_cast<char*>(&n), sizeof(n));
        if (!in || n > limit / sizeof(values[0])) throw std::runtime_error("invalid fusion cache size");
        values.resize(n);
        in.read(reinterpret_cast<char*>(values.data()), n * sizeof(values[0]));
        if (!in) throw std::runtime_error("truncated fusion cache");
    }

    std::filesystem::path path_;
    std::string key_;
};

}
