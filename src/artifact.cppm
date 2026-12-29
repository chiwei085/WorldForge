module;
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>
#include <cstdlib>

export module worldforge.artifact;

import std;
import worldforge.observation;
import worldforge.reconstruction;
import worldforge.collision;

export namespace wf {

struct Artifact {
    Mesh visual;
    TriMesh collision, ground;
    std::vector<std::array<std::array<float, 2>, 3>> uv;
    std::vector<float> precision;
    std::string texture, provenance;
};

// OpenUSD resolves the real stage (including layers, transforms and texture paths).
Artifact read_artifact(const std::filesystem::path& path) {
    if (!std::filesystem::is_regular_file(path)) throw std::runtime_error("no such file: " + path.string());
    constexpr const char* script =
#include "usd_reader.inc"
        ;
    auto tmp = (std::filesystem::temp_directory_path() / "wf-usd-XXXXXX").string();
    const int fd = mkstemp(tmp.data());
    if (fd < 0) throw std::runtime_error("cannot create USD transport file");
    close(fd);
    struct Cleanup {
        std::string path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } cleanup{tmp};
    const auto filename = std::filesystem::absolute(path).string();
    const char* python = std::getenv("WF_PYTHON");
    if (!python) python = "python3";
    const char* args[] = {python, "-c", script, filename.c_str(), tmp.c_str(), nullptr};
    pid_t child;
    if (posix_spawnp(&child, python, nullptr, nullptr, const_cast<char* const*>(args), environ))
        throw std::runtime_error("cannot start Python OpenUSD reader");
    int status;
    while (waitpid(child, &status, 0) < 0) {
        if (errno != EINTR) throw std::runtime_error("cannot wait for OpenUSD reader");
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status)) throw std::runtime_error("OpenUSD could not read " + filename);
    std::ifstream in(tmp, std::ios::binary);
    auto remaining = std::filesystem::file_size(tmp);
    auto read = [&](void* data, std::size_t bytes) {
        if (bytes > remaining || !in.read(static_cast<char*>(data), bytes))
            throw std::runtime_error("invalid USD transport");
        remaining -= bytes;
    };
    auto vector = [&]<class T>(std::vector<T>& v) {
        std::uint64_t n;
        read(&n, sizeof(n));
        if (n > remaining / sizeof(T)) throw std::runtime_error("invalid USD array size");
        v.resize(n);
        if (n) read(v.data(), n * sizeof(T));
    };
    auto string = [&](std::string& s) {
        std::vector<char> v;
        vector(v);
        s.assign(v.begin(), v.end());
    };
    Artifact a;
    auto mesh = [&](auto& m, auto& labels, auto& uv) {
        vector(m.vertices);
        vector(m.triangles);
        vector(labels);
        vector(uv);
        for (const auto& v : m.vertices)
            if (!std::ranges::all_of(v, [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("nonfinite USD point");
        for (const auto& t : m.triangles)
            for (int i : t)
                if (i < 0 || std::size_t(i) >= m.vertices.size())
                    throw std::runtime_error("invalid USD triangle index");
    };
    mesh(a.visual, a.visual.kind, a.uv);
    std::vector<FaceKind> labels;
    decltype(a.uv) uv;
    mesh(a.collision, labels, uv);
    mesh(a.ground, labels, uv);
    vector(a.precision);
    if ((!a.precision.empty() && a.precision.size() != a.visual.triangles.size()) ||
        !std::ranges::all_of(a.precision, [](float x) { return std::isfinite(x) && x > 0; }))
        throw std::runtime_error("invalid USD precision");
    for (const auto& tri : a.uv)
        for (const auto& uv : tri)
            if (!std::ranges::all_of(uv, [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("nonfinite USD UV");
    string(a.texture);
    string(a.provenance);
    if (remaining || a.visual.kind.size() != a.visual.triangles.size() || a.uv.size() != a.visual.triangles.size())
        throw std::runtime_error("invalid USD mesh transport");
    return a;
}

}
