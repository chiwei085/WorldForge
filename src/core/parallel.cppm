export module worldforge.parallel;

import std;

export namespace wf {

// Process-wide limit on threads that work at once; changes speed and memory, never results. Set it before other calls.
inline std::size_t max_threads = std::max(1u, std::thread::hardware_concurrency());

// Runs f(0) ... f(n - 1) in any order on up to `max_threads` threads; rethrows an exception once every thread has stopped.
void parallel_for(std::size_t n, auto&& f) {
    std::atomic<std::size_t> next = 0;
    auto work = [&] {
        try {
            for (std::size_t i; (i = next++) < n;) f(i);
        } catch (...) {
            next = n;
            throw;
        }
    };
    std::vector<std::future<void>> threads;  // each waits for its thread when destroyed
    for (std::size_t i = 1; i < std::min(n, max_threads); ++i) threads.push_back(std::async(std::launch::async, work));
    work();
    for (auto& t : threads) t.get();
}

}
