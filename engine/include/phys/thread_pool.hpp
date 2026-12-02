#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

namespace phys {

/// A small fixed-size pool of worker threads for data-parallel loops ("do this for every
/// body / pair / island"). Starting a std::thread costs tens of microseconds, far too much to
/// do every 1/120 s step, so the workers are started once and then sleep until given work.
///
/// Usage:
///     pool.parallel_for(bodies.size(), 256, [&](std::size_t begin, std::size_t end) {
///         for (std::size_t i = begin; i < end; ++i) update(bodies[i]);
///     });
///
/// The range is cut into chunks of `grain` items. Threads (including the calling one, which
/// helps instead of sitting idle) grab the next chunk from a shared atomic counter until
/// none are left. Grabbing chunks dynamically balances uneven work automatically: a thread
/// that got cheap chunks simply comes back for more.
///
/// The callable must not throw, and different chunks must not write to the same data.
class ThreadPool {
public:
    /// `thread_count` threads in total, counting the caller (so 1 = no workers, run inline).
    explicit ThreadPool(unsigned thread_count);
    ~ThreadPool();

    // A pool owns running threads: copying it makes no sense, and moving it would leave the
    // workers pointing at the old object. Deleting these turns misuse into a compile error.
    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;
    ThreadPool(ThreadPool&&) = delete;
    ThreadPool& operator=(ThreadPool&&) = delete;

    /// Total threads that work on a parallel_for, including the caller.
    [[nodiscard]] unsigned size() const noexcept {
        return static_cast<unsigned>(workers_.size()) + 1;
    }

    /// Calls fn(begin, end) for consecutive chunks covering [0, count). Blocks until done.
    /// Small jobs (one chunk or less) run directly on the caller: waking threads would cost
    /// more than the work.
    template <class Fn>
    void parallel_for(std::size_t count, std::size_t grain, Fn&& fn) {
        grain = std::max<std::size_t>(grain, 1);
        if (workers_.empty() || count <= grain) {
            if (count > 0) fn(std::size_t{0}, count);
            return;
        }
        // TYPE ERASURE without allocation: the workers can't know the lambda's type, so we
        // pass a plain function pointer that knows how to call "a Fn stored at this void*".
        // std::function would do the same thing but may heap-allocate to store the lambda.
        run(count, grain, &ThreadPool::invoke<std::remove_reference_t<Fn>>,
            static_cast<void*>(std::addressof(fn)));
    }

private:
    using JobFn = void (*)(void* context, std::size_t begin, std::size_t end);

    template <class Fn>
    static void invoke(void* context, std::size_t begin, std::size_t end) {
        (*static_cast<Fn*>(context))(begin, end);
    }

    void run(std::size_t count, std::size_t grain, JobFn fn, void* context);
    void work();  // grab and run chunks of the current job until none are left
    void worker_loop();

    std::vector<std::thread> workers_;

    // Everything below is shared between threads. The mutex guards the job description and
    // the bookkeeping; `next_` is an atomic so chunk-grabbing doesn't need the lock.
    std::mutex mutex_;
    std::condition_variable wake_;  // "a new job is ready" (or "shut down")
    std::condition_variable done_;  // "the last worker finished the job"
    JobFn job_fn_{nullptr};
    void* job_context_{nullptr};
    std::size_t job_count_{0};
    std::size_t job_grain_{1};
    std::atomic<std::size_t> next_{0};
    std::uint64_t generation_{0};  // bumped per job, so a worker can tell a new job from old
    unsigned busy_{0};             // workers still working on the current job
    bool stop_{false};
};

/// Runs fn(begin, end) over [0, count): on `pool` in chunks of `grain` if the pool exists
/// AND there are at least `min_parallel` items, otherwise directly on the calling thread.
///
/// WHY the minimum: handing a job to the workers costs ~10-50 us (waking sleeping threads
/// through the OS, then waiting for the slowest one), measured on an M5 Pro with 2-15
/// threads. A loop that does 10 ns of work per body needs tens of thousands of bodies
/// before splitting it pays for that. Threading small loops made steps SLOWER.
template <class Fn>
void parallel_for_if(ThreadPool* pool, std::size_t count, std::size_t min_parallel,
                     std::size_t grain, Fn&& fn) {
    if (pool != nullptr && count >= min_parallel) {
        pool->parallel_for(count, grain, fn);
    } else if (count > 0) {
        fn(std::size_t{0}, count);
    }
}

/// Minimum items before each kind of loop goes parallel (see parallel_for_if). The defaults
/// come from measurements; tests lower them to 0 to force the threaded code paths on small
/// scenes.
struct ParallelThresholds {
    std::size_t bodies{16384};   ///< per-body loops (~10 ns of work per body)
    std::size_t pairs{1024};     ///< narrow phase (~0.3 us per collision test)
    std::size_t contacts{2048};  ///< solver, counted in contact points
};

}  // namespace phys
