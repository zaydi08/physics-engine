#include "phys/thread_pool.hpp"

namespace phys {

ThreadPool::ThreadPool(unsigned thread_count) {
    const unsigned workers = thread_count > 1 ? thread_count - 1 : 0;
    workers_.reserve(workers);
    for (unsigned i = 0; i < workers; ++i) {
        workers_.emplace_back([this] { worker_loop(); });
    }
}

ThreadPool::~ThreadPool() {
    {
        const std::lock_guard lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    // RAII: the destructor waits for every thread to exit. A std::thread that is destroyed
    // while still joinable calls std::terminate, so forgetting this would crash the program.
    for (std::thread& t : workers_) {
        t.join();
    }
}

void ThreadPool::run(std::size_t count, std::size_t grain, JobFn fn, void* context) {
    {
        const std::lock_guard lock(mutex_);
        job_fn_ = fn;
        job_context_ = context;
        job_count_ = count;
        job_grain_ = grain;
        next_.store(0, std::memory_order_relaxed);
        busy_ = static_cast<unsigned>(workers_.size());
        ++generation_;
    }
    wake_.notify_all();

    work();  // the caller does its share too

    // Wait until every worker has finished. Unlocking/locking the mutex here is also what
    // makes the workers' writes visible to this thread afterwards (a "happens-before" edge).
    std::unique_lock lock(mutex_);
    done_.wait(lock, [this] { return busy_ == 0; });
}

void ThreadPool::work() {
    for (;;) {
        // fetch_add returns the OLD value and bumps the counter in one indivisible step, so no
        // two threads ever get the same chunk. Relaxed ordering is enough: the counter only
        // hands out indices; the job's data is published through the mutex.
        const std::size_t begin = next_.fetch_add(job_grain_, std::memory_order_relaxed);
        if (begin >= job_count_) {
            return;
        }
        job_fn_(job_context_, begin, std::min(begin + job_grain_, job_count_));
    }
}

void ThreadPool::worker_loop() {
    std::uint64_t seen = 0;
    for (;;) {
        {
            std::unique_lock lock(mutex_);
            // Sleep (using no CPU) until there's a job we haven't done yet, or shutdown.
            // The predicate form re-checks after every wake-up, which handles "spurious"
            // wake-ups that condition variables are allowed to have.
            wake_.wait(lock, [&] { return stop_ || generation_ != seen; });
            if (stop_) {
                return;
            }
            seen = generation_;
        }

        work();

        {
            const std::lock_guard lock(mutex_);
            if (--busy_ == 0) {
                done_.notify_one();
            }
        }
    }
}

}  // namespace phys
