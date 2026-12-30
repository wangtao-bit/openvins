// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <condition_variable>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace xingji {

// The owner consumes the preceding future before submitting another job.
// Reusing the thread also preserves its private LK scratch between frames.
template <typename Result> class SingleWorker {
public:
    SingleWorker()
        : worker([this] {
              std::unique_lock<std::mutex> lock(mutex);
              while (true) {
                  wake.wait(lock, [&] { return stop || pending.valid(); });
                  if (!pending.valid())
                      return;
                  auto next = std::move(pending);
                  lock.unlock();
                  next();
                  lock.lock();
              }
          }) {}

    ~SingleWorker() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        wake.notify_one();
        worker.join();
    }

    std::future<Result> submit(std::packaged_task<Result()> work) {
        auto done = work.get_future();
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (pending.valid())
                throw std::logic_error("Unconsumed worker task");
            pending = std::move(work);
        }
        wake.notify_one();
        return done;
    }

private:
    std::mutex mutex;
    std::condition_variable wake;
    std::packaged_task<Result()> pending;
    bool stop = false;
    std::thread worker;
};
} // namespace xingji
