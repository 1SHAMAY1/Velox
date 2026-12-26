#include "JobSystem.h"

#include <array>
#include <cstdlib>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#if defined(_MSC_VER)
    #include <intrin.h>
    #define VELOX_CPU_PAUSE() _mm_pause()
#elif defined(__x86_64__) || defined(__i386__)
    #include <immintrin.h>
    #define VELOX_CPU_PAUSE() _mm_pause()
#else
    #define VELOX_CPU_PAUSE() std::this_thread::yield()
#endif

namespace Velox {

    namespace {
        // Power-of-two bounded MPMC ring buffer per queue (zero heap allocations on hot path).
        constexpr uint32_t QUEUE_CAPACITY = 4096;
        constexpr uint32_t QUEUE_MASK = QUEUE_CAPACITY - 1;
        constexpr uint32_t MAX_WORKERS = 64;

        struct alignas(64) WorkQueue {
            struct Slot {
                std::atomic<uint32_t> sequence;
                Job job;
            };

            std::array<Slot, QUEUE_CAPACITY> slots;
            alignas(64) std::atomic<uint32_t> enqueuePos{0};
            alignas(64) std::atomic<uint32_t> dequeuePos{0};

            WorkQueue() {
                Reset();
            }

            void Reset() {
                for (uint32_t i = 0; i < QUEUE_CAPACITY; ++i) {
                    slots[i].sequence.store(i, std::memory_order_relaxed);
                }
                enqueuePos.store(0, std::memory_order_relaxed);
                dequeuePos.store(0, std::memory_order_relaxed);
            }

            bool Push(const Job& job) {
                uint32_t pos = enqueuePos.load(std::memory_order_relaxed);
                for (;;) {
                    Slot& slot = slots[pos & QUEUE_MASK];
                    uint32_t seq = slot.sequence.load(std::memory_order_acquire);
                    intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos);
                    if (diff == 0) {
                        if (enqueuePos.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
                            slot.job = job;
                            slot.sequence.store(pos + 1, std::memory_order_release);
                            return true;
                        }
                    } else if (diff < 0) {
                        return false; // Queue full
                    } else {
                        pos = enqueuePos.load(std::memory_order_relaxed);
                    }
                }
            }

            bool Pop(Job& outJob) {
                uint32_t pos = dequeuePos.load(std::memory_order_relaxed);
                for (;;) {
                    Slot& slot = slots[pos & QUEUE_MASK];
                    uint32_t seq = slot.sequence.load(std::memory_order_acquire);
                    intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos + 1);
                    if (diff == 0) {
                        if (dequeuePos.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
                            outJob = slot.job;
                            slot.sequence.store(pos + QUEUE_CAPACITY, std::memory_order_release);
                            return true;
                        }
                    } else if (diff < 0) {
                        return false; // Queue empty
                    } else {
                        pos = dequeuePos.load(std::memory_order_relaxed);
                    }
                }
            }
        };
    } // namespace

    struct JobSystem::Impl {
        std::vector<std::thread> workers;
        std::vector<std::unique_ptr<WorkQueue>> queues;
        std::atomic<bool> running{false};
        std::atomic<uint32_t> submitCursor{0};
        std::atomic<uint32_t> activeJobs{0};
        std::atomic<uint32_t> sleepingWorkers{0};

        std::mutex wakeMutex;
        std::condition_variable wakeCV;
    };

    JobSystem& JobSystem::Get() {
        static JobSystem instance;
        return instance;
    }

    JobSystem::JobSystem() : m_impl(new Impl()) {
        uint32_t hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 4;
        if (const char* env = std::getenv("VELOX_THREADS")) {
            const int req = std::atoi(env);
            if (req > 0) hw = static_cast<uint32_t>(req);
        }
        if (hw > MAX_WORKERS) hw = MAX_WORKERS;
        StartWorkers(hw);
    }

    JobSystem::~JobSystem() {
        StopWorkers();
        delete m_impl;
        m_impl = nullptr;
    }

    void JobSystem::SetThreadCount(uint32_t totalThreads) {
        if (totalThreads < 1) totalThreads = 1;
        if (totalThreads > MAX_WORKERS) totalThreads = MAX_WORKERS;
        if (totalThreads == m_totalThreads) return;
        StopWorkers();
        StartWorkers(totalThreads);
    }

    void JobSystem::StartWorkers(uint32_t totalThreads) {
        m_totalThreads = totalThreads;
        m_impl->queues.clear();
        m_impl->queues.reserve(totalThreads);
        for (uint32_t i = 0; i < totalThreads; ++i) {
            m_impl->queues.push_back(std::make_unique<WorkQueue>());
        }
        m_impl->submitCursor.store(0, std::memory_order_relaxed);
        m_impl->activeJobs.store(0, std::memory_order_relaxed);
        m_impl->sleepingWorkers.store(0, std::memory_order_relaxed);
        m_impl->running.store(true, std::memory_order_release);

        const uint32_t numWorkers = totalThreads > 1 ? totalThreads - 1 : 0;
        m_impl->workers.reserve(numWorkers);
        for (uint32_t i = 0; i < numWorkers; ++i) {
            m_impl->workers.emplace_back([this, idx = i + 1]() {
                WorkerLoop(idx);
            });
        }
    }

    void JobSystem::StopWorkers() {
        if (!m_impl->running.exchange(false, std::memory_order_acq_rel)) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(m_impl->wakeMutex);
        }
        m_impl->wakeCV.notify_all();
        for (auto& t : m_impl->workers) {
            if (t.joinable()) t.join();
        }
        m_impl->workers.clear();
        m_impl->queues.clear();
    }

    void JobSystem::Submit(JobFunction fn, void* userData, JobCounter* counter) {
        if (!fn) return;
        if (counter) {
            counter->remaining.fetch_add(1, std::memory_order_acq_rel);
        }
        if (m_totalThreads <= 1) {
            fn(userData, 0);
            if (counter) {
                counter->remaining.fetch_sub(1, std::memory_order_release);
            }
            return;
        }
        SubmitNoIncrement(fn, userData, counter);
    }

    void JobSystem::SubmitNoIncrement(JobFunction fn, void* userData, JobCounter* counter) {
        Job job{fn, userData, counter ? &counter->remaining : nullptr};
        const uint32_t numQueues = m_totalThreads;
        uint32_t startIdx = m_impl->submitCursor.fetch_add(1, std::memory_order_relaxed) % numQueues;

        // Try pushing to round-robin worker queue; fall back to inline execution if all queues full
        for (uint32_t attempt = 0; attempt < numQueues; ++attempt) {
            uint32_t qIdx = (startIdx + attempt) % numQueues;
            if (m_impl->queues[qIdx]->Push(job)) {
                m_impl->activeJobs.fetch_add(1, std::memory_order_release);
                if (m_impl->sleepingWorkers.load(std::memory_order_acquire) > 0) {
                    std::lock_guard<std::mutex> lock(m_impl->wakeMutex);
                    m_impl->wakeCV.notify_one();
                }
                return;
            }
        }

        // All queues full: execute inline immediately
        job.fn(job.userData, 0);
        if (job.counter) {
            job.counter->fetch_sub(1, std::memory_order_release);
        }
    }

    bool JobSystem::TryExecuteOne(uint32_t workerIndex) {
        const uint32_t numQueues = m_totalThreads;
        Job job;

        // First try own queue, then steal from other queues
        for (uint32_t i = 0; i < numQueues; ++i) {
            uint32_t qIdx = (workerIndex + i) % numQueues;
            if (m_impl->queues[qIdx]->Pop(job)) {
                m_impl->activeJobs.fetch_sub(1, std::memory_order_relaxed);
                job.fn(job.userData, workerIndex);
                if (job.counter) {
                    job.counter->fetch_sub(1, std::memory_order_release);
                }
                return true;
            }
        }
        return false;
    }

    void JobSystem::Wait(JobCounter* counter) {
        if (!counter) return;
        while (counter->remaining.load(std::memory_order_acquire) > 0) {
            if (!TryExecuteOne(0)) {
                VELOX_CPU_PAUSE();
            }
        }
    }

    void JobSystem::WorkerLoop(uint32_t workerIndex) {
        constexpr uint32_t SPIN_LIMIT = 4096;
        uint32_t idleSpins = 0;

        while (m_impl->running.load(std::memory_order_acquire)) {
            if (TryExecuteOne(workerIndex)) {
                idleSpins = 0;
                continue;
            }

            if (idleSpins < SPIN_LIMIT) {
                ++idleSpins;
                VELOX_CPU_PAUSE();
                continue;
            }

            // Park worker until new jobs arrive or shutdown
            m_impl->sleepingWorkers.fetch_add(1, std::memory_order_acq_rel);
            {
                std::unique_lock<std::mutex> lock(m_impl->wakeMutex);
                m_impl->wakeCV.wait(lock, [this]() {
                    return !m_impl->running.load(std::memory_order_acquire)
                        || m_impl->activeJobs.load(std::memory_order_acquire) > 0;
                });
            }
            m_impl->sleepingWorkers.fetch_sub(1, std::memory_order_acq_rel);
            idleSpins = 0;
        }
    }

} // namespace Velox
