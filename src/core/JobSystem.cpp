#include "JobSystem.h"

#include <array>
#include <condition_variable>
#include <memory>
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
        std::mutex lifecycleMutex;
        std::vector<std::thread> workers;
        std::vector<std::unique_ptr<WorkQueue>> queues;
        std::atomic<bool> running{false};
        bool workersStarted = false;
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
        if (hw > MAX_WORKERS) hw = MAX_WORKERS;
        // Defer spawning worker threads until first internal dispatch so a host engine
        // can attach an external backend or choose single-threaded mode without ever
        // creating Velox worker threads.
        m_totalThreads.store(hw, std::memory_order_release);
    }

    JobSystem::~JobSystem() {
        if (m_impl) {
            {
                std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
                StopWorkersLocked();
            }
            delete m_impl;
            m_impl = nullptr;
        }
    }

    void JobSystem::SetThreadCount(uint32_t totalThreads) {
        if (!m_impl) return;
        if (totalThreads < 1) totalThreads = 1;
        if (totalThreads > MAX_WORKERS) totalThreads = MAX_WORKERS;

        std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
        if (m_hasExternalBackend.load(std::memory_order_acquire)) {
            m_backend = {};
            m_hasExternalBackend.store(false, std::memory_order_release);
        }
        if (totalThreads == m_totalThreads.load(std::memory_order_acquire) && m_impl->workersStarted) {
            return;
        }
        StopWorkersLocked();
        m_totalThreads.store(totalThreads, std::memory_order_release);
        if (totalThreads > 1) {
            StartWorkersLocked(totalThreads);
        }
    }

    void JobSystem::SetExternalBackend(const JobSystemBackend& backend) {
        if (!m_impl) return;
        const bool hasValidDispatch = backend.getThreadCount != nullptr &&
            (backend.parallelFor != nullptr || (backend.submit != nullptr && backend.wait != nullptr));

        std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
        StopWorkersLocked();
        if (!hasValidDispatch) {
            m_backend = {};
            m_hasExternalBackend.store(false, std::memory_order_release);
            m_totalThreads.store(1u, std::memory_order_release);
            return;
        }
        m_backend = backend;
        m_hasExternalBackend.store(true, std::memory_order_release);
        m_totalThreads.store(1u, std::memory_order_release);
    }

    void JobSystem::ClearExternalBackend() {
        if (!m_impl) return;
        std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
        StopWorkersLocked();
        m_backend = {};
        m_hasExternalBackend.store(false, std::memory_order_release);
        m_totalThreads.store(1u, std::memory_order_release);
    }

    void JobSystem::Shutdown() {
        if (!m_impl) return;
        std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
        StopWorkersLocked();
        m_totalThreads.store(1u, std::memory_order_release);
    }

    void JobSystem::EnsureStarted() {
        if (!m_impl || m_impl->running.load(std::memory_order_acquire)) {
            return;
        }
        std::lock_guard<std::mutex> lifecycleLock(m_impl->lifecycleMutex);
        if (m_hasExternalBackend.load(std::memory_order_acquire)) {
            return;
        }
        const uint32_t target = m_totalThreads.load(std::memory_order_acquire);
        if (target > 1 && !m_impl->workersStarted) {
            StartWorkersLocked(target);
        }
    }

    void JobSystem::StartWorkersLocked(uint32_t totalThreads) {
        if (totalThreads < 1) totalThreads = 1;
        if (totalThreads > MAX_WORKERS) totalThreads = MAX_WORKERS;

        m_totalThreads.store(totalThreads, std::memory_order_release);
        m_impl->queues.clear();
        m_impl->queues.reserve(totalThreads);
        for (uint32_t i = 0; i < totalThreads; ++i) {
            m_impl->queues.push_back(std::make_unique<WorkQueue>());
        }
        m_impl->submitCursor.store(0, std::memory_order_relaxed);
        m_impl->activeJobs.store(0, std::memory_order_relaxed);
        m_impl->sleepingWorkers.store(0, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> wakeLock(m_impl->wakeMutex);
            m_impl->running.store(true, std::memory_order_release);
        }

        const uint32_t numWorkers = totalThreads > 1 ? totalThreads - 1 : 0;
        m_impl->workers.reserve(numWorkers);
        for (uint32_t i = 0; i < numWorkers; ++i) {
            m_impl->workers.emplace_back([this, idx = i + 1]() {
                WorkerLoop(idx);
            });
        }
        m_impl->workersStarted = true;
    }

    void JobSystem::StopWorkersLocked() {
        if (!m_impl) return;

        bool wasRunning = false;
        {
            std::lock_guard<std::mutex> wakeLock(m_impl->wakeMutex);
            wasRunning = m_impl->running.exchange(false, std::memory_order_acq_rel);
        }
        if (!wasRunning && m_impl->workers.empty() && m_impl->queues.empty()) {
            m_impl->workersStarted = false;
            return;
        }

        m_impl->wakeCV.notify_all();

        const auto selfId = std::this_thread::get_id();
        for (auto& t : m_impl->workers) {
            if (t.joinable()) {
                if (t.get_id() == selfId) {
                    t.detach();
                } else {
                    t.join();
                }
            }
        }
        m_impl->workers.clear();
        m_impl->queues.clear();
        m_impl->submitCursor.store(0, std::memory_order_relaxed);
        m_impl->activeJobs.store(0, std::memory_order_relaxed);
        m_impl->sleepingWorkers.store(0, std::memory_order_relaxed);
        m_impl->workersStarted = false;
    }

    void JobSystem::Submit(JobFunction fn, void* userData, JobCounter* counter) {
        if (!fn) return;
        if (m_hasExternalBackend.load(std::memory_order_acquire)) {
            if (m_backend.submit) {
                if (counter) {
                    counter->remaining.fetch_add(1, std::memory_order_acq_rel);
                }
                m_backend.submit(m_backend.userData, fn, userData, counter);
                return;
            }
            if (counter) {
                counter->remaining.fetch_add(1, std::memory_order_acq_rel);
            }
            fn(userData, 0);
            if (counter) {
                counter->remaining.fetch_sub(1, std::memory_order_release);
            }
            return;
        }

        if (counter) {
            counter->remaining.fetch_add(1, std::memory_order_acq_rel);
        }
        if (m_totalThreads.load(std::memory_order_acquire) <= 1) {
            fn(userData, 0);
            if (counter) {
                counter->remaining.fetch_sub(1, std::memory_order_release);
            }
            return;
        }
        EnsureStarted();
        SubmitNoIncrement(fn, userData, counter);
    }

    void JobSystem::SubmitNoIncrement(JobFunction fn, void* userData, JobCounter* counter) {
        Job job{fn, userData, counter ? &counter->remaining : nullptr};
        const uint32_t numQueues = m_impl ? static_cast<uint32_t>(m_impl->queues.size()) : 0u;
        if (numQueues == 0u || !m_impl->running.load(std::memory_order_acquire)) {
            job.fn(job.userData, 0);
            if (job.counter) {
                job.counter->fetch_sub(1, std::memory_order_release);
            }
            return;
        }

        uint32_t startIdx = m_impl->submitCursor.fetch_add(1, std::memory_order_relaxed) % numQueues;

        // Increment pending count BEFORE Push so a fast worker popping immediately can never
        // underflow activeJobs to UINT32_MAX. seq_cst pairs with WorkerLoop's sleepingWorkers
        // store-then-load to eliminate lost wakeups.
        m_impl->activeJobs.fetch_add(1, std::memory_order_seq_cst);

        // Try pushing to round-robin worker queue; fall back to inline execution if all queues full
        for (uint32_t attempt = 0; attempt < numQueues; ++attempt) {
            uint32_t qIdx = (startIdx + attempt) % numQueues;
            if (m_impl->queues[qIdx]->Push(job)) {
                if (m_impl->sleepingWorkers.load(std::memory_order_seq_cst) > 0) {
                    std::lock_guard<std::mutex> lock(m_impl->wakeMutex);
                    m_impl->wakeCV.notify_one();
                }
                return;
            }
        }

        // All queues full: revert pending count and execute inline immediately
        m_impl->activeJobs.fetch_sub(1, std::memory_order_seq_cst);
        job.fn(job.userData, 0);
        if (job.counter) {
            job.counter->fetch_sub(1, std::memory_order_release);
        }
    }

    bool JobSystem::TryExecuteOne(uint32_t workerIndex) {
        const uint32_t numQueues = m_impl ? static_cast<uint32_t>(m_impl->queues.size()) : 0u;
        if (numQueues == 0u) return false;

        Job job;

        // First try own queue, then steal from other queues
        for (uint32_t i = 0; i < numQueues; ++i) {
            uint32_t qIdx = (workerIndex + i) % numQueues;
            if (m_impl->queues[qIdx]->Pop(job)) {
                m_impl->activeJobs.fetch_sub(1, std::memory_order_seq_cst);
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
        if (m_hasExternalBackend.load(std::memory_order_acquire) && m_backend.wait) {
            m_backend.wait(m_backend.userData, counter);
            return;
        }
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

            // Park worker until new jobs arrive or shutdown.
            // seq_cst pairs with SubmitNoIncrement's activeJobs fetch_add -> sleepingWorkers load.
            m_impl->sleepingWorkers.fetch_add(1, std::memory_order_seq_cst);
            {
                std::unique_lock<std::mutex> lock(m_impl->wakeMutex);
                m_impl->wakeCV.wait(lock, [this]() {
                    return !m_impl->running.load(std::memory_order_acquire)
                        || m_impl->activeJobs.load(std::memory_order_seq_cst) > 0;
                });
            }
            m_impl->sleepingWorkers.fetch_sub(1, std::memory_order_seq_cst);
            idleSpins = 0;
        }
    }

} // namespace Velox
