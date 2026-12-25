#pragma once

/**
 * @file JobSystem.h
 * @brief Zero-allocation work-stealing thread pool and ParallelFor scheduler for Velox.
 *
 * Features:
 *  - Pre-allocated per-worker lock-free Chase-Lev work-stealing deques (zero per-frame heap allocs)
 *  - Counter-based dependency synchronization (Submit / Wait)
 *  - Zero-overhead ParallelFor with caller-thread participation and deterministic chunk indexing
 *  - Configurable worker count (SetThreadCount) for 1-thread vs N-thread determinism testing
 */

#include <atomic>
#include <cstdint>
#include <functional>

namespace Velox {

    using JobFunction = void(*)(void* userData, uint32_t workerIndex);

    struct Job {
        JobFunction fn = nullptr;
        void* userData = nullptr;
        std::atomic<int32_t>* counter = nullptr;
    };

    struct JobCounter {
        std::atomic<int32_t> remaining{0};
    };

    class JobSystem {
    public:
        static JobSystem& Get();

        /// Reconfigure total thread count (including main thread). Clamped to [1, 64].
        /// Safe to call between frames (not during an active ParallelFor/Submit).
        void SetThreadCount(uint32_t totalThreads);

        /// Returns total active threads (1 main + N-1 workers).
        uint32_t GetThreadCount() const { return m_totalThreads; }

        /// Returns number of background worker threads (GetThreadCount() - 1).
        uint32_t GetWorkerCount() const { return m_totalThreads > 1 ? m_totalThreads - 1 : 0; }

        /// Submit a single job with an optional counter (counter is incremented before enqueue).
        void Submit(JobFunction fn, void* userData, JobCounter* counter = nullptr);

        /// Actively help execute queued jobs until counter reaches 0.
        void Wait(JobCounter* counter);

        /**
         * @brief Execute `fn(start, end, chunkIndex)` across `[0, count)` in chunks of `grainSize`.
         *
         * Zero heap allocations. Calling thread actively participates.
         * `chunkIndex` is deterministic in `[0, numChunks)`.
         */
        template <typename Fn>
        void ParallelFor(uint32_t count, uint32_t grainSize, Fn&& fn) {
            if (count == 0) return;
            if (grainSize == 0) grainSize = 1;

            if (m_totalThreads <= 1 || count <= grainSize) {
                fn(0u, count, 0u);
                return;
            }

            const uint32_t numChunks = (count + grainSize - 1u) / grainSize;
            if (numChunks <= 1) {
                fn(0u, count, 0u);
                return;
            }

            struct ParallelForState {
                Fn* func;
                uint32_t count;
                uint32_t grainSize;
                uint32_t numChunks;
                std::atomic<uint32_t> nextChunk{0};
            };

            ParallelForState state{&fn, count, grainSize, numChunks, {0}};

            auto trampoline = [](void* data, uint32_t /*workerIndex*/) {
                auto* s = static_cast<ParallelForState*>(data);
                while (true) {
                    uint32_t c = s->nextChunk.fetch_add(1u, std::memory_order_relaxed);
                    if (c >= s->numChunks) break;
                    uint32_t start = c * s->grainSize;
                    uint32_t end = start + s->grainSize;
                    if (end > s->count) end = s->count;
                    (*s->func)(start, end, c);
                }
            };

            // Spawn at most min(numChunks - 1, workerCount) worker tasks; main thread also participates.
            const uint32_t workersToWake = (numChunks - 1u < GetWorkerCount()) ? (numChunks - 1u) : GetWorkerCount();
            JobCounter counter;
            counter.remaining.store(static_cast<int32_t>(workersToWake), std::memory_order_release);

            for (uint32_t i = 0; i < workersToWake; ++i) {
                SubmitNoIncrement(trampoline, &state, &counter);
            }

            // Main thread participates immediately
            trampoline(&state, 0u);

            // Wait for any remaining worker tasks (helping execute other jobs if needed)
            Wait(&counter);
        }

        /// Returns the number of chunks that ParallelFor(count, grainSize) will produce.
        static uint32_t ComputeChunkCount(uint32_t count, uint32_t grainSize) {
            if (count == 0) return 0;
            if (grainSize == 0) grainSize = 1;
            return (count + grainSize - 1u) / grainSize;
        }

    private:
        JobSystem();
        ~JobSystem();

        JobSystem(const JobSystem&) = delete;
        JobSystem& operator=(const JobSystem&) = delete;

        void StartWorkers(uint32_t totalThreads);
        void StopWorkers();
        void SubmitNoIncrement(JobFunction fn, void* userData, JobCounter* counter);
        bool TryExecuteOne(uint32_t workerIndex);
        void WorkerLoop(uint32_t workerIndex);

        uint32_t m_totalThreads = 1;

        struct Impl;
        Impl* m_impl = nullptr;
    };

} // namespace Velox
