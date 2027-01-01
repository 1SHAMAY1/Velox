#pragma once

/**
 * @file JobSystem.h
 * @brief Zero-allocation thread pool and ParallelFor scheduler for Velox.
 *
 * Features:
 *  - Pre-allocated per-worker lock-free bounded MPMC ring buffers (zero per-frame heap allocs)
 *  - Counter-based dependency synchronization (Submit / Wait)
 *  - Zero-overhead ParallelFor with caller-thread participation and deterministic chunk indexing
 *  - Configurable worker count (SetThreadCount) for 1-thread vs N-thread determinism testing
 *  - Optional external host-engine thread/job system backend (SetExternalBackend)
 *  - Lazy worker startup and explicit Shutdown() for safe DLL/static teardown
 */

#include <atomic>
#include <cstdint>

namespace Velox {

    using JobFunction = void(*)(void* userData, uint32_t workerIndex);
    using ParallelForChunkFunction = void(*)(void* ctx, uint32_t start, uint32_t end, uint32_t chunkIndex);

    struct Job {
        JobFunction fn = nullptr;
        void* userData = nullptr;
        std::atomic<int32_t>* counter = nullptr;
    };

    struct JobCounter {
        std::atomic<int32_t> remaining{0};
    };

    /**
     * @brief Optional adapter allowing a host engine to supply its own thread/job system.
     *
     * Supply `getThreadCount` plus either:
     *  - `parallelFor` (fast path: forwards ParallelFor directly to the host scheduler), and/or
     *  - `submit` + `wait` (counter-based dispatch for both Submit and ParallelFor).
     */
    struct JobSystemBackend {
        void* userData = nullptr;
        uint32_t (*getThreadCount)(void* userData) = nullptr;
        void (*submit)(void* userData, JobFunction fn, void* jobData, JobCounter* counter) = nullptr;
        void (*wait)(void* userData, JobCounter* counter) = nullptr;
        void (*parallelFor)(void* userData, uint32_t count, uint32_t grainSize,
                            ParallelForChunkFunction chunkFn, void* ctx) = nullptr;
    };

    class JobSystem {
    public:
        static JobSystem& Get();

        /// Reconfigure total thread count (including main thread). Clamped to [1, 64].
        /// Safe to call between frames (not during an active ParallelFor/Submit).
        void SetThreadCount(uint32_t totalThreads);

        /// Attach an external host-engine job system backend.
        /// Stops Velox's internal workers (or prevents them from ever starting) and routes
        /// scheduling calls through the supplied callbacks.
        /// Passing an empty/invalid backend clears the external backend and switches to
        /// single-threaded mode until SetThreadCount() is called.
        void SetExternalBackend(const JobSystemBackend& backend);

        /// Detach any external backend and stop internal workers (single-threaded until
        /// SetThreadCount() is called).
        void ClearExternalBackend();

        /// Returns true if an external host-engine backend is currently active.
        bool HasExternalBackend() const {
            return m_hasExternalBackend.load(std::memory_order_acquire);
        }

        /// Explicitly stop and join all internal worker threads.
        /// Safe to call multiple times and recommended before DLL unload / process exit.
        void Shutdown();

        /// Returns total active threads (1 main + N-1 workers).
        uint32_t GetThreadCount() const {
            if (m_hasExternalBackend.load(std::memory_order_acquire) && m_backend.getThreadCount) {
                uint32_t n = m_backend.getThreadCount(m_backend.userData);
                return n > 0 ? n : 1u;
            }
            return m_totalThreads.load(std::memory_order_acquire);
        }

        /// Returns number of background worker threads (GetThreadCount() - 1).
        uint32_t GetWorkerCount() const {
            uint32_t n = GetThreadCount();
            return n > 1 ? n - 1 : 0;
        }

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

            const uint32_t totalThreads = GetThreadCount();
            if (totalThreads <= 1 || count <= grainSize) {
                fn(0u, count, 0u);
                return;
            }

            const uint32_t numChunks = (count + grainSize - 1u) / grainSize;
            if (numChunks <= 1) {
                fn(0u, count, 0u);
                return;
            }

            if (m_hasExternalBackend.load(std::memory_order_acquire)) {
                if (m_backend.parallelFor) {
                    auto chunkTrampoline = [](void* ctx, uint32_t s, uint32_t e, uint32_t c) {
                        (*static_cast<Fn*>(ctx))(s, e, c);
                    };
                    m_backend.parallelFor(m_backend.userData, count, grainSize, chunkTrampoline, &fn);
                    return;
                }
                if (!m_backend.submit || !m_backend.wait) {
                    fn(0u, count, 0u);
                    return;
                }
            } else {
                EnsureStarted();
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
            const uint32_t workerCount = totalThreads > 1 ? totalThreads - 1 : 0;
            const uint32_t workersToWake = (numChunks - 1u < workerCount) ? (numChunks - 1u) : workerCount;
            JobCounter counter;
            counter.remaining.store(static_cast<int32_t>(workersToWake), std::memory_order_release);

            if (m_hasExternalBackend.load(std::memory_order_acquire)) {
                for (uint32_t i = 0; i < workersToWake; ++i) {
                    m_backend.submit(m_backend.userData, trampoline, &state, &counter);
                }
                trampoline(&state, 0u);
                m_backend.wait(m_backend.userData, &counter);
            } else {
                for (uint32_t i = 0; i < workersToWake; ++i) {
                    SubmitNoIncrement(trampoline, &state, &counter);
                }
                // Main thread participates immediately
                trampoline(&state, 0u);
                // Wait for any remaining worker tasks (helping execute other jobs if needed)
                Wait(&counter);
            }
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

        void EnsureStarted();
        void StartWorkersLocked(uint32_t totalThreads);
        void StopWorkersLocked();
        void SubmitNoIncrement(JobFunction fn, void* userData, JobCounter* counter);
        bool TryExecuteOne(uint32_t workerIndex);
        void WorkerLoop(uint32_t workerIndex);

        std::atomic<uint32_t> m_totalThreads{1};
        std::atomic<bool> m_hasExternalBackend{false};
        JobSystemBackend m_backend{};

        struct Impl;
        Impl* m_impl = nullptr;
    };

} // namespace Velox
