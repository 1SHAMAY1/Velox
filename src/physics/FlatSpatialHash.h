#pragma once

/**
 * @file FlatSpatialHash.h
 * @brief Compact 2-pass Counting-Sort CSR Spatial Hash Grid (~32 KB for 1k bodies).
 *
 * Eliminates the legacy 4.2 MB fixed SpatialGridCell array and zero-drop entity storage:
 *  - Power-of-two bucket table (bitmask hash, no integer modulo)
 *  - Counting-sort CSR layout: m_cellOffsets[tableSize + 1] + packed m_entries[]
 *  - Zero 128-entity cell overflow drops
 *  - Accelerated 2D Amanatides-Woo DDA grid raycast
 */

#include "../math/Vec2.h"
#include "../core/Containers.h"
#include <cstdint>
#include <cmath>
#include <cstring>
#include <algorithm>

namespace Velox {

    struct AABB {
        Vec2 min;
        Vec2 max;

        AABB() : min(0.0f, 0.0f), max(0.0f, 0.0f) {}
        AABB(const Vec2& minVal, const Vec2& maxVal) : min(minVal), max(maxVal) {}

        inline bool Overlaps(const AABB& other) const {
            return !(max.x < other.min.x || min.x > other.max.x ||
                     max.y < other.min.y || min.y > other.max.y);
        }
    };

    class FlatSpatialHash {
    public:
        explicit FlatSpatialHash(Real cellSize = 48.0f, uint32_t tableSize = 4096u)
            : m_cellSize(cellSize), m_invCellSize(1.0f / cellSize),
              m_tableSize(tableSize), m_tableMask(tableSize - 1u) {
            m_cellOffsets.Resize(m_tableSize + 1u);
            m_cellCounts.Resize(m_tableSize);
            m_pendingCells.Reserve(2048);
            m_pendingEntities.Reserve(2048);
            m_entries.Reserve(2048);
            Clear();
        }

        bool IsBuilt() const { return m_isBuilt; }

        void Clear() {
            m_pendingCells.Clear();
            m_pendingEntities.Clear();
            m_entries.Clear();
            m_isBuilt = false;
            std::memset(m_cellCounts.Data(), 0, m_tableSize * sizeof(uint32_t));
        }

        void SetCellSize(Real cellSize) {
            m_cellSize = cellSize;
            m_invCellSize = 1.0f / cellSize;
        }

        inline uint32_t Hash(int x, int y) const {
            uint32_t h = (static_cast<uint32_t>(x) * 73856093u) ^ (static_cast<uint32_t>(y) * 19349663u);
            return h & m_tableMask;
        }

        /// Stage entity into covered grid cells (Pass 1: count).
        void Insert(uint32_t entityId, const Vec2& min, const Vec2& max) {
            int minX = static_cast<int>(std::floor(min.x * m_invCellSize));
            int minY = static_cast<int>(std::floor(min.y * m_invCellSize));
            int maxX = static_cast<int>(std::floor(max.x * m_invCellSize));
            int maxY = static_cast<int>(std::floor(max.y * m_invCellSize));

            // Clamp pathological giant static floors to a reasonable span
            if (maxX - minX > 128) maxX = minX + 128;
            if (maxY - minY > 128) maxY = minY + 128;

            for (int y = minY; y <= maxY; ++y) {
                for (int x = minX; x <= maxX; ++x) {
                    uint32_t cellIdx = Hash(x, y);
                    m_cellCounts[cellIdx]++;
                    m_pendingCells.PushBack(cellIdx);
                    m_pendingEntities.PushBack(entityId);
                }
            }
        }

        /// Finalize CSR layout (Pass 2: prefix sum + linear scatter).
        void Build() {
            uint32_t running = 0;
            for (uint32_t i = 0; i < m_tableSize; ++i) {
                m_cellOffsets[i] = running;
                running += m_cellCounts[i];
            }
            m_cellOffsets[m_tableSize] = running;

            m_entries.Resize(running);
            // Reuse m_cellCounts as write cursor (restore/zero in Clear)
            std::memcpy(m_cellCounts.Data(), m_cellOffsets.Data(), m_tableSize * sizeof(uint32_t));

            const size_t total = m_pendingCells.Size();
            const uint32_t* cells = m_pendingCells.Data();
            const uint32_t* ents = m_pendingEntities.Data();
            uint32_t* cursors = m_cellCounts.Data();
            uint32_t* out = m_entries.Data();

            for (size_t i = 0; i < total; ++i) {
                out[cursors[cells[i]]++] = ents[i];
            }
            m_isBuilt = true;
        }

        template <typename Callback>
        void Query(const Vec2& min, const Vec2& max, Callback&& callback) const {
            if (!m_isBuilt || m_entries.IsEmpty()) return;

            int minX = static_cast<int>(std::floor(min.x * m_invCellSize));
            int minY = static_cast<int>(std::floor(min.y * m_invCellSize));
            int maxX = static_cast<int>(std::floor(max.x * m_invCellSize));
            int maxY = static_cast<int>(std::floor(max.y * m_invCellSize));

            if (maxX - minX > 128) maxX = minX + 128;
            if (maxY - minY > 128) maxY = minY + 128;

            const uint32_t* offsets = m_cellOffsets.Data();
            const uint32_t* entries = m_entries.Data();

            for (int y = minY; y <= maxY; ++y) {
                for (int x = minX; x <= maxX; ++x) {
                    uint32_t cellIdx = Hash(x, y);
                    uint32_t begin = offsets[cellIdx];
                    uint32_t end = offsets[cellIdx + 1];
                    for (uint32_t i = begin; i < end; ++i) {
                        if (!callback(entries[i])) return;
                    }
                }
            }
        }

        /// 2D Amanatides-Woo DDA grid raycast.
        /// Callback signature: Real(uint32_t entityId, Real currentMaxDist) -> newMaxDist.
        template <typename Callback>
        void Raycast(const Vec2& start, const Vec2& dir, Real maxDist, Callback&& callback) const {
            if (!m_isBuilt || m_entries.IsEmpty() || maxDist <= 0.0f) return;

            int x = static_cast<int>(std::floor(start.x * m_invCellSize));
            int y = static_cast<int>(std::floor(start.y * m_invCellSize));

            int stepX = (dir.x > 0.0f) ? 1 : (dir.x < 0.0f ? -1 : 0);
            int stepY = (dir.y > 0.0f) ? 1 : (dir.y < 0.0f ? -1 : 0);

            Real tDeltaX = (stepX != 0) ? std::abs(m_cellSize / dir.x) : 1e30f;
            Real tDeltaY = (stepY != 0) ? std::abs(m_cellSize / dir.y) : 1e30f;

            Real nextBoundaryX = (stepX > 0) ? ((x + 1) * m_cellSize) : (x * m_cellSize);
            Real nextBoundaryY = (stepY > 0) ? ((y + 1) * m_cellSize) : (y * m_cellSize);

            Real tMaxX = (stepX != 0) ? ((nextBoundaryX - start.x) / dir.x) : 1e30f;
            Real tMaxY = (stepY != 0) ? ((nextBoundaryY - start.y) / dir.y) : 1e30f;

            Real currentMax = maxDist;
            Real tCurrent = 0.0f;

            const uint32_t* offsets = m_cellOffsets.Data();
            const uint32_t* entries = m_entries.Data();

            while (tCurrent <= currentMax) {
                uint32_t cellIdx = Hash(x, y);
                uint32_t begin = offsets[cellIdx];
                uint32_t end = offsets[cellIdx + 1];
                for (uint32_t i = begin; i < end; ++i) {
                    currentMax = callback(entries[i], currentMax);
                    if (currentMax <= 0.0f) return;
                }

                if (tMaxX < tMaxY) {
                    tCurrent = tMaxX;
                    tMaxX += tDeltaX;
                    x += stepX;
                } else {
                    tCurrent = tMaxY;
                    tMaxY += tDeltaY;
                    y += stepY;
                }
            }
        }

    private:
        Real m_cellSize;
        Real m_invCellSize;
        uint32_t m_tableSize;
        uint32_t m_tableMask;
        bool m_isBuilt = false;

        PodVector<uint32_t> m_cellCounts;
        PodVector<uint32_t> m_cellOffsets;
        PodVector<uint32_t> m_pendingCells;
        PodVector<uint32_t> m_pendingEntities;
        PodVector<uint32_t> m_entries;
    };

} // namespace Velox
