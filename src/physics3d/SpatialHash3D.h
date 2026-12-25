#pragma once

/**
 * @file SpatialHash3D.h
 * @brief High-speed 3D Flat Spatial Hash Grid for broadphase collision filtering and particle swarms.
 */

#include "../math/Vec3.h"
#include "../math/AABB3D.h"
#include <vector>
#include <cstdint>
#include <cmath>
#include <algorithm>

namespace Velox {

    struct SpatialGrid3DCell {
        static constexpr int MAX_CELL_ENTITIES = 128;
        uint16_t count = 0;
        uint32_t entities[MAX_CELL_ENTITIES];
    };

    class SpatialHash3D {
    public:
        SpatialHash3D(Real cellSize = 2.0f, int tableSize = 16384)
            : m_cellSize(cellSize), m_invCellSize(1.0f / cellSize), m_tableSize(tableSize) {
            m_cells.resize(m_tableSize);
            m_cellOccupancy.reserve(4096);
        }

        void Clear() {
            for (uint32_t cellIdx : m_cellOccupancy) {
                m_cells[cellIdx].count = 0;
            }
            m_cellOccupancy.clear();
        }

        void SetCellSize(Real cellSize) {
            if (cellSize > 1e-4f) {
                m_cellSize = cellSize;
                m_invCellSize = 1.0f / cellSize;
            }
        }

        inline uint32_t Hash(int x, int y, int z) const {
            // Fast 3D integer spatial hash (Large prime XOR mixing)
            uint32_t h = (static_cast<uint32_t>(x) * 73856093u) ^
                         (static_cast<uint32_t>(y) * 19349663u) ^
                         (static_cast<uint32_t>(z) * 83492791u);
            return h % static_cast<uint32_t>(m_tableSize);
        }

        void Insert(uint32_t entityId, const Vec3& min, const Vec3& max) {
            int minX = static_cast<int>(std::floor(min.x * m_invCellSize));
            int minY = static_cast<int>(std::floor(min.y * m_invCellSize));
            int minZ = static_cast<int>(std::floor(min.z * m_invCellSize));
            int maxX = static_cast<int>(std::floor(max.x * m_invCellSize));
            int maxY = static_cast<int>(std::floor(max.y * m_invCellSize));
            int maxZ = static_cast<int>(std::floor(max.z * m_invCellSize));

            // Clamp max span to prevent pathological giant boxes from blowing up cell traversal
            if (maxX - minX > 64) maxX = minX + 64;
            if (maxY - minY > 64) maxY = minY + 64;
            if (maxZ - minZ > 64) maxZ = minZ + 64;

            for (int z = minZ; z <= maxZ; ++z) {
                for (int y = minY; y <= maxY; ++y) {
                    for (int x = minX; x <= maxX; ++x) {
                        uint32_t cellIdx = Hash(x, y, z);
                        auto& cell = m_cells[cellIdx];
                        if (cell.count == 0) {
                            m_cellOccupancy.push_back(cellIdx);
                        }
                        if (cell.count < SpatialGrid3DCell::MAX_CELL_ENTITIES) {
                            cell.entities[cell.count++] = entityId;
                        }
                    }
                }
            }
        }

        void Insert(uint32_t entityId, const AABB3D& aabb) {
            Insert(entityId, aabb.min, aabb.max);
        }

        template <typename TCallback>
        void Query(const AABB3D& aabb, TCallback&& callback) const {
            int minX = static_cast<int>(std::floor(aabb.min.x * m_invCellSize));
            int minY = static_cast<int>(std::floor(aabb.min.y * m_invCellSize));
            int minZ = static_cast<int>(std::floor(aabb.min.z * m_invCellSize));
            int maxX = static_cast<int>(std::floor(aabb.max.x * m_invCellSize));
            int maxY = static_cast<int>(std::floor(aabb.max.y * m_invCellSize));
            int maxZ = static_cast<int>(std::floor(aabb.max.z * m_invCellSize));

            if (maxX - minX > 64) maxX = minX + 64;
            if (maxY - minY > 64) maxY = minY + 64;
            if (maxZ - minZ > 64) maxZ = minZ + 64;

            for (int z = minZ; z <= maxZ; ++z) {
                for (int y = minY; y <= maxY; ++y) {
                    for (int x = minX; x <= maxX; ++x) {
                        uint32_t cellIdx = Hash(x, y, z);
                        const auto& cell = m_cells[cellIdx];
                        for (uint16_t i = 0; i < cell.count; ++i) {
                            bool proceed = callback(cell.entities[i]);
                            if (!proceed) return;
                        }
                    }
                }
            }
        }

    private:
        Real m_cellSize;
        Real m_invCellSize;
        int m_tableSize;
        std::vector<SpatialGrid3DCell> m_cells;
        std::vector<uint32_t> m_cellOccupancy;
    };

}
