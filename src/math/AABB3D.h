#pragma once

/**
 * @file AABB3D.h
 * @brief 3D Axis-Aligned Bounding Box (AABB) for spatial partitioning and broadphase queries.
 */

#include "Vec3.h"
#include "Mat3.h"
#include "Quat.h"
#include <limits>
#include <algorithm>
#include <cmath>

namespace Velox {

    struct AABB3D {
        Vec3 min;
        Vec3 max;

        AABB3D()
            : min(std::numeric_limits<Real>::max(), std::numeric_limits<Real>::max(), std::numeric_limits<Real>::max()),
              max(-std::numeric_limits<Real>::max(), -std::numeric_limits<Real>::max(), -std::numeric_limits<Real>::max()) {}

        AABB3D(const Vec3& _min, const Vec3& _max) : min(_min), max(_max) {}

        static AABB3D FromCenterExtents(const Vec3& center, const Vec3& halfExtents) {
            return AABB3D(center - halfExtents, center + halfExtents);
        }

        Vec3 Center() const { return (min + max) * 0.5f; }
        Vec3 Extents() const { return max - min; }
        Vec3 HalfExtents() const { return (max - min) * 0.5f; }

        Real Volume() const {
            Vec3 d = Extents();
            return d.x * d.y * d.z;
        }

        Real SurfaceArea() const {
            Vec3 d = Extents();
            return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
        }

        bool IsValid() const {
            return min.x <= max.x && min.y <= max.y && min.z <= max.z;
        }

        bool Contains(const Vec3& point) const {
            return point.x >= min.x && point.x <= max.x &&
                   point.y >= min.y && point.y <= max.y &&
                   point.z >= min.z && point.z <= max.z;
        }

        bool Contains(const AABB3D& other) const {
            return min.x <= other.min.x && max.x >= other.max.x &&
                   min.y <= other.min.y && max.y >= other.max.y &&
                   min.z <= other.min.z && max.z >= other.max.z;
        }

        bool Overlaps(const AABB3D& other) const {
            if (max.x < other.min.x || min.x > other.max.x) return false;
            if (max.y < other.min.y || min.y > other.max.y) return false;
            if (max.z < other.min.z || min.z > other.max.z) return false;
            return true;
        }

        void Encapsulate(const Vec3& point) {
            min = min.Min(point);
            max = max.Max(point);
        }

        void Encapsulate(const AABB3D& other) {
            min = min.Min(other.min);
            max = max.Max(other.max);
        }

        static AABB3D Union(const AABB3D& a, const AABB3D& b) {
            return AABB3D(a.min.Min(b.min), a.max.Max(b.max));
        }

        /// Expands bounds uniformly in all directions (Fat-AABB margin)
        void Expand(Real margin) {
            min -= Vec3(margin);
            max += Vec3(margin);
        }

        void Expand(const Vec3& margin) {
            min -= margin;
            max += margin;
        }

        /// Transform this AABB (interpreted as an OBB centered at pos with rotation rot) into a new tight world AABB
        AABB3D Transformed(const Vec3& pos, const Quat& rot) const {
            Mat3 r = rot.ToRotationMatrix();
            Vec3 c = Center();
            Vec3 h = HalfExtents();

            Vec3 worldCenter = pos + rot.Rotate(c);
            Vec3 worldHalfExtents(
                std::abs(r.m[0][0]) * h.x + std::abs(r.m[0][1]) * h.y + std::abs(r.m[0][2]) * h.z,
                std::abs(r.m[1][0]) * h.x + std::abs(r.m[1][1]) * h.y + std::abs(r.m[1][2]) * h.z,
                std::abs(r.m[2][0]) * h.x + std::abs(r.m[2][1]) * h.y + std::abs(r.m[2][2]) * h.z
            );

            return AABB3D::FromCenterExtents(worldCenter, worldHalfExtents);
        }

        /// Fast branchless slab raycast
        bool Raycast(const Vec3& rayOrigin, const Vec3& rayDir, Real maxDist, Real& hitT) const {
            Real tmin = 0.0f;
            Real tmax = maxDist;

            for (int i = 0; i < 3; ++i) {
                if (std::abs(rayDir[i]) < 1e-7f) {
                    // Parallel ray
                    if (rayOrigin[i] < min[i] || rayOrigin[i] > max[i]) return false;
                } else {
                    Real invD = 1.0f / rayDir[i];
                    Real t1 = (min[i] - rayOrigin[i]) * invD;
                    Real t2 = (max[i] - rayOrigin[i]) * invD;

                    if (t1 > t2) std::swap(t1, t2);

                    tmin = std::max(tmin, t1);
                    tmax = std::min(tmax, t2);

                    if (tmin > tmax) return false;
                }
            }

            hitT = tmin;
            return true;
        }
    };

}
