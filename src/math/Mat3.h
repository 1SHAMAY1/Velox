#pragma once

/**
 * @file Mat3.h
 * @brief 3x3 Matrix type for 3D rotations, transformations, and inertia tensors.
 */

#include "Vec3.h"
#include <cmath>
#include <iostream>
#include <algorithm>

namespace Velox {

    struct Quat;

    /// 3x3 Matrix stored in row-major order:
    /// [ m00, m01, m02 ]
    /// [ m10, m11, m12 ]
    /// [ m20, m21, m22 ]
    struct Mat3 {
        Real m[3][3];

        Mat3() {
            m[0][0] = 0; m[0][1] = 0; m[0][2] = 0;
            m[1][0] = 0; m[1][1] = 0; m[1][2] = 0;
            m[2][0] = 0; m[2][1] = 0; m[2][2] = 0;
        }

        Mat3(Real m00, Real m01, Real m02,
             Real m10, Real m11, Real m12,
             Real m20, Real m21, Real m22) {
            m[0][0] = m00; m[0][1] = m01; m[0][2] = m02;
            m[1][0] = m10; m[1][1] = m11; m[1][2] = m12;
            m[2][0] = m20; m[2][1] = m21; m[2][2] = m22;
        }

        Mat3(const Vec3& row0, const Vec3& row1, const Vec3& row2) {
            m[0][0] = row0.x; m[0][1] = row0.y; m[0][2] = row0.z;
            m[1][0] = row1.x; m[1][1] = row1.y; m[1][2] = row1.z;
            m[2][0] = row2.x; m[2][1] = row2.y; m[2][2] = row2.z;
        }

        static Mat3 Identity() {
            return Mat3(
                1, 0, 0,
                0, 1, 0,
                0, 0, 1
            );
        }

        static Mat3 Diagonal(Real d0, Real d1, Real d2) {
            return Mat3(
                d0, 0,  0,
                0,  d1, 0,
                0,  0,  d2
            );
        }

        static Mat3 Diagonal(const Vec3& v) {
            return Diagonal(v.x, v.y, v.z);
        }

        Vec3 GetRow(int i) const {
            return Vec3(m[i][0], m[i][1], m[i][2]);
        }

        void SetRow(int i, const Vec3& row) {
            m[i][0] = row.x; m[i][1] = row.y; m[i][2] = row.z;
        }

        Vec3 GetColumn(int j) const {
            return Vec3(m[0][j], m[1][j], m[2][j]);
        }

        void SetColumn(int j, const Vec3& col) {
            m[0][j] = col.x; m[1][j] = col.y; m[2][j] = col.z;
        }

        Mat3 operator+(const Mat3& o) const {
            Mat3 res;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    res.m[r][c] = m[r][c] + o.m[r][c];
            return res;
        }

        Mat3 operator-(const Mat3& o) const {
            Mat3 res;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    res.m[r][c] = m[r][c] - o.m[r][c];
            return res;
        }

        Mat3 operator*(Real s) const {
            Mat3 res;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    res.m[r][c] = m[r][c] * s;
            return res;
        }

        Mat3 operator/(Real s) const {
            Mat3 res;
            Real inv = (s != 0) ? 1.0f / s : 0.0f;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    res.m[r][c] = m[r][c] * inv;
            return res;
        }

        Mat3 operator*(const Mat3& o) const {
            Mat3 res;
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    res.m[r][c] = m[r][0] * o.m[0][c] +
                                  m[r][1] * o.m[1][c] +
                                  m[r][2] * o.m[2][c];
                }
            }
            return res;
        }

        Vec3 operator*(const Vec3& v) const {
            return Vec3(
                m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
            );
        }

        Mat3 Transpose() const {
            return Mat3(
                m[0][0], m[1][0], m[2][0],
                m[0][1], m[1][1], m[2][1],
                m[0][2], m[1][2], m[2][2]
            );
        }

        Real Determinant() const {
            return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                   m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                   m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        }

        Mat3 Inverse() const {
            Real det = Determinant();
            if (std::abs(det) < 1e-7f) {
                return Mat3(); // Singular / non-invertible
            }

            Real invDet = 1.0f / det;
            Mat3 res;
            res.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * invDet;
            res.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * invDet;
            res.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet;

            res.m[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * invDet;
            res.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet;
            res.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * invDet;

            res.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * invDet;
            res.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * invDet;
            res.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet;

            return res;
        }

        /// Skew-symmetric (cross product) matrix such that Skew(v) * u == v.Cross(u)
        static Mat3 SkewSymmetric(const Vec3& v) {
            return Mat3(
                 0.0f, -v.z,   v.y,
                 v.z,   0.0f, -v.x,
                -v.y,   v.x,   0.0f
            );
        }

        // ====================================================================
        // 3D Inertia Tensor Generators (Local Body Space)
        // ====================================================================

        /// Inertia tensor for a solid cuboid/box centered at origin with half-extents
        static Mat3 BoxInertia(Real mass, const Vec3& halfExtents) {
            if (mass <= 0.0f) return Mat3();
            Real factor = (1.0f / 3.0f) * mass;
            Real x2 = halfExtents.x * halfExtents.x;
            Real y2 = halfExtents.y * halfExtents.y;
            Real z2 = halfExtents.z * halfExtents.z;
            return Diagonal(factor * (y2 + z2), factor * (x2 + z2), factor * (x2 + y2));
        }

        /// Inertia tensor for a solid sphere
        static Mat3 SphereInertia(Real mass, Real radius) {
            if (mass <= 0.0f) return Mat3();
            Real i = (2.0f / 5.0f) * mass * radius * radius;
            return Diagonal(i, i, i);
        }

        /// Inertia tensor for a hollow sphere shell
        static Mat3 HollowSphereInertia(Real mass, Real radius) {
            if (mass <= 0.0f) return Mat3();
            Real i = (2.0f / 3.0f) * mass * radius * radius;
            return Diagonal(i, i, i);
        }

        /// Inertia tensor for a solid cylinder aligned along Y axis
        static Mat3 CylinderInertia(Real mass, Real radius, Real halfHeight) {
            if (mass <= 0.0f) return Mat3();
            Real r2 = radius * radius;
            Real h2 = (halfHeight * 2.0f) * (halfHeight * 2.0f);
            Real iY = 0.5f * mass * r2;
            Real iXZ = (1.0f / 12.0f) * mass * (3.0f * r2 + h2);
            return Diagonal(iXZ, iY, iXZ);
        }

        /// Inertia tensor for a solid capsule aligned along Y axis
        static Mat3 CapsuleInertia(Real mass, Real radius, Real halfHeight) {
            if (mass <= 0.0f) return Mat3();
            Real cylHeight = halfHeight * 2.0f;
            Real cylVolume = 3.14159265f * radius * radius * cylHeight;
            Real hemVolume = (2.0f / 3.0f) * 3.14159265f * radius * radius * radius;
            Real totalVolume = cylVolume + 2.0f * hemVolume;
            if (totalVolume <= 0.0f) return SphereInertia(mass, radius);

            Real cylMass = mass * (cylVolume / totalVolume);
            Real hemMass = mass * (hemVolume / totalVolume);

            Real r2 = radius * radius;
            Real h2 = cylHeight * cylHeight;

            Real iY = 0.5f * cylMass * r2 + 2.0f * (2.0f / 5.0f) * hemMass * r2;
            Real iXZ = (1.0f / 12.0f) * cylMass * (3.0f * r2 + h2) +
                       2.0f * hemMass * ((2.0f / 5.0f) * r2 + 0.5f * cylHeight * cylHeight + (3.0f / 8.0f) * radius * cylHeight);

            return Diagonal(iXZ, iY, iXZ);
        }

        /// Transform an inverse body-space inertia tensor into world space:
        /// I_world_inv = R * I_body_inv * R^T
        static Mat3 TransformInertiaInv(const Mat3& bodyInertiaInv, const Mat3& rotMatrix) {
            return rotMatrix * bodyInertiaInv * rotMatrix.Transpose();
        }
    };

    inline Mat3 operator*(Real s, const Mat3& m) { return m * s; }

}
