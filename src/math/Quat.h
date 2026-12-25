#pragma once

/**
 * @file Quat.h
 * @brief Quaternion type for 3D orientation, rotation, Slerp, and angular velocity integration.
 */

#include "Vec3.h"
#include "Mat3.h"
#include <cmath>
#include <iostream>
#include <algorithm>

namespace Velox {

    /// Unit quaternion representing a 3D rotation in (w, x, y, z) order.
    struct Quat {
        Real w, x, y, z;

        Quat() : w(1), x(0), y(0), z(0) {}
        Quat(Real _w, Real _x, Real _y, Real _z) : w(_w), x(_x), y(_y), z(_z) {}

        /// Hamilton product — composes this rotation with `other` (this applied after other).
        Quat operator*(const Quat& other) const {
            return Quat(
                w * other.w - x * other.x - y * other.y - z * other.z,
                w * other.x + x * other.w + y * other.z - z * other.y,
                w * other.y - x * other.z + y * other.w + z * other.x,
                w * other.z + x * other.y - y * other.x + z * other.w
            );
        }

        Quat operator+(const Quat& o) const { return Quat(w + o.w, x + o.x, y + o.y, z + o.z); }
        Quat operator-(const Quat& o) const { return Quat(w - o.w, x - o.x, y - o.y, z - o.z); }
        Quat operator*(Real s) const { return Quat(w * s, x * s, y * s, z * s); }
        Quat operator/(Real s) const {
            Real inv = (s != 0) ? 1.0f / s : 0.0f;
            return Quat(w * inv, x * inv, y * inv, z * inv);
        }

        /// Rotates vector `v` by this quaternion.
        Vec3 Rotate(const Vec3& v) const {
            Vec3 u(x, y, z);
            Real s = w;
            return u * (2.0f * u.Dot(v))
                 + v * (s * s - u.Dot(u))
                 + u.Cross(v) * (2.0f * s);
        }

        /// Inverse rotation (rotates vector `v` by the conjugate of this quaternion).
        Vec3 Unrotate(const Vec3& v) const {
            return Conjugate().Rotate(v);
        }

        /// Quaternion conjugate (reverses rotation direction if normalized).
        Quat Conjugate() const {
            return Quat(w, -x, -y, -z);
        }

        /// Quaternion inverse.
        Quat Inverse() const {
            Real magSq = w * w + x * x + y * y + z * z;
            if (magSq > 1e-7f) {
                Real inv = 1.0f / magSq;
                return Quat(w * inv, -x * inv, -y * inv, -z * inv);
            }
            return Identity();
        }

        Real Dot(const Quat& o) const {
            return w * o.w + x * o.x + y * o.y + z * o.z;
        }

        Real MagnitudeSquared() const {
            return w * w + x * x + y * y + z * z;
        }

        Real Magnitude() const {
            return std::sqrt(MagnitudeSquared());
        }

        /// Normalizes this quaternion to unit length in place.
        void Normalize() {
            Real mag = Magnitude();
            if (mag > 1e-6f) {
                Real inv = 1.0f / mag;
                w *= inv; x *= inv; y *= inv; z *= inv;
            } else {
                *this = Identity();
            }
        }

        Quat Normalized() const {
            Quat q = *this;
            q.Normalize();
            return q;
        }

        /// Angular velocity integration: q(t + dt) = Normalize(q(t) + 0.5 * dt * [0, omega] * q(t))
        void IntegrateAngularVelocity(const Vec3& omega, Real dt) {
            Quat spin(0, omega.x, omega.y, omega.z);
            *this = *this + (spin * *this) * (0.5f * dt);
            Normalize();
        }

        /// Create from axis and angle (in radians)
        static Quat FromAxisAngle(const Vec3& axis, Real angle) {
            Vec3 normAxis = axis.Normalized();
            Real halfAngle = angle * 0.5f;
            Real s = std::sin(halfAngle);
            return Quat(std::cos(halfAngle), normAxis.x * s, normAxis.y * s, normAxis.z * s);
        }

        /// Convert to axis and angle (in radians)
        void ToAxisAngle(Vec3& outAxis, Real& outAngle) const {
            Quat q = Normalized();
            outAngle = 2.0f * std::acos(std::clamp(q.w, -1.0f, 1.0f));
            Real s = std::sqrt(std::max(0.0f, 1.0f - q.w * q.w));
            if (s < 1e-5f) {
                outAxis = Vec3(1, 0, 0);
            } else {
                outAxis = Vec3(q.x / s, q.y / s, q.z / s);
            }
        }

        /// Create from Euler angles (Pitch: X, Yaw: Y, Roll: Z in radians)
        static Quat FromEuler(Real pitch, Real yaw, Real roll) {
            Real cp = std::cos(pitch * 0.5f);
            Real sp = std::sin(pitch * 0.5f);
            Real cy = std::cos(yaw * 0.5f);
            Real sy = std::sin(yaw * 0.5f);
            Real cr = std::cos(roll * 0.5f);
            Real sr = std::sin(roll * 0.5f);

            return Quat(
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy
            );
        }

        /// Convert to Euler angles (Pitch: X, Yaw: Y, Roll: Z in radians)
        Vec3 ToEuler() const {
            Vec3 euler;
            // Roll (x-axis rotation)
            Real sinr_cosp = 2.0f * (w * x + y * z);
            Real cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
            euler.x = std::atan2(sinr_cosp, cosr_cosp);

            // Pitch (y-axis rotation)
            Real sinp = 2.0f * (w * y - z * x);
            if (std::abs(sinp) >= 1.0f)
                euler.y = std::copysign(3.14159265f / 2.0f, sinp);
            else
                euler.y = std::asin(sinp);

            // Yaw (z-axis rotation)
            Real siny_cosp = 2.0f * (w * z + x * y);
            Real cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
            euler.z = std::atan2(siny_cosp, cosy_cosp);

            return euler;
        }

        /// Convert quaternion to 3x3 rotation matrix
        Mat3 ToRotationMatrix() const {
            Real x2 = x + x, y2 = y + y, z2 = z + z;
            Real xx = x * x2, xy = x * y2, xz = x * z2;
            Real yy = y * y2, yz = y * z2, zz = z * z2;
            Real wx = w * x2, wy = w * y2, wz = w * z2;

            return Mat3(
                1.0f - (yy + zz), xy - wz,          xz + wy,
                xy + wz,          1.0f - (xx + zz), yz - wx,
                xz - wy,          yz + wx,          1.0f - (xx + yy)
            );
        }

        /// Create quaternion from 3x3 rotation matrix
        static Quat FromRotationMatrix(const Mat3& mat) {
            Real trace = mat.m[0][0] + mat.m[1][1] + mat.m[2][2];
            Quat q;

            if (trace > 0.0f) {
                Real s = 0.5f / std::sqrt(trace + 1.0f);
                q.w = 0.25f / s;
                q.x = (mat.m[2][1] - mat.m[1][2]) * s;
                q.y = (mat.m[0][2] - mat.m[2][0]) * s;
                q.z = (mat.m[1][0] - mat.m[0][1]) * s;
            } else {
                if (mat.m[0][0] > mat.m[1][1] && mat.m[0][0] > mat.m[2][2]) {
                    Real s = 2.0f * std::sqrt(1.0f + mat.m[0][0] - mat.m[1][1] - mat.m[2][2]);
                    q.w = (mat.m[2][1] - mat.m[1][2]) / s;
                    q.x = 0.25f * s;
                    q.y = (mat.m[0][1] + mat.m[1][0]) / s;
                    q.z = (mat.m[0][2] + mat.m[2][0]) / s;
                } else if (mat.m[1][1] > mat.m[2][2]) {
                    Real s = 2.0f * std::sqrt(1.0f + mat.m[1][1] - mat.m[0][0] - mat.m[2][2]);
                    q.w = (mat.m[0][2] - mat.m[2][0]) / s;
                    q.x = (mat.m[0][1] + mat.m[1][0]) / s;
                    q.y = 0.25f * s;
                    q.z = (mat.m[1][2] + mat.m[2][1]) / s;
                } else {
                    Real s = 2.0f * std::sqrt(1.0f + mat.m[2][2] - mat.m[0][0] - mat.m[1][1]);
                    q.w = (mat.m[1][0] - mat.m[0][1]) / s;
                    q.x = (mat.m[0][2] + mat.m[2][0]) / s;
                    q.y = (mat.m[1][2] + mat.m[2][1]) / s;
                    q.z = 0.25f * s;
                }
            }
            q.Normalize();
            return q;
        }

        /// Spherical linear interpolation between two quaternions
        static Quat Slerp(const Quat& q1, const Quat& q2, Real t) {
            Quat q2Copy = q2;
            Real cosTheta = q1.Dot(q2);

            // If negative dot product, negate q2 to take shortest arc
            if (cosTheta < 0.0f) {
                q2Copy = Quat(-q2.w, -q2.x, -q2.y, -q2.z);
                cosTheta = -cosTheta;
            }

            // If extremely close, use linear interpolation to avoid division by zero
            if (cosTheta > 0.9995f) {
                Quat result = q1 + (q2Copy - q1) * t;
                result.Normalize();
                return result;
            }

            Real theta = std::acos(cosTheta);
            Real sinTheta = std::sin(theta);
            Real w1 = std::sin((1.0f - t) * theta) / sinTheta;
            Real w2 = std::sin(t * theta) / sinTheta;

            return (q1 * w1) + (q2Copy * w2);
        }

        Vec3 GetForward() const { return Rotate(Vec3::Forward()); }
        Vec3 GetUp() const { return Rotate(Vec3::Up()); }
        Vec3 GetRight() const { return Rotate(Vec3::Right()); }

        static Quat Identity() { return Quat(1, 0, 0, 0); }
    };

    inline Quat operator*(Real s, const Quat& q) { return q * s; }

    inline std::ostream& operator<<(std::ostream& os, const Quat& q) {
        return os << "Quat(" << q.w << ", " << q.x << ", " << q.y << ", " << q.z << ")";
    }

}