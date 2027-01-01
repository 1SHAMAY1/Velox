#pragma once

/**
 * @file Vec3.h
 * @brief 3D vector type with SIMD optimizations for Velox 3D physics engine.
 */

#include <velox/Types.h>
#include <cmath>
#include <iostream>
#include <algorithm>

#if defined(VELOX_SIMD) && (defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86))
#define VELOX_USE_SSE 1
#include <xmmintrin.h>
#include <emmintrin.h>
#include <smmintrin.h>
#endif

namespace Velox {

    /// A 3-component vector with SIMD acceleration and geometric operations.
    struct Vec3 {
        Real x, y, z;

        Vec3() : x(0), y(0), z(0) {}
        Vec3(Real _x, Real _y, Real _z) : x(_x), y(_y), z(_z) {}
        explicit Vec3(Real scalar) : x(scalar), y(scalar), z(scalar) {}

#ifdef VELOX_USE_SSE
        Vec3 operator+(const Vec3& other) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_add_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3 operator-(const Vec3& other) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_sub_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3 operator*(Real scalar) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set1_ps(scalar);
            __m128 r = _mm_mul_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3 operator*(const Vec3& other) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_mul_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3 operator/(Real scalar) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set1_ps(scalar);
            __m128 r = _mm_div_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3 operator/(const Vec3& other) const {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_div_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            return Vec3(res[0], res[1], res[2]);
        }

        Vec3& operator+=(const Vec3& other) {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_add_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            x = res[0]; y = res[1]; z = res[2];
            return *this;
        }

        Vec3& operator-=(const Vec3& other) {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set_ps(0.0f, other.z, other.y, other.x);
            __m128 r = _mm_sub_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            x = res[0]; y = res[1]; z = res[2];
            return *this;
        }

        Vec3& operator*=(Real scalar) {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set1_ps(scalar);
            __m128 r = _mm_mul_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            x = res[0]; y = res[1]; z = res[2];
            return *this;
        }

        Vec3& operator/=(Real scalar) {
            __m128 a = _mm_set_ps(0.0f, z, y, x);
            __m128 b = _mm_set1_ps(scalar);
            __m128 r = _mm_div_ps(a, b);
            alignas(16) float res[4];
            _mm_store_ps(res, r);
            x = res[0]; y = res[1]; z = res[2];
            return *this;
        }

        Real Dot(const Vec3& other) const {
            return x * other.x + y * other.y + z * other.z;
        }

#else
        Vec3 operator+(const Vec3& other) const { return Vec3(x + other.x, y + other.y, z + other.z); }
        Vec3 operator-(const Vec3& other) const { return Vec3(x - other.x, y - other.y, z - other.z); }
        Vec3 operator*(Real scalar) const { return Vec3(x * scalar, y * scalar, z * scalar); }
        Vec3 operator*(const Vec3& other) const { return Vec3(x * other.x, y * other.y, z * other.z); }
        Vec3 operator/(Real scalar) const { return Vec3(x / scalar, y / scalar, z / scalar); }
        Vec3 operator/(const Vec3& other) const { return Vec3(x / other.x, y / other.y, z / other.z); }

        Vec3& operator+=(const Vec3& other) { x += other.x; y += other.y; z += other.z; return *this; }
        Vec3& operator-=(const Vec3& other) { x -= other.x; y -= other.y; z -= other.z; return *this; }
        Vec3& operator*=(Real scalar) { x *= scalar; y *= scalar; z *= scalar; return *this; }
        Vec3& operator/=(Real scalar) { x /= scalar; y /= scalar; z /= scalar; return *this; }

        Real Dot(const Vec3& other) const { return x * other.x + y * other.y + z * other.z; }
#endif

        Vec3 operator-() const { return Vec3(-x, -y, -z); }

        /// Cross product
        Vec3 Cross(const Vec3& other) const {
            return Vec3(
                y * other.z - z * other.y,
                z * other.x - x * other.z,
                x * other.y - y * other.x
            );
        }

        Real MagnitudeSquared() const { return x * x + y * y + z * z; }
        Real Magnitude() const { return std::sqrt(MagnitudeSquared()); }

        Vec3 Normalized() const {
            Real mag = Magnitude();
            if (mag > 1e-6f) return *this / mag;
            return Vec3(0, 0, 0);
        }

        Real Distance(const Vec3& other) const { return (*this - other).Magnitude(); }
        Real DistanceSquared(const Vec3& other) const { return (*this - other).MagnitudeSquared(); }

        /// Reflect this vector about a normal
        Vec3 Reflect(const Vec3& normal) const {
            return *this - normal * (2.0f * this->Dot(normal));
        }

        /// Project this vector onto another vector
        Vec3 ProjectOnto(const Vec3& target) const {
            Real d = target.MagnitudeSquared();
            if (d < 1e-6f) return Vec3::Zero();
            return target * (this->Dot(target) / d);
        }

        /// Linear interpolation between this and other
        Vec3 Lerp(const Vec3& other, Real t) const {
            return *this + (other - *this) * t;
        }

        /// Component-wise minimum
        Vec3 Min(const Vec3& other) const {
            return Vec3(std::min(x, other.x), std::min(y, other.y), std::min(z, other.z));
        }

        /// Component-wise maximum
        Vec3 Max(const Vec3& other) const {
            return Vec3(std::max(x, other.x), std::max(y, other.y), std::max(z, other.z));
        }

        /// Component-wise absolute value
        Vec3 Abs() const {
            return Vec3(std::abs(x), std::abs(y), std::abs(z));
        }

        bool IsNearlyZero(Real tolerance = 1e-5f) const {
            return std::abs(x) < tolerance && std::abs(y) < tolerance && std::abs(z) < tolerance;
        }

        bool operator==(const Vec3& other) const {
            return std::abs(x - other.x) < 1e-5f &&
                   std::abs(y - other.y) < 1e-5f &&
                   std::abs(z - other.z) < 1e-5f;
        }

        bool operator!=(const Vec3& other) const {
            return !(*this == other);
        }

        Real& operator[](size_t index) {
            return (&x)[index];
        }

        const Real& operator[](size_t index) const {
            return (&x)[index];
        }

        static Vec3 Zero() { return Vec3(0, 0, 0); }
        static Vec3 One() { return Vec3(1, 1, 1); }
        static Vec3 UnitX() { return Vec3(1, 0, 0); }
        static Vec3 UnitY() { return Vec3(0, 1, 0); }
        static Vec3 UnitZ() { return Vec3(0, 0, 1); }
        static Vec3 Up() { return Vec3(0, 1, 0); }
        static Vec3 Down() { return Vec3(0, -1, 0); }
        static Vec3 Right() { return Vec3(1, 0, 0); }
        static Vec3 Left() { return Vec3(-1, 0, 0); }
        static Vec3 Forward() { return Vec3(0, 0, 1); }
        static Vec3 Backward() { return Vec3(0, 0, -1); }
    };

    inline Vec3 operator*(Real scalar, const Vec3& v) { return v * scalar; }

    inline std::ostream& operator<<(std::ostream& os, const Vec3& v) {
        return os << "Vec3(" << v.x << ", " << v.y << ", " << v.z << ")";
    }

}