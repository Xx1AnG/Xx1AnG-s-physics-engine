#pragma once

#include <cmath>

#include "mpe/Math/Vec3.h"

namespace mpe {

struct Quat {
    float w;
    float x;
    float y;
    float z;

    constexpr Quat() : w(1.0f), x(0.0f), y(0.0f), z(0.0f) {}
    constexpr Quat(float wValue, float xValue, float yValue, float zValue)
        : w(wValue), x(xValue), y(yValue), z(zValue) {}

    static constexpr Quat identity() {
        return Quat();
    }

    static Quat fromAxisAngle(const Vec3& axis, float angleRadians) {
        const Vec3 normalizedAxis = axis.normalized();
        const float halfAngle = 0.5f * angleRadians;
        const float s = std::sin(halfAngle);
        return Quat(std::cos(halfAngle),
                    normalizedAxis.x * s,
                    normalizedAxis.y * s,
                    normalizedAxis.z * s);
    }

    constexpr Quat operator+(const Quat& rhs) const {
        return Quat(w + rhs.w, x + rhs.x, y + rhs.y, z + rhs.z);
    }

    constexpr Quat operator*(float scalar) const {
        return Quat(w * scalar, x * scalar, y * scalar, z * scalar);
    }

    constexpr Quat operator*(const Quat& rhs) const {
        return Quat(
            w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
            w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
            w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
            w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w);
    }

    constexpr Quat conjugated() const {
        return Quat(w, -x, -y, -z);
    }

    constexpr Vec3 rotate(const Vec3& value) const {
        const Quat rotated = (*this) * Quat(0.0f, value.x, value.y, value.z) * conjugated();
        return Vec3(rotated.x, rotated.y, rotated.z);
    }

    Quat& operator+=(const Quat& rhs) {
        w += rhs.w;
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    float lengthSquared() const {
        return w * w + x * x + y * y + z * z;
    }

    float length() const {
        return std::sqrt(lengthSquared());
    }

    void normalize() {
        const float len = length();
        if (len <= 0.0f) {
            *this = Quat();
            return;
        }

        w /= len;
        x /= len;
        y /= len;
        z /= len;
    }

    Quat normalized() const {
        Quat result = *this;
        result.normalize();
        return result;
    }
};

constexpr Quat operator*(float scalar, const Quat& value) {
    return value * scalar;
}

} // namespace mpe
