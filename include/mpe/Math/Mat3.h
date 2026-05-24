#pragma once

#include "mpe/Math/Vec3.h"

namespace mpe {

struct Mat3 {
    float m00;
    float m01;
    float m02;
    float m10;
    float m11;
    float m12;
    float m20;
    float m21;
    float m22;

    constexpr Mat3()
        : m00(0.0f), m01(0.0f), m02(0.0f),
          m10(0.0f), m11(0.0f), m12(0.0f),
          m20(0.0f), m21(0.0f), m22(0.0f) {}

    constexpr Mat3(float row0Col0, float row0Col1, float row0Col2,
                   float row1Col0, float row1Col1, float row1Col2,
                   float row2Col0, float row2Col1, float row2Col2)
        : m00(row0Col0), m01(row0Col1), m02(row0Col2),
          m10(row1Col0), m11(row1Col1), m12(row1Col2),
          m20(row2Col0), m21(row2Col1), m22(row2Col2) {}

    static constexpr Mat3 identity() {
        return Mat3(
            1.0f, 0.0f, 0.0f,
            0.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 1.0f);
    }

    static constexpr Mat3 diagonal(const Vec3& value) {
        return Mat3(
            value.x, 0.0f, 0.0f,
            0.0f, value.y, 0.0f,
            0.0f, 0.0f, value.z);
    }

    static constexpr Mat3 fromColumns(const Vec3& col0, const Vec3& col1, const Vec3& col2) {
        return Mat3(
            col0.x, col1.x, col2.x,
            col0.y, col1.y, col2.y,
            col0.z, col1.z, col2.z);
    }

    constexpr Vec3 operator*(const Vec3& rhs) const {
        return Vec3(
            m00 * rhs.x + m01 * rhs.y + m02 * rhs.z,
            m10 * rhs.x + m11 * rhs.y + m12 * rhs.z,
            m20 * rhs.x + m21 * rhs.y + m22 * rhs.z);
    }

    constexpr Mat3 operator*(const Mat3& rhs) const {
        return Mat3(
            m00 * rhs.m00 + m01 * rhs.m10 + m02 * rhs.m20,
            m00 * rhs.m01 + m01 * rhs.m11 + m02 * rhs.m21,
            m00 * rhs.m02 + m01 * rhs.m12 + m02 * rhs.m22,

            m10 * rhs.m00 + m11 * rhs.m10 + m12 * rhs.m20,
            m10 * rhs.m01 + m11 * rhs.m11 + m12 * rhs.m21,
            m10 * rhs.m02 + m11 * rhs.m12 + m12 * rhs.m22,

            m20 * rhs.m00 + m21 * rhs.m10 + m22 * rhs.m20,
            m20 * rhs.m01 + m21 * rhs.m11 + m22 * rhs.m21,
            m20 * rhs.m02 + m21 * rhs.m12 + m22 * rhs.m22);
    }

    constexpr Mat3 transposed() const {
        return Mat3(
            m00, m10, m20,
            m01, m11, m21,
            m02, m12, m22);
    }
};

} // namespace mpe
