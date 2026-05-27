#pragma once

#include "mpe/Math/Vec3.h"

namespace mpe {

enum class ShapeType {
    Sphere,
    Plane,
    Box,
    Capsule
};

class Shape {
public:
    explicit Shape(ShapeType type) : m_type(type) {}
    virtual ~Shape() = default;

    ShapeType getType() const {
        return m_type;
    }

private:
    ShapeType m_type;
};

class SphereShape final : public Shape {
public:
    explicit SphereShape(float radiusValue)
        : Shape(ShapeType::Sphere), radius(radiusValue) {}

    float radius;
};

class PlaneShape final : public Shape {
public:
    PlaneShape(const Vec3& normalValue, float offsetValue)
        : Shape(ShapeType::Plane),
          normal(normalValue.normalized()),
          offset(offsetValue) {
        if (normal.lengthSquared() <= 0.0f) {
            normal = Vec3(0.0f, 1.0f, 0.0f);
        }
    }

    Vec3 normal;
    float offset;
};

class BoxShape final : public Shape {
public:
    explicit BoxShape(const Vec3& halfExtentsValue)
        : Shape(ShapeType::Box),
          halfExtents(halfExtentsValue) {}

    Vec3 halfExtents;
};

class CapsuleShape final : public Shape {
public:
    CapsuleShape(float radiusValue, float halfHeightValue)
        : Shape(ShapeType::Capsule),
          radius(radiusValue),
          halfHeight(halfHeightValue) {}

    float radius;
    float halfHeight;
};

} // namespace mpe
