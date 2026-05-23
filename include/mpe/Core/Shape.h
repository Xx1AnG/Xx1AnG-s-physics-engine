#pragma once

namespace mpe {

enum class ShapeType {
    Sphere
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

} // namespace mpe
