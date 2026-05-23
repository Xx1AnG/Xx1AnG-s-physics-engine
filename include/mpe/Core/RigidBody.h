#pragma once

#include <memory>

#include "mpe/Core/Shape.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

class RigidBody {
public:
    RigidBody(std::shared_ptr<Shape> shape,
              float mass,
              const Vec3& position,
              const Vec3& velocity = Vec3(),
              bool isStatic = false);

    void applyForce(const Vec3& force);
    void clearForces();

    const Vec3& getPosition() const;
    void setPosition(const Vec3& position);

    const Vec3& getVelocity() const;
    void setVelocity(const Vec3& velocity);

    const Vec3& getForce() const;
    float getMass() const;
    float getInvMass() const;
    bool isStatic() const;

    std::shared_ptr<Shape> getShape() const;

private:
    Vec3 m_position;
    Vec3 m_velocity;
    Vec3 m_force;
    float m_mass;
    float m_invMass;
    bool m_isStatic;
    std::shared_ptr<Shape> m_shape;
};

} // namespace mpe
