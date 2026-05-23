#include "mpe/Core/RigidBody.h"

#include <utility>

namespace mpe {

RigidBody::RigidBody(std::shared_ptr<Shape> shape,
                     float mass,
                     const Vec3& position,
                     const Vec3& velocity,
                     bool isStatic)
    : m_position(position),
      m_velocity(velocity),
      m_force(),
      m_mass(isStatic ? 0.0f : mass),
      m_invMass((isStatic || mass <= 0.0f) ? 0.0f : 1.0f / mass),
      m_isStatic(isStatic || mass <= 0.0f),
      m_shape(std::move(shape)) {}

void RigidBody::applyForce(const Vec3& force) {
    if (m_isStatic) {
        return;
    }

    m_force += force;
}

void RigidBody::clearForces() {
    m_force = Vec3();
}

const Vec3& RigidBody::getPosition() const {
    return m_position;
}

void RigidBody::setPosition(const Vec3& position) {
    m_position = position;
}

const Vec3& RigidBody::getVelocity() const {
    return m_velocity;
}

void RigidBody::setVelocity(const Vec3& velocity) {
    m_velocity = velocity;
}

const Vec3& RigidBody::getForce() const {
    return m_force;
}

float RigidBody::getMass() const {
    return m_mass;
}

float RigidBody::getInvMass() const {
    return m_invMass;
}

bool RigidBody::isStatic() const {
    return m_isStatic;
}

std::shared_ptr<Shape> RigidBody::getShape() const {
    return m_shape;
}

} // namespace mpe
