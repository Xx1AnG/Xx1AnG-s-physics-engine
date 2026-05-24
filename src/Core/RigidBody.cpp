#include "mpe/Core/RigidBody.h"

#include <algorithm>
#include <utility>

namespace mpe {

namespace {

Vec3 computeInertia(const Shape& shape, float mass) {
    if (mass <= 0.0f) {
        return Vec3();
    }

    if (shape.getType() == ShapeType::Sphere) {
        const auto& sphere = static_cast<const SphereShape&>(shape);
        const float i = 0.4f * mass * sphere.radius * sphere.radius;
        return Vec3(i, i, i);
    }

    if (shape.getType() == ShapeType::Box) {
        const auto& box = static_cast<const BoxShape&>(shape);
        const float width = 2.0f * box.halfExtents.x;
        const float height = 2.0f * box.halfExtents.y;
        const float depth = 2.0f * box.halfExtents.z;

        return Vec3(
            (1.0f / 12.0f) * mass * (height * height + depth * depth),
            (1.0f / 12.0f) * mass * (width * width + depth * depth),
            (1.0f / 12.0f) * mass * (width * width + height * height));
    }

    return Vec3();
}

Vec3 inverseInertia(const Vec3& inertia, bool isStatic) {
    if (isStatic) {
        return Vec3();
    }

    return Vec3(
        inertia.x > 0.0f ? 1.0f / inertia.x : 0.0f,
        inertia.y > 0.0f ? 1.0f / inertia.y : 0.0f,
        inertia.z > 0.0f ? 1.0f / inertia.z : 0.0f);
}

} // namespace

RigidBody::RigidBody(std::shared_ptr<Shape> shape,
                     float mass,
                     const Vec3& position,
                     const Vec3& velocity,
                     bool isStatic,
                     const Material& material)
    : m_position(position),
      m_velocity(velocity),
      m_force(),
      m_orientation(),
      m_angularVelocity(),
      m_torque(),
      m_linearDamping(0.0f),
      m_angularDamping(0.0f),
      m_mass(isStatic ? 0.0f : mass),
      m_invMass((isStatic || mass <= 0.0f) ? 0.0f : 1.0f / mass),
      m_inertia(shape ? computeInertia(*shape, (isStatic || mass <= 0.0f) ? 0.0f : mass) : Vec3()),
      m_invInertia(inverseInertia(m_inertia, isStatic || mass <= 0.0f)),
      m_isStatic(isStatic || mass <= 0.0f),
      m_shape(std::move(shape)),
      m_material(material) {}

void RigidBody::applyForce(const Vec3& force) {
    if (m_isStatic) {
        return;
    }

    m_force += force;
}

void RigidBody::applyTorque(const Vec3& torque) {
    if (m_isStatic) {
        return;
    }

    m_torque += torque;
}

void RigidBody::clearForces() {
    m_force = Vec3();
    m_torque = Vec3();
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

const Quat& RigidBody::getOrientation() const {
    return m_orientation;
}

void RigidBody::setOrientation(const Quat& orientation) {
    m_orientation = orientation.normalized();
}

const Vec3& RigidBody::getAngularVelocity() const {
    return m_angularVelocity;
}

void RigidBody::setAngularVelocity(const Vec3& angularVelocity) {
    m_angularVelocity = angularVelocity;
}

float RigidBody::getLinearDamping() const {
    return m_linearDamping;
}

void RigidBody::setLinearDamping(float damping) {
    m_linearDamping = std::max(0.0f, damping);
}

float RigidBody::getAngularDamping() const {
    return m_angularDamping;
}

void RigidBody::setAngularDamping(float damping) {
    m_angularDamping = std::max(0.0f, damping);
}

const Vec3& RigidBody::getForce() const {
    return m_force;
}

const Vec3& RigidBody::getTorque() const {
    return m_torque;
}

float RigidBody::getMass() const {
    return m_mass;
}

float RigidBody::getInvMass() const {
    return m_invMass;
}

const Vec3& RigidBody::getInertia() const {
    return m_inertia;
}

const Vec3& RigidBody::getInvInertia() const {
    return m_invInertia;
}

Mat3 RigidBody::getWorldInvInertia() const {
    const Mat3 rotation = Mat3::fromColumns(
        m_orientation.rotate(Vec3(1.0f, 0.0f, 0.0f)),
        m_orientation.rotate(Vec3(0.0f, 1.0f, 0.0f)),
        m_orientation.rotate(Vec3(0.0f, 0.0f, 1.0f)));

    return rotation * Mat3::diagonal(m_invInertia) * rotation.transposed();
}

bool RigidBody::isStatic() const {
    return m_isStatic;
}

std::shared_ptr<Shape> RigidBody::getShape() const {
    return m_shape;
}

const Material& RigidBody::getMaterial() const {
    return m_material;
}

void RigidBody::setMaterial(const Material& material) {
    m_material = material;
}

} // namespace mpe
