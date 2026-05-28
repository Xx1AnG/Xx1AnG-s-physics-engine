#include "mpe/Core/RigidBody.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

namespace mpe {

namespace {

constexpr float kWakeEpsilon = 0.000001f;

BodyId nextRigidBodyId() {
    static std::atomic<BodyId> nextId{1};
    return nextId.fetch_add(1, std::memory_order_relaxed);
}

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

    if (shape.getType() == ShapeType::Capsule) {
        constexpr float pi = 3.14159265358979323846f;
        const auto& capsule = static_cast<const CapsuleShape&>(shape);
        const float radius = std::max(0.0f, capsule.radius);
        const float halfHeight = std::max(0.0f, capsule.halfHeight);
        if (radius <= 0.0f) {
            return Vec3();
        }

        const float cylinderHeight = 2.0f * halfHeight;
        const float cylinderVolume = pi * radius * radius * cylinderHeight;
        const float sphereVolume = (4.0f / 3.0f) * pi * radius * radius * radius;
        const float totalVolume = cylinderVolume + sphereVolume;
        const float cylinderMass =
            totalVolume > 0.0f ? mass * cylinderVolume / totalVolume : 0.0f;
        const float sphereMass = mass - cylinderMass;
        const float radiusSquared = radius * radius;
        const float halfHeightSquared = halfHeight * halfHeight;
        const float cylinderAxisInertia = 0.5f * cylinderMass * radiusSquared;
        const float cylinderSideInertia =
            (1.0f / 12.0f) * cylinderMass *
            (3.0f * radiusSquared + cylinderHeight * cylinderHeight);
        const float sphereInertia = 0.4f * sphereMass * radiusSquared;
        const float capCenterOffsetInertia = sphereMass * halfHeightSquared;
        // The combined hemispheres have centroids 3r/8 past each segment end.
        const float hemisphereCentroidOffsetInertia = 0.75f * sphereMass * halfHeight * radius;

        return Vec3(
            cylinderSideInertia + sphereInertia + capCenterOffsetInertia +
                hemisphereCentroidOffsetInertia,
            cylinderAxisInertia + sphereInertia,
            cylinderSideInertia + sphereInertia + capCenterOffsetInertia +
                hemisphereCentroidOffsetInertia);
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
    : m_id(nextRigidBodyId()),
      m_position(position),
      m_velocity(velocity),
      m_force(),
      m_orientation(),
      m_angularVelocity(),
      m_torque(),
      m_linearDamping(0.0f),
      m_angularDamping(0.0f),
      m_sleepTime(0.0f),
      m_mass(isStatic ? 0.0f : mass),
      m_invMass((isStatic || mass <= 0.0f) ? 0.0f : 1.0f / mass),
      m_inertia(shape ? computeInertia(*shape, (isStatic || mass <= 0.0f) ? 0.0f : mass) : Vec3()),
      m_invInertia(inverseInertia(m_inertia, isStatic || mass <= 0.0f)),
      m_isStatic(isStatic || mass <= 0.0f),
      m_isAwake(!(isStatic || mass <= 0.0f)),
      m_collisionLayer(kDefaultCollisionLayer),
      m_collisionMask(kAllCollisionLayers),
      m_shape(std::move(shape)),
      m_material(material) {}

BodyId RigidBody::getId() const {
    return m_id;
}

void RigidBody::applyForce(const Vec3& force) {
    if (m_isStatic) {
        return;
    }

    if (force.lengthSquared() > kWakeEpsilon) {
        wakeUp();
    }

    m_force += force;
}

void RigidBody::applyTorque(const Vec3& torque) {
    if (m_isStatic) {
        return;
    }

    if (torque.lengthSquared() > kWakeEpsilon) {
        wakeUp();
    }

    m_torque += torque;
}

void RigidBody::clearForces() {
    m_force = Vec3();
    m_torque = Vec3();
}

void RigidBody::wakeUp() {
    if (m_isStatic) {
        return;
    }

    if (!m_isAwake) {
        m_sleepTime = 0.0f;
    }
    m_isAwake = true;
}

void RigidBody::sleep() {
    if (m_isStatic) {
        return;
    }

    m_isAwake = false;
    m_sleepTime = 0.0f;
    m_velocity = Vec3();
    m_angularVelocity = Vec3();
    m_force = Vec3();
    m_torque = Vec3();
}

bool RigidBody::isAwake() const {
    return !m_isStatic && m_isAwake;
}

bool RigidBody::isSleeping() const {
    return !m_isStatic && !m_isAwake;
}

float RigidBody::getSleepTime() const {
    return m_sleepTime;
}

void RigidBody::resetSleepTime() {
    m_sleepTime = 0.0f;
}

void RigidBody::addSleepTime(float dt) {
    if (!m_isStatic) {
        m_sleepTime = std::max(0.0f, m_sleepTime + dt);
    }
}

const Vec3& RigidBody::getPosition() const {
    return m_position;
}

void RigidBody::setPosition(const Vec3& position) {
    if (!m_isStatic &&
        (position - m_position).lengthSquared() > kWakeEpsilon) {
        wakeUp();
    }

    m_position = position;
}

const Vec3& RigidBody::getVelocity() const {
    return m_velocity;
}

void RigidBody::setVelocity(const Vec3& velocity) {
    if (!m_isStatic && velocity.lengthSquared() > kWakeEpsilon) {
        wakeUp();
    }

    m_velocity = velocity;
}

const Quat& RigidBody::getOrientation() const {
    return m_orientation;
}

void RigidBody::setOrientation(const Quat& orientation) {
    const Quat normalized = orientation.normalized();
    if (!m_isStatic &&
        (std::abs(normalized.w - m_orientation.w) > kWakeEpsilon ||
         std::abs(normalized.x - m_orientation.x) > kWakeEpsilon ||
         std::abs(normalized.y - m_orientation.y) > kWakeEpsilon ||
         std::abs(normalized.z - m_orientation.z) > kWakeEpsilon)) {
        wakeUp();
    }

    m_orientation = normalized;
}

const Vec3& RigidBody::getAngularVelocity() const {
    return m_angularVelocity;
}

void RigidBody::setAngularVelocity(const Vec3& angularVelocity) {
    if (!m_isStatic && angularVelocity.lengthSquared() > kWakeEpsilon) {
        wakeUp();
    }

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

CollisionLayer RigidBody::getCollisionLayer() const {
    return m_collisionLayer;
}

CollisionLayer RigidBody::getCollisionMask() const {
    return m_collisionMask;
}

void RigidBody::setCollisionLayer(CollisionLayer layer) {
    m_collisionLayer = layer;
}

void RigidBody::setCollisionMask(CollisionLayer mask) {
    m_collisionMask = mask;
}

void RigidBody::setCollisionFilter(CollisionLayer layer, CollisionLayer mask) {
    m_collisionLayer = layer;
    m_collisionMask = mask;
}

bool RigidBody::canCollideWith(const RigidBody& other) const {
    return (m_collisionMask & other.m_collisionLayer) != 0u &&
           (other.m_collisionMask & m_collisionLayer) != 0u;
}

} // namespace mpe
