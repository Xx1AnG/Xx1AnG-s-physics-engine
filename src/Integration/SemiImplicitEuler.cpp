#include "mpe/Integration/SemiImplicitEuler.h"

#include <algorithm>

namespace mpe {

namespace {

float dampingFactor(float damping, float dt) {
    return std::max(0.0f, 1.0f - damping * dt);
}

} // namespace

void SemiImplicitEuler::integrate(RigidBody& body, float dt) {
    integrateVelocities(body, dt);
    integratePositions(body, dt);
}

void SemiImplicitEuler::integrateVelocities(RigidBody& body, float dt) {
    if (body.isStatic() || body.isSleeping()) {
        return;
    }

    Vec3 velocity = body.getVelocity();
    Vec3 angularVelocity = body.getAngularVelocity();

    const Vec3 acceleration = body.getForce() * body.getInvMass();
    velocity += acceleration * dt;
    velocity *= dampingFactor(body.getLinearDamping(), dt);

    const Vec3 angularAcceleration = body.getWorldInvInertia() * body.getTorque();

    angularVelocity += angularAcceleration * dt;
    angularVelocity *= dampingFactor(body.getAngularDamping(), dt);

    body.setVelocity(velocity);
    body.setAngularVelocity(angularVelocity);
}

void SemiImplicitEuler::integratePositions(RigidBody& body, float dt) {
    if (body.isStatic() || body.isSleeping()) {
        return;
    }

    Vec3 position = body.getPosition();
    Quat orientation = body.getOrientation();
    const Vec3 angularVelocity = body.getAngularVelocity();

    position += body.getVelocity() * dt;

    const Quat omega(0.0f, angularVelocity.x, angularVelocity.y, angularVelocity.z);
    orientation += (omega * orientation) * (0.5f * dt);
    orientation.normalize();

    body.setPosition(position);
    body.setOrientation(orientation);
}

} // namespace mpe
