#include "mpe/Integration/SemiImplicitEuler.h"

#include <algorithm>

namespace mpe {

namespace {

float dampingFactor(float damping, float dt) {
    return std::max(0.0f, 1.0f - damping * dt);
}

} // namespace

void SemiImplicitEuler::integrate(RigidBody& body, float dt) {
    if (body.isStatic()) {
        return;
    }

    Vec3 velocity = body.getVelocity();
    Vec3 position = body.getPosition();
    Vec3 angularVelocity = body.getAngularVelocity();
    Quat orientation = body.getOrientation();

    const Vec3 acceleration = body.getForce() * body.getInvMass();
    velocity += acceleration * dt;
    velocity *= dampingFactor(body.getLinearDamping(), dt);
    position += velocity * dt;

    const Vec3 angularAcceleration = body.getWorldInvInertia() * body.getTorque();

    angularVelocity += angularAcceleration * dt;
    angularVelocity *= dampingFactor(body.getAngularDamping(), dt);

    const Quat omega(0.0f, angularVelocity.x, angularVelocity.y, angularVelocity.z);
    orientation += (omega * orientation) * (0.5f * dt);
    orientation.normalize();

    body.setVelocity(velocity);
    body.setPosition(position);
    body.setAngularVelocity(angularVelocity);
    body.setOrientation(orientation);
}

} // namespace mpe
