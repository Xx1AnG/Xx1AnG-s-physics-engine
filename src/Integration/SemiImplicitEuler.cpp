#include "mpe/Integration/SemiImplicitEuler.h"

namespace mpe {

void SemiImplicitEuler::integrate(RigidBody& body, float dt) {
    if (body.isStatic()) {
        return;
    }

    Vec3 velocity = body.getVelocity();
    Vec3 position = body.getPosition();

    const Vec3 acceleration = body.getForce() * body.getInvMass();
    velocity += acceleration * dt;
    position += velocity * dt;

    body.setVelocity(velocity);
    body.setPosition(position);
}

} // namespace mpe
