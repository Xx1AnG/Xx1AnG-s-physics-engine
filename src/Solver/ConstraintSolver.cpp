#include "mpe/Solver/ConstraintSolver.h"

#include <algorithm>

#include "mpe/Core/RigidBody.h"

namespace mpe {

SolverBody SolverBody::fromRigidBody(RigidBody& body) {
    SolverBody solverBody;
    solverBody.source = &body;
    solverBody.position = body.getPosition();
    solverBody.orientation = body.getOrientation();
    solverBody.isStatic = body.isStatic();

    if (!solverBody.isStatic) {
        solverBody.linearVelocity = body.getVelocity();
        solverBody.angularVelocity = body.getAngularVelocity();
        solverBody.invMass = body.getInvMass();
        solverBody.worldInvInertia = body.getWorldInvInertia();
    }

    return solverBody;
}

Vec3 SolverBody::velocityAtPoint(const Vec3& point) const {
    if (isStatic) {
        return Vec3();
    }

    return linearVelocity + angularVelocity.cross(point - position);
}

Vec3 SolverBody::splitVelocityAtPoint(const Vec3& point) const {
    if (isStatic) {
        return Vec3();
    }

    return splitLinearVelocity + splitAngularVelocity.cross(point - position);
}

void SolverBody::applyImpulse(const Vec3& impulse, const Vec3& point) {
    if (isStatic) {
        return;
    }

    linearVelocity += impulse * invMass;
    angularVelocity += worldInvInertia * ((point - position).cross(impulse));
}

void SolverBody::applySplitImpulse(const Vec3& impulse, const Vec3& point) {
    if (isStatic) {
        return;
    }

    splitLinearVelocity += impulse * invMass;
    splitAngularVelocity += worldInvInertia * ((point - position).cross(impulse));
}

void SolverBody::applyRollingFriction(const Vec3& normal, float amount) {
    if (isStatic || amount <= 0.0f || normal.lengthSquared() <= 0.000001f) {
        return;
    }

    const Vec3 normalizedNormal = normal.normalized();
    const Vec3 tangentAngularVelocity =
        angularVelocity - normalizedNormal * angularVelocity.dot(normalizedNormal);
    angularVelocity -= tangentAngularVelocity * std::min(amount, 1.0f);
}

void SolverBody::integrateSplitImpulse(float dt) {
    if (isStatic) {
        return;
    }

    position += splitLinearVelocity * dt;

    const Quat omega(
        0.0f,
        splitAngularVelocity.x,
        splitAngularVelocity.y,
        splitAngularVelocity.z);
    orientation += (omega * orientation) * (0.5f * dt);
    orientation.normalize();
}

void SolverBody::writeBackVelocities() const {
    if (!source || isStatic) {
        return;
    }

    source->setVelocity(linearVelocity);
    source->setAngularVelocity(angularVelocity);
}

void SolverBody::writeBackTransform() const {
    if (!source || isStatic) {
        return;
    }

    source->setPosition(position);
    source->setOrientation(orientation);
}

void ConstraintSolverWorkspace::clear() {
    bodies.clear();
    contacts.clear();
}

void ConstraintSolverWorkspace::integrateSplitImpulses(float dt) {
    for (SolverBody& body : bodies) {
        body.integrateSplitImpulse(dt);
    }
}

void ConstraintSolverWorkspace::writeBackVelocities() const {
    for (const SolverBody& body : bodies) {
        body.writeBackVelocities();
    }
}

void ConstraintSolverWorkspace::writeBackTransforms() const {
    for (const SolverBody& body : bodies) {
        body.writeBackTransform();
    }
}

} // namespace mpe
