#include "mpe/Solver/PenaltySolver.h"

#include <algorithm>
#include <cmath>

#include "mpe/Core/Material.h"
#include "mpe/Core/RigidBody.h"

namespace mpe {

namespace {

Material combineMaterials(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return bodyA.getMaterial();
    }

    const Material& materialA = bodyA.getMaterial();
    const Material& materialB = bodyB->getMaterial();

    Material combined;
    combined.stiffness = std::min(materialA.stiffness, materialB.stiffness);
    combined.damping = 0.5f * (materialA.damping + materialB.damping);
    combined.restitution = std::max(materialA.restitution, materialB.restitution);
    combined.friction = std::sqrt(std::max(0.0f, materialA.friction) *
                                  std::max(0.0f, materialB.friction));
    combined.rollingFriction =
        std::sqrt(std::max(0.0f, materialA.rollingFriction) *
                  std::max(0.0f, materialB.rollingFriction));
    return combined;
}

} // namespace

void PenaltySolver::solve(const std::vector<Contact>& contacts) const {
    for (const Contact& contact : contacts) {
        if (!contact.bodyA) {
            continue;
        }

        RigidBody* bodyA = contact.bodyA;
        RigidBody* bodyB = contact.bodyB;

        if (bodyA->isStatic() && (!bodyB || bodyB->isStatic())) {
            continue;
        }

        const Vec3 velocityA = bodyA->isStatic() ? Vec3() : bodyA->getVelocity();
        const Vec3 velocityB = (!bodyB || bodyB->isStatic()) ? Vec3() : bodyB->getVelocity();
        const float normalVelocity = (velocityA - velocityB).dot(contact.normal);
        const Material material = combineMaterials(*bodyA, bodyB);
        const float normalForce = material.stiffness * contact.penetrationDepth;
        const float dampingForce = material.damping * normalVelocity;
        const float totalForce = std::max(0.0f, normalForce - dampingForce);

        const Vec3 force = contact.normal * (totalForce * contact.weight);
        bodyA->applyForce(force);
        if (bodyB) {
            bodyB->applyForce(-force);
        }
    }
}

} // namespace mpe
