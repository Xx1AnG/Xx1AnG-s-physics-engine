#include "mpe/Solver/PenaltySolver.h"

#include <algorithm>

#include "mpe/Core/RigidBody.h"

namespace mpe {

PenaltySolver::PenaltySolver(float stiffness, float damping)
    : m_stiffness(stiffness),
      m_damping(damping) {}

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
        const float normalForce = m_stiffness * contact.penetrationDepth;
        const float dampingForce = m_damping * normalVelocity;
        const float totalForce = std::max(0.0f, normalForce - dampingForce);

        const Vec3 force = contact.normal * totalForce;
        bodyA->applyForce(force);
        if (bodyB) {
            bodyB->applyForce(-force);
        }
    }
}

float PenaltySolver::getStiffness() const {
    return m_stiffness;
}

float PenaltySolver::getDamping() const {
    return m_damping;
}

} // namespace mpe
