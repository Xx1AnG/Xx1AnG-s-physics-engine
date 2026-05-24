#include "mpe/Solver/PositionSolver.h"

#include <algorithm>

#include "mpe/Core/RigidBody.h"

namespace mpe {

PositionSolver::PositionSolver(float correctionPercent, float penetrationSlop)
    : m_correctionPercent(correctionPercent),
      m_penetrationSlop(penetrationSlop) {}

void PositionSolver::solve(const std::vector<Contact>& contacts) const {
    for (const Contact& contact : contacts) {
        if (!contact.bodyA) {
            continue;
        }

        RigidBody* bodyA = contact.bodyA;
        RigidBody* bodyB = contact.bodyB;
        const float invMassA = bodyA->isStatic() ? 0.0f : bodyA->getInvMass();
        const float invMassB = (!bodyB || bodyB->isStatic()) ? 0.0f : bodyB->getInvMass();
        const float invMassSum = invMassA + invMassB;

        if (invMassSum <= 0.000001f) {
            continue;
        }

        const float depth = std::max(contact.penetrationDepth - m_penetrationSlop, 0.0f);
        if (depth <= 0.0f) {
            continue;
        }

        const Vec3 correction =
            contact.normal * ((m_correctionPercent * depth * contact.weight) / invMassSum);

        if (!bodyA->isStatic()) {
            bodyA->setPosition(bodyA->getPosition() + correction * invMassA);
        }

        if (bodyB && !bodyB->isStatic()) {
            bodyB->setPosition(bodyB->getPosition() - correction * invMassB);
        }
    }
}

} // namespace mpe
