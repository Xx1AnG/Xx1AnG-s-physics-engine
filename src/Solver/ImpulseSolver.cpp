#include "mpe/Solver/ImpulseSolver.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <unordered_map>

#include "mpe/Core/RigidBody.h"

namespace mpe {

namespace {

constexpr float kContactPointQuantization = 0.05f;
constexpr float kContactNormalQuantization = 0.05f;
constexpr float kMinEffectiveMassDenominator = 0.000001f;
constexpr float kMinTangentSpeedSquared = 0.000001f;
constexpr float kMinSplitImpulseDt = 0.000001f;
constexpr float kMinSplitImpulseDelta = 0.000001f;
constexpr float kNormalBlockDotThreshold = 0.995f;
constexpr float kMinNormalBlockRelativeDeterminant = 0.0001f;
constexpr float kNormalBlockVelocityTolerance = 0.0001f;
constexpr float kMinBlockPointDistanceSquared = 0.000001f;

int quantize(float value, float step) {
    return static_cast<int>(std::lround(value / step));
}

void hashCombine(std::size_t& seed, std::size_t value) {
    seed ^= value + 0x9e3779b9u + (seed << 6) + (seed >> 2);
}

float combinedRestitution(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return bodyA.getMaterial().restitution;
    }

    return std::max(bodyA.getMaterial().restitution, bodyB->getMaterial().restitution);
}

float combinedFriction(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return std::max(0.0f, bodyA.getMaterial().dynamicFriction);
    }

    return std::sqrt(std::max(0.0f, bodyA.getMaterial().dynamicFriction) *
                     std::max(0.0f, bodyB->getMaterial().dynamicFriction));
}

float combinedStaticFriction(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return std::max(0.0f, bodyA.getMaterial().staticFriction);
    }

    return std::sqrt(std::max(0.0f, bodyA.getMaterial().staticFriction) *
                     std::max(0.0f, bodyB->getMaterial().staticFriction));
}

float combinedRollingFriction(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return std::max(0.0f, bodyA.getMaterial().rollingFriction);
    }

    return std::sqrt(std::max(0.0f, bodyA.getMaterial().rollingFriction) *
                     std::max(0.0f, bodyB->getMaterial().rollingFriction));
}

float angularMassTerm(const SolverBody& body, const Vec3& radius, const Vec3& direction) {
    if (body.isStatic) {
        return 0.0f;
    }

    const Vec3 angularAxis = radius.cross(direction);
    const Vec3 weightedAngularAxis = body.worldInvInertia * angularAxis;
    return weightedAngularAxis.cross(radius).dot(direction);
}

float effectiveMassDenominator(const SolverBody& bodyA,
                               const SolverBody* bodyB,
                               const Vec3& point,
                               const Vec3& direction) {
    const Vec3 radiusA = point - bodyA.position;
    const Vec3 radiusB = bodyB ? point - bodyB->position : Vec3();

    return bodyA.invMass +
           (bodyB ? bodyB->invMass : 0.0f) +
           angularMassTerm(bodyA, radiusA, direction) +
           (bodyB ? angularMassTerm(*bodyB, radiusB, direction) : 0.0f);
}

float contactNormalImpulse(const ContactConstraint& constraint) {
    return constraint.accumulatedImpulse
               ? constraint.accumulatedImpulse->normalImpulse
               : constraint.normalImpulse;
}

void setContactNormalImpulse(ContactConstraint& constraint, float impulse) {
    if (constraint.accumulatedImpulse) {
        constraint.accumulatedImpulse->normalImpulse = impulse;
    }
    constraint.normalImpulse = impulse;
}

float contactTangentImpulse(const ContactConstraint& constraint) {
    return constraint.accumulatedImpulse
               ? constraint.accumulatedImpulse->tangentImpulse
               : constraint.tangentImpulse;
}

void setContactTangentImpulse(ContactConstraint& constraint, float impulse) {
    if (constraint.accumulatedImpulse) {
        constraint.accumulatedImpulse->tangentImpulse = impulse;
    }
    constraint.tangentImpulse = impulse;
}

Vec3 contactTangent(const ContactConstraint& constraint) {
    return constraint.accumulatedImpulse
               ? constraint.accumulatedImpulse->tangent
               : constraint.tangent;
}

void setContactTangent(ContactConstraint& constraint, const Vec3& tangent) {
    if (constraint.accumulatedImpulse) {
        constraint.accumulatedImpulse->tangent = tangent;
    }
    constraint.tangent = tangent;
}

float solverBodyNormalResponse(const SolverBody& body,
                               const Vec3& rowPoint,
                               const Vec3& rowNormal,
                               const Vec3& columnPoint,
                               const Vec3& columnNormal) {
    if (body.isStatic) {
        return 0.0f;
    }

    const Vec3 rowRadius = rowPoint - body.position;
    const Vec3 columnRadius = columnPoint - body.position;
    const Vec3 columnAngularAxis = columnRadius.cross(columnNormal);
    const Vec3 weightedColumnAngularAxis =
        body.worldInvInertia * columnAngularAxis;

    return body.invMass * columnNormal.dot(rowNormal) +
           weightedColumnAngularAxis.cross(rowRadius).dot(rowNormal);
}

float normalMatrixElement(const ConstraintSolverWorkspace& workspace,
                          const ContactConstraint& row,
                          const ContactConstraint& column) {
    const SolverBody& rowBodyA =
        workspace.bodies[static_cast<std::size_t>(row.bodyA)];
    const SolverBody* rowBodyB =
        row.bodyB >= 0 ? &workspace.bodies[static_cast<std::size_t>(row.bodyB)]
                       : nullptr;

    float response = solverBodyNormalResponse(
        rowBodyA,
        row.point,
        row.normal,
        column.point,
        column.normal);

    if (rowBodyB) {
        response += solverBodyNormalResponse(
            *rowBodyB,
            row.point,
            row.normal,
            column.point,
            column.normal);
    }

    return response;
}

bool isNormalBlockFeature(ContactFeatureType featureType) {
    return featureType == ContactFeatureType::BoxPlaneCorner ||
           featureType == ContactFeatureType::BoxBoxFace;
}

void applyImpulseAtPoint(SolverBody& bodyA,
                         SolverBody* bodyB,
                         const Vec3& impulse,
                         const Vec3& point) {
    bodyA.applyImpulse(impulse, point);

    if (bodyB) {
        bodyB->applyImpulse(-impulse, point);
    }
}

void applySplitImpulseAtPoint(SolverBody& bodyA,
                              SolverBody* bodyB,
                              const Vec3& impulse,
                              const Vec3& point) {
    bodyA.applySplitImpulse(impulse, point);

    if (bodyB) {
        bodyB->applySplitImpulse(-impulse, point);
    }
}

class SolverBodyRegistry {
public:
    explicit SolverBodyRegistry(ConstraintSolverWorkspace& workspace)
        : m_workspace(workspace) {}

    int getOrCreate(RigidBody* body) {
        if (!body) {
            return -1;
        }

        const auto existing = m_indices.find(body);
        if (existing != m_indices.end()) {
            return existing->second;
        }

        const int index = static_cast<int>(m_workspace.bodies.size());
        m_workspace.bodies.push_back(SolverBody::fromRigidBody(*body));
        m_indices.emplace(body, index);
        return index;
    }

private:
    ConstraintSolverWorkspace& m_workspace;
    std::unordered_map<RigidBody*, int> m_indices;
};

void warmStartContact(const Contact& contact,
                      ContactImpulseCache* cache,
                      ConstraintSolverWorkspace& workspace,
                      SolverBodyRegistry& registry,
                      float warmStartScale,
                      ImpulseSolverStats& stats) {
    if (!cache || !contact.bodyA) {
        return;
    }

    ContactImpulse* cachedImpulse = cache->find(contact);
    if (!cachedImpulse) {
        return;
    }

    cachedImpulse->normalImpulse *= warmStartScale;
    cachedImpulse->tangentImpulse *= warmStartScale;

    const Vec3 warmImpulse =
        contact.normal * cachedImpulse->normalImpulse +
        cachedImpulse->tangent * cachedImpulse->tangentImpulse;
    if (warmImpulse.lengthSquared() <= 0.000001f) {
        return;
    }

    const int bodyAIndex = registry.getOrCreate(contact.bodyA);
    const int bodyBIndex = registry.getOrCreate(contact.bodyB);
    SolverBody* bodyB =
        bodyBIndex >= 0 ? &workspace.bodies[static_cast<std::size_t>(bodyBIndex)] : nullptr;
    applyImpulseAtPoint(
        workspace.bodies[static_cast<std::size_t>(bodyAIndex)],
        bodyB,
        warmImpulse,
        contact.point);
    ++stats.warmStartedContacts;
}

void buildContactConstraints(const std::vector<Contact>& contacts,
                             ContactImpulseCache* cache,
                             bool warmStart,
                             float warmStartScale,
                             ConstraintSolverWorkspace& workspace,
                             ImpulseSolverStats& stats) {
    workspace.clear();
    workspace.contacts.reserve(contacts.size());

    SolverBodyRegistry registry(workspace);

    for (const Contact& contact : contacts) {
        if (!contact.bodyA) {
            continue;
        }

        if (warmStart) {
            warmStartContact(contact, cache, workspace, registry, warmStartScale, stats);
        }

        ContactImpulse* accumulatedImpulse = cache ? &cache->getOrCreate(contact) : nullptr;
        const int bodyAIndex = registry.getOrCreate(contact.bodyA);
        const int bodyBIndex = registry.getOrCreate(contact.bodyB);

        SolverBody& solverBodyA = workspace.bodies[static_cast<std::size_t>(bodyAIndex)];
        SolverBody* solverBodyB =
            bodyBIndex >= 0 ? &workspace.bodies[static_cast<std::size_t>(bodyBIndex)] : nullptr;
        const float normalDenominator =
            effectiveMassDenominator(solverBodyA, solverBodyB, contact.point, contact.normal);
        if (normalDenominator <= kMinEffectiveMassDenominator) {
            continue;
        }

        ContactConstraint constraint;
        constraint.source = &contact;
        constraint.bodyA = bodyAIndex;
        constraint.bodyB = bodyBIndex;
        constraint.point = contact.point;
        constraint.normal = contact.normal;
        constraint.weight = contact.weight;
        constraint.normalMass = 1.0f / normalDenominator;
        constraint.restitution = combinedRestitution(*contact.bodyA, contact.bodyB);
        constraint.friction = combinedFriction(*contact.bodyA, contact.bodyB);
        constraint.dynamicFriction = constraint.friction;
        constraint.staticFriction = combinedStaticFriction(*contact.bodyA, contact.bodyB);
        constraint.rollingFriction =
            combinedRollingFriction(*contact.bodyA, contact.bodyB);
        constraint.accumulatedImpulse = accumulatedImpulse;
        if (accumulatedImpulse) {
            constraint.normalImpulse = accumulatedImpulse->normalImpulse;
            constraint.tangentImpulse = accumulatedImpulse->tangentImpulse;
            constraint.tangent = accumulatedImpulse->tangent;
        }
        workspace.contacts.push_back(constraint);
    }
}

class SequentialImpulsePgsBackend {
private:
    struct NormalBlock {
        std::size_t first = 0;
        std::size_t second = 0;
    };

public:
    void solve(ConstraintSolverWorkspace& workspace,
               int iterations,
               ImpulseSolverStats& stats) const {
        const std::vector<NormalBlock> normalBlocks = buildNormalBlocks(workspace);
        std::vector<int> blockForContact(workspace.contacts.size(), -1);
        for (std::size_t i = 0; i < normalBlocks.size(); ++i) {
            blockForContact[normalBlocks[i].first] = static_cast<int>(i);
            blockForContact[normalBlocks[i].second] = static_cast<int>(i);
        }

        for (int iteration = 0; iteration < iterations; ++iteration) {
            if (iteration == 0) {
                for (ContactConstraint& constraint : workspace.contacts) {
                    applyRollingFriction(workspace, constraint);
                }
            }

            for (std::size_t i = 0; i < workspace.contacts.size(); ++i) {
                ContactConstraint& constraint = workspace.contacts[i];

                const int blockIndex = blockForContact[i];
                if (blockIndex >= 0) {
                    const NormalBlock& block =
                        normalBlocks[static_cast<std::size_t>(blockIndex)];
                    if (block.first == i) {
                        if (solveNormalBlock(workspace, block)) {
                            ++stats.normalBlockSolves;
                        } else {
                            solveNormalContact(workspace,
                                               workspace.contacts[block.first]);
                            solveNormalContact(workspace,
                                               workspace.contacts[block.second]);
                        }
                    }
                    continue;
                }

                solveNormalContact(workspace, constraint);
            }

            for (ContactConstraint& constraint : workspace.contacts) {
                solveFriction(workspace, constraint);
            }
        }
    }

private:
    std::vector<NormalBlock> buildNormalBlocks(
        const ConstraintSolverWorkspace& workspace) const {
        std::vector<NormalBlock> blocks;
        std::vector<bool> used(workspace.contacts.size(), false);

        for (std::size_t i = 0; i < workspace.contacts.size(); ++i) {
            if (used[i] || !isNormalBlockCandidate(workspace.contacts[i])) {
                continue;
            }

            for (std::size_t j = i + 1; j < workspace.contacts.size(); ++j) {
                if (used[j] || !canBuildNormalBlock(
                                   workspace,
                                   workspace.contacts[i],
                                   workspace.contacts[j])) {
                    continue;
                }

                blocks.push_back(NormalBlock{i, j});
                used[i] = true;
                used[j] = true;
                break;
            }
        }

        return blocks;
    }

    bool isNormalBlockCandidate(const ContactConstraint& constraint) const {
        if (!constraint.source ||
            !isNormalBlockFeature(constraint.source->feature.type)) {
            return false;
        }

        return constraint.restitution <= kNormalBlockVelocityTolerance;
    }

    bool canBuildNormalBlock(const ConstraintSolverWorkspace& workspace,
                             const ContactConstraint& first,
                             const ContactConstraint& second) const {
        if (!isNormalBlockCandidate(first) || !isNormalBlockCandidate(second)) {
            return false;
        }

        if (first.bodyA != second.bodyA || first.bodyB != second.bodyB) {
            return false;
        }

        if (first.normal.dot(second.normal) < kNormalBlockDotThreshold) {
            return false;
        }

        if ((first.point - second.point).lengthSquared() <=
            kMinBlockPointDistanceSquared) {
            return false;
        }

        const float k11 = normalMatrixElement(workspace, first, first);
        const float k22 = normalMatrixElement(workspace, second, second);
        if (k11 <= kMinEffectiveMassDenominator ||
            k22 <= kMinEffectiveMassDenominator) {
            return false;
        }

        const float k12 = normalMatrixElement(workspace, first, second);
        const float k21 = normalMatrixElement(workspace, second, first);
        const float determinant = k11 * k22 - k12 * k21;
        return determinant >
               kMinNormalBlockRelativeDeterminant * k11 * k22;
    }

    void applyRollingFriction(ConstraintSolverWorkspace& workspace,
                              ContactConstraint& constraint) const {
        SolverBody& bodyA = workspace.bodies[static_cast<std::size_t>(constraint.bodyA)];
        SolverBody* bodyB =
            constraint.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(constraint.bodyB)]
                : nullptr;

        const float rollingAmount =
            std::max(0.0f, constraint.rollingFriction * constraint.weight);
        bodyA.applyRollingFriction(constraint.normal, rollingAmount);
        if (bodyB) {
            bodyB->applyRollingFriction(constraint.normal, rollingAmount);
        }
    }

    float relativeNormalVelocity(const ConstraintSolverWorkspace& workspace,
                                 const ContactConstraint& constraint) const {
        const SolverBody& bodyA =
            workspace.bodies[static_cast<std::size_t>(constraint.bodyA)];
        const SolverBody* bodyB =
            constraint.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(constraint.bodyB)]
                : nullptr;

        const Vec3 velocityA = bodyA.velocityAtPoint(constraint.point);
        const Vec3 velocityB = bodyB ? bodyB->velocityAtPoint(constraint.point) : Vec3();
        return (velocityA - velocityB).dot(constraint.normal);
    }

    void solveNormalContact(ConstraintSolverWorkspace& workspace,
                            ContactConstraint& constraint) const {
        SolverBody& bodyA =
            workspace.bodies[static_cast<std::size_t>(constraint.bodyA)];
        SolverBody* bodyB =
            constraint.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(constraint.bodyB)]
                : nullptr;

        const float normalVelocity = relativeNormalVelocity(workspace, constraint);

        float normalImpulseDelta =
            (-(1.0f + constraint.restitution) *
             normalVelocity *
             constraint.normalMass) *
            constraint.weight;

        const float previousNormalImpulse = contactNormalImpulse(constraint);
        const float nextNormalImpulse =
            std::max(previousNormalImpulse + normalImpulseDelta, 0.0f);
        normalImpulseDelta = nextNormalImpulse - previousNormalImpulse;
        setContactNormalImpulse(constraint, nextNormalImpulse);

        if (std::abs(normalImpulseDelta) <= kMinSplitImpulseDelta) {
            return;
        }

        applyImpulseAtPoint(
            bodyA,
            bodyB,
            constraint.normal * normalImpulseDelta,
            constraint.point);
    }

    bool solveNormalBlock(ConstraintSolverWorkspace& workspace,
                          const NormalBlock& block) const {
        ContactConstraint& first = workspace.contacts[block.first];
        ContactConstraint& second = workspace.contacts[block.second];

        const float k11 = normalMatrixElement(workspace, first, first);
        const float k22 = normalMatrixElement(workspace, second, second);
        const float k12 = normalMatrixElement(workspace, first, second);
        const float k21 = normalMatrixElement(workspace, second, first);
        const float determinant = k11 * k22 - k12 * k21;

        if (k11 <= kMinEffectiveMassDenominator ||
            k22 <= kMinEffectiveMassDenominator ||
            determinant <= kMinNormalBlockRelativeDeterminant * k11 * k22) {
            return false;
        }

        const float previousFirstImpulse = contactNormalImpulse(first);
        const float previousSecondImpulse = contactNormalImpulse(second);
        const float velocityFirst = relativeNormalVelocity(workspace, first);
        const float velocitySecond = relativeNormalVelocity(workspace, second);

        const float freeVelocityFirst =
            velocityFirst - k11 * previousFirstImpulse -
            k12 * previousSecondImpulse;
        const float freeVelocitySecond =
            velocitySecond - k21 * previousFirstImpulse -
            k22 * previousSecondImpulse;

        float nextFirstImpulse = 0.0f;
        float nextSecondImpulse = 0.0f;
        bool solved = false;

        const float bothFirst =
            (-freeVelocityFirst * k22 + k12 * freeVelocitySecond) /
            determinant;
        const float bothSecond =
            (k21 * freeVelocityFirst - k11 * freeVelocitySecond) /
            determinant;
        if (bothFirst >= -kNormalBlockVelocityTolerance &&
            bothSecond >= -kNormalBlockVelocityTolerance) {
            nextFirstImpulse = std::max(0.0f, bothFirst);
            nextSecondImpulse = std::max(0.0f, bothSecond);
            solved = true;
        }

        if (!solved) {
            const float secondOnly = std::max(0.0f, -freeVelocitySecond / k22);
            const float firstComplement =
                freeVelocityFirst + k12 * secondOnly;
            if (firstComplement >= -kNormalBlockVelocityTolerance) {
                nextFirstImpulse = 0.0f;
                nextSecondImpulse = secondOnly;
                solved = true;
            }
        }

        if (!solved) {
            const float firstOnly = std::max(0.0f, -freeVelocityFirst / k11);
            const float secondComplement =
                freeVelocitySecond + k21 * firstOnly;
            if (secondComplement >= -kNormalBlockVelocityTolerance) {
                nextFirstImpulse = firstOnly;
                nextSecondImpulse = 0.0f;
                solved = true;
            }
        }

        if (!solved &&
            freeVelocityFirst >= -kNormalBlockVelocityTolerance &&
            freeVelocitySecond >= -kNormalBlockVelocityTolerance) {
            nextFirstImpulse = 0.0f;
            nextSecondImpulse = 0.0f;
            solved = true;
        }

        if (!solved) {
            return false;
        }

        setContactNormalImpulse(first, nextFirstImpulse);
        setContactNormalImpulse(second, nextSecondImpulse);

        SolverBody& bodyA =
            workspace.bodies[static_cast<std::size_t>(first.bodyA)];
        SolverBody* bodyB =
            first.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(first.bodyB)]
                : nullptr;

        const float firstDelta = nextFirstImpulse - previousFirstImpulse;
        const float secondDelta = nextSecondImpulse - previousSecondImpulse;

        if (std::abs(firstDelta) > kMinSplitImpulseDelta) {
            applyImpulseAtPoint(
                bodyA,
                bodyB,
                first.normal * firstDelta,
                first.point);
        }

        if (std::abs(secondDelta) > kMinSplitImpulseDelta) {
            applyImpulseAtPoint(
                bodyA,
                bodyB,
                second.normal * secondDelta,
                second.point);
        }

        return true;
    }

    void solveFriction(ConstraintSolverWorkspace& workspace,
                       ContactConstraint& constraint) const {
        const float normalImpulse = contactNormalImpulse(constraint);
        if (normalImpulse <= 0.0f ||
            (constraint.staticFriction <= 0.0f && constraint.dynamicFriction <= 0.0f)) {
            return;
        }

        SolverBody& bodyA =
            workspace.bodies[static_cast<std::size_t>(constraint.bodyA)];
        SolverBody* bodyB =
            constraint.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(constraint.bodyB)]
                : nullptr;

        const Vec3 updatedVelocityA = bodyA.velocityAtPoint(constraint.point);
        const Vec3 updatedVelocityB =
            bodyB ? bodyB->velocityAtPoint(constraint.point) : Vec3();
        const Vec3 relativeVelocity = updatedVelocityA - updatedVelocityB;
        const Vec3 tangentVelocity =
            relativeVelocity - constraint.normal * relativeVelocity.dot(constraint.normal);

        if (tangentVelocity.lengthSquared() <= kMinTangentSpeedSquared) {
            return;
        }

        const Vec3 tangent = tangentVelocity.normalized();
        const float tangentDenominator =
            effectiveMassDenominator(bodyA, bodyB, constraint.point, tangent);
        if (tangentDenominator <= kMinEffectiveMassDenominator) {
            return;
        }

        const float tangentImpulseCandidate =
            -relativeVelocity.dot(tangent) / tangentDenominator;

        const Vec3 previousTangent = contactTangent(constraint);
        if (previousTangent.lengthSquared() > 0.000001f &&
            previousTangent.dot(tangent) < 0.95f) {
            setContactTangentImpulse(constraint, 0.0f);
        }

        const float previousTangentImpulse = contactTangentImpulse(constraint);
        const float staticLimit = constraint.staticFriction * normalImpulse;
        const float dynamicLimit = constraint.dynamicFriction * normalImpulse;
        const float desiredTangentImpulse =
            previousTangentImpulse + tangentImpulseCandidate;
        const float frictionLimit =
            std::abs(desiredTangentImpulse) <= staticLimit
                ? staticLimit
                : dynamicLimit;
        const float nextTangentImpulse =
            std::max(-frictionLimit,
                     std::min(desiredTangentImpulse, frictionLimit));
        const float tangentImpulseDelta =
            nextTangentImpulse - previousTangentImpulse;

        setContactTangentImpulse(constraint, nextTangentImpulse);
        setContactTangent(constraint, tangent);

        if (std::abs(tangentImpulseDelta) <= kMinSplitImpulseDelta) {
            return;
        }

        applyImpulseAtPoint(bodyA, bodyB, tangent * tangentImpulseDelta, constraint.point);
    }
};

class SplitImpulsePgsBackend {
public:
    void solve(ConstraintSolverWorkspace& workspace,
               int iterations,
               float dt,
               float correctionPercent,
               float penetrationSlop) const {
        for (int iteration = 0; iteration < iterations; ++iteration) {
            for (ContactConstraint& constraint : workspace.contacts) {
                solveContact(
                    workspace,
                    constraint,
                    dt,
                    correctionPercent,
                    penetrationSlop);
            }
        }
    }

private:
    void solveContact(ConstraintSolverWorkspace& workspace,
                      ContactConstraint& constraint,
                      float dt,
                      float correctionPercent,
                      float penetrationSlop) const {
        if (!constraint.source) {
            return;
        }

        const float depth =
            std::max(constraint.source->penetrationDepth - penetrationSlop, 0.0f);
        if (depth <= 0.0f) {
            return;
        }

        SolverBody& bodyA = workspace.bodies[static_cast<std::size_t>(constraint.bodyA)];
        SolverBody* bodyB =
            constraint.bodyB >= 0
                ? &workspace.bodies[static_cast<std::size_t>(constraint.bodyB)]
                : nullptr;

        const Vec3 velocityA = bodyA.splitVelocityAtPoint(constraint.point);
        const Vec3 velocityB = bodyB ? bodyB->splitVelocityAtPoint(constraint.point) : Vec3();
        const float normalVelocity = (velocityA - velocityB).dot(constraint.normal);
        const float targetVelocity =
            (correctionPercent * depth * constraint.weight) / dt;

        float splitImpulseDelta =
            (targetVelocity - normalVelocity) * constraint.normalMass;
        const float previousSplitImpulse = constraint.splitImpulse;
        constraint.splitImpulse =
            std::max(previousSplitImpulse + splitImpulseDelta, 0.0f);
        splitImpulseDelta = constraint.splitImpulse - previousSplitImpulse;

        if (std::abs(splitImpulseDelta) <= kMinSplitImpulseDelta) {
            return;
        }

        applySplitImpulseAtPoint(
            bodyA,
            bodyB,
            constraint.normal * splitImpulseDelta,
            constraint.point);
    }
};

ImpulseSolverStats solveSequentialImpulsePgs(const std::vector<Contact>& contacts,
                                             ContactImpulseCache* cache,
                                             bool warmStart,
                                             float warmStartScale,
                                             int iterations) {
    ImpulseSolverStats stats;
    const int clampedIterations = std::max(0, iterations);
    if (contacts.empty() || clampedIterations == 0) {
        return stats;
    }

    stats.iterations = static_cast<std::size_t>(clampedIterations);
    stats.contacts = contacts.size() * stats.iterations;

    ConstraintSolverWorkspace workspace;
    buildContactConstraints(
        contacts,
        cache,
        warmStart && cache,
        std::max(0.0f, std::min(warmStartScale, 1.0f)),
        workspace,
        stats);

    SequentialImpulsePgsBackend().solve(workspace, clampedIterations, stats);
    workspace.writeBackVelocities();

    return stats;
}

ImpulseSolverStats solveSplitImpulsePgs(const std::vector<Contact>& contacts,
                                        float dt,
                                        int iterations,
                                        float correctionPercent,
                                        float penetrationSlop) {
    ImpulseSolverStats stats;
    const int clampedIterations = std::max(0, iterations);
    if (contacts.empty() || clampedIterations == 0) {
        return stats;
    }

    const float solveDt = dt > kMinSplitImpulseDt ? dt : 1.0f;
    stats.iterations = static_cast<std::size_t>(clampedIterations);
    stats.contacts = contacts.size() * stats.iterations;

    ConstraintSolverWorkspace workspace;
    buildContactConstraints(
        contacts,
        nullptr,
        false,
        1.0f,
        workspace,
        stats);

    SplitImpulsePgsBackend().solve(
        workspace,
        clampedIterations,
        solveDt,
        std::max(0.0f, std::min(correctionPercent, 1.0f)),
        std::max(0.0f, penetrationSlop));
    workspace.integrateSplitImpulses(solveDt);
    workspace.writeBackTransforms();

    return stats;
}

} // namespace

bool ContactImpulseCache::Key::operator==(const Key& rhs) const {
    return bodyA == rhs.bodyA &&
           bodyB == rhs.bodyB &&
           hasFeature == rhs.hasFeature &&
           featureType == rhs.featureType &&
           featureA == rhs.featureA &&
           featureB == rhs.featureB &&
           featureC == rhs.featureC &&
           featureD == rhs.featureD &&
           pointX == rhs.pointX &&
           pointY == rhs.pointY &&
           pointZ == rhs.pointZ &&
           normalX == rhs.normalX &&
           normalY == rhs.normalY &&
           normalZ == rhs.normalZ;
}

std::size_t ContactImpulseCache::KeyHash::operator()(const Key& key) const {
    std::size_t seed = std::hash<const RigidBody*>{}(key.bodyA);
    hashCombine(seed, std::hash<const RigidBody*>{}(key.bodyB));
    hashCombine(seed, std::hash<bool>{}(key.hasFeature));
    hashCombine(seed, std::hash<int>{}(key.featureType));
    hashCombine(seed, std::hash<int>{}(key.featureA));
    hashCombine(seed, std::hash<int>{}(key.featureB));
    hashCombine(seed, std::hash<int>{}(key.featureC));
    hashCombine(seed, std::hash<int>{}(key.featureD));
    hashCombine(seed, std::hash<int>{}(key.pointX));
    hashCombine(seed, std::hash<int>{}(key.pointY));
    hashCombine(seed, std::hash<int>{}(key.pointZ));
    hashCombine(seed, std::hash<int>{}(key.normalX));
    hashCombine(seed, std::hash<int>{}(key.normalY));
    hashCombine(seed, std::hash<int>{}(key.normalZ));
    return seed;
}

void ContactImpulseCache::beginFrame() {
    ++m_frame;
}

void ContactImpulseCache::clear() {
    m_entries.clear();
}

void ContactImpulseCache::pruneUnused() {
    for (auto it = m_entries.begin(); it != m_entries.end();) {
        if (it->second.lastUsedFrame != m_frame) {
            it = m_entries.erase(it);
        } else {
            ++it;
        }
    }
}

std::size_t ContactImpulseCache::size() const {
    return m_entries.size();
}

const ContactImpulse* ContactImpulseCache::findForDebug(const Contact& contact) const {
    const auto it = m_entries.find(makeKey(contact));
    if (it == m_entries.end()) {
        return nullptr;
    }

    return &it->second.impulse;
}

ContactImpulseCache::Key ContactImpulseCache::makeKey(const Contact& contact) {
    if (contact.feature.isValid()) {
        return Key{
            contact.bodyA,
            contact.bodyB,
            true,
            static_cast<int>(contact.feature.type),
            contact.feature.featureA,
            contact.feature.featureB,
            contact.feature.featureC,
            contact.feature.featureD
        };
    }

    return Key{
        contact.bodyA,
        contact.bodyB,
        false,
        static_cast<int>(ContactFeatureType::None),
        -1,
        -1,
        -1,
        -1,
        quantize(contact.point.x, kContactPointQuantization),
        quantize(contact.point.y, kContactPointQuantization),
        quantize(contact.point.z, kContactPointQuantization),
        quantize(contact.normal.x, kContactNormalQuantization),
        quantize(contact.normal.y, kContactNormalQuantization),
        quantize(contact.normal.z, kContactNormalQuantization)
    };
}

ContactImpulse* ContactImpulseCache::find(const Contact& contact) {
    auto it = m_entries.find(makeKey(contact));
    if (it == m_entries.end()) {
        return nullptr;
    }

    it->second.lastUsedFrame = m_frame;
    return &it->second.impulse;
}

ContactImpulse& ContactImpulseCache::getOrCreate(const Contact& contact) {
    Entry& entry = m_entries[makeKey(contact)];
    entry.lastUsedFrame = m_frame;
    return entry.impulse;
}

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts) const {
    return solve(contacts, 1);
}

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts,
                                        int iterations) const {
    return solveSequentialImpulsePgs(contacts, nullptr, false, 1.0f, iterations);
}

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts,
                                        ContactImpulseCache& cache,
                                        bool warmStart,
                                        float warmStartScale,
                                        int iterations) const {
    return solveSequentialImpulsePgs(
        contacts,
        &cache,
        warmStart,
        warmStartScale,
        iterations);
}

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts,
                                        const SolverContext& context) const {
    if (context.settings.warmStarting && context.impulseCache) {
        return solve(
            contacts,
            *context.impulseCache,
            true,
            context.settings.warmStartScale,
            context.settings.velocityIterations);
    }

    return solve(contacts, context.settings.velocityIterations);
}

ImpulseSolverStats ImpulseSolver::solveSplitImpulse(const std::vector<Contact>& contacts,
                                                    float dt,
                                                    int iterations,
                                                    float correctionPercent,
                                                    float penetrationSlop) const {
    return solveSplitImpulsePgs(
        contacts,
        dt,
        iterations,
        correctionPercent,
        penetrationSlop);
}

ImpulseSolverStats ImpulseSolver::solveSplitImpulse(const std::vector<Contact>& contacts,
                                                    const SolverContext& context,
                                                    int iterations) const {
    return solveSplitImpulse(
        contacts,
        context.dt,
        iterations,
        context.settings.positionCorrectionPercent,
        context.settings.positionPenetrationSlop);
}

} // namespace mpe
