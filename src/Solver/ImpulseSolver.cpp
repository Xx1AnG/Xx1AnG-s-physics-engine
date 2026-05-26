#include "mpe/Solver/ImpulseSolver.h"

#include <algorithm>
#include <cmath>
#include <functional>

#include "mpe/Core/RigidBody.h"

namespace mpe {

namespace {

constexpr float kContactPointQuantization = 0.05f;
constexpr float kContactNormalQuantization = 0.05f;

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
        return std::max(0.0f, bodyA.getMaterial().friction);
    }

    return std::sqrt(std::max(0.0f, bodyA.getMaterial().friction) *
                     std::max(0.0f, bodyB->getMaterial().friction));
}

float combinedRollingFriction(const RigidBody& bodyA, const RigidBody* bodyB) {
    if (!bodyB) {
        return std::max(0.0f, bodyA.getMaterial().rollingFriction);
    }

    return std::sqrt(std::max(0.0f, bodyA.getMaterial().rollingFriction) *
                     std::max(0.0f, bodyB->getMaterial().rollingFriction));
}

Vec3 applyWorldInvInertia(const RigidBody& body, const Vec3& value) {
    return body.getWorldInvInertia() * value;
}

Vec3 velocityAtPoint(const RigidBody& body, const Vec3& point) {
    if (body.isStatic()) {
        return Vec3();
    }

    const Vec3 radius = point - body.getPosition();
    return body.getVelocity() + body.getAngularVelocity().cross(radius);
}

float angularMassTerm(const RigidBody& body, const Vec3& radius, const Vec3& direction) {
    if (body.isStatic()) {
        return 0.0f;
    }

    const Vec3 angularAxis = radius.cross(direction);
    const Vec3 weightedAngularAxis = applyWorldInvInertia(body, angularAxis);
    return weightedAngularAxis.cross(radius).dot(direction);
}

float effectiveMassDenominator(const RigidBody& bodyA,
                               const RigidBody* bodyB,
                               const Vec3& point,
                               const Vec3& direction) {
    const Vec3 radiusA = point - bodyA.getPosition();
    const Vec3 radiusB = bodyB ? point - bodyB->getPosition() : Vec3();

    const float invMassA = bodyA.isStatic() ? 0.0f : bodyA.getInvMass();
    const float invMassB = (!bodyB || bodyB->isStatic()) ? 0.0f : bodyB->getInvMass();

    return invMassA + invMassB +
           angularMassTerm(bodyA, radiusA, direction) +
           (bodyB ? angularMassTerm(*bodyB, radiusB, direction) : 0.0f);
}

void applyImpulseAtPoint(RigidBody& bodyA,
                         RigidBody* bodyB,
                         const Vec3& impulse,
                         const Vec3& point) {
    if (!bodyA.isStatic()) {
        bodyA.setVelocity(bodyA.getVelocity() + impulse * bodyA.getInvMass());
        const Vec3 radius = point - bodyA.getPosition();
        bodyA.setAngularVelocity(
            bodyA.getAngularVelocity() + applyWorldInvInertia(bodyA, radius.cross(impulse)));
    }

    if (bodyB && !bodyB->isStatic()) {
        bodyB->setVelocity(bodyB->getVelocity() - impulse * bodyB->getInvMass());
        const Vec3 radius = point - bodyB->getPosition();
        bodyB->setAngularVelocity(
            bodyB->getAngularVelocity() + applyWorldInvInertia(*bodyB, radius.cross(-impulse)));
    }
}

void applyRollingFrictionToBody(RigidBody& body, const Vec3& normal, float amount) {
    if (body.isStatic() || amount <= 0.0f || normal.lengthSquared() <= 0.000001f) {
        return;
    }

    const Vec3 normalizedNormal = normal.normalized();
    const Vec3 angularVelocity = body.getAngularVelocity();
    const Vec3 tangentAngularVelocity =
        angularVelocity - normalizedNormal * angularVelocity.dot(normalizedNormal);

    body.setAngularVelocity(angularVelocity - tangentAngularVelocity * amount);
}

void applyRollingFriction(RigidBody& bodyA,
                          RigidBody* bodyB,
                          const Vec3& normal,
                          float rollingFriction,
                          float weight) {
    const float amount = std::max(0.0f, std::min(rollingFriction * weight, 1.0f));
    applyRollingFrictionToBody(bodyA, normal, amount);

    if (bodyB) {
        applyRollingFrictionToBody(*bodyB, normal, amount);
    }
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

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts, int iterations) const {
    ImpulseSolverStats stats;
    const int clampedIterations = std::max(0, iterations);
    if (contacts.empty() || clampedIterations == 0) {
        return stats;
    }

    stats.iterations = static_cast<std::size_t>(clampedIterations);
    stats.contacts = contacts.size() * stats.iterations;

    for (int iteration = 0; iteration < clampedIterations; ++iteration) {
        for (const Contact& contact : contacts) {
            if (!contact.bodyA) {
                continue;
            }

            RigidBody* bodyA = contact.bodyA;
            RigidBody* bodyB = contact.bodyB;

            if (iteration == 0) {
                applyRollingFriction(
                    *bodyA,
                    bodyB,
                    contact.normal,
                    combinedRollingFriction(*bodyA, bodyB),
                    contact.weight);
            }

            const float normalDenominator =
                effectiveMassDenominator(*bodyA, bodyB, contact.point, contact.normal);

            if (normalDenominator <= 0.000001f) {
                continue;
            }

            const Vec3 velocityA = velocityAtPoint(*bodyA, contact.point);
            const Vec3 velocityB = bodyB ? velocityAtPoint(*bodyB, contact.point) : Vec3();
            const float normalVelocity = (velocityA - velocityB).dot(contact.normal);

            if (normalVelocity >= 0.0f) {
                continue;
            }

            const float restitution = combinedRestitution(*bodyA, bodyB);
            const float impulseMagnitude =
                (-(1.0f + restitution) * normalVelocity / normalDenominator) * contact.weight;
            applyImpulseAtPoint(*bodyA, bodyB, contact.normal * impulseMagnitude, contact.point);

            const Vec3 updatedVelocityA = velocityAtPoint(*bodyA, contact.point);
            const Vec3 updatedVelocityB = bodyB ? velocityAtPoint(*bodyB, contact.point) : Vec3();
            const Vec3 relativeVelocity = updatedVelocityA - updatedVelocityB;
            const Vec3 tangentVelocity =
                relativeVelocity - contact.normal * relativeVelocity.dot(contact.normal);

            if (tangentVelocity.lengthSquared() <= 0.000001f) {
                continue;
            }

            const Vec3 tangent = tangentVelocity.normalized();
            const float tangentDenominator =
                effectiveMassDenominator(*bodyA, bodyB, contact.point, tangent);
            if (tangentDenominator <= 0.000001f) {
                continue;
            }

            const float tangentImpulseMagnitude = -relativeVelocity.dot(tangent) / tangentDenominator;
            const float maxFrictionImpulse = combinedFriction(*bodyA, bodyB) * impulseMagnitude;
            const float clampedTangentImpulse =
                std::max(-maxFrictionImpulse, std::min(tangentImpulseMagnitude, maxFrictionImpulse));

            applyImpulseAtPoint(*bodyA, bodyB, tangent * clampedTangentImpulse, contact.point);
        }
    }

    return stats;
}

ImpulseSolverStats ImpulseSolver::solve(const std::vector<Contact>& contacts,
                                        ContactImpulseCache& cache,
                                        bool warmStart,
                                        float warmStartScale,
                                        int iterations) const {
    ImpulseSolverStats stats;
    ContactImpulseCache* cachePtr = &cache;
    const float clampedWarmStartScale = std::max(0.0f, std::min(warmStartScale, 1.0f));
    const int clampedIterations = std::max(0, iterations);
    if (contacts.empty() || clampedIterations == 0) {
        return stats;
    }

    stats.iterations = static_cast<std::size_t>(clampedIterations);
    stats.contacts = contacts.size() * stats.iterations;

    if (warmStart) {
        for (const Contact& contact : contacts) {
            if (!contact.bodyA) {
                continue;
            }

            ContactImpulse* cachedImpulse = cache.find(contact);
            if (!cachedImpulse) {
                continue;
            }

            cachedImpulse->normalImpulse *= clampedWarmStartScale;
            cachedImpulse->tangentImpulse *= clampedWarmStartScale;

            const Vec3 warmImpulse =
                contact.normal * cachedImpulse->normalImpulse +
                cachedImpulse->tangent * cachedImpulse->tangentImpulse;

            if (warmImpulse.lengthSquared() <= 0.000001f) {
                continue;
            }

            applyImpulseAtPoint(
                *contact.bodyA,
                contact.bodyB,
                warmImpulse,
                contact.point);
            ++stats.warmStartedContacts;
        }
    }

    for (int iteration = 0; iteration < clampedIterations; ++iteration) {
        for (const Contact& contact : contacts) {
            if (!contact.bodyA) {
                continue;
            }

            RigidBody* bodyA = contact.bodyA;
            RigidBody* bodyB = contact.bodyB;
            ContactImpulse* cachedImpulse = cachePtr ? &cachePtr->getOrCreate(contact) : nullptr;

            if (iteration == 0) {
                applyRollingFriction(
                    *bodyA,
                    bodyB,
                    contact.normal,
                    combinedRollingFriction(*bodyA, bodyB),
                    contact.weight);
            }

            const float normalDenominator =
                effectiveMassDenominator(*bodyA, bodyB, contact.point, contact.normal);

            if (normalDenominator <= 0.000001f) {
                continue;
            }

            const Vec3 velocityA = velocityAtPoint(*bodyA, contact.point);
            const Vec3 velocityB = bodyB ? velocityAtPoint(*bodyB, contact.point) : Vec3();
            const float normalVelocity = (velocityA - velocityB).dot(contact.normal);

            const float restitution = combinedRestitution(*bodyA, bodyB);
            float impulseMagnitude =
                (-(1.0f + restitution) * normalVelocity / normalDenominator) * contact.weight;

            if (cachedImpulse) {
                const float previousNormalImpulse = cachedImpulse->normalImpulse;
                cachedImpulse->normalImpulse =
                    std::max(previousNormalImpulse + impulseMagnitude, 0.0f);
                impulseMagnitude = cachedImpulse->normalImpulse - previousNormalImpulse;
            } else if (normalVelocity >= 0.0f) {
                continue;
            }

            applyImpulseAtPoint(*bodyA, bodyB, contact.normal * impulseMagnitude, contact.point);

            const Vec3 updatedVelocityA = velocityAtPoint(*bodyA, contact.point);
            const Vec3 updatedVelocityB = bodyB ? velocityAtPoint(*bodyB, contact.point) : Vec3();
            const Vec3 relativeVelocity = updatedVelocityA - updatedVelocityB;
            const Vec3 tangentVelocity =
                relativeVelocity - contact.normal * relativeVelocity.dot(contact.normal);

            if (tangentVelocity.lengthSquared() <= 0.000001f) {
                continue;
            }

            const Vec3 tangent = tangentVelocity.normalized();
            const float tangentDenominator =
                effectiveMassDenominator(*bodyA, bodyB, contact.point, tangent);
            if (tangentDenominator <= 0.000001f) {
                continue;
            }

            const float tangentImpulseMagnitude = -relativeVelocity.dot(tangent) / tangentDenominator;
            float clampedTangentImpulse = tangentImpulseMagnitude;

            if (cachedImpulse) {
                if (cachedImpulse->tangent.lengthSquared() > 0.000001f &&
                    cachedImpulse->tangent.dot(tangent) < 0.95f) {
                    cachedImpulse->tangentImpulse = 0.0f;
                }

                const float maxFrictionImpulse =
                    combinedFriction(*bodyA, bodyB) * cachedImpulse->normalImpulse;
                const float previousTangentImpulse = cachedImpulse->tangentImpulse;
                cachedImpulse->tangentImpulse =
                    std::max(-maxFrictionImpulse,
                             std::min(previousTangentImpulse + tangentImpulseMagnitude,
                                      maxFrictionImpulse));
                cachedImpulse->tangent = tangent;
                clampedTangentImpulse = cachedImpulse->tangentImpulse - previousTangentImpulse;
            } else {
                const float maxFrictionImpulse = combinedFriction(*bodyA, bodyB) * impulseMagnitude;
                clampedTangentImpulse =
                    std::max(-maxFrictionImpulse, std::min(tangentImpulseMagnitude, maxFrictionImpulse));
            }

            applyImpulseAtPoint(*bodyA, bodyB, tangent * clampedTangentImpulse, contact.point);
        }
    }

    return stats;
}

} // namespace mpe
