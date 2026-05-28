#include "mpe/Core/World.h"

#include <algorithm>
#include <cstddef>
#include <memory>

#include "mpe/Collision/Broadphase.h"
#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Integration/SemiImplicitEuler.h"
#include "mpe/Solver/ImpulseSolver.h"
#include "mpe/Solver/PenaltySolver.h"
#include "mpe/Solver/PositionSolver.h"
#include "mpe/Solver/SolverContext.h"

namespace mpe {

namespace {

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

WorldSettings sanitizeSettings(WorldSettings settings) {
    settings.velocityIterations = std::max(0, settings.velocityIterations);
    settings.positionIterations = std::max(0, settings.positionIterations);
    settings.positionCorrectionPercent =
        clampFloat(settings.positionCorrectionPercent, 0.0f, 1.0f);
    settings.positionPenetrationSlop = std::max(0.0f, settings.positionPenetrationSlop);
    settings.penaltyForceScale = std::max(0.0f, settings.penaltyForceScale);
    settings.warmStartScale = clampFloat(settings.warmStartScale, 0.0f, 1.0f);
    settings.sleepLinearVelocityThreshold =
        std::max(0.0f, settings.sleepLinearVelocityThreshold);
    settings.sleepAngularVelocityThreshold =
        std::max(0.0f, settings.sleepAngularVelocityThreshold);
    settings.sleepTimeThreshold = std::max(0.0f, settings.sleepTimeThreshold);
    return settings;
}

bool isDynamicBody(const RigidBody* body) {
    return body && !body->isStatic();
}

Vec3 velocityAtContactPoint(const RigidBody* body, const Vec3& point) {
    if (!body || body->isStatic()) {
        return Vec3();
    }

    return body->getVelocity() +
           body->getAngularVelocity().cross(point - body->getPosition());
}

bool isContactBelowSleepVelocity(const Contact& contact, const WorldSettings& settings) {
    const Vec3 relativeVelocity =
        velocityAtContactPoint(contact.bodyA, contact.point) -
        velocityAtContactPoint(contact.bodyB, contact.point);

    const float contactThreshold =
        settings.sleepLinearVelocityThreshold * 0.25f;
    const float contactThresholdSquared = contactThreshold * contactThreshold;
    if (contact.normal.lengthSquared() <= 0.000001f) {
        return relativeVelocity.lengthSquared() <= contactThresholdSquared;
    }

    const Vec3 normal = contact.normal.normalized();
    const float normalVelocity = relativeVelocity.dot(normal);
    const Vec3 tangentVelocity = relativeVelocity - normal * normalVelocity;

    return normalVelocity * normalVelocity <= contactThresholdSquared &&
           tangentVelocity.lengthSquared() <= contactThresholdSquared;
}

bool areIslandContactsBelowSleepVelocity(const Island& island,
                                         const WorldSettings& settings) {
    for (const Contact& contact : island.contacts) {
        if (!isContactBelowSleepVelocity(contact, settings)) {
            return false;
        }
    }

    return true;
}

bool isBodyBelowSleepVelocity(const RigidBody& body, const WorldSettings& settings) {
    return body.getVelocity().lengthSquared() <=
               settings.sleepLinearVelocityThreshold * settings.sleepLinearVelocityThreshold &&
           body.getAngularVelocity().lengthSquared() <=
               settings.sleepAngularVelocityThreshold * settings.sleepAngularVelocityThreshold;
}

} // namespace

World::World()
    : m_settings(),
      m_stats(),
      m_broadphaseCache(std::make_unique<BroadphaseCache>()),
      m_impulseCache(std::make_unique<ContactImpulseCache>()) {}

World::~World() = default;

World::World(World&&) noexcept = default;

World& World::operator=(World&&) noexcept = default;

void World::addBody(const std::shared_ptr<RigidBody>& body) {
    m_bodies.push_back(body);
}

void World::step(float dt) {
    m_stats = WorldStats();
    m_impulseCache->beginFrame();

    for (const auto& body : m_bodies) {
        body->clearForces();
    }

    applyGravity();

    std::vector<Contact> contacts;
    detectCachedContacts(contacts);
    m_stats.contacts = contacts.size();
    const std::vector<Island> islands = IslandBuilder().build(m_bodies, contacts);
    const std::vector<const Island*> activeIslands = prepareActiveIslands(islands);
    const SolverContext solverContext{
        dt,
        SolverSettings::fromWorldSettings(m_settings),
        m_impulseCache.get()
    };

    solvePenaltyIslands(activeIslands);

    for (const auto& body : m_bodies) {
        SemiImplicitEuler::integrateVelocities(*body, dt);
    }

    // The impulse solver sees gravity velocity from this frame, so resting
    // contacts can produce support impulses immediately. Optional penalty
    // forces are only an auxiliary path.
    solveVelocityIslands(activeIslands, solverContext);

    for (const auto& body : m_bodies) {
        SemiImplicitEuler::integratePositions(*body, dt);
    }

    solvePositionConstraints(solverContext);
    solvePostPositionVelocity(solverContext);

    updateSleepState(islands, dt);
    countAwakeAndSleepingBodies();

    if (m_settings.warmStarting) {
        m_impulseCache->pruneUnused();
    } else {
        m_impulseCache->clear();
    }
    m_stats.cachedImpulses = m_impulseCache->size();
}

const std::vector<std::shared_ptr<RigidBody>>& World::getBodies() const {
    return m_bodies;
}

void World::setGravity(const Vec3& gravity) {
    m_settings.gravity = gravity;
}

const Vec3& World::getGravity() const {
    return m_settings.gravity;
}

void World::setSettings(const WorldSettings& settings) {
    m_settings = sanitizeSettings(settings);
}

const WorldSettings& World::getSettings() const {
    return m_settings;
}

const WorldStats& World::getStats() const {
    return m_stats;
}

const ContactImpulse* World::findCachedImpulseForDebug(const Contact& contact) const {
    return m_impulseCache ? m_impulseCache->findForDebug(contact) : nullptr;
}

const std::vector<BroadphasePairInfo>& World::getBroadphasePairsForDebug() const {
    static const std::vector<BroadphasePairInfo> emptyPairs;
    return m_broadphaseCache ? m_broadphaseCache->getPairInfos() : emptyPairs;
}

void World::setVelocityIterations(int iterations) {
    m_settings.velocityIterations = std::max(0, iterations);
}

int World::getVelocityIterations() const {
    return m_settings.velocityIterations;
}

void World::setPositionIterations(int iterations) {
    m_settings.positionIterations = std::max(0, iterations);
}

int World::getPositionIterations() const {
    return m_settings.positionIterations;
}

void World::setPositionCorrectionPercent(float percent) {
    m_settings.positionCorrectionPercent = clampFloat(percent, 0.0f, 1.0f);
}

float World::getPositionCorrectionPercent() const {
    return m_settings.positionCorrectionPercent;
}

void World::setPositionPenetrationSlop(float slop) {
    m_settings.positionPenetrationSlop = std::max(0.0f, slop);
}

float World::getPositionPenetrationSlop() const {
    return m_settings.positionPenetrationSlop;
}

void World::applyGravity() {
    for (const auto& body : m_bodies) {
        if (!body->isStatic() && body->isAwake()) {
            body->applyForce(m_settings.gravity * body->getMass());
        }
    }
}

std::vector<const Island*> World::prepareActiveIslands(const std::vector<Island>& islands) {
    std::vector<const Island*> activeIslands;
    m_stats.islands = islands.size();

    for (const Island& island : islands) {
        bool shouldBeAwake = !m_settings.sleepingEnabled;
        for (RigidBody* body : island.bodies) {
            if (body && body->isAwake()) {
                shouldBeAwake = true;
                break;
            }
        }

        if (!shouldBeAwake) {
            ++m_stats.sleepingIslands;
            continue;
        }

        ++m_stats.activeIslands;
        for (RigidBody* body : island.bodies) {
            if (!body || body->isStatic()) {
                continue;
            }

            if (body->isSleeping()) {
                ++m_stats.wokenBodies;
            }
            body->wakeUp();
        }

        activeIslands.push_back(&island);
    }

    return activeIslands;
}

std::vector<const Island*> World::collectAwakeIslands(
    const std::vector<Island>& islands) const {
    std::vector<const Island*> awakeIslands;

    for (const Island& island : islands) {
        bool hasAwakeBody = false;
        for (RigidBody* body : island.bodies) {
            if (body && body->isAwake()) {
                hasAwakeBody = true;
                break;
            }
        }

        if (hasAwakeBody) {
            awakeIslands.push_back(&island);
        }
    }

    return awakeIslands;
}

std::size_t World::detectContacts(std::vector<Contact>& contacts) const {
    const Broadphase broadphase;
    const std::vector<BodyPair> pairs = broadphase.computePairs(m_bodies);

    for (const BodyPair& pair : pairs) {
        mpe::detectContacts(*pair.bodyA, *pair.bodyB, contacts);
    }

    return pairs.size();
}

std::size_t World::detectCachedContacts(std::vector<Contact>& contacts) {
    const std::vector<BodyPair> pairs = m_broadphaseCache->computePairs(m_bodies);
    copyBroadphaseStats();

    for (const BodyPair& pair : pairs) {
        mpe::detectContacts(*pair.bodyA, *pair.bodyB, contacts);
    }

    return pairs.size();
}

void World::copyBroadphaseStats() {
    if (!m_broadphaseCache) {
        return;
    }

    const BroadphaseStats& broadphaseStats = m_broadphaseCache->getStats();
    m_stats.broadphasePairs = broadphaseStats.candidatePairs;
    m_stats.broadphaseProxies = broadphaseStats.proxyCount;
    m_stats.broadphaseProxyInsertions = broadphaseStats.proxyInsertions;
    m_stats.broadphaseProxyRemovals = broadphaseStats.proxyRemovals;
    m_stats.broadphaseFinitePairChecks = broadphaseStats.finitePairChecks;
    m_stats.broadphaseFilteredPairs = broadphaseStats.filteredPairs;
    m_stats.broadphaseNewPairs = broadphaseStats.newPairs;
    m_stats.broadphasePersistentPairs = broadphaseStats.persistentPairs;
    m_stats.broadphaseRemovedPairs = broadphaseStats.removedPairs;
    m_stats.broadphaseSortSwaps = broadphaseStats.sortSwaps;
    m_stats.broadphaseMaxPairLifetime = broadphaseStats.maxPairLifetime;
    m_stats.broadphaseAveragePairLifetime = broadphaseStats.averagePairLifetime;
}

void World::updateSleepState(const std::vector<Island>& islands, float dt) {
    if (!m_settings.sleepingEnabled) {
        for (const auto& body : m_bodies) {
            if (body && !body->isStatic()) {
                if (body->isSleeping()) {
                    ++m_stats.wokenBodies;
                }
                body->wakeUp();
            }
        }
        return;
    }

    for (const Island& island : islands) {
        if (island.bodies.empty()) {
            continue;
        }

        bool canSleep = true;
        for (RigidBody* body : island.bodies) {
            if (!body || body->isStatic()) {
                continue;
            }

            if (!isBodyBelowSleepVelocity(*body, m_settings)) {
                canSleep = false;
                break;
            }
        }

        if (canSleep && !areIslandContactsBelowSleepVelocity(island, m_settings)) {
            canSleep = false;
        }

        if (!canSleep) {
            for (RigidBody* body : island.bodies) {
                if (body && !body->isStatic()) {
                    body->wakeUp();
                    body->resetSleepTime();
                }
            }
            continue;
        }

        bool readyToSleep = true;
        for (RigidBody* body : island.bodies) {
            if (!body || body->isStatic() || body->isSleeping()) {
                continue;
            }

            body->addSleepTime(dt);
            if (body->getSleepTime() < m_settings.sleepTimeThreshold) {
                readyToSleep = false;
            }
        }

        if (!readyToSleep) {
            continue;
        }

        for (RigidBody* body : island.bodies) {
            if (body && body->isAwake()) {
                body->sleep();
                ++m_stats.bodiesPutToSleep;
            }
        }
    }
}

void World::countAwakeAndSleepingBodies() {
    for (const auto& body : m_bodies) {
        if (!body || body->isStatic()) {
            continue;
        }

        if (body->isSleeping()) {
            ++m_stats.sleepingBodies;
        } else {
            ++m_stats.awakeBodies;
        }
    }
}

void World::solvePenaltyIslands(const std::vector<const Island*>& islands) {
    if (!m_settings.penaltyForcesEnabled || m_settings.penaltyForceScale <= 0.0f) {
        return;
    }

    const PenaltySolver penaltySolver(m_settings.penaltyForceScale);

    for (const Island* island : islands) {
        if (!island || island->contacts.empty()) {
            continue;
        }

        m_stats.penaltyContacts += island->contacts.size();
        penaltySolver.solve(island->contacts);
    }
}

void World::solveVelocityIslands(const std::vector<const Island*>& islands,
                                 const SolverContext& context) {
    const ImpulseSolver impulseSolver;
    bool ranAnySolver = false;

    for (const Island* island : islands) {
        if (!island || island->contacts.empty()) {
            continue;
        }

        const ImpulseSolverStats impulseStats =
            impulseSolver.solve(island->contacts, context);
        if (impulseStats.iterations > 0 && impulseStats.contacts > 0) {
            ranAnySolver = true;
            ++m_stats.velocityIslandSolves;
        }

        m_stats.velocityContacts += impulseStats.contacts;
        m_stats.velocityNormalBlockSolves += impulseStats.normalBlockSolves;
        m_stats.velocityFrictionBlockSolves += impulseStats.frictionBlockSolves;
        m_stats.warmStartedContacts += impulseStats.warmStartedContacts;
    }

    if (ranAnySolver) {
        m_stats.velocityIterations +=
            static_cast<std::size_t>(context.settings.velocityIterations);
    }
}

void World::solvePositionConstraints(const SolverContext& context) {
    const PositionSolver positionSolver(
        context.settings.positionCorrectionPercent,
        context.settings.positionPenetrationSlop);
    const ImpulseSolver splitImpulseSolver;

    for (int i = 0; i < context.settings.positionIterations; ++i) {
        std::vector<Contact> contacts;
        detectContacts(contacts);

        if (contacts.empty()) {
            break;
        }

        ++m_stats.positionIterations;
        const std::vector<Island> islands = IslandBuilder().build(m_bodies, contacts);
        const std::vector<const Island*> awakeIslands = collectAwakeIslands(islands);

        for (const Island* island : awakeIslands) {
            if (!island || island->contacts.empty()) {
                continue;
            }

            m_stats.positionContacts += island->contacts.size();

            if (context.settings.splitImpulseEnabled) {
                const ImpulseSolverStats splitStats =
                    splitImpulseSolver.solveSplitImpulse(island->contacts, context, 1);
                if (splitStats.iterations > 0 && splitStats.contacts > 0) {
                    ++m_stats.positionIslandSolves;
                }
            } else {
                positionSolver.solve(island->contacts);
                ++m_stats.positionIslandSolves;
            }
        }
    }
}

void World::solvePostPositionVelocity(const SolverContext& context) {
    (void)context;

    std::vector<Contact> postPositionContacts;
    detectContacts(postPositionContacts);

    if (postPositionContacts.empty()) {
        return;
    }

    const std::vector<Island> islands =
        IslandBuilder().build(m_bodies, postPositionContacts);
    const std::vector<const Island*> awakeIslands = collectAwakeIslands(islands);
    const ImpulseSolver impulseSolver;

    for (const Island* island : awakeIslands) {
        if (!island || island->contacts.empty()) {
            continue;
        }

        m_stats.postPositionContacts += island->contacts.size();
        const ImpulseSolverStats impulseStats = impulseSolver.solve(island->contacts);
        if (impulseStats.iterations > 0 && impulseStats.contacts > 0) {
            ++m_stats.postPositionIslandSolves;
        }
        m_stats.postPositionNormalBlockSolves += impulseStats.normalBlockSolves;
        m_stats.postPositionFrictionBlockSolves += impulseStats.frictionBlockSolves;
    }
}

} // namespace mpe
