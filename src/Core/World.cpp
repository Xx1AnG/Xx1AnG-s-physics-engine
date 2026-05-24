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

namespace mpe {

namespace {

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

WorldSettings sanitizeSettings(WorldSettings settings) {
    settings.positionIterations = std::max(0, settings.positionIterations);
    settings.positionCorrectionPercent =
        clampFloat(settings.positionCorrectionPercent, 0.0f, 1.0f);
    settings.positionPenetrationSlop = std::max(0.0f, settings.positionPenetrationSlop);
    settings.warmStartScale = clampFloat(settings.warmStartScale, 0.0f, 1.0f);
    return settings;
}

} // namespace

World::World()
    : m_settings(),
      m_stats(),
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
    m_stats.broadphasePairs = detectContacts(contacts);
    m_stats.contacts = contacts.size();

    // The impulse solver changes velocity immediately; the penalty solver then
    // adds spring-damper forces to stabilize penetrations over time.
    ImpulseSolver impulseSolver;
    if (m_settings.warmStarting) {
        const ImpulseSolverStats impulseStats =
            impulseSolver.solve(contacts, *m_impulseCache, true, m_settings.warmStartScale);
        m_stats.warmStartedContacts += impulseStats.warmStartedContacts;
    } else {
        impulseSolver.solve(contacts);
    }

    PenaltySolver penaltySolver;
    penaltySolver.solve(contacts);

    for (const auto& body : m_bodies) {
        SemiImplicitEuler::integrate(*body, dt);
    }

    solvePositionConstraints();

    std::vector<Contact> postPositionContacts;
    detectContacts(postPositionContacts);
    m_stats.postPositionContacts = postPositionContacts.size();
    impulseSolver.solve(postPositionContacts);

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
        if (!body->isStatic()) {
            body->applyForce(m_settings.gravity * body->getMass());
        }
    }
}

std::size_t World::detectContacts(std::vector<Contact>& contacts) const {
    const Broadphase broadphase;
    const std::vector<BodyPair> pairs = broadphase.computePairs(m_bodies);

    for (const BodyPair& pair : pairs) {
        mpe::detectContacts(*pair.bodyA, *pair.bodyB, contacts);
    }

    return pairs.size();
}

void World::solvePositionConstraints() {
    const PositionSolver positionSolver(
        m_settings.positionCorrectionPercent,
        m_settings.positionPenetrationSlop);

    for (int i = 0; i < m_settings.positionIterations; ++i) {
        std::vector<Contact> contacts;
        detectContacts(contacts);

        if (contacts.empty()) {
            break;
        }

        ++m_stats.positionIterations;
        m_stats.positionContacts += contacts.size();
        positionSolver.solve(contacts);
    }
}

} // namespace mpe
