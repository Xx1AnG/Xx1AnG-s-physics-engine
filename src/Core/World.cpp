#include "mpe/Core/World.h"

#include <memory>

#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Core/Shape.h"
#include "mpe/Integration/SemiImplicitEuler.h"
#include "mpe/Solver/PenaltySolver.h"

namespace mpe {

World::World()
    : m_gravity(0.0f, -9.81f, 0.0f),
      m_groundY(0.0f) {}

void World::addBody(const std::shared_ptr<RigidBody>& body) {
    m_bodies.push_back(body);
}

void World::step(float dt) {
    for (const auto& body : m_bodies) {
        body->clearForces();
    }

    applyGravity();

    std::vector<Contact> contacts;
    detectContacts(contacts);

    // The penalty solver converts penetration and normal velocity into a force.
    PenaltySolver solver;
    solver.solve(contacts);

    for (const auto& body : m_bodies) {
        SemiImplicitEuler::integrate(*body, dt);
    }

    correctGroundPenetration();
}

const std::vector<std::shared_ptr<RigidBody>>& World::getBodies() const {
    return m_bodies;
}

void World::setGravity(const Vec3& gravity) {
    m_gravity = gravity;
}

const Vec3& World::getGravity() const {
    return m_gravity;
}

void World::setGroundY(float groundY) {
    m_groundY = groundY;
}

float World::getGroundY() const {
    return m_groundY;
}

void World::applyGravity() {
    for (const auto& body : m_bodies) {
        if (!body->isStatic()) {
            body->applyForce(m_gravity * body->getMass());
        }
    }
}

void World::detectContacts(std::vector<Contact>& contacts) {
    for (const auto& body : m_bodies) {
        Contact contact;
        if (detectSphereGroundContact(*body, m_groundY, contact)) {
            contacts.push_back(contact);
        }
    }

    for (std::size_t i = 0; i < m_bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < m_bodies.size(); ++j) {
            Contact contact;
            if (detectSphereSphereContact(*m_bodies[i], *m_bodies[j], contact)) {
                contacts.push_back(contact);
            }
        }
    }
}

void World::correctGroundPenetration() {
    for (const auto& body : m_bodies) {
        if (body->isStatic() || !body->getShape()) {
            continue;
        }

        if (body->getShape()->getType() != ShapeType::Sphere) {
            continue;
        }

        const auto sphere = std::static_pointer_cast<SphereShape>(body->getShape());
        const float minCenterY = m_groundY + sphere->radius;
        // Leave a little penetration for the penalty force to resolve, but
        // prevent large visual sinking if parameters are changed later.
        const float maxAllowedPenetration = 0.05f;
        const float correctionY = minCenterY - maxAllowedPenetration;

        Vec3 position = body->getPosition();
        if (position.y < correctionY) {
            position.y = correctionY;
            body->setPosition(position);
        }
    }
}

} // namespace mpe
