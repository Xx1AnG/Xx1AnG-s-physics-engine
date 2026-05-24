#include "mpe/Collision/Broadphase.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Core/Shape.h"

namespace mpe {

namespace {

bool isPlane(const RigidBody& body) {
    return body.getShape() && body.getShape()->getType() == ShapeType::Plane;
}

Vec3 absVec3(const Vec3& value) {
    return Vec3(std::fabs(value.x), std::fabs(value.y), std::fabs(value.z));
}

struct Proxy {
    RigidBody* body = nullptr;
    AABB aabb;
};

} // namespace

bool AABB::overlaps(const AABB& other) const {
    return min.x <= other.max.x && max.x >= other.min.x &&
           min.y <= other.max.y && max.y >= other.min.y &&
           min.z <= other.max.z && max.z >= other.min.z;
}

bool computeAABB(const RigidBody& body, AABB& outAABB) {
    if (!body.getShape()) {
        return false;
    }

    const Shape& shape = *body.getShape();
    const Vec3 position = body.getPosition();

    if (shape.getType() == ShapeType::Sphere) {
        const auto& sphere = static_cast<const SphereShape&>(shape);
        const Vec3 radius(sphere.radius, sphere.radius, sphere.radius);
        outAABB.min = position - radius;
        outAABB.max = position + radius;
        return true;
    }

    if (shape.getType() == ShapeType::Box) {
        const auto& box = static_cast<const BoxShape&>(shape);
        const Vec3 axisX = absVec3(body.getOrientation().rotate(Vec3(1.0f, 0.0f, 0.0f)));
        const Vec3 axisY = absVec3(body.getOrientation().rotate(Vec3(0.0f, 1.0f, 0.0f)));
        const Vec3 axisZ = absVec3(body.getOrientation().rotate(Vec3(0.0f, 0.0f, 1.0f)));
        const Vec3 extents(
            axisX.x * box.halfExtents.x + axisY.x * box.halfExtents.y + axisZ.x * box.halfExtents.z,
            axisX.y * box.halfExtents.x + axisY.y * box.halfExtents.y + axisZ.y * box.halfExtents.z,
            axisX.z * box.halfExtents.x + axisY.z * box.halfExtents.y + axisZ.z * box.halfExtents.z);

        outAABB.min = position - extents;
        outAABB.max = position + extents;
        return true;
    }

    return false;
}

std::vector<BodyPair> Broadphase::computePairs(
    const std::vector<std::shared_ptr<RigidBody>>& bodies) const {
    std::vector<BodyPair> pairs;
    std::vector<Proxy> proxies;
    proxies.reserve(bodies.size());

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!bodies[i] || !bodies[i]->getShape()) {
            continue;
        }

        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (!bodies[j] || !bodies[j]->getShape()) {
                continue;
            }

            RigidBody& bodyA = *bodies[i];
            RigidBody& bodyB = *bodies[j];

            if (bodyA.isStatic() && bodyB.isStatic()) {
                continue;
            }

            if (isPlane(bodyA) || isPlane(bodyB)) {
                pairs.push_back(BodyPair{&bodyA, &bodyB});
            }
        }
    }

    for (const auto& body : bodies) {
        if (!body || !body->getShape() || isPlane(*body)) {
            continue;
        }

        AABB aabb;
        if (computeAABB(*body, aabb)) {
            proxies.push_back(Proxy{body.get(), aabb});
        }
    }

    std::sort(proxies.begin(), proxies.end(), [](const Proxy& lhs, const Proxy& rhs) {
        return lhs.aabb.min.x < rhs.aabb.min.x;
    });

    for (std::size_t i = 0; i < proxies.size(); ++i) {
        const Proxy& proxyA = proxies[i];

        for (std::size_t j = i + 1; j < proxies.size(); ++j) {
            const Proxy& proxyB = proxies[j];

            if (proxyB.aabb.min.x > proxyA.aabb.max.x) {
                break;
            }

            RigidBody& bodyA = *proxyA.body;
            RigidBody& bodyB = *proxyB.body;
            if (bodyA.isStatic() && bodyB.isStatic()) {
                continue;
            }

            if (proxyA.aabb.overlaps(proxyB.aabb)) {
                pairs.push_back(BodyPair{&bodyA, &bodyB});
            }
        }
    }

    return pairs;
}

} // namespace mpe
