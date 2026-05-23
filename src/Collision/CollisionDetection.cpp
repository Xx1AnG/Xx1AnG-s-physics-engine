#include "mpe/Collision/CollisionDetection.h"

#include <cmath>
#include <memory>

#include "mpe/Core/Shape.h"

namespace mpe {

bool detectSphereGroundContact(RigidBody& body, float groundY, Contact& outContact) {
    if (body.isStatic() || !body.getShape()) {
        return false;
    }

    if (body.getShape()->getType() != ShapeType::Sphere) {
        return false;
    }

    const auto sphere = std::static_pointer_cast<SphereShape>(body.getShape());
    const float sphereBottomY = body.getPosition().y - sphere->radius;

    if (sphereBottomY >= groundY) {
        return false;
    }

    outContact.bodyA = &body;
    outContact.bodyB = nullptr;
    outContact.normal = Vec3(0.0f, 1.0f, 0.0f);
    outContact.penetrationDepth = groundY - sphereBottomY;
    return true;
}

bool detectSphereSphereContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact) {
    if ((bodyA.isStatic() && bodyB.isStatic()) || !bodyA.getShape() || !bodyB.getShape()) {
        return false;
    }

    if (bodyA.getShape()->getType() != ShapeType::Sphere ||
        bodyB.getShape()->getType() != ShapeType::Sphere) {
        return false;
    }

    const auto sphereA = std::static_pointer_cast<SphereShape>(bodyA.getShape());
    const auto sphereB = std::static_pointer_cast<SphereShape>(bodyB.getShape());
    const Vec3 delta = bodyA.getPosition() - bodyB.getPosition();
    const float distanceSquared = delta.lengthSquared();
    const float radiusSum = sphereA->radius + sphereB->radius;

    if (distanceSquared >= radiusSum * radiusSum) {
        return false;
    }

    const float distance = std::sqrt(distanceSquared);
    const Vec3 normal = distance > 0.0001f
        ? delta / distance
        : Vec3(0.0f, 1.0f, 0.0f);

    outContact.bodyA = &bodyA;
    outContact.bodyB = &bodyB;
    outContact.normal = normal;
    outContact.penetrationDepth = radiusSum - distance;
    return true;
}

} // namespace mpe
