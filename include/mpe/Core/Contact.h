#pragma once

#include <cstdint>

#include "mpe/Math/Vec3.h"

namespace mpe {

class RigidBody;

using ContactId = std::uint64_t;

enum class ContactFeatureType {
    None,
    SphereSphere,
    SpherePlane,
    SphereBox,
    SphereCapsule,
    CapsulePlane,
    CapsuleBox,
    CapsuleCapsule,
    BoxPlaneCorner,
    BoxBoxFace,
    BoxBoxEdge,
    BoxBoxCorner
};

struct ContactFeature {
    ContactFeatureType type = ContactFeatureType::None;
    int featureA = -1;
    int featureB = -1;
    int featureC = -1;
    int featureD = -1;

    constexpr bool isValid() const {
        return type != ContactFeatureType::None;
    }
};

struct Contact {
    // normal points in the direction that pushes bodyA away from bodyB.
    // bodyB can be null for static environment contacts such as the ground.
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
    Vec3 point = Vec3();
    Vec3 normal = Vec3(0.0f, 1.0f, 0.0f);
    float penetrationDepth = 0.0f;
    float weight = 1.0f;
    ContactFeature feature;
};

ContactId makeContactId(const Contact& contact);

} // namespace mpe
