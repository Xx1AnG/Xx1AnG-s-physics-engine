#pragma once

#include "mpe/Math/Vec3.h"

namespace mpe {

class RigidBody;

struct Contact {
    // normal points in the direction that pushes bodyA away from bodyB.
    // bodyB can be null for static environment contacts such as the ground.
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
    Vec3 point = Vec3();
    Vec3 normal = Vec3(0.0f, 1.0f, 0.0f);
    float penetrationDepth = 0.0f;
    float weight = 1.0f;
};

} // namespace mpe
