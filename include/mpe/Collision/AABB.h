#pragma once

#include "mpe/Core/RigidBody.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

struct AABB {
    Vec3 min;
    Vec3 max;

    bool overlaps(const AABB& other) const;
};

bool computeAABB(const RigidBody& body, AABB& outAABB);

} // namespace mpe
