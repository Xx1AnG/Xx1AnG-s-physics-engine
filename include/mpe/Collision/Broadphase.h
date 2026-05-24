#pragma once

#include <memory>
#include <vector>

#include "mpe/Core/RigidBody.h"

namespace mpe {

struct BodyPair {
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
};

class Broadphase {
public:
    std::vector<BodyPair> computePairs(
        const std::vector<std::shared_ptr<RigidBody>>& bodies) const;
};

} // namespace mpe
