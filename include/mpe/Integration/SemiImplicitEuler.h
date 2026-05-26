#pragma once

#include "mpe/Core/RigidBody.h"

namespace mpe {

class SemiImplicitEuler {
public:
    static void integrate(RigidBody& body, float dt);
    static void integrateVelocities(RigidBody& body, float dt);
    static void integratePositions(RigidBody& body, float dt);
};

} // namespace mpe
