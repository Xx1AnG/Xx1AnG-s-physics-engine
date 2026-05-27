#pragma once

#include "mpe/Math/Vec3.h"

namespace mpe {

struct WorldSettings {
    Vec3 gravity = Vec3(0.0f, -9.81f, 0.0f);
    int velocityIterations = 8;
    int positionIterations = 6;
    float positionCorrectionPercent = 0.8f;
    float positionPenetrationSlop = 0.001f;
    bool splitImpulseEnabled = true;
    bool penaltyForcesEnabled = false;
    float penaltyForceScale = 1.0f;
    bool warmStarting = true;
    float warmStartScale = 0.85f;
    bool sleepingEnabled = true;
    float sleepLinearVelocityThreshold = 0.04f;
    float sleepAngularVelocityThreshold = 0.04f;
    float sleepTimeThreshold = 0.5f;
};

} // namespace mpe
