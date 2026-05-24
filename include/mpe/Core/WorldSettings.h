#pragma once

#include "mpe/Math/Vec3.h"

namespace mpe {

struct WorldSettings {
    Vec3 gravity = Vec3(0.0f, -9.81f, 0.0f);
    int positionIterations = 6;
    float positionCorrectionPercent = 0.8f;
    float positionPenetrationSlop = 0.001f;
    bool warmStarting = true;
    float warmStartScale = 0.85f;
};

} // namespace mpe
