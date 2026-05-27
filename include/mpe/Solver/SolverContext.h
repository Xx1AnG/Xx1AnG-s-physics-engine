#pragma once

#include "mpe/Core/WorldSettings.h"

namespace mpe {

class ContactImpulseCache;

struct SolverSettings {
    int velocityIterations = 8;
    int positionIterations = 6;
    float positionCorrectionPercent = 0.8f;
    float positionPenetrationSlop = 0.001f;
    bool splitImpulseEnabled = true;
    bool warmStarting = true;
    float warmStartScale = 0.85f;

    static SolverSettings fromWorldSettings(const WorldSettings& settings) {
        SolverSettings solverSettings;
        solverSettings.velocityIterations = settings.velocityIterations;
        solverSettings.positionIterations = settings.positionIterations;
        solverSettings.positionCorrectionPercent = settings.positionCorrectionPercent;
        solverSettings.positionPenetrationSlop = settings.positionPenetrationSlop;
        solverSettings.splitImpulseEnabled = settings.splitImpulseEnabled;
        solverSettings.warmStarting = settings.warmStarting;
        solverSettings.warmStartScale = settings.warmStartScale;
        return solverSettings;
    }
};

struct SolverContext {
    float dt = 0.0f;
    SolverSettings settings;
    ContactImpulseCache* impulseCache = nullptr;
};

} // namespace mpe
