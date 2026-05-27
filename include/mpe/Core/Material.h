#pragma once

namespace mpe {

struct Material {
    constexpr Material() = default;

    constexpr Material(float stiffnessValue,
                       float dampingValue,
                       float restitutionValue = 0.0f,
                       float frictionValue = 0.5f,
                       float rollingFrictionValue = 0.0f)
        : stiffness(stiffnessValue),
          damping(dampingValue),
          restitution(restitutionValue),
          friction(frictionValue),
          staticFriction(frictionValue),
          dynamicFriction(frictionValue),
          rollingFriction(rollingFrictionValue) {}

    constexpr Material(float stiffnessValue,
                       float dampingValue,
                       float restitutionValue,
                       float staticFrictionValue,
                       float dynamicFrictionValue,
                       float rollingFrictionValue)
        : stiffness(stiffnessValue),
          damping(dampingValue),
          restitution(restitutionValue),
          friction(dynamicFrictionValue),
          staticFriction(staticFrictionValue),
          dynamicFriction(dynamicFrictionValue),
          rollingFriction(rollingFrictionValue) {}

    float stiffness = 10000.0f;
    float damping = 80.0f;
    float restitution = 0.0f;
    // Kept as a backward-compatible alias for older examples. New solver code
    // uses staticFriction and dynamicFriction.
    float friction = 0.5f;
    float staticFriction = 0.5f;
    float dynamicFriction = 0.5f;
    float rollingFriction = 0.0f;
};

} // namespace mpe
