#pragma once

#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Math/Mat3.h"
#include "mpe/Math/Quat.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

class RigidBody;

struct ContactImpulse {
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
    Vec3 tangent = Vec3();
};

struct SolverBody {
    RigidBody* source = nullptr;
    Vec3 position = Vec3();
    Quat orientation = Quat();
    Vec3 linearVelocity = Vec3();
    Vec3 angularVelocity = Vec3();
    Vec3 splitLinearVelocity = Vec3();
    Vec3 splitAngularVelocity = Vec3();
    Mat3 worldInvInertia = Mat3();
    float invMass = 0.0f;
    bool isStatic = true;

    static SolverBody fromRigidBody(RigidBody& body);

    Vec3 velocityAtPoint(const Vec3& point) const;
    Vec3 splitVelocityAtPoint(const Vec3& point) const;
    void applyImpulse(const Vec3& impulse, const Vec3& point);
    void applySplitImpulse(const Vec3& impulse, const Vec3& point);
    void applyRollingFriction(const Vec3& normal, float amount);
    void integrateSplitImpulse(float dt);
    void writeBackVelocities() const;
    void writeBackTransform() const;
};

struct ContactConstraint {
    const Contact* source = nullptr;
    int bodyA = -1;
    int bodyB = -1;
    Vec3 point = Vec3();
    Vec3 normal = Vec3(0.0f, 1.0f, 0.0f);
    float weight = 1.0f;
    float normalMass = 0.0f;
    float restitution = 0.0f;
    float friction = 0.0f;
    float staticFriction = 0.0f;
    float dynamicFriction = 0.0f;
    float rollingFriction = 0.0f;
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
    Vec3 tangent = Vec3();
    float splitImpulse = 0.0f;
    ContactImpulse* accumulatedImpulse = nullptr;
};

struct ConstraintSolverWorkspace {
    std::vector<SolverBody> bodies;
    std::vector<ContactConstraint> contacts;

    void clear();
    void integrateSplitImpulses(float dt);
    void writeBackVelocities() const;
    void writeBackTransforms() const;
};

} // namespace mpe
