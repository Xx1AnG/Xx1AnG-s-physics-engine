#pragma once

#include <memory>

#include "mpe/Core/Material.h"
#include "mpe/Core/Shape.h"
#include "mpe/Math/Mat3.h"
#include "mpe/Math/Quat.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

class RigidBody {
public:
    RigidBody(std::shared_ptr<Shape> shape,
              float mass,
              const Vec3& position,
              const Vec3& velocity = Vec3(),
              bool isStatic = false,
              const Material& material = Material());

    void applyForce(const Vec3& force);
    void applyTorque(const Vec3& torque);
    void clearForces();
    void wakeUp();
    void sleep();
    bool isAwake() const;
    bool isSleeping() const;
    float getSleepTime() const;
    void resetSleepTime();
    void addSleepTime(float dt);

    const Vec3& getPosition() const;
    void setPosition(const Vec3& position);

    const Vec3& getVelocity() const;
    void setVelocity(const Vec3& velocity);

    const Quat& getOrientation() const;
    void setOrientation(const Quat& orientation);

    const Vec3& getAngularVelocity() const;
    void setAngularVelocity(const Vec3& angularVelocity);

    float getLinearDamping() const;
    void setLinearDamping(float damping);

    float getAngularDamping() const;
    void setAngularDamping(float damping);

    const Vec3& getForce() const;
    const Vec3& getTorque() const;
    float getMass() const;
    float getInvMass() const;
    const Vec3& getInertia() const;
    const Vec3& getInvInertia() const;
    Mat3 getWorldInvInertia() const;
    bool isStatic() const;

    std::shared_ptr<Shape> getShape() const;

    const Material& getMaterial() const;
    void setMaterial(const Material& material);

private:
    Vec3 m_position;
    Vec3 m_velocity;
    Vec3 m_force;
    Quat m_orientation;
    Vec3 m_angularVelocity;
    Vec3 m_torque;
    float m_linearDamping;
    float m_angularDamping;
    float m_sleepTime;
    float m_mass;
    float m_invMass;
    Vec3 m_inertia;
    Vec3 m_invInertia;
    bool m_isStatic;
    bool m_isAwake;
    std::shared_ptr<Shape> m_shape;
    Material m_material;
};

} // namespace mpe
