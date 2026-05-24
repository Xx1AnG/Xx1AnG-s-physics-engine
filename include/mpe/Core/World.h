#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Core/WorldSettings.h"
#include "mpe/Core/WorldStats.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

class ContactImpulseCache;

class World {
public:
    World();
    ~World();

    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&&) noexcept;
    World& operator=(World&&) noexcept;

    void addBody(const std::shared_ptr<RigidBody>& body);
    void step(float dt);

    const std::vector<std::shared_ptr<RigidBody>>& getBodies() const;

    void setGravity(const Vec3& gravity);
    const Vec3& getGravity() const;

    void setSettings(const WorldSettings& settings);
    const WorldSettings& getSettings() const;
    const WorldStats& getStats() const;

    void setPositionIterations(int iterations);
    int getPositionIterations() const;

    void setPositionCorrectionPercent(float percent);
    float getPositionCorrectionPercent() const;

    void setPositionPenetrationSlop(float slop);
    float getPositionPenetrationSlop() const;

private:
    void applyGravity();
    std::size_t detectContacts(std::vector<Contact>& contacts) const;
    void solvePositionConstraints();

    std::vector<std::shared_ptr<RigidBody>> m_bodies;
    WorldSettings m_settings;
    WorldStats m_stats;
    std::unique_ptr<ContactImpulseCache> m_impulseCache;
};

} // namespace mpe
