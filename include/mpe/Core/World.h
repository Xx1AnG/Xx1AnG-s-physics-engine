#pragma once

#include <memory>
#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Math/Vec3.h"

namespace mpe {

class World {
public:
    World();

    void addBody(const std::shared_ptr<RigidBody>& body);
    void step(float dt);

    const std::vector<std::shared_ptr<RigidBody>>& getBodies() const;

    void setGravity(const Vec3& gravity);
    const Vec3& getGravity() const;

    void setGroundY(float groundY);
    float getGroundY() const;

private:
    void applyGravity();
    void detectContacts(std::vector<Contact>& contacts);
    void correctGroundPenetration();

    std::vector<std::shared_ptr<RigidBody>> m_bodies;
    Vec3 m_gravity;
    float m_groundY;
};

} // namespace mpe
