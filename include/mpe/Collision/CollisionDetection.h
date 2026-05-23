#pragma once

#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"

namespace mpe {

bool detectSphereGroundContact(RigidBody& body, float groundY, Contact& outContact);
bool detectSphereSphereContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact);

} // namespace mpe
