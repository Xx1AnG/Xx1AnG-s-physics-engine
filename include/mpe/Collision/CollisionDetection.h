#pragma once

#include <vector>

#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"

namespace mpe {

bool detectContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact);
void detectContacts(RigidBody& bodyA, RigidBody& bodyB, std::vector<Contact>& contacts);
bool detectSphereSphereContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact);
bool detectSpherePlaneContact(RigidBody& sphereBody, RigidBody& planeBody, Contact& outContact);
bool detectSphereBoxContact(RigidBody& sphereBody, RigidBody& boxBody, Contact& outContact);
bool detectSphereCapsuleContact(RigidBody& sphereBody, RigidBody& capsuleBody, Contact& outContact);
bool detectBoxPlaneContact(RigidBody& boxBody, RigidBody& planeBody, Contact& outContact);
bool detectBoxBoxContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact);
bool detectCapsulePlaneContact(RigidBody& capsuleBody, RigidBody& planeBody, Contact& outContact);
bool detectCapsuleBoxContact(RigidBody& capsuleBody, RigidBody& boxBody, Contact& outContact);
bool detectCapsuleCapsuleContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact);

} // namespace mpe
