#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Collision/Broadphase.h"
#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Core/Contact.h"
#include "mpe/Core/Material.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Integration/SemiImplicitEuler.h"
#include "mpe/Math/Mat3.h"
#include "mpe/Math/Quat.h"
#include "mpe/Math/Vec3.h"
#include "mpe/Solver/ImpulseSolver.h"
#include "mpe/Solver/PenaltySolver.h"
#include "mpe/Solver/PositionSolver.h"

namespace {

constexpr float kPi = 3.14159265358979323846f;
int g_failures = 0;

bool approx(float actual, float expected, float epsilon = 0.001f) {
    return std::fabs(actual - expected) <= epsilon;
}

void require(bool condition, const std::string& message) {
    if (!condition) {
        ++g_failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

void requireApprox(float actual, float expected, const std::string& message, float epsilon = 0.001f) {
    if (!approx(actual, expected, epsilon)) {
        ++g_failures;
        std::cerr << "FAIL: " << message
                  << " expected " << expected
                  << " got " << actual << '\n';
    }
}

std::shared_ptr<mpe::RigidBody> makeSphere(float radius,
                                           float mass,
                                           const mpe::Vec3& position,
                                           bool isStatic = false) {
    return std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::SphereShape>(radius),
        mass,
        position,
        mpe::Vec3(),
        isStatic);
}

std::shared_ptr<mpe::RigidBody> makePlane(const mpe::Vec3& normal, float offset) {
    return std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::PlaneShape>(normal, offset),
        0.0f,
        mpe::Vec3(),
        mpe::Vec3(),
        true);
}

std::shared_ptr<mpe::RigidBody> makeBox(const mpe::Vec3& halfExtents,
                                        float mass,
                                        const mpe::Vec3& position,
                                        bool isStatic = false) {
    return std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::BoxShape>(halfExtents),
        mass,
        position,
        mpe::Vec3(),
        isStatic);
}

mpe::Quat makeEulerRotation(float xRadians, float yRadians, float zRadians) {
    mpe::Quat rotation =
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), zRadians) *
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 1.0f, 0.0f), yRadians) *
        mpe::Quat::fromAxisAngle(mpe::Vec3(1.0f, 0.0f, 0.0f), xRadians);
    rotation.normalize();
    return rotation;
}

void testVec3() {
    const mpe::Vec3 a(1.0f, 2.0f, 3.0f);
    const mpe::Vec3 b(4.0f, -2.0f, 0.5f);

    const mpe::Vec3 sum = a + b;
    requireApprox(sum.x, 5.0f, "Vec3 addition x");
    requireApprox(sum.y, 0.0f, "Vec3 addition y");
    requireApprox(sum.z, 3.5f, "Vec3 addition z");

    requireApprox(a.dot(b), 1.5f, "Vec3 dot product");
    requireApprox(mpe::Vec3(0.0f, 3.0f, 4.0f).length(), 5.0f, "Vec3 length");

    const mpe::Vec3 normalized = mpe::Vec3(0.0f, 3.0f, 4.0f).normalized();
    requireApprox(normalized.length(), 1.0f, "Vec3 normalized length");

    const mpe::Vec3 cross = mpe::Vec3(1.0f, 0.0f, 0.0f).cross(mpe::Vec3(0.0f, 1.0f, 0.0f));
    requireApprox(cross.x, 0.0f, "Vec3 cross x");
    requireApprox(cross.y, 0.0f, "Vec3 cross y");
    requireApprox(cross.z, 1.0f, "Vec3 cross z");
}

void testQuatRotateVector() {
    const mpe::Quat rotation = mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi);
    const mpe::Vec3 rotated = rotation.rotate(mpe::Vec3(1.0f, 0.0f, 0.0f));

    requireApprox(rotated.x, 0.0f, "Quat rotate x", 0.0001f);
    requireApprox(rotated.y, 1.0f, "Quat rotate y", 0.0001f);
    requireApprox(rotated.z, 0.0f, "Quat rotate z", 0.0001f);
}

void testMat3() {
    const mpe::Vec3 value(1.0f, 2.0f, 3.0f);
    const mpe::Vec3 identityResult = mpe::Mat3::identity() * value;
    requireApprox(identityResult.x, 1.0f, "Mat3 identity x");
    requireApprox(identityResult.y, 2.0f, "Mat3 identity y");
    requireApprox(identityResult.z, 3.0f, "Mat3 identity z");

    const mpe::Vec3 diagonalResult = mpe::Mat3::diagonal(mpe::Vec3(2.0f, 3.0f, 4.0f)) * value;
    requireApprox(diagonalResult.x, 2.0f, "Mat3 diagonal x");
    requireApprox(diagonalResult.y, 6.0f, "Mat3 diagonal y");
    requireApprox(diagonalResult.z, 12.0f, "Mat3 diagonal z");

    const mpe::Mat3 matrix = mpe::Mat3::fromColumns(
        mpe::Vec3(1.0f, 2.0f, 3.0f),
        mpe::Vec3(4.0f, 5.0f, 6.0f),
        mpe::Vec3(7.0f, 8.0f, 9.0f));
    const mpe::Mat3 transposed = matrix.transposed();
    requireApprox(transposed.m01, 2.0f, "Mat3 transpose row0 col1");
    requireApprox(transposed.m10, 4.0f, "Mat3 transpose row1 col0");
}

void testAABBOverlap() {
    const mpe::AABB a{mpe::Vec3(-1.0f, -1.0f, -1.0f), mpe::Vec3(1.0f, 1.0f, 1.0f)};
    const mpe::AABB b{mpe::Vec3(0.5f, 0.0f, 0.0f), mpe::Vec3(2.0f, 1.0f, 1.0f)};
    const mpe::AABB c{mpe::Vec3(1.1f, 0.0f, 0.0f), mpe::Vec3(2.0f, 1.0f, 1.0f)};

    require(a.overlaps(b), "AABB overlap detected");
    require(!a.overlaps(c), "AABB separation detected");
}

void testComputeAABB() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(1.0f, 2.0f, 3.0f));
    mpe::AABB sphereAABB;
    require(mpe::computeAABB(*sphere, sphereAABB), "Sphere AABB computed");
    requireApprox(sphereAABB.min.x, 0.5f, "Sphere AABB min x");
    requireApprox(sphereAABB.min.y, 1.5f, "Sphere AABB min y");
    requireApprox(sphereAABB.min.z, 2.5f, "Sphere AABB min z");
    requireApprox(sphereAABB.max.x, 1.5f, "Sphere AABB max x");
    requireApprox(sphereAABB.max.y, 2.5f, "Sphere AABB max y");
    requireApprox(sphereAABB.max.z, 3.5f, "Sphere AABB max z");

    auto box = makeBox(mpe::Vec3(1.0f, 0.2f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    box->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::AABB boxAABB;
    require(mpe::computeAABB(*box, boxAABB), "Rotated box AABB computed");
    requireApprox(boxAABB.min.x, -0.2f, "Rotated box AABB min x", 0.0001f);
    requireApprox(boxAABB.max.x, 0.2f, "Rotated box AABB max x", 0.0001f);
    requireApprox(boxAABB.min.y, -1.0f, "Rotated box AABB min y", 0.0001f);
    requireApprox(boxAABB.max.y, 1.0f, "Rotated box AABB max y", 0.0001f);
    requireApprox(boxAABB.min.z, -0.5f, "Rotated box AABB min z", 0.0001f);
    requireApprox(boxAABB.max.z, 0.5f, "Rotated box AABB max z", 0.0001f);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    mpe::AABB planeAABB;
    require(!mpe::computeAABB(*plane, planeAABB), "Plane has no finite AABB");
}

bool containsPair(const std::vector<mpe::BodyPair>& pairs,
                  const std::shared_ptr<mpe::RigidBody>& bodyA,
                  const std::shared_ptr<mpe::RigidBody>& bodyB) {
    for (const mpe::BodyPair& pair : pairs) {
        if ((pair.bodyA == bodyA.get() && pair.bodyB == bodyB.get()) ||
            (pair.bodyA == bodyB.get() && pair.bodyB == bodyA.get())) {
            return true;
        }
    }

    return false;
}

void testBroadphasePairs() {
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.5f, 0.0f));
    auto farSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(5.0f, 0.5f, 0.0f));
    auto highSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 5.0f, 0.0f));
    auto staticBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{
        plane,
        sphere,
        farSphere,
        highSphere,
        staticBox
    };

    const mpe::Broadphase broadphase;
    const std::vector<mpe::BodyPair> pairs = broadphase.computePairs(bodies);

    require(containsPair(pairs, plane, sphere), "Broadphase keeps plane-sphere pair");
    require(containsPair(pairs, plane, farSphere), "Broadphase keeps infinite plane pair");
    require(containsPair(pairs, plane, highSphere), "Broadphase keeps plane pair for high finite body");
    require(containsPair(pairs, sphere, staticBox), "Broadphase keeps overlapping finite pair");
    require(!containsPair(pairs, farSphere, staticBox), "Broadphase rejects separated finite pair");
    require(!containsPair(pairs, highSphere, staticBox), "Broadphase rejects y-separated finite pair after sweep");
    require(!containsPair(pairs, plane, staticBox), "Broadphase rejects static-static plane pair");
}

void testSphereSphereContact() {
    auto sphereA = makeSphere(1.0f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto sphereB = makeSphere(1.0f, 1.0f, mpe::Vec3(1.5f, 0.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectSphereSphereContact(*sphereA, *sphereB, contact), "Sphere-sphere contact detected");
    require(contact.bodyA == sphereA.get(), "Sphere-sphere bodyA");
    require(contact.bodyB == sphereB.get(), "Sphere-sphere bodyB");
    requireApprox(contact.normal.x, -1.0f, "Sphere-sphere normal x");
    requireApprox(contact.point.x, 0.75f, "Sphere-sphere contact point x");
    requireApprox(contact.penetrationDepth, 0.5f, "Sphere-sphere penetration");
}

void testSpherePlaneContact() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Sphere-plane contact detected");
    require(contact.bodyA == sphere.get(), "Sphere-plane bodyA");
    require(contact.bodyB == plane.get(), "Sphere-plane bodyB");
    requireApprox(contact.normal.y, 1.0f, "Sphere-plane normal");
    requireApprox(contact.point.y, 0.0f, "Sphere-plane contact point");
    requireApprox(contact.penetrationDepth, 0.25f, "Sphere-plane penetration");
}

void testSphereBoxContact() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.8f, 0.0f));
    auto box = makeBox(mpe::Vec3(1.0f, 0.5f, 1.0f), 0.0f, mpe::Vec3(), true);

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *box, contact), "Sphere-box contact detected");
    require(contact.bodyA == sphere.get(), "Sphere-box bodyA");
    require(contact.bodyB == box.get(), "Sphere-box bodyB");
    requireApprox(contact.normal.y, 1.0f, "Sphere-box normal");
    requireApprox(contact.point.y, 0.5f, "Sphere-box contact point");
    requireApprox(contact.penetrationDepth, 0.2f, "Sphere-box penetration");
}

void testSphereRotatedBoxContact() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 1.3f, 0.0f));
    auto box = makeBox(mpe::Vec3(1.0f, 0.2f, 1.0f), 0.0f, mpe::Vec3(), true);
    box->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *box, contact), "Sphere-rotated-box contact detected");
    requireApprox(contact.normal.y, 1.0f, "Sphere-rotated-box normal");
    requireApprox(contact.point.y, 1.0f, "Sphere-rotated-box contact point");
    requireApprox(contact.penetrationDepth, 0.2f, "Sphere-rotated-box penetration");
}

void testBoxPlaneContact() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.4f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*box, *plane, contact), "Box-plane contact detected");
    require(contact.bodyA == box.get(), "Box-plane bodyA");
    require(contact.bodyB == plane.get(), "Box-plane bodyB");
    requireApprox(contact.normal.y, 1.0f, "Box-plane normal");
    requireApprox(contact.point.y, 0.0f, "Box-plane contact point");
    requireApprox(contact.penetrationDepth, 0.1f, "Box-plane penetration");
}

void testBoxPlaneManifold() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.4f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*box, *plane, contacts);

    require(contacts.size() == 4, "Box-plane manifold has four contacts");

    float weightSum = 0.0f;
    for (const mpe::Contact& contact : contacts) {
        weightSum += contact.weight;
        requireApprox(contact.point.y, 0.0f, "Box-plane manifold contact point");
        requireApprox(contact.penetrationDepth, 0.1f, "Box-plane manifold penetration");
    }
    requireApprox(weightSum, 1.0f, "Box-plane manifold weight sum");
}

void testRotatedBoxPlaneContact() {
    auto box = makeBox(mpe::Vec3(1.0f, 0.2f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.9f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    box->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::Contact contact;
    require(mpe::detectContact(*box, *plane, contact), "Rotated box-plane contact detected");
    requireApprox(contact.normal.y, 1.0f, "Rotated box-plane normal");
    requireApprox(contact.point.y, 0.0f, "Rotated box-plane contact point");
    requireApprox(contact.penetrationDepth, 0.1f, "Rotated box-plane penetration");
}

void testBoxBoxContact() {
    auto boxA = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.75f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    mpe::Contact contact;
    require(mpe::detectContact(*boxA, *boxB, contact), "Box-box contact detected");
    require(contact.bodyA == boxA.get(), "Box-box bodyA");
    require(contact.bodyB == boxB.get(), "Box-box bodyB");
    requireApprox(contact.normal.y, 1.0f, "Box-box normal");
    requireApprox(contact.point.y, 0.375f, "Box-box contact point");
    requireApprox(contact.penetrationDepth, 0.25f, "Box-box penetration");
}

void testRotatedBoxBoxContact() {
    auto boxA = makeBox(mpe::Vec3(1.0f, 0.2f, 0.5f), 1.0f, mpe::Vec3(0.0f, 1.3f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);
    boxA->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::Contact contact;
    require(mpe::detectContact(*boxA, *boxB, contact), "Rotated box-box contact detected");
    require(contact.bodyA == boxA.get(), "Rotated box-box bodyA");
    require(contact.bodyB == boxB.get(), "Rotated box-box bodyB");
    requireApprox(contact.normal.y, 1.0f, "Rotated box-box normal");
    requireApprox(contact.penetrationDepth, 0.2f, "Rotated box-box penetration");
}

void testBoxBoxManifold() {
    auto boxA = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.75f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);

    require(contacts.size() >= 4, "Box-box manifold has multiple contacts");

    float weightSum = 0.0f;
    for (const mpe::Contact& contact : contacts) {
        weightSum += contact.weight;
        require(contact.bodyA == boxA.get(), "Box-box manifold bodyA");
        require(contact.bodyB == boxB.get(), "Box-box manifold bodyB");
        requireApprox(contact.normal.y, 1.0f, "Box-box manifold normal");
        requireApprox(contact.point.y, 0.5f, "Box-box clipped contact point");
    }
    requireApprox(weightSum, 1.0f, "Box-box manifold weight sum");
}

void testRotatedBoxBoxManifold() {
    auto boxA = makeBox(mpe::Vec3(1.0f, 0.2f, 0.5f), 1.0f, mpe::Vec3(0.0f, 1.3f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);
    boxA->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);

    require(contacts.size() >= 4, "Rotated box-box manifold has multiple contacts");

    float weightSum = 0.0f;
    for (const mpe::Contact& contact : contacts) {
        weightSum += contact.weight;
        requireApprox(contact.normal.y, 1.0f, "Rotated box-box manifold normal");
        requireApprox(contact.point.y, 0.5f, "Rotated box-box clipped contact point");
    }
    requireApprox(weightSum, 1.0f, "Rotated box-box manifold weight sum");
}

void testEdgeEdgeBoxBoxManifold() {
    auto boxA = makeBox(
        mpe::Vec3(0.2f, 0.2f, 2.0f),
        1.0f,
        mpe::Vec3(-0.1784f, 1.0273f, 0.0574f));
    auto boxB = makeBox(mpe::Vec3(0.2f, 2.0f, 0.2f), 0.0f, mpe::Vec3(), true);

    boxA->setOrientation(makeEulerRotation(0.0471262f, 1.6599587f, 0.1870853f));
    boxB->setOrientation(makeEulerRotation(0.5975569f, 0.7600864f, 0.0945072f));

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);

    require(contacts.size() == 1, "Edge-edge box-box manifold has one contact");
    if (contacts.empty()) {
        return;
    }

    const mpe::Contact& contact = contacts.front();
    requireApprox(contact.normal.x, -0.1443f, "Edge-edge box-box normal x", 0.01f);
    requireApprox(contact.normal.y, 0.4658f, "Edge-edge box-box normal y", 0.01f);
    requireApprox(contact.normal.z, -0.8730f, "Edge-edge box-box normal z", 0.01f);
    requireApprox(contact.penetrationDepth, 0.0933f, "Edge-edge box-box penetration", 0.01f);
    requireApprox(contact.weight, 1.0f, "Edge-edge box-box weight");
}

void testSeparatedRotatedBoxBoxContact() {
    auto boxA = makeBox(mpe::Vec3(1.0f, 0.2f, 0.5f), 1.0f, mpe::Vec3(0.0f, 1.6f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);
    boxA->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::Contact contact;
    require(!mpe::detectContact(*boxA, *boxB, contact), "Separated rotated box-box contact rejected");
}

void testMaterialAffectsPenaltyForce() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setMaterial(mpe::Material(1000.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Material test contact detected");

    mpe::PenaltySolver solver;
    solver.solve({contact});

    requireApprox(sphere->getForce().y, 250.0f, "Material changes penalty force");
}

void testMaterialRollingFriction() {
    const mpe::Material defaultMaterial;
    requireApprox(defaultMaterial.rollingFriction, 0.0f, "Default rolling friction");

    const mpe::Material customMaterial(1000.0f, 10.0f, 0.2f, 0.4f, 0.05f);
    requireApprox(customMaterial.stiffness, 1000.0f, "Custom material stiffness");
    requireApprox(customMaterial.damping, 10.0f, "Custom material damping");
    requireApprox(customMaterial.restitution, 0.2f, "Custom material restitution");
    requireApprox(customMaterial.friction, 0.4f, "Custom material friction");
    requireApprox(customMaterial.rollingFriction, 0.05f, "Custom material rolling friction");
}

void testRigidBodyInertia() {
    auto sphere = makeSphere(0.5f, 2.0f, mpe::Vec3());
    requireApprox(sphere->getInertia().x, 0.2f, "Sphere inertia x");
    requireApprox(sphere->getInertia().y, 0.2f, "Sphere inertia y");
    requireApprox(sphere->getInertia().z, 0.2f, "Sphere inertia z");
    requireApprox(sphere->getInvInertia().x, 5.0f, "Sphere inv inertia x");

    auto box = makeBox(mpe::Vec3(0.5f, 1.0f, 1.5f), 3.0f, mpe::Vec3());
    requireApprox(box->getInertia().x, 3.25f, "Box inertia x");
    requireApprox(box->getInertia().y, 2.5f, "Box inertia y");
    requireApprox(box->getInertia().z, 1.25f, "Box inertia z");
}

void testWorldInverseInertia() {
    auto box = makeBox(mpe::Vec3(0.5f, 1.0f, 1.5f), 3.0f, mpe::Vec3());

    const mpe::Mat3 initialInvInertia = box->getWorldInvInertia();
    const mpe::Vec3 initialX = initialInvInertia * mpe::Vec3(1.0f, 0.0f, 0.0f);
    const mpe::Vec3 initialY = initialInvInertia * mpe::Vec3(0.0f, 1.0f, 0.0f);
    requireApprox(initialX.x, 1.0f / 3.25f, "World inv inertia initial x", 0.0001f);
    requireApprox(initialY.y, 1.0f / 2.5f, "World inv inertia initial y", 0.0001f);

    box->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    const mpe::Mat3 rotatedInvInertia = box->getWorldInvInertia();
    const mpe::Vec3 rotatedX = rotatedInvInertia * mpe::Vec3(1.0f, 0.0f, 0.0f);
    const mpe::Vec3 rotatedY = rotatedInvInertia * mpe::Vec3(0.0f, 1.0f, 0.0f);
    requireApprox(rotatedX.x, 1.0f / 2.5f, "World inv inertia rotated x", 0.0001f);
    requireApprox(rotatedY.y, 1.0f / 3.25f, "World inv inertia rotated y", 0.0001f);
}

void testAngularIntegration() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 2.0f, mpe::Vec3());

    box->applyTorque(mpe::Vec3(0.0f, 2.0f, 0.0f));
    mpe::SemiImplicitEuler::integrate(*box, 0.1f);

    requireApprox(box->getAngularVelocity().y, 0.6f, "Angular velocity after torque");
    requireApprox(box->getOrientation().length(), 1.0f, "Orientation stays normalized");
    require(box->getOrientation().y > 0.0f, "Orientation changes around y axis");
}

void testAngularIntegrationUsesWorldInertia() {
    auto box = makeBox(mpe::Vec3(0.5f, 1.0f, 1.5f), 3.0f, mpe::Vec3());
    box->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    box->applyTorque(mpe::Vec3(1.0f, 0.0f, 0.0f));
    mpe::SemiImplicitEuler::integrate(*box, 1.0f);

    requireApprox(box->getAngularVelocity().x, 1.0f / 2.5f, "Angular integration uses world inertia", 0.0001f);
}

void testRigidBodyDampingSettings() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3());

    requireApprox(sphere->getLinearDamping(), 0.0f, "Default linear damping");
    requireApprox(sphere->getAngularDamping(), 0.0f, "Default angular damping");

    sphere->setLinearDamping(-1.0f);
    sphere->setAngularDamping(-2.0f);
    requireApprox(sphere->getLinearDamping(), 0.0f, "Linear damping clamps negative values");
    requireApprox(sphere->getAngularDamping(), 0.0f, "Angular damping clamps negative values");

    sphere->setLinearDamping(2.0f);
    sphere->setAngularDamping(5.0f);
    requireApprox(sphere->getLinearDamping(), 2.0f, "Linear damping stores positive values");
    requireApprox(sphere->getAngularDamping(), 5.0f, "Angular damping stores positive values");
}

void testDampingIntegration() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3());
    sphere->setVelocity(mpe::Vec3(10.0f, 0.0f, 0.0f));
    sphere->setAngularVelocity(mpe::Vec3(0.0f, 4.0f, 0.0f));
    sphere->setLinearDamping(2.0f);
    sphere->setAngularDamping(5.0f);

    mpe::SemiImplicitEuler::integrate(*sphere, 0.1f);

    requireApprox(sphere->getVelocity().x, 8.0f, "Linear damping reduces velocity");
    requireApprox(sphere->getPosition().x, 0.8f, "Linear damping affects integrated position");
    requireApprox(sphere->getAngularVelocity().y, 2.0f, "Angular damping reduces angular velocity");
    requireApprox(sphere->getOrientation().length(), 1.0f, "Damped angular integration normalizes orientation");
}

void testImpulseSolverUsesRestitution() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setVelocity(mpe::Vec3(0.0f, -10.0f, 0.0f));
    sphere->setMaterial(mpe::Material(10000.0f, 80.0f, 0.5f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Impulse test contact detected");

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    requireApprox(sphere->getVelocity().y, 5.0f, "Impulse solver restitution velocity");
}

void testImpulseSolverUsesFriction() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setVelocity(mpe::Vec3(5.0f, -10.0f, 0.0f));
    sphere->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.2f));
    plane->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.2f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Friction test contact detected");

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    requireApprox(sphere->getVelocity().x, 3.0f, "Impulse solver friction tangent velocity");
    requireApprox(sphere->getVelocity().y, 0.0f, "Impulse solver friction normal velocity");
    require(sphere->getAngularVelocity().z < 0.0f, "Impulse solver friction produces spin");
}

void testImpulseSolverUsesContactPointForAngularVelocity() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    box->setVelocity(mpe::Vec3(0.0f, -10.0f, 0.0f));

    mpe::Contact contact;
    contact.bodyA = box.get();
    contact.bodyB = plane.get();
    contact.point = mpe::Vec3(0.5f, -0.5f, 0.0f);
    contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    contact.penetrationDepth = 0.1f;

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    require(box->getVelocity().y > -10.0f, "Angular impulse test changes linear velocity");
    require(box->getAngularVelocity().z > 0.0f, "Off-center impulse produces angular velocity");
}

void testImpulseSolverUsesRollingFriction() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setAngularVelocity(mpe::Vec3(0.0f, 4.0f, 10.0f));
    sphere->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.5f, 0.25f));
    plane->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.5f, 0.25f));

    mpe::Contact contact;
    contact.bodyA = sphere.get();
    contact.bodyB = plane.get();
    contact.point = mpe::Vec3(0.0f, 0.0f, 0.0f);
    contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    contact.penetrationDepth = 0.25f;

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    requireApprox(sphere->getAngularVelocity().y, 4.0f, "Rolling friction keeps twist around normal");
    requireApprox(sphere->getAngularVelocity().z, 7.5f, "Rolling friction reduces tangent angular velocity");
}

void testImpulseSolverWarmStartingCache() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Warm start contact detected");

    mpe::ContactImpulseCache cache;
    const mpe::ImpulseSolver solver;

    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));
    cache.beginFrame();
    const mpe::ImpulseSolverStats firstStats = solver.solve({contact}, cache, true);
    cache.pruneUnused();

    require(firstStats.warmStartedContacts == 0, "First cache solve has no warm start");
    require(cache.size() == 1, "Impulse cache stores contact");

    sphere->setVelocity(mpe::Vec3());
    cache.beginFrame();
    const mpe::ImpulseSolverStats secondStats = solver.solve({contact}, cache, true);
    cache.pruneUnused();

    require(secondStats.warmStartedContacts == 1, "Second cache solve warm starts contact");
    require(cache.size() == 1, "Impulse cache keeps active contact");

    cache.beginFrame();
    cache.pruneUnused();
    require(cache.size() == 0, "Impulse cache prunes inactive contact");
}

void testPositionSolverMovesDynamicBodyOutOfStaticBody() {
    auto dynamicBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.75f, 0.0f));
    auto staticBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    mpe::Contact contact;
    contact.bodyA = dynamicBox.get();
    contact.bodyB = staticBox.get();
    contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    contact.penetrationDepth = 0.25f;

    mpe::PositionSolver solver(1.0f, 0.0f);
    solver.solve({contact});

    requireApprox(dynamicBox->getPosition().y, 1.0f, "Position solver moves dynamic body");
    requireApprox(staticBox->getPosition().y, 0.0f, "Position solver keeps static body fixed");
}

void testPositionSolverSeparatesDynamicBodiesByInverseMass() {
    auto bodyA = makeSphere(1.0f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto bodyB = makeSphere(1.0f, 3.0f, mpe::Vec3(1.5f, 0.0f, 0.0f));

    mpe::Contact contact;
    contact.bodyA = bodyA.get();
    contact.bodyB = bodyB.get();
    contact.normal = mpe::Vec3(-1.0f, 0.0f, 0.0f);
    contact.penetrationDepth = 0.4f;

    mpe::PositionSolver solver(1.0f, 0.0f);
    solver.solve({contact});

    requireApprox(bodyA->getPosition().x, -0.3f, "Position solver light body correction");
    requireApprox(bodyB->getPosition().x, 1.6f, "Position solver heavy body correction");
}

void testWorldSettingsDefaults() {
    const mpe::WorldSettings settings;

    requireApprox(settings.gravity.y, -9.81f, "WorldSettings default gravity");
    require(settings.positionIterations == 6, "WorldSettings default position iterations");
    requireApprox(settings.positionCorrectionPercent, 0.8f, "WorldSettings default correction percent");
    requireApprox(settings.positionPenetrationSlop, 0.001f, "WorldSettings default penetration slop");
    require(settings.warmStarting, "WorldSettings default warm starting");
    requireApprox(settings.warmStartScale, 0.85f, "WorldSettings default warm start scale");
}

void testWorldSetSettings() {
    mpe::World world;

    mpe::WorldSettings settings;
    settings.gravity = mpe::Vec3(0.0f, -3.0f, 0.0f);
    settings.positionIterations = 4;
    settings.positionCorrectionPercent = 0.5f;
    settings.positionPenetrationSlop = 0.02f;
    settings.warmStarting = false;
    settings.warmStartScale = 0.5f;
    world.setSettings(settings);

    requireApprox(world.getSettings().gravity.y, -3.0f, "World setSettings gravity");
    require(world.getSettings().positionIterations == 4, "World setSettings position iterations");
    requireApprox(world.getSettings().positionCorrectionPercent, 0.5f, "World setSettings correction percent");
    requireApprox(world.getSettings().positionPenetrationSlop, 0.02f, "World setSettings penetration slop");
    require(!world.getSettings().warmStarting, "World setSettings warm starting");
    requireApprox(world.getSettings().warmStartScale, 0.5f, "World setSettings warm start scale");
    requireApprox(world.getGravity().y, -3.0f, "World getGravity mirrors settings");

    settings.positionIterations = -3;
    settings.positionCorrectionPercent = 2.0f;
    settings.positionPenetrationSlop = -0.5f;
    settings.warmStartScale = 2.0f;
    world.setSettings(settings);

    require(world.getSettings().positionIterations == 0, "World setSettings clamps iterations");
    requireApprox(world.getSettings().positionCorrectionPercent, 1.0f, "World setSettings clamps correction percent");
    requireApprox(world.getSettings().positionPenetrationSlop, 0.0f, "World setSettings clamps penetration slop");
    requireApprox(world.getSettings().warmStartScale, 1.0f, "World setSettings clamps warm start scale");
}

void testWorldPositionSolverSettings() {
    mpe::World settings;
    require(settings.getPositionIterations() == 6, "World default position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 0.8f, "World default correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.001f, "World default penetration slop");

    settings.setPositionIterations(-4);
    settings.setPositionCorrectionPercent(2.0f);
    settings.setPositionPenetrationSlop(-0.5f);
    require(settings.getPositionIterations() == 0, "World clamps negative position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 1.0f, "World clamps high correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.0f, "World clamps negative penetration slop");

    settings.setPositionIterations(3);
    settings.setPositionCorrectionPercent(0.25f);
    settings.setPositionPenetrationSlop(0.02f);
    require(settings.getPositionIterations() == 3, "World stores position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 0.25f, "World stores correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.02f, "World stores penetration slop");
    require(settings.getSettings().positionIterations == 3, "World settings mirror position iterations");
    requireApprox(settings.getSettings().positionCorrectionPercent, 0.25f, "World settings mirror correction percent");
    requireApprox(settings.getSettings().positionPenetrationSlop, 0.02f, "World settings mirror penetration slop");
}

void testWorldPositionSolverSettingsAffectCorrection() {
    mpe::World disabledWorld;
    disabledWorld.setGravity(mpe::Vec3());
    disabledWorld.setPositionIterations(0);
    auto disabledPlane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto disabledSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    disabledWorld.addBody(disabledPlane);
    disabledWorld.addBody(disabledSphere);
    disabledWorld.step(0.0f);

    mpe::World enabledWorld;
    enabledWorld.setGravity(mpe::Vec3());
    enabledWorld.setPositionIterations(1);
    enabledWorld.setPositionCorrectionPercent(1.0f);
    enabledWorld.setPositionPenetrationSlop(0.0f);
    auto enabledPlane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto enabledSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    enabledWorld.addBody(enabledPlane);
    enabledWorld.addBody(enabledSphere);
    enabledWorld.step(0.0f);

    requireApprox(disabledSphere->getPosition().y, 0.25f, "World position iterations can disable correction");
    requireApprox(enabledSphere->getPosition().y, 0.5f, "World position settings correct overlap");
}

void testWorldStats() {
    mpe::World world;
    const mpe::WorldStats& initialStats = world.getStats();
    require(initialStats.broadphasePairs == 0, "WorldStats default broadphase pairs");
    require(initialStats.contacts == 0, "WorldStats default contacts");
    require(initialStats.positionIterations == 0, "WorldStats default position iterations");
    require(initialStats.positionContacts == 0, "WorldStats default position contacts");
    require(initialStats.postPositionContacts == 0, "WorldStats default post-position contacts");
    require(initialStats.warmStartedContacts == 0, "WorldStats default warm started contacts");
    require(initialStats.cachedImpulses == 0, "WorldStats default cached impulses");

    world.setGravity(mpe::Vec3());
    world.setPositionIterations(4);
    world.setPositionCorrectionPercent(1.0f);
    world.setPositionPenetrationSlop(0.0f);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    world.addBody(plane);
    world.addBody(sphere);
    world.step(0.0f);

    const mpe::WorldStats& stats = world.getStats();
    require(stats.broadphasePairs == 1, "WorldStats broadphase pair count");
    require(stats.contacts == 1, "WorldStats initial contact count");
    require(stats.positionIterations == 1, "WorldStats position iterations used");
    require(stats.positionContacts == 1, "WorldStats position contacts processed");
    require(stats.postPositionContacts == 0, "WorldStats post-position contact count");
    require(stats.cachedImpulses == 1, "WorldStats cached impulse count");
}

void testWorldWarmStartingStats() {
    mpe::World world;
    world.setGravity(mpe::Vec3());
    world.setPositionIterations(0);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    world.addBody(plane);
    world.addBody(sphere);

    world.step(0.0f);
    require(world.getStats().warmStartedContacts == 0, "World first step has no warm start");
    require(world.getStats().cachedImpulses == 1, "World first step stores cached impulse");

    sphere->setVelocity(mpe::Vec3());
    world.step(0.0f);
    require(world.getStats().warmStartedContacts == 1, "World second step warm starts contact");
    require(world.getStats().cachedImpulses == 1, "World keeps active cached impulse");
}

void testWorldSphereRestsOnPlane() {
    mpe::World world;
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 5.0f, 0.0f));

    world.addBody(plane);
    world.addBody(sphere);

    constexpr float dt = 0.001f;
    for (int i = 0; i < 4000; ++i) {
        world.step(dt);
    }

    requireApprox(sphere->getPosition().y, 0.5f, "World sphere rest height", 0.01f);
    requireApprox(sphere->getVelocity().y, 0.0f, "World sphere rest velocity", 0.01f);
}

void testWorldBoxRestsOnBox() {
    mpe::World world;
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto staticBox = makeBox(mpe::Vec3(1.0f, 0.5f, 1.0f), 0.0f, mpe::Vec3(0.0f, 0.5f, 0.0f), true);
    auto dynamicBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 4.0f, 0.0f));

    world.addBody(plane);
    world.addBody(staticBox);
    world.addBody(dynamicBox);

    constexpr float dt = 0.001f;
    for (int i = 0; i < 4000; ++i) {
        world.step(dt);
    }

    requireApprox(dynamicBox->getPosition().y, 1.5f, "World box rest height", 0.01f);
    requireApprox(dynamicBox->getVelocity().y, 0.0f, "World box rest velocity", 0.01f);
}

} // namespace

int main() {
    testVec3();
    testQuatRotateVector();
    testMat3();
    testAABBOverlap();
    testComputeAABB();
    testBroadphasePairs();
    testSphereSphereContact();
    testSpherePlaneContact();
    testSphereBoxContact();
    testSphereRotatedBoxContact();
    testBoxPlaneContact();
    testBoxPlaneManifold();
    testRotatedBoxPlaneContact();
    testBoxBoxContact();
    testRotatedBoxBoxContact();
    testBoxBoxManifold();
    testRotatedBoxBoxManifold();
    testEdgeEdgeBoxBoxManifold();
    testSeparatedRotatedBoxBoxContact();
    testMaterialAffectsPenaltyForce();
    testMaterialRollingFriction();
    testRigidBodyInertia();
    testWorldInverseInertia();
    testAngularIntegration();
    testAngularIntegrationUsesWorldInertia();
    testRigidBodyDampingSettings();
    testDampingIntegration();
    testImpulseSolverUsesRestitution();
    testImpulseSolverUsesFriction();
    testImpulseSolverUsesContactPointForAngularVelocity();
    testImpulseSolverUsesRollingFriction();
    testImpulseSolverWarmStartingCache();
    testPositionSolverMovesDynamicBodyOutOfStaticBody();
    testPositionSolverSeparatesDynamicBodiesByInverseMass();
    testWorldSettingsDefaults();
    testWorldSetSettings();
    testWorldPositionSolverSettings();
    testWorldPositionSolverSettingsAffectCorrection();
    testWorldStats();
    testWorldWarmStartingStats();
    testWorldSphereRestsOnPlane();
    testWorldBoxRestsOnBox();

    if (g_failures != 0) {
        std::cerr << g_failures << " test assertion(s) failed\n";
        return 1;
    }

    std::cout << "All tests passed\n";
    return 0;
}
