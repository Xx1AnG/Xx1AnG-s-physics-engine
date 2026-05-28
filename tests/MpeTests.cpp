#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Collision/Broadphase.h"
#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Core/Contact.h"
#include "mpe/Core/Island.h"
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

std::shared_ptr<mpe::RigidBody> makeCapsule(float radius,
                                            float halfHeight,
                                            float mass,
                                            const mpe::Vec3& position,
                                            bool isStatic = false) {
    return std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::CapsuleShape>(radius, halfHeight),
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

bool isBoxFaceFeature(int featureCode) {
    return featureCode >= 100 && featureCode < 106;
}

bool isBoxVertexFeature(int featureCode) {
    return featureCode >= 200 && featureCode < 208;
}

bool isBoxEdgeFeature(int featureCode) {
    return featureCode >= 300 && featureCode < 312;
}

float speedSquaredAtPoint(const std::shared_ptr<mpe::RigidBody>& body) {
    if (!body || body->isStatic()) {
        return 0.0f;
    }

    return body->getVelocity().lengthSquared();
}

float angularSpeedSquared(const std::shared_ptr<mpe::RigidBody>& body) {
    if (!body || body->isStatic()) {
        return 0.0f;
    }

    return body->getAngularVelocity().lengthSquared();
}

std::size_t countDynamicBodies(const std::vector<std::shared_ptr<mpe::RigidBody>>& bodies) {
    std::size_t count = 0;
    for (const auto& body : bodies) {
        if (body && !body->isStatic()) {
            ++count;
        }
    }
    return count;
}

std::vector<mpe::Contact> detectWorldContacts(mpe::World& world) {
    std::vector<mpe::Contact> contacts;
    const auto& bodies = world.getBodies();
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (bodies[i] && bodies[j] && bodies[i]->canCollideWith(*bodies[j])) {
                mpe::detectContacts(*bodies[i], *bodies[j], contacts);
            }
        }
    }
    return contacts;
}

float maxPenetrationDepth(const std::vector<mpe::Contact>& contacts) {
    float maxPenetration = 0.0f;
    for (const auto& contact : contacts) {
        if (contact.penetrationDepth > maxPenetration) {
            maxPenetration = contact.penetrationDepth;
        }
    }
    return maxPenetration;
}

struct StabilityMetrics {
    float maxPenetrationAfterWarmup = 0.0f;
    float finalMaxLinearSpeed = 0.0f;
    float finalMaxAngularSpeed = 0.0f;
    std::size_t finalContacts = 0;
    std::size_t finalAwakeBodies = 0;
    std::size_t finalSleepingBodies = 0;
};

StabilityMetrics runStabilityRegression(mpe::World& world,
                                        int steps,
                                        float dt,
                                        int warmupSteps) {
    StabilityMetrics metrics;
    for (int i = 0; i < steps; ++i) {
        world.step(dt);

        if (i >= warmupSteps) {
            const std::vector<mpe::Contact> contacts = detectWorldContacts(world);
            const float maxPenetration = maxPenetrationDepth(contacts);
            if (maxPenetration > metrics.maxPenetrationAfterWarmup) {
                metrics.maxPenetrationAfterWarmup = maxPenetration;
            }
        }
    }

    const std::vector<mpe::Contact> finalContacts = detectWorldContacts(world);
    metrics.finalContacts = finalContacts.size();

    for (const auto& body : world.getBodies()) {
        if (!body || body->isStatic()) {
            continue;
        }

        const float linearSpeed = std::sqrt(speedSquaredAtPoint(body));
        const float angularSpeed = std::sqrt(angularSpeedSquared(body));
        if (linearSpeed > metrics.finalMaxLinearSpeed) {
            metrics.finalMaxLinearSpeed = linearSpeed;
        }
        if (angularSpeed > metrics.finalMaxAngularSpeed) {
            metrics.finalMaxAngularSpeed = angularSpeed;
        }
        if (body->isSleeping()) {
            ++metrics.finalSleepingBodies;
        } else {
            ++metrics.finalAwakeBodies;
        }
    }

    return metrics;
}

mpe::WorldSettings regressionSettings() {
    mpe::WorldSettings settings;
    settings.velocityIterations = 12;
    settings.positionIterations = 10;
    settings.warmStartScale = 0.9f;
    settings.sleepTimeThreshold = 0.25f;
    settings.sleepLinearVelocityThreshold = 0.08f;
    settings.sleepAngularVelocityThreshold = 0.08f;
    settings.penaltyForcesEnabled = false;
    return settings;
}

mpe::Material regressionMaterial(float restitution = 0.0f,
                                 float staticFriction = 0.75f,
                                 float dynamicFriction = 0.55f,
                                 float rollingFriction = 0.02f) {
    return mpe::Material(
        10000.0f,
        80.0f,
        restitution,
        staticFriction,
        dynamicFriction,
        rollingFriction);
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

    auto capsule = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    capsule->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::AABB capsuleAABB;
    require(mpe::computeAABB(*capsule, capsuleAABB), "Capsule AABB computed");
    requireApprox(capsuleAABB.min.x, -1.25f, "Capsule AABB min x", 0.0001f);
    requireApprox(capsuleAABB.max.x, 1.25f, "Capsule AABB max x", 0.0001f);
    requireApprox(capsuleAABB.min.y, -0.25f, "Capsule AABB min y", 0.0001f);
    requireApprox(capsuleAABB.max.y, 0.25f, "Capsule AABB max y", 0.0001f);
    requireApprox(capsuleAABB.min.z, -0.25f, "Capsule AABB min z", 0.0001f);
    requireApprox(capsuleAABB.max.z, 0.25f, "Capsule AABB max z", 0.0001f);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    mpe::AABB planeAABB;
    require(!mpe::computeAABB(*plane, planeAABB), "Plane has no finite AABB");
}

void testRigidBodyIdsAreUniqueAndMonotonic() {
    auto bodyA = makeSphere(0.5f, 1.0f, mpe::Vec3());
    auto bodyB = makeSphere(0.5f, 1.0f, mpe::Vec3());

    require(bodyA->getId() != 0, "RigidBody id is non-zero");
    require(bodyB->getId() != 0, "Second RigidBody id is non-zero");
    require(bodyA->getId() != bodyB->getId(), "RigidBody ids are unique");
    require(bodyB->getId() > bodyA->getId(), "RigidBody ids increase with creation order");
}

void testContactIdUsesBodyIdsAndFeatures() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Contact id source contact detected");

    const mpe::ContactId id = mpe::makeContactId(contact);
    mpe::Contact movedContact = contact;
    movedContact.point.x += 0.75f;
    movedContact.point.z -= 0.25f;
    require(mpe::makeContactId(movedContact) == id,
            "Feature-backed contact id survives contact point movement");

    auto otherSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    mpe::Contact otherContact;
    require(mpe::detectContact(*otherSphere, *plane, otherContact),
            "Second contact id source contact detected");
    require(mpe::makeContactId(otherContact) != id,
            "Contact id includes explicit body ids");

    mpe::Contact fallbackContact = contact;
    fallbackContact.feature = mpe::ContactFeature();
    const mpe::ContactId fallbackId = mpe::makeContactId(fallbackContact);
    fallbackContact.point.x += 0.01f;
    require(mpe::makeContactId(fallbackContact) == fallbackId,
            "Featureless contact id uses quantized point fallback");
    fallbackContact.point.x += 0.2f;
    require(mpe::makeContactId(fallbackContact) != fallbackId,
            "Featureless contact id changes across quantized point cells");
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

const mpe::BroadphasePairInfo* findPairInfo(
    const std::vector<mpe::BroadphasePairInfo>& pairs,
    const std::shared_ptr<mpe::RigidBody>& bodyA,
    const std::shared_ptr<mpe::RigidBody>& bodyB) {
    for (const mpe::BroadphasePairInfo& pairInfo : pairs) {
        if ((pairInfo.pair.bodyA == bodyA.get() && pairInfo.pair.bodyB == bodyB.get()) ||
            (pairInfo.pair.bodyA == bodyB.get() && pairInfo.pair.bodyB == bodyA.get())) {
            return &pairInfo;
        }
    }

    return nullptr;
}

void testRigidBodyCollisionFiltering() {
    auto bodyA = makeSphere(0.5f, 1.0f, mpe::Vec3());
    auto bodyB = makeSphere(0.5f, 1.0f, mpe::Vec3());

    require(bodyA->getCollisionLayer() == mpe::kDefaultCollisionLayer,
            "RigidBody default collision layer");
    require(bodyA->getCollisionMask() == mpe::kAllCollisionLayers,
            "RigidBody default collision mask");
    require(bodyA->canCollideWith(*bodyB),
            "RigidBody default filters collide");

    bodyA->setCollisionFilter(0x00000002u, 0x00000004u);
    bodyB->setCollisionFilter(0x00000004u, 0x00000002u);
    require(bodyA->canCollideWith(*bodyB),
            "RigidBody collision filter accepts reciprocal masks");

    bodyB->setCollisionMask(0x00000001u);
    require(!bodyA->canCollideWith(*bodyB),
            "RigidBody collision filter rejects one-sided mask mismatch");

    bodyB->setCollisionFilter(0x00000004u, 0x00000002u);
    bodyA->setCollisionMask(0x00000000u);
    require(!bodyA->canCollideWith(*bodyB),
            "RigidBody collision filter rejects empty mask");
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

void testBroadphaseCollisionFiltering() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3());
    auto staticBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    sphere->setCollisionFilter(0x00000002u, 0x00000004u);
    staticBox->setCollisionFilter(0x00000001u, 0x00000002u);

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{sphere, staticBox};
    mpe::BroadphaseCache cache;

    std::vector<mpe::BodyPair> pairs = cache.computePairs(bodies);
    require(!containsPair(pairs, sphere, staticBox),
            "Broadphase filters overlapping finite pair");
    require(cache.getStats().filteredPairs == 1,
            "Broadphase records filtered finite pair");
    require(cache.getStats().candidatePairs == 0,
            "Broadphase excludes filtered finite pair from candidates");

    staticBox->setCollisionLayer(0x00000004u);
    pairs = cache.computePairs(bodies);
    require(containsPair(pairs, sphere, staticBox),
            "Broadphase keeps pair when layer and mask match");
    require(cache.getStats().filteredPairs == 0,
            "Broadphase has no filtered pairs after mask match");
    require(cache.getStats().candidatePairs == 1,
            "Broadphase counts accepted finite pair as candidate");
}

void testBroadphasePlaneCollisionFiltering() {
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));

    plane->setCollisionMask(0x00000000u);

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{plane, sphere};
    mpe::BroadphaseCache cache;
    const std::vector<mpe::BodyPair> pairs = cache.computePairs(bodies);

    require(!containsPair(pairs, plane, sphere),
            "Broadphase filters infinite plane pair");
    require(cache.getStats().filteredPairs == 1,
            "Broadphase records filtered plane pair");
    require(cache.getStats().planePairs == 0,
            "Broadphase excludes filtered plane pair from plane pair stats");
}

void testBroadphaseCachePairLifetime() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto staticBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{sphere, staticBox};
    mpe::BroadphaseCache cache;

    std::vector<mpe::BodyPair> pairs = cache.computePairs(bodies);
    require(containsPair(pairs, sphere, staticBox), "Broadphase cache finds initial pair");
    require(cache.getStats().proxyCount == 2, "Broadphase cache proxy count");
    require(cache.getStats().newPairs == 1, "Broadphase cache records new pair");
    require(cache.getStats().persistentPairs == 0, "Broadphase cache first pair is not persistent");
    require(cache.getStats().maxPairLifetime == 1, "Broadphase cache initial lifetime stat");

    const mpe::BroadphasePairInfo* firstPair =
        findPairInfo(cache.getPairInfos(), sphere, staticBox);
    require(firstPair && firstPair->lifetime == 1, "Broadphase cache pair lifetime starts at one");
    require(firstPair && firstPair->isNew, "Broadphase cache marks first pair as new");

    pairs = cache.computePairs(bodies);
    require(containsPair(pairs, sphere, staticBox), "Broadphase cache keeps persistent pair");
    require(cache.getStats().newPairs == 0, "Broadphase cache does not mark persistent pair new");
    require(cache.getStats().persistentPairs == 1, "Broadphase cache records persistent pair");
    require(cache.getStats().maxPairLifetime == 2, "Broadphase cache increments lifetime stat");

    const mpe::BroadphasePairInfo* secondPair =
        findPairInfo(cache.getPairInfos(), sphere, staticBox);
    require(secondPair && secondPair->lifetime == 2, "Broadphase cache increments pair lifetime");
    require(secondPair && !secondPair->isNew, "Broadphase cache marks second pair persistent");

    sphere->setPosition(mpe::Vec3(5.0f, 0.0f, 0.0f));
    pairs = cache.computePairs(bodies);
    require(!containsPair(pairs, sphere, staticBox), "Broadphase cache removes separated pair");
    require(cache.getStats().removedPairs == 1, "Broadphase cache records removed pair");
    require(cache.getPairInfos().empty(), "Broadphase cache has no active pair infos after separation");
}

void testBroadphaseCacheProxyOrder() {
    auto right = makeSphere(0.5f, 1.0f, mpe::Vec3(2.0f, 0.0f, 0.0f));
    auto left = makeSphere(0.5f, 1.0f, mpe::Vec3(-2.0f, 0.0f, 0.0f));
    auto middle = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{right, left, middle};
    mpe::BroadphaseCache cache;
    cache.computePairs(bodies);

    const std::vector<mpe::BroadphaseProxyDebug>& proxies = cache.getProxiesForDebug();
    require(proxies.size() == 3, "Broadphase cache exposes sorted proxies");
    require(proxies[0].body == left.get(), "Broadphase cache sorts left proxy first");
    require(proxies[1].body == middle.get(), "Broadphase cache sorts middle proxy second");
    require(proxies[2].body == right.get(), "Broadphase cache sorts right proxy third");
    require(cache.getStats().sortSwaps > 0, "Broadphase cache reports insertion-sort movement");
}

void testIslandBuilderConnectsDynamicBodies() {
    auto bodyA = makeSphere(0.5f, 1.0f, mpe::Vec3(-0.25f, 0.0f, 0.0f));
    auto bodyB = makeSphere(0.5f, 1.0f, mpe::Vec3(0.25f, 0.0f, 0.0f));
    auto bodyC = makeSphere(0.5f, 1.0f, mpe::Vec3(3.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact dynamicContact;
    require(mpe::detectContact(*bodyA, *bodyB, dynamicContact), "Island dynamic contact detected");

    mpe::Contact staticContact;
    require(mpe::detectContact(*bodyC, *plane, staticContact), "Island static contact detected");

    const std::vector<std::shared_ptr<mpe::RigidBody>> bodies{bodyA, bodyB, bodyC, plane};
    const std::vector<mpe::Contact> contacts{dynamicContact, staticContact};
    const std::vector<mpe::Island> islands = mpe::IslandBuilder().build(bodies, contacts);

    require(islands.size() == 2, "Island builder groups dynamic graph into two islands");

    bool foundPairIsland = false;
    bool foundStaticContactIsland = false;
    for (const mpe::Island& island : islands) {
        if (island.bodies.size() == 2 && island.contacts.size() == 1) {
            foundPairIsland = true;
        }
        if (island.bodies.size() == 1 && island.contacts.size() == 1 &&
            island.contacts[0].bodyB == plane.get()) {
            foundStaticContactIsland = true;
        }
    }

    require(foundPairIsland, "Island builder connects dynamic bodies through contact");
    require(foundStaticContactIsland, "Island builder attaches static contact to dynamic island");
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
    require(contact.feature.type == mpe::ContactFeatureType::SphereSphere, "Sphere-sphere feature");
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
    require(contact.feature.type == mpe::ContactFeatureType::SpherePlane, "Sphere-plane feature");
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
    require(contact.feature.type == mpe::ContactFeatureType::SphereBox, "Sphere-box feature");
    require(isBoxFaceFeature(contact.feature.featureB), "Sphere-box top face feature");
    require(contact.feature.featureB == 103, "Sphere-box top face feature id");
}

void testSphereCapsuleContact() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.65f, 0.0f, 0.0f));
    auto capsule = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3());

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *capsule, contact), "Sphere-capsule contact detected");
    require(contact.bodyA == sphere.get(), "Sphere-capsule bodyA");
    require(contact.bodyB == capsule.get(), "Sphere-capsule bodyB");
    requireApprox(contact.normal.x, 1.0f, "Sphere-capsule normal x");
    requireApprox(contact.point.x, 0.2f, "Sphere-capsule contact point x", 0.0001f);
    requireApprox(contact.penetrationDepth, 0.1f, "Sphere-capsule penetration", 0.0001f);
    require(contact.feature.type == mpe::ContactFeatureType::SphereCapsule,
            "Sphere-capsule feature");
    require(contact.feature.featureB == 2, "Sphere-capsule side feature");

    mpe::Contact flippedContact;
    require(mpe::detectContact(*capsule, *sphere, flippedContact),
            "Capsule-sphere dispatch detected");
    require(flippedContact.bodyA == sphere.get(),
            "Capsule-sphere dispatch keeps sphere as contact bodyA");
}

void testCapsulePlaneContact() {
    auto capsule = makeCapsule(0.2f, 1.0f, 1.0f, mpe::Vec3(0.0f, 1.1f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*capsule, *plane, contact), "Capsule-plane contact detected");
    require(contact.bodyA == capsule.get(), "Capsule-plane bodyA");
    require(contact.bodyB == plane.get(), "Capsule-plane bodyB");
    requireApprox(contact.normal.y, 1.0f, "Capsule-plane normal");
    requireApprox(contact.point.y, 0.0f, "Capsule-plane contact point");
    requireApprox(contact.penetrationDepth, 0.1f, "Capsule-plane penetration", 0.0001f);
    require(contact.feature.type == mpe::ContactFeatureType::CapsulePlane,
            "Capsule-plane feature");
    require(contact.feature.featureA == 0, "Capsule-plane endpoint feature");
}

void testCapsulePlaneManifold() {
    auto capsule = makeCapsule(0.25f, 0.6f, 1.0f, mpe::Vec3(0.0f, 0.15f, 0.0f));
    capsule->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*capsule, *plane, contacts);

    require(contacts.size() == 2, "Capsule-plane manifold has two endpoint contacts");
    require(contacts.size() == 2 && contacts[0].feature.featureA != contacts[1].feature.featureA,
            "Capsule-plane manifold keeps endpoint features distinct");
    require(contacts.size() == 2 && approx(contacts[0].weight, 0.5f),
            "Capsule-plane manifold normalizes first weight");
    require(contacts.size() == 2 && approx(contacts[1].weight, 0.5f),
            "Capsule-plane manifold normalizes second weight");
}

void testCapsuleBoxContact() {
    auto capsule = makeCapsule(0.2f, 0.5f, 1.0f, mpe::Vec3(0.65f, 0.0f, 0.0f));
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    mpe::Contact contact;
    require(mpe::detectContact(*capsule, *box, contact), "Capsule-box contact detected");
    require(contact.bodyA == capsule.get(), "Capsule-box bodyA");
    require(contact.bodyB == box.get(), "Capsule-box bodyB");
    requireApprox(contact.normal.x, 1.0f, "Capsule-box normal x");
    requireApprox(contact.point.x, 0.5f, "Capsule-box contact point x");
    requireApprox(contact.penetrationDepth, 0.05f, "Capsule-box penetration", 0.0001f);
    require(contact.feature.type == mpe::ContactFeatureType::CapsuleBox,
            "Capsule-box feature");
    require(contact.feature.featureA == 2, "Capsule-box side feature");
    require(isBoxFaceFeature(contact.feature.featureB), "Capsule-box side face feature");
}

void testCapsuleBoxManifold() {
    auto capsule = makeCapsule(0.2f, 0.6f, 1.0f, mpe::Vec3(0.0f, 0.68f, 0.0f));
    capsule->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    auto box = makeBox(mpe::Vec3(1.0f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*capsule, *box, contacts);

    require(contacts.size() == 2, "Capsule-box manifold has two side-face contacts");
    require(contacts.size() == 2 && contacts[0].feature.type == mpe::ContactFeatureType::CapsuleBox,
            "Capsule-box manifold feature type");
    require(contacts.size() == 2 && contacts[0].feature.featureA == 2 &&
                contacts[1].feature.featureA == 2,
            "Capsule-box manifold uses side feature for face clipping");
    require(contacts.size() == 2 && contacts[0].feature.featureB == contacts[1].feature.featureB,
            "Capsule-box manifold uses same box face feature");
    require(contacts.size() == 2 && contacts[0].feature.featureC != contacts[1].feature.featureC,
            "Capsule-box manifold keeps clipped capsule endpoints distinct");
    require(contacts.size() == 2 && approx(contacts[0].weight, 0.5f),
            "Capsule-box manifold normalizes first weight");
    require(contacts.size() == 2 && approx(contacts[1].weight, 0.5f),
            "Capsule-box manifold normalizes second weight");
}

void testCapsuleBoxSideFaceClipping() {
    auto capsule = makeCapsule(0.2f, 1.0f, 1.0f, mpe::Vec3(0.0f, 0.68f, 0.0f));
    capsule->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*capsule, *box, contacts);

    require(contacts.size() == 2, "Capsule-box side clipping produces two face contacts");

    float minX = 1000.0f;
    float maxX = -1000.0f;
    int sideFeatureCount = 0;
    int edgeFeatureCount = 0;
    int distinctClipBoundaryCount = 0;

    if (contacts.size() == 2) {
        minX = contacts[0].point.x < contacts[1].point.x ? contacts[0].point.x : contacts[1].point.x;
        maxX = contacts[0].point.x > contacts[1].point.x ? contacts[0].point.x : contacts[1].point.x;
        distinctClipBoundaryCount =
            contacts[0].feature.featureD != contacts[1].feature.featureD ? 2 : 1;
    }

    for (const mpe::Contact& contact : contacts) {
        if (contact.feature.featureA == 2) {
            ++sideFeatureCount;
        }
        if (isBoxEdgeFeature(contact.feature.featureB)) {
            ++edgeFeatureCount;
        }
        requireApprox(contact.point.y, 0.5f, "Capsule-box clipped contact lies on box top");
        requireApprox(contact.penetrationDepth, 0.02f, "Capsule-box clipped penetration", 0.0001f);
    }

    requireApprox(minX, -0.5f, "Capsule-box side clipping min x", 0.0001f);
    requireApprox(maxX, 0.5f, "Capsule-box side clipping max x", 0.0001f);
    require(sideFeatureCount == 2, "Capsule-box side clipping keeps capsule side features");
    require(edgeFeatureCount == 2, "Capsule-box side clipping tracks box edge boundaries");
    require(distinctClipBoundaryCount == 2,
            "Capsule-box side clipping keeps boundary features distinct");
}

void testCapsuleBoxSideEdgeManifold() {
    auto capsule = makeCapsule(0.2f, 1.0f, 1.0f, mpe::Vec3(0.0f, 0.6f, 0.6f));
    capsule->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*capsule, *box, contacts);

    require(contacts.size() == 2, "Capsule-box side-edge manifold has two contacts");

    float minX = 1000.0f;
    float maxX = -1000.0f;
    int sideFeatureCount = 0;
    int edgeFeatureCount = 0;
    int vertexBoundaryCount = 0;
    int distinctCapsuleBoundaryCount = 0;
    int distinctBoxBoundaryCount = 0;

    if (contacts.size() == 2) {
        minX = contacts[0].point.x < contacts[1].point.x ? contacts[0].point.x : contacts[1].point.x;
        maxX = contacts[0].point.x > contacts[1].point.x ? contacts[0].point.x : contacts[1].point.x;
        distinctCapsuleBoundaryCount =
            contacts[0].feature.featureC != contacts[1].feature.featureC ? 2 : 1;
        distinctBoxBoundaryCount =
            contacts[0].feature.featureD != contacts[1].feature.featureD ? 2 : 1;
    }

    for (const mpe::Contact& contact : contacts) {
        if (contact.feature.featureA == 2) {
            ++sideFeatureCount;
        }
        if (isBoxEdgeFeature(contact.feature.featureB)) {
            ++edgeFeatureCount;
        }
        if (isBoxVertexFeature(contact.feature.featureD)) {
            ++vertexBoundaryCount;
        }
        requireApprox(contact.point.y, 0.5f, "Capsule-box edge contact point y");
        requireApprox(contact.point.z, 0.5f, "Capsule-box edge contact point z");
        requireApprox(contact.normal.y, 0.707106f, "Capsule-box edge normal y", 0.001f);
        requireApprox(contact.normal.z, 0.707106f, "Capsule-box edge normal z", 0.001f);
        requireApprox(contact.penetrationDepth,
                      0.0585786f,
                      "Capsule-box edge clipped penetration",
                      0.0001f);
    }

    requireApprox(minX, -0.5f, "Capsule-box side-edge clipping min x", 0.0001f);
    requireApprox(maxX, 0.5f, "Capsule-box side-edge clipping max x", 0.0001f);
    require(sideFeatureCount == 2, "Capsule-box side-edge keeps capsule side features");
    require(edgeFeatureCount == 2, "Capsule-box side-edge tracks box edge feature");
    require(vertexBoundaryCount == 2, "Capsule-box side-edge tracks edge endpoint vertices");
    require(distinctCapsuleBoundaryCount == 2,
            "Capsule-box side-edge keeps capsule clip endpoints distinct");
    require(distinctBoxBoundaryCount == 2,
            "Capsule-box side-edge keeps box edge endpoint features distinct");
}

void testCapsuleBoxCornerFeatureStability() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    auto capsuleA = makeCapsule(0.4f, 0.2f, 1.0f, mpe::Vec3(0.76f, 0.74f, 0.74f));
    capsuleA->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));
    auto capsuleB = makeCapsule(0.4f, 0.2f, 1.0f, mpe::Vec3(0.78f, 0.75f, 0.73f));
    capsuleB->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    mpe::Contact contactA;
    mpe::Contact contactB;
    require(mpe::detectContact(*capsuleA, *box, contactA),
            "Capsule-box corner contact A detected");
    require(mpe::detectContact(*capsuleB, *box, contactB),
            "Capsule-box corner contact B detected");
    require(contactA.feature.type == mpe::ContactFeatureType::CapsuleBox,
            "Capsule-box corner feature type A");
    require(contactB.feature.type == mpe::ContactFeatureType::CapsuleBox,
            "Capsule-box corner feature type B");
    require(isBoxVertexFeature(contactA.feature.featureB),
            "Capsule-box corner feature A uses box vertex");
    require(contactA.feature.featureB == contactB.feature.featureB,
            "Capsule-box corner feature remains stable across small movement");
}

void testCapsuleBoxInteriorAxisContact() {
    auto capsule = makeCapsule(0.2f, 0.5f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    mpe::Contact contact;
    require(mpe::detectContact(*capsule, *box, contact),
            "Capsule-box interior-axis contact detected");
    requireApprox(contact.penetrationDepth, 0.7f, "Capsule-box interior-axis penetration");
    require(contact.normal.lengthSquared() > 0.99f, "Capsule-box interior-axis normal");
}

void testCapsuleCapsuleContact() {
    auto capsuleA = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto capsuleB = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3(0.4f, 0.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*capsuleA, *capsuleB, contact),
            "Capsule-capsule contact detected");
    require(contact.bodyA == capsuleA.get(), "Capsule-capsule bodyA");
    require(contact.bodyB == capsuleB.get(), "Capsule-capsule bodyB");
    requireApprox(contact.normal.x, -1.0f, "Capsule-capsule normal x");
    requireApprox(contact.point.x, 0.2f, "Capsule-capsule contact point x", 0.0001f);
    requireApprox(contact.penetrationDepth, 0.1f, "Capsule-capsule penetration", 0.0001f);
    require(contact.feature.type == mpe::ContactFeatureType::CapsuleCapsule,
            "Capsule-capsule feature");
    require(contact.feature.featureA == 2, "Capsule-capsule side feature A");
    require(contact.feature.featureB == 2, "Capsule-capsule side feature B");
}

void testCapsuleCapsuleManifold() {
    auto capsuleA = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto capsuleB = makeCapsule(0.25f, 1.0f, 1.0f, mpe::Vec3(0.4f, 0.0f, 0.0f));

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*capsuleA, *capsuleB, contacts);

    require(contacts.size() == 2, "Capsule-capsule parallel manifold has two contacts");
    require(contacts.size() == 2 && contacts[0].feature.type == mpe::ContactFeatureType::CapsuleCapsule,
            "Capsule-capsule manifold feature type");
    require(contacts.size() == 2 && contacts[0].feature.featureA != contacts[1].feature.featureA,
            "Capsule-capsule manifold keeps capsule A endpoint features distinct");
    require(contacts.size() == 2 && contacts[0].feature.featureB != contacts[1].feature.featureB,
            "Capsule-capsule manifold keeps capsule B endpoint features distinct");
    require(contacts.size() == 2 && approx(contacts[0].weight, 0.5f),
            "Capsule-capsule manifold normalizes first weight");
    require(contacts.size() == 2 && approx(contacts[1].weight, 0.5f),
            "Capsule-capsule manifold normalizes second weight");
}

void testSphereBoxTopologicalFeatures() {
    auto box = makeBox(mpe::Vec3(1.0f, 1.0f, 1.0f), 0.0f, mpe::Vec3(), true);

    auto faceSphereA = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 1.35f, 0.0f));
    auto faceSphereB = makeSphere(0.5f, 1.0f, mpe::Vec3(0.65f, 1.35f, 0.25f));
    mpe::Contact faceContactA;
    mpe::Contact faceContactB;
    require(mpe::detectContact(*faceSphereA, *box, faceContactA), "Sphere-box face A contact detected");
    require(mpe::detectContact(*faceSphereB, *box, faceContactB), "Sphere-box face B contact detected");
    require(faceContactA.feature.type == mpe::ContactFeatureType::SphereBox, "Sphere-box face feature type");
    require(isBoxFaceFeature(faceContactA.feature.featureB), "Sphere-box face feature code");
    require(faceContactA.feature.featureB == faceContactB.feature.featureB,
            "Sphere-box keeps same face feature while moving across face");

    auto edgeSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(1.22f, 1.22f, 0.0f));
    mpe::Contact edgeContact;
    require(mpe::detectContact(*edgeSphere, *box, edgeContact), "Sphere-box edge contact detected");
    require(edgeContact.feature.type == mpe::ContactFeatureType::SphereBox, "Sphere-box edge feature type");
    require(isBoxEdgeFeature(edgeContact.feature.featureB), "Sphere-box edge feature code");

    auto cornerSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(1.22f, 1.22f, 1.22f));
    mpe::Contact cornerContact;
    require(mpe::detectContact(*cornerSphere, *box, cornerContact), "Sphere-box corner contact detected");
    require(cornerContact.feature.type == mpe::ContactFeatureType::SphereBox, "Sphere-box corner feature type");
    require(isBoxVertexFeature(cornerContact.feature.featureB), "Sphere-box corner feature code");
}

void testSphereBoxFeatureWarmStartingCache() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.8f, 0.0f));
    auto box = makeBox(mpe::Vec3(1.0f, 0.5f, 1.0f), 0.0f, mpe::Vec3(), true);
    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *box, contact), "Sphere-box warm start contact detected");

    mpe::ContactImpulseCache cache;
    const mpe::ImpulseSolver solver;

    cache.beginFrame();
    const mpe::ImpulseSolverStats firstStats = solver.solve({contact}, cache, true, 1.0f, 4);
    cache.pruneUnused();

    require(firstStats.warmStartedContacts == 0, "First sphere-box cache solve has no warm start");
    require(cache.size() == 1, "Sphere-box cache stores contact feature");

    mpe::Contact movedContact = contact;
    movedContact.point.x += 0.8f;
    movedContact.point.z -= 0.4f;

    sphere->setVelocity(mpe::Vec3());
    cache.beginFrame();
    const mpe::ImpulseSolverStats secondStats = solver.solve({movedContact}, cache, true);
    cache.pruneUnused();

    require(secondStats.warmStartedContacts == 1, "Sphere-box face contact warm starts by topology feature");
    require(cache.size() == 1, "Sphere-box cache keeps feature entry after point movement");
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
    bool seenCorners[8]{};
    for (const mpe::Contact& contact : contacts) {
        weightSum += contact.weight;
        requireApprox(contact.point.y, 0.0f, "Box-plane manifold contact point");
        requireApprox(contact.penetrationDepth, 0.1f, "Box-plane manifold penetration");
        require(contact.feature.type == mpe::ContactFeatureType::BoxPlaneCorner, "Box-plane manifold feature");
        require(contact.feature.featureA >= 0 && contact.feature.featureA < 8, "Box-plane corner feature range");
        if (contact.feature.featureA >= 0 && contact.feature.featureA < 8) {
            seenCorners[contact.feature.featureA] = true;
        }
    }
    requireApprox(weightSum, 1.0f, "Box-plane manifold weight sum");

    int seenCornerCount = 0;
    for (bool seenCorner : seenCorners) {
        if (seenCorner) {
            ++seenCornerCount;
        }
    }
    require(seenCornerCount == 4, "Box-plane manifold has stable corner features");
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
    bool hasVertexFeature = false;
    for (const mpe::Contact& contact : contacts) {
        weightSum += contact.weight;
        require(contact.bodyA == boxA.get(), "Box-box manifold bodyA");
        require(contact.bodyB == boxB.get(), "Box-box manifold bodyB");
        requireApprox(contact.normal.y, 1.0f, "Box-box manifold normal");
        requireApprox(contact.point.y, 0.5f, "Box-box clipped contact point");
        require(contact.feature.type == mpe::ContactFeatureType::BoxBoxFace, "Box-box manifold face feature");
        require(isBoxVertexFeature(contact.feature.featureA), "Box-box manifold incident vertex feature");
        require(isBoxVertexFeature(contact.feature.featureB), "Box-box manifold reference vertex feature");
        require(contact.feature.featureC == 1, "Box-box manifold reference body marker");
        hasVertexFeature = hasVertexFeature || isBoxVertexFeature(contact.feature.featureA);
    }
    requireApprox(weightSum, 1.0f, "Box-box manifold weight sum");
    require(hasVertexFeature, "Box-box manifold tracks incident vertices");
}

void testClippedBoxBoxFaceFeatures() {
    auto boxA = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.25f, 0.75f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);

    require(contacts.size() >= 4, "Clipped box-box manifold has multiple contacts");

    bool hasVertexFeature = false;
    bool hasEdgeFeature = false;
    bool hasReferenceBoundaryFeature = false;
    for (const mpe::Contact& contact : contacts) {
        require(contact.feature.type == mpe::ContactFeatureType::BoxBoxFace, "Clipped box-box face feature");
        require(isBoxFaceFeature(contact.feature.featureB) ||
                isBoxVertexFeature(contact.feature.featureB) ||
                isBoxEdgeFeature(contact.feature.featureB),
                "Clipped box-box reference topological feature");
        require(contact.feature.featureC == 1, "Clipped box-box reference body marker");
        hasVertexFeature = hasVertexFeature || isBoxVertexFeature(contact.feature.featureA);
        hasEdgeFeature = hasEdgeFeature || isBoxEdgeFeature(contact.feature.featureA);
        hasReferenceBoundaryFeature =
            hasReferenceBoundaryFeature ||
            isBoxVertexFeature(contact.feature.featureB) ||
            isBoxEdgeFeature(contact.feature.featureB);
    }

    require(hasVertexFeature, "Clipped box-box keeps surviving incident vertex features");
    require(hasEdgeFeature, "Clipped box-box creates incident edge features");
    require(hasReferenceBoundaryFeature, "Clipped box-box tracks reference boundary features");
}

void testBoxBoxFaceFeatureWarmStartingCache() {
    auto boxA = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3(0.0f, 0.75f, 0.0f));
    auto boxB = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 0.0f, mpe::Vec3(), true);

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);
    require(!contacts.empty(), "Box-box warm start contacts detected");

    mpe::ContactImpulseCache cache;
    const mpe::ImpulseSolver solver;

    boxA->setVelocity(mpe::Vec3(0.0f, -2.0f, 0.0f));
    cache.beginFrame();
    const mpe::ImpulseSolverStats firstStats = solver.solve(contacts, cache, true, 1.0f, 4);
    cache.pruneUnused();

    require(firstStats.warmStartedContacts == 0, "First box-box cache solve has no warm start");
    require(cache.size() == contacts.size(), "Box-box cache stores each face contact feature");

    std::vector<mpe::Contact> movedContacts = contacts;
    for (mpe::Contact& contact : movedContacts) {
        contact.point.x += 0.2f;
        contact.point.z -= 0.1f;
    }

    boxA->setVelocity(mpe::Vec3());
    boxA->setAngularVelocity(mpe::Vec3());
    cache.beginFrame();
    const mpe::ImpulseSolverStats secondStats = solver.solve(movedContacts, cache, true);
    cache.pruneUnused();

    require(secondStats.warmStartedContacts > 0, "Box-box face contacts warm start by feature id");
    require(cache.size() == contacts.size(), "Box-box cache keeps feature entries after point movement");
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
        require(contact.feature.isValid(), "Rotated box-box manifold has feature");
    }
    requireApprox(weightSum, 1.0f, "Rotated box-box manifold weight sum");
}

void testContactReductionKeepsBoxBoxManifoldBounded() {
    auto boxA = makeBox(mpe::Vec3(1.2f, 0.25f, 0.9f), 1.0f, mpe::Vec3(0.1f, 0.76f, 0.05f));
    auto boxB = makeBox(mpe::Vec3(0.8f, 0.5f, 0.8f), 0.0f, mpe::Vec3(), true);
    boxA->setOrientation(makeEulerRotation(0.0f, 0.32f, 0.18f));

    std::vector<mpe::Contact> contacts;
    mpe::detectContacts(*boxA, *boxB, contacts);

    require(!contacts.empty(), "Contact reduction test detects box-box contacts");
    require(contacts.size() <= 4, "Contact reduction limits manifold to four contacts");

    float weightSum = 0.0f;
    for (std::size_t i = 0; i < contacts.size(); ++i) {
        weightSum += contacts[i].weight;
        require(contacts[i].feature.isValid(), "Reduced contact keeps feature id");

        for (std::size_t j = i + 1; j < contacts.size(); ++j) {
            require((contacts[i].point - contacts[j].point).lengthSquared() > 0.000025f,
                    "Reduced contacts are not near-duplicates");
        }
    }

    requireApprox(weightSum, 1.0f, "Reduced manifold weight sum");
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
    require(contact.feature.type == mpe::ContactFeatureType::BoxBoxEdge, "Edge-edge box-box feature");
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
    requireApprox(defaultMaterial.staticFriction, 0.5f, "Default static friction");
    requireApprox(defaultMaterial.dynamicFriction, 0.5f, "Default dynamic friction");
    requireApprox(defaultMaterial.rollingFriction, 0.0f, "Default rolling friction");

    const mpe::Material customMaterial(1000.0f, 10.0f, 0.2f, 0.4f, 0.05f);
    requireApprox(customMaterial.stiffness, 1000.0f, "Custom material stiffness");
    requireApprox(customMaterial.damping, 10.0f, "Custom material damping");
    requireApprox(customMaterial.restitution, 0.2f, "Custom material restitution");
    requireApprox(customMaterial.friction, 0.4f, "Custom material friction");
    requireApprox(customMaterial.staticFriction, 0.4f, "Custom material static friction legacy");
    requireApprox(customMaterial.dynamicFriction, 0.4f, "Custom material dynamic friction legacy");
    requireApprox(customMaterial.rollingFriction, 0.05f, "Custom material rolling friction");

    const mpe::Material splitFrictionMaterial(
        1000.0f, 10.0f, 0.2f, 0.7f, 0.3f, 0.05f);
    requireApprox(splitFrictionMaterial.friction,
                  0.3f,
                  "Split material keeps friction as dynamic alias");
    requireApprox(splitFrictionMaterial.staticFriction,
                  0.7f,
                  "Split material static friction");
    requireApprox(splitFrictionMaterial.dynamicFriction,
                  0.3f,
                  "Split material dynamic friction");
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

    auto capsule = makeCapsule(0.5f, 1.0f, 2.0f, mpe::Vec3());
    requireApprox(capsule->getInertia().x, 1.33125f, "Capsule inertia x", 0.0001f);
    requireApprox(capsule->getInertia().y, 0.2375f, "Capsule inertia y", 0.0001f);
    requireApprox(capsule->getInertia().z, 1.33125f, "Capsule inertia z", 0.0001f);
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

void testSplitSemiImplicitIntegration() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3());
    sphere->applyForce(mpe::Vec3(10.0f, 0.0f, 0.0f));

    mpe::SemiImplicitEuler::integrateVelocities(*sphere, 0.1f);

    requireApprox(sphere->getVelocity().x, 1.0f, "Split integration updates velocity");
    requireApprox(sphere->getPosition().x, 0.0f, "Split velocity integration does not move body");

    mpe::SemiImplicitEuler::integratePositions(*sphere, 0.1f);

    requireApprox(sphere->getPosition().x, 0.1f, "Split position integration moves body using solved velocity");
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

void testRigidBodySleepingState() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3());

    require(sphere->isAwake(), "Dynamic body starts awake");
    require(!sphere->isSleeping(), "Dynamic body does not start sleeping");

    sphere->addSleepTime(0.25f);
    requireApprox(sphere->getSleepTime(), 0.25f, "Sleep timer accumulates");

    sphere->sleep();
    require(sphere->isSleeping(), "Dynamic body can sleep");
    requireApprox(sphere->getVelocity().length(), 0.0f, "Sleeping clears linear velocity");
    requireApprox(sphere->getAngularVelocity().length(), 0.0f, "Sleeping clears angular velocity");
    requireApprox(sphere->getSleepTime(), 0.0f, "Sleeping clears sleep timer");

    sphere->wakeUp();
    require(sphere->isAwake(), "Dynamic body can wake");

    sphere->sleep();
    sphere->setVelocity(mpe::Vec3(1.0f, 0.0f, 0.0f));
    require(sphere->isAwake(), "Non-zero velocity wakes a sleeping body");

    sphere->sleep();
    sphere->applyForce(mpe::Vec3(1.0f, 0.0f, 0.0f));
    require(sphere->isAwake(), "External force wakes a sleeping body");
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

void testImpulseSolverUsesStaticFriction() {
    auto body = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    body->setVelocity(mpe::Vec3(1.0f, -10.0f, 0.0f));
    body->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.5f, 0.1f, 0.0f));
    plane->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.5f, 0.1f, 0.0f));

    mpe::Contact contact;
    contact.bodyA = body.get();
    contact.bodyB = plane.get();
    contact.point = body->getPosition();
    contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    contact.penetrationDepth = 0.1f;

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    requireApprox(body->getVelocity().x,
                  0.0f,
                  "Static friction cancels small tangent velocity",
                  0.0001f);
    requireApprox(body->getVelocity().y,
                  0.0f,
                  "Static friction test normal velocity");
}

void testImpulseSolverUsesDynamicFrictionWhenStaticLimitFails() {
    auto body = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    body->setVelocity(mpe::Vec3(5.0f, -10.0f, 0.0f));
    body->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.1f, 0.05f, 0.0f));
    plane->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 0.1f, 0.05f, 0.0f));

    mpe::Contact contact;
    contact.bodyA = body.get();
    contact.bodyB = plane.get();
    contact.point = body->getPosition();
    contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    contact.penetrationDepth = 0.1f;

    mpe::ImpulseSolver solver;
    solver.solve({contact});

    requireApprox(body->getVelocity().x,
                  4.5f,
                  "Dynamic friction clamps large tangent velocity",
                  0.0001f);
    requireApprox(body->getVelocity().y,
                  0.0f,
                  "Dynamic friction test normal velocity");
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

void testImpulseSolverIterationStats() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Iteration stats contact detected");

    const mpe::ImpulseSolver solver;
    const mpe::ImpulseSolverStats stats = solver.solve({contact}, 3);

    require(stats.iterations == 3, "Impulse solver reports iteration count");
    require(stats.contacts == 3, "Impulse solver reports iterated contacts");
    requireApprox(sphere->getVelocity().y, 0.0f, "Impulse solver iterations resolve normal velocity");
}

void testImpulseSolverUsesTwoPointNormalBlock() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    box->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    mpe::Contact leftContact;
    leftContact.bodyA = box.get();
    leftContact.bodyB = plane.get();
    leftContact.point = mpe::Vec3(-0.5f, -0.5f, 0.0f);
    leftContact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    leftContact.penetrationDepth = 0.1f;
    leftContact.weight = 0.5f;
    leftContact.feature = {mpe::ContactFeatureType::BoxPlaneCorner, 200, -1, -1, -1};

    mpe::Contact rightContact = leftContact;
    rightContact.point = mpe::Vec3(0.5f, -0.5f, 0.0f);
    rightContact.feature = {mpe::ContactFeatureType::BoxPlaneCorner, 201, -1, -1, -1};

    const mpe::ImpulseSolver solver;
    const mpe::ImpulseSolverStats stats =
        solver.solve({leftContact, rightContact}, 1);

    require(stats.normalBlockSolves == 1,
            "Impulse solver reports one two-point normal block");
    requireApprox(box->getVelocity().y,
                  0.0f,
                  "Two-point normal block resolves support velocity",
                  0.0001f);
    requireApprox(box->getAngularVelocity().z,
                  0.0f,
                  "Two-point normal block keeps balanced contact torque",
                  0.0001f);
}

void testImpulseSolverUsesTwoPointFrictionBlock() {
    auto box = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    box->setVelocity(mpe::Vec3(2.0f, -10.0f, 0.0f));
    box->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 3.0f, 2.0f, 0.0f));
    plane->setMaterial(mpe::Material(10000.0f, 80.0f, 0.0f, 3.0f, 2.0f, 0.0f));

    mpe::Contact leftContact;
    leftContact.bodyA = box.get();
    leftContact.bodyB = plane.get();
    leftContact.point = mpe::Vec3(-0.5f, -0.5f, 0.0f);
    leftContact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
    leftContact.penetrationDepth = 0.1f;
    leftContact.weight = 0.5f;
    leftContact.feature = {mpe::ContactFeatureType::BoxPlaneCorner, 200, -1, -1, -1};

    mpe::Contact rightContact = leftContact;
    rightContact.point = mpe::Vec3(0.5f, -0.5f, 0.0f);
    rightContact.feature = {mpe::ContactFeatureType::BoxPlaneCorner, 201, -1, -1, -1};

    const mpe::ImpulseSolver solver;
    const mpe::ImpulseSolverStats stats =
        solver.solve({leftContact, rightContact}, 1);

    require(stats.normalBlockSolves == 1,
            "Friction block test uses matching normal block");
    require(stats.frictionBlockSolves == 1,
            "Impulse solver reports one two-point friction block");
    const mpe::Vec3 leftContactVelocity =
        box->getVelocity() +
        box->getAngularVelocity().cross(leftContact.point - box->getPosition());
    const mpe::Vec3 rightContactVelocity =
        box->getVelocity() +
        box->getAngularVelocity().cross(rightContact.point - box->getPosition());
    requireApprox(leftContactVelocity.x,
                  0.0f,
                  "Two-point friction block cancels left contact tangent velocity",
                  0.0001f);
    requireApprox(rightContactVelocity.x,
                  0.0f,
                  "Two-point friction block cancels right contact tangent velocity",
                  0.0001f);
    requireApprox(box->getVelocity().y,
                  0.0f,
                  "Two-point friction block preserves normal support",
                  0.0001f);
}

void testImpulseSolverStableContactOrdering() {
    auto firstBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto firstStatic = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto secondBox = makeBox(mpe::Vec3(0.5f, 0.5f, 0.5f), 1.0f, mpe::Vec3());
    auto secondStatic = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    firstBox->setVelocity(mpe::Vec3(-2.0f, -3.0f, 0.0f));
    secondBox->setVelocity(mpe::Vec3(-2.0f, -3.0f, 0.0f));
    firstBox->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, 1.0f));
    secondBox->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, 1.0f));

    auto makeFloorContact = [](mpe::RigidBody* bodyA, mpe::RigidBody* bodyB) {
        mpe::Contact contact;
        contact.bodyA = bodyA;
        contact.bodyB = bodyB;
        contact.point = mpe::Vec3(0.35f, -0.5f, 0.0f);
        contact.normal = mpe::Vec3(0.0f, 1.0f, 0.0f);
        contact.penetrationDepth = 0.1f;
        return contact;
    };

    auto makeWallContact = [](mpe::RigidBody* bodyA, mpe::RigidBody* bodyB) {
        mpe::Contact contact;
        contact.bodyA = bodyA;
        contact.bodyB = bodyB;
        contact.point = mpe::Vec3(-0.5f, 0.25f, 0.0f);
        contact.normal = mpe::Vec3(1.0f, 0.0f, 0.0f);
        contact.penetrationDepth = 0.1f;
        return contact;
    };

    const mpe::Contact firstFloor = makeFloorContact(firstBox.get(), firstStatic.get());
    const mpe::Contact firstWall = makeWallContact(firstBox.get(), firstStatic.get());
    const mpe::Contact secondFloor = makeFloorContact(secondBox.get(), secondStatic.get());
    const mpe::Contact secondWall = makeWallContact(secondBox.get(), secondStatic.get());

    const mpe::ImpulseSolver solver;
    solver.solve({firstFloor, firstWall}, 1);
    solver.solve({secondWall, secondFloor}, 1);

    requireApprox(firstBox->getVelocity().x,
                  secondBox->getVelocity().x,
                  "Stable contact ordering keeps linear velocity x independent of input order",
                  0.0001f);
    requireApprox(firstBox->getVelocity().y,
                  secondBox->getVelocity().y,
                  "Stable contact ordering keeps linear velocity y independent of input order",
                  0.0001f);
    requireApprox(firstBox->getAngularVelocity().z,
                  secondBox->getAngularVelocity().z,
                  "Stable contact ordering keeps angular velocity independent of input order",
                  0.0001f);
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

    mpe::Contact movedContact = contact;
    movedContact.point.x += 1.0f;

    sphere->setVelocity(mpe::Vec3());
    cache.beginFrame();
    const mpe::ImpulseSolverStats secondStats = solver.solve({movedContact}, cache, true);
    cache.pruneUnused();

    require(secondStats.warmStartedContacts == 1, "Second cache solve warm starts by feature id");
    require(cache.size() == 1, "Impulse cache keeps active contact");

    cache.beginFrame();
    cache.pruneUnused();
    require(cache.size() == 0, "Impulse cache prunes inactive contact");
}

void testImpulseCacheDebugLookupDoesNotMarkUsed() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Debug cache contact detected");

    mpe::ContactImpulseCache cache;
    const mpe::ImpulseSolver solver;

    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));
    cache.beginFrame();
    solver.solve({contact}, cache, true);
    cache.pruneUnused();

    require(cache.size() == 1, "Debug cache stores contact");

    cache.beginFrame();
    const mpe::ContactImpulse* impulse = cache.findForDebug(contact);
    require(impulse != nullptr, "Debug cache lookup can find contact");
    require(impulse && impulse->normalImpulse > 0.0f, "Debug cache exposes normal impulse");

    cache.pruneUnused();
    require(cache.size() == 0, "Debug cache lookup does not refresh last-used frame");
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

void testSplitImpulseCorrectsPositionWithoutChangingVelocity() {
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setVelocity(mpe::Vec3(2.0f, -3.0f, 0.0f));
    sphere->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, 4.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "Split impulse contact detected");

    const mpe::ImpulseSolver solver;
    const mpe::ImpulseSolverStats stats =
        solver.solveSplitImpulse({contact}, 0.0f, 1, 1.0f, 0.0f);

    require(stats.iterations == 1, "Split impulse reports iteration count");
    require(stats.contacts == 1, "Split impulse reports contact count");
    requireApprox(sphere->getPosition().y, 0.5f, "Split impulse corrects overlap");
    requireApprox(sphere->getVelocity().x, 2.0f, "Split impulse keeps linear velocity x");
    requireApprox(sphere->getVelocity().y, -3.0f, "Split impulse keeps linear velocity y");
    requireApprox(sphere->getAngularVelocity().z, 4.0f, "Split impulse keeps angular velocity");
}

void testWorldSettingsDefaults() {
    const mpe::WorldSettings settings;

    requireApprox(settings.gravity.y, -9.81f, "WorldSettings default gravity");
    require(settings.velocityIterations == 8, "WorldSettings default velocity iterations");
    require(settings.positionIterations == 6, "WorldSettings default position iterations");
    requireApprox(settings.positionCorrectionPercent, 0.8f, "WorldSettings default correction percent");
    requireApprox(settings.positionPenetrationSlop, 0.001f, "WorldSettings default penetration slop");
    require(settings.splitImpulseEnabled, "WorldSettings default split impulse enabled");
    require(!settings.penaltyForcesEnabled, "WorldSettings default penalty forces disabled");
    requireApprox(settings.penaltyForceScale, 1.0f, "WorldSettings default penalty force scale");
    require(settings.warmStarting, "WorldSettings default warm starting");
    requireApprox(settings.warmStartScale, 0.85f, "WorldSettings default warm start scale");
    require(settings.sleepingEnabled, "WorldSettings default sleeping enabled");
    requireApprox(settings.sleepLinearVelocityThreshold,
                  0.04f,
                  "WorldSettings default linear sleep threshold");
    requireApprox(settings.sleepAngularVelocityThreshold,
                  0.04f,
                  "WorldSettings default angular sleep threshold");
    requireApprox(settings.sleepTimeThreshold, 0.5f, "WorldSettings default sleep time threshold");
}

void testWorldSetSettings() {
    mpe::World world;

    mpe::WorldSettings settings;
    settings.gravity = mpe::Vec3(0.0f, -3.0f, 0.0f);
    settings.velocityIterations = 3;
    settings.positionIterations = 4;
    settings.positionCorrectionPercent = 0.5f;
    settings.positionPenetrationSlop = 0.02f;
    settings.splitImpulseEnabled = false;
    settings.penaltyForcesEnabled = true;
    settings.penaltyForceScale = 0.25f;
    settings.warmStarting = false;
    settings.warmStartScale = 0.5f;
    settings.sleepingEnabled = false;
    settings.sleepLinearVelocityThreshold = 0.1f;
    settings.sleepAngularVelocityThreshold = 0.2f;
    settings.sleepTimeThreshold = 1.5f;
    world.setSettings(settings);

    requireApprox(world.getSettings().gravity.y, -3.0f, "World setSettings gravity");
    require(world.getSettings().velocityIterations == 3, "World setSettings velocity iterations");
    require(world.getSettings().positionIterations == 4, "World setSettings position iterations");
    requireApprox(world.getSettings().positionCorrectionPercent, 0.5f, "World setSettings correction percent");
    requireApprox(world.getSettings().positionPenetrationSlop, 0.02f, "World setSettings penetration slop");
    require(!world.getSettings().splitImpulseEnabled, "World setSettings split impulse enabled");
    require(world.getSettings().penaltyForcesEnabled, "World setSettings penalty forces enabled");
    requireApprox(world.getSettings().penaltyForceScale, 0.25f, "World setSettings penalty force scale");
    require(!world.getSettings().warmStarting, "World setSettings warm starting");
    requireApprox(world.getSettings().warmStartScale, 0.5f, "World setSettings warm start scale");
    require(!world.getSettings().sleepingEnabled, "World setSettings sleeping enabled");
    requireApprox(world.getSettings().sleepLinearVelocityThreshold,
                  0.1f,
                  "World setSettings linear sleep threshold");
    requireApprox(world.getSettings().sleepAngularVelocityThreshold,
                  0.2f,
                  "World setSettings angular sleep threshold");
    requireApprox(world.getSettings().sleepTimeThreshold,
                  1.5f,
                  "World setSettings sleep time threshold");
    requireApprox(world.getGravity().y, -3.0f, "World getGravity mirrors settings");

    settings.positionIterations = -3;
    settings.velocityIterations = -2;
    settings.positionCorrectionPercent = 2.0f;
    settings.positionPenetrationSlop = -0.5f;
    settings.penaltyForceScale = -0.5f;
    settings.warmStartScale = 2.0f;
    settings.sleepLinearVelocityThreshold = -0.1f;
    settings.sleepAngularVelocityThreshold = -0.2f;
    settings.sleepTimeThreshold = -1.0f;
    world.setSettings(settings);

    require(world.getSettings().velocityIterations == 0, "World setSettings clamps velocity iterations");
    require(world.getSettings().positionIterations == 0, "World setSettings clamps iterations");
    requireApprox(world.getSettings().positionCorrectionPercent, 1.0f, "World setSettings clamps correction percent");
    requireApprox(world.getSettings().positionPenetrationSlop, 0.0f, "World setSettings clamps penetration slop");
    requireApprox(world.getSettings().penaltyForceScale, 0.0f, "World setSettings clamps penalty force scale");
    requireApprox(world.getSettings().warmStartScale, 1.0f, "World setSettings clamps warm start scale");
    requireApprox(world.getSettings().sleepLinearVelocityThreshold,
                  0.0f,
                  "World setSettings clamps linear sleep threshold");
    requireApprox(world.getSettings().sleepAngularVelocityThreshold,
                  0.0f,
                  "World setSettings clamps angular sleep threshold");
    requireApprox(world.getSettings().sleepTimeThreshold,
                  0.0f,
                  "World setSettings clamps sleep time threshold");
}

void testWorldPositionSolverSettings() {
    mpe::World settings;
    require(settings.getVelocityIterations() == 8, "World default velocity iterations");
    require(settings.getPositionIterations() == 6, "World default position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 0.8f, "World default correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.001f, "World default penetration slop");

    settings.setVelocityIterations(-2);
    settings.setPositionIterations(-4);
    settings.setPositionCorrectionPercent(2.0f);
    settings.setPositionPenetrationSlop(-0.5f);
    require(settings.getVelocityIterations() == 0, "World clamps negative velocity iterations");
    require(settings.getPositionIterations() == 0, "World clamps negative position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 1.0f, "World clamps high correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.0f, "World clamps negative penetration slop");

    settings.setVelocityIterations(5);
    settings.setPositionIterations(3);
    settings.setPositionCorrectionPercent(0.25f);
    settings.setPositionPenetrationSlop(0.02f);
    require(settings.getVelocityIterations() == 5, "World stores velocity iterations");
    require(settings.getPositionIterations() == 3, "World stores position iterations");
    requireApprox(settings.getPositionCorrectionPercent(), 0.25f, "World stores correction percent");
    requireApprox(settings.getPositionPenetrationSlop(), 0.02f, "World stores penetration slop");
    require(settings.getSettings().velocityIterations == 5, "World settings mirror velocity iterations");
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

void testWorldPenaltyForcesAreOptional() {
    mpe::World disabledWorld;
    mpe::WorldSettings disabledSettings;
    disabledSettings.gravity = mpe::Vec3();
    disabledSettings.velocityIterations = 0;
    disabledSettings.positionIterations = 0;
    disabledSettings.penaltyForcesEnabled = false;
    disabledWorld.setSettings(disabledSettings);

    auto disabledPlane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto disabledSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    disabledWorld.addBody(disabledPlane);
    disabledWorld.addBody(disabledSphere);
    disabledWorld.step(0.01f);

    requireApprox(disabledSphere->getVelocity().y,
                  0.0f,
                  "World default path does not apply penalty force");
    require(disabledWorld.getStats().penaltyContacts == 0,
            "WorldStats reports no penalty contacts when disabled");

    mpe::World enabledWorld;
    mpe::WorldSettings enabledSettings = disabledSettings;
    enabledSettings.penaltyForcesEnabled = true;
    enabledSettings.penaltyForceScale = 0.25f;
    enabledWorld.setSettings(enabledSettings);

    auto enabledPlane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto enabledSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    enabledWorld.addBody(enabledPlane);
    enabledWorld.addBody(enabledSphere);
    enabledWorld.step(0.01f);

    require(enabledSphere->getVelocity().y > 0.0f,
            "World optional penalty force changes velocity when enabled");
    require(enabledWorld.getStats().penaltyContacts == 1,
            "WorldStats reports penalty contacts when enabled");
}

void testWorldStats() {
    mpe::World world;
    const mpe::WorldStats& initialStats = world.getStats();
    require(initialStats.broadphasePairs == 0, "WorldStats default broadphase pairs");
    require(initialStats.broadphaseProxies == 0, "WorldStats default broadphase proxies");
    require(initialStats.broadphaseProxyInsertions == 0, "WorldStats default broadphase proxy insertions");
    require(initialStats.broadphaseProxyRemovals == 0, "WorldStats default broadphase proxy removals");
    require(initialStats.broadphaseFinitePairChecks == 0, "WorldStats default broadphase finite checks");
    require(initialStats.broadphaseFilteredPairs == 0, "WorldStats default broadphase filtered pairs");
    require(initialStats.broadphaseNewPairs == 0, "WorldStats default broadphase new pairs");
    require(initialStats.broadphasePersistentPairs == 0, "WorldStats default broadphase persistent pairs");
    require(initialStats.broadphaseRemovedPairs == 0, "WorldStats default broadphase removed pairs");
    require(initialStats.broadphaseSortSwaps == 0, "WorldStats default broadphase sort swaps");
    require(initialStats.broadphaseMaxPairLifetime == 0, "WorldStats default broadphase max lifetime");
    requireApprox(initialStats.broadphaseAveragePairLifetime,
                  0.0f,
                  "WorldStats default broadphase average lifetime");
    require(initialStats.contacts == 0, "WorldStats default contacts");
    require(initialStats.penaltyContacts == 0, "WorldStats default penalty contacts");
    require(initialStats.velocityIterations == 0, "WorldStats default velocity iterations");
    require(initialStats.velocityContacts == 0, "WorldStats default velocity contacts");
    require(initialStats.velocityIslandSolves == 0, "WorldStats default velocity island solves");
    require(initialStats.velocityNormalBlockSolves == 0,
            "WorldStats default velocity normal block solves");
    require(initialStats.velocityFrictionBlockSolves == 0,
            "WorldStats default velocity friction block solves");
    require(initialStats.positionIterations == 0, "WorldStats default position iterations");
    require(initialStats.positionContacts == 0, "WorldStats default position contacts");
    require(initialStats.positionIslandSolves == 0, "WorldStats default position island solves");
    require(initialStats.postPositionContacts == 0, "WorldStats default post-position contacts");
    require(initialStats.postPositionIslandSolves == 0,
            "WorldStats default post-position island solves");
    require(initialStats.postPositionNormalBlockSolves == 0,
            "WorldStats default post-position normal block solves");
    require(initialStats.postPositionFrictionBlockSolves == 0,
            "WorldStats default post-position friction block solves");
    require(initialStats.warmStartedContacts == 0, "WorldStats default warm started contacts");
    require(initialStats.cachedImpulses == 0, "WorldStats default cached impulses");
    require(initialStats.islands == 0, "WorldStats default islands");
    require(initialStats.activeIslands == 0, "WorldStats default active islands");
    require(initialStats.sleepingIslands == 0, "WorldStats default sleeping islands");
    require(initialStats.awakeBodies == 0, "WorldStats default awake bodies");
    require(initialStats.sleepingBodies == 0, "WorldStats default sleeping bodies");
    require(initialStats.wokenBodies == 0, "WorldStats default woken bodies");
    require(initialStats.bodiesPutToSleep == 0, "WorldStats default bodies put to sleep");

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
    require(stats.broadphaseProxies == 1, "WorldStats broadphase proxy count");
    require(stats.broadphaseProxyInsertions == 1, "WorldStats broadphase proxy insertions");
    require(stats.broadphaseProxyRemovals == 0, "WorldStats broadphase proxy removals");
    require(stats.broadphaseFilteredPairs == 0, "WorldStats broadphase filtered pair count");
    require(stats.broadphaseNewPairs == 1, "WorldStats broadphase new pair count");
    require(stats.broadphasePersistentPairs == 0, "WorldStats broadphase persistent pair count");
    require(stats.broadphaseMaxPairLifetime == 1, "WorldStats broadphase max pair lifetime");
    requireApprox(stats.broadphaseAveragePairLifetime,
                  1.0f,
                  "WorldStats broadphase average pair lifetime");
    require(stats.contacts == 1, "WorldStats initial contact count");
    require(stats.penaltyContacts == 0, "WorldStats default pipeline skips penalty contacts");
    require(stats.velocityIterations == 8, "WorldStats velocity iterations used");
    require(stats.velocityContacts == 8, "WorldStats velocity contacts processed");
    require(stats.velocityIslandSolves == 1, "WorldStats velocity island solves");
    require(stats.velocityNormalBlockSolves == 0,
            "WorldStats velocity normal block solves for single-point sphere contact");
    require(stats.velocityFrictionBlockSolves == 0,
            "WorldStats velocity friction block solves for single-point sphere contact");
    require(stats.positionIterations == 1, "WorldStats position iterations used");
    require(stats.positionContacts == 1, "WorldStats position contacts processed");
    require(stats.positionIslandSolves == 1, "WorldStats position island solves");
    require(stats.postPositionContacts == 0, "WorldStats post-position contact count");
    require(stats.postPositionIslandSolves == 0, "WorldStats post-position island solves");
    require(stats.postPositionNormalBlockSolves == 0,
            "WorldStats post-position normal block solves for corrected sphere contact");
    require(stats.postPositionFrictionBlockSolves == 0,
            "WorldStats post-position friction block solves for corrected sphere contact");
    require(stats.cachedImpulses == 1, "WorldStats cached impulse count");
    require(stats.islands == 1, "WorldStats island count");
    require(stats.activeIslands == 1, "WorldStats active island count");
    require(stats.sleepingIslands == 0, "WorldStats sleeping island count");
    require(stats.awakeBodies == 1, "WorldStats awake body count");
    require(stats.sleepingBodies == 0, "WorldStats sleeping body count");
}

void testWorldCollisionFilteringPreventsContacts() {
    mpe::World world;
    world.setGravity(mpe::Vec3());
    world.setPositionIterations(4);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    plane->setCollisionMask(0x00000000u);

    world.addBody(plane);
    world.addBody(sphere);
    world.step(0.0f);

    const mpe::WorldStats& stats = world.getStats();
    require(stats.broadphasePairs == 0,
            "World collision filtering removes broadphase pair");
    require(stats.broadphaseFilteredPairs == 1,
            "World collision filtering reports filtered pair");
    require(stats.contacts == 0,
            "World collision filtering prevents narrowphase contacts");
    require(stats.positionContacts == 0,
            "World collision filtering prevents position correction contacts");
    requireApprox(sphere->getPosition().y,
                  0.25f,
                  "World collision filtering leaves overlapping body uncorrected");
}

void testWorldSolvesIndependentContactIslandsSeparately() {
    mpe::World world;
    world.setGravity(mpe::Vec3());
    world.setPositionIterations(0);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto leftSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(-2.0f, 0.25f, 0.0f));
    auto rightSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(2.0f, 0.25f, 0.0f));
    leftSphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));
    rightSphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    world.addBody(plane);
    world.addBody(leftSphere);
    world.addBody(rightSphere);
    world.step(0.0f);

    const mpe::WorldStats& stats = world.getStats();
    require(stats.contacts == 2, "World independent islands initial contacts");
    require(stats.islands == 2, "World independent islands count");
    require(stats.activeIslands == 2, "World independent islands active count");
    require(stats.velocityIslandSolves == 2,
            "World solves independent velocity islands separately");
    require(stats.velocityIterations == 8,
            "World keeps velocity iteration stats as configured passes");
    require(stats.velocityContacts == 16,
            "World counts velocity contacts across independent islands");
    require(stats.postPositionContacts == 2,
            "World post-position contacts counted across islands");
    require(stats.postPositionIslandSolves == 2,
            "World post-position velocity pass solves islands separately");
    requireApprox(leftSphere->getVelocity().y, 0.0f,
                  "World independent left island velocity solved");
    requireApprox(rightSphere->getVelocity().y, 0.0f,
                  "World independent right island velocity solved");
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

void testWorldBroadphaseCacheStats() {
    mpe::World world;
    world.setGravity(mpe::Vec3());
    world.setPositionIterations(0);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    world.addBody(plane);
    world.addBody(sphere);

    world.step(0.0f);
    require(world.getStats().broadphaseNewPairs == 1, "World broadphase first step has new pair");
    require(world.getStats().broadphasePersistentPairs == 0,
            "World broadphase first step has no persistent pair");
    require(world.getStats().broadphaseMaxPairLifetime == 1,
            "World broadphase first step pair lifetime");

    world.step(0.0f);
    require(world.getStats().broadphaseNewPairs == 0, "World broadphase second step has no new pair");
    require(world.getStats().broadphasePersistentPairs == 1,
            "World broadphase second step has persistent pair");
    require(world.getStats().broadphaseMaxPairLifetime == 2,
            "World broadphase second step increments pair lifetime");
    requireApprox(world.getStats().broadphaseAveragePairLifetime,
                  2.0f,
                  "World broadphase average pair lifetime");

    const std::vector<mpe::BroadphasePairInfo>& pairInfos = world.getBroadphasePairsForDebug();
    require(pairInfos.size() == 1, "World exposes broadphase pair info");
    require(pairInfos.size() == 1 && pairInfos[0].lifetime == 2,
            "World exposes broadphase pair lifetime");
}

void testWorldPutsQuietIslandToSleep() {
    mpe::World world;
    mpe::WorldSettings settings;
    settings.gravity = mpe::Vec3();
    settings.positionIterations = 0;
    settings.sleepTimeThreshold = 0.05f;
    settings.sleepLinearVelocityThreshold = 0.1f;
    settings.sleepAngularVelocityThreshold = 0.1f;
    world.setSettings(settings);

    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 2.0f, 0.0f));
    world.addBody(sphere);

    for (int i = 0; i < 10; ++i) {
        world.step(0.01f);
    }

    require(sphere->isSleeping(), "World puts quiet island to sleep");
    require(world.getStats().sleepingBodies == 1, "WorldStats reports sleeping body");
    require(world.getStats().bodiesPutToSleep <= 1, "WorldStats sleep transition count is bounded");

    const float yBefore = sphere->getPosition().y;
    world.setGravity(mpe::Vec3(0.0f, -100.0f, 0.0f));
    world.step(0.1f);
    requireApprox(sphere->getPosition().y, yBefore, "Sleeping body skips gravity and integration");
}

void testWorldDoesNotSleepSlidingContactIsland() {
    mpe::World world;
    mpe::WorldSettings settings;
    settings.gravity = mpe::Vec3();
    settings.positionIterations = 0;
    settings.sleepTimeThreshold = 0.05f;
    settings.sleepLinearVelocityThreshold = 0.1f;
    settings.sleepAngularVelocityThreshold = 0.1f;
    world.setSettings(settings);

    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.49f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setMaterial(mpe::Material(0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
    plane->setMaterial(mpe::Material(0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
    sphere->setVelocity(mpe::Vec3(0.05f, 0.0f, 0.0f));
    world.addBody(sphere);
    world.addBody(plane);

    for (int i = 0; i < 10; ++i) {
        world.step(0.01f);
    }

    require(sphere->isAwake(), "World keeps sliding contact island awake");
    require(world.getStats().sleepingBodies == 0, "WorldStats reports no sleeping sliding body");
}

void testWorldWakesSleepingIslandOnAwakeContact() {
    mpe::World world;
    mpe::WorldSettings settings;
    settings.gravity = mpe::Vec3();
    settings.positionIterations = 0;
    settings.sleepTimeThreshold = 1.0f;
    world.setSettings(settings);

    auto sleepingSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.0f, 0.0f));
    auto movingSphere = makeSphere(0.5f, 1.0f, mpe::Vec3(-0.9f, 0.0f, 0.0f));
    sleepingSphere->sleep();
    movingSphere->setVelocity(mpe::Vec3(1.0f, 0.0f, 0.0f));

    world.addBody(sleepingSphere);
    world.addBody(movingSphere);

    world.step(0.005f);

    require(sleepingSphere->isAwake(), "Awake contact island wakes sleeping body");
    require(world.getStats().wokenBodies == 1, "WorldStats reports woken sleeping body");
}

void testWorldFindCachedImpulseForDebug() {
    mpe::World world;
    world.setGravity(mpe::Vec3());
    world.setPositionIterations(0);

    auto sphere = makeSphere(0.5f, 1.0f, mpe::Vec3(0.0f, 0.25f, 0.0f));
    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    sphere->setVelocity(mpe::Vec3(0.0f, -1.0f, 0.0f));

    mpe::Contact contact;
    require(mpe::detectContact(*sphere, *plane, contact), "World debug impulse contact detected");

    world.addBody(sphere);
    world.addBody(plane);
    world.step(0.0f);

    const mpe::ContactImpulse* impulse = world.findCachedImpulseForDebug(contact);
    require(impulse != nullptr, "World debug lookup finds cached impulse");
    require(impulse && impulse->normalImpulse > 0.0f, "World debug lookup exposes normal impulse");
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

void testRegressionSphereStackStability() {
    mpe::World world;
    world.setSettings(regressionSettings());

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    plane->setMaterial(regressionMaterial());
    auto bottomSphere = makeSphere(0.4f, 1.0f, mpe::Vec3(0.0f, 1.8f, 0.0f));
    auto middleSphere = makeSphere(0.4f, 1.0f, mpe::Vec3(0.0f, 2.75f, 0.0f));
    auto topSphere = makeSphere(0.4f, 1.0f, mpe::Vec3(0.0f, 3.7f, 0.0f));

    bottomSphere->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.03f));
    middleSphere->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.03f));
    topSphere->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.03f));

    world.addBody(plane);
    world.addBody(bottomSphere);
    world.addBody(middleSphere);
    world.addBody(topSphere);

    const StabilityMetrics metrics = runStabilityRegression(world, 1000, 0.005f, 500);

    require(metrics.maxPenetrationAfterWarmup < 0.035f,
            "Regression sphere stack max penetration stays bounded");
    require(metrics.finalMaxLinearSpeed < 0.05f,
            "Regression sphere stack final linear speed is quiet");
    require(metrics.finalSleepingBodies == countDynamicBodies(world.getBodies()),
            "Regression sphere stack all dynamic bodies sleep");
    require(metrics.finalContacts >= 3,
            "Regression sphere stack keeps support contacts");
}

void testRegressionBoxStackStability() {
    mpe::World world;
    world.setSettings(regressionSettings());

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto base = makeBox(mpe::Vec3(1.2f, 0.25f, 1.0f), 0.0f, mpe::Vec3(0.0f, 0.25f, 0.0f), true);
    auto lowerBox = makeBox(mpe::Vec3(0.45f, 0.35f, 0.45f), 1.0f, mpe::Vec3(0.0f, 1.7f, 0.0f));
    auto upperBox = makeBox(mpe::Vec3(0.45f, 0.35f, 0.45f), 1.0f, mpe::Vec3(0.0f, 2.55f, 0.0f));

    plane->setMaterial(regressionMaterial());
    base->setMaterial(regressionMaterial());
    lowerBox->setMaterial(regressionMaterial(0.0f, 0.85f, 0.6f, 0.02f));
    upperBox->setMaterial(regressionMaterial(0.0f, 0.85f, 0.6f, 0.02f));

    world.addBody(plane);
    world.addBody(base);
    world.addBody(lowerBox);
    world.addBody(upperBox);

    const StabilityMetrics metrics = runStabilityRegression(world, 900, 0.005f, 450);

    require(metrics.maxPenetrationAfterWarmup < 0.025f,
            "Regression box stack max penetration stays bounded");
    require(metrics.finalMaxLinearSpeed < 0.04f,
            "Regression box stack final linear speed is quiet");
    require(metrics.finalMaxAngularSpeed < 0.08f,
            "Regression box stack final angular speed is quiet");
    require(metrics.finalSleepingBodies == countDynamicBodies(world.getBodies()),
            "Regression box stack all dynamic bodies sleep");
    require(metrics.finalContacts >= 6,
            "Regression box stack keeps manifold support contacts");
}

void testRegressionCapsuleRestStability() {
    mpe::World world;
    world.setSettings(regressionSettings());

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto platform = makeBox(mpe::Vec3(1.4f, 0.25f, 1.0f), 0.0f, mpe::Vec3(0.0f, 0.25f, 0.0f), true);
    auto capsule = makeCapsule(0.25f, 0.7f, 1.0f, mpe::Vec3(0.0f, 1.6f, 0.0f));
    capsule->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.5f * kPi));

    plane->setMaterial(regressionMaterial());
    platform->setMaterial(regressionMaterial());
    capsule->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.04f));
    capsule->setAngularDamping(0.05f);

    world.addBody(plane);
    world.addBody(platform);
    world.addBody(capsule);

    const StabilityMetrics metrics = runStabilityRegression(world, 900, 0.005f, 450);

    require(metrics.maxPenetrationAfterWarmup < 0.03f,
            "Regression capsule rest max penetration stays bounded");
    require(metrics.finalMaxLinearSpeed < 0.05f,
            "Regression capsule rest final linear speed is quiet");
    require(metrics.finalMaxAngularSpeed < 0.1f,
            "Regression capsule rest final angular speed is quiet");
    require(metrics.finalSleepingBodies == countDynamicBodies(world.getBodies()),
            "Regression capsule rest dynamic body sleeps");
    require(metrics.finalContacts >= 2,
            "Regression capsule rest keeps multi-point support");
}

void testRegressionMixedShapesNoExplosion() {
    mpe::World world;
    mpe::WorldSettings settings = regressionSettings();
    settings.sleepTimeThreshold = 0.4f;
    world.setSettings(settings);

    auto plane = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto ramp = makeBox(mpe::Vec3(1.6f, 0.18f, 1.0f), 0.0f, mpe::Vec3(-0.6f, 0.85f, 0.0f), true);
    ramp->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), -0.25f));
    auto shelf = makeBox(mpe::Vec3(1.2f, 0.2f, 1.0f), 0.0f, mpe::Vec3(1.5f, 1.2f, 0.0f), true);
    auto sphere = makeSphere(0.32f, 1.0f, mpe::Vec3(-1.0f, 2.2f, 0.0f));
    auto box = makeBox(mpe::Vec3(0.32f, 0.32f, 0.32f), 1.0f, mpe::Vec3(0.25f, 2.4f, 0.0f));
    auto capsule = makeCapsule(0.22f, 0.55f, 1.0f, mpe::Vec3(1.25f, 2.6f, 0.0f));

    box->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.25f));
    capsule->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), 0.45f));
    sphere->setVelocity(mpe::Vec3(0.7f, 0.0f, 0.0f));
    box->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, 1.5f));
    capsule->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, -1.0f));

    plane->setMaterial(regressionMaterial());
    ramp->setMaterial(regressionMaterial());
    shelf->setMaterial(regressionMaterial());
    sphere->setMaterial(regressionMaterial(0.0f, 0.75f, 0.5f, 0.04f));
    box->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.03f));
    capsule->setMaterial(regressionMaterial(0.0f, 0.8f, 0.55f, 0.04f));

    world.addBody(plane);
    world.addBody(ramp);
    world.addBody(shelf);
    world.addBody(sphere);
    world.addBody(box);
    world.addBody(capsule);

    const StabilityMetrics metrics = runStabilityRegression(world, 800, 0.005f, 250);

    require(metrics.maxPenetrationAfterWarmup < 0.06f,
            "Regression mixed shapes max penetration stays bounded");
    require(metrics.finalMaxLinearSpeed < 3.0f,
            "Regression mixed shapes final linear speed does not explode");
    require(metrics.finalMaxAngularSpeed < 8.0f,
            "Regression mixed shapes final angular speed does not explode");
    require(metrics.finalContacts > 0,
            "Regression mixed shapes still has contacts after simulation");
}

} // namespace

int main() {
    testVec3();
    testQuatRotateVector();
    testMat3();
    testAABBOverlap();
    testComputeAABB();
    testRigidBodyIdsAreUniqueAndMonotonic();
    testContactIdUsesBodyIdsAndFeatures();
    testRigidBodyCollisionFiltering();
    testBroadphasePairs();
    testBroadphaseCollisionFiltering();
    testBroadphasePlaneCollisionFiltering();
    testBroadphaseCachePairLifetime();
    testBroadphaseCacheProxyOrder();
    testIslandBuilderConnectsDynamicBodies();
    testSphereSphereContact();
    testSpherePlaneContact();
    testSphereBoxContact();
    testSphereCapsuleContact();
    testCapsulePlaneContact();
    testCapsulePlaneManifold();
    testCapsuleBoxContact();
    testCapsuleBoxManifold();
    testCapsuleBoxSideFaceClipping();
    testCapsuleBoxSideEdgeManifold();
    testCapsuleBoxCornerFeatureStability();
    testCapsuleBoxInteriorAxisContact();
    testCapsuleCapsuleContact();
    testCapsuleCapsuleManifold();
    testSphereBoxTopologicalFeatures();
    testSphereBoxFeatureWarmStartingCache();
    testSphereRotatedBoxContact();
    testBoxPlaneContact();
    testBoxPlaneManifold();
    testRotatedBoxPlaneContact();
    testBoxBoxContact();
    testRotatedBoxBoxContact();
    testBoxBoxManifold();
    testClippedBoxBoxFaceFeatures();
    testBoxBoxFaceFeatureWarmStartingCache();
    testRotatedBoxBoxManifold();
    testContactReductionKeepsBoxBoxManifoldBounded();
    testEdgeEdgeBoxBoxManifold();
    testSeparatedRotatedBoxBoxContact();
    testMaterialAffectsPenaltyForce();
    testMaterialRollingFriction();
    testRigidBodyInertia();
    testWorldInverseInertia();
    testAngularIntegration();
    testAngularIntegrationUsesWorldInertia();
    testSplitSemiImplicitIntegration();
    testRigidBodyDampingSettings();
    testRigidBodySleepingState();
    testDampingIntegration();
    testImpulseSolverUsesRestitution();
    testImpulseSolverUsesFriction();
    testImpulseSolverUsesStaticFriction();
    testImpulseSolverUsesDynamicFrictionWhenStaticLimitFails();
    testImpulseSolverUsesContactPointForAngularVelocity();
    testImpulseSolverUsesRollingFriction();
    testImpulseSolverIterationStats();
    testImpulseSolverUsesTwoPointNormalBlock();
    testImpulseSolverUsesTwoPointFrictionBlock();
    testImpulseSolverStableContactOrdering();
    testImpulseSolverWarmStartingCache();
    testImpulseCacheDebugLookupDoesNotMarkUsed();
    testPositionSolverMovesDynamicBodyOutOfStaticBody();
    testPositionSolverSeparatesDynamicBodiesByInverseMass();
    testSplitImpulseCorrectsPositionWithoutChangingVelocity();
    testWorldSettingsDefaults();
    testWorldSetSettings();
    testWorldPositionSolverSettings();
    testWorldPositionSolverSettingsAffectCorrection();
    testWorldPenaltyForcesAreOptional();
    testWorldStats();
    testWorldCollisionFilteringPreventsContacts();
    testWorldSolvesIndependentContactIslandsSeparately();
    testWorldWarmStartingStats();
    testWorldBroadphaseCacheStats();
    testWorldPutsQuietIslandToSleep();
    testWorldDoesNotSleepSlidingContactIsland();
    testWorldWakesSleepingIslandOnAwakeContact();
    testWorldFindCachedImpulseForDebug();
    testWorldSphereRestsOnPlane();
    testWorldBoxRestsOnBox();
    testRegressionSphereStackStability();
    testRegressionBoxStackStability();
    testRegressionCapsuleRestStability();
    testRegressionMixedShapesNoExplosion();

    if (g_failures != 0) {
        std::cerr << g_failures << " test assertion(s) failed\n";
        return 1;
    }

    std::cout << "All tests passed\n";
    return 0;
}
