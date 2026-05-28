#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "mpe/Collision/AABB.h"
#include "mpe/Collision/Broadphase.h"
#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Core/Contact.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Quat.h"
#include "mpe/Math/Vec3.h"
#include "mpe/Solver/ImpulseSolver.h"

namespace {

struct Demo {
    mpe::World world;
    std::vector<std::shared_ptr<mpe::RigidBody>> dynamicSpheres;
    std::vector<std::shared_ptr<mpe::RigidBody>> dynamicCapsules;
    std::vector<std::shared_ptr<mpe::RigidBody>> dynamicBoxes;
    std::vector<std::shared_ptr<mpe::RigidBody>> staticBoxes;
    float simulationTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 80.0f;
    float groundScreenY = 0.0f;
    float originScreenX = 0.0f;
    float depthSkewX = 0.48f;
    float depthSkewY = 0.30f;
    bool oblique = true;
};

enum class SceneId {
    Mixed = 0,
    SphereSphere,
    SphereBox,
    BoxPlane,
    BoxBoxFace,
    BoxBoxEdge,
    Capsules,
    CapsuleTorque
};

constexpr int kSceneCount = 8;

Demo g_demo;
LARGE_INTEGER g_frequency{};
LARGE_INTEGER g_lastCounter{};
float g_accumulator = 0.0f;
bool g_paused = false;
bool g_showDebugOverlay = true;
bool g_showVelocities = false;
bool g_showContactLabels = true;
bool g_sleepingEnabled = true;
bool g_useObliqueView = false;
float g_frictionScale = 1.0f;
float g_restitutionScale = 1.0f;
SceneId g_sceneId = SceneId::Mixed;

constexpr float kFrictionScaleStep = 0.10f;
constexpr float kMinFrictionScale = 0.0f;
constexpr float kMaxFrictionScale = 3.0f;
constexpr float kRestitutionScaleStep = 0.25f;
constexpr float kMinRestitutionScale = 0.0f;
constexpr float kMaxRestitutionScale = 5.0f;
constexpr float kPenetrationWarningDepth = 0.02f;

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

mpe::Material tunedMaterial(float stiffness,
                            float damping,
                            float restitution,
                            float friction,
                            float rollingFriction) {
    return mpe::Material(
        stiffness,
        damping,
        clampFloat(restitution * g_restitutionScale, 0.0f, 1.0f),
        std::max(0.0f, friction * g_frictionScale),
        std::max(0.0f, friction * 0.75f * g_frictionScale),
        std::max(0.0f, rollingFriction * g_frictionScale));
}

HBRUSH makeBrush(COLORREF color) {
    return CreateSolidBrush(color);
}

HPEN makePen(COLORREF color, int width = 1) {
    return CreatePen(PS_SOLID, width, color);
}

COLORREF adjustColor(COLORREF color, int delta) {
    const int red = std::max(0, std::min(255, static_cast<int>(GetRValue(color)) + delta));
    const int green = std::max(0, std::min(255, static_cast<int>(GetGValue(color)) + delta));
    const int blue = std::max(0, std::min(255, static_cast<int>(GetBValue(color)) + delta));
    return RGB(red, green, blue);
}

void fillPolygon(HDC backDc,
                 POINT* points,
                 int count,
                 COLORREF fillColor,
                 COLORREF outlineColor,
                 int outlineWidth = 1) {
    HBRUSH brush = makeBrush(fillColor);
    HPEN pen = makePen(outlineColor, outlineWidth);
    HGDIOBJ oldBrush = SelectObject(backDc, brush);
    HGDIOBJ oldPen = SelectObject(backDc, pen);
    Polygon(backDc, points, count);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(pen);
    DeleteObject(brush);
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
                                        const mpe::Vec3& velocity,
                                        bool isStatic,
                                        float angleRadians) {
    auto body = std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::BoxShape>(halfExtents),
        mass,
        position,
        velocity,
        isStatic);
    body->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), angleRadians));
    return body;
}

std::shared_ptr<mpe::RigidBody> makeSphere(float radius,
                                           float mass,
                                           const mpe::Vec3& position,
                                           const mpe::Vec3& velocity) {
    return std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::SphereShape>(radius),
        mass,
        position,
        velocity);
}

std::shared_ptr<mpe::RigidBody> makeCapsule(float radius,
                                            float halfHeight,
                                            float mass,
                                            const mpe::Vec3& position,
                                            const mpe::Vec3& velocity,
                                            float angleRadians) {
    auto body = std::make_shared<mpe::RigidBody>(
        std::make_shared<mpe::CapsuleShape>(radius, halfHeight),
        mass,
        position,
        velocity);
    body->setOrientation(
        mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), angleRadians));
    return body;
}

mpe::WorldSettings makeDebugSettings() {
    mpe::WorldSettings settings;
    settings.velocityIterations = 16;
    settings.positionIterations = 12;
    settings.positionCorrectionPercent = 0.95f;
    settings.positionPenetrationSlop = 0.0005f;
    settings.warmStartScale = 0.85f;
    settings.sleepingEnabled = g_sleepingEnabled;
    return settings;
}

void addGround(Demo& demo) {
    auto ground = makePlane(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    ground->setMaterial(tunedMaterial(14000.0f, 95.0f, 0.05f, 0.7f, 0.03f));
    demo.world.addBody(ground);
}

void addStaticBox(Demo& demo,
                  const mpe::Vec3& halfExtents,
                  const mpe::Vec3& position,
                  float angleRadians) {
    auto box = makeBox(halfExtents, 0.0f, position, mpe::Vec3(), true, angleRadians);
    box->setMaterial(tunedMaterial(14000.0f, 95.0f, 0.05f, 0.7f, 0.03f));
    demo.world.addBody(box);
    demo.staticBoxes.push_back(box);
}

void addDynamicSphere(Demo& demo,
                      float radius,
                      float mass,
                      const mpe::Vec3& position,
                      const mpe::Vec3& velocity) {
    auto sphere = makeSphere(radius, mass, position, velocity);
    sphere->setMaterial(tunedMaterial(10000.0f, 80.0f, 0.18f, 0.55f, 0.04f));
    sphere->setLinearDamping(0.02f);
    sphere->setAngularDamping(0.02f);
    demo.world.addBody(sphere);
    demo.dynamicSpheres.push_back(sphere);
}

void addDynamicCapsule(Demo& demo,
                       float radius,
                       float halfHeight,
                       float mass,
                       const mpe::Vec3& position,
                       const mpe::Vec3& velocity,
                       float angleRadians,
                       const mpe::Vec3& angularVelocity) {
    auto capsule = makeCapsule(radius, halfHeight, mass, position, velocity, angleRadians);
    capsule->setAngularVelocity(angularVelocity);
    capsule->setMaterial(tunedMaterial(10500.0f, 82.0f, 0.10f, 0.58f, 0.035f));
    capsule->setLinearDamping(0.018f);
    capsule->setAngularDamping(0.018f);
    demo.world.addBody(capsule);
    demo.dynamicCapsules.push_back(capsule);
}

void addDynamicBox(Demo& demo,
                   const mpe::Vec3& halfExtents,
                   float mass,
                   const mpe::Vec3& position,
                   const mpe::Vec3& velocity,
                   float angleRadians,
                                   const mpe::Vec3& angularVelocity) {
    auto box = makeBox(halfExtents, mass, position, velocity, false, angleRadians);
    box->setAngularVelocity(angularVelocity);
    box->setMaterial(tunedMaterial(11000.0f, 85.0f, 0.08f, 0.62f, 0.03f));
    box->setLinearDamping(0.015f);
    box->setAngularDamping(0.015f);
    demo.world.addBody(box);
    demo.dynamicBoxes.push_back(box);
}

Demo createMixedScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());

    addGround(demo);

    addStaticBox(demo, mpe::Vec3(1.25f, 0.16f, 0.65f), mpe::Vec3(-3.05f, 1.10f, 0.0f), -0.24f);
    addStaticBox(demo, mpe::Vec3(1.05f, 0.18f, 0.65f), mpe::Vec3(-0.15f, 1.18f, 0.0f), 0.0f);
    addStaticBox(demo, mpe::Vec3(1.0f, 0.18f, 0.65f), mpe::Vec3(2.75f, 0.84f, 0.0f), 0.08f);
    addStaticBox(demo, mpe::Vec3(0.24f, 0.70f, 0.65f), mpe::Vec3(-4.55f, 0.70f, 0.0f), 0.0f);
    addStaticBox(demo, mpe::Vec3(0.24f, 0.76f, 0.65f), mpe::Vec3(4.35f, 0.76f, 0.0f), 0.0f);

    addDynamicSphere(demo, 0.34f, 0.8f, mpe::Vec3(-3.85f, 4.25f, 0.0f), mpe::Vec3(0.35f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.42f, 1.1f, mpe::Vec3(-0.55f, 5.05f, 0.0f), mpe::Vec3(0.12f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.32f, 0.75f, mpe::Vec3(2.45f, 4.45f, 0.0f), mpe::Vec3(-0.18f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.38f, 0.95f, mpe::Vec3(3.35f, 5.85f, 0.0f), mpe::Vec3(-0.25f, 0.0f, 0.0f));

    addDynamicBox(demo,
                  mpe::Vec3(0.38f, 0.38f, 0.55f),
                  1.2f,
                  mpe::Vec3(-2.65f, 5.25f, 0.0f),
                  mpe::Vec3(0.15f, 0.0f, 0.0f),
                  0.18f,
                  mpe::Vec3(0.0f, 0.0f, -0.35f));
    addDynamicBox(demo,
                  mpe::Vec3(0.56f, 0.26f, 0.55f),
                  1.4f,
                  mpe::Vec3(0.35f, 6.15f, 0.0f),
                  mpe::Vec3(-0.12f, 0.0f, 0.0f),
                  -0.24f,
                  mpe::Vec3(0.0f, 0.0f, 0.28f));
    addDynamicBox(demo,
                  mpe::Vec3(0.34f, 0.50f, 0.55f),
                  1.0f,
                  mpe::Vec3(1.85f, 5.55f, 0.0f),
                  mpe::Vec3(0.18f, 0.0f, 0.0f),
                  0.12f,
                  mpe::Vec3(0.0f, 0.0f, 0.20f));
    addDynamicBox(demo,
                  mpe::Vec3(0.60f, 0.20f, 0.55f),
                  1.3f,
                  mpe::Vec3(3.55f, 6.95f, 0.0f),
                  mpe::Vec3(-0.25f, 0.0f, 0.0f),
                  0.32f,
                  mpe::Vec3(0.0f, 0.0f, -0.26f));

    return demo;
}

Demo createSphereSphereScene() {
    Demo demo;

    mpe::WorldSettings settings = makeDebugSettings();
    settings.gravity = mpe::Vec3();
    demo.world.setSettings(settings);

    addDynamicSphere(demo, 0.55f, 1.0f, mpe::Vec3(-1.35f, 2.75f, 0.0f), mpe::Vec3(2.2f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.55f, 1.0f, mpe::Vec3(1.35f, 2.75f, 0.0f), mpe::Vec3(-2.2f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.38f, 0.7f, mpe::Vec3(0.0f, 4.0f, 0.0f), mpe::Vec3(0.0f, -0.9f, 0.0f));

    return demo;
}

Demo createSphereBoxScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());
    addGround(demo);
    addStaticBox(demo, mpe::Vec3(1.1f, 0.28f, 0.65f), mpe::Vec3(0.0f, 1.0f, 0.0f), 0.30f);
    addDynamicSphere(demo, 0.45f, 1.0f, mpe::Vec3(-0.65f, 4.7f, 0.0f), mpe::Vec3(0.55f, 0.0f, 0.0f));
    addDynamicSphere(demo, 0.35f, 0.8f, mpe::Vec3(1.35f, 3.9f, 0.0f), mpe::Vec3(-0.35f, 0.0f, 0.0f));
    return demo;
}

Demo createBoxPlaneScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());
    addGround(demo);
    addDynamicBox(demo,
                  mpe::Vec3(0.75f, 0.30f, 0.55f),
                  1.2f,
                  mpe::Vec3(-0.85f, 4.6f, 0.0f),
                  mpe::Vec3(0.45f, 0.0f, 0.0f),
                  0.45f,
                  mpe::Vec3(0.0f, 0.0f, -0.75f));
    addDynamicBox(demo,
                  mpe::Vec3(0.42f, 0.42f, 0.55f),
                  1.0f,
                  mpe::Vec3(1.1f, 5.9f, 0.0f),
                  mpe::Vec3(-0.20f, 0.0f, 0.0f),
                  -0.20f,
                  mpe::Vec3(0.0f, 0.0f, 0.35f));
    return demo;
}

Demo createBoxBoxFaceScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());
    addGround(demo);
    addStaticBox(demo, mpe::Vec3(1.45f, 0.32f, 0.65f), mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    addDynamicBox(demo,
                  mpe::Vec3(0.52f, 0.52f, 0.55f),
                  1.0f,
                  mpe::Vec3(-0.25f, 4.6f, 0.0f),
                  mpe::Vec3(0.12f, 0.0f, 0.0f),
                  0.05f,
                  mpe::Vec3(0.0f, 0.0f, 0.12f));
    addDynamicBox(demo,
                  mpe::Vec3(0.62f, 0.26f, 0.55f),
                  1.0f,
                  mpe::Vec3(0.65f, 5.8f, 0.0f),
                  mpe::Vec3(-0.10f, 0.0f, 0.0f),
                  0.10f,
                  mpe::Vec3(0.0f, 0.0f, -0.08f));
    return demo;
}

Demo createBoxBoxEdgeScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());
    addGround(demo);
    addStaticBox(demo, mpe::Vec3(1.8f, 0.18f, 0.65f), mpe::Vec3(0.0f, 0.9f, 0.0f), -0.34f);
    addDynamicBox(demo,
                  mpe::Vec3(0.20f, 1.05f, 0.55f),
                  1.0f,
                  mpe::Vec3(-0.4f, 4.35f, 0.0f),
                  mpe::Vec3(0.45f, 0.0f, 0.0f),
                  0.82f,
                  mpe::Vec3(0.0f, 0.0f, -0.55f));
    addDynamicBox(demo,
                  mpe::Vec3(1.0f, 0.20f, 0.55f),
                  1.0f,
                  mpe::Vec3(1.2f, 5.15f, 0.0f),
                  mpe::Vec3(-0.35f, 0.0f, 0.0f),
                  -0.78f,
                  mpe::Vec3(0.0f, 0.0f, 0.45f));
    return demo;
}

Demo createCapsuleScene() {
    Demo demo;

    demo.world.setSettings(makeDebugSettings());
    addGround(demo);
    addStaticBox(demo, mpe::Vec3(1.55f, 0.18f, 0.65f), mpe::Vec3(-2.2f, 0.88f, 0.0f), -0.25f);
    addStaticBox(demo, mpe::Vec3(1.25f, 0.20f, 0.65f), mpe::Vec3(1.25f, 1.15f, 0.0f), 0.18f);
    addStaticBox(demo, mpe::Vec3(0.24f, 0.76f, 0.65f), mpe::Vec3(3.75f, 0.76f, 0.0f), 0.0f);

    addDynamicCapsule(demo,
                      0.24f,
                      0.78f,
                      1.2f,
                      mpe::Vec3(-2.55f, 4.8f, 0.0f),
                      mpe::Vec3(0.50f, 0.0f, 0.0f),
                      0.95f,
                      mpe::Vec3(0.0f, 0.0f, -0.45f));
    addDynamicCapsule(demo,
                      0.22f,
                      0.64f,
                      1.0f,
                      mpe::Vec3(0.15f, 5.45f, 0.0f),
                      mpe::Vec3(0.10f, 0.0f, 0.0f),
                      1.55f,
                      mpe::Vec3(0.0f, 0.0f, 0.22f));
    addDynamicCapsule(demo,
                      0.28f,
                      0.58f,
                      1.1f,
                      mpe::Vec3(1.55f, 6.15f, 0.0f),
                      mpe::Vec3(-0.18f, 0.0f, 0.0f),
                      -0.05f,
                      mpe::Vec3(0.0f, 0.0f, -0.18f));

    addDynamicSphere(demo, 0.34f, 0.8f, mpe::Vec3(-0.85f, 4.35f, 0.0f), mpe::Vec3(0.45f, 0.0f, 0.0f));
    addDynamicBox(demo,
                  mpe::Vec3(0.42f, 0.32f, 0.55f),
                  1.0f,
                  mpe::Vec3(2.75f, 4.85f, 0.0f),
                  mpe::Vec3(-0.45f, 0.0f, 0.0f),
                  0.35f,
                  mpe::Vec3(0.0f, 0.0f, -0.35f));

    return demo;
}

Demo createCapsuleTorqueScene() {
    Demo demo;

    mpe::WorldSettings settings = makeDebugSettings();
    settings.velocityIterations = 20;
    settings.positionIterations = 14;
    settings.warmStartScale = 0.9f;
    demo.world.setSettings(settings);

    addGround(demo);

    addStaticBox(demo, mpe::Vec3(1.45f, 0.16f, 0.65f), mpe::Vec3(-2.25f, 1.0f, 0.0f), -0.34f);
    addStaticBox(demo, mpe::Vec3(0.18f, 0.82f, 0.65f), mpe::Vec3(-0.25f, 0.82f, 0.0f), 0.0f);
    addStaticBox(demo, mpe::Vec3(1.25f, 0.18f, 0.65f), mpe::Vec3(1.75f, 0.95f, 0.0f), 0.28f);
    addStaticBox(demo, mpe::Vec3(0.20f, 0.70f, 0.65f), mpe::Vec3(3.75f, 0.70f, 0.0f), 0.0f);

    addDynamicCapsule(demo,
                      0.22f,
                      1.10f,
                      0.9f,
                      mpe::Vec3(-3.55f, 4.15f, 0.0f),
                      mpe::Vec3(1.45f, 0.0f, 0.0f),
                      0.80f,
                      mpe::Vec3(0.0f, 0.0f, -0.10f));
    addDynamicCapsule(demo,
                      0.24f,
                      0.82f,
                      1.0f,
                      mpe::Vec3(0.65f, 5.4f, 0.0f),
                      mpe::Vec3(-0.65f, 0.0f, 0.0f),
                      -0.75f,
                      mpe::Vec3(0.0f, 0.0f, 0.85f));
    addDynamicCapsule(demo,
                      0.18f,
                      0.72f,
                      0.7f,
                      mpe::Vec3(2.45f, 4.9f, 0.0f),
                      mpe::Vec3(-1.0f, 0.0f, 0.0f),
                      1.25f,
                      mpe::Vec3(0.0f, 0.0f, -1.1f));

    addDynamicSphere(demo,
                     0.30f,
                     0.7f,
                     mpe::Vec3(-1.05f, 3.65f, 0.0f),
                     mpe::Vec3(0.65f, 0.0f, 0.0f));

    return demo;
}

const char* sceneName(SceneId sceneId) {
    switch (sceneId) {
    case SceneId::Mixed:
        return "Mixed";
    case SceneId::SphereSphere:
        return "Sphere-Sphere";
    case SceneId::SphereBox:
        return "Sphere-Box";
    case SceneId::BoxPlane:
        return "Box-Plane";
    case SceneId::BoxBoxFace:
        return "Box-Box Face";
    case SceneId::BoxBoxEdge:
        return "Box-Box Edge";
    case SceneId::Capsules:
        return "Capsules";
    case SceneId::CapsuleTorque:
        return "Capsule Torque";
    default:
        return "Unknown";
    }
}

Demo createDemo() {
    switch (g_sceneId) {
    case SceneId::SphereSphere:
        return createSphereSphereScene();
    case SceneId::SphereBox:
        return createSphereBoxScene();
    case SceneId::BoxPlane:
        return createBoxPlaneScene();
    case SceneId::BoxBoxFace:
        return createBoxBoxFaceScene();
    case SceneId::BoxBoxEdge:
        return createBoxBoxEdgeScene();
    case SceneId::Capsules:
        return createCapsuleScene();
    case SceneId::CapsuleTorque:
        return createCapsuleTorqueScene();
    case SceneId::Mixed:
    default:
        return createMixedScene();
    }
}

void resetDemo() {
    g_demo = createDemo();
    g_accumulator = 0.0f;
    QueryPerformanceCounter(&g_lastCounter);
}

void adjustFrictionScale(float delta) {
    g_frictionScale = clampFloat(
        g_frictionScale + delta,
        kMinFrictionScale,
        kMaxFrictionScale);
    resetDemo();
}

void adjustRestitutionScale(float delta) {
    g_restitutionScale = clampFloat(
        g_restitutionScale + delta,
        kMinRestitutionScale,
        kMaxRestitutionScale);
    resetDemo();
}

void resetMaterialTuning() {
    g_frictionScale = 1.0f;
    g_restitutionScale = 1.0f;
    resetDemo();
}

void selectScene(SceneId sceneId) {
    g_sceneId = sceneId;
    resetDemo();
}

void advanceScene(int delta) {
    const int current = static_cast<int>(g_sceneId);
    const int next = (current + delta + kSceneCount) % kSceneCount;
    selectScene(static_cast<SceneId>(next));
}

void wakeDemoBodies() {
    for (const auto& body : g_demo.dynamicSpheres) {
        if (body) {
            body->wakeUp();
        }
    }

    for (const auto& body : g_demo.dynamicCapsules) {
        if (body) {
            body->wakeUp();
        }
    }

    for (const auto& body : g_demo.dynamicBoxes) {
        if (body) {
            body->wakeUp();
        }
    }
}

void setSleepingEnabled(bool enabled) {
    g_sleepingEnabled = enabled;
    mpe::WorldSettings settings = g_demo.world.getSettings();
    settings.sleepingEnabled = enabled;
    g_demo.world.setSettings(settings);
    wakeDemoBodies();
}

View makeView(const RECT& clientRect) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    View view;
    view.pixelsPerMeter = std::max(52.0f, static_cast<float>(height - 145) / 7.4f);
    view.groundScreenY = static_cast<float>(height - 74);
    view.originScreenX = static_cast<float>(width) * 0.5f;
    view.oblique = g_useObliqueView;
    return view;
}

POINT worldToScreen(const mpe::Vec3& position, const View& view) {
    const float projectedX =
        position.x + (view.oblique ? position.z * view.depthSkewX : 0.0f);
    const float projectedY =
        position.y + (view.oblique ? position.z * view.depthSkewY : 0.0f);

    POINT point{};
    point.x = static_cast<LONG>(view.originScreenX + projectedX * view.pixelsPerMeter);
    point.y = static_cast<LONG>(view.groundScreenY - projectedY * view.pixelsPerMeter);
    return point;
}

void stepSimulation(float frameTime) {
    if (g_paused) {
        return;
    }

    constexpr float physicsDt = 0.001f;
    constexpr int maxStepsPerFrame = 45;

    g_accumulator += std::min(frameTime, 0.05f);

    int steps = 0;
    while (g_accumulator >= physicsDt && steps < maxStepsPerFrame) {
        g_demo.world.step(physicsDt);
        g_demo.simulationTime += physicsDt;
        g_accumulator -= physicsDt;
        ++steps;
    }

    if (steps == maxStepsPerFrame) {
        g_accumulator = 0.0f;
    }
}

void updateSimulation() {
    LARGE_INTEGER now{};
    QueryPerformanceCounter(&now);

    const float frameTime = static_cast<float>(now.QuadPart - g_lastCounter.QuadPart) /
        static_cast<float>(g_frequency.QuadPart);
    g_lastCounter = now;

    stepSimulation(frameTime);
}

std::vector<mpe::Contact> collectDebugContacts(std::vector<mpe::BodyPair>& outPairs) {
    const mpe::Broadphase broadphase;
    outPairs = broadphase.computePairs(g_demo.world.getBodies());

    std::vector<mpe::Contact> contacts;
    for (const mpe::BodyPair& pair : outPairs) {
        mpe::detectContacts(*pair.bodyA, *pair.bodyB, contacts);
    }

    return contacts;
}

void drawVector(HDC backDc,
                const POINT& start,
                const POINT& end,
                COLORREF color,
                int width) {
    HPEN pen = makePen(color, width);
    HGDIOBJ oldPen = SelectObject(backDc, pen);
    MoveToEx(backDc, start.x, start.y, nullptr);
    LineTo(backDc, end.x, end.y);
    SelectObject(backDc, oldPen);
    DeleteObject(pen);
}

void drawArrow(HDC backDc,
               const POINT& start,
               const POINT& end,
               COLORREF color,
               int width) {
    drawVector(backDc, start, end, color, width);

    const float dx = static_cast<float>(end.x - start.x);
    const float dy = static_cast<float>(end.y - start.y);
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 8.0f) {
        return;
    }

    const float unitX = dx / length;
    const float unitY = dy / length;
    const float sideX = -unitY;
    const float sideY = unitX;
    constexpr float arrowLength = 12.0f;
    constexpr float arrowWidth = 5.0f;

    const POINT left{
        static_cast<LONG>(static_cast<float>(end.x) - unitX * arrowLength + sideX * arrowWidth),
        static_cast<LONG>(static_cast<float>(end.y) - unitY * arrowLength + sideY * arrowWidth)
    };
    const POINT right{
        static_cast<LONG>(static_cast<float>(end.x) - unitX * arrowLength - sideX * arrowWidth),
        static_cast<LONG>(static_cast<float>(end.y) - unitY * arrowLength - sideY * arrowWidth)
    };

    drawVector(backDc, end, left, color, width);
    drawVector(backDc, end, right, color, width);
}

void drawGridAndGround(HDC backDc, const RECT& clientRect, const View& view) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    HPEN gridPen = makePen(RGB(190, 200, 204));
    HGDIOBJ oldPen = SelectObject(backDc, gridPen);
    for (int i = 0; i <= 8; ++i) {
        const int y = static_cast<int>(view.groundScreenY - static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, 0, y, nullptr);
        LineTo(backDc, width, y);
    }

    for (int i = -5; i <= 5; ++i) {
        const int x = static_cast<int>(view.originScreenX + static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, x, 112, nullptr);
        LineTo(backDc, x, height);
    }

    if (view.oblique) {
        HPEN depthGridPen = makePen(RGB(202, 211, 214));
        SelectObject(backDc, depthGridPen);
        for (int i = -5; i <= 5; ++i) {
            const mpe::Vec3 nearPoint(static_cast<float>(i), 0.0f, -1.25f);
            const mpe::Vec3 farPoint(static_cast<float>(i), 0.0f, 1.25f);
            const POINT nearScreen = worldToScreen(nearPoint, view);
            const POINT farScreen = worldToScreen(farPoint, view);
            MoveToEx(backDc, nearScreen.x, nearScreen.y, nullptr);
            LineTo(backDc, farScreen.x, farScreen.y);
        }
        SelectObject(backDc, gridPen);
        DeleteObject(depthGridPen);
    }

    SelectObject(backDc, oldPen);
    DeleteObject(gridPen);

    const POINT frontGround = worldToScreen(mpe::Vec3(0.0f, 0.0f, view.oblique ? -1.25f : 0.0f), view);
    RECT groundRect{0, static_cast<LONG>(frontGround.y), static_cast<LONG>(width), static_cast<LONG>(height)};
    HBRUSH groundBrush = makeBrush(RGB(92, 132, 94));
    FillRect(backDc, &groundRect, groundBrush);
    DeleteObject(groundBrush);

    if (view.oblique) {
        const float xMin = -view.originScreenX / view.pixelsPerMeter - 2.0f;
        const float xMax =
            (static_cast<float>(width) - view.originScreenX) / view.pixelsPerMeter + 2.0f;
        POINT groundTop[4] = {
            worldToScreen(mpe::Vec3(xMin, 0.0f, -1.25f), view),
            worldToScreen(mpe::Vec3(xMax, 0.0f, -1.25f), view),
            worldToScreen(mpe::Vec3(xMax, 0.0f, 1.25f), view),
            worldToScreen(mpe::Vec3(xMin, 0.0f, 1.25f), view)
        };
        fillPolygon(backDc, groundTop, 4, RGB(108, 151, 103), RGB(58, 96, 65), 1);
    }

    HPEN groundPen = makePen(RGB(35, 68, 48), 4);
    oldPen = SelectObject(backDc, groundPen);
    MoveToEx(backDc, 0, static_cast<int>(frontGround.y), nullptr);
    LineTo(backDc, width, static_cast<int>(frontGround.y));
    SelectObject(backDc, oldPen);
    DeleteObject(groundPen);
}

void drawBox(HDC backDc,
             const std::shared_ptr<mpe::RigidBody>& body,
             const View& view,
             COLORREF fillColor,
             COLORREF outlineColor,
             bool drawAxes) {
    const auto boxShape = std::static_pointer_cast<mpe::BoxShape>(body->getShape());
    const mpe::Vec3 center = body->getPosition();
    const mpe::Vec3 half = boxShape->halfExtents;

    if (view.oblique) {
        const std::array<mpe::Vec3, 4> localShadowCorners = {
            mpe::Vec3(-half.x, -half.y, 0.0f),
            mpe::Vec3(half.x, -half.y, 0.0f),
            mpe::Vec3(half.x, half.y, 0.0f),
            mpe::Vec3(-half.x, half.y, 0.0f)
        };

        const POINT centerScreen = worldToScreen(center, view);
        const POINT depthScreen =
            worldToScreen(center + body->getOrientation().rotate(mpe::Vec3(0.0f, 0.0f, half.z * 0.18f)), view);
        const LONG depthDx = depthScreen.x - centerScreen.x;
        const LONG depthDy = depthScreen.y - centerScreen.y;

        POINT shadowCorners[4]{};
        for (int i = 0; i < 4; ++i) {
            const POINT base =
                worldToScreen(center + body->getOrientation().rotate(localShadowCorners[i]), view);
            shadowCorners[i] = {base.x + depthDx, base.y + depthDy};
        }

        fillPolygon(
            backDc,
            shadowCorners,
            4,
            adjustColor(fillColor, -42),
            adjustColor(outlineColor, -24),
            1);
    }

    const std::array<mpe::Vec3, 4> localCorners = {
        mpe::Vec3(-half.x, -half.y, 0.0f),
        mpe::Vec3(half.x, -half.y, 0.0f),
        mpe::Vec3(half.x, half.y, 0.0f),
        mpe::Vec3(-half.x, half.y, 0.0f)
    };

    POINT corners[4]{};
    for (int i = 0; i < 4; ++i) {
        corners[i] = worldToScreen(center + body->getOrientation().rotate(localCorners[i]), view);
    }

    HBRUSH boxBrush = makeBrush(fillColor);
    HPEN boxPen = makePen(outlineColor, 2);
    HGDIOBJ oldBrush = SelectObject(backDc, boxBrush);
    HGDIOBJ oldPen = SelectObject(backDc, boxPen);
    Polygon(backDc, corners, 4);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(boxPen);
    DeleteObject(boxBrush);

    if (drawAxes) {
        const POINT screenCenter = worldToScreen(center, view);
        const POINT localX =
            worldToScreen(center + body->getOrientation().rotate(mpe::Vec3(half.x, 0.0f, 0.0f)), view);
        const POINT localY =
            worldToScreen(center + body->getOrientation().rotate(mpe::Vec3(0.0f, half.y, 0.0f)), view);
        drawVector(backDc, screenCenter, localX, RGB(155, 50, 48), 3);
        drawVector(backDc, screenCenter, localY, RGB(42, 82, 155), 3);
        if (view.oblique) {
            const POINT localZ =
                worldToScreen(center + body->getOrientation().rotate(mpe::Vec3(0.0f, 0.0f, half.z)), view);
            drawVector(backDc, screenCenter, localZ, RGB(35, 125, 75), 3);
        }
    }
}

void drawSphere(HDC backDc,
                const std::shared_ptr<mpe::RigidBody>& body,
                const View& view,
                COLORREF fillColor,
                COLORREF outlineColor) {
    const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(body->getShape());
    const float radiusMeters = sphereShape->radius;
    const int radius = static_cast<int>(radiusMeters * view.pixelsPerMeter);

    if (view.oblique) {
        const mpe::Vec3 centerWorld = body->getPosition();
        const POINT center = worldToScreen(centerWorld, view);

        const int shadowWidth = std::max(2, static_cast<int>(static_cast<float>(radius) * 0.82f));
        const int shadowHeight = std::max(1, static_cast<int>(static_cast<float>(radius) * 0.18f));
        const POINT shadowCenter = worldToScreen(
            centerWorld + mpe::Vec3(0.0f, -radiusMeters * 0.86f, -radiusMeters * 0.18f),
            view);
        HBRUSH shadowBrush = makeBrush(RGB(72, 101, 77));
        HGDIOBJ oldBrush = SelectObject(backDc, shadowBrush);
        HGDIOBJ oldPen = SelectObject(backDc, GetStockObject(NULL_PEN));
        Ellipse(backDc,
                shadowCenter.x - shadowWidth,
                shadowCenter.y - shadowHeight,
                shadowCenter.x + shadowWidth,
                shadowCenter.y + shadowHeight);
        SelectObject(backDc, oldPen);
        SelectObject(backDc, oldBrush);
        DeleteObject(shadowBrush);

        auto fillEllipse = [&](int centerX,
                               int centerY,
                               int radiusX,
                               int radiusY,
                               COLORREF color) {
            HBRUSH brush = makeBrush(color);
            HGDIOBJ previousBrush = SelectObject(backDc, brush);
            HGDIOBJ previousPen = SelectObject(backDc, GetStockObject(NULL_PEN));
            Ellipse(backDc,
                    centerX - radiusX,
                    centerY - radiusY,
                    centerX + radiusX,
                    centerY + radiusY);
            SelectObject(backDc, previousPen);
            SelectObject(backDc, previousBrush);
            DeleteObject(brush);
        };

        const POINT depthRimCenter =
            worldToScreen(centerWorld + mpe::Vec3(0.0f, 0.0f, radiusMeters * 0.26f), view);
        fillEllipse(
            depthRimCenter.x,
            depthRimCenter.y,
            radius * 96 / 100,
            radius * 96 / 100,
            adjustColor(fillColor, -42));
        fillEllipse(center.x, center.y, radius, radius, adjustColor(fillColor, -34));
        fillEllipse(center.x - radius / 12, center.y - radius / 14, radius * 90 / 100, radius * 90 / 100, fillColor);
        fillEllipse(center.x - radius / 5, center.y - radius / 5, radius * 56 / 100, radius * 50 / 100, adjustColor(fillColor, 30));
        fillEllipse(center.x - radius / 3, center.y - radius / 3, radius * 22 / 100, radius * 16 / 100, adjustColor(fillColor, 72));

        HBRUSH nullBrush = static_cast<HBRUSH>(GetStockObject(NULL_BRUSH));
        HPEN rimPen = makePen(outlineColor, 2);
        oldBrush = SelectObject(backDc, nullBrush);
        oldPen = SelectObject(backDc, rimPen);
        Ellipse(backDc, center.x - radius, center.y - radius, center.x + radius, center.y + radius);
        SelectObject(backDc, oldPen);
        SelectObject(backDc, oldBrush);
        DeleteObject(rimPen);

        const mpe::Vec3 spinPoint =
            centerWorld + body->getOrientation().rotate(mpe::Vec3(radiusMeters, 0.0f, 0.0f));
        drawVector(backDc, center, worldToScreen(spinPoint, view), adjustColor(outlineColor, -8), 2);
        return;
    }

    const POINT center = worldToScreen(body->getPosition(), view);

    HBRUSH sphereBrush = makeBrush(fillColor);
    HPEN spherePen = makePen(outlineColor, 2);
    HGDIOBJ oldBrush = SelectObject(backDc, sphereBrush);
    HGDIOBJ oldPen = SelectObject(backDc, spherePen);
    Ellipse(backDc, center.x - radius, center.y - radius, center.x + radius, center.y + radius);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(spherePen);
    DeleteObject(sphereBrush);

    const mpe::Vec3 spinPoint =
        body->getPosition() + body->getOrientation().rotate(mpe::Vec3(radiusMeters, 0.0f, 0.0f));
    drawVector(backDc, center, worldToScreen(spinPoint, view), outlineColor, 2);
}

void capsuleEndpointsWorld(const std::shared_ptr<mpe::RigidBody>& body,
                           mpe::Vec3& outStart,
                           mpe::Vec3& outEnd) {
    const auto capsuleShape = std::static_pointer_cast<mpe::CapsuleShape>(body->getShape());
    const mpe::Vec3 axis =
        body->getOrientation().rotate(mpe::Vec3(0.0f, 1.0f, 0.0f));
    outStart = body->getPosition() - axis * capsuleShape->halfHeight;
    outEnd = body->getPosition() + axis * capsuleShape->halfHeight;
}

void drawCapsuleSilhouette(HDC backDc,
                           const POINT& start,
                           const POINT& end,
                           int radius,
                           COLORREF fillColor,
                           COLORREF outlineColor,
                           int outlineWidth) {
    const float dx = static_cast<float>(end.x - start.x);
    const float dy = static_cast<float>(end.y - start.y);
    const float length = std::sqrt(dx * dx + dy * dy);

    HBRUSH capsuleBrush = makeBrush(fillColor);
    HPEN capsulePen = makePen(outlineColor, outlineWidth);
    HGDIOBJ oldBrush = SelectObject(backDc, capsuleBrush);
    HGDIOBJ oldPen = SelectObject(backDc, capsulePen);

    if (length <= 0.001f) {
        Ellipse(backDc, start.x - radius, start.y - radius, start.x + radius, start.y + radius);
    } else {
        const float px = -dy / length * static_cast<float>(radius);
        const float py = dx / length * static_cast<float>(radius);
        POINT bodyPolygon[4] = {
            {static_cast<LONG>(start.x + px), static_cast<LONG>(start.y + py)},
            {static_cast<LONG>(end.x + px), static_cast<LONG>(end.y + py)},
            {static_cast<LONG>(end.x - px), static_cast<LONG>(end.y - py)},
            {static_cast<LONG>(start.x - px), static_cast<LONG>(start.y - py)}
        };
        Polygon(backDc, bodyPolygon, 4);
        Ellipse(backDc, start.x - radius, start.y - radius, start.x + radius, start.y + radius);
        Ellipse(backDc, end.x - radius, end.y - radius, end.x + radius, end.y + radius);
    }

    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(capsulePen);
    DeleteObject(capsuleBrush);
}

void drawCapsule(HDC backDc,
                 const std::shared_ptr<mpe::RigidBody>& body,
                 const View& view,
                 COLORREF fillColor,
                 COLORREF outlineColor) {
    const auto capsuleShape = std::static_pointer_cast<mpe::CapsuleShape>(body->getShape());
    mpe::Vec3 startWorld;
    mpe::Vec3 endWorld;
    capsuleEndpointsWorld(body, startWorld, endWorld);

    const POINT start = worldToScreen(startWorld, view);
    const POINT end = worldToScreen(endWorld, view);
    const int radius = std::max(1, static_cast<int>(capsuleShape->radius * view.pixelsPerMeter));

    drawCapsuleSilhouette(backDc, start, end, radius, fillColor, outlineColor, 2);

    const mpe::Vec3 radialOffset =
        body->getOrientation().rotate(mpe::Vec3(capsuleShape->radius, 0.0f, 0.0f));

    const POINT center = worldToScreen(body->getPosition(), view);
    drawVector(backDc, start, end, RGB(42, 82, 155), 3);
    drawVector(backDc, center, worldToScreen(body->getPosition() + radialOffset * 0.95f, view), RGB(155, 50, 48), 3);
}

void drawVelocityOverlay(HDC backDc, const View& view) {
    for (const auto& body : g_demo.dynamicSpheres) {
        if (body->getVelocity().lengthSquared() < 0.0025f) {
            continue;
        }

        const POINT start = worldToScreen(body->getPosition(), view);
        const POINT end = worldToScreen(body->getPosition() + body->getVelocity() * 0.30f, view);
        drawArrow(backDc, start, end, RGB(10, 110, 60), 3);
    }

    for (const auto& body : g_demo.dynamicCapsules) {
        if (body->getVelocity().lengthSquared() < 0.0025f) {
            continue;
        }

        const POINT start = worldToScreen(body->getPosition(), view);
        const POINT end = worldToScreen(body->getPosition() + body->getVelocity() * 0.30f, view);
        drawArrow(backDc, start, end, RGB(10, 110, 60), 3);
    }

    for (const auto& body : g_demo.dynamicBoxes) {
        if (body->getVelocity().lengthSquared() < 0.0025f) {
            continue;
        }

        const POINT start = worldToScreen(body->getPosition(), view);
        const POINT end = worldToScreen(body->getPosition() + body->getVelocity() * 0.30f, view);
        drawArrow(backDc, start, end, RGB(10, 110, 60), 3);
    }
}

struct ContactMetrics {
    float maxPenetration = 0.0f;
    float averagePenetration = 0.0f;
    std::size_t warningCount = 0;
};

const char* featureTypeName(mpe::ContactFeatureType type) {
    switch (type) {
    case mpe::ContactFeatureType::SphereSphere:
        return "SS";
    case mpe::ContactFeatureType::SpherePlane:
        return "SP";
    case mpe::ContactFeatureType::SphereBox:
        return "SB";
    case mpe::ContactFeatureType::SphereCapsule:
        return "SC";
    case mpe::ContactFeatureType::CapsulePlane:
        return "CP";
    case mpe::ContactFeatureType::CapsuleBox:
        return "CB";
    case mpe::ContactFeatureType::CapsuleCapsule:
        return "CC";
    case mpe::ContactFeatureType::BoxPlaneCorner:
        return "BPC";
    case mpe::ContactFeatureType::BoxBoxFace:
        return "BBF";
    case mpe::ContactFeatureType::BoxBoxEdge:
        return "BBE";
    case mpe::ContactFeatureType::BoxBoxCorner:
        return "BBC";
    case mpe::ContactFeatureType::None:
    default:
        return "None";
    }
}

COLORREF contactColor(mpe::ContactFeatureType type) {
    switch (type) {
    case mpe::ContactFeatureType::SphereSphere:
        return RGB(190, 90, 38);
    case mpe::ContactFeatureType::SpherePlane:
        return RGB(94, 130, 34);
    case mpe::ContactFeatureType::SphereBox:
        return RGB(38, 114, 178);
    case mpe::ContactFeatureType::SphereCapsule:
        return RGB(50, 128, 160);
    case mpe::ContactFeatureType::CapsulePlane:
        return RGB(112, 126, 44);
    case mpe::ContactFeatureType::CapsuleBox:
        return RGB(92, 86, 176);
    case mpe::ContactFeatureType::CapsuleCapsule:
        return RGB(172, 92, 32);
    case mpe::ContactFeatureType::BoxPlaneCorner:
        return RGB(125, 92, 170);
    case mpe::ContactFeatureType::BoxBoxFace:
        return RGB(178, 54, 125);
    case mpe::ContactFeatureType::BoxBoxEdge:
        return RGB(18, 135, 132);
    case mpe::ContactFeatureType::BoxBoxCorner:
        return RGB(142, 92, 35);
    case mpe::ContactFeatureType::None:
    default:
        return RGB(80, 80, 80);
    }
}

void formatFeatureLabel(const mpe::Contact& contact, char* buffer, std::size_t bufferSize) {
    const mpe::ContactFeature& feature = contact.feature;
    std::snprintf(buffer,
                  bufferSize,
                  "%s(%d,%d,%d,%d)",
                  featureTypeName(feature.type),
                  feature.featureA,
                  feature.featureB,
                  feature.featureC,
                  feature.featureD);
}

std::size_t pairLifetimeForBodies(const mpe::RigidBody* bodyA, const mpe::RigidBody* bodyB) {
    for (const mpe::BroadphasePairInfo& pairInfo : g_demo.world.getBroadphasePairsForDebug()) {
        const mpe::RigidBody* pairA = pairInfo.pair.bodyA;
        const mpe::RigidBody* pairB = pairInfo.pair.bodyB;
        if ((pairA == bodyA && pairB == bodyB) || (pairA == bodyB && pairB == bodyA)) {
            return pairInfo.lifetime;
        }
    }

    return 0;
}

ContactMetrics computeContactMetrics(const std::vector<mpe::Contact>& contacts) {
    ContactMetrics metrics;
    float totalDepth = 0.0f;

    for (const mpe::Contact& contact : contacts) {
        metrics.maxPenetration = std::max(metrics.maxPenetration, contact.penetrationDepth);
        totalDepth += contact.penetrationDepth;
        if (contact.penetrationDepth > kPenetrationWarningDepth) {
            ++metrics.warningCount;
        }
    }

    if (!contacts.empty()) {
        metrics.averagePenetration = totalDepth / static_cast<float>(contacts.size());
    }

    return metrics;
}

void drawAABBOverlay(HDC backDc, const View& view, std::size_t& outCount) {
    HPEN aabbPen = CreatePen(PS_DASH, 1, RGB(24, 145, 170));
    HGDIOBJ oldPen = SelectObject(backDc, aabbPen);
    HGDIOBJ oldBrush = SelectObject(backDc, GetStockObject(NULL_BRUSH));

    outCount = 0;
    for (const auto& body : g_demo.world.getBodies()) {
        mpe::AABB aabb;
        if (!body || !mpe::computeAABB(*body, aabb)) {
            continue;
        }

        const POINT minPoint = worldToScreen(aabb.min, view);
        const POINT maxPoint = worldToScreen(aabb.max, view);
        Rectangle(backDc, minPoint.x, maxPoint.y, maxPoint.x, minPoint.y);
        ++outCount;
    }

    SelectObject(backDc, oldBrush);
    SelectObject(backDc, oldPen);
    DeleteObject(aabbPen);
}

void drawContactOverlay(HDC backDc, const View& view, const std::vector<mpe::Contact>& contacts) {
    HBRUSH pointBrush = makeBrush(RGB(248, 231, 76));
    HGDIOBJ oldPen = SelectObject(backDc, GetStockObject(BLACK_PEN));
    HGDIOBJ oldBrush = SelectObject(backDc, pointBrush);

    SetBkMode(backDc, TRANSPARENT);

    for (std::size_t i = 0; i < contacts.size(); ++i) {
        const mpe::Contact& contact = contacts[i];
        const bool penetrationWarning = contact.penetrationDepth > kPenetrationWarningDepth;
        const COLORREF color =
            penetrationWarning ? RGB(210, 38, 32) : contactColor(contact.feature.type);
        HPEN normalPen = makePen(color, penetrationWarning ? 3 : 2);
        HGDIOBJ previousPen = SelectObject(backDc, normalPen);

        const POINT point = worldToScreen(contact.point, view);
        const float normalLength = penetrationWarning ? 0.56f : 0.36f;
        const POINT normalEnd = worldToScreen(
            contact.point + contact.normal.normalized() * normalLength,
            view);

        MoveToEx(backDc, point.x, point.y, nullptr);
        LineTo(backDc, normalEnd.x, normalEnd.y);
        const int pointRadius = penetrationWarning ? 7 : 4;
        Ellipse(
            backDc,
            point.x - pointRadius,
            point.y - pointRadius,
            point.x + pointRadius,
            point.y + pointRadius);

        const mpe::ContactImpulse* impulse = g_demo.world.findCachedImpulseForDebug(contact);
        const float normalImpulse = impulse ? impulse->normalImpulse : 0.0f;
        const float tangentImpulse = impulse ? impulse->tangentImpulse : 0.0f;
        if (impulse &&
            impulse->tangent.lengthSquared() > 0.000001f &&
            std::fabs(tangentImpulse) > 0.0001f) {
            const float tangentLength =
                std::max(-0.55f, std::min(tangentImpulse * 0.25f, 0.55f));
            if (std::fabs(tangentLength) > 0.02f) {
                const POINT tangentEnd =
                    worldToScreen(contact.point + impulse->tangent * tangentLength, view);
                drawArrow(backDc, point, tangentEnd, RGB(218, 126, 32), 2);
            }
        }

        if ((g_showContactLabels && i < 40) || penetrationWarning) {
            char featureLabel[64]{};
            formatFeatureLabel(contact, featureLabel, sizeof(featureLabel));
            const std::size_t pairLifetime =
                pairLifetimeForBodies(contact.bodyA, contact.bodyB);
            const unsigned long long shortContactId =
                static_cast<unsigned long long>(mpe::makeContactId(contact) & 0xffffull);

            char contactLabel[224]{};
            if (penetrationWarning && !g_showContactLabels) {
                std::snprintf(contactLabel,
                              sizeof(contactLabel),
                              "PEN id%04llx d%.3fm %s",
                              shortContactId,
                              contact.penetrationDepth,
                              featureLabel);
            } else {
                std::snprintf(contactLabel,
                              sizeof(contactLabel),
                              "%s#%zu id%04llx d%.3f w%.2f life%zu jn%.2f jt%.2f %s",
                              penetrationWarning ? "PEN " : "",
                              i,
                              shortContactId,
                              contact.penetrationDepth,
                              contact.weight,
                              pairLifetime,
                              normalImpulse,
                              tangentImpulse,
                              featureLabel);
            }

            SetTextColor(backDc, color);
            TextOutA(
                backDc,
                point.x + 7,
                point.y - 15,
                contactLabel,
                static_cast<int>(std::strlen(contactLabel)));
        }

        SelectObject(backDc, previousPen);
        DeleteObject(normalPen);
    }

    SelectObject(backDc, oldBrush);
    SelectObject(backDc, oldPen);
    DeleteObject(pointBrush);
}

void drawSceneBodies(HDC backDc, const View& view) {
    for (const auto& box : g_demo.staticBoxes) {
        drawBox(backDc, box, view, RGB(111, 125, 134), RGB(50, 62, 70), false);
    }

    const std::array<COLORREF, 4> sphereFill = {
        RGB(213, 78, 67),
        RGB(63, 131, 200),
        RGB(232, 178, 70),
        RGB(122, 164, 84)
    };

    const std::array<COLORREF, 4> sphereOutline = {
        RGB(120, 45, 42),
        RGB(36, 74, 120),
        RGB(137, 94, 34),
        RGB(67, 93, 50)
    };

    for (std::size_t i = 0; i < g_demo.dynamicSpheres.size(); ++i) {
        const bool sleeping = g_demo.dynamicSpheres[i]->isSleeping();
        drawSphere(
            backDc,
            g_demo.dynamicSpheres[i],
            view,
            sleeping ? RGB(150, 160, 165) : sphereFill[i % sphereFill.size()],
            sleeping ? RGB(82, 92, 96) : sphereOutline[i % sphereOutline.size()]);
    }

    const std::array<COLORREF, 4> capsuleFill = {
        RGB(82, 163, 179),
        RGB(218, 144, 68),
        RGB(124, 146, 86),
        RGB(158, 105, 166)
    };

    const std::array<COLORREF, 4> capsuleOutline = {
        RGB(42, 100, 112),
        RGB(124, 76, 37),
        RGB(72, 88, 50),
        RGB(91, 58, 104)
    };

    for (std::size_t i = 0; i < g_demo.dynamicCapsules.size(); ++i) {
        const bool sleeping = g_demo.dynamicCapsules[i]->isSleeping();
        drawCapsule(
            backDc,
            g_demo.dynamicCapsules[i],
            view,
            sleeping ? RGB(150, 160, 165) : capsuleFill[i % capsuleFill.size()],
            sleeping ? RGB(82, 92, 96) : capsuleOutline[i % capsuleOutline.size()]);
    }

    const std::array<COLORREF, 4> boxFill = {
        RGB(102, 122, 170),
        RGB(181, 104, 75),
        RGB(130, 106, 161),
        RGB(71, 151, 145)
    };

    const std::array<COLORREF, 4> boxOutline = {
        RGB(48, 62, 104),
        RGB(105, 57, 43),
        RGB(72, 56, 100),
        RGB(38, 87, 84)
    };

    for (std::size_t i = 0; i < g_demo.dynamicBoxes.size(); ++i) {
        const bool sleeping = g_demo.dynamicBoxes[i]->isSleeping();
        drawBox(
            backDc,
            g_demo.dynamicBoxes[i],
            view,
            sleeping ? RGB(150, 160, 165) : boxFill[i % boxFill.size()],
            sleeping ? RGB(82, 92, 96) : boxOutline[i % boxOutline.size()],
            true);
    }
}

void drawTextOverlay(HDC backDc,
                     std::size_t aabbCount,
                     std::size_t pairCount,
                     std::size_t contactCount,
                     const ContactMetrics& contactMetrics) {
    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));

    const char* title =
        "GdiMixedShapes | 1-8 scene | P view | R reset | Space pause | D debug | F labels | V velocity | S sleep | [] fric | -/+ rest | 0 tune";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    char status[224]{};
    std::snprintf(status,
                  sizeof(status),
                  "scene %d/%d %s   t %.2fs   spheres %zu   capsules %zu   boxes %zu   static boxes %zu%s",
                  static_cast<int>(g_sceneId) + 1,
                  kSceneCount,
                  sceneName(g_sceneId),
                  g_demo.simulationTime,
                  g_demo.dynamicSpheres.size(),
                  g_demo.dynamicCapsules.size(),
                  g_demo.dynamicBoxes.size(),
                  g_demo.staticBoxes.size(),
                  g_paused ? "   paused" : "");
    TextOutA(backDc, 16, 42, status, static_cast<int>(std::strlen(status)));

    const mpe::WorldStats& stats = g_demo.world.getStats();
    char statsStatus[360]{};
    std::snprintf(statsStatus,
                  sizeof(statsStatus),
                  "last step: pairs %zu   proxies %zu   contacts %zu   pen %zu   velI %zu   velC %zu   vIsl %zu   nblk %zu/%zu   fblk %zu/%zu   posI %zu   posC %zu   pIsl %zu   post %zu/%zu   warm %zu   cache %zu",
                  stats.broadphasePairs,
                  stats.broadphaseProxies,
                  stats.contacts,
                  stats.penaltyContacts,
                  stats.velocityIterations,
                  stats.velocityContacts,
                  stats.velocityIslandSolves,
                  stats.velocityNormalBlockSolves,
                  stats.postPositionNormalBlockSolves,
                  stats.velocityFrictionBlockSolves,
                  stats.postPositionFrictionBlockSolves,
                  stats.positionIterations,
                  stats.positionContacts,
                  stats.positionIslandSolves,
                  stats.postPositionContacts,
                  stats.postPositionIslandSolves,
                  stats.warmStartedContacts,
                  stats.cachedImpulses);
    TextOutA(backDc, 16, 68, statsStatus, static_cast<int>(std::strlen(statsStatus)));

    if (g_showDebugOverlay) {
        char debugStatus[160]{};
        std::snprintf(debugStatus,
                      sizeof(debugStatus),
                      "debug: AABB %zu   current pairs %zu   contacts %zu   max d %.3fm   avg d %.3fm   pen warn %zu",
                      aabbCount,
                      pairCount,
                      contactCount,
                      contactMetrics.maxPenetration,
                      contactMetrics.averagePenetration,
                      contactMetrics.warningCount);
        if (contactMetrics.warningCount > 0) {
            SetTextColor(backDc, RGB(190, 35, 30));
        }
        TextOutA(backDc, 16, 94, debugStatus, static_cast<int>(std::strlen(debugStatus)));
        SetTextColor(backDc, RGB(28, 34, 36));

        char broadphaseStatus[224]{};
        std::snprintf(broadphaseStatus,
                      sizeof(broadphaseStatus),
                      "broadphase: new %zu   persist %zu   removed %zu   filtered %zu   checks %zu   swaps %zu   max life %zu",
                      stats.broadphaseNewPairs,
                      stats.broadphasePersistentPairs,
                      stats.broadphaseRemovedPairs,
                      stats.broadphaseFilteredPairs,
                      stats.broadphaseFinitePairChecks,
                      stats.broadphaseSortSwaps,
                      stats.broadphaseMaxPairLifetime);
        TextOutA(backDc, 16, 120, broadphaseStatus, static_cast<int>(std::strlen(broadphaseStatus)));

        char sleepStatus[192]{};
        std::snprintf(sleepStatus,
                      sizeof(sleepStatus),
                      "sleep: islands %zu/%zu active   bodies awake %zu sleeping %zu   woke %zu slept %zu",
                      stats.activeIslands,
                      stats.islands,
                      stats.awakeBodies,
                      stats.sleepingBodies,
                      stats.wokenBodies,
                      stats.bodiesPutToSleep);
        TextOutA(backDc, 16, 146, sleepStatus, static_cast<int>(std::strlen(sleepStatus)));
    }

    char modeStatus[256]{};
    std::snprintf(modeStatus,
                  sizeof(modeStatus),
                  "view: %s, bodies centered on z=0 lane   debug %s   labels %s   velocity %s   sleep %s   fric %.2fx   rest %.2fx",
                  g_useObliqueView ? "2.5D sketch projection" : "x-y debug view",
                  g_showDebugOverlay ? "on" : "off",
                  g_showContactLabels ? "on" : "off",
                  g_showVelocities ? "on" : "off",
                  g_sleepingEnabled ? "on" : "off",
                  g_frictionScale,
                  g_restitutionScale);
    TextOutA(backDc, 16, g_showDebugOverlay ? 172 : 120, modeStatus, static_cast<int>(std::strlen(modeStatus)));
}

void drawScene(HDC hdc, const RECT& clientRect) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;
    const View view = makeView(clientRect);

    HDC backDc = CreateCompatibleDC(hdc);
    HBITMAP backBitmap = CreateCompatibleBitmap(hdc, width, height);
    HGDIOBJ oldBitmap = SelectObject(backDc, backBitmap);

    HBRUSH backgroundBrush = makeBrush(RGB(232, 238, 241));
    FillRect(backDc, &clientRect, backgroundBrush);
    DeleteObject(backgroundBrush);

    drawGridAndGround(backDc, clientRect, view);
    drawSceneBodies(backDc, view);

    std::size_t aabbCount = 0;
    std::size_t pairCount = 0;
    std::size_t contactCount = 0;
    ContactMetrics contactMetrics;

    if (g_showDebugOverlay) {
        std::vector<mpe::BodyPair> pairs;
        const std::vector<mpe::Contact> contacts = collectDebugContacts(pairs);
        drawAABBOverlay(backDc, view, aabbCount);
        drawContactOverlay(backDc, view, contacts);
        pairCount = pairs.size();
        contactCount = contacts.size();
        contactMetrics = computeContactMetrics(contacts);
    }

    if (g_showVelocities) {
        drawVelocityOverlay(backDc, view);
    }

    drawTextOverlay(backDc, aabbCount, pairCount, contactCount, contactMetrics);

    BitBlt(hdc, 0, 0, width, height, backDc, 0, 0, SRCCOPY);

    SelectObject(backDc, oldBitmap);
    DeleteObject(backBitmap);
    DeleteDC(backDc);
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam) {
    switch (message) {
    case WM_CREATE:
        QueryPerformanceFrequency(&g_frequency);
        resetDemo();
        SetTimer(hwnd, 1, 16, nullptr);
        return 0;

    case WM_TIMER:
        updateSimulation();
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;

    case WM_KEYDOWN:
        if (wParam == 'R') {
            resetDemo();
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_SPACE) {
            g_paused = !g_paused;
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == 'D') {
            g_showDebugOverlay = !g_showDebugOverlay;
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == 'F') {
            g_showContactLabels = !g_showContactLabels;
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == 'V') {
            g_showVelocities = !g_showVelocities;
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == 'P') {
            g_useObliqueView = !g_useObliqueView;
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == 'S') {
            setSleepingEnabled(!g_sleepingEnabled);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_OEM_4) {
            adjustFrictionScale(-kFrictionScaleStep);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_OEM_6) {
            adjustFrictionScale(kFrictionScaleStep);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_OEM_MINUS) {
            adjustRestitutionScale(-kRestitutionScaleStep);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_OEM_PLUS) {
            adjustRestitutionScale(kRestitutionScaleStep);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == '0') {
            resetMaterialTuning();
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam >= '1' && wParam <= '8') {
            selectScene(static_cast<SceneId>(wParam - '1'));
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_RIGHT || wParam == VK_TAB) {
            advanceScene(1);
            InvalidateRect(hwnd, nullptr, FALSE);
        } else if (wParam == VK_LEFT) {
            advanceScene(-1);
            InvalidateRect(hwnd, nullptr, FALSE);
        }
        return 0;

    case WM_PAINT: {
        PAINTSTRUCT paint{};
        HDC hdc = BeginPaint(hwnd, &paint);
        RECT clientRect{};
        GetClientRect(hwnd, &clientRect);
        drawScene(hdc, clientRect);
        EndPaint(hwnd, &paint);
        return 0;
    }

    case WM_DESTROY:
        KillTimer(hwnd, 1);
        PostQuitMessage(0);
        return 0;

    default:
        return DefWindowProcW(hwnd, message, wParam, lParam);
    }
}

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int showCommand) {
    const wchar_t className[] = L"MpeGdiMixedShapesWindow";

    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = className;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);

    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"MyPhysicsEngine - GDI Mixed Shapes",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        1060,
        760,
        nullptr,
        nullptr,
        instance,
        nullptr);

    if (!hwnd) {
        return 1;
    }

    ShowWindow(hwnd, showCommand);
    UpdateWindow(hwnd);

    MSG message{};
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }

    return static_cast<int>(message.wParam);
}
