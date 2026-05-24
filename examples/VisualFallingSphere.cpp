#include <algorithm>
#include <memory>

#include "raylib.h"

#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

struct Demo {
    mpe::World world;
    std::shared_ptr<mpe::RigidBody> sphere;
    float simulationTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 60.0f;
    float groundScreenY = 0.0f;
    float originScreenX = 0.0f;
};

Demo createDemo() {
    Demo demo;

    auto groundShape = std::make_shared<mpe::PlaneShape>(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto ground = std::make_shared<mpe::RigidBody>(
        groundShape,
        0.0f,
        mpe::Vec3(),
        mpe::Vec3(),
        true);
    demo.world.addBody(ground);

    auto sphereShape = std::make_shared<mpe::SphereShape>(0.5f);
    demo.sphere = std::make_shared<mpe::RigidBody>(
        sphereShape,
        1.0f,
        mpe::Vec3(0.0f, 5.0f, 0.0f),
        mpe::Vec3(0.0f, 0.0f, 0.0f));
    demo.sphere->setMaterial(mpe::Material(10000.0f, 80.0f, 0.35f));

    demo.world.addBody(demo.sphere);
    return demo;
}

View makeView(int screenWidth, int screenHeight) {
    View view;
    const float usableHeight = static_cast<float>(screenHeight) - 120.0f;
    view.pixelsPerMeter = std::max(35.0f, usableHeight / 6.0f);
    view.groundScreenY = static_cast<float>(screenHeight) - 70.0f;
    view.originScreenX = static_cast<float>(screenWidth) * 0.5f;
    return view;
}

Vector2 worldToScreen(const mpe::Vec3& position, const View& view) {
    return Vector2{
        view.originScreenX + position.x * view.pixelsPerMeter,
        view.groundScreenY - position.y * view.pixelsPerMeter
    };
}

void stepFixed(Demo& demo, float frameTime, float& accumulator) {
    constexpr float physicsDt = 0.002f;
    constexpr int maxStepsPerFrame = 20;

    accumulator += std::min(frameTime, 0.05f);

    int steps = 0;
    while (accumulator >= physicsDt && steps < maxStepsPerFrame) {
        demo.world.step(physicsDt);
        demo.simulationTime += physicsDt;
        accumulator -= physicsDt;
        ++steps;
    }

    if (steps == maxStepsPerFrame) {
        accumulator = 0.0f;
    }
}

void drawScene(const Demo& demo, const View& view) {
    const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(demo.sphere->getShape());
    const Vector2 sphereCenter = worldToScreen(demo.sphere->getPosition(), view);
    const float sphereRadiusPixels = sphereShape->radius * view.pixelsPerMeter;

    ClearBackground(Color{232, 238, 241, 255});

    const int screenWidth = GetScreenWidth();
    const int screenHeight = GetScreenHeight();

    for (int i = 0; i <= 6; ++i) {
        const float worldY = static_cast<float>(i);
        const float y = view.groundScreenY - worldY * view.pixelsPerMeter;
        DrawLine(0, static_cast<int>(y), screenWidth, static_cast<int>(y), Color{188, 198, 202, 255});
    }

    DrawRectangle(0, static_cast<int>(view.groundScreenY), screenWidth, screenHeight, Color{98, 138, 96, 255});
    DrawLineEx(Vector2{0.0f, view.groundScreenY}, Vector2{static_cast<float>(screenWidth), view.groundScreenY}, 5.0f, Color{36, 68, 48, 255});

    const float shadowWidth = std::max(18.0f, sphereRadiusPixels * (1.8f - 0.12f * demo.sphere->getPosition().y));
    DrawEllipse(static_cast<int>(sphereCenter.x),
                static_cast<int>(view.groundScreenY + 8.0f),
                shadowWidth,
                8.0f,
                Fade(Color{25, 28, 27, 255}, 0.18f));

    DrawCircleV(sphereCenter, sphereRadiusPixels, Color{215, 82, 72, 255});
    DrawCircleLines(static_cast<int>(sphereCenter.x),
                    static_cast<int>(sphereCenter.y),
                    sphereRadiusPixels,
                    Color{125, 47, 43, 255});

    DrawText("VisualFallingSphere  |  Press R to reset", 16, 16, 18, Color{28, 34, 36, 255});
    DrawText(TextFormat("t %.2fs   y %.2fm   vy %.2fm/s",
                        demo.simulationTime,
                        demo.sphere->getPosition().y,
                        demo.sphere->getVelocity().y),
             16,
             42,
             18,
             Color{28, 34, 36, 255});
}

} // namespace

int main() {
    constexpr int initialWidth = 800;
    constexpr int initialHeight = 600;

    SetTraceLogLevel(LOG_NONE);
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    InitWindow(initialWidth, initialHeight, "MyPhysicsEngine - Falling Sphere");
    SetTargetFPS(60);

    Demo demo = createDemo();
    float accumulator = 0.0f;

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_R)) {
            demo = createDemo();
            accumulator = 0.0f;
        }

        stepFixed(demo, GetFrameTime(), accumulator);
        const View view = makeView(GetScreenWidth(), GetScreenHeight());

        BeginDrawing();
        drawScene(demo, view);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
