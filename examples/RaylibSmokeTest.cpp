#include "raylib.h"

int main() {
    SetTraceLogLevel(LOG_NONE);
    InitWindow(640, 480, "raylib smoke test");
    SetTargetFPS(60);

    float x = 80.0f;

    while (!WindowShouldClose()) {
        x += 180.0f * GetFrameTime();
        if (x > 560.0f) {
            x = 80.0f;
        }

        BeginDrawing();
        ClearBackground(Color{28, 32, 36, 255});
        DrawRectangle(40, 360, 560, 16, Color{82, 140, 94, 255});
        DrawCircleV(Vector2{x, 250.0f}, 34.0f, Color{230, 80, 70, 255});
        DrawText("raylib smoke test", 24, 24, 24, RAYWHITE);
        DrawText("If this is slow or blank, the issue is raylib/OpenGL/driver, not the physics engine.",
                 24,
                 58,
                 18,
                 Color{210, 216, 220, 255});
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
