#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "mpe/Core/Material.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

constexpr float kPi = 3.14159265358979323846f;

struct Demo {
    mpe::World world;
    std::shared_ptr<mpe::RigidBody> sphere;
    std::vector<mpe::Vec3> trail;
    float simulationTime = 0.0f;
    float visualSpinAngle = 0.0f;
    float lastTrailTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 70.0f;
    float groundScreenY = 0.0f;
    float originScreenX = 0.0f;
    float cameraX = 0.0f;
};

Demo g_demo;
LARGE_INTEGER g_frequency{};
LARGE_INTEGER g_lastCounter{};
float g_accumulator = 0.0f;

HBRUSH makeBrush(COLORREF color) {
    return CreateSolidBrush(color);
}

HPEN makePen(COLORREF color, int width = 1) {
    return CreatePen(PS_SOLID, width, color);
}

Demo createDemo() {
    Demo demo;

    auto groundShape = std::make_shared<mpe::PlaneShape>(mpe::Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto ground = std::make_shared<mpe::RigidBody>(
        groundShape,
        0.0f,
        mpe::Vec3(),
        mpe::Vec3(),
        true,
        mpe::Material(10000.0f, 80.0f, 0.0f, 1.0f, 0.0008f));
    demo.world.addBody(ground);

    auto sphereShape = std::make_shared<mpe::SphereShape>(0.5f);
    demo.sphere = std::make_shared<mpe::RigidBody>(
        sphereShape,
        1.0f,
        mpe::Vec3(-2.6f, 3.0f, 0.0f),
        mpe::Vec3(5.0f, 0.0f, 0.0f),
        false,
        mpe::Material(10000.0f, 80.0f, 0.0f, 1.0f, 0.0008f));
    demo.world.addBody(demo.sphere);

    demo.trail.push_back(demo.sphere->getPosition());
    return demo;
}

void resetDemo() {
    g_demo = createDemo();
    g_accumulator = 0.0f;
    QueryPerformanceCounter(&g_lastCounter);
}

View makeView(const RECT& clientRect) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    View view;
    view.pixelsPerMeter = std::max(55.0f, static_cast<float>(height - 130) / 5.0f);
    view.groundScreenY = static_cast<float>(height - 74);
    view.originScreenX = static_cast<float>(width) * 0.35f;
    view.cameraX = g_demo.sphere ? std::max(-3.0f, g_demo.sphere->getPosition().x - 2.0f) : 0.0f;
    return view;
}

POINT worldToScreen(const mpe::Vec3& position, const View& view) {
    POINT point{};
    point.x = static_cast<LONG>(view.originScreenX + (position.x - view.cameraX) * view.pixelsPerMeter);
    point.y = static_cast<LONG>(view.groundScreenY - position.y * view.pixelsPerMeter);
    return point;
}

void addTrailPoint() {
    if (g_demo.simulationTime - g_demo.lastTrailTime < 0.04f) {
        return;
    }

    g_demo.trail.push_back(g_demo.sphere->getPosition());
    g_demo.lastTrailTime = g_demo.simulationTime;

    constexpr std::size_t maxTrailPoints = 180;
    if (g_demo.trail.size() > maxTrailPoints) {
        g_demo.trail.erase(g_demo.trail.begin());
    }
}

void stepSimulation(float frameTime) {
    constexpr float physicsDt = 0.002f;
    constexpr int maxStepsPerFrame = 25;

    g_accumulator += std::min(frameTime, 0.05f);

    int steps = 0;
    while (g_accumulator >= physicsDt && steps < maxStepsPerFrame) {
        g_demo.world.step(physicsDt);
        g_demo.simulationTime += physicsDt;
        g_demo.visualSpinAngle += g_demo.sphere->getAngularVelocity().z * physicsDt;

        if (g_demo.visualSpinAngle > 2.0f * kPi || g_demo.visualSpinAngle < -2.0f * kPi) {
            g_demo.visualSpinAngle = std::fmod(g_demo.visualSpinAngle, 2.0f * kPi);
        }

        addTrailPoint();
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

    const float frameTime = static_cast<float>(now.QuadPart - g_lastCounter.QuadPart)
        / static_cast<float>(g_frequency.QuadPart);
    g_lastCounter = now;

    stepSimulation(frameTime);
}

void drawGrid(HDC backDc, const RECT& clientRect, const View& view) {
    const int width = clientRect.right - clientRect.left;

    HPEN gridPen = makePen(RGB(191, 202, 205));
    HGDIOBJ oldPen = SelectObject(backDc, gridPen);

    for (int i = 0; i <= 5; ++i) {
        const int y = static_cast<int>(view.groundScreenY - static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, 0, y, nullptr);
        LineTo(backDc, width, y);
    }

    const float worldLeft = view.cameraX - view.originScreenX / view.pixelsPerMeter;
    const float worldRight = view.cameraX +
        (static_cast<float>(width) - view.originScreenX) / view.pixelsPerMeter;

    const int firstX = static_cast<int>(std::floor(worldLeft));
    const int lastX = static_cast<int>(std::ceil(worldRight));
    for (int x = firstX; x <= lastX; ++x) {
        const POINT p = worldToScreen(mpe::Vec3(static_cast<float>(x), 0.0f, 0.0f), view);
        MoveToEx(backDc, p.x, 0, nullptr);
        LineTo(backDc, p.x, static_cast<int>(view.groundScreenY));
    }

    SelectObject(backDc, oldPen);
    DeleteObject(gridPen);
}

void drawGround(HDC backDc, const RECT& clientRect, const View& view) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    RECT groundRect{0, static_cast<LONG>(view.groundScreenY), static_cast<LONG>(width), static_cast<LONG>(height)};
    HBRUSH groundBrush = makeBrush(RGB(95, 137, 96));
    FillRect(backDc, &groundRect, groundBrush);
    DeleteObject(groundBrush);

    HPEN groundPen = makePen(RGB(36, 68, 48), 4);
    HGDIOBJ oldPen = SelectObject(backDc, groundPen);
    MoveToEx(backDc, 0, static_cast<int>(view.groundScreenY), nullptr);
    LineTo(backDc, width, static_cast<int>(view.groundScreenY));
    SelectObject(backDc, oldPen);
    DeleteObject(groundPen);
}

void drawTrail(HDC backDc, const View& view) {
    if (g_demo.trail.size() < 2) {
        return;
    }

    HPEN trailPen = makePen(RGB(110, 125, 132), 2);
    HGDIOBJ oldPen = SelectObject(backDc, trailPen);

    POINT first = worldToScreen(g_demo.trail.front(), view);
    MoveToEx(backDc, first.x, first.y, nullptr);
    for (std::size_t i = 1; i < g_demo.trail.size(); ++i) {
        const POINT point = worldToScreen(g_demo.trail[i], view);
        LineTo(backDc, point.x, point.y);
    }

    SelectObject(backDc, oldPen);
    DeleteObject(trailPen);
}

void drawSphere(HDC backDc, const View& view) {
    const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(g_demo.sphere->getShape());
    const POINT center = worldToScreen(g_demo.sphere->getPosition(), view);
    const int radius = static_cast<int>(sphereShape->radius * view.pixelsPerMeter);

    HBRUSH shadowBrush = makeBrush(RGB(75, 95, 77));
    HGDIOBJ oldBrush = SelectObject(backDc, shadowBrush);
    SelectObject(backDc, GetStockObject(NULL_PEN));
    Ellipse(backDc,
            center.x - radius,
            static_cast<int>(view.groundScreenY + 5),
            center.x + radius,
            static_cast<int>(view.groundScreenY + 17));
    SelectObject(backDc, oldBrush);
    DeleteObject(shadowBrush);

    HBRUSH sphereBrush = makeBrush(RGB(216, 82, 72));
    HPEN spherePen = makePen(RGB(122, 46, 43), 2);
    oldBrush = SelectObject(backDc, sphereBrush);
    HGDIOBJ oldPen = SelectObject(backDc, spherePen);
    Ellipse(backDc, center.x - radius, center.y - radius, center.x + radius, center.y + radius);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(spherePen);
    DeleteObject(sphereBrush);

    const int markerRadius = static_cast<int>(0.82f * static_cast<float>(radius));
    const int markerX = center.x + static_cast<int>(std::cos(g_demo.visualSpinAngle) * markerRadius);
    const int markerY = center.y - static_cast<int>(std::sin(g_demo.visualSpinAngle) * markerRadius);

    HPEN markerPen = makePen(RGB(30, 35, 38), 4);
    oldPen = SelectObject(backDc, markerPen);
    MoveToEx(backDc, center.x, center.y, nullptr);
    LineTo(backDc, markerX, markerY);
    SelectObject(backDc, oldPen);
    DeleteObject(markerPen);

    HBRUSH markerBrush = makeBrush(RGB(245, 241, 225));
    oldBrush = SelectObject(backDc, markerBrush);
    SelectObject(backDc, GetStockObject(NULL_PEN));
    Ellipse(backDc, markerX - 5, markerY - 5, markerX + 5, markerY + 5);
    SelectObject(backDc, oldBrush);
    DeleteObject(markerBrush);
}

void drawTextOverlay(HDC backDc) {
    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));

    const char* title = "GdiRollingSphere  |  Press R to reset";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    const mpe::Vec3& position = g_demo.sphere->getPosition();
    const mpe::Vec3& velocity = g_demo.sphere->getVelocity();
    const mpe::Vec3& angularVelocity = g_demo.sphere->getAngularVelocity();

    const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(g_demo.sphere->getShape());
    const float rollingSurfaceSpeed = -angularVelocity.z * sphereShape->radius;

    char status[192]{};
    std::snprintf(status,
                  sizeof(status),
                  "t %.2fs   x %.2fm   y %.2fm   vx %.2fm/s   wz %.2frad/s   spin*r %.2fm/s   rfric %.4f",
                  g_demo.simulationTime,
                  position.x,
                  position.y,
                  velocity.x,
                  angularVelocity.z,
                  rollingSurfaceSpeed,
                  g_demo.sphere->getMaterial().rollingFriction);
    TextOutA(backDc, 16, 42, status, static_cast<int>(std::strlen(status)));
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

    drawGrid(backDc, clientRect, view);
    drawTrail(backDc, view);
    drawGround(backDc, clientRect, view);
    drawSphere(backDc, view);
    drawTextOverlay(backDc);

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
    const wchar_t className[] = L"MpeGdiRollingSphereWindow";

    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = className;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);

    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"MyPhysicsEngine - GDI Rolling Sphere",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        900,
        620,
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
