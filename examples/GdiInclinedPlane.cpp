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

#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

struct Demo {
    mpe::World world;
    std::shared_ptr<mpe::PlaneShape> planeShape;
    std::shared_ptr<mpe::RigidBody> sphere;
    float simulationTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 42.0f;
    float originScreenX = 0.0f;
    float originScreenY = 0.0f;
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

    demo.planeShape = std::make_shared<mpe::PlaneShape>(mpe::Vec3(0.3f, 1.0f, 0.0f), 0.0f);
    auto plane = std::make_shared<mpe::RigidBody>(
        demo.planeShape,
        0.0f,
        mpe::Vec3(),
        mpe::Vec3(),
        true);
    demo.world.addBody(plane);

    auto sphereShape = std::make_shared<mpe::SphereShape>(0.5f);
    demo.sphere = std::make_shared<mpe::RigidBody>(
        sphereShape,
        1.0f,
        mpe::Vec3(-3.0f, 5.0f, 0.0f),
        mpe::Vec3(0.0f, 0.0f, 0.0f));
    demo.world.addBody(demo.sphere);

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
    view.pixelsPerMeter = std::max(34.0f, static_cast<float>(height) / 14.0f);
    view.originScreenX = static_cast<float>(width) * 0.33f;
    view.originScreenY = static_cast<float>(height) * 0.68f;
    view.cameraX = std::max(-4.0f, g_demo.sphere->getPosition().x - 2.0f);
    return view;
}

POINT worldToScreen(const mpe::Vec3& position, const View& view) {
    POINT point{};
    point.x = static_cast<LONG>(view.originScreenX + (position.x - view.cameraX) * view.pixelsPerMeter);
    point.y = static_cast<LONG>(view.originScreenY - position.y * view.pixelsPerMeter);
    return point;
}

float planeYAtX(float x, const mpe::PlaneShape& plane) {
    if (std::fabs(plane.normal.y) < 0.0001f) {
        return 0.0f;
    }

    return (plane.offset - plane.normal.x * x) / plane.normal.y;
}

void stepSimulation(float frameTime) {
    constexpr float physicsDt = 0.002f;
    constexpr int maxStepsPerFrame = 25;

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

    const float frameTime = static_cast<float>(now.QuadPart - g_lastCounter.QuadPart)
        / static_cast<float>(g_frequency.QuadPart);
    g_lastCounter = now;

    stepSimulation(frameTime);
}

void drawGrid(HDC backDc, int width, const View& view) {
    HPEN gridPen = makePen(RGB(190, 200, 204));
    HGDIOBJ oldPen = SelectObject(backDc, gridPen);

    for (int i = -4; i <= 8; ++i) {
        const int y = static_cast<int>(view.originScreenY - static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, 0, y, nullptr);
        LineTo(backDc, width, y);
    }

    SelectObject(backDc, oldPen);
    DeleteObject(gridPen);
}

void drawPlane(HDC backDc, const RECT& clientRect, const View& view) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    const float worldLeft = view.cameraX + (0.0f - view.originScreenX) / view.pixelsPerMeter;
    const float worldRight = view.cameraX + (static_cast<float>(width) - view.originScreenX) / view.pixelsPerMeter;

    const float leftY = planeYAtX(worldLeft, *g_demo.planeShape);
    const float rightY = planeYAtX(worldRight, *g_demo.planeShape);

    const POINT leftPoint = worldToScreen(mpe::Vec3(worldLeft, leftY, 0.0f), view);
    const POINT rightPoint = worldToScreen(mpe::Vec3(worldRight, rightY, 0.0f), view);

    POINT fillPoints[4] = {
        leftPoint,
        rightPoint,
        POINT{static_cast<LONG>(width), static_cast<LONG>(height)},
        POINT{0, static_cast<LONG>(height)}
    };

    HBRUSH groundBrush = makeBrush(RGB(98, 138, 96));
    HGDIOBJ oldBrush = SelectObject(backDc, groundBrush);
    SelectObject(backDc, GetStockObject(NULL_PEN));
    Polygon(backDc, fillPoints, 4);
    SelectObject(backDc, oldBrush);
    DeleteObject(groundBrush);

    HPEN planePen = makePen(RGB(36, 68, 48), 5);
    HGDIOBJ oldPen = SelectObject(backDc, planePen);
    MoveToEx(backDc, leftPoint.x, leftPoint.y, nullptr);
    LineTo(backDc, rightPoint.x, rightPoint.y);
    SelectObject(backDc, oldPen);
    DeleteObject(planePen);
}

void drawSphere(HDC backDc, const View& view) {
    const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(g_demo.sphere->getShape());
    const POINT sphereCenter = worldToScreen(g_demo.sphere->getPosition(), view);
    const int sphereRadius = static_cast<int>(sphereShape->radius * view.pixelsPerMeter);

    HBRUSH sphereBrush = makeBrush(RGB(215, 82, 72));
    HPEN spherePen = makePen(RGB(125, 47, 43), 2);
    HGDIOBJ oldBrush = SelectObject(backDc, sphereBrush);
    HGDIOBJ oldPen = SelectObject(backDc, spherePen);
    Ellipse(backDc,
            sphereCenter.x - sphereRadius,
            sphereCenter.y - sphereRadius,
            sphereCenter.x + sphereRadius,
            sphereCenter.y + sphereRadius);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(spherePen);
    DeleteObject(sphereBrush);
}

void drawTextOverlay(HDC backDc) {
    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));

    const char* title = "GdiInclinedPlane  |  Press R to reset";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    const mpe::Vec3& position = g_demo.sphere->getPosition();
    const mpe::Vec3& velocity = g_demo.sphere->getVelocity();
    const float distanceToPlane = position.dot(g_demo.planeShape->normal) - g_demo.planeShape->offset;

    char status[160]{};
    std::snprintf(status,
                  sizeof(status),
                  "t %.2fs   x %.2fm   y %.2fm   vx %.2fm/s   distance %.2fm",
                  g_demo.simulationTime,
                  position.x,
                  position.y,
                  velocity.x,
                  distanceToPlane);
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

    drawGrid(backDc, width, view);
    drawPlane(backDc, clientRect, view);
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
    const wchar_t className[] = L"MpeGdiInclinedPlaneWindow";

    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = className;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);

    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"MyPhysicsEngine - GDI Inclined Plane",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        900,
        640,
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
