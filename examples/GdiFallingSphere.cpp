#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

struct Demo {
    mpe::World world;
    std::vector<std::shared_ptr<mpe::RigidBody>> spheres;
    float simulationTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 70.0f;
    float groundScreenY = 0.0f;
    float originScreenX = 0.0f;
};

Demo g_demo;
LARGE_INTEGER g_frequency{};
LARGE_INTEGER g_lastCounter{};
float g_accumulator = 0.0f;

Demo createDemo() {
    Demo demo;

    const std::vector<mpe::Vec3> initialPositions = {
        mpe::Vec3(0.0f, 5.0f, 0.0f),
        mpe::Vec3(0.0f, 6.6f, 0.0f),
        mpe::Vec3(0.0f, 8.2f, 0.0f)
    };

    for (const mpe::Vec3& position : initialPositions) {
        auto sphereShape = std::make_shared<mpe::SphereShape>(0.5f);
        auto sphere = std::make_shared<mpe::RigidBody>(
            sphereShape,
            1.0f,
            position,
            mpe::Vec3(0.0f, 0.0f, 0.0f));

        demo.world.addBody(sphere);
        demo.spheres.push_back(sphere);
    }

    return demo;
}

View makeView(const RECT& clientRect) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    View view;
    view.pixelsPerMeter = std::max(45.0f, static_cast<float>(height - 130) / 6.0f);
    view.groundScreenY = static_cast<float>(height - 70);
    view.originScreenX = static_cast<float>(width) * 0.5f;
    return view;
}

POINT worldToScreen(const mpe::Vec3& position, const View& view) {
    POINT point{};
    point.x = static_cast<LONG>(view.originScreenX + position.x * view.pixelsPerMeter);
    point.y = static_cast<LONG>(view.groundScreenY - position.y * view.pixelsPerMeter);
    return point;
}

HBRUSH makeBrush(COLORREF color) {
    return CreateSolidBrush(color);
}

HPEN makePen(COLORREF color, int width = 1) {
    return CreatePen(PS_SOLID, width, color);
}

void resetDemo() {
    g_demo = createDemo();
    g_accumulator = 0.0f;
    QueryPerformanceCounter(&g_lastCounter);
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

    HPEN gridPen = makePen(RGB(188, 198, 202));
    HGDIOBJ oldPen = SelectObject(backDc, gridPen);
    for (int i = 0; i <= 6; ++i) {
        const int y = static_cast<int>(view.groundScreenY - static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, 0, y, nullptr);
        LineTo(backDc, width, y);
    }
    SelectObject(backDc, oldPen);
    DeleteObject(gridPen);

    RECT groundRect{0, static_cast<LONG>(view.groundScreenY), static_cast<LONG>(width), static_cast<LONG>(height)};
    HBRUSH groundBrush = makeBrush(RGB(98, 138, 96));
    FillRect(backDc, &groundRect, groundBrush);
    DeleteObject(groundBrush);

    HPEN groundPen = makePen(RGB(36, 68, 48), 4);
    oldPen = SelectObject(backDc, groundPen);
    MoveToEx(backDc, 0, static_cast<int>(view.groundScreenY), nullptr);
    LineTo(backDc, width, static_cast<int>(view.groundScreenY));
    SelectObject(backDc, oldPen);
    DeleteObject(groundPen);

    const COLORREF fillColors[] = {
        RGB(215, 82, 72),
        RGB(67, 132, 202),
        RGB(234, 181, 76)
    };

    const COLORREF outlineColors[] = {
        RGB(125, 47, 43),
        RGB(37, 75, 122),
        RGB(140, 98, 35)
    };

    for (std::size_t i = 0; i < g_demo.spheres.size(); ++i) {
        const auto& body = g_demo.spheres[i];
        const auto sphereShape = std::static_pointer_cast<mpe::SphereShape>(body->getShape());
        const POINT sphereCenter = worldToScreen(body->getPosition(), view);
        const int sphereRadius = static_cast<int>(sphereShape->radius * view.pixelsPerMeter);

        HBRUSH shadowBrush = makeBrush(RGB(80, 95, 80));
        HGDIOBJ oldBrush = SelectObject(backDc, shadowBrush);
        SelectObject(backDc, GetStockObject(NULL_PEN));
        Ellipse(backDc,
                sphereCenter.x - sphereRadius,
                static_cast<int>(view.groundScreenY + 4),
                sphereCenter.x + sphereRadius,
                static_cast<int>(view.groundScreenY + 16));
        SelectObject(backDc, oldBrush);
        DeleteObject(shadowBrush);

        HBRUSH sphereBrush = makeBrush(fillColors[i % 3]);
        HPEN spherePen = makePen(outlineColors[i % 3], 2);
        oldBrush = SelectObject(backDc, sphereBrush);
        oldPen = SelectObject(backDc, spherePen);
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

    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));
    const char* title = "GdiFallingSphere  |  Press R to reset";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    char status[128]{};
    const auto& trackedSphere = g_demo.spheres.front();
    std::snprintf(status,
                  sizeof(status),
                  "t %.2fs   bodies %zu   first y %.2fm   first vy %.2fm/s",
                  g_demo.simulationTime,
                  g_demo.spheres.size(),
                  trackedSphere->getPosition().y,
                  trackedSphere->getVelocity().y);
    TextOutA(backDc, 16, 42, status, static_cast<int>(std::strlen(status)));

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
    const wchar_t className[] = L"MpeGdiFallingSphereWindow";

    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = className;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);

    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"MyPhysicsEngine - GDI Falling Sphere",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        820,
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
