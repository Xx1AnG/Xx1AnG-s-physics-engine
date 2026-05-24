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

#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

struct Demo {
    mpe::World world;
    std::shared_ptr<mpe::RigidBody> box;
    float simulationTime = 0.0f;
};

struct View {
    float pixelsPerMeter = 100.0f;
    float originScreenX = 0.0f;
    float originScreenY = 0.0f;
};

Demo g_demo;
LARGE_INTEGER g_frequency{};
LARGE_INTEGER g_lastCounter{};
float g_accumulator = 0.0f;
bool g_paused = false;

HBRUSH makeBrush(COLORREF color) {
    return CreateSolidBrush(color);
}

HPEN makePen(COLORREF color, int width = 1) {
    return CreatePen(PS_SOLID, width, color);
}

Demo createDemo() {
    Demo demo;
    demo.world.setGravity(mpe::Vec3());

    auto boxShape = std::make_shared<mpe::BoxShape>(mpe::Vec3(1.1f, 0.45f, 0.45f));
    demo.box = std::make_shared<mpe::RigidBody>(
        boxShape,
        2.0f,
        mpe::Vec3(),
        mpe::Vec3());
    demo.box->setAngularVelocity(mpe::Vec3(0.0f, 0.0f, 1.6f));
    demo.world.addBody(demo.box);

    return demo;
}

void resetDemo() {
    g_demo = createDemo();
    g_accumulator = 0.0f;
    g_paused = false;
    QueryPerformanceCounter(&g_lastCounter);
}

View makeView(const RECT& clientRect) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    View view;
    view.pixelsPerMeter = std::max(80.0f, static_cast<float>(std::min(width, height)) / 5.2f);
    view.originScreenX = static_cast<float>(width) * 0.5f;
    view.originScreenY = static_cast<float>(height) * 0.56f;
    return view;
}

POINT worldToScreen(const mpe::Vec3& position, const View& view) {
    POINT point{};
    point.x = static_cast<LONG>(view.originScreenX + position.x * view.pixelsPerMeter);
    point.y = static_cast<LONG>(view.originScreenY - position.y * view.pixelsPerMeter);
    return point;
}

void stepSimulation(float frameTime) {
    if (g_paused) {
        return;
    }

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

void drawGrid(HDC backDc, const RECT& clientRect, const View& view) {
    const int width = clientRect.right - clientRect.left;
    const int height = clientRect.bottom - clientRect.top;

    HPEN gridPen = makePen(RGB(198, 207, 210));
    HGDIOBJ oldPen = SelectObject(backDc, gridPen);

    for (int i = -3; i <= 3; ++i) {
        const int x = static_cast<int>(view.originScreenX + static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, x, 84, nullptr);
        LineTo(backDc, x, height);

        const int y = static_cast<int>(view.originScreenY - static_cast<float>(i) * view.pixelsPerMeter);
        MoveToEx(backDc, 0, y, nullptr);
        LineTo(backDc, width, y);
    }

    SelectObject(backDc, oldPen);
    DeleteObject(gridPen);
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

void drawRotatedBox(HDC backDc, const View& view) {
    const auto boxShape = std::static_pointer_cast<mpe::BoxShape>(g_demo.box->getShape());
    const mpe::Vec3 center = g_demo.box->getPosition();
    const mpe::Vec3 half = boxShape->halfExtents;

    const mpe::Vec3 localCorners[4] = {
        mpe::Vec3(-half.x, -half.y, 0.0f),
        mpe::Vec3(half.x, -half.y, 0.0f),
        mpe::Vec3(half.x, half.y, 0.0f),
        mpe::Vec3(-half.x, half.y, 0.0f)
    };

    POINT corners[4]{};
    for (int i = 0; i < 4; ++i) {
        corners[i] = worldToScreen(center + g_demo.box->getOrientation().rotate(localCorners[i]), view);
    }

    HBRUSH boxBrush = makeBrush(RGB(105, 124, 150));
    HPEN boxPen = makePen(RGB(40, 54, 75), 3);
    HGDIOBJ oldBrush = SelectObject(backDc, boxBrush);
    HGDIOBJ oldPen = SelectObject(backDc, boxPen);
    Polygon(backDc, corners, 4);
    SelectObject(backDc, oldPen);
    SelectObject(backDc, oldBrush);
    DeleteObject(boxPen);
    DeleteObject(boxBrush);

    const POINT screenCenter = worldToScreen(center, view);
    const POINT localX = worldToScreen(center + g_demo.box->getOrientation().rotate(mpe::Vec3(1.25f, 0.0f, 0.0f)), view);
    const POINT localY = worldToScreen(center + g_demo.box->getOrientation().rotate(mpe::Vec3(0.0f, 0.75f, 0.0f)), view);
    drawVector(backDc, screenCenter, localX, RGB(190, 60, 55), 4);
    drawVector(backDc, screenCenter, localY, RGB(58, 116, 187), 4);

    HBRUSH centerBrush = makeBrush(RGB(245, 241, 225));
    oldBrush = SelectObject(backDc, centerBrush);
    SelectObject(backDc, GetStockObject(NULL_PEN));
    Ellipse(backDc,
            screenCenter.x - 5,
            screenCenter.y - 5,
            screenCenter.x + 5,
            screenCenter.y + 5);
    SelectObject(backDc, oldBrush);
    DeleteObject(centerBrush);
}

void drawTextOverlay(HDC backDc) {
    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));

    const char* title = "GdiRotatingBox  |  Press R to reset  |  Space to pause";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    const mpe::Vec3& angularVelocity = g_demo.box->getAngularVelocity();
    const auto& orientation = g_demo.box->getOrientation();

    char status[192]{};
    std::snprintf(status,
                  sizeof(status),
                  "t %.2fs   wz %.2frad/s   q(%.2f, %.2f, %.2f, %.2f)%s",
                  g_demo.simulationTime,
                  angularVelocity.z,
                  orientation.w,
                  orientation.x,
                  orientation.y,
                  orientation.z,
                  g_paused ? "   paused" : "");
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
    drawRotatedBox(backDc, view);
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
        } else if (wParam == VK_SPACE) {
            g_paused = !g_paused;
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
    const wchar_t className[] = L"MpeGdiRotatingBoxWindow";

    WNDCLASSW windowClass{};
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.lpszClassName = className;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);

    RegisterClassW(&windowClass);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"MyPhysicsEngine - GDI Rotating Box",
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
