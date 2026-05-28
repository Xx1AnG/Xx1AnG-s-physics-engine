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

#include "mpe/Collision/AABB.h"
#include "mpe/Collision/Broadphase.h"
#include "mpe/Collision/CollisionDetection.h"
#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

namespace {

struct Demo {
    mpe::World world;
    std::vector<std::shared_ptr<mpe::RigidBody>> spheres;
    std::vector<std::shared_ptr<mpe::RigidBody>> boxes;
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
bool g_showDebugOverlay = true;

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

    auto platformShape = std::make_shared<mpe::BoxShape>(mpe::Vec3(1.4f, 0.25f, 1.0f));
    auto platform = std::make_shared<mpe::RigidBody>(
        platformShape,
        0.0f,
        mpe::Vec3(0.0f, 1.0f, 0.0f),
        mpe::Vec3(),
        true);
    platform->setOrientation(mpe::Quat::fromAxisAngle(mpe::Vec3(0.0f, 0.0f, 1.0f), -0.25f));
    demo.world.addBody(platform);
    demo.boxes.push_back(platform);

    auto sideBlockShape = std::make_shared<mpe::BoxShape>(mpe::Vec3(0.45f, 0.8f, 1.0f));
    auto sideBlock = std::make_shared<mpe::RigidBody>(
        sideBlockShape,
        0.0f,
        mpe::Vec3(2.2f, 0.8f, 0.0f),
        mpe::Vec3(),
        true);
    demo.world.addBody(sideBlock);
    demo.boxes.push_back(sideBlock);

    const std::vector<mpe::Vec3> initialPositions = {
        mpe::Vec3(0.0f, 5.0f, 0.0f),
        mpe::Vec3(-0.5f, 6.6f, 0.0f),
        mpe::Vec3(0.5f, 8.2f, 0.0f)
    };

    for (const mpe::Vec3& position : initialPositions) {
        auto sphereShape = std::make_shared<mpe::SphereShape>(0.5f);
        auto sphere = std::make_shared<mpe::RigidBody>(
            sphereShape,
            1.0f,
            position,
            mpe::Vec3(0.0f, 0.0f, 0.0f));
        sphere->setMaterial(mpe::Material(10000.0f, 80.0f, 0.25f));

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

std::vector<mpe::Contact> collectDebugContacts(std::vector<mpe::BodyPair>& outPairs) {
    const mpe::Broadphase broadphase;
    outPairs = broadphase.computePairs(g_demo.world.getBodies());

    std::vector<mpe::Contact> contacts;
    for (const mpe::BodyPair& pair : outPairs) {
        mpe::detectContacts(*pair.bodyA, *pair.bodyB, contacts);
    }

    return contacts;
}

void drawAABBOverlay(HDC backDc, const View& view, std::size_t& outCount) {
    HPEN aabbPen = CreatePen(PS_DASH, 1, RGB(20, 145, 170));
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
    HPEN normalPen = makePen(RGB(146, 43, 173), 2);
    HBRUSH pointBrush = makeBrush(RGB(246, 233, 77));
    HGDIOBJ oldPen = SelectObject(backDc, normalPen);
    HGDIOBJ oldBrush = SelectObject(backDc, pointBrush);

    for (const mpe::Contact& contact : contacts) {
        const POINT point = worldToScreen(contact.point, view);
        const POINT normalEnd =
            worldToScreen(contact.point + contact.normal.normalized() * 0.45f, view);

        MoveToEx(backDc, point.x, point.y, nullptr);
        LineTo(backDc, normalEnd.x, normalEnd.y);
        Ellipse(backDc, point.x - 4, point.y - 4, point.x + 4, point.y + 4);
    }

    SelectObject(backDc, oldBrush);
    SelectObject(backDc, oldPen);
    DeleteObject(pointBrush);
    DeleteObject(normalPen);
}

void drawDebugOverlay(HDC backDc,
                      const View& view,
                      std::size_t& outAABBCount,
                      std::size_t& outPairCount,
                      std::size_t& outContactCount) {
    std::vector<mpe::BodyPair> pairs;
    const std::vector<mpe::Contact> contacts = collectDebugContacts(pairs);

    drawAABBOverlay(backDc, view, outAABBCount);
    drawContactOverlay(backDc, view, contacts);

    outPairCount = pairs.size();
    outContactCount = contacts.size();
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

    for (const auto& body : g_demo.boxes) {
        const auto boxShape = std::static_pointer_cast<mpe::BoxShape>(body->getShape());
        const mpe::Vec3 halfExtents = boxShape->halfExtents;
        const mpe::Vec3 localCorners[4] = {
            mpe::Vec3(-halfExtents.x, -halfExtents.y, 0.0f),
            mpe::Vec3(halfExtents.x, -halfExtents.y, 0.0f),
            mpe::Vec3(halfExtents.x, halfExtents.y, 0.0f),
            mpe::Vec3(-halfExtents.x, halfExtents.y, 0.0f)
        };

        POINT corners[4]{};
        for (int i = 0; i < 4; ++i) {
            corners[i] = worldToScreen(
                body->getPosition() + body->getOrientation().rotate(localCorners[i]),
                view);
        }

        HBRUSH boxBrush = makeBrush(RGB(104, 117, 133));
        HPEN boxPen = makePen(RGB(45, 55, 68), 2);
        HGDIOBJ oldBrush = SelectObject(backDc, boxBrush);
        oldPen = SelectObject(backDc, boxPen);
        Polygon(backDc, corners, 4);
        SelectObject(backDc, oldPen);
        SelectObject(backDc, oldBrush);
        DeleteObject(boxPen);
        DeleteObject(boxBrush);
    }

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

    std::size_t debugAABBCount = 0;
    std::size_t debugPairCount = 0;
    std::size_t debugContactCount = 0;
    if (g_showDebugOverlay) {
        drawDebugOverlay(backDc, view, debugAABBCount, debugPairCount, debugContactCount);
    }

    SetBkMode(backDc, TRANSPARENT);
    SetTextColor(backDc, RGB(28, 34, 36));
    const char* title = "GdiFallingSphere  |  R reset  |  D debug overlay";
    TextOutA(backDc, 16, 16, title, static_cast<int>(std::strlen(title)));

    char status[128]{};
    const auto& trackedSphere = g_demo.spheres.front();
    std::snprintf(status,
                  sizeof(status),
                  "t %.2fs   spheres %zu   boxes %zu   first y %.2fm   first vy %.2fm/s",
                  g_demo.simulationTime,
                  g_demo.spheres.size(),
                  g_demo.boxes.size(),
                  trackedSphere->getPosition().y,
                  trackedSphere->getVelocity().y);
    TextOutA(backDc, 16, 42, status, static_cast<int>(std::strlen(status)));

    if (g_showDebugOverlay) {
        char debugStatus[160]{};
        std::snprintf(debugStatus,
                      sizeof(debugStatus),
                      "debug: AABB %zu   current pairs %zu   current contacts %zu",
                      debugAABBCount,
                      debugPairCount,
                      debugContactCount);
        TextOutA(backDc, 16, 68, debugStatus, static_cast<int>(std::strlen(debugStatus)));

        const mpe::WorldStats& stats = g_demo.world.getStats();
        char statsStatus[360]{};
        std::snprintf(statsStatus,
                      sizeof(statsStatus),
                      "last step: pairs %zu   contacts %zu   pen %zu   velI %zu   velC %zu   vIsl %zu   nblk %zu/%zu   fblk %zu/%zu   posI %zu   posC %zu   pIsl %zu   post %zu/%zu   warm %zu   cache %zu",
                      stats.broadphasePairs,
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
        TextOutA(backDc, 16, 92, statsStatus, static_cast<int>(std::strlen(statsStatus)));
    }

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
        } else if (wParam == 'D') {
            g_showDebugOverlay = !g_showDebugOverlay;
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
