#include <iomanip>
#include <iostream>
#include <memory>

#include "mpe/Core/RigidBody.h"
#include "mpe/Core/Shape.h"
#include "mpe/Core/World.h"
#include "mpe/Math/Vec3.h"

int main() {
    using namespace mpe;

    World world;

    auto groundShape = std::make_shared<PlaneShape>(Vec3(0.0f, 1.0f, 0.0f), 0.0f);
    auto ground = std::make_shared<RigidBody>(
        groundShape,
        0.0f,
        Vec3(),
        Vec3(),
        true);
    world.addBody(ground);

    auto staticBoxShape = std::make_shared<BoxShape>(Vec3(1.0f, 0.5f, 1.0f));
    auto staticBox = std::make_shared<RigidBody>(
        staticBoxShape,
        0.0f,
        Vec3(0.0f, 0.5f, 0.0f),
        Vec3(),
        true);
    world.addBody(staticBox);

    auto dynamicBoxShape = std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f));
    auto dynamicBox = std::make_shared<RigidBody>(
        dynamicBoxShape,
        1.0f,
        Vec3(0.0f, 4.0f, 0.0f),
        Vec3());
    world.addBody(dynamicBox);

    const float staticBoxTopY = staticBox->getPosition().y + staticBoxShape->halfExtents.y;
    const float expectedRestY = staticBoxTopY + dynamicBoxShape->halfExtents.y;
    const float dt = 0.001f;
    const float totalTime = 4.0f;
    const float printInterval = 0.1f;

    float time = 0.0f;
    float nextPrintTime = 0.0f;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "staticBoxTopY=" << staticBoxTopY
              << " expectedDynamicBoxRestY=" << expectedRestY << '\n';
    std::cout << "time\tposition.y\tvelocity.y\n";

    while (time <= totalTime) {
        if (time + 0.5f * dt >= nextPrintTime) {
            std::cout << time << '\t'
                      << dynamicBox->getPosition().y << '\t'
                      << dynamicBox->getVelocity().y << '\n';
            nextPrintTime += printInterval;
        }

        world.step(dt);
        time += dt;
    }

    return 0;
}
