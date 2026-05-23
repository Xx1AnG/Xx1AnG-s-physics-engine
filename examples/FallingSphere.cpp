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

    auto sphereShape = std::make_shared<SphereShape>(0.5f);
    auto sphere = std::make_shared<RigidBody>(
        sphereShape,
        1.0f,
        Vec3(0.0f, 5.0f, 0.0f),
        Vec3(0.0f, 0.0f, 0.0f));

    world.addBody(sphere);

    const float dt = 0.001f;
    const float totalTime = 5.0f;
    const float printInterval = 0.05f;

    float time = 0.0f;
    float nextPrintTime = 0.0f;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "time\tposition.y\tvelocity.y\n";

    while (time <= totalTime) {
        if (time + 0.5f * dt >= nextPrintTime) {
            std::cout << time << '\t'
                      << sphere->getPosition().y << '\t'
                      << sphere->getVelocity().y << '\n';
            nextPrintTime += printInterval;
        }

        world.step(dt);
        time += dt;
    }

    return 0;
}
