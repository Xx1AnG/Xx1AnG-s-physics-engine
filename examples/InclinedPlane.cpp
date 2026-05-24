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

    // A tilted plane: dot(normal, point) = offset.
    // The upward/right normal makes gravity push the sphere down the slope.
    auto planeShape = std::make_shared<PlaneShape>(Vec3(0.3f, 1.0f, 0.0f), 0.0f);
    auto plane = std::make_shared<RigidBody>(
        planeShape,
        0.0f,
        Vec3(),
        Vec3(),
        true);
    world.addBody(plane);

    auto sphereShape = std::make_shared<SphereShape>(0.5f);
    auto sphere = std::make_shared<RigidBody>(
        sphereShape,
        1.0f,
        Vec3(0.0f, 5.0f, 0.0f),
        Vec3(0.0f, 0.0f, 0.0f));
    world.addBody(sphere);

    const float dt = 0.001f;
    const float totalTime = 4.0f;
    const float printInterval = 0.1f;

    float time = 0.0f;
    float nextPrintTime = 0.0f;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "time\tposition.x\tposition.y\tvelocity.x\tvelocity.y\tdistanceToPlane\n";

    while (time <= totalTime) {
        if (time + 0.5f * dt >= nextPrintTime) {
            const Vec3& position = sphere->getPosition();
            const Vec3& velocity = sphere->getVelocity();
            const float distanceToPlane = position.dot(planeShape->normal) - planeShape->offset;

            std::cout << time << '\t'
                      << position.x << '\t'
                      << position.y << '\t'
                      << velocity.x << '\t'
                      << velocity.y << '\t'
                      << distanceToPlane << '\n';
            nextPrintTime += printInterval;
        }

        world.step(dt);
        time += dt;
    }

    return 0;
}
