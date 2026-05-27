cmake_minimum_required(VERSION 3.15)

project(MyPhysicsEngine
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MPE_BUILD_RAYLIB_EXAMPLE "Build the raylib visual example" OFF)
option(MPE_BUILD_TESTS "Build tests" ON)

include(CTest)

add_library(mpe
    src/Core/RigidBody.cpp
    src/Core/World.cpp
    src/Core/Contact.cpp
    src/Core/Island.cpp
    src/Collision/Broadphase.cpp
    src/Collision/CollisionDetection.cpp
    src/Solver/PenaltySolver.cpp
    src/Solver/ConstraintSolver.cpp
    src/Solver/ImpulseSolver.cpp
    src/Solver/PositionSolver.cpp
    src/Integration/SemiImplicitEuler.cpp
)

target_include_directories(mpe
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(FallingSphere
    examples/FallingSphere.cpp
)

target_link_libraries(FallingSphere
    PRIVATE
        mpe
)

add_executable(InclinedPlane
    examples/InclinedPlane.cpp
)

target_link_libraries(InclinedPlane
    PRIVATE
        mpe
)

add_executable(BoxObstacle
    examples/BoxObstacle.cpp
)

target_link_libraries(BoxObstacle
    PRIVATE
        mpe
)

add_executable(BoxStack
    examples/BoxStack.cpp
)

target_link_libraries(BoxStack
    PRIVATE
        mpe
)

if(WIN32)
    add_executable(GdiFallingSphere WIN32
        examples/GdiFallingSphere.cpp
    )

    target_link_libraries(GdiFallingSphere
        PRIVATE
            mpe
            user32
            gdi32
    )

    add_executable(GdiInclinedPlane WIN32
        examples/GdiInclinedPlane.cpp
    )

    target_link_libraries(GdiInclinedPlane
        PRIVATE
            mpe
            user32
            gdi32
    )

    add_executable(GdiRollingSphere WIN32
        examples/GdiRollingSphere.cpp
    )

    target_link_libraries(GdiRollingSphere
        PRIVATE
            mpe
            user32
            gdi32
    )

    add_executable(GdiRotatingBox WIN32
        examples/GdiRotatingBox.cpp
    )

    target_link_libraries(GdiRotatingBox
        PRIVATE
            mpe
            user32
            gdi32
    )

    add_executable(GdiMixedShapes WIN32
        examples/GdiMixedShapes.cpp
    )

    target_link_libraries(GdiMixedShapes
        PRIVATE
            mpe
            user32
            gdi32
    )
endif()

if(MPE_BUILD_RAYLIB_EXAMPLE)
    find_package(raylib CONFIG REQUIRED)

    add_executable(VisualFallingSphere
        examples/VisualFallingSphere.cpp
    )

    target_link_libraries(VisualFallingSphere
        PRIVATE
            mpe
            raylib
    )

    add_executable(RaylibSmokeTest
        examples/RaylibSmokeTest.cpp
    )

    target_link_libraries(RaylibSmokeTest
        PRIVATE
            raylib
    )
endif()

if(MPE_BUILD_TESTS)
    add_executable(MpeTests
        tests/MpeTests.cpp
    )

    target_link_libraries(MpeTests
        PRIVATE
            mpe
    )

    add_test(NAME MpeTests COMMAND MpeTests)
endif()
