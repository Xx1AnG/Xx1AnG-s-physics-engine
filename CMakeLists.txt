cmake_minimum_required(VERSION 3.15)

project(MyPhysicsEngine
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MPE_BUILD_RAYLIB_EXAMPLE "Build the raylib visual example" OFF)

add_library(mpe
    src/Core/RigidBody.cpp
    src/Core/World.cpp
    src/Core/Contact.cpp
    src/Collision/CollisionDetection.cpp
    src/Solver/PenaltySolver.cpp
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
