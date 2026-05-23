# MyPhysicsEngine

A minimal C++17 physics engine framework.

The current version simulates dynamic spheres falling under gravity, colliding
with a static ground plane, and colliding with each other.

The core physics library does not depend on any rendering library. The optional
raylib viewer is kept in `examples/VisualFallingSphere.cpp`.

## Build Console Example

From the project root:

```powershell
cmake -S . -B build
cmake --build build --config Debug --target FallingSphere
```

On Windows with a multi-config generator, the executable may be placed under a
configuration directory such as `build/Debug/FallingSphere.exe`.

## Run Console Example

```powershell
.\build\Debug\FallingSphere.exe
```

For single-config generators:

```powershell
.\build\FallingSphere.exe
```

## Build Visual Example

### Win32 GDI Viewer Recommended On Windows

On Windows, the recommended viewer is `GdiFallingSphere`. It uses the Win32 GDI
API and does not depend on OpenGL or raylib. This is the safest visual path on
machines where raylib/OpenGL has driver or windowing issues.

```powershell
cmake -S . -B build
cmake --build build --config Release --target GdiFallingSphere
.\build\Release\GdiFallingSphere.exe
```

### Raylib Viewer Optional

The raylib viewer is kept as an optional experimental path. Only the example
links against raylib; the physics library target `mpe` remains
renderer-independent.

Install raylib first. One common Windows option is vcpkg:

```powershell
vcpkg install raylib:x64-windows
```

Then configure the optional viewer:

```powershell
cmake -S . -B build-raylib -DMPE_BUILD_RAYLIB_EXAMPLE=ON -DCMAKE_TOOLCHAIN_FILE=C:\path\to\vcpkg\scripts\buildsystems\vcpkg.cmake
cmake --build build-raylib --config Debug --target VisualFallingSphere
```

Run it:

```powershell
.\build-raylib\Debug\VisualFallingSphere.exe
```

If raylib is already discoverable by CMake, the toolchain argument is not
needed:

```powershell
cmake -S . -B build-raylib -DMPE_BUILD_RAYLIB_EXAMPLE=ON
```

## Simulation Pipeline

Each `World::step(dt)` performs:

1. Clear accumulated forces.
2. Apply gravity to dynamic bodies.
3. Detect sphere-ground and sphere-sphere contacts.
4. Apply penalty-based contact forces to one or both bodies.
5. Integrate position and velocity with semi-implicit Euler.
6. Clamp excessive ground penetration so the sphere does not visibly sink.

## Current Limitations

- Translation only; no rotation, torque, angular velocity, or inertia tensor.
- Only sphere shapes are implemented.
- Sphere-ground and sphere-sphere collision are implemented.
- No broadphase collision detection.
- Rendering is example-only; the physics engine has no renderer abstraction yet.
- The raylib example may be unreliable on machines with problematic OpenGL
  drivers; use `GdiFallingSphere` on Windows when that happens.
- The contact response uses a simple penalty model, so parameters and timestep
  affect stability and bounce behavior.

## Recommended Next Steps

1. Introduce material parameters such as restitution and friction.
2. Add broadphase collision detection before scaling to many bodies.
3. Replace or complement the penalty solver with an impulse-based solver.
4. Add rotation and inertia for rigid body dynamics.
5. Add tests for math, integration, and collision behavior.
