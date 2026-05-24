# MyPhysicsEngine

A minimal C++17 physics engine framework.

The current version supports dynamic spheres and boxes falling under gravity,
colliding with static planes, static/dynamic boxes, and other spheres.

The core physics library does not depend on any rendering library. The optional
raylib viewer is kept in `examples/VisualFallingSphere.cpp`.

Detailed architecture, algorithm notes, optimization history, and current
limitations are tracked in `docs/ENGINE_NOTES.md`.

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

## Verify Plane Contacts

`InclinedPlane` uses a tilted static `PlaneShape` and prints the sphere's
position, velocity, and signed distance to the plane. After contact, `x` should
change and `distanceToPlane` should stay near the sphere radius.

```powershell
cmake --build build --config Release --target InclinedPlane
.\build\Release\InclinedPlane.exe
```

## Verify Box Contacts

`BoxObstacle` drops a sphere onto a static axis-aligned box. The sphere should
settle near `boxTopY + sphereRadius`.

```powershell
cmake --build build --config Release --target BoxObstacle
.\build\Release\BoxObstacle.exe
```

`BoxStack` drops a dynamic box onto a static box and verifies the box-box
contact path.

```powershell
cmake --build build --config Release --target BoxStack
.\build\Release\BoxStack.exe
```

## Run Tests

The project includes a small no-dependency test executable registered with
CTest.

```powershell
cmake -S . -B build
cmake --build build --config Release --target MpeTests
ctest --test-dir build -C Release --output-on-failure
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

`GdiFallingSphere` also draws static oriented boxes so sphere-OBB contacts are
visible without requiring raylib/OpenGL. Press `D` to toggle the debug overlay:
AABBs are drawn in dashed cyan, contact manifold points are yellow, and contact
normals are purple. The HUD also shows current broadphase pair and contact
counts plus the last `World::step()` statistics, including warm-start cache
activity.

To visualize the tilted plane verification:

```powershell
cmake --build build --config Release --target GdiInclinedPlane
.\build\Release\GdiInclinedPlane.exe
```

To visualize angular impulse and friction-driven spin:

```powershell
cmake --build build --config Release --target GdiRollingSphere
.\build\Release\GdiRollingSphere.exe
```

`GdiRollingSphere` draws a marker line on the sphere. When the sphere hits the
ground with horizontal velocity, contact friction produces angular velocity and
the marker rotates.

To visualize quaternion orientation on a box:

```powershell
cmake --build build --config Release --target GdiRotatingBox
.\build\Release\GdiRotatingBox.exe
```

`GdiRotatingBox` draws a dynamic box using `RigidBody::orientation`.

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
3. Use broadphase candidate pairs, then detect contacts and generate contact
   manifolds for box-plane and box-box pairs.
4. Warm-start persistent contacts with cached normal/tangent impulses from the
   previous frame.
5. Apply weighted normal and friction impulses at contact points.
6. Apply penalty-based contact forces to one or both bodies.
7. Integrate position and velocity with semi-implicit Euler.
8. Re-detect contacts and iteratively solve position constraints to reduce
   penetration for all supported contact pairs.
9. Apply one final impulse pass to remove residual inward contact velocity.

## Shapes

- `SphereShape(radius)` represents a finite dynamic or static sphere.
- `PlaneShape(normal, offset)` represents an infinite plane:
  `dot(normal, point) = offset`.
- `BoxShape(halfExtents)` represents a box in the rigid body's local space.
  The body's orientation turns it into an OBB in world space.

The ground in the examples is now a static `RigidBody` with a `PlaneShape`
instead of a special `World::groundY` value.

## Broadphase

The first broadphase layer is intentionally compact:

- `AABB` stores finite shape bounds and overlap tests.
- `computeAABB()` supports spheres and oriented boxes.
- Infinite planes do not produce finite AABBs and are passed through as
  plane-body candidate pairs.
- `Broadphase::computePairs()` uses a single-axis sweep-and-prune pass on
  finite shape AABBs, then performs a full AABB overlap check before
  narrowphase collision detection.

This keeps the broadphase/narrowphase boundary explicit while avoiding a full
finite-body pair loop.

## Materials

Each `RigidBody` owns a `Material`:

- `stiffness` controls penalty spring strength.
- `damping` controls normal contact damping.
- `restitution` controls normal bounce in the impulse solver.
- `friction` controls linear tangential impulse in the impulse solver.
- `rollingFriction` controls contact-based damping of angular velocity tangent
  to the contact plane.

The current penalty solver combines contact materials and uses `stiffness` and
`damping` when computing normal contact force. The impulse solver uses
`restitution` for immediate normal velocity response and `friction` to reduce
tangential relative velocity. It also applies `rollingFriction` to reduce
rolling spin only while a body is in contact. The position solver applies
inverse-mass-weighted translation corrections after integration so contacts do
not rely on plane-specific clamps.

The impulse solver can also use a small `ContactImpulseCache`. `World` owns this
cache and warm-starts contacts by reapplying the previous frame's accumulated
normal and tangent impulses before solving the current frame. Cache keys are
based on body pointers plus quantized contact point and normal, which is simple
but not as robust as future feature-id based contact matching.

`World` stores simulation-level knobs in `WorldSettings`:

- `gravity` controls the acceleration applied to dynamic bodies.
- `positionIterations` controls how many correction passes run after
  integration.
- `positionCorrectionPercent` controls how much penetration is corrected per
  pass, clamped to `[0, 1]` by `World::setSettings()`.
- `positionPenetrationSlop` leaves a small tolerated penetration to reduce
  jitter.
- `warmStarting` enables cached contact impulses across frames.
- `warmStartScale` scales cached impulses before applying them, clamped to
  `[0, 1]`.

`World::setSettings()` updates all settings at once. The older convenience
methods such as `setGravity()` and `setPositionIterations()` are still kept and
write into the same settings object.

`World::getStats()` returns statistics from the most recent `step()`:

- `broadphasePairs`: candidate pairs from the initial broadphase pass.
- `contacts`: contacts generated from those initial pairs.
- `positionIterations`: position solver passes that actually ran.
- `positionContacts`: contacts processed during position correction.
- `postPositionContacts`: contacts remaining after position correction.
- `warmStartedContacts`: contacts that received a cached impulse this step.
- `cachedImpulses`: active contact impulse cache entries after pruning.

## Contact Manifolds

`Contact` stores a world-space point, normal, penetration depth, and weight.
Single-point contacts keep weight `1.0`. Multi-point manifolds distribute weight
across contact points so the solver does not multiply the total force simply
because more points were generated.

Current manifold support:

- Box-plane: uses penetrating box corners projected onto the plane.
- Box-box: uses OBB-vs-OBB SAT for detection, SAT face clipping for face-face
  manifolds, and closest-edge points for edge-edge manifolds.

## Rotation

`RigidBody` stores orientation, angular velocity, torque, inertia, and inverse
inertia. Semi-implicit Euler integrates angular velocity and orientation with a
quaternion. The impulse solver now applies impulses at contact points, so
off-center collision and friction impulses can produce angular velocity.
Local diagonal inverse inertia is transformed into world space as
`R * I^-1_local * R^T`, so rotated boxes respond to torque and off-center
impulses according to their current orientation.

Bodies also expose `setLinearDamping(float)` and `setAngularDamping(float)`.
Both default to `0.0`, clamp negative values to zero, and are applied during
semi-implicit Euler integration. This is global damping; contact rolling
resistance should use material `rollingFriction` instead.

Current inertia support:

- Sphere: `I = 2/5 * mass * radius^2`
- Axis-aligned box: diagonal inertia from full box dimensions
- Static bodies and planes: zero inverse inertia
- Dynamic bodies expose a world-space inverse inertia matrix computed from the
  current orientation

## Current Limitations

- Rotation state, angular integration, and angular collision impulses exist.
- Sphere, infinite plane, and oriented box shapes are implemented.
- Sphere-plane, sphere-sphere, sphere-OBB, OBB-plane, and OBB-OBB collision are
  implemented.
- Box contacts use orientation and can generate multiple contact points.
- Broadphase is currently a simple single-axis SAP; it does not yet cache sorted
  proxies across frames.
- Warm starting uses quantized contact points/normals instead of persistent
  feature ids, so cache matching can miss when contact points move a lot.
- Rendering is example-only; the physics engine has no renderer abstraction yet.
- The raylib example may be unreliable on machines with problematic OpenGL
  drivers; use `GdiFallingSphere` on Windows when that happens.
- The contact response is still a simple hybrid of impulse, penalty force, and
  position correction, so parameters and timestep affect stability and bounce
  behavior.
- Rolling friction is a simple contact-space angular damping term, not a full
  rolling constraint model.
- OBB-OBB manifolds use SAT face clipping for face-face contacts and a
  dedicated closest-edge fallback for edge-edge contacts.
- Inertia is still authored as a local diagonal tensor for the current built-in
  shapes; arbitrary local inertia tensors are not implemented yet.

## Recommended Next Steps

1. Cache broadphase proxies across frames so SAP benefits from temporal
   coherence.
2. Add persistent contact feature ids so warm starting can match manifold points
   more reliably.
3. Add sleep/island management so resting scenes cost less and behave more
   calmly.
