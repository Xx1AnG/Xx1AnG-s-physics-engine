# MyPhysicsEngine

A minimal C++17 physics engine framework.

The current version supports dynamic spheres, boxes, and capsules falling under
gravity, colliding with static planes, static/dynamic boxes, capsules, and other
spheres.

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

## Physics Regression / Stability Tests

`MpeTests` also contains headless stability regression scenes. These tests run
small worlds for a fixed number of steps and check metrics instead of pixels:

- maximum contact penetration after the warmup window,
- final maximum linear speed,
- final maximum angular speed,
- final awake/sleeping body counts,
- final contact count.

Current regression scenes cover:

- sphere stack on a plane,
- box stack on a static box,
- horizontal capsule resting on a platform,
- mixed sphere/box/capsule scene with static ramps and shelves.

These tests are meant to catch obvious solver regressions: deep penetration,
exploding velocities, lost support contacts, or bodies that fail to settle in a
simple rest scene. They do not prove the engine is physically exact.

When adding a new scene, add a focused test in `tests/MpeTests.cpp` using
`runStabilityRegression(world, steps, dt, warmupSteps)`. Start with a simple
expected outcome:

- Resting scene: final speed near zero, all dynamic bodies sleeping, support
  contacts still present, and max warmup penetration below a small threshold.
- Moving scene: velocity must stay bounded, penetration must stay bounded, and
  the scene must keep plausible contacts without numerical explosion.
- Sliding/low-friction scene: do not require sleeping; check bounded
  penetration and bounded speed instead.

Use the GDI viewer for visual diagnosis, but keep the regression test as the
source of truth for whether a later code change broke the scene.

## Build Visual Example

### Win32 GDI Viewer Recommended On Windows

On Windows, the recommended viewers use the Win32 GDI
API and does not depend on OpenGL or raylib. This is the safest visual path on
machines where raylib/OpenGL has driver or windowing issues.

To visualize several moving boxes and spheres in one scene:

```powershell
cmake -S . -B build
cmake --build build --config Release --target GdiMixedShapes
.\build\Release\GdiMixedShapes.exe
```

`GdiMixedShapes` includes a ground plane, static box obstacles, moving spheres,
moving capsules, and moving oriented boxes. Press `1`-`8` to switch between
mixed, sphere-sphere, sphere-box, box-plane, box-box face, box-box edge,
capsules, and capsule torque scenes. The viewer starts in a clean x-y debug
view because the demo bodies are centered on the z=0 lane; this is the least
misleading view for checking contacts. Press `P` to switch to the optional
lightweight 2.5D sketch projection. Boxes, spheres, and capsules keep single
clean silhouettes in that mode; boxes only add a subtle offset shadow and z-axis
marker instead of fake 3D faces, so the debug view does not imply contacts that
are not present.
Press `D` to toggle AABB/contact normal/contact point debug overlay, `F` to
toggle contact labels with penetration depth, feature ids, broadphase pair
lifetime, and cached normal/tangent impulses (`jn`/`jt`), `V` to toggle
velocity vectors, `S` to toggle sleeping, `[`/`]` to decrease/increase the
global friction scale, `-`/`+` to decrease/increase the global restitution
scale, `0` to reset those tuning scales, `Space` to pause, and `R` to reset.
Material tuning controls recreate the current scene and `R` keeps the current
tuning values. Sleeping dynamic bodies are drawn in muted gray. Contacts with
penetration deeper than `0.02m` are highlighted in red as penetration warnings.

To visualize the focused falling-sphere scene:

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
2. Apply gravity to awake dynamic bodies.
3. Use broadphase candidate pairs, then detect contacts and generate contact
   manifolds for box-plane, box-box, and capsule-plane pairs.
4. Build dynamic contact islands, waking sleeping bodies if their island
   contains an awake body.
5. Build a `SolverContext` from the current `WorldSettings`, then solve active
   islands independently.
6. Optionally apply penalty-based contact forces per active island when
   `penaltyForcesEnabled` is true.
7. Integrate awake linear/angular velocities from gravity, optional penalty
   forces, and damping.
8. Warm-start each active island with cached normal/tangent impulses from the
   previous frame.
9. Apply weighted normal and friction impulses per island for the configured
   velocity solver iteration count.
10. Integrate awake positions and orientations with the solved velocities.
11. Re-detect contacts and iteratively solve split impulse position correction
   per awake island.
12. Apply one final per-island impulse pass to remove residual inward contact
   velocity.
13. Put quiet islands to sleep when their bodies stay below the configured
    linear/angular velocity thresholds long enough.

## Shapes

- `SphereShape(radius)` represents a finite dynamic or static sphere.
- `PlaneShape(normal, offset)` represents an infinite plane:
  `dot(normal, point) = offset`.
- `BoxShape(halfExtents)` represents a box in the rigid body's local space.
  The body's orientation turns it into an OBB in world space.
- `CapsuleShape(radius, halfHeight)` represents a capsule whose inner segment
  runs along the rigid body's local Y axis. The body's orientation rotates the
  capsule segment in world space.

The ground in the examples is now a static `RigidBody` with a `PlaneShape`
instead of a special `World::groundY` value.

## Broadphase

The first broadphase layer is intentionally compact:

- `AABB` stores finite shape bounds and overlap tests.
- `computeAABB()` supports spheres, oriented boxes, and capsules.
- Infinite planes do not produce finite AABBs and are passed through as
  plane-body candidate pairs.
- Each `RigidBody` owns an explicit monotonic `BodyId`, used by caches and
  stable ordering instead of raw pointer identity.
- `RigidBody` owns a collision `layer` and `mask`. A candidate pair is kept
  only when `A.mask & B.layer` and `B.mask & A.layer` are both non-zero.
- `Broadphase::computePairs()` uses a single-axis sweep-and-prune pass on
  finite shape AABBs, then performs a full AABB overlap check before
  narrowphase collision detection.
- `BroadphaseCache` keeps finite-body proxies between frames, updates their
  AABBs, maintains SAP order with insertion sort, and tracks pair lifetime
  using explicit body ids.
- `World` owns a `BroadphaseCache` for the main step. Internal post-integration
  correction passes still use the stateless broadphase path so pair lifetime is
  advanced once per simulation step.

This keeps the broadphase/narrowphase boundary explicit while avoiding a full
finite-body pair loop.

## Collision Filtering

Every `RigidBody` starts on `kDefaultCollisionLayer` with
`kAllCollisionLayers` as its mask, so existing examples keep colliding by
default.

Use `setCollisionLayer()`, `setCollisionMask()`, or `setCollisionFilter()` to
control which bodies can generate contacts:

```cpp
player->setCollisionFilter(0x00000002u, 0x00000001u);
ground->setCollisionFilter(0x00000001u, 0x00000002u);
```

The rule is reciprocal: body A must allow body B's layer, and body B must allow
body A's layer. Filtering happens in broadphase, before narrowphase contact
generation, so filtered pairs do not create contacts, islands, warm-start cache
entries, or solver work.

## Sleeping And Islands

`IslandBuilder` groups dynamic bodies connected by contacts. Static bodies are
not island nodes, but their contacts are attached to the dynamic body's island.
If any body in an island is awake, the whole island wakes and participates in
solving. If every dynamic body in an island is already sleeping, the island is
skipped by gravity, solving, and integration.

After solving, `World` checks each island. If all bodies remain below the
linear and angular sleep thresholds, and contact points also have very low
relative velocity, for `sleepTimeThreshold` seconds, the whole island sleeps and
velocities are zeroed. A sleeping body wakes when it is moved, given non-zero
velocity, receives an external force, or touches an awake body in the same
island.

## Materials

Each `RigidBody` owns a `Material`:

- `stiffness` controls penalty spring strength.
- `damping` controls normal contact damping.
- `restitution` controls normal bounce in the impulse solver.
- `friction` is kept as a backward-compatible alias for dynamic friction.
- `staticFriction` controls the maximum tangent impulse used to stop small
  sliding motion.
- `dynamicFriction` controls the sliding friction clamp once the static limit
  is exceeded.
- `rollingFriction` controls contact-based damping of angular velocity tangent
  to the contact plane.

The penalty solver combines contact materials and uses `stiffness` and
`damping` when computing normal contact force, but `World` keeps penalty forces
disabled by default. Enable `WorldSettings::penaltyForcesEnabled` and tune
`penaltyForceScale` only when you want spring-damper forces as an auxiliary
stabilizer. The impulse solver uses `restitution` for immediate normal velocity
response, then tries static friction first and falls back to dynamic friction
when the tangent impulse needed to stop sliding exceeds the static limit. It
also applies `rollingFriction` to reduce rolling spin only while a body is in
contact. Split impulse is used by default for post-integration penetration
correction: it solves pseudo velocities and then applies those pseudo velocities
to position/orientation, without changing the real linear or angular velocities.
The older direct position solver remains available as a fallback.

The impulse solver can also use a small `ContactImpulseCache`. `World` owns this
cache and warm-starts contacts by reapplying the previous frame's accumulated
normal and tangent impulses before solving the current frame. Cache keys are
based on explicit body ids plus `ContactFeature` ids when available, with
quantized contact point and normal kept as a fallback for contacts that do not
yet have a stable feature id. `makeContactId()` exposes the same identity idea
as a compact debug/cache id for a single contact.

Internally, the impulse path is now organized as a small constraint-solver
pipeline. Contacts are first converted into `ContactConstraint` rows, dynamic
bodies are cached as lightweight `SolverBody` entries, and the current backend
solves those rows with the existing Sequential Impulse / PGS iteration model.
Before building constraints, contacts are sorted by explicit body id pair,
feature id, and quantized point/normal fallback data. This makes solver results
less sensitive to broadphase or manifold insertion order while leaving the
public contact list unchanged.
For eligible two-point box-plane and box-box face manifolds, the backend solves
the coupled normal impulses as a tiny 2x2 block instead of treating each point
as an isolated scalar row. The same two-point manifold can also use a bounded
2x2 block friction solve along a shared tangent direction, so contact-point
sliding is reduced without treating the two friction rows as fully independent.
The split impulse backend uses the same workspace but operates on separate
pseudo velocities. This keeps the public `ImpulseSolver` API stable while
making later backends such as joint solving or alternative solver algorithms
easier to add.

`World` now dispatches velocity, position, and final cleanup solves per island.
The shared `SolverContext` carries the timestep, a solver-only settings snapshot,
and the optional warm-start cache into those per-island calls. This keeps solver
configuration out of individual backends and makes later per-island ordering or
parallel solving easier to add.

`World` stores simulation-level knobs in `WorldSettings`:

- `gravity` controls the acceleration applied to dynamic bodies.
- `velocityIterations` controls how many impulse-solver passes run before
  integration.
- `positionIterations` controls how many correction passes run after
  integration.
- `positionCorrectionPercent` controls how much penetration is corrected per
  pass, clamped to `[0, 1]` by `World::setSettings()`.
- `positionPenetrationSlop` leaves a small tolerated penetration to reduce
  jitter.
- `splitImpulseEnabled` selects split impulse penetration correction when true,
  and the older direct position solver fallback when false.
- `penaltyForcesEnabled` enables optional spring-damper contact forces before
  velocity integration. It is disabled by default.
- `penaltyForceScale` scales those optional penalty forces.
- `warmStarting` enables cached contact impulses across frames.
- `warmStartScale` scales cached impulses before applying them, clamped to
  `[0, 1]`.
- `sleepingEnabled` enables island-level sleeping.
- `sleepLinearVelocityThreshold` and `sleepAngularVelocityThreshold` define the
  quiet velocity range.
- `sleepTimeThreshold` defines how long an island must stay quiet before it
  sleeps.

`World::setSettings()` updates all settings at once. The older convenience
methods such as `setGravity()` and `setPositionIterations()` are still kept and
write into the same settings object.

`World::getStats()` returns statistics from the most recent `step()`:

- `broadphasePairs`: candidate pairs from the initial broadphase pass.
- `broadphaseProxies`: finite-body proxies active in the cached SAP.
- `broadphaseProxyInsertions` and `broadphaseProxyRemovals`: proxy cache
  membership changes.
- `broadphaseNewPairs`, `broadphasePersistentPairs`, `broadphaseRemovedPairs`:
  pair lifetime changes in the cached broadphase.
- `broadphaseFinitePairChecks`: finite proxy overlap checks after the x-axis
  sweep.
- `broadphaseFilteredPairs`: plane or AABB-overlapping pairs rejected by
  collision layer/mask rules.
- `broadphaseSortSwaps`: insertion-sort movement needed to restore SAP order.
- `broadphaseMaxPairLifetime` and `broadphaseAveragePairLifetime`: current
  pair lifetime summary.
- `contacts`: contacts generated from those initial pairs.
- `penaltyContacts`: contacts processed by the optional penalty-force pass.
- `velocityIterations`: velocity solver passes that actually ran.
- `velocityContacts`: contacts processed by the velocity solver across passes.
- `velocityIslandSolves`: active islands solved by the velocity solver.
- `velocityNormalBlockSolves`: two-point normal manifold blocks solved by the
  velocity solver.
- `velocityFrictionBlockSolves`: two-point friction manifold blocks solved by
  the velocity solver.
- `positionIterations`: position correction passes that actually ran.
- `positionContacts`: contacts processed during position correction.
- `positionIslandSolves`: awake islands solved during position correction.
- `postPositionContacts`: contacts remaining after position correction.
- `postPositionIslandSolves`: islands solved by the final cleanup impulse pass.
- `postPositionNormalBlockSolves`: two-point normal manifold blocks solved by
  the final cleanup impulse pass.
- `postPositionFrictionBlockSolves`: two-point friction manifold blocks solved
  by the final cleanup impulse pass.
- `warmStartedContacts`: contacts that received a cached impulse this step.
- `cachedImpulses`: active contact impulse cache entries after pruning.
- `islands`, `activeIslands`, `sleepingIslands`: island counts from the current
  step.
- `awakeBodies`, `sleepingBodies`, `wokenBodies`, `bodiesPutToSleep`: sleep
  state counters.

## Contact Manifolds

`Contact` stores a world-space point, normal, penetration depth, and weight.
Single-point contacts keep weight `1.0`. Multi-point manifolds distribute weight
across contact points so the solver does not multiply the total force simply
because more points were generated.

After each body-pair narrowphase pass, `detectContacts()` performs a small
contact reduction pass: near-duplicate points or duplicate feature ids are
merged, each manifold is capped at four contacts, the deepest contact is kept
first, and the remaining contacts are chosen for spread in the tangent plane.
Weights are normalized again after reduction.

Current manifold support:

- Box-plane: uses penetrating box corners projected onto the plane.
- Box-box: uses OBB-vs-OBB SAT for detection, SAT face clipping for face-face
  manifolds, and closest-edge points for edge-edge manifolds.
- Capsule-plane: uses capsule endpoint spheres projected onto the plane, so a
  horizontal capsule can rest on two points.
- Capsule-box: clips the capsule side axis against the box reference face for
  side-face manifolds, and against near-parallel box edges for side-edge
  manifolds, while keeping endpoint contacts and a single analytic fallback for
  point-like hits.
- Capsule-capsule: parallel overlapping capsules can generate two contacts
  across the overlapping segment interval.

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
- Capsule: approximate diagonal inertia for a uniform-density capsule,
  including the hemisphere centroid offset term
- Static bodies and planes: zero inverse inertia
- Dynamic bodies expose a world-space inverse inertia matrix computed from the
  current orientation

## Current Limitations

- Rotation state, angular integration, and angular collision impulses exist.
- Sphere, infinite plane, oriented box, and capsule shapes are implemented.
- Sphere-plane, sphere-sphere, sphere-OBB, sphere-capsule, capsule-plane,
  capsule-OBB, capsule-capsule, OBB-plane, and OBB-OBB collision are
  implemented.
- Box contacts use orientation and can generate multiple contact points.
  Capsule-plane, capsule-box side-face/side-edge clipping, and parallel
  capsule-capsule contacts can also generate small manifolds.
- Broadphase uses a cached single-axis SAP in `World`, but it still sweeps only
  one axis.
- Sleeping and contact islands are used by the solver pipeline, but joints are
  not part of island construction yet.
- Persistent contact feature ids are implemented for the common sphere, plane,
  and box contact paths. Sphere-box contacts use face/edge/corner topology on
  the box side, and box-box face clipping stores topological clipped
  vertex/edge/face feature ids for both bodies. Capsule contacts use stable
  start endpoint, end endpoint, side, capsule-box clipped boundary, and box
  edge/corner feature ids.
- Rendering is example-only; the physics engine has no renderer abstraction yet.
- The raylib example may be unreliable on machines with problematic OpenGL
  drivers; use `GdiFallingSphere` on Windows when that happens.
- The default contact response is impulse plus split impulse position
  correction. Penalty force is now optional, but solver parameters and timestep
  still affect stability and bounce behavior.
- The velocity solver has first 2-point normal and tangent block paths for
  box-plane and box-box face manifolds, but larger manifolds and full 3D
  friction cones are still approximated.
- Rolling friction is a simple contact-space angular damping term, not a full
  rolling constraint model.
- OBB-OBB manifolds use SAT face clipping for face-face contacts and a
  dedicated closest-edge fallback for edge-edge contacts.
- Inertia is still authored as a local diagonal tensor for the current built-in
  shapes; capsule inertia is approximate and arbitrary local inertia tensors
  and center-of-mass offsets are not implemented yet.

## Recommended Next Steps

1. Add joint constraints to reuse the solver workspace for non-contact
   constraints.
2. Add runtime debug controls for solver parameters such as iteration count,
   warm-start scale, and friction.
3. Extend friction-cone refinement beyond the current two-point shared-tangent
   approximation.
