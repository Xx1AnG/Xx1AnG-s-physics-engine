# MyPhysicsEngine 工程笔记

Last updated: 2026-05-24

本文档用于记录 MyPhysicsEngine 已实现的功能、核心算法、迭代优化逻辑和当前限制。README 主要保留构建和运行入口；这里记录更完整的设计原因和演进过程。后续每次新增功能或优化求解稳定性，都应该同步更新本文档。

## 当前目标

MyPhysicsEngine 当前目标不是追求完整商用物理引擎，而是逐步搭建一个小型、可读、可扩展的 C++17 刚体物理框架。

当前设计重点：

- 核心物理库不依赖渲染库。
- 先支持少量形状和清晰的求解流程。
- 每次扩展都尽量保持模块边界明确。
- 优先保证算法路径可观察、可测试、可继续迭代。

## 目录结构职责

| 目录 | 职责 | 代表文件 |
|---|---|---|
| `include/mpe/Math` | 数学基础类型 | `Vec3.h`, `Quat.h`, `Mat3.h` |
| `include/mpe/Core` | 刚体、形状、世界、接触、材料、统计和设置 | `RigidBody.h`, `Shape.h`, `World.h`, `Contact.h` |
| `include/mpe/Collision` | Broadphase、AABB、narrowphase 接触检测 | `Broadphase.h`, `AABB.h`, `CollisionDetection.h` |
| `include/mpe/Solver` | 接触响应和位置修正 | `ImpulseSolver.h`, `PenaltySolver.h`, `PositionSolver.h` |
| `include/mpe/Integration` | 数值积分 | `SemiImplicitEuler.h` |
| `examples` | 控制台示例和可视化示例 | `BoxStack.cpp`, `GdiFallingSphere.cpp` |
| `tests` | 无外部依赖的小型测试 | `MpeTests.cpp` |

核心原则：`mpe` 物理库不依赖 GDI、raylib、OpenGL 或其他渲染系统。所有可视化都放在 `examples` 层。

## 已实现功能总览

| 功能 | 状态 | 核心文件 | 说明 |
|---|---|---|---|
| `Vec3` | 已实现 | `include/mpe/Math/Vec3.h` | 三维向量、点积、叉积、长度、归一化 |
| `Quat` | 已实现 | `include/mpe/Math/Quat.h` | 姿态旋转和向量旋转 |
| `Mat3` | 已实现 | `include/mpe/Math/Mat3.h` | 世界空间逆惯量矩阵计算 |
| Sphere shape | 已实现 | `include/mpe/Core/Shape.h` | 半径定义的球 |
| Plane shape | 已实现 | `include/mpe/Core/Shape.h` | 无限平面 `dot(n, p) = offset` |
| Box shape | 已实现 | `include/mpe/Core/Shape.h` | local half extents，结合 orientation 成为 OBB |
| RigidBody translation | 已实现 | `RigidBody.h/.cpp` | 位置、速度、力、质量、逆质量 |
| RigidBody rotation | 已实现 | `RigidBody.h/.cpp` | orientation、angular velocity、torque、inertia |
| Semi-implicit Euler | 已实现 | `src/Integration/SemiImplicitEuler.cpp` | 线速度、角速度、姿态积分 |
| Sphere-plane contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和平面接触 |
| Sphere-sphere contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和球接触 |
| Sphere-OBB contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和旋转盒接触 |
| OBB-plane contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 旋转盒和平面接触 |
| OBB-OBB SAT | 已实现 | `src/Collision/CollisionDetection.cpp` | OBB 和 OBB 分离轴检测 |
| Contact manifold | 已实现 | `src/Collision/CollisionDetection.cpp` | box-plane、box-box 多接触点 |
| Edge-edge fallback | 已实现 | `src/Collision/CollisionDetection.cpp` | box-box 边边接触退化处理 |
| AABB | 已实现 | `include/mpe/Collision/AABB.h` | sphere 和 OBB 的有限包围盒 |
| Broadphase SAP | 已实现 | `src/Collision/Broadphase.cpp` | 单轴 sweep-and-prune |
| Penalty solver | 已实现 | `src/Solver/PenaltySolver.cpp` | spring-damper 接触力 |
| Impulse solver | 已实现 | `src/Solver/ImpulseSolver.cpp` | 法向冲量、摩擦冲量、角冲量 |
| Position solver | 已实现 | `src/Solver/PositionSolver.cpp` | 位置级穿透修正 |
| Warm starting | 已实现，初版 | `ImpulseSolver.h/.cpp`, `World.cpp` | 缓存上一帧接触冲量 |
| Materials | 已实现 | `include/mpe/Core/Material.h` | stiffness、damping、restitution、friction、rollingFriction |
| WorldSettings | 已实现 | `include/mpe/Core/WorldSettings.h` | gravity、position solver、warm start 参数 |
| WorldStats | 已实现 | `include/mpe/Core/WorldStats.h` | pair/contact/solver/cache 统计 |
| GDI viewer | 已实现 | `examples/GdiFallingSphere.cpp` | Windows GDI 可视化和 debug overlay |
| raylib viewer | 可选实验 | `examples/VisualFallingSphere.cpp` | 只在 example 层依赖 raylib |

## Simulation Pipeline

当前 `World::step(dt)` 的逻辑在 `src/Core/World.cpp` 中。每一步执行：

1. 清空所有刚体上一帧累计的 force 和 torque。
2. 对动态刚体施加 gravity。
3. Broadphase 生成候选 body pairs。
4. Narrowphase 对候选 pairs 生成 contacts 和 manifolds。
5. 如果启用 warm starting，对持续接触重新应用上一帧缓存的 normal/tangent impulse。
6. Impulse solver 计算当前帧法向冲量和摩擦冲量。
7. Penalty solver 根据穿透深度添加 spring-damper 接触力。
8. Semi-implicit Euler 积分位置、线速度、姿态和角速度。
9. 重新检测接触，Position solver 迭代修正穿透。
10. 再做一次 impulse pass，移除位置修正后残留的向内速度。
11. prune warm-start cache，并写入 `WorldStats`。

这是一套混合流程：impulse 负责直接速度响应，penalty force 提供弹簧阻尼式稳定力，position solver 负责减少可见穿透。它不是最终的工业级约束求解器，但很适合作为学习和迭代框架。

## Math 模块

### Vec3

`Vec3` 是整个引擎的基础类型，支持：

- 加减法
- 标量乘除
- 点积
- 叉积
- 长度和归一化

所有碰撞法线、接触点、速度、力、torque 都基于 `Vec3`。

### Quat

`Quat` 用于刚体 orientation：

- `Quat::fromAxisAngle(axis, angle)`
- quaternion multiply
- conjugate
- rotate vector
- normalize

当前盒子的 OBB 轴由 quaternion 旋转局部坐标轴得到：

```cpp
axisX = orientation.rotate(Vec3(1, 0, 0));
axisY = orientation.rotate(Vec3(0, 1, 0));
axisZ = orientation.rotate(Vec3(0, 0, 1));
```

### Mat3

`Mat3` 是为了世界空间逆惯量引入的小矩阵类型，支持：

- identity
- diagonal
- fromColumns
- transpose
- matrix-vector multiply
- matrix-matrix multiply

当前世界空间逆惯量计算：

```text
I_world^-1 = R * I_local^-1 * R^T
```

这样旋转后的长方体被施加 torque 或 off-center impulse 时，角速度响应会随当前姿态改变。

## Shape 系统

### SphereShape

球由半径定义。当前 sphere 参与：

- sphere-plane
- sphere-sphere
- sphere-OBB
- AABB broadphase
- inertia 计算

球的转动惯量：

```text
I = 2/5 * m * r^2
```

### PlaneShape

平面是无限静态形状：

```text
dot(normal, point) = offset
```

它的意义不是“一个很薄的盒子”，而是一个无限数学约束面。它适合作为地面、墙面、斜坡。Plane 没有有限 AABB，因此 broadphase 会直接生成 plane 和其他非静态 body 的候选 pair。

当前限制：Plane 主要作为静态环境形状使用，不支持动态 plane。

### BoxShape

Box 用 local half extents 定义：

```text
halfExtents = (hx, hy, hz)
```

结合刚体 orientation 后，它在世界空间是 OBB。当前 box 支持：

- sphere-OBB
- OBB-plane
- OBB-OBB
- AABB broadphase
- local diagonal inertia

盒子的 local inertia 使用完整尺寸：

```text
Ix = 1/12 * m * (height^2 + depth^2)
Iy = 1/12 * m * (width^2 + depth^2)
Iz = 1/12 * m * (width^2 + height^2)
```

## RigidBody

`RigidBody` 当前保存：

- position
- velocity
- force
- orientation
- angularVelocity
- torque
- mass / invMass
- local inertia / local inverse inertia
- material
- shape
- damping settings

当前不包含：

- center of mass offset
- full local inertia tensor with off-diagonal terms
- sleeping state
- collision filtering
- user data

## Collision Detection

### Sphere-plane

计算球心到平面的 signed distance：

```text
distance = dot(center, plane.normal) - plane.offset
```

如果：

```text
distance < radius
```

则生成接触：

- normal = plane normal
- point = center - normal * distance
- penetration = radius - distance

### Sphere-sphere

计算两个球心距离。如果距离小于半径和，则生成接触。

接触 normal 当前指向把 `bodyA` 推离 `bodyB` 的方向。

### Sphere-OBB

核心流程：

1. 将球心转换到 box local space。
2. clamp 到 box local extents，得到最近点。
3. 将最近点转回 world space。
4. 比较最近点到球心的距离是否小于半径。

如果球心在盒子内部，则选择最近的 box face 作为接触法线。

### OBB-plane

盒子和平面接触使用 support radius：

```text
supportRadius =
    abs(dot(axisX, normal)) * hx +
    abs(dot(axisY, normal)) * hy +
    abs(dot(axisZ, normal)) * hz
```

盒子中心到平面的 signed distance 小于 support radius 时发生接触。

### OBB-OBB SAT

OBB-OBB 使用 Separating Axis Theorem。

当前测试轴：

- box A 的 3 个局部轴
- box B 的 3 个局部轴
- A 每个轴和 B 每个轴的 cross product，共 9 个边边轴

合计最多 15 个轴。对每个轴计算两个 box 在该轴上的投影半径，如果任一轴分离，则没有碰撞。所有轴都重叠时，选择最小 overlap 的轴作为 contact normal。

为什么用 SAT：

- 对 OBB-OBB 是经典、清晰、适合小项目的 narrowphase。
- 容易得到 penetration depth 和 contact normal。
- 后续可以和 manifold face clipping 连接。

当前局限：

- 还没有 EPA/GJK。
- 只针对 box-box。
- 接触 feature id 还没有持久化。

## Contact Manifold

最早只有单点接触。单点接触对球足够，但对 box-plane 和 box-box 不够稳定，因为真实接触区域可能是一个面或者多点支撑。如果只用一个点，盒子堆叠和落地会更容易抖动或翻转。

当前 `Contact` 包含：

- bodyA
- bodyB
- point
- normal
- penetrationDepth
- weight

`weight` 用来分配同一个 manifold 内多个点的总作用量。比如 4 个接触点时，每个点 weight 约为 `0.25`，避免“接触点越多，总力越大”。

### Box-plane manifold

流程：

1. 枚举 box 的 8 个 world corners。
2. 找出 signed distance 小于等于 0 的 penetrating corners。
3. 将这些点投影到 plane 上作为接触点。
4. 去重。
5. 归一化 contact weight。

如果没有 corner 被选中，则保留 reference contact 作为 fallback。

### Box-box manifold

当前分三条路径：

1. Edge-edge contact fallback。
2. Face clipping manifold。
3. Corner-inside fallback。

Face clipping 的基本逻辑：

- 根据 SAT normal 选择 reference face 和 incident face。
- 将 incident face vertices 转到 reference local space。
- 对 reference face 的两个 tangent 方向做 clipping。
- 保留穿透 reference face 的点。
- 转回 world space，作为 manifold contact points。

Edge-edge fallback 用于最小分离轴来自两个边的 cross product 时。它取两条 support edge 的最近点，并用两最近点中点作为接触点。

## Broadphase

当前 broadphase 是初版 single-axis SAP。

### AABB

有限形状会计算 AABB：

- Sphere: center +/- radius
- Box: 使用 OBB 三个轴的绝对投影计算 world extents

Plane 是无限形状，不产生有限 AABB。

### SAP 流程

1. 遍历所有 body。
2. Plane 相关 pair 直接加入候选，跳过 static-static。
3. 非 plane finite body 生成 AABB proxy。
4. 按 `aabb.min.x` 排序。
5. 从左到右扫描，如果 `next.min.x > current.max.x` 就提前 break。
6. 对剩余候选做完整 AABB overlap 检查。

为什么选择 SAP：

- 实现简单。
- 对物体运动连续、排序变化小的场景有潜力。
- 后续可以缓存 proxies，利用 temporal coherence。

当前局限：

- 每帧重新构造和排序 proxies。
- 只沿 x 轴 sweep。
- Plane pair 仍是直接枚举。
- 没有 pair cache 和 collision filtering。

## Solver

### PenaltySolver

Penalty solver 使用 spring-damper 模型：

```text
normalForce = stiffness * penetrationDepth
dampingForce = damping * normalVelocity
totalForce = max(0, normalForce - dampingForce)
```

然后沿 contact normal 对 bodyA 施加力，对 bodyB 施加反向力。

优点：

- 直观，容易理解。
- 能把穿透深度转成恢复力。

局限：

- 对 timestep 和 stiffness 很敏感。
- 单独使用时容易弹、抖、穿透。
- 现在更多作为辅助稳定力，而不是唯一接触响应。

### ImpulseSolver

Impulse solver 直接改变速度。当前包括：

- normal impulse
- restitution
- tangent friction impulse
- angular impulse
- rolling friction 的简化处理

有效质量分母大致为：

```text
invMassA + invMassB + angularMassA + angularMassB
```

angularMass 通过接触点相对质心的半径和 world inverse inertia 计算。冲量不仅改变线速度，也会通过：

```text
angularVelocity += I_world^-1 * cross(radius, impulse)
```

改变角速度。

### Friction

摩擦冲量沿 tangent direction 施加。当前摩擦系数通过两个材质的几何平均组合：

```text
sqrt(frictionA * frictionB)
```

摩擦冲量被 clamp 到：

```text
[-mu * normalImpulse, mu * normalImpulse]
```

### Rolling friction

当前 rolling friction 是简化模型：在接触发生时，削减 tangent angular velocity，保留绕 contact normal 的 twist 分量。它不是完整 rolling constraint，但能让滚动物体不会无限滚下去。

### PositionSolver

Position solver 用位置级修正减少穿透：

```text
correction = normal * correctionPercent * max(depth - slop, 0) / invMassSum
```

然后根据 inverse mass 分配给 bodyA 和 bodyB。

优点：

- 不再依赖 ground-specific clamp。
- 适用于 sphere、box、plane 的通用 contact。
- 对堆叠和静止接触有明显帮助。

局限：

- 位置修正不处理旋转位置误差。
- 可能引入能量变化。
- 仍不是完整 sequential impulse position solver。

## Warm Starting

Warm starting 的目的：持续接触每一帧都很相似。如果每帧都从 0 impulse 开始求解，堆叠、静止接触和摩擦接触会更容易抖。把上一帧的累计 impulse 作为当前帧初值，可以让求解更快进入稳定状态。

当前实现：

- `ContactImpulseCache` 保存 normalImpulse、tangentImpulse、tangent。
- `World` 持有 cache。
- 每个 `World::step()` 开始时 `beginFrame()`。
- 求解前根据 contact key 查找缓存。
- 命中后按 `warmStartScale` 缩放并重新应用 impulse。
- 当前帧继续累计新的 impulse。
- step 结束时 prune 未使用 cache entry。

当前 contact key：

```text
bodyA pointer
bodyB pointer
quantized contact point
quantized contact normal
```

优点：

- 实现简单。
- 对连续接触有帮助。
- 不需要改变 Contact 结构。

局限：

- 接触点移动较大时会 miss。
- manifold 点顺序变化时可能 miss。
- 不能区分更稳定的几何 feature，例如 box face/edge/corner id。

下一步应该加入 persistent contact feature id，让 contact cache 匹配更加可靠。

## Integration

当前使用 semi-implicit Euler：

```text
acceleration = force * invMass
velocity += acceleration * dt
position += velocity * dt
```

角运动：

```text
angularAcceleration = I_world^-1 * torque
angularVelocity += angularAcceleration * dt
orientation += 0.5 * omegaQuat * orientation * dt
normalize(orientation)
```

线性和角阻尼使用：

```text
dampingFactor = max(0, 1 - damping * dt)
```

优点：

- 比显式 Euler 更适合简单物理。
- 实现小，容易调试。
- 适合当前学习型引擎阶段。

局限：

- 大 timestep 下仍然不稳定。
- 没有连续碰撞检测。
- 没有高级积分器或能量保持机制。

## WorldSettings 和 WorldStats

### WorldSettings

当前设置项：

| 字段 | 含义 | 默认值 |
|---|---|---|
| `gravity` | 重力加速度 | `(0, -9.81, 0)` |
| `positionIterations` | 位置修正迭代次数 | `6` |
| `positionCorrectionPercent` | 每次修正比例 | `0.8` |
| `positionPenetrationSlop` | 允许的小穿透 | `0.001` |
| `warmStarting` | 是否启用 warm starting | `true` |
| `warmStartScale` | 缓存 impulse 缩放 | `0.85` |

### WorldStats

当前统计项：

| 字段 | 含义 |
|---|---|
| `broadphasePairs` | 初始 broadphase 候选 pair 数 |
| `contacts` | 初始 narrowphase contact 数 |
| `positionIterations` | 实际执行的位置修正迭代次数 |
| `positionContacts` | 位置修正阶段处理过的 contact 总数 |
| `postPositionContacts` | 位置修正后仍检测到的 contact 数 |
| `warmStartedContacts` | 当前 step 中 warm start 命中的 contact 数 |
| `cachedImpulses` | prune 后仍保留的 impulse cache entry 数 |

这些统计会在 GDI debug overlay 里显示，方便观察 broadphase、manifold 和 warm start 是否生效。

## Visualization

### Console examples

控制台示例用于快速验证数值：

- `FallingSphere`
- `InclinedPlane`
- `BoxObstacle`
- `BoxStack`

### GDI examples

Windows 下推荐 GDI viewer，因为它不依赖 OpenGL：

- `GdiFallingSphere`
- `GdiInclinedPlane`
- `GdiRollingSphere`
- `GdiRotatingBox`

`GdiFallingSphere` 支持 debug overlay：

- AABB
- broadphase pair count
- contact point
- contact normal
- manifold contact count
- WorldStats
- warm start cache stats

### raylib example

raylib viewer 保留为可选实验路径，只在 example 层链接 raylib。之前在某些 Intel/OpenGL 环境中出现白屏或卡死，因此 Windows 当前更推荐 GDI viewer。

## Tests

当前测试集中在 `tests/MpeTests.cpp`，覆盖：

- Vec3
- Quat
- Mat3
- AABB
- Broadphase pair generation
- sphere-plane
- sphere-sphere
- sphere-box
- box-plane
- box-box
- manifold contact count 和 weight
- edge-edge box contact
- material behavior
- inertia 和 world inverse inertia
- angular integration
- damping
- impulse solver restitution/friction/angular impulse
- rolling friction
- warm starting cache
- position solver
- WorldSettings
- WorldStats
- sphere rest on plane
- box rest on box

推荐每次改动后运行：

```powershell
cmake --build build --config Release --target MpeTests
ctest --test-dir build -C Release --output-on-failure
```

## 优化演进记录

| 阶段 | 优化 | 动机 | 当前效果 | 仍存在的问题 |
|---|---|---|---|---|
| 1 | 最小 sphere-plane penalty | 先让球能落地和反弹 | 简单可运行 | timestep 和参数敏感 |
| 2 | PlaneShape | 去掉 hardcoded groundY | 地面变成普通静态 shape | plane 仍是无限静态形状 |
| 3 | BoxShape / OBB | 支持更多刚体形状 | 可模拟盒子和平台 | 形状仍然很少 |
| 4 | Quaternion rotation | 支持旋转状态 | box 可以显示和参与旋转碰撞 | 无 center of mass offset |
| 5 | Angular impulse | off-center 接触能产生旋转 | 碰撞更像刚体 | solver 仍是单次 pass 为主 |
| 6 | Materials | 接触参数从固定值变成每 body 可配置 | restitution/friction 更灵活 | 没有 material combine 策略配置 |
| 7 | PositionSolver | 减少可见穿透和静态 clamp | 接触更稳定 | 不处理旋转位置误差 |
| 8 | Manifold | 多点支撑 box 接触 | box-plane/box-box 更稳 | 缺少 feature id |
| 9 | Edge-edge fallback | 处理 box-box 边边接触 | SAT manifold 更完整 | 仍是简化接触点 |
| 10 | World inverse inertia | 旋转后 inertia 响应正确 | 长方体角响应随姿态变化 | local inertia 仍是 diagonal |
| 11 | SAP broadphase | 避免所有有限 body 两两 narrowphase | pair 数更可控 | 每帧重排，没有 proxy cache |
| 12 | GDI debug overlay | 让碰撞调试可视化 | 可看 AABB/contact/normal/stats | 没有交互式参数调节 |
| 13 | Warm starting | 持续接触复用上一帧 impulse | 堆叠和静止接触更容易稳定 | key 仍基于量化点和法线 |

## 当前限制

- 只有 sphere、plane、box。
- 没有 capsule、mesh、convex hull。
- 没有 GJK/EPA。
- 没有连续碰撞检测，快速物体可能 tunneling。
- 没有 sleeping 和 island management。
- 没有 persistent contact feature id。
- 没有 broadphase proxy cache。
- 没有 collision layers / masks。
- 没有 joints 或 constraints。
- 没有 full sequential impulse iterations 参数化。
- 旋转位置修正仍比较简化。
- inertia 只支持当前内置 shape 的 local diagonal tensor。
- raylib viewer 可能受 OpenGL/驱动环境影响。

## 推荐后续路线

优先级建议：

1. Persistent contact feature id  
   让 warm starting 不再依赖量化 contact point，而是使用 sphere/plane/box 的稳定 feature id。

2. Solver iterations  
   把 impulse solver 改成可配置多次迭代，并把 normal/friction impulse accumulation 做得更接近 sequential impulse。

3. Broadphase proxy cache  
   SAP 当前每帧重排。下一步缓存 proxies，使排序利用 temporal coherence。

4. Sleeping / island management  
   让静止物体休眠，减少计算量，也减少微小抖动。

5. Better debug tools  
   在 GDI overlay 中加入 contact id、normal impulse、tangent impulse、penetration depth、pair lifetime。

6. More shapes  
   推荐下一批是 capsule，然后再考虑 convex hull。

7. CCD  
   对 sphere 和 box 先做 conservative advancement 或 swept sphere，减少 tunneling。

## 本文档更新规则

之后每做一次优化，至少更新以下位置之一：

- `已实现功能总览`：新增功能或状态变化。
- `Simulation Pipeline`：如果 `World::step()` 顺序变化。
- 对应算法章节：解释为什么这么做、怎么做、局限是什么。
- `优化演进记录`：追加一行，记录动机和效果。
- `当前限制`：移除已解决限制，或加入新限制。
- `推荐后续路线`：调整下一步优先级。

推荐每次提交前检查本文档是否仍然准确。
