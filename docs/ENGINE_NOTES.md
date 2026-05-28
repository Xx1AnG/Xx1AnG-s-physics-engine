# MyPhysicsEngine 工程笔记

Last updated: 2026-05-26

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
| `include/mpe/Solver` | 接触响应、约束求解和位置修正 | `ConstraintSolver.h`, `ImpulseSolver.h`, `PenaltySolver.h`, `PositionSolver.h` |
| `include/mpe/Integration` | 数值积分 | `SemiImplicitEuler.h` |
| `examples` | 控制台示例和可视化示例 | `BoxStack.cpp`, `GdiFallingSphere.cpp`, `GdiMixedShapes.cpp` |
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
| Capsule shape | 已实现 | `include/mpe/Core/Shape.h` | local Y 轴线段加半径，结合 orientation 成为旋转 capsule |
| RigidBody translation | 已实现 | `RigidBody.h/.cpp` | 位置、速度、力、质量、逆质量 |
| RigidBody rotation | 已实现 | `RigidBody.h/.cpp` | orientation、angular velocity、torque、inertia |
| Semi-implicit Euler | 已实现 | `src/Integration/SemiImplicitEuler.cpp` | 可拆分速度积分和位置积分 |
| Sphere-plane contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和平面接触 |
| Sphere-sphere contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和球接触 |
| Sphere-OBB contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球和旋转盒接触 |
| Sphere-capsule contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 球心到 capsule 轴线段最近点 |
| Capsule-plane contact | 已实现 | `src/Collision/CollisionDetection.cpp` | capsule 端点球和平面，`detectContacts` 可生成双端点 manifold |
| Capsule-OBB contact | 已实现 | `src/Collision/CollisionDetection.cpp` | capsule 轴线段到 OBB 的最近点，贴面/贴边时可生成 clipped manifold |
| Capsule-capsule contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 两条 capsule 轴线段最近点 |
| OBB-plane contact | 已实现 | `src/Collision/CollisionDetection.cpp` | 旋转盒和平面接触 |
| OBB-OBB SAT | 已实现 | `src/Collision/CollisionDetection.cpp` | OBB 和 OBB 分离轴检测 |
| Contact manifold | 已实现 | `src/Collision/CollisionDetection.cpp` | box-plane、box-box 多接触点 |
| Contact feature id | 已实现 | `Contact.h`, `CollisionDetection.cpp` | 用几何 feature 优先匹配 warm-start cache |
| Edge-edge fallback | 已实现 | `src/Collision/CollisionDetection.cpp` | box-box 边边接触退化处理 |
| AABB | 已实现 | `include/mpe/Collision/AABB.h` | sphere 和 OBB 的有限包围盒 |
| Broadphase SAP | 已实现 | `src/Collision/Broadphase.cpp` | 单轴 sweep-and-prune |
| Broadphase proxy cache | 已实现 | `Broadphase.h/.cpp`, `World.cpp` | `World` 复用 finite-body proxies，并记录 pair lifetime |
| Collision filtering | 已实现 | `RigidBody.h/.cpp`, `Broadphase.cpp` | layer/mask 在 broadphase 阶段过滤不需要碰撞的 pair |
| IslandBuilder | 已实现 | `include/mpe/Core/Island.h`, `src/Core/Island.cpp` | 根据 contact graph 把动态刚体分成 islands |
| Sleeping | 已实现，初版 | `RigidBody.h/.cpp`, `World.cpp` | 低速 island 可休眠，被 awake island contact 唤醒 |
| Penalty solver | 已实现，可选 | `src/Solver/PenaltySolver.cpp`, `WorldSettings.h` | spring-damper 接触力，默认不参与 `World::step()` |
| SolverContext | 已实现 | `include/mpe/Solver/SolverContext.h`, `World.cpp` | 从 `WorldSettings` 生成 solver 参数快照，传入每个 island solve |
| Constraint solver workspace | 已实现 | `include/mpe/Solver/ConstraintSolver.h`, `src/Solver/ConstraintSolver.cpp` | `SolverBody` 速度缓存和 `ContactConstraint` 约束行 |
| Impulse solver / SI-PGS backend | 已实现 | `src/Solver/ImpulseSolver.cpp` | 法向冲量、摩擦冲量、角冲量 |
| Normal block solver | 已实现，初版 | `src/Solver/ImpulseSolver.cpp` | 对合格的两点 box-plane / box-box face manifold 做 2x2 法向耦合求解 |
| Velocity solver iterations | 已实现 | `WorldSettings.h`, `ImpulseSolver.cpp` | impulse solver 可配置多次迭代 |
| Position solver | 已实现 | `src/Solver/PositionSolver.cpp` | 位置级穿透修正 |
| Split impulse | 已实现，初版 | `ConstraintSolver.h`, `ImpulseSolver.cpp`, `World.cpp` | 用伪速度做位置修正，减少对真实速度的能量污染 |
| Warm starting | 已实现，初版 | `ImpulseSolver.h/.cpp`, `World.cpp` | 缓存上一帧接触冲量 |
| Materials | 已实现 | `include/mpe/Core/Material.h` | stiffness、damping、restitution、static/dynamic friction、rollingFriction |
| WorldSettings | 已实现 | `include/mpe/Core/WorldSettings.h` | gravity、position solver、warm start 参数 |
| WorldStats | 已实现 | `include/mpe/Core/WorldStats.h` | pair/contact/solver/cache 统计 |
| GDI viewer | 已实现 | `examples/GdiFallingSphere.cpp`, `examples/GdiMixedShapes.cpp` | Windows GDI 可视化和 debug overlay |
| Contact impulse debug overlay | 已实现 | `World.h`, `ImpulseSolver.h`, `GdiMixedShapes.cpp` | GDI contact label 显示 cached `jn`/`jt`，并画出切向冲量方向 |
| GDI material tuning | 已实现 | `examples/GdiMixedShapes.cpp` | viewer 层调节 friction/restitution scale，不让物理库依赖 UI |
| Penetration warning overlay | 已实现 | `examples/GdiMixedShapes.cpp` | 深穿透 contact 用红色高亮，区分视觉重叠和真实穿透 |
| raylib viewer | 可选实验 | `examples/VisualFallingSphere.cpp` | 只在 example 层依赖 raylib |

## Simulation Pipeline

当前 `World::step(dt)` 的逻辑在 `src/Core/World.cpp` 中。每一步执行：

1. 清空所有刚体上一帧累计的 force 和 torque。
2. 对 awake 动态刚体施加 gravity。
3. Cached broadphase 更新 finite-body proxies，并按 collision layer/mask 生成候选 body pairs。
4. Narrowphase 对候选 pairs 生成 contacts 和 manifolds。
5. IslandBuilder 根据 contacts 构建动态刚体 contact islands。
6. 如果 island 内存在 awake body，则唤醒该 island 的所有动态 body；全 sleeping island 会跳过求解。
7. 根据 `WorldSettings` 构建 `SolverContext`，然后逐 active island 调度求解。
8. 如果 `penaltyForcesEnabled` 打开，Penalty solver 根据穿透深度给每个 active island 的 awake bodies 添加 spring-damper 接触力；默认关闭。
9. Semi-implicit Euler 先只积分 awake bodies 的线速度和角速度，让 gravity 和可选 penalty force 进入当前帧速度。
10. 如果启用 warm starting，对每个 active island 重新应用上一帧缓存的 normal/tangent impulse。
11. Impulse solver 对每个 active island 按 `velocityIterations` 多次迭代计算当前帧法向冲量和摩擦冲量；合格的两点 box-plane / box-box face manifold 会走 2x2 法向 block solve。
12. Semi-implicit Euler 再用求解后的速度积分位置和姿态。
13. 重新检测接触，默认用 split impulse 逐 awake island 迭代修正穿透；关闭 `splitImpulseEnabled` 时退回旧 PositionSolver。
14. 再逐 island 做一次 impulse pass，移除位置修正后残留的向内速度。
15. 如果 island 持续低速超过阈值，则整组 sleep。
16. prune warm-start cache，并写入 `WorldStats`，包括 broadphase、island 和 sleep 统计。

默认接触响应现在主要由 impulse 和 split impulse/position correction 负责：impulse 做直接速度响应，split impulse/position correction 负责减少可见穿透。Penalty force 保留为可选弹簧阻尼辅助项，而不是默认支撑机制。速度积分被拆成两段后，gravity 会先进入速度，再交给 impulse solver 处理，因此 resting contact 能在同一帧产生支撑冲量，而不是主要依赖 penalty 弹簧。它不是最终的工业级约束求解器，但很适合作为学习和迭代框架。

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

### Capsule

`CapsuleShape(radius, halfHeight)` 定义为局部 Y 轴上的线段加半径：

```text
local segment = (0, -halfHeight, 0) -> (0, halfHeight, 0)
world segment = body.position + body.orientation * local segment
```

当前 capsule 相关碰撞都使用解析最近点：

- Sphere-capsule：球心到 capsule 轴线段最近点，按两个半径和判断接触。
- Capsule-plane：两个 capsule 端点球到平面的 signed distance，单点检测选择更深端点；`detectContacts()` 会为两个穿透端点生成 manifold。
- Capsule-capsule：两条轴线段之间最近点，按两个 capsule 半径和判断接触。
- Capsule-OBB：先把 capsule 轴线段变换到 box local space，再求线段到 AABB 的最近点；如果轴线段在盒内，则选择最近 face 作为推出方向。

Capsule-OBB 最近点不是用采样实现，而是把线段到 AABB 的距离写成分段二次函数，在每个区间内求最优 `t`，并在等距情况下优先选择 segment 中部，避免平行贴面时稳定地落到端点/边上。

Capsule feature id 当前使用三个拓扑槽：

```text
0 = start endpoint
1 = end endpoint
2 = side
```

Sphere-capsule、capsule-box、capsule-capsule 都会把轴线最近点参数 `t` 映射到这些 feature id。平行 segment 最近点如果出现重叠区间，会优先选重叠中点，避免单点接触在端点 feature 上抖动。`detectContacts()` 额外生成：

- capsule-plane：两个端点都穿透时生成两个 endpoint contacts。
- capsule-box：side 对 box face 时优先把 capsule 轴线裁剪到 reference face 范围，生成两个 side-face contacts；side 对 box edge 且轴线近似平行时，裁剪 capsule 轴线和 box edge 的重叠区间，生成两个 side-edge contacts；corner 或局部命中场景仍保留 endpoint/fallback contact，并使用 box vertex/edge feature 保持稳定匹配。
- capsule-capsule：平行且轴线投影重叠时，在重叠区间两端生成两个 contacts。

可视化层里 `GdiMixedShapes` 对 capsule 额外绘制了长轴、径向轴、双侧表面条纹和端点 tick。这样做不是改变物理结果，而是让 capsule 的姿态变化更容易观察：如果接触点偏离质心，impulse solver 会通过 `cross(radius, impulse)` 改变角速度，条纹和径向轴会明显显示这种旋转。

当前 capsule 的质量属性默认按均匀密度近似处理：`RigidBody` 只接收总质量，内部把 capsule 拆成中间圆柱和两端半球，并根据体积比例分配质量来估算 local diagonal inertia。绕 capsule 长轴的惯量使用圆柱轴向惯量加两端半球轴向惯量；绕横轴的惯量额外加入半球质心相对端点的偏移项，让长胶囊的转动阻力更接近实体胶囊。也就是说，质量中心默认在 capsule 几何中心，惯量张量默认和局部主轴对齐。非均匀密度会影响两个核心量：

- center of mass：如果质量分布偏一端，真实质心不再等于几何中心。
- inertia tensor：同样质量和外形下，质量越靠外越难转动，质量越靠中心越容易转动。

当前引擎还没有 `centerOfMassLocal`、自定义 local inertia tensor 或 parallel-axis correction，因此不支持真实的非均匀密度 capsule。后续如果要支持这一点，推荐新增 `MassProperties`，包含 `mass`、`centerOfMassLocal` 和 `localInertiaTensor`，再让 `RigidBody` 的位置/姿态和碰撞 shape 的局部原点解耦。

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
- box-box face clipping 已追踪 bodyA/bodyB 两端的 face/edge/vertex 拓扑 feature。

## Contact Manifold

最早只有单点接触。单点接触对球足够，但对 box-plane 和 box-box 不够稳定，因为真实接触区域可能是一个面或者多点支撑。如果只用一个点，盒子堆叠和落地会更容易抖动或翻转。

当前 `Contact` 包含：

- bodyA
- bodyB
- point
- normal
- penetrationDepth
- weight
- feature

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
- clipping polygon 会携带 incident vertex/edge feature；最终 contact 还会根据 reference local point 判断 reference 端是 face、edge 还是 vertex。

Edge-edge fallback 用于最小分离轴来自两个边的 cross product 时。它取两条 support edge 的最近点，并用两最近点中点作为接触点。

### Contact reduction / manifold quality

`detectContacts()` 在每个 body pair 的 narrowphase 输出后都会做一次 manifold 后处理：

1. 去掉近重复点，或者 exact same feature id 的重复点。
2. 每个 pair 最多保留 4 个 contacts。
3. 先保留 penetration 最深的点。
4. 后续点按 contact normal 的 tangent plane 上的分散程度选择，尽量覆盖接触区域，而不是简单取前几个插入点。
5. 重新归一化 `weight`，保证同一个 manifold 的总权重仍为 `1.0`。

这个 reducer 不改变 broadphase，也不改变单点 `detectContact()`。它只影响 `detectContacts()` 生成的多点 manifold。目标是避免 clipping 或 corner fallback 在复杂姿态下产生过多、过近或顺序敏感的 contact rows，让 SI/PGS backend 看到更小、更稳定的约束集合。

## Persistent Contact Feature ID

`ContactFeature` 是 warm starting 的稳定匹配键。它的目标是让缓存不再只依赖 contact point 的世界坐标，而是尽量依赖几何特征。

当前 `ContactFeature` 保存：

- `type`
- `featureA`
- `featureB`
- `featureC`
- `featureD`

当前已写入 feature id 的路径：

- Sphere-sphere: 单一稳定 feature。
- Sphere-plane: 单一稳定 feature。
- Sphere-box: 使用 box 侧 face/edge/corner 拓扑 feature。
- Box-plane manifold: 使用 box corner id。
- Box-box edge-edge: 使用 bodyA edge id 和 bodyB edge id。
- Box-box corner fallback: 使用 inside corner id。
- Box-box face clipping: 对 reference 端和 incident 端都写入 face/edge/vertex 拓扑 feature；裁剪生成的点会继承 incident edge feature，reference 端则根据投影点落在 face interior、edge 还是 vertex 上生成 feature。

`ContactImpulseCache` 现在优先使用：

```text
bodyA explicit id
bodyB explicit id
ContactFeature
```

如果 contact 没有 feature id，才退回到旧方案：

```text
bodyA explicit id
bodyB explicit id
quantized contact point
quantized contact normal
```

这一步的价值是：box-plane 的同一个角点即使世界坐标稍微移动，仍然可以命中上一帧缓存的 accumulated impulse。sphere-box 在同一个 face/edge/corner 上滑动时也能维持稳定 key。box-box edge-edge、corner fallback 和 face clipping manifold 也能更稳定地复用缓存。

`RigidBody` 现在拥有运行期唯一的 `BodyId`，由构造时单调递增生成。solver 排序、warm-start cache 和 broadphase pair lifetime 都使用这个 id，而不是原来的 pointer address。`makeContactId()` 则把 body id 和 `ContactFeature` 合成单个 `ContactId`；没有 feature 的 contact 会退回到量化后的 point/normal。这个 id 主要用于调试、缓存和后续持久化接口的基础，不代表离线资产 id。

当前局限：manifold reference face 如果在相邻帧切换，仍可能 miss；sphere-box 如果在 face/edge/corner 边界附近来回切换，仍可能出现 feature key 抖动。

## Broadphase

当前 broadphase 是 single-axis SAP，并且 `World` 持有 `BroadphaseCache`。无状态的
`Broadphase::computePairs()` 仍保留给测试、临时查询和内部修正 pass 使用；主模拟步使用
cached broadphase，使 finite-body proxies 和 pair lifetime 能跨帧保留。

### AABB

有限形状会计算 AABB：

- Sphere: center +/- radius
- Box: 使用 OBB 三个轴的绝对投影计算 world extents
- Capsule: world-space segment endpoints 的 min/max 再向外扩 radius

Plane 是无限形状，不产生有限 AABB。

### SAP 流程

1. 遍历所有 body。
2. Plane 相关 pair 先跳过 static-static，再按 collision filter 判断是否进入候选。
3. 非 plane finite body 更新或插入 cached AABB proxy。
4. 用 insertion sort 按 `aabb.min.x` 恢复 proxy 顺序。
5. 从左到右扫描，如果 `next.min.x > current.max.x` 就提前 break。
6. 对剩余候选做完整 AABB overlap 检查。
7. AABB 重叠后再按 collision filter 判断是否进入候选。
8. 用 body pair key 更新 pair lifetime，移除本帧不再存在的 pair。

为什么选择 SAP：

- 实现简单。
- 对物体运动连续、排序变化小的场景有效。
- cached proxies 可以利用 temporal coherence，通常只需要少量 insertion-sort 移动。
- pair lifetime 可以给 sleeping、island 和 debug overlay 提供基础信息。

### Collision filtering / layer-mask

每个 `RigidBody` 都有两个 32-bit bitmask：

- `collisionLayer`：这个 body 属于哪些层。
- `collisionMask`：这个 body 愿意和哪些层发生碰撞。

默认值是：

```cpp
layer = kDefaultCollisionLayer; // 0x00000001
mask  = kAllCollisionLayers;    // 0xffffffff
```

两个 body 只有同时满足下面两个条件才会进入 narrowphase：

```text
(A.mask & B.layer) != 0
(B.mask & A.layer) != 0
```

这意味着过滤是双向的。A 允许 B 还不够，B 也必须允许 A。当前实现把过滤放在
broadphase 中：plane pair 在加入候选前过滤，finite pair 在完整 AABB overlap 后过滤。
被过滤的 pair 不会生成 contact，不会进入 island，也不会写入 warm-start cache。

当前局限：

- 只沿 x 轴 sweep。
- Plane pair 仍是直接枚举。
- Candidate pair lifetime 还没有用于 collision filtering 或 island graph 剪枝。
- 没有 collision filtering。

## Islands 和 Sleeping

### IslandBuilder

`IslandBuilder` 根据当前 narrowphase contacts 构建动态刚体图：

- 动态 body 是 graph node。
- 动态-动态 contact 是 graph edge，会把两个 body 合并到同一个 island。
- 动态-静态 contact 不会让静态 body 成为 node，但 contact 会挂到动态 body 所在 island。
- 没有 contact 的动态 body 也会形成单独 island。

当前实现使用简单 disjoint-set union。它的输出是：

```cpp
struct Island {
    std::vector<RigidBody*> bodies;
    std::vector<Contact> contacts;
};
```

这个结构本身不依赖当前 solver，因此后续换成更好的 sequential impulse、block solver、
PGS/TGS，甚至 per-island 并行，都可以复用同一套 island 构建结果。

### Sleeping 逻辑

`RigidBody` 现在保存 awake/sleeping 状态和 sleep timer。静态体不算 sleeping body；
sleeping 只用于动态体。

一帧中的逻辑：

1. `World` 先正常 broadphase/narrowphase，得到 contacts。
2. 根据 contacts 构建 islands。
3. 如果 island 中有任意 awake body，则唤醒整个 island，并把该 island 的 contacts 送入 solver。
4. 如果 island 中所有动态 body 都已 sleeping，则跳过该 island 的 gravity、solver、integration。
5. 求解结束后，如果 island 内所有动态 body 的线速度和角速度都低于阈值，并且 contact points 的相对法向/切向速度也足够低，持续超过 `sleepTimeThreshold` 后整组 sleep。
6. sleep 时会清零线速度、角速度、force 和 torque。

唤醒路径：

- 对 sleeping body 设置非零 velocity。
- 对 sleeping body 施加非零 force 或 torque。
- 移动 sleeping body 的 position/orientation。
- sleeping body 和 awake body 进入同一个 contact island。

为什么要按 island sleep，而不是按 body sleep：

- 单个 body 低速不代表整个接触组稳定；例如一个堆叠中上层 body 还在动，下层 body 不能单独睡。
- island 级唤醒能处理“awake body 撞到 sleeping body”这种情况。
- 低摩擦场景中，body 的中心速度可能已经很小，但 contact point 仍在相对滑动；因此 sleep 判定会额外检查 contact-relative velocity，避免把仍在滑动的接触岛提前冻结。
- 后续 per-island solver 可以直接跳过 sleeping island，减少计算量。

当前局限：

- island 目前只用 contact graph，不包含 joints/constraints。
- solver 仍然是全局调用后过滤 active contacts，不是完整 per-island solve loop。
- sleeping 参数是全局 `WorldSettings`，还没有 per-body sleep threshold。

## Solver

### PenaltySolver

Penalty solver 使用 spring-damper 模型：

```text
normalForce = stiffness * penetrationDepth
dampingForce = damping * normalVelocity
totalForce = max(0, normalForce - dampingForce)
```

然后沿 contact normal 对 bodyA 施加力，对 bodyB 施加反向力。

`WorldSettings::penaltyForcesEnabled` 默认是 `false`，所以主世界管线默认不再依赖 penalty force。需要实验弹簧阻尼接触力时，可以打开该开关，并用 `penaltyForceScale` 整体缩放 penalty force。`PenaltySolver` 类本身仍保留默认 `1.0` scale，方便单独测试或作为辅助求解路径。

优点：

- 直观，容易理解。
- 能把穿透深度转成恢复力。

局限：

- 对 timestep 和 stiffness 很敏感。
- 单独使用时容易弹、抖、穿透。
- 现在是可选辅助稳定力，而不是默认接触响应。

### ImpulseSolver

Impulse solver 直接改变速度。当前算法路线是 Sequential Impulse / PGS：每次迭代按 contact constraint 顺序求一个冲量，并立刻把冲量写入 solver velocity，后续约束会基于更新后的速度继续求解。

现在代码结构已经从“在 `ImpulseSolver.cpp` 里直接遍历 `Contact` 并修改 `RigidBody`”整理为两层：

```text
Contact -> ContactConstraint -> SolverBody workspace -> SI/PGS backend -> write back
```

- `SolverBody` 是求解器内部的轻量 body cache，保存 position、linear velocity、angular velocity、invMass 和 world inverse inertia。求解迭代只改这个 cache，最后统一写回 `RigidBody`。
- `ContactConstraint` 是由 narrowphase `Contact` 构建出的速度级约束行，缓存 point、normal、normalMass、restitution、static/dynamic friction、rollingFriction 和可选 accumulated impulse。
- `ImpulseSolver` 仍然保留外部 API，并负责把 contacts 构建成 workspace，再调用当前的 SI/PGS backend。

当前 backend 包括：

- stable contact ordering before constraint build
- normal impulse
- restitution
- tangent friction impulse
- angular impulse
- rolling friction 的简化处理
- configurable velocity iterations
- accumulated impulse / warm start cache
- eligible two-point normal block solve
- eligible two-point friction block solve

有效质量分母大致为：

```text
invMassA + invMassB + angularMassA + angularMassB
```

angularMass 通过接触点相对质心的半径和 world inverse inertia 计算。冲量不仅改变线速度，也会通过：

```text
angularVelocity += I_world^-1 * cross(radius, impulse)
```

改变角速度。

`WorldSettings::velocityIterations` 控制 `World::step()` 中 impulse solver 的迭代次数。每次迭代会再次遍历 contacts，并基于当前速度继续求解残余误差。配合 accumulated impulse 和 warm starting，多接触点场景会比单次 pass 更稳定。

当前默认值是 `8`。如果设置为 `0`，初始 velocity solve 会被跳过，但后续 integration、position correction 仍然会运行；penalty 只有在 `penaltyForcesEnabled` 打开时才会运行。

### Stable contact ordering

Solver 在把 `Contact` 转成 `ContactConstraint` 前，会先对 contact 指针做稳定排序：

```text
bodyA, bodyB, feature type, feature components, quantized point, quantized normal
```

这不会改变 broadphase、narrowphase 或 debug overlay 看到的 contact 列表，只影响 solver backend 的内部 row 顺序。目的不是让物理完全 deterministic，而是减少 candidate pair 顺序、manifold 生成顺序或 vector 插入顺序变化带来的 SI/PGS 求解差异。没有 feature id 的 contact 仍会退回到量化 point/normal 排序。

### Manifold Normal Block Solver

单点 SI/PGS 会把一个 manifold 里的每个 contact 当成独立标量约束。这个方式简单，但对 box-plane、box-box face 这类两点支撑不够理想：一个接触点先被求解后会改变另一个接触点的速度，两个点之间的耦合只能靠多次迭代慢慢收敛。

当前加入了一个很小的 2x2 法向 block solver：

```text
[K11 K12] [j1] = -[vn1_free]
[K21 K22] [j2]   [vn2_free]
```

- `K` 是两个 contact normal constraint 的有效质量矩阵。
- `j1` / `j2` 是两个接触点的累计法向冲量。
- 求解时枚举 2 点都 active、只第 1 点 active、只第 2 点 active、两点都 inactive 这几种小 LCP 情况，并保证冲量非负。

这个 block path 只用于合格的两点 `BoxPlaneCorner` 和 `BoxBoxFace` manifold，并且要求两个点属于同一对 body、normal 足够一致、restitution 近似为 0、有效质量矩阵不退化。

这里故意没有替换整个 SI/PGS backend。它只是把最容易受益的“两点法向支撑”从标量行升级为 coupled solve，保持 warm start、island 调度、split impulse 和 debug stats 的结构不变。

### Friction

摩擦冲量沿 tangent direction 施加。当前材质拆成两个系数：

- `staticFriction`：低速接触中尝试完全抵消切向相对速度的最大冲量范围。
- `dynamicFriction`：超过静摩擦极限后，滑动状态使用的较低冲量范围。

两个材质的系数都通过几何平均组合：

```text
sqrt(muA * muB)
```

求解时会先计算“如果要把切向速度降到 0，需要多少 tangent impulse”。如果这个累计冲量仍在静摩擦上限内，就使用静摩擦并尽量消除滑动：

```text
abs(jt_desired) <= staticFriction * normalImpulse
```

如果超过静摩擦上限，就认为接触已经滑动，改用动摩擦上限：

```text
[-dynamicFriction * normalImpulse, dynamicFriction * normalImpulse]
```

对合格的两点 box-plane / box-box face manifold，solver 会复用 normal block 的 contact pair，选择一个共享 tangent direction，并建立 2x2 tangent effective mass：

```text
[Kt11 Kt12] [jt1] = -[vt1_free]
[Kt21 Kt22] [jt2]   [vt2_free]
```

然后先用 static friction limit 做 bounded projected solve。如果两个接触点的残余切向速度都能被静摩擦限制压到阈值内，就保持静摩擦结果；否则改用 dynamic friction limit 再求一次。这样两个接触点的切向冲量会一起考虑角速度耦合，比逐点摩擦更适合平面支撑和 box face manifold。

这个实现仍然是近似：当前只在一个共享 tangent 方向上求解，不是完整 3D friction cone，也没有把摩擦和法向一起做大型 MLCP。

旧字段 `Material::friction` 仍保留，作为向后兼容的 dynamic friction alias。旧构造函数传入的 `frictionValue` 会同时写入 `staticFriction` 和 `dynamicFriction`，所以已有示例行为不会因为字段拆分突然改变。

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

### Split Impulse

Split impulse 的核心目标是：穿透修正只改 transform，不改真实线速度和角速度。

旧的 PositionSolver 直接根据 penetration depth 移动 body position，简单有效，但它和 velocity solver 是两条完全不同的逻辑路径，也不自然处理 off-center contact 的姿态修正。Split impulse 把穿透修正也写成 constraint row，并在 `SolverBody` 里使用单独的 `splitLinearVelocity` 和 `splitAngularVelocity`：

```text
real velocity:  用于真实动量、弹跳、摩擦、积分后的运动状态
split velocity: 只用于把重叠物体推开，求解结束后积分到 position/orientation
```

当前实现路径：

```text
Contact -> ContactConstraint -> SolverBody split velocity -> SplitImpulsePgsBackend -> integrate split transform
```

每个 contact 会根据：

```text
targetSplitVelocity = correctionPercent * max(depth - slop, 0) * contactWeight / dt
```

求一个沿 contact normal 的伪冲量。这个伪冲量使用和速度冲量相同的 effective mass，因此 off-center contact 会产生 `splitAngularVelocity`，最后只修正 orientation，不污染 `RigidBody::angularVelocity`。

`WorldSettings::splitImpulseEnabled` 默认开启。开启时，`positionIterations`、`positionCorrectionPercent` 和 `positionPenetrationSlop` 控制 split impulse 的位置修正；关闭时仍可退回旧 `PositionSolver`。这不是更强的 block solver 或 Dantzig/LCP 求解器，但它把“速度响应”和“穿透消除”分离开，是继续做 block contact、joint constraint 和更严格 solver 的必要中间层。

### SolverContext 和逐 Island 求解

`SolverContext` 是本帧传给 solver 的小型上下文：

```text
dt + SolverSettings + optional ContactImpulseCache
```

`SolverSettings` 是从 `WorldSettings` 拷贝出来的 solver-only 参数快照，只包含 velocity iterations、position iterations、split impulse、warm start 等求解相关字段。这样 backend 不需要直接读取 `World`，也不会把 sleep、gravity、broadphase 等 world 级逻辑混进 solver。

当前 `World::step()` 已经把求解调度改成逐 island：

```text
active island -> optional penalty force
active island -> velocity SI/PGS
awake island  -> split impulse position correction
awake island  -> final velocity cleanup
```

这和之前“把所有 active contacts 合成一个数组后全局求解”的区别是：每个不相连的 contact graph 可以独立求解和统计。当前还是串行执行，但数据边界已经清楚，后续可以做 island ordering、per-island debug、并行求解，或者把 joint constraint 也接入 island graph。

`WorldStats::velocityIterations` 仍表示配置层面的速度迭代 pass 数，不会因为有多个 island 就从 8 变成 16。每个 island 的实际求解次数由 `velocityIslandSolves`、`positionIslandSolves` 和 `postPositionIslandSolves` 统计，避免 debug overlay 误读。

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
bodyA explicit id
bodyB explicit id
ContactFeature, when available
quantized contact point and normal fallback
```

优点：

- 对常见 sphere、plane、box 接触可以使用更稳定的 feature id。
- 对连续接触有帮助。
- 没有 feature id 的接触仍然可以使用旧的量化 fallback。

局限：

- manifold reference face 如果在相邻帧切换，仍可能 miss。
- 接触点在 face/edge/corner 边界附近来回切换时，feature key 仍可能 miss。

下一步可以转向 sleeping、island graph、collision filtering 或 solver 参数热调试这类更偏系统层和调试层的优化。

## Integration

当前使用 semi-implicit Euler。基础形式是：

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

`World::step()` 里会把这一步拆成两段：

1. `integrateVelocities()`：把 gravity、可选 penalty force、torque 和 damping 积分到速度/角速度。
2. Impulse solver：在当前帧外力已经进入速度后求解 contact constraints。
3. `integratePositions()`：用求解后的速度更新位置和姿态。

这样 resting contact 的 normal impulse 可以直接抵消当前帧 gravity 造成的向内速度，比“先 impulse、后 gravity integration”的顺序更适合长期支撑。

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
| `velocityIterations` | 速度级 impulse solver 迭代次数 | `8` |
| `positionIterations` | 位置修正迭代次数 | `6` |
| `positionCorrectionPercent` | 每次修正比例 | `0.8` |
| `positionPenetrationSlop` | 允许的小穿透 | `0.001` |
| `splitImpulseEnabled` | 是否用 split impulse 替代直接位置平移修正 | `true` |
| `penaltyForcesEnabled` | 是否在速度积分前施加 spring-damper penalty force | `false` |
| `penaltyForceScale` | penalty force 全局缩放 | `1.0` |
| `warmStarting` | 是否启用 warm starting | `true` |
| `warmStartScale` | 缓存 impulse 缩放 | `0.85` |
| `sleepingEnabled` | 是否启用 island-level sleeping | `true` |
| `sleepLinearVelocityThreshold` | 线速度低于该阈值时可累计 sleep timer | `0.04` |
| `sleepAngularVelocityThreshold` | 角速度低于该阈值时可累计 sleep timer | `0.04` |
| `sleepTimeThreshold` | island 持续低速多久后进入 sleep | `0.5` |

### WorldStats

当前统计项：

| 字段 | 含义 |
|---|---|
| `broadphasePairs` | 初始 broadphase 候选 pair 数 |
| `broadphaseProxies` | cached SAP 中当前 finite-body proxy 数 |
| `broadphaseProxyInsertions` | 当前 step 新插入的 proxy 数 |
| `broadphaseProxyRemovals` | 当前 step 移除的 proxy 数 |
| `broadphaseFinitePairChecks` | x 轴 sweep 后进入完整 AABB overlap 的有限 pair 检查数 |
| `broadphaseFilteredPairs` | 因 collision layer/mask 被 broadphase 剔除的 pair 数 |
| `broadphaseNewPairs` | 当前 step 新出现的 candidate pair 数 |
| `broadphasePersistentPairs` | 当前 step 从上一帧延续的 candidate pair 数 |
| `broadphaseRemovedPairs` | 当前 step 消失的 candidate pair 数 |
| `broadphaseSortSwaps` | insertion sort 恢复 SAP 顺序时发生的 proxy 移动数 |
| `broadphaseMaxPairLifetime` | 当前 candidate pairs 中最长连续存在帧数 |
| `broadphaseAveragePairLifetime` | 当前 candidate pairs 的平均 lifetime |
| `contacts` | 初始 narrowphase contact 数 |
| `penaltyContacts` | 可选 penalty force 阶段处理过的 contact 数 |
| `velocityIterations` | 实际执行的速度级迭代次数 |
| `velocityContacts` | 速度级求解阶段处理过的 contact 总数 |
| `velocityIslandSolves` | 速度级求解阶段实际求解过的 island 数 |
| `velocityNormalBlockSolves` | 速度级求解阶段执行过的两点法向 block solve 数 |
| `velocityFrictionBlockSolves` | 速度级求解阶段执行过的两点摩擦 block solve 数 |
| `positionIterations` | 实际执行的位置修正迭代次数 |
| `positionContacts` | 位置修正阶段处理过的 contact 总数 |
| `positionIslandSolves` | 位置修正阶段实际求解过的 island 数 |
| `postPositionContacts` | 位置修正后仍检测到的 contact 数 |
| `postPositionIslandSolves` | 最后清理向内速度的 impulse pass 求解过的 island 数 |
| `postPositionNormalBlockSolves` | 最后清理 impulse pass 执行过的两点法向 block solve 数 |
| `postPositionFrictionBlockSolves` | 最后清理 impulse pass 执行过的两点摩擦 block solve 数 |
| `warmStartedContacts` | 当前 step 中 warm start 命中的 contact 数 |
| `cachedImpulses` | prune 后仍保留的 impulse cache entry 数 |
| `islands` | 当前 step 构建出的 dynamic contact island 数 |
| `activeIslands` | 本 step 参与求解的 island 数 |
| `sleepingIslands` | 本 step 被跳过的 sleeping island 数 |
| `awakeBodies` | step 结束时 awake dynamic body 数 |
| `sleepingBodies` | step 结束时 sleeping dynamic body 数 |
| `wokenBodies` | 本 step 从 sleeping 转成 awake 的 body 数 |
| `bodiesPutToSleep` | 本 step 新进入 sleeping 的 body 数 |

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
- `GdiMixedShapes`

`GdiFallingSphere` 和 `GdiMixedShapes` 支持 debug overlay：

- AABB
- broadphase pair count
- contact point
- contact normal
- contact labels with penetration depth, weight, feature id, and cached normal/tangent impulses
- penetration warnings for contacts deeper than `0.02m`, drawn in red
- broadphase pair lifetime in contact labels
- broadphase proxy/new/persistent/removed/check/sort stats
- island/sleep stats, including active islands and awake/sleeping body counts
- velocity/post-position normal and friction block solve stats
- tangent impulse direction, shown as an orange arrow from the contact point
- manifold contact count
- WorldStats
- warm start cache stats
- penalty contact stats when optional penalty force is enabled

`GdiMixedShapes` 是当前推荐的综合验证场景：同一窗口内包含 plane、静态 OBB、动态 sphere、动态 OBB 和 capsule，可以观察 sphere-plane、sphere-box、box-plane、box-box、sphere-capsule、capsule-plane、capsule-box、capsule-capsule 以及 broadphase pair/contact stats 是否符合预期。它还支持 `1`-`8` 切换固定验证场景，便于单独排查 sphere-sphere、sphere-box、box-plane、box-box face、box-box edge、capsule manifold 和 capsule torque 路径。Capsule 会绘制轴线、径向线和表面条纹，用来观察偏心接触产生的角速度。

`GdiMixedShapes` 默认使用干净的 x-y debug view，因为当前 demo bodies 都以 z=0 lane 为中心，纯 2D 轮廓最不容易误导接触判断。按 `P` 可以切到轻量 2.5D sketch projection，把 world z 厚度映射成屏幕上的右上偏移。Box、capsule 和 sphere 在 2.5D 下都保留单一主轮廓：box 只增加很轻的偏移阴影和绿色 z 轴标记，不再画假 3D 面；capsule 只画胶囊轮廓、长轴和一个径向标记；sphere 使用单圆轮廓、轻微深度边缘、分层明暗、高光和小接触阴影。这样牺牲一部分厚度感，但不会把 box 误读成变形长方体、把 capsule 误读成管子，或把 sphere 误读成圆柱。这个 2.5D 只是 viewer 层草图，不改变物理坐标、碰撞算法或求解结果。

`GdiMixedShapes` 还支持 `S` 切换 sleeping，并会唤醒当前动态 bodies。这个开关用于区分两类现象：

- 关闭 sleeping 后仍停住：通常是摩擦/接触约束让物体稳定。
- 关闭 sleeping 后继续缓慢运动：说明之前是 sleep 阈值过早冻结了低速运动。

`GdiMixedShapes` 也支持 viewer 层材料参数调节：

- `[` / `]` 降低或提高全局 `frictionScale`。
- `-` / `+` 降低或提高全局 `restitutionScale`。
- `0` 把这两个 scale 恢复为 `1.0`。
- `R` 重置当前场景，但保留当前 scale。

这些 scale 只影响示例创建 body 时写入的 `Material`，不是物理核心的新全局状态。当前 GDI helper 会把输入 friction 写成 `staticFriction = frictionScale * friction`、`dynamicFriction = 0.75 * frictionScale * friction`，让低速接触比滑动接触更粘。每次调节都会重建当前场景，让所有 body 使用同一套新材质，避免旧材质和新材质混在一个运行状态里。

### raylib example

raylib viewer 保留为可选实验路径，只在 example 层链接 raylib。之前在某些 Intel/OpenGL 环境中出现白屏或卡死，因此 Windows 当前更推荐 GDI viewer。

## Tests

当前测试集中在 `tests/MpeTests.cpp`，覆盖：

- Vec3
- Quat
- Mat3
- AABB
- Broadphase pair generation
- Broadphase proxy cache and pair lifetime
- IslandBuilder and sleeping state transitions
- contact-relative sleep prevention
- sphere-plane
- sphere-sphere
- sphere-box
- box-plane
- box-box
- manifold contact count 和 weight
- persistent contact feature id
- edge-edge box contact
- material behavior
- inertia 和 world inverse inertia
- angular integration
- split velocity/position integration
- damping
- impulse solver restitution/friction/angular impulse
- static/dynamic friction selection
- stable contact ordering
- two-point normal block solve
- two-point friction block solve
- rolling friction
- warm starting cache
- velocity solver iterations
- position solver
- split impulse position correction
- optional world penalty force path
- WorldSettings
- WorldStats
- sphere rest on plane
- box rest on box
- headless stability regression scenes:
  - sphere stack on plane
  - box stack on static box
  - capsule rest on platform
  - mixed sphere/box/capsule scene

稳定性回归测试不看画面，而是看固定时间步运行后的指标：warmup 后最大穿透、最终最大线速度、最终最大角速度、最终 contact 数和 awake/sleeping body 数。静止场景应该速度接近 0、动态体进入 sleep、支撑 contact 仍存在、最大穿透保持在小阈值内。运动或低摩擦场景不强制 sleep，但必须保证速度和穿透有界，不能出现明显数值爆炸。

新增场景时推荐流程：

1. 先用 GDI viewer 观察场景是否符合直觉。
2. 在 `tests/MpeTests.cpp` 里用相同或更简化的 headless 场景复现。
3. 用 `runStabilityRegression(world, steps, dt, warmupSteps)` 收集指标。
4. 对静止场景检查 sleep、final speed、final contacts 和 max penetration。
5. 对滑动/碰撞场景只检查 bounded speed、bounded penetration 和 plausible contacts。
6. 每次修改 solver、collision、broadphase 或 sleep 逻辑后运行 `MpeTests`。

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
| 11 | SAP broadphase | 避免所有有限 body 两两 narrowphase | pair 数更可控 | 初版每帧重排，后续由阶段 19 加入 proxy cache |
| 12 | GDI debug overlay | 让碰撞调试可视化 | 可看 AABB/contact/normal/stats | 没有交互式参数调节 |
| 13 | Warm starting | 持续接触复用上一帧 impulse | 堆叠和静止接触更容易稳定 | 需要稳定 contact feature id 才能充分发挥 |
| 14 | Persistent contact feature id | 让 warm start 更稳定地匹配同一接触 | box-plane corner、box-box edge/corner 等路径可用 feature 匹配 | 边界附近 feature 切换仍可能 miss |
| 15 | Velocity solver iterations | 单次 impulse pass 对多接触和堆叠不够充分 | `WorldSettings::velocityIterations` 可配置多次速度求解 | 还不是完整 block solver，也没有 island-level ordering |
| 16 | Box-box clipped feature id | 避免 face clipping manifold 依赖 reference local slot | reference/incident 两端都用 face/edge/vertex feature，BoxStack 持续接触更稳定 | reference face 切换时仍可能 miss |
| 17 | Sphere-box topology feature id | 避免 sphere-box 依赖 local closest-point 量化槽 | box 侧使用 face/edge/corner feature，球沿面滑动时 warm start 更稳定 | feature 边界附近仍可能切换 |
| 18 | Contact impulse debug overlay | 让 warm start 和 friction solver 的实际输出可观察 | `GdiMixedShapes` contact 标签显示 `jn`/`jt`，并用橙色箭头显示切向冲量方向 | 还没有参数热调节和每接触点历史曲线 |
| 19 | Broadphase proxy cache + pair lifetime | 让 SAP 利用 temporal coherence，并为 sleeping/island 打基础 | `World` 复用 proxies，GDI 显示 pair lifetime、new/persist/removed 和 sort stats | 仍是单轴 SAP |
| 20 | IslandBuilder + sleeping | 跳过稳定静止 island，并为 per-island solver 做准备 | contact graph 可分组，sleeping island 跳过 gravity/solve/integration，awake contact 会唤醒整个 island | solver 仍是过滤 active contacts 的全局调用，还不是完整 per-island solve loop |
| 21 | GDI material tuning | 需要快速判断穿透、滑动、弹跳是物理问题还是参数问题 | `GdiMixedShapes` 可用 `[`/`]` 调 friction scale、`-`/`+` 调 restitution scale，`0` 恢复默认；调节后重建当前场景 | 仍是 viewer 层全局 scale，不是 per-body/per-contact 材质编辑器 |
| 22 | Contact-relative sleep check + penetration warning | 低摩擦场景需要区分真实穿透、视觉重叠和过早 sleep | sleep 判定加入 contact point 相对速度检查；`GdiMixedShapes` 对 `>0.02m` 深穿透用红色高亮 | 仍未解决 solver 的角度级位置修正和更严格的多接触耦合 |
| 23 | Split velocity/position integration | 原流程先 impulse 后积分 gravity，长期支撑主要依赖 penalty | `World::step()` 先积分速度，再做 warm start/velocity impulse，最后积分位置；resting contact 能直接产生支撑冲量 | 当时仍混合使用 penalty，后续阶段 33 已改为默认关闭 penalty |
| 24 | Collision filtering / layer-mask | 让 broadphase 在 narrowphase 前剔除不需要碰撞的 pair | `RigidBody` 提供 layer/mask，SAP 和 plane pair 生成时执行双向过滤，GDI stats 显示 filtered pair 数 | 还没有 sensor/trigger 和 query-only 过滤策略 |
| 25 | Capsule shape + analytic contacts | 增加常用圆滑角色/胶囊体 primitive | Capsule 支持 AABB、近似 inertia、sphere/capsule/plane/OBB 解析接触；capsule-plane 可生成双端点 manifold | capsule-box/capsule-capsule 初版仍是单接触点，未做稳定 feature id 细化 |
| 26 | Capsule manifold + feature id | 提升 capsule 持续接触的 warm-start 稳定性 | capsule start/end/side feature id；capsule-box face/edge 会把轴线段裁剪到 box reference face 或 edge 重叠区间并生成 clipped manifold；capsule-capsule 平行重叠可生成多点 manifold | capsule-box corner 仍是单点稳定 feature，不是多点 manifold |
| 27 | Capsule inertia + torque visualization | 让 capsule 的旋转响应和可观察性都更接近预期 | capsule inertia 加入半球质心偏移项；`GdiMixedShapes` 增加 Capsule Torque 场景，并绘制 capsule 轴线、径向线、表面条纹和端点 tick | 仍是均匀密度近似，不是非均匀密度或偏心质心模型 |
| 28 | GDI debug projection | 纯 2D x-y 视图最适合接触调试，但有时需要观察 z 方向提示 | `GdiMixedShapes` 默认使用 x-y debug view；`P` 可切到 2.5D sketch projection。2.5D 下 box/capsule/sphere 都保留单主轮廓，box 只加轻量偏移阴影和 z 轴标记，避免被误读成变形长方体、管子、圆柱或重复 shape | 2.5D 只是绘制层草图，不是相机系统，也没有真实遮挡排序或透视投影 |
| 29 | Constraint solver workspace + SI/PGS backend | 避免继续在 `ImpulseSolver.cpp` 中堆叠求解逻辑 | 新增 `SolverBody` 和 `ContactConstraint`；`ImpulseSolver` 变成 contacts 到 constraint workspace 的门面，当前 backend 仍是 Sequential Impulse / PGS，外部 API 和现有行为保持稳定 | 还没有 block solver、joint constraint，也还不是 per-island backend 调度 |
| 30 | Split impulse | 直接位置修正容易和真实速度/角速度混在一起，也不利于后续统一约束框架 | `SolverBody` 增加 split pseudo velocity；`ImpulseSolver` 增加 `solveSplitImpulse()`；`World` 默认用 split impulse 做穿透修正，旧 PositionSolver 保留为 fallback | 仍是逐点 PGS，不是 block solver；深堆叠和强耦合接触仍可能需要更强求解器 |
| 31 | SolverContext + per-island solve loop | 全局 active contact 数组不利于 ordering、并行和 joint graph 扩展 | `World` 构建 `SolverContext`，并逐 active/awake island 调度 penalty、velocity SI/PGS、split impulse 和 final cleanup；`WorldStats` 增加 island solve 计数 | 当前仍是串行 per-island；joint 还没有参与 island graph，也还没有 island-level parallelism |
| 32 | Two-point normal block solver | 逐点 SI/PGS 对两点支撑的耦合收敛慢，容易出现支撑冲量分配不均 | 对合格的 box-plane / box-box face 两点 manifold 组装 2x2 法向有效质量矩阵，并枚举小 LCP 情况求非负累计法向冲量；GDI stats 显示 block solve 数 | 只覆盖两点法向；更大 manifold、摩擦 cone 和 Dantzig/MLCP 后端还未实现 |
| 33 | Static/dynamic friction + optional penalty | 默认接触响应应更依赖 impulse/split impulse，penalty 只作为实验辅助；低速和滑动摩擦也需要分开 | `Material` 增加 `staticFriction`/`dynamicFriction`；friction solver 先尝试静摩擦停止滑动，超限后用动摩擦 clamp；`WorldSettings` 增加 `penaltyForcesEnabled` 和 `penaltyForceScale`，默认关闭 penalty；GDI stats 显示 penalty contact 数 | 仍是单切向方向的 Coulomb 近似，没有 2D friction cone、block friction 或各向异性摩擦 |
| 34 | Physics regression / stability tests | 只靠 GDI 肉眼观察很难判断 solver 改动是否破坏已有场景 | `MpeTests` 增加 headless stability metrics 和 sphere stack、box stack、capsule rest、mixed shapes 回归场景；自动检查 warmup 后最大穿透、最终速度、sleep 状态和 contact 数 | 阈值仍是工程回归阈值，不是严格物理正确性证明；复杂低摩擦堆叠仍需要更强 solver 才能根治 |
| 35 | Two-point block friction | 两点 manifold 的逐点摩擦忽略角速度耦合，容易让支撑接触的切向冲量分配不均 | 对合格的两点 box-plane / box-box face manifold 建立共享 tangent 的 2x2 bounded solve；先尝试 static limit，失败后使用 dynamic limit；GDI stats 显示 friction block solve 数 | 仍是单共享 tangent，不是完整 3D friction cone；更大 manifold 和各向异性摩擦还未实现 |
| 36 | Stable solver contact ordering | SI/PGS 对 row 顺序敏感，candidate pair 或 manifold 插入顺序变化会带来轻微结果差异 | `ImpulseSolver` 在构建 workspace 前按 explicit body id pair、feature id、量化 point/normal 对 contacts 做稳定排序；新增顺序无关测试 | 仍不是严格跨平台 deterministic，但不再依赖进程内 pointer address 排序 |
| 37 | Capsule-box side-face clipping | 端点球 manifold 会把长 capsule 贴面误建模成两个 cap 接触，feature 也不够稳定 | `appendCapsuleBoxContacts()` 优先选择 box reference face，把 capsule 轴线段裁剪到 face tangent bounds，再生成 side-face contacts；feature id 记录 capsule side、box face/edge 和裁剪边界来源；新增 clipping 回归测试 | 复杂边界接触仍可能退回单点或 endpoint fallback |
| 38 | Capsule-box side-edge manifold | 长 capsule 沿 box edge 接触时，单点最近点不能表达一段边支撑 | 枚举 12 条 box local edge，选择最近且与 capsule 轴线近似平行的 edge，把两个 segment 的投影重叠区间裁成两个 contacts；feature id 记录 capsule side、box edge、capsule clip endpoint 和 box edge endpoint/corner | 不平行 edge/corner 仍是单点解析 fallback |
| 39 | Contact reduction / manifold quality | clipping 或 corner fallback 在复杂姿态下可能产生过多、过近或顺序敏感的 contact rows | `detectContacts()` 对每个 body pair 做 manifold 后处理：合并重复点，最多保留 4 个 contacts，先选最深点，再按 tangent-plane spread 选点，并重新归一化 weight；新增 bounded manifold 回归测试 | reducer 仍是启发式，不是 SAT/GJK 级别的最优 contact reduction；极端边界 feature 切换仍可能发生 |
| 40 | Explicit body/contact id | pointer address 不适合做长期身份、排序和缓存 key | `RigidBody` 增加单调递增 `BodyId`；broadphase pair lifetime、solver contact ordering、warm-start cache 改用 body id；新增 `makeContactId()` 和 GDI 短 id 标签 | id 仍是运行期生成，不是序列化资产 id；contact id 对无 feature contact 仍依赖量化 fallback |

## 当前限制

- 只有 sphere、plane、box、capsule。
- 没有 mesh、convex hull。
- 没有 GJK/EPA。
- 没有连续碰撞检测，快速物体可能 tunneling。
- 已有初版 sleeping 和 per-island solver pipeline，但还没有 joints/constraints islands。
- Broadphase 已有 proxy cache 和 pair lifetime，但仍是单轴 SAP。
- 已有 collision layer/mask，但还没有 sensor/trigger 和 query-only 过滤策略。
- 没有 joints 或 constraints。
- velocity solver 已整理为 constraint workspace + SI/PGS backend，并有初版 split impulse、per-island 调度、两点法向 block solve 和两点共享切向 friction block；但还没有 joint constraint、完整 friction cone 或通用 MLCP 后端。
- penalty force 默认关闭并作为可选辅助项保留；复杂堆叠仍可能需要更强的约束求解器，而不是重新依赖 penalty。
- split impulse 已能通过伪角速度修正一部分旋转位置误差，但仍是逐点 PGS，不是完整 block/contact solver。
- inertia 只支持当前内置 shape 的 local diagonal tensor，capsule inertia 仍是均匀密度近似模型；还没有自定义质心偏移和完整惯量张量。
- raylib viewer 可能受 OpenGL/驱动环境影响。

## 推荐后续路线

优先级建议：

1. Joint/constraint graph
   让 island graph 不只来自 contacts，也包含 joints 和约束连接。

2. Better debug tools
   在 GDI overlay 中继续加入 iteration/warm-start 参数热调节、每接触点历史曲线和非接触 candidate pair lifetime。

3. Friction cone refinement
   当前已有两点共享 tangent 的 block friction，但仍不是完整 3D friction cone。后续可以在 3D 场景中使用两个切向方向近似 cone，或者进一步做 block friction cone。

4. Narrowphase feature stability
   当前已有通用 contact reduction。后续如果继续强化 narrowphase，重点应放在非平行 edge/corner 的稳定单点选择、复杂姿态下的 feature 切换抑制，以及 explicit body/contact ids。

5. MassProperties / center-of-mass offset
   把质量、局部质心和局部惯量张量显式建模，为非均匀密度、偏心形状和更真实的 capsule/compound body 做准备。

6. CCD
   对 sphere、capsule 和 box 先做 conservative advancement 或 swept sphere，减少 tunneling。

7. Sensor/trigger/query filtering
  在现有 layer/mask 基础上加入只检测不求解的 trigger，以及 ray/query 使用的独立过滤策略。

8. More shapes
   下一批可以考虑 convex hull，再往后才是 mesh collision。

## 本文档更新规则

之后每做一次优化，至少更新以下位置之一：

- `已实现功能总览`：新增功能或状态变化。
- `Simulation Pipeline`：如果 `World::step()` 顺序变化。
- 对应算法章节：解释为什么这么做、怎么做、局限是什么。
- `优化演进记录`：追加一行，记录动机和效果。
- `当前限制`：移除已解决限制，或加入新限制。
- `推荐后续路线`：调整下一步优先级。

推荐每次提交前检查本文档是否仍然准确。
