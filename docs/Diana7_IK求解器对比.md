# Diana 7 IK 求解器对比

`diana_kinematics_plugin` 与 `diana_ssik_kinematics_plugin` 已不在本仓库中。当前 MoveIt 配置使用 TRAC-IK。下文是 2026-11-01 的历史记录，文末的 `ros2 run diana_kinematics_plugin` 不能在当前树里复现。

2026-11-01，在同一条 7 轴名义 DH 链上比较 `diana_kinematics_plugin`、TRAC-IK、KDL 和 pick_ik。位姿都由随机关节正运动学生成，因此全部可达。评分用 MoveIt 正解，和求解器自己的成功标志分开。

同仓库当时还有 `diana_ssik_kinematics_plugin`，它没有参加这次计时。下面的 “Diana” 只指 `diana_kinematics_plugin/DianaKinematicsPlugin`。

## 2026-11-02 连续性修复

原实现先返回满足位姿容差的解析候选，只有解析候选全部失败才从 seed 做 7 轴数值求解。这与控制器 `libDianaAlgorithm.so` 的求解顺序相反：控制器的 `CChainIKSolverRegulate::CartToJnt` 先从输入参考关节做局部位置数值求解，失败后才调用 `CIKSolverAnalyticDiana7DOF`，并用主数值求解器修正解析候选。

解析优先会把“候选离 seed 最近”误当成“沿当前支路连续”。在固定随机种子的连续轨迹测试中，目标每步只变化约 0.004 rad，旧实现仍可出现单轴约 3.139 rad 的跳变。

当前实现已改为：

- 从 seed 做带零空间 seed 偏置的局部 DLS；
- 失败后做一次无 seed 偏置的 DLS，保留远距离种子的收敛能力；
- 两次都失败才枚举解析候选，并以候选自身为参考做数值修正；
- MoveIt 离散扫描 q7 时，同一搜索半径的正负候选按相对原 seed 的有界关节距离排序；
- Diana 关节均为带位置限位的 `revolute`，seed 距离、consistency 和连续性检查不按 `2π` 折返，避免把限位两端误判为邻近状态；
- 新增 20 条、每条 160 步的连续性回归，要求相邻解最大单轴实际变化小于 0.2 rad。

同一台机器、同一随机种子、5 ms、每组 300 个样本重新测得：

| 种子 | 0.1 mm | 时间 p50 | 时间 p95 | 相对真值 L2 p50 | 相对 seed L2 p50 |
| --- | --- | --- | --- | --- | --- |
| 真值 | 300/300 | 7.4 µs | 9.5 µs | 0 | 0 |
| q7 偏移 0.8–2.4 rad | 300/300 | 14.7 µs | 40.3 µs | 8.9e-16 rad | 1.56 rad |
| 0.3 rad 全关节噪声 | 300/300 | 89.3 µs | 427 µs | 0.185 rad | 0.694 rad |

q7 偏移场景的相对真值 L2 中位数从旧版 1.72 rad 降到数值零附近，说明它不再因为解析候选优先而切换到另一装配支路。噪声场景也从 0.50 rad 降到 0.185 rad。独立的严格 1e-8 容差 benchmark 中，0.3 rad 噪声为 994/1000；MoveIt 插件使用 1e-6 容差，上表 300 个样本均返回并通过 0.1 mm 外部正解验证。

控制器仍包含插件没有复刻的 `CChainIKSolverTrack`、`CChainIKSolverVelWLN`、关节限位梯度、冗余运动状态和奇异规避。因此本修复改善的是连续 seed 下的单点 IK 支路稳定性，不代表 MoveIt 插件已经等价于控制器的轨迹级算法。

下面 2026-11-01 的表格保留为修复前基线。除 Diana 外的求解器数据仍可直接比较；其中 Diana 的关节距离和耗时结论属于旧的解析优先实现。

## 2026-11-01 原始对比结论（历史）

在当前 `dexman_moveit/config/kinematics.yaml` 的 5 ms 时限下：

- 种子就是真值关节时，六组配置全部 300/300 达到 0.1 mm 和 0.1 mrad。pick_ik 直接接受该种子，中位 2.5–3.4 µs。Diana 中位 7.0 µs。KDL 中位 14.5 µs。TRAC-IK Speed 中位 27 µs。TRAC-IK Distance 中位 5.02 ms，300 次都把时限用完。
- 只把关节 7 挪开 0.8–2.4 rad 时，Diana、TRAC-IK Speed、TRAC-IK Distance 仍是 300/300 达到 0.1 mm。KDL 是 298/300。Diana 中位 13.4 µs，位姿中位误差在数值噪声。它的关节解通常换了一支装配，相对真值的关节 L2 中位 1.72 rad。KDL 和 TRAC-IK 的关节 L2 中位约 0.34–0.40 rad。
- 每个关节加标准差 0.3 rad 的噪声后，Diana 和两种 TRAC-IK 仍是 300/300 达到 0.1 mm。KDL 是 290/300。Diana 中位 9.6 µs。
- pick_ik 的默认收敛门槛是 1 mm 和 1 mrad。按这个门槛，global 在关节 7 偏移上是 283/300，在噪声上是 288/300。收紧到 0.1 mm 后大约只剩 20%。local 在这两类种子上一次都没有进到 0.1 mm，1 mm 成功率是 194/300 和 226/300。
- 把时限放到 20 ms，Diana 和 TRAC-IK Speed 的成功率和耗时基本不变。KDL 补上了 5 ms 里超时的样本，两类扰动都到 300/300。pick_ik global 只多几个 1 mm 成功。TRAC-IK Distance 仍然每次用满时限，位姿没有变得更准。

Jazzy 上 TRAC-IK 插件的默认 `solve_type` 是 `Distance`。`kinematics.yaml` 没有写这个参数，所以现在 MoveIt 每次 IK 都会花满 `kinematics_solver_timeout`。这台机器上没有安装 bio_ik。`cached_ik` 是带缓存的包装，冷缓存和底层求解器相同，没有单独测。

## 排序

5 ms、只统计这次三类可达种子。位姿、耗时、关节连续性不能合成一个名次。

实时调用，位姿要到 0.1 mm，然后看耗时：

1. Diana。三类种子都是 300/300，种子不好时中位 9.6–13.4 µs。
2. TRAC-IK Speed。也是 300/300，中位 50–60 µs。关节距离的 p95 到约 6 rad，会偶发跳支。
3. KDL。中位 59–81 µs。关节 7 偏移 298/300，0.3 rad 噪声 290/300。20 ms 时这两类都到 300/300。
4. TRAC-IK Distance。位姿也是 300/300，关节中位距离最小，但每次固定约 5.02 ms。
5. pick_ik global。0.1 mm 大约 20%，1 mm 大约 94–96%，中位约 1 ms。
6. pick_ik local。扰动种子上 0.1 mm 是 0/300，1 mm 是 65–75%。

要留在当前关节附近，并且位姿仍要 0.1 mm。比较的是相对真值的关节 L2 中位数，以及 p95 会不会跳得很远：

1. TRAC-IK Distance。关节 7 偏移 0.39 rad，噪声 0.20 rad，300/300。
2. KDL。0.34 rad 和 0.27 rad，p95 大约 1 rad。5 ms 里有少数失败。
3. TRAC-IK Speed。中位数 0.40 rad 和 0.30 rad，p95 约 6 rad。
4. Diana。噪声下 0.50 rad。关节 7 偏移下中位 1.72 rad，经常是另一支装配。

种子已经是真值时，六组都是 300/300，只比谁先返回：

1. pick_ik local，2.5 µs
2. pick_ik global，3.4 µs
3. Diana，7.0 µs
4. KDL，14.5 µs
5. TRAC-IK Speed，27 µs
6. TRAC-IK Distance，5.02 ms

## 机器和版本

| 项 | 值 |
| --- | --- |
| CPU | Intel Core i9-14900K，32 线程，绑在 CPU 1 |
| 调速 | `powersave`，测前 5.53 GHz，测后 5.32 GHz |
| 日期 | 2026-11-01 |
| Diana | 本仓库 `diana_kinematics_plugin` 0.1.0 |
| TRAC-IK | `ros-jazzy-trac-ik-kinematics-plugin` 2.0.2，`trac-ik-lib` 2.0.2 |
| KDL | `ros-jazzy-moveit-kinematics` 2.12.4 里的 `kdl_kinematics_plugin/KDLKinematicsPlugin` |
| pick_ik | `ros-jazzy-pick-ik` 1.1.2 |

TRAC-IK 内部同时跑 KDL 和 NLopt 两条线程，计时是墙钟。pick_ik global 的 `memetic_num_threads` 用默认值 1。

## 方法

模型是 `HybridIK::nominalArmParameters()` 的 7 轴改进 DH，和 `diana_description` 里 `diana7_arm.urdf.xacro` 的 `a`、`alpha`、`d`、`theta`、关节限位一致。基座 `base_link`，末端 `link7`。采样关节离限位至少 0.02 rad。先用 50 个随机关节核对 HybridIK 正解和 MoveIt 正解，最大平移差 2.9e-16 m，最大转角差 8.5e-16 rad。

目标位姿来自 MoveIt 正解。每个求解器对同一批样本调用 `searchPositionIK`。随机种子是 `20261101`，每组 300 个。三种种子：

| 名称 | 种子 |
| --- | --- |
| `exact_seed` | 生成该位姿的 7 个关节 |
| `q7_shift` | 只移动关节 7，幅度在 0.8–2.4 rad，并夹在限位内 |
| `noise_0.3rad` | 每个关节加上独立的 `N(0, 0.3)` rad 噪声，再夹在限位内 |

冗余搜索步长是 0.005 rad，和 `kinematics.yaml` 里的 `kinematics_solver_search_resolution` 相同。时限测了 0.005 s 和 0.020 s。每种配置先空跑 10 次，不计入统计。

成功分两档，都要求关节在限位内（允许 1e-6 rad）：

- 0.1 mm：平移不超过 1e-4 m，且转角不超过 1e-4 rad
- 1 mm：平移不超过 1e-3 m，且转角不超过 1e-3 rad

位置误差、时间、关节距离只统计求解器返回了 7 个数且关节在限位内的调用。本次没有任何超限解。关节 L2 是 7 维欧氏距离，单位 rad。

插件参数写在 MoveIt 实际读取的前缀 `robot_description_kinematics.arm.` 下面。其余用各包默认值：

| 求解器 | 插件类 | 额外参数 |
| --- | --- | --- |
| Diana | `diana_kinematics_plugin/DianaKinematicsPlugin` | 当时旧版：先做锁关节 7 的解析解，再做阻尼最小二乘 |
| TRAC-IK Distance | `trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin` | `solve_type=Distance`，`epsilon=1e-5`。这是本机插件默认值 |
| TRAC-IK Speed | 同上 | `solve_type=Speed`。找到一个解就停 |
| KDL | `kdl_kinematics_plugin/KDLKinematicsPlugin` | `epsilon=1e-5`，`max_solver_iterations=500` |
| pick_ik global | `pick_ik/PickIkPlugin` | `mode=global`。默认门槛 1e-3 m、1e-3 rad |
| pick_ik local | 同上 | `mode=local`，梯度下降，`gd_max_iters=100` |

## 5 ms

这是 `kinematics.yaml` 里的 `kinematics_solver_timeout`。

### 种子等于真值

| 求解器 | 0.1 mm | 1 mm | 时间 p50 | 时间 p95 | 位置 p50 | 相对真值关节 L2 p50 |
| --- | --- | --- | --- | --- | --- | --- |
| Diana | 300/300 | 300/300 | 7.0 µs | 15.3 µs | 1.4e-15 m | 2.0e-14 rad |
| TRAC-IK Speed | 300/300 | 300/300 | 27.0 µs | 36.6 µs | 0 | 0 |
| TRAC-IK Distance | 300/300 | 300/300 | 5.02 ms | 5.04 ms | 0 | 0 |
| KDL | 300/300 | 300/300 | 14.5 µs | 18.5 µs | 0 | 0 |
| pick_ik global | 300/300 | 300/300 | 3.4 µs | 6.6 µs | 0 | 0 |
| pick_ik local | 300/300 | 300/300 | 2.5 µs | 2.9 µs | 0 | 0 |

TRAC-IK、KDL、pick_ik 在这组返回的就是种子本身，所以位置误差记成 0。Diana 的关节差在 1e-14 rad，位姿差在 1e-15 m。

### 关节 7 偏移

| 求解器 | 0.1 mm | 1 mm | 时间 p50 | 时间 p95 | 位置 p50 | 位置 p95 | 相对真值 L2 p50 | 相对种子 L2 p50 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Diana | 300/300 | 300/300 | 13.4 µs | 48.0 µs | 1.6e-15 m | 7.0e-7 m | 1.72 rad | 2.03 rad |
| TRAC-IK Speed | 300/300 | 300/300 | 49.7 µs | 169 µs | 8.7e-8 m | 6.4e-6 m | 0.40 rad | 1.51 rad |
| TRAC-IK Distance | 300/300 | 300/300 | 5.03 ms | 5.03 ms | 1.5e-6 m | 1.1e-5 m | 0.39 rad | 1.43 rad |
| KDL | 298/300 | 298/300 | 58.9 µs | 97.5 µs | 6.2e-8 m | 4.2e-6 m | 0.34 rad | 1.45 rad |
| pick_ik global | 61/300 | 283/300 | 1.37 ms | 5.04 ms | 2.6e-4 m | 8.8e-4 m | 0.96 rad | 1.96 rad |
| pick_ik local | 0/300 | 194/300 | 286 µs | 5.01 ms | 7.9e-4 m | 9.8e-4 m | 0.44 rad | 1.39 rad |

KDL 有 2 次碰到 5 ms 时限后失败。pick_ik global 有 22 次用满时限，local 有 106 次。Diana 和 TRAC-IK Speed 没有用满时限。

Diana 的 p95 位置误差是 0.7 µm，转角 p95 是 1.0e-6 rad。关节距离的中位数说明它经常给另一支满足同一法兰位姿的解。KDL 和 TRAC-IK Distance 更靠近生成该位姿的那组关节。TRAC-IK Speed 的中位数也靠近，但关节 L2 的 p95 到了 6.0 rad，尾部会跳支。

### 0.3 rad 关节噪声

| 求解器 | 0.1 mm | 1 mm | 时间 p50 | 时间 p95 | 位置 p50 | 位置 p95 | 相对真值 L2 p50 | 相对种子 L2 p50 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Diana | 300/300 | 300/300 | 9.6 µs | 81.7 µs | 1.6e-15 m | 6.0e-7 m | 0.50 rad | 0.89 rad |
| TRAC-IK Speed | 300/300 | 300/300 | 59.7 µs | 322 µs | 8.5e-8 m | 6.4e-6 m | 0.30 rad | 0.76 rad |
| TRAC-IK Distance | 300/300 | 300/300 | 5.02 ms | 5.03 ms | 2.7e-6 m | 9.3e-6 m | 0.20 rad | 0.70 rad |
| KDL | 290/300 | 290/300 | 80.7 µs | 814 µs | 6.8e-8 m | 4.6e-6 m | 0.27 rad | 0.73 rad |
| pick_ik global | 59/300 | 288/300 | 968 µs | 4.60 ms | 3.2e-4 m | 9.3e-4 m | 0.32 rad | 0.79 rad |
| pick_ik local | 0/300 | 226/300 | 223 µs | 5.01 ms | 8.1e-4 m | 9.9e-4 m | 0.19 rad | 0.69 rad |

KDL 有 10 次用满 5 ms 后失败。pick_ik global 有 16 次用满，local 有 74 次。Diana 的最慢一次是 704 µs，中位数仍是 9.6 µs。噪声种子本身离真值大约 0.8 rad，所以相对种子 0.7 rad 左右表示解靠近原来的关节，而不是停在带噪声的种子上。

## 20 ms

Diana、TRAC-IK Speed 的成功率和 5 ms 相同，中位时间仍是几十微秒。TRAC-IK Distance 的中位时间变成 20.03 ms，位姿误差保持在 1e-5 m 量级。

| 种子 | KDL 0.1 mm | pick_ik global 0.1 mm | pick_ik global 1 mm | pick_ik local 0.1 mm | pick_ik local 1 mm |
| --- | --- | --- | --- | --- | --- |
| 真值 | 300/300 | 300/300 | 300/300 | 300/300 | 300/300 |
| 关节 7 偏移 | 300/300 | 69/300 | 296/300 | 0/300 | 194/300 |
| 0.3 rad 噪声 | 300/300 | 61/300 | 297/300 | 0/300 | 226/300 |

KDL 在 20 ms 里把 5 ms 失败的样本补完。pick_ik local 的 1 mm 成功率没有提高，失败的调用从大约 5 ms 变成大约 20 ms，平均时间因此变长。global 的 0.1 mm 比例仍在两成左右，因为它的停止条件和这个门槛不一致。

## 使用上的差别

- 只要法兰位姿，并且调用很密：Diana 在这三类可达种子上都是 0.1 mm 全中，耗时中位数 7–13 µs。关节 7 偏离时它不保证留在种子附近的那一支解。
- 要靠近当前关节：KDL 和 TRAC-IK Distance 的关节 L2 更小。Distance 的代价是每次调用固定花满超时。Speed 中位不到 0.1 ms，位姿也进 0.1 mm，但关节距离的尾部更大。
- pick_ik 适合接受约 1 mm 误差的场景。按它自己的门槛，global 在这批可达位姿上大约 94–99%。要 0.1 mm 时，这组默认参数不够。
- `BothArm` 是 14 轴，这次没有测。左右臂组是这里这条 7 轴链。

## 复现

当时的计时程序是 `diana_kinematics_plugin` 里的 `benchmark_ik_solvers`，命令为 `taskset -c 1 ros2 run diana_kinematics_plugin benchmark_ik_solvers --samples 300 --timeouts 0.005,0.020`。标准输出里每一行 `ROW` 是一组超时、种子和求解器的计数与分位数。该包和 `diana_ssik_kinematics_plugin` 已从本仓库删除，当前树不能再跑这条命令。
