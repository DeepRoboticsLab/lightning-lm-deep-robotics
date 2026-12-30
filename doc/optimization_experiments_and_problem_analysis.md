# 优化方案：实验与问题分析

版本：L27（分支/tag `L27`）
数据：LibraryF（11,098 帧）与 field（3,575 帧），各含 skip 0–3 四个抽帧设置

---

## 0 问题定义与总体策略

现有雷达数据存在两类底层问题，它们无法靠回环和后端彻底消除，只能通过鲁棒的回环识别去优化：

1. **前后雷达未做硬件同步，导致雷达帧时长由100ms最多延长至200ms。** 对于 M20 型号机器狗的前后双雷达方案以100ms/帧(10Hz)的频率提供了前后的雷达点云视野，但是实际获取到的雷达帧是由前后两帧直接拼合而成，且拼合时间差不固定，最长帧达到200ms/帧。在实际点云建图中，往往是100ms点云帧消费100ms IMU 数据，但是对于目前10hz的200ms / 帧的点云数据需要消费的IMU数据会发生重叠问题。
2. **后雷达发布不稳定。** 在两个数据集中，后雷达均出现了严重的断开情况。对于数据集 LibraryF 只有开始时一段时间有前后双雷达数据，后面大部分时间都是仅前雷达数据，这意味着建图时没有前后双视野数据，仅靠单向雷达往往会大大损失物体的前后点云信息，导致回环困难。

由于 M20 Pro 的 RK3588 等平台算力有限，无法依赖大规模表面特征提取去绕开这些问题；本方案选择**强化回环识别与验证**——用队列化触发、几何校验、确定性优化和最终队列复核，把可复用的场景约束用起来，而不是增加昂贵的表面特征或重前端。

原始帧问题的统计图放在 **§2.2**（图 06–07）；分层/高度漂移的证据放在 **§2.1**（图 01–02 及 field 补充统计图）。

---

# 1 优化结果

以下全部来自 L27 版本对每个数据集、每个 skip、每种高度模式各运行一次数据展示，其中skip是指每隔多少帧取一帧用来建图，以减小在嵌入式设备的运算压力。

## 1.1  LibraryF 数据集

![Library hall — reconstructed area — L27 — default height handling](images/optimization_l27/default/libraryf_maps.png)
四个图像分别是 L27 在 LibraryF 数据集上跳帧0、1、2、3的建图效果

![Library hall — side profiles in two viewing directions — L27 — default height handling](images/optimization_l27/default/libraryf_side_profiles.png)
图像分别是 L27 在 LibraryF 数据集上跳帧0、1、2、3的 Z 轴两个方向视图

![Library hall — revisit matching — L27 skip 0–3 — default height handling](images/optimization_l27/default/libraryf_revisit_all.png)
四个图像分别是 L27 在 LibraryF 数据集上跳帧0、1、2、3的回环触发位姿图

## 1.2 field 数据集

![Field — reconstructed area — L27 — default height handling](images/optimization_l27/default/field_maps.png)
四个图像分别是 L27 在 field 数据集上跳帧0、1、2、3的建图效果

![Field — side profiles in two viewing directions — L27 — default height handling](images/optimization_l27/default/field_side_profiles.png)
图像分别是 L27 在 field 数据集上跳帧0、1、2、3的 Z 轴两个方向视图

![Field — revisit matching — L27 skip 0–3 — default height handling](images/optimization_l27/default/field_revisit_all.png)
四个图像分别是 L27 在 field 数据集上跳帧0、1、2、3的回环触发位姿图。图3回环未识别是由于该数据集能够用于回环识别的长度较短，而这段时间恰好正处于回环检测冷却导致没有识别出来。

# 2 是什么导致现在的建图问题

当前看到的建图问题主要有两类：**地图在高度方向分层**，以及**墙体弯曲/点云帧无法对齐/回环缺失或错误**。它们分别对应传感器-前端层面的 z 漂移与“后雷达缺失 + 错误回环”的复合影响。下面分开分析。

## 2.1 地图分层原因分析

### 2.1.1 原因分析

单纯的前端 LIO 的 z 估计从约 0 漂到约 −8.5 m。结合长时段的前向坡度估计（约 240–480 s 持续偏负 2.7–3.0°，见下图），Z轴的垂直位移是**雷达安装和标定角度偏移/前端姿态误差引起的 z 漂移**。

![Forward ground slope and front-end vertical travel over time](images/optimization_l27/problem/01_forward_slope_and_vertical_travel.png)
图中蓝色线条是数据集 LibraryF 中的俯仰角统计，紫色线条是前端 LIO 点云匹配计算得到的Z轴高度。

![Field — forward ground slope and front-end vertical travel over time](images/optimization_l27/problem/01b_field_forward_slope_and_vertical_travel.png)
图中蓝色线条是 field 数据集中的俯仰角统计（前向地面坡度），紫色线条是前端 LIO 计算得到的 Z 轴高度。![Field — forward ground slope and front-end vertical position statistics](images/optimization_l27/problem/01c_field_pitch_lioz_statistics.png)
统计汇总：左上为俯仰角随时间变化，右上为前端 Z 轴高度随时间变化，左下为俯仰角分布，右下为前端 Z 轴高度分布。


具体机制：

1. **雷达安装和标定角度偏差与前端姿态/IMU 积分误差。** 前后雷达的安装角/俯仰与 IMU 坐标系并非理想对准；前后帧还存在百毫秒级拼合。前端把这种系统性俯仰偏差积分成 z 方向的持续位移，同时把前向地面坡度估计成约 −2.7°～−3.0°。原始点云本身并没有两层地面；是前端位姿输出的 z 在漂。
2. **误差随行程累积，而不是固定常数。** 单帧点云的三视图（约 370 s、32,353 点、92 条扫描线，见下图）也能看到局部垂直结构本身是存在的；问题出在多帧之间的位姿 z 没有落在同一水平面。

![One raw scan seen along three directions](images/optimization_l27/problem/02_raw_scan_three_views.png)

*One raw scan seen along three directions (about 370 s; 32,353 points; 92 scan lines). Left: looking along X (Y–Z); middle: looking along Y (X–Z); right: looking along Z (X–Y). Colour indicates height relative to the sensor.*

3. **为什么前端 z 漂移会变成“分层地图”。** 默认方案保留完整 3D 位姿图：motion/回环边是 6DoF 相对约束，z 与 pitch/roll、x/y 相互耦合。z 漂移没有被完全约束时，回环之前/之后的关键帧位姿会落在不同的高度上；叠加到一起后，side profile 上呈现出上下错开的“多层”地面带，而实际物理地面只有一层。
4. **这不是改回环参数能真正修复的。** 它属于前端角度误差/姿态估计问题，不在回环识别层；本方案不调整外参标定、不靠大量表面特征去硬拉平前端，而是在此基础上保证回环识别鲁棒，并把“最终成图高度一致”作为一个可选的显式后处理目标。

### 2.1.2 单层图（with_height）的使用

如果我们只需要建立单层图以提升Z轴高度的一致性，在运行配置中把 `loop_closing.with_height` 设置为 `true` 即可：

```yaml
loop_closing:
  with_height: true
```

L27 中该选项的实现语义：

- **高度先验不进入 online 回环几何**：online 位姿优化、回环候选匹配、online 接受、final 队列验证与 final loop 优化都按默认 L26 几何运行；因此回环触发、online/final 接受边和 adaptive-Z 与默认逐项一致。
- **final 回环全部接受后再做高度一致求解**：`ApplyHeightConsistency()` 重新建立全图优化，包含所有 motion 边、全部已接受回环边，以及每个关键帧的 `z=0` 高度先验（σ=0.1 m，information=100），首帧固定、其余关键帧自由，LM 优化后更新用于 `SaveMap` 的位姿。它不是把关键帧 z 直接置 0，而是带运动/回环约束的联合求解；顶视图足迹因此与默认一致。
- **默认 `with_height: false`** 保留完整 3D 结果，原有 L26 默认行为不变。

**注意**：`with_height` 的绝对 `z=0` 强先验适合单层任务；如果任务本身是真实多层或存在较大真实坡道，应使用默认 `with_height: false`。它也不修复前端角度漂移的根因，只是给最终地图一个高度一致的单层约束。

#### LibraryF 数据集（with_height: true）

![Library hall — reconstructed area — L27 — height kept consistent](images/optimization_l27/height/libraryf_maps.png)
四个图像分别是 L27 在 LibraryF 数据集上跳帧 0、1、2、3 的单层建图效果（with_height）

![Library hall — side profiles in two viewing directions — L27 — height kept consistent](images/optimization_l27/height/libraryf_side_profiles.png)
图像分别是 L27 在 LibraryF 数据集上跳帧 0、1、2、3 的 Z 轴两个方向视图（with_height）


![Library hall — revisit matching — L27 skip 0–3 — height kept consistent](images/optimization_l27/height/libraryf_revisit_all.png)
四个图像分别是 L27 在 LibraryF 数据集上跳帧 0、1、2、3 的回环匹配图（with_height）

#### field 数据集（with_height: true）
![Field — reconstructed area — L27 — height kept consistent](images/optimization_l27/height/field_maps.png)
四个图像分别是 L27 在 field 数据集上跳帧 0、1、2、3 的单层建图效果（with_height）

![Field — side profiles in two viewing directions — L27 — height kept consistent](images/optimization_l27/height/field_side_profiles.png)
图像分别是 L27 在 field 数据集上跳帧 0、1、2、3 的 Z 轴两个方向视图（with_height）

**回环匹配图**

![Field — revisit matching — L27 skip 0–3 — height kept consistent](images/optimization_l27/height/field_revisit_all.png)
图像分别是 L27 在 field 数据集上的回环匹配图（with_height）


---

## 2.2 无法回环、错误回环导致的墙壁弯曲

### 2.2.1 无法回环是由于大部分只有前雷达有效，导致物体特征减少

下面两图直接展示后雷达发布的**不稳定性**。每个数据集一张图，分三部分：

- **A. 逐帧 ring 时间线**：上下两条轨道分别是前雷达和后雷达每帧的 ring 数（最高 96 线）；红色背景表示该帧后雷达缺失；
- **B. 局部放大**：连续几十帧的逐帧柱状，粉色背景标出后雷达缺失的帧；
- **C. 缺失间隔统计**：相邻两次后雷达缺失之间隔了多少帧（不是只统计总数）。

**LibraryF 数据集**

![LibraryF — rear radar publication instability](images/optimization_l27/problem/06_front_rear_publication_libraryf.png)
图：LibraryF 后雷达发布不稳定性。A 为全程逐帧 ring，B 放大帧 90–130，C 为前 1,714 帧内相邻缺失帧的间隔分布。

- LibraryF 共 **11,098 帧**；前雷达每帧都在；后雷达只出现 **1,487 帧（13.4%）**，缺失 **9,611 帧（86.6%）**；后雷达总点数只占 **14.1%**。
- 前 1,714 帧中已经有 **227 次单帧缺失**；相邻两次缺失的间隔中位数为 **10 帧**（多数 2–10 帧）。B 图放大的帧 90–130 中，后雷达就在 **97、100、116、127** 帧缺失，而其余帧正常发布。
- 从第 1,714 帧起进入**连续 9,384 帧的完全缺失**，之后只剩前雷达。也就是说 LibraryF 既有“隔几帧掉一次”的早期不稳定，也有之后彻底失去后雷达视野的问题。

**Field 数据集**

![Field — rear radar publication instability](images/optimization_l27/problem/07_front_rear_publication_field.png)
图：Field 后雷达发布不稳定性。A 为全程逐帧 ring，B 放大帧 95–130，C 为相邻缺失帧的间隔分布。

- Field 共 **3,575 帧**；后雷达在 **3,044 帧（85.1%）**出现，但存在 **531 次单帧掉线（14.9%）**；3,044 个前后组帧中另有 1,081 帧线数不全（后雷达出现时也有 77 帧少于 96 线）。
- 相邻两次掉线的间隔中位数只有 **4 帧**，p90 为 15 帧，最大 53 帧；大多数掉线间隔在 2–10 帧。B 图放大的帧 95–130 中，后雷达在 **96、101、104、108、113、115、126** 帧缺失，中间只隔了 2–11 帧就再次掉线。
- 也就是说 Field 的后雷达并不是稳定连续发布，而是**每隔几帧就整帧丢失一次**；虽然总点数占 54.9%，但关键帧一旦落在缺失帧或缺线帧上，前后视野就会突然不完整。

**为什么这会导致回环困难：**

1. **前后视野时有时无，几何约束不稳定。** LibraryF 有 86.6% 的帧完全失去后雷达；Field 虽然 85.1% 的帧有后雷达，但平均每隔 4 帧就掉一次、且 1,081 帧缺线。回环候选需要足够多、分布足够开的稳定特征来支撑 NDT 初配准与 GICP 精配准；后雷达缺失/缺线帧不仅少了后方结构，前后点的分布也会突变，候选可能进不了队列或在最终验证中被淘汰。
2. **跳帧会进一步减少可用观测。** skip 越大，用于匹配的更新越稀疏：Field skip 2（every 3rd scan）最终没有接受任何回环，首尾距离 7.26 m；LibraryF 的 final 新增接受边也随 skip 变化（9 / 14 / 12 / 6），并不是抽帧越多越稳。跳帧能降低嵌入式平台的算力压力，但代价是回环候选与重叠更容易不足，因此需要更鲁棒的多帧验证，而不是降低门槛硬接受。
3. **“隔几帧掉一次”比单纯少一半点更麻烦。** 后雷达重新出现时点云分布、时间覆盖都可能变化；某组点跨越不同扫描窗口时还会带来运动畸变和匹配质量下降。只剩前组时，结构分布更偏向一侧，容易在长廊/拐角出现方向性退化，回环更少。
4. **平台约束下的取舍。** RK3588 等平台算力有限，无法通过大规模表面特征提取弥补视野/线数缺失；可行的是把有限观测下的回环识别做稳：多帧队列、严格几何门限、多假设与最终复核，避免把错误候选当真，同时尽量保留可通过验证的回环。缺少前后双视野带来的信息损失无法被算法“无中生有”，只能通过更鲁棒的验证与优化减少错误。

### 2.2.2 错误的回环在优化时会强行扭曲地图，导致墙壁弯曲，点云帧无法对齐等问题

回环边在图里是一个**很强的 6DoF 相对位姿约束**。错误回环一旦被接受，优化器不会知道它是错的：它会把误差分摊到整条轨迹/所有关键帧上，导致墙体被拉弯、同一面墙出现重复/错位、相邻点云帧对不齐；而原本正确的回环也会被错误的图结构牵连。常见来源：

1. **相似但错误的位置（重复结构/单侧视野）。** 缺少后雷达时，可用特征减少，NDT/GICP 更容易在相似走廊、相似墙角处找到高重叠但错误的锚点；若仅凭重叠分数/初始残差接受，错误相对位姿会被写进图。
2. **错误累积与“看起来合理”的弱约束。** 漂移大时，错误候选的相对位姿也可能给出不小的重叠和内点数；尤其当在线几何本身已被压变（例如旧版把高度先验放进 online），错误候选的残差被掩盖，可能被当作“可接受”的弱回环。之后每一次优化都会在多个关键帧上分摊这个错误，墙体弯曲和点云错位会累积放大。
3. **即使拓扑正确，过大的校正也会造成局部扭曲。** 正确锚点但若跨越较大的漂移/角度差，单次大改正也可能让附近帧被拉弯；因此需要多帧一致性和校正量上限，并按队列逐个 trial，不接受就回滚。

本方案在数据中的直接证据：

- **旧版在线高度先验的错误/弱回环实例（历史对照，非 L27 默认）**：旧 `with_height` 把 z=0 压进 online 后，trigger 662 接受了 `q662→a362`：GICP inlier 0.486、median 0.486 m、p90 2.011 m，相对旋转残差达 **47.9°**；默认同 trigger 接受的是 `q661→a355`：inlier 0.753、median 0.212 m、p90 1.128 m、旋转残差仅 **6.53°**。这类弱/错误约束进入图后，最终地图顶视图范围从默认 X[−83.4, 205.9]、Y[−270.2, 28.6] 偏移到 X[−95.8, 194.3]、Y[−262.5, 36.8]，墙体/轮廓出现整体扭曲，final 新增接受边也从 9 降到 3。这说明**错误的图约束会直接改变整个地图的几何，而不是只影响一条边**。
- **L27 默认（`with_height: false`）的过滤行为**：在 LibraryF all scans 中，event 698 被 final 拒绝（large change: move 17.72 m / 10.4°，post-fit error 25.4）；event 611、655 被标为 too uncertain；这些候选如果被当作正确回环加入图，正是“墙壁弯曲、点云无法对齐”的来源。当前 final 队列通过多帧一致性（连续帧相对运动与 LIO 一致）、重叠度、内点/中位/p90、校正上限、尾部放宽与 post-χ² 等门限把它们挡在外面；接受前逐个队列 trial，只有代价下降且满足约束才加入，否则回滚（见 §3）。
- **错误回环与无法回环的耦合**：缺少后雷达导致回环更少；回环少又让累积漂移更大，正确回环的残差/校正变大、更难通过门限；而放宽门限去找回环又会增加错误回环风险，反而造成墙壁弯曲。因此方案必须在“多接受正确回环”与“拒绝错误回环”之间用多帧一致性/校验做平衡，而不是简单调低接受阈值。

从地图表现看：

- 只有单向雷达或少回环时，墙体/走廊容易沿行进方向漂移、出现重影或长墙不直（对应回环不足）；
- 错误回环被接受时，墙体可能被“折弯”成不符合物理的形状，原本对齐的相邻帧被拉偏（对应错误约束进入优化）；
- 由于没有 surveyed ground truth，不能仅凭“看起来直”判断；本方案用回环事件一致性、接受/拒绝原因、回环前后位姿变化、顶视图与高度分布共同判断。

---

# 3 当前的优化方案

当前 L27 的默认方案是 **L26 的队列化回环 + 工程优化**，并在此基础上提供**可选的 L27 高度一致单层化**（`with_height: true`）；默认 `with_height: false` 保持完整 3D 与 L26 行为。整体流程：

```text
前向点云/IMU → 帧重组（B4）→ 前端 LIO → 关键帧
                                      ↓
                    队列触发（len=3）→ 多候选几何验证
                                      ↓
               online 接受/回滚（Cauchy/残差）→ 优化位姿
                                      ↓
                        （离线结束时）final 队列复核/IRLS
                                      ↓
         默认：完整 3D 地图        with_height=true：额外高度一致全图求解
```

## 3.1 L26 方案

L26 在 L22 的 queue-loop 算法上不做回环判据改动，重点是把“识别—验证—优化”做成可在低算力平台稳定运行的确定性流程：

1. **B4 前端优化（M20 默认）**
   - 计时点从逐点 `std::string` 改为 timed-point owner/offset；
   - 每帧 ring 集合改为 192-bit bitmask；
   - B4 输出 hash 与旧实现一致（`6524743002425512760`），只降低前端开销；同时用真实点时间戳处理 100 ms/200 ms 不等的帧覆盖，不假设每帧都是均匀 100 ms。
2. **确定性 miao 优化器**
   - `LinearizeOplus` 保持并行；
   - `ConstructQuadraticForm` / `CopyHessianToSolver` 按 `ActiveEdges` 顺序串行；
   - 默认在线回环优化用 **serial miao**，消除并行归约造成的随机性；`LIGHTNING_MIAO_PARALLEL` 仅作诊断覆盖。
3. **异步提交窗口**
   - 离线也由 keyframe 线程执行回环处理，映射主线程不被 NDT/GICP 阻塞；
   - pending keyframe 以“上一已提交 opt pose × LIO delta”rebase，保证异步期间状态连续。
4. **final 固定窗口 post-χ² 修正**
   - 固定前缀中的 trial 边不在优化器 active set 内，之前读取到未初始化的 χ²；现在读取前显式 `ComputeError()`；
   - 不改变 final 接受规则、IRLS 或 adaptive-Z 参数。
5. **队列与几何门限（默认参数写在代码里，不再依赖启动脚本）**
   - 队列：len=3、触发 span<4.5、anchor 年龄≥100、anchor 间隔≥10、score≥0.6、GICP inlier≥0.3 且 median≤0.5 且 p90≤3.0、去掉 raw χ² 门槛、单候选也入队、允许 tail→head backtrack；
   - 冷却：online 接受后 20 个 kf，拒绝/失败后 5 个 kf；
   - NDT 多尺度：30, 10, 5, 2, 1 m（coarse step 2.0、100 iters）；
   - 默认 async + serial、M20 B4、`with_height: false`；
   - 启动流程回归 README：`source scripts/setup.bash` + `ros2 run lightning run_slam_offline --config ... --input_bag ... --map_path ...`，无专用运行脚本。
6. **final 队列验证与加权**
   - 在 final 阶段用多帧队列（连续 3 帧）验证 online 没有选中的候选：最多 12 个假设，含前 4 个空间锚点（半径 25 m），不做 local-NDT coarse 对齐；
   - 连续帧的 loop 隐含相对运动必须与原始 LIO 相对运动一致（`rel_dt ≤ 1.5 m`、`rel_dr ≤ 8°`；尾部可放宽到 4.5 m / 16.5°）；校正量也有上限（corr_t≤12 m、corr_r≤25°）；
   - 以重叠度、内点率、校正量排序/验收；final 新边先按队列单独 trial，接受则保留、否则回滚；
   - 固定 final 窗口 100 kf；接受后的新边做 IRLS 全权重再优化（ref χ²=20、2 次迭代、min weight 0.05）；
   - adaptive-Z：按 anchor/query 的高度差范围判断 single-level 或 multi-level；single-level 时把 **final 新边**的 z 平移权重置 0，多层的 z 平移权重保留。
7. **验收结果（默认模式）**：LibraryF 的 final 新增接受边为 9 / 14 / 12 / 6，Field 为 2 / 3 / 0 / 3；默认高度模式无高度约束、保留完整 3D 估计。

## 3.2 L27：高度约束与回环几何解耦

L27 在 L26 基础上新增**可选的**高度一致单层模式；`with_height: false` 时行为、参数和结果与 L26 完全一致。该模式要回答的是：**如何在保住 L26 回环识别结果的同时，得到 Z 一致的最终地图。**

关键设计是把高度约束从 online 回环几何中移出：

- `with_height: true` 时，online 位姿优化、回环候选匹配、online 接受、final 队列验证和 final loop 优化都按默认 L26 几何运行，**不添加** `EdgeHeightPrior`；
- 所有回环边接受并完成 final 求解后，`ApplyHeightConsistency()` 再对全图做一次高度一致优化：
  - 所有相邻关键帧的 motion 边（完整 6D）；
  - online 与 final 已接受的全部回环边；
  - 每个关键帧的 `z=0` 高度先验（σ=0.1 m，information=100）；
  - 首帧固定，其余关键帧自由，LM 优化 100 次；优化后的位姿用于 `SaveMap`。
- 这样高度约束只影响**最终已接受回环网络之上的位姿求解**，不会改变“哪些回环被识别/接受/加入图”。

结果：所有 8 组 height 运行的回环触发、online 接受、final 新增接受边和 adaptive-Z 与默认逐项一致；同时 LibraryF 高度带从 −7.86 ~ −7.00 m 收敛到 −0.83 ~ −0.75 m，Field 从 −4.01 ~ −2.90 m 收敛到 −0.78 ~ −0.76 m；顶视图足迹与默认一致。**默认仍为 `with_height: false`**；高度一致模式是面向单层成图的最终一致性约束，而不是在线回环优化或对高度漂移根因（前端角度/姿态误差）的修复。

## 3.3 方案与问题对应关系

| 问题                                | 采用的措施                                                                                                                    | 目的 / 取舍                                                                    |
| ----------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| 200 ms 拼帧、帧时长/线数不规则      | 真实点时间戳 + B4 定时点重建 + 192-bit ring mask；异步 keyframe 处理与独立回环线程                                            | 不假设每帧 100 ms；降低前端高频分配，避免回环阻塞映射；不改变传感器输入事实    |
| 后雷达不稳定 / 仅前雷达 → 回环少   | 多尺度 NDT + GICP 严格门限、3 帧队列触发、tail→head backtrack、final 多假设复核                                              | 用有限观测尽量找到稳定回环；不依赖大规模表面特征，适配 RK3588 等低算力平台     |
| z 漂移造成分层                      | 默认 `with_height: false` 保留完整 3D；可选 `with_height: true` 在 final 接受回环后做高度一致求解                         | 默认不引入 z 约束；单层展示时同时保留默认回环网络，不牺牲回环数                |
| 错误回环 → 墙壁弯曲/点云错位       | online Cauchy 鲁棒核 + 严格 quality/p90 门限 + 多帧一致性（rel_dt≤1.5 m/rel_dr≤8°）+ 校正量限制 + 接受前 trial/回滚 + IRLS | 降低错误约束进入图的概率；可能牺牲部分正确但波动大的回环，不做“降门槛换数量” |
| 错误回环与高度先验互相污染          | L27 将高度约束从 online 回环几何解耦，仅在 final 后求解                                                                       | 避免高度压平改变匹配几何/锚点选择；回环决策与默认一致，并得到单层图            |
| 部分设置仍无回环（如 Field skip 2） | 保持严格验证、不硬接受；用单层高度求解改善首尾几何                                                                            | 无 GT 下不把“更少回环”伪装成精度提升；当前限制明确记录                       |

---

# 4 数据、局限与复现

- **运行环境**：WSL Ubuntu 22.04，空目录 fresh clone L27（`7ec74be`），`scripts/build.sh` 从零编译（4 min 10 s）；运行使用 README 标准的 `ros2 run lightning run_slam_offline --config ... --input_bag ... --map_path ...`，清空 `LIGHTNING_*` 环境变量。
- **配置**：`{libraryf,field}_skip{0..3}_{base,height}.yaml`；base 与 height 仅 `loop_closing.with_height` 不同，均 `system.with_ui: false`。所有 16 次运行的 stdout/stderr/console/details 日志、汇总表随图件包提供（`design_v1_L27_figures.zip`）。
- **指标定义**：`z 1st percentile` 为整张导出地图点云高度的 1% 分位；`height spread` 用高度标准差；首尾距离是轨迹起点到终点的三维距离，仅作一致性参考（LibraryF 的首尾不一定在同一物理位置）。
- **局限**：
  - 无 surveyed ground truth，本文以回环决策一致、顶视图足迹、高度分布和首尾距离作客观检查，不等同于绝对几何精度；
  - LibraryF 的 z 漂移来自前端角度/姿态误差，L27 的高度一致性是最终成图约束，不是对漂移根因的修复；
  - `with_height: true` 仍使用强绝对 z=0 先验，不适合真实多层/坡道任务；
  - 雷达帧的 200 ms 拼接、后组不稳定和缺线是输入事实，系统做兼容而非声称消除；
  - 默认 `with_height: false` 保留 L26 的完整 3D 结果；
  - field 的后组大部分时间在线，但存在 531 帧仅前组、1,081 帧含组帧线数不全、1,270 帧约 200 ms 覆盖；仍需要鲁棒回环和严格验证。

### 图件与数据索引

- 完整图注、每张图的用途与提纲对应：`design_v1_L27/FIGURES_INDEX.md`
- 16 次运行汇总：`design_v1_L27/all_16_runs_summary.csv`
- 地图指标对比：`design_v1_L27/l27_map_summary.csv`
- 原始帧统计：`design_v1_L27/data/raw_publish_stats.csv`、`design_v1_L27/data/field_raw_publish_stats.csv`；field 逐帧前后组统计脚本：`design_v1_L27/field_group_stats.py`
- field 俯仰角/LIO Z 逐帧数据与统计脚本：`analysis/libraryf_20261223/field_pitch_lioz/all_frames_pitch_lioz.csv`、`plot_field_pitch_lioz.py`
- 图件包：`design_v1_L27_figures.zip`（配置、日志与汇总；最新回环总图、field 统计图与 ring 图以 `doc/images/optimization_l27/` 为准）
- 根因/兼容性分析补充：`design_v1/HEIGHT_DECOUPLED_SOLUTION.md`、`design_v1/WITH_HEIGHT_LOOP_REGRESSION_ANALYSIS.md`
