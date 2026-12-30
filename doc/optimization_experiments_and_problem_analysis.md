# 优化方案：实验与问题分析

版本：L27（分支/tag `L27`）  
数据：LibraryF（11,098 帧）与 field（3,575 帧），各含 skip 0–3 四个抽帧设置  
图件：所有结果图使用英文描述性标题，并以 **`L27 skip 0` … `L27 skip 3`** 标识设置；图中不使用算法缩写或版本内部术语。

---

## 0 问题定义与总体策略

现有雷达数据存在两类底层问题，它们无法靠回环后端彻底消除，只能通过鲁棒的回环识别去兼容：

1. **单个雷达帧的时间覆盖不规则，且前后雷达存在拼帧。** 11,098 个输入批次中，中位时长为 99.4 ms，p99 为 203.1 ms；其中 1,060 个包含前后两组的批次约覆盖 0.1 s，另有 **427 个批次把前后两组拼成约 0.2 s/帧**。在这 427 个约 0.2 s 的批次里，前组中位覆盖 99.9 ms / 38,201 点，后组中位覆盖 **172.6 ms / 67,274 点**，后组相当于把约两次扫描拼在一起。
2. **后雷达发布不稳定。** 1,487 个前后同帧批次中，1,394 个两组线数完整，**63 个缺后组线**、30 个缺前组线；前组单独出现的 9,611 个批次中还有 994 个缺线（984 个为 91–95 线，10 个少于 91 线）。前后两组只在前 3 分钟同时出现，之后只剩前组；后组从未单独成帧。

因此，帧的“200 ms 拼接”“线数不全”“前后组覆盖不一致”是输入层事实，而不是某次匹配的偶然失败。M20 Pro 的 RK3588 等平台算力有限，无法依赖大规模表面特征提取去绕开这些问题；本方案选择**强化回环识别与验证**——用队列化触发、几何校验、确定性优化和最终队列复核，把可复用的场景约束用起来，而不是增加昂贵的表面特征或重前端。

原始帧问题的统计图放在 **§2.2**（图 03–05）；分层/高度漂移的证据放在 **§2.1**（图 01–02）。后续章节中的“skip 0–3”分别表示 **all scans used / every 2nd scan used / every 3rd scan used / every 4th scan used**（每 1/2/3/4 次雷达更新参与一次建图）。

---

## 1.1 优化结果

以下全部来自 L27 的 fresh clone 运行：空目录 clone → 从零编译 → 按 README 标准命令离线运行，未设置任何 `LIGHTNING_*` 环境变量。每个数据集、每个 skip、每种高度模式各运行一次，共 16 次。

### 建图效果图、回环匹配图与 Z 轴两个方向视图

#### 默认高度处理（`with_height: false`）

**Library hall — 重建区域 — L27 — 默认高度处理（4 个抽帧设置）**

![Library hall — reconstructed area — L27 — default height handling](images/optimization_l27/default/libraryf_maps.png)

*Library hall — reconstructed area — L27 — default height handling. Panels: L27 skip 0 (all scans used), L27 skip 1 (every 2nd scan used), L27 skip 2 (every 3rd scan used), L27 skip 3 (every 4th scan used).*

**Library hall — 回环匹配 — L27 skip 0–3 — 默认高度处理**

![Library hall — revisit matching — L27 skip 0 — default height handling](images/optimization_l27/default/libraryf_revisit_0.png)

*Library hall — revisit matching — L27 skip 0 — default height handling.*

![Library hall — revisit matching — L27 skip 1 — default height handling](images/optimization_l27/default/libraryf_revisit_1.png)

*Library hall — revisit matching — L27 skip 1 — default height handling.*

![Library hall — revisit matching — L27 skip 2 — default height handling](images/optimization_l27/default/libraryf_revisit_2.png)

*Library hall — revisit matching — L27 skip 2 — default height handling.*

![Library hall — revisit matching — L27 skip 3 — default height handling](images/optimization_l27/default/libraryf_revisit_3.png)

*Library hall — revisit matching — L27 skip 3 — default height handling.*

**Library hall — Z 轴两个方向视图 — L27 — 默认高度处理**

![Library hall — side profiles in two viewing directions — L27 — default height handling](images/optimization_l27/default/libraryf_side_profiles.png)

*Library hall — side profiles in two viewing directions — L27 — default height handling. Top: looking along X (Y–Z); bottom: looking along Y (X–Z); columns: L27 skip 0–3.*

**Field — 重建区域 — L27 — 默认高度处理**

![Field — reconstructed area — L27 — default height handling](images/optimization_l27/default/field_maps.png)

*Field — reconstructed area — L27 — default height handling. Panels: L27 skip 0–3.*

**Field — 回环匹配 — L27 skip 0–3 — 默认高度处理**

![Field — revisit matching — L27 skip 0 — default height handling](images/optimization_l27/default/field_revisit_0.png)

*Field — revisit matching — L27 skip 0 — default height handling.*

![Field — revisit matching — L27 skip 1 — default height handling](images/optimization_l27/default/field_revisit_1.png)

*Field — revisit matching — L27 skip 1 — default height handling.*

![Field — revisit matching — L27 skip 2 — default height handling](images/optimization_l27/default/field_revisit_2.png)

*Field — revisit matching — L27 skip 2 — default height handling.*

![Field — revisit matching — L27 skip 3 — default height handling](images/optimization_l27/default/field_revisit_3.png)

*Field — revisit matching — L27 skip 3 — default height handling.*

**Field — Z 轴两个方向视图 — L27 — 默认高度处理**

![Field — side profiles in two viewing directions — L27 — default height handling](images/optimization_l27/default/field_side_profiles.png)

*Field — side profiles in two viewing directions — L27 — default height handling. Top: looking along X (Y–Z); bottom: looking along Y (X–Z); columns: L27 skip 0–3.*

#### 高度一致单层图（`with_height: true`）

**Library hall — 重建区域 — L27 — 高度保持一致（4 个抽帧设置）**

![Library hall — reconstructed area — L27 — height kept consistent](images/optimization_l27/height/libraryf_maps.png)

*Library hall — reconstructed area — L27 — height kept consistent. Panels: L27 skip 0–3.*

**Library hall — 回环匹配 — L27 skip 0–3 — 高度保持一致**

![Library hall — revisit matching — L27 skip 0 — height kept consistent](images/optimization_l27/height/libraryf_revisit_0.png)

*Library hall — revisit matching — L27 skip 0 — height kept consistent.*

![Library hall — revisit matching — L27 skip 1 — height kept consistent](images/optimization_l27/height/libraryf_revisit_1.png)

*Library hall — revisit matching — L27 skip 1 — height kept consistent.*

![Library hall — revisit matching — L27 skip 2 — height kept consistent](images/optimization_l27/height/libraryf_revisit_2.png)

*Library hall — revisit matching — L27 skip 2 — height kept consistent.*

![Library hall — revisit matching — L27 skip 3 — height kept consistent](images/optimization_l27/height/libraryf_revisit_3.png)

*Library hall — revisit matching — L27 skip 3 — height kept consistent.*

**Library hall — Z 轴两个方向视图 — L27 — 高度保持一致**

![Library hall — side profiles in two viewing directions — L27 — height kept consistent](images/optimization_l27/height/libraryf_side_profiles.png)

*Library hall — side profiles in two viewing directions — L27 — height kept consistent. Top: looking along X (Y–Z); bottom: looking along Y (X–Z); columns: L27 skip 0–3.*

**Field — 重建区域 — L27 — 高度保持一致**

![Field — reconstructed area — L27 — height kept consistent](images/optimization_l27/height/field_maps.png)

*Field — reconstructed area — L27 — height kept consistent. Panels: L27 skip 0–3.*

**Field — 回环匹配 — L27 skip 0–3 — 高度保持一致**

![Field — revisit matching — L27 skip 0 — height kept consistent](images/optimization_l27/height/field_revisit_0.png)

*Field — revisit matching — L27 skip 0 — height kept consistent.*

![Field — revisit matching — L27 skip 1 — height kept consistent](images/optimization_l27/height/field_revisit_1.png)

*Field — revisit matching — L27 skip 1 — height kept consistent.*

![Field — revisit matching — L27 skip 2 — height kept consistent](images/optimization_l27/height/field_revisit_2.png)

*Field — revisit matching — L27 skip 2 — height kept consistent.*

![Field — revisit matching — L27 skip 3 — height kept consistent](images/optimization_l27/height/field_revisit_3.png)

*Field — revisit matching — L27 skip 3 — height kept consistent.*

**Field — Z 轴两个方向视图 — L27 — 高度保持一致**

![Field — side profiles in two viewing directions — L27 — height kept consistent](images/optimization_l27/height/field_side_profiles.png)

*Field — side profiles in two viewing directions — L27 — height kept consistent. Top: looking along X (Y–Z); bottom: looking along Y (X–Z); columns: L27 skip 0–3.*

### 结果数据

| 数据集 | 设置 | triggers | online 接受 | final 新增接受边 | final 新增接受边（height） | z 1st percentile（默认 → height） | z 标准差（默认 → height） | 首尾距离（默认 → height） |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| LibraryF | skip 0 | 12 | 6 | 9 | **9** | −7.68 → **−0.83 m** | 3.83 → **2.68 m** | 232.70 → **229.71 m** |
| LibraryF | skip 1 | 16 | 5 | 14 | **14** | −7.45 → **−0.77 m** | 3.88 → **2.69 m** | 218.26 → 222.12 m |
| LibraryF | skip 2 | 16 | 5 | 12 | **12** | −7.86 → **−0.83 m** | 3.93 → **2.67 m** | 228.76 → **228.35 m** |
| LibraryF | skip 3 | 12 | 6 | 6 | **6** | −7.00 → **−0.75 m** | 3.30 → **2.65 m** | 223.06 → 223.36 m |
| Field | skip 0 | 1 | 0 | 2 | **2** | −2.90 → **−0.76 m** | 3.15 → **2.26 m** | 0.92 → **0.83 m** |
| Field | skip 1 | 1 | 0 | 3 | **3** | −3.07 → **−0.76 m** | 3.20 → **2.28 m** | 0.71 → **0.65 m** |
| Field | skip 2 | 1 | 0 | 0 | **0** | −3.33 → **−0.78 m** | 4.09 → **2.24 m** | 7.26 → **1.22 m** |
| Field | skip 3 | 1 | 0 | 3 | **3** | −4.01 → **−0.77 m** | 3.37 → **2.26 m** | 0.74 → **0.65 m** |

要点：

- **打开 height 后，回环决策与默认完全一致**：8 组的 triggers、online 接受、final 接受边、`FINAL_ADAPTIVE_Z` 逐项相同；因此回环匹配图右侧的事件卡片也与默认一致。
- **默认模式**下 LibraryF 的地面高度带约有 7–8 m 的漂移（1st percentile −7.86 ~ −7.00 m）；side profile 能看出地面带呈斜线/多层。
- **height 模式**下 LibraryF 地面 1st percentile 收敛到 −0.83 ~ −0.75 m、高度标准差降到约 2.65–2.69 m；两个方向的 side profile 都变为平直的单层地面。Field 各设置也收成单层，并且顶视图足迹与默认一致。
- **Field skip 2**：默认没有接受回环，首尾距离 7.26 m；height 模式保持同一回环集合（0 条），将环境压平（1st percentile −0.78 m，最低约 −5 m），首尾距离改善到 1.22 m。
- 8 组中 6 组首尾距离更小或持平；LibraryF skip 1 / skip 3 分别略大 3.86 m（1.8%）/ 0.30 m（0.1%）。它们本就不是首尾闭合回环，回环网络与顶视图一致；需要客观看待这点小差异，不能只看 z 指标宣称全面更优。

---

## 1.2 优化方案

### L26：回环队列方案与工程优化

L26 在 L22 的 queue-loop 算法上不做回环判据改动，重点是把“识别—验证—优化”做成可在低算力平台稳定运行的确定性流程：

1. **B4 前端优化（M20 默认）**
   - 计时点从逐点 `std::string` 改为 timed-point owner/offset；
   - 每帧 ring 集合改为 192-bit bitmask；
   - B4 输出 hash 与旧实现一致（`6524743002425512760`），只降低前端开销。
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
5. **L26 默认参数与队列规则（代码默认，不再依赖启动脚本）**
   - 队列：len=3、触发 span<4.5、anchor 年龄≥100、anchor 间隔≥10、score≥0.6、GICP inlier≥0.3 且 median≤0.5 且 p90≤3.0、去掉 raw χ² 门槛、单候选也入队、允许 tail→head backtrack；
   - 冷却：online 接受后 20 个 kf，拒绝/失败后 5 个 kf；
   - NDT 多尺度：30, 10, 5, 2, 1 m（coarse step 2.0、100 iters）；
   - 默认 async + serial、M20 B4、`with_height: false`；
   - 启动流程回归 README：`source scripts/setup.bash` + `ros2 run lightning run_slam_offline --config ... --input_bag ... --map_path ...`，无专用运行脚本。
6. **final 队列验证与加权**
   - 在 final 阶段用多帧队列（连续 3 帧）验证 online 没有选中的候选：最多 12 个假设，含前 4 个空间锚点（半径 25 m），不做 local-NDT coarse 对齐；
   - 连续帧的 loop 隐含相对运动必须与原始 LIO 相对运动一致（`rel_dt ≤ 1.5 m`、`rel_dr ≤ 8°`；尾部可放宽到 4.5 m / 16.5°）；
   - 以重叠度、内点率、校正量排序/验收；final 新边先按队列单独 trial，接受则保留、否则回滚；
   - 固定 final 窗口 100 kf；接受后的新边做 IRLS 全权重再优化（ref χ²=20、2 次迭代、min weight 0.05）；
   - adaptive-Z：按 anchor/query 的高度差范围判断 single-level 或 multi-level；single-level 时把 **final 新边**的 z 平移权重置 0，多层的 z 平移权重保留。
7. **验收结果（默认模式）**：LibraryF 的 final 新增接受边为 9 / 14 / 12 / 6，Field 为 2 / 3 / 0 / 3；默认高度模式无高度约束、保留完整 3D 估计。

### L27：高度约束与回环几何解耦

L27 在 L26 基础上新增**可选的**高度一致单层模式；`with_height: false` 时行为、参数和结果与 L26 完全一致。该模式要回答的问题是：**如何在保住 L26 回环识别结果的同时，得到 Z 一致的最终地图。**

关键设计是把高度约束从 online 回环几何中移出：

- `with_height: true` 时，online 位姿优化、回环候选匹配、online 接受、final 队列验证和 final loop 优化都按默认 L26 几何运行，**不添加** `EdgeHeightPrior`；
- 所有回环边接受并完成 final 求解后，`ApplyHeightConsistency()` 再对全图做一次高度一致优化：
  - 所有相邻关键帧的 motion 边（完整 6D）；
  - online 与 final 已接受的全部回环边；
  - 每个关键帧的 `z=0` 高度先验（σ=0.1 m，information=100）；
  - 首帧固定，其余关键帧自由，LM 优化 100 次；优化后的位姿用于 `SaveMap`。
- 这样高度约束只影响**最终已接受回环网络之上的位姿求解**，不会改变“哪些回环被识别/接受/加入图”。

结果：所有 8 组 height 运行的回环触发、online 接受、final 新增接受边和 adaptive-Z 与默认逐项一致；同时 LibraryF 高度带从 −7.86 ~ −7.00 m 收敛到 −0.83 ~ −0.75 m，Field 从 −4.01 ~ −2.90 m 收敛到 −0.78 ~ −0.76 m；顶视图足迹与默认一致。**默认仍为 `with_height: false`**；高度一致模式是面向单层成图的最终一致性约束，而不是在线回环优化或对高度漂移根因（前端角度/姿态误差）的修复。

---

## 2.1 分层现象

LibraryF 是**单层**建图任务；但前端 LIO 的 z 估计从约 0 漂到约 −8.5 m。结合长时段的前向坡度估计（约 240–480 s 持续偏负 2.7–3.0°），该垂直位移是**雷达角度偏移/前端姿态误差引起的 z 漂移**，不是真实楼层变化。它属于前端/传感器层面的问题：本方案不修改外参标定，也不靠大量表面特征提取去“拉平”前端；我们让回环识别在这种带漂移的 6D 几何上仍然鲁棒地工作。

![Forward ground slope and front-end vertical travel over time](images/optimization_l27/problem/01_forward_slope_and_vertical_travel.png)

*Forward ground slope and front-end vertical travel over time. Both quantities use the same vertical scale and zero line (one major tick every 2 units; minor tick 1). Light blue: spread of the forward slope within 30 s (10–90%); dark blue: smoothed forward slope; purple: front-end vertical position.*

原始单帧的三视图（约 370 s、32,353 点、92 条扫描线）显示：单帧的垂直结构本身存在，但帧级时间/角度问题叠加后，前端的 z 会随行进累计偏出；因此“高度一致”需要作为一个显式的最终成图约束来处理。

![One raw scan seen along three directions](images/optimization_l27/problem/02_raw_scan_three_views.png)

*One raw scan seen along three directions (about 370 s; 32,353 points; 92 scan lines). Left: looking along X (Y–Z); middle: looking along Y (X–Z); right: looking along Z (X–Y). Colour indicates height relative to the sensor.*

**如果想得到 Z 一致的单层图，把配置中的 `loop_closing.with_height` 设为 `true` 即可。** L27 的实现会把高度先验放到 final 回环接受之后，因此：

- 回环触发、online/final 接受边与默认一致，不会为了压平 z 而损失回环；
- 高度带显著收平（LibraryF z 1st percentile −7.68 ~ −7.00 m → −0.83 ~ −0.75 m）；
- 顶视图与默认足迹一致；Field skip 2 首尾距离从 7.26 m 改善到 1.22 m；
- 单层模式的结果图见 §1.1 的 height 版建图效果图、回环匹配图与 Z 轴两个方向视图。

需要注意：`with_height` 的强 `z=0` 约束会牺牲真实的高度变化；如果任务本身是多层/存在真实坡道，应使用默认 `with_height: false`。此外，高度约束不修正前端的角度偏移根因，只是让最终成图高度一致；LibraryF 的少量首尾距离差异（skip 1 +3.86 m、skip 3 +0.30 m）来自高度求解对姿态/水平的联动，回环网络没有改变。

---

## 2.2 雷达帧问题

### 帧时长、ring 线数、前后雷达发布

**帧时长统计图**：大多数批次覆盖约 0.1 s，427 个前后拼接批次覆盖约 0.2 s；中位 99.4 ms、p99 203.1 ms、最大 203.2 ms。

![How long one incoming scan batch covers](images/optimization_l27/problem/03_scan_batch_duration.png)

*How long one incoming scan batch covers. Most batches cover about 0.1 s; 427 batches contain both front and rear groups joined together and cover about 0.2 s.*

**ring 线数统计图**（对数纵轴）：8,617 个批次为完整前组 96 线；1,394 个批次为前后两组 192 线；994 个前组单独批次缺线（984 个为 91–95 线，10 个少于 91 线）。

![How many scan lines one batch reports](images/optimization_l27/problem/04_scan_lines_per_batch.png)

*How many scan lines one batch reports. 8,617 batches contain the complete front group (96 lines); 1,394 contain both groups (192 lines); 994 front-only batches have missing lines (984 report 91–95 lines; 10 fewer than 91).*

**前后雷达发布统计图**：左上/右上显示前后组只在最初 3 分钟同时出现，之后仅前组；左下显示 1,487 个前后同帧批次中 1,394 完整、63 缺后组线、30 缺前组线；右下显示 427 个约 0.2 s 批次中后组覆盖中位 172.6 ms / 67,274 点，前组 99.9 ms / 38,201 点（后组约为两次扫描拼接）。

![How the front and rear scan groups appear in the recording](images/optimization_l27/problem/05_front_rear_publication.png)

*How the front and rear scan groups appear in the recording. Top-left: what arrives each minute; top-right: front-only vs front+rear batches; bottom-left: missing scan lines in combined batches; bottom-right: group durations in about 0.1 s vs about 0.2 s batches.*

**问题与影响**：这些帧级事实会带来时间覆盖不一致、前后组线数/覆盖不均衡，以及部分时刻仅剩一个雷达组可用；它们无法通过调整回环参数消除。本方案不改变帧级输入事实，而是在此基础上通过 L26 的队列化鲁棒回环与 L27 的高度一致性解耦，尽量复用可靠的场景约束、避免昂贵的大规模表面特征提取；对于前后拼接导致的 200 ms 帧，系统以实际点时间戳和 B4 帧重组/异步处理兼容，而不是假设每帧都是均匀 100 ms。

---

## 3. 数据、局限与复现

- **运行环境**：WSL Ubuntu 22.04，空目录 fresh clone L27（`7ec74be`），`scripts/build.sh` 从零编译（4 min 10 s）；运行使用 README 标准的 `ros2 run lightning run_slam_offline --config ... --input_bag ... --map_path ...`，清空 `LIGHTNING_*` 环境变量。
- **配置**：`{libraryf,field}_skip{0..3}_{base,height}.yaml`；base 与 height 仅 `loop_closing.with_height` 不同，均 `system.with_ui: false`。所有 16 次运行的 stdout/stderr/console/details 日志、汇总表随图件包提供（`design_v1_L27_figures.zip`）。
- **指标定义**：`z 1st percentile` 为整张导出地图点云高度的 1% 分位；`height spread` 用高度标准差；首尾距离是轨迹起点到终点的三维距离，仅作一致性参考（LibraryF 的首尾不一定在同一物理位置）。
- **局限**：
  - 无 surveyed ground truth，本文以回环决策一致、顶视图足迹、高度分布和首尾距离作客观检查，不等同于绝对几何精度；
  - LibraryF 的 z 漂移来自前端角度/姿态误差，L27 的高度一致性是最终成图约束，不是对漂移根因的修复；
  - `with_height: true` 仍使用强绝对 z=0 先验，不适合真实多层/坡道任务；
  - 雷达帧的 200 ms 拼接、后组不稳定和缺线是输入事实，系统做兼容而非声称消除；
  - 默认 `with_height: false` 保留 L26 的完整 3D 结果。

### 图件与数据索引

- 完整图注、每张图的用途与提纲对应：`design_v1_L27/FIGURES_INDEX.md`
- 16 次运行汇总：`design_v1_L27/all_16_runs_summary.csv`
- 地图指标对比：`design_v1_L27/l27_map_summary.csv`
- 原始帧统计：`design_v1_L27/data/raw_publish_stats.csv`
- 图件包：`design_v1_L27_figures.zip`（29 张图 + 配置 + 日志 + 汇总）
- 根因/兼容性分析补充：`design_v1/HEIGHT_DECOUPLED_SOLUTION.md`、`design_v1/WITH_HEIGHT_LOOP_REGRESSION_ANALYSIS.md`
