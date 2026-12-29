# L25 final 差异定位与修复（online + final 全等价）

## 现象
- `detpar async` skip0：q547-549 final trial 的 `max_post_chi2=3.38e9` → 被拒；detpar sync 接受。
- `serial async` skip1：q530-532→a48 final trial `max_post_chi2=2.0e6` → 被拒；L24 sync 接受。
- **online 全部一致**：triggers、LIO state/pose、全部 GICP try 值都相同；差异只发生在 `FINAL_QUEUE_VERIFY`。

## 根因（final 中预存 bug，被 async 堆布局暴露）

- `RunFinalOptimization` 的 final window=100 → `free_start=614`，`i<614` 的顶点 fixed。
- 队列 `q547-549→a37`、`q530-532→a48`、`q491-493→a102` 的两端都在 fixed prefix → 这些 trial edge 被 `InitFromRaw` 排除出 active set，`Optimize` 从不调用它们的 `ComputeError()`。
- 但 `max_post_chi2` 循环仍调用 `e->Chi2()`；`Chi2()` 是 `error_.dot(information_*error_)`，即读缓存的 `error_` → **未初始化内存**。
- sync 的堆布局碰巧读出 0/小数 → accept；async 的堆布局读出 2e6/3.38e9 → reject。
- 所以这不是 online 退化、也不是 final 接受规则/参数问题；是 final 的 post_chi2 诊断读未初始化 `error_`。

## 修复
`loop_closing.cc`：计算 `max_post_chi2` 前对每条 qedge 显式 `e->ComputeError()`；再读取 `Chi2()`。不改 final 的参数/接受规则/IRLS/adaptive Z/optimizer。

## 修复后验证（LibraryF skip0–3）

- L24 = `L24_fix_skip*`（detpar sync，skip0 label `L24_fix_detpar_sync_skip0`）
- L25 = `L25_fix_skip*`（serial async，skip1 label `L25_fix_serial_async_skip1`）
- 另：`L25_fix_detpar_async_skip0` 修复后与 detpar sync 的 113 个事件逐项完全相同 → detpar+async 也闭合。

| skip | online trigger/GICP | final accepted | L24 map max/mean | L25 map max/mean |
|---|---|---|---|---|
| 0 | 一致 | 一致（3q/9e） | 2.99/1.49 | 2.99/1.49 |
| 1 | 一致 | 一致（5q/14e） | 2.59/2.37 | 2.59/2.37 |
| 2 | 一致 | 一致（4q/12e） | 7.01/5.32 | 7.01/5.32 |
| 3 | 一致 | 一致（2q/6e） | 1.00/0.50 | 1.00/0.50 |

### 修复后 final accepted（L24 = L25）
- skip0：q547-549→a37；q491-493→a102；q689-691→a315（9e）
- skip1：q530-532→a48；q502-503→a43；q673-675→a308；q666-668→a307；q680-682→a294（14e）
- skip2：q508-510→a56；q527-529→a0；q534-536→a20；q457-459→a103（12e）
- skip3：q521-523→a30；q448-450→a72（6e）

### 修复前后变化（post_chi2 从垃圾值变真实值）
- skip0/skip1：final accepted 不变；
- skip2：final accepted 15→12 edges（去掉 q410-412/q417-419→a132/a103；新增 q508-510→a56）；map 汇总指标不变（7.01/5.32·5.19·1.18·1.72/2.12·ghost105）。
- skip3：final accepted 3→6 edges，恢复 q521-523→a30（与历史 L22 skip3 相同）；map 汇总指标不变（1.00/0.50·0.55·1.52·3.71/4.50·ghost20）。
- 修复使 final post_chi2 可复现；map 指标没变差。

## 结论
- **L25 现在与 L24 在 LibraryF skip0–3 的 online + final 上完全等价**（trigger/GICP/final accepted/adaptive/map 全一致）。
- L25 更快（online mean 96.43s vs L24 118.22s；wall 150.7/108.1/92.5/80.1s）且 mapping 尾延迟消失（≤50ms）；**L25 可作为实时建图+完整 final 的默认推荐**，L24 保留为确定性 sync 对照。
- 仍需注意：确定性分支（L24/L25）与历史 OMP4 随机 run 的 map 指标有已知差异（skip0/skip3 部分指标）；field 尚未用 L25 全矩阵重跑。
