# L26 — L25（post-fix）正式命名

**L26 = L25 post-fix = L22 回环算法 + B4 用时优化 + async commit-window + serial miao optimizer + final fixed-window post_chi2 `ComputeError()` 修复。**

- 与 L24（detpar sync）在 LibraryF skip0–3 上 online+final 全等价：triggers、GICP、final accepted、adaptive、map 指标一致。
- 与 L25（pre-fix）区别：final trial fixed-window qedge 不再读未初始化 `error_`；skip2/skip3 final accepted 已按真实 post_chi2 更新。
- L26 默认模式：async + serial miao（`LIGHTNING_LOOP_ASYNC=1`,`LIGHTNING_MIAO_PARALLEL=0`）；L24 保留为确定性 sync 对照。
- 脚本：`run_L26_libraryf.sh`、`run_L26_field.sh`；labels：`L26_skip0..3`、`L26_field_skip0..3`。
- 结果：`L26_libraryf_field_report.md`；图：`L26_images/`。
