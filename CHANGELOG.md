# 更新日志 / Changelog

## [0.1.0] - 2026-12-27

- 中文：新增 MoonBit WASM 求解内核（可视图切点图 + Dijkstra），与 TS 逐位一致，支持编译期切换与严格禁回退。
  English: Added the MoonBit WASM solver core (visibility tangent graph + Dijkstra), bit-exact with the TS implementation, with compile-time switch and strict no-fallback mode.
- 中文：修复 EDA 沙箱创建 Worker 失败导致静默回退主线程、WASM 同步求解卡死编辑器的问题。
  English: Fixed Worker creation failing in the EDA sandbox (silent main-thread fallback that let synchronous WASM solving freeze the editor).
- 中文：修复同网铜合并后清理旧图元报 PRIMITIVE_NOT_FOUND。
  English: Fixed PRIMITIVE_NOT_FOUND when cleaning up old primitives after same-net copper merge.
- 中文：日志统一 `[RRouter]` 前缀，WASM 相关追加 `[RRouter] [WASM]`。
  English: Unified log prefixes to `[RRouter]`, with `[RRouter] [WASM]` for WASM-related logs.
- 中文：参数窗重排为 372px 双 tab（设置 / 布线网络），进度窗一行统计 + 常驻求解内核状态，hover 提示中英双语。
  English: Redesigned the 372px params dialog with dual tabs (Settings / Nets), single-row progress stats with a persistent solver-kernel chip, and bilingual hover tips.
- 中文：`npm run build` 不再自动改版本号；`npm run build:dev` 打包追加 `-月日时分` 版本号。
  English: `npm run build` no longer bumps the version; `npm run build:dev` appends `-MMDDHHmm` to the package version.

## [0.0.207] - 2026-12-26

- 中文：拓扑橡皮筋布线（可视图 + Dijkstra，网格/协商网格兜底）与「拉紧已有布线」双能力。
  English: Dual capabilities — topological rubber-band routing (visibility graph + Dijkstra with grid/negotiated-grid fallback) and "Tighten Existing Routing".
- 中文：支持布线层/网络筛选、自动网络排序、撕毁重布、实时预览。
  English: Added layer/net filters, automatic net ordering, rip-up reroute and live preview.
- 中文：进度窗展示布通率/飞线布通率、分阶段进度与诊断日志。
  English: Progress dialog shows routing rate, ratline coverage, staged progress and diagnostic logs.
