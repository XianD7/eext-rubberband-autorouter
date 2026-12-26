# 更新日志 / Changelog

## [0.1.0] - 2026-12-27

- **中文**：新增 MoonBit WASM 求解内核（可视图切点图 + Dijkstra，与 TS 逐位一致，支持编译期切换与严格禁回退）；修复 EDA 沙箱创建 Worker 失败导致静默回退主线程卡死，日志统一 `[RRouter]` / `[RRouter] [WASM]` 前缀，参数窗重排为 372px 双 tab 并加中英 hover 提示。
- **English**: Added the MoonBit WASM solver core (visibility tangent graph + Dijkstra, bit-exact with TS, compile-time switch with strict no-fallback), fixed Worker creation in the EDA sandbox that silently fell back to the main thread and froze the editor, unified log prefixes to `[RRouter]` / `[RRouter] [WASM]`, and redesigned the 372px params dialog with dual tabs and bilingual hover tips.

## [0.0.207] - 2026-12-26

- **中文**：拓扑橡皮筋布线（可视图 + Dijkstra、网格/协商网格兜底）与「拉紧已有布线」双能力，支持层/网络筛选、自动网络排序、撕毁重布、实时预览与进度窗诊断。
- **English**: Dual capabilities — topological rubber-band routing (visibility graph + Dijkstra with grid/negotiated-grid fallback) and "Tighten Existing Routing" — with layer/net filters, automatic net ordering, rip-up reroute, live preview and progress diagnostics.
