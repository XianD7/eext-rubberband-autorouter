# 更新日志 / Changelog

## [0.1.0] - 2026-12-27

**中文**
- 大重构：RRouter 全部求解内核迁入同一个 MoonBit WASM 模块（`dist/rb-solver.wasm`），覆盖可视图求解（`rb_solve`）、拉紧与圆角（`rb_tw_*`）、网格 A*（`rb_gr_*`）、全局协商网格（`rb_ng_*`）四组内核。
- 求解链路固定 WASM：移除全部 TS 回退实现与 TS↔WASM 对拍实验，内核未加载/输入非法/失败一律判无解；离线测试与脚本经 `src/router/offline-wasm.ts` 注册 `wasm/rb-solver.wasm`。
- 拉紧支持过孔位置优化：恰好连接两条不同层走线的过孔自动重选位置，两侧用可视图重布并拉紧圆角，经精确净距校验、合计长度严格缩短后采纳，并同步移动画布过孔。
- JRouter / HRouter 改为单次调用内置自动布线 API，再统一拉紧圆润，不再反复导入画布。
- 拆分 `planning-engine.ts`（约 7900 行 → 状态类 + `planning-engine-*.ts` 原型混入模块，单文件 ≤1200 行）；焊盘违规计数与铜皮连通判定迁入 WASM `rb_geo_*`。
- 清理 TS 死代码与旧模块（`drc-checker` / `obstacle-bypasser` / `path-optimizer` / `routing-orchestrator` / `progress-manager` / `error-handler` / `solver-config`，以及无引用的 `rubberband-engine` 旧实现）；薄包装模块合并（`grid-router` → `wasm-grid`、`negotiated-grid` → `wasm-ngrid-abi`）；移除未使用的 `delaunator` 依赖。
- 日志统一 `[RRouter]` 前缀，WASM 相关追加 `[RRouter] [WASM]`。
- 参数窗重排为 372px 双 tab（设置 / 布线网络），进度窗单行统计，拉紧弹窗紧凑为 228×148 且动态文案独立成行；hover 提示中英双语。
- 构建：`npm run build` 不再自动改版本号；`npm run build:dev` 打包追加 `-月日时分` 测试版本号。

**English**
- Major refactor: all RRouter solver kernels now live in one MoonBit WASM module (`dist/rb-solver.wasm`) covering visibility solving (`rb_solve`), tightening and filleting (`rb_tw_*`), grid A* (`rb_gr_*`) and the global negotiated grid (`rb_ng_*`).
- The solver pipeline is WASM-only: all TypeScript fallbacks and TS↔WASM parity experiments were removed — missing WASM, invalid input or a single failure is treated as no solution; offline tests and scripts register `wasm/rb-solver.wasm` through `src/router/offline-wasm.ts`.
- Tightening now optimizes via positions: a via joining two runs on different layers automatically tries new positions, reroutes both sides with the visibility solver plus tightening/filleting, accepts only strict total-length savings after exact clearance checks, and moves the canvas via accordingly.
- JRouter / HRouter now delegate to the built-in auto-router once and then tighten/round the result, instead of repeatedly importing copper onto the canvas.
- Split `planning-engine.ts` (~7900 lines → state class + `planning-engine-*.ts` prototype-mixin modules, each ≤1200 lines); moved pad-violation sampling and copper connectivity checks into WASM `rb_geo_*`.
- Removed dead TypeScript modules (`drc-checker` / `obstacle-bypasser` / `path-optimizer` / `routing-orchestrator` / `progress-manager` / `error-handler` / `solver-config` and unused legacy `rubberband-engine` code), merged thin wrapper modules (`grid-router` → `wasm-grid`, `negotiated-grid` → `wasm-ngrid-abi`), and dropped the unused `delaunator` dependency.
- Unified log prefixes to `[RRouter]`, with `[RRouter] [WASM]` for WASM logs.
- Params dialog redesigned as a 372px dual-tab layout (Settings / Nets), single-row progress stats, compact 228×148 tighten dialog with its dynamic message on a dedicated row, and bilingual hover tips.
- Build: `npm run build` no longer bumps the version; `npm run build:dev` appends `-MMDDHHmm` to the package version.

## [0.0.207] - 2026-11-23

**中文**
- 拓扑橡皮筋布线（可视图 + Dijkstra，网格/协商网格兜底）与「拉紧已有布线」双能力。
- 支持布线层/网络筛选、自动网络排序、撕毁重布、实时预览。
- 进度窗展示布通率/飞线布通率、分阶段进度与诊断日志。

**English**
- Dual capabilities — topological rubber-band routing (visibility graph + Dijkstra with grid/negotiated-grid fallback) and "Tighten Existing Routing".
- Added layer/net filters, automatic net ordering, rip-up reroute and live preview.
- Progress dialog shows routing rate, ratline coverage, staged progress and diagnostic logs.
