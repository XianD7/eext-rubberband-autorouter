# AGENTS.md — 给 AI 协作者的作业手册

> 面向在本仓库里改代码的 AI 代理。用户向的安装/使用说明在 `README.md`，
> 本文件只写**改代码前必须知道的事**。

## 这是什么

嘉立创 EDA 专业版扩展：PCB 自动布线 + 拉紧已有布线。TypeScript 编排 + MoonBit WASM 内核，零外部服务。
当前版本见 `extension.json` 的 `version`：`npm run build` **不改版本号**（正式发布人工改）；
测试包用 `npm run build:dev`，版本号自动追加 `-月日时分`（`-MMDDHHmm`，如 `0.1.0-12262355`），
在打包时内存替换包内 `extension.json` / `dist/index.js` / iframe 占位符 / 文件名。

**两条互相独立的产品能力**（不同菜单、不同 Worker 消息类型、两套代码路径）：

| 能力 | 入口 | 主实现 |
|---|---|---|
| 开始布线（从零布通全板） | `src/index.ts` → `autoRoute()` | `PlanningEngine.plan()` |
| 拉紧已有布线（拓扑保持的橡皮筋拉紧 + 圆角） | `src/index.ts` → `tightenExisting()` | `tighten-job.ts` → `tighten-core.ts`（WASM `rb_tw_*`）→ `tighten-writeback.ts` |

两者共享几何原语库 `rubberband-engine.ts`；**拉紧的阶段 2/3 借用寻路的可视图求解器**
（`solveRunSegment` / `rerouteNetMST` → `routeConnection`）。

---

## 架构地图

```
主线程（EDA 宿主）src/router/topological-router.ts   ← 唯一碰 eda.* API 的地方
  ├ 读 DRC / 焊盘 / 静态障碍 → 组装 PlanningInput
  ├ 逐网流式差量写入画布（同网合并 + 30ms 限速）
  ├ J/H 委托：eda.pcb_Document.autoRouting（**只调用一次**）→ tightenExistingRouting 拉紧圆润 → 回写
  └ 参数窗 / 进度窗（iframe/*.html + src/ui/dialog-bridge.ts，postMessage）
        │ 结构化克隆
        ▼
Web Worker  src/worker/planning-worker.ts（构建期内联为 IIFE 字符串）
  └ PlanningEngine（planning-engine.ts 状态 + planning-engine-*.ts 原型混入，单文件 ≤1200 行）
       ├ plan/order/route/... 主流程与各阶段编排（纯几何、零 eda.* 依赖）
       ├ visibility-router   可视图 + Dijkstra（形态好：切线 + 绕行圆弧）← WASM rb_solve
       ├ wasm-grid           网格 A* / Lazy Theta*（可达性兜底）← WASM rb_gr_*
       ├ wasm-ngrid-abi      全局协商网格类型与 ABI（PathFinder 式，多网同时让位）← WASM rb_ng_*
       ├ edge-router         焊盘出线几何（出线候选 + 切线圆角）
       ├ tighten-core        拉紧核心（世界/校验/拉紧/圆角）← WASM rb_tw_*
       ├ tighten-job         拉紧编排（阶段 1.5 过孔位置优化）→ tighten-writeback
       ├ wasm-geo            几何批处理（焊盘净距违规计数 / 铜皮连通）← WASM rb_geo_*
       └ spatial-index       纯加速索引（不改变任何判定结果）
```

RRouter 全部求解内核**固定为 WASM，没有任何 TS 回退**：未加载 / 输入非法 / 单次失败一律判无解或本次不采纳（原 `src/router/solver-config.ts` 已删除）。
与界面上的「布线引擎选择」（RRouter / JRouter / HRouter，管的是「**谁来布**」）是不同层次，别混。

WASM 内核全部打进同一个 `dist/rb-solver.wasm`，分五组 ABI 共用 `in_buf` / `out_buf`：
`rb_solve`（可视图求解，注入点 `visibility-router.ts` 的 `solveMulti()` / `setPathSolver`）、
`rb_tw_*`（拉紧核心，`wasm-tighten.ts`）、`rb_gr_*`（网格 A*，`wasm-grid.ts`）、
`rb_ng_*`（协商网格，`wasm-ngrid.ts`）、`rb_geo_*`（焊盘违规计数 / 铜皮连通，`wasm-geo.ts`）。上游管道/走廊裁剪与下游净距复验仍留 TS，
WASM 只替换各内核的热点算法。寻路与拉紧的阶段 2/3 自动复用同一注入点
（拉紧是独立 Worker 实例，拓扑路由在两条链上都做了 `tryInitWasm` 握手）。
ABI 契约：`docs/wasm-solver-abi.md`；产物经 `eda.sys_FileSystem.getExtensionFile`
读取，主线程 → postMessage → Worker（扩展沙箱内 fetch 被禁用、XHR 未定义，这是唯一可行路径）。
五组内核均无 TS 回退：未加载 / 输入非法 / 单次失败直接判无解（或本次不采纳）。
生产由 Worker `init-wasm` 注册；离线测试/脚本经 `src/router/offline-wasm.ts` 加载 `wasm/rb-solver.wasm` 注册五组内核。

WASM 源码在 `wasm/`（MoonBit 工程，wasm-linear-memory 后端；`moon.pkg` 用
`pkgtype(kind: "foreign_library")` + `export-memory-name: "memory"`）。改源码后
`npm run build:wasm` 编译并把产物同步到 `wasm/rb-solver.wasm`（入库，供离线测试/脚本加载）与
`dist/rb-solver.wasm`（构建产物，不入库）；`moon` 不在 PATH 时该脚本跳过不报错。
`wasm/_build/` 已 gitignore。

---

## 核心不变量（改代码前必读）

1. **算法是「可视图 + Dijkstra」，不是 Delaunay + A\***。
   网格 A* / 协商网格负责可达性兜底；`delaunator` 已从 `package.json` 移除。
2. **误差预算链**（`tighten-core.ts`）：`WRITER_ERR = 0.1` → `MIN_MARGIN = 0.15` →
   `RENDER_MARGIN = 0.20`。依据是真机实测 EDA 口径偏差 0.058~0.119 mil。
   改任一环要顺链检查其余。
3. **回写绝不按 id 删**。EDA 在 `create` 时会就地合并/拆分同网铜，`delete(ids)` 永远返回 true。
   必须现读画布**按几何匹配**，先删旧再建新。头注见 `tighten-writeback.ts`。
4. **索引不得改变判定**。`spatial-index.ts` 提供 `__RB_VERIFY_INDEX__` 自检：
   逐查询与线性扫描对拍，不一致即抛。
5. **宁可少报布通也不留假布通**。终审用铜皮级连通（`netCopperConnected`），
   不是端点量化图 —— 否则圆角接缝会被误判成断网。
6. **动作绝不净损失**。撕毁重布 / 成组重布 / 冲突消除一律「快照 → 动作 → 失败整体回滚」。
7. **预算纪律是硬约束**。主阶段 55%、尾部保底 20%、网格池 20%。
   `budgetMs = 0` 折算成 60 min 硬上限（不限时实测跑 9.8 h 布通率反而更低）。

---

## 命令

```bash
npm install
npm run watch     # 监听构建
npm run build     # build:wasm + esbuild + 打包 .eext（不改版本号）
npm run build:dev # 测试打包：版本号追加 -月日时分
npm run build:wasm # 编译 wasm/ 下的 MoonBit 内核（求解/拉紧/网格/协商网格/几何批处理）→ wasm/rb-solver.wasm + dist/（PATH 与 ~/.moon/bin 均无 moon 则跳过）
npm run package   # 只打包
npm test          # 串行跑 test/ 下全部 *-test.ts
npx tsc --noEmit -p tsconfig.json   # 类型检查
```

## 测试

- `test/` 下 **13 个** `*-test.ts`，`npm test` 按文件名排序串行执行。
  WASM 相关：`wasm-abi-test.ts`（blob 编解码）、`wasm-solver-test.ts`（假模块注入）、
  `routing-solver-hook-test.ts`（注入点 + 失败判无解，无回退）、`routing-grid-test.ts`
  （网格 WASM 回归）、`routing-twinpad-test.ts` / `routing-regress-test.ts`（整机/合成板回归）、
  `tighten-core-test.ts`（拉紧世界/校验/拉紧链，WASM）、`diptrace-perf-test.ts`
  （diptrace-example 默认设置布线硬指标：≤ 35s 且 58/58 布通，夹具
  `test/fixtures/diptrace-default-input.json.gz`）。离线测试经
  `initOfflineWasm()` 加载 `wasm/rb-solver.wasm`；原四个 TS↔WASM 对拍测试已随 TS 回退实现删除。
- `test/tighten-eda-fake.ts`、`test/tighten-fixtures.ts` 是辅助模块，不是测试。
- 命名对应关系：`routing-vis-test.ts` → 可视图，`routing-grid-test.ts` → 网格，
  `routing-negotiated-test.ts` → 协商网格引擎提交路径，`routing-index-test.ts` → 空间索引，
  `tighten-core-test.ts` / `tighten-writeback-test.ts` → 拉紧内核与回写，
  `diptrace-perf-test.ts` → 真实板默认布线性能硬指标。
- 新增测试放 `test/`，命名 `<主题>-test.ts`，用 `process.exit(1)` 表示失败。

## 离线工具链（不启动 EDA 就能跑）

| 脚本 | 用途 |
|---|---|
| `scripts/batch-dump-all.mjs` | EDA CLI headless 批量导出 `PlanningInput` → `tmp/dumps/` |
| `scripts/batch-route-all.mjs` | 纯 Node 批量布线；产出 `digest.json`（**<5KB，AI 只读这个**）、`result.json`（全量图元，**禁止整读进上下文**）、`_summary.json` |
| `bench/route-bench.mjs` | 确定性 + 速度门禁（比对结果哈希） |
| `bench/route-dump.mjs` | 单板复现，报告布通率/DRC/分相耗时 |
| `bench/tighten-e2e-run.mjs` | 真机端到端（route→tighten→DRC→SVG），含故障注入 |

**AI 检查结果时只读 `digest.json` 与 `_summary.json`**，不要读 `result.json`。

---

## 已知陷阱（都踩过，别再踩）

- **扩展沙箱内 `fetch()` 被客户端禁用**，`XMLHttpRequest` 未定义。
  读文件只能用 `eda.sys_FileSystem.getExtensionFile`（读扩展安装目录下的文件）。
- 扩展上下文 URL 是 `https://client/editor?...` 伪协议，**相对路径解析无意义**。
- Worker 从 Blob URL 创建，**Worker 内相对路径同样无效**；且扩展沙箱里 Worker 不能 fetch。
- 引擎内部用墙钟预算 → 高负载下结果哈希会漂（`route-bench` 会警告负载）。
  跑基准要空载。
- Toast 的 warning 枚举值是 `'warn'`，**不是 `'warning'`**（传错背景色会退化）。
- EDA 弧的角度约定与数学正方向一致。
- 沙箱内无 `window` / `document`；后台 `setTimeout` 节流约 15 ms，需按墙钟补齐。
- **扩展主线程沙箱会遮蔽裸全局标识符**（`URL` / `Blob` / `Worker` 写成裸标识符是 `undefined`，
  但 `globalThis.URL` 等存在）。2026-12-27 实测：`new Worker(URL.createObjectURL(new Blob(...)))`
  在 `isWorkerSupported()`（走 `globalThis` 判断）通过后仍抛 `Cannot read properties of undefined
  (reading 'createObjectURL')`，被 catch 静默回退主线程；WASM 同步求解在主线程跑 → 编辑器卡死、
  devtools 白屏。创建 Worker 必须经 `globalThis` 取构造器（见 `worker-source.ts`）。
- **Worker 生命周期：正常完成保留给「重跑」复用，停止/关窗才 terminate**（2026-12-27 实测）：
  EDA 沙箱里每次重建 Worker 再握手会 `wasm-ready` 超时（9973042）；但 8717d36 改成每轮结束
  terminate 后，进度窗连续点重跑 3 次即 WASM 加载失败，随后回退主线程同步求解 → devtools 白屏。
  现行规则：route 正常完成不 terminate（进度窗重跑复用同一个 Worker/WASM 实例）；
  停止/关窗（`shouldCancel`）、出错、进度窗关闭（`releaseWorker()`）时 terminate；
  主线程**禁止**再跑同步求解（无 Worker / 握手失败直接报错中止，不能回退主线程）。
- 焊盘 `layerId = 12` 是多层（通孔）：可在顶/底层连接，**不能在 12 层走线**。
- **`npx tsc --noEmit` 当前有 5 个基线错误**（`src/utils/toast.ts` 4 个：传裸字符串
  而非 `ESYS_ToastMessageType`；`src/router/planning-engine.ts` 1 个：可选数组）。
  这是既有问题，不是你改出来的 —— 提交前先确认自己没新增错误即可。

---

## 代码风格

- TypeScript 严格模式；**Tab 缩进**、单引号、尾逗号、分号。
- **注释密度极高，且记录的是实测结论与踩坑原因**（带日期和具体数字），不是复述代码。
  改代码时延续这个风格 —— 这是本仓库最有价值的部分。
- 提交信息：`feat:` / `fix:` / `docs:` / `refactor:` / `test:` / `perf:`。
- 公开 API 与内部实现分离：纯几何模块（`planning-engine` / `visibility-router` /
  `rubberband-engine` / `tighten-core`）**不得 import 任何 `eda.*`**，
  这样才能离线跑。

## 仓库约定

### 临时文件：一律写进 `tmp/`

所有临时产物、脚本输出、探针文件、dump、结果文件都写到仓库根目录的 `tmp/`
（已 gitignore）。**不要**把临时文件散落在仓库根目录或源码目录里，也不要提交。

- `tmp/dumps/` —— EDA 导出的 `PlanningInput` 快照（离线复现用）
- `tmp/results/` —— 批量布线的 `digest.json` / `result.json`
- `tmp/testwork-*/` —— EDA 打开工程的工作副本（**绝不直接改 `case/`**）
- 其它一次性脚本、探针、日志 → `tmp/` 下的随手文件

`tmp/` 是本机私有的：别提交、别依赖它存在。

### 实验开关

约 70 个 `__RB_*__` 全局开关直接埋在生产代码里（`__RB_BUNDLE__` / `__RB_LANE_RESERVE__` /
`__RB_GRID_EARLY__` / `__RB_PF__` / `__RB_SOLO_RIP__` / `__RB_NO_NGRID__` / `__RB_VERIFY_INDEX__` /
`__RB_VR_INNER__` / `__RB_VR_REACH__` / `__RB_NO_TUBE__` / `__RB_VR_VERIFY__` / …）。
改动前先确认该开关的**默认语义**，不要假设「默认开着」。

---

## 相关文档

| 文档 | 内容 |
|---|---|
| `docs/prd.md` | 功能与策略全景（管线阶段、层规则、DRC、性能、离线工具链、质量基线） |
| `docs/wasm-plan.md` | WASM 内核接入计划（含 ABI 契约与 MoonBit 工程结构） |
| `README.md` | 用户向说明（安装、参数、FAQ） |
| `CHANGELOG.md` | 变更历史 |
| `bench/README.md` | 基准脚本用法与读数口径 |
