# WASM 求解器引擎开关 Implementation Plan（历史计划）

> **状态（2026-12-27）：已全部落地，且已超出原计划范围。** 四组内核（`rb_solve` / `rb_tw_*` / `rb_gr_*` / `rb_ng_*`）全部迁入 WASM 并固定使用，**没有任何 TS 回退**；原文提到的 `solver-config.ts`、`allowFallback`、TS 回退实现及四个 TS↔WASM 对拍测试均已删除；离线测试/脚本改经 `src/router/offline-wasm.ts` 注册 `wasm/rb-solver.wasm`。下文保留作历史设计与实施记录，涉及「回退 TS / solver-config / 对拍测试」的段落已过时。

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal（历史）:** 给橡皮筋布线器加一个 `engine: 'wasm'` 开关，把可视图最短路求解（切点图 + Dijkstra）交给外部编译的 WASM 模块执行；寻路与拉紧两条链自动复用同一注入点；WASM 缺失或单次求解失败时自动回退现有 TypeScript 实现，布线不中断。（最终实现：四组内核固定 WASM、无回退。）

**Architecture:** 在 `visibility-router.ts` 的核心求解器 `solveMulti` 之前开一个**可注入的求解器钩子**（`setPathSolver`）。WASM 实现通过 `src/router/wasm-solver.ts` 注册到这个钩子。Worker 侧在收到主线程传来的 `.wasm` 字节后实例化模块并注册；主线程用 `eda.sys_FileSystem.getExtensionFile('dist/rb-solver.wasm')` 读字节（扩展沙箱内 `fetch` 被禁用、XHR 不可用，这是唯一可行路径），`postMessage` 转给 Worker。TS 侧保留全部策略（裁剪、走廊、校验、回退），WASM 只承担 O(n²) 的切点图构建与 Dijkstra —— 实测占单次求解 70~90% 的热点。

**Tech Stack:** TypeScript 5（严格模式）、WebAssembly（`WebAssembly.instantiate` / `WebAssembly.Memory`）、Web Worker、esbuild 0.19、嘉立创 EDA 专业版扩展 API（`eda.sys_FileSystem.getExtensionFile`）。

> **实施偏差（已落地）：** 下文 Task 2 写的「在 `routeBetweenEndpointsImpl` 开头接入」最终改为接在 `solveMulti()` 开头（每级走廊裁剪各自调用一次，下游 `validatePrimsWithGrid` 复验仍在 TS）。原因是 `routeBetweenEndpointsImpl` 内部有多级走廊循环，接到它开头会绕过每级裁剪后的重复求解。其余按原计划实施。

---

## 背景与已验证事实（实现时不要重新调查）

已在真实客户端（lceda-pro 4.1.93）用 `lceda-pro invoke` 实测确认：

| 事实 | 结论 |
|---|---|
| 扩展内 `fetch()` | **被禁用**（`[ERROR][pro-api] 扩展内 fetch() 方法已被禁用！`）→ 不可用 |
| 扩展内 `XMLHttpRequest` | 未定义（`not a constructor`）→ 不可用 |
| `eda.sys_FileSystem.getExtensionFile(uri)` | **存在**，读扩展安装目录下文件，返回 `File`；`@public`，无需外部交互权限 → **WASM 加载的唯一可行路径** |
| `eda.sys_FileSystem.readFileFromFileSystem(abs)` | 存在但需外部交互权限，且要求绝对路径 → 不用 |
| 扩展上下文 URL | `https://client/editor?cll=warn#`（伪协议），相对路径解析无意义 → 不用 |
| `WebAssembly` / `Worker` / `Blob` / `URL.createObjectURL` | 全部可用 |

仓库内已有的可复用设施：

- `src/router/visibility-router.ts` 的 `solveMulti()`（:1107）是核心求解器：建切点图 + Dijkstra + 渲染。
- `src/router/visibility-router.ts` 的 `routeBetweenEndpointsImpl()`（:846）是其调用方，上游做胶囊→圆群、`canonicalSort`、`coarseTube` 管道探测、`pruneByTube`、`corridorSubset` 走廊裁剪，下游做 `validatePrimsWithGrid` 净距复验。
- `src/router/visibility-router.ts` 已有 `__RB_VR_VERIFY__(args, impl)` 差分校验钩子（:836）—— 本计划的对拍测试直接复用它。
- `src/router/worker-source.ts` 的 `createPlanningWorker()` 用 Blob URL 建 Worker（Worker 内 `fetch` 同样被禁用，所以字节必须由主线程读好后传进来）。
- `src/router/worker-source.ts` 的 `PLANNING_WORKER_SOURCE` 是构建期内联的 IIFE 字符串。

---

## File Structure

| 文件 | 职责 |
|---|---|
| `src/router/wasm-abi.ts`（新建） | ABI 常量 + 输入/输出 blob 的纯函数编解码。无 EDA 依赖、无 WASM 依赖，可离线单测。 |
| `src/router/path-solver.ts`（新建） | 求解器注入点的类型定义与注册表（`PathSolver`、`setPathSolver`、`getPathSolver`）。独立文件，避免 `visibility-router` ↔ `wasm-solver` 循环依赖。 |
| `src/router/solver-config.ts`（新建） | **编译期开关**：`RROUTER_SOLVER: 'ts' \| 'wasm'` 决定 RRouter 内部用 TS 还是 WASM 求解内核；`WASM_FALLBACK_TO_TS` 决定 WASM 失败是否回退。改这里要重新构建，不是运行时切换。 |
| `src/router/wasm-solver.ts`（新建） | WASM 模块实例封装：加载字节、内存读写、调用 `rb_solve`、解码结果、失败回退。 |
| `src/router/visibility-router.ts`（改） | `routeBetweenEndpointsImpl` 开头接注入点：WASM 有解就用 WASM，无解/未注册则走原实现。 |
| `src/worker/planning-worker.ts`（改） | 收到 `{type:'init-wasm'}` 后实例化并 `setPathSolver`；回 `{type:'wasm-ready'}`。 |
| `src/router/topological-router.ts`（改） | 主线程读 `dist/rb-solver.wasm` 字节 → 建 Worker → 先发 init-wasm → 收到 ack 再发 plan/tighten。 |
| `src/types/router-params.ts`（改） | `engine` 枚举加 `'wasm'`。 |
| `iframe/params.html`（改） | 参数窗加「WASM」引擎单选项。 |
| `config/esbuild-prod.ts`（改） | 构建后若存在 `dist/rb-solver.wasm` 则确保它在 `dist/`（供打包）。 |
| `docs/wasm-solver-abi.md`（新建） | ABI 契约文档，MoonBit 侧实现照此文档写。 |
| `test/wasm-abi-test.ts`（新建） | blob 编解码往返测试。 |
| `test/wasm-solver-test.ts`（新建） | 假模块注入测试：注册、调用、回退。 |
| `test/routing-wasm-parity-test.ts`（新建） | 对拍测试：TS vs 真 WASM（无 `wasm/rb-solver.wasm` 时整体跳过）。 |

**打包注意：** `.edaignore` 不排除 `/dist`，所以 `dist/rb-solver.wasm` 会随 `.eext` 一起发布；`build/package-extension.ts` 逐文件压入，无需改动。`.gitignore` 有 `/dist/`，故 wasm 是构建产物，不入库（MoonBit 源码另放 `wasm/` 目录入库）。

---

## ABI 契约（MoonBit 侧实现依据）

完整规范见 `docs/wasm-solver-abi.md`（Task 1 产出）。摘要：

WASM 模块**必须**导出以下 6 个函数，参数与返回值只用 `i32`：

```wat
(func (export "rb_abi_version") (result i32))  ;; ABI 版本号，握手用（当前 = 1）
(func (export "rb_in_ptr")  (result i32))   ;; 输入缓冲区基址（16 字节对齐）
(func (export "rb_in_cap")  (result i32))   ;; 输入缓冲区字节容量
(func (export "rb_out_ptr") (result i32))   ;; 输出缓冲区基址
(func (export "rb_out_cap") (result i32))   ;; 输出缓冲区字节容量
(func (export "rb_solve")   (result i32))   ;; 读输入→写输出，返回输出字节数；0 = 无解
```

**握手（宿主加载后必做）**：

1. `rb_abi_version()` 必须返回 `1`，否则拒绝使用该模块（回退 TS 求解器）。
2. `rb_in_cap()` 必须 ≥ 1 MB（典型请求 20~80 KB），`rb_out_cap()` 必须 ≥ 4 MB
   （极端绕路路径的图元数可能上千）；不足则拒绝使用。
3. 建议模块额外实现 `rb_self_test() -> i32`：内部跑一组已知答案的几何自检
   （如 `getTangents` 对固定圆对产出固定切点），返回 1 表示通过。
   宿主在加载后调用一次，失败即拒绝使用 —— 这是对「未文档化的地址/ABI 约定」
   的运行时兜底（见下方「实现约束」）。该导出为**可选**，缺失时跳过。


输入 blob（小端）：

```
偏移  类型   字段
0     u32    magic  = 0x31425752 ('RBW1')
4     u32    version = 1
8     u32    srcCount
12    u32    dstCount
16    u32    circleCount
20    u32    flags        bit0 = allowInnerTangent（对应 TS 的 __RB_VR_INNER__）
24    f64    reach        x 序扫描截断距离（默认 800）
32    f64    budgetMs
40    ---    src 区：srcCount × (f64 x, f64 y, f64 cost)
      ---    dst 区：dstCount × (f64 x, f64 y, f64 cost)
      ---    circle 区：circleCount × 48 字节
             f64 x, f64 y, f64 r, f64 bulge
             u32 flags   bit0 blockerOnly, bit1 soft, bit2 forceBlock, bit3 skip
             u32 groupId (0xFFFFFFFF = 无组；同 groupId 的圆互不阻挡)
             u32 pad0, u32 pad1
```

输出 blob（小端）：

```
0     u32    magic  = 0x31425752
4     u32    status  (0 = 无解, 1 = 有解)
8     i32    srcIndex   命中的源候选下标
12    i32    dstIndex   命中的目标候选下标
16    u32    primCount
20    f64    totalLength
28    ---    prim 区：primCount × 64 字节
             u32 kind (0=line, 1=arc), u32 pad,
             f64 a0..a7
             line: a0=x1 a1=y1 a2=x2 a3=y2
             arc : a0=cx a1=cy a2=r a3=startAngle(弧度) a4=sweep(弧度,正=逆时针)
```

坐标系与单位：与 TS 一致，**mil**，Y 轴向上（EDA 画布坐标），弧 `startAngle` 为 atan2 角、`sweep` 正值逆时针。

### 实现约束（MoonBit 侧必须遵守）

| 约束 | 原因 |
|---|---|
| **必须用 `wasm` 后端，不能用 `wasm-gc`** | `wasm` 后端线性内存是主存储；`wasm-gc` 后端线性内存默认不用，对象在 GC heap 里，宿主拿不到稳定地址 |
| **缓冲区必须是长期持有的引用** | `wasm` 后端用**引用计数**（非移动 GC），只要 MoonBit 侧持有该 `FixedArray[Byte]` 的引用，地址就不会在 GC 后漂移；不可把它建成临时对象 |
| **必须导出 `memory`** | `moon.pkg` 的 `link.wasm.export-memory-name = "memory"`，宿主要靠 `instance.exports.memory` 建视图 |
| **指针直接指向 payload** | MoonBit ≥ 0.10.0（2026-06）起 `FixedArray[Byte]` / `Bytes` 的指针不再有 8 字节头，直接指向数据首字节；宿主 `new Uint8Array(memory.buffer, ptr, len)` 即可零拷贝写 |
| **宿主不得缓存 TypedArray 视图** | `memory.grow` 会 detach 旧 buffer；宿主每次调用都要重新 `new Uint8Array(memory.buffer, ...)` |
| **MoonBit 版本必须钉死** | 上述地址约定属**未文档化 ABI**（社区项目 sfengine 的注释原话："non-documentD ABI, guarded only by host handshake tests"）。升级 MoonBit 必须重跑对拍测试 + 握手自检 |

**语义规范（MoonBit 侧必须逐位对齐 TS）**：规范参照物是 `src/router/visibility-router.ts` 的 `solveMulti()` 与 `src/router/rubberband-engine.ts` 的 `getTangents()`。对拍测试（Task 7）会逐位比对 TS 与 WASM 的输出图元。

---

## MoonBit 工程结构（MoonBit 侧实现指引）

放在 TS 仓库的 `wasm/` 子目录下，与 TS 侧共享同一份 ABI 契约文档。

```
wasm/                              ← MoonBit 工作区
├── moon.mod                      ← 模块定义（DSL 新格式，非 moon.mod.json）
│                                    name = "rb/wasm" / version = "0.1.0"
│                                    source = "src"        ← 源码目录约定
├── moon.work                     ← 工作区（单包时可省）
└── src/
    └── solver/                    ← 产出 rb-solver.wasm 的包
        ├── moon.pkg              ← pkgtype(foreign_library) + link.wasm.exports
        ├── api.mbt               ← ① ABI 导出层（唯一带 #export_name 的文件）
        ├── state.mbt             ← ② 请求缓冲 + 结果缓冲的持有者
        ├── types.mbt             ← ③ 内部数据结构（切点/边）
        ├── geom.mbt              ← ④ 几何原语
        ├── grid.mbt              ← ⑤ CircleGrid（碰撞加速）
        ├── graph.mbt             ← ⑥ 切点图构建
        ├── dijkstra.mbt          ← ⑦ Dijkstra
        ├── render.mbt            ← ⑧ 节点 → 线/弧
        ├── solver.mbt            ← ⑨ 编排（= TS 的 solveMulti）
        └── solver_test.mbt       ← 单元测试（*_test.mbt 是黑盒测试）
```

**分层铁律**：`api.mbt` 是唯一知道「ABI 长什么样」的文件；`solver.mbt` 及以下只知道「几何问题」，
不知道 ABI、不知道 wasm、不知道 EDA。ABI 以后加版本只动 `api.mbt` 一个文件。

| MoonBit | TS 对应 | 关键点 |
|---|---|---|
| `api.mbt` | — | 全部 `#export_name` 集中于此 |
| `state.mbt` | — | 长期持有输入/输出 `FixedArray[Byte]`（引用计数下地址才稳定） |
| `types.mbt` | `VGNode` / `VGEdge` | 切点节点、带方向的边 |
| `geom.mbt` | `rubberband-engine` 几何原语 | `point_seg_dist` / `get_tangents` / `hypot` / `atan2` |
| `grid.mbt` | `visibility-router` 的 `CircleGrid` | 碰撞加速，网格桶 + `FixedArray` |
| `graph.mbt` | `solveMulti` 建图段 | 切点去重、公切线枚举、x 序扫描 + 距离截断 |
| `dijkstra.mbt` | `solveMulti` Dijkstra 段 | 旋转感知状态机 |
| `render.mbt` | `rubberband-engine` 的 `renderTrack` | 节点序列 → line/arc |
| `solver.mbt` | `solveMulti` 整体 | 直连快判 → 建图 → Dijkstra → 渲染 |

`moon.pkg`：

```
pkgtype(kind: "foreign_library")
options(
  link: {
    "wasm": {
      "exports": ["rb_abi_version", "rb_in_ptr", "rb_in_cap",
                  "rb_out_ptr", "rb_out_cap", "rb_solve"],
      "export-memory-name": "memory"
    }
  }
)
```

> `pkgtype(kind: "foreign_library")` 是必须的 —— 默认 `library` 包**不产出 .wasm**，
> `moon build` 会静默成功但没有产物，这是最常见的坑。

**逐位对齐的五个雷区**（对拍测试会抓，先知道更省事）：

1. **圆表顺序**：由 TS 的 `canonicalSort` 固定，MoonBit **不得重排** —— 顺序决定等长路径的 tie-break
2. **Dijkstra 的堆必须稳定**，入堆顺序与 TS 一致，否则等长路径会选不同的那条
3. **切点去重键**：`圆下标×8192 + (量化角+4096)`，量化角 = `round(angle×1000)`；NaN 角单独占槽
4. **公切线公式**：`h` 的符号、`c<0` 的钳位、`d≈0` 的退化分支，与 `getTangents` 逐位一致
5. **浮点**：MoonBit 用 f64，**不要开 fast-math、不要降 f32**

**建议先做 ABI 冒烟验证**（10 分钟）：先只导出 `rb_in_ptr` / `rb_solve` 与一个固定返回值，
用 Node 验证导出签名确实是 `() -> i32`，且 `new Uint8Array(memory.buffer, rb_in_ptr(), n)`
写入的内容能被 `rb_solve` 读到。签名对不上会让后面所有调试都变成 ABI 猜谜。

**构建接线**：

```
moon build --target wasm --release
  → wasm/_build/wasm/release/build/solver/solver.wasm
  → 拷到 dist/rb-solver.wasm
```

`package.json` 加一条 `build:wasm`，`npm run build` 里调用但 **`moon` 不存在就跳过**
（开发机不该硬依赖 MoonBit 工具链）。

---

### Task 1: ABI 常量与 blob 编解码

**Files:**
- Create: `src/router/wasm-abi.ts`
- Create: `test/wasm-abi-test.ts`
- Create: `docs/wasm-solver-abi.md`

- [ ] **Step 1: 写失败测试 `test/wasm-abi-test.ts`**

```ts
/**
 * WASM ABI blob 编解码测试
 *
 * ABI 契约见 docs/wasm-solver-abi.md。编解码是纯函数（无 EDA / 无 WASM 依赖），
 * 可完全离线测试。
 */
import {
	WASM_ABI_MAGIC, WASM_ABI_VERSION,
	WASM_CIRCLE_STRIDE, WASM_PRIM_STRIDE,
	WASM_HEADER_BYTES, WASM_ENDPOINT_STRIDE,
	packSolveRequest, unpackSolveResult,
	SolveRequest, SolveResult,
} from '../src/router/wasm-abi';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) { console.log(`  ok  ${name}`); }
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

// ── 1. 请求打包：头部字段与端点/圆区偏移 ───────────────────────
const req: SolveRequest = {
	src: [{ x: 1, y: 2, cost: 0 }, { x: 3, y: 4, cost: 10 }],
	dst: [{ x: 5, y: 6, cost: 0 }],
	circles: [
		{ x: 100, y: 200, r: 30, bulge: 0, flags: 0, groupId: 0xFFFFFFFF },
		{ x: 300, y: 400, r: 40, bulge: 1.5, flags: 0b0101, groupId: 7 },
	],
	reach: 800,
	budgetMs: 3000,
	allowInnerTangent: false,
};
const buf = packSolveRequest(req);
const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
check('magic', dv.getUint32(0, true) === WASM_ABI_MAGIC, `got ${dv.getUint32(0, true)}`);
check('version', dv.getUint32(4, true) === WASM_ABI_VERSION);
check('srcCount', dv.getUint32(8, true) === 2);
check('dstCount', dv.getUint32(12, true) === 2 - 1);
check('circleCount', dv.getUint32(16, true) === 2);
check('flags bit0 = allowInnerTangent', dv.getUint32(20, true) === 0);
check('reach', dv.getFloat64(24, true) === 800);
check('budgetMs', dv.getFloat64(32, true) === 3000);

const srcOff = WASM_HEADER_BYTES;
check('src[0].x', dv.getFloat64(srcOff + 0, true) === 1);
check('src[0].y', dv.getFloat64(srcOff + 8, true) === 2);
check('src[0].cost', dv.getFloat64(srcOff + 16, true) === 0);
check('src[1].x', dv.getFloat64(srcOff + 24, true) === 3);
const dstOff = srcOff + 2 * WASM_ENDPOINT_STRIDE;
check('dst[0].x', dv.getFloat64(dstOff, true) === 5);
const circOff = dstOff + 1 * WASM_ENDPOINT_STRIDE;
check('circle[0].x', dv.getFloat64(circOff, true) === 100);
check('circle[0].r', dv.getFloat64(circOff + 16, true) === 30);
check('circle[1].bulge', dv.getFloat64(circOff + WASM_CIRCLE_STRIDE + 24, true) === 1.5);
check('circle[1].flags', dv.getUint32(circOff + WASM_CIRCLE_STRIDE + 32, true) === 0b0101);
check('circle[1].groupId', dv.getUint32(circOff + WASM_CIRCLE_STRIDE + 36, true) === 7);
check('总长度', buf.byteLength === circOff + 2 * WASM_CIRCLE_STRIDE,
	`got ${buf.byteLength} want ${circOff + 2 * WASM_CIRCLE_STRIDE}`);

// ── 2. 结果解包：line / arc 两种图元 ─────────────────────────
const out = new ArrayBuffer(WASM_HEADER_BYTES + 1 * WASM_PRIM_STRIDE);
const odv = new DataView(out);
odv.setUint32(0, WASM_ABI_MAGIC, true);
odv.setUint32(4, 1, true);           // status = 有解
odv.setInt32(8, 1, true);            // srcIndex
odv.setInt32(12, 0, true);           // dstIndex
odv.setUint32(16, 1, true);          // primCount
odv.setFloat64(20, 123.5, true);     // totalLength
const pOff = 28;
odv.setUint32(pOff, 1, true);        // kind = arc
odv.setFloat64(pOff + 8, 100.5, true);   // cx
odv.setFloat64(pOff + 16, 200.5, true);  // cy
odv.setFloat64(pOff + 24, 30.25, true);  // r
odv.setFloat64(pOff + 32, 0.5, true);    // startAngle
odv.setFloat64(pOff + 40, 1.25, true);   // sweep
const res: SolveResult = unpackSolveResult(new Uint8Array(out));
check('status', res.ok);
check('srcIndex', res.srcIndex === 1);
check('dstIndex', res.dstIndex === 0);
check('totalLength', res.totalLength === 123.5);
check('prim 数', res.prims.length === 1);
check('prim 是 arc', res.prims[0].kind === 'arc');
if (res.prims[0].kind === 'arc') {
	check('arc.cx', res.prims[0].cx === 100.5);
	check('arc.cy', res.prims[0].cy === 200.5);
	check('arc.r', res.prims[0].r === 30.25);
	check('arc.startAngle', res.prims[0].startAngle === 0.5);
	check('arc.sweep', res.prims[0].sweep === 1.25);
}

// line 图元
const out2 = new ArrayBuffer(WASM_HEADER_BYTES + 1 * WASM_PRIM_STRIDE);
const o2 = new DataView(out2);
o2.setUint32(0, WASM_ABI_MAGIC, true);
o2.setUint32(4, 1, true);
o2.setUint32(16, 1, true);
o2.setUint32(WASM_HEADER_BYTES, 0, true); // kind = line
o2.setFloat64(WASM_HEADER_BYTES + 8, 1, true);
o2.setFloat64(WASM_HEADER_BYTES + 16, 2, true);
o2.setFloat64(WASM_HEADER_BYTES + 24, 3, true);
o2.setFloat64(WASM_HEADER_BYTES + 32, 4, true);
const res2 = unpackSolveResult(new Uint8Array(out2));
check('line prim', res2.prims.length === 1 && res2.prims[0].kind === 'line');
if (res2.prims[0].kind === 'line') {
	check('line.x1', res2.prims[0].x1 === 1);
	check('line.y2', res2.prims[0].y2 === 4);
}

// 无解
const out3 = new ArrayBuffer(WASM_HEADER_BYTES);
const o3 = new DataView(out3);
o3.setUint32(0, WASM_ABI_MAGIC, true);
o3.setUint32(4, 0, true);
const res3 = unpackSolveResult(new Uint8Array(out3));
check('无解 status', res3.ok === false && res3.prims.length === 0);

// 坏 magic → 视为无解（不抛异常）
const bad = new Uint8Array(out3);
bad[0] = 0xFF;
const res4 = unpackSolveResult(bad);
check('坏 magic 不抛且视为无解', res4.ok === false);

// ── 3. 往返：请求 → 解包不需要，但结果需能再解析 ─────────────
check('flags 打包 allowInnerTangent',
	(new DataView(packSolveRequest({ ...req, allowInnerTangent: true }).buffer)).getUint32(20, true) === 1);

if (failures) { console.error(`\nwasm-abi-test: ${failures} 个断言失败`); process.exit(1); }
console.log('\nwasm-abi-test: 全部通过');
```

- [ ] **Step 2: 运行测试确认失败**

Run: `npx tsx test/wasm-abi-test.ts`
Expected: FAIL —— `Cannot find module '../src/router/wasm-abi'`

- [ ] **Step 3: 实现 `src/router/wasm-abi.ts`**

```ts
/**
 * WASM 求解器 ABI —— 二进制 blob 的编解码（纯函数，无 EDA / 无 WASM 依赖）
 *
 * 契约全文见 docs/wasm-solver-abi.md。本文件是契约的**可执行副本**：
 * 任何一方改了布局，这里与文档都要同步改。
 *
 * 单位 mil；Y 轴向上（EDA 画布坐标）；弧 startAngle 为 atan2 角，
 * sweep 正值 = 逆时针（与 rubberband-engine 的 RBArc 一致）。
 */

/** blob magic：'RBW1' 小端 */
export const WASM_ABI_MAGIC = 0x31425752;
/** ABI 版本；不匹配时 TS 拒绝使用 WASM（回退 TS 实现） */
export const WASM_ABI_VERSION = 1;

/** 请求头字节数（magic..budgetMs，含 8 字节对齐空洞） */
export const WASM_HEADER_BYTES = 40;
/** 端点记录字节数（x, y, cost） */
export const WASM_ENDPOINT_STRIDE = 24;
/** 圆记录字节数（x,y,r,bulge + flags,groupId,pad0,pad1） */
export const WASM_CIRCLE_STRIDE = 48;
/** 图元记录字节数（kind,pad + a0..a7） */
export const WASM_PRIM_STRIDE = 64;

/** 圆 flags 位 */
export const CIRCLE_FLAG_BLOCKER_ONLY = 0b0001;
export const CIRCLE_FLAG_SOFT = 0b0010;
export const CIRCLE_FLAG_FORCE_BLOCK = 0b0100;
export const CIRCLE_FLAG_SKIP = 0b1000;

/** groupId：无组 */
export const CIRCLE_GROUP_NONE = 0xFFFFFFFF;

export interface SolveCircle {
	x: number;
	y: number;
	r: number;
	/** 弦→弧外凸补偿量：相切判定按 r - bulge */
	bulge: number;
	flags: number;
	groupId: number;
}

export interface SolveEndpoint {
	x: number;
	y: number;
	cost: number;
}

export interface SolveRequest {
	src: SolveEndpoint[];
	dst: SolveEndpoint[];
	circles: SolveCircle[];
	/** x 序扫描截断距离（默认 800） */
	reach: number;
	budgetMs: number;
	/** 允许内公切线（对应 TS 的 __RB_VR_INNER__） */
	allowInnerTangent: boolean;
}

export type SolvePrim =
	| { kind: 'line'; x1: number; y1: number; x2: number; y2: number }
	| { kind: 'arc'; cx: number; cy: number; r: number; startAngle: number; sweep: number };

export interface SolveResult {
	ok: boolean;
	srcIndex: number;
	dstIndex: number;
	totalLength: number;
	prims: SolvePrim[];
}

/** 打包一个求解请求为请求 blob */
export function packSolveRequest(req: SolveRequest): Uint8Array {
	const srcBytes = req.src.length * WASM_ENDPOINT_STRIDE;
	const dstBytes = req.dst.length * WASM_ENDPOINT_STRIDE;
	const circBytes = req.circles.length * WASM_CIRCLE_STRIDE;
	const total = WASM_HEADER_BYTES + srcBytes + dstBytes + circBytes;
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, WASM_ABI_MAGIC, true);
	dv.setUint32(4, WASM_ABI_VERSION, true);
	dv.setUint32(8, req.src.length, true);
	dv.setUint32(12, req.dst.length, true);
	dv.setUint32(16, req.circles.length, true);
	dv.setUint32(20, req.allowInnerTangent ? 1 : 0, true);
	dv.setFloat64(24, req.reach, true);
	dv.setFloat64(32, req.budgetMs, true);

	let off = WASM_HEADER_BYTES;
	for (const e of req.src) {
		dv.setFloat64(off, e.x, true);
		dv.setFloat64(off + 8, e.y, true);
		dv.setFloat64(off + 16, e.cost, true);
		off += WASM_ENDPOINT_STRIDE;
	}
	for (const e of req.dst) {
		dv.setFloat64(off, e.x, true);
		dv.setFloat64(off + 8, e.y, true);
		dv.setFloat64(off + 16, e.cost, true);
		off += WASM_ENDPOINT_STRIDE;
	}
	for (const c of req.circles) {
		dv.setFloat64(off, c.x, true);
		dv.setFloat64(off + 8, c.y, true);
		dv.setFloat64(off + 16, c.r, true);
		dv.setFloat64(off + 24, c.bulge, true);
		dv.setUint32(off + 32, c.flags, true);
		dv.setUint32(off + 36, c.groupId, true);
		dv.setUint32(off + 40, 0, true);
		dv.setUint32(off + 44, 0, true);
		off += WASM_CIRCLE_STRIDE;
	}
	return new Uint8Array(buf);
}

/**
 * 解包求解结果。magic / 版本不匹配或数据截断时返回 ok=false（调用方回退 TS 实现），
 * 绝不抛异常 —— WASM 侧数据异常不能中断布线。
 */
export function unpackSolveResult(bytes: Uint8Array): SolveResult {
	const fail: SolveResult = { ok: false, srcIndex: -1, dstIndex: -1, totalLength: 0, prims: [] };
	if (bytes.byteLength < 28) return fail;
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== WASM_ABI_MAGIC) return fail;
	if (dv.getUint32(4, true) !== 0 && dv.getUint32(4, true) !== WASM_ABI_VERSION) return fail;
	const status = dv.getUint32(4, true);
	const srcIndex = dv.getInt32(8, true);
	const dstIndex = dv.getInt32(12, true);
	const primCount = dv.getUint32(16, true);
	const totalLength = dv.getFloat64(20, true);
	if (status === 0) return { ok: false, srcIndex, dstIndex, totalLength, prims: [] };
	const need = 28 + primCount * WASM_PRIM_STRIDE;
	if (bytes.byteLength < need) return fail;
	const prims: SolvePrim[] = [];
	for (let i = 0; i < primCount; i++) {
		const off = 28 + i * WASM_PRIM_STRIDE;
		const kind = dv.getUint32(off, true);
		if (kind === 0) {
			prims.push({
				kind: 'line',
				x1: dv.getFloat64(off + 8, true),
				y1: dv.getFloat64(off + 16, true),
				x2: dv.getFloat64(off + 24, true),
				y2: dv.getFloat64(off + 32, true),
			});
		} else if (kind === 1) {
			prims.push({
				kind: 'arc',
				cx: dv.getFloat64(off + 8, true),
				cy: dv.getFloat64(off + 16, true),
				r: dv.getFloat64(off + 24, true),
				startAngle: dv.getFloat64(off + 32, true),
				sweep: dv.getFloat64(off + 40, true),
			});
		} else {
			return fail;   // 未知图元类型 → 视为不可信
		}
	}
	return { ok: true, srcIndex, dstIndex, totalLength, prims };
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `npx tsx test/wasm-abi-test.ts`
Expected: PASS —— 输出 `wasm-abi-test: 全部通过`

- [ ] **Step 5: 写 `docs/wasm-solver-abi.md`**

内容必须逐字包含以下五节（MoonBit 侧照此实现；本文件是契约的唯一权威副本）：

```markdown
# WASM 求解器 ABI 契约 v1

本契约定义橡皮筋布线器的**可视图最短路求解器**与外部 WASM 模块之间的接口。
实现方（MoonBit / Rust / C）只需满足本契约，即可作为 `engine = wasm` 的求解内核。

## 1. 导出函数

模块必须导出 `memory`（标准 wasm memory），以及下列 5 个函数：

| 导出 | 签名 | 说明 |
|---|---|---|
| `rb_in_ptr` | `() -> i32` | 输入缓冲区基址，16 字节对齐 |
| `rb_in_cap` | `() -> i32` | 输入缓冲区字节容量 |
| `rb_out_ptr` | `() -> i32` | 输出缓冲区基址，16 字节对齐 |
| `rb_out_cap` | `() -> i32` | 输出缓冲区字节容量 |
| `rb_solve` | `() -> i32` | 读输入 blob → 求解 → 写输出 blob，返回输出字节数；返回 0 表示无解 |

调用约定：TS 侧把请求 blob 写入 `[rb_in_ptr(), rb_in_ptr()+rb_in_cap())`，
调用 `rb_solve()`，然后从 `[rb_out_ptr(), rb_out_ptr()+返回值)` 读取结果 blob。

输入缓冲区至少要能放下 1 MB（典型请求 20~80 KB）。
输出缓冲区至少要能放下 4 MB（极端绕路路径的图元数可能上千）。

## 2. 数据约定

- 单位：**mil**
- 坐标系：Y 轴向上，与 EasyEDA 画布一致
- 数值编码：小端（little-endian）
- 弧：`startAngle` = atan2 角（弧度），`sweep` 正值 = 逆时针

## 3. 输入 blob 布局

（照抄「ABI 契约（MoonBit 侧实现依据）」小节的表格）

## 4. 输出 blob 布局

（照抄「ABI 契约（MoonBit 侧实现依据）」小节的表格）

## 5. 求解语义（必须与 TypeScript 参考实现逐位一致）

参考实现（本仓库）：`src/router/visibility-router.ts` 的 `solveMulti()`，
配合 `src/router/rubberband-engine.ts` 的 `getTangents()`。

要点：
1. **候选圆**：TS 侧已把胶囊拆成圆群、做过 `canonicalSort`（确定性排序）、
   管道/走廊裁剪。收到的 `circles` 已是最终子集，顺序即 TS 的顺序，
   **不得重新排序**（顺序影响等长路径的 tie-break）。
2. **skip 位**：TS 已算好「同网且非 forceBlock」的圆，标记 skip=1。
   skip 的圆**不建图**（无切点、无公切线边），也**不参与阻挡判定**。
3. **blockerOnly 位**：只参与碰撞判定（不进切点图）。
4. **soft 位**：只建图、不阻挡（弧的同心外包络用）。
5. **groupId**：相同 groupId 的圆**互不阻挡**（同一物理障碍拆成的圆群）。
6. **bulge**：碰撞判定用 `r - bulge`（弦→弧外凸补偿）。
7. **公切线**：外切（l1 === l2）恒建；内切（l1 !== l2）仅当输入 flags bit0 = 1 时建。
8. **距离截断**：x 序扫描时，若 `|Δx| > r_i + maxR + reach` 则跳过该对；
   `|Δy| > r_i + maxR + reach` 同样跳过。
9. **直连快判**：单源单目标且直线段不被任何阻挡圆挡住时，直接返回该直线段。
10. **路径渲染**：Dijkstra 求得节点序列后，相邻节点之间：
    - 两点同属一个圆 → 输出该圆上的**圆弧**（`kind=1`）
    - 否则 → 输出**直线段**（`kind=0`）
11. **净距复验由 TS 侧完成**，WASM 侧不必复验。

## 6. 失败语义

- `rb_solve()` 返回 0 或输出 `status = 0`：本次无解，TS 自动回退自己的实现。
- 任何异常：TS 捕获后回退自己的实现。**WASM 侧的失败绝不能中断布线。**
```

- [ ] **Step 6: 提交**

```bash
git add src/router/wasm-abi.ts test/wasm-abi-test.ts docs/wasm-solver-abi.md
git commit -m "feat: 定义 WASM 求解器 ABI 契约与 blob 编解码"
```

---

### Task 2: 求解器注入点

**Files:**
- Create: `src/router/path-solver.ts`
- Modify: `src/router/visibility-router.ts`（在 `routeBetweenEndpointsImpl` 开头接入）

- [ ] **Step 1: 写失败测试 `test/routing-solver-hook-test.ts`**

```ts
/**
 * 求解器注入点测试
 *
 * 验证：注册外部求解器后 routeBetweenEndpoints 走外部实现；
 * 未注册 / 外部实现失败时走原 TS 实现。
 */
import { routeBetweenEndpoints } from '../src/router/visibility-router';
import { setPathSolver, getPathSolver } from '../src/router/path-solver';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

async function main(): Promise<void> {
	// 基线：不注册 → TS 实现解出一条直线（无障碍）
	const base = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('基线 TS 实现有解', base.ok);
	check('基线是一条直线', base.prims.length === 1 && base.prims[0].kind === 'line');

	// 注册外部求解器 → 应被调用
	let called = 0;
	setPathSolver(async () => {
		called++;
		return {
			ok: true,
			prims: [{ kind: 'line' as const, x1: 0, y1: 0, x2: 100, y2: 0 }],
			src: { x: 0, y: 0, cost: 0 },
			dst: { x: 100, y: 0, cost: 0 },
		};
	});
	check('注册成功', getPathSolver() !== null);
	const via = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部求解器被调用', called === 1, `called=${called}`);
	check('外部求解器结果被采用', via.ok && via.prims.length === 1);

	// 外部求解器返回无解 → 回退 TS 实现（不应阻断）
	setPathSolver(async () => ({ ok: false, prims: [] }));
	const fallback = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部无解时回退 TS 实现', fallback.ok, `ok=${fallback.ok}`);

	// 外部求解器抛异常 → 回退 TS 实现，不抛出
	setPathSolver(async () => { throw new Error('wasm boom'); });
	const threw = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部抛异常时回退 TS 实现', threw.ok, `ok=${threw.ok}`);

	// 注销 → 回到纯 TS
	setPathSolver(null);
	check('注销成功', getPathSolver() === null);
	const after = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('注销后仍能求解', after.ok);

	if (failures) { console.error(`\nrouting-solver-hook-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nrouting-solver-hook-test: 全部通过');
}

void main();
```

- [ ] **Step 2: 运行测试确认失败**

Run: `npx tsx test/routing-solver-hook-test.ts`
Expected: FAIL —— `Cannot find module '../src/router/path-solver'`

- [ ] **Step 3: 实现 `src/router/path-solver.ts`**

```ts
/**
 * 求解器注入点
 *
 * 布线求解（可视图切点图 + Dijkstra）默认走 TypeScript 实现
 * （src/router/visibility-router.ts 的 solveMulti）。外部引擎（WASM）
 * 通过这里注册，替换掉核心求解 —— 但**不接管**上游裁剪（管道/走廊）与
 * 下游净距复验，那两层留在 TS，保证两条链（寻路 / 拉紧）行为一致。
 *
 * 为什么放在独立文件：visibility-router 是纯几何模块，不该知道 WASM 的存在；
 * 独立文件切断 visibility-router ↔ wasm-solver 的循环依赖。
 */
import type { CandidateRouteResult, RouteEndpoint } from './visibility-router';
import type { RBObstacle, RBPrimitive } from './rubberband-engine';

/** 外部求解器的输入（已裁剪好的候选圆子集） */
export interface PathSolveRequest {
	srcCands: RouteEndpoint[];
	dstCands: RouteEndpoint[];
	/** 参与建图与碰撞的圆（已按 TS 的 canonicalSort 排序） */
	obstacles: RBObstacle[];
	/** 当前网络（用于同网判定；外部实现应已由 TS 预先算好 skip 标志） */
	net: string;
	/** x 序扫描截断距离 */
	reach: number;
	/** 单次求解时间预算（毫秒） */
	budgetMs: number;
	/** 是否允许内公切线（对应 __RB_VR_INNER__） */
	allowInnerTangent: boolean;
}

/** 外部求解器签名：返回 ok=false 表示本次无解（调用方回退 TS 实现） */
export type PathSolver = (req: PathSolveRequest) => Promise<CandidateRouteResult>;

let current: PathSolver | null = null;

/** 注册外部求解器；传 null 注销（回到纯 TS 实现） */
export function setPathSolver(solver: PathSolver | null): void {
	current = solver;
}

/** 取当前注册的外部求解器（无则 null） */
export function getPathSolver(): PathSolver | null {
	return current;
}

export type { CandidateRouteResult, RouteEndpoint, RBObstacle, RBPrimitive };
```

- [ ] **Step 4: 在 `visibility-router.ts` 接入注入点**

在 `src/router/visibility-router.ts` 顶部 import 段加入：

```ts
import { getPathSolver } from './path-solver';
```

在 `routeBetweenEndpointsImpl` 中，`directOnly` 快判块**之后**、`canonicalSort` 之前的位置，插入外部求解器调用。定位锚点是这两行：

```ts
	// 规范化排序（directOnly 的单段判定与顺序无关，故排在其后）：与障碍收集顺序无关的确定性 tie-break
	all = canonicalSort(all);
```

改为：

```ts
	// 规范化排序（directOnly 的单段判定与顺序无关，故排在其后）：与障碍收集顺序无关的确定性 tie-break
	all = canonicalSort(all);

	// ── 外部求解器（WASM 引擎）──
	// 外部实现只接管「切点图 + Dijkstra」这一层：上游裁剪（管道/走廊）与
	// 下游净距复验仍在本模块，保证外部引擎与 TS 实现的判定口径一致。
	// 外部实现返回无解或抛异常 → 继续走下面的 TS 实现（布线不中断）。
	{
		const solver = getPathSolver();
		if (solver) {
			try {
				const ext = await solver({
					srcCands,
					dstCands,
					obstacles: all,
					net,
					reach: Number((globalThis as any).__RB_VR_REACH__) || 800,
					budgetMs,
					allowInnerTangent: !!(globalThis as any).__RB_VR_INNER__,
				});
				if (ext && ext.ok && ext.prims.length) {
					// 外部结果同样要过净距复验：外部实现可能与 TS 判定有偏差，
					// 复验不过就丢弃并回退 TS。
					const vgrid = new CircleGrid(all, net);
					if (await validatePrimsWithGrid(ext.prims, all, vgrid)) {
						vrStats.calls++;
						return ext;
					}
				}
			} catch (err) {
				console.warn('[VR] 外部求解器失败，回退 TS 实现:', err);
			}
		}
	}
```

> 注：`validatePrimsWithGrid` 与 `CircleGrid` 已在同文件内定义且在 `routeBetweenEndpointsImpl` 之后声明（函数声明会提升，`const` 类的 `CircleGrid` 是 class 声明也会提升到模块初始化完成时）。若 TypeScript 报「used before declaration」，把注入点移到 `canonicalSort` **之前**的 `directOnly` 块之后即可 —— 那时 `all` 尚未排序，但外部实现内部自己排序会破坏 tie-break 一致性，**所以优先保留在 canonicalSort 之后**；真报错了就把 `class CircleGrid` 改成 `function` 声明或加 `let` + 延迟赋值。

- [ ] **Step 5: 运行测试确认通过**

Run: `npx tsx test/routing-solver-hook-test.ts`
Expected: PASS —— 输出 `routing-solver-hook-test: 全部通过`

- [ ] **Step 6: 运行既有回归测试，确认没打破原行为**

Run: `npx tsx test/routing-vis-test.ts`
Expected: PASS（原有断言全过）

- [ ] **Step 7: 提交**

```bash
git add src/router/path-solver.ts src/router/visibility-router.ts test/routing-solver-hook-test.ts
git commit -m "feat: 求解器注入点（外部引擎可替换切点图+Dijkstra，失败自动回退）"
```

---

### Task 3: WASM 模块封装

**Files:**
- Create: `src/router/wasm-solver.ts`
- Create: `test/wasm-solver-test.ts`

- [ ] **Step 1: 写失败测试 `test/wasm-solver-test.ts`**

测试用**手写 wasm 二进制**构造一个假模块（不依赖 MoonBit 产物）：一个导出 `rb_in_ptr`/`rb_in_cap`/`rb_out_ptr`/`rb_out_cap`/`rb_solve` 的模块太难手写，因此本测试改为**注入式**：把 `instantiate` 换成假的 `WebAssembly.instantiate`，返回手写的 exports 对象。

```ts
/**
 * WASM 求解器封装测试
 *
 * 用假模块（不依赖真实 .wasm）验证：加载、内存读写、结果解码、异常回退。
 */
import { createWasmSolver, WasmSolverHandle } from '../src/router/wasm-solver';
import { setPathSolver } from '../src/router/path-solver';
import {
	WASM_ABI_MAGIC, WASM_HEADER_BYTES, WASM_ENDPOINT_STRIDE, WASM_CIRCLE_STRIDE, WASM_PRIM_STRIDE,
} from '../src/router/wasm-abi';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

/** 造一个假的 wasm 实例：内存 1MB，exports 行为可注入 */
function makeFakeInstance(opts: {
	solve?: (inPtr: number, inLen: number, outPtr: number) => number;
} = {}): { instance: any; memory: WebAssembly.Memory; calls: number } {
	const memory = new WebAssembly.Memory({ initial: 16 });   // 1MB
	const state = { calls: 0 };
	const IN_PTR = 1024;
	const OUT_PTR = 512 * 1024;
	const exports: any = {
		memory,
		rb_in_ptr: () => IN_PTR,
		rb_in_cap: () => 256 * 1024,
		rb_out_ptr: () => OUT_PTR,
		rb_out_cap: () => 256 * 1024,
		rb_solve: () => {
			state.calls++;
			const inLen = opts.solve ? opts.solve.length : 0;
			return opts.solve ? opts.solve(IN_PTR, inLen, OUT_PTR) : 0;
		},
	};
	return { instance: { exports }, memory, get calls() { return state.calls; } } as any;
}

async function main(): Promise<void> {
	// ── 1. 假模块：正常返回一条直线 ──────────────────────────
	{
		const fake = makeFakeInstance({
			solve: (_inPtr, _inLen, outPtr) => {
				const dv = new DataView(fakeMem(fake).buffer);
				dv.setUint32(outPtr + 0, WASM_ABI_MAGIC, true);
				dv.setUint32(outPtr + 4, 1, true);
				dv.setInt32(outPtr + 8, 0, true);
				dv.setInt32(outPtr + 12, 0, true);
				dv.setUint32(outPtr + 16, 1, true);
				dv.setFloat64(outPtr + 20, 42, true);
				dv.setUint32(outPtr + 28, 0, true);
				dv.setFloat64(outPtr + 28 + 8, 1, true);
				dv.setFloat64(outPtr + 28 + 16, 2, true);
				dv.setFloat64(outPtr + 28 + 24, 3, true);
				dv.setFloat64(outPtr + 28 + 32, 4, true);
				return 28 + WASM_PRIM_STRIDE;
			},
		});
		// 供 solve 回调访问 memory
		function fakeMem(f: any): WebAssembly.Memory { return f.memory; }

		const solver = await createWasmSolver(fake.instance as any);
		check('加载成功', solver !== null);
		if (solver) {
			const res = await solver.solve({
				srcCands: [{ x: 1, y: 2, cost: 0 }],
				dstCands: [{ x: 3, y: 4, cost: 0 }],
				obstacles: [],
				net: 'N1',
				reach: 800,
				budgetMs: 1000,
				allowInnerTangent: false,
			});
			check('求解成功', res.ok);
			check('图元数 1', res.prims.length === 1);
			check('线段端点', res.prims[0].kind === 'line' && (res.prims[0] as any).x2 === 3);
		}
	}

	// ── 2. 假模块返回无解 → ok=false（TS 侧据此回退）────────
	{
		const fake = makeFakeInstance({ solve: () => 0 });
		const solver = await createWasmSolver(fake.instance as any);
		check('无解时加载成功', solver !== null);
		if (solver) {
			const res = await solver.solve({
				srcCands: [{ x: 0, y: 0, cost: 0 }],
				dstCands: [{ x: 10, y: 0, cost: 0 }],
				obstacles: [], net: 'N1', reach: 800, budgetMs: 1000, allowInnerTangent: false,
			});
			check('无解返回 ok=false', res.ok === false);
		}
	}

	// ── 3. 模块缺导出 → 加载失败（返回 null）──────────────────
	{
		const bad = { exports: { memory: new WebAssembly.Memory({ initial: 1 }) } } as any;
		const solver = await createWasmSolver(bad);
		check('缺导出时返回 null', solver === null);
	}

	// ── 4. 求解抛异常 → 被吞掉并返回 ok=false ─────────────────
	{
		const fake = makeFakeInstance({
			solve: () => { throw new Error('boom'); },
		});
		const solver = await createWasmSolver(fake.instance as any);
		if (solver) {
			const res = await solver.solve({
				srcCands: [{ x: 0, y: 0, cost: 0 }],
				dstCands: [{ x: 10, y: 0, cost: 0 }],
				obstacles: [], net: 'N1', reach: 800, budgetMs: 1000, allowInnerTangent: false,
			});
			check('异常被吞且 ok=false', res.ok === false);
		}
	}

	// ── 5. 端点/圆被正确写进内存（读回验证）────────────────────
	{
		let seen: any = null;
		const fake = makeFakeInstance({
			solve: (inPtr: number) => {
				const dv = new DataView(fake.memory.buffer);
				seen = {
					srcCount: dv.getUint32(inPtr + 8, true),
					dstCount: dv.getUint32(inPtr + 12, true),
					circleCount: dv.getUint32(inPtr + 16, true),
					srcX: dv.getFloat64(inPtr + WASM_HEADER_BYTES, true),
				};
				return 0;
			},
		});
		const solver = await createWasmSolver(fake.instance as any);
		if (solver) {
			await solver.solve({
				srcCands: [{ x: 11, y: 0, cost: 0 }],
				dstCands: [{ x: 22, y: 0, cost: 0 }],
				obstacles: [{ id: 'o1', kind: 'circle', x: 5, y: 5, r: 3 }],
				net: 'N1', reach: 800, budgetMs: 1000, allowInnerTangent: false,
			});
			check('srcCount 正确', seen && seen.srcCount === 1);
			check('dstCount 正确', seen && seen.dstCount === 1);
			check('circleCount 正确', seen && seen.circleCount === 1);
			check('src.x 正确', seen && seen.srcX === 11);
		}
	}

	if (failures) { console.error(`\nwasm-solver-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nwasm-solver-test: 全部通过');
}

void main();
```

- [ ] **Step 2: 运行测试确认失败**

Run: `npx tsx test/wasm-solver-test.ts`
Expected: FAIL —— `Cannot find module '../src/router/wasm-solver'`

- [ ] **Step 3: 实现 `src/router/wasm-solver.ts`**

```ts
/**
 * WASM 求解器封装
 *
 * 职责：把外部 WASM 模块包装成一个 `PathSolver`，交给 visibility-router 的注入点。
 * 契约见 docs/wasm-solver-abi.md。
 *
 * 失败哲学：**WASM 侧的任何异常都不许中断布线** —— 加载失败返回 null
 * （调用方继续用 TS 实现），单次求解失败返回 ok=false（调用方回退 TS 实现）。
 */
import type { RBObstacle } from './rubberband-engine';
import type { CandidateRouteResult, RouteEndpoint } from './visibility-router';
import type { PathSolveRequest } from './path-solver';
import {
	packSolveRequest, unpackSolveResult,
	SolveCircle, SolveResult,
	CIRCLE_FLAG_BLOCKER_ONLY, CIRCLE_FLAG_SOFT, CIRCLE_FLAG_FORCE_BLOCK, CIRCLE_FLAG_SKIP,
	CIRCLE_GROUP_NONE,
} from './wasm-abi';

export interface WasmSolverHandle {
	/** 求解一次；返回 ok=false 表示无解或内部失败（调用方回退 TS 实现） */
	solve(req: PathSolveRequest): Promise<CandidateRouteResult>;
	/** 已完成的求解次数（诊断用） */
	stats(): { calls: number; failures: number };
}

/** WASM 侧必须导出的函数 */
interface WasmExports {
	memory: WebAssembly.Memory;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_solve(): number;
}

/**
 * 把 TS 的 RBObstacle 列表转成 ABI 的圆记录。
 *
 * 关键语义在这里固化（MoonBit 侧不需要理解 TS 内部）：
 * - skip：同网（net 相同）且非 forceBlock 的圆 → 不建图也不阻挡
 * - blockerOnly：只参与碰撞，不进切点图
 * - soft：只建图，不阻挡
 * - groupId：同组互不阻挡（同一物理障碍拆成的圆群）
 * - bulge：碰撞判定用 r - bulge
 */
function toSolveCircles(obstacles: RBObstacle[], net: string): SolveCircle[] {
	const groupIds = new Map<string, number>();
	const out: SolveCircle[] = [];
	for (const o of obstacles) {
		let groupId = CIRCLE_GROUP_NONE;
		if (o.group) {
			let id = groupIds.get(o.group);
			if (id === undefined) { id = groupIds.size; groupIds.set(o.group, id); }
			groupId = id;
		}
		let flags = 0;
		if (o.blockerOnly) flags |= CIRCLE_FLAG_BLOCKER_ONLY;
		if (o.soft) flags |= CIRCLE_FLAG_SOFT;
		if (o.forceBlock) flags |= CIRCLE_FLAG_FORCE_BLOCK;
		if (net && o.net === net && !o.forceBlock) flags |= CIRCLE_FLAG_SKIP;
		out.push({
			x: o.x, y: o.y, r: o.r,
			bulge: o.bulge ?? 0,
			flags,
			groupId,
		});
	}
	return out;
}

/**
 * 用一个已实例化的 wasm 实例创建求解器。
 * 实例缺少必需导出时返回 null（调用方回退 TS 实现）。
 */
export async function createWasmSolver(instance: any): Promise<WasmSolverHandle | null> {
	const ex: Partial<WasmExports> = instance?.exports ?? {};
	const need = ['rb_abi_version', 'rb_in_ptr', 'rb_in_cap', 'rb_out_ptr', 'rb_out_cap', 'rb_solve'] as const;
	for (const k of need) {
		if (typeof (ex as any)[k] !== 'function') {
			console.warn(`[WASM] 模块缺少导出 ${k}，回退 TS 求解器`);
			return null;
		}
	}
	if (!ex.memory || typeof ex.memory.buffer?.byteLength !== 'number') {
		console.warn('[WASM] 模块未导出 memory，回退 TS 求解器');
		return null;
	}
	const e = ex as unknown as WasmExports;
	// 握手：ABI 版本必须对上，否则拒绝使用（地址/内存约定属未文档化 ABI，
	// 版本对不上说明 MoonBit 侧行为可能已变）。握手失败即回退 TS 求解器。
	if (e.rb_abi_version() !== WASM_ABI_VERSION) {
		console.warn(`[WASM] ABI 版本不匹配（模块 ${e.rb_abi_version()} ≠ 期望 ${WASM_ABI_VERSION}），回退 TS 求解器`);
		return null;
	}
	if (e.rb_in_cap() < 1024 * 1024 || e.rb_out_cap() < 4 * 1024 * 1024) {
		console.warn(`[WASM] 缓冲区不足（in=${e.rb_in_cap()} out=${e.rb_out_cap()}），回退 TS 求解器`);
		return null;
	}
	let calls = 0;
	let failures = 0;

	return {
		async solve(req: PathSolveRequest): Promise<CandidateRouteResult> {
			try {
				const circles = toSolveCircles(req.obstacles, req.net);
				const blob = packSolveRequest({
					src: req.srcCands.map((c: RouteEndpoint) => ({ x: c.x, y: c.y, cost: c.cost })),
					dst: req.dstCands.map((c: RouteEndpoint) => ({ x: c.x, y: c.y, cost: c.cost })),
					circles,
					reach: req.reach,
					budgetMs: req.budgetMs,
					allowInnerTangent: req.allowInnerTangent,
				});
				const inPtr = e.rb_in_ptr();
				const inCap = e.rb_in_cap();
				if (blob.byteLength > inCap) {
					failures++;
					console.warn(`[WASM] 请求 ${blob.byteLength}B 超出输入缓冲 ${inCap}B，回退 TS 求解器`);
					return { ok: false, prims: [] };
				}
				// 注意：memory.grow 会 detach 旧 buffer，所以每次都要新建视图。
				new Uint8Array(e.memory.buffer, inPtr, blob.byteLength).set(blob);
				const outLen = e.rb_solve();
				calls++;
				if (!outLen) { failures++; return { ok: false, prims: [] }; }
				const outPtr = e.rb_out_ptr();
				if (outLen > e.rb_out_cap()) { failures++; return { ok: false, prims: [] }; }
				const raw = new Uint8Array(e.memory.buffer, outPtr, outLen).slice();
				const res: SolveResult = unpackSolveResult(raw);
				if (!res.ok) { failures++; return { ok: false, prims: [] }; }
				return {
					ok: true,
					prims: res.prims.map((p) =>
						p.kind === 'line'
							? { kind: 'line' as const, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 }
							: { kind: 'arc' as const, cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep },
					),
					src: req.srcCands[res.srcIndex] ?? req.srcCands[0],
					dst: req.dstCands[res.dstIndex] ?? req.dstCands[0],
				};
			} catch (err) {
				failures++;
				console.warn('[WASM] 求解异常，回退 TS 求解器:', err);
				return { ok: false, prims: [] };
			}
		},
		stats: () => ({ calls, failures }),
	};
}

/** 从字节实例化 WASM 模块并创建求解器；失败返回 null */
export async function instantiateWasmSolver(bytes: Uint8Array): Promise<WasmSolverHandle | null> {
	try {
		const { instance } = await WebAssembly.instantiate(bytes.buffer as ArrayBuffer);
		return await createWasmSolver(instance);
	} catch (err) {
		console.warn('[WASM] 实例化失败，回退 TS 求解器:', err);
		return null;
	}
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `npx tsx test/wasm-solver-test.ts`
Expected: PASS —— 输出 `wasm-solver-test: 全部通过`

- [ ] **Step 5: 提交**

```bash
git add src/router/wasm-solver.ts test/wasm-solver-test.ts
git commit -m "feat: WASM 求解器封装（加载/内存读写/结果解码/异常回退）"
```

---

### Task 4: Worker 侧接入

**Files:**
- Modify: `src/worker/planning-worker.ts`

- [ ] **Step 1: 改 `src/worker/planning-worker.ts`**

在 import 段加入：

```ts
import { instantiateWasmSolver } from '../router/wasm-solver';
import { setPathSolver } from '../router/path-solver';
```

在模块级变量区加入：

```ts
/** WASM 求解器句柄；null = 未加载或加载失败（走 TS 实现） */
let wasmSolver: Awaited<ReturnType<typeof instantiateWasmSolver>> = null;
```

新增消息类型与处理分支：

```ts
interface InitWasmMessage {
	type: 'init-wasm';
	/** .wasm 字节（主线程用 eda.sys_FileSystem.getExtensionFile 读好后传来） */
	bytes: ArrayBuffer;
}

type IncomingMessage = PlanMessage | CancelMessage | TightenMessage | InitWasmMessage;
```

在 `ctx.onmessage` 里，`if (msg.type === 'plan')` **之前**插入：

```ts
	if (msg.type === 'init-wasm') {
		try {
			wasmSolver = await instantiateWasmSolver(new Uint8Array(msg.bytes));
			if (wasmSolver) {
				setPathSolver((req) => wasmSolver!.solve(req));
				ctx.postMessage({ type: 'wasm-ready', ok: true });
			} else {
				setPathSolver(null);
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: 'WASM 模块加载失败（缺导出或实例化异常）' });
			}
		} catch (err) {
			wasmSolver = null;
			setPathSolver(null);
			ctx.postMessage({
				type: 'wasm-ready', ok: false,
				error: err instanceof Error ? err.message : String(err),
			});
		}
		return;
	}
```

- [ ] **Step 2: 编译检查**

Run: `npx tsc --noEmit -p tsconfig.json`
Expected: 无错误（若报 `InlineWorker` 类型缺失，检查 `src/types/inline-worker.d.ts` 是否需要补 `init-wasm` 消息类型；若该文件只是声明 Worker 全局，则无需改）

- [ ] **Step 3: 提交**

```bash
git add src/worker/planning-worker.ts
git commit -m "feat: Worker 支持 init-wasm 消息，实例化并注册 WASM 求解器"
```

---

### Task 5: 主线程读取 .wasm 并与 Worker 握手

**Files:**
- Modify: `src/router/topological-router.ts`

- [ ] **Step 1: 新增读取函数（放在 `topological-router.ts` 的顶层工具区）**

```ts
/**
 * 从扩展安装目录读取 WASM 求解器字节
 *
 * 为什么不用 fetch：扩展沙箱内 fetch() 被客户端明确禁用（"[ERROR][pro-api]
 * 扩展内 fetch() 方法已被禁用"），XMLHttpRequest 也未定义。唯一可行路径是
 * EDA 的文件 API：eda.sys_FileSystem.getExtensionFile 读扩展安装目录下的文件。
 *
 * @param relativePath 相对扩展安装目录的路径，如 'dist/rb-solver.wasm'
 * @returns 字节；读不到时返回 null（调用方回退 TS 求解器）
 */
async function readExtensionFileBytes(relativePath: string): Promise<Uint8Array | null> {
	try {
		const fs = (eda as any)?.sys_FileSystem;
		if (!fs || typeof fs.getExtensionFile !== 'function') {
			console.warn('[WASM] 当前环境无 sys_FileSystem.getExtensionFile');
			return null;
		}
		const file = await fs.getExtensionFile(relativePath);
		if (!file) {
			console.warn(`[WASM] 扩展内找不到 ${relativePath}`);
			return null;
		}
		const buf = new Uint8Array(await file.arrayBuffer());
		return buf.byteLength ? buf : null;
	} catch (err) {
		console.warn(`[WASM] 读取 ${relativePath} 失败:`, err);
		return null;
	}
}
```

- [ ] **Step 2: 在 `planInWorker` 里加握手**

定位 `private async planInWorker(worker: Worker, input: PlanningInput): Promise<PlanningResult>`。

在 `worker.postMessage({ type: 'plan', input });` **之前**插入：

```ts
		// WASM 引擎：先送 .wasm 字节并等 ack，再送规划任务
		if (this.currentOptions?.engine === 'wasm') {
			const bytes = await readExtensionFileBytes('dist/rb-solver.wasm');
			if (!bytes) {
				this.onLog?.('WASM 引擎：读不到 dist/rb-solver.wasm，回退内置 RRouter 求解器', 'warn');
			} else {
				const ready = await this.initWasmInWorker(worker, bytes);
				this.onLog?.(ready
					? 'WASM 引擎：求解内核已加载'
					: 'WASM 引擎：加载失败，回退内置 RRouter 求解器', ready ? 'info' : 'warn');
			}
		}
```

新增握手辅助方法（放在 `planInWorker` 之后）：

```ts
	/**
	 * 给 Worker 送 .wasm 字节并等待 ack。
	 * 超时 15s（实例化正常在毫秒级；超时说明模块有问题，不能拖住布线）。
	 */
	private initWasmInWorker(worker: Worker, bytes: Uint8Array): Promise<boolean> {
		return new Promise<boolean>((resolve) => {
			const timer = setTimeout(() => {
				cleanup();
				resolve(false);
			}, 15000);
			const prevOnMessage = worker.onmessage;
			const onMsg = (ev: MessageEvent) => {
				const t = ev.data?.type;
				if (t === 'wasm-ready') {
					cleanup();
					resolve(!!ev.data.ok);
				} else {
					// 非 wasm-ready 的消息交回原处理器
					prevOnMessage?.call(worker, ev);
				}
			};
			const cleanup = () => {
				clearTimeout(timer);
				worker.onmessage = prevOnMessage;
			};
			worker.onmessage = onMsg;
			try {
				worker.postMessage({ type: 'init-wasm', bytes: bytes.buffer }, [bytes.buffer]);
			} catch {
				cleanup();
				resolve(false);
			}
		});
	}
```

- [ ] **Step 3: 编译检查**

Run: `npx tsc --noEmit -p tsconfig.json`
Expected: 无错误

- [ ] **Step 4: 提交**

```bash
git add src/router/topological-router.ts
git commit -m "feat: 主线程读扩展内 .wasm 并与 Worker 握手（getExtensionFile 路径）"
```

---

### Task 6: 编译期开关接线

**Files:**
- Create: `src/router/solver-config.ts`
- Modify: `src/worker/planning-worker.ts`（Task 4 的注册处按 config 收口）
- Modify: `src/router/topological-router.ts`（Task 5 的加载处按 config 收口）

> **设计要点**：开关是**源码里的编译期常量**，不是界面上的运行时选项。
> 界面上的「布线引擎选择」（RRouter / JRouter / HRouter）管的是「**谁来布**」；
> 本开关管的是「**RRouter 内部用什么求解器算路径**」。两者是不同层次，不要混。
> 好处：WASM 稳定后删掉 TS 实现、对拍测试，回退分支一并消失，只改一行常量即完成切换。

- [ ] **Step 1: 创建 `src/router/solver-config.ts`**

```ts
/**
 * RRouter 求解内核选择 —— 编译期开关
 *
 * 改这里需要重新构建（npm run build），**不是运行时切换**。
 * 界面上「布线引擎选择」那三个选项（RRouter / JRouter / HRouter）是另一回事：
 * 那是「谁来布」的分工；本文件决定的是「RRouter 内部用什么求解器算路径」。
 */

/** RRouter 求解内核的实现来源 */
export type RRouterSolverKind = 'ts' | 'wasm';

/**
 * 当前使用的 RRouter 求解内核
 *
 * - 'ts'   ：仓库里的 TypeScript 实现（`visibility-router.ts` 的 `solveMulti`）
 * - 'wasm' ：外部编译的 WASM 模块（扩展包内 `dist/rb-solver.wasm`）
 *
 * 迁移路径：
 * 1. 保持 'ts'，用 `test/routing-wasm-parity-test.ts` 逐位对拍验证 WASM 正确性
 * 2. 对拍全绿后改成 'wasm'，跑整板回归（布通率 / DRC / 回归哈希）
 * 3. WASM 稳定后 **删除 TS 实现**（`solveMulti` 及其依赖）与对拍测试，
 *    本文件只保留 'wasm'，回退分支随之删除
 */
export const RROUTER_SOLVER: RRouterSolverKind = 'ts';

/**
 * WASM 模式下，WASM 不可用或单次求解失败时，是否回退到 TS 实现
 *
 * - 过渡期（TS 实现还在）为 true：WASM 出问题不会中断布线
 * - TS 实现删除后，本开关与回退分支一并删除（否则编译不过）
 */
export const WASM_FALLBACK_TO_TS = true;
```

- [ ] **Step 2: Worker 侧按 config 收口（改 Task 4 的 `init-wasm` 分支）**

在 `src/worker/planning-worker.ts` 的 `init-wasm` 处理分支里，**只有** config 选了
`'wasm'` 才注册求解器；否则解注册并回 ack（失败）：

```ts
	if (msg.type === 'init-wasm') {
		try {
			if (RROUTER_SOLVER !== 'wasm') {
				// 编译期开关选了 TS：收到 wasm 字节也不启用（防止手工/遗留消息误开）
				wasmSolver = null;
				setPathSolver(null);
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: '编译期开关为 ts，未启用 WASM 求解器' });
				return;
			}
			wasmSolver = await instantiateWasmSolver(new Uint8Array(msg.bytes));
			if (wasmSolver) {
				setPathSolver((req) => wasmSolver!.solve(req));
				ctx.postMessage({ type: 'wasm-ready', ok: true });
			} else {
				setPathSolver(null);
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: 'WASM 模块加载失败（缺导出或实例化异常）' });
			}
		} catch (err) {
			wasmSolver = null;
			setPathSolver(null);
			ctx.postMessage({
				type: 'wasm-ready', ok: false,
				error: err instanceof Error ? err.message : String(err),
			});
		}
		return;
	}
```

（需在 import 段加 `import { RROUTER_SOLVER } from '../router/solver-config';`）

- [ ] **Step 3: 主线程按 config 收口（改 Task 5 的握手处）**

`src/router/topological-router.ts` 里，Task 5 插入的那段改成：

```ts
		// WASM 求解内核：编译期开关选了 'wasm' 才读字节并握手
		if (RROUTER_SOLVER === 'wasm') {
			const bytes = await readExtensionFileBytes('dist/rb-solver.wasm');
			if (!bytes) {
				this.onLog?.('WASM 求解内核：读不到 dist/rb-solver.wasm，回退内置 TS 求解器', 'warn');
			} else {
				const ready = await this.initWasmInWorker(worker, bytes);
				this.onLog?.(ready
					? 'WASM 求解内核：已加载'
					: 'WASM 求解内核：加载失败，回退内置 TS 求解器', ready ? 'info' : 'warn');
			}
		}
```

（需在 import 段加 `import { RROUTER_SOLVER } from './solver-config';`）

拉紧那条链的 Worker（`tightenExistingRouting` 里的 `createPlanningWorker()`）同样要握手，
否则拉紧的阶段 2/3 不会走 WASM：在 `src/router/topological-router.ts` 的拉紧分支里，
`const worker = isWorkerSupported() ? createPlanningWorker() : null;` 之后加同样的
`init-wasm` 握手（拉紧 Worker 是独立实例，需要单独发一次 init-wasm）。

- [ ] **Step 4: 界面与参数**不需要改**

`RouterUiOptions.engine` 仍是 `'rrouter' | 'jrouter' | 'hrouter'`，`iframe/params.html`
的三个单选不动。**不要**把 `'wasm'` 加进界面 —— 它不是运行时选项，是编译期常量。

- [ ] **Step 5: 编译检查 + 提交**

Run: `npx tsc --noEmit -p tsconfig.json`
Expected: 无错误

```bash
git add src/router/solver-config.ts src/worker/planning-worker.ts src/router/topological-router.ts
git commit -m "feat: 编译期开关决定 RRouter 用 TS 还是 WASM 求解内核"
```

---

### Task 7: 对拍测试（TS vs WASM）

**Files:**
- Create: `test/routing-wasm-parity-test.ts`

- [ ] **Step 1: 写 `test/routing-wasm-parity-test.ts`**

对拍是本计划最重要的一道保险：WASM 实现必须与 TS 参考实现**逐位一致**，否则布线结果不可复现、回归哈希会漂。

```ts
/**
 * TS ↔ WASM 求解器对拍
 *
 * 依赖真实产物 wasm/rb-solver.wasm（由 MoonBit 侧按 docs/wasm-solver-abi.md 编译）。
 * 该文件不存在时整体跳过（不是失败）—— 引擎本体是跨语言交付物，不在 TS 仓库内。
 *
 * 对拍口径：同一批输入，TS 的 routeBetweenEndpoints 与 WASM 的结果逐图元比对
 * （坐标容差 1e-6 mil）。已有差分校验钩子 __RB_VR_VERIFY__ 可复用，
 * 但这里独立实现一份，避免钩子的开关语义影响生产路径。
 */
import * as fs from 'fs';
import * as path from 'path';
import { routeBetweenEndpoints } from '../src/router/visibility-router';
import { setPathSolver } from '../src/router/path-solver';
import { instantiateWasmSolver } from '../src/router/wasm-solver';
import { RBObstacle } from '../src/router/rubberband-engine';

const WASM_PATH = path.resolve(__dirname, '..', 'wasm', 'rb-solver.wasm');
const TOL = 1e-6;

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

function close(a: number, b: number): boolean { return Math.abs(a - b) <= TOL; }

function primsEqual(a: any[], b: any[]): boolean {
	if (a.length !== b.length) return false;
	for (let i = 0; i < a.length; i++) {
		const p = a[i], q = b[i];
		if (p.kind !== q.kind) return false;
		if (p.kind === 'line') {
			if (!close(p.x1, q.x1) || !close(p.y1, q.y1) || !close(p.x2, q.x2) || !close(p.y2, q.y2)) return false;
		} else {
			if (!close(p.cx, q.cx) || !close(p.cy, q.cy) || !close(p.r, q.r)) return false;
			if (!close(p.startAngle, q.startAngle) || !close(p.sweep, q.sweep)) return false;
		}
	}
	return true;
}

/** 造几组有代表性的输入：直连、绕障、多端点候选 */
function makeCases(): Array<{ name: string; src: any[]; dst: any[]; obs: RBObstacle[] }> {
	const ring: RBObstacle[] = [];
	for (let i = 0; i < 24; i++) {
		const a = (i / 24) * Math.PI * 2;
		ring.push({ id: `r${i}`, kind: 'circle', x: 200 + Math.cos(a) * 60, y: 200 + Math.sin(a) * 60, r: 12 });
	}
	return [
		{ name: '空场直连', src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 100, y: 0, cost: 0 }], obs: [] },
		{
			name: '正前方单障碍',
			src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 200, y: 0, cost: 0 }],
			obs: [{ id: 'b1', kind: 'circle', x: 100, y: 0, r: 30 }],
		},
		{
			name: '圆环绕行',
			src: [{ x: 200, y: 40, cost: 0 }], dst: [{ x: 200, y: 360, cost: 0 }],
			obs: ring,
		},
		{
			name: '多源多目标',
			src: [{ x: 0, y: 0, cost: 0 }, { x: 0, y: 20, cost: 5 }],
			dst: [{ x: 200, y: 0, cost: 0 }, { x: 200, y: 20, cost: 5 }],
			obs: [{ id: 'b1', kind: 'circle', x: 100, y: 10, r: 25 }],
		},
		{
			name: '同网障碍应被跳过',
			src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 200, y: 0, cost: 0 }],
			obs: [
				{ id: 'same', kind: 'circle', x: 100, y: 0, r: 30, net: 'N1' },
				{ id: 'other', kind: 'circle', x: 100, y: 60, r: 20, net: 'N2' },
			],
		},
	];
}

async function main(): Promise<void> {
	if (!fs.existsSync(WASM_PATH)) {
		console.log(`\n跳过：未找到 ${WASM_PATH}`);
		console.log('（用 MoonBit 按 docs/wasm-solver-abi.md 编译出 wasm/rb-solver.wasm 后重跑本测试）');
		return;
	}
	const bytes = new Uint8Array(fs.readFileSync(WASM_PATH));
	const solver = await instantiateWasmSolver(bytes);
	if (!solver) {
		console.error('\nrouting-wasm-parity-test: WASM 加载失败');
		process.exit(1);
	}
	const cases = makeCases();
	for (const c of cases) {
		const tsRes = await routeBetweenEndpoints(c.src, c.dst, c.obs, 'N1', [150, 500], 3000);
		setPathSolver(async (req) => solver.solve(req));
		const wasmRes = await routeBetweenEndpoints(c.src, c.dst, c.obs, 'N1', [150, 500], 3000);
		setPathSolver(null);
		check(`${c.name}: 有解性一致`, tsRes.ok === wasmRes.ok, `ts=${tsRes.ok} wasm=${wasmRes.ok}`);
		if (tsRes.ok && wasmRes.ok) {
			check(`${c.name}: 图元逐位一致`, primsEqual(tsRes.prims, wasmRes.prims),
				`ts=${tsRes.prims.length} wasm=${wasmRes.prims.length}`);
		}
	}
	if (failures) { console.error(`\nrouting-wasm-parity-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nrouting-wasm-parity-test: 全部通过');
}

void main();
```

- [ ] **Step 2: 运行测试（当前应跳过）**

Run: `npx tsx test/routing-wasm-parity-test.ts`
Expected: 输出「跳过：未找到 .../wasm/rb-solver.wasm」并以 0 退出

- [ ] **Step 3: 提交**

```bash
git add test/routing-wasm-parity-test.ts
git commit -m "test: TS↔WASM 求解器对拍（无 .wasm 产物时跳过）"
```

---

### Task 8: 构建/打包接线与文档

**Files:**
- Modify: `config/esbuild-prod.ts`
- Modify: `README.md`
- Modify: `AGENTS.md`

- [ ] **Step 1: `config/esbuild-prod.ts` 增加 wasm 产物检查**

在 `ctx.rebuild()` 之后加一段：检查 `dist/rb-solver.wasm` 是否存在，存在则在日志里说明它会被打包；不存在则提示「WASM 引擎不可用（缺少 dist/rb-solver.wasm）」。**不自动编译 MoonBit** —— `moon` 工具链不一定在开发机上，构建脚本不该硬依赖它。

```ts
	} else {
		await ctx.rebuild();
		// WASM 求解器产物（由 MoonBit 侧按 docs/wasm-solver-abi.md 编译）：
		// 存在则随扩展包发布，engine=wasm 可用；不存在时引擎自动回退 RRouter。
		const wasmOut = path.resolve(process.cwd(), 'dist', 'rb-solver.wasm');
		if (fs.existsSync(wasmOut)) {
			console.log(`[build] WASM 求解器已就位: ${wasmOut}`);
		} else {
			console.log('[build] 未找到 dist/rb-solver.wasm —— engine=wasm 将回退 RRouter 求解器');
		}
		process.exit();
	}
```

（需要在文件顶部加 `import * as fs from 'fs';` 与 `import * as path from 'path';`。）

- [ ] **Step 2: `README.md` 补一节**

在「布线引擎选择」小节（:92 附近）追加：

```markdown
### WASM 求解内核（实验）

`engine = wasm` 时，可视图最短路的求解内核（切点图构建 + Dijkstra）交给扩展包内
`dist/rb-solver.wasm` 执行 —— 上游的管道/走廊裁剪与下游的净距复验仍在插件侧，
保证判定口径一致。

- 该 .wasm 由外部（如 MoonBit）按 [`docs/wasm-solver-abi.md`](docs/wasm-solver-abi.md) 编译；
- 插件用 `eda.sys_FileSystem.getExtensionFile` 从扩展安装目录读取它
  （扩展沙箱内 `fetch()` 被客户端禁用、XHR 不可用，这是唯一可行路径）；
- 找不到文件、或单次求解失败时，**自动回退插件自带的 TS 求解器**，布线不中断。
```

- [ ] **Step 3: `AGENTS.md` 修正过时内容**

`AGENTS.md` 里「核心特性 / 项目结构 / 核心算法 / 核心模块」几节描述的是早期的
「Delaunay 三角剖分 + A*」实现，与现状（可视图 + Dijkstra）不符。至少修正：

- 「拓扑路由 - 基于 Delaunay 三角剖分的拓扑橡皮筋算法」→ 改为「可视图最短路（切点图 + Dijkstra）」
- 「核心模块」表格里 `src/router-core/` 整段删除（该目录已不存在）
- 「项目结构」改为当前实际的 `src/router/`（含 `planning-engine.ts` / `visibility-router.ts` / `grid-router.ts` / `negotiated-grid.ts` / `spatial-index.ts` / `tighten-*.ts`）
- 「当前版本 v2.10.17」→ 改为 `package.json` 里的实际版本
- 「三级寻路策略」一节改写为当前的实际链路（直连快判 → 网格 A* → 可视图 → 过孔兜底）

- [ ] **Step 4: 全量回归测试**

Run: `npm test`
Expected: 全部通过（既有 205 用例 + 本计划新增用例）

- [ ] **Step 5: 提交**

```bash
git add config/esbuild-prod.ts README.md AGENTS.md
git commit -m "docs: WASM 引擎说明 + 修正 AGENTS.md 过时的算法与结构描述"
```

---

## 交付给 MoonBit 侧的材料

本计划完成后，MoonBit 侧只需要：

1. 读 `docs/wasm-solver-abi.md`（唯一权威契约）
2. 按契约实现 5 个导出函数（输入 blob → 切点图 + Dijkstra → 输出 blob）
3. 语义参照 `src/router/visibility-router.ts` 的 `solveMulti()` 与
   `src/router/rubberband-engine.ts` 的 `getTangents()`
4. 编译产物放到 `wasm/rb-solver.wasm`（仓库内），构建时拷到 `dist/`
5. 跑 `npx tsx test/routing-wasm-parity-test.ts` 做逐位对拍，直到全绿

对拍通过之前，WASM 引擎不应被当作可信路径使用 —— 但因为有回退兜底，
即使对拍未过也不会让布线崩掉。
