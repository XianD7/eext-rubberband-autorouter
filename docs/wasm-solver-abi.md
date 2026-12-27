# WASM 内核 ABI 契约 v1

本契约定义橡皮筋布线器的 WASM 内核接口（同一个模块实例、独立 magic/版本的五组 ABI）：

- `rb_solve`（第 1~8 节）：可视图最短路求解内核（RRouter 求解器，固定 WASM、无 TS 回退）；
- `rb_tw_*`（第 9 节）：拉紧内核（紧致世界 / 校验 / 拉紧链 / 圆角）；
- `rb_gr_*`（第 10 节）：网格 A* / Lazy Theta* 寻路内核；
- `rb_ng_*`（第 11 节）：全局协商网格内核；
- `rb_geo_*`（第 12 节）：几何批处理内核（焊盘净距违规计数 / 铜皮连通判定）。

实现方（MoonBit / Rust / C / 其它）只需满足对应契约，即可作为 RRouter 的内核。

> 本文件的**可执行副本**是 `src/router/wasm-abi.ts`（编解码常量与纯函数）。
> 任何一方改了布局，两个地方都要同步改。

---

## 1. 导出函数

模块必须导出 `memory`（标准 wasm memory），以及下列 6 个函数：

| 导出 | 签名 | 说明 |
|---|---|---|
| `rb_abi_version` | `() -> i32` | ABI 版本号，当前 = **1** |
| `rb_in_ptr` | `() -> i32` | 输入缓冲区基址，16 字节对齐 |
| `rb_in_cap` | `() -> i32` | 输入缓冲区字节容量 |
| `rb_out_ptr` | `() -> i32` | 输出缓冲区基址，16 字节对齐 |
| `rb_out_cap` | `() -> i32` | 输出缓冲区字节容量 |
| `rb_solve` | `() -> i32` | 读输入 blob → 求解 → 写输出 blob；返回输出字节数，**0 表示无解** |

可选导出：

| 导出 | 签名 | 说明 |
|---|---|---|
| `rb_self_test` | `() -> i32` | 内部跑一组已知答案的几何自检，返回 1 表示通过；宿主加载后调用一次，失败即拒绝使用该模块 |

### 调用约定

```
宿主：把请求 blob 写入 [rb_in_ptr(), rb_in_ptr() + rb_in_cap())
      调用 rb_solve()
      从 [rb_out_ptr(), rb_out_ptr() + 返回值) 读取结果 blob
```

缓冲区容量要求：输入 ≥ 1 MB（典型请求 20~80 KB），输出 ≥ 4 MB（极端绕路路径的
图元数可能上千）。不足则宿主拒绝使用该模块。

### 握手（宿主加载后必做）

1. `rb_abi_version()` 必须返回 `1`，否则拒绝使用（固定 WASM，无 TS 回退）。
2. 检查 `rb_in_cap()` / `rb_out_cap()` 满足上面的容量要求。
3. 若模块导出了 `rb_self_test`，调用它；返回非 1 即拒绝使用。

---

## 2. 数据约定

- 单位：**mil**
- 坐标系：Y 轴向上，与 EasyEDA 画布一致
- 数值编码：**小端**（little-endian）
- 弧：`startAngle` = atan2 角（弧度），`sweep` 正值 = **逆时针**

---

## 3. 输入 blob 布局

```
偏移  类型   字段
0     u32    magic        = 0x31425752 ('RBW1' 小端)
4     u32    version      = 1
8     u32    srcCount
12    u32    dstCount
16    u32    circleCount
20    u32    flags        bit0 = allowInnerTangent（对应 TS 的 __RB_VR_INNER__）
24    f64    reach        x 序扫描截断距离（默认 800）
32    f64    budgetMs     单次求解预算（毫秒）
40    ---    src 区：srcCount × 24 字节
              f64 x, f64 y, f64 cost
      ---    dst 区：dstCount × 24 字节
              f64 x, f64 y, f64 cost
      ---    circle 区：circleCount × 48 字节
              f64 x, f64 y, f64 r, f64 bulge
              u32 flags    bit0 blockerOnly, bit1 soft, bit2 forceBlock, bit3 skip
              u32 groupId  0xFFFFFFFF = 无组；相同 groupId 的圆互不阻挡
              u32 netId    网络编号：同网络的圆同编号（≥1）；0 = 无网络（链容差判定用）
              i32 layer    所在层（-1 = 阻挡所有层，如板框）（链容差判定用）
```

## 4. 输出 blob 布局

```
偏移  类型   字段
0     u32    magic       = 0x31425752
4     u32    status      (0 = 无解, 1 = 有解)
8     i32    srcIndex    命中的源候选下标
12    i32    dstIndex    命中的目标候选下标
16    u32    primCount
20    f64    totalLength
28    ---    prim 区：primCount × 64 字节
              u32 kind (0 = line, 1 = arc), u32 pad
              f64 a0 .. a7
              line: a0=x1 a1=y1 a2=x2 a3=y2
              arc : a0=cx a1=cy a2=r a3=startAngle a4=sweep
```

**输出头不含版本字段** —— 版本在加载时用 `rb_abi_version()` 握手校验。

宿主侧的容错约定：magic 不匹配、数据截断、图元类型未知，宿主一律当作「本次无解」，
**不抛异常、不中断整体布线**（固定 WASM，无 TS 回退）。

---

## 5. 求解语义（与既有 TS 参考实现逐位一致）

参考实现（本仓库）：

- `src/router/visibility-router.ts` 的 `solveMulti()` —— 核心求解器
- `src/router/rubberband-engine.ts` 的 `getTangents()` —— 公切线公式

要点：

1. **候选圆**：TS 侧已把胶囊拆成圆群、做过 `canonicalSort`（确定性排序）、
   管道/走廊裁剪。收到的 `circles` 已是最终子集，**顺序即 TS 的顺序，不得重新排序**
   —— 顺序影响等长路径的 tie-break。
2. **skip 位**：TS 已算好「同网（net 相同）且非 forceBlock」的圆，标记 skip=1。
   skip 的圆**不建图**（无切点、无公切线边），也**不参与阻挡判定**。
3. **blockerOnly 位**：只参与碰撞判定，不进切点图。
4. **soft 位**：只建图、不阻挡（弧的同心外包络用）。
5. **groupId**：相同 groupId 的圆**互不阻挡**（同一物理障碍拆成的圆群）。
6. **bulge**：碰撞判定用 `r - bulge`（弦→弧外凸补偿）。
7. **链容差（CHAIN_TOL = 0.05）**：阻挡圆 k 与被切圆 t 同 `netId`（非 0）、同 `layer`、
   且两圆盘相交（`hypot(Δx,Δy) < r_k + r_t`）时，阻挡判据放行 0.05 的切入；
   否则容差 0。对应 TS `CircleGrid.chainTol()`。
8. **公切线**：外切（l1 === l2）恒建；内切（l1 !== l2）仅当输入 flags bit0 = 1 时建。
9. **距离截断**：x 序扫描时，若 `|Δx| > r_i + maxR + reach` 则跳过该圆对；
   `|Δy| > r_i + maxR + reach` 同样跳过。
10. **直连快判**：单源单目标且直线段不被任何阻挡圆挡住时，直接返回该直线段。
11. **路径渲染**：Dijkstra 求得节点序列后，相邻节点之间
    - 属于同一个圆 → 输出该圆上的**圆弧**（`kind=1`）
    - 否则 → 输出**直线段**（`kind=0`）
12. **净距复验由 TS 侧完成**，WASM 侧不必复验。
13. **浮点**：一律 f64。不要开 fast-math，不要降 f32。

### 逐位对齐的五个雷区

1. 圆表顺序不得重排
2. Dijkstra 的堆必须**稳定**，入堆顺序与 TS 一致，否则等长路径会选不同的那条
3. 切点去重键：`圆下标×8192 + (量化角+4096)`，量化角 = `round(angle×1000)`；
   NaN 角单独占槽
4. 公切线公式：`h` 的符号、`c<0` 的钳位、`d≈0` 的退化分支，与 `getTangents` 逐位一致
5. 浮点运算顺序与 TS 一致（不要做数学等价的重排）

---

## 6. 失败语义

- `rb_solve()` 返回 0，或输出 `status = 0`：本次无解 → 宿主判本次无解
- 任何异常：宿主捕获后判本次无解（无 TS 回退）。
  **WASM 侧的失败绝不能中断整体布线流程。**
- 「无解」与「内部错误」要能区分：内部错误请让 `rb_solve()` 抛异常或返回负值，
  宿主会记录日志。

---

## 7. 实现约束（MoonBit 侧必须遵守）

| 约束 | 原因 |
|---|---|
| **必须用 `wasm` 后端，不能用 `wasm-gc`** | `wasm` 后端线性内存是主存储；`wasm-gc` 后端线性内存默认不用，对象在 GC heap 里，宿主拿不到稳定地址 |
| **缓冲区必须是长期持有的引用** | `wasm` 后端用**引用计数**（非移动 GC），只要 MoonBit 侧持有该 `FixedArray[Byte]` 的引用，地址就不会在 GC 后漂移；不可把它建成临时对象 |
| **必须导出 `memory`** | `moon.pkg` 的 `link.wasm.export-memory-name = "memory"`，宿主要靠 `instance.exports.memory` 建视图 |
| **指针直接指向 payload** | MoonBit ≥ 0.10.0（2026-06）起 `FixedArray[Byte]` / `Bytes` 的指针不再有 8 字节头，直接指向数据首字节；宿主 `new Uint8Array(memory.buffer, ptr, len)` 即可零拷贝写 |
| **宿主不得缓存 TypedArray 视图** | `memory.grow` 会 detach 旧 buffer；宿主每次调用都要重新 `new Uint8Array(memory.buffer, ...)` |
| **MoonBit 版本必须钉死** | 上述地址约定属**未文档化 ABI**（社区项目 sfengine 的注释原话："non-documented ABI, guarded only by host handshake tests"）。升级 MoonBit 必须重跑离线回归测试 + 握手自检 |

---

## 8. 验收方式

TS 回退参考实现与 TS↔WASM 对拍测试已删除。验收以离线回归测试
（`test/tighten-core-test.ts`、`routing-twinpad-test.ts`、`routing-regress-test.ts` 等）与真实板回归为准；
`wasm/rb-solver.wasm` 入库，离线测试/脚本经 `src/router/offline-wasm.ts` 直接加载。

---

## 9. 拉紧内核扩展（rb_tw_*，同一模块实例）

拉紧算法（原 `tighten-core.ts` 的精确世界 / 精确校验 / 拓扑点与松弛 / 切线圆弧渲染 /
圆角 / tightenChain / tightenCandidate）已移植到同一 MoonBit 包，
复用 `in_buf` / `out_buf`（当前 4 MB / 8 MB）与 `rb_in_ptr` 等缓冲区导出，
使用独立 magic `0x32545752`（`'RWT2'`）与版本号 1。可执行副本：`src/router/wasm-tighten-abi.ts`。

| 导出 | 作用 |
|---|---|
| `rb_tw_abi_version() -> i32` | 拉紧 ABI 版本（= 1） |
| `rb_tw_load() -> i32` | 用 in_buf 的条目 blob 重建当前世界，并给每组拍 orig 快照（供 origSlack 现算） |
| `rb_tw_group_replace() -> i32` | 采纳新几何：替换某组当前条目（不动 orig 快照） |
| `rb_tw_validate() -> i32` | 精确校验（对应 TS `validatePrims`），返回失败组 id 列表 |
| `rb_tw_tighten_chain() -> i32` | 单段拉紧 + 圆角（对应 TS `tightenChain`），可带 orig 几何与跨调用 slack 缓存键 |
| `rb_tw_tighten_candidate() -> i32` | 候选链拉紧 + 校验（对应 TS `tightenCandidate`） |

世界条目记录头 96 字节（shapeType/group/net/layer/kind/polyCount/R0 + 8 个 double），
多边形顶点紧随其后；图元记录 64 字节（与 `rb_solve` 输出图元同布局）。
回归测试：`test/tighten-core-test.ts`（含弧-盒步进回归：`tp_at` 弧长参数化须按扫向符号推进角度，`sweep≠±1` 时不得超速采样）。

---

## 10. 网格寻路扩展（rb_gr_*，同一模块实例）

`wasm-grid.ts`（含原 `grid-router.ts` 包装）的网格 A* / Lazy Theta* 核心已移植到同一 MoonBit 包，复用
`in_buf` / `out_buf` 与缓冲区导出，独立 magic `0x31524752`（`'RGR1'`）、版本 1。
可执行副本与完整布局：`src/router/wasm-grid-abi.ts`；TS 封装：`src/router/wasm-grid.ts`。

| 导出 | 作用 |
|---|---|
| `rb_gr_abi_version() -> i32` | 网格 ABI 版本（= 1） |
| `rb_gr_solve() -> i32` | 输入 GridRouteRequest（障碍、罚分表、焊盘/松绑/候选点、层等）→ 网格路径 prims/vias/crossed/cell；返回输出字节数，0 = 输入非法 |

Worker 握手后自动注册；`gridRoute()` 固定走 WASM，输入非法/未加载时返回 `ok:false`（无 TS 回退）。
已知差异：WASM 内不读墙钟 `budgetMs`、不回调 `isCancelled`（可用确定性 `maxPops` 限步）；
`gridStats` 累计调用/成功计数与总耗时，`cells`/`rasterMs`/`astarMs` 等 TS 分相字段保留为 0。
回归：`test/routing-grid-test.ts`（经 WASM 封装）。

---

## 11. 全局协商网格扩展（rb_ng_*，同一模块实例）

`wasm-ngrid-abi.ts`（含原 `negotiated-grid.ts` 类型）的 PathFinder 式多网协商网格核心（网格/焊盘节点/固定网光栅化与
罚分/历史与现时拥挤/多源 A* 长树/过孔换层/净距规则/升级退回/快照回退）已移植到同一
MoonBit 包，复用 `in_buf` / `out_buf`，独立 magic `0x3152474E`（`'NGR1'`）、版本 1。
可执行副本与完整布局：`src/router/wasm-ngrid-abi.ts`；TS 封装：`src/router/wasm-ngrid.ts`。

| 导出 | 作用 |
|---|---|
| `rb_ng_abi_version() -> i32` | 协商网格 ABI 版本（= 1） |
| `rb_ng_solve() -> i32` | 输入 NGRequest（焊盘含可序列化 shape 描述、网络、固定网、静态障碍、规则等）→ NGResult；返回输出字节数，0 = 失败/超限 |

焊盘形状：`NGPad.shape` 为 `ngPadShapeFromRaw(padDistInfo(p).shape)` 生成的可序列化描述
（SLOT→RECT、POLYGON→RECT、ELLIPSE 单位归一化、ROUNDRECT/OVAL→胶囊、非正尺寸→NONE）。
Worker 握手后自动注册；`PlanningEngine.ngridSolver` 固定走 WASM，缺 shape / 超缓冲 /
未加载时返回 `ok:false`（无 TS 回退）。已知差异：WASM 不读墙钟、不回调 `isCancelled`/`log`/`debug`，
仅按确定性迭代/扩展上限停止（`maxIter`/`maxExpand`/`maxTotalExpand`）。
回归：`test/routing-twinpad-test.ts`（整机协商网格收尾）。

## 12. 几何批处理扩展（`rb_geo_*`，同一模块实例）

宿主封装：`src/router/wasm-geo.ts` / `src/router/wasm-geo-abi.ts`；MoonBit：`wasm/src/solver/geo_wasm.mbt` / `geo_wasm_api.mbt`。
固定 WASM，无 TS 回退：未注册/版本不符/超缓冲/非法输出时，焊盘违规计数按 1（保守判违规）、连通判 false。

- `rb_geo_abi_version() -> i32`：ABI 版本（1）。
- `rb_geo_pad_violations() -> i32`：输入头 32B（magic `'GEO1'`=0x314F4547、version、primCount、padCount、halfW f64、trackToPad f64）+ prims(48B×N)+pads(64B×M)；输出头 16B（magic、version、badCount u32）。
- `rb_geo_copper_connected() -> i32`：输入头 32B（magic、version、primCount、viaCount、padCount、reserved、width f64）+ prims(48B×N)+vias(24B×V)+pads(64B×M)；输出头 16B（magic、version、value u32: 1 连通 / 0 不连通）。

布局细节见 `wasm-geo-abi.ts` 与 `geo_wasm_api.mbt` 顶部注释（prim 48B、pad 64B、via 24B）。
