# WASM 求解器 ABI 契约 v1

本契约定义橡皮筋布线器的**可视图最短路求解器**与外部 WASM 模块之间的接口。
实现方（MoonBit / Rust / C / 其它）只需满足本契约，即可作为 RRouter 的求解内核
（由 `src/router/solver-config.ts` 的 `RROUTER_SOLVER = 'wasm'` 启用）。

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

1. `rb_abi_version()` 必须返回 `1`，否则拒绝使用（回退 TS 求解器）。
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

宿主侧的容错约定：magic 不匹配、数据截断、图元类型未知，宿主一律当作「本次无解」
并回退自己的实现，**不抛异常、不中断布线**。

---

## 5. 求解语义（必须与 TypeScript 参考实现逐位一致）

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

- `rb_solve()` 返回 0，或输出 `status = 0`：本次无解 → 宿主回退自己的实现
- 任何异常：宿主捕获后回退自己的实现。
  **WASM 侧的失败绝不能中断布线。**
- 「无解」与「内部错误」要能区分：内部错误请让 `rb_solve()` 抛异常或返回负值，
  宿主会记录日志并回退。

---

## 7. 实现约束（MoonBit 侧必须遵守）

| 约束 | 原因 |
|---|---|
| **必须用 `wasm` 后端，不能用 `wasm-gc`** | `wasm` 后端线性内存是主存储；`wasm-gc` 后端线性内存默认不用，对象在 GC heap 里，宿主拿不到稳定地址 |
| **缓冲区必须是长期持有的引用** | `wasm` 后端用**引用计数**（非移动 GC），只要 MoonBit 侧持有该 `FixedArray[Byte]` 的引用，地址就不会在 GC 后漂移；不可把它建成临时对象 |
| **必须导出 `memory`** | `moon.pkg` 的 `link.wasm.export-memory-name = "memory"`，宿主要靠 `instance.exports.memory` 建视图 |
| **指针直接指向 payload** | MoonBit ≥ 0.10.0（2026-06）起 `FixedArray[Byte]` / `Bytes` 的指针不再有 8 字节头，直接指向数据首字节；宿主 `new Uint8Array(memory.buffer, ptr, len)` 即可零拷贝写 |
| **宿主不得缓存 TypedArray 视图** | `memory.grow` 会 detach 旧 buffer；宿主每次调用都要重新 `new Uint8Array(memory.buffer, ...)` |
| **MoonBit 版本必须钉死** | 上述地址约定属**未文档化 ABI**（社区项目 sfengine 的注释原话："non-documented ABI, guarded only by host handshake tests"）。升级 MoonBit 必须重跑对拍测试 + 握手自检 |

---

## 8. 验收方式

宿主侧的对拍测试：`test/routing-wasm-parity-test.ts`。
它对同一批输入分别跑 TS 实现与 WASM 实现，**逐图元比对坐标（容差 1e-6 mil）**。

产物放在 `wasm/rb-solver.wasm`（仓库内）时测试自动运行；产物不存在时整体跳过
（不是失败）—— 引擎本体是跨语言交付物，不在 TS 仓库内。
