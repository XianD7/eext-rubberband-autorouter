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
 * 1. 保持 'ts'，用 `test/routing-wasm-parity-test.ts` 逐位对拍验证 WASM 正确性（已通过：5 组用例 + 1000 组随机 fuzz 逐位一致）
 * 2. 对拍全绿后改成 'wasm'，跑整板回归（布通率 / DRC / 回归哈希）← 当前阶段
 * 3. WASM 稳定后 **删除 TS 实现**（`solveMulti` 及其依赖）与对拍测试，
 *    本文件只保留 'wasm'，回退分支随之删除
 */
export const RROUTER_SOLVER: RRouterSolverKind = 'wasm';

/**
 * WASM 模式下，WASM 不可用或单次求解失败时，是否回退到 TS 实现
 *
 * - 过渡期（TS 实现还在）为 true：WASM 出问题不会中断布线
 * - TS 实现删除后，本开关与回退分支一并删除（否则编译不过）
 */
export const WASM_FALLBACK_TO_TS = false;
