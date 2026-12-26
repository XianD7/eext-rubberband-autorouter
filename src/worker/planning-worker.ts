/**
 * 布线规划 Worker
 *
 * 只依赖纯几何代码（PlanningEngine / VisibilityRouter / RubberbandEngine），
 * 不引用任何 `eda.*` API。主线程负责读取 PCB 数据与写入图元。
 *
 * 两类任务：
 *  - plan：完整布线规划（逐网结果流式回传，主线程差量写入）
 *  - tighten：拉紧已有布线（按连续导线段逐条求解，主线程逐段回写并刷新）
 */

import { PlanningEngine, PlanningInput, PlanningResult } from '../router/planning-engine';
import { runTightenJob, TightenJobInput } from '../router/tighten-job';
import { instantiateWasmSolver } from '../router/wasm-solver';
import { setPathSolver } from '../router/path-solver';
import { RROUTER_SOLVER, WASM_FALLBACK_TO_TS } from '../router/solver-config';

interface PlanMessage {
	type: 'plan';
	input: PlanningInput;
}

interface CancelMessage {
	type: 'cancel';
}

interface InitWasmMessage {
	type: 'init-wasm';
	/** .wasm 字节（主线程用 eda.sys_FileSystem.getExtensionFile 读好后传来） */
	bytes: ArrayBuffer;
}

type TightenMessage = TightenJobInput;

type IncomingMessage = PlanMessage | CancelMessage | TightenMessage | InitWasmMessage;

// eslint-disable-next-line @typescript-eslint/no-explicit-any
const ctx = self as any;
const engine = new PlanningEngine();
let cancelled = false;
/** WASM 求解器句柄；null = 未加载或加载失败（走 TS 实现） */
let wasmSolver: Awaited<ReturnType<typeof instantiateWasmSolver>> = null;
/** 初始化结果（任务开始时写进运行日志，不用翻 console 也能确认是否用上 WASM） */
let wasmInitError = '';

// 回退策略只在收到 init-wasm 时设定（成功/失败/开关为 ts 都会显式设置 allowFallback）：
// 这样离线夹具测试（不经过 init-wasm 直接发 tighten）仍按默认允许回退走 TS；
// 真机主线程的 tryInitWasm 在发 init-wasm 前若读不到 .wasm 会 toast + 日志告警。

function emitLog(level: string, message: string): void {
	ctx.postMessage({ type: 'log', level, message, time: Date.now() });
}

/** 把求解内核状态写进进度窗运行日志（每次 plan/tighten 开头调用） */
function emitSolverStatus(): void {
	if (RROUTER_SOLVER !== 'wasm') {
		emitLog('info', '求解内核：TS（编译期开关）');
	} else if (wasmSolver) {
		emitLog('success', `[WASM] 求解内核已启用：切点图 + Dijkstra 由 WASM 执行（回退 TS=${WASM_FALLBACK_TO_TS}）`);
	} else {
		emitLog('warn', `[WASM] 求解内核未启用（${wasmInitError || '未收到 init-wasm 或加载失败'}）` +
			(WASM_FALLBACK_TO_TS ? '，回退 TS 求解器' : '；禁止回退 → 直接判无解（检查 dist/rb-solver.wasm）'));
	}
}

function safeError(err: unknown): string {
	if (err instanceof Error) return err.message;
	try {
		return String(err);
	} catch {
		return '未知错误';
	}
}

/**
 * 拉紧任务：几何全部在 tighten-job / tighten-core（与主线程回退共用同一份代码），
 * 这里只把事件转发给主线程。PlanningEngine 只为可选的「A* 重解 / 整网重布」提候选。
 */
async function runTighten(msg: TightenMessage): Promise<void> {
	await runTightenJob(msg, m => ctx.postMessage(m), () => cancelled, engine);
}

ctx.onmessage = async (event: MessageEvent<IncomingMessage>) => {
	const msg = event.data;
	if (!msg) return;

	if (msg.type === 'cancel') {
		cancelled = true;
		engine.cancel();
		return;
	}

	// WASM 求解内核加载：编译期开关选了 'wasm' 才启用
	if (msg.type === 'init-wasm') {
		try {
			if (RROUTER_SOLVER !== 'wasm') {
				// 编译期开关选了 TS：收到 wasm 字节也不启用（防止手工/遗留消息误开）
				wasmSolver = null;
				setPathSolver(null, { allowFallback: true });
				console.log('[RRouter] [WASM] Worker：编译期开关 RROUTER_SOLVER=ts，未启用 WASM 求解器');
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: '编译期开关为 ts，未启用 WASM 求解器' });
				return;
			}
			wasmSolver = await instantiateWasmSolver(new Uint8Array(msg.bytes));
			if (wasmSolver) {
				wasmInitError = '';
				const handle = wasmSolver;
				// 包装一层日志：首个求解成功 / 每 100 次统计 / 无解或失败，写进进度窗运行日志
				let firstOk = false;
				let callCount = 0;
				let failCount = 0;
				let totalMs = 0;
				setPathSolver(async (req) => {
					const t0 = Date.now();
					const res = await handle.solve(req);
					const dt = Date.now() - t0;
					callCount++;
					totalMs += dt;
					if (res && res.ok && res.prims.length) {
						if (!firstOk) {
							firstOk = true;
							emitLog('success', `[WASM] 首个求解完成：${dt}ms，图元 ${res.prims.length}（源 ${req.srcCands.length} / 目标 ${req.dstCands.length} / 圆 ${req.obstacles.length}）`);
						} else if (callCount % 100 === 0) {
							emitLog('info', `[WASM] 已求解 ${callCount} 次，失败 ${failCount}，累计 ${totalMs}ms（均 ${(totalMs / callCount).toFixed(1)}ms/次）`);
						}
					} else {
						failCount++;
						if (failCount <= 3) {
							emitLog('warn', `[WASM] 求解无解/失败（第 ${failCount} 次：源 ${req.srcCands.length} / 目标 ${req.dstCands.length} / 圆 ${req.obstacles.length}）` +
								(WASM_FALLBACK_TO_TS ? '，回退 TS' : '，禁止回退 → 该段判无解'));
						}
					}
					return res;
				}, { allowFallback: WASM_FALLBACK_TO_TS });
				console.log('[RRouter] [WASM] Worker：WASM 求解内核已注册到 solveMulti 注入点 ✅（回退 TS 允许=' + WASM_FALLBACK_TO_TS + '）');
				ctx.postMessage({ type: 'wasm-ready', ok: true });
			} else {
				wasmSolver = null;
				wasmInitError = 'WASM 模块加载失败（缺导出或实例化异常）';
				setPathSolver(null, { allowFallback: WASM_FALLBACK_TO_TS });
				console.warn('[RRouter] [WASM] Worker：WASM 模块加载失败' + (WASM_FALLBACK_TO_TS ? '，回退 TS 求解器' : '，禁止回退'));
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: wasmInitError });
			}
		} catch (err) {
			wasmSolver = null;
			wasmInitError = 'WASM 初始化异常：' + safeError(err);
			setPathSolver(null, { allowFallback: WASM_FALLBACK_TO_TS });
			console.warn('[RRouter] [WASM] Worker：' + wasmInitError);
			ctx.postMessage({ type: 'wasm-ready', ok: false, error: wasmInitError });
		}
		return;
	}

	if (msg.type === 'tighten') {
		cancelled = false;
		emitSolverStatus();
		try {
			await runTighten(msg);
		} catch (err) {
			ctx.postMessage({ type: 'error', message: safeError(err) });
		}
		return;
	}

	if (msg.type !== 'plan') return;

	cancelled = false;
	emitSolverStatus();
	try {
		const result: PlanningResult = await engine.plan(msg.input, {
			onLog: (message, level) => ctx.postMessage({ type: 'log', message, level }),
			onProgress: (percentage, message) => ctx.postMessage({ type: 'progress', percentage, message }),
			onNetUpdate: (name, prims, vias, ok, pads) => ctx.postMessage({ type: 'net', name, prims, vias, ok, pads }),
			onRipup: (names) => ctx.postMessage({ type: 'ripup', names }),
			isCancelled: () => cancelled,
		});
		ctx.postMessage({ type: 'done', result });
	} catch (err) {
		ctx.postMessage({ type: 'error', message: safeError(err) });
	}
};
