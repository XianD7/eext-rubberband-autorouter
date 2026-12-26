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
				setPathSolver(null);
				console.log('[WASM] Worker：编译期开关 RROUTER_SOLVER=ts，未启用 WASM 求解器');
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: '编译期开关为 ts，未启用 WASM 求解器' });
				return;
			}
			wasmSolver = await instantiateWasmSolver(new Uint8Array(msg.bytes));
			if (wasmSolver) {
				setPathSolver((req) => wasmSolver!.solve(req), { allowFallback: WASM_FALLBACK_TO_TS });
				console.log('[WASM] Worker：WASM 求解内核已注册到 solveMulti 注入点 ✅（回退 TS 允许=' + WASM_FALLBACK_TO_TS + '）');
				ctx.postMessage({ type: 'wasm-ready', ok: true });
			} else {
				setPathSolver(null);
				console.warn('[WASM] Worker：WASM 模块加载失败，回退 TS 求解器');
				ctx.postMessage({ type: 'wasm-ready', ok: false, error: 'WASM 模块加载失败（缺导出或实例化异常）' });
			}
		} catch (err) {
			wasmSolver = null;
			setPathSolver(null);
			const errMsg = err instanceof Error ? err.message : String(err);
			console.warn('[WASM] Worker：WASM 初始化异常，回退 TS 求解器：' + errMsg);
			ctx.postMessage({ type: 'wasm-ready', ok: false, error: errMsg });
		}
		return;
	}

	if (msg.type === 'tighten') {
		cancelled = false;
		try {
			await runTighten(msg);
		} catch (err) {
			ctx.postMessage({ type: 'error', message: safeError(err) });
		}
		return;
	}

	if (msg.type !== 'plan') return;

	cancelled = false;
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
