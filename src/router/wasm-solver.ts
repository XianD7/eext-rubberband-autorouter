/**
 * WASM 求解器封装
 *
 * 职责：把外部 WASM 模块包装成一个 `PathSolver`，交给 visibility-router 的注入点。
 * 契约见 docs/wasm-solver-abi.md。
 *
 * 失败哲学：加载失败（缺导出 / 版本不符 / 缓冲区不足）→ 返回 null；单次求解失败 → 返回 ok=false。
 * 求解内核固定 WASM，没有任何 TS 回退：调用方收到 null / ok=false 都直接判无解。
 *
 * 内存模型：输入/输出缓冲区都由 WASM 侧持有，宿主只按指针读写。
 * 每次访问都重新取 `memory.buffer` 的视图 —— `memory.grow` 会 detach 旧 buffer，
 * 缓存视图会读到失效内存。
 */
import type { RBObstacle } from './rubberband-engine';
import type { CandidateRouteResult, RouteEndpoint } from './visibility-router';
import type { PathSolveRequest } from './path-solver';
import {
	packSolveRequest, unpackSolveResult,
	SolveCircle, SolveResult,
	CIRCLE_FLAG_BLOCKER_ONLY, CIRCLE_FLAG_SOFT, CIRCLE_FLAG_FORCE_BLOCK, CIRCLE_FLAG_SKIP,
	CIRCLE_GROUP_NONE, WASM_ABI_VERSION,
} from './wasm-abi';

export interface WasmSolverHandle {
	/** 求解一次；返回 ok=false 表示无解或内部失败（直接判无解，无 TS 回退） */
	solve(req: PathSolveRequest): Promise<CandidateRouteResult>;
	/** 统计（诊断用） */
	stats(): { calls: number; failures: number; noPath: number; totalMs: number };
	/** 原始 WASM 导出（拉紧内核 rb_tw_* 复用同一实例/内存） */
	exports: WebAssembly.Exports;
}

/** WASM 侧必须导出的函数 */
interface WasmExports {
	memory: WebAssembly.Memory;
	rb_abi_version(): number;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_solve(): number;
}

const REQUIRED_EXPORTS = [
	'rb_abi_version', 'rb_in_ptr', 'rb_in_cap',
	'rb_out_ptr', 'rb_out_cap', 'rb_solve',
] as const;

/** 输入缓冲区最小容量（典型请求 20~80 KB） */
const MIN_IN_CAP = 1024 * 1024;
/** 输出缓冲区最小容量（极端绕路路径的图元数可能上千） */
const MIN_OUT_CAP = 4 * 1024 * 1024;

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
	const netIds = new Map<string, number>();
	const out: SolveCircle[] = [];
	for (const o of obstacles) {
		let groupId = CIRCLE_GROUP_NONE;
		if (o.group) {
			let id = groupIds.get(o.group);
			if (id === undefined) { id = groupIds.size; groupIds.set(o.group, id); }
			groupId = id;
		}
		let netId = 0;
		if (o.net) {
			let id = netIds.get(o.net);
			if (id === undefined) { id = netIds.size + 1; netIds.set(o.net, id); }
			netId = id;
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
			netId,
			layer: o.layer ?? -1,
		});
	}
	return out;
}

/**
 * 用一个已实例化的 wasm 实例创建求解器。
 * 实例缺必需导出 / 握手不通过时返回 null（无 TS 回退，宿主直接判无解）。
 */
export async function createWasmSolver(instance: any): Promise<WasmSolverHandle | null> {
	const ex: Partial<WasmExports> = instance?.exports ?? {};
	for (const k of REQUIRED_EXPORTS) {
		if (typeof (ex as any)[k] !== 'function') {
			console.warn(`[RRouter] [WASM] 模块缺少导出 ${k}，拒绝使用（无 TS 回退）`);
			return null;
		}
	}
	if (!ex.memory || typeof ex.memory.buffer?.byteLength !== 'number') {
		console.warn('[RRouter] [WASM] 模块未导出 memory，拒绝使用（无 TS 回退）');
		return null;
	}
	const e = ex as unknown as WasmExports;

	// 握手 1：ABI 版本必须对上
	const ver = e.rb_abi_version();
	if (ver !== WASM_ABI_VERSION) {
		console.warn(`[RRouter] [WASM] ABI 版本不匹配（模块 ${ver} ≠ 期望 ${WASM_ABI_VERSION}），拒绝使用（无 TS 回退）`);
		return null;
	}
	// 握手 2：缓冲区容量
	const inCap = e.rb_in_cap();
	const outCap = e.rb_out_cap();
	if (inCap < MIN_IN_CAP || outCap < MIN_OUT_CAP) {
		console.warn(`[RRouter] [WASM] 缓冲区不足（in=${inCap} out=${outCap}），拒绝使用（无 TS 回退）`);
		return null;
	}
	// 握手 3（可选）：模块自检
	const selfTest = (ex as any).rb_self_test;
	let selfTested = false;
	if (typeof selfTest === 'function') {
		try {
			if (selfTest.call(ex) !== 1) {
				console.warn('[RRouter] [WASM] 模块自检未通过，拒绝使用（无 TS 回退）');
				return null;
			}
			selfTested = true;
		} catch (err) {
			console.warn('[RRouter] [WASM] 模块自检抛异常，拒绝使用（无 TS 回退）:', err);
			return null;
		}
	}

	// 就绪日志：一眼能确认模块已被采用（用户排查「到底走没走 WASM」看这一行）
	console.log(
		`[RRouter] [WASM] 求解器就绪 ✅ ABI v${ver}，输入缓冲 ${Math.round(inCap / 1024)}KB，输出缓冲 ${Math.round(outCap / 1024)}KB` +
		(selfTested ? '，自检通过' : '（模块未导出 rb_self_test，跳过自检）'),
	);

	let calls = 0;
	let failures = 0;
	let noPath = 0;
	let totalMs = 0;
	let loggedFirst = false;

	return {
		async solve(req: PathSolveRequest): Promise<CandidateRouteResult> {
			try {
				const t0 = Date.now();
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
				if (blob.byteLength > e.rb_in_cap()) {
					failures++;
					console.warn(`[RRouter] [WASM] 请求 ${blob.byteLength}B 超出输入缓冲，拒绝使用（无 TS 回退）`);
					return { ok: false, prims: [] };
				}
				// 每次重新取视图：memory.grow 会 detach 旧 buffer
				new Uint8Array(e.memory.buffer, inPtr, blob.byteLength).set(blob);
				const outLen = e.rb_solve();
				const dt = Date.now() - t0;
				calls++;
				totalMs += dt;
				if (!outLen) {
					// 0 = 无解或输入非法；宿主直接判本次无解（无 TS 回退）。
					// TS 与 WASM 逐位一致时正常输入不应走到这里，首次出现要显眼报出来。
					failures++;
					noPath++;
					if (noPath === 1) {
						console.warn(`[RRouter] [WASM] rb_solve 返回 0（无解或输入非法），本次判无解（首个：src=${req.srcCands.length} dst=${req.dstCands.length} 圆=${circles.length} ${dt}ms）`);
					}
					return { ok: false, prims: [] };
				}
				const outPtr = e.rb_out_ptr();
				if (outLen > e.rb_out_cap()) { failures++; return { ok: false, prims: [] }; }
				// slice() 复制出来：输出缓冲会被下一次求解覆盖
				const raw = new Uint8Array(e.memory.buffer, outPtr, outLen).slice();
				const res: SolveResult = unpackSolveResult(raw);
				if (!res.ok) { failures++; return { ok: false, prims: [] }; }
				if (!loggedFirst) {
					loggedFirst = true;
					console.log(`[RRouter] [WASM] 首个求解由 WASM 完成 ✅ 耗时 ${dt}ms，图元 ${res.prims.length}（请求：src=${req.srcCands.length} dst=${req.dstCands.length} 圆=${circles.length}）`);
				} else if (calls % 200 === 0) {
					console.log(`[RRouter] [WASM] 累计求解 ${calls} 次，失败 ${failures}，累计 ${totalMs}ms（平均 ${(totalMs / calls).toFixed(1)}ms/次）`);
				}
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
				console.warn('[RRouter] [WASM] 求解异常，本次判无解:', err);
				return { ok: false, prims: [] };
			}
		},
		stats: () => ({ calls, failures, noPath, totalMs }),
		exports: instance.exports as WebAssembly.Exports,
	};
}

/** 从字节实例化 WASM 模块并创建求解器；失败返回 null */
export async function instantiateWasmSolver(bytes: Uint8Array): Promise<WasmSolverHandle | null> {
	try {
		// 经 globalThis 取 WebAssembly：EDA 扩展 sandbox 会遮蔽部分裸全局标识符
		const WA: typeof WebAssembly = (globalThis as any).WebAssembly ?? WebAssembly;
		const { instance } = await WA.instantiate(bytes.buffer as ArrayBuffer);
		return await createWasmSolver(instance);
	} catch (err) {
		console.warn('[RRouter] [WASM] 实例化失败（无 TS 回退）:', err);
		return null;
	}
}
