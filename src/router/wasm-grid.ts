/**
 * 网格 A* 寻路 WASM 后端（rb_gr_* 导出封装）
 *
 * 与 `src/router/wasm-tighten.ts` 同口径：WASM 未加载 / 未注册时 getGridWasm() 为 null，
 * gridRoute() 直接返回 ok:false（无 TS 回退）。Worker 握手后自动注册。
 *   const router = createWasmGridRouter(exports);
 *   const res = router.solve(req);
 * 结果为 { ok, prims, vias, cell, debug?, crossed? }。
 * 失败原因（debug 字符串）在 `buildDebug()` 里按 reason + 数值字段重建。
 *
 * 已知差异（详见 src/router/wasm-grid-abi.ts 头部契约注释）：
 *  - budgetMs / isCancelled 在 WASM 内不生效（不读墙钟、不回调取消）；调用方若要限时需自行
 *    丢弃结果或传 `opts.maxPops`。
 *  - `__RB_GRID_LOSFAST__ === 2` 自检模式不实现。
 */
import type { RBObstacle, RBPrimitive } from './rubberband-engine';
import {
	packGridRequest, unpackGridResult, GR_REASON,
	type GridPackOptions, type GridWasmRawResult,
} from './wasm-grid-abi';

export interface GridWasmExports {
	memory: WebAssembly.Memory;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_gr_abi_version(): number;
	rb_gr_solve(): number;
}

/** 按 reason + 数值字段重建失败 debug 字符串（仅失败时） */
function buildDebug(req: GridRouteRequest, raw: GridWasmRawResult): string | undefined {
	switch (raw.reason) {
		case GR_REASON.noLayers:
		case GR_REASON.cellTooBig:
		case GR_REASON.ok:
			return undefined;
		case GR_REASON.noSeeds: {
			const layerIndex = new Map<number, number>();
			req.layers.forEach((l, i) => layerIndex.set(l, i));
			const srcLayers = (req.srcPadLayers?.length ? req.srcPadLayers : req.layers).filter(l => layerIndex.has(l));
			const dstLayers = (req.dstPadLayers?.length ? req.dstPadLayers : req.layers).filter(l => layerIndex.has(l));
			return `no-seeds startBlocked=${raw.startBlocked} goalBlocked=${raw.goalBlocked} srcLayers=${srcLayers} dstLayers=${dstLayers}`;
		}
		case GR_REASON.unreachable:
			return `no-path(unreachable) nx=${raw.nx} ny=${raw.ny} pops=${raw.pops} startBlocked=${raw.startBlocked} goalBlocked=${raw.goalBlocked}`;
		case GR_REASON.noPath:
			return `no-path nx=${raw.nx} ny=${raw.ny} pops=${raw.pops} startBlocked=${raw.startBlocked} goalBlocked=${raw.goalBlocked}`;
		case GR_REASON.startUnreachable:
			return 'start-unreachable(segClear from pad)';
		case GR_REASON.endUnreachable:
			return 'end-unreachable(segClear to pad)';
		case GR_REASON.validateLine:
			return 'validate-line';
		default:
			return `wasm-grid-reason-${raw.reason}`;
	}
}

export class WasmGridRouter {
	/** 成功解码并返回结果的调用次数（诊断） */
	calls = 0;

	constructor(private readonly e: GridWasmExports) {}

	private writeIn(data: Uint8Array): void {
		const cap = this.e.rb_in_cap();
		if (data.byteLength > cap) throw new Error(`grid wasm 输入 ${data.byteLength}B 超出缓冲 ${cap}B`);
		new Uint8Array(this.e.memory.buffer, this.e.rb_in_ptr(), data.byteLength).set(data);
	}

	private readOut(n: number): Uint8Array {
		if (!n) return new Uint8Array(0);
		return new Uint8Array(this.e.memory.buffer, this.e.rb_out_ptr(), n).slice();
	}

	/**
	 * 用 WASM 求解一次网格寻路。
	 * 返回 null 表示 WASM 侧输入非法/内部错误（宿主返回 ok:false，不抛异常）；
	 * 算法失败（找不到路径等）返回 ok:false 的 GridRouteResult（含 debug）。
	 */
	solve(req: GridRouteRequest, opts?: GridPackOptions): GridRouteResult | null {
		try {
			const packed = packGridRequest(req, opts);
			this.writeIn(packed.bytes);
			const n = this.e.rb_gr_solve();
			if (!n) return null;
			const raw = unpackGridResult(this.readOut(n));
			if (!raw) return null;
			this.calls++;
			const prims: GridPrim[] = raw.prims.map(p => ({
				kind: 'line', layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2,
			}));
			const res: GridRouteResult = {
				ok: raw.ok,
				prims,
				vias: raw.vias,
				cell: raw.cell,
			};
			const debug = buildDebug(req, raw);
			if (debug !== undefined) res.debug = debug;
			if (raw.crossedPresent) {
				res.crossed = raw.crossedPenIds.map(id => packed.penNets[id] ?? '');
			}
			return res;
		} catch {
			return null;
		}
	}
}

/** 从任意 WASM exports 构造路由器；缺少导出或版本不符返回 null */
export function createWasmGridRouter(exports: unknown): WasmGridRouter | null {
	const e = exports as Partial<GridWasmExports> | null | undefined;
	if (!e || typeof e.rb_gr_solve !== 'function' || typeof e.rb_gr_abi_version !== 'function') return null;
	if (typeof e.rb_in_ptr !== 'function' || typeof e.rb_out_ptr !== 'function') return null;
	try {
		if (e.rb_gr_abi_version() !== 1) return null;
	} catch {
		return null;
	}
	return new WasmGridRouter(e as GridWasmExports);
}

let current: WasmGridRouter | null = null;

/**
 * 注册全局网格 WASM 后端（由 Worker 在 WASM 初始化后调用）。
 * gridRoute() 会读取本单例；未注册时返回 ok:false（无 TS 回退）。
 */
export function setGridWasm(exports: any | null): void {
	if (!exports) {
		current = null;
		return;
	}
	current = createWasmGridRouter(exports);
}

export function getGridWasm(): WasmGridRouter | null {
	return current;
}

/**
 * ── 网格 A* 宿主包装与接口类型（原 grid-router.ts）──
 */
export interface GridRouteRequest {
	src: { x: number; y: number };
	dst: { x: number; y: number };
	/** 起点/终点焊盘（用于在自身铜皮内解除阻挡：出线豁免） */
	srcPad?: { x: number; y: number; r: number; viaKeepoutR?: number };
	dstPad?: { x: number; y: number; r: number; viaKeepoutR?: number };
	/** 焊盘铜皮覆盖圆（绝对坐标，半径已含少量余量）：长焊盘必须按整条
	 * 铜皮解禁，只用焊盘中心的小圆会把起点困在邻盘净距圈的「口袋」里
	 *（case12 0.5mm 排：起点四周全是邻盘间距圈，A* 只能弹出 8 个格子）。 */
	srcReleases?: Array<{ x: number; y: number; r: number }>;
	dstReleases?: Array<{ x: number; y: number; r: number }>;
	/** 出线候选点（调用方已按真实焊盘轮廓验证过引出段）：迷宫从这些点
	 * 起步，绕开被邻盘净距圈封死的焊盘中心。引出段图元由调用方拼接。 */
	srcStubs?: Array<{ x: number; y: number }>;
	dstStubs?: Array<{ x: number; y: number }>;
	/** 起点/终点焊盘允许起步的层（顶层 SMD 只能 [1]，TH/多层 [1,2]）。
	 * 缺省 = 全部层（旧行为）。⚠ 绝不能对顶层 SMD 缺省：A* 会直接从
	 * 顶层焊盘中心起步走底层，产出一条没有过孔的底层走线（EDA 判定断网）。 */
	srcPadLayers?: number[];
	dstPadLayers?: number[];
	/** 障碍（半径已含线宽一半 + 间距）；soft 忽略 */
	obstacles: RBObstacle[];
	net: string;
	/** 参与布线的层（如 [1, 2]） */
	layers: number[];
	/** 初始单元尺寸（mil），默认 8 */
	cell?: number;
	/** 单次过孔的等效代价（mil），默认 200 */
	viaCostMil?: number;
	/** 网格单元上限（每层），默认 400k */
	maxCells?: number;
	/** 过孔相对走线额外占用的半径（mil）：过孔铜环 + 焊盘间距比走线宽。
	 * 层间跳变只允许落在「对障碍多留这么多」的格点，避免 A* 在过孔放不下
	 * 的窄缝里换层 → 整条路径因 viaPadClear 被否决。0 = 不额外约束。 */
	viaExtraMil?: number;
	/** 焊盘类障碍的过孔额外净空（焊盘障碍本身已含 pad 间距，口径不同） */
	viaExtraPadMil?: number;
	/** 是否允许过孔落在焊盘上（默认 false：同网焊盘也要挡层间跳变） */
	viaInPad?: boolean;
	/** 协商拥挤：可穿越但计罚分的障碍（异网已布铜皮）。不进占据图，
	 * 按网累加到罚分图；A* 求「穿越代价最小」的路径，调用方据此决定撕谁。 */
	penaltyObstacles?: RBObstacle[];
	/** 每网单格罚分（mil 当量），缺省 60 */
	penaltyOf?: (net: string) => number;
	budgetMs?: number;
	isCancelled?: () => boolean;
}

export interface GridVia {
	x: number;
	y: number;
}

export type GridPrim = RBPrimitive & { layer: number };

export interface GridRouteResult {
	ok: boolean;
	/** 折线图元（layer 字段有效） */
	prims: GridPrim[];
	vias: GridVia[];
	/** 实际使用的单元尺寸（调试） */
	cell: number;
	/** 失败原因（调试） */
	debug?: string;
	/** 最终路径穿越的罚分障碍所属网络（协商拥挤：调用方撕掉它们才能提交） */
	crossed?: string[];
}

/**
 * 网格求解统计（离线基准 / 现场日志共用）：
 * calls=调用次数，ok=成功，ms=总耗时。WASM 内核不再回传 cells/分相耗时，
 * 其余字段保留为 0 以兼容既有日志/报告读取方。
 */
export const gridStats = {
	calls: 0, ok: 0, ms: 0, cells: 0, maxCellsSeen: 0, capped: 0,
	rasterMs: 0, astarMs: 0,
	byCell: {} as Record<number, number>,
};
export function gridStatsReset(): void {
	gridStats.calls = 0; gridStats.ok = 0; gridStats.ms = 0; gridStats.cells = 0;
	gridStats.maxCellsSeen = 0; gridStats.capped = 0; gridStats.rasterMs = 0; gridStats.astarMs = 0;
	gridStats.byCell = {};
}

/**
 * 在给定层集合上求解 src→dst 的网格最短路。
 * 固定走 WASM 内核（`rb_gr_solve`）；未加载/输入非法/内部错误一律返回 ok:false，
 * 失败时由调用方走其它策略（无 TS 回退实现）。
 * 已知差异：WASM 内不读墙钟 budgetMs、不回调 isCancelled（单次 A* 有 maxCells 上限）。
 */
export async function gridRoute(req: GridRouteRequest): Promise<GridRouteResult> {
	const __t0 = Date.now();
	try {
		const wa = getGridWasm();
		const wres = wa ? wa.solve(req) : null;
		const res: GridRouteResult = wres ?? {
			ok: false, prims: [], vias: [], cell: req.cell ?? 8,
			debug: 'wasm-grid-unavailable',
		};
		gridStats.calls++;
		if (res.ok) gridStats.ok++;
		return res;
	} finally {
		gridStats.ms += Date.now() - __t0;
	}
}
