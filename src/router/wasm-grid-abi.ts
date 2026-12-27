/**
 * 网格 A* / Lazy Theta* 寻路内核 WASM ABI（rb_gr_*）的二进制编解码（纯函数，无 EDA / 无 WASM 依赖）
 *
 * 与 `wasm/src/solver/grid_wasm_api.mbt` 的布局逐字节对应；改动任一侧必须同步另一侧。
 * 本文件是当前 rb_gr_* 契约的唯一可执行副本（docs/wasm-solver-abi.md 第 10 节尚未补充）。
 * 复用 rb_solve 的 in_buf/out_buf（当前 4MB/8MB），独立 magic/版本（RGR1 / 1）。
 *
 * 请求头 128 字节（小端）：
 *   0  u32 magic = 0x31524752 ('RGR1')
 *   4  u32 version = 1
 *   8  u32 flags
 *        bit0 anyAngle        对应 TS __RB_THETA_GRID__ !== 0（默认开）
 *        bit1 viaInPad
 *        bit2 losFast         对应 TS __RB_GRID_LOSFAST__ !== 0（默认开）
 *        bit3 precheck        可达性 BFS 预检开启（对应 __RB_GRID_PRECHECK__ !== 0）
 *        bit4 precheckEager   __RB_GRID_PRECHECK__ === 2（第 1 个弹出即交错 BFS）
 *        bit5 hasViaExtraPad  req.viaExtraPadMil !== undefined
 *        bit6 penPresent      req.penaltyObstacles?.length > 0（决定 crossed 字段是否存在）
 *        bit7 hasSrcPad
 *        bit8 hasDstPad
 *   12 u32 maxCells
 *   16 f64 srcX, 24 srcY, 32 dstX, 40 dstY
 *   48 f64 rawCell（req.cell ?? 8；WASM 内部再 Math.max(4, ...)）
 *   56 f64 viaCost（req.viaCostMil ?? 200）
 *   64 f64 viaExtra（req.viaExtraMil ?? 0）
 *   72 f64 viaExtraPad（req.viaExtraPadMil ?? 0）
 *   80 u32 nLayers
 *   84 u32 srcReleaseCount, 88 dstReleaseCount
 *   92 u32 srcStubCount, 96 dstStubCount
 *   100 u32 srcPadLayerCount（0 = 用全部请求层）, 104 dstPadLayerCount
 *   108 u32 obstacleCount, 112 u32 penaltyCount
 *   116 u32 maxPops（0 = 不限；WASM 侧不读墙钟 budgetMs，这是确定性的退路）
 *   120 u32 reserved, 124 u32 reserved
 * 请求体（顺序固定）：
 *   layers            nLayers × i32（实际层号）
 *   srcPad            hasSrcPad 时 32B：f64 x, y, r, viaKeepoutR（缺省 0）
 *   dstPad            hasDstPad 时同上
 *   srcReleases       n × 24B：f64 x, y, r
 *   dstReleases       n × 24B
 *   srcStubs          n × 16B：f64 x, y
 *   dstStubs          n × 16B
 *   srcPadLayers      n × i32
 *   dstPadLayers      n × i32
 *   obstacles         n × 64B：f64 x, y, x1, y1, x2, y2, r；i32 layer（-1=全层）；u32 flags
 *        flags: bit0 soft, bit1 circle, bit2 sameNet（o.net === req.net 且非空）,
 *               bit3 padGroup（o.group 以 'pad:' 开头）
 *        x/y 为 TS 光栅化用的 o.x/o.y；x1/y1/x2/y2 为 segClear 解析后的胶囊端点
 *   penalties         n × 64B：f64 x, y, x2, y2, r；i32 layer；u32 flags(bit0 circle)；
 *        f64 val（宿主已调用 penaltyOf(o.net)）；u32 penId（同网同 id，按首次出现 1..N）
 *        宿主已按 TS 条件过滤 soft / 无 net / 与请求同网。
 *
 * 结果头 64 字节：
 *   0  u32 magic
 *   4  u32 ok（0/1）
 *   8  u32 reason（见 GR_REASON）
 *   12 u32 crossedPresent
 *   16 f64 cell（实际使用的 cell；失败时口径同 TS）
 *   24 u32 primCount, 28 u32 viaCount, 32 u32 crossedCount, 36 reserved
 *   40 u32 nx, 44 u32 ny, 48 u32 pops, 52 u32 startBlocked, 56 u32 goalBlocked, 60 reserved
 * 结果体：
 *   prims   primCount × 40B：u32 kind(0=line), i32 layer, f64 x1, y1, x2, y2
 *   vias    viaCount × 16B：f64 x, y
 *   crossed crossedCount × 4B：u32 penId（映射回网络名用 penNets[penId]）
 *
 * 未移植/差异（已与 TS 对齐的部分之外）：
 *  - budgetMs / isCancelled：WASM 内部不查墙钟、不回调宿主取消；调用方需自行限时/丢弃结果
 *    （可用 maxPops 作为确定性上限）。测试取 budgetMs 足够大、maxPops=0。
 *  - __RB_GRID_LOSFAST__ === 2 的「自检模式」不实现（默认快路径结果与逐点采样等价）。
 *  - 调试字符串（result.debug）由 TS 包装层按 reason + 数值字段重建。
 */
import type { RBObstacle } from './rubberband-engine';
import type { GridRouteRequest } from './wasm-grid';

/** blob magic：'RGR1' 小端 */
export const GR_ABI_MAGIC = 0x31524752;
export const GR_ABI_VERSION = 1;

export const GR_REQ_HEADER = 128;
export const GR_RES_HEADER = 64;
export const GR_PRIM_STRIDE = 40;
export const GR_VIA_STRIDE = 16;
export const GR_OBSTACLE_STRIDE = 64;
export const GR_PEN_STRIDE = 64;
export const GR_RELEASE_STRIDE = 24;
export const GR_STUB_STRIDE = 16;
export const GR_PAD_BYTES = 32;

/** 请求 flags 位（与 MoonBit gr_flag_* 一致） */
export const GR_FLAG = {
	anyAngle: 1,
	viaInPad: 2,
	losFast: 4,
	precheck: 8,
	precheckEager: 16,
	hasViaExtraPad: 32,
	penPresent: 64,
	hasSrcPad: 128,
	hasDstPad: 256,
} as const;

/** 障碍 flags 位 */
export const GR_OBS_FLAG = { soft: 1, circle: 2, sameNet: 4, padGroup: 8 } as const;

/** 失败原因码（与 MoonBit gr_reason_* 一致） */
export const GR_REASON = {
	ok: 0,
	noLayers: 1,
	cellTooBig: 2,
	noSeeds: 3,
	unreachable: 4,
	noPath: 5,
	startUnreachable: 6,
	endUnreachable: 7,
	validateLine: 8,
} as const;

export interface GridPackOptions {
	/** 覆盖 __RB_THETA_GRID__ 语义（默认按 globalThis 读取） */
	anyAngle?: boolean;
	/** 覆盖 __RB_GRID_LOSFAST__ 语义 */
	losFast?: boolean;
	/** 覆盖 __RB_GRID_PRECHECK__ 语义 */
	precheck?: 'off' | 'default' | 'eager';
	/** 确定性弹出上限（0 = 不限；TS 侧无对应概念，仅作防失控用） */
	maxPops?: number;
}

export interface PackedGridRequest {
	bytes: Uint8Array;
	/** penId → 网络名（下标 1 起；[0] 占位空串） */
	penNets: string[];
}

export interface GridWasmRawPrim {
	layer: number;
	x1: number;
	y1: number;
	x2: number;
	y2: number;
}

export interface GridWasmRawResult {
	ok: boolean;
	reason: number;
	crossedPresent: boolean;
	cell: number;
	prims: GridWasmRawPrim[];
	vias: Array<{ x: number; y: number }>;
	crossedPenIds: number[];
	nx: number;
	ny: number;
	pops: number;
	startBlocked: number;
	goalBlocked: number;
}

function readGlobals(opts: GridPackOptions | undefined): {
	anyAngle: boolean;
	losFast: boolean;
	precheck: 'off' | 'default' | 'eager';
} {
	const g = globalThis as unknown as {
		__RB_THETA_GRID__?: number;
		__RB_GRID_LOSFAST__?: number;
		__RB_GRID_PRECHECK__?: number;
	};
	const anyAngle = opts?.anyAngle ?? g.__RB_THETA_GRID__ !== 0;
	const losFast = opts?.losFast ?? g.__RB_GRID_LOSFAST__ !== 0;
	const preMode = g.__RB_GRID_PRECHECK__;
	const precheck = opts?.precheck ?? (preMode === 0 ? 'off' : preMode === 2 ? 'eager' : 'default');
	return { anyAngle, losFast, precheck };
}

function writeObstacle(dv: DataView, off: number, o: RBObstacle, reqNet: string): void {
	const isCircle = o.kind === 'circle';
	const x = o.x, y = o.y;
	const x1 = isCircle ? x : (o.x1 ?? x);
	const y1 = isCircle ? y : (o.y1 ?? y);
	const x2 = isCircle ? x : (o.x2 ?? x1);
	const y2 = isCircle ? y : (o.y2 ?? y1);
	dv.setFloat64(off, x, true);
	dv.setFloat64(off + 8, y, true);
	dv.setFloat64(off + 16, x1, true);
	dv.setFloat64(off + 24, y1, true);
	dv.setFloat64(off + 32, x2, true);
	dv.setFloat64(off + 40, y2, true);
	dv.setFloat64(off + 48, o.r, true);
	dv.setInt32(off + 56, o.layer === undefined ? -1 : o.layer, true);
	let f = 0;
	if (o.soft) f |= GR_OBS_FLAG.soft;
	if (isCircle) f |= GR_OBS_FLAG.circle;
	if (o.net && o.net === reqNet) f |= GR_OBS_FLAG.sameNet;
	if (o.group?.startsWith('pad:')) f |= GR_OBS_FLAG.padGroup;
	dv.setUint32(off + 60, f, true);
}

interface EffectivePen { o: RBObstacle; id: number; val: number }

/**
 * 把 GridRouteRequest 编码成 rb_gr_solve 的输入 blob。
 * penaltyOf 在此处按 TS 循环顺序逐障碍调用（与 TS gridRouteCore 一样每个障碍调用一次）。
 */
export function packGridRequest(req: GridRouteRequest, opts?: GridPackOptions): PackedGridRequest {
	// 罚分障碍过滤 + 每网 id/罚分（与 TS 主循环顺序一致）
	const rawPens = req.penaltyObstacles ?? [];
	const penOf = req.penaltyOf ?? (() => 60);
	const netIds = new Map<string, number>();
	const penNets: string[] = [''];
	const effPens: EffectivePen[] = [];
	for (const o of rawPens) {
		if (o.soft || !o.net || o.net === req.net) continue;
		let id = netIds.get(o.net);
		if (id === undefined) {
			id = netIds.size + 1;
			netIds.set(o.net, id);
			penNets.push(o.net);
		}
		effPens.push({ o, id, val: penOf(o.net) });
	}

	const { anyAngle, losFast, precheck } = readGlobals(opts);
	const flags =
		(anyAngle ? GR_FLAG.anyAngle : 0) |
		(req.viaInPad === true ? GR_FLAG.viaInPad : 0) |
		(losFast ? GR_FLAG.losFast : 0) |
		(precheck !== 'off' ? GR_FLAG.precheck : 0) |
		(precheck === 'eager' ? GR_FLAG.precheckEager : 0) |
		(req.viaExtraPadMil !== undefined ? GR_FLAG.hasViaExtraPad : 0) |
		(rawPens.length > 0 ? GR_FLAG.penPresent : 0) |
		(req.srcPad ? GR_FLAG.hasSrcPad : 0) |
		(req.dstPad ? GR_FLAG.hasDstPad : 0);

	const layers = req.layers;
	const srcReleases = req.srcReleases ?? [];
	const dstReleases = req.dstReleases ?? [];
	const srcStubs = req.srcStubs ?? [];
	const dstStubs = req.dstStubs ?? [];
	const srcPadLayers = req.srcPadLayers ?? [];
	const dstPadLayers = req.dstPadLayers ?? [];
	const obstacles = req.obstacles;
	const nLayers = layers.length;
	let total = GR_REQ_HEADER +
		nLayers * 4 +
		(req.srcPad ? GR_PAD_BYTES : 0) +
		(req.dstPad ? GR_PAD_BYTES : 0) +
		srcReleases.length * GR_RELEASE_STRIDE +
		dstReleases.length * GR_RELEASE_STRIDE +
		srcStubs.length * GR_STUB_STRIDE +
		dstStubs.length * GR_STUB_STRIDE +
		srcPadLayers.length * 4 +
		dstPadLayers.length * 4 +
		obstacles.length * GR_OBSTACLE_STRIDE +
		effPens.length * GR_PEN_STRIDE;

	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, GR_ABI_MAGIC, true);
	dv.setUint32(4, GR_ABI_VERSION, true);
	dv.setUint32(8, flags, true);
	dv.setUint32(12, req.maxCells ?? 1_200_000, true);
	dv.setFloat64(16, req.src.x, true);
	dv.setFloat64(24, req.src.y, true);
	dv.setFloat64(32, req.dst.x, true);
	dv.setFloat64(40, req.dst.y, true);
	dv.setFloat64(48, req.cell ?? 8, true);
	dv.setFloat64(56, req.viaCostMil ?? 200, true);
	dv.setFloat64(64, req.viaExtraMil ?? 0, true);
	dv.setFloat64(72, req.viaExtraPadMil ?? 0, true);
	dv.setUint32(80, nLayers, true);
	dv.setUint32(84, srcReleases.length, true);
	dv.setUint32(88, dstReleases.length, true);
	dv.setUint32(92, srcStubs.length, true);
	dv.setUint32(96, dstStubs.length, true);
	dv.setUint32(100, srcPadLayers.length, true);
	dv.setUint32(104, dstPadLayers.length, true);
	dv.setUint32(108, obstacles.length, true);
	dv.setUint32(112, effPens.length, true);
	dv.setUint32(116, opts?.maxPops ?? 0, true);
	dv.setUint32(120, 0, true);
	dv.setUint32(124, 0, true);

	let off = GR_REQ_HEADER;
	for (const l of layers) { dv.setInt32(off, l, true); off += 4; }
	const writePad = (pad: { x: number; y: number; r: number; viaKeepoutR?: number }): void => {
		dv.setFloat64(off, pad.x, true);
		dv.setFloat64(off + 8, pad.y, true);
		dv.setFloat64(off + 16, pad.r, true);
		dv.setFloat64(off + 24, pad.viaKeepoutR ?? 0, true);
		off += GR_PAD_BYTES;
	};
	if (req.srcPad) writePad(req.srcPad);
	if (req.dstPad) writePad(req.dstPad);
	for (const p of srcReleases) {
		dv.setFloat64(off, p.x, true); dv.setFloat64(off + 8, p.y, true); dv.setFloat64(off + 16, p.r, true);
		off += GR_RELEASE_STRIDE;
	}
	for (const p of dstReleases) {
		dv.setFloat64(off, p.x, true); dv.setFloat64(off + 8, p.y, true); dv.setFloat64(off + 16, p.r, true);
		off += GR_RELEASE_STRIDE;
	}
	for (const p of srcStubs) {
		dv.setFloat64(off, p.x, true); dv.setFloat64(off + 8, p.y, true);
		off += GR_STUB_STRIDE;
	}
	for (const p of dstStubs) {
		dv.setFloat64(off, p.x, true); dv.setFloat64(off + 8, p.y, true);
		off += GR_STUB_STRIDE;
	}
	for (const l of srcPadLayers) { dv.setInt32(off, l, true); off += 4; }
	for (const l of dstPadLayers) { dv.setInt32(off, l, true); off += 4; }
	for (const o of obstacles) { writeObstacle(dv, off, o, req.net); off += GR_OBSTACLE_STRIDE; }
	for (const e of effPens) {
		const o = e.o;
		const isCircle = o.kind === 'circle';
		const x2 = isCircle ? o.x : (o.x2 ?? o.x1 ?? o.x);
		const y2 = isCircle ? o.y : (o.y2 ?? o.y1 ?? o.y);
		dv.setFloat64(off, o.x, true);
		dv.setFloat64(off + 8, o.y, true);
		dv.setFloat64(off + 16, x2, true);
		dv.setFloat64(off + 24, y2, true);
		dv.setFloat64(off + 32, o.r, true);
		dv.setInt32(off + 40, o.layer === undefined ? -1 : o.layer, true);
		dv.setUint32(off + 44, isCircle ? 1 : 0, true);
		dv.setFloat64(off + 48, e.val, true);
		dv.setUint32(off + 56, e.id, true);
		dv.setUint32(off + 60, 0, true);
		off += GR_PEN_STRIDE;
	}
	total = off;
	return { bytes: new Uint8Array(buf, 0, total), penNets };
}

/** 解码 rb_gr_solve 的输出 blob；magic 不符或截断返回 null（宿主回退） */
export function unpackGridResult(bytes: Uint8Array): GridWasmRawResult | null {
	if (bytes.byteLength < GR_RES_HEADER) return null;
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== GR_ABI_MAGIC) return null;
	const ok = dv.getUint32(4, true) === 1;
	const reason = dv.getUint32(8, true);
	const crossedPresent = dv.getUint32(12, true) === 1;
	const cell = dv.getFloat64(16, true);
	const primCount = dv.getUint32(24, true);
	const viaCount = dv.getUint32(28, true);
	const crossedCount = dv.getUint32(32, true);
	const nx = dv.getUint32(40, true);
	const ny = dv.getUint32(44, true);
	const pops = dv.getUint32(48, true);
	const startBlocked = dv.getUint32(52, true);
	const goalBlocked = dv.getUint32(56, true);
	const primsEnd = GR_RES_HEADER + primCount * GR_PRIM_STRIDE;
	const viasEnd = primsEnd + viaCount * GR_VIA_STRIDE;
	const end = viasEnd + crossedCount * 4;
	if (end > bytes.byteLength) return null;
	const prims: GridWasmRawPrim[] = [];
	for (let i = 0; i < primCount; i++) {
		const off = GR_RES_HEADER + i * GR_PRIM_STRIDE;
		if (dv.getUint32(off, true) !== 0) return null; // 只应有 line
		prims.push({
			layer: dv.getInt32(off + 4, true),
			x1: dv.getFloat64(off + 8, true),
			y1: dv.getFloat64(off + 16, true),
			x2: dv.getFloat64(off + 24, true),
			y2: dv.getFloat64(off + 32, true),
		});
	}
	const vias: Array<{ x: number; y: number }> = [];
	for (let i = 0; i < viaCount; i++) {
		const off = primsEnd + i * GR_VIA_STRIDE;
		vias.push({ x: dv.getFloat64(off, true), y: dv.getFloat64(off + 8, true) });
	}
	const crossedPenIds: number[] = [];
	for (let i = 0; i < crossedCount; i++) crossedPenIds.push(dv.getUint32(viasEnd + i * 4, true));
	return { ok, reason, crossedPresent, cell, prims, vias, crossedPenIds, nx, ny, pops, startBlocked, goalBlocked };
}
