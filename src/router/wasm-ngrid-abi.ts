/**
 * 全局协商网格 WASM ABI（rb_ng_*）的二进制编解码（纯函数，无 EDA / 无 WASM 依赖）
 *
 * 与 `wasm/src/solver/ngrid_wasm_api.mbt` 的布局逐字节对应；改动任一侧必须同步另一侧。
 * 复用 rb_solve / rb_gr_* / rb_tw_* 的 in_buf（4MB）/ out_buf（8MB），独立 magic/版本
 * （'NGR1' / 1）。编码用 net id（i32）代替网络名字符串：宿主在 packing 时建立
 * 名字↔id 双射并在解包时映射回名字，WASM 内只做 id 相等比较（与 TS 按名字比较等价）。
 *
 * ── 输入 blob ────────────────────────────────────────────────────────────────
 * 请求头 208 字节（小端）：
 *   0   u32 magic = 0x3152474E ('NGR1')
 *   4   u32 version = 1
 *   8   u32 flags（bit0 viaInPad；bit1 debug，仅为对齐 TS 预留，WASM 不输出日志）
 *   12  u32 layerCount（WASM 内部再 clamp 到 1..2）
 *   16  u32 maxIter（默认 50）
 *   20  u32 maxExpand（默认 1_500_000）
 *   24  u32 maxEscalate（默认 24）
 *   28  u32 maxNodes（默认 1_200_000）
 *   32  u32 padCount
 *   36  u32 netCount（名字表大小：req.nets / pads / statics / fixed / participants 去重）
 *   40  u32 participantCount（原始 req.participants，保留顺序与重复）
 *   44  u32 fixedCount
 *   48  u32 staticCount
 *   52  u32 netPadRefCount（nets 的扁平焊盘下标引用总数）
 *   56  u32 reserved
 *   60  u32 reserved
 *   64  f64 cell
 *   72  f64 viaCost（req.viaCost ?? 150）
 *   80  f64 maxTotalExpand（req.maxTotalExpand ?? 60_000_000；允许 +Infinity）
 *   88  f64 fixedPenalty（req.fixedPenalty ?? 150）
 *   96  f64 maxCell（req.maxCell ?? 6）
 *   104 f64 rules[12]：trkTrk, trkPad, trkHoleExtra, trkVia, viaVia, viaViaSame,
 *       viaPad, viaPadSame, viaHoleExtra, staticTrkExtra, staticViaExtra, slack
 *       （104 + k*8，k=0..11；结束于 200）
 *   200..207 保留（0）
 *
 * 请求体依次（每段先到头再下段）：
 *   pads          padCount × 80B：
 *       0  f64 x, 8 y, 16 extent, 24 holeD, 32 a（半宽/hx）, 40 b（半高/hy）,
 *       48 f64 cos（形状旋转角余弦，宿主已算好，避免 WASM libm 与 V8 三角差异）,
 *       56 f64 sin,
 *       64 i32 netId, 68 u32 shapeKind（0 NONE / 1 RECT / 2 OVAL / 3 ROUNDRECT / 4 ELLIPSE）,
 *       72 u32 layerMask（bit0=层1, bit1=层2）, 76 u32 reserved
 *       （NONE 时 a=b=0, cos=1, sin=0）
 *   nets          netCount × 8B：padStart u32, padCount u32；随后 netPadRefCount × i32
 *       （net 有效 pads 列表取自 req.nets 中同名最后一项；不在 req.nets 的 id padCount=0）
 *   participants  participantCount × 8B：i32 netId, u32 inNets（名字是否在 req.nets 中；
 *       失败结果 failed 按原始 participants 列表原样返回，故保留所有条目）
 *   fixed         顺序变长记录：每条 24B 头 + segs + vias
 *       header：0 i32 netId, 4 u32 segCount, 8 u32 viaCount,
 *               12 u32 escalatable（宿主已合并 fx.escalatable && netNames.has(name)）,
 *               16 u32 reserved, 20 u32 reserved
 *       seg × 40B：0 i32 layer, 4 u32 reserved, 8 f64 x1, 16 y1, 24 x2, 32 y2
 *       via × 16B：0 f64 x, 8 f64 y
 *   statics       staticCount × 72B：
 *       0 f64 x, 8 y, 16 r, 24 x1, 32 y1, 40 x2, 48 y2（端点已按 `?? x/y` 解析）,
 *       56 i32 layer（hasLayer 为 0 时写 0）,
 *       60 i32 netId（-1 = 无网）, 64 u32 flags（bit0 capsule, bit1 board, bit2 hasLayer）,
 *       68 u32 reserved
 *
 * ── 输出 blob ────────────────────────────────────────────────────────────────
 * 结果头 96 字节：
 *   0  u32 magic
 *   4  u32 version
 *   8  u32 ok（0/1）
 *   12 u32 reason（0 ok / 1 empty bbox / 2 grid too large；其余视为内部错误）
 *   16 u32 iterations
 *   20 u32 converged（0/1）
 *   24 u32 routedCount
 *   28 u32 failedCount
 *   32 u32 escalatedCount
 *   36 u32 chainCount
 *   40 u32 viaCount
 *   44 u32 pointCount
 *   48 u32 W
 *   52 u32 H
 *   56 u32 reserved
 *   60 u32 reserved
 *   64 f64 expansions
 *   72 f64 cell（grid too large 原因串重建成 `grid too large WxH@cellmil`）
 *   80..95 保留（0）
 * 结果体依次：
 *   routed        routedCount × 24B：0 i32 netId, 4 u32 chainStart, 8 u32 chainCount,
 *                 12 u32 viaStart, 16 u32 viaCount, 20 u32 reserved
 *   chains        chainCount × 16B：0 i32 layer, 4 u32 ptStart, 8 u32 ptCount, 12 u32 reserved
 *   points        pointCount × 16B：f64 x, f64 y（先全部点，再 vias）
 *   vias          viaCount × 16B：f64 x, f64 y
 *   failed        failedCount × 4B：i32 netId
 *   escalated     escalatedCount × 4B：i32 netId
 *
 * ── 未移植/差异（与 TS 对齐的部分之外）────────────────────────────────────────
 *  - isCancelled / log：WASM 不读墙钟、不回调宿主；确定性上限由 maxIter / maxExpand /
 *    maxTotalExpand 控制。取消只能由宿主在调用前检查；调用后如需放弃结果由宿主丢弃。
 *  - debug 残余冲突日志（req.debug）不输出（不影响 NGResult 任何字段）。
 *  - 输入 blob 超过 in_buf（4MB）或输出超过 out_buf（8MB）时 WASM 返回 0，包装层
 *    返回 null（宿主判无解）。
 *  - 焊盘形状必须由调用方通过 NGPad.shape（或 ngPadShapeFromRaw 从原始 shape 生成）
 *    提供；缺 shape 的旧闭包 NGPad 包装层返回 null（宿主判无解），不做近似。
 */
import { polygonToRect, slotCoverHalfExtents } from './rubberband-engine';

/** blob magic：'NGR1' 小端 */
export const NG_ABI_MAGIC = 0x3152474E;
export const NG_ABI_VERSION = 1;

export const NG_REQ_HEADER = 208;
export const NG_RES_HEADER = 96;
export const NG_PAD_STRIDE = 80;
export const NG_NET_STRIDE = 8;
export const NG_PART_STRIDE = 8;
export const NG_FIXED_HEADER = 24;
export const NG_FIXED_SEG_STRIDE = 40;
export const NG_FIXED_VIA_STRIDE = 16;
export const NG_STATIC_STRIDE = 72;
export const NG_ROUTED_STRIDE = 24;
export const NG_CHAIN_STRIDE = 16;
export const NG_POINT_STRIDE = 16;
export const NG_VIA_STRIDE = 16;

export const NG_FLAG = { viaInPad: 1, debug: 2 } as const;
export const NG_STATIC_FLAG = { capsule: 1, board: 2, hasLayer: 4 } as const;
export const NG_SHAPE = { NONE: 0, RECT: 1, OVAL: 2, ROUNDRECT: 3, ELLIPSE: 4 } as const;
export const NG_REASON = { ok: 0, emptyBbox: 1, gridTooLarge: 2 } as const;

export interface NgWasmRawResult {
	ok: boolean;
	reason: number;
	iterations: number;
	converged: boolean;
	expansions: number;
	cell: number;
	W: number;
	H: number;
	routed: Array<{ netId: number; chains: NGChain[]; vias: NGPoint[] }>;
	failedNetIds: number[];
	escalatedNetIds: number[];
}

export interface PackedNgRequest {
	bytes: Uint8Array;
	/** netId → 网络名（下标即 id） */
	netNames: string[];
}

/** 与 rubberband-engine.ts 内部 normalizeEllipseUnits 完全一致（该函数未导出） */
function normalizeEllipseUnits(shape: any[]): any[] {
	if (!Array.isArray(shape) || String(shape[0] ?? '').toUpperCase() !== 'ELLIPSE') return shape;
	const a = shape[1], b = shape[2];
	if (!(a > 0) || !(b > 0)) return shape;
	// 与 rubberband-engine.ts 同口径：容差覆盖第一维 0.1mm 量化误差（[1.3,50] 实测）
	const mm = a * 39.3701;
	if (Math.abs(mm - b) <= Math.max(2.5, b * 0.02)) return ['ELLIPSE', Math.max(b, mm), Math.max(b, mm)];
	// 两维相等：同单位。亚毫米级视为 mm（0.5mil 焊盘物理不存在）
	if (Math.abs(a - b) <= 0.01 && a < 1) return ['ELLIPSE', a * 39.3701, b * 39.3701];
	return shape;
}

/**
 * 把原始焊盘形状参数（planning-engine 的 padDistInfo(p).shape）解析成可序列化的
 * NGPadShape。语义逐条对应 `padShapeDistance`：SLOT → 占位 RECT；POLYGON → 主轴矩形
 * （不可解析 → NONE/欧氏距离）；ELLIPSE 单位归一化；尺寸非正 → NONE；
 * ROUNDRECT 与 OVAL 同走胶囊距离（与 padShapeDistance 一致，不是 RECT）。
 * 返回的 rot 为弧度（与 padShapeDistance 内部 `rotationDeg * Math.PI / 180` 同式）。
 */
export function ngPadShapeFromRaw(pad: {
	pad: any[];
	hole?: any[] | null;
	rotation?: number;
	holeRotation?: number;
}): NGPadShape {
	const rawShape = Array.isArray(pad.pad) ? pad.pad : [];
	const slot = slotCoverHalfExtents(pad);
	if (slot) {
		return {
			kind: 'RECT',
			w: slot.hx * 2,
			h: slot.hy * 2,
			rot: ((slot.rotDeg ?? 0) * Math.PI) / 180,
		};
	}
	let shape = normalizeEllipseUnits(rawShape);
	let rotationDeg = pad.rotation ?? 0;
	if (String(shape[0] ?? '').toUpperCase() === 'POLYGON') {
		const rect = polygonToRect(rawShape);
		if (!rect) return { kind: 'NONE', w: 0, h: 0, rot: 0 };
		shape = ['RECT', rect.w, rect.h];
		rotationDeg = rect.rotationDeg;
	}
	const w = shape[1] ?? 0, h = shape[2] ?? 0;
	const shapeName = String(shape[0] ?? 'ELLIPSE').toUpperCase();
	if (!(w > 0) || !(h > 0)) return { kind: 'NONE', w: 0, h: 0, rot: 0 };
	const rot = ((rotationDeg ?? 0) * Math.PI) / 180;
	let kind: NGPadShape['kind'];
	if (shapeName === 'RECT') kind = 'RECT';
	else if (shapeName === 'OVAL') kind = 'OVAL';
	else if (shapeName === 'ROUNDRECT') kind = 'ROUNDRECT';
	else kind = 'ELLIPSE';
	return { kind, w: Number(w), h: Number(h), rot };
}

function shapeKindCode(kind: NGPadShape['kind']): number {
	switch (kind) {
		case 'NONE': return NG_SHAPE.NONE;
		case 'RECT': return NG_SHAPE.RECT;
		case 'OVAL': return NG_SHAPE.OVAL;
		case 'ROUNDRECT': return NG_SHAPE.ROUNDRECT;
		case 'ELLIPSE': return NG_SHAPE.ELLIPSE;
		default: return -1;
	}
}

function toU32(v: number): number {
	if (!Number.isFinite(v) || v <= 0) return 0;
	return Math.min(0xFFFFFFFF, Math.floor(v));
}

/**
 * 把 NGRequest 编码成 rb_ng_solve 的输入 blob。
 * 返回 null：任一焊盘缺 shape 或形状字段非法（宿主判无解，不静默近似）。
 */
export function packNgRequest(req: NGRequest): PackedNgRequest | null {
	// 名字 ↔ id 双射（id 数值本身不参与排序，只做相等比较；保持稳定顺序便于调试）
	const netId = new Map<string, number>();
	const netNames: string[] = [];
	const idOf = (name: string): number => {
		let v = netId.get(name);
		if (v === undefined) { v = netNames.length; netId.set(name, v); netNames.push(name); }
		return v;
	};
	for (const n of req.nets) idOf(n.name);
	for (const p of req.pads) idOf(p.net);
	for (const o of req.statics) if (o.net) idOf(o.net);
	for (const f of req.fixed) idOf(f.name);
	for (const n of req.participants) idOf(n);

	// netByName 与 TS new Map(req.nets.map(...)) 同语义：同名后者覆盖前者
	const netByName = new Map<string, { name: string; pads: number[] }>();
	for (const n of req.nets) netByName.set(n.name, n);

	const paddedMasks: number[] = [];
	for (const p of req.pads) {
		if (!p.shape) return null;
		let mask = 0;
		for (const l of p.layers) {
			if (l === 1) mask |= 1;
			else if (l === 2) mask |= 2;
		}
		paddedMasks.push(mask);
	}

	// 焊盘形状 → (kind, a, b, cos, sin)
	const shapeRows: Array<[number, number, number, number, number]> = [];
	for (const p of req.pads) {
		const sh = p.shape!;
		const kindCode = shapeKindCode(sh.kind);
		if (kindCode < 0) return null;
		if (sh.kind === 'NONE') {
			shapeRows.push([0, 0, 0, 1, 0]);
			continue;
		}
		const a = sh.w / 2, b = sh.h / 2;
		if (!Number.isFinite(a) || !Number.isFinite(b) || !Number.isFinite(sh.rot)) return null;
		const cos = Math.cos(sh.rot), sin = Math.sin(sh.rot);
		if (!Number.isFinite(cos) || !Number.isFinite(sin)) return null;
		shapeRows.push([kindCode, a, b, cos, sin]);
	}

	// nets 有效 pads 列表（按 net id 顺序）
	const netPadLists: number[][] = [];
	let netPadRefCount = 0;
	for (let id = 0; id < netNames.length; id++) {
		const n = netByName.get(netNames[id]);
		const pads = n ? n.pads : [];
		netPadLists.push(pads);
		netPadRefCount += pads.length;
	}
	const netPadStart: number[] = [];
	{
		let s = 0;
		for (const pads of netPadLists) { netPadStart.push(s); s += pads.length; }
	}

	// 计算总字节数
	const fixedRecBytes = req.fixed.map(f => NG_FIXED_HEADER + f.segs.length * NG_FIXED_SEG_STRIDE + f.vias.length * NG_FIXED_VIA_STRIDE);
	let fixedBytes = 0;
	for (const b of fixedRecBytes) fixedBytes += b;
	let total = NG_REQ_HEADER +
		req.pads.length * NG_PAD_STRIDE +
		netNames.length * NG_NET_STRIDE +
		netPadRefCount * 4 +
		req.participants.length * NG_PART_STRIDE +
		fixedBytes +
		req.statics.length * NG_STATIC_STRIDE;

	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	const R = req.rules;
	const flags = (req.viaInPad ? NG_FLAG.viaInPad : 0) | (req.debug ? NG_FLAG.debug : 0);
	dv.setUint32(0, NG_ABI_MAGIC, true);
	dv.setUint32(4, NG_ABI_VERSION, true);
	dv.setUint32(8, flags, true);
	dv.setUint32(12, Math.max(0, Math.round(req.layerCount)), true);
	dv.setUint32(16, toU32(req.maxIter ?? 50), true);
	dv.setUint32(20, toU32(req.maxExpand ?? 1_500_000), true);
	dv.setUint32(24, toU32(req.maxEscalate ?? 24), true);
	dv.setUint32(28, toU32(req.maxNodes ?? 1_200_000), true);
	dv.setUint32(32, req.pads.length, true);
	dv.setUint32(36, netNames.length, true);
	dv.setUint32(40, req.participants.length, true);
	dv.setUint32(44, req.fixed.length, true);
	dv.setUint32(48, req.statics.length, true);
	dv.setUint32(52, netPadRefCount, true);
	dv.setUint32(56, 0, true);
	dv.setUint32(60, 0, true);
	dv.setFloat64(64, req.cell, true);
	dv.setFloat64(72, req.viaCost ?? 150, true);
	dv.setFloat64(80, req.maxTotalExpand ?? 60_000_000, true);
	dv.setFloat64(88, req.fixedPenalty ?? 150, true);
	dv.setFloat64(96, req.maxCell ?? 6, true);
	const rulesArr = [
		R.trkTrk, R.trkPad, R.trkHoleExtra, R.trkVia, R.viaVia, R.viaViaSame,
		R.viaPad, R.viaPadSame, R.viaHoleExtra, R.staticTrkExtra, R.staticViaExtra, R.slack,
	];
	for (let k = 0; k < 12; k++) dv.setFloat64(104 + k * 8, rulesArr[k], true);
	dv.setUint32(200, 0, true);
	dv.setUint32(204, 0, true);

	let off = NG_REQ_HEADER;
	for (let i = 0; i < req.pads.length; i++) {
		const p = req.pads[i];
		const [kindCode, a, b, cos, sin] = shapeRows[i];
		dv.setFloat64(off + 0, p.x, true);
		dv.setFloat64(off + 8, p.y, true);
		dv.setFloat64(off + 16, p.extent, true);
		dv.setFloat64(off + 24, p.holeD, true);
		dv.setFloat64(off + 32, a, true);
		dv.setFloat64(off + 40, b, true);
		dv.setFloat64(off + 48, cos, true);
		dv.setFloat64(off + 56, sin, true);
		dv.setInt32(off + 64, idOf(p.net), true);
		dv.setUint32(off + 68, kindCode, true);
		dv.setUint32(off + 72, paddedMasks[i], true);
		dv.setUint32(off + 76, 0, true);
		off += NG_PAD_STRIDE;
	}
	for (let id = 0; id < netNames.length; id++) {
		dv.setUint32(off, netPadStart[id], true);
		dv.setUint32(off + 4, netPadLists[id].length, true);
		off += NG_NET_STRIDE;
	}
	for (const pads of netPadLists) {
		for (const pi of pads) { dv.setInt32(off, pi, true); off += 4; }
	}
	for (const name of req.participants) {
		dv.setInt32(off, idOf(name), true);
		dv.setUint32(off + 4, netByName.has(name) ? 1 : 0, true);
		off += NG_PART_STRIDE;
	}
	for (const f of req.fixed) {
		dv.setInt32(off, idOf(f.name), true);
		dv.setUint32(off + 4, f.segs.length, true);
		dv.setUint32(off + 8, f.vias.length, true);
		dv.setUint32(off + 12, (f.escalatable && netByName.has(f.name)) ? 1 : 0, true);
		dv.setUint32(off + 16, 0, true);
		dv.setUint32(off + 20, 0, true);
		off += NG_FIXED_HEADER;
		for (const s of f.segs) {
			dv.setInt32(off, s.layer, true);
			dv.setUint32(off + 4, 0, true);
			dv.setFloat64(off + 8, s.x1, true);
			dv.setFloat64(off + 16, s.y1, true);
			dv.setFloat64(off + 24, s.x2, true);
			dv.setFloat64(off + 32, s.y2, true);
			off += NG_FIXED_SEG_STRIDE;
		}
		for (const v of f.vias) {
			dv.setFloat64(off, v.x, true);
			dv.setFloat64(off + 8, v.y, true);
			off += NG_FIXED_VIA_STRIDE;
		}
	}
	for (const o of req.statics) {
		const isCapsule = o.kind === 'capsule';
		const x1 = o.x1 ?? o.x, y1 = o.y1 ?? o.y, x2 = o.x2 ?? o.x, y2 = o.y2 ?? o.y;
		dv.setFloat64(off + 0, o.x, true);
		dv.setFloat64(off + 8, o.y, true);
		dv.setFloat64(off + 16, o.r, true);
		dv.setFloat64(off + 24, x1, true);
		dv.setFloat64(off + 32, y1, true);
		dv.setFloat64(off + 40, x2, true);
		dv.setFloat64(off + 48, y2, true);
		const hasLayer = o.layer !== undefined;
		dv.setInt32(off + 56, hasLayer ? (o.layer as number) : 0, true);
		dv.setInt32(off + 60, o.net ? idOf(o.net) : -1, true);
		const f = (isCapsule ? NG_STATIC_FLAG.capsule : 0) |
			(o.board ? NG_STATIC_FLAG.board : 0) |
			(hasLayer ? NG_STATIC_FLAG.hasLayer : 0);
		dv.setUint32(off + 64, f, true);
		dv.setUint32(off + 68, 0, true);
		off += NG_STATIC_STRIDE;
	}
	total = off;
	return { bytes: new Uint8Array(buf, 0, total), netNames };
}

/** 解码 rb_ng_solve 的输出 blob；magic 不符/截断/非法返回 null（宿主回退） */
export function unpackNgResult(bytes: Uint8Array): NgWasmRawResult | null {
	if (bytes.byteLength < NG_RES_HEADER) return null;
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== NG_ABI_MAGIC) return null;
	if (dv.getUint32(4, true) !== NG_ABI_VERSION) return null;
	const ok = dv.getUint32(8, true) === 1;
	const reason = dv.getUint32(12, true);
	const iterations = dv.getUint32(16, true);
	const converged = dv.getUint32(20, true) === 1;
	const routedCount = dv.getUint32(24, true);
	const failedCount = dv.getUint32(28, true);
	const escalatedCount = dv.getUint32(32, true);
	const chainCount = dv.getUint32(36, true);
	const viaCount = dv.getUint32(40, true);
	const pointCount = dv.getUint32(44, true);
	const W = dv.getUint32(48, true);
	const H = dv.getUint32(52, true);
	const expansions = dv.getFloat64(64, true);
	const cell = dv.getFloat64(72, true);

	let off = NG_RES_HEADER;
	const routedBase = off;
	off += routedCount * NG_ROUTED_STRIDE;
	const chainBase = off;
	off += chainCount * NG_CHAIN_STRIDE;
	const pointBase = off;
	off += pointCount * NG_POINT_STRIDE;
	const viaBase = off;
	off += viaCount * NG_VIA_STRIDE;
	const failedBase = off;
	off += failedCount * 4;
	const escBase = off;
	off += escalatedCount * 4;
	if (off > bytes.byteLength) return null;

	const pointAt = (idx: number): NGPoint => {
		if (idx < 0 || idx >= pointCount) return { x: NaN, y: NaN };
		const o = pointBase + idx * NG_POINT_STRIDE;
		return { x: dv.getFloat64(o, true), y: dv.getFloat64(o + 8, true) };
	};
	const viaAt = (idx: number): NGPoint => {
		if (idx < 0 || idx >= viaCount) return { x: NaN, y: NaN };
		const o = viaBase + idx * NG_VIA_STRIDE;
		return { x: dv.getFloat64(o, true), y: dv.getFloat64(o + 8, true) };
	};

	const routed: NgWasmRawResult['routed'] = [];
	for (let i = 0; i < routedCount; i++) {
		const o = routedBase + i * NG_ROUTED_STRIDE;
		const netId = dv.getInt32(o, true);
		const chainStart = dv.getUint32(o + 4, true);
		const rcChainCount = dv.getUint32(o + 8, true);
		const viaStart = dv.getUint32(o + 12, true);
		const rcViaCount = dv.getUint32(o + 16, true);
		if (chainStart + rcChainCount > chainCount || viaStart + rcViaCount > viaCount) return null;
		const chains: NGChain[] = [];
		for (let c = 0; c < rcChainCount; c++) {
			const co = chainBase + (chainStart + c) * NG_CHAIN_STRIDE;
			const layer = dv.getInt32(co, true);
			const ptStart = dv.getUint32(co + 4, true);
			const pc = dv.getUint32(co + 8, true);
			if (ptStart + pc > pointCount) return null;
			const pts: NGPoint[] = [];
			for (let k = 0; k < pc; k++) pts.push(pointAt(ptStart + k));
			chains.push({ layer, pts });
		}
		const vias: NGPoint[] = [];
		for (let v = 0; v < rcViaCount; v++) vias.push(viaAt(viaStart + v));
		routed.push({ netId, chains, vias });
	}
	const failedNetIds: number[] = [];
	for (let i = 0; i < failedCount; i++) failedNetIds.push(dv.getInt32(failedBase + i * 4, true));
	const escalatedNetIds: number[] = [];
	for (let i = 0; i < escalatedCount; i++) escalatedNetIds.push(dv.getInt32(escBase + i * 4, true));

	return {
		ok, reason, iterations, converged, expansions, cell, W, H,
		routed, failedNetIds, escalatedNetIds,
	};
}

/**
 * 把原始结果映射回 NGResult（名字由 netNames 还原）。未知 reason 码返回 null。
 */
export function mapNgResult(raw: NgWasmRawResult, netNames: string[]): NGResult | null {
	const nameOf = (id: number): string => {
		if (id < 0 || id >= netNames.length) return '';
		return netNames[id];
	};
	let reason: string | undefined;
	if (!raw.ok) {
		if (raw.reason === NG_REASON.emptyBbox) reason = 'empty bbox';
		else if (raw.reason === NG_REASON.gridTooLarge) reason = `grid too large ${raw.W}x${raw.H}@${raw.cell}mil`;
		else return null;
	}
	const routed: NGNetResult[] = raw.routed.map(r => ({
		name: nameOf(r.netId),
		chains: r.chains,
		vias: r.vias,
	}));
	const res: NGResult = {
		ok: raw.ok,
		routed,
		failed: raw.failedNetIds.map(nameOf),
		escalated: raw.escalatedNetIds.map(nameOf),
		iterations: raw.iterations,
		converged: raw.converged,
		expansions: raw.expansions,
	};
	if (reason !== undefined) res.reason = reason;
	return res;
}

/**
 * ── 全局协商网格接口类型（原 negotiated-grid.ts）──
 */
export interface NGPoint { x: number; y: number }

/**
 * 可序列化的焊盘铜皮形状描述（与 `padShapeDistance` 同口径，供 WASM 求解器使用）。
 *
 * 尺寸已按 `padShapeDistance` 的解析规则归一化：
 *  - SLOT 孔焊盘 → `RECT`（w=2*hx, h=2*hy, rot=holeRotation，见 slotCoverHalfExtents）；
 *  - POLYGON → `RECT`（polygonToRect 归一后的 w/h/主轴角）；
 *  - ELLIPSE 已做单位归一化（第一维毫米陷阱，见 normalizeEllipseUnits）；
 *  - 尺寸非正（`!(w>0) || !(h>0)`）→ `NONE`（点到焊盘距离退化为到中心欧氏距离）。
 * `ROUNDRECT` 与 `OVAL` 同走胶囊距离（与 padShapeDistance 一致）。
 */
export interface NGPadShape {
	kind: 'RECT' | 'OVAL' | 'ROUNDRECT' | 'ELLIPSE' | 'NONE';
	/** 全宽（0 表示 NONE） */
	w: number;
	/** 全高（0 表示 NONE） */
	h: number;
	/** 旋转角（弧度；已含 POLYGON 主轴角 / SLOT 的 holeRotation） */
	rot: number;
}

export interface NGPad {
	x: number;
	y: number;
	net: string;
	/** 铜皮所在层（SMD 单层，TH/多层 = [1,2]） */
	layers: number[];
	/** 铜皮（含钻孔）外接半径上界 */
	extent: number;
	/** 钻孔直径（0 = 无孔） */
	holeD: number;
	/** 点 → 焊盘铜皮的有符号距离（内部为负） */
	dist: (x: number, y: number) => number;
	/**
	 * 可选：可序列化形状描述。WASM 求解器只接受带 shape 的请求；
	 * 缺省时包装层返回 null（宿主判无解），避免用闭包近似静默改变语义。
	 */
	shape?: NGPadShape;
}

export interface NGStatic {
	kind: 'circle' | 'capsule';
	x: number;
	y: number;
	/** 障碍半径（已含线宽一半 + 间距，与引擎障碍同口径） */
	r: number;
	x1?: number; y1?: number; x2?: number; y2?: number;
	/** undefined = 全层 */
	layer?: number;
	net?: string;
	/** 板框：用于连通域判定（板外节点全部封死） */
	board?: boolean;
}

export interface NGSeg { layer: number; x1: number; y1: number; x2: number; y2: number }

export interface NGFixed {
	name: string;
	segs: NGSeg[];
	vias: NGPoint[];
	/** false：不可升级（不在网络表里的网），按静态硬障碍处理 */
	escalatable: boolean;
}

/**
 * 净距规则（中心距 / 中心到铜皮距离，mil）。「阻挡」= 距离 < 规则值 + slack。
 */
export interface NGRules {
	/** 异网走线中心线 ↔ 走线中心线 */
	trkTrk: number;
	/** 走线中心线 ↔ 异网焊盘铜皮 */
	trkPad: number;
	/** 走线中心线 ↔ 异网钻孔中心：holeD/2 + trkHoleExtra */
	trkHoleExtra: number;
	/** 走线中心线 ↔ 异网过孔中心（两方向取大） */
	trkVia: number;
	/** 异网过孔中心距 */
	viaVia: number;
	/** 同网过孔中心距（孔壁间距） */
	viaViaSame: number;
	/** 过孔中心 ↔ 异网焊盘铜皮 */
	viaPad: number;
	/** 过孔中心 ↔ 同网焊盘铜皮（via-in-pad 关闭时） */
	viaPadSame: number;
	/** 过孔中心 ↔ 异网钻孔中心：holeD/2 + viaHoleExtra */
	viaHoleExtra: number;
	/** 走线中心 ↔ 静态障碍：r + staticTrkExtra */
	staticTrkExtra: number;
	/** 过孔中心 ↔ 静态障碍：r + staticViaExtra */
	staticViaExtra: number;
	/** 网格弦垂余量 */
	slack: number;
}

export interface NGRequest {
	cell: number;
	layerCount: number;
	pads: NGPad[];
	/** 全部网络（pads = NGRequest.pads 下标） */
	nets: Array<{ name: string; pads: number[] }>;
	/** 初始参与者（网名） */
	participants: string[];
	fixed: NGFixed[];
	statics: NGStatic[];
	rules: NGRules;
	viaInPad: boolean;
	/** 过孔等效代价（mil），默认 150 */
	viaCost?: number;
	/** 协商轮数上限，默认 50 */
	maxIter?: number;
	/** 单次 A* 弹出上限，默认 1.5M */
	maxExpand?: number;
	/** 全阶段弹出总上限，默认 60M */
	maxTotalExpand?: number;
	/** 穿越固定网禁区的单格罚分（mil），默认 150 */
	fixedPenalty?: number;
	/** 最多升级多少个固定网，默认 24 */
	maxEscalate?: number;
	/** 每层节点上限，默认 1.2M：超出时格距按 0.5mil 递增直到 maxCell，仍超出则放弃 */
	maxNodes?: number;
	/** 自适应格距上限（mil），默认 6 */
	maxCell?: number;
	isCancelled?: () => boolean;
	log?: (msg: string) => void;
	/** 诊断输出（残余冲突点） */
	debug?: boolean;
}

export interface NGChain { layer: number; pts: NGPoint[] }

export interface NGNetResult {
	name: string;
	/** 已排序的同层折线链（相邻链尽量不相接，见 WASM 内核 order_chains） */
	chains: NGChain[];
	vias: NGPoint[];
}

export interface NGResult {
	ok: boolean;
	reason?: string;
	routed: NGNetResult[];
	failed: string[];
	/** 被升级且交出了新几何的固定网（调用方撕掉原铜皮）。升级后又失败/被剔的网
	 * 已退回固定网（原铜皮重新占位、其它结果都与它无冲突），不在此列也不在 failed 里 */
	escalated: string[];
	iterations: number;
	converged: boolean;
	expansions: number;
}
