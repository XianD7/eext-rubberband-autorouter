/**
 * 拉紧内核 WASM ABI（rb_tw_*）的二进制编解码（纯函数，无 EDA / 无 WASM 依赖）
 *
 * 与 `wasm/src/solver/tighten_api.mbt` 的布局逐字节对应；改动任一侧必须同步另一侧。
 * 复用 rb_solve 的 in_buf/out_buf，但用独立 magic/版本（RWT2 / 1）。
 */
import type { Shape, BBox, FixedPt } from './tighten-core';

/** blob magic：'RWT2' 小端 */
export const TW_ABI_MAGIC = 0x32545752;
export const TW_ABI_VERSION = 1;

export const TW_WORLD_HEADER = 16;
export const TW_ITEM_HEADER = 96;
export const TW_PRIM_STRIDE = 64;
export const TW_SLACK_STRIDE = 16;
export const TW_VALIDATE_HEADER = 40;
export const TW_CHAIN_HEADER = 48;
export const TW_CHAIN_RESULT_HEADER = 24;

/** 世界条目 kind 编码（与 MoonBit WorldItem.kind 一致） */
export const TW_KIND = { track: 0, pad: 1, via: 2, hole: 3, static: 4 } as const;

export interface TwWorldItem {
	shape: Shape;
	groupId: number;
	netId: number;
	/** -1 = 全层 */
	layer: number;
	kind: number;
	R0: number;
}

export interface TwSlackEntry { groupId: number; slack: number }

export interface TwPrimLike {
	kind: 'line' | 'arc';
	x1?: number; y1?: number; x2?: number; y2?: number;
	cx?: number; cy?: number; r?: number; startAngle?: number; sweep?: number;
}

/**
 * 把一个形状写进 dv[off..]；返回写完后的偏移。
 * 形状块 96 字节固定头（类型在 +0、polyCount 在 +20、8 个 double 从 +32 开始），
 * 多边形顶点紧随其后。
 */
export function writeTwShape(dv: DataView, off: number, sh: Shape): number {
	const type = sh.t === 'disc' ? 0 : sh.t === 'seg' ? 1 : sh.t === 'arc' ? 2 : sh.t === 'box' ? 3 : 4;
	const vals = new Array<number>(8).fill(0);
	if (sh.t === 'disc') { vals[0] = sh.x; vals[1] = sh.y; vals[2] = sh.rho; }
	else if (sh.t === 'seg') { vals[0] = sh.x1; vals[1] = sh.y1; vals[2] = sh.x2; vals[3] = sh.y2; vals[4] = sh.rho; }
	else if (sh.t === 'arc') { vals[0] = sh.cx; vals[1] = sh.cy; vals[2] = sh.r; vals[3] = sh.a0; vals[4] = sh.sw; vals[5] = sh.rho; }
	else if (sh.t === 'box') { vals[0] = sh.x; vals[1] = sh.y; vals[2] = sh.hx; vals[3] = sh.hy; vals[4] = sh.c; vals[5] = sh.s; }
	const pc = sh.t === 'poly' ? sh.pts.length : 0;
	dv.setUint32(off, type, true);
	dv.setUint32(off + 20, pc, true);
	for (let i = 0; i < 8; i++) dv.setFloat64(off + 32 + i * 8, vals[i], true);
	let next = off + TW_ITEM_HEADER;
	if (sh.t === 'poly') for (const p of sh.pts) { dv.setFloat64(next, p.x, true); dv.setFloat64(next + 8, p.y, true); next += 16; }
	return next;
}

export function packTwWorld(items: TwWorldItem[]): Uint8Array {
	let total = TW_WORLD_HEADER;
	for (const it of items) total += TW_ITEM_HEADER + (it.shape.t === 'poly' ? it.shape.pts.length * 16 : 0);
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, TW_ABI_MAGIC, true);
	dv.setUint32(4, TW_ABI_VERSION, true);
	dv.setUint32(8, items.length, true);
	let off = TW_WORLD_HEADER;
	for (const it of items) {
		const next = writeTwShape(dv, off, it.shape);
		dv.setUint32(off + 4, it.groupId, true);
		dv.setInt32(off + 8, it.netId, true);
		dv.setInt32(off + 12, it.layer, true);
		dv.setUint32(off + 16, it.kind, true);
		dv.setFloat64(off + 24, it.R0, true);
		off = next;
	}
	return new Uint8Array(buf);
}

export function writeTwPrim(dv: DataView, off: number, p: TwPrimLike): void {
	if (p.kind === 'line') {
		dv.setUint32(off, 0, true);
		dv.setFloat64(off + 8, p.x1 ?? 0, true);
		dv.setFloat64(off + 16, p.y1 ?? 0, true);
		dv.setFloat64(off + 24, p.x2 ?? 0, true);
		dv.setFloat64(off + 32, p.y2 ?? 0, true);
	} else {
		dv.setUint32(off, 1, true);
		dv.setFloat64(off + 8, p.cx ?? 0, true);
		dv.setFloat64(off + 16, p.cy ?? 0, true);
		dv.setFloat64(off + 24, p.r ?? 0, true);
		dv.setFloat64(off + 32, p.startAngle ?? 0, true);
		dv.setFloat64(off + 40, p.sweep ?? 0, true);
	}
}

export function readTwPrim(dv: DataView, off: number): TwPrimLike {
	if (dv.getUint32(off, true) === 0) {
		return {
			kind: 'line',
			x1: dv.getFloat64(off + 8, true), y1: dv.getFloat64(off + 16, true),
			x2: dv.getFloat64(off + 24, true), y2: dv.getFloat64(off + 32, true),
		};
	}
	return {
		kind: 'arc',
		cx: dv.getFloat64(off + 8, true), cy: dv.getFloat64(off + 16, true),
		r: dv.getFloat64(off + 24, true), startAngle: dv.getFloat64(off + 32, true),
		sweep: dv.getFloat64(off + 40, true),
	};
}

export interface TwValidateReq {
	netId: number;
	layer: number;
	width: number;
	selfGroup: number;
	early?: boolean;
	slack: TwSlackEntry[];
	prims: TwPrimLike[];
}

export function packTwValidate(req: TwValidateReq): Uint8Array {
	const total = TW_VALIDATE_HEADER + req.slack.length * TW_SLACK_STRIDE + 4 + req.prims.length * TW_PRIM_STRIDE;
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, TW_ABI_MAGIC, true);
	dv.setUint32(4, TW_ABI_VERSION, true);
	dv.setInt32(8, req.netId, true);
	dv.setInt32(12, req.layer, true);
	dv.setFloat64(16, req.width, true);
	dv.setUint32(24, req.selfGroup, true);
	dv.setUint32(28, req.early ? 1 : 0, true);
	dv.setUint32(32, req.slack.length, true);
	let off = TW_VALIDATE_HEADER;
	for (const s of req.slack) {
		dv.setUint32(off, s.groupId, true);
		dv.setFloat64(off + 8, s.slack, true);
		off += TW_SLACK_STRIDE;
	}
	dv.setUint32(off, req.prims.length, true);
	off += 4;
	for (const p of req.prims) { writeTwPrim(dv, off, p); off += TW_PRIM_STRIDE; }
	return new Uint8Array(buf);
}

export function unpackTwValidate(bytes: Uint8Array): { ok: boolean; bad: number[] } {
	if (bytes.byteLength < 16) return { ok: false, bad: [] };
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== TW_ABI_MAGIC) return { ok: false, bad: [] };
	const ok = dv.getUint32(8, true) === 1;
	const count = dv.getUint32(12, true);
	const bad: number[] = [];
	for (let i = 0; i < count && 16 + (i + 1) * 4 <= bytes.byteLength; i++) bad.push(dv.getUint32(16 + i * 4, true));
	return { ok, bad };
}

export interface TwChainReq {
	netId: number;
	layer: number;
	width: number;
	selfGroup: number;
	doTaut: boolean;
	candidate?: boolean;
	slack: TwSlackEntry[];
	fixed: FixedPt[];
	prims: TwPrimLike[];
	/** 该 run 的原始几何（WASM 侧 origSlack 按快照现算；缺省则等价于原几何始终合规） */
	orig?: TwPrimLike[];
	/** 同一 run 跨调用共享 origSlack 缓存（缺省 -1 = 不缓存） */
	cacheKey?: number;
}

export function packTwChain(req: TwChainReq): Uint8Array {
	const origCount = req.orig ? req.orig.length : 0;
	let total = TW_CHAIN_HEADER + req.slack.length * TW_SLACK_STRIDE + req.fixed.length * 24 + req.prims.length * TW_PRIM_STRIDE + 8 + origCount * TW_PRIM_STRIDE;
	for (const f of req.fixed) {
		if (f.anchor) total += TW_ITEM_HEADER + (f.anchor.t === 'poly' ? f.anchor.pts.length * 16 : 0);
	}
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, TW_ABI_MAGIC, true);
	dv.setUint32(4, TW_ABI_VERSION, true);
	dv.setInt32(8, req.netId, true);
	dv.setInt32(12, req.layer, true);
	dv.setFloat64(16, req.width, true);
	dv.setUint32(24, req.selfGroup, true);
	dv.setUint32(28, req.doTaut ? 1 : 0, true);
	dv.setUint32(32, req.candidate ? 1 : 0, true);
	dv.setUint32(36, req.slack.length, true);
	dv.setUint32(40, req.fixed.length, true);
	dv.setUint32(44, req.prims.length, true);
	let off = TW_CHAIN_HEADER;
	for (const s of req.slack) {
		dv.setUint32(off, s.groupId, true);
		dv.setFloat64(off + 8, s.slack, true);
		off += TW_SLACK_STRIDE;
	}
	for (const f of req.fixed) {
		dv.setFloat64(off, f.x, true);
		dv.setFloat64(off + 8, f.y, true);
		dv.setUint32(off + 16, f.kind === 'end' ? 0 : f.kind === 'junction' ? 1 : 2, true);
		dv.setUint32(off + 20, f.anchor ? 1 : 0, true);
		off += 24;
		if (f.anchor) off = writeTwShape(dv, off, f.anchor);
	}
	for (const p of req.prims) { writeTwPrim(dv, off, p); off += TW_PRIM_STRIDE; }
	dv.setUint32(off, origCount, true);
	off += 4;
	if (req.orig) for (const p of req.orig) { writeTwPrim(dv, off, p); off += TW_PRIM_STRIDE; }
	dv.setInt32(off, req.cacheKey ?? -1, true);
	off += 4;
	return new Uint8Array(buf);
}

export interface TwChainResult {
	ok: boolean;
	taut: boolean;
	prims: TwPrimLike[];
}

export function unpackTwChain(bytes: Uint8Array): TwChainResult {
	if (bytes.byteLength < TW_CHAIN_RESULT_HEADER) return { ok: false, taut: false, prims: [] };
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== TW_ABI_MAGIC) return { ok: false, taut: false, prims: [] };
	const ok = dv.getUint32(8, true) === 1;
	const taut = dv.getUint32(12, true) === 1;
	const count = dv.getUint32(16, true);
	const prims: TwPrimLike[] = [];
	for (let i = 0; i < count && TW_CHAIN_RESULT_HEADER + (i + 1) * TW_PRIM_STRIDE <= bytes.byteLength; i++) {
		prims.push(readTwPrim(dv, TW_CHAIN_RESULT_HEADER + i * TW_PRIM_STRIDE));
	}
	return { ok, taut, prims };
}

export type { Shape, BBox, FixedPt };

export interface TwGroupReplaceReq {
	groupId: number;
	items: TwWorldItem[];
}

/** 替换世界某一组的当前条目（orig 快照不动） */
export function packTwGroupReplace(req: TwGroupReplaceReq): Uint8Array {
	let total = 24;
	for (const it of req.items) total += TW_ITEM_HEADER + (it.shape.t === 'poly' ? it.shape.pts.length * 16 : 0);
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, TW_ABI_MAGIC, true);
	dv.setUint32(4, TW_ABI_VERSION, true);
	dv.setUint32(8, req.groupId, true);
	dv.setUint32(16, req.items.length, true);
	let off = 24;
	for (const it of req.items) {
		const next = writeTwShape(dv, off, it.shape);
		dv.setUint32(off + 4, req.groupId, true);
		dv.setInt32(off + 8, it.netId, true);
		dv.setInt32(off + 12, it.layer, true);
		dv.setUint32(off + 16, it.kind, true);
		dv.setFloat64(off + 24, it.R0, true);
		off = next;
	}
	return new Uint8Array(buf);
}
