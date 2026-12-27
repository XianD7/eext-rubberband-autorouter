/**
 * 几何批处理 WASM ABI（rb_geo_*）编解码 —— 契约与 MoonBit `wasm/src/solver/geo_wasm_api.mbt` 对应
 *
 * 两个操作共用输入/输出缓冲：
 *  - padViolations：`rb_geo_pad_violations`，返回采样点焊盘违规计数
 *  - copperConnected：`rb_geo_copper_connected`，返回铜皮连通布尔值（1/0）
 *
 * blob 一律小端；布局改动必须同步 MoonBit 侧常量与 `geo_wasm_api.mbt` 头注释。
 */

/** blob magic：'GEO1' 小端 */
export const GEO_ABI_MAGIC = 0x314F4547;
export const GEO_ABI_VERSION = 1;
export const GEO_REQ_HEADER = 32;
export const GEO_PRIM_STRIDE = 48;
export const GEO_PAD_STRIDE = 64;
export const GEO_VIA_STRIDE = 24;
export const GEO_RES_HEADER = 16;

/** 图元：kind 0=line(a=x1,b=y1,c=x2,d=y2,e=0) / 1=arc(a=cx,b=cy,c=r,d=startAngle,e=sweep) */
export interface GeoPrimInput {
	kind: 0 | 1;
	layer: number;
	a: number;
	b: number;
	c: number;
	d: number;
	e: number;
}

/** 焊盘：a/b 为半尺寸；cosR/sinR 由宿主按归一化旋转角算好（与 padShapeDistance 同式） */
export interface GeoPadInput {
	x: number;
	y: number;
	holeD: number;
	a: number;
	b: number;
	cosR: number;
	sinR: number;
	/** 0 NONE / 1 RECT / 2 OVAL / 3 ROUNDRECT / 4 ELLIPSE */
	shapeKind: number;
	/** bit0 = 参与层 1，bit1 = 参与层 2（通孔两层都置位） */
	layerMask: number;
}

export interface GeoViaInput {
	x: number;
	y: number;
	/** 已按 TS `(dia || 24)` 归一化 */
	dia: number;
}

function writePrim(view: DataView, off: number, p: GeoPrimInput): void {
	view.setUint32(off, p.kind, true);
	view.setUint32(off + 4, p.layer >>> 0, true);
	view.setFloat64(off + 8, p.a, true);
	view.setFloat64(off + 16, p.b, true);
	view.setFloat64(off + 24, p.c, true);
	view.setFloat64(off + 32, p.d, true);
	view.setFloat64(off + 40, p.e, true);
}

function writePad(view: DataView, off: number, p: GeoPadInput): void {
	view.setFloat64(off, p.x, true);
	view.setFloat64(off + 8, p.y, true);
	view.setFloat64(off + 16, p.holeD, true);
	view.setFloat64(off + 24, p.a, true);
	view.setFloat64(off + 32, p.b, true);
	view.setFloat64(off + 40, p.cosR, true);
	view.setFloat64(off + 48, p.sinR, true);
	view.setUint32(off + 56, p.shapeKind >>> 0, true);
	view.setUint32(off + 60, p.layerMask >>> 0, true);
}

export function packGeoPadViolationsRequest(
	prims: GeoPrimInput[], pads: GeoPadInput[], halfW: number, trackToPad: number,
): Uint8Array {
	const bytes = new Uint8Array(GEO_REQ_HEADER + prims.length * GEO_PRIM_STRIDE + pads.length * GEO_PAD_STRIDE);
	const view = new DataView(bytes.buffer);
	view.setUint32(0, GEO_ABI_MAGIC, true);
	view.setUint32(4, GEO_ABI_VERSION, true);
	view.setUint32(8, prims.length, true);
	view.setUint32(12, pads.length, true);
	view.setFloat64(16, halfW, true);
	view.setFloat64(24, trackToPad, true);
	let off = GEO_REQ_HEADER;
	for (const p of prims) { writePrim(view, off, p); off += GEO_PRIM_STRIDE; }
	for (const p of pads) { writePad(view, off, p); off += GEO_PAD_STRIDE; }
	return bytes;
}

export function packGeoCopperConnectedRequest(
	prims: GeoPrimInput[], pads: GeoPadInput[], vias: GeoViaInput[], width: number,
): Uint8Array {
	const bytes = new Uint8Array(
		GEO_REQ_HEADER + prims.length * GEO_PRIM_STRIDE + vias.length * GEO_VIA_STRIDE + pads.length * GEO_PAD_STRIDE,
	);
	const view = new DataView(bytes.buffer);
	view.setUint32(0, GEO_ABI_MAGIC, true);
	view.setUint32(4, GEO_ABI_VERSION, true);
	view.setUint32(8, prims.length, true);
	view.setUint32(12, vias.length, true);
	view.setUint32(16, pads.length, true);
	view.setUint32(20, 0, true);
	view.setFloat64(24, width, true);
	let off = GEO_REQ_HEADER;
	for (const p of prims) { writePrim(view, off, p); off += GEO_PRIM_STRIDE; }
	for (const v of vias) {
		view.setFloat64(off, v.x, true);
		view.setFloat64(off + 8, v.y, true);
		view.setFloat64(off + 16, v.dia, true);
		off += GEO_VIA_STRIDE;
	}
	for (const p of pads) { writePad(view, off, p); off += GEO_PAD_STRIDE; }
	return bytes;
}

/** 解析输出头，返回 value；非法返回 null */
export function unpackGeoResult(raw: Uint8Array): number | null {
	if (raw.byteLength < GEO_RES_HEADER) return null;
	const view = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
	if (view.getUint32(0, true) !== GEO_ABI_MAGIC || view.getUint32(4, true) !== GEO_ABI_VERSION) return null;
	return view.getUint32(8, true);
}
