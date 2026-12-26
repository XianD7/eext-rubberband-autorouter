/**
 * WASM 求解器 ABI —— 二进制 blob 的编解码（纯函数，无 EDA / 无 WASM 依赖）
 *
 * 契约全文见 docs/WASM-SOLVER-ABI.md。本文件是契约的**可执行副本**：
 * 任何一方改了布局，这里与文档都要同步改。
 *
 * 单位 mil；Y 轴向上（EDA 画布坐标）；弧 startAngle 为 atan2 角，
 * sweep 正值 = 逆时针（与 rubberband-engine 的 RBArc 一致）。
 *
 * 内存模型：宿主把请求 blob 写进 WASM 的输入缓冲区（[rb_in_ptr, rb_in_ptr+rb_in_cap)），
 * 调用 rb_solve()，再从输出缓冲区读回结果 blob。两块缓冲区都由 WASM 侧持有，
 * 宿主只按指针读写，不分配、不释放。
 */

/** blob magic：'RBW1' 小端 */
export const WASM_ABI_MAGIC = 0x31425752;
/** ABI 版本；不匹配时宿主拒绝使用该模块（回退 TS 实现） */
export const WASM_ABI_VERSION = 1;

/** 请求头字节数（magic..budgetMs，含 8 字节对齐空洞） */
export const WASM_REQ_HEADER_BYTES = 40;
/** 结果头字节数（magic..totalLength） */
export const WASM_RESULT_HEADER_BYTES = 28;
/** 端点记录字节数（x, y, cost） */
export const WASM_ENDPOINT_STRIDE = 24;
/** 圆记录字节数（x,y,r,bulge + flags,groupId,pad0,pad1） */
export const WASM_CIRCLE_STRIDE = 48;
/** 图元记录字节数（kind,pad + a0..a7） */
export const WASM_PRIM_STRIDE = 64;

/** 圆 flags 位 */
export const CIRCLE_FLAG_BLOCKER_ONLY = 0b0001;
export const CIRCLE_FLAG_SOFT = 0b0010;
export const CIRCLE_FLAG_FORCE_BLOCK = 0b0100;
export const CIRCLE_FLAG_SKIP = 0b1000;

/** groupId：无组 */
export const CIRCLE_GROUP_NONE = 0xFFFFFFFF;

/** 请求头 flags 位 */
export const REQUEST_FLAG_ALLOW_INNER_TANGENT = 0b0001;

export interface SolveCircle {
	x: number;
	y: number;
	r: number;
	/** 弦→弧外凸补偿量：相切判定按 r - bulge */
	bulge: number;
	flags: number;
	groupId: number;
	/** 网络编号：同网络的圆同编号（≥1）；0 = 无网络。链容差判定用 */
	netId: number;
	/** 所在层（-1 = 阻挡所有层，如板框）。链容差判定用 */
	layer: number;
}

export interface SolveEndpoint {
	x: number;
	y: number;
	cost: number;
}

export interface SolveRequest {
	src: SolveEndpoint[];
	dst: SolveEndpoint[];
	circles: SolveCircle[];
	/** x 序扫描截断距离（默认 800） */
	reach: number;
	budgetMs: number;
	/** 允许内公切线（对应 TS 的 __RB_VR_INNER__） */
	allowInnerTangent: boolean;
}

export type SolvePrim =
	| { kind: 'line'; x1: number; y1: number; x2: number; y2: number }
	| { kind: 'arc'; cx: number; cy: number; r: number; startAngle: number; sweep: number };

export interface SolveResult {
	ok: boolean;
	srcIndex: number;
	dstIndex: number;
	totalLength: number;
	prims: SolvePrim[];
}

/** 打包一个求解请求为请求 blob */
export function packSolveRequest(req: SolveRequest): Uint8Array {
	const srcBytes = req.src.length * WASM_ENDPOINT_STRIDE;
	const dstBytes = req.dst.length * WASM_ENDPOINT_STRIDE;
	const circBytes = req.circles.length * WASM_CIRCLE_STRIDE;
	const total = WASM_REQ_HEADER_BYTES + srcBytes + dstBytes + circBytes;
	const buf = new ArrayBuffer(total);
	const dv = new DataView(buf);
	dv.setUint32(0, WASM_ABI_MAGIC, true);
	dv.setUint32(4, WASM_ABI_VERSION, true);
	dv.setUint32(8, req.src.length, true);
	dv.setUint32(12, req.dst.length, true);
	dv.setUint32(16, req.circles.length, true);
	dv.setUint32(20, req.allowInnerTangent ? REQUEST_FLAG_ALLOW_INNER_TANGENT : 0, true);
	dv.setFloat64(24, req.reach, true);
	dv.setFloat64(32, req.budgetMs, true);

	let off = WASM_REQ_HEADER_BYTES;
	for (const e of req.src) {
		dv.setFloat64(off, e.x, true);
		dv.setFloat64(off + 8, e.y, true);
		dv.setFloat64(off + 16, e.cost, true);
		off += WASM_ENDPOINT_STRIDE;
	}
	for (const e of req.dst) {
		dv.setFloat64(off, e.x, true);
		dv.setFloat64(off + 8, e.y, true);
		dv.setFloat64(off + 16, e.cost, true);
		off += WASM_ENDPOINT_STRIDE;
	}
	for (const c of req.circles) {
		dv.setFloat64(off, c.x, true);
		dv.setFloat64(off + 8, c.y, true);
		dv.setFloat64(off + 16, c.r, true);
		dv.setFloat64(off + 24, c.bulge, true);
		dv.setUint32(off + 32, c.flags, true);
		dv.setUint32(off + 36, c.groupId, true);
		dv.setUint32(off + 40, c.netId, true);
		dv.setInt32(off + 44, c.layer, true);
		off += WASM_CIRCLE_STRIDE;
	}
	return new Uint8Array(buf);
}

/**
 * 解包求解结果。
 *
 * magic 不匹配、数据截断、图元类型未知时返回 ok=false（调用方回退 TS 实现），
 * 绝不抛异常 —— WASM 侧数据异常不能中断布线。
 *
 * 注意：结果头**不含版本字段**（版本在加载时用 rb_abi_version() 握手校验），
 * 布局是 magic / status / srcIndex / dstIndex / primCount / totalLength。
 */
export function unpackSolveResult(bytes: Uint8Array): SolveResult {
	const fail: SolveResult = { ok: false, srcIndex: -1, dstIndex: -1, totalLength: 0, prims: [] };
	if (bytes.byteLength < WASM_RESULT_HEADER_BYTES) return fail;
	const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
	if (dv.getUint32(0, true) !== WASM_ABI_MAGIC) return fail;
	const status = dv.getUint32(4, true);
	const srcIndex = dv.getInt32(8, true);
	const dstIndex = dv.getInt32(12, true);
	const primCount = dv.getUint32(16, true);
	const totalLength = dv.getFloat64(20, true);
	if (status === 0) return { ok: false, srcIndex, dstIndex, totalLength, prims: [] };
	const need = WASM_RESULT_HEADER_BYTES + primCount * WASM_PRIM_STRIDE;
	if (bytes.byteLength < need) return fail;
	const prims: SolvePrim[] = [];
	for (let i = 0; i < primCount; i++) {
		const off = WASM_RESULT_HEADER_BYTES + i * WASM_PRIM_STRIDE;
		const kind = dv.getUint32(off, true);
		if (kind === 0) {
			prims.push({
				kind: 'line',
				x1: dv.getFloat64(off + 8, true),
				y1: dv.getFloat64(off + 16, true),
				x2: dv.getFloat64(off + 24, true),
				y2: dv.getFloat64(off + 32, true),
			});
		} else if (kind === 1) {
			prims.push({
				kind: 'arc',
				cx: dv.getFloat64(off + 8, true),
				cy: dv.getFloat64(off + 16, true),
				r: dv.getFloat64(off + 24, true),
				startAngle: dv.getFloat64(off + 32, true),
				sweep: dv.getFloat64(off + 40, true),
			});
		} else {
			return fail;   // 未知图元类型 → 视为不可信
		}
	}
	return { ok: true, srcIndex, dstIndex, totalLength, prims };
}
