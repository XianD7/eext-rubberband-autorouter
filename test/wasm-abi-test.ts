/**
 * WASM ABI blob 编解码测试
 *
 * ABI 契约见 docs/WASM-SOLVER-ABI.md。编解码是纯函数（无 EDA / 无 WASM 依赖），
 * 可完全离线测试。
 */
import {
	WASM_ABI_MAGIC, WASM_ABI_VERSION,
	WASM_REQ_HEADER_BYTES, WASM_RESULT_HEADER_BYTES,
	WASM_ENDPOINT_STRIDE, WASM_CIRCLE_STRIDE, WASM_PRIM_STRIDE,
	packSolveRequest, unpackSolveResult,
	SolveRequest,
} from '../src/router/wasm-abi';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) { console.log(`  ok  ${name}`); }
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

// ── 1. 请求打包：头部字段与端点/圆区偏移 ───────────────────────
const req: SolveRequest = {
	src: [{ x: 1, y: 2, cost: 0 }, { x: 3, y: 4, cost: 10 }],
	dst: [{ x: 5, y: 6, cost: 0 }],
	circles: [
		{ x: 100, y: 200, r: 30, bulge: 0, flags: 0, groupId: 0xFFFFFFFF, netId: 0, layer: -1 },
		{ x: 300, y: 400, r: 40, bulge: 1.5, flags: 0b0101, groupId: 7, netId: 3, layer: 2 },
	],
	reach: 800,
	budgetMs: 3000,
	allowInnerTangent: false,
};
const buf = packSolveRequest(req);
const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
check('magic', dv.getUint32(0, true) === WASM_ABI_MAGIC, `got ${dv.getUint32(0, true)}`);
check('version', dv.getUint32(4, true) === WASM_ABI_VERSION);
check('srcCount', dv.getUint32(8, true) === 2);
check('dstCount', dv.getUint32(12, true) === 1);
check('circleCount', dv.getUint32(16, true) === 2);
check('flags bit0 = allowInnerTangent', dv.getUint32(20, true) === 0);
check('reach', dv.getFloat64(24, true) === 800);
check('budgetMs', dv.getFloat64(32, true) === 3000);

const srcOff = WASM_REQ_HEADER_BYTES;
check('src[0].x', dv.getFloat64(srcOff + 0, true) === 1);
check('src[0].y', dv.getFloat64(srcOff + 8, true) === 2);
check('src[0].cost', dv.getFloat64(srcOff + 16, true) === 0);
check('src[1].x', dv.getFloat64(srcOff + 24, true) === 3);
const dstOff = srcOff + 2 * WASM_ENDPOINT_STRIDE;
check('dst[0].x', dv.getFloat64(dstOff, true) === 5);
check('dst[0].cost', dv.getFloat64(dstOff + 16, true) === 0);
const circOff = dstOff + 1 * WASM_ENDPOINT_STRIDE;
check('circle[0].x', dv.getFloat64(circOff, true) === 100);
check('circle[0].y', dv.getFloat64(circOff + 8, true) === 200);
check('circle[0].r', dv.getFloat64(circOff + 16, true) === 30);
check('circle[0].bulge', dv.getFloat64(circOff + 24, true) === 0);
check('circle[0].groupId = 无组', dv.getUint32(circOff + 36, true) === 0xFFFFFFFF);
check('circle[1].bulge', dv.getFloat64(circOff + WASM_CIRCLE_STRIDE + 24, true) === 1.5);
check('circle[1].flags', dv.getUint32(circOff + WASM_CIRCLE_STRIDE + 32, true) === 0b0101);
check('circle[1].groupId', dv.getUint32(circOff + WASM_CIRCLE_STRIDE + 36, true) === 7);
check('circle[0].netId = 0', dv.getUint32(circOff + 40, true) === 0);
check('circle[0].layer = -1', dv.getInt32(circOff + 44, true) === -1);
check('circle[1].netId', dv.getUint32(circOff + WASM_CIRCLE_STRIDE + 40, true) === 3);
check('circle[1].layer', dv.getInt32(circOff + WASM_CIRCLE_STRIDE + 44, true) === 2);
check('总长度', buf.byteLength === circOff + 2 * WASM_CIRCLE_STRIDE,
	`got ${buf.byteLength} want ${circOff + 2 * WASM_CIRCLE_STRIDE}`);

// allowInnerTangent 置位
check('flags 打包 allowInnerTangent',
	(new DataView(packSolveRequest({ ...req, allowInnerTangent: true }).buffer)).getUint32(20, true) === 1);

// ── 2. 结果解包：arc 图元 ─────────────────────────────────────
const out = new ArrayBuffer(WASM_RESULT_HEADER_BYTES + 1 * WASM_PRIM_STRIDE);
const odv = new DataView(out);
odv.setUint32(0, WASM_ABI_MAGIC, true);
odv.setUint32(4, 1, true);                        // status = 有解
odv.setInt32(8, 1, true);                         // srcIndex
odv.setInt32(12, 0, true);                        // dstIndex
odv.setUint32(16, 1, true);                       // primCount
odv.setFloat64(20, 123.5, true);                  // totalLength
const pOff = WASM_RESULT_HEADER_BYTES;
odv.setUint32(pOff, 1, true);                     // kind = arc
odv.setFloat64(pOff + 8, 100.5, true);            // cx
odv.setFloat64(pOff + 16, 200.5, true);           // cy
odv.setFloat64(pOff + 24, 30.25, true);           // r
odv.setFloat64(pOff + 32, 0.5, true);             // startAngle
odv.setFloat64(pOff + 40, 1.25, true);            // sweep
const res = unpackSolveResult(new Uint8Array(out));
check('status', res.ok);
check('srcIndex', res.srcIndex === 1);
check('dstIndex', res.dstIndex === 0);
check('totalLength', res.totalLength === 123.5);
check('prim 数', res.prims.length === 1);
check('prim 是 arc', res.prims[0].kind === 'arc');
if (res.prims[0].kind === 'arc') {
	check('arc.cx', res.prims[0].cx === 100.5);
	check('arc.cy', res.prims[0].cy === 200.5);
	check('arc.r', res.prims[0].r === 30.25);
	check('arc.startAngle', res.prims[0].startAngle === 0.5);
	check('arc.sweep', res.prims[0].sweep === 1.25);
}

// ── 3. 结果解包：line 图元 ────────────────────────────────────
const out2 = new ArrayBuffer(WASM_RESULT_HEADER_BYTES + 1 * WASM_PRIM_STRIDE);
const o2 = new DataView(out2);
o2.setUint32(0, WASM_ABI_MAGIC, true);
o2.setUint32(4, 1, true);
o2.setUint32(16, 1, true);
const lOff = WASM_RESULT_HEADER_BYTES;
o2.setUint32(lOff, 0, true);                      // kind = line
o2.setFloat64(lOff + 8, 1, true);
o2.setFloat64(lOff + 16, 2, true);
o2.setFloat64(lOff + 24, 3, true);
o2.setFloat64(lOff + 32, 4, true);
const res2 = unpackSolveResult(new Uint8Array(out2));
check('line prim', res2.prims.length === 1 && res2.prims[0].kind === 'line');
if (res2.prims[0].kind === 'line') {
	check('line.x1', res2.prims[0].x1 === 1);
	check('line.y1', res2.prims[0].y1 === 2);
	check('line.x2', res2.prims[0].x2 === 3);
	check('line.y2', res2.prims[0].y2 === 4);
}

// ── 4. 异常输入：全部应返回 ok=false 且不抛 ───────────────────
const out3 = new ArrayBuffer(WASM_RESULT_HEADER_BYTES);
const o3 = new DataView(out3);
o3.setUint32(0, WASM_ABI_MAGIC, true);
o3.setUint32(4, 0, true);                         // status = 无解
const res3 = unpackSolveResult(new Uint8Array(out3));
check('无解 status', res3.ok === false && res3.prims.length === 0);

const bad = new Uint8Array(out3);
bad[0] = 0xFF;
check('坏 magic 不抛且视为无解', unpackSolveResult(bad).ok === false);

check('空 buffer 不抛', unpackSolveResult(new Uint8Array(0)).ok === false);
check('截断 buffer 不抛', unpackSolveResult(new Uint8Array(10)).ok === false);

// 声明了 primCount 但数据不足 → 不可信
const trunc = new ArrayBuffer(WASM_RESULT_HEADER_BYTES + 8);
const tv = new DataView(trunc);
tv.setUint32(0, WASM_ABI_MAGIC, true);
tv.setUint32(4, 1, true);
tv.setUint32(16, 5, true);                        // 声称 5 个图元
check('primCount 超出数据长度 → 视为无解', unpackSolveResult(new Uint8Array(trunc)).ok === false);

// 未知图元类型 → 视为无解
const badKind = new ArrayBuffer(WASM_RESULT_HEADER_BYTES + WASM_PRIM_STRIDE);
const bk = new DataView(badKind);
bk.setUint32(0, WASM_ABI_MAGIC, true);
bk.setUint32(4, 1, true);
bk.setUint32(16, 1, true);
bk.setUint32(WASM_RESULT_HEADER_BYTES, 99, true); // 未知 kind
check('未知图元类型 → 视为无解', unpackSolveResult(new Uint8Array(badKind)).ok === false);

if (failures) { console.error(`\nwasm-abi-test: ${failures} 个断言失败`); process.exit(1); }
console.log('\nwasm-abi-test: 全部通过');
