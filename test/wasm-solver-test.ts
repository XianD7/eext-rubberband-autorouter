/**
 * WASM 求解器封装测试
 *
 * 用假模块（不依赖真实 .wasm 产物）验证：加载、握手、内存读写、结果解码、异常回退。
 */
import { createWasmSolver, instantiateWasmSolver } from '../src/router/wasm-solver';
import {
	WASM_ABI_MAGIC, WASM_ABI_VERSION,
	WASM_REQ_HEADER_BYTES, WASM_RESULT_HEADER_BYTES, WASM_PRIM_STRIDE,
} from '../src/router/wasm-abi';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

const IN_PTR = 1024;
const OUT_PTR = 512 * 1024;

/** 造一个假的 wasm 实例：内存 1MB 起，exports 行为可注入 */
function makeFakeInstance(opts: {
	abiVersion?: number;
	inCap?: number;
	outCap?: number;
	selfTest?: number;
	solve?: (inPtr: number, outPtr: number) => number;
} = {}): { instance: any; memory: WebAssembly.Memory; solveCalls: number } {
	const memory = new WebAssembly.Memory({ initial: 16 });   // 1MB
	const state = { solveCalls: 0 };
	const exports: any = {
		memory,
		rb_abi_version: () => opts.abiVersion ?? WASM_ABI_VERSION,
		rb_in_ptr: () => IN_PTR,
		rb_in_cap: () => opts.inCap ?? (2 * 1024 * 1024),
		rb_out_ptr: () => OUT_PTR,
		rb_out_cap: () => opts.outCap ?? (8 * 1024 * 1024),
		rb_solve: () => {
			state.solveCalls++;
			return opts.solve ? opts.solve(IN_PTR, OUT_PTR) : 0;
		},
	};
	if (opts.selfTest !== undefined) exports.rb_self_test = () => opts.selfTest;
	return { instance: { exports }, memory, get solveCalls() { return state.solveCalls; } } as any;
}

/** 往输出缓冲写一个「有解 + 一条直线」的结果 blob */
function writeLineResult(memory: WebAssembly.Memory, outPtr: number): number {
	const dv = new DataView(memory.buffer);
	dv.setUint32(outPtr + 0, WASM_ABI_MAGIC, true);
	dv.setUint32(outPtr + 4, 1, true);
	dv.setInt32(outPtr + 8, 0, true);
	dv.setInt32(outPtr + 12, 0, true);
	dv.setUint32(outPtr + 16, 1, true);
	dv.setFloat64(outPtr + 20, 42, true);
	const p = outPtr + WASM_RESULT_HEADER_BYTES;
	dv.setUint32(p, 0, true);                 // kind = line
	dv.setFloat64(p + 8, 1, true);
	dv.setFloat64(p + 16, 2, true);
	dv.setFloat64(p + 24, 3, true);
	dv.setFloat64(p + 32, 4, true);
	return WASM_RESULT_HEADER_BYTES + WASM_PRIM_STRIDE;
}

const REQ = {
	srcCands: [{ x: 1, y: 2, cost: 0 }],
	dstCands: [{ x: 3, y: 4, cost: 0 }],
	obstacles: [],
	net: 'N1',
	reach: 800,
	budgetMs: 1000,
	allowInnerTangent: false,
};

async function main(): Promise<void> {
	// ── 1. 正常路径：假模块返回一条直线 ──────────────────────
	{
		const fake = makeFakeInstance({
			solve: (inPtr, outPtr) => {
				// 顺便把请求头抄出来，稍后核对
				const dv = new DataView(fake.memory.buffer);
				(fake as any).seen = {
					srcCount: dv.getUint32(inPtr + 8, true),
					dstCount: dv.getUint32(inPtr + 12, true),
					circleCount: dv.getUint32(inPtr + 16, true),
					srcX: dv.getFloat64(inPtr + WASM_REQ_HEADER_BYTES, true),
				};
				return writeLineResult(fake.memory, outPtr);
			},
		});
		const solver = await createWasmSolver(fake.instance);
		check('加载成功', solver !== null);
		if (solver) {
			const res = await solver.solve(REQ);
			check('求解成功', res.ok);
			check('图元数 1', res.prims.length === 1);
			check('线段端点正确', res.prims[0].kind === 'line' && (res.prims[0] as any).x2 === 3);
			const seen = (fake as any).seen;
			check('srcCount 正确', seen && seen.srcCount === 1);
			check('dstCount 正确', seen && seen.dstCount === 1);
			check('circleCount 正确', seen && seen.circleCount === 0);
			check('src.x 写进了输入缓冲', seen && seen.srcX === 1);
			check('统计 calls=1', solver.stats().calls === 1);
		}
	}

	// ── 2. 圆被正确写进输入缓冲（count + 字段）──────────────
	{
		let seen: any = null;
		const fake = makeFakeInstance({
			solve: (inPtr) => {
				const dv = new DataView(fake.memory.buffer);
				const circOff = inPtr + WASM_REQ_HEADER_BYTES + 2 * 24;
				seen = {
					circleCount: dv.getUint32(inPtr + 16, true),
					x: dv.getFloat64(circOff, true),
					y: dv.getFloat64(circOff + 8, true),
					r: dv.getFloat64(circOff + 16, true),
					flags: dv.getUint32(circOff + 32, true),
					groupId: dv.getUint32(circOff + 36, true),
					netId: dv.getUint32(circOff + 40, true),
					layer: dv.getInt32(circOff + 44, true),
				};
				return 0;
			},
		});
		const solver = await createWasmSolver(fake.instance);
		if (solver) {
			await solver.solve({
				...REQ,
				obstacles: [
					{ id: 'o1', kind: 'circle', x: 50, y: 60, r: 7, net: 'N1', group: 'g1' },
					{ id: 'o2', kind: 'circle', x: 1, y: 2, r: 3, net: 'N2' },
				],
			});
			check('circleCount 正确', seen && seen.circleCount === 2);
			check('circle.x', seen && seen.x === 50);
			check('circle.y', seen && seen.y === 60);
			check('circle.r', seen && seen.r === 7);
			// 同网且非 forceBlock → skip 位
			check('同网圆标记 skip', seen && (seen.flags & 0b1000) !== 0, `flags=${seen && seen.flags}`);
			check('groupId 非无组', seen && seen.groupId !== 0xFFFFFFFF);
			check('同网圆 netId=1', seen && seen.netId === 1, `netId=${seen && seen.netId}`);
			check('无 layer 时 = -1', seen && seen.layer === -1, `layer=${seen && seen.layer}`);
		}
	}

	// ── 3. 无解 → ok=false ───────────────────────────────────
	{
		const fake = makeFakeInstance({ solve: () => 0 });
		const solver = await createWasmSolver(fake.instance);
		check('无解时加载成功', solver !== null);
		if (solver) {
			const res = await solver.solve(REQ);
			check('无解返回 ok=false', res.ok === false);
			check('统计 failures=1', solver.stats().failures === 1);
		}
	}

	// ── 4. 握手不通过 → 返回 null ────────────────────────────
	{
		check('缺导出时返回 null', (await createWasmSolver({ exports: { memory: new WebAssembly.Memory({ initial: 1 }) } })) === null);
		check('ABI 版本不符时返回 null', (await createWasmSolver(makeFakeInstance({ abiVersion: 999 }).instance)) === null);
		check('输入缓冲不足时返回 null', (await createWasmSolver(makeFakeInstance({ inCap: 1024 }).instance)) === null);
		check('输出缓冲不足时返回 null', (await createWasmSolver(makeFakeInstance({ outCap: 1024 }).instance)) === null);
		check('自检未通过时返回 null', (await createWasmSolver(makeFakeInstance({ selfTest: 0 }).instance)) === null);
	}

	// ── 5. 求解抛异常 → 被吞掉并返回 ok=false ────────────────
	{
		const fake = makeFakeInstance({
			solve: () => { throw new Error('boom'); },
		});
		const solver = await createWasmSolver(fake.instance);
		if (solver) {
			const res = await solver.solve(REQ);
			check('异常被吞且 ok=false', res.ok === false);
		}
	}

	// ── 6. 实例化字节失败 → 返回 null ─────────────────────────
	{
		const bad = new Uint8Array([0, 1, 2, 3]);
		check('非法字节实例化返回 null', (await instantiateWasmSolver(bad)) === null);
	}

	if (failures) { console.error(`\nwasm-solver-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nwasm-solver-test: 全部通过');
}

void main();
