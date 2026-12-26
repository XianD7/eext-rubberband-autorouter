/**
 * TS ↔ WASM 求解器对拍
 *
 * 依赖真实产物 wasm/rb-solver.wasm（由 MoonBit 侧按 docs/WASM-SOLVER-ABI.md 编译）。
 * 该文件不存在时整体跳过（不是失败）—— 引擎本体是跨语言交付物，不在 TS 仓库内。
 *
 * 对拍口径：同一批输入，TS 的 routeBetweenEndpoints 与 WASM 的结果逐图元比对
 * （坐标容差 1e-6 mil）。注意注入点在 solveMulti 内部：上游（管道/走廊裁剪）
 * 与下游（净距复验）两条路径完全共用，所以这里比的就是「切点图 + Dijkstra +
 * 渲染」这一层的输出。
 */
import * as fs from 'fs';
import * as path from 'path';
import { routeBetweenEndpoints } from '../src/router/visibility-router';
import { setPathSolver } from '../src/router/path-solver';
import { instantiateWasmSolver } from '../src/router/wasm-solver';
import { RBObstacle } from '../src/router/rubberband-engine';

const ROOT = path.resolve(typeof __dirname === 'string' ? __dirname : path.join(process.cwd(), 'test'), '..');
const WASM_PATH = path.join(ROOT, 'wasm', 'rb-solver.wasm');
const TOL = 1e-6;

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

function close(a: number, b: number): boolean { return Math.abs(a - b) <= TOL; }

function primsEqual(a: any[], b: any[]): boolean {
	if (a.length !== b.length) return false;
	for (let i = 0; i < a.length; i++) {
		const p = a[i], q = b[i];
		if (p.kind !== q.kind) return false;
		if (p.kind === 'line') {
			if (!close(p.x1, q.x1) || !close(p.y1, q.y1) || !close(p.x2, q.x2) || !close(p.y2, q.y2)) return false;
		} else {
			if (!close(p.cx, q.cx) || !close(p.cy, q.cy) || !close(p.r, q.r)) return false;
			if (!close(p.startAngle, q.startAngle) || !close(p.sweep, q.sweep)) return false;
		}
	}
	return true;
}

/** 造几组有代表性的输入：直连、绕障、多端点候选 */
function makeCases(): Array<{ name: string; src: any[]; dst: any[]; obs: RBObstacle[] }> {
	const ring: RBObstacle[] = [];
	for (let i = 0; i < 24; i++) {
		const a = (i / 24) * Math.PI * 2;
		ring.push({ id: `r${i}`, kind: 'circle', x: 200 + Math.cos(a) * 60, y: 200 + Math.sin(a) * 60, r: 12 });
	}
	return [
		{ name: '空场直连', src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 100, y: 0, cost: 0 }], obs: [] },
		{
			name: '正前方单障碍',
			src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 200, y: 0, cost: 0 }],
			obs: [{ id: 'b1', kind: 'circle', x: 100, y: 0, r: 30 }],
		},
		{
			name: '圆环绕行',
			src: [{ x: 200, y: 40, cost: 0 }], dst: [{ x: 200, y: 360, cost: 0 }],
			obs: ring,
		},
		{
			name: '多源多目标',
			src: [{ x: 0, y: 0, cost: 0 }, { x: 0, y: 20, cost: 5 }],
			dst: [{ x: 200, y: 0, cost: 0 }, { x: 200, y: 20, cost: 5 }],
			obs: [{ id: 'b1', kind: 'circle', x: 100, y: 10, r: 25 }],
		},
		{
			name: '同网障碍应被跳过',
			src: [{ x: 0, y: 0, cost: 0 }], dst: [{ x: 200, y: 0, cost: 0 }],
			obs: [
				{ id: 'same', kind: 'circle', x: 100, y: 0, r: 30, net: 'N1' },
				{ id: 'other', kind: 'circle', x: 100, y: 60, r: 20, net: 'N2' },
			],
		},
	];
}

async function main(): Promise<void> {
	if (!fs.existsSync(WASM_PATH)) {
		console.log(`\n跳过：未找到 ${WASM_PATH}`);
		console.log('（用 MoonBit 按 docs/WASM-SOLVER-ABI.md 编译出 wasm/rb-solver.wasm 后重跑本测试）');
		return;
	}
	const bytes = new Uint8Array(fs.readFileSync(WASM_PATH));
	const solver = await instantiateWasmSolver(bytes);
	if (!solver) {
		console.error('\nrouting-wasm-parity-test: WASM 加载失败');
		process.exit(1);
	}
	const cases = makeCases();
	for (const c of cases) {
		// TS 实现
		setPathSolver(null);
		const tsRes = await routeBetweenEndpoints(c.src, c.dst, c.obs, 'N1', [150, 500], 3000);
		// WASM 实现
		setPathSolver(async (req) => solver.solve(req));
		const wasmRes = await routeBetweenEndpoints(c.src, c.dst, c.obs, 'N1', [150, 500], 3000);
		setPathSolver(null);
		check(`${c.name}: 有解性一致`, tsRes.ok === wasmRes.ok, `ts=${tsRes.ok} wasm=${wasmRes.ok}`);
		if (tsRes.ok && wasmRes.ok) {
			check(`${c.name}: 图元逐位一致`, primsEqual(tsRes.prims, wasmRes.prims),
				`ts=${tsRes.prims.length} wasm=${wasmRes.prims.length}`);
		}
	}
	if (failures) { console.error(`\nrouting-wasm-parity-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nrouting-wasm-parity-test: 全部通过');
}

void main();
