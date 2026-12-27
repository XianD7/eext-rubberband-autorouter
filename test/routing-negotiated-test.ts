/**
 * 全局协商网格（negotiated-grid）引擎侧测试
 *
 * TS 协商算法已删除（内核固定 WASM rb_ng_*），本文件保留引擎提交复核与提交路径测试：
 * 静态障碍真实几何校验（长胶囊中段 / 圆弧）与部分布通网失败/取消时的残段放回。
 */
import { NGResult } from '../src/router/wasm-ngrid-abi';
import { PlanningEngine } from '../src/router/planning-engine';

let passed = 0;
let failed = 0;

function assert(condition: boolean, message: string): void {
	if (condition) {
		console.log(`  ✅ ${message}`);
		passed++;
	} else {
		console.error(`  ❌ ${message}`);
		failed++;
	}
}

function describe(name: string, fn: () => void): void {
	console.log(`\n▶ ${name}`);
	fn();
}

describe('引擎提交复核：静态障碍按真实几何（长胶囊中段 / 圆弧）', () => {
	const eng: any = new PlanningEngine();
	eng.staticObstacles = [{ id: 'k', kind: 'capsule', x: 0, y: 0, x1: 0, y1: 0, x2: 1000, y2: 0, r: 16, group: 'board' }];
	const line = (x1: number, y1: number, x2: number, y2: number) => ({ kind: 'line', net: 'A', layer: 1, x1, y1, x2, y2 });
	assert(eng.primsStaticViolation([line(500, -100, 500, 100)], 'A') !== null, '横穿长胶囊中段：拒');
	assert(eng.primsStaticViolation([line(500, 14, 600, 40)], 'A') !== null, '贴近长胶囊中段（14mil < 16.4）：拒');
	assert(eng.primsStaticViolation([line(500, 40, 600, 40)], 'A') === null, '离中段 40mil：放行');
	// 圆弧：圆心 (500,60) 半径 50，下半圆弧最低点 (500,10) 距胶囊轴 10 < 16.4
	const arc = { kind: 'arc', net: 'A', layer: 1, cx: 500, cy: 60, r: 50, startAngle: Math.PI * 0.75, sweep: -Math.PI * 0.5 };
	const arcDown = { ...arc, startAngle: -Math.PI * 0.75, sweep: Math.PI * 0.5 };
	assert(eng.primsStaticViolation([arcDown], 'A') !== null, '圆弧扫过胶囊中段：拒');
	assert(eng.primsStaticViolation([arc], 'A') === null, '圆弧在远侧：放行');
});

/**
 * 引擎侧提交路径（negotiatedGridPhase）：用替身求解器构造「部分布通网失败」。
 * P = 3 焊盘网，入口时只布了 p0–p1（部分布通）；Q = 已布通网（被升级、交出新几何）。
 */
async function phaseCase(opts: { omitP?: boolean; cancelOnRip?: boolean }) {
	const drc = { traceWidthMil: 10, clearanceMil: 6, trackToTrackMil: 4, trackToLineMil: 6, trackToBoardMil: 12, trackToPadMil: 6, trackToFillMil: 10, holeToHoleMil: 11.8 };
	const mk = (id: string, net: string, x: number, y: number, index: number) =>
		({ id, net, x, y, layer: 1, padType: 'smd', holeDiameter: 0, radius: 8, bodyRadius: 8, index });
	const p0 = mk('p0', 'P', 0, 0, 0), p1 = mk('p1', 'P', 200, 0, 1), p2 = mk('p2', 'P', 400, 300, 2);
	const q0 = mk('q0', 'Q', 0, 200, 3), q1 = mk('q1', 'Q', 200, 200, 4);
	const networks = [{ name: 'P', pads: [p0, p1, p2] }, { name: 'Q', pads: [q0, q1] }];
	let cancel = false;
	const eng: any = new PlanningEngine();
	eng.drc = drc; eng.allPads = [p0, p1, p2, q0, q1]; eng.padShapes = {}; eng.staticObstacles = [];
	eng.callbacks = { isCancelled: () => cancel, onRipup: () => { if (opts.cancelOnRip) cancel = true; } };
	const pLine = { kind: 'line', net: 'P', layer: 1, x1: 0, y1: 0, x2: 200, y2: 0 };
	eng.netRendered.set('P', [pLine]);
	eng.netRendered.set('Q', [{ kind: 'line', net: 'Q', layer: 1, x1: 0, y1: 200, x2: 200, y2: 200 }]);
	const [a, b] = eng.computeMST(networks[0].pads)[0];
	eng.routedEdges.set('P', new Set([`${networks[0].pads[a].id}->${networks[0].pads[b].id}`]));
	eng.markAllEdgesDone(networks[1]);
	eng.routedOrder = ['Q'];
	eng.addRenderedToObstacles([...eng.netRendered.get('P'), ...eng.netRendered.get('Q')]);
	const padsP0 = eng.padProgress(networks[0]).routed;
	eng.ngridSolver = (): NGResult => ({
		ok: true, iterations: 1, converged: false, expansions: 0,
		routed: [{ name: 'Q', chains: [{ layer: 1, pts: [{ x: 0, y: 200 }, { x: 200, y: 200 }] }], vias: [] }],
		failed: opts.omitP ? [] : ['P'],
		escalated: ['Q'],
	});
	await eng.negotiatedGridPhase(networks, Number.POSITIVE_INFINITY);
	const ps = eng.netRendered.get('P') ?? [];
	return {
		keptPartial: ps.some((p: any) => p.kind === 'line' && Math.hypot(p.x1 - 0, p.y1 - 0) < 1e-9 && Math.hypot(p.x2 - 200, p.y2 - 0) < 1e-9),
		padsBefore: padsP0, padsAfter: eng.padProgress(networks[0]).routed,
		qRouted: eng.routedOrder.includes('Q'),
	};
}

(async () => {
	console.log('\n▶ 引擎提交路径：部分布通网在本阶段失败');
	{
		const r = await phaseCase({});
		assert(r.qRouted, 'Q 仍布通');
		assert(r.padsAfter >= r.padsBefore, `P 焊盘连接数不降（${r.padsBefore} → ${r.padsAfter}）`);
		assert((r.keptPartial || r.padsAfter > r.padsBefore), 'P 残段放回（或已补成更多连接）');
	}
	console.log('\n▶ 引擎提交路径：部分布通网失败 + 撕网后即取消');
	{
		const r = await phaseCase({ cancelOnRip: true });
		assert(r.keptPartial, 'P 残段原样放回');
		assert(r.padsAfter === r.padsBefore, `P 焊盘连接数不变（${r.padsBefore} → ${r.padsAfter}）`);
		assert(r.qRouted, 'Q 仍布通');
	}
	console.log('\n▶ 引擎提交路径：求解器既没交出也没报失败的 pending 网');
	{
		const r = await phaseCase({ omitP: true, cancelOnRip: true });
		assert(r.keptPartial, 'P 残段原样放回（leftovers = touched − committed）');
		assert(r.padsAfter === r.padsBefore, `P 焊盘连接数不变（${r.padsBefore} → ${r.padsAfter}）`);
	}
	console.log(`\n${passed} passed, ${failed} failed`);
	if (failed) process.exit(1);
})();
