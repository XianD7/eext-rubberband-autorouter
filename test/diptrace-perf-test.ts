/**
 * diptrace 默认设置布线性能硬指标（离线，真实板夹具）
 * 运行方式：npx tsx test/diptrace-perf-test.ts
 *
 * 夹具 test/fixtures/diptrace-default-input.json.gz 来自 diptrace-example 工程
 * （pcb/diptrace-example.epcb2，sha256 a3736543…，58 网 / 240 有网焊盘 / 264 焊盘，
 * 与 live 导出同口径），只保留 PlanningInput。
 *
 * 硬指标：使用 UI 默认设置（ripupRounds 3、optimize、viaFallback、
 * connectivityFirst、netOrder auto、budgetMs 1800000）调用
 * PlanningEngine.plan()，墙钟耗时必须 ≤ 35s，否则测试不通过。
 * 同时要求 58/58 网布通（禁止靠截断/降质量换时间）。
 */
import * as fs from 'fs';
import * as path from 'path';
import * as zlib from 'zlib';
import { PlanningEngine } from '../src/router/planning-engine';
import { initOfflineWasm } from '../src/router/offline-wasm';

const ROOT = path.resolve(typeof __dirname === 'string' ? __dirname : path.join(process.cwd(), 'test'), '..');
const MAX_WALL_MS = 35_000;

(async () => {
	const okWasm = await initOfflineWasm(new Uint8Array(fs.readFileSync(path.join(ROOT, 'wasm', 'rb-solver.wasm'))));
	if (!okWasm) {
		console.error('  ❌ WASM 内核加载失败（wasm/rb-solver.wasm）');
		process.exit(1);
	}
	const rawIn = JSON.parse(zlib.gunzipSync(fs.readFileSync(path.join(ROOT, 'test', 'fixtures', 'diptrace-default-input.json.gz'))).toString('utf8'));
	// 与 bench/route-dump.mjs 的 UI 默认口径一致
	const input: any = structuredClone(rawIn);
	input.budgetMs = 1_800_000;
	input.options = {
		connectivityFirst: true,
		optimize: true,
		allowViaFallback: true,
		allowViaInPad: false,
		escapeClearanceMil: 0,
		ripupRounds: 3,
		powerNetsFirst: false,
		netOrder: 'auto',
	};
	// 重新布线语义：待布网络的既有走线静态障碍先移除（EDA clearExistingTraces）
	const routed = new Set(input.networks.map((n: any) => n.name));
	input.staticObstacles = input.staticObstacles.filter((o: any) => !(o.group?.startsWith('line:') && o.net && routed.has(o.net)));

	const phases: string[] = [];
	const t0 = Date.now();
	const result = await new PlanningEngine().plan(input, {
		isCancelled: () => false,
		onLog: (m: string) => { if (/\[耗时\]/.test(m)) phases.push(m.replace(/^.*?\[耗时\]\s*/, '')); },
	});
	const wallMs = Date.now() - t0;

	console.log(`\n▶ diptrace-example 默认设置布线（${input.networks.length} 网 / ${input.allPads.length} 焊盘）`);
	for (const p of phases) console.log(`     [耗时] ${p}`);
	const routedCount = result.routedNets.length;
	const totalNets = input.networks.length;
	console.log(`     wall=${wallMs}ms routed=${routedCount}/${totalNets} vias=${result.vias.length}`);

	let failed = 0;
	const check = (cond: boolean, msg: string): void => {
		if (cond) { console.log(`  ✅ ${msg}`); } else { console.error(`  ❌ ${msg}`); failed++; }
	};
	check(routedCount === totalNets && result.failed.length === 0, `全部网络布通 ${routedCount}/${totalNets}（failed=${result.failed.length}）`);
	check(wallMs <= MAX_WALL_MS, `默认设置布线耗时 ≤ ${MAX_WALL_MS}ms（实际 ${wallMs}ms，${(wallMs / 1000).toFixed(2)}s）`);
	if (failed > 0) process.exit(1);
})();
