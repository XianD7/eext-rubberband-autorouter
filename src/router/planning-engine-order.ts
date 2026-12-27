/**
 * planning-engine / order 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
 */
import {
	RBObstacle, RBPrimitive, capsuleToCircles,
	buildPolylineObstacle,
	pointSegDist, segSegDist, padExitModel, padShapeToCircles, padShapeDistance, fanoutFillet,
	slotCoverHalfExtents,
} from './rubberband-engine';
import { routeConnection, validatePrimsAgainst } from './visibility-router';
import { polygonToRect } from './rubberband-engine';
import { buildExitCandidates, routePadEdge, stubFeasible, PadTerminal } from './edge-router';
import { gridRoute, GridPrim, gridStats, gridStatsReset } from './wasm-grid';
import { NGPad, NGStatic, NGFixed, NGSeg, NGRequest, NGResult, ngPadShapeFromRaw } from './wasm-ngrid-abi';
import { getNgridWasm } from './wasm-ngrid';
import { getGeoWasm } from './wasm-geo';
import { DRCRules, traceWidthForNet, viaSizeForNet, maxTraceWidth } from './drc-rules';
import { SpatialGrid, ObstacleIndex } from './spatial-index';
import {
	PlanOptions, EnginePad, RenderedPrim, PlannedVia, PadShape, PlanningInput, NetPadProgress,
	PlanningCallbacks, PlannedNetResult, PlanningResult,
	VIA_WALL_EXTRA, CLR_EPS,
	mergePrims, renderedLength, isGroundNetName, isPowerNetName,
	getRoutingLayer, bottomCapable, arcTangent, stubEndDir, primDepartDir,
	reversePrim, orderRunChain, primsSeqEqual,
	geoPrimInput, geoPadShapeFields, geoPadInput,
	type GeoPadInput,
} from './planning-core';
import type { PlanningEngine } from './planning-engine';

declare module './planning-engine' {
	interface PlanningEngine {
		reorderByBundles(networks: Array<{ name: string; pads: EnginePad[] }>): Array<{ name: string; pads: EnginePad[] }> | null;
		sortNetworks(nets: Array<{ name: string; pads: EnginePad[] }>): Array<{ name: string; pads: EnginePad[] }>;
		prioritizeRowInteriorPads<T extends {
		net: { name: string; pads: EnginePad[] };
		tier: number;
	}>(keyed: T[]): number;
		computeMST(pads: EnginePad[]): Array<[number, number]>;
		verified<T>(what: string, fn: () => T): T;
		padProgress(net: { name: string; pads: EnginePad[] }, edges?: Array<[number, number]>): NetPadProgress;
		netSoft(soft: number): number;
	}
}

const methods = {
	// ── 内部实现 ─────────────────────────────

	/**
	 * 网络排序：布线顺序直接决定绕路总量与拓扑美观度。
	 *
	 * auto（默认，按 PCB 布局专业规则自动规划）分四层：
	 *  0. 短小两焊盘连接 —— 可动空间最小，先布最稳（如串阻、去耦短线）；
	 *  1. 一般信号 —— 区域内按 river 束状排序，同源扇出逐级向外嵌套；
	 *  2. 电源（非地）—— 走线通常较宽、跨距大，放在信号之后；
	 *  3. 地（GND / VSS / AGND / DGND ...）—— **永远最后布**。地网络焊盘多、
	 *     覆盖全板，先布会像围墙一样把后来的信号全部封死；最后布时其余网络
	 *     已经定型，地网络再沿剩余通道或底层收尾。
	 *
	 * 无论用户选哪种显式顺序，地网络都保持在最后 —— 这是硬约束。
	 * 显式几何顺序仍可指定 river / shortest / longest / max-x / reverse，
	 * 层内比较规则与 river 相同（按 minX 聚束），只是全局扫描方向不同。
	 */
	/**
	 * 总线束重排：识别「同向 + 同源行 + 同目标带」的两焊盘网聚成束，
	 * 束内按目标横向位置排序（逃逸不交叉），大束优先置前；其余网保持
	 * 原相对顺序。无束则返回 null（不重排）。
	 */
	reorderByBundles(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>): Array<{ name: string; pads: EnginePad[] }> | null {
		const PAR = 0.26;    // ≈15°：方向平行阈值（|cross|/|d1||d2|）
		const SRC_BAND = 130;  // 源焊盘垂直偏移带宽（mil）——同一「行」
		const DST_BAND = 220;  // 目标焊盘垂直偏移带宽（mil）
		const two = networks.filter(n => n.pads.length === 2);
		if (two.length < 3) return null;
		const vecOf = (n: { pads: EnginePad[] }): { dx: number; dy: number; len: number } => {
			const dx = n.pads[1].x - n.pads[0].x, dy = n.pads[1].y - n.pads[0].y;
			const len = Math.hypot(dx, dy) || 1;
			return { dx, dy, len };
		};
		const perpOf = (p: EnginePad, o: { x: number; y: number }, dir: { dx: number; dy: number; len: number }): number =>
			((p.x - o.x) * dir.dy - (p.y - o.y) * dir.dx) / dir.len;
		const used = new Set<string>();
		const bundles: Array<Array<{ name: string; pads: EnginePad[] }>> = [];
		for (const seed of two) {
			if (used.has(seed.name)) continue;
			const sv = vecOf(seed);
			if (sv.len < 150) continue;   // 太短的网不构成走廊束
			const members: Array<{ name: string; pads: EnginePad[] }> = [seed];
			used.add(seed.name);
			for (const cand of two) {
				if (used.has(cand.name)) continue;
				const cv = vecOf(cand);
				const cross = Math.abs(sv.dx * cv.dy - sv.dy * cv.dx) / (sv.len * cv.len);
				const dot = (sv.dx * cv.dx + sv.dy * cv.dy) / (sv.len * cv.len);
				if (cross > PAR || dot < 0.9) continue;
				// 同源行 + 同目标带（垂直于束方向的偏移都在带宽内）
				if (Math.abs(perpOf(cand.pads[0], seed.pads[0], sv)) > SRC_BAND) continue;
				if (Math.abs(perpOf(cand.pads[1], seed.pads[1], sv)) > DST_BAND) continue;
				members.push(cand);
				used.add(cand.name);
			}
			if (members.length >= 3) bundles.push(members);
			else members.forEach(m => used.delete(m.name));   // 不成束的放回
		}
		if (!bundles.length) return null;
		// 束内按目标端横向坐标排序（垂直于束方向），逃逸天然不交叉
		for (const b of bundles) {
			const dir = vecOf(b[0]);
			b.sort((a, c) => perpOf(a.pads[1], b[0].pads[1], dir) - perpOf(c.pads[1], b[0].pads[1], dir));
		}
		bundles.sort((a, c) => c.length - a.length);   // 大束优先
		const front = new Map<string, { name: string; pads: EnginePad[] }>();
		for (const b of bundles) for (const m of b) front.set(m.name, m);
		const rest = networks.filter(n => !front.has(n.name));
		return [...bundles.flat(), ...rest];
	},

	sortNetworks(this: PlanningEngine, nets: Array<{ name: string; pads: EnginePad[] }>): Array<{ name: string; pads: EnginePad[] }> {
		const mode = this.planOptions.netOrder ?? 'auto';
		const span = (n: { name: string; pads: EnginePad[] }) => {
			const edges = this.computeMST(n.pads);
			let total = 0;
			for (const [i, j] of edges) total += Math.hypot(n.pads[i].x - n.pads[j].x, n.pads[i].y - n.pads[j].y);
			return total;
		};
		const allX = nets.flatMap(n => n.pads.map(p => p.x));
		const allY = nets.flatMap(n => n.pads.map(p => p.y));
		const boardDiag = allX.length
			? Math.hypot(Math.max(...allX) - Math.min(...allX), Math.max(...allY) - Math.min(...allY))
			: 0;
		const shortLimit = boardDiag * 0.22;

		const keyed = nets.map(n => {
			const xs = n.pads.map(p => p.x);
			const len = span(n);
			const ground = this.isGroundNet(n.name);
			const power = !ground && this.isPowerNet(n.name);
			let tier: number;
			if (mode === 'auto') {
				tier = ground ? 3 : power ? 2 : (n.pads.length === 2 && len <= shortLimit ? 0 : 1);
			} else {
				// 显式顺序：地网络硬性最后；powerNetsFirst 仅作为旧参数兼容
				tier = ground ? 3 : (this.planOptions.powerNetsFirst !== false && power ? 0 : 1);
			}
			return {
				net: n,
				minX: Math.min(...xs),
				maxX: Math.max(...xs),
				len,
				tier,
				ground,
			};
		});
		keyed.sort((a, b) => {
			if (a.tier !== b.tier) return a.tier - b.tier;
			switch (mode) {
				case 'longest': return b.len - a.len;
				case 'shortest': return a.len - b.len;
				case 'max-x': return b.maxX - a.maxX;
				case 'reverse': return b.maxX - a.maxX || b.minX - a.minX;
				case 'river':
				case 'auto':
				default: return a.minX - b.minX || a.maxX - b.maxX;
			}
		});

		// 并排焊盘封装（连接器、IC 引脚排）：先走中间的焊盘。
		// 原因：同一排外侧焊盘先出线时，走线容易绕到排外形成包围，把中间
		// 焊盘唯一的垂直出口封死；中间焊盘先垂直出线后，外侧焊盘仍可从
		// 排两端出线。信号网络（层级 0/1）跨层级合并重排，电源/地的层级
		// 约束不受影响（地仍最后）。
		const rowCount = mode === 'auto' || mode === 'river'
			? this.prioritizeRowInteriorPads(keyed)
			: 0;

		// __RB_ROW_FIRST__=1：密排焊盘排（连接器/IC 引脚排，间距 ≤47mil）的网络
		// 提到本层最前 —— 对齐内置布线器的 escape-first：整排先垂直出线占住
		// 车道，后布网从旁边绕，而不是先布网横穿扇出带、让排网全程靠撕毁救。
		// 稳定排序只动信号层（0/1）内部顺序，电源/地的层级约束不变。
		if ((globalThis as any).__RB_ROW_FIRST__ && (mode === 'auto' || mode === 'river')) {
			const isRowNet = (k: (typeof keyed)[number]): boolean => {
				if (k.tier >= 2) return false;
				return k.net.pads.some(p => {
					const r = this.rowInfo.get(p.id);
					return !!r && r.gap <= 47;
				});
			};
			keyed.sort((a, b) => (a.tier - b.tier) || ((isRowNet(b) ? 0 : 1) - (isRowNet(a) ? 0 : 1)));
		}

		if (mode === 'auto') {
			const count = (t: number) => keyed.filter(k => k.tier === t).length;
			this.log(
				`自动规划：短连接 ${count(0)} → 一般信号 ${count(1)} → 电源 ${count(2)} → 地 ${count(3)}` +
				(count(3) ? '（地网络最后布，避免先布封路）' : ''),
				'info',
			);
			if (rowCount) this.log(`并排焊盘：${rowCount} 个网络改为中间焊盘优先出线`, 'info');
		}
		return keyed.map(k => k.net);
	},

	/**
	 * 检测共线焊盘排，并把排内网络按「中间 → 两端」重排。
	 *
	 * 返回被重排的网络数量（0 表示没有检测到并排焊盘）。
	 * 同层级的网络才会互相换位，避免把地/电源提前。
	 */
	prioritizeRowInteriorPads<T extends {
		net: { name: string; pads: EnginePad[] };
		tier: number;
	}>(this: PlanningEngine, keyed: T[]): number {
		const pads = keyed.flatMap(k => k.net.pads);
		if (pads.length < 3) return 0;

		const rowScore = new Map<string, number>();
		// 并查集：同一排（以及同一封装的两排，如连接器上下两排共用网络）的网络
		// 属于同一组，组与组之间保持原来的相对位置，避免把两个独立连接器的
		// 网络块交错成一片、破坏成束走线。
		const parent = new Map<string, string>();
		const find = (x: string): string => {
			let r = x;
			while (parent.get(r) !== undefined && parent.get(r) !== r) r = parent.get(r)!;
			while (parent.get(x) !== undefined && parent.get(x) !== x) {
				const nx = parent.get(x)!;
				parent.set(x, r);
				x = nx;
			}
			return r;
		};
		const union = (a: string, b: string): void => {
			if (!parent.has(a)) parent.set(a, a);
			if (!parent.has(b)) parent.set(b, b);
			const ra = find(a), rb = find(b);
			if (ra !== rb) parent.set(ra, rb);
		};
		const markRow = (run: EnginePad[], crossAxis: 'x' | 'y', gap: number): void => {
			if (run.length < 3) return;
			if (new Set(run.map(p => p.net)).size < 2) return;
			const mid = (run.length - 1) / 2;
			const rdx = crossAxis === 'x' ? 1 : 0;
			const rdy = crossAxis === 'y' ? 1 : 0;
			run.forEach((p, i) => {
				// 1 = 排中心，0 = 排两端
				const t = 1 - Math.abs(i - mid) / Math.max(mid, 1);
				rowScore.set(p.net, Math.max(rowScore.get(p.net) ?? 0, t));
				// 行几何：出线预留（中部焊盘垂直于排向冲出引脚区）要用
				this.rowInfo.set(p.id, { dx: rdx, dy: rdy, gap, depth: t });
				if (!parent.has(p.net)) parent.set(p.net, p.net);
				if (i > 0) union(run[0].net, p.net);
			});
		};

		// axis = 排的走向坐标（x 相同 → 竖排；y 相同 → 横排）
		const scanRows = (axis: 'x' | 'y'): void => {
			const cross = axis === 'x' ? 'y' : 'x';
			const sorted = [...pads].sort((a, b) => a[axis] - b[axis]);
			const aligned: EnginePad[] = [];
			let clusterCoord = Number.NaN;
			const flushCluster = (): void => {
				if (aligned.length < 3) return;
				const runPads = [...aligned].sort((a, b) => a[cross] - b[cross]);
				// 真连接器/IC 引脚排的特征：等间距、等大小。按「间距一致性」分段，
				// 避免密集板上恰好共线但不相关的焊盘被链成一整排。
				const gaps: number[] = [];
				for (let i = 1; i < runPads.length; i++) {
					gaps.push(runPads[i][cross] - runPads[i - 1][cross]);
				}
				const medianGap = [...gaps].sort((a, b) => a - b)[Math.floor(gaps.length / 2)];
				let run: EnginePad[] = [runPads[0]];
				for (let i = 1; i < runPads.length; i++) {
					const gap = runPads[i][cross] - runPads[i - 1][cross];
					// 间距偏离中位间距过多 → 不是同一排，断开
					if (gap > medianGap * 1.8 + 2 || gap < medianGap * 0.4) {
						markRow(run, cross, medianGap);
						run = [];
					}
					run.push(runPads[i]);
				}
				markRow(run, cross, medianGap);
			};
			for (const p of sorted) {
				if (Number.isNaN(clusterCoord)) {
					clusterCoord = p[axis];
				} else if (p[axis] - clusterCoord > 4) {
					flushCluster();
					aligned.length = 0;
					clusterCoord = p[axis];
				}
				aligned.push(p);
			}
			flushCluster();
		};
		scanRows('x');
		scanRows('y');

		if (rowScore.size < 2) return 0;

		// 每个「焊盘排组」内部按「中间 → 两端」重排：只在这些网络原来占用的
		// 位置上换位，其它网络的位置不动。
		// 层级 0/1（短连接 + 一般信号）合并为一个池跨层级重排：排内短连接
		// 网络若按层级先行，会抢在中间焊盘之前出线（如 FPC 排两端焊盘的
		// 2-pad 网络），从排侧包住整排，封死中间焊盘的唯一出口。电源（层级 2）
		// 仍只在电源内部重排，地（层级 3）保持最后不动。
		let moved = 0;
		const components = new Map<string, Set<string>>();
		for (const name of rowScore.keys()) {
			const root = find(name);
			let set = components.get(root);
			if (!set) { set = new Set(); components.set(root, set); }
			set.add(name);
		}
		const byInteriority = (a: T, b: T) => {
			const s = (rowScore.get(b.net.name) ?? 0) - (rowScore.get(a.net.name) ?? 0);
			// __RB_ROW_EDGE_FIRST__=1：端边优先（平面扇实验）——目的地序与焊盘序
			// 一致的排，端边先走、逐次向内，天然无交叉；中间优先会制造交叉墙
			return (globalThis as any).__RB_ROW_EDGE_FIRST__ ? -s : s;
		};
		for (const members of components.values()) {
			const signalSlots: number[] = [];
			const powerSlots: number[] = [];
			keyed.forEach((k, i) => {
				if (!members.has(k.net.name)) return;
				if (k.tier <= 1) signalSlots.push(i);
				else if (k.tier === 2) powerSlots.push(i);
			});
			for (const slots of [signalSlots, powerSlots]) {
				if (slots.length < 2) continue;
				const ordered = slots.map(i => keyed[i]).sort(byInteriority);
				slots.forEach((slot, i) => { keyed[slot] = ordered[i]; });
				moved += slots.length;
			}
		}
		return moved;
	},

	/** Prim MST：网络内连接顺序 */
	computeMST(this: PlanningEngine, pads: EnginePad[]): Array<[number, number]> {
		const n = pads.length;
		if (n < 2) return [];
		const inMST = new Array<boolean>(n).fill(false);
		const minDist = new Array<number>(n).fill(Number.POSITIVE_INFINITY);
		const minFrom = new Array<number>(n).fill(-1);
		minDist[0] = 0;
		const edges: Array<[number, number]> = [];
		// 顶层 SMD ↔ 底层 SMD 的边必须在焊盘外打孔换层（allowViaInPad 关时），
		// 实际代价至少多一个过孔直径。板边双面同网焊盘（上下层几乎同坐标）
		// 让 MST 在两层孪生焊盘之间只按亚密耳级坐标差挑层 —— 实测 LCD5
		// 的 IC 引脚连到底层孪生盘（133.37 vs 133.76mil），白白多出一条换层边。
		// 加上换层罚分：近似等距时选同层端点，远距离拓扑不受影响。
		const xPen = (globalThis as any).__RB_NO_XPEN__ ? 0 : this.drc ? this.maxVia().dia : 24;
		const smdSide = (p: EnginePad) => p.padType === 'smd' && (p.layer === 1 || p.layer === 2);
		for (let iter = 0; iter < n; iter++) {
			let u = -1;
			for (let i = 0; i < n; i++) {
				if (!inMST[i] && (u === -1 || minDist[i] < minDist[u])) u = i;
			}
			inMST[u] = true;
			if (minFrom[u] !== -1) edges.push([minFrom[u], u]);
			for (let v = 0; v < n; v++) {
				if (inMST[v]) continue;
				const d = Math.hypot(pads[u].x - pads[v].x, pads[u].y - pads[v].y) +
					(smdSide(pads[u]) && smdSide(pads[v]) && pads[u].layer !== pads[v].layer ? xPen : 0);
				if (d < minDist[v]) { minDist[v] = d; minFrom[v] = u; }
			}
		}
		return edges;
	},

	/** 校验模式：用同一谓词的「索引路径」与「线性路径」各算一遍，不一致立即抛错 */
	verified<T>(this: PlanningEngine, what: string, fn: () => T): T {
		const cnt = ((globalThis as any).__RB_VERIFY_COUNT__ ??= {}) as Record<string, number>;
		cnt[what] = (cnt[what] ?? 0) + 1;
		this.verifying.add(what);
		let fast: T;
		try { fast = fn(); } finally { this.verifying.delete(what); }
		const was = this.verifyLinear;
		this.verifyLinear = true;
		let lin: T;
		try { lin = fn(); } finally { this.verifyLinear = was; }
		if (fast !== lin) throw new Error(`[RB_VERIFY_INDEX] ${what}: indexed=${String(fast)} linear=${String(lin)}`);
		return fast;
	},

	/**
	 * 焊盘级飞线进度。
	 *
	 * 「已布线焊盘」= 该焊盘在 MST 上的每条飞线都已布通（不再有飞线残留）；
	 * 多焊盘网络上只连了一部分的焊盘不计入，避免出现「100% 但仍有飞线」。
	 */
	padProgress(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		edges: Array<[number, number]> = this.computeMST(net.pads),
	): NetPadProgress {
		const done = this.routedEdges.get(net.name) ?? new Set<string>();
		const degree = new Array<number>(net.pads.length).fill(0);
		const doneDegree = new Array<number>(net.pads.length).fill(0);
		for (const [si, di] of edges) {
			degree[si]++; degree[di]++;
			const key = `${net.pads[si].id}->${net.pads[di].id}`;
			if (done.has(key)) { doneDegree[si]++; doneDegree[di]++; }
		}
		let routed = 0;
		for (let i = 0; i < net.pads.length; i++) {
			if (doneDegree[i] >= degree[i]) routed++;
		}
		return { total: net.pads.length, routed };
	},

	/**
	 * 布一个网络的全部 MST 连接（纯规划；单条失败不再丢弃整网已布部分）。
	 *
	 * mode：
	 *  - 'quick'：线段级快扫 —— 每条边只试最便宜的单层直连（两级走廊在
	 *    同一次求解里），失败立即放弃此边，绝不烧退避/换层链。全网先扫完
	 *    一遍收割「一布就通」的边（用户策略：先完成能完成的，不追求单网
	 *    完整再下一网）。
	 *  - 'full'：完整链（边界候选退避 + 底层 + 过孔换层候选），收尾轮用。
	 */
	/** 单网限时：取「阶段软截止」与「本网起算 netCapMs」的较早者。0/负数表示不限（调试） */
	netSoft(this: PlanningEngine, soft: number): number {
		const cap = typeof process !== 'undefined' ? Number(process.env.__RB_NETCAP__) : NaN;
		const ms = Number.isFinite(cap) ? cap : this.netCapMs;
		return ms > 0 ? Math.min(soft, Date.now() + ms) : soft;
	},

};

export function installOrderMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
