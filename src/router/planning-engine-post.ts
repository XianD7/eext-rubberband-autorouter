/**
 * planning-engine / post 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		ripupNet(netName: string): void;
		ripupNetInternal(netName: string, notify: boolean): void;
		netLowerBound(net: { name: string; pads: EnginePad[] }): number;
		soloRoute(net: { name: string; pads: EnginePad[] }): Promise<{ prims: RBPrimitive[]; length: number } | null>;
		primPoints(prims: RenderedPrim[], step?: any): Array<{ x: number; y: number }>;
		findBlockers(path: RBPrimitive[], excludeNet: string, layer: number): string[];
		resolveContention(networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void>;
		optimizeRoutes(networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void>;
		postProcessImportedNets(entries: Array<{ name: string; prims: RenderedPrim[]; vias: PlannedVia[] }>, drc: DRCRules, allPads: EnginePad[], baseWorld?: RBObstacle[], onLog?: (message: string, level: string) => void, onNet?: (name: string, prims: RenderedPrim[], vias: PlannedVia[]) => void | Promise<void>, isCancelled?: () => boolean): Promise<Array<{ name: string; prims: RenderedPrim[]; vias: PlannedVia[]; changed: boolean }>>;
	}
}

const methods = {
	/** 撕毁网络：只撤销内存记录 */
	ripupNet(this: PlanningEngine, netName: string): void {
		this.ripupNetInternal(netName, true);
	},

	ripupNetInternal(this: PlanningEngine, netName: string, notify: boolean): void {
		if (notify) this.callbacks.onRipup?.([netName]);
		this.netRendered.delete(netName);
		this.routedEdges.delete(netName);
		this.plannedVias = this.plannedVias.filter(v => v.net !== netName);
		this.dynamicObstacles = this.dynamicObstacles.filter(o => o.net !== netName);
		const ro = this.routedOrder.indexOf(netName);
		if (ro >= 0) this.routedOrder.splice(ro, 1);
	},

	// ── 冲突消除 ─────────────────────────────

	/** 网络的直线下界（MST 各边直线距离之和） */
	netLowerBound(this: PlanningEngine, net: { name: string; pads: EnginePad[] }): number {
		let lb = 0;
		for (const [i, j] of this.computeMST(net.pads)) {
			lb += Math.hypot(net.pads[i].x - net.pads[j].x, net.pads[i].y - net.pads[j].y);
		}
		return lb;
	},

	/**
	 * 「独走最优」：只考虑静态障碍与其它网络焊盘（不考虑其它网络的走线）时的最短路径。
	 * 这是每条连接在当前板子上能达到的真正下界 —— 直线被焊盘挡住时，
	 * 绕开该焊盘的最小绕行量就在这里给出。
	 */
	async soloRoute(this: PlanningEngine, net: { name: string; pads: EnginePad[] }): Promise<{ prims: RBPrimitive[]; length: number } | null> {
		const prims: RBPrimitive[] = [];
		let length = 0;
		for (const [si, di] of this.computeMST(net.pads)) {
			const src = net.pads[si], dst = net.pads[di];
			const layer = getRoutingLayer(src, dst);
			const soloObs = (ly: number) => this.layerObstacles(net.name, ly, false);
			const attempt = async (ly: number) =>
				await this.directEdgeRoute(src, dst, net.name, ly, soloObs(ly)) ??
				await this.candidateEdgeRoute(src, dst, net.name, ly, soloObs(ly));
			let r = await attempt(layer);
			// 默认层走不通且两端都能落底层时，按底层评估独走下界
			if (!r && layer === 1 && this.hasBottomLayer && bottomCapable(src) && bottomCapable(dst)) {
				r = await attempt(2);
			}
			if (!r) return null;
			for (const p of r) {
				length += p.kind === 'line'
					? Math.hypot(p.x2! - p.x1!, p.y2! - p.y1!)
					: Math.abs(p.sweep!) * p.r!;
			}
			prims.push(...r as unknown as RBPrimitive[]);
		}
		return { prims, length };
	},

	/** 图元采样成点列（用于近似距离判定） */
	primPoints(this: PlanningEngine, prims: RenderedPrim[], step = 3): Array<{ x: number; y: number }> {
		const pts: Array<{ x: number; y: number }> = [];
		for (const p of prims) {
			if (p.kind === 'line') {
				const d = Math.hypot(p.x2! - p.x1!, p.y2! - p.y1!);
				const n = Math.max(1, Math.ceil(d / step));
				for (let i = 0; i <= n; i++) {
					const t = i / n;
					pts.push({ x: p.x1! + (p.x2! - p.x1!) * t, y: p.y1! + (p.y2! - p.y1!) * t });
				}
			} else {
				const n = Math.max(2, Math.ceil(Math.abs(p.sweep!) * p.r! / step));
				for (let i = 0; i <= n; i++) {
					const a = p.startAngle! + (p.sweep! * i) / n;
					pts.push({ x: p.cx! + p.r! * Math.cos(a), y: p.cy! + p.r! * Math.sin(a) });
				}
			}
		}
		return pts;
	},

	/** 找出挡在 path 前面的其它网络（走线靠得太近即为阻挡） */
	findBlockers(this: PlanningEngine, path: RBPrimitive[], excludeNet: string, layer: number): string[] {
		const drc = this.drc;
		const clear = drc.trackToTrackMil + this.maxW();   // 两根走线中心线最小间距
		const pathPts = this.primPoints(path.map(p => ({ ...p } as any)) as RenderedPrim[]);
		if (!pathPts.length) return [];
		// 旧实现：每个 path 采样点 × 每个已布网再采样全部走线 → O(path × tracks)，
		// 实测 findBlockers 单函数占默认 diptrace 布线 CPU 6.9%（2.7s）。
		// 改为把所有已布铜皮采样点一次性入格（格边长 = 最小间距），按 3×3 邻格
		// 查询；判定集合与原口径一致（采样步长 3mil、距离阈值不变）。
		const cell = Math.max(1, clear);
		const grid = new Map<number, Array<{ x: number; y: number; net: string }>>();
		const keyOf = (ix: number, iy: number): number => (ix + 32768) * 65536 + (iy + 32768);
		const put = (p: { x: number; y: number }, net: string): void => {
			const k = keyOf(Math.floor(p.x / cell), Math.floor(p.y / cell));
			const b = grid.get(k);
			if (b) b.push({ x: p.x, y: p.y, net });
			else grid.set(k, [{ x: p.x, y: p.y, net }]);
		};
		const netPts = new Map<string, Array<{ x: number; y: number }>>();
		for (const name of this.routedOrder) {
			if (name === excludeNet) continue;
			const trks = (this.netRendered.get(name) ?? []).filter(t => t.layer === layer);
			const vias = this.plannedVias.filter(v => v.net === name).map(v => ({ x: v.x, y: v.y }));
			if (!trks.length && !vias.length) continue;
			const pts = [...this.primPoints(trks), ...vias];
			netPts.set(name, pts);
			for (const p of pts) put(p, name);
		}
		const hit = new Set<string>();
		for (const q of pathPts) {
			if (hit.size >= netPts.size) break;
			const cx = Math.floor(q.x / cell), cy = Math.floor(q.y / cell);
			for (let ix = cx - 1; ix <= cx + 1; ix++) {
				for (let iy = cy - 1; iy <= cy + 1; iy++) {
					const b = grid.get(keyOf(ix, iy));
					if (!b) continue;
					for (let i = 0; i < b.length; i++) {
						const e = b[i];
						if (hit.has(e.net)) continue;
						if (Math.hypot(e.x - q.x, e.y - q.y) < clear) hit.add(e.net);
					}
				}
			}
		}
		if (!hit.size) return [];
		// 保持原输出顺序（routedOrder）
		return this.routedOrder.filter(n => n !== excludeNet && hit.has(n) && netPts.has(n));
	},

	/**
	 * 冲突消除阶段。
	 *
	 * 单网的最短路一旦被别的网络挡住，最短路就会退化成绕远路；而这条最短通道
	 * 往往只能被一条网络占用（窄走廊）。典型场景（离线基准实测）：
	 *   $H1_6 需要从 $H1_7 焊盘下方穿过，$H1_5/$H1_4 先走了并占了这条通道；
	 *   $H2_4 需要从铺铜左端穿过，$H2_5 先走了并占了这条通道。
	 * 逐网独立求解无法解决 —— 必须把「占道的网络」和「需要通道的网络」一起重排。
	 *
	 * 做法：
	 *  1. 找出实际长度明显超过直线下界的网络（可能绕远）
	 *  2. 计算它的「独走最优」；若实际并不比独走最优差 ⇒ 绕远是几何必然，跳过
	 *  3. 找出挡住独走通道的其它网络
	 *  4. 撕掉这一组，按「独走最优长度升序」（最受限的先走）重布
	 *  5. 组内总长变短才接受，否则整组回滚
	 */
	async resolveContention(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void> {
		// 2026-12-27 实测：diptrace 默认设置下 5 轮冲突消除 9.6s，前 2 轮已得到与
		// 全轮完全相同的结果（hash/len/vias 逐项一致），后 3 轮只是空转/回滚；
		// 默认上限收到 2 轮（约 3.6s），需要更久可设 __RB_CONFLICT_MAXITER__。
		const maxIterEnv = Number((globalThis as any).__RB_CONFLICT_MAXITER__);
		const maxIter = Number.isFinite(maxIterEnv) && maxIterEnv > 0
			? Math.round(maxIterEnv)
			: 2;
		const soloCache = new Map<string, { prims: RBPrimitive[]; length: number } | null>();
		const soloOf = async (name: string) => {
			if (soloCache.has(name)) return soloCache.get(name)!;
			const net = networks.find(n => n.name === name);
			const v = net ? await this.soloRoute(net) : null;
			soloCache.set(name, v);
			return v;
		};

		const examined = new Set<string>();
		for (let iter = 0; iter < maxIter; iter++) {
			if (this.checkCancelled()) break;
			// 每轮迭代都要看预算：单轮 = 独走求解 + 整组两次重排，代价大，
			// 只在阶段入口查一次会让收尾阶段把时间预算顶穿几十分钟
			if (Date.now() > this.optDeadline - 5_000) {
				this.log('冲突消除：时间预算用尽，提前收尾', 'warn');
				break;
			}

			// 1. 候选：绕路倍率最高的网络
			let worst: { name: string; gap: number } | null = null;
			for (const name of this.routedOrder) {
				if (examined.has(name)) continue;
				const net = networks.find(n => n.name === name);
				if (!net) continue;
				const len = renderedLength(this.netRendered.get(name) ?? []);
				const lb = this.netLowerBound(net);
				if (lb <= 0 || len < lb * 1.08) continue;
				const gap = len / lb;
				if (!worst || gap > worst.gap) worst = { name, gap };
			}
			if (!worst) break;
			examined.add(worst.name);

			// 2. 独走最优：绕远若已接近下界 ⇒ 几何必然，跳过
			const solo = await soloOf(worst.name);
			if (!solo) break;
			const actual = renderedLength(this.netRendered.get(worst.name) ?? []);
			if (actual <= solo.length + Math.max(20, solo.length * 0.05)) continue;

			// 3. 阻挡者
			const worstNet = networks.find(n => n.name === worst!.name)!;
			const layer = getRoutingLayer(worstNet.pads[0], worstNet.pads[worstNet.pads.length - 1]);
			const blockers = this.findBlockers(solo.prims, worst.name, layer);
			if (!blockers.length) continue;
			const group = [worst.name, ...blockers];

			// 4. 整组撕毁重排（最受限的先走：独走长度升序）
			const soloLens = new Map<string, number>();
			for (const n of group) {
				const s = n === worst.name ? solo : await soloOf(n);
				soloLens.set(n, s ? s.length : Infinity);
			}
			const savedOrder = [...this.routedOrder];
			const saved = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();
			let savedTotal = 0;
			for (const n of group) {
				const prims = [...(this.netRendered.get(n) ?? [])];
				saved.set(n, { prims, vias: this.plannedVias.filter(v => v.net === n) });
				savedTotal += renderedLength(prims);
			}
			for (const n of group) this.ripupNetInternal(n, false);

			const prevOptions = this.planOptions;
			this.planOptions = { ...prevOptions, connectivityFirst: false, optimize: false };

			// 两种排布都试：最受限的先走（独走长度升序）/ 最长的先走（降序）。
			// 注意：第二次尝试会撕掉第一次的成果，引擎状态停在最后一次尝试上；
			// 若最优排布不是最后一次，必须按最优排布重布一遍恢复状态，
			// 否则提交的是失败半成品（组内网络凭空丢失）。
			const asc = [...group].sort((a, b) => (soloLens.get(a) ?? 0) - (soloLens.get(b) ?? 0));
			const desc = [...group].sort((a, b) => (soloLens.get(b) ?? 0) - (soloLens.get(a) ?? 0));
			const oneEnv = (globalThis as any).__RB_CONTENTION_ONE__;
			// 2026-12-27 实测：diptrace 上 asc（最受限先走）每次都回滚、desc（最长先走）
			// 才是成功排布；固定先试 asc 白烧 ~7.5s（占默认布线 ~20%）。改为先试 desc，
			// desc 已经显著缩短（满足采纳条件）即直接采纳，不再重复试 asc；desc 不成功
			// 才回退试 asc，保留原最优选择语义。
			const orders = oneEnv === 2 || oneEnv === '2' ? [desc] : oneEnv ? [asc] : [desc, asc];
			let bestOrder: string[] | null = null;
			let lastOrder: string[] | null = null;
			let newTotal = Infinity;
			let bestViaCount = Infinity;
			const savedViaCount = group.reduce((a, n) => a + (saved.get(n)?.vias.length ?? 0), 0);
			for (let oi = 0; oi < orders.length; oi++) {
				const ordered = orders[oi];
				lastOrder = ordered;
				for (const n of group) this.ripupNetInternal(n, false);
				let good = true;
				for (const n of ordered) {
					const nn = networks.find(x => x.name === n);
					if (!nn) { good = false; break; }
					let r = await this.routeNetEdges(nn);
					// 顶层实在走不通 → 允许换层兜底（底层往往空着）
					if (!r) r = await this.tryViaFallback(nn);
					if (!r) { good = false; break; }
				}
				const t = good ? group.reduce((a, n) => a + renderedLength(this.netRendered.get(n) ?? []), 0) : Infinity;
				const vc = good ? group.reduce((a, n) => a + this.plannedVias.filter(v => v.net === n).length, 0) : Infinity;
				if (good && (t < newTotal || (t === newTotal && vc < bestViaCount))) {
					newTotal = t; bestViaCount = vc; bestOrder = ordered;
				}
				// 首个排布（默认 desc）已显著缩短且未新增过孔 → 直接采纳，省掉第二次整组重布
				if (oi === 0 && good && t < savedTotal - Math.max(8, savedTotal * 0.02) && vc <= savedViaCount) break;
			}
			this.planOptions = prevOptions;

			const rerunOrder = async (ordered: string[]): Promise<boolean> => {
				for (const n of group) this.ripupNetInternal(n, false);
				for (const n of ordered) {
					const nn = networks.find(x => x.name === n);
					if (!nn) return false;
					let r = await this.routeNetEdges(nn);
					if (!r) r = await this.tryViaFallback(nn);
					if (!r) return false;
				}
				return true;
			};

			const newLens = new Map(group.map(n => [n, renderedLength(this.netRendered.get(n) ?? [])]));
			// 接受条件从严：
			//  - 总长须显著缩短（≥2% 且 ≥8mil）：几 mil 的微优化不值得翻转整束拓扑，
			//    重排的混乱会把漂亮的阶梯束搅成上下翻飞；
			//  - 换层次数不得增加：重排尝试里开了过孔兜底，若不拦，原本单层
			//    走通的网络会在重排失败后悄悄被打上过孔。
			if (bestOrder && newTotal < savedTotal - Math.max(8, savedTotal * 0.02) && bestViaCount <= savedViaCount &&
				(bestOrder === lastOrder || await rerunOrder(bestOrder)) &&
				group.every(n => (this.netRendered.get(n) ?? []).length > 0)) {
				this.log(`冲突消除：${worst.name} 组（${group.join(', ')}）总长 ${savedTotal.toFixed(0)} → ${newTotal.toFixed(0)} mil`, 'success');
				soloCache.clear();
			} else {
				// 回滚：恢复整组原走线
				for (const n of group) this.ripupNetInternal(n, false);
				for (const n of group) {
					const sv = saved.get(n)!;
					if (sv.prims.length) {
						this.netRendered.set(n, [...sv.prims]);
						this.addRenderedToObstacles(mergePrims(sv.prims));
					}
					this.plannedVias = this.plannedVias.filter(v => v.net !== n).concat(sv.vias);
					// 原走线是完整布通的：同步恢复「已完成连接」记录，避免后续撕毁
					// 重布时把已有边当成未布线又叠一遍。
					const nn = networks.find(x => x.name === n);
					if (nn) this.markAllEdgesDone(nn);
				}
				for (const v of this.plannedVias) {
					if (!group.includes(v.net)) continue;   // 只补组内网络：组外过孔的障碍从未被撕掉
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle',
						x: v.x, y: v.y, r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
					});
				}
				this.routedOrder = savedOrder;
				const detail = group.map(n => `${n}:独走${(soloLens.get(n) ?? 0).toFixed(0)}/原${renderedLength(saved.get(n)!.prims).toFixed(0)}/新${(newLens.get(n) ?? 0).toFixed(0)}`).join(' ');
				this.log(`冲突消除：${worst.name} 组重排无改善（${newTotal.toFixed(0)} vs ${savedTotal.toFixed(0)} mil）[${detail}]`, 'info');
				// 尝试期间各网络都实时写过中间结果（成功的尝试写入了新排布，
				// 失败的尝试留下了残缺画面），回滚后把原走线写回去保持一致
				for (const n of group) {
					const sv = saved.get(n)!;
					const nn = networks.find(x => x.name === n);
					this.callbacks.onNetUpdate?.(
						n, mergePrims(sv.prims), sv.vias, sv.prims.length > 0,
						nn ? this.padProgress(nn) : undefined,
					);
				}
				soloCache.clear();
			}
		}
	},

	/**
	 * 最终优化：逐个网络拆除后重布（中心到中心最短路）。
	 * 只有重布成功且总长不增加才替换；否则恢复首轮走线，
	 * 绝不降低连通率、也绝不增加走线长度。
	 */
	async optimizeRoutes(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void> {
		const names = [...this.routedOrder];
		const prevOptions = this.planOptions;
		for (let i = 0; i < names.length; i++) {
			if (this.checkCancelled()) break;
			// 预算见底就停：后续的过孔兜底（连通率关键）还要留时间
			if (Date.now() > this.optDeadline - 5_000) {
				this.log('最终优化：时间预算用尽，提前收尾', 'warn');
				break;
			}
			const name = names[i];
			if (!this.routedOrder.includes(name)) continue;
			const net = networks.find(n => n.name === name);
			if (!net) continue;
			// 单焊盘网无 MST 边：拆开重布必然 0 长度且被采纳门槛拒绝，纯浪费
			if (net.pads.length < 2) continue;

			this.progress(
				this.routedPct(networks),
				`优化网络 ${i + 1}/${names.length}: ${name}（已布通 ${this.routedOrder.length}/${networks.length}）`,
			);
			const savedPrims = [...(this.netRendered.get(name) ?? [])];
			const savedVias = this.plannedVias.filter(v => v.net === name);
			const savedLen = renderedLength(savedPrims);

			// 快筛：已经贴着几何下界（MST 直线和）的网，重布不可能再短 2%
			//（采纳门槛也是 ≥2% 且 ≥8mil），直接跳过整网「撕毁 + 重解」。
			// 实测最终优化 11s 里大部分是这类零收益重布。
			const optLb = this.netLowerBound(net);
			if (optLb > 0 && savedLen <= optLb * 1.02 + 8) continue;

			this.ripupNetInternal(name, false);
			this.planOptions = { ...prevOptions, connectivityFirst: false, optimize: false };
			const ok = await this.routeNetEdges(net);
			this.planOptions = prevOptions;

			const newLen = ok ? renderedLength(this.netRendered.get(name) ?? []) : Infinity;
			const newViaCount = ok ? this.plannedVias.filter(v => v.net === name).length : Infinity;
			// 采纳条件从严：显著更短（≥2% 且 ≥8mil）才换，且不得新增换层。
			// 几 mil 的微优化不值得翻转束内拓扑（近等长的备选往往上下翻飞），
			// 更不允许重布把原本单层走通的网络逼出过孔。
			if (!ok || newLen > savedLen - Math.max(8, savedLen * 0.02) || newViaCount > savedVias.length) {
				// 撤掉重布尝试注册的动态障碍（尝试失败时本就没注册，过滤是无害空操作），
				// 否则被否决的走线会以"幽灵障碍"的身份挤占后续网络的布线空间。
				this.dynamicObstacles = this.dynamicObstacles.filter(o => o.net !== name);
				this.netRendered.set(name, savedPrims);
				this.plannedVias = this.plannedVias.filter(v => v.net !== name).concat(savedVias);
				this.addRenderedToObstacles(mergePrims(savedPrims));
				this.markAllEdgesDone(net);
				// 撕网时该网过孔的动态障碍一并被移除，回滚需重新注册
				for (const v of savedVias) {
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
						r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
					});
				}
				if (!this.routedOrder.includes(name)) this.routedOrder.push(name);
				this.log(`网络 ${name} 优化未采纳（${ok ? newLen.toFixed(0) : '失败'} vs ${savedLen.toFixed(0)} mil），保留原走线`, 'info');
				// 画布还停留在刚被否决的重布结果上（routeNetEdges 已实时写入）：
				// 把原走线写回去，画布与引擎状态保持一致
				this.callbacks.onNetUpdate?.(name, mergePrims(savedPrims), savedVias, true, this.padProgress(net));
			}
		}
		this.progress(this.routedPct(networks), `优化完成：已布通 ${this.routedOrder.length}/${networks.length}`);
	},

	/**
	 * J/H 引擎结果的后处理入口（多引擎架构）：外部引擎（内置自动布线等）
	 * 的走线读回后，登记障碍并逐网做拉紧（tauten）+ 圆润（smoothCorners）
	 * —— 让三个引擎的产物共享同一套形态优化管线。
	 *
	 * 输入的 prims 直接来自画布读回（pcb_PrimitiveLine/Arc.getAll 按 net
	 * 分组），vias 同理。处理在内存完成，调用方负责回写画布。
	 */
	async postProcessImportedNets(
		this: PlanningEngine,
		entries: Array<{ name: string; prims: RenderedPrim[]; vias: PlannedVia[] }>,
		drc: DRCRules,
		allPads: EnginePad[],
		baseWorld?: RBObstacle[],
		onLog?: (message: string, level: string) => void,
		onNet?: (name: string, prims: RenderedPrim[], vias: PlannedVia[]) => void | Promise<void>,
		isCancelled?: () => boolean,
	): Promise<Array<{ name: string; prims: RenderedPrim[]; vias: PlannedVia[]; changed: boolean }>> {
		this.drc = drc;
		this.allPads = allPads;
		this.callbacks = { onLog, isCancelled };
		this.planOptions = { connectivityFirst: true, optimize: false };
		// 并排焊盘行信息：rowEscapeRoute（排内垂直出线预留）依赖。主线在
		// 排序期顺带构建，后处理独立补建——否则 0.5mm 排里的重解边全部
		// 无路（LED7 实测：走廊零障碍仍边无解 = 中心被邻盘净距圈吞没）
		this.rowInfo.clear();
		{
			const byNetPads = new Map<string, EnginePad[]>();
			for (const p of allPads) {
				const arr = byNetPads.get(p.net);
				if (arr) arr.push(p); else byNetPads.set(p.net, [p]);
			}
			this.prioritizeRowInteriorPads(
				[...byNetPads.values()].map(ps => ({ net: { name: ps[0].net, pads: ps }, tier: 1 })));
		}
		this.netRendered.clear();
		this.edgeSoloCache.clear();
		this.gridCellCache.clear();
		this.gridFailCache.clear();
		// 世界 = 全画布静态铜（其它网焊盘/走线/铺铜/板框，调用方收集）+ 导入铜皮。
		// 缺静态世界时重解路径会合法地压上排除网/邻网铜皮（case9 实测 SMD Pad
		// to Track 39 处的真凶）。
		// 坐标非法的障碍（画布多边形脏点 → undefined/NaN 圆心）直接剔除：
		// 去重键要做 toFixed，脏障碍会让整个拉紧流程崩掉（实测 case9）。
		const rawWorld = baseWorld ?? [];
		const world = rawWorld.filter(o => !!o && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r));
		if (world.length !== rawWorld.length) {
			this.log(`静态世界剔除 ${rawWorld.length - world.length} 个坐标非法的障碍（画布几何脏点）`, 'warn');
		}
		this.dynamicObstacles = world;
		// 网格兜底预算池：主线 plan() 里按整轮预算切分，后处理独立成池
		//（gridFallbackEdge 见 0 直接放弃，重解的密集焊盘边就全靠它了）。
		// 拉紧菜单是用户显式等待的场景：池给足（J/H 画布实测 20s 池只够
		// ~10 条失败边，37 个边无解里大半是池耗尽假象）。
		this.gridBudgetMs = Number((globalThis as any).__RB_TIGHTEN_GRID_MS__) || 90000;
		this.plannedVias = [];
		this.routedEdges.clear();
		this.routedOrder = [];
		const out: Array<{ name: string; prims: RenderedPrim[]; vias: PlannedVia[]; changed: boolean }> = [];
		// 先登记全部铜皮为障碍（后处理的拉紧/圆润要看到其它网的铜皮），
		// 并按网记账——拉紧某网时把它的旧几何摘出世界（旧路不挡新路）。
		const obsByNet = new Map<string, RBObstacle[]>();
		for (const e of entries) {
			this.netRendered.set(e.name, e.prims);
			this.plannedVias.push(...e.vias);
			const mark = this.dynamicObstacles.length;
			if (e.prims.length) this.addRenderedToObstacles(mergePrims(e.prims));
			// 导入过孔也要入世界：后续网的重解若看不见异网过孔，走线会直接
			// 压上过孔铜环（拉紧菜单实测 Track to Via 违规的真凶之一）。
			for (const v of e.vias) this.dynamicObstacles.push(this.viaObstacleOf(v));
			obsByNet.set(e.name, this.dynamicObstacles.slice(mark));
		}
		// 从最短导线组开始拉直：短网纠缠少、先定形，长网在稳定世界上重解
		const order = [...entries].sort((a, b) => renderedLength(a.prims) - renderedLength(b.prims));
		let adoptedN = 0, tautenN = 0;
		const failHist = new Map<string, number>();
		for (const e of order) {
			if (this.checkCancelled()) break;
			const before = renderedLength(e.prims);
			let prims = e.prims;
			let vias = e.vias;
			try {
				// 1) 摘除本网旧几何与旧过孔
				const own = new Set(obsByNet.get(e.name) ?? []);
				this.dynamicObstacles = this.dynamicObstacles.filter(o => !own.has(o));
				this.plannedVias = this.plannedVias.filter(v => v.net !== e.name);
				// 2) 真拉紧：可视图逐边重解（跨层边走过孔换层链；
				//    更短且全量复验通过才采纳）
				let adopted: { prims: RenderedPrim[]; vias: PlannedVia[] } | null = null;
				try {
					adopted = await this.resolveImportedNet(e.name, e.vias);
				} catch { adopted = null; }
				if (adopted) {
					prims = adopted.prims;
					vias = adopted.vias;
					adoptedN++;
				} else {
					// 3) 退回隔点拉直（Manhattan 折线删得动的地方有限）
					this.tautenNet(e.name);
					prims = this.netRendered.get(e.name) ?? e.prims;
					tautenN++;
					failHist.set(this.resolveFail || '异常', (failHist.get(this.resolveFail || '异常') ?? 0) + 1);
				}
				// 4) 圆润（拐角切线圆弧）
				const smoothed = this.smoothCorners(mergePrims(prims), e.name);
				if (renderedLength(smoothed) <= renderedLength(prims) + 0.5) prims = smoothed;
				// 4.5) 终态守卫：段级门只校验候选段，合并/圆润之后必须整网
				// 复检——实测 +5V 重解后整网压上 55×53mil 的 GND 大焊盘
				//（EDA 报 SMD Pad to Track d=0），段级计数因形状/合并漏检。
				// 终态焊盘违规比原几何多 → 整个网回退原几何（宁可不拉紧）
				if (this.countPadViolations(prims, e.name) > this.countPadViolations(e.prims, e.name)) {
					prims = e.prims;
					vias = e.vias;
				}
			} catch { /* 后处理失败保留原几何（外部引擎产物已可用） */ }
			// 5) 登记最终形态为障碍（后续网的拉紧要看到本网的最终位置）
			this.netRendered.set(e.name, prims);
			if (prims.length) this.addRenderedToObstacles(mergePrims(prims));
			for (const v of vias) this.dynamicObstacles.push(this.viaObstacleOf(v));
			this.plannedVias.push(...vias);
			// 逐网回调：调用方实时上画布（拉紧过程动态可见）
			if (onNet) await onNet(e.name, prims, vias);
			out.push({ name: e.name, prims, vias, changed: renderedLength(prims) < before - 0.5 });
		}
		this.log(`后处理：真拉紧采纳 ${adoptedN} 网 / 隔点拉直 ${tautenN} 网（共 ${order.length}）`, 'info');
		this.log(`段级重解：尝试 ${this.runStats.tried} 段 / 采纳 ${this.runStats.adopted}（其中修复 ${this.runStats.repaired}）/ 近直线跳过 ${this.runStats.skipped} / 无解 ${this.runStats.noPath}`, 'info');
		if (failHist.size) {
			this.log(`重解未采纳：${[...failHist.entries()].map(([k, n]) => `${k}×${n}`).join('，')}`, 'info');
		}
		return out;
	},

};

export function installPostMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
