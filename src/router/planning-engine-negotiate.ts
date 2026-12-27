/**
 * planning-engine / negotiate 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		computeNetRipSet(net: { name: string; pads: EnginePad[] }, hist: Map<string, number>, padCount: Map<string, number>, deadline: number): Promise<string[] | null>;
		negotiateNet(net: { name: string; pads: EnginePad[] }, networks: Array<{ name: string; pads: EnginePad[] }>, hist: Map<string, number>, padCount: Map<string, number>, deadline: number, ripCache?: Map<string, string[] | null>, swapHist?: Map<string, number>): Promise<0 | 1 | 2>;
		pfTentativeRoute(net: { name: string; pads: EnginePad[] }, hist: Map<string, number>, deadline: number): Promise<boolean>;
		pfOverlapsOther(name: string, legalNets: Set<string>): boolean;
		pathfinderPhase(networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void>;
		pfZonePhase(networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void>;
		negotiateCluster(group: Array<{ name: string; pads: EnginePad[] }>, networks: Array<{ name: string; pads: EnginePad[] }>, hist: Map<string, number>, padCount: Map<string, number>, deadline: number, ripCache?: Map<string, string[] | null>, extraBlockers?: string[]): Promise<boolean>;
	}
}

const methods = {
	/**
	 * 让路集合：缺失边在「异网铜皮只计罚分、不硬挡」的罚分网格上求
	 * 「撕谁最便宜」的路径（网格表示不了的边回退可视图独走路径），
	 * 返回需要让路的网络名（升序）。null = 某条缺失边在洁净世界里都
	 * 无路（不是拥挤问题，协商帮不上）。
	 */
	async computeNetRipSet(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		hist: Map<string, number>,
		padCount: Map<string, number>,
		deadline: number,
	): Promise<string[] | null> {
		const __nd = !!(globalThis as any).__RB_NEG_DEBUG__;
		const edges = this.computeMST(net.pads);
		const done = this.routedEdges.get(net.name) ?? new Set<string>();
		const missing = edges.filter(([si, di]) => !done.has(`${net.pads[si].id}->${net.pads[di].id}`));
		if (!missing.length) return [];

		// 硬障碍 = 静态 + 焊盘 + 非走线类动态障碍；罚分障碍 = 异网走线/过孔
		const hard: RBObstacle[] = [...this.staticObstacles, ...this.padObstacles(this.allPads, net.name)];
		const soft: RBObstacle[] = [];
		for (const o of this.dynamicObstacles) {
			const g = o.group ?? '';
			if (o.net && o.net !== net.name && (g.startsWith('trk:') || g.startsWith('via:'))) soft.push(o);
			else hard.push(o);
		}
		const penaltyOf = (n: string): number => {
			const routed = this.routedOrder.includes(n);
			// 已布通网拆了要重布（代价随焊盘数涨）；残段网本来就是失败网，便宜
			//（h² 平方放大在 PF 里证伪：墙网走廊几何强制，梯度无效 —— 这里
			// 保持线性，回归验证过的 v0.0.125 形状）
			const base = routed ? 70 + 12 * (padCount.get(n) ?? 4) : 25;
			return base * (1 + (hist.get(n) ?? 0));
		};
		const layers = this.hasBottomLayer ? [1, 2] : [1];
		const gridCell = Number((globalThis as any).__RB_GRID_CELL__) || 4;
		const crossed = new Set<string>();
		for (const [si, di] of missing) {
			if (this.checkCancelled() || Date.now() > deadline) return null;
			const src = net.pads[si], dst = net.pads[di];
			const res = await gridRoute({
				src: { x: src.x, y: src.y },
				dst: { x: dst.x, y: dst.y },
				srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
				dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
				srcReleases: this.padReleases(src, gridCell),
				dstReleases: this.padReleases(dst, gridCell),
				srcPadLayers: this.padLayers(src),
				dstPadLayers: this.padLayers(dst),
				obstacles: hard,
				penaltyObstacles: soft,
				penaltyOf,
				net: net.name,
				layers,
				cell: gridCell,
				viaCostMil: Math.max(150, this.maxW() * 22),
				...this.gridViaExtras(),
				viaInPad: this.allowViaInPad,
				budgetMs: 1500,
				isCancelled: () => this.checkCancelled(),
			});
			if (!res.ok) {
				// 网格表示不了的边（0.5mm 连接器排的出线、长焊盘端点）：洁净板
				// 逐网扫描实测这类边只有可视图链能解。改用「可视图独走路径」
				//（只避静态障碍+焊盘）求让路集合：路径压到的异网走线/过孔即需撕
				const solo = await this.soloEdgeCrossing(src, dst, net.name, soft);
				if (!solo) {
					if (__nd) this.log(`[neg] ${net.name} ${src.id}→${dst.id} 网格与独走都无路（${res.debug ?? ''}）`, 'info');
					return null;
				}
				for (const c of solo.crossed) crossed.add(c);
				continue;
			}
			for (const c of res.crossed ?? []) crossed.add(c);
		}
		return [...crossed].filter(n => n !== net.name).sort();
	},

	/**
	 * 单网协商动作。返回 0=拒绝（回滚），1=严格增益采纳，2=换位采纳
	 *（布通数持平、目标进一网掉一网 —— 乒乓死锁的信号，调用方据此升级
	 * 集群协商）。
	 */
	async negotiateNet(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		networks: Array<{ name: string; pads: EnginePad[] }>,
		hist: Map<string, number>,
		padCount: Map<string, number>,
		deadline: number,
		ripCache?: Map<string, string[] | null>,
		swapHist?: Map<string, number>,
	): Promise<0 | 1 | 2> {
		const __nd = !!(globalThis as any).__RB_NEG_DEBUG__;
		// 让路集缓存（本轮内有效，采纳即作废由调用方清表）
		let rip0 = ripCache?.get(net.name);
		if (rip0 === undefined) {
			rip0 = await this.computeNetRipSet(net, hist, padCount, deadline);
			ripCache?.set(net.name, rip0);
		}
		if (rip0 === null) return 0;
		const rip = rip0;
		const maxRip = Number((globalThis as any).__RB_NEG_MAXRIP__) || 10;
		if (rip.length > maxRip) {
			if (__nd) this.log(`[neg] ${net.name} 需让路 ${rip.length} 网（>${maxRip}），跳过`, 'info');
			for (const c of rip) hist.set(c, (hist.get(c) ?? 0) + 0.5);
			return 0;
		}

		const savedOrder = [...this.routedOrder];
		const snap = this.snapshotNets([net.name, ...rip]);
		const before = this.routedOrder.length;
		for (const c of rip) this.ripupNet(c);
		// 单次协商限时：case12 实测一次动作吃 23s，整段协商只够试 1 个网。
		// 本网 + 每个被撕网各自封顶（__RB_NEG_NET_MS__，缺省 5s），超时即按
		// 「无净增益」回滚 —— 便宜地多试几个网，比在一个网上死磕划算。
		const perNet = Number((globalThis as any).__RB_NEG_NET_MS__) || 5000;
		const capAt = (): number => Math.min(deadline, Date.now() + perNet);
		await this.routeNetEdges(net, 'full', capAt());
		// 被撕网：先布焊盘少的（好安置），两焊盘网失败再试换层兜底
		const ripNets = rip.map(c => networks.find(x => x.name === c)).filter((x): x is { name: string; pads: EnginePad[] } => !!x)
			.sort((a, b) => a.pads.length - b.pads.length);
		for (const rn of ripNets) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			const ok = await this.routeNetEdges(rn, 'full', capAt());
			if (!ok && rn.pads.length === 2 && Date.now() < deadline) await this.tryViaFallback(rn);
		}
		// 换位接受：总数持平但目标网布通（恰有一个被撕网掉出）也采纳 ——
		// PathFinder 式换位迭代。掉出的网带历史罚分，并**趁热立即重布**
		//（它的旧走廊刚被腾出来，此刻成功率最高；等下一轮世界又变了）。
		const targetGained = this.routedOrder.includes(net.name);
		const lost = savedOrder.filter(n => !this.routedOrder.includes(n));
		let after = this.routedOrder.length;
		if (after > before || (targetGained && after === before && lost.length === 1)) {
			if (after === before) {
				hist.set(lost[0], (hist.get(lost[0]) ?? 0) + 0.5);
				// 换位历史：进出双方都是时间互锁的参与者（集群升级的选组依据）
				if (swapHist) {
					swapHist.set(lost[0], (swapHist.get(lost[0]) ?? 0) + 1);
					swapHist.set(net.name, (swapHist.get(net.name) ?? 0) + 1);
				}
				const ln = networks.find(x => x.name === lost[0]);
				if (ln && !this.checkCancelled() && Date.now() < deadline) {
					// 趁热重布给双倍单网上限：掉出网救不回是换位的常态失败模式
					//（case9 实测 P01/+5V 掉出后 5s 不够），旧走廊刚腾出值得多等
					await this.routeNetEdges(ln, 'full', Math.min(deadline, Date.now() + perNet * 2));
					after = this.routedOrder.length;
				}
			}
			this.log(`拥挤协商：${net.name} 让路 [${rip.join(', ') || '无'}]，布通 ${before} → ${after}${lost.length ? `（掉出：${lost.join(', ')}${after > before ? '，已救回' : ''}）` : ''}`, 'success');
			return after === before ? 2 : 1;
		}
		// 回滚 + 历史罚分：反复卡在同一批网上时让 A* 学会绕开它们
		this.restoreNets(snap, savedOrder, networks);
		for (const c of rip) hist.set(c, (hist.get(c) ?? 0) + 1);
		if (__nd) this.log(`[neg] ${net.name} 让路 [${rip.join(', ')}] 无净增益（${before}→${after}），回滚`, 'info');
		return 0;
	},

	/**
	 * 软提交缺失边：硬障碍只剩静态+焊盘（异网铜皮全软化计罚分），过孔
	 * 只查焊盘净距与同网孔距（绝对 DRC），跨网重叠交给阶段末清判。
	 * 提交即入账 netRendered/plannedVias/动态障碍 —— 后续意向路径看得见
	 * 先行的重叠态，历史罚分逼惯犯走廊让位。
	 */
	async pfTentativeRoute(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		hist: Map<string, number>,
		deadline: number,
	): Promise<boolean> {
		const edges = this.computeMST(net.pads);
		const done = this.routedEdges.get(net.name) ?? new Set<string>();
		const edgeKey = (si: number, di: number) => `${net.pads[si].id}->${net.pads[di].id}`;
		const missing = edges.filter(([si, di]) => !done.has(edgeKey(si, di)));
		if (!missing.length) return true;
		const gridCell = Number((globalThis as any).__RB_GRID_CELL__) || 4;
		const layers = this.hasBottomLayer ? [1, 2] : [1];
		// 历史平方放大（与协商罚分同款）：逼惯犯走廊让位的梯度
		const penaltyOf = (n: string): number => {
			const h = hist.get(n) ?? 0;
			return (40 + 8 * (this.allPads.filter(p => p.net === n).length)) * (1 + h) * (1 + h * 0.5);
		};
		let anyCommitted = false;
		for (const [si, di] of missing) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			const src = net.pads[si], dst = net.pads[di];
			const t0 = Date.now();
			const res = await gridRoute({
				src: { x: src.x, y: src.y },
				dst: { x: dst.x, y: dst.y },
				srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
				dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
				srcReleases: this.padReleases(src, gridCell),
				dstReleases: this.padReleases(dst, gridCell),
				srcPadLayers: this.padLayers(src),
				dstPadLayers: this.padLayers(dst),
				obstacles: [...this.staticObstacles, ...this.padObstacles(this.allPads, net.name)],
				penaltyObstacles: this.dynamicObstacles,
				penaltyOf,
				net: net.name,
				layers,
				cell: gridCell,
				viaCostMil: Math.max(150, this.maxW() * 22),
				...this.gridViaExtras(),
				viaInPad: this.allowViaInPad,
				budgetMs: Math.min(2500, Math.max(600, deadline - Date.now())),
				isCancelled: () => this.checkCancelled(),
			});
			this.gridBudgetMs -= Date.now() - t0;
			if (!res.ok || !res.prims.length) {
				// 网格无解的边（LCD 排：洁净板网格无解、可视图独走可解）——
				// 意向路由回退独走路径（同「洁净世界」口径，跨网重叠清判结算）
				const soft = this.dynamicObstacles;
				const solo = await this.soloEdgeCrossing(src, dst, net.name, soft);
				if (!solo) continue;
				const rds = this.netRendered.get(net.name) ?? [];
				rds.push(...solo.prims);
				this.netRendered.set(net.name, rds);
				this.addRenderedToObstacles(solo.prims);
				this.plannedVias.push(...solo.vias);
				for (const v of solo.vias) {
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
						r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: net.name, layer: undefined, group: `via:${net.name}:${v.x},${v.y}`, noPrune: true,
					});
				}
				done.add(edgeKey(si, di));
				anyCommitted = true;
				for (const c of solo.crossed) hist.set(c, (hist.get(c) ?? 0) + 0.5);
				continue;
			}
			// 软提交：跨网重叠放行；焊盘净距与同网孔距仍是绝对口径
			const vs = this.netVia(net.name);
			const viaDia = vs.dia;
			const viaHole = vs.hole;
			const needVV = viaHole + (this.drc.holeToHoleMil ?? 12) + 0.2;
			const newVias: PlannedVia[] = [];
			let viaOk = true;
			for (const v of res.vias) {
				if (!this.viaPadClear(v.x, v.y, viaDia / 2, net.name)) { viaOk = false; break; }
				for (const w of [...this.plannedVias.filter(x => x.net === net.name), ...newVias]) {
					if (Math.hypot(w.x - v.x, w.y - v.y) < needVV) { viaOk = false; break; }
				}
				if (!viaOk) break;
				newVias.push({ net: net.name, x: v.x, y: v.y, dia: viaDia, hole: viaHole });
			}
			if (!viaOk) continue;
			const prims: RenderedPrim[] = res.prims.map(p => p.kind === 'line'
				? { kind: 'line' as const, net: net.name, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 }
				: { kind: 'arc' as const, net: net.name, layer: p.layer, cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep });
			const rds = this.netRendered.get(net.name) ?? [];
			rds.push(...prims);
			this.netRendered.set(net.name, rds);
			this.addRenderedToObstacles(prims);
			this.plannedVias.push(...newVias);
			for (const v of newVias) {
				this.dynamicObstacles.push({
					id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
					r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
					net: net.name, layer: undefined, group: `via:${net.name}:${v.x},${v.y}`, noPrune: true,
				});
			}
			done.add(edgeKey(si, di));
			anyCommitted = true;
			// 历史罚分：被本路径压到的网（含过孔落点）下轮更想绕开
			for (const c of res.crossed ?? []) hist.set(c, (hist.get(c) ?? 0) + 0.5);
		}
		this.routedEdges.set(net.name, done);
		this.pfTentative.add(net.name);
		return anyCommitted;
	},

	/** 跨网铜皮搭接检测（清判用）：本网任一图元与**已合法世界**的铜皮重叠即为脏 */
	pfOverlapsOther(this: PlanningEngine, name: string, legalNets: Set<string>): boolean {
		const w = this.maxW();
		const mine = this.netRendered.get(name) ?? [];
		const myVias = this.plannedVias.filter(v => v.net === name);
		for (const other of legalNets) {
			if (other === name) continue;
			const op = this.netRendered.get(other) ?? [];
			if (!op.length) continue;
			const ov = this.plannedVias.filter(v => v.net === other);
			for (const p of mine) {
				if (p.kind !== 'line') continue;
				const pminx = Math.min(p.x1!, p.x2!) - w, pmaxx = Math.max(p.x1!, p.x2!) + w;
				const pminy = Math.min(p.y1!, p.y2!) - w, pmaxy = Math.max(p.y1!, p.y2!) + w;
				const midX = (p.x1! + p.x2!) / 2, midY = (p.y1! + p.y2!) / 2;
				for (const q of op) {
					if (q.kind !== 'line' || q.layer !== p.layer) continue;
					if (pmaxx < Math.min(q.x1!, q.x2!) || pminx > Math.max(q.x1!, q.x2!)) continue;
					if (pmaxy < Math.min(q.y1!, q.y2!) || pminy > Math.max(q.y1!, q.y2!)) continue;
					if (pointSegDist(midX, midY, q.x1!, q.y1!, q.x2!, q.y2!) <= w) return true;
					if (pointSegDist(p.x1!, p.y1!, q.x1!, q.y1!, q.x2!, q.y2!) <= w) return true;
					if (pointSegDist(p.x2!, p.y2!, q.x1!, q.y1!, q.x2!, q.y2!) <= w) return true;
				}
				for (const v of ov) {
					if (v.x < pminx || v.x > pmaxx || v.y < pminy || v.y > pmaxy) continue;
					if (Math.hypot(v.x - midX, v.y - midY) <= (v.dia || 24) / 2 + w / 2) return true;
					if (Math.hypot(v.x - p.x1!, v.y - p.y1!) <= (v.dia || 24) / 2 + w / 2) return true;
					if (Math.hypot(v.x - p.x2!, v.y - p.y2!) <= (v.dia || 24) / 2 + w / 2) return true;
				}
			}
			for (const v of myVias) {
				for (const q of op) {
					if (q.kind !== 'line') continue;
					if (pointSegDist(v.x, v.y, q.x1!, q.y1!, q.x2!, q.y2!) <= (v.dia || 24) / 2 + w / 2) return true;
				}
			}
		}
		return false;
	},

	/**
	 * PathFinder 相位：软提交意向 → 迭代（历史罚分驱动换位）→ 清判。
	 * 清判按提交顺序贪心：与「已合法世界」无重叠的意向网转正；重叠网用
	 * 标准严格口径重布一次，仍不行则拆除（回到失败网，残段语义）。
	 */
	async pathfinderPhase(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void> {
		const iters = Number((globalThis as any).__RB_PF_ITERS__) || 3;
		const hist = new Map<string, number>();
		this.gridBudgetMs = Math.max(this.gridBudgetMs, 60_000);
		// 快照整个合法世界：原合法网清判不达标时恢复原状 —— 相位绝不净损失
		const legalNames = [...this.routedOrder];
		const worldSnap = this.snapshotNets(legalNames);
		const savedOrder = [...this.routedOrder];
		this.pfTentative.clear();
		for (let it = 0; it < iters; it++) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			// 全网络重布（真正的 PathFinder）：pending 优先，其后按历史罚分降序
			//（惯犯走廊先动）。合法网也参战 —— 只让失败网换道、占走廊者永远
			// 不动，墙就永远在（v0-v4 的核心教训）。
			const all = [...networks].sort((a, b) => {
				const pa = this.routedOrder.includes(a.name) || this.pfTentative.has(a.name) ? 1 : 0;
				const pb = this.routedOrder.includes(b.name) || this.pfTentative.has(b.name) ? 1 : 0;
				return pa - pb || (hist.get(b.name) ?? 0) - (hist.get(a.name) ?? 0) ||
					this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
			});
			let rerouted = 0;
			for (const net of all) {
				if (this.checkCancelled() || Date.now() > deadline) break;
				this.ripupNetInternal(net.name, true);
				if (await this.pfTentativeRoute(net, hist, deadline)) rerouted++;
			}
			this.log(`PathFinder 第 ${it + 1} 轮：全网重布 ${rerouted}/${all.length}（tentative ${this.pfTentative.size}）`, 'info');
		}
		// ── 清判（两阶段）：原合法网先审（有快照兜底 + 走廊优先权），
		// pending 网后审（转正/重布/拆除）。严格口径 = EDA 真实要求。
		const legal = new Set<string>();
		let keptLegal = 0, restoredLegal = 0, promoted = 0, rerouted = 0, demoted = 0;
		for (const name of legalNames) {
			if (this.checkCancelled() || Date.now() > this.planDeadline - 5_000) break;
			const net = networks.find(n => n.name === name);
			if (!net) { legal.add(name); continue; }
			const prims = this.netRendered.get(name) ?? [];
			const vias = this.plannedVias.filter(v => v.net === name);
			const complete = (this.computeMST(net.pads)).every(([si, di]) =>
				(this.routedEdges.get(name) ?? new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
			const routedSet = new Set(legal);
			const strictObs = this.dynamicObstacles.filter(o => !o.net || routedSet.has(o.net));
			let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
			if (ok) {
				for (const v of vias) {
					if (this.viaPadClear(v.x, v.y, v.dia / 2, name) &&
						this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name)) continue;
					// 意向过孔落点微移复活（罚分网格的落点粗于引擎精细放置）：
					// 16 方向 × 0.4~3.0mil，衔接线端点同步平移（与提交链微移同款）
					let placed = false;
					const primsArr = this.netRendered.get(name) ?? [];
					const incident = primsArr.filter(p => p.kind === 'line' && this.primEndsNear(p, v.x, v.y, 1.0));
					if (incident.length && incident.every(p => p.kind === 'line')) {
						for (const dist of [0.4, 0.8, 1.2, 1.8, 2.4, 3.0]) {
							for (let k = 0; k < 16 && !placed; k++) {
								const a = (k * Math.PI) / 8;
								const nx = v.x + Math.cos(a) * dist, ny = v.y + Math.sin(a) * dist;
								if (!this.viaPadClear(nx, ny, v.dia / 2, name) ||
									!this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name)) continue;
								let swept = false;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
									const sx = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? nx : ox;
									const sy = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? ny : oy;
									const tx = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? nx : ex;
									const ty = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? ny : ey;
									if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) { swept = true; break; }
								}
								if (swept) continue;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0) { p.x1 = nx; p.y1 = ny; }
									else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0) { p.x2 = nx; p.y2 = ny; }
								}
								v.x = nx; v.y = ny;
								placed = true;
							}
							if (placed) break;
						}
					}
					if (!placed) { ok = false; break; }
				}
			}
			if (!ok) {
				// 撕掉重布一次（严格口径、5s）；再不行恢复快照原状（原网必达标）
				this.ripupNetInternal(name, true);
				ok = await this.routeNetEdges(net, 'full', Math.min(this.planDeadline - 5_000, Date.now() + 5_000));
				if (!ok) {
					const sv = worldSnap.get(name);
					this.ripupNetInternal(name, true);
					if (sv && sv.prims.length) {
						this.netRendered.set(name, [...sv.prims]);
						this.addRenderedToObstacles(mergePrims(sv.prims));
					}
					this.routedEdges.set(name, new Set(sv?.doneEdges ?? []));
					this.plannedVias = this.plannedVias.filter(v => v.net !== name).concat(sv?.vias ?? []);
					for (const v of (sv?.vias ?? [])) {
						this.dynamicObstacles.push({
							id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
							r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
							net: name, layer: undefined, group: `via:${name}:${v.x},${v.y}`, noPrune: true,
						});
					}
					restoredLegal++;
				} else {
					rerouted++;
				}
			} else {
				keptLegal++;
			}
			legal.add(name);
			if (!this.routedOrder.includes(name)) this.routedOrder.push(name);
		}
		// pending 网：与合法世界无冲突的意向转正，否则重布/拆除
		for (const name of [...this.pfTentative]) {
			if (this.checkCancelled() || Date.now() > this.planDeadline - 5_000) break;
			if (legal.has(name) || this.routedOrder.includes(name)) continue;
			const net = networks.find(n => n.name === name);
			if (!net) continue;
			const prims = this.netRendered.get(name) ?? [];
			const vias = this.plannedVias.filter(v => v.net === name);
			const complete = (this.computeMST(net.pads)).every(([si, di]) =>
				(this.routedEdges.get(name) ?? new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
			const routedSet = new Set(legal);
			const strictObs = this.dynamicObstacles.filter(o => !o.net || routedSet.has(o.net));
			let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
			if (ok) {
				for (const v of vias) {
					if (this.viaPadClear(v.x, v.y, v.dia / 2, name) &&
						this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name)) continue;
					// 意向过孔落点微移复活（罚分网格的落点粗于引擎精细放置）：
					// 16 方向 × 0.4~3.0mil，衔接线端点同步平移（与提交链微移同款）
					let placed = false;
					const primsArr = this.netRendered.get(name) ?? [];
					const incident = primsArr.filter(p => p.kind === 'line' && this.primEndsNear(p, v.x, v.y, 1.0));
					if (incident.length && incident.every(p => p.kind === 'line')) {
						for (const dist of [0.4, 0.8, 1.2, 1.8, 2.4, 3.0]) {
							for (let k = 0; k < 16 && !placed; k++) {
								const a = (k * Math.PI) / 8;
								const nx = v.x + Math.cos(a) * dist, ny = v.y + Math.sin(a) * dist;
								if (!this.viaPadClear(nx, ny, v.dia / 2, name) ||
									!this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name)) continue;
								let swept = false;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
									const sx = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? nx : ox;
									const sy = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? ny : oy;
									const tx = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? nx : ex;
									const ty = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? ny : ey;
									if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) { swept = true; break; }
								}
								if (swept) continue;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0) { p.x1 = nx; p.y1 = ny; }
									else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0) { p.x2 = nx; p.y2 = ny; }
								}
								v.x = nx; v.y = ny;
								placed = true;
							}
							if (placed) break;
						}
					}
					if (!placed) { ok = false; break; }
				}
			}
			if (ok) {
				if (!this.routedOrder.includes(name)) this.routedOrder.push(name);
				legal.add(name);
				promoted++;
				continue;
			}
			this.ripupNetInternal(name, true);
			this.pfTentative.delete(name);
			if (await this.routeNetEdges(net, 'full', Math.min(this.planDeadline - 5_000, Date.now() + 5_000))) {
				legal.add(name);
				rerouted++;
			} else {
				demoted++;
			}
		}
		this.pfTentative.clear();
		this.log(`PathFinder 清判：合法保持 ${keptLegal}，恢复原状 ${restoredLegal}，转正 ${promoted}，重布 ${rerouted}，拆除 ${demoted}`, promoted || rerouted ? 'success' : 'info');
	},

	/**
	 * 冲突区限定版 PathFinder（__RB_PF_ZONE__=N 时替代全量版）：
	 * 只让「pending 网 + 被它们压到的合法网」进战区（cap N，实测 ~10-14 网），
	 * 战区内全网每轮重布（收敛力完整），区外冻结为合法背景。每轮成本
	 * 10-14s（对比全量版 40s）—— 4-5 轮装进 80s 窗口，结构性超支的解法。
	 * 原合法战区网有快照兜底：清判不达标恢复原状，相位绝不净损失。
	 */
	async pfZonePhase(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void> {
		const iters = Number((globalThis as any).__RB_PF_ITERS__) || 5;
		const zoneCap = Number((globalThis as any).__RB_PF_ZONE__) || 14;
		const hist = new Map<string, number>();
		this.gridBudgetMs = Math.max(this.gridBudgetMs, 45_000);
		const pending0 = networks.filter(n => !this.routedOrder.includes(n.name) && this.allPads.filter(p => p.net === n.name).length > 1)
			.sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));
		if (!pending0.length) return;
		// 第 0 轮：只布 pending（软提交），用压越记录选出战区合法网
		this.pfTentative.clear();
		for (const net of pending0) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			await this.pfTentativeRoute(net, hist, deadline);
		}
		const crossedLegal = [...hist.entries()].filter(([n]) => this.routedOrder.includes(n))
			.sort((a, b) => b[1] - a[1]).slice(0, Math.max(4, zoneCap - pending0.length)).map(([n]) => n);
		const zone = new Set<string>([...pending0.map(n => n.name), ...crossedLegal]);
		const zoneLegalNames = crossedLegal.filter(n => this.routedOrder.includes(n));
		const zoneSnap = this.snapshotNets(zoneLegalNames);
		const savedOrder = [...this.routedOrder];
		this.log(`[pf-zone] 战区 ${zone.size} 网（pending ${pending0.length} + 被压合法 ${crossedLegal.length}）：${[...zone].join(', ')}`, 'info');
		// 迭代：战区全网重布（pending 优先，其后按历史罚分）
		for (let it = 0; it < iters; it++) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			const order = [...zone].map(n => networks.find(x => x.name === n)).filter((x): x is { name: string; pads: EnginePad[] } => !!x)
				.sort((a, b) => {
					const pa = this.routedOrder.includes(a.name) ? 1 : 0;
					const pb = this.routedOrder.includes(b.name) ? 1 : 0;
					return pa - pb || (hist.get(b.name) ?? 0) - (hist.get(a.name) ?? 0) ||
						this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
				});
			let moved = 0;
			for (const net of order) {
				if (this.checkCancelled() || Date.now() > deadline) break;
				this.ripupNetInternal(net.name, true);
				if (await this.pfTentativeRoute(net, hist, deadline)) moved++;
			}
			this.log(`PathFinder(zone) 第 ${it + 1} 轮：战区重布 ${moved}/${zone.size}`, 'info');
		}
		// 清判：冻结世界自动合法；战区网按「原合法优先」贪心严格结算
		const legal = new Set<string>(this.routedOrder.filter(n => !zone.has(n)));
		let kept = 0, restored = 0, promoted = 0, rerouted = 0, demoted = 0;
		const settleOne = async (name: string, snapshot?: Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>): Promise<void> => {
			if (this.checkCancelled() || Date.now() > this.planDeadline - 5_000) { legal.add(name); return; }
			const net = networks.find(n => n.name === name);
			if (!net) { legal.add(name); return; }
			const prims = this.netRendered.get(name) ?? [];
			const vias = this.plannedVias.filter(v => v.net === name);
			const complete = (this.computeMST(net.pads)).every(([si, di]) =>
				(this.routedEdges.get(name) ?? new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
			const routedSet = new Set(legal);
			const strictObs = this.dynamicObstacles.filter(o => !o.net || routedSet.has(o.net));
			let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
			if (ok) {
				for (const v of vias) {
					if (this.viaPadClear(v.x, v.y, v.dia / 2, name) &&
						this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name)) continue;
					// 意向过孔落点微移复活（罚分网格的落点粗于引擎精细放置）：
					// 16 方向 × 0.4~3.0mil，衔接线端点同步平移（与提交链微移同款）
					let placed = false;
					const primsArr = this.netRendered.get(name) ?? [];
					const incident = primsArr.filter(p => p.kind === 'line' && this.primEndsNear(p, v.x, v.y, 1.0));
					if (incident.length && incident.every(p => p.kind === 'line')) {
						for (const dist of [0.4, 0.8, 1.2, 1.8, 2.4, 3.0]) {
							for (let k = 0; k < 16 && !placed; k++) {
								const a = (k * Math.PI) / 8;
								const nx = v.x + Math.cos(a) * dist, ny = v.y + Math.sin(a) * dist;
								if (!this.viaPadClear(nx, ny, v.dia / 2, name) ||
									!this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name)) continue;
								let swept = false;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
									const sx = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? nx : ox;
									const sy = Math.hypot(ox - v.x, oy - v.y) < 1.0 ? ny : oy;
									const tx = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? nx : ex;
									const ty = Math.hypot(ex - v.x, ey - v.y) < 1.0 ? ny : ey;
									if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) { swept = true; break; }
								}
								if (swept) continue;
								for (const p of incident) {
									if (p.kind !== 'line') continue;
									if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0) { p.x1 = nx; p.y1 = ny; }
									else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0) { p.x2 = nx; p.y2 = ny; }
								}
								v.x = nx; v.y = ny;
								placed = true;
							}
							if (placed) break;
						}
					}
					if (!placed) { ok = false; break; }
				}
			}
			if (!ok) {
				this.ripupNetInternal(name, true);
				ok = await this.routeNetEdges(net, 'full', Math.min(this.planDeadline - 5_000, Date.now() + 4_000));
			}
			if (!ok && snapshot) {
				// 原合法战区网：恢复快照原状（走廊优先权，绝不净损失）
				this.ripupNetInternal(name, true);
				const sv = snapshot.get(name);
				if (sv && sv.prims.length) {
					this.netRendered.set(name, [...sv.prims]);
					this.addRenderedToObstacles(mergePrims(sv.prims));
				}
				this.routedEdges.set(name, new Set(sv?.doneEdges ?? []));
				this.plannedVias = this.plannedVias.filter(v => v.net !== name).concat(sv?.vias ?? []);
				for (const v of (sv?.vias ?? [])) {
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
						r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: name, layer: undefined, group: `via:${name}:${v.x},${v.y}`, noPrune: true,
					});
				}
				ok = true;
				restored++;
			}
			if (ok) {
				if (!this.routedOrder.includes(name)) this.routedOrder.push(name);
				legal.add(name);
				if (snapshot) kept++; else promoted++;
			} else {
				demoted++;
			}
		};
		for (const name of zoneLegalNames) await settleOne(name, zoneSnap);
		for (const name of [...this.pfTentative]) {
			if (legal.has(name)) continue;
			await settleOne(name);
		}
		this.pfTentative.clear();
		this.log(`PathFinder(zone) 清判：合法保持 ${kept}，恢复 ${restored}，转正 ${promoted}，重布 ${rerouted}，拆除 ${demoted}`, promoted || rerouted ? 'success' : 'info');
	},

	/**
	 * 集群协商：互为让路对象的一批失败网（ pairwise 协商里 A 布通挤掉 B、
	 * B 重来又挤掉 A 的死循环，case9 LCD 排 / case12 DVP 排的实测形态）
	 * 整体撕掉，按「缺边少先走」重排，再重布被连带撕掉的已布网。
	 * 采纳条件 = 整板布通数严格增加；否则整体回滚 + 历史罚分。
	 */
	async negotiateCluster(
		this: PlanningEngine,
		group: Array<{ name: string; pads: EnginePad[] }>,
		networks: Array<{ name: string; pads: EnginePad[] }>,
		hist: Map<string, number>,
		padCount: Map<string, number>,
		deadline: number,
		ripCache?: Map<string, string[] | null>,
		extraBlockers?: string[],
	): Promise<boolean> {
		const __nd = !!(globalThis as any).__RB_NEG_DEBUG__;
		// 成员让路集合并集（组内互让不算挡路者）
		const blockerHits = new Map<string, number>();
		// 换位历史的已布网强制入列（计数 2 优先于单次让路命中）：
		// 时间互锁的另一极 —— 本轮让路集里只有已布网时，互锁只能靠
		// 「谁被换出去过」还原（case9 LCD/P0x 墙的实测形态）
		for (const n of extraBlockers ?? []) {
			if (group.some(g => g.name === n)) continue;
			blockerHits.set(n, 2);
		}
		const members: Array<{ name: string; pads: EnginePad[] }> = [];
		for (const m of group) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			let rs = ripCache?.get(m.name);
			if (rs === undefined) {
				rs = await this.computeNetRipSet(m, hist, padCount, deadline);
				ripCache?.set(m.name, rs);
			}
			if (rs === null) continue;   // 该成员独走都无路，不进集群
			members.push(m);
			for (const r of rs) {
				if (group.some(g => g.name === r)) continue;
				blockerHits.set(r, (blockerHits.get(r) ?? 0) + 1);
			}
		}
		if (members.length < 2) return false;
		const maxBlockers = Number((globalThis as any).__RB_NEG_MAXRIP__) || 10;
		// 挡路者：被多个成员压到的优先（撕一个解放多个），再按焊盘少优先
		const blockers = [...blockerHits.entries()]
			.sort((a, b) => b[1] - a[1] || (padCount.get(a[0]) ?? 9) - (padCount.get(b[0]) ?? 9) || (a[0] < b[0] ? -1 : 1))
			.slice(0, maxBlockers)
			.map(([n]) => n);
		// 重排顺序在撕毁前定（部分铜皮多的网缺边少，先走当骨架）
		const ordered = [...members].sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));

		const savedOrder = [...this.routedOrder];
		const names = [...members.map(m => m.name), ...blockers];
		const snap = this.snapshotNets(names);
		const before = this.routedOrder.length;
		for (const n of names) this.ripupNet(n);
		const perNet = Number((globalThis as any).__RB_NEG_NET_MS__) || 5000;
		const capAt = (): number => Math.min(deadline, Date.now() + perNet);
		for (const m of ordered) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			await this.routeNetEdges(m, 'full', capAt());
		}
		const blockerNets = blockers.map(c => networks.find(x => x.name === c))
			.filter((x): x is { name: string; pads: EnginePad[] } => !!x)
			.sort((a, b) => a.pads.length - b.pads.length);
		for (const bn of blockerNets) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			const ok = await this.routeNetEdges(bn, 'full', capAt());
			if (!ok && bn.pads.length === 2 && Date.now() < deadline) await this.tryViaFallback(bn);
		}
		const after = this.routedOrder.length;
		if (after > before) {
			this.log(`拥挤协商(集群)：[${members.map(m => m.name).join(', ')}] 让路 [${blockers.join(', ') || '无'}]，布通 ${before} → ${after}`, 'success');
			return true;
		}
		this.restoreNets(snap, savedOrder, networks);
		for (const c of blockers) hist.set(c, (hist.get(c) ?? 0) + 1);
		if (__nd) this.log(`[neg] 集群 [${members.map(m => m.name).join(', ')}] 无净增益（${before}→${after}），回滚`, 'info');
		return false;
	},

};

export function installNegotiateMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
