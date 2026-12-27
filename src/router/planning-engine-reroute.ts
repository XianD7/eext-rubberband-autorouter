/**
 * planning-engine / reroute 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		tryBypassReroute(net: { name: string; pads: EnginePad[] }, blockerName: string, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<boolean>;
		tryHoistReroute(net: { name: string; pads: EnginePad[] }, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<boolean>;
		markAllEdgesDone(net: { name: string; pads: EnginePad[] }): void;
		netPendingEdges(net: { name: string; pads: EnginePad[] }): number;
		directEdgeRoute(src: EnginePad, dst: EnginePad, netName: string, layer: number, obs?: RBObstacle[], directOnly?: any, budgetMs?: any): Promise<RenderedPrim[] | null>;
		candidateEdgeRoute(src: EnginePad, dst: EnginePad, netName: string, layer: number, obs?: RBObstacle[]): Promise<RenderedPrim[] | null>;
		rowEscapeRoute(pad: EnginePad, other: EnginePad, row: { dx: number; dy: number; gap: number; depth: number }, netName: string, layer: number, asDst?: any): Promise<RenderedPrim[] | null>;
		logEdgeBlockers(src: EnginePad, dst: EnginePad, netName: string): void;
		exitHugsRow(first: RenderedPrim, pad: EnginePad, row: { dx: number; dy: number }): boolean;
	}
}

const methods = {
	/**
	 * 「借道」重排：挡路网只拆**本网独走路径上的那一段**，本网走过去后把
	 * 挡路网的断口在原地重新接上。
	 *
	 * 整网重排在密板上经常无处可去（长网要整体搬家，搬不动 → 整场回滚，
	 * 这是占满局部最小值的典型形态）；而断口重连只是「两个切口之间的局部
	 * 布线」，成功率高一个量级。安全约束与其它拆网动作一致：挡路网拆段后
	 * 接不回就整体回滚，绝不净损失已布铜皮；重连段过提交互检（含焊盘）。
	 */
	async tryBypassReroute(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		blockerName: string,
		networks: Array<{ name: string; pads: EnginePad[] }>,
	): Promise<boolean> {
		const __bd = !!(globalThis as any).__RB_BYPASS_DEBUG__;
		const giveup = (why: string): boolean => {
			if (__bd) this.log(`[bypass] ${net.name}←${blockerName} 放弃: ${why}`, 'info');
			return false;
		};
		if (this.checkCancelled() || Date.now() > this.planDeadline) return giveup('截止');
		const blocker = networks.find(n => n.name === blockerName);
		if (!blocker || blocker.pads.length > 12) return giveup(`无网/焊盘多 ${blocker?.pads.length ?? '?'}`);
		const prims = this.netRendered.get(blockerName) ?? [];
		if (!prims.length) return giveup('挡路网无铜皮');

		// 本网独走路径（只避静态障碍+焊盘，不考虑其它网走线）
		const solo = await this.soloRoute(net);
		if (!solo || !solo.prims.length) return giveup('无独走路径');
		const soloPts = this.primPoints(solo.prims as unknown as RenderedPrim[], 5);
		const sep = this.maxW() + this.drc.trackToTrackMil;   // 平行走线中心线最小距

		// 挡路网压在独走路径上的图元。只借直线段：弧的切线衔接、跨层的
		// 过孔段（重连要换层）都留给整网撕毁处理。
		const blocked = prims.filter(p => {
			if (p.kind === 'arc') return false;
			const pts = this.primPoints([p], 4);
			for (const pt of pts) {
				for (const sp of soloPts) {
					if (Math.hypot(pt.x - sp.x, pt.y - sp.y) < sep) return true;
				}
			}
			return false;
		});
		if (!blocked.length) return giveup('挡路网不在独走路径上');
		const layers = new Set(blocked.map(p => p.layer));
		if (layers.size !== 1) {
			if ((globalThis as any).__RB_BYPASS_DEBUG__) this.log(`[bypass] ${net.name}←${blockerName} 跨层段 ${layers.size} 层，放弃`, 'info');
			return false;
		}
		const layer = [...layers][0];

		// 快照：挡路网全量 + 本网（可能带残段）
		const savedBlocker = {
			prims: [...prims],
			vias: this.plannedVias.filter(v => v.net === blockerName),
			doneEdges: new Set(this.routedEdges.get(blockerName) ?? []),
			order: this.routedOrder.includes(blockerName),
		};
		const savedSelf = {
			prims: [...(this.netRendered.get(net.name) ?? [])],
			vias: this.plannedVias.filter(v => v.net === net.name),
			doneEdges: new Set(this.routedEdges.get(net.name) ?? []),
		};
		const savedOrder = [...this.routedOrder];

		// 拆挡路网的走线障碍（过孔障碍保留——过孔不拆），重登保留段
		const blockedSet = new Set(blocked);
		const kept = prims.filter(p => !blockedSet.has(p));
		this.dynamicObstacles = this.dynamicObstacles.filter(o => !(o.net === blockerName && o.group?.startsWith('trk:')));
		if (kept.length) this.addRenderedToObstacles(mergePrims(kept));
		this.netRendered.set(blockerName, kept);

		// 本网在腾空的走廊上布线（残段续补，部分连通也算进展）
		const ok = await this.routeNetEdges(net, 'full', this.netSoft(this.planDeadline));

		// 切口 = 被拆段中与保留段相接、落在焊盘中心、或落在自身过孔上的端点
		//（过孔不动，是合法重连锚点；切口 1 的形态 = 段一端在过孔上）。
		// 切口按最近邻配对逐对重连；奇数个说明拆段边界有歧义，退回整网撕毁。
		const padKeys = new Set(blocker.pads.map(p => `${p.x.toFixed(1)},${p.y.toFixed(1)}`));
		const viaKeys = new Set(this.plannedVias.filter(v => v.net === blockerName).map(v => `${v.x.toFixed(1)},${v.y.toFixed(1)}`));
		const sharedWithKept = (px: number, py: number): boolean => {
			for (const q of kept) {
				if (Math.hypot((q.x1 ?? 0) - px, (q.y1 ?? 0) - py) < 0.6) return true;
				if (Math.hypot((q.x2 ?? 0) - px, (q.y2 ?? 0) - py) < 0.6) return true;
			}
			return false;
		};
		const freeEnds: Array<{ x: number; y: number }> = [];
		const seenEnd = new Set<string>();
		for (const p of blocked) {
			for (const [ex, ey] of [[p.x1 ?? 0, p.y1 ?? 0], [p.x2 ?? 0, p.y2 ?? 0]] as const) {
				const key = `${ex.toFixed(1)},${ey.toFixed(1)}`;
				if (seenEnd.has(key)) continue;
				seenEnd.add(key);
				// 连续拆段的端点：与保留链相接、或落在焊盘/自身过孔上，
				// 都是合法重连锚点（U 形拆段的两端接在保留臂上 —— 同样是切口）
				if (sharedWithKept(ex, ey) || padKeys.has(key) || viaKeys.has(key)) freeEnds.push({ x: ex, y: ey });
			}
		}
		let repaired = false;
		let reconnect: RenderedPrim[] = [];
		if (freeEnds.length >= 2 && freeEnds.length % 2 === 0 && freeEnds.length <= 6) {
			// 最近邻配对（同一连续拆段的两端互相配回）
			const pts = [...freeEnds];
			const pairs: Array<[{ x: number; y: number }, { x: number; y: number }]> = [];
			while (pts.length) {
				const a = pts.shift()!;
				let bi = 0, bd2 = Infinity;
				for (let i = 0; i < pts.length; i++) {
					const d = Math.hypot(pts[i].x - a.x, pts[i].y - a.y);
					if (d < bd2) { bd2 = d; bi = i; }
				}
				pairs.push([a, pts.splice(bi, 1)[0]]);
			}
			const obs = this.layerObstacles(blockerName, layer, true);
			let allOk = true;
			for (const [A, B] of pairs) {
				const r = await routeConnection(
					{ x: A.x, y: A.y }, { x: B.x, y: B.y },
					obs, blockerName, [150, 500], 2500,
					() => this.checkCancelled(),
				);
				if (!r.ok || !r.prims.length) {
					allOk = false;
					if (__bd) this.log(`[bypass] ${net.name}←${blockerName} 切口(${A.x.toFixed(0)},${A.y.toFixed(0)})→(${B.x.toFixed(0)},${B.y.toFixed(0)}) L${layer} 重连失败`, 'info');
					break;
				}
				reconnect.push(...r.prims.map(pr => pr.kind === 'line'
					? { kind: 'line' as const, net: blockerName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
					: { kind: 'arc' as const, net: blockerName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep }));
			}
			if (allOk && this.primsClearOfDynamic(reconnect, blockerName)) repaired = true;
			else if (allOk && __bd) this.log(`[bypass] ${net.name}←${blockerName} 重连段未过互检（${reconnect.length} 段）`, 'info');
		} else if (__bd) {
			this.log(`[bypass] ${net.name}←${blockerName} 切口数 ${freeEnds.length}（blocked=${blocked.length}）`, 'info');
		}

		if (ok && repaired) {
			const merged = this.smoothCorners(mergePrims([...kept, ...reconnect]), blockerName);
			this.netRendered.set(blockerName, merged);
			this.addRenderedToObstacles(merged);
			this.markAllEdgesDone(blocker);
			if (!savedBlocker.order && !this.routedOrder.includes(blockerName)) this.routedOrder.push(blockerName);
			if (!this.netIsConnected(blockerName, merged, this.plannedVias.filter(v => v.net === blockerName))) {
				// 防御：重连理应闭合，断开说明构造有洞 —— 按失败回滚
				repaired = false;
			}
		}
		if (ok && repaired) {
			this.log(`借道：${net.name} 从 ${blockerName} 的走廊通过，断口已重连`, 'success');
			this.callbacks.onNetUpdate?.(blockerName, mergePrims(this.netRendered.get(blockerName) ?? []), this.plannedVias.filter(v => v.net === blockerName), true, this.padProgress(blocker));
			return true;
		}

		// 回滚：本网新图元撤掉、挡路网整网恢复
		this.ripupNetInternal(net.name, true);
		if (savedSelf.prims.length) {
			this.netRendered.set(net.name, [...savedSelf.prims]);
			this.addRenderedToObstacles(mergePrims(savedSelf.prims));
		}
		this.routedEdges.set(net.name, new Set(savedSelf.doneEdges));
		this.plannedVias = this.plannedVias.filter(v => v.net !== net.name).concat(savedSelf.vias);
		this.ripupNetInternal(blockerName, true);
		if (savedBlocker.prims.length) {
			this.netRendered.set(blockerName, [...savedBlocker.prims]);
			this.addRenderedToObstacles(mergePrims(savedBlocker.prims));
		}
		this.routedEdges.set(blockerName, new Set(savedBlocker.doneEdges));
		this.plannedVias = this.plannedVias.filter(v => v.net !== blockerName).concat(savedBlocker.vias);
		for (const v of this.plannedVias) {
			if (v.net !== blockerName) continue;
			this.dynamicObstacles.push({
				id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
				r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
				net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
			});
		}
		this.routedOrder = savedOrder;
		this.callbacks.onNetUpdate?.(blockerName, mergePrims(savedBlocker.prims), savedBlocker.vias, savedBlocker.prims.length > 0, this.padProgress(blocker));
		this.callbacks.onNetUpdate?.(net.name, mergePrims(savedSelf.prims), savedSelf.vias, savedSelf.prims.length > 0, this.padProgress(net));
		return false;
	},

	/**
	 * hoist 重排：把沿本网 MST 走廊阻挡的已布网络挪到本网之后。
	 *
	 * 与「撕毁重布」的区别：后者按端点附近的封口挑对象（局部），hoist 按
	 * **整条走廊的遮挡量**挑对象（全局）——拥塞板上失败网常被中段的一两条
	 * 长线挡住，端点处却什么都没抓到。
	 *
	 * 安全约束与其它拆网动作一致：先快照，本网布通且被挪网全部布回才接受，
	 * 否则整体回滚，绝不净损失已布网络。被挪网最多 2 个、焊盘数 ≤12
	 * （重布代价与焊盘数成正比），全局尝试次数受限。
	 */
	async tryHoistReroute(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		networks: Array<{ name: string; pads: EnginePad[] }>,
	): Promise<boolean> {
		if (this.checkCancelled() || Date.now() > this.planDeadline) return false;
		const corridor = this.drc.trackToTrackMil + this.maxW() + 20;
		const score = new Map<string, number>();
		for (const [ia, ib] of this.computeMST(net.pads)) {
			const pa = net.pads[ia], pb = net.pads[ib];
			for (const o of this.dynamicObstacles) {
				if (o.soft || !o.net || o.net === net.name) continue;
				if (!this.routedOrder.includes(o.net)) continue;
				if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) {
					score.set(o.net, (score.get(o.net) ?? 0) + 1);
				}
			}
		}
		if (!score.size) return false;
		const picks = [...score.entries()].sort((a, b) => b[1] - a[1]).slice(0, Number((globalThis as any).__RB_HOIST_PICKS__) || 2)
			.map(([n]) => networks.find(x => x.name === n))
			.filter((n): n is { name: string; pads: EnginePad[] } => !!n)
			.filter(n => n.pads.length <= (Number((globalThis as any).__RB_HOIST_PADS__) || 12));
		if (!picks.length) return false;

		// 快照：被挪网 + 本网（本网可能带部分走线）
		const savedOrder = [...this.routedOrder];
		const saved = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; idx: number; doneEdges: Set<string> }>();
		for (const p of picks) {
			saved.set(p.name, {
				prims: [...(this.netRendered.get(p.name) ?? [])],
				vias: this.plannedVias.filter(v => v.net === p.name),
				idx: this.routedOrder.indexOf(p.name),
				doneEdges: new Set(this.routedEdges.get(p.name) ?? []),
			});
		}
		const savedSelf = {
			prims: [...(this.netRendered.get(net.name) ?? [])],
			vias: this.plannedVias.filter(v => v.net === net.name),
			doneEdges: new Set(this.routedEdges.get(net.name) ?? []),
		};
		for (const p of picks) this.ripupNet(p.name);

		const okNet = await this.routeNetEdges(net);
		let okAll = okNet;
		if (okNet) {
			// 被挪网按「先布的原顺序」补回（逆序撕裂，正序补回更容易贴合）
			for (let i = picks.length - 1; i >= 0; i--) {
				if (!(await this.routeNetEdges(picks[i]))) { okAll = false; break; }
			}
		}

		if (okNet && okAll) {
			this.log(`hoist：${net.name} 提前于 ${picks.map(p => p.name).join(', ')} 布通`, 'success');
			return true;
		}

		// 回滚：本网与被挪网全部恢复到动作前
		this.ripupNetInternal(net.name, true);
		for (const p of picks) this.ripupNetInternal(p.name, true);
		if (savedSelf.prims.length) {
			this.netRendered.set(net.name, [...savedSelf.prims]);
			this.addRenderedToObstacles(mergePrims(savedSelf.prims));
		}
		this.routedEdges.set(net.name, new Set(savedSelf.doneEdges));
		this.plannedVias = this.plannedVias.filter(v => v.net !== net.name).concat(savedSelf.vias);
		for (const p of picks) {
			const sv = saved.get(p.name)!;
			if (sv.prims.length) {
				this.netRendered.set(p.name, [...sv.prims]);
				this.addRenderedToObstacles(mergePrims(sv.prims));
			}
			this.plannedVias = this.plannedVias.filter(v => v.net !== p.name).concat(sv.vias);
			// 恢复被撕网**真实的 doneEdges**：部分走线网（残段参选）若在这里
			// 被标成全部 done，后续 routeNetEdges 会看到「无边可布」直接判
			// complete 进 routedOrder —— pad 悬空的布通网（P02 实测，EDA 判
			// Connection Error）。line 715 的老注释早已警告过这一坑。
			this.routedEdges.set(p.name, new Set(sv.doneEdges));
		}
		// 过孔障碍重新登记 + 顺序恢复
		for (const v of this.plannedVias) {
			if (v.net !== net.name && !picks.some(p => p.name === v.net)) continue;
			this.dynamicObstacles.push({
				id: `via${this.obstacleIdCounter++}`, kind: 'circle',
				x: v.x, y: v.y,
				r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
				net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
			});
		}
		this.routedOrder = savedOrder;
		// 画布同步
		for (const p of picks) {
			const sv = saved.get(p.name)!;
			this.callbacks.onNetUpdate?.(p.name, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, this.padProgress(p));
		}
		this.callbacks.onNetUpdate?.(net.name, mergePrims(savedSelf.prims), savedSelf.vias, savedSelf.prims.length > 0, this.padProgress(net));
		return false;
	},

	/** 把一个网络的全部 MST 连接登记为已完成（回滚「原本已完整布通」的走线时用） */
	markAllEdgesDone(this: PlanningEngine, net: { name: string; pads: EnginePad[] }): void {
		const done = new Set<string>();
		for (const [si, di] of this.computeMST(net.pads)) {
			done.add(`${net.pads[si].id}->${net.pads[di].id}`);
		}
		this.routedEdges.set(net.name, done);
	},

	/** 网络还剩多少条 MST 连接未布通（易网优先排序用） */
	netPendingEdges(this: PlanningEngine, net: { name: string; pads: EnginePad[] }): number {
		const edges = this.computeMST(net.pads);
		const done = this.routedEdges.get(net.name);
		if (!done) return edges.length;
		let pending = 0;
		for (const [si, di] of edges) {
			if (!done.has(`${net.pads[si].id}->${net.pads[di].id}`)) pending++;
		}
		return pending;
	},

	/**
	 * 单层直连：焊盘中心 → 可视图最短路 → 焊盘中心（同一层，无过孔）。
	 *
	 * 本网络的焊盘不作为障碍（padObstacles 按网络排除），因此出线段与
	 * 路径首段天然共线/相切，整条走线除绕障必需的圆弧外没有任何折角。
	 */
	async directEdgeRoute(
		this: PlanningEngine,
		src: EnginePad, dst: EnginePad, netName: string, layer: number,
		obs?: RBObstacle[],
		directOnly = false,
		budgetMs = 3000,
	): Promise<RenderedPrim[] | null> {
		const o = obs ?? this.layerObstacles(netName, layer, true);
		const r = await routeConnection(
			{ x: src.x, y: src.y }, { x: dst.x, y: dst.y },
			o, netName, [150, 500], budgetMs,
			() => this.checkCancelled(),
			directOnly,
		);
		if (!r.ok || !r.prims.length) return null;
		return r.prims.map(pr => pr.kind === 'line'
			? { kind: 'line' as const, net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
			: { kind: 'arc' as const, net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
	},

	/**
	 * 同层退避：焊盘边界出线候选 + 引出段 + 切线圆角（仅中心直连失败时使用）。
	 * 密集焊盘排里，邻焊盘的外扩间距圈会吞没本焊盘中心（间距 < 两焊盘半径+
	 * 外扩之和），中心起点的任何线段都判侵入 —— 此时从焊盘轮廓边界出线。
	 */
	async candidateEdgeRoute(
		this: PlanningEngine,
		src: EnginePad, dst: EnginePad, netName: string, layer: number,
		obs?: RBObstacle[],
	): Promise<RenderedPrim[] | null> {
		const o = obs ?? this.layerObstacles(netName, layer, true);
		const edge = await routePadEdge(
			this.padTerminal(src), this.padTerminal(dst), o, netName,
			{
				expands: [150, 500],
				budgetMs: 3000,
				filletRadiusMil: Math.min(40, traceWidthForNet(this.drc, netName) * 4),
				marginMil: this.escapeMargin,
				isCancelled: () => this.checkCancelled(),
			},
		);
		if (!edge.ok || !edge.prims.length) return null;
		return edge.prims.map(pr => pr.kind === 'line'
			? { kind: 'line' as const, net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
			: { kind: 'arc' as const, net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
	},

	/**
	 * 并排焊盘（连接器/IC 引脚排，贴片、间距近）的出线预留：
	 * 中部焊盘沿排法向先冲出引脚区，再交给可视图最短路。
	 * 直连最短路的出线方向是自由的，常贴着排向滑出去，正好把侧边
	 * 焊盘唯一的垂直出口封死（实测 FPC/排针/排阻区域）。
	 * 冲出长度 ≈ 焊盘包络 + 间距余量，让侧边焊盘随后能平行出线。
	 */
	async rowEscapeRoute(
		this: PlanningEngine,
		pad: EnginePad, other: EnginePad,
		row: { dx: number; dy: number; gap: number; depth: number },
		netName: string, layer: number,
		asDst = false,
	): Promise<RenderedPrim[] | null> {
		const vx = other.x - pad.x, vy = other.y - pad.y;
		const dist = Math.hypot(vx, vy);
		if (dist < 1) return null;
		// 排法向 = 排向旋转 90°；对侧焊盘几乎在排向上（贴排走线）时预留无意义
		const nx = -row.dy, ny = row.dx;
		const perp = Math.abs(vx * nx + vy * ny);
		if (perp < dist * 0.3) return null;
		const drc = this.drc;
		const L = Math.min(
			row.gap * 1.5,
			(pad.bodyRadius || pad.radius) + drc.trackToPadMil + traceWidthForNet(drc, netName) / 2 + Math.max(10, row.gap * 0.5),
		);
		const term = this.padTerminal(pad);
		const obs = this.layerObstacles(netName, layer, true);
		// 预留侧：朝对侧焊盘方向冲出（asDst 时路径从对侧过来，同样面向来向）
		const side = (vx * nx + vy * ny) >= 0 ? 1 : -1;
		const filletR = Math.min(24, traceWidthForNet(this.drc, netName) * 3);
		const mapPath = (prims: RenderedPrim[]): RenderedPrim[] => prims.map(pr => pr.kind === 'line'
			? { kind: 'line' as const, net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
			: { kind: 'arc' as const, net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
		const stubOf = (ex: number, ey: number): RenderedPrim =>
			asDst
				? { kind: 'line', net: netName, layer, x1: ex, y1: ey, x2: pad.x, y2: pad.y }
				: { kind: 'line', net: netName, layer, x1: pad.x, y1: pad.y, x2: ex, y2: ey };
		for (const s of [side, -side]) {
			const ex = pad.x + nx * s * L, ey = pad.y + ny * s * L;
			if (!stubFeasible(term, ex, ey, obs, netName)) continue;
			// asDst：对侧焊盘 → 冲出点；否则冲出点 → 对侧焊盘
			const r = asDst
				? await routeConnection({ x: other.x, y: other.y }, { x: ex, y: ey }, obs, netName, [150, 500], 3000, () => this.checkCancelled())
				: await routeConnection({ x: ex, y: ey }, { x: other.x, y: other.y }, obs, netName, [150, 500], 3000, () => this.checkCancelled());
			if (!r.ok || !r.prims.length) continue;
			const path = mapPath(r.prims as RenderedPrim[]);
			const stub = stubOf(ex, ey);
			// 拐点圆角（G1 切线过渡）：预留段与路径的接缝常呈大角度
			let prims: RenderedPrim[];
			if (asDst) {
				const last = path[path.length - 1];
				const head = last && last.kind === 'line'
					? fanoutFillet(
						{ x1: last.x1!, y1: last.y1!, x2: last.x2!, y2: last.y2! },
						{ x1: stub.x1!, y1: stub.y1!, x2: stub.x2!, y2: stub.y2! },
						filletR,
					)
					: null;
				// fanoutFillet 是纯几何：返回的图元不带 net/layer，必须在此补齐
				//（实测缺层图元进板 = 障碍横跨两层 + 层错乱渲染，审计还查不出层归属）
				prims = head
					? [...path.slice(0, -1), ...(head.prims as RenderedPrim[]).map(q => ({ ...q, net: netName, layer }))]
					: [...path, stub];
			} else {
				const head = path.length >= 1 && path[0].kind === 'line'
					? fanoutFillet(
						{ x1: stub.x1!, y1: stub.y1!, x2: stub.x2!, y2: stub.y2! },
						{ x1: path[0].x1!, y1: path[0].y1!, x2: path[0].x2!, y2: path[0].y2! },
						filletR,
					)
					: null;
				prims = head ? [...(head.prims as RenderedPrim[]).map(q => ({ ...q, net: netName, layer })), ...path.slice(1)] : [stub, ...path];
			}
			return prims;
		}
		return null;
	},

	/**
	 * 失败边诊断（__RB_BLOCKERS__=1 时启用）：本边两端扇出带与全走廊上
	 * 分别被哪些已布网络占据（按采样点命中率排序）。用于设计挡路网撕毁
	 * 策略——数据先行，不猜。
	 */
	logEdgeBlockers(this: PlanningEngine, src: EnginePad, dst: EnginePad, netName: string): void {
		const segBlocked = (ax: number, ay: number, bx: number, by: number): { perNet: Map<string, number>; steps: number } => {
			const len = Math.hypot(bx - ax, by - ay);
			const steps = Math.max(2, Math.ceil(len / 6));
			const perNet = new Map<string, number>();
			for (let s = 0; s <= steps; s++) {
				const px = ax + (bx - ax) * (s / steps), py = ay + (by - ay) * (s / steps);
				for (const o of this.dynamicObstacles) {
					if (o.soft || !o.net || o.net === netName) continue;
					const g = o.group ?? '';
					if (!g.startsWith('trk:') && !g.startsWith('via:')) continue;
					if (Math.hypot(o.x - px, o.y - py) < o.r) perNet.set(o.net, (perNet.get(o.net) ?? 0) + 1);
				}
			}
			return { perNet, steps };
		};
		const fmt = (r: { perNet: Map<string, number>; steps: number }): string => {
			const total = r.steps + 1;
			return [...r.perNet.entries()].sort((a, b) => b[1] - a[1]).slice(0, 3)
				.map(([n, c]) => `${n}:${Math.round((100 * c) / total)}%`).join(',') || 'clear';
		};
		const parts: string[] = [];
		for (const [tag, pad] of [['src', src], ['dst', dst]] as const) {
			const row = this.rowInfo.get(pad.id);
			if (!row) continue;
			const L = row.gap * 1.5 + 40;
			const nx = -row.dy, ny = row.dx;
			for (const s of [1, -1] as const) {
				const r = segBlocked(pad.x, pad.y, pad.x + nx * s * L, pad.y + ny * s * L);
				parts.push(`${tag}-fan${s > 0 ? '+' : '-'}@${Math.round(L)}=${fmt(r)}`);
			}
		}
		parts.push(`corridor=${fmt(segBlocked(src.x, src.y, dst.x, dst.y))}`);
		this.log(`[blockers] ${netName} ${src.id}→${dst.id} ${parts.join(' ')}`, 'info');
	},

	/** 首段出线方向是否贴着排向滑出（|dot| > 0.5·|dir|）—— 会封死同排侧边焊盘的垂直出口 */
	exitHugsRow(this: PlanningEngine, first: RenderedPrim, pad: EnginePad, row: { dx: number; dy: number }): boolean {
		let dx = 0, dy = 0;
		if (first.kind === 'line') {
			dx = (first.x2 ?? 0) - (first.x1 ?? 0);
			dy = (first.y2 ?? 0) - (first.y1 ?? 0);
		} else {
			// 弧：起点沿弧前进 1/4 段的弦方向
			const a0 = first.startAngle ?? 0;
			const a1 = a0 + (first.sweep ?? 0) * 0.25;
			const cx = first.cx ?? 0, cy = first.cy ?? 0, r = first.r ?? 0;
			dx = cx + r * Math.cos(a1) - (cx + r * Math.cos(a0));
			dy = cy + r * Math.sin(a1) - (cy + r * Math.sin(a0));
		}
		const len = Math.hypot(dx, dy);
		if (len < 1e-6) return true;   // 零长首段（罕见）：按贴排处理
		return Math.abs(dx * row.dx + dy * row.dy) > len * 0.5;
	},

};

export function installRerouteMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
