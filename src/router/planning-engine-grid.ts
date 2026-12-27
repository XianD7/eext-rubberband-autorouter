/**
 * planning-engine / grid 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		gridCellFor(a: { x: number; y: number }, b: { x: number; y: number }): number;
		gridWorldSig(netName: string): string;
		directLineClear(a: { x: number; y: number }, b: { x: number; y: number }, layer: number, netName: string): boolean;
		gridFallbackEdge(src: EnginePad, dst: EnginePad, netName: string): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null>;
		snapshotNets(names: string[]): Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>;
		restoreNets(snap: Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>, savedOrder: string[], networks: Array<{ name: string; pads: EnginePad[] }>): void;
		negotiatePhase(networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void>;
		soloEdgeCrossing(src: EnginePad, dst: EnginePad, netName: string, soft: RBObstacle[]): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[]; crossed: string[] } | null>;
	}
}

const methods = {
	/**
	 * 网格 A* 兜底（单条连接）：可视图失败后接管。
	 *
	 * 网格求解把障碍光栅化成占据图，从焊盘内部多点起步，因此能处理
	 * 可视图的固有盲区：端点被邻盘净距圈覆盖、路径需要从任意点穿过。
	 * 返回的折线/过孔在生成时已按膨胀障碍避让，最后再做一次焊盘净距复核。
	 */
	/**
	 * 网格分辨率：按「走廊面积 + 焊盘密度」动态选择，让单次 A* 的格数可控。
	 *
	 * 旧实现固定 cell=4：1200mil 跨度走廊 ≈ 55 万格/层，实测单板 1321 次网格
	 * 调用累计 3.4 亿格、78s（占总时长 65%）。格数按面积反比于 cell²，所以
	 * 只要把「每格能表达的最小缝隙」交给焊盘密度决定，长走廊就能用粗格跑。
	 *
	 *  - byArea：按目标格数（默认 12 万/次）反解 cell；
	 *  - byDensity：走廊附近焊盘铜皮的最小缝隙（格距大于缝隙就表达不出通道），
	 *    夹在 [4, 12]；
	 * 最终 clamp 到 [4, 16]。真密集区（0.5mm 排）缝隙 ~4mil → 仍是 4。
	 */
	gridCellFor(this: PlanningEngine, a: { x: number; y: number }, b: { x: number; y: number }): number {
		const env = Number((globalThis as any).__RB_GRID_CELL__);
		if (Number.isFinite(env) && env > 0) return env;
		const ck = `${a.x},${a.y}|${b.x},${b.y}`;
		const cached = this.gridCellCache.get(ck);
		if (cached !== undefined) return cached;
		const span = Math.hypot(b.x - a.x, b.y - a.y);
		const margin = span * 0.6 + 150;
		const w = Math.abs(b.x - a.x) + 2 * margin;
		const h = Math.abs(b.y - a.y) + 2 * margin;
		const target = Number((globalThis as any).__RB_GRID_TARGET_CELLS__) || 120_000;
		const byArea = Math.sqrt((w * h) / Math.max(10_000, target));
		// 走廊附近焊盘的铜皮最小缝隙（只看距直线 90mil 内的焊盘，控制 O(k²)）
		const near: EnginePad[] = [];
		for (const pd of this.allPads) {
			if (pointSegDist(pd.x, pd.y, a.x, a.y, b.x, b.y) < (pd.radius || 0) + 90) near.push(pd);
		}
		let gap = Infinity;
		const limit = Math.min(near.length, 120);
		for (let i = 0; i < limit; i++) {
			for (let j = i + 1; j < limit; j++) {
				const d = Math.hypot(near[i].x - near[j].x, near[i].y - near[j].y)
					- (near[i].radius || 0) - (near[j].radius || 0);
				if (d < gap) gap = d;
			}
		}
		const byDensity = Number.isFinite(gap) ? Math.max(4, Math.min(12, gap)) : 4;
		const cell = Math.max(4, Math.min(16, Math.max(byArea, byDensity)));
		this.gridCellCache.set(ck, cell);
		return cell;
	},

	/** 动态障碍世界的双 32 位指纹（网格失败缓存用；量化到 0.01mil 与打包口径一致） */
	gridWorldSig(this: PlanningEngine, netName: string): string {
		const cached = this.gridSigCache;
		if (cached && cached.arr === this.dynamicObstacles && cached.len === this.dynamicObstacles.length && cached.net === netName) {
			return cached.sig;
		}
		let a = 0x811c9dc5 >>> 0, b = 0x9e3779b9 >>> 0;
		const mix = (n: number): void => {
			const v = Math.round(n * 100) | 0;
			a = Math.imul(a ^ v, 0x01000193) >>> 0;
			b = Math.imul(b ^ (v + 0x9e3779b9), 0x85ebca6b) >>> 0;
		};
		const mixStr = (s?: string): void => {
			if (!s) { mix(0); return; }
			for (let i = 0; i < s.length; i++) mix(s.charCodeAt(i));
		};
		mixStr(netName);
		mix(this.dynamicObstacles.length);
		for (const o of this.dynamicObstacles) {
			mix(o.x); mix(o.y); mix(o.r); mix(o.layer ?? -1);
			mix(o.kind === 'capsule' ? 1 : 0);
			if (o.kind === 'capsule') { mix(o.x1 ?? o.x); mix(o.y1 ?? o.y); mix(o.x2 ?? o.x); mix(o.y2 ?? o.y); }
			mix((o.soft ? 1 : 0) | (o.blockerOnly ? 2 : 0) | (o.forceBlock ? 4 : 0) | (o.noPrune ? 8 : 0));
			mixStr(o.net);
		}
		const sig = `${a.toString(16)}-${b.toString(16)}`;
		this.gridSigCache = { arr: this.dynamicObstacles, len: this.dynamicObstacles.length, net: netName, sig };
		return sig;
	},

	/**
	 * 直连快判：两点之间的直线是否已经满足净距（障碍半径已含线宽/2 + 间距）。
	 * 用于跳过「网格 A* 布线 → 再优化」里最贵的一步：能直连的边占大多数，
	 * 单次网格要 10~300ms，而这里是 O(障碍数) 的纯几何判断（~0.1ms）。
	 */
	directLineClear(this: PlanningEngine, a: { x: number; y: number }, b: { x: number; y: number }, layer: number, netName: string): boolean {
		const obs = this.layerObstacles(netName, layer, true);
		for (const o of obs) {
			if (o.soft) continue;
			if (o.net && o.net === netName) continue;
			if (o.layer !== undefined && o.layer !== layer) continue;
			if (o.kind === 'circle') {
				if (pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < o.r) return false;
			} else {
				const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
				const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
				const steps = Math.min(48, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
				for (let s = 0; s <= steps; s++) {
					const t = s / steps;
					if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, a.x, a.y, b.x, b.y) < o.r) return false;
				}
			}
		}
		return true;
	},

	async gridFallbackEdge(
		this: PlanningEngine,
		src: EnginePad, dst: EnginePad, netName: string,
	): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null> {
		if (this.checkCancelled()) return null;
		if (this.gridBudgetMs <= 0) return null;   // 兜底预算耗尽：不再尝试，留给主线
		const layers = this.hasBottomLayer ? [1, 2] : [1];
		const obstacles = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, netName),
			...this.dynamicObstacles,
		];
		const vs = this.netVia(netName);
		const viaDia = vs.dia;
		const viaHole = vs.hole;
		// 出线候选点起步（B 实验④）实测负收益：case9 58→53——候选点种子
		// 改变迷宫路径经济，粗路径提前占领走廊污染后续可视图精修（与实验
		// ①③同模式）。迷宫保持「焊盘中心起步」的兜底定位；stub 接口保留
		// 在 grid-router（不传即旧行为），留待真需要时再启用。
		const t0 = Date.now();
		const gridCell = this.gridCellFor({ x: src.x, y: src.y }, { x: dst.x, y: dst.y });
		const failKey = `${netName}|${src.id}|${dst.id}|${gridCell}|${this.gridWorldSig(netName)}`;
		if (this.gridFailCache.has(failKey)) {
			if ((globalThis as any).__RB_GRID_DEBUG__) this.log(`[grid-debug] ${netName} ${src.id}→${dst.id} 命中确定性失败缓存，跳过网格求解`, 'info');
			return null;
		}
		const res = await gridRoute({
			src: { x: src.x, y: src.y },
			dst: { x: dst.x, y: dst.y },
			srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
			dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
			srcReleases: this.padReleases(src, gridCell),
			dstReleases: this.padReleases(dst, gridCell),
			srcPadLayers: this.padLayers(src),
			dstPadLayers: this.padLayers(dst),
			obstacles,
			net: netName,
			layers,
			cell: gridCell,
			viaCostMil: Math.max(150, this.maxW() * 22),
			...this.gridViaExtras(),
			viaInPad: this.allowViaInPad,
			budgetMs: Math.min(2000, Math.max(400, this.gridBudgetMs)),
			isCancelled: () => this.checkCancelled(),
		});
		this.gridBudgetMs -= Date.now() - t0;
		if (!res.ok || !res.prims.length) {
			// 只缓存确定性几何失败；WASM 未就绪 / 已取消不缓存（之后可能可解）
			if (!this.checkCancelled() && res.debug !== 'wasm-grid-unavailable') {
				if (this.gridFailCache.size > 512) this.gridFailCache.clear();
				this.gridFailCache.set(failKey, true);
			}
			if ((globalThis as any).__RB_GRID_DEBUG__) {
				this.log(`[grid-debug] ${netName} ${src.id}(L${src.layer}→[${this.padLayers(src)}]) → ${dst.id}(L${dst.layer}→[${this.padLayers(dst)}]) 失败 ok=${res.ok} prims=${res.prims.length} cell=${res.cell} ${res.debug ?? ''}`, 'warn');
			}
			return null;
		}
		// 过孔落点复核（网格只保证线段避让，过孔铜环更大）。
		// 网格 viaBlocked 是按采样圆障碍（1.8r 间距）光栅化的，圆与圆之间有
		// 采样缝：网格合法的落点在精确口径（viaExactBad）下可能差 1~3mil。
		// 不整路否决 —— 先试微移落点（衔接线段端点同步平移，EDA 连通性要求
		// 线端点=过孔中心；平移后的线段逐条重过净距），移不动才放弃本路径。
		const vias: PlannedVia[] = [];
		// 本边已过孔对（同网）：EDA 的 Hole to Hole 按孔壁距判定（同网也查），
		// 中心距 ≥ 两孔半径 + hole2Hole 规则值
		const needVV = (viaHole || 12) + (this.drc.holeToHoleMil ?? 12) + 0.2;
		const viaOk = (x: number, y: number): boolean => {
			if (!this.viaPadClear(x, y, viaDia / 2, netName)) return false;
			if (!this.viaObstacleClear(x, y, obstacles, viaDia / 2, netName)) return false;
			// 本边先前落定的过孔还没进 plannedVias，viaExactBad 查不到，单独查
			for (const w of vias) if (Math.hypot(w.x - x, w.y - y) < needVV) return false;
			return true;
		};
		// 平移后线段复核：与网格终检同口径（异网障碍 r+0.4，同网跳过）
		const segClearObs = (x1: number, y1: number, x2: number, y2: number, layer: number): boolean => {
			const minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
			const miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
			for (const o of obstacles) {
				if (o.soft || o.net === netName) continue;
				if (o.layer !== undefined && o.layer !== layer) continue;
				const rr = o.r + 0.4;
				if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy) continue;
				if (o.kind === 'circle') {
					if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr) return false;
				} else {
					const ox2 = o.x2 ?? o.x, oy2 = o.y2 ?? o.y;
					const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - o.x, oy2 - o.y) / Math.max(0.9 * o.r, 0.5))));
					for (let s = 0; s <= steps; s++) {
						const t = s / steps;
						if (pointSegDist(o.x + (ox2 - o.x) * t, o.y + (oy2 - o.y) * t, x1, y1, x2, y2) < rr) return false;
					}
				}
			}
			return true;
		};
		for (const v of res.vias) {
			let vx = v.x, vy = v.y;
			if (!viaOk(vx, vy)) {
				const endsNear = (p: GridPrim): boolean => {
					if (p.kind === 'line') {
						return Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0 ||
							Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0;
					}
					const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
					const sx = (p.cx ?? 0) + r * Math.cos(a0), sy = (p.cy ?? 0) + r * Math.sin(a0);
					const ex = (p.cx ?? 0) + r * Math.cos(a0 + sw), ey = (p.cy ?? 0) + r * Math.sin(a0 + sw);
					return Math.hypot(sx - v.x, sy - v.y) < 1.0 || Math.hypot(ex - v.x, ey - v.y) < 1.0;
				};
				const incident = res.prims.filter(endsNear);
				const inc = incident.filter((p): p is GridPrim & { kind: 'line' } => p.kind === 'line');
				// 弧端点无法平移（几何由圆心/半径/角度定义），遇到弧直接放弃本路径
				let moved = false;
				if (inc.length === incident.length) {
					for (const dist of [0.4, 0.8, 1.2, 1.8, 2.4, 3.0]) {
						for (let k = 0; k < 16 && !moved; k++) {
							const a = (k * Math.PI) / 8;
							const nx = v.x + Math.cos(a) * dist, ny = v.y + Math.sin(a) * dist;
							if (!viaOk(nx, ny)) continue;
							// 平移后的衔接线段必须仍然合法
							let ok = true;
							for (const p of inc) {
								const ax = Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0 ? nx : p.x1!;
								const ay = Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0 ? ny : p.y1!;
								const bx = Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0 ? nx : p.x2!;
								const by = Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0 ? ny : p.y2!;
								if (!segClearObs(ax, ay, bx, by, p.layer)) { ok = false; break; }
							}
							if (!ok) continue;
							for (const p of inc) {
								if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1.0) { p.x1 = nx; p.y1 = ny; }
								else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1.0) { p.x2 = nx; p.y2 = ny; }
							}
							vx = nx; vy = ny; moved = true;
						}
						if (moved) break;
					}
				}
				if (!moved) {
					if ((globalThis as any).__RB_GRID_DEBUG__) this.log(`[grid-debug] ${netName} 网格结果过孔(${v.x.toFixed(0)},${v.y.toFixed(0)}) 精确净距不过且无法微移`, 'warn');
					return null;
				}
			}
			vias.push({ net: netName, x: vx, y: vy, dia: viaDia, hole: viaHole });
		}
		const prims: RenderedPrim[] = res.prims.map(p => p.kind === 'line'
			? { kind: 'line' as const, net: netName, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 }
			: {
				kind: 'arc' as const, net: netName, layer: p.layer,
				cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep,
			});
		this.log(`网络 ${netName}: ${src.id}→${dst.id} 由网格兜底布通（${prims.length} 段${vias.length ? `，${vias.length} 过孔` : ''}）`, 'info');
		return { prims, vias };
	},

	/** 多网快照（撕毁类动作回滚用）：图元、过孔、已完成边 */
	snapshotNets(this: PlanningEngine, names: string[]): Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }> {
		const snap = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>();
		for (const n of names) {
			snap.set(n, {
				prims: [...(this.netRendered.get(n) ?? [])],
				vias: this.plannedVias.filter(v => v.net === n),
				doneEdges: new Set(this.routedEdges.get(n) ?? []),
			});
		}
		return snap;
	},

	/** 按快照整体恢复（含过孔障碍重登与画布同步） */
	restoreNets(
		this: PlanningEngine,
		snap: Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>,
		savedOrder: string[],
		networks: Array<{ name: string; pads: EnginePad[] }>,
	): void {
		for (const n of snap.keys()) this.ripupNetInternal(n, true);
		for (const [n, sv] of snap) {
			if (sv.prims.length) {
				this.netRendered.set(n, [...sv.prims]);
				this.addRenderedToObstacles(mergePrims(sv.prims));
			}
			this.routedEdges.set(n, new Set(sv.doneEdges));
			this.plannedVias = this.plannedVias.filter(v => v.net !== n).concat(sv.vias);
			for (const v of sv.vias) {
				this.dynamicObstacles.push({
					id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
					r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
					net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
				});
			}
		}
		this.routedOrder = [...savedOrder];
		for (const [n, sv] of snap) {
			const nn = networks.find(x => x.name === n);
			this.callbacks.onNetUpdate?.(n, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, nn ? this.padProgress(nn) : undefined);
		}
	},

	/**
	 * 拥挤协商终局（PathFinder 式）。
	 *
	 * 逐网单跑实测：case12 全部 40 个失败网、case9 全部 10 个失败网单独放在
	 * 洁净板上都能布通 —— 差的不是几何，是「谁占走廊」的联合收敛。顺序撕毁
	 * 的「绝不净损失已布网」约束让每个局部动作都滚不动全局（局部最小值）。
	 *
	 * 这里换成协商：失败网的缺失边在「异网铜皮只计罚分、不硬挡」的网格上
	 * 求最小代价路径，得到必须让路的网集合；撕掉它们 → 布本网 → 重布被撕网。
	 * 采纳条件是**整板布通数严格增加**（允许拿一个网换两个网，这是与撕毁
	 * 动作的本质区别）；否则整体回滚，并给被穿越网加历史罚分 —— 下一轮
	 * A* 会主动绕开反复冲突的网，逐轮把拥挤摊开。所有提交仍走 routeNetEdges
	 * 的标准链（含提交互检），DRC 口径不变。
	 */
	async negotiatePhase(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>, deadline: number): Promise<void> {
		const hist = new Map<string, number>();
		const padCount = new Map(networks.map(n => [n.name, n.pads.length] as const));
		const maxIter = Number((globalThis as any).__RB_NEG_ITERS__) || 6;
		// 集群升级次数（阶段级，非每轮）：换位乒乓/零采纳轮触发，最多 2 次
		let clusterTried = 0;
		// 换位历史（阶段级）：换位事件的进出网计数。互锁往往是**时间性**的
		//（case9 实测：pending 网的让路集里只有已布网，冻结瞬间找不到互锁组，
		// 但 ±几轮内同一批网反复互相挤位）—— 这批「乒乓惯犯」就是集群的另一极。
		const swapHist = new Map<string, number>();
		// 阶段级失败记录：round 2+ 让新鲜网优先（round 1 的失败网重试价值低）
		const failedThisPhase = new Set<string>();
		// 协商重布依赖网格优先链：抢救阶段可能已把网格池烧光，这里保底
		this.gridBudgetMs = Math.max(this.gridBudgetMs, 60_000);
		for (let it = 0; it < maxIter; it++) {
			if (this.checkCancelled() || Date.now() > deadline) break;
			const pending = networks.filter(n => !this.routedOrder.includes(n.name));
			if (!pending.length) break;
			// 易网先走：缺失边少的排前；**本轮已失败过的网排到最后** ——
			// 76/98 实测 round 1 用尽窗口后，round 2 的 30s 被「重试已知失败」
			// 吃光，从未试的 12 个新鲜网永远轮不到。新鲜网转化率高于惯失败网。
			pending.sort((a, b) => {
				const fa = failedThisPhase.has(a.name) ? 1 : 0;
				const fb = failedThisPhase.has(b.name) ? 1 : 0;
				return fa - fb || this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
			});
			const before = this.routedOrder.length;
			let tried = 0, accepted = 0, swaps = 0;
			// 让路集缓存（本轮内有效）：pairwise 尝试算过的直接复用，集群检测
			// 不再重复求解。任何动作被采纳 = 世界变了 → 整表作废。
			const ripCache = new Map<string, string[] | null>();
			for (const net of pending) {
				if (this.checkCancelled() || Date.now() > deadline) break;
				if (this.routedOrder.includes(net.name)) continue;
				tried++;
				const r = await this.negotiateNet(net, networks, hist, padCount, deadline, ripCache, swapHist);
				if (r) {
					accepted++;
					if (r === 2) swaps++;
					failedThisPhase.delete(net.name);
					ripCache.clear();
				} else {
					failedThisPhase.add(net.name);
				}
			}
			// 成对协商无增益 → 升级集群协商：互为让路对象的失败网
			//（A 布通挤掉 B、B 重来又挤掉 A 的死循环）整组撕掉重排。
			// 换位采纳（总数持平）是乒乓的信号 —— case9 实测单轮 4 次换位
			// 把时间烧光，集群始终排不上；出现 2 次就立刻升级，不再等零采纳轮。
			// 只在剩余时间够跑完一次集群动作时启动（成员+挡路者 × 单网上限），
			// 每阶段最多 2 次（失败回滚后历史罚分已变化，允许重试一次）。
			if (pending.length >= 2 && clusterTried < 2 && !this.checkCancelled() &&
				deadline - Date.now() > 40_000 && (globalThis as any).__RB_NEG_NO_CLUSTER__ !== 1 &&
				(!accepted || swaps >= 2)) {
				clusterTried++;
				// 成员选组：换位惯犯优先（乒乓主角），其次缺边少的 pending 网。
				// 不再要求「让路集含 pending 邻居」—— 互锁是时间性的，冻结瞬间
				// 让路集里常常只有已布网（case9 LCD/P0x 墙实测）。
				const memberPool = [...pending].sort((a, b) =>
					(swapHist.get(b.name) ?? 0) - (swapHist.get(a.name) ?? 0) ||
					this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));
				const clusterGroup = memberPool.slice(0, 4);
				// 换位历史的已布网强制入挡路者集合（时间互锁的另一极）
				const histBlockers = [...swapHist.keys()].filter(n => this.routedOrder.includes(n));
				tried++;
				if (await this.negotiateCluster(clusterGroup, networks, hist, padCount, deadline, ripCache, histBlockers)) accepted++;
			}
			this.log(`拥挤协商第 ${it + 1} 轮：尝试 ${tried}，采纳 ${accepted}，布通 ${before} → ${this.routedOrder.length}`, 'info');
			if (!accepted) break;
		}
	},

	/**
	 * 单边独走路径的让路集合：可视图在「只有静态障碍+焊盘」的世界里求本边
	 * 最短路（与 soloRoute 同口径，但只算这一条边），返回路径图元、过孔与
	 * 压到的异网名单。无独走路径返回 null。
	 * PathFinder 的意向路由复用同一世界口径（异网铜皮可压，清判再结算）。
	 */
	async soloEdgeCrossing(this: PlanningEngine, src: EnginePad, dst: EnginePad, netName: string, soft: RBObstacle[]): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[]; crossed: string[] } | null> {
		const layer = getRoutingLayer(src, dst);
		const attempt = async (ly: number) => {
			const obs = this.layerObstacles(netName, ly, false);
			return await this.directEdgeRoute(src, dst, netName, ly, obs) ??
				await this.candidateEdgeRoute(src, dst, netName, ly, obs);
		};
		let prims = await attempt(layer);
		if (!prims && layer === 1 && this.hasBottomLayer && bottomCapable(src) && bottomCapable(dst)) prims = await attempt(2);
		let vias: PlannedVia[] = [];
		// 单层都不通 → 过孔换层独走（case9 LCD 排：单网布通靠的正是这条链）。
		// 临时把异网走线/过孔移出动态障碍，让 viaEdgeCandidate 看到「洁净世界」，
		// 求完立即恢复（同步段内完成，不跨 await 外泄状态以外的副作用）。
		if (!prims && this.hasBottomLayer) {
			const saved = this.dynamicObstacles;
			const movable = (o: RBObstacle) => {
				const g = o.group ?? '';
				return !!o.net && o.net !== netName && (g.startsWith('trk:') || g.startsWith('via:'));
			};
			this.dynamicObstacles = saved.filter(o => !movable(o));
			const savedVias = this.plannedVias;
			this.plannedVias = savedVias.filter(v => v.net === netName);
			try {
				const vc = await this.viaEdgeCandidate(src, dst, netName);
				if (vc) {
					prims = vc.prims;
					vias = vc.vias;
					// 过孔本身也要占位：落点压到的异网铜皮同样需要让路
					for (const v of vc.vias) {
						prims = [...prims, { kind: 'line', net: netName, layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y } as RenderedPrim,
							{ kind: 'line', net: netName, layer: 2, x1: v.x, y1: v.y, x2: v.x, y2: v.y } as RenderedPrim];
					}
				}
			} finally {
				this.dynamicObstacles = saved;
				this.plannedVias = savedVias;
			}
		}
		if (!prims) return null;
		const out = new Set<string>();
		const probe: RenderedPrim[] = [...prims];
		for (const v of vias) {
			probe.push({ kind: 'line', net: netName, layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y } as RenderedPrim);
			probe.push({ kind: 'line', net: netName, layer: 2, x1: v.x, y1: v.y, x2: v.x, y2: v.y } as RenderedPrim);
		}
		for (const p of probe) {
			const pts = this.primPoints([p], 5);
			for (const o of soft) {
				if (!o.net || o.net === netName || out.has(o.net)) continue;
				if (o.layer !== undefined && o.layer !== p.layer) continue;
				for (const pt of pts) {
					if (Math.abs(o.x - pt.x) > o.r || Math.abs(o.y - pt.y) > o.r) continue;
					if (Math.hypot(o.x - pt.x, o.y - pt.y) < o.r) { out.add(o.net); break; }
				}
			}
		}
		return { prims, vias, crossed: [...out] };
	},

};

export function installGridMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
