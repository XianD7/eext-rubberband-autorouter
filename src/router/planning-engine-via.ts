/**
 * planning-engine / via 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		viaExactBad(x: number, y: number, netName: string, viaR: number, viaHole: number, skipVia?: PlannedVia): string | null;
		exactFrameOf(): any;
		viaObstacleClear(x: number, y: number, obs: RBObstacle[], viaR: number, netName: string, idx?: ObstacleIndex<RBObstacle>): boolean;
		viaSlotCandidates(pad: EnginePad, other: EnginePad, netName: string, topObs: RBObstacle[], bottomObs: RBObstacle[], viaR: number): Promise<Array<{ x: number; y: number; stub: RenderedPrim[] }>>;
		viaEdgeCandidate(src: EnginePad, dst: EnginePad, netName: string, pending?: RenderedPrim[]): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[]; length: number } | null>;
		tryViaSlotEviction(net: { name: string; pads: EnginePad[] }, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<boolean>;
		tryViaFallback(net: { name: string; pads: EnginePad[] }): Promise<boolean>;
	}
}

const methods = {
	/**
	 * 「过孔换层」候选走线（单条连接，兜底）：
	 *   顶层引出段 → 过孔 → 底层路径 →（过孔）→ 顶层引出段
	 *
	 * 只在两个单层（顶层、底层直连）都走不通时才使用 —— 优先单层布线，
	 * 能不换层就不换层。顶层被先布的网络占满时，这是最后的通路。
	 */
	/** 过孔铜环间距判定（障碍圆半径已含对方半宽+间距，过孔比走线粗要补差值） */
	/**
	 * 过孔落点精确净距（与终检 repairViaClearance.badAt 完全同口径）：
	 * 走线按 netRendered 真实图元求距、钻孔-钻孔、过孔-过孔。
	 * 焊盘由 viaPadClear 负责（精确形状），不含在此。
	 *
	 * 为什么必须精确：提交链旧口径 viaObstacleClear 用的是采样圆障碍，
	 * 圆与圆之间有采样缝 —— 过孔从缝里漏过去（实测 case12 提交时 20~22mil
	 * 的过孔-走线对多达十几个），终检按真实几何一查一个准，拆孔断网，
	 * 拥挤协商赚到的 71~73 网被拆回 67。提交口径必须 ≥ 终检口径，
	 * 违规才会在**求解时**被拒（换个落点），而不是提交后被拆（整网损失）。
	 */
	viaExactBad(this: PlanningEngine, x: number, y: number, netName: string, viaR: number, viaHole: number, skipVia?: PlannedVia): string | null {
		if ((globalThis as any).__RB_VERIFY_INDEX__ && !this.verifyLinear && !this.verifying.has('viaExactBad')) {
			return this.verified('viaExactBad', () => this.viaExactBad(x, y, netName, viaR, viaHole, skipVia));
		}
		const drc = this.drc;
		// 阈值 = EDA 实测要求（viaR + trackToPad + halfW，case12 实测 22.98mil）
		// + 0.1 余量。必须与 repairViaClearance.badAt 完全一致：提交口径更松 →
		// 终检拆除级联（整网损失）；更紧 → 冤杀合法落点（case12 实测 +0.4 时
		// 主阶段基础布通 68 → 56）。
		const need = viaR + drc.trackToPadMil + this.netW(netName) / 2 + 0.1;
		// 同步作用域索引（见 exactFrameOf）：候选 = 盒相交图元，按原遍历序（Map 序 × 图元序）
		// 逐个求距 → 「首个违规者」与线性扫描逐字一致
		const fr = this.exactScope && !this.verifyLinear ? this.exactFrameOf() : null;
		if (fr) {
			for (const id of fr.grid.querySorted(x - need, y - need, x + need, y + need)) {
				if (fr.nets[id] === netName) continue;
				const d = this.primPointDist(fr.prims[id], x, y);
				if (d < need) return `${fr.nets[id]} 走线 ${d.toFixed(2)}mil`;
			}
		} else for (const [nm, prims] of this.netRendered) {
			if (nm === netName) continue;
			for (const p of prims) {
				// 包围盒快拒（长走线板 netRendered 有数千图元，逐候选全量求距太贵）
				if (p.kind === 'line') {
					const minx = Math.min(p.x1!, p.x2!), maxx = Math.max(p.x1!, p.x2!);
					const miny = Math.min(p.y1!, p.y2!), maxy = Math.max(p.y1!, p.y2!);
					if (x + need < minx || x - need > maxx || y + need < miny || y - need > maxy) continue;
				} else {
					const r = (p.r ?? 0) + need;
					if (Math.abs((p.cx ?? 0) - x) > r || Math.abs((p.cy ?? 0) - y) > r) {
						// 圆弧外接盒不相交必安全；相交时内圈也要查（圆心距 < r - 弧半径 同样违规不可能，跳过）
						const inner = Math.abs(Math.hypot((p.cx ?? 0) - x, (p.cy ?? 0) - y) - (p.r ?? 0));
						if (inner >= need) continue;
					}
				}
				const d = this.primPointDist(p, x, y);
				if (d < need) return `${nm} 走线 ${d.toFixed(2)}mil`;
			}
		}
		// 钻孔-钻孔：EDA 的 Hole to Hole 规则按「孔壁到孔壁」判定
		//（otherClearance.hole2Hole，JLC 默认 0.3mm≈11.8mil），**同网也查**。
		// 旧口径 max(tt,tp)≈6mil 太松：case12 E2E 实测同网双过孔边距 11.02mil、
		// 过孔叠过孔 d=0 共 3 处 Hole to Hole 违规。
		const h2h = drc.holeToHoleMil ?? 12;
		const viaHoleR = (viaHole || 12) / 2;
		// 只扫带孔焊盘（holeD 记忆化，allPads 序；其余焊盘原循环里必 continue）
		for (const { pd, holeD } of this.padClearIndex().holePads) {
			if (pd.net === netName) continue;
			const d = Math.hypot(pd.x - x, pd.y - y);
			const needHH = holeD / 2 + viaHoleR + h2h + 0.2;
			if (d < needHH) return `${pd.net} 钻孔 ${d.toFixed(2)}mil`;
		}
		// 过孔-过孔：异网按铜环间距（Safe Spacing Via↔Via + 环宽）；
		// 同网铜皮可相连但**钻孔仍要孔壁间距**（同网重叠过孔 = Hole to Hole d=0）
		for (const w of this.plannedVias) {
			if (w === skipVia) continue;
			const d = Math.hypot(w.x - x, w.y - y);
			const needVV = w.net === netName
				? viaHoleR + (w.hole || 12) / 2 + h2h + 0.2
				: viaR + w.dia / 2 + Math.max(drc.trackToTrackMil, drc.trackToPadMil) + 0.4;
			if (d < needVV) return `${w.net} 过孔 ${d.toFixed(2)}mil`;
		}
		return null;
	},

	/**
	 * viaExactBad 的 netRendered 索引帧。**仅在 exactScope（viaSlotCandidates 网格扫描的纯同步段）内使用**：
	 * 该段内只调用纯判定函数，不可能改写 netRendered 及其图元；作用域由 try/finally 严格收口
	 * （任何 await / return / throw 之前都已关闭），所以帧不可能陈旧。
	 * 额外保险：每次取帧都比对 netRendered 的 条目数 + 每网数组引用与长度，不符即重建。
	 */
	exactFrameOf(this: PlanningEngine) {
		let f = this.exactFrame;
		if (f && f.size === this.netRendered.size) {
			let ok = true, i = 0;
			for (const arr of this.netRendered.values()) {
				const e = f.fp[i++];
				if (e[0] !== arr || e[1] !== arr.length) { ok = false; break; }
			}
			if (ok) return f;
		}
		const prims: RenderedPrim[] = [];
		const nets: string[] = [];
		const grid = new SpatialGrid(40);
		const fp: Array<[RenderedPrim[], number]> = [];
		for (const [nm, arr] of this.netRendered) {
			fp.push([arr, arr.length]);
			for (const p of arr) {
				const id = prims.length;
				prims.push(p);
				nets.push(nm);
				// 盒 = 图元几何上界（直线端点包络 / 圆弧外接圆）；viaExactBad 的快拒就是
				// 「查询点 ± need 与此盒相交」，圆弧采样点距离 ≥ 真实距离，故不会漏
				if (p.kind === 'line') {
					grid.insert(id, Math.min(p.x1!, p.x2!), Math.min(p.y1!, p.y2!), Math.max(p.x1!, p.x2!), Math.max(p.y1!, p.y2!));
				} else {
					const r = Math.abs(p.r ?? 0), cx = p.cx ?? 0, cy = p.cy ?? 0;
					grid.insert(id, cx - r, cy - r, cx + r, cy + r);
				}
			}
		}
		f = { prims, nets, grid, fp, size: this.netRendered.size };
		this.exactFrame = f;
		return f;
	},

	/**
	 * @param idx 可选：obs 的 ObstacleIndex（必须由同一数组建出且数组此后未被改写）。
	 *            仅用于缩小候选集；判定是「任一障碍过近」的布尔或，与遍历顺序无关。
	 */
	viaObstacleClear(this: PlanningEngine, x: number, y: number, obs: RBObstacle[], viaR: number, netName: string, idx?: ObstacleIndex<RBObstacle>): boolean {
		if ((globalThis as any).__RB_VERIFY_INDEX__ && idx && !this.verifyLinear && !this.verifying.has('viaObstacleClear')) {
			return this.verified('viaObstacleClear', () => this.viaObstacleClear(x, y, obs, viaR, netName, idx));
		}
		// 焊盘净距用精确形状单独校验（下方循环里跳过圆近似的焊盘障碍，
		// 避免密排焊盘的外接圆冤杀合法落点）。**必须在这里做**：过孔落点
		// 校验的所有路径都经过本函数，之前只在部分调用点补 viaPadClear，
		// viaEdgeCandidate 的落点因此漏检 —— 实测过孔被放到距异网长焊盘
		// 17.94mil（EDA 判定差 0.04mil），且集中在 LED/LCD 连接器排。
		if (!this.viaPadClear(x, y, viaR, netName)) return false;
		// 精确口径（与终检一致）：采样圆障碍有缝，过孔能从缝里漏到距真实
		// 走线 20~22mil 的位置，终检再拆（case12 实测拆掉协商赚的 4~6 网）
		const vs = this.netVia(netName);
		if (this.viaExactBad(x, y, netName, viaR, vs.hole)) return false;
		const viaExtra = viaR - this.netW(netName) / 2;
		const reach = viaExtra + Math.max(0, this.drc.trackToPadMil - this.drc.trackToTrackMil) + VIA_WALL_EXTRA;
		// 违规 ⇒ 圆心距 < o.r + reach ⇒ 过孔 ± reach 的盒与障碍盒（x±o.r）相交
		const q = Math.max(reach, 0);
		const cand = idx && !this.verifyLinear ? idx.near(x - q, y - q, x + q, y + q) : obs;
		for (const o of cand) {
			if (o.soft) continue;
			if (o.net === netName) continue;
			// 焊盘障碍已由 viaPadClear 按真实形状精确校验（圆外扩近似会冤杀
			// 1~5mil 的合法落点），这里只复查走线 / 静态 / 过孔障碍
			if (o.group?.startsWith('pad:')) continue;
			// EDA 的 Track↔Via 规则按焊盘间距执行（大于走线间距）
			if (Math.hypot(x - o.x, y - o.y) <
				o.r + viaExtra + Math.max(0, this.drc.trackToPadMil - this.drc.trackToTrackMil) + VIA_WALL_EXTRA) return false;
		}
		return true;
	},

	/**
	 * 顶层 SMD 焊盘的过孔落点候选（焊盘外）：
	 *  1. 出线射线步进（原模型，每方向只留最近可行点）
	 *  2. 射线全军覆没时局部网格回���——密集焊盘排/大工艺焊盘封死外围时，
	 *     合法落点只剩相邻焊盘之间的毫米级窄缝，从焊盘中心出发的任何射线
	 *     都会先撞进邻盘的净距圈；网格直接在缝隙里找落点，按距焊盘距离排序。
	 * 落点均通过：自家铜皮距离、全盘净距（viaPadClear）、引出段可行、
	 * 顶层+底层过孔净距。
	 */
	async viaSlotCandidates(
		this: PlanningEngine,
		pad: EnginePad, other: EnginePad, netName: string,
		topObs: RBObstacle[], bottomObs: RBObstacle[], viaR: number,
	): Promise<Array<{ x: number; y: number; stub: RenderedPrim[] }>> {
		const term = this.padTerminal(pad);
		// topObs/bottomObs 是调用方的快照数组（构建后不再改写）→ 全量索引按数组缓存，两端点共用
		const topIdx = ObstacleIndex.of(topObs), bottomIdx = ObstacleIndex.of(bottomObs);
		const cands = buildExitCandidates(term, other, this.escapeMargin);
		const out: Array<{ x: number; y: number; stub: RenderedPrim[] }> = [];
		const lineStub = (x: number, y: number): RenderedPrim[] =>
			[{ kind: 'line', net: netName, layer: 1, x1: pad.x, y1: pad.y, x2: x, y2: y }];
		// 步进阶梯一直探到 400mil：0.5mm 间距的 QFP/连接器引脚区内几何上
		// 放不下任何过孔（孔+环+两侧净距 > 引脚间隙），过孔必须落在引脚区
		// 之外 —— 只探到 ~90mil 时整个引脚排区域被判「无槽位」，密集排
		// 附近的网络会集体失去换层兜底（实测某板 82 次网格全灭全是这个原因）。
		const slotSteps = [
			viaR + 4, viaR + 16, viaR + 32, viaR + 52, viaR + 78,
			viaR + 112, viaR + 152, viaR + 200, viaR + 256, viaR + 320, viaR + 400,
		];
		const dbg = !!(globalThis as any).__RB_DEBUG__;
		const rayDiag: string[] = [];
		for (const c of cands) {
			const deg = Math.round(Math.atan2(c.dirY, c.dirX) * 180 / Math.PI);
			if (!stubFeasible(term, c.x, c.y, topObs, netName, topIdx)) {
				if (dbg) rayDiag.push(`${deg}°:出线即挡`);
				continue;
			}
			// 步进首档 ≥ 过孔半径 + 4mil，再沿方向续推直到铜环完全离开
			// 自家焊盘铜皮：斜向出线时距离增长率 < 1（45° 只有 0.707），
			// 只按 viaR 步进会让过孔铜环压进焊盘 2~4mil。
			let placed = false;
			for (const step of slotSteps) {
				let x = c.x + c.dirX * step, y = c.y + c.dirY * step;
				for (let i = 0; i < 16 && this.padCopperDistance(pad, x, y) < viaR + 4; i++) {
					x += c.dirX * 4;
					y += c.dirY * 4;
				}
				if (this.padCopperDistance(pad, x, y) < viaR + 4) {
					if (dbg) rayDiag.push(`${deg}°:自家铜皮@${step.toFixed(0)}`);
					continue;
				}
				if (!this.viaPadClear(x, y, viaR, netName)) {
					if (dbg) rayDiag.push(`${deg}°:焊盘净距@${step.toFixed(0)}`);
					continue;
				}
				if (!stubFeasible(term, x, y, topObs, netName, topIdx)) {
					if (dbg) rayDiag.push(`${deg}°:引出段被挡@${step.toFixed(0)}`);
					continue;
				}
				if (!this.viaObstacleClear(x, y, topObs, viaR, netName, topIdx)) {
					if (dbg) rayDiag.push(`${deg}°:顶层净距@${step.toFixed(0)}`);
					continue;
				}
				if (!this.viaObstacleClear(x, y, bottomObs, viaR, netName, bottomIdx)) {
					if (dbg) rayDiag.push(`${deg}°:底层净距@${step.toFixed(0)}`);
					continue;
				}
				out.push({ x, y, stub: lineStub(x, y) });
				placed = true;
				break;   // 同一方向只保留最近的可行过孔
			}
			if (dbg && !placed && rayDiag[rayDiag.length - 1]?.startsWith(`${deg}°`) === false) {
				rayDiag.push(`${deg}°:阶梯尽@400`);
			}
		}
		if (dbg && out.length === 0 && rayDiag.length) {
			console.warn(`[RRouter] [viaSlot] ${netName} pad(${pad.x.toFixed(0)},${pad.y.toFixed(0)}) 射线全灭: ${rayDiag.join(' ')}`);
		}
		if (out.length === 0) {
			const R = Math.max(150, (pad.radius + viaR) * 2 + 40);
			const step = 8;
			const x0 = Math.ceil((pad.x - R) / step) * step;
			const y0 = Math.ceil((pad.y - R) / step) * step;
			// L 形引出段的第二段起点（拐角处没有焊盘铜皮可豁免，用零半径端点）
			const cornerTerm = (cx: number, cy: number): PadTerminal => ({
				...term, x: cx, y: cy, outline: [{ x: 0, y: 0, r: 0.5 }],
			});
			// 邻域子集：网格逐点检查只可能撞上焊盘附近 R+余量 内的障碍；全量障碍
			//（密集板 8000+）× 万级网格点 = 最坏上亿次几何判定，纯烧分钟
			const nearBox = (o: RBObstacle) =>
				Math.abs(o.x - pad.x) <= R + 120 && Math.abs(o.y - pad.y) <= R + 120;
			const localTop = topObs.filter(nearBox);
			const localBottom = bottomObs.filter(nearBox);
			// 网格内的数千次判定只面对这个小子集 → 给它建局部索引（localTop 顺序不变，仍供路由器兜底使用）
			const localTopIdx = new ObstacleIndex(localTop), localBottomIdx = new ObstacleIndex(localBottom);
			const lFeasible = (cx: number, cy: number, gx2: number, gy2: number): boolean =>
				stubFeasible(term, cx, cy, localTop, netName, localTopIdx) &&
				stubFeasible(cornerTerm(cx, cy), gx2, gy2, localTop, netName, localTopIdx);
			type Slot = { x: number; y: number; d: number; kind: 'line' | 'bend' | 'router'; bend?: { x: number; y: number } };
			const grid: Slot[] = [];
			let rej = { own: 0, pads: 0, via: 0 };
			// 同步作用域：下面的网格扫描全程无 await，只调用纯判定函数（不改 netRendered / 图元），
			// viaExactBad 在此期间可用 netRendered 索引帧；finally 保证任何出口（含 return / 抛错）都关闭，
			// 之后的路由器兜底（有 await）再也看不到帧。
			this.exactScope = true;
			this.exactFrame = null;
			try {
			for (let gx = x0; gx <= pad.x + R; gx += step) {
				if (this.checkCancelled() || Date.now() > this.planDeadline) return out;
				for (let gy = y0; gy <= pad.y + R; gy += step) {
					const d = Math.hypot(gx - pad.x, gy - pad.y);
					if (d < pad.radius || d > R) continue;
					if (this.padCopperDistance(pad, gx, gy) < viaR + 4) { rej.own++; continue; }
					if (!this.viaPadClear(gx, gy, viaR, netName)) { rej.pads++; continue; }
					// 引出段形态：直线 → L 形拐 → 留给可视图路由器绕行
					let slot: Slot;
					if (stubFeasible(term, gx, gy, localTop, netName, localTopIdx)) {
						slot = { x: gx, y: gy, d, kind: 'line' };
					} else if (lFeasible(gx, pad.y, gx, gy)) {
						slot = { x: gx, y: gy, d, kind: 'bend', bend: { x: gx, y: pad.y } };
					} else if (lFeasible(pad.x, gy, gx, gy)) {
						slot = { x: gx, y: gy, d, kind: 'bend', bend: { x: pad.x, y: gy } };
					} else {
						slot = { x: gx, y: gy, d, kind: 'router' };
					}
					if (!this.viaObstacleClear(gx, gy, localTop, viaR, netName, localTopIdx) ||
						!this.viaObstacleClear(gx, gy, localBottom, viaR, netName, localBottomIdx)) { rej.via++; continue; }
					grid.push(slot);
				}
			}
			} finally {
				this.exactScope = false;
				this.exactFrame = null;
			}
			const rank = (s: Slot) => (s.kind === 'line' ? 0 : s.kind === 'bend' ? 1 : 2);
			grid.sort((p, q) => rank(p) - rank(q) || p.d - q.d);
			const good = grid.filter(s => s.kind !== 'router').slice(0, this.viaBreadth >= 12 ? 10 : 6);
			for (const g of good) {
				let stub: RenderedPrim[];
				if (g.kind === 'line') {
					stub = lineStub(g.x, g.y);
				} else {
					const s1: RenderedPrim = { kind: 'line', net: netName, layer: 1, x1: pad.x, y1: pad.y, x2: g.bend!.x, y2: g.bend!.y };
					const s2: RenderedPrim = { kind: 'line', net: netName, layer: 1, x1: g.bend!.x, y1: g.bend!.y, x2: g.x, y2: g.y };
					// L 形拐角切线圆角：直角拐弯既难看又挤占邻侧净空
					const f = fanoutFillet(
						{ x1: s1.x1!, y1: s1.y1!, x2: s1.x2!, y2: s1.y2! },
						{ x1: s2.x1!, y1: s2.y1!, x2: s2.x2!, y2: s2.y2! },
						Math.min(24, traceWidthForNet(this.drc, netName) * 3),
					);
					stub = f
						? (f.prims as RenderedPrim[]).map(q => ({ ...q, net: netName, layer: 1 }))   // fanoutFillet 纯几何：补 net/layer
						: [s1, s2];
				}
				out.push({ x: g.x, y: g.y, stub });
			}
			// 直线 / L 形全灭时落点仍可能可达（邻盘净距圈之间有斜向通道）：
			// 用可视图路由器铺顶层引出段，可绕开直线与单拐覆盖不到的形态。
			if (good.length === 0) {
				let routerOk = 0;
				for (const g of grid.filter(s => s.kind === 'router').slice(0, 6)) {
					if (this.checkCancelled() || Date.now() > this.planDeadline) return out;
					const r = await routePadEdge(term, cornerTerm(g.x, g.y), localTop, netName,
						{ isCancelled: () => this.checkCancelled() });
					if (!r.ok || r.prims.length === 0) continue;
					out.push({
						x: g.x, y: g.y,
						stub: r.prims.map(pr => pr.kind === 'line'
							? { kind: 'line', net: netName, layer: 1, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
							: {
								kind: 'arc', net: netName, layer: 1,
								cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep,
							}),
					});
					routerOk++;
					if (routerOk >= 3) break;
				}
				if (routerOk === 0) {
					console.warn(`[RRouter] [viaSlot] ${netName} pad(${pad.x.toFixed(0)},${pad.y.toFixed(0)}) 网格全灭(含路由器兜底): ` +
						`own=${rej.own} pads=${rej.pads} via=${rej.via} R=${R.toFixed(0)}`);
				}
			}
		}
		return out;
	},

	async viaEdgeCandidate(
		this: PlanningEngine,
		src: EnginePad, dst: EnginePad, netName: string, pending?: RenderedPrim[],
	): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[]; length: number } | null> {
		if (!this.hasBottomLayer) return null;
		const drc = this.drc;
		const topLayer = 1, bottomLayer = 2;
		const vs = this.netVia(netName);
		const viaDia = vs.dia;
		const viaHole = vs.hole;
		const viaR = viaDia / 2;

		const allObs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, netName),
			...this.dynamicObstacles,
		];
		const topObs = allObs.filter(o => o.layer === undefined || o.layer === topLayer);
		const bottomObs = allObs.filter(o => o.layer === undefined || o.layer === bottomLayer);

		// 引出段清障与过孔净距统一走 viaObstacleClear / viaSlotCandidates
		const viaClear = (x: number, y: number, obs: RBObstacle[]): boolean =>
			this.viaObstacleClear(x, y, obs, viaR, netName);

		interface Anchor {
			x: number; y: number;
			stub: RenderedPrim[];
			via: { x: number; y: number } | null;
			stubLen: number;
		}

		// 每个端点的落点候选：
		//  - 通孔 / 底层焊盘：直接在底层出图，无需过孔
		//  - 顶层 SMD：出线射线步进 + 网格回退（viaSlotCandidates），
		//    找既满足顶层引出段、又满足过孔间距（顶层 + 底层）的位置
		const stubLenOf = (prims: RenderedPrim[]): number => prims.reduce((s, p) =>
			p.kind === 'line'
				? s + Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0))
				: s + Math.abs(p.sweep ?? 0) * (p.r ?? 0), 0);
		const endAnchors = async (pad: EnginePad, other: EnginePad): Promise<Anchor[]> => {
			if (pad.layer === 12 || pad.layer === bottomLayer) {
				return [{ x: pad.x, y: pad.y, stub: [], via: null, stubLen: 0 }];
			}
			if (pad.layer !== topLayer) return [];
			const out: Anchor[] = [];
			// 允许焊盘打孔时，焊盘中心是最短的换层点（过孔直接落在 SMD 焊盘上）
			if (this.allowViaInPad &&
				this.viaPadClear(pad.x, pad.y, viaR, netName) &&
				viaClear(pad.x, pad.y, topObs) && viaClear(pad.x, pad.y, bottomObs)) {
				out.push({
					x: pad.x, y: pad.y, stub: [],
					via: { x: pad.x, y: pad.y }, stubLen: 0,
				});
			}
			for (const c of await this.viaSlotCandidates(pad, other, netName, topObs, bottomObs, viaR)) {
				out.push({
					x: c.x, y: c.y,
					stub: c.stub,
					via: { x: c.x, y: c.y },
					stubLen: stubLenOf(c.stub),
				});
			}
			return out;
		};

		const anchorsA = await endAnchors(src, dst);
		const anchorsB = await endAnchors(dst, src);
		if ((globalThis as any).__RB_GRID_DEBUG__) {
			this.log(`[via-debug] ${netName} ${src.id}(L${src.layer})→${dst.id}(L${dst.layer}) anchorsA=${anchorsA.length} anchorsB=${anchorsB.length}`, 'info');
		}
		if (!anchorsA.length || !anchorsB.length) {
			if ((globalThis as any).__RB_TIGHTEN_DIAG__) {
				this.log(`[via-diag] ${netName} ${src.id}(L${src.layer})→${dst.id}(L${dst.layer}) 锚点不足 A=${anchorsA.length} B=${anchorsB.length}`, 'info');
			}
			return null;
		}

		// 按「引出段总长 + 底层直线距离」升序逐对尝试落点：
		// 估值最优的一对底层未必走得通（会被先布网络的斜线封死），
		// 失败就换下一对，而不是直接放弃。
		// 形态惩罚（等效 mil）：只按长度挑落点会选出 45° 斜引出段，
		// ① 在过孔处与底层段折成锐角（视觉上的 V 形折返）；
		// ② 在焊盘处与本网已有出线夹成楔形锐角（酸角/难加工）。
		const existing = [...(this.netRendered.get(netName) ?? []), ...(pending ?? [])];
		const turnPenalty = (a: Anchor, b: Anchor): number => {
			let pen = 0;
			const bx = b.x - a.x, by = b.y - a.y;
			const bl = Math.hypot(bx, by);
			const turnAt = (d1: { x: number; y: number } | null, d2x: number, d2y: number): number => {
				if (!d1 || bl < 1) return 0;
				const c = (d1.x * d2x + d1.y * d2y) / bl;
				const deg = Math.acos(Math.max(-1, Math.min(1, c))) * 180 / Math.PI;
				return deg > 45 ? (deg - 45) * 1.5 : 0;
			};
			// A 端：引出段到达过孔的行进方向 → 底层 A→B 方向
			if (a.via) pen += turnAt(stubEndDir(a.stub), bx, by);
			// B 端：底层到达过孔后沿引出段反向走回焊盘
			if (b.via) {
				const d = stubEndDir(b.stub);
				pen += turnAt(d ? { x: -d.x, y: -d.y } : null, bx, by);
			}
			pen += wedgePenalty(src, a.stub) + wedgePenalty(dst, b.stub);
			return pen;
		};
		const wedgePenalty = (pad: EnginePad, stub: RenderedPrim[]): number => {
			if (!stub.length) return 0;
			const s = primDepartDir(stub[0], pad.x, pad.y);
			if (!s) return 0;
			let pen = 0;
			for (const p of existing) {
				const e = primDepartDir(p, pad.x, pad.y);
				if (!e) continue;
				const incl = Math.acos(Math.max(-1, Math.min(1, s.x * e.x + s.y * e.y))) * 180 / Math.PI;
				if (incl < 90) pen += (90 - incl) * 2;
			}
			return pen;
		};
		const pairs: Array<{ a: Anchor; b: Anchor; est: number }> = [];
		for (const a of anchorsA) {
			for (const b of anchorsB) {
				pairs.push({ a, b, est: a.stubLen + b.stubLen + Math.hypot(a.x - b.x, a.y - b.y) + turnPenalty(a, b) });
			}
		}
		pairs.sort((p, q) => p.est - q.est);

		const bottomFor = async (A: Anchor, B: Anchor): Promise<RenderedPrim[] | null> => {
			// 底层路径：直连优先，被挡才跑可视图
			// 被挡 ⇒ 障碍圆心到线段距离 < o.r ⇒ 障碍盒与线段包围盒相交；索引只缩小候选（布尔或，与顺序无关）
			const blockedBy = (o: RBObstacle): boolean =>
				!o.soft && o.net !== netName && pointSegDist(o.x, o.y, A.x, A.y, B.x, B.y) < o.r - 0.05;
			const bottomBlocked = ObstacleIndex.of(bottomObs).near(
				Math.min(A.x, B.x) - 1e-6, Math.min(A.y, B.y) - 1e-6,
				Math.max(A.x, B.x) + 1e-6, Math.max(A.y, B.y) + 1e-6).some(blockedBy);
			if ((globalThis as any).__RB_VERIFY_INDEX__ && bottomBlocked !== bottomObs.some(blockedBy)) {
				throw new Error('[RB_VERIFY_INDEX] bottomFor mismatch');
			}
			if (!bottomBlocked) {
				return [{
					kind: 'line', net: netName, layer: bottomLayer,
					x1: A.x, y1: A.y, x2: B.x, y2: B.y,
				}];
			}
			const r = await routeConnection(
				{ x: A.x, y: A.y }, { x: B.x, y: B.y },
				bottomObs, netName, [150, 500], 1500,
				() => this.checkCancelled(),
			);
			if (!r.ok || r.prims.length === 0) return null;
			return r.prims.map(pr => pr.kind === 'line'
				? { kind: 'line' as const, net: netName, layer: bottomLayer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
				: {
					kind: 'arc' as const, net: netName, layer: bottomLayer,
					cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep,
				});
		};

		let pickA: Anchor | null = null, pickB: Anchor | null = null;
		let bottomPrims: RenderedPrim[] | null = null;
		let tried = 0;
		for (const { a, b } of pairs.slice(0, this.viaBreadth)) {
			if (this.checkCancelled()) return null;
			tried++;
			const bp = await bottomFor(a, b);
			if (bp) { pickA = a; pickB = b; bottomPrims = bp; break; }
			if ((globalThis as any).__RB_GRID_DEBUG__) {
				this.log(`[via-debug] ${netName} pair#${tried} A(${a.x.toFixed(0)},${a.y.toFixed(0)}) B(${b.x.toFixed(0)},${b.y.toFixed(0)}) 底层路径失败`, 'warn');
			}
		}
		if (!pickA || !pickB || !bottomPrims) {
			if ((globalThis as any).__RB_GRID_DEBUG__) {
				this.log(`[via-debug] ${netName} ${src.id}→${dst.id} 全部 ${tried} 对候选失败`, 'warn');
			}
			if ((globalThis as any).__RB_TIGHTEN_DIAG__) {
				this.log(`[via-diag] ${netName} ${src.id}(L${src.layer})→${dst.id}(L${dst.layer}) ${tried} 对候选全败（底层路径不通/微移失败）`, 'info');
			}
			return null;
		}

		const prims: RenderedPrim[] = [];
		if (pickA.stub.length) prims.push(...pickA.stub);
		prims.push(...bottomPrims);
		if (pickB.stub.length) prims.push(...pickB.stub);
		const vias: PlannedVia[] = [];
		if (pickA.via) vias.push({ net: netName, x: pickA.via.x, y: pickA.via.y, dia: viaDia, hole: viaHole });
		if (pickB.via) vias.push({ net: netName, x: pickB.via.x, y: pickB.via.y, dia: viaDia, hole: viaHole });

		let length = pickA.stubLen + pickB.stubLen;
		for (const p of bottomPrims) {
			length += p.kind === 'line'
				? Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0))
				: Math.abs(p.sweep ?? 0) * (p.r ?? 0);
		}
		return { prims, vias, length };
	},

	/**
	 * 过孔槽位驱逐：失败网的顶层过孔落点若被「单一其它网络的已布铜皮」独占封死
	 * （剔除该网全部障碍后槽位即可用），撕毁该网重排 —— 过孔槽位是跨网互斥的
	 * 稀缺资源，贪心顺序一旦错位就会把后来者全部封死（62 板 6 网全要过孔、
	 * 槽位列完全重叠时，任何固定顺序都收敛在 3/6）。
	 *
	 * 条件从严（不为 hopeless 几何白拆已布网）：
	 *  - 只看完全未布的网络（零图元）；
	 *  - 只统计「直线 / L 形引出段可行 + 焊盘过滤通过」的落点，且其过孔净距
	 *    违反障碍恰好全部属于单一其它网络（板边圈等无主障碍视为永久阻挡）；
	 *  - 每对「失败网 × 被拆网」只试一次（防乒乓），每网最多拆 3 个对象网。
	 *
	 * 返回 true 表示本网已借此布通（被拆网已就地重布，失败则留待后续兜底）。
	 */
	async tryViaSlotEviction(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		networks: Array<{ name: string; pads: EnginePad[] }>,
	): Promise<boolean> {
		if (!this.hasBottomLayer) return false;
		// 每次驱逐尝试 = 拆网 + 两次整网重布，代价大：全局限次，且剩余预算不足 120s 时不再尝试
		if (this.evictionAttempts >= 6) return false;
		if (Date.now() > this.planDeadline - 120_000) return false;
		const drc = this.drc;
		const vs = this.netVia(net.name);
		const viaDia = vs.dia;
		const viaR = viaDia / 2;
		const viaExtra = viaR - this.netW(net.name) / 2;
		const bonus = Math.max(0, drc.trackToPadMil - drc.trackToTrackMil);

		const topObs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, net.name),
			...this.dynamicObstacles,
		].filter(o => o.layer === undefined || o.layer === 1);
		const bottomObs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, net.name),
			...this.dynamicObstacles,
		].filter(o => o.layer === undefined || o.layer === 2);

		// 本网需要过孔的顶层 SMD 焊盘：找不到就不用驱逐（TH/底层盘直接走底层）
		const topSmd = net.pads.filter(p => p.layer === 1 && p.padType === 'smd');
		if (!topSmd.length) return false;

		// 与 viaSlotCandidates 网格回退同口径的落点扫描，这里只做「可驱逐性」归因：
		// 落点的过孔净距违反障碍若恰为单一其它网络 ⇒ 拆它即可解锁该落点
		const freedBy = new Map<string, number>();
		for (const pad of topSmd) {
			const other = [...net.pads]
				.filter(p => p !== pad)
				.sort((a, b) => Math.hypot(a.x - pad.x, a.y - pad.y) - Math.hypot(b.x - pad.x, b.y - pad.y))[0];
			if (!other) continue;
			const term = this.padTerminal(pad);
			const cornerTerm = (cx: number, cy: number): PadTerminal => ({
				...term, x: cx, y: cy, outline: [{ x: 0, y: 0, r: 0.5 }],
			});
			// 邻域子集：同 viaSlotCandidates 网格回退 —— 万级网格点 × 全量障碍
			// 是最坏上亿次几何判定，只查焊盘附近 R+余量 内的障碍
			const R = Math.max(150, (pad.radius + viaR) * 2 + 40);
			const nearBox = (o: RBObstacle) =>
				Math.abs(o.x - pad.x) <= R + 120 && Math.abs(o.y - pad.y) <= R + 120;
			const localTop = topObs.filter(nearBox);
			const localBottom = bottomObs.filter(nearBox);
			const lFeasible = (cx: number, cy: number, gx2: number, gy2: number): boolean =>
				stubFeasible(term, cx, cy, localTop, net.name) &&
				stubFeasible(cornerTerm(cx, cy), gx2, gy2, localTop, net.name);
			const step = 8;
			for (let gx = Math.ceil((pad.x - R) / step) * step; gx <= pad.x + R; gx += step) {
				if (this.checkCancelled() || Date.now() > this.planDeadline) return false;
				for (let gy = Math.ceil((pad.y - R) / step) * step; gy <= pad.y + R; gy += step) {
					const d = Math.hypot(gx - pad.x, gy - pad.y);
					if (d < pad.radius || d > R) continue;
					if (this.padCopperDistance(pad, gx, gy) < viaR + 4) continue;
					if (!this.viaPadClear(gx, gy, viaR, net.name)) continue;
					// 引出段本身进不去的落点，拆过孔也救不了（可视图绕行形态不纳入）
					const stubOk = stubFeasible(term, gx, gy, localTop, net.name) ||
						lFeasible(gx, pad.y, gx, gy) || lFeasible(pad.x, gy, gx, gy);
					if (!stubOk) continue;
					if (this.viaObstacleClear(gx, gy, localTop, viaR, net.name) &&
						this.viaObstacleClear(gx, gy, localBottom, viaR, net.name)) continue;   // 本来就可用的槽位
					// 归因：与 viaObstacleClear 同口径，找净距违反的障碍主
					const violating = new Set<string>();
					let permanent = false;
					for (const o of [...topObs, ...bottomObs]) {
						if (o.soft || o.net === net.name) continue;
						if (o.group?.startsWith('pad:')) continue;   // 焊盘净距由 viaPadClear 单独校验
						if (Math.hypot(gx - o.x, gy - o.y) <
							o.r + viaExtra + bonus + 0.1) {
							if (o.net) violating.add(o.net);
							else permanent = true;   // 板边圈等无主障碍拆不掉
						}
					}
					if (permanent || violating.size !== 1) continue;
					const b = [...violating][0];
					freedBy.set(b, (freedBy.get(b) ?? 0) + 1);
				}
			}
		}
		if (!freedBy.size) return false;

		const blockers = [...freedBy.entries()].sort((a, b) => b[1] - a[1]).slice(0, 3);
		for (const [blocker, slots] of blockers) {
			if (!this.routedOrder.includes(blocker)) continue;
			// 弱信号不值得拆：只解锁 1 个槽位时收益太小（62 板实测两次单槽驱逐全部白拆）
			if (slots < 2) continue;
			// 大网不拆：重布代价与其连接数成正比（GND 类电源地网撕一次要重布几十条）
			const blockerNet = networks.find(n => n.name === blocker);
			if (blockerNet && blockerNet.pads.length > 8) continue;
			const key = `${net.name}|${blocker}`;
			if (this.evictionTried.has(key)) continue;
			this.evictionTried.add(key);
			this.evictionAttempts++;
			this.log(`过孔槽位驱逐：${net.name} 的落点被 ${blocker} 独占封死（可解锁 ${slots} 个），拆网重排`, 'warn');
			// 快照被拆网络的原走线：本动作绝不净损失已布网络——
			// 目标网没布通且被拆网也没救回时，整体回滚到驱逐前的已知好状态
			const savedBlocker = {
				prims: [...(this.netRendered.get(blocker) ?? [])],
				vias: this.plannedVias.filter(v => v.net === blocker),
			};
			const savedOrderIdx = this.routedOrder.indexOf(blocker);
			this.ripupNet(blocker);
			const ok = await this.routeNetEdges(net);
			const rok = blockerNet ? await this.routeNetEdges(blockerNet) : false;
			// 被拆网重布失败不能悬空：stillFailed 快照里没有它，直接走普通过孔兜底
			if (!rok) {
				this.log(`过孔槽位驱逐：重布 ${blocker} 失败，转过孔兜底`, 'warn');
				if (blockerNet) await this.tryViaFallback(blockerNet);
			}
			if (ok) {
				this.log(`过孔槽位驱逐：${net.name} 布通`, 'success');
				return true;
			}
			// 目标网没布通且被拆网也没救回 → 恢复被拆网原走线，再试下一个候选
			if (blockerNet && !this.routedOrder.includes(blocker)) {
				this.ripupNetInternal(blocker, true);
				if (savedBlocker.prims.length) {
					this.netRendered.set(blocker, [...savedBlocker.prims]);
					this.addRenderedToObstacles(mergePrims(savedBlocker.prims));
				}
				this.plannedVias = this.plannedVias.filter(v => v.net !== blocker).concat(savedBlocker.vias);
				for (const v of savedBlocker.vias) {
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle',
						x: v.x, y: v.y, r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
					});
				}
				this.markAllEdgesDone(blockerNet);
				if (savedOrderIdx >= 0) {
					this.routedOrder.splice(Math.min(savedOrderIdx, this.routedOrder.length), 0, blocker);
				}
				this.callbacks.onNetUpdate?.(
					blocker, mergePrims(savedBlocker.prims), savedBlocker.vias,
					savedBlocker.prims.length > 0, this.padProgress(blockerNet),
				);
			}
		}
		return false;
	},

	/**
	 * 过孔换层兜底：顶层 SMD 焊盘 → 顶层引出段 → 过孔 → 底层最短路径 → 过孔 → 顶层引出段 → 顶层焊盘。
	 * 出线方向取自出线候选集（朝目标方向优先），仅在底层成功、且过孔/顶层引出段满足间距时提交。
	 */
	async tryViaFallback(this: PlanningEngine, net: { name: string; pads: EnginePad[] }): Promise<boolean> {
		if (net.pads.length < 2) return false;
		if (!this.hasBottomLayer) return false;
		const a = net.pads[0], b = net.pads[net.pads.length - 1];
		const topLayer = 1, bottomLayer = 2;
		const drc = this.drc;
		// 过孔钻孔需满足板厂最小 0.3mm，环宽至少 6mil
		const vs = this.netVia(net.name);
		const viaDia = vs.dia;
		const viaHole = vs.hole;
		const viaR = viaDia / 2;
		const viaExtra = viaR - traceWidthForNet(drc, net.name) / 2;

		const topObs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, net.name),
			...this.dynamicObstacles,
		].filter(o => o.layer === undefined || o.layer === topLayer);
		const bottomObs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, net.name),
			...this.dynamicObstacles,
		].filter(o => o.layer === undefined || o.layer === bottomLayer);

		const viaClear = (x: number, y: number, obs: RBObstacle[]): boolean => {
			// 精确口径（与终检一致）：采样圆障碍有缝，见 viaExactBad 注释
			if (this.viaExactBad(x, y, net.name, viaR, viaHole)) return false;
			for (const o of obs) {
				if (o.soft) continue;
				if (o.net === net.name) continue;
				// 焊盘障碍已由 viaPadClear 按真实形状精确校验（口径与 viaObstacleClear 一致）
				if (o.group?.startsWith('pad:')) continue;
				// EDA 的 Track↔Via 规则按焊盘间距执行（大于走线间距）
				if (Math.hypot(x - o.x, y - o.y) <
					o.r + viaExtra + Math.max(0, drc.trackToPadMil - drc.trackToTrackMil) + 0.1) return false;
			}
			return true;
		};

		interface EndSetup {
			via: { x: number; y: number } | null;
			stub: RenderedPrim[];
			bottom: { x: number; y: number };
		}

		// 顶层 SMD 焊盘需要引出段+过孔；TH / 底层焊盘可直接从焊盘中心走底层。
		// 返回全部可行候选（不止首个），供两端配对挑「引出段总长+底层跨距」最短的组合
		const setupEnds = async (pad: EnginePad, other: EnginePad): Promise<EndSetup[]> => {
			if (pad.layer === 12 || pad.layer === bottomLayer) {
				return [{ via: null, stub: [], bottom: { x: pad.x, y: pad.y } }];
			}
			if (pad.layer !== topLayer) return [];
			const ends: EndSetup[] = [];
			// 允许焊盘打孔时优先在焊盘中心换层
			if (this.allowViaInPad &&
				this.viaPadClear(pad.x, pad.y, viaR, net.name) &&
				viaClear(pad.x, pad.y, topObs) && viaClear(pad.x, pad.y, bottomObs)) {
				ends.push({ via: { x: pad.x, y: pad.y }, stub: [], bottom: { x: pad.x, y: pad.y } });
			}
			// 出线射线步进 + 网格回退（含 L 形 / 路由器绕行引出段），候选按序追加
			const cands = await this.viaSlotCandidates(pad, other, net.name, topObs, bottomObs, viaR);
			for (const c of cands.slice(0, 9)) {
				ends.push({
					via: { x: c.x, y: c.y },
					stub: c.stub,
					bottom: { x: c.x, y: c.y },
				});
			}
			return ends;
		};

		// 两端各取多个候选，按「引出段总长 + 底层跨距」从小到大配对，依次尝试
		const stubLen = (e: EndSetup): number => e.stub.reduce((s, pr) =>
			pr.kind === 'line'
				? s + Math.hypot((pr.x2 ?? 0) - (pr.x1 ?? 0), (pr.y2 ?? 0) - (pr.y1 ?? 0))
				: pr.kind === 'arc' ? s + Math.abs((pr.r ?? 0) * (pr.sweep ?? 0)) : s, 0);
		const endAs = await setupEnds(a, b);
		const endBs = await setupEnds(b, a);
		if (!endAs.length || !endBs.length) {
			this.log(`过孔兜底 ${net.name}：顶层出线或过孔位置不可用`, 'info');
			return false;
		}
		const pairs: Array<[EndSetup, EndSetup]> = [];
		for (const ea of endAs) {
			for (const eb of endBs) pairs.push([ea, eb]);
		}
		const pairCost = (p: [EndSetup, EndSetup]): number =>
			stubLen(p[0]) + stubLen(p[1]) + Math.hypot(p[0].bottom.x - p[1].bottom.x, p[0].bottom.y - p[1].bottom.y);
		pairs.sort((p, q) => pairCost(p) - pairCost(q));

		let routed = false;
		for (const [endA, endB] of pairs.slice(0, this.viaBreadth >= 12 ? 10 : 4)) {
			if (this.checkCancelled() || Date.now() > this.planDeadline) return false;
			// 底层优先直连（任意角度最短线），被挡时才跑可视图
			const bottomBlocked = bottomObs.some(o =>
				!o.soft && o.net !== net.name &&
				pointSegDist(o.x, o.y, endA.bottom.x, endA.bottom.y, endB.bottom.x, endB.bottom.y) < o.r - 0.05);
			let bottomPrims: RenderedPrim[];
			if (!bottomBlocked) {
				bottomPrims = [{
					kind: 'line', net: net.name, layer: bottomLayer,
					x1: endA.bottom.x, y1: endA.bottom.y, x2: endB.bottom.x, y2: endB.bottom.y,
				}];
			} else {
				const bottomRoute = await routeConnection(endA.bottom, endB.bottom, bottomObs, net.name, [150, 500], 3000,
					() => this.checkCancelled());
				if (!bottomRoute.ok || bottomRoute.prims.length === 0) continue;
				bottomPrims = bottomRoute.prims.map(pr => pr.kind === 'line'
					? { kind: 'line', net: net.name, layer: bottomLayer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 }
					: {
						kind: 'arc', net: net.name, layer: bottomLayer,
						cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep,
					});
			}

			const rendered: RenderedPrim[] = [];
			if (endA.stub.length) rendered.push(...endA.stub);
			rendered.push(...bottomPrims);
			if (endB.stub.length) rendered.push(...endB.stub);

			const vias: PlannedVia[] = [];
			if (endA.via) vias.push({ net: net.name, x: endA.via.x, y: endA.via.y, dia: viaDia, hole: viaHole });
			if (endB.via) vias.push({ net: net.name, x: endB.via.x, y: endB.via.y, dia: viaDia, hole: viaHole });

			const mergedRender = mergePrims(rendered);
			// 提交互检（与 routeNetEdges 同一道安全网）：兜底路径此前完全不校验，
			// 实测 Track to Via / SMD Pad to Via 违规来自这里
			if (!this.primsClearOfDynamic(mergedRender, net.name)) {
				this.log(`过孔兜底 ${net.name}：提交互检发现间距违规，换下一组候选`, 'warn');
				continue;
			}
			let viaBlocked = false;
			for (const v of vias) {
				if (!this.viaObstacleClear(v.x, v.y, this.dynamicObstacles, viaR, net.name)) { viaBlocked = true; break; }
			}
			if (viaBlocked) {
				this.log(`过孔兜底 ${net.name}：过孔落点与既有铜皮过近，换下一组候选`, 'warn');
				continue;
			}
			const rds = this.netRendered.get(net.name) ?? [];
			rds.push(...mergedRender);
			this.netRendered.set(net.name, rds);
			this.plannedVias.push(...vias);
			this.addRenderedToObstacles(mergedRender);
			for (const v of vias) {
				this.dynamicObstacles.push({
					id: `via${this.obstacleIdCounter++}`,
					kind: 'circle', x: v.x, y: v.y,
					r: viaR + Math.max(drc.trackToTrackMil, drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
					net: net.name, layer: undefined, group: `via:${net.name}:${v.x},${v.y}`, noPrune: true,
				});
			}
			if (!this.routedOrder.includes(net.name)) this.routedOrder.push(net.name);
			// 兜底路径按整网布通处理（与 routedOrder / 布通率口径一致）
			this.callbacks.onNetUpdate?.(
				net.name, mergePrims(rds), this.plannedVias.filter(v => v.net === net.name),
				true, { total: net.pads.length, routed: net.pads.length },
			);
			this.log(`网络 ${net.name} ${vias.length ? '通过过孔换层' : '走底层'}布通`, 'success');
			routed = true;
			break;
		}
		if (!routed) {
			this.log(`过孔兜底 ${net.name}：底层寻路失败`, 'info');
			return false;
		}
		return true;
	},

};

export function installViaMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
