/**
 * planning-engine / clean 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		primsClearOfDynamic(prims: RenderedPrim[], netName: string, obsOverride?: RBObstacle[]): boolean;
		smoothCorners(prims: RenderedPrim[], netName: string): RenderedPrim[];
		tautenNet(name: string): boolean;
		cosmeticPass(): void;
		pruneDanglingFragments(): void;
		primPointDist(p: RenderedPrim, x: number, y: number): number;
		primEndsNear(p: RenderedPrim, x: number, y: number, tol: number): boolean;
		lineStillClear(x1: number, y1: number, x2: number, y2: number, layer: number | undefined, netName: string): boolean;
		repairViaClearance(final?: any): void;
		netIsConnected(name: string, ps: RenderedPrim[], vs: PlannedVia[]): boolean;
		netCopperConnected(name: string, ps: RenderedPrim[], vs: PlannedVia[]): boolean;
	}
}

const methods = {
	/**
	 * 提交前互检：新图元逐段对动态障碍（其它网的已布铜皮）做胶囊间距检查。
	 * 不变量 = 「已提交铜皮永不互相违规」——无论哪个求解器产出（可视图/
	 * 迷宫/兜底链），只要记账链路有任何时序漏洞，这里当场拦下。
	 * 违规时返回 false（调用方丢弃该边）。
	 */
	primsClearOfDynamic(this: PlanningEngine, prims: RenderedPrim[], netName: string, obsOverride?: RBObstacle[]): boolean {
		const obs = obsOverride ?? this.dynamicObstacles;
		// 把图元统一拆成采样段（直线原样；圆弧 ≤15°/步采样），逐段检查
		const segs: Array<[number, number, number, number, number]> = [];   // [ax,ay,bx,by,layer]
		for (const p of prims) {
			if (p.kind === 'line') {
				segs.push([p.x1!, p.y1!, p.x2!, p.y2!, p.layer]);
				continue;
			}
			const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
			const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
			const steps = Math.max(2, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
			let px = cx + r * Math.cos(a0), py = cy + r * Math.sin(a0);
			for (let k = 1; k <= steps; k++) {
				const ang = a0 + (sw * k) / steps;
				const nx = cx + r * Math.cos(ang), ny = cy + r * Math.sin(ang);
				segs.push([px, py, nx, ny, p.layer]);
				px = nx; py = ny;
			}
		}
		// 2026-12-27 性能：旧实现每个采样段都线性扫全部动态障碍（O(段 × 障碍)，
		// 剖面 self 4~6%）。多段路径改用空间网格只查包围盒附近候选；障碍按自身
		// 盒入格，查询盒再外扩 2×maxR+1 覆盖「线段到圆心 < r+0.4」的全部可能，
		// 后续仍走同一组精确谓词，判定结果不变。单段/小世界保留线性扫描（建索引
		// 反而更贵）。
		const useIdx = obs.length > 64 && segs.length >= 2;
		const obsIdx = useIdx ? ObstacleIndex.of(obs) : null;
		// 障碍盒已含自身半径（x±r），命中条件是「圆心到线段 < r+0.4」，
		// 此时障碍盒距线段最多 0.4 → 查询盒外扩 0.5 即可覆盖全部命中候选。
		const idxPad = obsIdx ? 0.5 : 0;
		for (const [ax, ay, bx, by, layer] of segs) {
			const segLen = Math.hypot(bx - ax, by - ay);
			const midX = (ax + bx) / 2, midY = (ay + by) / 2;
			const reach = segLen / 2 + 1;
			const cands = obsIdx
				? obsIdx.near(
					Math.min(ax, bx) - idxPad, Math.min(ay, by) - idxPad,
					Math.max(ax, bx) + idxPad, Math.max(ay, by) + idxPad,
				)
				: obs;
			for (const o of cands) {
				if (o.soft) continue;
				if (o.net === netName) continue;
				if (o.layer !== undefined && o.layer !== layer) continue;
				const rr = o.r + 0.4;
				// 包围盒快拒：障碍锚点离线段中点超过「半长 + 半径」必不相交
				if (Math.abs(o.x - midX) > reach + rr + 2 || Math.abs(o.y - midY) > reach + rr + 2) continue;
				let hit = false;
				if (o.kind === 'circle') {
					hit = pointSegDist(o.x, o.y, ax, ay, bx, by) < rr;
				} else {
					const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
					const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
					const oLen = Math.hypot(ox2 - ox1, oy2 - oy1);
					const oSteps = Math.min(64, Math.max(1, Math.ceil(oLen / Math.max(0.9 * o.r, 0.5))));
					for (let s = 0; s <= oSteps && !hit; s++) {
						const u = s / oSteps;
						hit = pointSegDist(ox1 + (ox2 - ox1) * u, oy1 + (oy2 - oy1) * u, ax, ay, bx, by) < rr;
					}
				}
				if (hit) {
					this.log(`互检违规: ${netName} L${layer}(${ax.toFixed(0)},${ay.toFixed(0)})→(${bx.toFixed(0)},${by.toFixed(0)}) 撞 ${o.group ?? o.kind}@(${o.x.toFixed(0)},${o.y.toFixed(0)}) r=${o.r.toFixed(1)} net=${o.net ?? '-'} L${o.layer ?? '*'}`, 'warn');
					return false;
				}
			}
			// 焊盘/钻孔净距（精确形状）：dynamicObstacles 只含画布铜皮与板框，
			// padObstacles 按网惰性构建、不在其中 —— 不补这道，任何障碍口径
			// 有缺口的路径都能把走线压到焊盘上（case12 实测 D- 底层线压
			// GND 通孔焊盘 USB2_14，minDistance=0）。
			const nPts = Math.max(1, Math.ceil(segLen / 4));
			for (let s = 0; s <= nPts; s++) {
				const t = s / nPts;
				const px = ax + (bx - ax) * t, py = ay + (by - ay) * t;
				for (const pd of this.nearPads(px, py)) {
					if (pd.net === netName) continue;
					// 层语义：SMD 只挡本层，TH/多层（12）挡两层
					if (pd.layer !== 12 && pd.layer !== layer) continue;
					const need = this.drc.trackToPadMil + this.netW(netName) / 2 + 0.2;
					if (this.padCopperDistance(pd, px, py) < need) {
						this.log(`互检违规: ${netName} L${layer}(${ax.toFixed(0)},${ay.toFixed(0)})→(${bx.toFixed(0)},${by.toFixed(0)}) 撞焊盘 ${pd.net}@(${pd.x.toFixed(0)},${pd.y.toFixed(0)})`, 'warn');
						return false;
					}
					const cachedHole = Math.max(
				Number(this.padShapes[`${pd.x.toFixed(2)},${pd.y.toFixed(2)}`]?.hole?.[1]) || 0,
				Number(this.padShapes[`${pd.x.toFixed(2)},${pd.y.toFixed(2)}`]?.hole?.[2]) || 0);
					const holeD = (pd.holeDiameter ?? 0) || cachedHole;
					if (holeD > 0) {
						const needH = holeD / 2 + Math.max(this.drc.trackToPadMil, 6) + this.netW(netName) / 2 + 0.2;
						if (Math.hypot(pd.x - px, pd.y - py) < needH) {
							this.log(`互检违规: ${netName} L${layer} 撞钻孔 ${pd.net}@(${pd.x.toFixed(0)},${pd.y.toFixed(0)})`, 'warn');
							return false;
						}
					}
				}
			}
		}
		return true;
	},

	/**
	 * 拐角圆角化（提交前）：相邻直线折角 > 20° 时插入切线圆弧。
	 * 只做「安全」圆角——圆弧逐点过障碍检查（障碍半径已含线宽+间距），
	 * 任何一点越界就保留原折角。R 受两段长度限制（≤ 40% 段长）。
	 *
	 * 为什么在提交前做：可视图路径除绕障圆弧外天然平滑，锐角主要来自
	 * 迷宫兜底/逃逸段/撕毁重布的拼接；这里统一收敛，E2E 与离线同源。
	 */
	smoothCorners(this: PlanningEngine, prims: RenderedPrim[], netName: string): RenderedPrim[] {
		if (prims.length < 2) return prims;
		const drc = this.drc;
		const wNet = traceWidthForNet(drc, netName);
		const rMax = Math.min(30, Math.max(20, wNet * 3));
		// 本网/异网焊盘各只过滤一次（旧实现每个候选弧半径都对 allPads 全量 filter）
		const sameNetPads = this.allPads.filter(pd => pd.net === netName);
		const otherPads = this.allPads.filter(pd => pd.net !== netName);
		const obsCache = new Map<number, RBObstacle[]>();
		const obsIdxCache = new Map<number, ObstacleIndex<RBObstacle>>();
		const obsFor = (layer: number): RBObstacle[] => {
			let o = obsCache.get(layer);
			if (!o) {
				// 焊盘从圆近似里剔除，改用精确形状距离（arcPadClear）：
				// 圆比实际矩形角外扩约 6mil，会误杀 DRC 干净的圆角弧。
				o = this.layerObstacles(netName, layer, true).filter(ob => !(ob.group?.startsWith('pad:')));
				obsCache.set(layer, o);
			}
			return o;
		};
		const obsIdxFor = (layer: number): ObstacleIndex<RBObstacle> => {
			let idx = obsIdxCache.get(layer);
			if (!idx) {
				idx = new ObstacleIndex(obsFor(layer));
				obsIdxCache.set(layer, idx);
			}
			return idx;
		};
		// 焊盘精确净距：按真实形状（矩形/椭圆/旋转）算弧到铜皮的有符号距离，
		// 不用外包圆（圆在矩形角部外扩，误杀）。needCu = 间距 + 半线宽。
		const arcPadClear = (cx: number, cy: number, r: number, a0: number, sw: number, layer: number): boolean => {
			const needCu = this.drc.trackToPadMil + wNet / 2;
			const near = otherPads.filter(pd =>
				(pd.layer === 12 || pd.padType === 'th' || pd.layer === layer) &&
				Math.hypot(pd.x - cx, pd.y - cy) < r + 150);
			if (!near.length) return true;
			const steps = Math.max(3, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
			for (let k = 0; k <= steps; k++) {
				const a = a0 + (sw * k) / steps;
				const px = cx + r * Math.cos(a), py = cy + r * Math.sin(a);
				for (const pd of near) {
					if (this.padCopperDistance(pd, px, py) < needCu) return false;
					if (pd.layer === 12 || pd.padType === 'th') {
						const holeD = Math.max(pd.holeDiameter, 0);
						if (holeD > 0 && Math.hypot(pd.x - px, pd.y - py) < holeD / 2 + needCu) return false;
					}
				}
			}
			return true;
		};
		// 圆弧净距检查（只查圆角邻域内的障碍，包围盒快拒）
		// 2026-12-27 性能：每个采样点 × 全部障碍线性扫是 smoothCorners 的热点；
		// 障碍按自身盒入格，命中（点距圆心 < r）时障碍盒必含该点，直接点查询即可。
		const arcClear = (cx: number, cy: number, r: number, a0: number, sw: number, layer: number): boolean => {
			const idx = obsIdxFor(layer);
			const steps = Math.max(3, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
			for (let k = 0; k <= steps; k++) {
				const a = a0 + (sw * k) / steps;
				const px = cx + r * Math.cos(a), py = cy + r * Math.sin(a);
				const obs = idx.near(px, py, px, py);
				for (const o of obs) {
					if (o.soft) continue;
					if (o.net && o.net === netName) continue;
					if (o.layer !== undefined && o.layer !== layer) continue;
					const rr = o.r;
					if (Math.abs(o.x - px) > rr + 1 || Math.abs(o.y - py) > rr + 1) continue;
					if (Math.hypot(o.x - px, o.y - py) < rr) return false;
				}
			}
			return true;
		};
		const out: RenderedPrim[] = [];
		const seq = [...prims];   // 圆角会改写下一段头，先复制避免动到调用方数组
		// 受保护转角：焊盘/过孔中心不圆角化。fanoutFillet 不知道焊盘存在，
		// 圆角弧会把 pad 所在的角点从铜皮上切掉（弧与腿的切点间不再覆盖
		// pad 中心）—— pad 悬空的又一来源（P02 的 B 焊盘嫌疑路径）。
		const prot = new Set<string>();
		const kOf = (x: number, y: number) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;
		for (const v of this.plannedVias) if (v.net === netName) prot.add(kOf(v.x, v.y));
		// 分叉点（≥3 个图元端点汇合，网格协商树的 Steiner 点）：圆角会把汇合点从
		// 两条腿上切掉，第三条分支随之断连。焊盘中心不算（下方按「切点仍在铜皮内」处理）
		{
			const padKeys = new Set<string>();
			for (const pd of sameNetPads) padKeys.add(kOf(pd.x, pd.y));
			const endCount = new Map<string, number>();
			for (const p of prims) {
				if (p.kind !== 'line') continue;
				for (const k of [kOf(p.x1!, p.y1!), kOf(p.x2!, p.y2!)]) endCount.set(k, (endCount.get(k) ?? 0) + 1);
			}
			for (const [k, c] of endCount) if (c >= 3 && !padKeys.has(k)) prot.add(k);
		}
		// 焊盘不进 prot：大焊盘中心有被铜皮盖住的隐藏硬角（实测剩 7 个 59~81mil
		// 焊盘中心）。改为圆角时按「切点仍在焊盘铜皮内」判定——小半径时切点落在
		// 焊盘上，圆过焊盘不断连，还能消掉隐藏硬角。
		const padAt = new Map<string, { radius: number; bodyRadius: number }>();
		for (const pd of sameNetPads) padAt.set(kOf(pd.x, pd.y), { radius: pd.radius ?? 0, bodyRadius: pd.bodyRadius ?? 0 });
		for (let i = 0; i < seq.length; i++) {
			const cur = seq[i];
			const nxt = seq[i + 1];
			if (!nxt || cur.kind !== 'line' || nxt.kind !== 'line' || cur.layer !== nxt.layer) {
				out.push(cur);
				continue;
			}
			// 端点相接（同一折角）才处理
			if (Math.hypot((cur.x2 ?? 0) - (nxt.x1 ?? 0), (cur.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6) {
				out.push(cur);
				continue;
			}
			if (prot.has(kOf(cur.x2!, cur.y2!))) { out.push(cur); continue; }
			// 圆角半径从 rMax 递减重试：贴焊盘/邻线时用更小的弧（凸出量按 R 线性
			// 减小），不挪线也能塞进去——消除最后 0.36~0.4mil 差值的办法。
			let picked: ReturnType<typeof fanoutFillet> = null;
			const padHere = padAt.get(kOf(cur.x2!, cur.y2!));
			for (const rr of [rMax, rMax * 0.7, rMax * 0.5, rMax * 0.35, rMax * 0.25, 8, 5, 3]) {
				const ff = fanoutFillet(
					{ x1: cur.x1!, y1: cur.y1!, x2: cur.x2!, y2: cur.y2! },
					{ x1: nxt.x1!, y1: nxt.y1!, x2: nxt.x2!, y2: nxt.y2! },
					rr,
				);
				if (!ff || ff.prims.length < 3) continue;
				const aa = ff.prims[1];
				if (aa.kind !== 'arc') continue;
				const sw = Math.abs((aa.sweep ?? 0) * 180) / Math.PI;
				// 小折角（<12°）不值得 / 大角度折返（>120°）和小半径（<3mil）不做
				if (sw < 12 || sw > 120 || (aa.r ?? 0) < 3) continue;
				// 焊盘中心角：切点(距角 t=R·tan(半角))必须仍落在焊盘铜皮内，否则断连
				if (padHere) {
					const t = (aa.r ?? 0) * Math.tan(Math.abs(aa.sweep ?? 0) / 2);
					if (t > Math.min(padHere.radius, padHere.bodyRadius) - 1) continue;
				}
				if (!arcClear(aa.cx!, aa.cy!, aa.r!, aa.startAngle!, aa.sweep!, cur.layer)) continue;
				if (!arcPadClear(aa.cx!, aa.cy!, aa.r!, aa.startAngle!, aa.sweep!, cur.layer)) continue;
				picked = ff;
				break;
			}
			if (!picked) {
				out.push(cur);
				continue;
			}
			const f = picked;
			const arc = f.prims[1];
			// 替换本段尾 + 下一段头：本段尾截断 + 弧入列，下一段头换成截断后的
			// 剩余段，继续与再下一段圆角（链式）——否则长阶梯只圆角隔一个拐角，
			// 实测 45° 楼梯会剩一半硬折角。
			out.push(
				{ ...f.prims[0], net: netName, layer: cur.layer } as RenderedPrim,
				{ ...arc, net: netName, layer: cur.layer } as RenderedPrim,
			);
			seq[i + 1] = { ...f.prims[2], net: netName, layer: cur.layer } as RenderedPrim;
			// 下一轮 cur = 截断后的下一段（其尾仍是原接点），nxt = 再下一段
		}
		return out;
	},

		/**
		 * 收尾形态整备：对每个网络按**最终铜皮**再做一次圆角化。
		 * 提交期的 smoothCorners 每次只看到本次新增的 attemptRendered，
		 * 多次尝试/撕毁重布拼出来的网内接缝（旧链尾 → 新链头）从未被圆角化；
		 * 实测 240s 基准仍剩 46 处 >30° 硬折角，多数在这类接缝上。
		 * 净距逐点复核（越界保留原角），不会引入 DRC 违规。
		 */
		/**
		 * 橡皮筋拉紧（几何版 string-pulling）：同层连续直线链上，若隔点直连
		 * 不侵入任何障碍，就删掉中间顶点。网格兜底的 45° 楼梯、兜底链拼接的
		 * 小折弯都会被拉成最紧的折线 —— 这是「橡皮筋」形态的最后一道工序。
		 * 只删顶点、不动端点，连通性不变；逐段净距复核，不产生 DRC 违规。
		 */
		tautenNet(this: PlanningEngine, name: string): boolean {
			const prims = this.netRendered.get(name);
			if (!prims || prims.length < 3) return false;
			const obsCache = new Map<number, RBObstacle[]>();
			const obsFor = (layer: number): RBObstacle[] => {
				let o = obsCache.get(layer);
				if (!o) {
					o = this.layerObstacles(name, layer, true);
					obsCache.set(layer, o);
				}
				return o;
			};
			const segClear = (x1: number, y1: number, x2: number, y2: number, layer: number): boolean => {
				let minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
				let miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
				for (const o of obsFor(layer)) {
					if (o.soft) continue;
					if (o.net && o.net === name) continue;
					if (o.layer !== undefined && o.layer !== layer) continue;
					const rr = o.r + 0.2;
					if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy) continue;
					if (o.kind === 'circle') {
						if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr) return false;
					} else {
						// 胶囊：沿轴采样（障碍圆为主，胶囊罕见）
						const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
						const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
						const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
						for (let s = 0; s <= steps; s++) {
							const t = s / steps;
							if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, x1, y1, x2, y2) < rr) return false;
						}
					}
				}
				return true;
			};
			const merged = mergePrims(prims);
			// 受保护顶点：焊盘中心 / 过孔中心 / 分支点（≥3 段共享端点）。
			// 隔点拉直绝不能跳过它们 —— 实测 P02 的 pad1→pad2→via 两段被拉直成
			// pad1→via 直接连线，pad2 的连接被拉没（画布上 pad 悬空，EDA 判
			// Connection Error；P00 同形态）。这是「布通网却报 Via 断连」的真凶。
			const prot = new Set<string>();
			const kOf = (x: number, y: number) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;   // 0.5mil 量化
			for (const v of this.plannedVias) if (v.net === name) prot.add(kOf(v.x, v.y));
			for (const pd of this.allPads) if (pd.net === name) prot.add(kOf(pd.x, pd.y));
			const endCount = new Map<string, number>();
			for (const p of merged) {
				if (p.kind !== 'line') continue;
				const a = kOf(p.x1!, p.y1!), b = kOf(p.x2!, p.y2!);
				endCount.set(a, (endCount.get(a) ?? 0) + 1);
				endCount.set(b, (endCount.get(b) ?? 0) + 1);
			}
			for (const [k, c] of endCount) if (c >= 3) prot.add(k);
			// 逐条同层直线链做隔点拉直（链被弧/层切换/断点截断）
			const out: RenderedPrim[] = [];
			let i = 0;
			let changed = false;
			while (i < merged.length) {
				const cur = merged[i];
				if (cur.kind !== 'line') { out.push(cur); i++; continue; }
				// 收集链：同层、相邻 line、端点相接
				const chain: RenderedPrim[] = [cur];
				let j = i + 1;
				while (j < merged.length) {
					const nxt = merged[j];
					if (nxt.kind !== 'line' || nxt.layer !== cur.layer) break;
					const tail = chain[chain.length - 1];
					if (Math.hypot((tail.x2 ?? 0) - (nxt.x1 ?? 0), (tail.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6) break;
					chain.push(nxt);
					j++;
				}
				if (chain.length >= 2) {
					// 顶点序列（首尾保留）
					const pts: Array<{ x: number; y: number }> = [{ x: chain[0].x1!, y: chain[0].y1! }];
					for (const c of chain) pts.push({ x: c.x2!, y: c.y2! });
					// 隔点拉直：多轮直到稳定（轮数封顶防抖动）；受保护顶点不删
					for (let pass = 0; pass < 4; pass++) {
						let removed = false;
						for (let k = 1; k < pts.length - 1; k++) {
							if (prot.has(kOf(pts[k].x, pts[k].y))) continue;
							if (segClear(pts[k - 1].x, pts[k - 1].y, pts[k + 1].x, pts[k + 1].y, cur.layer)) {
								pts.splice(k, 1);
								removed = true;
								changed = true;
								k--;   // 继续尝试删掉前一个
							}
						}
						if (!removed) break;
					}
					const dedup: Array<{ x: number; y: number }> = [pts[0]];
					for (const q of pts) {
						const l = dedup[dedup.length - 1];
						if (Math.hypot(q.x - l.x, q.y - l.y) > 0.05) dedup.push(q);
					}
					for (let k = 1; k < dedup.length; k++) {
						out.push({ kind: 'line', net: name, layer: cur.layer, x1: dedup[k - 1].x, y1: dedup[k - 1].y, x2: dedup[k].x, y2: dedup[k].y });
					}
				} else {
					out.push(cur);
				}
				i = j;
			}
			if (!changed) return false;
			// 长度没变短（罕见）就不采纳，避免无谓翻转
			if (renderedLength(out) >= renderedLength(merged) - 0.5) return false;
			this.netRendered.set(name, out);
			// 重建该网动态障碍（只动走线，过孔障碍保留）
			this.dynamicObstacles = this.dynamicObstacles.filter(o => !(o.net === name && o.group?.startsWith('trk:')));
			this.addRenderedToObstacles(mergePrims(out));
			return true;
		},

		cosmeticPass(this: PlanningEngine): void {
			const touchedNames: string[] = [];
			for (const [name, prims] of [...this.netRendered]) {
				if (prims.length < 2) continue;
				const merged = mergePrims(prims);
				const smoothed = this.smoothCorners(merged, name);
				if (primsSeqEqual(merged, smoothed)) continue;
				this.netRendered.set(name, smoothed);
				touchedNames.push(name);
			}
			if (!touchedNames.length) return;
			this.log(`收尾形态整备：${touchedNames.length} 个网络重新圆角化`, 'info');
			for (const name of touchedNames) {
				const prims = this.netRendered.get(name) ?? [];
				this.callbacks.onNetUpdate?.(
					name, mergePrims(prims), this.plannedVias.filter(v => v.net === name),
					prims.length > 0, undefined,
				);
			}
		},

		/**
		 * 剪掉「不接任何焊盘」的悬空碎片。
		 *
		 * 部分布通/兜底链会留下「一段底层线 + 两个过孔 + 两截引出段」的
		 * 孤岛：几何上彼此相连，但不通到本网任何焊盘（EDA 报这些过孔/
		 * 线段未连接），画布上是悬空的短管——用户反馈的「异常打孔绕线」。
		 * 只保留至少含一个焊盘的连通分量；连通性不变，视觉/DRC 噪声大减。
		 */
		pruneDanglingFragments(this: PlanningEngine): void {
			const touched: string[] = [];
			for (const [name, prims] of [...this.netRendered]) {
				if (!prims.length) continue;
				const pads = this.allPads.filter(p => p.net === name);
				if (!pads.length) continue;
				const vias = this.plannedVias.filter(v => v.net === name);
				const n = prims.length, nv = vias.length;
				const parent = new Int32Array(n + nv);
				for (let i = 0; i < parent.length; i++) parent[i] = i;
				const find = (x: number): number => {
					let r = x;
					while (parent[r] !== r) r = parent[r];
					let c = x;
					while (parent[c] !== c) { const p = parent[c]; parent[c] = r; c = p; }
					return r;
				};
				const uni = (a: number, b: number): void => { const ra = find(a), rb = find(b); if (ra !== rb) parent[ra] = rb; };
				const ends = (p: RenderedPrim): Array<{ x: number; y: number }> => p.kind === 'line'
					? [{ x: p.x1!, y: p.y1! }, { x: p.x2!, y: p.y2! }]
					: [{ x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) },
					   { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) }];
				// 图元↔图元 / 图元↔过孔：同层端点相接
				for (let i = 0; i < n; i++) {
					for (const e of ends(prims[i])) {
						for (let j = i + 1; j < n; j++) {
							if (prims[i].layer !== prims[j].layer) continue;
							if (ends(prims[j]).some(q => Math.hypot(q.x - e.x, q.y - e.y) < 0.8)) uni(i, j);
						}
						for (let k = 0; k < nv; k++) {
							if (Math.hypot(vias[k].x - e.x, vias[k].y - e.y) < 0.8) uni(i, n + k);
						}
					}
				}
				// 焊盘锚定：分量里任一端点落在焊盘铜皮内（层匹配）即算接上
				const anchored = new Set<number>();
				for (let i = 0; i < n; i++) {
					for (const e of ends(prims[i])) {
						for (const pd of pads) {
							if (pd.layer !== 12 && pd.layer !== prims[i].layer) continue;
							// 用外接半对角线（长盘沿长轴出线也锚得住），别用 bodyRadius
							// —— 连接器 59x39 盘沿长轴到边 29.6mil > bodyRadius 19.7，
							// 会把合法引出段误判成「不接焊盘」剪掉。
							if (Math.hypot(pd.x - e.x, pd.y - e.y) <= this.padHalfExtent(pd) + 0.5) anchored.add(find(i));
						}
					}
				}
				const keepPrim = prims.map((_, i) => anchored.has(find(i)));
				const keepVia = vias.map((_, k) => anchored.has(find(n + k)));
				if (keepPrim.every(Boolean) && keepVia.every(Boolean)) continue;
				const newPrims = prims.filter((_, i) => keepPrim[i]);
				const newVias = vias.filter((_, k) => keepVia[k]);
				const removed = (n - newPrims.length) + (nv - newVias.length);
				if (!removed) continue;
				if (newPrims.length) this.netRendered.set(name, newPrims); else this.netRendered.delete(name);
				this.plannedVias = this.plannedVias.filter(v => v.net !== name).concat(newVias);
				touched.push(name);
				this.log(`收尾剪枝 ${name}: 移除 ${removed} 个不接焊盘的悬空图元`, 'info');
			}
			for (const name of touched) {
				const ps = this.netRendered.get(name) ?? [];
				this.callbacks.onNetUpdate?.(name, mergePrims(ps), this.plannedVias.filter(v => v.net === name), ps.length > 0, undefined);
			}
		},

		/** 点到图元的最近距离（圆弧按 ≤15° 采样） */
	primPointDist(this: PlanningEngine, p: RenderedPrim, x: number, y: number): number {		if (p.kind === 'line') {
			return pointSegDist(x, y, p.x1!, p.y1!, p.x2!, p.y2!);
		}
		const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
		const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
		const steps = Math.max(2, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
		let best = Infinity;
		for (let k = 0; k <= steps; k++) {
			const a = a0 + (sw * k) / steps;
			const d = Math.hypot(cx + r * Math.cos(a) - x, cy + r * Math.sin(a) - y);
			if (d < best) best = d;
		}
		return best;
	},

	/** 图元任一端点是否落在 (x,y) 附近 */
	primEndsNear(this: PlanningEngine, p: RenderedPrim, x: number, y: number, tol: number): boolean {
		if (p.kind === 'line') {
			return Math.hypot(p.x1! - x, p.y1! - y) <= tol || Math.hypot(p.x2! - x, p.y2! - y) <= tol;
		}
		const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
		const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
		const a1 = a0 + sw;
		return Math.hypot(cx + r * Math.cos(a0) - x, cy + r * Math.sin(a0) - y) <= tol
			|| Math.hypot(cx + r * Math.cos(a1) - x, cy + r * Math.sin(a1) - y) <= tol;
	},

	/**
	 * 终局过孔净距修复。
	 *
	 * 为什么需要：过孔放置时的校验（viaPadClear / viaObstacleClear）只看当时
	 * 的世界；撕毁重布的**回滚恢复**会把旧图元放回一个已经变化的世界（别的网
	 * 新增了走线/过孔），绕过校验。实测 EDA DRC 报 Track to Via / SMD Pad to
	 * Via 各若干处，间距缺口仅 0.3mil（临界）。
	 *
	 * 做法：用与放置同口径的模型复算「过孔 ↔ 异网走线/过孔」，违规的过孔连同
	 * 衔接段一起拆除；若该网因此不连通则退回部分布通（宁可少布，不出违规）。
	 */
	/**
	 * 线段平移后的复检：是否仍与所有异网非软障碍保持 o.r 清距。
	 * 与提交时的建模口径一致（障碍 r 已含对方半宽+间距+0.1 余量）；
	 * 焊盘障碍的圆近似偏保守，复检误拒只会让微移退回拆除（安全方向）。
	 */
	lineStillClear(this: PlanningEngine, x1: number, y1: number, x2: number, y2: number, layer: number | undefined, netName: string): boolean {
		const minX = Math.min(x1, x2), maxX = Math.max(x1, x2);
		const minY = Math.min(y1, y2), maxY = Math.max(y1, y2);
		for (const o of this.dynamicObstacles) {
			if (o.soft || !o.net || o.net === netName) continue;
			if (o.layer !== undefined && layer !== undefined && o.layer !== layer) continue;
			if (o.x + o.r < minX || o.x - o.r > maxX || o.y + o.r < minY || o.y - o.r > maxY) continue;
			if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < o.r) return false;
		}
		return true;
	},

	repairViaClearance(this: PlanningEngine, final = false): void {
		if (!this.plannedVias.length) return;
		// 过孔去重（同网同坐标重复登记会让画布/统计出现幽灵过孔）
		{
			const seen = new Set<string>();
			this.plannedVias = this.plannedVias.filter(v => {
				const k = `${v.net}|${v.x.toFixed(2)}|${v.y.toFixed(2)}`;
				if (seen.has(k)) return false;
				seen.add(k);
				return true;
			});
		}
		const viaR = this.maxVia().dia / 2;
		const touched = new Set<string>();
		let removed = 0;
		let nudged = 0;
		// 在 (x,y) 处放这个过孔是否违规；返回违规描述（null=合法）。
		// 走线/钻孔/过孔对与提交口 viaExactBad 完全同源 —— 口径不一致会出
		// 「提交合法、终检拆除」级联（case12 实测协商收益全被拆掉）。
		// 异网焊盘保持全量精确求距：不能用 viaPadClear 的 nearPads 空间索引
		// —— 长焊盘（连接器/天线）中心离得远但边缘很近，索引会漏判
		//（实测 LED7/LCD5 焊盘 vs LED8/LCD6 过孔，缺口仅 0.3mil）。
		const badAt = (v: PlannedVia, x: number, y: number): string | null => {
			// 按该过孔的实际直径判（异类直径过孔用统一 viaR=12 会过严：
			// dia-20 过孔距焊盘 17.94mil 对 EDA 合法（10+5.98=15.98），
			// 按 12 判成违规 → 微移/拆除合法过孔，case9 单轮 84 次）
			const vR = (v.dia || 24) / 2;
			const exact = this.viaExactBad(x, y, v.net, vR, v.hole || 12, v);
			if (exact) return exact;
			for (const pd of this.allPads) {
				if (pd.net === v.net) continue;
				if (pd.layer !== 1 && pd.layer !== 2 && pd.layer !== 12 && pd.padType !== 'th') continue;
				const d = this.padCopperDistance(pd, x, y);
				if (d < vR + this.drc.trackToPadMil + 0.4) return `${pd.net} 焊盘 ${d.toFixed(2)}mil`;
			}
			return null;
		};
		for (const v of [...this.plannedVias]) {
			const bad = badAt(v, v.x, v.y);
			if (!bad) continue;
			// 先尝试微移（≤2mil）：缺口常常只有 0.04~0.5mil，过孔铜环半径
			// 12mil 足以覆盖原线段端点，挪一下既能过 DRC 又保住整网连通；
			// 直接拆孔会让 LCD0 这类只剩一条通道的网整网降级。
			let moved = false;
			for (const dist of [0.4, 0.8, 1.2, 1.8]) {
				for (let k = 0; k < 16 && !moved; k++) {
					const a = (k * Math.PI) / 8;
					const nx = v.x + Math.cos(a) * dist, ny = v.y + Math.sin(a) * dist;
					if (badAt(v, nx, ny)) continue;
					// 线段端点必须一起挪：EDA 的连通性图按「线端点 = 过孔中心」
					// 建边（不是铜皮重叠即可），只挪过孔会把整网判成断线
					//（实测 LED3/LED4 各 2 条 Track 断连）。弧端点无法平移，
					// 遇到弧就放弃微移、回到拆除逻辑。
					const prims = this.netRendered.get(v.net) ?? [];
					const oldX = v.x, oldY = v.y;
					const incident = prims.filter(p => this.primEndsNear(p, oldX, oldY, 1.0));
					if (incident.some(p => p.kind !== 'line')) continue;
					// 平移复检：端点挪动会横扫出新走廊，提交时的合法余量只有
					// 0.1mil（障碍 r 的 +0.1），1.8mil 的微移足以吃穿它变成
					// DRC 违规（case12 实测 TH Pad/Hole to Track 各 1 条）。
					// 挪完先复检，被挪线段扫进任何异网障碍就回退换方向。
					for (const p of incident) {
						if (p.kind !== 'line') continue;
						if (Math.hypot((p.x1 ?? 0) - oldX, (p.y1 ?? 0) - oldY) < 1.0) { p.x1 = nx; p.y1 = ny; }
						else if (Math.hypot((p.x2 ?? 0) - oldX, (p.y2 ?? 0) - oldY) < 1.0) { p.x2 = nx; p.y2 = ny; }
					}
					const swept = incident.filter((p): p is RenderedPrim & { kind: 'line' } => p.kind === 'line')
						.filter(p => !this.lineStillClear(p.x1 ?? 0, p.y1 ?? 0, p.x2 ?? 0, p.y2 ?? 0, p.layer, v.net));
					if (swept.length) {
						for (const p of incident) {
							if (p.kind !== 'line') continue;
							if (Math.hypot((p.x1 ?? 0) - nx, (p.y1 ?? 0) - ny) < 1.0) { p.x1 = oldX; p.y1 = oldY; }
							else if (Math.hypot((p.x2 ?? 0) - nx, (p.y2 ?? 0) - ny) < 1.0) { p.x2 = oldX; p.y2 = oldY; }
						}
						continue;
					}
					this.log(`终检: 过孔 ${v.net}(${oldX.toFixed(1)},${oldY.toFixed(1)}) 距 ${bad}，微移至 (${nx.toFixed(1)},${ny.toFixed(1)})`, 'info');
					v.x = nx; v.y = ny;
					moved = true;
					nudged++;
					touched.add(v.net);
				}
				if (moved) break;
			}
			if (moved) continue;
			this.log(`终检: 过孔 ${v.net}(${v.x.toFixed(0)},${v.y.toFixed(0)}) 距 ${bad}，拆除`, 'warn');
			const prims = this.netRendered.get(v.net) ?? [];
			const keep = prims.filter(p => !this.primEndsNear(p, v.x, v.y, 1.0));
			this.netRendered.set(v.net, keep);
			this.plannedVias = this.plannedVias.filter(x => x !== v);
			touched.add(v.net);
			removed++;
		}
		if (!removed && !nudged) return;
		for (const nm of touched) {
			const ps = this.netRendered.get(nm) ?? [];
			const vs = this.plannedVias.filter(v => v.net === nm);
			if (!this.netIsConnected(nm, ps, vs)) {
				const i = this.routedOrder.indexOf(nm);
				if (i >= 0) this.routedOrder.splice(i, 1);
				this.droppedNets.add(nm);
				if (final) {
					// 终局修复时不再清空：后面没有重布阶段了，保留剩余铜皮
					// 至少让画布可见有效线段（routedEdges 也不再复用）。
					this.routedEdges.delete(nm);
					this.log(`终检: ${nm} 拆除违规过孔后不再连通，保留部分走线`, 'warn');
					continue;
				}
				// 残缺铜皮既不通、也不再复用（routedEdges 会把它当成「已布好」
				// 跳过重试），留着还占走线空间。整网清空，交给后续兜底阶段
				// 以当前障碍格局从零重布 —— 实测 F407 只降级不清空，9 个网
				// 全部卡死在「有走线但不通」的状态里，兜底阶段一个都救不回来。
				this.netRendered.delete(nm);
				this.routedEdges.delete(nm);
				this.plannedVias = this.plannedVias.filter(v => v.net !== nm);
				this.dynamicObstacles = this.dynamicObstacles.filter(o => o.net !== nm);
				this.log(`终检: ${nm} 拆除违规过孔后不再连通，清空重布`, 'warn');
			}
		}
		// 微移/拆除都会改变画布几何：重建障碍登记 + 立即重新下发这些网络。
		// 陈旧障碍是重灾区：微移原地改过孔/线端点（各 ≤1.8mil）、拆除移除图元，
		// 但 dynamicObstacles 还停在旧位置 —— 后续提交按旧障碍做净距检查，
		// 实际能挤进新位置 3.6mil 以内，下一轮终检再把它整网拆掉
		//（case12 实测：协商阶段 73/98 → 终局 67，全丢在这个级联上）。
		for (const nm of touched) {
			const ps = this.netRendered.get(nm) ?? [];
			this.dynamicObstacles = this.dynamicObstacles.filter(
				o => !(o.net === nm && (o.group?.startsWith('trk:') || o.group?.startsWith('via:'))));
			if (ps.length) this.addRenderedToObstacles(mergePrims(ps));
			for (const v of this.plannedVias) {
				if (v.net !== nm) continue;
				this.dynamicObstacles.push({
					id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
					r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
					net: nm, layer: undefined, group: `via:${nm}:${v.x},${v.y}`, noPrune: true,
				});
			}
			this.callbacks.onNetUpdate?.(
				nm, mergePrims(ps), this.plannedVias.filter(v => v.net === nm),
				ps.length > 0, undefined,
			);
		}
	},

	/**
	 * 网内连通性（并查集）：图元端点按 0.1mil 量化；过孔 L1/L2 桥接；
	 * 焊盘按铜皮半径接入（TH 焊盘双层互连）。
	 */
	netIsConnected(this: PlanningEngine, name: string, ps: RenderedPrim[], vs: PlannedVia[]): boolean {
		const pads = this.allPads.filter(p => p.net === name);
		if (pads.length <= 1) return true;
		const round = (v: number) => Math.round(v * 10) / 10;
		const key = (x: number, y: number, layer: number) => `${round(x)}|${round(y)}|${layer}`;
		const parent = new Map<string, string>();
		const find = (k: string): string => {
			let r = k;
			while (parent.get(r) !== r) r = parent.get(r)!;
			let c = k;
			while (parent.get(c) !== c) { const n = parent.get(c)!; parent.set(c, r); c = n; }
			return r;
		};
		const node = (k: string) => { if (!parent.has(k)) parent.set(k, k); return k; };
		const union = (a: string, b: string) => { const ra = find(a), rb = find(b); if (ra !== rb) parent.set(ra, rb); };
		const endsOf = (p: RenderedPrim): Array<{ x: number; y: number }> => {
			if (p.kind === 'line') return [{ x: p.x1!, y: p.y1! }, { x: p.x2!, y: p.y2! }];
			const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
			return [
				{ x: (p.cx ?? 0) + r * Math.cos(a0), y: (p.cy ?? 0) + r * Math.sin(a0) },
				{ x: (p.cx ?? 0) + r * Math.cos(a0 + sw), y: (p.cy ?? 0) + r * Math.sin(a0 + sw) },
			];
		};
		for (const p of ps) {
			const e = endsOf(p);
			union(node(key(e[0].x, e[0].y, p.layer)), node(key(e[1].x, e[1].y, p.layer)));
		}
		for (const v of vs) union(node(key(v.x, v.y, 1)), node(key(v.x, v.y, 2)));
		for (const pd of pads) {
			const th = pd.layer === 12;
			const layers = th ? [1, 2] : [pd.layer];
			const body = pd.bodyRadius || pd.radius;
			const roots = layers.map(L => node(key(pd.x, pd.y, L)));
			for (let i = 1; i < roots.length; i++) union(roots[0], roots[i]);
			for (const p of ps) {
				if (!layers.includes(p.layer)) continue;
				for (const e of endsOf(p)) {
					if (Math.hypot(e.x - pd.x, e.y - pd.y) <= body) union(roots[0], node(key(e.x, e.y, p.layer)));
				}
			}
		}
		const roots = new Set<string>();
		for (const pd of pads) {
			const L = pd.layer === 12 ? 1 : pd.layer;
			roots.add(find(node(key(pd.x, pd.y, L))));
		}
		return roots.size <= 1;
	},

	/**
	 * 铜皮级连通复审（终审谓词）：并查集节点 = 走线/圆弧/过孔/焊盘，
	 * 按**铜皮实际搭接**合并 —— 走线端点搭接、走线中段跨过焊盘铜皮、
	 * 圆角接缝的 ≤2mil 端点错位（铜皮仍重叠）都算连通。与 EDA 的
	 * Connectivity 口径对齐；netIsConnected 的端点量化图在此会误杀
	 * 圆角化网络，只适合「宁可错杀」的拆除决策。
	 */
	/**
	 * 铜皮级连通判定（原 TS 实现已迁入 WASM rb_geo_copper_connected）：
	 * 图元 3 点 / 弧 12° 采样 + 过孔/焊盘精确形状距离并查集，判定全部焊盘是否同分量。
	 * 无 TS 回退：WASM 不可用判不连通（保守拒绝候选）。
	 */
	netCopperConnected(this: PlanningEngine, name: string, ps: RenderedPrim[], vs: PlannedVia[]): boolean {
		const pads = this.allPads.filter(p => p.net === name);
		if (pads.length <= 1) return true;
		const w = this.netW(name);
		const geo = getGeoWasm();
		if (!geo) return false;
		const primsIn = ps.map(p => geoPrimInput(p, p.layer ?? 0));
		const viasIn = vs.map(v => ({ x: v.x, y: v.y, dia: v.dia || 24 }));
		const padsIn: GeoPadInput[] = pads.map(pd => {
			const sf = geoPadShapeFields(this.padDistInfo(pd).shape);
			const layerMask = pd.layer === 12 ? 3 : pd.layer === 1 ? 1 : pd.layer === 2 ? 2 : 0;
			return geoPadInput(pd, sf, pd.bodyRadius || pd.radius, layerMask);
		});
		const res = geo.copperConnected(primsIn, padsIn, viasIn, w);
		return res === null ? false : res;
	},

};

export function installCleanMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
