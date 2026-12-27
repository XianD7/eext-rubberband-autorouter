/**
 * planning-engine / geo 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		triageBoardObstacles(obs: RBObstacle[]): RBObstacle[];
		padObstacles(pads: EnginePad[], excludeNet: string): RBObstacle[];
		padCopperDistance(pad: EnginePad, x: number, y: number): number;
		padDistInfo(pad: EnginePad): { x: number; y: number; rot: number | undefined; radius: number; shape: any; holeD: number };
		nearPads(x: number, y: number): EnginePad[];
		padHalfExtent(p: EnginePad): number;
		padExtentOf(p: EnginePad): number;
		padLayers(p: EnginePad): number[];
		padViaKeepout(p: EnginePad): number;
		padReleases(p: EnginePad, cell: number): Array<{ x: number; y: number; r: number }>;
		gridViaExtras(): { viaExtraMil: number; viaExtraPadMil: number };
		padClearIndex(): any;
		padsNearPoint(x: number, y: number, reach: number): EnginePad[];
		viaPadClear(x: number, y: number, viaR: number, netName: string): boolean;
		padTerminal(pad: EnginePad): PadTerminal;
		viaObstacleOf(v: PlannedVia): RBObstacle;
		addRenderedToObstacles(prims: RenderedPrim[]): void;
		layerObstacles(netName: string, layer: number, includeDynamic: boolean): RBObstacle[];
	}
}

const methods = {
	/** 焊盘 → 障碍圆群（不含指定网络的焊盘） */
	/**
	 * 板框层内部圈线甄别：板框层折线统一按「阻挡所有层 + 走廊不剪枝」收集，
	 * 这对外轮廓是正确的，但拼版 V-CUT / 网格填充线也会落在板框层 ——
	 * 它们横贯板面、首尾顶到板边，把板面切成互不连通的条带，任何跨条带
	 * 网络都无解（实测某拼版工程 0% 布通）。布线以整份工程为一张板，
	 * 内部切割线不是电气障碍：只保留贴着整体包围盒边缘的圈（真外轮廓），
	 * 内部圈丢弃。纯外轮廓的板一个圈都不会丢，零行为差异。
	 */
	triageBoardObstacles(this: PlanningEngine, obs: RBObstacle[]): RBObstacle[] {
		const board = obs.filter(o => o.group === 'board');
		if (!board.length) return obs;
		let mnx = Infinity, mxx = -Infinity, mny = Infinity, mxy = -Infinity;
		for (const o of board) {
			mnx = Math.min(mnx, o.x - o.r); mxx = Math.max(mxx, o.x + o.r);
			mny = Math.min(mny, o.y - o.r); mxy = Math.max(mxy, o.y + o.r);
		}
		const BAND = 60; // mil：外轮廓圈带宽（外轮廓圈心距板边 ≤ 半径+间距）
		const bw = mxx - mnx, bh = mxy - mny;
		// 默认丢弃全部内部板框圈线：保留内腔/开槽会把板面切成孤岛，实测
		// case12 布通从 64 掉到 54（10 个网被开槽挡死）。需要严格避开开槽时
		// 用 __RB_KEEP_CUTOUTS__=1 打开（局部闭合线圈保留、跨板假墙丢弃）。
		if ((globalThis as any).__RB_DROP_CUTOUTS__ === true) {
			const kept = obs.filter(o => {
				if (o.group !== 'board') return true;
				const de = Math.min(o.x - mnx, mxx - o.x, o.y - mny, mxy - o.y);
				return de <= BAND;
			});
			if (kept.length < obs.length) {
				this.log(`板框层内部圈线 ${obs.length - kept.length} 处非外轮廓，按非电气障碍忽略（拼版/V-CUT 线）`, 'info');
			}
			return kept;
		}
		// 内部圈线分两类：
		//  - 拼版 V-CUT / 网格线：跨越板面大范围，是「假墙」，必须丢弃
		//    （F407 实测把板面切成互不连通条带，跨条带网数学无解）；
		//  - 真实内腔/开槽（摄像头开口、USB 让位）：局部闭合线圈，必须保留
		//    （否则走线穿过板框开槽，EDA 报 Board Outline to Track）。
		// 用空间聚类 + 包围盒跨度区分：跨度超过板面 60% 的簇视为假墙。
		const internal: Array<{ o: RBObstacle; idx: number }> = [];
		const keep: boolean[] = new Array(obs.length).fill(true);
		for (let i = 0; i < obs.length; i++) {
			const o = obs[i];
			if (o.group !== 'board') continue;
			const de = Math.min(o.x - mnx, mxx - o.x, o.y - mny, mxy - o.y);
			if (de <= BAND) continue;         // 外轮廓：保留
			internal.push({ o, idx: i });
		}
		if (internal.length) {
			const parent = new Int32Array(internal.length);
			for (let i = 0; i < parent.length; i++) parent[i] = i;
			const find = (x: number): number => {
				let r = x;
				while (parent[r] !== r) r = parent[r];
				let c = x;
				while (parent[c] !== c) { const p = parent[c]; parent[c] = r; c = p; }
				return r;
			};
			const uni = (a: number, b: number): void => { const ra = find(a), rb = find(b); if (ra !== rb) parent[ra] = rb; };
			for (let i = 0; i < internal.length; i++) {
				for (let j = i + 1; j < internal.length; j++) {
					const a = internal[i].o, b = internal[j].o;
					if (Math.hypot(a.x - b.x, a.y - b.y) <= a.r + b.r + 10) uni(i, j);
				}
			}
			const clusters = new Map<number, { minx: number; maxx: number; miny: number; maxy: number; members: number[] }>();
			for (let i = 0; i < internal.length; i++) {
				const r = find(i);
				const o = internal[i].o;
				let c = clusters.get(r);
				if (!c) { c = { minx: Infinity, maxx: -Infinity, miny: Infinity, maxy: -Infinity, members: [] }; clusters.set(r, c); }
				c.minx = Math.min(c.minx, o.x - o.r); c.maxx = Math.max(c.maxx, o.x + o.r);
				c.miny = Math.min(c.miny, o.y - o.r); c.maxy = Math.max(c.maxy, o.y + o.r);
				c.members.push(internal[i].idx);
			}
			let dropped = 0;
			for (const c of clusters.values()) {
				const spansBoard = (c.maxx - c.minx) > bw * 0.6 || (c.maxy - c.miny) > bh * 0.6;
				if (spansBoard) {
					for (const idx of c.members) keep[idx] = false;
					dropped += c.members.length;
				}
			}
			if (dropped) {
				this.log(`板框层内部圈线 ${dropped} 处跨板（拼版/V-CUT 线），按非电气障碍忽略；其余 ${internal.length - dropped} 处内部开槽保留`, 'info');
			}
		}
		return obs.filter((_, i) => keep[i]);
	},

	padObstacles(this: PlanningEngine, pads: EnginePad[], excludeNet: string): RBObstacle[] {
		// 焊盘障碍只依赖排除网络名，规划期间焊盘不变 —— 逐边重建上千个
		// 形状圆是纯浪费（每次 directEdgeRoute / viaEdgeCandidate 都会调用）。
		const hit = this.padObstacleCache.get(excludeNet);
		if (hit) return hit;
		const out: RBObstacle[] = [];
		let id = 0;
		const drc = this.drc;
		const infl = drc.trackToPadMil + traceWidthForNet(drc, excludeNet) / 2 + 0.3; // 安全余量
		for (const p of pads) {
			if (p.net === excludeNet) continue;
			const layer = p.layer === 12 ? undefined : p.layer;
			const group = `pad:${p.net}:${p.x},${p.y}`;
			const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
			const shape = {
				pad: cached?.pad ?? ['ELLIPSE', p.radius * 2, p.radius * 2],
				hole: cached?.hole ?? (p.holeDiameter > 0 ? ['ROUND', p.holeDiameter] : null),
				rotation: cached?.rotation ?? p.rotation ?? 0,
				holeRotation: cached?.holeRotation ?? 0,
			};
			for (const c of padShapeToCircles(shape)) {
				out.push({
					id: `p${id++}`, kind: 'circle', x: p.x + c.x, y: p.y + c.y, r: c.r + infl,
					net: p.net, layer, group, ...(c.blockerOnly ? { blockerOnly: true } : {}),
				});
			}
			// 钻孔禁入区：NPTH/孔大于铜皮时铜皮障碍覆盖不到孔，走线/过孔会压钻孔
			//（EDA 报 Hole to Track / Hole to Via / Hole to Hole）。
			// SLOT 孔取长边（hole[1] 是短边宽，长槽沿孔轴延伸 ±hole[2]/2）。
			const holeD = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0) || p.holeDiameter || 0;
			if (holeD > 0) {
				out.push({
					id: `h${id++}`, kind: 'circle', x: p.x, y: p.y,
					r: holeD / 2 + Math.max(drc.trackToPadMil, 6) + 0.3,
					net: p.net, layer: undefined, group, blockerOnly: true,
				});
			}
		}
		this.padObstacleCache.set(excludeNet, out);
		return out;
	},

	/** 点到焊盘铜皮的有符号距离（内部为负），用于过孔落点校验 */
	padCopperDistance(this: PlanningEngine, pad: EnginePad, x: number, y: number): number {
		return padShapeDistance(this.padDistInfo(pad).shape, x - pad.x, y - pad.y);
	},

	/**
	 * padCopperDistance 的形状对象 + 钻孔直径（viaExactBad 同口径）的记忆化：
	 * 原实现每次调用都 toFixed×2 拼键 + 建对象，过孔扫描每候选点 × 每焊盘都要付一次。
	 * 键 = 焊盘对象；坐标/旋转/半径与 padShapes 引用任一变化即失效（padShapes 只在
	 * 规划入口整体替换，从不原地改写）。
	 */
	padDistInfo(this: PlanningEngine, pad: EnginePad): { x: number; y: number; rot: number | undefined; radius: number; shape: any; holeD: number } {
		let m = this.padDistMemo;
		if (!m || m.src !== this.padShapes) {
			m = { src: this.padShapes, map: new WeakMap() };
			this.padDistMemo = m;
		}
		const hit = m.map.get(pad);
		if (hit && hit.x === pad.x && hit.y === pad.y && hit.rot === pad.rotation && hit.radius === pad.radius) return hit;
		const key = `${pad.x.toFixed(2)},${pad.y.toFixed(2)}`;
		const cached = this.padShapes[key];
		const shape = {
			pad: cached?.pad ?? ['ELLIPSE', pad.radius * 2, pad.radius * 2],
			hole: cached?.hole ?? null,
			rotation: cached?.rotation ?? pad.rotation ?? 0,
			holeRotation: cached?.holeRotation ?? 0,
		};
		const cachedHole = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0);
		const info = {
			x: pad.x, y: pad.y, rot: pad.rotation, radius: pad.radius, shape,
			holeD: (pad.holeDiameter ?? 0) || cachedHole,
		};
		m.map.set(pad, info);
		return info;
	},

	/**
	 * 过孔落点 → 全部焊盘的精确间距校验（直通孔在顶层/底层都有铜皮）。
	 *
	 *  - 异网焊盘：过孔铜环到焊盘铜皮 ≥ Track↔Pad DRC 间距，避免贴边违规；
	 *  - 同网焊盘：默认同样要求过孔铜环完全离开焊盘铜皮（不允许焊盘打孔）；
	 *    只有显式开启 allowViaInPad 后才放开同网焊盘。
	 *
	 * 这里按焊盘真实形状（矩形/椭圆/旋转）计算，而不是障碍圆近似，
	 * 避免矩形焊盘角部被圆群低估后过孔压进隔壁焊盘。
	 */
	/** 查询点 3×3 邻域格内的焊盘（viaPadClear 的空间索引） */
	nearPads(this: PlanningEngine, x: number, y: number): EnginePad[] {
		const cs = this.PAD_GRID_CELL;
		const gx = Math.floor(x / cs), gy = Math.floor(y / cs);
		// 大焊盘会横跨多格 → 同一焊盘可能被多个邻格命中，按 id 去重
		const seen = new Set<string>();
		const out: EnginePad[] = [];
		for (let i = gx - 1; i <= gx + 1; i++) {
			for (let j = gy - 1; j <= gy + 1; j++) {
				const b = this.padGrid.get(`${i},${j}`);
				if (!b) continue;
				for (const p of b) {
					if (seen.has(p.id)) continue;
					seen.add(p.id);
					out.push(p);
				}
			}
		}
		return out;
	},

	/**
	 * 焊盘外形的外接半对角线（对任意旋转的保守上界）。
	 * ⚠ 必须与 padCopperDistance 同一口径读 padShapes 缓存：形状字段缺失的
	 * 焊盘 p.radius 回退成 32×34 半值（~17mil），而邻近缓存会把真实长盘形状
	 * （LED/LCD 连接器 300mil）补给 padCopperDistance —— 用 p.radius 做预筛/
	 * 入格时，长盘远端对过孔校验整块隐形（实测过孔放到距 LED2/LCD4 焊盘
	 * 17.94mil 处放置放行、终检才被拆，网降级失败）。
	 */
	padHalfExtent(this: PlanningEngine, p: EnginePad): number {
		let half = Math.max(p.radius, p.bodyRadius ?? 0, p.holeDiameter / 2);
		const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
		const sh = cached?.pad;
		if (Array.isArray(sh)) {
			if (sh[0] === 'POLYGON') {
				const r = polygonToRect(sh);
				if (r) half = Math.max(half, Math.hypot(r.w, r.h) / 2);
			} else {
				const w = Number(sh[1]) || 0;
				const h = Number(sh[2]) || 0;
				if (w > 0 && h > 0) half = Math.max(half, Math.hypot(w, h) / 2);
			}
		}
		// SLOT 孔取长边（长槽沿孔轴延伸）
		const hd = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0);
		if (hd > 0) half = Math.max(half, hd / 2);
		// SLOT 焊盘保守覆盖的对角半extent（OVAL 维按半extent 解读，见 slotCoverHalfExtents）
		const slot = slotCoverHalfExtents({ pad: sh ?? [], hole: cached?.hole ?? null, holeRotation: cached?.holeRotation ?? 0 });
		if (slot) half = Math.max(half, Math.hypot(slot.hx, slot.hy));
		return half;
	},

	/** padHalfExtent 的记忆化版本：viaPadClear 每候选点 × 每焊盘都要调用，
	 * 形状查找/开方成本不可忽略（焊盘静态，整轮缓存有效） */
	padExtentOf(this: PlanningEngine, p: EnginePad): number {
		const key = p.index ?? -1;
		if (key >= 0) {
			const hit = this.padExtentCache.get(key);
			if (hit !== undefined) return hit;
		}
		const e = this.padHalfExtent(p);
		if (key >= 0) this.padExtentCache.set(key, e);
		return e;
	},

	/**
	 * 焊盘可落线层：TH（layer 12 / padType th）双层；SMD 只能自己的层。
	 * 网格求解必须按它限制起点/终点的层，否则顶层 SMD 会直接生成没有
	 * 过孔的底层走线（EDA 判「底层导线未打孔 → 断网」）。
	 */
	padLayers(this: PlanningEngine, p: EnginePad): number[] {
		if (p.layer === 12 || p.padType === 'th') return this.hasBottomLayer ? [1, 2] : [1];
		if (p.layer === 2 && this.hasBottomLayer) return [2];
		return [1];
	},

	/** 焊盘禁孔半径（via-in-pad 关闭时）：过孔中心必须离焊盘铜皮 ≥ viaR + trackToPad */
	padViaKeepout(this: PlanningEngine, p: EnginePad): number {
		if (this.allowViaInPad) return 0;
		const viaR = this.maxVia().dia / 2;
		return this.padHalfExtent(p) + viaR + this.drc.trackToPadMil + 0.5;
	},

	/**
	 * 网格求解的焊盘解禁圆：覆盖焊盘整条铜皮（形状缓存里的圆群），
	 * 不是只解禁中心一个小圆。长焊盘（0.5mm 排的 45×10mil 竖条）用中心
	 * 圆解禁时，起点会被左右邻盘的净距圈困在 12mil 的「口袋」里，
	 * A* 只能弹出个位数节点（case12 实测 pops=8）。
	 */
	padReleases(this: PlanningEngine, p: EnginePad, cell: number): Array<{ x: number; y: number; r: number }> {
		const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
		const shape = {
			pad: cached?.pad ?? ['ELLIPSE', p.radius * 2, p.radius * 2],
			hole: cached?.hole ?? null,
			rotation: cached?.rotation ?? p.rotation ?? 0,
			holeRotation: cached?.holeRotation ?? 0,
		};
		let circles = padShapeToCircles(shape as any);
		if (!circles.length) circles = [{ x: 0, y: 0, r: p.bodyRadius || p.radius }];
		// 圆过多（POLYGON 长盘）时等距抽样，避免解禁循环过大
		if (circles.length > 12) {
			const step = Math.ceil(circles.length / 12);
			circles = circles.filter((_, i) => i % step === 0);
		}
		const rr = 1.0;
		const out = circles.map(c => ({ x: p.x + c.x, y: p.y + c.y, r: c.r + rr }));
		// 保证种子所在格（焊盘中心最近格，最坏偏 5.7mil）可通行；半径取 6mil，
		// 远小于旧实现的 bodyRadius+cell（长条盘会多解禁 ~8mil 的侧向空区，
		// A* 走斜线切进邻盘净距圈，最后被 segClear 判死整条边）。
		out.push({ x: p.x, y: p.y, r: 6.0 });
		return out;
	},

	/** 网格求解的过孔额外净空（与 viaObstacleClear / viaPadClear 同口径） */
	gridViaExtras(this: PlanningEngine): { viaExtraMil: number; viaExtraPadMil: number } {
		// 走线障碍半径 = 半线宽+tt+半线宽+0.1；过孔障碍半径 = viaR+max(tt,tp)+半线宽+VIA_WALL_EXTRA
		const viaR = this.maxVia().dia / 2;
		const halfW = this.maxW() / 2;
		return {
			viaExtraMil: viaR - halfW + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil)
				- this.drc.trackToTrackMil + VIA_WALL_EXTRA - 0.1,
			// 与 viaPadClear 的口径对齐：pad 障碍 = 铜皮 + tp + halfW + 0.3，
			// viaPadClear 要求 铜皮 + viaR + tp + 1.2 → 额外补 viaR-halfW+0.9
			//（旧值 +0.1 少 0.8mil，网格放过、viaPadClear 判死，case12 SD_CMD 实锤）。
			viaExtraPadMil: viaR - halfW + 0.9,
		};
	},

	/** allPads 的包围盒网格（+ 带孔焊盘列表）；allPads / padShapes 引用或长度变化即重建 */
	padClearIndex(this: PlanningEngine) {
		const c = this.padClearCache;
		if (c && c.pads === this.allPads && c.len === this.allPads.length && c.shapes === this.padShapes) return c;
		const grid = new SpatialGrid(64);
		const holePads: Array<{ pd: EnginePad; holeD: number }> = [];
		for (let i = 0; i < this.allPads.length; i++) {
			const p = this.allPads[i];
			// 条目盒半径 = viaPadClear 预筛用的外接半径（见 viaPadClear）
			const ext = Math.max(this.padExtentOf(p), p.radius, p.bodyRadius ?? 0);
			grid.insert(i, p.x - ext, p.y - ext, p.x + ext, p.y + ext);
			const holeD = this.padDistInfo(p).holeD;
			if (holeD > 0) holePads.push({ pd: p, holeD });
		}
		const n = { pads: this.allPads, len: this.allPads.length, shapes: this.padShapes, grid, holePads };
		this.padClearCache = n;
		return n;
	},

	padsNearPoint(this: PlanningEngine, x: number, y: number, reach: number): EnginePad[] {
		const ids = this.padClearIndex().grid.query(x - reach, y - reach, x + reach, y + reach);
		const out: EnginePad[] = new Array(ids.length);
		for (let i = 0; i < ids.length; i++) out[i] = this.allPads[ids[i]];
		return out;
	},

	viaPadClear(this: PlanningEngine, x: number, y: number, viaR: number, netName: string): boolean {
		if ((globalThis as any).__RB_VERIFY_INDEX__ && !this.verifyLinear && !this.verifying.has('viaPadClear')) {
			return this.verified('viaPadClear', () => this.viaPadClear(x, y, viaR, netName));
		}
		const drc = this.drc;
		// 外接圆预筛：外接圆之外的焊盘铜皮不可能违反净距，直接跳过 ——
		// 落点网格/射线扫描每个候选点都要过一遍邻近焊盘，形状求距
		//（旋转/多边形）才是大头，预筛能把绝大多数焊盘挡在求距之外。
		// ⚠ 必须全量扫 allPads，不能用 nearPads 3×3 网格邻域：长焊盘
		//（case9 LCD/LED 陶瓷灯丝盘 16.5×65.7mil）在网格索引里有盲区，
		// 提交放过、终检 badAt（全量扫）再拆 —— case9 单轮 81 次焊盘类
		// 微移/拆除、5 个网被清空全靠救援轮兜底。预筛在外，成本可控
		//（hypot+比较 ~10ns/盘，形状求距只发生在预筛通过的少数盘上）。
		//（焊盘全集先经 64mil 空间网格收窄到 3×3 邻域，全量扫描 O(盘数)
		// × 数千候选点在密集板上纯烧时间）
		const need0 = viaR + drc.trackToPadMil + 1;
		// 空间索引只缩小候选集：条目盒 = 焊盘外接半径（与下方预筛同值），查询盒 = 过孔 ± need0；
		// 通过预筛（距离 - 外接半径 ≤ need0）的焊盘必然盒相交 → 与全量扫描等价。结果是布尔或，与顺序无关。
		const cand = this.verifyLinear ? this.allPads : this.padsNearPoint(x, y, need0);
		for (const p of cand) {
			// 过孔是贯穿孔：只关心顶层/底层/通孔焊盘
			if (p.layer !== 1 && p.layer !== 2 && p.layer !== 12 && p.padType !== 'th') continue;
			const sameNet = p.net === netName;
			if (sameNet && this.allowViaInPad) continue;
			// ⚠ 预筛外接半径必须用真实形状的对角半extent（padHalfExtent），
			// 不能用 p.radius（=max(w,h)/2，RECT 角部方向低估 ~6mil）：
			// case9 实测 LED 排 RECT 59.1×39.4 焊盘，过孔落在角部方向
			// 距铜皮 17.94mil（EDA 要求 17.98，差 0.04），预筛按 29.55 算
			// 50.92-29.55=21.37>18.98 直接跳过精确检查 → 提交漏检、终检再拆。
			// 预筛只许偏松（多进精确检查），绝不许偏紧。
			const maxExtent = Math.max(this.padExtentOf(p), p.radius, p.bodyRadius ?? 0);
			if (Math.hypot(p.x - x, p.y - y) - maxExtent > need0) continue;
			const d = this.padCopperDistance(p, x, y);
			const need = sameNet
				? viaR + 4
				: viaR + drc.trackToPadMil + 1.2;
			if (d < need) return false;
		}
		return true;
	},

	/**
	 * 焊盘终端：出线候选点的几何依据。
	 *  - 铜皮轮廓（圆群）由焊盘形状推出，用于确定各方向的出线边界
	 *  - 长焊盘的长轴方向作为常规出线方向（额外候选）
	 */
	padTerminal(this: PlanningEngine, pad: EnginePad): PadTerminal {
		const cached = this.padShapes[`${pad.x.toFixed(2)},${pad.y.toFixed(2)}`];
		const shape = {
			pad: cached?.pad ?? ['ELLIPSE', pad.radius * 2, pad.radius * 2],
			hole: cached?.hole ?? (pad.holeDiameter > 0 ? ['ROUND', pad.holeDiameter] : null),
			rotation: cached?.rotation ?? 0,
			holeRotation: cached?.holeRotation ?? 0,
		};
		const outline = padShapeToCircles(shape);
		// 长焊盘长轴（正负都会作为候选，故取哪一侧无所谓）
		const em = padExitModel(pad.x, pad.y, shape, { x: 1, y: 0 });
		return {
			x: pad.x,
			y: pad.y,
			net: pad.net,
			outline: outline.length ? outline : [{ x: 0, y: 0, r: Math.max(1, pad.bodyRadius || pad.radius) }],
			axisX: em ? em.axisX : undefined,
			axisY: em ? em.axisY : undefined,
		};
	},

	/** 逃逸通道预约已废弃：新算法由最短路自行决定出线方向 */

	/** 过孔 → 动态障碍（两层通挡；半径与主管线过孔入账同式） */
	viaObstacleOf(this: PlanningEngine, v: PlannedVia): RBObstacle {
		return {
			id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
			r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
			net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
		};
	},

	/** 渲染图元 → 动态障碍（端点圆可绕行 + 沿线阻挡） */
	addRenderedToObstacles(this: PlanningEngine, prims: RenderedPrim[]): void {
		const drc = this.drc;
		const maxHalfW = maxTraceWidth(drc) / 2;
		for (const pr of prims) {
			// 障碍半径 = 自身半宽（按该图元所属网络的规则线宽）+ 间距 + 后续网最大半宽 + 余量
			const r = traceWidthForNet(drc, pr.net) / 2 + drc.trackToTrackMil + maxHalfW + 0.1;
			const group = `trk:${this.obstacleIdCounter++}`;
			if (pr.kind === 'line') {
				this.dynamicObstacles.push(...buildPolylineObstacle(
					[{ x: pr.x1!, y: pr.y1! }, { x: pr.x2!, y: pr.y2! }],
					r, pr.net, pr.layer, group,
				));
			} else {
				// 弧：沿弧加密阻挡圆（带弦→弧外凸补偿），另加一个「同心外包络圆」。
				// 包络圆与弧同心、半径 = 弧半径 + 间距半径，是一条与已布圆弧处处
				// 等距的曲线：后布网络可以相切地骑在它上面，形成论文图里那种
				// 同心嵌套的束状圆弧。它只参与建图（soft），不参与碰撞阻挡 ——
				// 否则会把这个大圆盘内部（圆角内侧的空地）封死。
				// 不加包络圆时，后布网络只能从前一网络弧的两端切点拉直线，
				// 要么切进弧内造成真实间距违规，要么被迫绕到障碍另一端出现钩子。
				const nSeg = Math.max(2, Math.ceil(Math.abs(pr.sweep!) / 0.35));
				const dTheta = pr.sweep! / nSeg;
				const bulge = pr.r! * (1 - Math.cos(Math.abs(dTheta) / 2));
				const rr = r + bulge;
				let px = pr.cx! + pr.r! * Math.cos(pr.startAngle!);
				let py = pr.cy! + pr.r! * Math.sin(pr.startAngle!);
				this.dynamicObstacles.push({ id: `dw${this.obstacleIdCounter++}`, kind: 'circle', x: px, y: py, r, net: pr.net, layer: pr.layer, group });
				for (let sIdx = 1; sIdx <= nSeg; sIdx++) {
					const a = pr.startAngle! + (pr.sweep! * sIdx) / nSeg;
					const nx = pr.cx! + pr.r! * Math.cos(a);
					const ny = pr.cy! + pr.r! * Math.sin(a);
					this.dynamicObstacles.push({
						id: `db${this.obstacleIdCounter++}`, kind: 'circle',
						x: nx, y: ny, r: rr, net: pr.net, layer: pr.layer, group,
						blockerOnly: true, bulge,
					});
					px = nx; py = ny;
				}
				this.dynamicObstacles.push({ id: `dw${this.obstacleIdCounter++}`, kind: 'circle', x: px, y: py, r, net: pr.net, layer: pr.layer, group });
				// 同心外包络（只建图、不阻挡）
				this.dynamicObstacles.push({
					id: `do${this.obstacleIdCounter++}`, kind: 'circle',
					x: pr.cx!, y: pr.cy!, r: pr.r! + rr, net: pr.net, layer: pr.layer,
					group, soft: true,
				});
			}
		}
		// 相邻图元共享端点，会生成位置完全重合的圆（线段端点 + 弧端点 + 线段的
		// capsule 端点）。可视图在重合圆上会各自生成切点，路径便沿一串几乎同心的
		// 小圆「扇贝式」抖动（0.05rad 级碎片弧 + 3mil 短线）。这里按几何去重，
		// 同一位置保留可用性最高的一个：可绕行 > 仅阻挡 > 只建图。
		// 注意：去重必须覆盖全量 dynamicObstacles —— 同一网分批提交（部分连通后
		// 续布）或回滚恢复会在旧障碍上叠加新障碍，只对新增批次去重会留下与旧
		// 障碍重合的圆，实测 diptrace 走线结果因此改变（128546→132697mil）。
		// 2026-12-27 尝试过只对新增切片去重以省 CPU，结果语义不等价，已回退。
		const rank = (o: RBObstacle): number => (o.soft ? 2 : o.blockerOnly ? 1 : 0);
		const uniq = new Map<string, RBObstacle>();
		for (const o of this.dynamicObstacles) {
			// 防御：坐标不全的障碍不进去重键（toFixed 会崩）、也不进世界——
			// 引擎自建障碍必然齐备，脏的只可能来自画布收集的静态世界
			if (!o || !Number.isFinite(o.x) || !Number.isFinite(o.y) || !Number.isFinite(o.r)) continue;
			// 键按障碍对象记忆化：障碍坐标/层/网在创建后不变，旧实现每次全量去重都
			// 对所有障碍重跑 5 次 toFixed（self 5~6%）；字符串内容与原口径逐字节一致。
			let key = this.obstacleKeyMemo.get(o);
			if (key === undefined) {
				key = `${o.layer ?? ''}|${o.net ?? ''}|${o.x.toFixed(1)}|${o.y.toFixed(1)}|${o.r.toFixed(2)}${o.forceBlock ? '|f' : ''}`;
				this.obstacleKeyMemo.set(o, key);
			}
			const prev = uniq.get(key);
			if (!prev || rank(o) < rank(prev)) uniq.set(key, o);
		}
		this.dynamicObstacles = [...uniq.values()];
	},

	/** 当前层障碍全集（静态 + 其它网络焊盘 [+ 动态]） */
	layerObstacles(this: PlanningEngine, netName: string, layer: number, includeDynamic: boolean): RBObstacle[] {
		const obs = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, netName),
			...(includeDynamic ? this.dynamicObstacles : []),
		];
		return obs.filter(o => o.layer === undefined || o.layer === layer);
	},

};

export function installGeoMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
