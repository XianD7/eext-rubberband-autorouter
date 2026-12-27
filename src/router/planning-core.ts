/**
 * PlanningEngine - 纯几何布线规划引擎（零 EDA 依赖）
 *
 * 与 TopologicalRouter 的「EDA 读写」彻底分离，可运行在：
 *  - Web Worker（推荐：不占用 EDA 主线程）
 *  - 主线程（Worker 不可用时的回退路径）
 *
 * 输入输出均为普通对象，可直接 postMessage 序列化。
 */

import {
	RBObstacle, RBPrimitive, capsuleToCircles,
	buildPolylineObstacle,
	pointSegDist, segSegDist, padExitModel, padShapeToCircles, padShapeDistance, fanoutFillet,
	slotCoverHalfExtents,
} from './rubberband-engine';
import { routeConnection, validatePrimsAgainst } from './visibility-router';
import { polygonToRect } from './rubberband-engine';
export { vrStats, vrStatsReset } from './visibility-router';
export { polygonToRect };

// 过孔动态障碍环余量：EDA 实测（JLC 两层板规则矩阵）Track↔Via 净距
// = Track↔Pad = 0.152mm(6mil) → 中心距要求 = dia/2 + 6 + traceWidth/2。
// 注册半径 = 要求 + VIA_WALL_EXTRA + 互检 0.4：与走线环的 +0.1 同量级。
// 旧值 1.2 把禁区虚高 ~1.6mil——0.5mm 间距焊盘排里这正是 P 行/LCD 排
// 走廊被一座过孔封死的宽度（E2E 实测互检反复撞 via r=24.2）。
export const VIA_WALL_EXTRA = 1.2;

import { buildExitCandidates, routePadEdge, stubFeasible, PadTerminal } from './edge-router';
import { gridRoute, GridPrim } from './wasm-grid';
import { NGPad, NGStatic, NGFixed, NGSeg, NGRequest, NGResult } from './wasm-ngrid-abi';
import { ngPadShapeFromRaw } from './wasm-ngrid-abi';
import { getNgridWasm } from './wasm-ngrid';
import { DRCRules, traceWidthForNet, viaSizeForNet, maxTraceWidth } from './drc-rules';
import { SpatialGrid, ObstacleIndex } from './spatial-index';
import type { GeoPrimInput, GeoPadInput } from './wasm-geo-abi';
export type { GeoPadInput } from './wasm-geo-abi';

// ─────────────────────────────────────────────
// 数据类型
// ─────────────────────────────────────────────

/** 布线算法的可调参数 */
export interface PlanOptions {
	/** 出线额外余量（mil）：在焊盘边界之外再外扩的量，0 = 严格按最小距离出线 */
	escapeClearanceMil?: number;
	/** 撕毁重布轮数 */
	ripupRounds?: number;
	/** 电源网络优先 */
	powerNetsFirst?: boolean;
	/** 首轮连通优先（保留兼容：两种阶段现在走同一套中心到中心寻路） */
	connectivityFirst?: boolean;
	/** 最后对已布网络做中心到中心最短路优化（失败则保留原走线） */
	optimize?: boolean;
	/** 兼容旧参数：新算法始终使用「焊盘中心 → 最短路 → 焊盘中心」 */
	directConnect?: boolean;
	/** 网络排序：auto（专业自动规划）/ river / reverse / max-x / longest / shortest */
	netOrder?: 'auto' | 'river' | 'reverse' | 'max-x' | 'longest' | 'shortest';
	/** 失败网络允许过孔换层（底层布线）兜底 */
	allowViaFallback?: boolean;
	/** 允许过孔落在焊盘铜皮上（默认 false：过孔铜环必须避开所有焊盘） */
	allowViaInPad?: boolean;
}

export interface EnginePad {
	x: number;
	y: number;
	net: string;
	id: string;
	layer: number;       // 1 / 2 / 12（12 = 通孔多层）
	padType: 'th' | 'smd' | 'via';
	holeDiameter: number;
	/** 外接半径（用于焊盘障碍与兜底逃逸） */
	radius: number;
	/** 短轴半径（通用逃逸评分更合适，避免长焊盘逃逸点被推得过远） */
	bodyRadius?: number;
	/** 焊盘旋转角（度，EDA 约定逆时针为正） */
	rotation?: number;
	index: number;
}

export interface RenderedPrim {
	kind: 'line' | 'arc';
	net: string;
	layer: number;
	// line
	x1?: number; y1?: number; x2?: number; y2?: number;
	// arc
	cx?: number; cy?: number; r?: number; startAngle?: number; sweep?: number;
}

export interface PlannedVia {
	net: string;
	x: number;
	y: number;
	dia: number;
	hole: number;
}

export interface PadShape {
	pad: any[];
	hole: any[] | null;
	rotation: number;
	/** SLOT 孔的轴向（度）：SLOT 焊盘铜皮覆盖按孔轴对齐，不用 pad rotation */
	holeRotation?: number;
}

export interface PlanningInput {
	drc: DRCRules;
	allPads: EnginePad[];
	networks: Array<{ name: string; pads: EnginePad[] }>;
	staticObstacles: RBObstacle[];
	/** 焊盘形状缓存（键 = "x,y" 保留两位小数） */
	padShapes: Record<string, PadShape>;
	/** 整轮规划时间预算（毫秒，0 = 不限制） */
	budgetMs?: number;
	/** 板子的铜层数（>=2 才有底层可供换层走线；缺省按双面板处理） */
	copperLayers?: number;
	/** 算法可调参数 */
	options?: PlanOptions;
}

/** 网络焊盘级飞线进度：total = 该网络参与布线的焊盘数，routed = 已消除全部飞线的焊盘数 */
export interface NetPadProgress {
	total: number;
	routed: number;
}

export interface PlanningCallbacks {
	onLog?: (message: string, level: string) => void;
	onProgress?: (percentage: number, message: string) => void;
	/** 某个网络完成（或重新完成）规划：主线程据此实时写入画布 */
	onNetUpdate?: (name: string, prims: RenderedPrim[], vias: PlannedVia[], ok: boolean, pads?: NetPadProgress) => void;
	/** 撕毁网络：主线程需删除该网络已写入的图元 */
	onRipup?: (names: string[]) => void;
	isCancelled?: () => boolean;
}

export interface PlannedNetResult {
	name: string;
	prims: RenderedPrim[];
}

export interface PlanningResult {
	nets: PlannedNetResult[];
	vias: PlannedVia[];
	failed: string[];
	/** 部分连通：有有效走线但仍有 MST 连接失败的网（保留在画布上） */
	partial: string[];
	/** 已布网络名（按布线顺序） */
	routedNets: string[];
	/** 规划日志（Worker 模式下由主线程读取） */
	logs: Array<{ level: string; message: string }>;
}

export const CLR_EPS = 0.05;

/**
 * 地网络识别：GND / VSS 及其常见前缀变体（AGND、DGND、PGND、SGND、
 * GND_1、SIGNAL_GND、CHASSIS_GND ...），以及 0V / 地 / EARTH。
 * 地网络要最后布，识别错一个都可能把后布网络封死。
 */
export function isGroundNetName(name: string): boolean {
	const upper = name.trim().toUpperCase();
	if (!upper) return false;
	if (upper === '0V' || upper === '地' || upper === 'EARTH') return true;
	return /(^|[_\-. /])(A|D|P|S|CHASSIS)?(GND|VSS)([_\-. 0-9]|$)/.test(upper);
}

/** 电源网络（不含地）：VCC/VDD/VBAT/VBUS/VIN/VOUT/VREF/PWR、+3V3、3V3、-5V 等 */
export function isPowerNetName(name: string): boolean {
	if (isGroundNetName(name)) return false;
	const upper = name.trim().toUpperCase();
	if (!upper) return false;
	return /^(VCC|VDD|VBAT|VBUS|VIN|VOUT|VREF|PWR|VSYS)([_\-. 0-9]|$)/.test(upper) ||
		/^[+-]\d/.test(upper) || /^\d+V\d*$/.test(upper);
}

export function getRoutingLayer(pad1: EnginePad, pad2: EnginePad): number {
	const l1 = pad1.layer, l2 = pad2.layer;
	if (l1 === 12 && l2 === 12) return 1;
	if (l1 === 12) return l2 === 2 ? 2 : 1;
	if (l2 === 12) return l1 === 2 ? 2 : 1;
	return l1;
}

/** 该焊盘能否从底层接入（金属化孔或底层贴片） */
export function bottomCapable(pad: EnginePad): boolean {
	return pad.layer === 12 || pad.layer === 2;
}

/** 弧在角 a 处的行进切线（CCW: (-sin,cos)，CW: (sin,-cos)） */
export function arcTangent(a: number, sweep: number): { x: number; y: number } {
	return sweep >= 0 ? { x: -Math.sin(a), y: Math.cos(a) } : { x: Math.sin(a), y: -Math.cos(a) };
}

/** 引出段末端（过孔处）的行进方向；空段返回 null */
export function stubEndDir(stub: RenderedPrim[]): { x: number; y: number } | null {
	const p = stub[stub.length - 1];
	if (!p) return null;
	if (p.kind === 'line') {
		const dx = (p.x2 ?? 0) - (p.x1 ?? 0), dy = (p.y2 ?? 0) - (p.y1 ?? 0);
		const l = Math.hypot(dx, dy);
		return l > 1e-6 ? { x: dx / l, y: dy / l } : null;
	}
	return arcTangent((p.startAngle ?? 0) + (p.sweep ?? 0), p.sweep ?? 0);
}

/** 顶层图元若有端点落在 (px,py) 附近，返回从该点离开的单位方向；否则 null */
export function primDepartDir(p: RenderedPrim, px: number, py: number, tol = 2): { x: number; y: number } | null {
	if (p.layer !== 1) return null;
	if (p.kind === 'line') {
		const x1 = p.x1 ?? 0, y1 = p.y1 ?? 0, x2 = p.x2 ?? 0, y2 = p.y2 ?? 0;
		const l = Math.hypot(x2 - x1, y2 - y1);
		if (l < 1e-6) return null;
		if (Math.hypot(x1 - px, y1 - py) <= tol) return { x: (x2 - x1) / l, y: (y2 - y1) / l };
		if (Math.hypot(x2 - px, y2 - py) <= tol) return { x: (x1 - x2) / l, y: (y1 - y2) / l };
		return null;
	}
	const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0, a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
	const a1 = a0 + sw;
	if (Math.hypot(cx + r * Math.cos(a0) - px, cy + r * Math.sin(a0) - py) <= tol) return arcTangent(a0, sw);
	if (Math.hypot(cx + r * Math.cos(a1) - px, cy + r * Math.sin(a1) - py) <= tol) {
		const t = arcTangent(a1, sw);
		return { x: -t.x, y: -t.y };
	}
	return null;
}

/** 合并同圆相邻弧与共线相邻线段：减少接缝（编辑器坐标取整会造成 0.1mil 级断点） */
export function mergePrims(prims: RenderedPrim[]): RenderedPrim[] {
	const out: RenderedPrim[] = [];
	for (const p of prims) {
		// 微段（同一障碍圆上相邻两段弧之间 ~1mil 的切点残留）：直接丢弃，
		// 让两侧的弧有机会按同圆合并
		if (p.kind === 'line' && Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0)) < 2) continue;
		const last = out[out.length - 1];
		if (p.kind === 'arc' && last && last.kind === 'arc' && last.layer === p.layer &&
			Math.abs((last.cx ?? 0) - (p.cx ?? 0)) < 0.01 &&
			Math.abs((last.cy ?? 0) - (p.cy ?? 0)) < 0.01 &&
			Math.abs((last.r ?? 0) - (p.r ?? 0)) < 0.01) {
			const lastEnd = (last.startAngle ?? 0) + (last.sweep ?? 0);
			let diff = Math.abs(lastEnd - (p.startAngle ?? 0)) % (Math.PI * 2);
			if (diff > Math.PI) diff = Math.PI * 2 - diff;
			if (diff < 0.03) {
				out[out.length - 1] = { ...last, sweep: (last.sweep ?? 0) + (p.sweep ?? 0) };
				continue;
			}
		}
		if (p.kind === 'line' && last && last.kind === 'line' && last.layer === p.layer) {
			const sameEnd = Math.hypot((last.x2 ?? 0) - (p.x1 ?? 0), (last.y2 ?? 0) - (p.y1 ?? 0)) < 0.3;
			if (sameEnd) {
				const ax = (p.x2 ?? 0) - (p.x1 ?? 0), ay = (p.y2 ?? 0) - (p.y1 ?? 0);
				const bx = (last.x2 ?? 0) - (last.x1 ?? 0), by = (last.y2 ?? 0) - (last.y1 ?? 0);
				const cross = ax * by - ay * bx;
				const dot = ax * bx + ay * by;
				const la = Math.hypot(ax, ay), lb = Math.hypot(bx, by);
				if (la > 1e-6 && lb > 1e-6 && Math.abs(cross) / (la * lb) < 0.01 && dot > 0) {
					out[out.length - 1] = { ...last, x2: p.x2, y2: p.y2 };
					continue;
				}
			}
		}
		out.push(p);
	}
	return out;
}

/** RenderedPrim 总长（mil） */
export function renderedLength(prims: RenderedPrim[]): number {
	let total = 0;
	for (const p of prims) {
		if (p.kind === 'line') {
			total += Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0));
		} else {
			total += Math.abs(p.sweep ?? 0) * (p.r ?? 0);
		}
	}
	return total;
}

/** 反转图元方向（线交换端点；弧交换起终角并取反扫角） */
export function reversePrim(p: RenderedPrim): RenderedPrim {
	if (p.kind === 'line') return { ...p, x1: p.x2, y1: p.y2, x2: p.x1, y2: p.y1 };
	return { ...p, startAngle: (p.startAngle ?? 0) + (p.sweep ?? 0), sweep: -(p.sweep ?? 0) };
}

/**
 * 把一段链图元按「起点→终点」定向为连续头尾相接。
 * splitIntoRuns 的 walkOut 左侧返回「邻接→远端」序（与中段相接的排最前），
 * 且 EDA 图元方向可能混向；smoothCorners 依赖 cur.x2≈nxt.x1 才能圆角，
 * 故统一从起点沿连通性重排并逐根定向，否则圆角会被整段跳过。
 */
export function orderRunChain(seq: RenderedPrim[], sx: number, sy: number): RenderedPrim[] {
	const sOf = (p: RenderedPrim) => p.kind === 'line'
		? { x: p.x1 ?? 0, y: p.y1 ?? 0 }
		: { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) };
	const eOf = (p: RenderedPrim) => p.kind === 'line'
		? { x: p.x2 ?? 0, y: p.y2 ?? 0 }
		: { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) };
	const out: RenderedPrim[] = [];
	const rest = new Set<number>(seq.map((_, i) => i));
	let cx = sx, cy = sy;
	while (rest.size) {
		// 取最近的候选（而不是第一个 0.8mil 内的）：接点旁挂微图元时顺序才对
		let pick = -1, fromStart = true, best = 0.8;
		for (const i of rest) {
			const p = seq[i];
			const ds = Math.hypot(sOf(p).x - cx, sOf(p).y - cy), de = Math.hypot(eOf(p).x - cx, eOf(p).y - cy);
			if (ds < best) { best = ds; pick = i; fromStart = true; }
			if (de < best) { best = de; pick = i; fromStart = false; }
		}
		if (pick < 0) break;
		rest.delete(pick);
		const ori = fromStart ? seq[pick] : reversePrim(seq[pick]);
		out.push(ori);
		const e = eOf(ori);
		cx = e.x; cy = e.y;
	}
	for (const i of rest) out.push(seq[i]);
	return out;
}

/** 两段图元序列是否几何一致（容差 1e-6；只用于判断「圆角化是否真的改了几何」） */
export function primsSeqEqual(a: RenderedPrim[], b: RenderedPrim[]): boolean {
	if (a.length !== b.length) return false;
	const eq = (x: number | undefined, y: number | undefined) => Math.abs((x ?? 0) - (y ?? 0)) < 1e-6;
	for (let i = 0; i < a.length; i++) {
		const p = a[i], q = b[i];
		if (p.kind !== q.kind || p.layer !== q.layer) return false;
		if (p.kind === 'line') {
			if (!eq(p.x1, q.x1) || !eq(p.y1, q.y1) || !eq(p.x2, q.x2) || !eq(p.y2, q.y2)) return false;
		} else if (!eq(p.cx, q.cx) || !eq(p.cy, q.cy) || !eq(p.r, q.r) ||
			!eq(p.startAngle, q.startAngle) || !eq(p.sweep, q.sweep)) return false;
	}
	return true;
}

/** 引擎图元 → WASM 几何批处理图元输入 */
export function geoPrimInput(p: RenderedPrim, layer = p.layer ?? 1): GeoPrimInput {
	if (p.kind === 'line') {
		return { kind: 0, layer, a: p.x1 ?? 0, b: p.y1 ?? 0, c: p.x2 ?? 0, d: p.y2 ?? 0, e: 0 };
	}
	return { kind: 1, layer, a: p.cx ?? 0, b: p.cy ?? 0, c: p.r ?? 0, d: p.startAngle ?? 0, e: p.sweep ?? 0 };
}

const GEO_SHAPE_KIND: Record<string, number> = { NONE: 0, RECT: 1, OVAL: 2, ROUNDRECT: 3, ELLIPSE: 4 };

/**
 * padDistInfo(pad).shape → WASM 几何批处理焊盘形状字段。
 * 复用 ngPadShapeFromRaw 的归一化口径（SLOT/POLYGON/ELLIPSE 与 padShapeDistance 一致），
 * cos/sin 在宿主 V8 侧算好再交给 WASM（与 wasm-ngrid-abi 同一做法，避免 libm 末位差异）。
 */
export function geoPadShapeFields(shape: { pad: any[]; hole?: any[] | null; rotation?: number; holeRotation?: number }): {
	a: number; b: number; cosR: number; sinR: number; shapeKind: number;
} {
	const sh = ngPadShapeFromRaw(shape);
	const cosR = Math.cos(sh.rot), sinR = Math.sin(sh.rot);
	return { a: sh.w / 2, b: sh.h / 2, cosR, sinR, shapeKind: GEO_SHAPE_KIND[sh.kind] ?? 0 };
}

/** 引擎焊盘 → WASM 几何批处理焊盘输入；layerMask 由调用方按各自口径给出 */
export function geoPadInput(
	pad: EnginePad,
	shapeFields: { a: number; b: number; cosR: number; sinR: number; shapeKind: number },
	holeD: number,
	layerMask: number,
): GeoPadInput {
	return {
		x: pad.x, y: pad.y, holeD, a: shapeFields.a, b: shapeFields.b,
		cosR: shapeFields.cosR, sinR: shapeFields.sinR, shapeKind: shapeFields.shapeKind, layerMask,
	};
}
