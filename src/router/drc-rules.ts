/**
 * DRC 间距规则读取与用户参数覆盖
 */

import { DEFAULT_ROUTER_OPTIONS, RouterUiOptions } from '../types/router-params';

/** PCB 单位：1mil = 0.0254mm */
export const MM_TO_MIL = 39.3701;

/** 按网络覆盖的走线/过孔尺寸（来自设计规则「网络规则」的 Track / Via Size 字段） */
export interface NetSizing {
	/** 走线宽度（mil） */
	traceWidthMil?: number;
	/** 过孔外径（mil） */
	viaDiaMil?: number;
	/** 过孔钻孔（mil） */
	viaHoleMil?: number;
}

export interface DRCRules {
	traceWidthMil: number;
	clearanceMil: number;
	/** Track↔Track 间距 */
	trackToTrackMil: number;
	/** Track↔Line 间距 */
	trackToLineMil: number;
	/** Track↔Board Outline 间距 */
	trackToBoardMil: number;
	/** Track↔SMD/TH Pad、Via 间距 */
	trackToPadMil: number;
	/** Track↔Fill/Zone 间距 */
	trackToFillMil: number;
	/** Hole↔Hole 钻孔边距（Other Spacing/otherClearance.hole2Hole，
	 * JLC 标准 0.3mm≈11.8mil）。过孔-过孔/过孔-焊盘孔的孔壁最小间距，
	 * EDA 的 Hole to Hole DRC 按此判定（同网过孔对也查！）。 */
	holeToHoleMil: number;
	/** DRC「Via Size」默认规则的过孔外径/钻孔（mil）；缺省按线宽推导 */
	viaDiaMil?: number;
	viaHoleMil?: number;
	/** 每网络覆盖（设计规则网络规则）；未出现的网络用上面的全局默认 */
	netSizing?: Record<string, NetSizing>;
}

/** 该网络应使用的走线宽度（mil）：网络规则优先，否则全局默认 */
export function traceWidthForNet(drc: DRCRules | undefined, net?: string | null): number {
	const w = net ? drc?.netSizing?.[net]?.traceWidthMil : undefined;
	return typeof w === 'number' && w > 0 ? w : (drc?.traceWidthMil ?? 10);
}

/** 该网络应使用的过孔尺寸（mil）：网络规则优先，否则 DRC Via Size 默认 / 按线宽推导 */
export function viaSizeForNet(drc: DRCRules | undefined, net?: string | null): { dia: number; hole: number } {
	const d = drc?.traceWidthMil ?? 10;
	const baseDia = drc?.viaDiaMil ?? Math.max(24, d * 2);
	const baseHole = drc?.viaHoleMil ?? Math.max(12, d);
	const s = net ? drc?.netSizing?.[net] : undefined;
	return {
		dia: s?.viaDiaMil ?? baseDia,
		hole: s?.viaHoleMil ?? baseHole,
	};
}

/** 当前规则下最大的走线宽度（与网络无关的全局保守量，如静态世界外扩） */
export function maxTraceWidth(drc: DRCRules | undefined): number {
	let w = drc?.traceWidthMil ?? 10;
	if (drc?.netSizing) {
		for (const s of Object.values(drc.netSizing)) {
			if (typeof s?.traceWidthMil === 'number' && s.traceWidthMil > w) w = s.traceWidthMil;
		}
	}
	return w;
}

// DRC 回退默认值
const FALLBACK_TRACE_WIDTH_MIL = 8;
const FALLBACK_CLEARANCE_MIL = 8;

export const FALLBACK_DRC_RULES: DRCRules = {
	traceWidthMil: FALLBACK_TRACE_WIDTH_MIL,
	clearanceMil: FALLBACK_CLEARANCE_MIL,
	trackToTrackMil: FALLBACK_CLEARANCE_MIL,
	trackToLineMil: FALLBACK_CLEARANCE_MIL,
	trackToBoardMil: 12,
	trackToPadMil: FALLBACK_CLEARANCE_MIL,
	trackToFillMil: FALLBACK_CLEARANCE_MIL,
	holeToHoleMil: 12,   // JLC 标准钻孔边距 0.3mm ≈ 11.8mil，取整 12
};

export type DRCLog = (message: string, level: string) => void;

/**
 * DRC 配置里的数值带各自规则条目的 `unit` 字段（"mil"/"mm"/"inch"/"cm"）。
 * 不同 PCB 的规则配置单位并不一致（同一工程里既有 mm 也有 mil 的板子），
 * 不能按固定单位换算，必须逐条读取。
 */
function ruleValueToMil(value: number, unit: unknown): number {
	switch (String(unit ?? 'mm').toLowerCase()) {
		case 'mil': return value;
		case 'inch': case 'in': return value * 1000;
		case 'cm': return value * MM_TO_MIL * 10;
		case 'mm':
		default: return value * MM_TO_MIL;
	}
}

/** 从当前 PCB 的 DRC 配置读取走线宽度与各类间距 */
export async function fetchDRCRules(onLog?: DRCLog): Promise<DRCRules> {
	try {
		const config = await eda.pcb_Drc.getCurrentRuleConfiguration();
		const cfg = (config as any)?.config;

		const spacing = cfg?.Spacing?.['Safe Spacing'];
		let trackToTrackMm = 0.1016;
		let trackToPadMm = 0.1524;
		let trackToLineMm = 0.1524;
		let trackToBoardMm = 0.3;
		let trackToFillMm = 0.254;
		let spacingUnit: unknown = 'mm';

		if (spacing) {
			const tableKey = Object.keys(spacing).find(k => spacing[k].isSetDefault) ?? Object.keys(spacing)[0];
			const tbl = spacing[tableKey];
			const content: number[][] = tbl?.tables?.['1']?.content ?? [];
			const cols: string[] = tbl?.column ?? [];
			const rows: string[] = tbl?.row ?? [];
			const trackColIdx = cols.indexOf('Track');
			spacingUnit = tbl?.unit;

			const readSpacing = (rowName: string): number | null => {
				const rowIdx = rows.indexOf(rowName);
				if (rowIdx < 0) return null;
				const val = content[rowIdx]?.[Math.min(trackColIdx, content[rowIdx]?.length - 1)];
				return typeof val === 'number' && val > 0 ? val : null;
			};

			trackToTrackMm = readSpacing('Track') ?? trackToTrackMm;
			const padVal = Math.max(
				readSpacing('SMD Pad') ?? 0,
				readSpacing('TH Pad') ?? 0,
				readSpacing('Via') ?? 0,
			);
			if (padVal > 0) trackToPadMm = padVal;
			trackToLineMm = readSpacing('Line') ?? trackToLineMm;
			trackToBoardMm = readSpacing('Board Outline') ?? trackToBoardMm;
			trackToFillMm = readSpacing('Copper/Plane Zone') ?? readSpacing('Fill Region/Teardrop') ?? trackToFillMm;
		}

		// 读取走线宽度规则表（Physics.Track：规则名 → 线宽，例如 trackWidth 默认 15mil、VCC 25mil）
		const trackRules = cfg?.Physics?.Track;
		const trackRuleWidth = new Map<string, number>();
		let traceWidthMm = 0.254;
		let trackUnit: unknown = 'mm';
		if (trackRules) {
			for (const [name, rule] of Object.entries(trackRules as Record<string, any>)) {
				const tw = rule?.form?.data?.['1']?.defaultValue;
				if (typeof tw === 'number' && tw > 0) {
					trackRuleWidth.set(name, ruleValueToMil(tw, rule?.unit));
				}
			}
			const defaultKey =
				Object.keys(trackRules).find(k => (trackRules as any)[k]?.isSetDefault) ??
				Object.keys(trackRules)[0];
			const tw = (trackRules as any)[defaultKey]?.form?.data?.['1']?.defaultValue;
			if (typeof tw === 'number' && tw > 0) traceWidthMm = tw;
			trackUnit = (trackRules as any)[defaultKey]?.unit;
		}

		// 读取过孔尺寸规则表（Physics['Via Size']：规则名 → 外径/钻孔）
		const viaSizeRules = cfg?.Physics?.['Via Size'];
		const viaRuleSize = new Map<string, { dia: number; hole: number }>();
		let viaDiaMil: number | null = null;
		let viaHoleMil: number | null = null;
		if (viaSizeRules && typeof viaSizeRules === 'object') {
			for (const [name, rule] of Object.entries(viaSizeRules as Record<string, any>)) {
				const f = rule?.form ?? {};
				const dia = f.viaOuterdiameterDefault;
				const hole = f.viaInnerdiameterDefault;
				if (typeof dia === 'number' && dia > 0 && typeof hole === 'number' && hole > 0) {
					viaRuleSize.set(name, {
						dia: ruleValueToMil(dia, rule?.unit),
						hole: ruleValueToMil(hole, rule?.unit),
					});
				}
			}
			const viaDefaultKey =
				Object.keys(viaSizeRules).find(k => (viaSizeRules as any)[k]?.isSetDefault) ??
				Object.keys(viaSizeRules)[0];
			const def = viaDefaultKey ? viaRuleSize.get(viaDefaultKey) : undefined;
			if (def) { viaDiaMil = def.dia; viaHoleMil = def.hole; }
		}

		// 读取 Hole↔Hole 钻孔边距（Other Spacing/otherClearance.form.hole2Hole）。
		// 2026-12-27 实测：API 按规则自身 unit 返回值（diptrace-example 规则 unit=mil、
		// hole2Hole=11.8），原实现固定按 mm 乘 39.37 → 464.567mil，等于几乎禁止所有过孔，
		// diptrace 默认预算从 ~1 分钟退化到 4 分钟且只剩 43/58。必须用 oc.unit 换算；
		// 缺 unit 时沿用 mm（clock-pcb3 mm 规则口径）。JLC 默认 0.29972mm≈11.8mil。
		// EDA 的 Hole to Hole DRC 按「孔壁到孔壁」判定，同网过孔对同样检查
		//（case12 E2E 实测同网双过孔 d=0/11.02mil 违规 3 处）。
		let holeToHoleMil = ruleValueToMil(0.3, 'mm');
		{
			const other = cfg?.Spacing?.['Other Spacing'];
			const ocKey = other ? (Object.keys(other).find(k => other[k]?.isSetDefault) ?? Object.keys(other)[0]) : undefined;
			const oc = ocKey ? other[ocKey] : undefined;
			const v = oc?.form?.hole2Hole;
			if (typeof v === 'number' && v > 0) holeToHoleMil = ruleValueToMil(v, oc?.unit ?? 'mm');
		}

		const rules: DRCRules = {
			traceWidthMil: ruleValueToMil(traceWidthMm, trackUnit),
			clearanceMil: Math.max(
				ruleValueToMil(trackToTrackMm, spacingUnit),
				ruleValueToMil(trackToPadMm, spacingUnit),
			),
			trackToTrackMil: ruleValueToMil(trackToTrackMm, spacingUnit),
			trackToLineMil: ruleValueToMil(trackToLineMm, spacingUnit),
			trackToBoardMil: ruleValueToMil(trackToBoardMm, spacingUnit),
			trackToPadMil: ruleValueToMil(trackToPadMm, spacingUnit),
			trackToFillMil: ruleValueToMil(trackToFillMm, spacingUnit),
			holeToHoleMil,
			viaDiaMil: viaDiaMil ?? undefined,
			viaHoleMil: viaHoleMil ?? undefined,
		};

		// 网络规则（getNetRules）：每个网络的 Track / Via Size 字段是「规则名」，
		// "default"/null 表示沿用默认规则；悬空引用找不到规则则忽略。网络类 /
		// 等长组条目的成员在 sub 数组里，成员自身字段优先、类条目字段兜底。
		const netSizing: Record<string, NetSizing> = {};
		try {
			const netRules = await (eda.pcb_Drc as any).getNetRules();
			const ruleRef = (v: unknown): string | null =>
				(typeof v === 'string' && v && v.toLowerCase() !== 'default' ? v : null);
			const applyEntry = (net: string, trackRef: unknown, viaRef: unknown): void => {
				if (!net) return;
				const s: NetSizing = netSizing[net] ?? (netSizing[net] = {});
				const tr = ruleRef(trackRef);
				if (tr) {
					const w = trackRuleWidth.get(tr);
					if (typeof w === 'number' && w > 0) s.traceWidthMil = w;
				}
				const vr = ruleRef(viaRef);
				if (vr) {
					const v = viaRuleSize.get(vr);
					if (v) { s.viaDiaMil = v.dia; s.viaHoleMil = v.hole; }
				}
				if (s.traceWidthMil === undefined && s.viaDiaMil === undefined && s.viaHoleMil === undefined) {
					delete netSizing[net];
				}
			};
			if (Array.isArray(netRules)) {
				for (const item of netRules as any[]) {
					if (!item) continue;
					const type = String(item.type ?? '');
					if (type === 'net') {
						applyEntry(String(item.name ?? ''), item.Track, item['Via Size']);
					} else if (Array.isArray(item.sub)) {
						for (const sub of item.sub) {
							if (!sub) continue;
							// 成员自身字段非 default 优先，否则类条目字段兜底
							const subTrack = ruleRef(sub.Track) ? sub.Track : item.Track;
							const subVia = ruleRef(sub['Via Size']) ? sub['Via Size'] : item['Via Size'];
							applyEntry(String(sub.name ?? ''), subTrack, subVia);
						}
					}
				}
			}
		} catch (err) {
			console.warn('[RRouter] [DRCRules] 读取网络规则失败（按默认线宽/过孔）：', err);
		}
		if (Object.keys(netSizing).length) rules.netSizing = netSizing;

		const netSizeDesc = Object.entries(netSizing).slice(0, 8).map(([n, s]) => {
			const parts: string[] = [];
			if (s.traceWidthMil !== undefined) parts.push(`线宽 ${s.traceWidthMil.toFixed(2)}`);
			if (s.viaDiaMil !== undefined && s.viaHoleMil !== undefined) parts.push(`过孔 ${s.viaDiaMil.toFixed(1)}/${s.viaHoleMil.toFixed(1)}`);
			return `${n}: ${parts.join(' ')}`;
		}).join('，');
		const viaDesc = `${(rules.viaDiaMil ?? Math.max(24, rules.traceWidthMil * 2)).toFixed(1)}/${(rules.viaHoleMil ?? Math.max(12, rules.traceWidthMil)).toFixed(1)}mil`;
		onLog?.(
			`DRC 规则：线宽 ${rules.traceWidthMil.toFixed(2)}mil，过孔 ${viaDesc}，Track 间距 ${rules.trackToTrackMil.toFixed(2)}mil，` +
			`Pad 间距 ${rules.trackToPadMil.toFixed(2)}mil，板框间距 ${rules.trackToBoardMil.toFixed(2)}mil` +
			(netSizeDesc ? `；网络规则：${netSizeDesc}${Object.keys(netSizing).length > 8 ? ' …' : ''}` : ''),
			'info',
		);
		return rules;
	} catch (err) {
		console.warn('[RRouter] [DRCRules] 获取 DRC 规则失败，使用默认值:', err);
		onLog?.('读取 DRC 规则失败，使用默认值', 'warn');
		return { ...FALLBACK_DRC_RULES };
	}
}

/**
 * 统计 EDA `pcb_Drc.check(..., true)` 返回结果树里的违规条目数（叶子节点）。
 * 结果树可能因客户端版本不同而嵌套 `list/children/items/errors/data`；
 * 分组节点无明细数组时退回其 `count/total` 声明数。
 */
export function countDrcViolations(result: unknown): number {
	const visit = (node: any): number => {
		if (!node) return 0;
		if (Array.isArray(node)) return node.reduce((s: number, x: unknown) => s + visit(x), 0);
		if (typeof node !== 'object') return 0;
		for (const k of ['list', 'children', 'items', 'errors', 'data']) {
			if (Array.isArray(node[k])) return visit(node[k]);
		}
		const declared = Number(node.count ?? node.total);
		if (Number.isFinite(declared) && declared > 0) return declared;
		// 叶子节点 = 单条违规
		return Object.keys(node).length ? 1 : 0;
	};
	return visit(result);
}

/** 把用户在参数弹窗里的设置叠加到 DRC 规则上 */
export function applyRouterOptionsToDRC(drc: DRCRules, options: RouterUiOptions): DRCRules {
	const extra = options.extraClearanceMil;
	return {
		...drc,
		traceWidthMil: options.traceWidthMil,
		clearanceMil: Math.max(drc.trackToTrackMil + extra, drc.trackToPadMil + extra),
		trackToTrackMil: drc.trackToTrackMil + extra,
		trackToLineMil: drc.trackToLineMil + extra,
		trackToBoardMil: drc.trackToBoardMil + extra,
		trackToPadMil: drc.trackToPadMil + extra,
		trackToFillMil: drc.trackToFillMil + extra,
	};
}

/** 参数弹窗的推荐默认值（由 DRC 推导） */
export function deriveDefaultOptions(drc: DRCRules): RouterUiOptions {
	return {
		...DEFAULT_ROUTER_OPTIONS,
		traceWidthMil: Math.round(drc.traceWidthMil * 10) / 10,
		escapeClearanceMil: 0,   // 默认严格按最小距离出线
	};
}
