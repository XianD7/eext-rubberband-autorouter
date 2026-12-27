/**
 * planning-engine / plan 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		plan(input: PlanningInput, callbacks?: PlanningCallbacks): Promise<PlanningResult>;
		cancel(): void;
		checkCancelled(): boolean;
		log(message: string, level: string): void;
		progress(percentage: number, message: string): void;
		routedPct(networks: Array<{ name: string }>): number;
		isGroundNet(name: string): boolean;
		isPowerNet(name: string): boolean;
	}
}

const methods = {
	/** 执行完整规划：排序 → 逐网 → 撕毁重布 → 成组重布 */
	async plan(this: PlanningEngine, input: PlanningInput, callbacks: PlanningCallbacks = {}): Promise<PlanningResult> {
		this.drc = input.drc;
		this.allPads = input.allPads;
		this.staticObstacles = this.triageBoardObstacles(input.staticObstacles);
		this.padShapes = input.padShapes || {};
		// 焊盘空间网格：过孔落点校验每次要过「全部焊盘」的外接圆预筛，密集板
		//（600+ 焊盘）× 网格/射线数千候选点是纯浪费 —— 只查 3×3 邻域格。
		// ⚠ 必须按焊盘**包围盒**入格，不能只入中心格：长焊盘（连接器/天线）
		// 中心离查询点很远但边缘很近，只入中心格会整块漏判（实测过孔被放到
		// 距 LED/LCD 长焊盘 17.94mil，EDA 判定差 0.04mil 违规）。
		this.padGrid.clear();
		for (const p of this.allPads) {
			// ⚠ 入格外扩与 padCopperDistance/viaPadClear 同一口径（padHalfExtent：
			// 读 padShapes 真实形状的外接半对角线，旋转/长盘都不漏）。
			const ext = this.padHalfExtent(p) + 4;
			const i0 = Math.floor((p.x - ext) / this.PAD_GRID_CELL);
			const i1 = Math.floor((p.x + ext) / this.PAD_GRID_CELL);
			const j0 = Math.floor((p.y - ext) / this.PAD_GRID_CELL);
			const j1 = Math.floor((p.y + ext) / this.PAD_GRID_CELL);
			for (let i = i0; i <= i1; i++) {
				for (let j = j0; j <= j1; j++) {
					const k = `${i},${j}`;
					const b = this.padGrid.get(k);
					if (b) b.push(p); else this.padGrid.set(k, [p]);
				}
			}
		}
		this.padObstacleCache.clear();
		this.gridCellCache.clear();
		this.gridFailCache.clear();
		this.padViolationGrid.clear();
		this.padExtentCache.clear();
		this.rowInfo.clear();
		this.callbacks = callbacks;
		this.planOptions = input.options ?? {};
		// 快扫单边预算（默认 600ms）；大板上 98 条网的快扫会吃掉 1/3 预算，
		// 实验开关用于量化「快扫少花时间、把预算让给撕毁/网格」的收益。
		{
			const sweepMs = Number((globalThis as any).__RB_SWEEP_EDGE_MS__);
			this.sweepEdgeBudget = Number.isFinite(sweepMs) && sweepMs > 0 ? sweepMs : 200;
		}
		this.copperLayers = Math.max(1, Math.round(input.copperLayers ?? 2));
		this.dynamicObstacles = [];
		this.obstacleIdCounter = 0;
		this.evictionTried.clear();
		this.evictionAttempts = 0;
		this.planDeadline = Number.POSITIVE_INFINITY;
		this.netRendered.clear();
		this.routedEdges.clear();
		this.edgeSoloCache.clear();
		this.edgeCacheStats = { hit: 0, stale: 0 };
		this.routedOrder = [];
		this.plannedVias = [];
		this.logs = [];
		this.cancelled = false;

		// 「不限时」不等于无限：实测 F407 在不限时预算下跑了 9.8 小时，布通率
		// 还比 30 分钟预算低（50 vs 82）—— 多出来的时间全花在无望网上反复撕毁。
		// 这里把不限时折算成 60 分钟硬预算：足够跑完 3~4 轮撕毁 + 全部兜底，
		// 又不会让一次布线变成过夜任务。想要更久请显式设置预算。
		const UNLIMITED_CAP_MS = 60 * 60_000;
		const budgetMs = input.budgetMs && input.budgetMs > 0 ? input.budgetMs : UNLIMITED_CAP_MS;
		const deadline = Date.now() + budgetMs;
		this.planDeadline = deadline;
		this.hoistAttempts = 0;
		// 阶段预算纪律：快扫/撕毁重布只许花掉预算的大头，尾部阶段
		//（网格抢救/最终优化/冲突消除/换层兜底）保底一段专属时间。
		// 实测 120s 预算下 ripup 顶穿到 123s，四个收尾阶段全部 0s ——
		// 而网格抢救恰恰是把「部分布通」转成「布通」的最便宜手段。
		const tailReserve = Number.isFinite(deadline) && budgetMs > 0
			? Math.min(600_000, Math.max(30_000, budgetMs * 0.2))
			: 0;
		let mainDeadline = deadline - tailReserve;
		// 主连通阶段占比：撕毁重布实测会一路吃满主预算，把网格抢救/协商/优化
		// 全部挤成 0s。拥挤协商开启时默认只给主阶段 55%（协商实测是把
		// 66→71/98 的唯一增量来源，必须留足入场时间）；__RB_MAIN_FRAC__ 覆盖。
		const negEnabled = !(globalThis as any).__RB_NO_NEG__;
		{
			const frac = Number((globalThis as any).__RB_MAIN_FRAC__) || (negEnabled ? 0.55 : 0);
			if (frac > 0 && Number.isFinite(mainDeadline) && budgetMs > 0) {
				mainDeadline = Math.min(mainDeadline, Date.now() + budgetMs * frac);
			}
		}
		// 撕毁动作与成组重布的软截止：动作内部逐网求解受它约束，
		// 最多吃掉预留的一半，剩下一半保底给网格抢救/优化/冲突消除
		//（成组重布是原子动作、无内部检查时实测一次烧 30s，把抢救挤成 0s）
		const softMain = mainDeadline + tailReserve * 0.5;
		// 优化/冲突消除拿到 mainDeadline 就收手，tailReserve 全留给终检 + 换层兜底
		this.optDeadline = mainDeadline;
		// 网格兜底预算：有界预算取 20%（至少 60s），不限时给 600s 上限
		this.gridBudgetMs = Number.isFinite(budgetMs) && budgetMs > 0
			? Math.max(60_000, budgetMs * 0.2)
			: 600_000;
		this.gridBudgetTotal = this.gridBudgetMs;

		// 网络排序（auto = 专业自动规划；地网络永远最后）
		const networks = this.sortNetworks(input.networks);

		// ── 总线束前置（Topola antrouter 思路第一片）——实验否定：case9 离线
		// 52/63 vs 基线 56，重排覆盖面过大摧毁了调校过的 auto 顺序（与「顺序
		// 扰动有害」的既有结论一致）。默认关闭，__RB_BUNDLE__=1 显式启用。
		if ((globalThis as any).__RB_BUNDLE__ === 1 && networks.length > 8) {
			const bundled = this.reorderByBundles(networks);
			if (bundled) {
				networks.length = 0;
				networks.push(...bundled);
				this.log(`[bundle] 总线束前置重排：${bundled.map(n => n.name).join(' → ')}`, 'info');
			}
		}

		this.log(`网络顺序（${this.planOptions.netOrder ?? 'auto'}）：${networks.map(n => n.name).join(' → ')}`, 'info');
		const pendingNets: Array<{ name: string; pads: EnginePad[] }> = [];

		// __RB_LANE_RESERVE__=1：排网走廊预约（车道分配第一层）。
		// case9 墙的根因：密排连接器排（LCD/P0x）的逃逸扇区被横向穿越网
		//（+5V/$1N5xxx 等）压死。这里先算出每个行网的 solo 走廊，注册为
		// 硬障碍「预约车道」—— 其它网求解时绕行；行网自己布线时同网豁免，
		// 布通后回收自己的预约（换上真实走线障碍）。
		if ((globalThis as any).__RB_LANE_RESERVE__ && !this.checkCancelled()) {
			const t0r = Date.now();
			const laneCap = t0r + 30_000;
			let reservedNets = 0;
			for (const net of networks) {
				if (this.checkCancelled() || Date.now() > laneCap) break;
				if (!net.pads.some(p => this.rowInfo.get(p.id) && (this.rowInfo.get(p.id)?.gap ?? 99) <= 47)) continue;
				if (this.routedOrder.includes(net.name)) continue;
				const solo = await this.soloRoute(net);
				if (!solo) continue;
				const laneR = this.maxW() / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + 2;
				for (const p of solo.prims) {
					if (p.kind !== 'line') continue;
					// soloRoute 的 RBLine 不带层信息：预约障碍跨层登记（保守）
					this.dynamicObstacles.push(...buildPolylineObstacle(
						[{ x: p.x1!, y: p.y1! }, { x: p.x2!, y: p.y2! }],
						laneR, net.name, undefined, `lane:${net.name}`,
					));
				}
				reservedNets++;
			}
			if (reservedNets) this.log(`[lane] 车道预约：${reservedNets} 个行网的 solo 走廊已注册（${Date.now() - t0r}ms）`, 'info');
		}

		let __tPhase = Date.now();
		const __t0 = __tPhase;
		const __phase = (label: string) => {
			const now = Date.now();
			// 不限时预算（budgetMs=0）下 deadline 是 +Infinity，用 (now-deadline+budget)
			// 算累计会打出 -Infinitys，改成按规划起点算真实墙钟
			const total = ((now - __t0) / 1000).toFixed(0);
			const cap = budgetMs > 0 ? ` /${(budgetMs / 1000).toFixed(0)}s` : '（不限时）';
			this.log(`[耗时] ${label}: ${((now - __tPhase) / 1000).toFixed(1)}s（累计 ${total}s${cap}）`, 'info');
			__tPhase = now;
		};

		// 快扫段限时：只占预算三分之一（不限时预算给 12 分钟）。快扫的任务是
		// 收割「一布就通」的边，不是攻克难边；实测 F407 快扫 192s/240s 吃光预算，
		// 导致撕毁重布轮 0 秒进场、布通率卡在 40%。
		const sweepStart = Date.now();
		const sweepDeadline = Number.isFinite(mainDeadline)
			? Math.min(mainDeadline, sweepStart + budgetMs / 3)
			: sweepStart + 12 * 60_000;
		let sweepSkipped = 0;
		// 第一轮：逐网络布线
		for (let ni = 0; ni < networks.length; ni++) {
			if (this.checkCancelled()) break;
			if (Date.now() > sweepDeadline) {
				this.log(`首轮快扫超时（${Math.round((Date.now() - sweepStart) / 1000)}s），剩余 ${networks.length - ni} 个网络转交撕毁重布轮`, 'warn');
				for (let k = ni; k < networks.length; k++) pendingNets.push(networks[k]);
				sweepSkipped = networks.length - ni;
				break;
			}
			const net = networks[ni];
			this.progress(
				this.routedPct(networks),
				`布线网络 ${ni + 1}/${networks.length}: ${net.name}（已布通 ${this.routedOrder.length}/${networks.length}）`,
			);
			// 第一遍·线段级快扫：先把「一布就通」的边全部收割（不追求单网
			// 完整再下一网）；有剩余边的网进入撕毁重布/兜底轮做全链收尾
			const ok = await this.routeNetEdges(net, 'quick');
			if (!ok) pendingNets.push(net);
		}

		this.log(`首轮快扫完成：布通 ${this.routedOrder.length}/${networks.length}${sweepSkipped ? `（跳过 ${sweepSkipped} 个网络）` : ''}`, 'info');
		__phase('首轮快扫');

		// 实验开关：快扫后立即做一次网格抢救（连通率优先）。
		// 动机：撕毁重布轮实测吃掉 60%~80% 预算，而尾部一次网格抢救只用
		// 1~2s 就能把大量「部分布通」转成布通。把抢救提前，尽早锁定连通性，
		// 撕毁重布只服务剩余难网。
		if ((globalThis as any).__RB_GRID_EARLY__ && !this.checkCancelled()) {
			this.gridBudgetMs = Math.max(this.gridBudgetMs, Math.min(this.gridBudgetTotal * 0.5, 90_000));
			await this.gridRescuePhase(networks);
			__phase('早鸟网格抢救');
		}
		// 多轮撕毁重布
		const ripupRounds = Math.max(0, Math.round(this.planOptions.ripupRounds ?? 3));
		const ripupPhaseStart = Date.now();
		// 停滞保护：连续一段时间没有「新布通网络」就提前结束撕毁重布，把时间
		// 交给网格抢救/尾部兜底。大板上撕毁重布会反复在同样的失败网/部分网上
		// 空转（case12 实测 120s 预算下耗尽整个主阶段而布通数不变）；30 分钟
		// 预算时更是能空转 20 分钟。阈值随预算缩放，最多 90s。
		const stagnationMs = Number.isFinite(mainDeadline)
			? Math.min(60_000, Math.max(20_000, budgetMs * 0.22))
			: 45_000;
		// __RB_STAG_MS__：实验旋钮。密板收尾期失败动作 2~5s/个，27s 窗口只够
		// 6~10 次尝试就放弃整轮 —— 放宽让评分撕毁/借道多试几轮。
		const stagOverride = Number((globalThis as any).__RB_STAG_MS__);
		const stagMs = Number.isFinite(stagOverride) && stagOverride > 0 ? stagOverride : stagnationMs;
		let lastRoutedCount = this.routedOrder.length;
		let lastNewNetAt = Date.now();
		// 入口先按 name 去重（保持首次出现顺序），避免重复网在第 1 轮被多次重试
		{
			const seen0 = new Set<string>();
			const uniq0 = pendingNets.filter(n => !seen0.has(n.name) && (seen0.add(n.name), true));
			pendingNets.length = 0;
			pendingNets.push(...uniq0);
		}
		for (let pass = 0; pass < ripupRounds && pendingNets.length; pass++) {
			if (this.checkCancelled()) break;
			// 不限时预算：撕毁重布总计封顶 30 分钟，避免整轮被无望网拖成小时级
			if (!Number.isFinite(mainDeadline) && Date.now() - ripupPhaseStart > 30 * 60_000) {
				this.log('撕毁重布累计超过 30 分钟，提前结束（剩余网转交成组重布/兜底）', 'warn');
				break;
			}
			// ── 无进展保护 ──
			// 不限时预算下，无望网会被一轮轮反复重试（实测 F407 156 网跑 9.8 小时
			// 只多布通个位数）。每轮记录「布通数 + 有部分走线的网数」，整轮零增长
			// 就直接收手，把时间让给后面的成组重布/兜底阶段。
			const roundStart = Date.now();
			const routedBefore = this.routedOrder.length;
			const partialBefore = new Set(pendingNets.filter(n => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0).map(n => n.name)).size;
			// 单轮时长上限（不限时预算时生效）：8 分钟。5 轮 × 8 分钟封顶 40 分钟，
			// 避免整个布线被无望网拖成小时级。
			const roundCapMs = Number.isFinite(mainDeadline) ? Infinity : 8 * 60_000;
			// 快者先走：剩余未完成边少的网排前 —— 易网在每轮头部快速收割布通，
			// 难网（往往要靠成组重布/兜底）只消耗尾部预算，避免预算耗尽时
			// 一批「其实一布就通」的网还压在队尾没轮到
			pendingNets.sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b));
			if (Date.now() > mainDeadline) {
				this.log('规划时间预算用尽，停止撕毁重布', 'warn');
				break;
			}
			const next: typeof pendingNets = [];
			for (let pi = 0; pi < pendingNets.length; pi++) {
				if (roundCapMs !== Infinity && Date.now() - roundStart > roundCapMs) {
					this.log(`第 ${pass + 1} 轮超过 ${Math.round(roundCapMs / 60000)} 分钟上限，剩余 ${pendingNets.length - pi} 个网留待后续阶段`, 'warn');
					for (let k = pi; k < pendingNets.length; k++) next.push(pendingNets[k]);
					break;
				}
				const net = pendingNets[pi];
				if (this.checkCancelled()) break;
				// 前一轮动作里已布通（含底层兜底救回）的网络不再重试
				if (this.routedOrder.includes(net.name)) continue;
				if (this.routedOrder.length > lastRoutedCount) {
					lastRoutedCount = this.routedOrder.length;
					lastNewNetAt = Date.now();   // 有新布通就重置停滞计时
				}
				if (Date.now() - lastNewNetAt > stagMs) {
					this.log(`连续 ${Math.round(stagMs / 1000)}s 没有新布通网络，提前结束撕毁重布（剩余 ${pendingNets.length - pi} 个网转交网格抢救/兜底）`, 'warn');
					for (let k = pi; k < pendingNets.length; k++) next.push(pendingNets[k]);
					break;
				}
				// 预算见底就停：单网撕毁重布 = 1+2N 次寻路，分钟级；只在轮头检查
				// 会让一轮内部顶穿预算几十分钟（实测某板超预算 55 分钟）
				if (Date.now() > mainDeadline) {
					this.log('规划时间预算用尽，剩余网络不再重试', 'warn');
					for (let k = pi; k < pendingNets.length; k++) next.push(pendingNets[k]);
					break;
				}
				const ends = [net.pads[0], net.pads[net.pads.length - 1]];
				// ── 撕毁对象选择 ──
				// ① 首选「独走最优路径」挡路者：本网忽略其它网走线时的最短路
				//    （soloRoute 只避静态障碍+焊盘）上压着的已布/残段网，才是
				//    真正的最小阻挡集 —— 扇出/封口评分都在猜，这里直接看路。
				//    按重布代价升序（焊盘少的好重排）取前 K。
				// ② 没有独走路径（几何被焊盘挡死）才退回评分制（封口+2/扇出+3/
				//    走廊+1）—— 那时挡路者不在独走路径上，只能按邻近度猜。
				// 单网实测 case12 全部 40 个失败网 <3s 可解（solo-scan），差的全
				// 是占用 —— 撕对对象比多撕更重要。
				let rip: string[] = [];
				if ((globalThis as any).__RB_SOLO_RIP__ && net.pads.length <= 6) {
					const solo = await this.soloRoute(net);
					if (solo && solo.prims.length) {
						const hits = new Map<string, number>();
						for (const p of solo.prims) {
							const layer = (p as RenderedPrim).layer;
							const pts = this.primPoints([{ ...p, layer } as unknown as RenderedPrim], 6);
							for (const o of this.dynamicObstacles) {
								if (o.soft || !o.net || o.net === net.name) continue;
								const g = o.group ?? '';
								if (!g.startsWith('trk:') && !g.startsWith('via:')) continue;
								if (!this.netRendered.has(o.net)) continue;
								if (o.layer !== undefined && layer !== undefined && o.layer !== layer) continue;
								for (const pt of pts) {
									if (Math.hypot(o.x - pt.x, o.y - pt.y) < o.r) {
										hits.set(o.net, (hits.get(o.net) ?? 0) + 1);
										break;
									}
								}
							}
						}
						rip = [...hits.entries()]
							.map(([n, h]) => ({ n, h, pads: networks.find(x => x.name === n)?.pads.length ?? 99 }))
							.sort((a, b) => (a.pads - b.pads) || (b.h - a.h) || (a.n < b.n ? -1 : 1))
							.slice(0, Number((globalThis as any).__RB_RIP_TOP__) || 3)
							.map(e => e.n);
					}
				}
				if (!rip.length) {
				// 挡路网评分制（旧逻辑取「最近布的 3 个端点封口网」纯属运气）：
				//   端点封口 +2 / 焊盘排扇出带 +3 / MST 走廊 +1，取最高分前 3。
				// 只统计「可移动」障碍（trk:/via:）——焊盘是静态的，撕了网它家的
				// 焊盘还在，白撕一场。部分走线网（未布通但有残段）同样参选：
				// case12 实测 SD_CLK 的扇出带被邻排 SD_CMD/SD_DATA0 的部分走线
				// 占 24%、DVP_D3_1 被 AUDIO_I2S_MCLK 100% 横穿 —— 全是残段阻挡。
				const corridor = this.drc.trackToTrackMil + this.maxW() + 20;
				const fanHw = this.maxW() / 2;
				const fans: Array<{ ax: number; ay: number; bx: number; by: number }> = [];
				for (const e of ends) {
					const row = this.rowInfo.get(e.id);
					if (!row) continue;
					const L = row.gap * 1.5 + 40 + (e.bodyRadius || e.radius);
					const nx = -row.dy, ny = row.dx;
					fans.push({ ax: e.x, ay: e.y, bx: e.x + nx * L, by: e.y + ny * L });
					fans.push({ ax: e.x, ay: e.y, bx: e.x - nx * L, by: e.y - ny * L });
				}
				const mst = this.computeMST(net.pads);
				const score = new Map<string, number>();
				for (const o of this.dynamicObstacles) {
					if (o.soft || !o.net || o.net === net.name) continue;
					const g = o.group ?? '';
					if (!g.startsWith('trk:') && !g.startsWith('via:')) continue;
					if (!this.netRendered.has(o.net)) continue;   // 已被更早动作清掉的残留
					let w = 0;
					if (ends.some(e => Math.hypot(o.x - e.x, o.y - e.y) < o.r + 70)) w += 2;
					for (const f of fans) {
						if (pointSegDist(o.x, o.y, f.ax, f.ay, f.bx, f.by) < o.r + fanHw) { w += 3; break; }
					}
					for (const [ia, ib] of mst) {
						const pa = net.pads[ia], pb = net.pads[ib];
						if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) { w += 1; break; }
					}
					if (w > 0) score.set(o.net, w);
				}
				const scored = [...score.entries()].sort((a, b) => b[1] - a[1] || (a[0] < b[0] ? -1 : 1))
					.slice(0, Number((globalThis as any).__RB_RIP_TOP__) || 3)
					.map(([n]) => n);
				rip = scored;
				}
				if (!rip.length) {
					// 快扫遗留：未被封口的网补一次完整链尝试（快扫只试直连，
					// 这些网还没享受过边界候选退避/换层链）；仍失败才顺延
					const rok = await this.routeNetEdges(net, 'full', this.netSoft(softMain));
					if (rok) continue;
					// hoist：端点附近没抓到封口，但 MST 走廊上可能压着别的网。
					// 把「堵在走廊上的网」挪到本网之后（先布本网再补它），
					// 这是拥塞板提高连通率的关键手段；失败自动回滚不净损失。
					if (this.hoistAttempts < (Number((globalThis as any).__RB_HOIST_MAX__) || 16) && Date.now() < mainDeadline - 15_000) {
						this.hoistAttempts++;
						if (await this.tryHoistReroute(net, networks)) continue;
					}
					next.push(net);
					continue;
				}
				// 借道优先：只拆挡路网走廊上的一段、断口原地重连。比整网撕毁
				// 便宜一个量级（整网重排经常无处可去 → 整场回滚）；失败再整撕。
				if ((globalThis as any).__RB_BYPASS__ && Date.now() < mainDeadline - 10_000) {
					let bypassed = false;
					for (const b of rip.slice(0, 4)) {
						if (await this.tryBypassReroute(net, b, networks)) { bypassed = true; break; }
					}
					if (bypassed) continue;
				}
				this.log(`第 ${pass + 1} 轮：网络 ${net.name} 撕毁 ${rip.join(', ')} 重试`, 'warn');
				// 快照被撕网络的原走线：本动作绝不净损失已布网络——
				// 任一被撕网重布失败即整体回滚到动作前的已知好状态
				//（被撕网的新走线可能与回滚网冲突，必须一并撤销）。
				const savedOrder = [...this.routedOrder];
				const saved = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>();
				for (const n of rip) {
					saved.set(n, {
						prims: [...(this.netRendered.get(n) ?? [])],
						vias: this.plannedVias.filter(v => v.net === n),
						// 部分走线网也在撕毁之列：按快照恢复已完成的边集合，
						// 不能 markAllEdgesDone（会把残段误标成整网布通）
						doneEdges: new Set(this.routedEdges.get(n) ?? []),
					});
				}
				for (const n of rip) this.ripupNet(n);
				// 失败网自身可能有部分走线（保留有效走线）：重布会在其上继续补线，
				// 回滚时按此快照恢复，避免连原有铜皮一起丢掉
				const savedPending = {
					prims: [...(this.netRendered.get(net.name) ?? [])],
					vias: this.plannedVias.filter(v => v.net === net.name),
					doneEdges: new Set(this.routedEdges.get(net.name) ?? []),
				};
				const ok = await this.routeNetEdges(net, 'full', this.netSoft(softMain));
				let sealFailed = false;
				for (let i = rip.length - 1; i >= 0; i--) {
					const ripped = networks.find(nn => nn.name === rip[i])!;
					const rok = await this.routeNetEdges(ripped, 'full', this.netSoft(softMain));
					if (!rok) { next.push(ripped); sealFailed = true; }
				}
				if (sealFailed) {
					// 有被撕网重布失败：两焊盘墙先试底层兜底（失败网的新走线往往已
					// 封死它原来的顶层通道）；「完整布通网」全部救回才接受，否则回滚。
					// 例外：**动作前就是部分走线网**的救不回不触发回滚 —— 它本来
					// 就是失败网，残段让位给目标网换整组推进，自身转交后续轮次在
					// 新格局里重试（case12 密排板的关键解锁：SD/DVP 排的邻网残段
					// 救回率低，一刀切回滚让撕毁动作整场白做）。
					// F407 的教训不受影响：那里误判的是「完整网被拆成半成品算救回」，
					// 这里仍然只有 routedOrder 里真正布通（重布或两焊盘兜底）才算。
					let unrecoverable = false;
					for (let i = rip.length - 1; i >= 0; i--) {
						const n = rip[i];
						// 「残留部分走线」不算救回：完整布通的网络被拆成半成品就是净损失
						//（实测 F407 隔离板四个 3-pad 墙全以 1/2 残留被误判「已救回」而接受，
						// 布通率 8 → 7）。只有 routedOrder 里真正布通（重布或两焊盘兜底）才算。
						if (this.routedOrder.includes(n)) continue;
						// 动作前就是部分走线网：不算「不可恢复」，接受本次推进
						if (!savedOrder.includes(n)) continue;
						// 恢复兜底同样受 softMain 约束：超时按「不可恢复」走整体回滚
						if (Date.now() > softMain) { unrecoverable = true; break; }
						const wn = networks.find(nn => nn.name === n)!;
						if (wn.pads.length === 2 && await this.tryViaFallback(wn)) continue;
						unrecoverable = true;
					}
					if (!unrecoverable) {
						if (!ok) next.push(net);
						continue;
					}
				} else {
					if (!ok) next.push(net);
					continue;
				}
				// 整体回滚：pending 也没布通、且有被撕网重布失败 → 恢复整组原走线
				this.ripupNetInternal(net.name, true);
				if (savedPending.prims.length) {
					this.netRendered.set(net.name, [...savedPending.prims]);
					this.addRenderedToObstacles(mergePrims(savedPending.prims));
				}
				this.routedEdges.set(net.name, new Set(savedPending.doneEdges));
				this.plannedVias = this.plannedVias.filter(v => v.net !== net.name).concat(savedPending.vias);
				for (const n of rip) this.ripupNetInternal(n, true);
				for (const n of rip) {
					const sv = saved.get(n)!;
					if (sv.prims.length) {
						this.netRendered.set(n, [...sv.prims]);
						this.addRenderedToObstacles(mergePrims(sv.prims));
					}
					this.plannedVias = this.plannedVias.filter(v => v.net !== n).concat(sv.vias);
					this.routedEdges.set(n, new Set(sv.doneEdges));
					const idx = savedOrder.indexOf(n);
					if (idx >= 0) this.routedOrder.splice(Math.min(idx, this.routedOrder.length), 0, n);
				}
				for (const v of this.plannedVias) {
					if (!rip.includes(v.net) && v.net !== net.name) continue;
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle',
						x: v.x, y: v.y, r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
					});
				}
				for (const n of rip) {
					const sv = saved.get(n)!;
					const nn = networks.find(x => x.name === n);
					this.callbacks.onNetUpdate?.(
						n, mergePrims(sv.prims), sv.vias, sv.prims.length > 0,
						nn ? this.padProgress(nn) : undefined,
					);
				}
				this.callbacks.onNetUpdate?.(
					net.name, mergePrims(savedPending.prims), savedPending.vias, savedPending.prims.length > 0,
					this.padProgress(net),
				);
				next.push(net);
			}
			// next 里同一个网可能被多处 push（撕毁回滚、封堵失败、轮末丢弃等），
			// 还可能包含已布通的网：重复会让同一网在下一轮被反复撕/重试，并使
			// 「部分走线网」计数虚高、令下面的无进展检查永远不触发。按 name 去重
			// （保持首次出现顺序）并剔除已布通网。
			pendingNets.length = 0;
			{
				const seenNext = new Set<string>();
				for (const n of next) {
					if (seenNext.has(n.name) || this.routedOrder.includes(n.name)) continue;
					seenNext.add(n.name);
					pendingNets.push(n);
				}
			}
			// 轮末终检：回滚恢复的过孔可能已落在「这一轮新增铜皮」的近旁。
			// 早拆早救 —— 拆掉违规过孔后整网清空、立刻放回 pending，下一轮
			// 以新格局从零重布。若拖到全流程末尾才拆，只能降级成部分布通
			//（实测 F407 末尾一次性拆 9 个网，尾部只剩十几秒，一个都救不回）。
			// 幂等且便宜（过孔数 × 焊盘数），每轮跑一次不心疼。
			this.repairViaClearance();
			for (const nm of this.droppedNets) {
				if (this.routedOrder.includes(nm)) continue;
				const dn = networks.find(n => n.name === nm);
				if (dn && !pendingNets.some(p => p.name === nm)) pendingNets.push(dn);
			}
			this.droppedNets.clear();
			// 轮末进展检查：布通数与「有部分走线」的网数都没涨 → 后续轮次
			// 大概率也是空转，直接结束撕毁重布（失败网交给成组重布/兜底）
			const routedAfter = this.routedOrder.length;
			const partialAfter = pendingNets.filter(n => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0).length;
			this.log(`第 ${pass + 1} 轮结束：布通 ${routedBefore} → ${routedAfter}，部分走线网 ${partialBefore} → ${partialAfter}（${Math.round((Date.now() - roundStart) / 1000)}s）`, 'info');
			this.progress(this.routedPct(networks), `撕毁重布第 ${pass + 1} 轮：已布通 ${routedAfter}/${networks.length}`);
			if (routedAfter === routedBefore && partialAfter <= partialBefore) {
				this.log('本轮无任何进展，提前结束撕毁重布（剩余网转交成组重布/过孔兜底）', 'warn');
				break;
			}
		}

		__phase('撕毁重布轮');
		// 最终成组重布：以失败网的「焊盘中心连线」为走廊，撕掉走廊上其它网络的
		// 走线/过孔（端点附近探测抓不到中段阻挡 —— 例如扇出排里外层网络的斜线
		// 正好切过内层网络的必经通道），失败网按内向优先重布，再重布被拆网
		// （它们会自然向外嵌套，恢复平面序）。
		// 成组重布只在主预算内入场：动作内部受 softMain 约束，被拆网恢复
		// 也一样 —— 超时即回滚，给网格抢救/优化/冲突消除留燃料
		if (pendingNets.length && Date.now() <= mainDeadline && !!(globalThis as any).__RB_GROUP_REROUTE__) {
			const sealsAll = new Set<string>();
			const corridor = this.drc.trackToTrackMil + this.maxW() + 30;
			for (const net of pendingNets) {
				for (const [ia, ib] of this.computeMST(net.pads)) {
					const pa = net.pads[ia], pb = net.pads[ib];
					for (const o of this.dynamicObstacles) {
						if (o.soft) continue;
						if (!o.net || o.net === net.name) continue;
						if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) {
							sealsAll.add(o.net);
						}
					}
				}
			}
			for (const n of [...sealsAll]) if (pendingNets.some(pn => pn.name === n)) sealsAll.delete(n);
			const rip = this.routedOrder.filter(n => sealsAll.has(n)).slice(0, 8);
			if (rip.length) {
				this.log(`成组重布：拆除 ${rip.join(', ')}`, 'warn');
				// 快照整组：任一被拆网重布失败即整体回滚（不净损失已布网络）。
				// 被拆网的原走线与失败网的新走线可能重叠，无法只回滚一部分。
				const savedOrder = [...this.routedOrder];
				const saved = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[] }>();
				for (const n of rip) {
					saved.set(n, {
						prims: [...(this.netRendered.get(n) ?? [])],
						vias: this.plannedVias.filter(v => v.net === n),
					});
				}
				for (const n of rip) this.ripupNet(n);
				const ordered = [...pendingNets].sort((na, nb) => {
					const xa = Math.max(...na.pads.map(p => p.x));
					const xb = Math.max(...nb.pads.map(p => p.x));
					return xa - xb;   // 内向优先：内侧网络先占天然走廊，外侧网络向外嵌套
				});
				// 失败网多为部分走线状态（保留有效走线）：整体回滚时按此快照恢复，
				// 否则它们本次的新走线连同原有部分走线会被一起清空
				const savedPending = new Map<string, { prims: RenderedPrim[]; vias: PlannedVia[]; doneEdges: Set<string> }>();
				for (const net of ordered) {
					savedPending.set(net.name, {
						prims: [...(this.netRendered.get(net.name) ?? [])],
						vias: this.plannedVias.filter(v => v.net === net.name),
						doneEdges: new Set(this.routedEdges.get(net.name) ?? []),
					});
				}
				for (const net of ordered) {
					if (!(await this.routeNetEdges(net, 'full', this.netSoft(softMain)))) this.log(`成组重布：${net.name} 仍失败`, 'error');
				}
				const failedWalls: string[] = [];
				for (const n of rip) {
					const ripped = networks.find(nn => nn.name === n)!;
					if (!(await this.routeNetEdges(ripped, 'full', this.netSoft(softMain)))) { this.log(`成组重布：重布 ${n} 失败`, 'error'); failedWalls.push(n); }
				}
				// 被拆网重布失败：两焊盘墙先试底层兜底（失败网的新走廊通常已封死
				// 它原来的顶层通道）；全部救回就接受当前局面（失败网保持布通），
				// 否则整体回滚 —— 恢复被拆网原走线，失败网恢复到动作前的部分状态
				// 「残留部分走线」不算救回：完整网被拆成半成品就是净损失，
				// 只有 routedOrder 里真正布通（重布或两焊盘兜底）才接受新布局
				let unrecoverable = false;
				for (const n of failedWalls) {
					if (this.routedOrder.includes(n)) continue;
					// 恢复（两焊盘底层兜底）也要守 softMain：超时就整体回滚，
					// 否则无预算检查的兜底链会把尾部阶段挤成 0s（实测 case12 烧 13s+）
					if (Date.now() > softMain) { unrecoverable = true; break; }
					const wn = networks.find(nn => nn.name === n)!;
					if (wn.pads.length === 2 && await this.tryViaFallback(wn)) continue;
					unrecoverable = true;
				}
				if (failedWalls.length && !unrecoverable) {
					this.log(`成组重布：被拆网经底层兜底全部救回，接受新布局（${failedWalls.join(', ')}）`, 'success');
				}
				if (unrecoverable) {
					// 整体回滚：恢复被拆网原走线；失败网恢复到本动作前的部分状态
					//（只清本次新增的图形会留下与新走线重叠的残缺画面，整网撕掉再按快照恢复）
					for (const net of ordered) this.ripupNetInternal(net.name, true);
					for (const n of rip) this.ripupNetInternal(n, true);
					for (const n of rip) {
						const sv = saved.get(n)!;
						if (sv.prims.length) {
							this.netRendered.set(n, [...sv.prims]);
							this.addRenderedToObstacles(mergePrims(sv.prims));
						}
						this.plannedVias = this.plannedVias.filter(v => v.net !== n).concat(sv.vias);
						const nn = networks.find(x => x.name === n);
						if (nn) this.markAllEdgesDone(nn);
					}
					for (const net of ordered) {
						const sp = savedPending.get(net.name)!;
						if (sp.prims.length) {
							this.netRendered.set(net.name, [...sp.prims]);
							this.addRenderedToObstacles(mergePrims(sp.prims));
						}
						this.routedEdges.set(net.name, new Set(sp.doneEdges));
						this.plannedVias = this.plannedVias.filter(v => v.net !== net.name).concat(sp.vias);
					}
					for (const v of this.plannedVias) {
						if (!rip.includes(v.net) && !savedPending.has(v.net)) continue;
						this.dynamicObstacles.push({
							id: `via${this.obstacleIdCounter++}`, kind: 'circle',
							x: v.x, y: v.y, r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
							net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
						});
					}
					this.routedOrder = savedOrder;
					for (const n of rip) {
						const sv = saved.get(n)!;
						const nn = networks.find(x => x.name === n);
						this.callbacks.onNetUpdate?.(
							n, mergePrims(sv.prims), sv.vias, sv.prims.length > 0,
							nn ? this.padProgress(nn) : undefined,
						);
					}
					for (const net of ordered) {
						const sp = savedPending.get(net.name)!;
						this.callbacks.onNetUpdate?.(
							net.name, mergePrims(sp.prims), sp.vias, sp.prims.length > 0,
							this.padProgress(net),
						);
					}
				}
				pendingNets.length = 0;
			}
		}

		__phase('成组重布');
		// 网格抢救：对仍有缺失边的网络，逐边用网格 A* 再试一次（一次性）。
		// 连通率优先于走线形态：排在最终优化/冲突消除之前（此前排在
		// optimizeRoutes 之后，预算紧张时最先被牺牲 —— 与注释本意相悖）。
		if (!this.checkCancelled() && Date.now() <= deadline) {
			// 链内兜底可能已把网格池烧掉大半：抢救阶段保底 40% 池（≤120s）
			this.gridBudgetMs = Math.max(this.gridBudgetMs, Math.min(this.gridBudgetTotal * 0.4, 120_000));
			await this.gridRescuePhase(networks);
		}

		__phase('网格抢救');
		// 全局协商网格收尾：剩余失败网（及其挡路网）在整板网格上同时协商求解，
		// 见 negotiatedGridPhase。到 100% 时下面的拥挤协商自动跳过。
		// __RB_NO_NGRID__=1 关闭（A/B）。
		if (!(globalThis as any).__RB_NO_NGRID__ && !this.checkCancelled() &&
			networks.some(n => n.pads.length >= 2 && !this.routedOrder.includes(n.name))) {
			await this.negotiatedGridPhase(networks, this.netSoft(softMain));
			__phase('全局协商网格收尾');
		}
		// 拥挤协商终局：顺序撕毁饱和后的全局收敛手段（见 negotiatePhase 注释）。
		// 默认开启（__RB_NO_NEG__=1 关）。截止留 30s 给终检/尾部抢救/拉紧收尾
		// —— 协商赚到的网还要过终检微移/拆除，贴太紧会在尾部被拆回去。
		if (!(globalThis as any).__RB_NO_NEG__ && !this.checkCancelled() &&
			networks.some(n => !this.routedOrder.includes(n.name))) {
			const pfOn = !!(globalThis as any).__RB_PF__;
			const pfReserve = pfOn ? (Number((globalThis as any).__RB_PF_RESERVE__) || 75_000) : 30_000;
			const negDeadline = Number.isFinite(deadline)
				? deadline - pfReserve
				: Date.now() + 10 * 60_000;
			if (Date.now() < negDeadline) await this.negotiatePhase(networks, negDeadline);
			__phase('拥挤协商');
		}
		// PathFinder 终局（__RB_PF__=1）：失败网软提交意向路径（跨网重叠在
		// 阶段内合法存在，历史罚分跨迭代逼惯犯让位），阶段末统一清判转正/
		// 重布/拆除。与协商「每动作全或无」接受互补 —— 重叠不再要求一次让
		// 6 个网同时挪窝。清判在终检/尾部之前完成（重叠态不过终检口径）。
		if ((globalThis as any).__RB_PF__ && !this.checkCancelled() &&
			networks.some(n => !this.routedOrder.includes(n.name)) && Date.now() < deadline - 25_000) {
			this.pfTentative.clear();
			if ((globalThis as any).__RB_PF_ZONE__) {
				await this.pfZonePhase(networks, deadline - 25_000);
			} else {
				await this.pathfinderPhase(networks, deadline - 25_000);
			}
			__phase('PathFinder');
		}
		// 实验：主连通阶段被限流后，把一部分尾部时间明确分配给最终优化
		// （重布已布网络，只有更短且不新增过孔才采纳）。否则 optDeadline
		// 已经过去，优化永远 0s —— 用户反馈的「异常绕线」正是缺少这一轮。
		if ((globalThis as any).__RB_OPT_TAIL__ && this.planOptions.optimize === true) {
			this.optDeadline = Math.min(deadline - 8_000, Date.now() + budgetMs * 0.15);
		}
		// 最后优化阶段：对已布网络重新求一次「中心到中心」最短路径，
		// 成功且更短才替换，失败保留首轮连通走线。
		// 最终优化分两次（这里 + 尾部余量）：全量预算下两次都跑会重复整网重布；
		// 2026-12-27 实测 diptrace 上只保留尾部一次（在冲突消除/抢救之后）更快
		// 且总长更短（128546 vs 129604mil）。预算吃紧时仍可设 __RB_OPT_FIRST__=1
		// 或 __RB_OPT_TAIL__=false 改口径。
		const deferOptimize = (globalThis as any).__RB_OPT_TAIL__ !== false && !(globalThis as any).__RB_OPT_FIRST__;
		if (this.planOptions.optimize === true && this.routedOrder.length > 0 &&
			!deferOptimize &&
			!this.checkCancelled() && Date.now() <= deadline) {
			await this.optimizeRoutes(networks);
		}

		__phase('最终优化');
		// 冲突消除：被别的网络挡住而绕远的网络，重新安置到更短的通道
		if (!(globalThis as any).__RB_NO_CONTENTION__ && !this.checkCancelled() && Date.now() <= this.optDeadline) {
			await this.resolveContention(networks);
		}

		__phase('冲突消除');
		// 尾部抢救循环：实测 case9 E2E 在预算还剩 500s 时引擎就没活干了——
		// 抢救只跑一轮，终检拆孔清空的网（LCD5）再也得不到第二次机会。把
		// 「终检 → 清空网补救 → 部分网逐边重试 → 失败网驱逐/兜底」打包成一轮，
		// 只要本轮有新布通就再来一轮（≤4 轮或预算耗尽为止）。
		const rescueRound = async (): Promise<number> => {
			// 终检提前：回滚快照恢复的过孔可能落在「世界已变化」的位置（别的网后来
			// 布了线），越晚发现代价越大 —— 末尾一次性拆除会让整网降级为部分布通且
			// 没有时间补救（实测 F407 18 个过孔 → 9 个网丢失）。
			this.repairViaClearance();
			// 被终检清空的网络优先补救：它们此前已经布通，只是过孔落在回滚后的世界里，
			// 用当前定型的障碍格局重求一次，成功率远高于普通失败网。放在最前面，
			// 避免尾部预算被「部分布通网逐边重试」先吃掉。
			for (const nm of [...this.droppedNets]) {
				if (this.checkCancelled() || Date.now() > this.planDeadline - 2_000) break;
				const dn = networks.find(n => n.name === nm);
				if (!dn || this.routedOrder.includes(nm)) continue;
				if (!(await this.tryViaFallback(dn))) await this.routeNetEdges(dn);
				this.sanitizeNet(nm);
			}
			this.droppedNets.clear();
			// 过孔换层兜底：单层容量不足时，失败网络走底层，两端用逃逸段+过孔连接
			this.tailWide = true;
			if (this.planOptions.allowViaFallback !== false && !this.checkCancelled() && Date.now() <= deadline) {
				// 部分布通网络先做最后一轮逐边重试：回滚机制保证其有效走线完好，
				// 障碍格局定型后未完成的边可能直接布通（routeNetEdges 跳过已完成边，不会重复叠线）
				const partialNets = networks.filter(n =>
					!this.routedOrder.includes(n.name) &&
					(this.netRendered.get(n.name) ?? []).length > 0);
				for (const net of partialNets) {
					if (this.checkCancelled()) break;
					if (Date.now() > this.planDeadline) break;
					// 留 8s 尾窗给「终检拆孔后的补救」，否则最后放下的违规过孔
					// 会在轮末复验里把整网清掉且再没有时间救回（实测 LCD0）。
					await this.routeNetEdges(net, 'full', Math.min(this.planDeadline - 8_000, this.netSoft(softMain)));
				}
				const stillFailed = networks.filter(n =>
					!this.routedOrder.includes(n.name) &&
					// 已部分布通的网络已保留有效走线，逐边重试时已包含过孔候选；
					// 再跑「首尾焊盘」兜底会在已有铜皮上重复叠线。
					(this.netRendered.get(n.name) ?? []).length === 0);
				for (const net of stillFailed) {
					if (this.checkCancelled()) break;
					// 每网兜底都含多次路由器求解，逐网检查预算防止收尾顶穿；
					// 同样留 8s 给轮末拆孔补救。
					if (Date.now() > this.planDeadline - 8_000) break;
					// 先试过孔槽位驱逐（落点被单一网络的过孔独占封死时拆网重排），
					// 没有可驱逐对象再走普通过孔兜底
					if (!(await this.tryViaSlotEviction(net, networks))) {
						await this.tryViaFallback(net);
					}
					this.sanitizeNet(net.name);
				}
			}
			this.tailWide = false;
			// 轮末复验：本轮新放下的过孔要立即按最终世界复核，违规的在这里
			// 拆掉并把清空的网并入 droppedNets —— 下一轮开头会优先补救。
			// 若只在全部轮次结束后复验，最后一次的违规过孔会让整网净损失
			//（实测 120s 预算：尾部抢救到 47，最终复验掉回 45）。
			// 临近截止时用 final 口径：只拆孔、不清网，保留部分走线。
			this.repairViaClearance(this.planDeadline - Date.now() < 15_000);
			return this.routedOrder.length;
		};
		let prevRoutedNets = -1;
		for (let rr = 0; rr < 4; rr++) {
			const rrT0 = Date.now();
			const routedNow = await rescueRound();
			this.log(`尾部抢救第 ${rr + 1} 轮：布通 ${routedNow}/${networks.length}（${Date.now() - rrT0}ms）`, 'info');
			if (routedNow <= prevRoutedNets) break;   // 本轮没有新布通 → 停止
			prevRoutedNets = routedNow;
			if (this.checkCancelled() || Date.now() > this.planDeadline - 10_000) break;
		}

		// 尾窗补救：轮末终检拆掉的违规过孔可能让整网断开（LCD0 类）。
		// 预留的 8s 尾窗里，用「当前定型世界」最后重试一次；失败则恢复
		// 拆孔前的部分走线（不能让终检把已画的线也吞掉）。
		if (this.droppedNets.size && !this.checkCancelled() && Date.now() < this.planDeadline - 2_000) {
			for (const nm of [...this.droppedNets]) {
				if (Date.now() > this.planDeadline - 1_000) break;
				const dn = networks.find(n => n.name === nm);
				if (!dn || this.routedOrder.includes(nm)) continue;
				const saved = {
					prims: [...(this.netRendered.get(nm) ?? [])],
					vias: this.plannedVias.filter(v => v.net === nm),
				};
				this.ripupNetInternal(nm, true);
				let ok = await this.tryViaFallback(dn);
				if (!ok) ok = await this.routeNetEdges(dn, 'full', this.planDeadline);
				this.sanitizeNet(nm);
				if (!ok && !this.routedOrder.includes(nm) && saved.prims.length) {
					this.ripupNetInternal(nm, true);
					this.netRendered.set(nm, saved.prims);
					this.addRenderedToObstacles(mergePrims(saved.prims));
					this.plannedVias = this.plannedVias.filter(v => v.net !== nm).concat(saved.vias);
					this.markAllEdgesDone(dn);
					this.callbacks.onNetUpdate?.(
						nm, mergePrims(saved.prims), saved.vias, true, this.padProgress(dn),
					);
				}
			}
			this.droppedNets.clear();
		}

		// 尾轮已收敛但预算还有余量时，用剩余时间做形态优化（逐网重布，
		// 更短且不新增过孔才采纳）。放在尾轮之后是关键：尾轮之前的优化
		// 会挤占连通率所需时间（实测 120s: 51 vs 52）。
		if ((globalThis as any).__RB_OPT_TAIL__ !== false && this.planOptions.optimize === true &&
			!this.checkCancelled() && Date.now() < this.planDeadline - 15_000) {
			const remain = this.planDeadline - Date.now();
			this.optDeadline = Math.min(this.planDeadline - 5_000, Date.now() + remain * 0.5);
			this.log(`尾部余量 ${Math.round(remain / 1000)}s → 形态优化`, 'info');
			await this.optimizeRoutes(networks);
		}

		if ((globalThis as any).__RB_AUDIT_FINAL__) {
			(globalThis as any).__RB_FINAL_STATE__ = {
				vias: this.plannedVias.map((v: PlannedVia) => ({ net: v.net, x: +v.x.toFixed(2), y: +v.y.toFixed(2), dia: v.dia })),
				v5v: (this.netRendered.get('+5V') ?? []).map((p: RenderedPrim) => p.kind === 'line' ? [p.layer, +p.x1!.toFixed(1), +p.y1!.toFixed(1), +p.x2!.toFixed(1), +p.y2!.toFixed(1)] : [p.layer, 'arc']),
				netCount: this.netRendered.size,
			};
		}

		// 终局过孔净距修复：回滚恢复可能把旧图元放回已变化的世界（绕过放置
		// 校验），最后统一复验并拆除违规过孔（详见 repairViaClearance 注释）。
		// final=true：此时已没有重布阶段，拆除后不连通也保留剩余部分走线。
		this.repairViaClearance(true);

		if (this.edgeCacheStats.hit || this.edgeCacheStats.stale) {
			this.log(`单边复用缓存：命中 ${this.edgeCacheStats.hit} 次，失效 ${this.edgeCacheStats.stale} 次`, 'info');
		}

		// 收尾剪枝：删掉不接任何焊盘的悬空碎片（部分布通留下的孤岛）
		this.pruneDanglingFragments();

		// 橡皮筋拉紧：同层链上隔点直连可行即删顶点（网格楼梯/拼接折弯拉直）
		{
			const tautened: string[] = [];
			for (const nm of [...this.netRendered.keys()]) {
				if (this.tautenNet(nm)) tautened.push(nm);
			}
			if (tautened.length) {
				this.log(`橡皮筋拉紧：${tautened.length} 个网络删顶点拉直`, 'info');
				for (const nm of tautened) {
					const ps = this.netRendered.get(nm) ?? [];
					this.callbacks.onNetUpdate?.(
						nm, mergePrims(ps), this.plannedVias.filter(v => v.net === nm),
						ps.length > 0, undefined,
					);
				}
			}
		}

		// 收尾形态整备：跨尝试接缝的圆角化（净距逐点复核，不产 DRC 违规）
		this.cosmeticPass();

		// **焊盘覆盖终审**：routedOrder 只看 routedEdges 集合，而几何改写类
		// pass（拉直/优化/回滚恢复）从不复查「每个 pad 是否仍被铜皮接到」。
		// 实测 P02 被 markAllEdgesDone 谎报 + 拉直丢锚点后，布通网在 EDA 里
		// 是 pad 悬空的（Connection Error）。谓词用**铜皮级连通**
		//（netCopperConnected）—— netIsConnected 的端点量化图会把圆角接缝
		// 的 ≤2mil 端点错位误判成断连（铜皮上完全导通），整批误杀合法网
		//（实测 57→36）。不连通的降级为失败（残段保留 = 失败网语义），
		// 宁可少报布通也不给画布留假布通。
		for (const nm of [...this.routedOrder]) {
			// 单焊盘网：MST 无边，「零几何布通」是正确语义，跳过终审
			//（实测 P12-P37/LCD7 这批单 pad 网被 ps.length===0 误降级 13 个）
			if (this.allPads.filter(p => p.net === nm).length <= 1) continue;
			const ps = this.netRendered.get(nm) ?? [];
			const vs = this.plannedVias.filter(v => v.net === nm);
			if (ps.length && this.netCopperConnected(nm, ps, vs)) continue;
			const i = this.routedOrder.indexOf(nm);
			if (i >= 0) this.routedOrder.splice(i, 1);
			this.routedEdges.delete(nm);
			if ((globalThis as any).__RB_AUDIT_COPPER__) {
				// 诊断：列出各焊盘的连通分量归属与最近图元距离
				const pads = this.allPads.filter(p => p.net === nm);
				const pdDesc = pads.slice(0, 6).map(pd => {
					let best = 1e9, bestWhat = '';
					for (const p of ps) {
						if (p.layer !== pd.layer && pd.layer !== 12) continue;
						if (p.kind === 'line') {
							const d = Math.min(
								Math.hypot(p.x1! - pd.x, p.y1! - pd.y),
								Math.hypot(p.x2! - pd.x, p.y2! - pd.y),
								pointSegDist(pd.x, pd.y, p.x1!, p.y1!, p.x2!, p.y2!));
							if (d < best) { best = d; bestWhat = `line@(${p.x1!.toFixed(0)},${p.y1!.toFixed(0)})`; }
						}
					}
					for (const v of vs) {
						const d = Math.hypot(v.x - pd.x, v.y - pd.y);
						if (d < best) { best = d; bestWhat = 'via'; }
					}
					return `${pd.id.slice(-4)}L${pd.layer}:最近=${best.toFixed(1)}mil(${bestWhat})body=${(pd.bodyRadius || pd.radius).toFixed(1)}`;
				});
				this.log(`[审计诊断] ${nm}: ${pdDesc.join(' | ')}`, 'warn');
			}
			this.log(`终审: ${nm} 焊盘覆盖不完整（几何与账目不符），降级为失败`, 'warn');
		}

		// 终局审计（诊断）：用与放置同口径的模型复算「过孔 ↔ 异网走线/过孔」
		// 间距，把绕过了放置校验的配对暴露出来（谁先谁后、哪个阶段引入）。
		if ((globalThis as any).__RB_AUDIT_FINAL__) {
			const viaR = this.maxVia().dia / 2;
			for (const v of this.plannedVias) {
				for (const [name, prims] of this.netRendered) {
					if (name === v.net) continue;
					for (const p of prims) {
						if (p.kind !== 'line') continue;
						const d = pointSegDist(v.x, v.y, p.x1!, p.y1!, p.x2!, p.y2!);
						const need = viaR + this.drc.trackToPadMil + this.maxW() / 2 + 1.2;
						if (d < need) {
							this.log(`[审计] 过孔 ${v.net}(${v.x.toFixed(0)},${v.y.toFixed(0)}) ↔ ${name} 走线 中心距 ${d.toFixed(2)} < ${need.toFixed(2)}`, 'warn');
						}
					}
				}
			}
		}

		const failed = networks.filter(n => !this.routedOrder.includes(n.name)).map(n => n.name);
		const partial = networks
			.filter(n => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0)
			.map(n => n.name);
		return {
			nets: networks
				.filter(n => (this.netRendered.get(n.name) ?? []).length > 0)
				.map(n => ({
					name: n.name,
					prims: mergePrims(this.netRendered.get(n.name) ?? []),
				})),
			vias: [...this.plannedVias],
			failed,
			partial,
			routedNets: [...this.routedOrder],
			logs: [...this.logs],
		};
	},

	cancel(this: PlanningEngine): void { this.cancelled = true; },

	checkCancelled(this: PlanningEngine): boolean {
		// cutoff = 本动作（单网/单边）的截止：超时按「取消」处理让求解器尽快退出，
		// 但不置 this.cancelled（整轮还没结束，下一个动作要继续）
		if (Date.now() > this.cutoff) return true;
		if (this.cancelled || this.callbacks.isCancelled?.()) {
			this.cancelled = true;
			return true;
		}
		return false;
	},

	log(this: PlanningEngine, message: string, level: string): void {
		this.logs.push({ level, message });
		this.callbacks.onLog?.(message, level);
	},

	progress(this: PlanningEngine, percentage: number, message: string): void {
		this.callbacks.onProgress?.(percentage, message);
	},

	/**
	 * 进度百分比口径：**已整网布通的网络数 / 总网络数**。
	 * 旧实现按「处理到第几个网」算（20 + index/total×55），处理完快扫后
	 * 无论布通多少都显示到 75%，用户看到画布上大量飞线却显示 88%。
	 */
	routedPct(this: PlanningEngine, networks: Array<{ name: string }>): number {
		const total = Math.max(1, networks.length);
		return Math.min(99, Math.floor((this.routedOrder.length / total) * 100));
	},

	isGroundNet(this: PlanningEngine, name: string): boolean {
		return isGroundNetName(name);
	},

	isPowerNet(this: PlanningEngine, name: string): boolean {
		return isPowerNetName(name);
	},

};

export function installPlanMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
