/**
 * planning-engine / route 方法（由 planning-engine.ts 按职责拆出，原型混入，行为不变）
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
		routeNetEdges(net: { name: string; pads: EnginePad[] }, mode?: 'full' | 'quick', softDeadline?: number): Promise<boolean>;
		routeNetEdgesInner(net: { name: string; pads: EnginePad[] }, mode?: 'full' | 'quick', softDeadline?: number): Promise<boolean>;
		altEndpointItems(net: { name: string; pads: EnginePad[] }, edges: Array<[number, number]>, done: Set<string>, edgeKey: (si: number, di: number) => string): Array<{ si: number; di: number; key: string; alt: boolean }>;
		gridRescuePhase(networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void>;
		primsStaticViolation(prims: RenderedPrim[], netName: string): string | null;
		negotiatedGridPhase(networks: Array<{ name: string; pads: EnginePad[] }>, softDeadline: number): Promise<void>;
		sanitizeNet(name: string): void;
		mazeSweepEdge(src: EnginePad, dst: EnginePad, netName: string): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null>;
	}
}

const methods = {
	/**
	 * 布网入口：把本动作的截止时间挂到 cutoff 上，求解器内部的
	 * checkCancelled() 才能及时退出（否则单条边里的十几个候选会连跑几分钟，
	 * 单网限时形同虚设 —— 实测 F407 30 分钟预算下一轮仍烧 1320s）。
	 */
	async routeNetEdges(this: PlanningEngine, net: { name: string; pads: EnginePad[] }, mode: 'full' | 'quick' = 'full', softDeadline?: number): Promise<boolean> {
		const prev = this.cutoff;
		this.cutoff = softDeadline ?? this.planDeadline;
		const __t0 = Date.now();
		try {
			return await this.routeNetEdgesInner(net, mode, softDeadline);
		} finally {
			this.cutoff = prev;
			if ((globalThis as any).__RB_PROFILE__) {
				this.log(`[prof] ${net.name} ${mode} ${Date.now() - __t0}ms pads=${net.pads.length}`, 'info');
			}
		}
	},

	async routeNetEdgesInner(this: PlanningEngine, net: { name: string; pads: EnginePad[] }, mode: 'full' | 'quick' = 'full', softDeadline?: number): Promise<boolean> {
		const drc = this.drc;
		// 软截止：调用方（撕毁动作/成组重布）用它的目的 = 给尾部阶段
		//（网格抢救等）留燃料；不传则用整轮绝对 deadline
		const edgeDeadline = softDeadline ?? this.planDeadline;
		// 过孔候选宽度：实测 case9 窄搜索 50/64 vs 宽（12）42/64 —— 宽搜索单网慢 3 倍、
		// 还改变世界演化；F407 两端同为 62，收益在噪声内。默认 8，保留 env 供 A/B。
		const __vb = typeof process !== 'undefined' ? Number(process.env.__RB_VIABREADTH__) : NaN;
		this.viaBreadth = Number.isFinite(__vb) && __vb > 0 ? __vb : this.tailWide ? 12 : 8;
		const edges = this.computeMST(net.pads);
		// 注：曾试验「短边先布」改边序 —— 隔离板 9 → 6 回归（边序扰动改变
		// 各边走廊争夺结果），且目标问题（同走廊反平行）并未解决，已回退。
		const edgeKey = (si: number, di: number) => `${net.pads[si].id}->${net.pads[di].id}`;
		// 部分连通的网络在撕毁/重试之间保留已完成的连接，只补未完成的边；
		// 否则重试会重复布线并叠加过孔。
		const done = this.routedEdges.get(net.name) ?? new Set<string>();
		// 本次尝试的图元/过孔先暂存：成功一条提交一条，失败连接不再拖累整网。
		const attemptRendered: RenderedPrim[] = [];
		const attemptVias: PlannedVia[] = [];

		// 工作队列：先按 MST 边；全部试完后（仅 full 模式），对仍未完成的边追加
		//「同连通分量换端点」备选（见 altEndpointItems），成功即记原 MST 边完成。
		const work: Array<{ si: number; di: number; key: string; alt?: boolean }> =
			edges.map(([si, di]) => ({ si, di, key: edgeKey(si, di) }));
		let altQueued = false;
		for (let wi = 0; ; wi++) {
			if (wi >= work.length) {
				if (altQueued || mode !== 'full' || (globalThis as any).__RB_NO_ALT_ENDPOINT__) break;
				altQueued = true;
				work.push(...this.altEndpointItems(net, edges, done, edgeKey));
				if (wi >= work.length) break;
			}
			if (this.checkCancelled() || Date.now() > edgeDeadline) return false;
			// 预算纪律：单网重布（尤其带网格兜底的重试）不应无限推进，
			// 否则收尾阶段会把整轮预算顶穿（实测超时 10 分钟以上）
			if (Date.now() > edgeDeadline) return false;
			const { si, di, key } = work[wi];
			if (done.has(key)) continue;
			const src = net.pads[si], dst = net.pads[di];
			const routingLayer = getRoutingLayer(src, dst);
			const srcLayer = src.layer === 12 ? routingLayer : src.layer;
			const dstLayer = dst.layer === 12 ? routingLayer : dst.layer;
			// 顶层 SMD ↔ 底层 SMD：常规做法是在目标焊盘中心打孔（焊盘内过孔）。
			// 默认禁止焊盘打孔时必须改走「焊盘外过孔」路径；只有显式开启
			// allowViaInPad 才保留目标焊盘中心的过孔。
			const crossLayerSmd = src.padType === 'smd' && dst.padType === 'smd' &&
				(src.layer === 1 || src.layer === 2) && (dst.layer === 1 || dst.layer === 2) &&
				src.layer !== dst.layer;

			let rendered: RenderedPrim[] | null = null;
			const edgeVias: PlannedVia[] = [];

			// 单边结果缓存（只缓存无过孔方案）：撕毁重布轮会把同一对焊盘
			// 反复重解。命中后先按「当前世界」复验净距，仍合法就直接复用。
			const cacheKey = `${net.name}|${src.id}|${dst.id}|${routingLayer}`;
			if (!crossLayerSmd) {
				const hit = this.edgeSoloCache.get(cacheKey);
				if (hit) {
					// 焊盘净距只取决于本边几何 + 静态焊盘（与动态走线世界无关）：
					// 缓存首次校验结果，避免 1000+ 次缓存命中反复跑 WASM 焊盘扫描
					let padBad = hit.padBad;
					if (padBad === null) {
						padBad = this.countPadViolations(hit.prims, net.name);
						hit.padBad = padBad;
					}
					if (padBad === 0 && this.primsClearOfDynamic(hit.prims, net.name)) {
						rendered = hit.prims.map(p => ({ ...p }));
						this.edgeCacheStats.hit++;
					} else {
						this.edgeCacheStats.stale++;
					}
				}
			}
			if (!rendered) {
			if (mode === 'quick') {
				// 快扫只求直连；跨层 SMD 对必须过孔换层（无单层路径），留给收尾轮
				if (crossLayerSmd && !this.allowViaInPad) continue;
				// B 实验：迷宫快扫（__RB_MAZE_SWEEP__）——细格 + 出线候选点起步，
				// 测「一致网格世界」的速度与完成率；__RB_MAZE_FALLBACK__ 控制失配
				// 后是否回退可视图（默认不回退 = 纯迷宫世界口径）
				if ((globalThis as any).__RB_MAZE_SWEEP__) {
					const g = await this.mazeSweepEdge(src, dst, net.name);
					if (g) {
						rendered = g.prims;
						edgeVias.push(...g.vias);
					} else if (!(globalThis as any).__RB_MAZE_FALLBACK__) {
						continue;   // 纯迷宫口径：失败不回退可视图
					}
				}
				// 快扫只做「直线能不能过」：非直连边留给撕毁重布轮做完整求解。
				// 旧实现默认走完整可视图（每边建一次切线图），实测首轮快扫 18s；
				// 改直连快判后 0.3s，整板 81s → 54s，布通数不变。
				// 需要旧口径做 A/B 时设 __RB_SWEEP_FULL__=1。
				if (!rendered) rendered = await this.directEdgeRoute(
					src, dst, net.name, routingLayer, undefined,
					!(globalThis as any).__RB_SWEEP_FULL__, this.sweepEdgeBudget,
				);
				if (!rendered) continue;
			} else if (crossLayerSmd && !this.allowViaInPad) {
				// 顶层 SMD 引出段 + 焊盘外过孔 + 底层路径；不会在任一焊盘上打孔
				const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
				if (viaCand) {
					rendered = viaCand.prims;
					edgeVias.push(...viaCand.vias);
				}
			} else {
				// 网格优先（默认开启，含过孔，10~300ms/边）：大板/长线场景下
				// 比可视图建图快得多。成功即用，失败才走可视图完整链。
				// 关掉做 A/B：__RB_NO_GRID_PRIMARY__=1。
				// 直连快判：同层两焊盘之间直线已满足净距时，直线就是全局最短解
				//（端点代价固定），直接采纳 —— 跳过整张网格 A*（10~300ms/边）。
				// 实测单板 1321 次网格调用里绝大多数边可直连，这是最大单点提速。
				if (!(globalThis as any).__RB_NO_DIRECT_FIRST__ && srcLayer === dstLayer &&
					this.directLineClear(src, dst, routingLayer, net.name)) {
					rendered = [{ kind: 'line', net: net.name, layer: routingLayer, x1: src.x, y1: src.y, x2: dst.x, y2: dst.y }];
					if ((globalThis as any).__RB_PROFILE__) this.log(`[prof] ${net.name}: 直连快判命中 ${src.id}→${dst.id}`, 'info');
				}
				if (!rendered && (!(globalThis as any).__RB_NO_GRID_PRIMARY__ || (globalThis as any).__RB_GRID_ONLY__)) {
					const g = await this.gridFallbackEdge(src, dst, net.name);
					if (g) { rendered = g.prims; edgeVias.push(...g.vias); }
				}
				if (!rendered && !(globalThis as any).__RB_GRID_ONLY__) {
				// 单层优先，两级退避：
				// ① 焊盘中心 → 可视图最短路 → 焊盘中心（首选，出线方向即最短路起始
				//    方向，除绕障必需的圆弧外整条走线没有人为折角 —— 橡皮筋拉紧效果）
				// ② 密集焊盘排里邻焊盘的外扩间距圈会吞没本焊盘中心（间距 < 两焊盘
				//    半径+外扩之和），中心起点的任何线段都判侵入 —— 退回焊盘边界
				//    出线候选（引出段 + 切线圆角）
				let topSolution = await this.directEdgeRoute(src, dst, net.name, routingLayer) ??
					await this.candidateEdgeRoute(src, dst, net.name, routingLayer);

				rendered = topSolution;

				// 并排焊盘（连接器/IC 引脚排）：仅当直连的出线方向贴着排向滑出
				//（会封死侧边焊盘唯一的垂直出口）时，改走法向预留出线；出线本来
				// 就垂直于排的直连保持原样 —— 切线出发拐角天然平滑，也省一次求解。
				// 注：dst 端预留 / 密排补试候选两个分支实测引发隔离板 9→6 级联
				// 回归（额外求解改变各网走廊争夺），已回退 —— case12 发卡属
				// 拥塞相关的局部最优，留待路径级美学（折返惩罚）统一处理。
				const srcRow = this.rowInfo.get(src.id);
				if (srcRow && srcRow.depth > 0.4) {
					const hugsRow = !rendered || this.exitHugsRow(rendered[0], src, srcRow);
					if (hugsRow) {
						const stubSol = await this.rowEscapeRoute(src, dst, srcRow, net.name, routingLayer);
						if (stubSol && (!rendered || renderedLength(stubSol) < renderedLength(rendered) * 1.35 + 20)) {
							topSolution = stubSol;
							rendered = stubSol;
						}
					}
				}

				// 「绕不过去」不只看走不走得通：顶层被障碍逼出 1.9 倍以上的大绕
				// （沿板边兜圈、在铺铜缝隙里穿针），继续贴层既难看又不合理 ——
				// 此时视为顶层绕不过去，比选换层方案，明显更短才换。
				const lb = Math.hypot(dst.x - src.x, dst.y - src.y);
				const topDetoured = rendered !== null && renderedLength(rendered) > lb * 1.55;

				// 顶层走不通（或绕得离谱）→ 换到底层再试：
				//  双端都能落底层（TH/底层焊盘）则底层直连，无需过孔；
				//  顶层 SMD 只能过孔换层兜底。
				if ((!rendered || topDetoured) && routingLayer === 1 && this.hasBottomLayer) {
					let altPrims: RenderedPrim[] | null = null;
					let altVias: PlannedVia[] = [];
					if (bottomCapable(src) && bottomCapable(dst)) {
						altPrims = await this.directEdgeRoute(src, dst, net.name, 2) ??
							await this.candidateEdgeRoute(src, dst, net.name, 2);
					} else {
						const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
						if (viaCand) { altPrims = viaCand.prims; altVias = viaCand.vias; }
					}
					// 换层方案明显更短才采纳（过孔有工艺代价，省 50mil 不值得打孔）
					if (altPrims && (!rendered || renderedLength(altPrims) < renderedLength(rendered) - 50)) {
						rendered = altPrims;
						edgeVias.push(...altVias);
					}
				}

				// 两个单层都走不通 → 才用过孔换层兜底
				// 实验开关：先用网格兜底（含过孔，10~300ms/边）再考虑重型过孔候选链。
				// 动机：失败边往往在 viaEdgeCandidate 里跑 1~3s 才失败，网格通常更快
				// 且能直接给出过孔路径；代价是形态不如可视图（45° 拉直）。
				if (!rendered && this.hasBottomLayer && (globalThis as any).__RB_GRID_GATE__) {
					const g = await this.gridFallbackEdge(src, dst, net.name);
					if (g) { rendered = g.prims; edgeVias.push(...g.vias); }
				}
				if (!rendered && this.hasBottomLayer) {
					const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
					if (viaCand) {
						rendered = viaCand.prims;
						edgeVias.push(...viaCand.vias);
					}
				}

				// 跨层 SMD 对（顶层 ↔ 底层）：路径落在其中一层的焊盘中心，
				// 另一层焊盘靠过孔连接。该过孔位于焊盘内，仅在允许焊盘打孔时使用
				// （默认路径已在上面的 crossLayerSmd 分支改为焊盘外过孔）。
				if (rendered && srcLayer !== dstLayer) {
					// 与全引擎统一的标准过孔几何（max(24, 2×线宽) / max(12, 线宽)）：
					// 旧值 dia=max(20,·)/hole=max(10,·) 产出 20mil 异类过孔 ——
					// ① hole=10mil=0.254mm 低于板厂最小钻孔 0.3mm；
					// ② 终检按统一 viaR=12 判它，把 EDA 合法的 dia-20 过孔
					//（17.46/17.94mil 距焊盘）当违规微移/拆除（case9 单轮 84 次）。
					const vs = this.netVia(net.name);
					const dia = vs.dia;
					const hole = vs.hole;
					// 焊盘内过孔同样要避开隔壁异网焊盘；避不开就放弃这条连接
					//（精确口径与终检一致：采样圆障碍有缝，见 viaExactBad 注释）
					if (!this.viaPadClear(dst.x, dst.y, dia / 2, net.name) ||
						this.viaExactBad(dst.x, dst.y, net.name, dia / 2, hole)) {
						rendered = null;
						edgeVias.length = 0;
					} else {
						edgeVias.push({ net: net.name, x: dst.x, y: dst.y, dia, hole });
					}
				}
				}
			}
			}

			// 网格兜底：可视图失败后接管。重试次数不限 —— 实测收益正来自
			// 「每轮盘面变化后再试」（限 3 次时基准板 9/14→7/14）；总代价由
			// gridBudgetMs（整轮预算的 20%）封顶，配合逐边 deadline 检查兜底。
			if (!rendered && mode !== 'quick') {
				const g = await this.gridFallbackEdge(src, dst, net.name);
				if (g) {
					rendered = g.prims;
					edgeVias.push(...g.vias);
				}
			}

			if (!rendered) {
				if ((globalThis as any).__RB_BLOCKERS__) this.logEdgeBlockers(src, dst, net.name);
				this.log(`网络 ${net.name}: ${src.id}(${src.x.toFixed(0)},${src.y.toFixed(0)}) → ${dst.id}(${dst.x.toFixed(0)},${dst.y.toFixed(0)}) 未找到路径`, 'warn');
				continue;   // 其余连接继续布，已布部分不回滚
			}

			// 提交前互检：新图元必须与已布铜皮保持间距（记账漏洞安全网，
			// 实测迷宫快扫模式两根异网走线同层交叉 0.2mil 漏网）
			if (!this.primsClearOfDynamic(rendered, net.name)) {
				this.log(`网络 ${net.name}: ${src.id}→${dst.id} 提交互检发现间距违规，弃用本边`, 'warn');
				continue;
			}

			// 入缓存（只存无过孔方案）：后续撕毁轮重解同一对焊盘时可直接复用
			if (!edgeVias.length && rendered.length <= 64) {
				this.edgeSoloCache.set(cacheKey, { prims: rendered.map(p => ({ ...p })), padBad: null });
			}

			attemptRendered.push(...rendered);
			attemptVias.push(...edgeVias);
			// 过孔即时入账（跨边互见）：旧口径整网结束才进 plannedVias，同网
			// 两条边各自落的过孔互相看不见 —— 4.1mil 重叠双双过提交检查，
			// 终检拆除断网（case12 实测 BL_LED_EN/DVP_D1_1/DVP_RSTB 三处，
			// 全是协商重布的多边网）。同边内部由 gridFallbackEdge 的局部
			// vias 查，跨边只能靠 plannedVias。同网检查均豁免自家
			//（primsClearOfDynamic / viaExactBad 的 netName 跳过），即时入账
			// 不会误杀自家连线。
			this.plannedVias.push(...edgeVias);
			for (const v of edgeVias) {
				this.dynamicObstacles.push({
					id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
					r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
					net: net.name, layer: undefined, group: `via:${net.name}:${v.x},${v.y}`, noPrune: true,
				});
			}
			if (work[wi].alt) this.log(`网络 ${net.name}: 换端点备选 ${src.id}→${dst.id} 布通（代替 ${key}）`, 'info');
			done.add(key);
		}
		this.routedEdges.set(net.name, done);
		const complete = edges.every(([si, di]) => done.has(edgeKey(si, di)));

		// 成功连接立即提交图元、过孔与动态障碍（部分连通也保留在画布上）
		if (attemptRendered.length || attemptVias.length) {
			// 防御：无层图元会让障碍横跨两层、渲染层错乱（fanoutFillet 裸图元
			// 教训）——提交前拦下并告警，不留进板
			const bad = attemptRendered.filter(p => p.layer === undefined);
			if (bad.length) {
				this.log(`网络 ${net.name}: ${bad.length} 个无层图元被拦截（构造缺陷，勿提交）`, 'warn');
				for (const p of bad) attemptRendered.splice(attemptRendered.indexOf(p), 1);
				if (!attemptRendered.length) {
					// 防御路径回滚：本调用即时入账的过孔一并撤回（图元已丢弃）
					const vset = new Set(attemptVias);
					this.plannedVias = this.plannedVias.filter(v => !vset.has(v));
					const vkeys = new Set(attemptVias.map(v => `via:${net.name}:${v.x},${v.y}`));
					this.dynamicObstacles = this.dynamicObstacles.filter(o => !vkeys.has(o.group ?? ''));
					this.routedEdges.set(net.name, done); return false;
				}
			}
			// 先合并再接缝：可视图会在同一障碍圆的多个切点之间切出碎片弧/微段，
			// 直接拿去建障碍会得到一串几乎重合的端点圆与包络圆，后布网络沿着
			// 它们走就会「扇贝式」抖动。合并后每段弧/线只登记一次。
			const mergedEdge = this.smoothCorners(mergePrims(attemptRendered), net.name);
			const rds = this.netRendered.get(net.name) ?? [];
			rds.push(...mergedEdge);
			this.netRendered.set(net.name, rds);
			this.addRenderedToObstacles(mergedEdge);
			// 车道预约回收：行网布通后撤掉自己的 solo 预约障碍（真实走线障碍
			// 已由 addRenderedToObstacles 登记），别让过时的预约墙约束后续网
			if (this.dynamicObstacles.some(o => o.group === `lane:${net.name}`)) {
				this.dynamicObstacles = this.dynamicObstacles.filter(o => o.group !== `lane:${net.name}`);
			}
			// 过孔已在逐边提交时即时入账（plannedVias + 动态障碍），这里不再重复
		}
		if (complete && !this.routedOrder.includes(net.name)) this.routedOrder.push(net.name);
		// 兜底链可能留下冗余过孔回路：提交前净化，实时回调拿到干净铜皮
		this.sanitizeNet(net.name);

		// 实时结果：主线程收到后立即写入/替换该网络的画布图元。
		// 只要网内有成功图元就按「可写」下发，否则失败网络会被整网删除 ——
		// 这正是「一条连接失败导致整网飞线都不布」的原因。
		const prims = mergePrims(this.netRendered.get(net.name) ?? []);
		this.callbacks.onNetUpdate?.(
			net.name, prims, this.plannedVias.filter(v => v.net === net.name),
			prims.length > 0, this.padProgress(net, edges),
		);
		this.log(
			complete
				? `网络 ${net.name} 布线完成（${edges.length} 条连接，${prims.length} 段图形）`
				: `网络 ${net.name} 部分连接失败（已布 ${done.size}/${edges.length} 条，保留有效走线）`,
			complete ? 'success' : 'warn',
		);
		return complete;
	},

	/**
	 * 换端点备选：MST 边 (si,di) 只是「把 si 所在分量与 di 所在分量连起来」的
	 * 一个代表 —— 任何一对 (a∈分量(si), b∈分量(di)) 连通都等价。MST 按直线距离
	 * 选端点，不知道端点能否出线：实测 clock-pcb3 的 LCD 网，排阻中间引脚只有
	 * 朝板边一个出口，MST 却要求它再引一条 2300mil 的长线去板另一侧（要掉头
	 * 穿过同排引脚出线），而同网板边双面焊盘（已与引脚连通）的底层孪生盘到
	 * 对侧底层孪生盘可以纯底层直走。这里按 已完成边 求分量，为每条未完成
	 * 边取至多 2 对最近备选（同层优先：跨层 SMD 对加一个过孔直径罚分；长度
	 * 不超过原边 1.5 倍 + 100mil），交给同一条标准求解链。
	 */
	altEndpointItems(
		this: PlanningEngine,
		net: { name: string; pads: EnginePad[] },
		edges: Array<[number, number]>,
		done: Set<string>,
		edgeKey: (si: number, di: number) => string,
	): Array<{ si: number; di: number; key: string; alt: boolean }> {
		const n = net.pads.length;
		if (n < 3) return [];
		const par = Array.from({ length: n }, (_, i) => i);
		const find = (i: number): number => { while (par[i] !== i) { par[i] = par[par[i]]; i = par[i]; } return i; };
		for (const [a, b] of edges) if (done.has(edgeKey(a, b))) par[find(a)] = find(b);
		const xPen = this.netVia(net.name).dia;
		const smdSide = (p: EnginePad) => p.padType === 'smd' && (p.layer === 1 || p.layer === 2);
		const out: Array<{ si: number; di: number; key: string; alt: boolean }> = [];
		for (const [si, di] of edges) {
			const key = edgeKey(si, di);
			if (done.has(key)) continue;
			const ra = find(si), rb = find(di);
			if (ra === rb) continue;
			const base = Math.hypot(net.pads[si].x - net.pads[di].x, net.pads[si].y - net.pads[di].y);
			const cands: Array<{ a: number; b: number; cost: number; shared: boolean }> = [];
			for (let a = 0; a < n; a++) {
				if (find(a) !== ra) continue;
				for (let b = 0; b < n; b++) {
					if (find(b) !== rb || (a === si && b === di)) continue;
					const pa = net.pads[a], pb = net.pads[b];
					const d = Math.hypot(pa.x - pb.x, pa.y - pb.y);
					if (d > base * 1.5 + 100) continue;
					cands.push({
						a, b,
						cost: d + (smdSide(pa) && smdSide(pb) && pa.layer !== pb.layer ? xPen : 0),
						// 与原边共用端点的备选排后：失败的往往正是那个端点（出线被封）
						shared: a === si || b === di,
					});
				}
			}
			cands.sort((p, q) => Number(p.shared) - Number(q.shared) || p.cost - q.cost);
			for (const c of cands.slice(0, 2)) out.push({ si: c.a, di: c.b, key, alt: true });
		}
		return out;
	},

	/**
	 * 网格抢救阶段：对每个仍有缺失边的网络，逐边用网格 A* 再试一次。
	 *
	 * 设计要点（实测教训）：网格求解的代价是「光栅化 + A*」，若放在
	 * routeNetEdges 的重试链里，同一条边会在每轮重试中反复光栅化，
	 * 大板上直接把整轮预算顶穿（F407 实测 30 分钟预算跑出 40 分钟 CPU）。
	 * 因此改为**一次性**：每条缺失边最多尝试一次，且受 gridBudgetMs 约束。
	 */
	async gridRescuePhase(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>): Promise<void> {
		const __gdbg = !!(globalThis as any).__RB_GRID_DEBUG__;
		if (__gdbg) this.log(`[grid-debug] 抢救入口 budget=${Math.round(this.gridBudgetMs / 1000)}s routed=${this.routedOrder.length} nets=${networks.length}`, 'info');
		let __tried = 0, __ok = 0;
		for (const net of networks) {
			if (this.checkCancelled()) break;
			if (this.gridBudgetMs <= 0) break;
			if (Date.now() > this.planDeadline - 5_000) break;
			if (this.routedOrder.includes(net.name)) continue;
			const edges = this.computeMST(net.pads);
			const done = this.routedEdges.get(net.name) ?? new Set<string>();
			const missing = edges.filter(([si, di]) => !done.has(`${net.pads[si].id}->${net.pads[di].id}`));
			if (__gdbg) this.log(`[grid-debug] ${net.name} edges=${edges.length} done=${done.size} missing=${missing.length}`, 'info');
			if (!missing.length) continue;
			let rescued = 0;
			for (const [si, di] of missing) {
				if (this.checkCancelled() || this.gridBudgetMs <= 0) break;
				const src = net.pads[si], dst = net.pads[di];
				if (__gdbg) __tried++;
				const g = await this.gridFallbackEdge(src, dst, net.name);
				if (!g) continue;
				if (__gdbg) __ok++;
				// 提交互检：与 routeNetEdges 同一道安全网
				if (!this.primsClearOfDynamic(g.prims, net.name)) continue;
				const rds = this.netRendered.get(net.name) ?? [];
				const smoothG = this.smoothCorners(mergePrims(g.prims), net.name);
				rds.push(...smoothG);
				this.netRendered.set(net.name, rds);
				this.addRenderedToObstacles(smoothG);
				this.plannedVias.push(...g.vias);
				for (const v of g.vias) {
					this.dynamicObstacles.push({
						id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
						r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
						net: v.net, layer: undefined, group: `via:${v.net}:${v.x},${v.y}`, noPrune: true,
					});
				}
				done.add(`${src.id}->${dst.id}`);
				rescued++;
			}
			if (rescued) {
				this.routedEdges.set(net.name, done);
				const complete = edges.every(([si, di]) => done.has(`${net.pads[si].id}->${net.pads[di].id}`));
				if (complete && !this.routedOrder.includes(net.name)) this.routedOrder.push(net.name);
				this.sanitizeNet(net.name);
				this.callbacks.onNetUpdate?.(
					net.name, mergePrims(this.netRendered.get(net.name) ?? []),
					this.plannedVias.filter(v => v.net === net.name), true, this.padProgress(net, edges),
				);
				if (complete) this.log(`网络 ${net.name} 由网格抢救布通`, 'success');
			}
		}
		if (__gdbg) this.log(`[grid-debug] 抢救结束 tried=${__tried} ok=${__ok} budget=${Math.round(this.gridBudgetMs / 1000)}s`, 'info');
	},

	/**
	 * 图元 ↔ 静态障碍（板框/禁布/既有走线）的精确净距：中心线距离 ≥ o.r + 0.4
	 * （与互检同口径）。胶囊按线段–线段真实距离（不是只量两个端点：长胶囊中段
	 * 被横穿也要拦下）；圆弧按弦折线（弦垂 ≤ 0.02mil，计入阈值）。
	 * 返回违规描述，合法返回 null。
	 */
	primsStaticViolation(this: PlanningEngine, prims: RenderedPrim[], netName: string): string | null {
		const segs: Array<[number, number, number, number, number, number]> = [];   // ax,ay,bx,by,layer,sag
		for (const p of prims) {
			if (p.kind === 'line') { segs.push([p.x1!, p.y1!, p.x2!, p.y2!, p.layer, 0]); continue; }
			const r = Math.abs(p.r ?? 0), a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
			const sag = 0.02;
			const step = r > sag ? 2 * Math.acos(1 - sag / r) : Math.PI;
			const n = Math.max(1, Math.ceil(Math.abs(sw) / step));
			let px = (p.cx ?? 0) + r * Math.cos(a0), py = (p.cy ?? 0) + r * Math.sin(a0);
			for (let k = 1; k <= n; k++) {
				const a = a0 + (sw * k) / n;
				const nx = (p.cx ?? 0) + r * Math.cos(a), ny = (p.cy ?? 0) + r * Math.sin(a);
				segs.push([px, py, nx, ny, p.layer, sag]);
				px = nx; py = ny;
			}
		}
		for (const [ax, ay, bx, by, layer, sag] of segs) {
			for (const o of this.staticObstacles) {
				if (o.soft || (o.net && o.net === netName)) continue;
				if (o.layer !== undefined && o.layer !== layer) continue;
				const need = o.r + 0.4 + sag;
				if (o.kind === 'capsule') {
					const cx1 = o.x1 ?? o.x, cy1 = o.y1 ?? o.y, cx2 = o.x2 ?? o.x, cy2 = o.y2 ?? o.y;
					if (Math.max(cx1, cx2) + need < Math.min(ax, bx) || Math.min(cx1, cx2) - need > Math.max(ax, bx) ||
						Math.max(cy1, cy2) + need < Math.min(ay, by) || Math.min(cy1, cy2) - need > Math.max(ay, by)) continue;
					if (segSegDist(ax, ay, bx, by, cx1, cy1, cx2, cy2) < need) return `静态障碍 ${o.group ?? ''}`;
				} else {
					if (o.x + need < Math.min(ax, bx) || o.x - need > Math.max(ax, bx) ||
						o.y + need < Math.min(ay, by) || o.y - need > Math.max(ay, by)) continue;
					if (pointSegDist(o.x, o.y, ax, ay, bx, by) < need) return `静态障碍 ${o.group ?? ''}`;
				}
			}
		}
		return null;
	},

	/**
	 * 全局协商网格收尾（negotiated-grid.ts）。
	 *
	 * 顺序撕毁 / 拥挤协商都是「一次挪一个网」：引脚被邻网斜线封死、板边孪生盘
	 * 各要一个过孔这类局面，必须几个网同时让位才有解。这里把剩余失败网（残段
	 * 撕掉、整网重布）放到整板统一网格上做 PathFinder 协商；已布网的真实几何是
	 * 可付罚分穿越的禁区，被穿越者升级为参与者一起重布，其余网几何逐字不动。
	 *
	 * 净距规则全部从引擎自己的提交口径换算（互检 r+0.4、viaExactBad、
	 * viaObstacleClear、viaPadClear），产出的折线/过孔再逐网过同一套精确检查
	 * 才提交；不过检的网不留假布通（撕掉 → 普通 routeNetEdges → 仍失败就失败）。
	 * 整阶段快照，布通网数下降则整体回滚。
	 */
	async negotiatedGridPhase(this: PlanningEngine, networks: Array<{ name: string; pads: EnginePad[] }>, softDeadline: number): Promise<void> {
		const pending = networks.filter(n => n.pads.length >= 2 && !this.routedOrder.includes(n.name));
		if (!pending.length) return;
		const drc = this.drc;
		const w = maxTraceWidth(drc), tt = drc.trackToTrackMil, tp = drc.trackToPadMil;
		// 协商网格多网共享一套规则：线宽/过孔按全局最大取保守值，提交时再按各网精确校验
		const h2h = drc.holeToHoleMil ?? 12;
		const viaSz0 = this.maxVia();
		const viaDia = viaSz0.dia, viaR = viaDia / 2, viaHole = viaSz0.hole;
		const maxTT = Math.max(tt, tp);
		const viaExtra = viaR - w / 2;
		// 障碍半径（与 addRenderedToObstacles / viaObstacleOf 同式）
		const trkObsR = w + tt + 0.1;
		const viaObsR = viaR + maxTT + w / 2 + VIA_WALL_EXTRA;
		// viaObstacleClear：过孔中心到障碍圆心 ≥ o.r + 此增量
		const viaVsObs = (r: number) => r + viaExtra + Math.max(0, tp - tt) + VIA_WALL_EXTRA;
		const rules = {
			trkTrk: trkObsR + 0.4,                                   // 互检 o.r + 0.4
			trkPad: tp + w / 2 + 0.2,                                // 互检焊盘精确距离
			trkHoleExtra: Math.max(tp, 6) + w / 2 + 0.2,             // 互检钻孔
			trkVia: Math.max(viaObsR + 0.4, viaVsObs(trkObsR), viaR + tp + w / 2 + 0.1),
			viaVia: Math.max(viaVsObs(viaObsR), viaR + viaR + maxTT + 0.4),
			viaViaSame: viaHole + h2h + 0.2,                         // viaExactBad 同网孔壁
			viaPad: viaR + tp + 1.2,                                 // viaPadClear 异网
			viaPadSame: viaR + 4,                                    // viaPadClear 同网
			viaHoleExtra: viaHole / 2 + h2h + 0.2,                   // viaExactBad 钻孔
			staticTrkExtra: 0.4,
			staticViaExtra: viaExtra + Math.max(0, tp - tt) + VIA_WALL_EXTRA,
			slack: 0.4,
		};
		// 网络表的焊盘对象与 allPads 不一定是同一实例（序列化输入），按 id 对应
		const padIdx = new Map<string, number>();
		const ngPads: NGPad[] = this.allPads.map((p, i) => {
			if (!padIdx.has(p.id)) padIdx.set(p.id, i);
			const info = this.padDistInfo(p);
			return {
				x: p.x, y: p.y, net: p.net,
				layers: this.padLayers(p),
				extent: Math.max(this.padHalfExtent(p), p.radius, p.bodyRadius ?? 0, info.holeD / 2),
				holeD: info.holeD,
				shape: ngPadShapeFromRaw(info.shape),
				dist: (x: number, y: number) => this.padCopperDistance(p, x, y),
			};
		});
		const statics: NGStatic[] = this.staticObstacles
			.filter(o => !o.soft && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r))
			.map(o => ({
				kind: o.kind, x: o.x, y: o.y, r: o.r, x1: o.x1, y1: o.y1, x2: o.x2, y2: o.y2,
				layer: o.layer, net: o.net, board: o.group === 'board',
			}));
		const partSet = new Set(pending.map(n => n.name));
		const netNames = new Set(networks.filter(n => n.pads.length >= 2).map(n => n.name));
		const fixed: NGFixed[] = [];
		for (const [name, prims] of this.netRendered) {
			if (partSet.has(name) || !prims.length) continue;
			const segs: NGSeg[] = [];
			for (const p of prims) {
				if (p.kind === 'line') {
					segs.push({ layer: p.layer, x1: p.x1!, y1: p.y1!, x2: p.x2!, y2: p.y2! });
					continue;
				}
				// 弧 → 弦（弦垂 ≤ 0.02mil）
				const r = Math.abs(p.r ?? 0), a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
				const step = r > 0.05 ? 2 * Math.acos(Math.max(-1, 1 - 0.02 / r)) : Math.PI;
				const n = Math.max(1, Math.ceil(Math.abs(sw) / Math.max(step, 1e-3)));
				let px = (p.cx ?? 0) + r * Math.cos(a0), py = (p.cy ?? 0) + r * Math.sin(a0);
				for (let k = 1; k <= n; k++) {
					const a = a0 + (sw * k) / n;
					const nx = (p.cx ?? 0) + r * Math.cos(a), ny = (p.cy ?? 0) + r * Math.sin(a);
					segs.push({ layer: p.layer, x1: px, y1: py, x2: nx, y2: ny });
					px = nx; py = ny;
				}
			}
			fixed.push({
				name, segs,
				vias: this.plannedVias.filter(v => v.net === name).map(v => ({ x: v.x, y: v.y })),
				escalatable: netNames.has(name),
			});
		}
		// 无图元但有过孔的网（罕见）：过孔也是铜皮
		for (const v of this.plannedVias) {
			if (partSet.has(v.net) || this.netRendered.has(v.net)) continue;
			let f = fixed.find(x => x.name === v.net);
			if (!f) { f = { name: v.net, segs: [], vias: [], escalatable: netNames.has(v.net) }; fixed.push(f); }
			f.vias.push({ x: v.x, y: v.y });
		}
		const cellEnv = Number((globalThis as any).__RB_NGRID_CELL__);
		const t0 = Date.now();
		// 求解器只按迭代/扩展计数决策（确定性）；整轮预算见底时经 checkCancelled 中止，
		// 中止的结果不提交（见下方 checkCancelled 判断）
		const prevCutoff = this.cutoff;
		this.cutoff = Math.min(prevCutoff, this.planDeadline - 15_000);
		// WASM ngrid 不读墙钟、不回调 isCancelled：用确定性扩展上限兜住单次耗时
		//（约 0.9M expansions/s；此前默认 60M 能在 30s 预算里白烧 75s 再被丢弃）。
		const ngridRemainMs = Number.isFinite(this.cutoff)
			? Math.max(1_000, this.cutoff - Date.now())
			: 60_000;
		const ngridMaxExpEnv = Number((globalThis as any).__RB_NGRID_MAXEXP__);
		const ngridMaxTotalExpand = Number.isFinite(ngridMaxExpEnv) && ngridMaxExpEnv > 0
			? ngridMaxExpEnv
			: Math.max(250_000, Math.min(25_000_000, Math.round(ngridRemainMs * 450)));
		let res: NGResult;
		try {
			res = this.ngridSolver({
				maxTotalExpand: ngridMaxTotalExpand,
				cell: Number.isFinite(cellEnv) && cellEnv > 0 ? cellEnv : 4,
				layerCount: this.hasBottomLayer ? 2 : 1,
				pads: ngPads,
				nets: networks.map(n => ({ name: n.name, pads: n.pads.map(p => padIdx.get(p.id) ?? -1).filter(i => i >= 0) })),
				participants: pending.map(n => n.name),
				fixed,
				statics,
				rules,
				viaInPad: this.allowViaInPad,
				isCancelled: () => this.checkCancelled(),
				log: (m: string) => this.log(m, 'info'),
				debug: !!(globalThis as any).__RB_NGRID_DEBUG__,
				maxEscalate: Number((globalThis as any).__RB_NGRID_ESC__) || undefined,
				fixedPenalty: Number((globalThis as any).__RB_NGRID_FIXPEN__) || undefined,
			});
		} finally {
			this.cutoff = prevCutoff;
		}
		// 墙钟只在这里参与决定：求解器本身只按迭代/扩展计数决策（同输入同结果），
		// 但离整轮截止不足 15s 时不再提交（后面还有终检/尾部抢救要跑）。这只在
		// 「被预算截断」的运行里才会触发 —— 那类运行本来就不可复现（bench 记 hash=n/a）；
		// 预算充裕时（引擎自行结束）结果与机器快慢无关。
		if (this.checkCancelled() || Date.now() > this.planDeadline - 15_000) {
			this.log('[ngrid] 预算见底/已取消：求解结果不提交', 'warn');
			return;
		}
		this.log(`[ngrid] 求解 ${Date.now() - t0}ms：${res.ok ? `布通 ${res.routed.length}，失败 ${res.failed.length}（${res.failed.join(', ')}），升级 ${res.escalated.length}（${res.escalated.join(', ')}），${res.iterations} 轮${res.converged ? '收敛' : '未收敛'}，扩展 ${res.expansions}` : `放弃：${res.reason}`}`, 'info');
		if (!res.ok || !res.routed.length) return;

		const touched = [...new Set([...pending.map(n => n.name), ...res.escalated])];
		const snap = this.snapshotNets(touched);
		const savedOrder = [...this.routedOrder];
		const routedBefore = this.routedOrder.length;
		const netOf = (nm: string) => networks.find(n => n.name === nm);
		// 焊盘级进度（布通网数不降之外的第二条回滚判据：部分网的残段也不许丢）
		const padsOf = (names: string[]) => names.reduce((s, nm) => { const n = netOf(nm); return s + (n ? this.padProgress(n).routed : 0); }, 0);
		const padsBefore = padsOf(touched);
		for (const n of touched) this.ripupNetInternal(n, true);

		const viaOf = (name: string, x: number, y: number): PlannedVia => {
			// 过孔尺寸按该网络的 Via Size 规则（网格求解按全局最大保守、这里落实际尺寸）
			const s = this.netVia(name);
			return { net: name, x, y, dia: s.dia, hole: s.hole };
		};
		// 逐网精确复核。走线：互检 primsClearOfDynamic（异网铜皮 r+0.4、异网焊盘铜皮与
		// 钻孔按精确形状 4mil 采样）+ countPadViolations（1.5mil 采样焊盘铜皮，与可视图
		// 提交链同一道）+ 静态障碍真实几何；过孔：viaObstacleClear（含 viaPadClear /
		// viaExactBad）+ 同网孔壁。requireConnected=false 只用于放回「入口时就只是部分
		// 布通」的网的快照：残段本来就不连通，只查净距。
		const validate = (name: string, prims: RenderedPrim[], vias: PlannedVia[], requireConnected = true): string | null => {
			if (prims.some(p => p.layer === undefined)) return '无层图元';
			if (!this.primsClearOfDynamic(prims, name)) return '互检';
			if (this.countPadViolations(prims, name) > 0) return '焊盘净距';
			const sBad = this.primsStaticViolation(prims, name);
			if (sBad) return sBad;
			const obs = [...this.staticObstacles, ...this.padObstacles(this.allPads, name), ...this.dynamicObstacles];
			const vsN = this.netVia(name);
			const vRN = vsN.dia / 2;
			for (let i = 0; i < vias.length; i++) {
				const v = vias[i];
				if (!this.viaObstacleClear(v.x, v.y, obs, vRN, name)) {
					return `过孔(${v.x.toFixed(0)},${v.y.toFixed(0)}) ${this.viaExactBad(v.x, v.y, name, vRN, vsN.hole) ?? (this.viaPadClear(v.x, v.y, vRN, name) ? '障碍' : '焊盘')}`;
				}
				for (let j = 0; j < i; j++) {
					if (Math.hypot(vias[j].x - v.x, vias[j].y - v.y) < vsN.hole + h2h + 0.2) return '同网过孔孔壁';
				}
			}
			if (requireConnected && !this.netCopperConnected(name, prims, vias)) return '铜皮不连通';
			return null;
		};
		const commit = (net: { name: string; pads: EnginePad[] }, prims: RenderedPrim[], vias: PlannedVia[], complete: boolean, done?: Set<string>) => {
			if (prims.length) {
				this.netRendered.set(net.name, prims);
				this.addRenderedToObstacles(mergePrims(prims));
			}
			this.plannedVias.push(...vias);
			for (const v of vias) this.dynamicObstacles.push(this.viaObstacleOf(v));
			if (complete) {
				this.markAllEdgesDone(net);
				if (!this.routedOrder.includes(net.name)) this.routedOrder.push(net.name);
			} else if (done) {
				this.routedEdges.set(net.name, new Set(done));
			}
		};
		const uncommit = (nm: string) => {
			this.ripupNetInternal(nm, true);
			const i = committed.indexOf(nm);
			if (i >= 0) committed.splice(i, 1);
		};

		const committed: string[] = [];
		for (const r of res.routed) {
			const net = netOf(r.name);
			if (!net || !snap.has(r.name)) continue;
			const prims: RenderedPrim[] = [];
			for (const ch of r.chains) {
				for (let k = 1; k < ch.pts.length; k++) {
					prims.push({ kind: 'line', net: r.name, layer: ch.layer, x1: ch.pts[k - 1].x, y1: ch.pts[k - 1].y, x2: ch.pts[k].x, y2: ch.pts[k].y });
				}
			}
			const vias = r.vias.map(v => viaOf(r.name, v.x, v.y));
			const why = validate(r.name, prims, vias);
			if (why) {
				this.log(`[ngrid] ${r.name} 提交复核未过（${why}），转交常规求解`, 'warn');
				continue;
			}
			commit(net, prims, vias, true);
			committed.push(r.name);
		}
		// 原本布通、新几何又没提交的网（升级网被引擎复核拒掉）：先按快照原样放回。
		// 它的旧走廊可能已被先提交的网占了 —— 那就只撤掉压在旧走廊上的那几个新网
		// （它们转入 leftovers 走快照/常规求解），而不是让整阶段回滚。
		const leftovers: string[] = [];
		const restoreSnap = (nm: string): boolean => {
			const net = netOf(nm);
			const sv = snap.get(nm);
			if (!net || !sv || (!sv.prims.length && !sv.vias.length)) return false;
			const wasRouted = savedOrder.includes(nm);
			if (validate(nm, sv.prims, sv.vias, wasRouted)) return false;
			commit(net, [...sv.prims], [...sv.vias], wasRouted, sv.doneEdges);
			// 入口已 onRipup 过：放回的走线要重新下发给画布
			this.callbacks.onNetUpdate?.(nm, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, this.padProgress(net));
			return true;
		};
		for (const nm of touched) {
			if (committed.includes(nm) || !savedOrder.includes(nm)) continue;
			if (restoreSnap(nm)) continue;
			const sv = snap.get(nm)!;
			// 找出压在它旧铜皮附近的新提交网，撤掉后再试
			const near = (a: RenderedPrim[], b: RenderedPrim[], reach: number) => a.some(p => b.some(q => {
				const pa = this.primPoints([p], 4), pb = this.primPoints([q], 4);
				return pa.some(u => pb.some(w => Math.hypot(u.x - w.x, u.y - w.y) < reach));
			}));
			const reach = viaR * 2 + maxTT + w + 4;
			const blockers = committed.filter(c => {
				const cp = this.netRendered.get(c) ?? [];
				const cv = this.plannedVias.filter(v => v.net === c);
				const vp = (vs: PlannedVia[]) => vs.map(v => ({ kind: 'line' as const, net: '', layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y }));
				return near([...sv.prims, ...vp(sv.vias)], [...cp, ...vp(cv)], reach);
			});
			if (!blockers.length) { leftovers.push(nm); continue; }
			for (const b of blockers) uncommit(b);
			if (!restoreSnap(nm)) leftovers.push(nm);
			this.log(`[ngrid] ${nm} 新几何未过复核，撤回占其旧走廊的 ${blockers.join(', ')} 后${leftovers.includes(nm) ? '仍无法' : ''}原样放回`, 'warn');
			leftovers.push(...blockers);
		}
		// 圆角化（全部提交后再做：圆角会把拐角内收，先做会侵入后提交网的净距）
		for (const nm of committed) {
			const ps = this.netRendered.get(nm) ?? [];
			const sm = this.smoothCorners(mergePrims(ps), nm);
			if (primsSeqEqual(mergePrims(ps), sm)) continue;
			if (!this.netCopperConnected(nm, sm, this.plannedVias.filter(v => v.net === nm))) continue;
			this.netRendered.set(nm, sm);
			this.dynamicObstacles = this.dynamicObstacles.filter(o => !(o.net === nm && o.group?.startsWith('trk:')));
			this.addRenderedToObstacles(mergePrims(sm));
		}
		// 其余未提交的网（求解失败、复核未过、求解器根本没收进参与者的 pending 网、
		// 上面被撤回的网）：leftovers = touched − committed − 已放回。先按快照放回
		// （部分网只查净距、不要求连通），原本没布通的再走常规求解补边。
		// 取消/超时后仍逐个放回快照，只跳过补边求解。
		for (const nm of touched) if (!committed.includes(nm) && !leftovers.includes(nm) && !this.netRendered.has(nm) && !this.routedOrder.includes(nm)) leftovers.push(nm);
		for (const nm of leftovers) {
			const net = netOf(nm);
			if (!net || committed.includes(nm)) continue;
			if (this.netRendered.has(nm) || this.routedOrder.includes(nm)) continue;   // 已放回
			const wasRouted = savedOrder.includes(nm);
			if (restoreSnap(nm) && wasRouted) continue;
			if (this.checkCancelled()) continue;
			await this.routeNetEdges(net, 'full', softDeadline);
		}
		const padsAfter = padsOf(touched);
		if (this.routedOrder.length < routedBefore || padsAfter < padsBefore) {
			this.log(`[ngrid] 布通 ${routedBefore} → ${this.routedOrder.length}、焊盘连接 ${padsBefore} → ${padsAfter}，有下降，整体回滚`, 'warn');
			// committed / leftovers 都是 touched 的子集：按快照整体恢复即可
			this.restoreNets(snap, savedOrder, networks);
			return;
		}
		for (const nm of committed) {
			const net = netOf(nm)!;
			const ps = mergePrims(this.netRendered.get(nm) ?? []);
			this.callbacks.onNetUpdate?.(nm, ps, this.plannedVias.filter(v => v.net === nm), ps.length > 0, this.padProgress(net));
		}
		this.log(`[ngrid] 全局协商网格收尾：提交 ${committed.length} 网，布通 ${routedBefore} → ${this.routedOrder.length}，焊盘连接 ${padsBefore} → ${padsAfter}`, 'success');
	},

	/**
	 * 网级净化：删除冗余过孔回路。
	 * 兜底链（过孔候选/换层兜底/成组回滚）可能留下「pad→via→pad 小环」：
	 * 过孔及其全部衔接段移除后网络依然全连通，它们就是纯浪费 —— 多余的
	 * 过孔/接缝/铜皮，还占着走线空间。逐过孔试删（并查集连通性判定，
	 * 焊盘按铜皮半径容差接入；TH 焊盘桶壁连通双层），连通即删，直到稳定。
	 */
	sanitizeNet(this: PlanningEngine, name: string): void {
		const prims = this.netRendered.get(name);
		if (!prims || prims.length < 2) return;
		if (!this.plannedVias.some(v => v.net === name)) return;
		const pads = this.allPads.filter(p => p.net === name);
		if (!pads.length) return;

		const round = (v: number) => Math.round(v * 10) / 10;
		const key = (x: number, y: number, layer: number) => `${round(x)}|${round(y)}|${layer}`;
		const endsOf = (p: RenderedPrim): Array<{ x: number; y: number }> => {
			if (p.kind === 'line') return [{ x: p.x1!, y: p.y1! }, { x: p.x2!, y: p.y2! }];
			const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
			return [
				{ x: (p.cx ?? 0) + r * Math.cos(a0), y: (p.cy ?? 0) + r * Math.sin(a0) },
				{ x: (p.cx ?? 0) + r * Math.cos(a0 + sw), y: (p.cy ?? 0) + r * Math.sin(a0 + sw) },
			];
		};

		// 并查集（trial 图元 + 过孔层桥 + 焊盘铜皮容差接入）
		const parent = new Map<string, string>();
		const find = (k: string): string => {
			let r = k;
			while (parent.get(r) !== r) r = parent.get(r)!;
			let c = k;
			while (parent.get(c) !== c) { const n = parent.get(c)!; parent.set(c, r); c = n; }
			return r;
		};
		const union = (a: string, b: string) => { const ra = find(a), rb = find(b); if (ra !== rb) parent.set(ra, rb); };
		const node = (k: string) => { if (!parent.has(k)) parent.set(k, k); return k; };
		const buildUF = (ps: RenderedPrim[], vs: PlannedVia[]): void => {
			parent.clear();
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
		};
		const allConnected = (ps: RenderedPrim[], vs: PlannedVia[]): boolean => {
			if (pads.length <= 1) return true;
			buildUF(ps, vs);
			const roots = new Set<string>();
			for (const pd of pads) {
				const L = pd.layer === 12 ? 1 : pd.layer;
				roots.add(find(node(key(pd.x, pd.y, L))));
			}
			return roots.size <= 1;
		};

		let removed = 0;
		for (let guard = 0; guard < 4; guard++) {
			let changed = false;
			for (const v of this.plannedVias.filter(x => x.net === name)) {
				const cur = this.netRendered.get(name) ?? [];
				const incident = cur.filter(p => endsOf(p).some(e => Math.hypot(e.x - v.x, e.y - v.y) < 0.6));
				const keptVias = this.plannedVias.filter(x => x.net === name && x !== v);
				if (!incident.length) {
					// 孤儿过孔（衔接段已不存在）：纯残留，直接删
					this.plannedVias = this.plannedVias.filter(x => x !== v);
					changed = true; removed++;
					continue;
				}
				const trial = cur.filter(p => !incident.includes(p));
				if (!allConnected(trial, keptVias)) continue;
				this.netRendered.set(name, trial);
				this.plannedVias = this.plannedVias.filter(x => x !== v);
				changed = true; removed++;
			}
			if (!changed) break;
		}
		if (!removed) return;

		// 重建该网的动态障碍（走线 + 过孔），保持后续求解所见格局一致
		this.dynamicObstacles = this.dynamicObstacles.filter(o =>
			!(o.net === name && (o.group?.startsWith('trk:') || o.group?.startsWith('via:'))));
		const kept = this.netRendered.get(name) ?? [];
		if (kept.length) this.addRenderedToObstacles(mergePrims(kept));
		for (const v of this.plannedVias.filter(x => x.net === name)) {
			this.dynamicObstacles.push({
				id: `via${this.obstacleIdCounter++}`, kind: 'circle', x: v.x, y: v.y,
				r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
				net: name, layer: undefined, group: `via:${name}:${v.x},${v.y}`, noPrune: true,
			});
		}
		this.log(`净化 ${name}: 移除 ${removed} 个冗余过孔及其衔接段`, 'info');
	},

	/**
	 * 快扫专用迷宫求解（B 实验）：细格（默认 4mil）+ 出线候选点起步 +
	 * 更高单边预算。与 gridFallbackEdge 的差异只在求解参数——障碍集、
	 * 净距语义完全一致。__RB_MAZE_CELL__ 可调格距。
	 */
	async mazeSweepEdge(
		this: PlanningEngine,
		src: EnginePad, dst: EnginePad, netName: string,
	): Promise<{ prims: RenderedPrim[]; vias: PlannedVia[] } | null> {
		if (this.checkCancelled()) return null;
		const layers = this.hasBottomLayer ? [1, 2] : [1];
		const obstacles = [
			...this.staticObstacles,
			...this.padObstacles(this.allPads, netName),
			...this.dynamicObstacles,
		];
		const vs = this.netVia(netName);
		const viaDia = vs.dia;
		const viaHole = vs.hole;
		const srcTerm = this.padTerminal(src);
		const dstTerm = this.padTerminal(dst);
		const srcStubs = buildExitCandidates(srcTerm, { x: dst.x, y: dst.y })
			.filter(c => stubFeasible(srcTerm, c.x, c.y, obstacles, netName))
			.slice(0, 8)
			.map(c => ({ x: c.x, y: c.y }));
		const dstStubs = buildExitCandidates(dstTerm, { x: src.x, y: src.y })
			.filter(c => stubFeasible(dstTerm, c.x, c.y, obstacles, netName))
			.slice(0, 8)
			.map(c => ({ x: c.x, y: c.y }));
		const cell = Number((globalThis as any).__RB_MAZE_CELL__) || 4;
		const t0 = Date.now();
		const res = await gridRoute({
			src: { x: src.x, y: src.y },
			dst: { x: dst.x, y: dst.y },
			srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
			dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
			srcPadLayers: this.padLayers(src),
			dstPadLayers: this.padLayers(dst),
			srcStubs,
			dstStubs,
			obstacles,
			net: netName,
			layers,
			cell,
			maxCells: 1_200_000,
			viaCostMil: Math.max(150, this.maxW() * 22),
			...this.gridViaExtras(),
			viaInPad: this.allowViaInPad,
			budgetMs: 1500,
			isCancelled: () => this.checkCancelled(),
		});
		this.gridBudgetMs -= Date.now() - t0;
		if (!res.ok || !res.prims.length) return null;
		const vias: PlannedVia[] = [];
		for (const v of res.vias) {
			if (!this.viaPadClear(v.x, v.y, viaDia / 2, netName)) return null;
			if (!this.viaObstacleClear(v.x, v.y, obstacles, viaDia / 2, netName)) return null;
			vias.push({ net: netName, x: v.x, y: v.y, dia: viaDia, hole: viaHole });
		}
		const prims: RenderedPrim[] = res.prims.map(p => p.kind === 'line'
			? { kind: 'line' as const, net: netName, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 }
			: {
				kind: 'arc' as const, net: netName, layer: p.layer,
				cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep,
			});
		return { prims, vias };
	},

};

export function installRouteMethods(proto: PlanningEngine): void {
	Object.assign(proto, methods);
}
