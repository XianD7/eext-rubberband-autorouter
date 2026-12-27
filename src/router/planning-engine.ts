/**
 * PlanningEngine - 纯几何布线规划引擎（零 EDA 依赖）
 *
 * 与 TopologicalRouter 的「EDA 读写」彻底分离，可运行在：
 *  - Web Worker（推荐：不占用 EDA 主线程）
 *  - 主线程（Worker 不可用时的回退路径）
 *
 * 输入输出均为普通对象，可直接 postMessage 序列化。
 *
 * 本文件只保留类型公开出口、引擎状态字段与极小的基础 getter/辅助；
 * 各阶段方法按职责拆分在 planning-engine-*.ts，经原型混入本类
 * （declare module 接口合并保证类型检查，行为与原单文件一致）。
 */

import type { DRCRules } from './drc-rules';
import type { NGRequest, NGResult } from './wasm-ngrid-abi';
import type { RBObstacle } from './rubberband-engine';
import type { SpatialGrid } from './spatial-index';
import { getNgridWasm } from './wasm-ngrid';
import { traceWidthForNet, viaSizeForNet, maxTraceWidth } from './drc-rules';
import type {
	PlanOptions, EnginePad, RenderedPrim, PlannedVia, PadShape, PlanningInput,
	NetPadProgress, PlanningCallbacks, PlannedNetResult, PlanningResult, GeoPadInput,
} from './planning-core';
export { vrStats, vrStatsReset } from './visibility-router';
export * from './planning-core';
import { installPlanMethods } from './planning-engine-plan';
import { installOrderMethods } from './planning-engine-order';
import { installGeoMethods } from './planning-engine-geo';
import { installRouteMethods } from './planning-engine-route';
import { installCleanMethods } from './planning-engine-clean';
import { installGridMethods } from './planning-engine-grid';
import { installNegotiateMethods } from './planning-engine-negotiate';
import { installRerouteMethods } from './planning-engine-reroute';
import { installViaMethods } from './planning-engine-via';
import { installPostMethods } from './planning-engine-post';
import { installTightenMethods } from './planning-engine-tighten';

export class PlanningEngine {
	drc!: DRCRules;

	/** 该网络的走线宽度（设计规则网络规则优先，否则全局默认） */
	netW(net?: string | null): number { return traceWidthForNet(this.drc, net); }
	/** 该网络的过孔尺寸（设计规则网络规则优先，否则 DRC Via Size 默认） */
	netVia(net?: string | null): { dia: number; hole: number } { return viaSizeForNet(this.drc, net); }
	/** 全局最大走线宽度：与网络无关的障碍外扩保守量 */
	maxW(): number { return maxTraceWidth(this.drc); }
	/** 全局最大过孔尺寸：多网共享规则（协商网格/焊盘禁孔）的保守量 */
	maxVia(): { dia: number; hole: number } {
		const base = viaSizeForNet(this.drc, null);
		let dia = base.dia, hole = base.hole;
		for (const n of Object.keys((this.drc as any)?.netSizing ?? {})) {
			const v = viaSizeForNet(this.drc, n);
			if (v.dia > dia) dia = v.dia;
			if (v.hole > hole) hole = v.hole;
		}
		return { dia, hole };
	}
	allPads: EnginePad[] = [];
	staticObstacles: RBObstacle[] = [];
	padShapes: Record<string, PadShape> = {};
	callbacks: PlanningCallbacks = {};

	/** 已布走线的动态障碍 */
	dynamicObstacles: RBObstacle[] = [];
	obstacleIdCounter = 0;
	/** 焊盘障碍缓存（键 = 排除网络名；焊盘在规划期间不变） */
	padObstacleCache = new Map<string, RBObstacle[]>();
	/** padHalfExtent 记忆化（按 allPads 下标；焊盘静态，整轮有效） */
	padExtentCache = new Map<number, number>();
	/** 焊盘违规计数的空间网格（键 = 排除网络名；cell=256，避免每采样点扫全部焊盘） */
	padViolationGrid = new Map<string, Map<string, EnginePad[]>>();
	/**
	 * countPadViolations 的 WASM 输入缓存：每次调用都把「其它网全部焊盘」转成
	 * GeoPadInput（padDistInfo + geoPadShapeFields + geoPadInput）是纯重复劳动
	 *（剖面 countPadViolations inclusive 2.5~3s）。按焊盘对象记忆化 + 按排除网
	 * 缓存过滤后的数组；allPads / padShapes 引用或长度变化即整体失效。
	 */
	padGeoMemo: {
		pads: EnginePad[];
		len: number;
		shapes: Record<string, PadShape>;
		byPad: WeakMap<EnginePad, { gi: GeoPadInput; reach: number }>;
		byNet: Map<string, Array<{ gi: GeoPadInput; x: number; y: number; reach: number }>>;
	} | null = null;
	/** 并排焊盘行信息（键 = 焊盘 id）：排向单位向量 + 中位间距 + 排内深度（0 端点 → 1 中心） */
	rowInfo = new Map<string, { dx: number; dy: number; gap: number; depth: number }>();
	/** 全盘焊盘空间网格（加速过孔落点的近邻净距查询） */
	padGrid = new Map<string, EnginePad[]>();
	readonly PAD_GRID_CELL = 64;
	/**
	 * 过孔净距加速结构（纯缓存，不改变任何判定）：
	 *  - padClearCache：allPads 包围盒网格 + 带孔焊盘列表，键 = allPads/padShapes 引用与长度
	 *  - padDistMemo：焊盘形状对象（padShapes 查表结果）按焊盘对象记忆化
	 *  - exactScope / exactFrame：viaExactBad 的「同步作用域」netRendered 索引，
	 *    只在 viaSlotCandidates 网格扫描的同步段内开启（见 viaSlotCandidates）
	 */
	padClearCache: { pads: EnginePad[]; len: number; shapes: Record<string, PadShape>; grid: SpatialGrid; holePads: Array<{ pd: EnginePad; holeD: number }> } | null = null;
	padDistMemo: { src: Record<string, PadShape>; map: WeakMap<EnginePad, { x: number; y: number; rot: number | undefined; radius: number; shape: any; holeD: number }> } | null = null;
	exactScope = false;
	/** 校验模式（globalThis.__RB_VERIFY_INDEX__）：索引结果与线性扫描逐查询对拍 */
	verifyLinear = false;
	verifying = new Set<string>();
	exactFrame: { prims: RenderedPrim[]; nets: string[]; grid: SpatialGrid; fp: Array<[RenderedPrim[], number]>; size: number } | null = null;
	/** 每网络的规划图元 */
	netRendered = new Map<string, RenderedPrim[]>();
	/** 每个网络已完成的 MST 连接（键 = 两个焊盘 id），用于部分连通后继续重试 */
	routedEdges = new Map<string, Set<string>>();
	/**
	 * 单边求解结果缓存（只存无过孔的方案）：撕毁重布轮会把同一对焊盘反复
	 * 重解（网格 10~300ms + 可视图 ~100ms/次）。命中后先按当前世界复验净距，
	 * 仍合法就直接复用，省掉整次求解。
	 */
	edgeSoloCache = new Map<string, { prims: RenderedPrim[]; padBad: number | null }>();
	/** 障碍几何去重键记忆化（对象字段创建后不变；WeakMap 随对象回收） */
	obstacleKeyMemo = new WeakMap<RBObstacle, string>();
	edgeCacheStats = { hit: 0, stale: 0 };
	/** 已布网络顺序 */
	routedOrder: string[] = [];
	/** 规划的过孔 */
	plannedVias: PlannedVia[] = [];
	/** 过孔槽位驱逐已试组合（「失败网|被拆网」），防乒乓 */
	evictionTried = new Set<string>();
	/** 过孔槽位驱逐总尝试次数上限（每次尝试 = 拆网 + 两次重布，代价大） */
	evictionAttempts = 0;
	/** 当前规划截止时间（驱逐等尾段逻辑也需要感知预算） */
	planDeadline = Number.POSITIVE_INFINITY;
	/** 优化/冲突消除阶段的截止（= mainDeadline，留出尾部兜底预算）：
	 * 实测最终优化用整轮 deadline 判断，会把 tailReserve 吃干，导致
	 * 过孔兜底/终检补救阶段 0 秒进场 */
	optDeadline = Number.POSITIVE_INFINITY;
	/** 终检清空重布的网（优先补救：本来是布通的，只差过孔落点） */
	droppedNets = new Set<string>();
	/** 网格兜底的总时间预算（毫秒）：占整轮预算的一小部分，防止兜底吃掉主线时间 */
	/** 网格 A* 兜底的剩余 ms 预算池（链内兜底与抢救阶段共享） */
	gridBudgetMs = 0;
	/**
	 * 网格兜底的两级纯加速缓存（均不改变判定，plan()/postProcess 开头清空）：
	 *  - gridCellCache：同一对焊盘坐标 → gridCellFor 结果（内含 O(近邻焊盘²) 计算）
	 *  - gridFailCache：同一网/起终点/当前动态障碍世界签名 → 已判定无解
	 *    （WASM rb_gr_solve 不读墙钟、不回调取消，输入相同结果必相同；撕毁重布
	 *    反复对同一对焊盘做网格兜底时直接跳过重复求解）
	 */
	gridCellCache = new Map<string, number>();
	gridFailCache = new Map<string, true>();
	/** gridWorldSig 记忆化：动态障碍数组引用/长度/网名不变时复用指纹 */
	gridSigCache: { arr: RBObstacle[]; len: number; net: string; sig: string } | null = null;
	/** 本轮网格兜底预算总额（网格抢救阶段按比例保底用） */
	gridBudgetTotal = 0;
	/** 过孔候选搜索宽度：首次尝试 8（快），重试 12（准）——宽搜索单网更慢，
	 * 只在重试时用，避免吃光首轮预算（实测 case9 宽搜索全程 42/64 vs 自适应 55+） */
	viaBreadth = 8;
	/** 尾部宽搜开关：换层兜底阶段对「屡试屡败」的网放宽过孔候选（12 个）。
	 * 宽搜索单网慢 3 倍，放在中段会拖垮轮次（case9 50→42），放在末尾
	 * 则是纯赚——这段时间本来就要花在同一批网身上。 */
	tailWide = false;
	/** 首轮快扫单边求解预算（ms）：快扫只收「一布就通」的边，宁可放过也不要
	 * 在难边上耗 3 秒 —— 实测 F407 快扫 192s/240s 吃光预算，撕毁重布轮拿到 0s */
	sweepEdgeBudget = 200;
	/** 撕毁重布阶段单网限时（ms，0 = 不限）：实测收紧到 3s 反而少布通
	 *（F407 30 分钟 82→78、case9 54→49）—— 难网本来就该多花时间，切时间
	 * 只是把「能布通」变成「布一半」。预算保障交给 cutoff（求解器按阶段
	 * 截止退出），不必逐网切。保留 __RB_NETCAP__ 环境变量供实验。 */
	netCapMs = 0;
	/** 当前求解动作的硬截止：所有求解器都通过 checkCancelled() 感知，
	 * 到点即中止（返回「失败」而不是异常），这样单网限时才算真正生效——
	 * 只在边循环头查预算时，一条边内部的十几个候选仍会连跑几分钟。 */
	cutoff = Number.POSITIVE_INFINITY;
	/** hoist 重排已尝试次数（全局限次，防时间失控） */
	hoistAttempts = 0;
	logs: Array<{ level: string; message: string }> = [];
	cancelled = false;
	planOptions: PlanOptions = {};
	/** 板子铜层数（1 = 单面板，没有底层可用） */
	copperLayers = 2;
	/** 全局协商网格求解器（测试可替换，用于构造失败/取消路径） */
	/**
	 * 协商网格求解入口：固定走 WASM rb_ng_*（输入含 shape 描述时）。
	 * 未注册 WASM / 焊盘缺 shape / 超缓冲 / 非法输入一律返回 ok:false（无 TS 回退）。
	 */
	ngridSolver: (req: NGRequest) => NGResult = (req) => {
		const wa = getNgridWasm();
		const r = wa ? wa.solve(req) : null;
		if (r) return r;
		return {
			ok: false, reason: 'wasm-ngrid-unavailable',
			routed: [], failed: [], escalated: [], iterations: 0, converged: false, expansions: 0,
		};
	};
	/**
	 * 出线额外余量（mil）：出线候选点在焊盘边界之外的额外外扩量。
	 * 0 = 严格按「最短距离」出线（默认值），正值会让走线略微变长但更宽松。
	 */
	get escapeMargin(): number {
		const v = this.planOptions.escapeClearanceMil;
		return typeof v === 'number' && v > 0 ? v : 0;
	}

	/** 是否有底层可供换层走线（单面板时不能往 layer 2 出图） */
	get hasBottomLayer(): boolean {
		return this.copperLayers >= 2;
	}

	get allowViaInPad(): boolean {
		return this.planOptions.allowViaInPad === true;
	}

	// ── PathFinder 终局（__RB_PF__=1）────────────────────
	// 与协商「全或无」接受的本质差异：失败网先**软提交**意向路径（重叠在
	// 阶段内合法存在），每个重叠独立解决，阶段末统一清判。实测前提：
	// case9/12 的失败网单独都能布通，卡点纯是「谁占走廊」的联合收敛。

	pfTentative = new Set<string>();

	/**
	 * 导入网的可视图重解（真拉紧）：按 MST 逐边在「其它网铜皮」世界求
	 * 最短路。同层边中心直连（失败退避焊盘边界出线）；同层堵死且两端
	 * 都能底层接入时底层重试；跨层边（顶层 SMD ↔ 底层 SMD）走过孔
	 * 换层链 viaEdgeCandidate——原先带过孔的网整网跳过重解（拉紧菜单
	 * 「完全没有拉紧」的根源），现在逐边真实重布。更短（计过孔代价）
	 * 且 validatePrimsAgainst 全量复验通过才采纳，否则返回 null。
	 * 新落过孔即时入账 plannedVias（同网跨边 Hole to Hole 互查依赖），
	 * 未采纳在 finally 里整体回滚。
	 */
	/** 当前网重解未采纳的原因（resolveImportedNet 写入，诊断用） */
	resolveFail = '';
	/** 段级重解计数（solveViaRuns 累计，诊断用）：近直线跳过/尝试/采纳/无解/修复 */
	runStats = { skipped: 0, tried: 0, adopted: 0, noPath: 0, repaired: 0 };
}

installPlanMethods(PlanningEngine.prototype);
installOrderMethods(PlanningEngine.prototype);
installGeoMethods(PlanningEngine.prototype);
installRouteMethods(PlanningEngine.prototype);
installCleanMethods(PlanningEngine.prototype);
installGridMethods(PlanningEngine.prototype);
installNegotiateMethods(PlanningEngine.prototype);
installRerouteMethods(PlanningEngine.prototype);
installViaMethods(PlanningEngine.prototype);
installPostMethods(PlanningEngine.prototype);
installTightenMethods(PlanningEngine.prototype);
