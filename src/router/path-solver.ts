/**
 * 求解器注入点
 *
 * 布线求解（可视图切点图 + Dijkstra）固定走 WASM 内核（`rb_solve`）。
 * 外部引擎通过这里注册，替换掉**核心求解层** —— 但**不接管**上游裁剪
 * （管道探测 / 走廊剪枝）与下游净距复验，那两层留在 TS。
 *
 * 为什么切在 solveMulti 而不是 routeBetweenEndpointsImpl：
 * - routeBetweenEndpointsImpl 是分级的 —— 先管道级子集求解，失败再走廊级
 *   150/500 逐级放宽。外部求解器若接管整个入口，就得一次吃全量圆，
 *   既丢掉分级重试，O(n²) 建图也全量做。切在 solveMulti 则每一级都
 *   走同一套 WASM 内核，语义与分级重试完全一致。
 * - 下游的 validatePrimsWithGrid 留在 TS，保证判定口径一致。
 *
 * 为什么放在独立文件：visibility-router 是纯几何模块，不该知道 WASM 的存在；
 * 独立文件切断 visibility-router ↔ wasm-solver 的循环依赖
 * （下面全是 `import type`，编译后被擦除，不产生运行时循环）。
 * 求解内核固定 WASM，没有 TS 回退实现：未注册/失败/异常一律判无解。
 */
import type { CandidateRouteResult, RouteEndpoint } from './visibility-router';
import type { RBObstacle, RBPrimitive } from './rubberband-engine';

/** 外部求解器的输入（已按当前级别裁剪好的候选圆子集） */
export interface PathSolveRequest {
	srcCands: RouteEndpoint[];
	dstCands: RouteEndpoint[];
	/** 参与建图与碰撞的圆（已按 TS 的 canonicalSort 排序，不得重排） */
	obstacles: RBObstacle[];
	/** 当前网络（用于同网判定；skip 标志由宿主侧算好） */
	net: string;
	/** x 序扫描截断距离（TS 的 __RB_VR_REACH__，默认 800） */
	reach: number;
	/** 单次求解时间预算（毫秒） */
	budgetMs: number;
	/** 是否允许内公切线（TS 的 __RB_VR_INNER__） */
	allowInnerTangent: boolean;
}

/** 外部求解器签名：返回 ok=false 表示本次无解（直接判无解，无 TS 回退） */
export type PathSolver = (req: PathSolveRequest) => Promise<CandidateRouteResult>;

let current: PathSolver | null = null;

/** 注册外部求解器；传 null 注销（注销后求解直接判无解） */
export function setPathSolver(solver: PathSolver | null): void {
	current = solver;
}

/** 取当前注册的外部求解器（无则 null） */
export function getPathSolver(): PathSolver | null {
	return current;
}

export type { CandidateRouteResult, RouteEndpoint, RBObstacle, RBPrimitive };
