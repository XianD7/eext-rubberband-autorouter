/**
 * 离线（Node 测试 / bench / scripts）WASM 内核注册助手
 *
 * 生产环境由 Worker 的 `init-wasm` 消息注册五组内核；离线脚本直接调用
 * PlanningEngine / gridRoute / runTightenJob 时没有 Worker 握手，需要自己
 * 读 `wasm/rb-solver.wasm` 并注册 —— 求解内核固定 WASM，没有任何 TS 回退。
 *
 * 纯模块（不 import Node / eda），字节由调用方读入后传入。
 * 每次调用都会基于传入字节新建独立实例（bench 的 fresh-module 隔离不受影响），
 * 调用方应传入新副本的字节（如 `new Uint8Array(fs.readFileSync(...))`）。
 */
import { instantiateWasmSolver } from './wasm-solver';
import { setPathSolver } from './path-solver';
import { setTightenWasm } from './wasm-tighten';
import { setGridWasm } from './wasm-grid';
import { setNgridWasm } from './wasm-ngrid';
import { setGeoWasm } from './wasm-geo';

/** 用 WASM 字节注册五组内核（可见图求解 / 拉紧 / 网格 / 协商网格 / 几何批处理）；失败返回 false */
export async function initOfflineWasm(bytes: Uint8Array): Promise<boolean> {
	const solver = await instantiateWasmSolver(bytes);
	if (!solver) return false;
	const ex = solver.exports as any;
	setTightenWasm(ex);
	setGridWasm(ex);
	setNgridWasm(ex);
	setGeoWasm(ex);
	setPathSolver(async (req) => solver.solve(req));
	return true;
}
