/**
 * Worker 源码内联与创建
 *
 * 构建时由 esbuild 插件 `inline-worker:planning` 把 Worker 入口打包成
 * 一段独立的 IIFE 字符串内联进主包，运行时通过 Blob URL 创建 Worker。
 * 这样扩展包只需要一个 dist/index.js，不依赖额外文件加载路径。
 */

import workerSource from 'inline-worker:planning';

export const PLANNING_WORKER_SOURCE: string = workerSource;

export function isWorkerSupported(): boolean {
	const g = globalThis as any;
	return typeof g.Worker === 'function' &&
		typeof g.Blob === 'function' &&
		typeof g.URL?.createObjectURL === 'function';
}

/**
 * 创建规划 Worker；环境不支持或创建失败时返回 null —— 调用方不得回退主线程同步求解
 * （WASM 同步求解会卡死编辑器/devtools 白屏），而是直接中止本次布线并报错。
 */
export function createPlanningWorker(): Worker | null {
	if (!isWorkerSupported()) return null;
	// 统一经 globalThis 取构造器：EDA 扩展主线程沙箱会遮蔽裸全局标识符
	// （2026-12-27 实测：isWorkerSupported 用 globalThis 判断通过，随后裸
	// `URL.createObjectURL` 抛 TypeError: Cannot read properties of undefined
	// (reading 'createObjectURL')，被 catch 后静默回退主线程同步计算 ——
	// WASM 同步求解卡死编辑器、devtools 白屏的直接原因）。不要写裸 URL/Blob/Worker。
	const g = globalThis as any;
	let url: string | null = null;
	try {
		url = g.URL.createObjectURL(new g.Blob([PLANNING_WORKER_SOURCE], { type: 'text/javascript' }));
		const worker: Worker = new g.Worker(url);
		// Worker 已开始加载，延迟释放 Blob URL
		setTimeout(() => {
			try { if (url) g.URL.revokeObjectURL(url); } catch { /* ignore */ }
		}, 10000);
		return worker;
	} catch (err) {
		if (url) {
			try { g.URL.revokeObjectURL(url); } catch { /* ignore */ }
		}
		console.warn('[RRouter] Worker 创建失败，回退主线程计算:', err);
		return null;
	}
}
