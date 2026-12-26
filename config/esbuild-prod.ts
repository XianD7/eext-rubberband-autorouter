import esbuild from 'esbuild';
import * as fs from 'fs';
import * as path from 'path';

import common from './esbuild-common';

(async () => {
	const ctx = await esbuild.context(common);
	if (process.argv.includes('--watch')) {
		await ctx.watch();
	} else {
		await ctx.rebuild();
		// WASM 求解内核产物（由 MoonBit 侧按 docs/WASM-SOLVER-ABI.md 编译）：
		// 存在则随扩展包发布，编译期开关 RROUTER_SOLVER='wasm' 时可用；
		// 不存在时也不报错 —— 引擎自动回退 TS 求解器。
		// 注意：不自动调用 moon 编译（开发机不一定有 MoonBit 工具链）。
		const wasmOut = path.resolve(process.cwd(), 'dist', 'rb-solver.wasm');
		if (fs.existsSync(wasmOut)) {
			console.log(`[build] WASM 求解内核已就位: ${wasmOut}`);
		} else {
			console.log('[build] 未找到 dist/rb-solver.wasm —— RROUTER_SOLVER=wasm 时回退 TS 求解器');
		}
		process.exit();
	}
})();
