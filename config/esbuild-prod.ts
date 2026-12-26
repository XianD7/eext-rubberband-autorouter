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
		// WASM 求解内核产物（`npm run build:wasm` 由 MoonBit 源码编译）：
		// 仓库内 wasm/rb-solver.wasm 存在则同步到 dist/ 随扩展包发布；
		// dist/ 由 .gitignore 排除，是纯构建产物。
		// 不存在时也不报错 —— RROUTER_SOLVER='wasm' 时引擎自动回退 TS 求解器。
		// 注意：不在这里调用 moon 编译（开发机不一定有 MoonBit 工具链，见 build:wasm）。
		const wasmSrc = path.resolve(process.cwd(), 'wasm', 'rb-solver.wasm');
		const wasmOut = path.resolve(process.cwd(), 'dist', 'rb-solver.wasm');
		if (fs.existsSync(wasmSrc)) {
			fs.mkdirSync(path.dirname(wasmOut), { recursive: true });
			if (!fs.existsSync(wasmOut) || fs.statSync(wasmSrc).mtimeMs > fs.statSync(wasmOut).mtimeMs) {
				fs.copyFileSync(wasmSrc, wasmOut);
			}
			console.log(`[build] WASM 求解内核已就位: ${wasmOut}`);
		} else {
			console.log('[build] 未找到 wasm/rb-solver.wasm —— RROUTER_SOLVER=wasm 时回退 TS 求解器');
		}
		process.exit();
	}
})();
