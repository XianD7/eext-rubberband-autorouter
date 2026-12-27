#!/usr/bin/env node
/**
 * 编译 WASM 求解内核（MoonBit → wasm-linear-memory）
 *
 * 产物：wasm/rb-solver.wasm（仓库内，供离线测试/脚本加载）→ 拷到 dist/rb-solver.wasm（随包发布）
 *
 * 开发机不一定装了 MoonBit 工具链：moon 不在 PATH 时打印跳过并以 0 退出，
 * 不阻塞 `npm run build`。工具链（moon 0.1.20261218 / moonc 1.0.0-rc3）下载：
 * https://cli.moonbitlang.com/ … 或直接解压安装包到 ~/.moon。
 */
import { spawnSync } from 'child_process';
import * as fs from 'fs';
import * as path from 'path';
import { fileURLToPath } from 'url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const wasmDir = path.join(root, 'wasm');
const built = path.join(wasmDir, '_build', 'wasm', 'release', 'build', 'src', 'solver', 'solver.wasm');
const outRepo = path.join(wasmDir, 'rb-solver.wasm');
const outDist = path.join(root, 'dist', 'rb-solver.wasm');

// moon 可能在 PATH，也可能只装在 ~/.moon/bin（官方安装脚本默认位置）
const home = process.env.USERPROFILE || process.env.HOME || '';
const moonCandidates = [
	'moon',
	path.join(home, '.moon', 'bin', process.platform === 'win32' ? 'moon.exe' : 'moon'),
];
let moonCmd = null;
for (const cmd of moonCandidates) {
	const p = spawnSync(cmd, ['version'], { shell: cmd === 'moon', encoding: 'utf8' });
	if (!p.error && p.status === 0) { moonCmd = cmd; break; }
}
if (!moonCmd) {
	console.log('[build:wasm] 未找到 moon 工具链（PATH 与 ~/.moon/bin 均无），跳过 WASM 求解内核编译（沿用仓库内 wasm/rb-solver.wasm；引擎无 TS 回退）');
	process.exit(0);
}
const quote = (cmd) => (cmd === 'moon' ? cmd : `"${cmd}"`);
const build = spawnSync(quote(moonCmd), ['build', '--target', 'wasm', '--release'], {
	cwd: wasmDir,
	shell: true,
	encoding: 'utf8',
});
if (build.status !== 0) {
	console.error(build.stdout || '');
	console.error(build.stderr || '');
	console.error('[build:wasm] moon build 失败');
	process.exit(build.status || 1);
}
if (!fs.existsSync(built)) {
	console.error(`[build:wasm] 未找到产物 ${built}`);
	process.exit(1);
}
fs.mkdirSync(path.join(root, 'dist'), { recursive: true });
fs.copyFileSync(built, outRepo);
fs.copyFileSync(built, outDist);
const size = fs.statSync(built).size;
console.log(`[build:wasm] rb-solver.wasm ${size} bytes → wasm/rb-solver.wasm, dist/rb-solver.wasm`);
