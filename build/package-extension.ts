import fs from 'fs-extra';
import ignore from 'ignore';
import JSZip from 'jszip';
import path from 'path';

/**
 * 将多行字符串拆分成字符串数组
 *
 * @param str - 多行字符串
 * @returns 字符串数组
 */
function multiLineStrToArray(str: string): Array<string> {
	return str.split(/[\r\n]+/);
}

/**
 * 检查 UUID 是否合法
 *
 * @param uuid - UUID
 * @returns 是否合法
 */
function testUuid(uuid?: string): uuid is string {
	const regExp = /^[a-z0-9]{32}$/g;
	if (uuid && uuid !== '00000000000000000000000000000000') {
		return regExp.test(uuid.trim());
	} else {
		return false;
	}
}

/**
 * 获取正确的 UUID
 *
 * @param uuid - UUID
 * @returns UUID
 */
function fixUuid(uuid?: string): string {
	uuid = uuid?.trim() || undefined;
	if (testUuid(uuid)) {
		return uuid.trim();
	} else {
		return crypto.randomUUID().replaceAll('-', '');
	}
}

function escapeRegExp(s: string): string {
	return s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
}

/**
 * 打包版本号
 *
 * - 正式打包（`npm run build` / `npm run package`）：直接使用 extension.json 的 version，
 *   不改版本号 —— 正式发布时由人工改 extension.json 的版本。
 * - 测试打包（`npm run build:dev`，传 `--dev`）：基础版本 + `-月日时分`（-MMDDHHmm），
 *   e.g. `0.0.205-12262330`，避免测试包与正式包撞版本、便于区分真机装的是哪次构建。
 *
 * 版本内容替换在内存里完成（不写回源文件），替换目标：
 *   - extension.json 的 version
 *   - dist/index.js 里 esbuild 内联的 `var version = "x.y.z"`（运行时「关于」/进度窗显示）
 *   - iframe 的 `__RB_VERSION__` 占位符
 *   - .eext 文件名
 */
function packVersionOf(baseVersion: string): string {
	const pad2 = (n: number): string => String(n).padStart(2, '0');
	const now = new Date();
	const stamp = `${pad2(now.getMonth() + 1)}${pad2(now.getDate())}${pad2(now.getHours())}${pad2(now.getMinutes())}`;
	return `${baseVersion}-${stamp}`;
}

/**
 * 主逻辑方法
 */
function main() {
	const root = path.resolve(__dirname, '..');
	const extensionPath = path.join(root, 'extension.json');
	const extensionConfig: any = JSON.parse(fs.readFileSync(extensionPath, { encoding: 'utf-8' }));
	if (!testUuid(extensionConfig.uuid)) {
		const newExtensionConfig = { ...extensionConfig };
		// @ts-ignore
		delete newExtensionConfig.default;
		newExtensionConfig.uuid = fixUuid(extensionConfig.uuid);
		fs.writeJsonSync(extensionPath, newExtensionConfig, { spaces: '\t', EOL: '\n', encoding: 'utf-8' });
		extensionConfig.uuid = newExtensionConfig.uuid;
	}
	const baseVersion = String(extensionConfig.version);
	const isDev = process.argv.includes('--dev');
	const packVersion = isDev ? packVersionOf(baseVersion) : baseVersion;
	const filepathListWithoutFilter = fs.readdirSync(__dirname + '/../', { encoding: 'utf-8', recursive: true });
	const edaignoreListWithoutResolve = multiLineStrToArray(fs.readFileSync(__dirname + '/../.edaignore', { encoding: 'utf-8' }));
	const edaignoreList: Array<string> = [];
	for (const edaignoreLine of edaignoreListWithoutResolve) {
		if (edaignoreLine.endsWith('/') || edaignoreLine.endsWith('\\')) {
			edaignoreList.push(edaignoreLine.slice(0, edaignoreLine.length - 1));
		} else {
			edaignoreList.push(edaignoreLine);
		}
	}
	const edaignore = ignore().add(edaignoreList);
	const filepathListWithoutResolve = edaignore.filter(filepathListWithoutFilter);
	const fileList: Array<string> = [];
	const folderList: Array<string> = []; // 无用数据
	for (const filepath of filepathListWithoutResolve) {
		if (fs.lstatSync(filepath).isFile()) {
			fileList.push(filepath.replace(/\\/g, '/'));
		} else {
			folderList.push(filepath.replace(/\\/g, '/'));
		}
	}

	const zip = new JSZip();
	for (const file of fileList) {
		// 包内 extension.json 的 version 换成带时间戳的打包版本
		if (file === 'extension.json') {
			zip.file(file, JSON.stringify({ ...extensionConfig, version: packVersion }, null, '\t') + '\n');
			continue;
		}
		// 运行时显示的版本来自 esbuild 内联的 extension.json.version
		if (file === 'dist/index.js') {
			const source = fs.readFileSync(path.join(root, file), { encoding: 'utf-8' });
			const replaced = source.replace(
				new RegExp(`(var version = )"${escapeRegExp(baseVersion)}"`),
				`$1"${packVersion}"`,
			);
			if (isDev && replaced === source) {
				console.warn(`[package] 警告：dist/index.js 未找到内联版本号 "${baseVersion}"，运行时显示的版本不会带打包时间戳`);
			}
			zip.file(file, replaced);
			continue;
		}
		// 把版本号写进内联框架 HTML，弹窗打开第一帧就能显示
		if (file === 'iframe/params.html' || file === 'iframe/progress.html') {
			const content = fs.readFileSync(path.join(root, file), { encoding: 'utf-8' })
				.replace(/__RB_VERSION__/g, packVersion);
			zip.file(file, content);
			continue;
		}
		zip.file(file, fs.createReadStream(path.join(root, file)));
	}

	const outName = `${extensionConfig.name}_v${packVersion}.eext`;
	const outPath = path.join(__dirname, 'dist', outName);
	zip.generateNodeStream({ type: 'nodebuffer', streamFiles: true }).pipe(fs.createWriteStream(outPath));
	console.log(`[package] ${outPath}${isDev ? `（测试包：${baseVersion} + ${packVersion.slice(baseVersion.length + 1)}）` : ''}`);
}

main();
