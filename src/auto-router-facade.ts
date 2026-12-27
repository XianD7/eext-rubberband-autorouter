/**
 * AutoRouterFacade - 布线门面
 *
 * 负责：
 *  - 参数弹窗（用户自定义布线参数）
 *  - 进度弹窗（实时日志 / 统计 / 手动停止）
 *  - 驱动 TopologicalRouter（EDA 读写 + Worker 规划）
 */

import * as extensionConfig from '../extension.json';
import { TopologicalRouter } from './router/topological-router';
import { fetchDRCRules, deriveDefaultOptions, DRCRules } from './router/drc-rules';
import { DialogBridge } from './ui/dialog-bridge';
import { RROUTER_SOLVER, WASM_FALLBACK_TO_TS } from './router/solver-config';
import { Logger } from './utils/logger';
import { showInfo, showSuccess, showError, showWarning } from './utils/toast';
import {
	normalizeRouterOptions,
	RouterUiOptions,
	RouteStats,
	BoardInspection,
} from './types/router-params';

const PARAMS_ID = 'params' as const;
const PROGRESS_ID = 'progress' as const;

/** 当前编辑器显示语言：'zh' | 'en'（弹窗内的 hover 提示按这个选文案） */
async function currentUiLang(): Promise<'zh' | 'en'> {
	try {
		const cur = await (eda as any)?.sys_I18n?.getCurrentLanguage?.();
		if (typeof cur === 'string' && cur) return cur.toLowerCase().startsWith('zh') ? 'zh' : 'en';
	} catch { /* ignore */ }
	try {
		const nav = (globalThis as any)?.navigator?.language;
		if (typeof nav === 'string' && nav) return nav.toLowerCase().startsWith('zh') ? 'zh' : 'en';
	} catch { /* ignore */ }
	return 'zh';
}

export class AutoRouterFacade {
	private router: TopologicalRouter | null = null;
	private bridge = new DialogBridge();
	private logger = new Logger('[RRouter]');
	private busy = false;
	private progressVisible = false;
	/** 本轮启动/运行中是否收到过停止（含未进入 router.route 前就关窗/点停止） */
	private pendingCancel = false;
	/** 最近一次使用的参数：重新布线 / 再次打开设置时复用 */
	private lastOptions: RouterUiOptions | null = null;
	/** 弹窗语言（打开进度窗前按编辑器当前语言设置） */
	private uiLang: 'zh' | 'en' = 'zh';

	isBusy(): boolean {
		return this.busy;
	}

	/** 菜单入口：读取 DRC 默认值并打开参数弹窗 */
	async openSettings(): Promise<void> {
		// 扩展 console 日志：打开参数窗时就打印当前求解内核配置，一眼确认编译开关/回退状态
		console.log(`[RRouter] [WASM] 打开参数窗：RROUTER_SOLVER=${RROUTER_SOLVER}，WASM_FALLBACK_TO_TS=${WASM_FALLBACK_TO_TS}`);
		if (this.busy) {
			await this.showProgress();
			return;
		}
		const uiLang = await currentUiLang();

		let drcDefaults: RouterUiOptions;
		let drc: DRCRules;
		let inspection: BoardInspection | null = null;
		try {
			// DRC 与板级信息（层/网络清单）并行读取：参数窗打开即可展示可选项
			[drc, inspection] = await Promise.all([
				fetchDRCRules((message, level) => this.logLine(message, level)),
				this.ensureRouter().inspectBoard().catch(() => null),
			]);
			drcDefaults = deriveDefaultOptions(drc);
		} catch {
			drc = await fetchDRCRules();
			drcDefaults = deriveDefaultOptions(drc);
		}

		await new Promise<void>((resolve) => {
			void this.bridge.open(
				PARAMS_ID,
				'/iframe/params.html',
				372, // 与进度窗口同宽（原 880）：设置/网络改 tab 切换，避免遮挡画布
				600, // 精简文案后设置页完整显示无滚动条
				'橡皮筋自动布线 · 布线',
				{
					onReady: (send) => {
						send({
							type: 'defaults',
							lang: uiLang,
							options: this.lastOptions ?? drcDefaults,
							drc: {
								traceWidthMil: drc.traceWidthMil,
								trackToTrackMil: drc.trackToTrackMil,
								trackToPadMil: drc.trackToPadMil,
								trackToBoardMil: drc.trackToBoardMil,
							},
							layers: inspection?.layers ?? null,
							nets: inspection?.nets ?? null,
						});
					},
					onMessage: (msg) => {
						if (msg.type === 'run') {
							const options = normalizeRouterOptions(msg.options);
							void this.bridge.close(PARAMS_ID);
							resolve();
							void this.startRouting(options);
						} else if (msg.type === 'cancel' || msg.type === 'close') {
							void this.bridge.close(PARAMS_ID);
							resolve();
						}
					},
					onBeforeClose: () => {
						this.bridge.forget(PARAMS_ID);
						resolve();
					},
				},
			).catch((err) => {
				showError('无法打开参数弹窗：' + (err instanceof Error ? err.message : String(err)));
				resolve();
			});
		});
	}

	/** 已打开进度窗口时，把窗口带到前台 */
	async showProgress(): Promise<void> {
		if (this.progressVisible) {
			await this.bridge.focus(PROGRESS_ID);
		}
	}

	cancel(): void {
		this.pendingCancel = true;
		this.router?.cancel();
	}

	private async startRouting(options: RouterUiOptions): Promise<void> {
		if (this.busy) return;
		this.busy = true;
		this.pendingCancel = false;
		this.lastOptions = options;
		this.uiLang = await currentUiLang();
		console.log(`[RRouter] [WASM] 布线启动：RROUTER_SOLVER=${RROUTER_SOLVER}，WASM_FALLBACK_TO_TS=${WASM_FALLBACK_TO_TS}（v${extensionConfig.version}）`);
		showInfo('橡皮筋自动布线：开始布线');

		// 进度窗口已存在时直接复用（避免关闭重开导致运行中被 onBeforeClose 取消）
		if (this.progressVisible && this.bridge.isOpen(PROGRESS_ID)) {
			this.bridge.send(PROGRESS_ID, this.beginMessage(options));
			await this.bridge.focus(PROGRESS_ID);
		} else {
			await this.openProgress(options);
		}

		const router = this.ensureRouter();
		if (this.pendingCancel) {
			// 进度窗打开/聚焦期间用户已点停止或关闭窗口：不再启动 Worker / WASM 实例
			this.logger.warn('布线已停止');
			this.bridge.send(PROGRESS_ID, {
				type: 'done',
				summary: { totalNets: 0, routedNets: 0, failedNets: 0, totalPads: 0, routedPads: 0, segments: 0, vias: 0, elapsedMs: 0, cancelled: true, failed: [] },
			});
			this.busy = false;
			return;
		}
		try {
			const summary = await router.route(options);
			this.bridge.send(PROGRESS_ID, { type: 'done', summary });
			if (summary.cancelled) {
				showWarning(`布线已停止：${summary.routedNets}/${summary.totalNets} 个网络`);
			} else if (summary.failedNets === 0) {
				showSuccess(`布线完成：${summary.routedNets}/${summary.totalNets} 个网络`);
			} else {
				showWarning(`布线完成：${summary.routedNets}/${summary.totalNets} 个网络，${summary.failedNets} 个失败`);
			}
		} catch (err) {
			const msg = err instanceof Error ? err.message : String(err);
			this.logger.error('布线失败: ' + msg);
			showError('布线失败：' + msg);
			this.bridge.send(PROGRESS_ID, { type: 'error', message: msg });
		} finally {
			this.busy = false;
		}
	}

	/**
	 * 路由器在门面生命周期内复用：它保存上一轮写入画布的图元 ID，
	 * 重新布线时先精确清理这些图元，避免把旧走线当成静态障碍。
	 */
	private ensureRouter(): TopologicalRouter {
		if (!this.router) {
			this.router = new TopologicalRouter(
				(progress) => {
					this.bridge.send(PROGRESS_ID, {
						type: 'progress',
						percentage: progress.percentage,
						message: progress.message,
						stage: progress.stage,
					});
				},
				(message, level) => {
					this.logLine(message, level);
					if (this.shouldShowLogInDialog(message, level)) {
						this.bridge.send(PROGRESS_ID, {
							type: 'log',
							level,
							message,
							time: Date.now(),
						});
					}
					this.forwardSolverState(message);
				},
				(stats) => {
					this.bridge.send(PROGRESS_ID, { type: 'stats', stats });
				},
			);
		}
		return this.router;
	}

	/** 把求解内核状态同步到进度窗的常驻状态条（不受日志滚动/清空影响） */
	private lastSolverState: { state: 'wasm' | 'failed' | 'ts'; fallbackAllowed: boolean } | null = null;
	private forwardSolverState(message: string): void {
		let state: 'wasm' | 'failed' | 'ts' | null = null;
		if (message.includes('求解内核：已加载启用') || message.includes('求解内核已启用')) state = 'wasm';
		else if (message.includes('求解内核：读不到') || message.includes('求解内核：加载失败') || message.includes('求解内核未启用')) state = 'failed';
		else if (message.includes('求解内核：TS')) state = 'ts';
		if (!state) return;
		this.lastSolverState = { state, fallbackAllowed: state === 'wasm' ? true : WASM_FALLBACK_TO_TS };
		this.sendSolverState();
	}
	/** 进度窗就绪/重开时补发最近一次内核状态（否则 begin 会把它覆盖回「检测中…」） */
	private sendSolverState(): void {
		if (!this.lastSolverState) return;
		this.bridge.send(PROGRESS_ID, { type: 'solver', ...this.lastSolverState });
	}

	private beginMessage(options: RouterUiOptions): Record<string, unknown> {
		return {
			type: 'begin',
			version: extensionConfig.version,
			lang: this.uiLang,
			options,
			startedAt: Date.now(),
			stats: this.emptyStats(),
		};
	}

	private async openProgress(options: RouterUiOptions): Promise<void> {
		this.progressVisible = true;
		try {
			await this.bridge.open(
				PROGRESS_ID,
				'/iframe/progress.html',
				372, // 原 620：收窄 40%，stats 改 3×2 网格
				560,
				'橡皮筋自动布线 · 进度',
				{
					onReady: (send) => {
						send(this.beginMessage(options));
						// 若路由已先把内核状态推进来（iframe 尚未就绪时丢失），补发一次
						if (this.lastSolverState) send({ type: 'solver', ...this.lastSolverState });
					},
					onMessage: (msg) => {
						if (msg.type === 'cancel') {
							this.cancel();
						} else if (msg.type === 'close') {
							// 关闭窗口 = 同步停止布线（安全停止，已写入走线保留）；
							// 否则布线会在无 UI 的后台继续跑（用户实测反馈）
							if (this.busy) this.cancel();
							else this.router?.releaseWorker();  // 空闲关窗：terminate 常驻 Worker，防止泄漏
							this.progressVisible = false;
							void this.bridge.close(PROGRESS_ID);
						} else if (msg.type === 'rerun') {
							if (!this.busy && this.lastOptions) {
								void this.startRouting(this.lastOptions);
							}
						} else if (msg.type === 'openSettings') {
							if (!this.busy) void this.openSettings();
						}
					},
					onBeforeClose: () => {
						this.progressVisible = false;
						this.bridge.forget(PROGRESS_ID);
						if (this.busy) this.cancel();
						else this.router?.releaseWorker();  // 标题栏 X 关窗：空闲时释放常驻 Worker
					},
				},
			);
		} catch (err) {
			this.progressVisible = false;
			// 进度窗口失败不阻断布线；用 Toast 兜底
			this.logger.warn('进度窗口打开失败: ' + (err instanceof Error ? err.message : String(err)));
		}
	}

	private emptyStats(): RouteStats {
		return {
			totalNets: 0,
			routedNets: 0,
			failedNets: 0,
			totalPads: 0,
			routedPads: 0,
			segments: 0,
			vias: 0,
			elapsedMs: 0,
		};
	}

	private logLine(message: string, level: string): void {
		if (level === 'error') this.logger.error(message);
		else if (level === 'warn') this.logger.warn(message);
		else if (level === 'success') this.logger.success(message);
		else this.logger.info(message);
	}

	/**
	 * 进度窗运行日志过滤：只把关键/汇总/告警发给弹窗，逐网/逐段/逐图元的
	 * 过程日志只留在 console（用户要求：弹窗只保留必须的关键日志，减少刷屏）。
	 * error / success 全保留；warn 去掉已知的过程性噪声；info 只保留白名单。
	 */
	private shouldShowLogInDialog(message: string, level: string): boolean {
		if (level === 'error' || level === 'success') return true;
		if (/^\[pad-debug\]|^\[段诊断\]|^\[拉紧诊断\]|^\[审计|^\[prof\]|^\[grid-debug\]|^\[via-|^\[neg\]|^\[bypass\]|^\[blockers\]|^\[lane\]|^\[bundle\]|^\[pf-zone\]|^\[ngrid\] .*(提交复核|撤回|回滚|预算见底)/.test(message)) return false;
		if (/^网络 .*: .*未找到路径|^互检违规:|^撕毁 .* 重试$|^成组重布：.*(拆除|仍失败|重布 .* 失败)|^终检: 过孔|已清理网络 .* 的 .* 个残留图元|^画布核对|^写入 .* 个图元创建失败|^过孔兜底 .*：|^拥挤协商：|^PathFinder(\(zone\))? 第 |^拥挤协商第 |^净化 |^收尾剪枝 |^优化未采纳|^网络 .* 优化未采纳|^冲突消除：.*(总长|无改善)|^借道：|^hoist：|^网络 .* (由网格抢救布通|由网格兜底布通|通过过孔换层|走底层布通|换端点备选)|^净化 /.test(message)) return false;
		if (level === 'warn') return true;
		// info：只保留阶段/汇总/状态类关键日志
		return /^\[耗时\]|DRC 规则|找到 \d+ 个网络|解析完成|静态障碍|铜层数|按设置排除|重新布线：已清理|已清理 \d+ 个网络的|规划引擎|求解内核|\[WASM\]|首轮快扫完成|轮结束|首轮快扫|尾部|撕毁重布|成组重布|最终优化|冲突消除：时间预算|形态优化|后处理：|段级重解：|重解未采纳|后处理失败|收尾|终审|终检|委托|DRC 复核|DRC 违规归属|混合修复|网络顺序（|补充 \d+ 个无网络焊盘|并排焊盘|静态世界剔除|\[ngrid\] (全局协商网格收尾|求解 )|清判|重解阶段|有 \d+ 次回写失败|已停止|已开始|参数：|回退到主线程|Web Worker|仅使用顶层|时间预算用尽|预算/.test(message);
	}
}
