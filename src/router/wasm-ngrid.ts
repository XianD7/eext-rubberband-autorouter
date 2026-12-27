/**
 * 全局协商网格（negotiated-grid）WASM 后端（rb_ng_* 导出封装）
 *
 * 与 `src/router/wasm-grid.ts` 同口径：WASM 未加载 / 未注册时 getNgridWasm() 为 null，
 * planning-engine 的 ngridSolver 直接返回 ok:false（无 TS 回退）。
 * 握手后由宿主注册：
 *   const router = createWasmNgridRouter(exports);
 *   const res = router.solve(req);
 * 结果为 NGResult。
 *
 * 输入受限时返回 null：
 *  - 任一焊盘缺 `shape`（旧闭包 pad 无法序列化，不做近似）；
 *  - 编码后超过 in_buf（4MB）；WASM 输出超过 out_buf（8MB）时 rb_ng_solve 返回 0；
 *  - WASM 解码失败 / 结果非法。
 * 已知差异（详见 src/router/wasm-ngrid-abi.ts 头部契约注释）：
 *  - isCancelled / log / debug 不生效（WASM 不读墙钟、不回调宿主、不输出日志）；
 *    确定性上限由 maxIter / maxExpand / maxTotalExpand 控制。
 */
import type { NGRequest, NGResult } from './wasm-ngrid-abi';
import {
	packNgRequest, unpackNgResult, mapNgResult,
	type PackedNgRequest,
} from './wasm-ngrid-abi';

export interface NgridWasmExports {
	memory: WebAssembly.Memory;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_ng_abi_version(): number;
	rb_ng_solve(): number;
}

export class WasmNgridRouter {
	/** 成功解码并返回结果的调用次数（诊断） */
	calls = 0;

	constructor(private readonly e: NgridWasmExports) {}

	private writeIn(data: Uint8Array): void {
		const cap = this.e.rb_in_cap();
		if (data.byteLength > cap) throw new Error(`ngrid wasm 输入 ${data.byteLength}B 超出缓冲 ${cap}B`);
		new Uint8Array(this.e.memory.buffer, this.e.rb_in_ptr(), data.byteLength).set(data);
	}

	private readOut(n: number): Uint8Array {
		if (!n) return new Uint8Array(0);
		return new Uint8Array(this.e.memory.buffer, this.e.rb_out_ptr(), n).slice();
	}

	/**
	 * 用 WASM 求解一次全局协商网格。
	 * 返回 null 表示本次不可用（缺 shape / 输入输出超限 / WASM 非法，宿主返回 ok:false）；
	 * 算法失败（empty bbox / grid too large）返回 ok:false 的 NGResult（含 reason）。
	 */
	solve(req: NGRequest): NGResult | null {
		try {
			const packed: PackedNgRequest | null = packNgRequest(req);
			if (!packed) return null;
			if (packed.bytes.byteLength > this.e.rb_in_cap()) return null;
			this.writeIn(packed.bytes);
			const n = this.e.rb_ng_solve();
			if (!n) return null;
			const raw = unpackNgResult(this.readOut(n));
			if (!raw) return null;
			const res = mapNgResult(raw, packed.netNames);
			if (!res) return null;
			this.calls++;
			return res;
		} catch {
			return null;
		}
	}
}

/** 从任意 WASM exports 构造路由器；缺少导出或版本不符返回 null */
export function createWasmNgridRouter(exports: unknown): WasmNgridRouter | null {
	const e = exports as Partial<NgridWasmExports> | null | undefined;
	if (!e || typeof e.rb_ng_solve !== 'function' || typeof e.rb_ng_abi_version !== 'function') return null;
	if (typeof e.rb_in_ptr !== 'function' || typeof e.rb_out_ptr !== 'function') return null;
	if (typeof e.rb_in_cap !== 'function' || typeof e.rb_out_cap !== 'function') return null;
	if (!e.memory) return null;
	try {
		if (e.rb_ng_abi_version() !== 1) return null;
	} catch {
		return null;
	}
	return new WasmNgridRouter(e as NgridWasmExports);
}

let current: WasmNgridRouter | null = null;

/** 注册全局协商网格 WASM 后端（Worker / 离线测试在 WASM 初始化后调用；null 注销） */
export function setNgridWasm(exports: any | null): void {
	if (!exports) {
		current = null;
		return;
	}
	current = createWasmNgridRouter(exports);
}

export function getNgridWasm(): WasmNgridRouter | null {
	return current;
}
