/**
 * 几何批处理 WASM 后端（rb_geo_* 导出封装）
 *
 * 宿主调用点：planning-engine 的 countPadViolations / netCopperConnected。
 * 未注册 / 版本不符 / 超缓冲 / 非法输出一律返回 null，调用方按保守判定处理
 * （焊盘违规计为 1、连通判为 false），不提供 TS 回退。
 */
import {
	packGeoPadViolationsRequest, packGeoCopperConnectedRequest, unpackGeoResult,
	GEO_ABI_VERSION,
	type GeoPrimInput, type GeoPadInput, type GeoViaInput,
} from './wasm-geo-abi';

export interface GeoWasmExports {
	memory: WebAssembly.Memory;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_geo_abi_version(): number;
	rb_geo_pad_violations(): number;
	rb_geo_copper_connected(): number;
}

export class WasmGeoRouter {
	/** 成功调用次数（诊断） */
	calls = 0;

	constructor(private readonly e: GeoWasmExports) {}

	private call(pack: () => Uint8Array, fn: () => number): number | null {
		try {
			const bytes = pack();
			const cap = this.e.rb_in_cap();
			if (bytes.byteLength > cap) return null;
			new Uint8Array(this.e.memory.buffer, this.e.rb_in_ptr(), bytes.byteLength).set(bytes);
			const n = fn();
			if (!n || n > this.e.rb_out_cap()) return null;
			const raw = new Uint8Array(this.e.memory.buffer, this.e.rb_out_ptr(), n).slice();
			const value = unpackGeoResult(raw);
			if (value === null) return null;
			this.calls++;
			return value;
		} catch {
			return null;
		}
	}

	padViolations(prims: GeoPrimInput[], pads: GeoPadInput[], halfW: number, trackToPad: number): number | null {
		return this.call(
			() => packGeoPadViolationsRequest(prims, pads, halfW, trackToPad),
			() => this.e.rb_geo_pad_violations(),
		);
	}

	copperConnected(prims: GeoPrimInput[], pads: GeoPadInput[], vias: GeoViaInput[], width: number): boolean | null {
		const v = this.call(
			() => packGeoCopperConnectedRequest(prims, pads, vias, width),
			() => this.e.rb_geo_copper_connected(),
		);
		return v === null ? null : v !== 0;
	}
}

/** 从任意 WASM exports 构造路由器；缺少导出或版本不符返回 null */
export function createWasmGeoRouter(exports: unknown): WasmGeoRouter | null {
	const e = exports as Partial<GeoWasmExports> | null | undefined;
	if (!e || typeof e.rb_geo_pad_violations !== 'function' || typeof e.rb_geo_copper_connected !== 'function') return null;
	if (typeof e.rb_geo_abi_version !== 'function') return null;
	if (typeof e.rb_in_ptr !== 'function' || typeof e.rb_out_ptr !== 'function') return null;
	if (typeof e.rb_in_cap !== 'function' || typeof e.rb_out_cap !== 'function') return null;
	if (!e.memory) return null;
	try {
		if (e.rb_geo_abi_version() !== GEO_ABI_VERSION) return null;
	} catch {
		return null;
	}
	return new WasmGeoRouter(e as GeoWasmExports);
}

let current: WasmGeoRouter | null = null;

export function setGeoWasm(exports: any | null): void {
	if (!exports) {
		current = null;
		return;
	}
	current = createWasmGeoRouter(exports);
}

export function getGeoWasm(): WasmGeoRouter | null {
	return current;
}
