/**
 * 拉紧内核 WASM 后端（rb_tw_* 导出封装）
 *
 * 世界常驻 WASM 内存：
 *  - 任务开始 loadWorld() 载入全部条目（同时 WASM 侧给每组拍一份 orig 快照）；
 *  - 采纳新几何后 replaceGroup() 只更新该组当前条目，orig 快照不动
 *    （origSlack 的语义与 TS 侧 origItems 一致）；
 *  - 单段 tightenChain / tightenCandidate 只传图元、固定点和该 run 的原始几何。
 *
 * 拉紧内核固定为 WASM，没有 TS 回退：未加载时 getTightenWasm() 为 null，
 * runTightenJob 直接报错（离线夹具经 offline-wasm.ts 注册）。
 */
import type { RenderedPrim } from './planning-engine';
import type { Shape, FixedPt, WorldItem } from './tighten-core';
import {
	packTwWorld, packTwGroupReplace, packTwChain, unpackTwChain,
	TW_KIND, TwPrimLike, TwWorldItem, TwSlackEntry, TwChainReq,
} from './wasm-tighten-abi';

interface TightenWasmExports {
	memory: WebAssembly.Memory;
	rb_in_ptr(): number;
	rb_in_cap(): number;
	rb_out_ptr(): number;
	rb_out_cap(): number;
	rb_tw_abi_version(): number;
	rb_tw_load(): number;
	rb_tw_group_replace(): number;
	rb_tw_tighten_chain(): number;
	rb_tw_tighten_candidate(): number;
}

export interface TightenRunMeta {
	net: string;
	layer: number;
	width: number;
	/** 自身条目组（不参与校验），通常为 run:<id> */
	selfGroup: string;
	/** 跨调用共享 origSlack 缓存的键（同一 run 固定；缺省不缓存） */
	cacheKey?: number;
}

function toPrimLike(p: RenderedPrim): TwPrimLike {
	if (p.kind === 'line') return { kind: 'line', x1: p.x1 ?? 0, y1: p.y1 ?? 0, x2: p.x2 ?? 0, y2: p.y2 ?? 0 };
	return { kind: 'arc', cx: p.cx ?? 0, cy: p.cy ?? 0, r: p.r ?? 0, startAngle: p.startAngle ?? 0, sweep: p.sweep ?? 0 };
}

function fromPrimLike(p: TwPrimLike, net: string, layer: number): RenderedPrim {
	if (p.kind === 'line') return { kind: 'line', net, layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 };
	return { kind: 'arc', net, layer, cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep };
}

export class WasmTightenCore {
	private groupIds = new Map<string, number>();
	private netIds = new Map<string, number>();
	private nextGroup = 1;
	private nextNet = 1;
	/** 调用了多少次 tightenChain / tightenCandidate（诊断） */
	calls = 0;

	constructor(private readonly e: TightenWasmExports) {}

	private groupId(name: string | undefined): number {
		if (!name) return 0;
		let id = this.groupIds.get(name);
		if (id === undefined) { id = this.nextGroup++; this.groupIds.set(name, id); }
		return id;
	}

	private netId(name: string | undefined): number {
		if (!name) return -1;
		let id = this.netIds.get(name);
		if (id === undefined) { id = this.nextNet++; this.netIds.set(name, id); }
		return id;
	}

	private kindCode(kind: string): number {
		return (TW_KIND as Record<string, number>)[kind] ?? 0;
	}

	private writeIn(data: Uint8Array): void {
		const cap = this.e.rb_in_cap();
		if (data.byteLength > cap) throw new Error(`tighten wasm 输入 ${data.byteLength}B 超出缓冲 ${cap}B`);
		new Uint8Array(this.e.memory.buffer, this.e.rb_in_ptr(), data.byteLength).set(data);
	}

	private readOut(n: number): Uint8Array {
		if (!n) return new Uint8Array(0);
		return new Uint8Array(this.e.memory.buffer, this.e.rb_out_ptr(), n).slice();
	}

	private encodeItems(items: Array<Pick<WorldItem, 'shape' | 'net' | 'layer' | 'kind' | 'R0'>>, groupName: string): TwWorldItem[] {
		const gid = this.groupId(groupName);
		return items.map(it => ({
			shape: it.shape,
			groupId: gid,
			netId: this.netId(it.net),
			layer: it.layer === undefined ? -1 : it.layer,
			kind: this.kindCode(it.kind),
			R0: it.R0,
		}));
	}

	/** 载入完整世界（覆盖旧世界并重建每组 orig 快照） */
	loadWorld(items: Array<Pick<WorldItem, 'group' | 'shape' | 'net' | 'layer' | 'kind' | 'R0'>>): void {
		this.groupIds.clear();
		this.netIds.clear();
		this.nextGroup = 1;
		this.nextNet = 1;
		const encoded: TwWorldItem[] = items.map(it => ({
			shape: it.shape,
			groupId: this.groupId(it.group),
			netId: this.netId(it.net),
			layer: it.layer === undefined ? -1 : it.layer,
			kind: this.kindCode(it.kind),
			R0: it.R0,
		}));
		this.writeIn(packTwWorld(encoded));
		const n = this.e.rb_tw_load();
		if (n !== encoded.length) throw new Error(`tighten wasm loadWorld 失败（返回 ${n}，期望 ${encoded.length}）`);
	}

	/** 替换某组当前条目（采纳新几何后调用；orig 快照不变） */
	replaceGroup(groupName: string, items: Array<Pick<WorldItem, 'shape' | 'net' | 'layer' | 'kind' | 'R0'>>): void {
		const gid = this.groupId(groupName);
		const encoded = this.encodeItems(items, groupName);
		this.writeIn(packTwGroupReplace({ groupId: gid, items: encoded }));
		const n = this.e.rb_tw_group_replace();
		if (n !== encoded.length) throw new Error(`tighten wasm replaceGroup(${groupName}) 失败（返回 ${n}，期望 ${encoded.length}）`);
	}

	private chainCall(
		exportFn: () => number,
		run: TightenRunMeta,
		prims: RenderedPrim[],
		fixed: FixedPt[],
		opts: { taut: boolean; candidate?: boolean },
		orig: RenderedPrim[],
	): { prims: RenderedPrim[]; taut: boolean } | null {
		const slack: TwSlackEntry[] = [];
		const req: TwChainReq = {
			netId: this.netId(run.net),
			layer: run.layer,
			width: run.width,
			selfGroup: this.groupId(run.selfGroup),
			doTaut: opts.taut,
			candidate: opts.candidate,
			slack,
			fixed,
			prims: prims.map(toPrimLike),
			orig: orig.map(toPrimLike),
			cacheKey: run.cacheKey,
		};
		this.writeIn(packTwChain(req));
		const n = exportFn();
		if (!n) return null;
		const res = unpackTwChain(this.readOut(n));
		if (!res.ok) return null;
		this.calls++;
		return { prims: res.prims.map(p => fromPrimLike(p, run.net, run.layer)), taut: res.taut };
	}

	tightenChain(
		run: TightenRunMeta,
		prims: RenderedPrim[],
		fixed: FixedPt[],
		opts: { taut: boolean; candidate?: boolean },
		orig: RenderedPrim[],
	): { prims: RenderedPrim[]; taut: boolean } | null {
		return this.chainCall(() => this.e.rb_tw_tighten_chain(), run, prims, fixed, opts, orig);
	}

	tightenCandidate(
		run: TightenRunMeta,
		prims: RenderedPrim[],
		fixed: FixedPt[],
		orig: RenderedPrim[],
	): RenderedPrim[] | null {
		const res = this.chainCall(() => this.e.rb_tw_tighten_candidate(), run, prims, fixed, { taut: true }, orig);
		return res ? res.prims : null;
	}
}

let current: WasmTightenCore | null = null;

/** 由 Worker / 离线助手在 WASM 初始化后注册；null 注销（之后拉紧直接报错） */
export function setTightenWasm(exports: any | null): void {
	if (!exports || typeof exports.rb_tw_tighten_chain !== 'function' || typeof exports.rb_tw_load !== 'function') {
		current = null;
		return;
	}
	if (exports.rb_tw_abi_version?.() !== 1) {
		current = null;
		return;
	}
	current = new WasmTightenCore(exports as TightenWasmExports);
}

export function getTightenWasm(): WasmTightenCore | null {
	return current;
}
