///|
/// 全局协商网格 ABI 导出层（rb_ng_*，与 rb_solve / rb_gr_* / rb_tw_* 共用 in_buf/out_buf）
///
/// 契约布局定义在 `src/router/wasm-ngrid-abi.ts`；改动任一字段必须同步另一侧。
///
/// 请求头 208 字节（小端）：
///   0 u32 magic = 0x3152474E ('NGR1'), 4 u32 version = 1,
///   8 u32 flags（bit0 viaInPad）, 12 u32 layerCount,
///   16 maxIter, 20 maxExpand, 24 maxEscalate, 28 maxNodes,
///   32 padCount, 36 netCount, 40 participantCount, 44 fixedCount, 48 staticCount,
///   52 netPadRefCount, 56/60 保留,
///   64 f64 cell, 72 viaCost, 80 maxTotalExpand, 88 fixedPenalty, 96 maxCell,
///   104..199 f64 rules[12]（trkTrk,trkPad,trkHoleExtra,trkVia,viaVia,viaViaSame,
///       viaPad,viaPadSame,viaHoleExtra,staticTrkExtra,staticViaExtra,slack）,
///   200..207 保留
/// 请求体依次：pads(80B×N)、nets(8B×N)+扁平 padId(4B×N)、participants(8B×N)、
///   fixed（24B 头 + seg 40B×N + via 16B×N，顺序变长）、statics(72B×N)
/// 结果头 96 字节：magic,version,ok,reason,iterations,converged,
///   routedCount,failedCount,escalatedCount,chainCount,viaCount,pointCount,W,H,
///   两个保留 u32 + f64 expansions(64) + f64 cell(72) + 保留
/// 结果体：routed(24B×N)、chains(16B×N)、points(16B×N)、vias(16B×N)、
///   failed(i32×N)、escalated(i32×N)
let ng_magic : Int = 0x3152474E

///|
let ng_version : Int = 1

///|
let ng_req_header : Int = 208

///|
let ng_res_header : Int = 96

///|
let ng_pad_stride : Int = 80

///|
let ng_net_stride : Int = 8

///|
let ng_part_stride : Int = 8

///|
let ng_fixed_header : Int = 24

///|
let ng_fixed_seg_stride : Int = 40

///|
let ng_fixed_via_stride : Int = 16

///|
let ng_static_stride : Int = 72

///|
let ng_routed_stride : Int = 24

///|
let ng_chain_stride : Int = 16

///|
let ng_point_stride : Int = 16

///|
let ng_via_stride : Int = 16

///|
#export_name("rb_ng_abi_version")
pub fn rb_ng_abi_version() -> Int {
  ng_version
}

///|
/// 检查 off + n * stride 不超过缓冲容量（n 为负或过大时拒绝）
fn ng_room(off : Int, n : Int, stride : Int, cap : Int) -> Bool {
  if n < 0 || stride <= 0 {
    return false
  }
  if n > cap / stride {
    return false
  }
  off + n * stride <= cap
}

///|
/// 从 in_buf 解码请求；非法返回 None（宿主按「本次不可用」回退 TS）
fn ng_decode(base : Int, cap : Int) -> NgParsed? {
  if ng_req_header > cap {
    return None
  }
  if load_u32(base) != ng_magic || load_u32(base + 4) != ng_version {
    return None
  }
  let flags = load_u32(base + 8)
  let layer_count = load_u32(base + 12)
  let max_iter = load_u32(base + 16)
  let max_expand = load_u32(base + 20)
  let max_escalate = load_u32(base + 24)
  let max_nodes = load_u32(base + 28)
  let pad_count = load_u32(base + 32)
  let net_count = load_u32(base + 36)
  let part_count = load_u32(base + 40)
  let fixed_count = load_u32(base + 44)
  let static_count = load_u32(base + 48)
  let net_pad_ref_count = load_u32(base + 52)
  if pad_count < 0 || net_count < 0 || part_count < 0 || fixed_count < 0 ||
    static_count < 0 || net_pad_ref_count < 0 ||
    (net_count == 0 && pad_count > 0) {
    return None
  }
  let cell = load_f64(base + 64)
  let via_cost = load_f64(base + 72)
  let max_total = load_f64(base + 80)
  let fixed_penalty = load_f64(base + 88)
  let max_cell = load_f64(base + 96)
  let mut off = ng_req_header
  if !ng_room(off, pad_count, ng_pad_stride, cap) {
    return None
  }
  let pads : Array[NgPad] = []
  for _ in 0..<pad_count {
    let shape_kind = load_u32(base + off + 68)
    let net_id = load_u32(base + off + 64)
    if shape_kind < 0 || shape_kind > 4 || net_id < 0 || net_id >= net_count {
      return None
    }
    pads.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      extent: load_f64(base + off + 16),
      hole_d: load_f64(base + off + 24),
      a: load_f64(base + off + 32),
      b: load_f64(base + off + 40),
      cos_r: load_f64(base + off + 48),
      sin_r: load_f64(base + off + 56),
      net_id,
      shape_kind,
      layer_mask: load_u32(base + off + 72),
    })
    off += ng_pad_stride
  }
  if !ng_room(off, net_count, ng_net_stride, cap) {
    return None
  }
  let net_pad_start : Array[Int] = []
  let net_pad_cnt : Array[Int] = []
  for _ in 0..<net_count {
    let ps = load_u32(base + off)
    let pc = load_u32(base + off + 4)
    if ps < 0 || pc < 0 || ps > net_pad_ref_count || pc > net_pad_ref_count - ps {
      return None
    }
    net_pad_start.push(ps)
    net_pad_cnt.push(pc)
    off += ng_net_stride
  }
  if !ng_room(off, net_pad_ref_count, 4, cap) {
    return None
  }
  let flat_base = off
  let nets : Array[NgNet] = []
  for i in 0..<net_count {
    let ps = net_pad_start[i]
    let pc = net_pad_cnt[i]
    let arr : Array[Int] = []
    for k in 0..<pc {
      let pid = load_u32(base + flat_base + (ps + k) * 4)
      if pid < 0 || pid >= pad_count {
        return None
      }
      arr.push(pid)
    }
    nets.push({ pads: arr })
  }
  off += net_pad_ref_count * 4
  if !ng_room(off, part_count, ng_part_stride, cap) {
    return None
  }
  let participants : Array[NgParticipant] = []
  for _ in 0..<part_count {
    let nid = load_u32(base + off)
    if nid < 0 || nid >= net_count {
      return None
    }
    participants.push({ net_id: nid, in_nets: load_u32(base + off + 4) != 0 })
    off += ng_part_stride
  }
  let fixed : Array[NgFixed] = []
  for _ in 0..<fixed_count {
    if off + ng_fixed_header > cap {
      return None
    }
    let nid = load_u32(base + off)
    let sc = load_u32(base + off + 4)
    let vc = load_u32(base + off + 8)
    let esc = load_u32(base + off + 12) != 0
    if nid < 0 || nid >= net_count {
      return None
    }
    off += ng_fixed_header
    if !ng_room(off, sc, ng_fixed_seg_stride, cap) {
      return None
    }
    let segs : Array[NgSeg] = []
    for _ in 0..<sc {
      segs.push({
        layer: load_u32(base + off),
        x1: load_f64(base + off + 8),
        y1: load_f64(base + off + 16),
        x2: load_f64(base + off + 24),
        y2: load_f64(base + off + 32),
      })
      off += ng_fixed_seg_stride
    }
    if !ng_room(off, vc, ng_fixed_via_stride, cap) {
      return None
    }
    let vias : Array[Pt] = []
    for _ in 0..<vc {
      vias.push({ x: load_f64(base + off), y: load_f64(base + off + 8) })
      off += ng_fixed_via_stride
    }
    fixed.push({ net_id: nid, segs, vias, escalatable: esc })
  }
  if !ng_room(off, static_count, ng_static_stride, cap) {
    return None
  }
  let statics : Array[NgStatic] = []
  for _ in 0..<static_count {
    let sflags = load_u32(base + off + 64)
    let nid = load_u32(base + off + 60)
    if nid < -1 || nid >= net_count {
      return None
    }
    statics.push({
      is_capsule: (sflags & 1) != 0,
      board: (sflags & 2) != 0,
      has_layer: (sflags & 4) != 0,
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      r: load_f64(base + off + 16),
      x1: load_f64(base + off + 24),
      y1: load_f64(base + off + 32),
      x2: load_f64(base + off + 40),
      y2: load_f64(base + off + 48),
      layer: load_u32(base + off + 56),
      net_id: nid,
    })
    off += ng_static_stride
  }
  let rules : NgRules = {
    trk_trk: load_f64(base + 104),
    trk_pad: load_f64(base + 112),
    trk_hole_extra: load_f64(base + 120),
    trk_via: load_f64(base + 128),
    via_via: load_f64(base + 136),
    via_via_same: load_f64(base + 144),
    via_pad: load_f64(base + 152),
    via_pad_same: load_f64(base + 160),
    via_hole_extra: load_f64(base + 168),
    static_trk_extra: load_f64(base + 176),
    static_via_extra: load_f64(base + 184),
    slack: load_f64(base + 192),
  }
  Some({
    cell,
    via_cost,
    max_total_expand: max_total,
    fixed_penalty,
    max_cell,
    max_iter,
    max_expand,
    max_escalate,
    max_nodes,
    layer_count,
    via_in_pad: (flags & 1) != 0,
    pads,
    nets,
    participants,
    fixed,
    statics,
    rules,
  })
}

///|
/// 读输入 blob → 协商网格求解 → 写输出 blob；返回输出字节数（0 = 输入非法/溢出）
#export_name("rb_ng_solve")
pub fn rb_ng_solve() -> Int {
  let base = addr_of(in_buf)
  let par = match ng_decode(base, in_buf.length()) {
    Some(p) => p
    None => return 0
  }
  let res = ng_solve(par)
  let mut chain_count = 0
  let mut point_count = 0
  let mut via_count = 0
  for r in res.routed {
    chain_count += r.chains.length()
    for ch in r.chains {
      point_count += ch.pts.length()
    }
    via_count += r.vias.length()
  }
  let need = ng_res_header +
    res.routed.length() * ng_routed_stride +
    chain_count * ng_chain_stride +
    point_count * ng_point_stride +
    via_count * ng_via_stride +
    res.failed.length() * 4 +
    res.escalated.length() * 4
  if need > out_buf.length() {
    return 0
  }
  let obase = addr_of(out_buf)
  store_u32(obase, ng_magic)
  store_u32(obase + 4, ng_version)
  store_u32(obase + 8, if res.ok { 1 } else { 0 })
  store_u32(obase + 12, res.reason)
  store_u32(obase + 16, res.iterations)
  store_u32(obase + 20, if res.converged { 1 } else { 0 })
  store_u32(obase + 24, res.routed.length())
  store_u32(obase + 28, res.failed.length())
  store_u32(obase + 32, res.escalated.length())
  store_u32(obase + 36, chain_count)
  store_u32(obase + 40, via_count)
  store_u32(obase + 44, point_count)
  store_u32(obase + 48, res.w)
  store_u32(obase + 52, res.h)
  store_u32(obase + 56, 0)
  store_u32(obase + 60, 0)
  store_f64(obase + 64, res.expansions.to_double())
  store_f64(obase + 72, res.cell)
  store_u32(obase + 80, 0)
  store_u32(obase + 84, 0)
  store_u32(obase + 88, 0)
  store_u32(obase + 92, 0)
  let routed_base = ng_res_header
  let chain_base = routed_base + res.routed.length() * ng_routed_stride
  let point_base = chain_base + chain_count * ng_chain_stride
  let via_base = point_base + point_count * ng_point_stride
  let failed_base = via_base + via_count * ng_via_stride
  let esc_base = failed_base + res.failed.length() * 4
  let mut chain_off = 0
  let mut point_off = 0
  let mut via_off = 0
  let mut ri = 0
  while ri < res.routed.length() {
    let r = res.routed[ri]
    let chain_start = chain_off
    let via_start = via_off
    let mut ci = 0
    while ci < r.chains.length() {
      let ch = r.chains[ci]
      ci += 1
      let co = chain_base + chain_off * ng_chain_stride
      store_u32(obase + co, ch.layer)
      store_u32(obase + co + 4, point_off)
      store_u32(obase + co + 8, ch.pts.length())
      store_u32(obase + co + 12, 0)
      let mut k = 0
      while k < ch.pts.length() {
        let pt = ch.pts[k]
        k += 1
        let po = point_base + point_off * ng_point_stride
        store_f64(obase + po, pt.x)
        store_f64(obase + po + 8, pt.y)
        point_off += 1
      }
      chain_off += 1
    }
    let mut vi = 0
    while vi < r.vias.length() {
      let v = r.vias[vi]
      vi += 1
      let vo = via_base + via_off * ng_via_stride
      store_f64(obase + vo, v.x)
      store_f64(obase + vo + 8, v.y)
      via_off += 1
    }
    let ro = routed_base + ri * ng_routed_stride
    store_u32(obase + ro, r.net_id)
    store_u32(obase + ro + 4, chain_start)
    store_u32(obase + ro + 8, r.chains.length())
    store_u32(obase + ro + 12, via_start)
    store_u32(obase + ro + 16, r.vias.length())
    store_u32(obase + ro + 20, 0)
    ri += 1
  }
  let mut fi = 0
  while fi < res.failed.length() {
    store_u32(obase + failed_base + fi * 4, res.failed[fi])
    fi += 1
  }
  let mut ei = 0
  while ei < res.escalated.length() {
    store_u32(obase + esc_base + ei * 4, res.escalated[ei])
    ei += 1
  }
  need
}
