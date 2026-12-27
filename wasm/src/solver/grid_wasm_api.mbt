///|
/// 网格寻路 ABI 导出层（rb_gr_*，与 rb_solve / rb_tw_* 共用 in_buf/out_buf）
///
/// 契约布局定义在 `src/router/wasm-grid-abi.ts`（docs/wasm-solver-abi.md 第 10 节
/// 尚未补充）。改动任一字段必须同步另一侧。
///
/// 请求头 128 字节（小端）：
///   0  u32 magic = 0x31524752 ('RGR1')
///   4  u32 version = 1
///   8  u32 flags（bit0 anyAngle, bit1 viaInPad, bit2 losFast, bit3 precheck,
///                 bit4 precheckEager, bit5 hasViaExtraPad, bit6 penPresent,
///                 bit7 hasSrcPad, bit8 hasDstPad）
///   12 u32 maxCells
///   16 f64 srcX, 24 srcY, 32 dstX, 40 dstY
///   48 f64 rawCell（req.cell ?? 8，WASM 内部再 max(4, ...)）
///   56 f64 viaCost, 64 f64 viaExtra, 72 f64 viaExtraPad
///   80 u32 nLayers, 84 srcReleaseCount, 88 dstReleaseCount,
///   92 srcStubCount, 96 dstStubCount, 100 srcPadLayerCount, 104 dstPadLayerCount,
///   108 obstacleCount, 112 penaltyCount, 116 maxPops(0=不限), 120/124 保留
/// 请求体依次：layers(i32×N)、srcPad(32B)、dstPad(32B)、srcReleases(24B×N)、
///   dstReleases(24B×N)、srcStubs(16B×N)、dstStubs(16B×N)、srcPadLayers(i32×N)、
///   dstPadLayers(i32×N)、obstacles(64B×N)、penalties(64B×N)
/// 结果头 64 字节：
///   0 u32 magic, 4 u32 ok, 8 u32 reason, 12 u32 crossedPresent,
///   16 f64 cell, 24 primCount, 28 viaCount, 32 crossedCount, 36 保留,
///   40 nx, 44 ny, 48 pops, 52 startBlocked, 56 goalBlocked, 60 保留
/// 结果体：prims(40B×N: kind u32, layer i32, x1,y1,x2,y2 f64)、
///   vias(16B×N: x,y f64)、crossedPenIds(u32×N)
let gr_magic : Int = 0x31524752

///|
let gr_version : Int = 1

///|
let gr_req_header : Int = 128

///|
let gr_res_header : Int = 64

///|
let gr_prim_stride : Int = 40

///|
let gr_via_stride : Int = 16

///|
let gr_obstacle_stride : Int = 64

///|
let gr_pen_stride : Int = 64

///|
let gr_release_stride : Int = 24

///|
let gr_stub_stride : Int = 16

///|
#export_name("rb_gr_abi_version")
pub fn rb_gr_abi_version() -> Int {
  gr_version
}

///|
/// 检查 off + n * stride 不超过缓冲容量（n 为负或过大时拒绝）
fn gr_room(off : Int, n : Int, stride : Int, cap : Int) -> Bool {
  if n < 0 || stride <= 0 {
    return false
  }
  if n > cap / stride {
    return false
  }
  off + n * stride <= cap
}

///|
/// 从 in_buf 解码请求；非法返回 None（宿主按「本次不可用」回退）
fn gr_decode(base : Int, cap : Int) -> GrParsed? {
  if gr_req_header > cap {
    return None
  }
  if load_u32(base) != gr_magic || load_u32(base + 4) != gr_version {
    return None
  }
  let flags = load_u32(base + 8)
  let max_cells = load_u32(base + 12)
  let src_x = load_f64(base + 16)
  let src_y = load_f64(base + 24)
  let dst_x = load_f64(base + 32)
  let dst_y = load_f64(base + 40)
  let raw_cell = load_f64(base + 48)
  let via_cost = load_f64(base + 56)
  let via_extra = load_f64(base + 64)
  let via_extra_pad = load_f64(base + 72)
  let n_layers = load_u32(base + 80)
  let src_release_count = load_u32(base + 84)
  let dst_release_count = load_u32(base + 88)
  let src_stub_count = load_u32(base + 92)
  let dst_stub_count = load_u32(base + 96)
  let src_pad_layer_count = load_u32(base + 100)
  let dst_pad_layer_count = load_u32(base + 104)
  let obstacle_count = load_u32(base + 108)
  let penalty_count = load_u32(base + 112)
  let max_pops = load_u32(base + 116)
  let mut off = gr_req_header
  if !gr_room(off, n_layers, 4, cap) ||
    !gr_room(off + n_layers * 4, src_release_count, gr_release_stride, cap) {
    return None
  }
  let layers : Array[Int] = []
  for _ in 0..<n_layers {
    layers.push(load_u32(base + off))
    off += 4
  }
  let src_pad : GrPad? = if (flags & gr_flag_has_src_pad) != 0 {
    if off + 32 > cap {
      return None
    }
    let p : GrPad = {
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      r: load_f64(base + off + 16),
      via_keepout_r: load_f64(base + off + 24),
    }
    off += 32
    Some(p)
  } else {
    None
  }
  let dst_pad : GrPad? = if (flags & gr_flag_has_dst_pad) != 0 {
    if off + 32 > cap {
      return None
    }
    let p : GrPad = {
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      r: load_f64(base + off + 16),
      via_keepout_r: load_f64(base + off + 24),
    }
    off += 32
    Some(p)
  } else {
    None
  }
  if !gr_room(off, src_release_count, gr_release_stride, cap) {
    return None
  }
  let src_releases : Array[GrDisc] = []
  for _ in 0..<src_release_count {
    src_releases.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      r: load_f64(base + off + 16),
    })
    off += gr_release_stride
  }
  if !gr_room(off, dst_release_count, gr_release_stride, cap) {
    return None
  }
  let dst_releases : Array[GrDisc] = []
  for _ in 0..<dst_release_count {
    dst_releases.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      r: load_f64(base + off + 16),
    })
    off += gr_release_stride
  }
  if !gr_room(off, src_stub_count, gr_stub_stride, cap) {
    return None
  }
  let src_stubs : Array[GrStub] = []
  for _ in 0..<src_stub_count {
    src_stubs.push({ sx: load_f64(base + off), sy: load_f64(base + off + 8) })
    off += gr_stub_stride
  }
  if !gr_room(off, dst_stub_count, gr_stub_stride, cap) {
    return None
  }
  let dst_stubs : Array[GrStub] = []
  for _ in 0..<dst_stub_count {
    dst_stubs.push({ sx: load_f64(base + off), sy: load_f64(base + off + 8) })
    off += gr_stub_stride
  }
  if !gr_room(off, src_pad_layer_count, 4, cap) {
    return None
  }
  let src_pad_layers : Array[Int] = []
  for _ in 0..<src_pad_layer_count {
    src_pad_layers.push(load_u32(base + off))
    off += 4
  }
  if !gr_room(off, dst_pad_layer_count, 4, cap) {
    return None
  }
  let dst_pad_layers : Array[Int] = []
  for _ in 0..<dst_pad_layer_count {
    dst_pad_layers.push(load_u32(base + off))
    off += 4
  }
  if !gr_room(off, obstacle_count, gr_obstacle_stride, cap) {
    return None
  }
  let obstacles : Array[GrObstacle] = []
  for _ in 0..<obstacle_count {
    let oflags = load_u32(base + off + 60)
    obstacles.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      x1: load_f64(base + off + 16),
      y1: load_f64(base + off + 24),
      x2: load_f64(base + off + 32),
      y2: load_f64(base + off + 40),
      r: load_f64(base + off + 48),
      layer: load_u32(base + off + 56),
      soft: (oflags & 1) != 0,
      is_circle: (oflags & 2) != 0,
      same_net: (oflags & 4) != 0,
      pad_group: (oflags & 8) != 0,
    })
    off += gr_obstacle_stride
  }
  if !gr_room(off, penalty_count, gr_pen_stride, cap) {
    return None
  }
  let pens : Array[GrPen] = []
  for _ in 0..<penalty_count {
    let pflags = load_u32(base + off + 44)
    pens.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      x2: load_f64(base + off + 16),
      y2: load_f64(base + off + 24),
      r: load_f64(base + off + 32),
      layer: load_u32(base + off + 40),
      is_circle: (pflags & 1) != 0,
      val: load_f64(base + off + 48),
      id: load_u32(base + off + 56),
    })
    off += gr_pen_stride
  }
  Some({
    flags,
    max_cells,
    src_x,
    src_y,
    dst_x,
    dst_y,
    raw_cell,
    via_cost,
    via_extra,
    via_extra_pad,
    max_pops,
    layers,
    src_pad,
    dst_pad,
    src_releases,
    dst_releases,
    src_stubs,
    dst_stubs,
    src_pad_layers,
    dst_pad_layers,
    obstacles,
    pens,
  })
}

///|
/// 读输入 blob → 网格求解 → 写输出 blob；返回输出字节数（0 = 输入非法/溢出）
#export_name("rb_gr_solve")
pub fn rb_gr_solve() -> Int {
  let base = addr_of(in_buf)
  let cap = in_buf.length()
  let par = match gr_decode(base, cap) {
    Some(p) => p
    None => return 0
  }
  let res = gr_route(par)
  let need = gr_res_header +
    res.prims.length() * gr_prim_stride +
    res.vias.length() * gr_via_stride +
    res.crossed.length() * 4
  if need > out_buf.length() {
    return 0
  }
  let obase = addr_of(out_buf)
  store_u32(obase, gr_magic)
  store_u32(obase + 4, if res.ok {
    1
  } else {
    0
  })
  store_u32(obase + 8, res.reason)
  store_u32(obase + 12, if res.crossed_present {
    1
  } else {
    0
  })
  store_f64(obase + 16, res.cell)
  store_u32(obase + 24, res.prims.length())
  store_u32(obase + 28, res.vias.length())
  store_u32(obase + 32, res.crossed.length())
  store_u32(obase + 36, 0)
  store_u32(obase + 40, res.nx)
  store_u32(obase + 44, res.ny)
  store_u32(obase + 48, res.pops)
  store_u32(obase + 52, res.start_blocked)
  store_u32(obase + 56, res.goal_blocked)
  store_u32(obase + 60, 0)
  let mut ooff = gr_res_header
  for p in res.prims {
    store_u32(obase + ooff, 0)
    store_u32(obase + ooff + 4, p.layer)
    store_f64(obase + ooff + 8, p.x1)
    store_f64(obase + ooff + 16, p.y1)
    store_f64(obase + ooff + 24, p.x2)
    store_f64(obase + ooff + 32, p.y2)
    ooff += gr_prim_stride
  }
  for v in res.vias {
    store_f64(obase + ooff, v.sx)
    store_f64(obase + ooff + 8, v.sy)
    ooff += gr_via_stride
  }
  for id in res.crossed {
    store_u32(obase + ooff, id)
    ooff += 4
  }
  ooff
}
