///|
/// 几何批处理 ABI 导出层（rb_geo_*，与 rb_solve / rb_tw_* / rb_gr_* / rb_ng_* 共用 in_buf/out_buf）
///
/// 契约布局定义在 `src/router/wasm-geo-abi.ts`；改动任一字段必须同步另一侧。
///
/// padViolations 请求头 32B：magic('GEO1'=0x314F4547),version,primCount,padCount,
///   halfW f64, trackToPad f64；随后 prims(48B×N) + pads(64B×M)
/// copperConnected 请求头 32B：magic,version,primCount,viaCount,padCount,reserved,
///   width f64；随后 prims(48B×N) + vias(24B×V) + pads(64B×M)
/// prim 48B：kind u32(0 line/1 arc), layer u32, f64 a,b,c,d,e
///   line: a=x1,b=y1,c=x2,d=y2,e=0；arc: a=cx,b=cy,c=r,d=startAngle,e=sweep
/// pad 64B：x,y,holeD,a,b,cosR,sinR 七个 f64 + shapeKind u32 + layerMask u32
/// via 24B：x,y,dia 三个 f64
/// 输出头 16B：magic,version,value u32,reserved(0)

///|
let geo_magic : Int = 0x314F4547

///|
let geo_version : Int = 1

///|
let geo_req_header : Int = 32

///|
let geo_prim_stride : Int = 48

///|
let geo_pad_stride : Int = 64

///|
let geo_via_stride : Int = 24

///|
#export_name("rb_geo_abi_version")
pub fn rb_geo_abi_version() -> Int {
  geo_version
}

///|
fn geo_room(off : Int, n : Int, stride : Int, cap : Int) -> Bool {
  if n < 0 || stride <= 0 {
    return false
  }
  if n > cap / stride {
    return false
  }
  off + n * stride <= cap
}

///|
fn geo_read_prim(base : Int, off : Int) -> GeoPrim {
  {
    kind: load_u32(base + off),
    layer: load_u32(base + off + 4),
    a: load_f64(base + off + 8),
    b: load_f64(base + off + 16),
    c: load_f64(base + off + 24),
    d: load_f64(base + off + 32),
    e: load_f64(base + off + 40),
  }
}

///|
fn geo_read_pad(base : Int, off : Int) -> GeoPad? {
  let shape_kind = load_u32(base + off + 56)
  let layer_mask = load_u32(base + off + 60)
  if shape_kind < 0 || shape_kind > 4 || layer_mask < 0 || layer_mask > 3 {
    return None
  }
  Some({
    x: load_f64(base + off),
    y: load_f64(base + off + 8),
    hole_d: load_f64(base + off + 16),
    a: load_f64(base + off + 24),
    b: load_f64(base + off + 32),
    cos_r: load_f64(base + off + 40),
    sin_r: load_f64(base + off + 48),
    shape_kind,
    layer_mask,
  })
}

///|
fn geo_write_out(value : Int) -> Int {
  let obase = addr_of(out_buf)
  store_u32(obase, geo_magic)
  store_u32(obase + 4, geo_version)
  store_u32(obase + 8, value)
  store_u32(obase + 12, 0)
  16
}

///|
/// 焊盘净距违规计数；返回输出字节数（0 = 输入非法/超缓冲）
#export_name("rb_geo_pad_violations")
pub fn rb_geo_pad_violations() -> Int {
  let base = addr_of(in_buf)
  let cap = in_buf.length()
  if cap < geo_req_header || load_u32(base) != geo_magic || load_u32(base + 4) != geo_version {
    return 0
  }
  let prim_count = load_u32(base + 8)
  let pad_count = load_u32(base + 12)
  if prim_count < 0 || pad_count < 0 {
    return 0
  }
  let mut off = geo_req_header
  if !geo_room(off, prim_count, geo_prim_stride, cap) {
    return 0
  }
  let prims : Array[GeoPrim] = []
  for _ in 0..<prim_count {
    prims.push(geo_read_prim(base, off))
    off += geo_prim_stride
  }
  if !geo_room(off, pad_count, geo_pad_stride, cap) {
    return 0
  }
  let pads : Array[GeoPad] = []
  for _ in 0..<pad_count {
    match geo_read_pad(base, off) {
      Some(p) => pads.push(p)
      None => return 0
    }
    off += geo_pad_stride
  }
  let half_w = load_f64(base + 16)
  let track_to_pad = load_f64(base + 24)
  let bad = geo_pad_violations(prims, pads, half_w, track_to_pad)
  geo_write_out(bad)
}

///|
/// 铜皮连通判定（value: 1=连通 / 0=不连通）；返回输出字节数（0 = 输入非法/超缓冲）
#export_name("rb_geo_copper_connected")
pub fn rb_geo_copper_connected() -> Int {
  let base = addr_of(in_buf)
  let cap = in_buf.length()
  if cap < geo_req_header || load_u32(base) != geo_magic || load_u32(base + 4) != geo_version {
    return 0
  }
  let prim_count = load_u32(base + 8)
  let via_count = load_u32(base + 12)
  let pad_count = load_u32(base + 16)
  if prim_count < 0 || via_count < 0 || pad_count < 0 {
    return 0
  }
  let mut off = geo_req_header
  if !geo_room(off, prim_count, geo_prim_stride, cap) {
    return 0
  }
  let prims : Array[GeoPrim] = []
  for _ in 0..<prim_count {
    prims.push(geo_read_prim(base, off))
    off += geo_prim_stride
  }
  if !geo_room(off, via_count, geo_via_stride, cap) {
    return 0
  }
  let vias : Array[GeoVia] = []
  for _ in 0..<via_count {
    vias.push({
      x: load_f64(base + off),
      y: load_f64(base + off + 8),
      dia: load_f64(base + off + 16),
    })
    off += geo_via_stride
  }
  if !geo_room(off, pad_count, geo_pad_stride, cap) {
    return 0
  }
  let pads : Array[GeoPad] = []
  for _ in 0..<pad_count {
    match geo_read_pad(base, off) {
      Some(p) => pads.push(p)
      None => return 0
    }
    off += geo_pad_stride
  }
  let width = load_f64(base + 24)
  let connected = geo_copper_connected(prims, vias, pads, width)
  geo_write_out(if connected { 1 } else { 0 })
}
