///|
/// ABI 导出层（唯一知道 ABI 长什么样的文件 —— 契约见 docs/wasm-solver-abi.md）
///
/// 宿主把请求 blob 写进 in_buf（通过 rb_in_ptr()/rb_in_cap() 暴露），
/// 调用 rb_solve()，再从 out_buf（rb_out_ptr()）读回结果 blob。
/// 两侧缓冲区长期持有（不被 GC 回收 / 地址稳定），宿主每次调用重新取视图。
let in_buf : FixedArray[Byte] = FixedArray::make(4 * 1024 * 1024, b'\x00')

///|
let out_buf : FixedArray[Byte] = FixedArray::make(8 * 1024 * 1024, b'\x00')

///|
/// FixedArray[Byte] 的 payload 指针（MoonBit >= 0.10.0：无 8 字节头）
#borrow(a)
extern "wasm" fn addr_of(a : FixedArray[Byte]) -> Int =
  #|(func (param i32) (result i32) local.get 0)

///|
extern "wasm" fn load_u32(ptr : Int) -> Int =
  #|(func (param i32) (result i32) local.get 0 i32.load)

///|
extern "wasm" fn load_f64(ptr : Int) -> Double =
  #|(func (param i32) (result f64) local.get 0 f64.load)

///|
extern "wasm" fn store_u32(ptr : Int, v : Int) -> Unit =
  #|(func (param i32 i32) local.get 0 local.get 1 i32.store)

///|
extern "wasm" fn store_f64(ptr : Int, v : Double) -> Unit =
  #|(func (param i32 f64) local.get 0 local.get 1 f64.store)

///|
let abi_magic : Int = 0x31425752

///|
let abi_version : Int = 1

///|
let request_header_bytes : Int = 40

///|
let endpoint_stride : Int = 24

///|
let circle_stride : Int = 48

///|
let result_header_bytes : Int = 28

///|
let prim_stride : Int = 64

///|
#export_name("rb_abi_version")
pub fn rb_abi_version() -> Int {
  abi_version
}

///|
#export_name("rb_in_ptr")
pub fn rb_in_ptr() -> Int {
  addr_of(in_buf)
}

///|
#export_name("rb_in_cap")
pub fn rb_in_cap() -> Int {
  in_buf.length()
}

///|
#export_name("rb_out_ptr")
pub fn rb_out_ptr() -> Int {
  addr_of(out_buf)
}

///|
#export_name("rb_out_cap")
pub fn rb_out_cap() -> Int {
  out_buf.length()
}

///|
/// 读输入 blob → 求解 → 写输出 blob；返回输出字节数（0 = 无解/输入非法）
#export_name("rb_solve")
pub fn rb_solve() -> Int {
  let base = addr_of(in_buf)
  let magic = load_u32(base)
  let version = load_u32(base + 4)
  if magic != abi_magic || version != abi_version {
    return 0
  }
  let src_count = load_u32(base + 8)
  let dst_count = load_u32(base + 12)
  let circle_count = load_u32(base + 16)
  let flags = load_u32(base + 20)
  let reach = load_f64(base + 24)
  if src_count < 0 || dst_count < 0 || circle_count < 0 {
    return 0
  }
  let total_bytes = request_header_bytes +
    src_count * endpoint_stride +
    dst_count * endpoint_stride +
    circle_count * circle_stride
  if total_bytes > in_buf.length() {
    return 0
  }
  let mut off = request_header_bytes
  let src : Array[Endpoint] = []
  for _ in 0..<src_count {
    let x = load_f64(base + off)
    let y = load_f64(base + off + 8)
    let cost = load_f64(base + off + 16)
    src.push({ x, y, cost })
    off += endpoint_stride
  }
  let dst : Array[Endpoint] = []
  for _ in 0..<dst_count {
    let x = load_f64(base + off)
    let y = load_f64(base + off + 8)
    let cost = load_f64(base + off + 16)
    dst.push({ x, y, cost })
    off += endpoint_stride
  }
  let circles : Array[CircleInfo] = []
  let blockers : Array[CircleInfo] = []
  for _ in 0..<circle_count {
    let x = load_f64(base + off)
    let y = load_f64(base + off + 8)
    let r = load_f64(base + off + 16)
    let bulge = load_f64(base + off + 24)
    let cflags = load_u32(base + off + 32)
    let group_id = load_u32(base + off + 36)
    let net_id = load_u32(base + off + 40)
    let layer = load_u32(base + off + 44)
    let c : CircleInfo = { x, y, r, bulge, flags: cflags, group_id, net_id, layer }
    if (cflags & flag_blocker_only) != 0 {
      blockers.push(c)
    } else {
      circles.push(c)
    }
    off += circle_stride
  }
  let inner = (flags & 1) != 0
  let res = solve(src, dst, circles, blockers, inner, reach)
  if !res.ok {
    return 0
  }
  let out_cap = out_buf.length()
  let need = result_header_bytes + res.prims.length() * prim_stride
  if need > out_cap {
    return 0
  }
  let obase = addr_of(out_buf)
  store_u32(obase, abi_magic)
  store_u32(obase + 4, 1)
  store_u32(obase + 8, res.src_index)
  store_u32(obase + 12, res.dst_index)
  store_u32(obase + 16, res.prims.length())
  store_f64(obase + 20, res.total_length)
  let mut ooff = result_header_bytes
  for p in res.prims {
    if p.is_arc {
      store_u32(obase + ooff, 1)
      store_u32(obase + ooff + 4, 0)
      store_f64(obase + ooff + 8, p.cx)
      store_f64(obase + ooff + 16, p.cy)
      store_f64(obase + ooff + 24, p.r)
      store_f64(obase + ooff + 32, p.start_angle)
      store_f64(obase + ooff + 40, p.sweep)
    } else {
      store_u32(obase + ooff, 0)
      store_u32(obase + ooff + 4, 0)
      store_f64(obase + ooff + 8, p.x1)
      store_f64(obase + ooff + 16, p.y1)
      store_f64(obase + ooff + 24, p.x2)
      store_f64(obase + ooff + 32, p.y2)
    }
    ooff += prim_stride
  }
  ooff
}

///|
/// 已知答案几何自检：宿主加载后调用一次，非 1 即拒绝该模块（可选导出）
#export_name("rb_self_test")
pub fn rb_self_test() -> Int {
  // 自检 1：空场直连必须精确返回一条长 100 的直线
  let src : Array[Endpoint] = [{ x: 0.0, y: 0.0, cost: 0.0 }]
  let dst : Array[Endpoint] = [{ x: 100.0, y: 0.0, cost: 0.0 }]
  let empty1 : Array[CircleInfo] = []
  let empty2 : Array[CircleInfo] = []
  let r1 = solve(src, dst, empty1, empty2, false, 800.0)
  if !r1.ok || r1.prims.length() != 1 || (r1.total_length - 100.0).abs() > 1.0e-6 {
    return 0
  }
  // 自检 2：正前方单圆必须绕行且严格变长
  let blocker : Array[CircleInfo] = [
    { x: 50.0, y: 0.0, r: 10.0, bulge: 0.0, flags: 0, group_id: 0, net_id: 0, layer: 0 },
  ]
  let empty3 : Array[CircleInfo] = []
  let r2 = solve(src, dst, blocker, empty3, false, 800.0)
  if !r2.ok || r2.prims.length() < 2 || !(r2.total_length > 100.0) {
    return 0
  }
  1
}
