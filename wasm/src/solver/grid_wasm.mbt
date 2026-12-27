///|
/// 网格 A* / Lazy Theta* 寻路内核（TS `src/router/grid-router.ts` 的移植）
///
/// 契约（ABI blob 布局）定义在 `src/router/wasm-grid-abi.ts`（docs/wasm-solver-abi.md
/// 第 10 节尚未补充）；本文件只做纯几何/搜索，不碰 ABI 缓冲区。
///
/// 逐位对齐要点（与 TS 逐条对应，改任一环都要重跑对拍）：
///  - 坐标/距离一律 f64；`hypot2` 与 V8 `Math.hypot` 逐位一致（与 geom.mbt 同源）
///  - `Math.round` 按 JS 规范（floor 后判 diff >= 0.5），不能用 MoonBit `round()`（半值远离零）
///  - 二叉堆比较序列与 TS MinHeap 完全一致（同键入堆顺序 → 同弹出顺序）
///  - 罚分图按 Float32Array 口径累加：每步先 f64 相加再舍入到 f32（`gr_f32_round`）
///  - 占据图/罚分图按格心采样；过孔净距网格不加 inflate（与 TS 实测口径一致）
///  - Lazy Theta* 的 LOS 清距跳采样与逐点采样等价（LOS_JUMP 表同 TS 公式）
///  - 可达性预检 BFS 与 A* 邻接规则逐条一致，只在证明不可达时提前失败

///|
/// 障碍记录（圆或胶囊）。x/y 为光栅化用的主点（TS 的 o.x/o.y），
/// x1..y2 为 segClear 用的胶囊端点（已按 TS `??` 兜底解析好）。
priv struct GrObstacle {
  x : Double
  y : Double
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
  r : Double
  /// -1 = 阻挡所有层
  layer : Int
  soft : Bool
  is_circle : Bool
  /// 与请求 net 同网（宿主按字符串比较后编码，WASM 内无字符串）
  same_net : Bool
  /// group 以 'pad:' 开头（光栅化时用 viaExtraPadMil 覆盖过孔净距）
  pad_group : Bool
}

///|
/// 罚分障碍（协商拥挤）。宿主已过滤 soft / 无 net / 与请求同网，
/// 并算好 `val = penaltyOf(net)`、按首次出现顺序分配 `id`。
priv struct GrPen {
  x : Double
  y : Double
  x2 : Double
  y2 : Double
  r : Double
  layer : Int
  is_circle : Bool
  val : Double
  id : Int
}

///|
priv struct GrPad {
  x : Double
  y : Double
  r : Double
  /// 0 = 无焊盘禁孔圈（TS 的 undefined 或 <= 0 等价）
  via_keepout_r : Double
}

///|
priv struct GrDisc {
  x : Double
  y : Double
  r : Double
}

///|
priv struct GrStub {
  sx : Double
  sy : Double
}

///|
priv struct GrCell {
  x : Double
  y : Double
  layer : Int
}

///|
priv struct GrPrim {
  layer : Int
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
}

///|
/// 解析后的请求（由 grid_wasm_api.mbt 从 in_buf 解码）
priv struct GrParsed {
  flags : Int
  max_cells : Int
  src_x : Double
  src_y : Double
  dst_x : Double
  dst_y : Double
  raw_cell : Double
  via_cost : Double
  via_extra : Double
  via_extra_pad : Double
  max_pops : Int
  layers : Array[Int]
  src_pad : GrPad?
  dst_pad : GrPad?
  src_releases : Array[GrDisc]
  dst_releases : Array[GrDisc]
  src_stubs : Array[GrStub]
  dst_stubs : Array[GrStub]
  src_pad_layers : Array[Int]
  dst_pad_layers : Array[Int]
  obstacles : Array[GrObstacle]
  pens : Array[GrPen]
}

///|
/// 请求 flags 位（与 wasm-grid-abi.ts 一致）
let gr_flag_any_angle : Int = 1

///|
let gr_flag_via_in_pad : Int = 2

///|
let gr_flag_los_fast : Int = 4

///|
let gr_flag_precheck : Int = 8

///|
let gr_flag_precheck_eager : Int = 16

///|
let gr_flag_has_via_extra_pad : Int = 32

///|
let gr_flag_pen_present : Int = 64

///|
let gr_flag_has_src_pad : Int = 128

///|
let gr_flag_has_dst_pad : Int = 256

///|
/// 失败原因码（与 wasm-grid-abi.ts 的 GR_REASON 一致）
let gr_reason_ok : Int = 0

///|
let gr_reason_no_layers : Int = 1

///|
let gr_reason_cell_too_big : Int = 2

///|
let gr_reason_no_seeds : Int = 3

///|
let gr_reason_unreachable : Int = 4

///|
let gr_reason_no_path : Int = 5

///|
let gr_reason_start_unreachable : Int = 6

///|
let gr_reason_end_unreachable : Int = 7

///|
let gr_reason_validate_line : Int = 8

///|
/// 八连通方向（与 TS D8DX/D8DY 顺序一致，决定等代价 tie-break）
let gr_d8dx : Array[Int] = [1, -1, 0, 0, 1, 1, -1, -1]

///|
let gr_d8dy : Array[Int] = [0, 0, 1, -1, 1, -1, 1, -1]

///|
/// Math.SQRT2 的 f64 位模式（与 V8 常量逐位一致）
let gr_sqrt2 : Double = 1.4142135623730951

///|
/// JS Math.round（半值朝 +∞，且避免 `x + 0.5` 在 0.49999999999999994 处的双舍入）
fn gr_js_round(x : Double) -> Double {
  if x.is_nan() || x.is_inf() {
    return x
  }
  let f = x.floor()
  let diff = x - f
  if diff >= 0.5 {
    f + 1.0
  } else {
    f
  }
}

///|
fn gr_min_i(a : Int, b : Int) -> Int {
  if a < b {
    a
  } else {
    b
  }
}

///|
fn gr_max_i(a : Int, b : Int) -> Int {
  if a > b {
    a
  } else {
    b
  }
}

///|
fn gr_min_d(a : Double, b : Double) -> Double {
  if a < b {
    a
  } else {
    b
  }
}

///|
fn gr_max_d(a : Double, b : Double) -> Double {
  if a > b {
    a
  } else {
    b
  }
}

///|
fn gr_clamp_i(v : Int, lo : Int, hi : Int) -> Int {
  if v < lo {
    lo
  } else if v > hi {
    hi
  } else {
    v
  }
}

///|
/// 把 f64 舍入到 f32 再提升回 f64（精确模拟 TS Float32Array 的读写）
extern "wasm" fn gr_f32_round(x : Double) -> Double =
  #|(func (param f64) (result f64) local.get 0 f32.demote_f64 f64.promote_f32)

///|
/// TS `pointSegDist` 的逐位移植（rubberband-engine.ts）
fn gr_point_seg_dist(
  px : Double,
  py : Double,
  x1 : Double,
  y1 : Double,
  x2 : Double,
  y2 : Double,
) -> Double {
  let dx = x2 - x1
  let dy = y2 - y1
  let len2 = dx * dx + dy * dy
  if len2 < 1.0e-12 {
    return hypot2(px - x1, py - y1)
  }
  let mut t = ((px - x1) * dx + (py - y1) * dy) / len2
  if t < 0.0 {
    t = 0.0
  } else if t > 1.0 {
    t = 1.0
  }
  hypot2(px - (x1 + t * dx), py - (y1 + t * dy))
}

///|
/// LOS_JUMP 表：清距 c → 可安全跳过的后续样本数
/// `max(0, floor(2.5*(c-1) - 1e-6))`（与 TS 逐项一致）
fn gr_los_jump_table() -> FixedArray[Int] {
  let t = FixedArray::make(256, 0)
  let mut c = 1
  while c < 256 {
    let v = (2.5 * (c - 1).to_double() - 1.0e-6).floor().to_int()
    t[c] = if v > 0 {
      v
    } else {
      0
    }
    c += 1
  }
  t
}

///|
let gr_los_jump : FixedArray[Int] = gr_los_jump_table()

///|
/// 最小堆（二叉堆，按 f 值）。push/pop 的比较序列与 TS MinHeap 逐次一致。
priv struct GrHeap {
  mut keys : FixedArray[Double]
  mut vals : FixedArray[Int]
  mut n : Int
}

///|
fn gr_heap_new() -> GrHeap {
  { keys: FixedArray::make(4096, 0.0), vals: FixedArray::make(4096, 0), n: 0 }
}

///|
fn GrHeap::ensure_cap(self : GrHeap, need : Int) -> Unit {
  let cap = self.keys.length()
  if need <= cap {
    return
  }
  let mut ncap = cap
  while ncap < need {
    ncap = ncap * 2
  }
  let nk = FixedArray::make(ncap, 0.0)
  let nv = FixedArray::make(ncap, 0)
  for i in 0..<self.n {
    nk[i] = self.keys[i]
    nv[i] = self.vals[i]
  }
  self.keys = nk
  self.vals = nv
}

///|
fn GrHeap::push(self : GrHeap, key : Double, val : Int) -> Unit {
  let mut n = self.n
  self.ensure_cap(n + 1)
  let keys = self.keys
  let vals = self.vals
  self.n = n + 1
  while n > 0 {
    let p = (n - 1) / 2
    if keys[p] <= key {
      break
    }
    keys[n] = keys[p]
    vals[n] = vals[p]
    n = p
  }
  keys[n] = key
  vals[n] = val
}

///|
fn GrHeap::pop(self : GrHeap) -> Int {
  let keys = self.keys
  let vals = self.vals
  let top = vals[0]
  let n = self.n - 1
  self.n = n
  if n > 0 {
    let key = keys[n]
    let val = vals[n]
    let mut i = 0
    while true {
      let l = i * 2 + 1
      if l >= n {
        break
      }
      let r = l + 1
      let mut m = i
      let mut mk = key
      if keys[l] < mk {
        m = l
        mk = keys[l]
      }
      if r < n && keys[r] < mk {
        m = r
        mk = keys[r]
      }
      if m == i {
        break
      }
      keys[i] = keys[m]
      vals[i] = vals[m]
      i = m
    }
    keys[i] = key
    vals[i] = val
  }
  top
}

///|
fn GrParsed::layer_index(self : GrParsed, layer_id : Int) -> Int {
  // TS layerIndex 是 Map：重复 layer id 时后写覆盖前写（取最后一个）
  let mut res = -1
  for k in 0..<self.layers.length() {
    if self.layers[k] == layer_id {
      res = k
    }
  }
  res
}

///|
/// 求解上下文：网格几何 + 占据/罚分/搜索数组
priv struct GrCtx {
  par : GrParsed
  x0 : Double
  y0 : Double
  cell : Double
  nx : Int
  ny : Int
  n_layers : Int
  stride : Int
  total : Int
  inflate : Double
  via_extra : Double
  via_extra_pad : Double
  has_via_extra_pad : Bool
  via_in_pad : Bool
  has_via_blocked : Bool
  via_blocked : FixedArray[Byte]
  blocked : FixedArray[Byte]
  has_penalty : Bool
  penalty : FixedArray[Double]
  stamp : FixedArray[Int]
  g_score : FixedArray[Double]
  lazy_g : FixedArray[Double]
  came_from : FixedArray[Int]
  lazy_parent : FixedArray[Int]
  closed : FixedArray[Byte]
  goal_mark : FixedArray[Byte]
  any_angle : Bool
  los_fast : Bool
  clr_ready : FixedArray[Byte]
  mut clr : FixedArray[Byte]
  mut los_work : Int
}

///|
fn GrCtx::idx(self : GrCtx, i : Int, j : Int, li : Int) -> Int {
  li * self.stride + j * self.nx + i
}

///|
/// 圆障碍光栅化：blocked 按半径 r + inflate；viaBlocked 按 r + ex（不加 inflate）
fn GrCtx::mark_circle(
  self : GrCtx,
  lx : Double,
  ly : Double,
  r : Double,
  li : Int,
  extra_override : Double?,
  via_only : Bool,
) -> Unit {
  let cell = self.cell
  let x0 = self.x0
  let y0 = self.y0
  let nx = self.nx
  let ny = self.ny
  let rr = r + self.inflate
  let i0 = gr_max_i(0, ((lx - rr - x0) / cell).floor().to_int())
  let i1 = gr_min_i(nx - 1, ((lx + rr - x0) / cell).ceil().to_int())
  let j0 = gr_max_i(0, ((ly - rr - y0) / cell).floor().to_int())
  let j1 = gr_min_i(ny - 1, ((ly + rr - y0) / cell).ceil().to_int())
  let base = li * self.stride
  if !via_only {
    let rr2 = rr * rr
    let blocked = self.blocked
    let mut i = i0
    while i <= i1 {
      let px = x0 + i.to_double() * cell
      let dx = px - lx
      let dx2 = dx * dx
      let mut j = j0
      while j <= j1 {
        let py = y0 + j.to_double() * cell
        let dy = py - ly
        if dx2 + dy * dy <= rr2 {
          blocked[base + j * nx + i] = b'\x01'
        }
        j += 1
      }
      i += 1
    }
  }
  if self.has_via_blocked {
    let ex = match extra_override {
      Some(v) => v
      None => self.via_extra
    }
    if ex <= 0.0 {
      return
    }
    let vr = r + ex
    let vr2 = vr * vr
    let vi0 = gr_max_i(0, ((lx - vr - x0) / cell).floor().to_int())
    let vi1 = gr_min_i(nx - 1, ((lx + vr - x0) / cell).ceil().to_int())
    let vj0 = gr_max_i(0, ((ly - vr - y0) / cell).floor().to_int())
    let vj1 = gr_min_i(ny - 1, ((ly + vr - y0) / cell).ceil().to_int())
    let vb = self.via_blocked
    let mut i = vi0
    while i <= vi1 {
      let px = x0 + i.to_double() * cell
      let dx = px - lx
      let dx2 = dx * dx
      let mut j = vj0
      while j <= vj1 {
        let py = y0 + j.to_double() * cell
        let dy = py - ly
        if dx2 + dy * dy <= vr2 {
          vb[base + j * nx + i] = b'\x01'
        }
        j += 1
      }
      i += 1
    }
  }
}

///|
/// 罚分图光栅化：同网多圆重叠只计一次（stamp 去重），按 f32 累加
fn GrCtx::mark_pen(
  self : GrCtx,
  lx : Double,
  ly : Double,
  r : Double,
  li : Int,
  id : Int,
  val : Double,
) -> Unit {
  let cell = self.cell
  let x0 = self.x0
  let y0 = self.y0
  let nx = self.nx
  let ny = self.ny
  let rr = r + self.inflate
  let i0 = gr_max_i(0, ((lx - rr - x0) / cell).floor().to_int())
  let i1 = gr_min_i(nx - 1, ((lx + rr - x0) / cell).ceil().to_int())
  let j0 = gr_max_i(0, ((ly - rr - y0) / cell).floor().to_int())
  let j1 = gr_min_i(ny - 1, ((ly + rr - y0) / cell).ceil().to_int())
  if i0 > i1 || j0 > j1 {
    return
  }
  let base = li * self.stride
  let rr2 = rr * rr
  let penalty = self.penalty
  let stamp = self.stamp
  let mut i = i0
  while i <= i1 {
    let dx = x0 + i.to_double() * cell - lx
    let dx2 = dx * dx
    let mut j = j0
    while j <= j1 {
      let dy = y0 + j.to_double() * cell - ly
      if dx2 + dy * dy <= rr2 {
        let k = base + j * nx + i
        if stamp[k] != id {
          stamp[k] = id
          // TS Float32Array: f32(double(prev) + val)
          penalty[k] = gr_f32_round(penalty[k] + val)
        }
      }
      j += 1
    }
    i += 1
  }
}

///|
fn GrCtx::raster_obstacles(self : GrCtx) -> Unit {
  let par = self.par
  let x0 = self.x0
  let y0 = self.y0
  let cell = self.cell
  let nx = self.nx
  let ny = self.ny
  let gx1 = x0 + (nx - 1).to_double() * cell
  let gy1 = y0 + (ny - 1).to_double() * cell
  let reach_extra = self.inflate +
    gr_max_d(0.0, gr_max_d(self.via_extra, self.via_extra_pad)) + cell + 1.0
  let n_lay = self.n_layers
  let mut marked = 0
  for k in 0..<par.obstacles.length() {
    let o = par.obstacles[k]
    if o.soft {
      continue
    }
    let same_net = o.same_net
    let same_net_pad = same_net && o.pad_group
    let mut via_only = false
    if same_net {
      // 同网走线不挡路；同网焊盘在 via-in-pad 关闭时只挡「层间跳变」
      if same_net_pad && !self.via_in_pad {
        via_only = true
      } else {
        continue
      }
    }
    let mut li_lo = 0
    let mut li_hi = n_lay - 1
    if o.layer >= 0 {
      let li = par.layer_index(o.layer)
      if li < 0 {
        continue
      }
      li_lo = li
      li_hi = li
    }
    let r_win = o.r + reach_extra
    let mut ax = o.x
    let mut bx = o.x
    let mut ay = o.y
    let mut by = o.y
    if !o.is_circle {
      ax = gr_min_d(o.x, o.x2)
      bx = gr_max_d(o.x, o.x2)
      ay = gr_min_d(o.y, o.y2)
      by = gr_max_d(o.y, o.y2)
    }
    let misses = bx + r_win < x0 ||
      ax - r_win > gx1 ||
      by + r_win < y0 ||
      ay - r_win > gy1
    if !misses {
      let ex : Double? = if o.pad_group && self.has_via_extra_pad {
        Some(self.via_extra_pad)
      } else {
        None
      }
      let mut li = li_lo
      while li <= li_hi {
        if o.is_circle {
          self.mark_circle(o.x, o.y, o.r, li, ex, via_only)
        } else {
          // 胶囊：沿线采样成圆（步长 0.75 cell）
          let len = hypot2(o.x2 - o.x, o.y2 - o.y)
          let steps = gr_max_i(1, (len / (cell * 0.75)).ceil().to_int())
          let mut s = 0
          while s <= steps {
            let t = s.to_double() / steps.to_double()
            self.mark_circle(
              o.x + (o.x2 - o.x) * t,
              o.y + (o.y2 - o.y) * t,
              o.r,
              li,
              ex,
              via_only,
            )
            s += 1
          }
        }
        li += 1
      }
    }
    marked += 1
    // 障碍过多保护：兜底求解不值得无限光栅化
    if marked > 20000 {
      break
    }
  }
}

///|
fn GrCtx::raster_penalties(self : GrCtx) -> Unit {
  if !self.has_penalty {
    return
  }
  let par = self.par
  let cell = self.cell
  for k in 0..<par.pens.length() {
    let o = par.pens[k]
    if o.layer < 0 {
      for li in 0..<self.n_layers {
        if o.is_circle {
          self.mark_pen(o.x, o.y, o.r, li, o.id, o.val)
        } else {
          let len = hypot2(o.x2 - o.x, o.y2 - o.y)
          let steps = gr_max_i(1, (len / (cell * 0.75)).ceil().to_int())
          let mut s = 0
          while s <= steps {
            let t = s.to_double() / steps.to_double()
            self.mark_pen(
              o.x + (o.x2 - o.x) * t,
              o.y + (o.y2 - o.y) * t,
              o.r,
              li,
              o.id,
              o.val,
            )
            s += 1
          }
        }
      }
    } else {
      let li = par.layer_index(o.layer)
      if li >= 0 {
        if o.is_circle {
          self.mark_pen(o.x, o.y, o.r, li, o.id, o.val)
        } else {
          let len = hypot2(o.x2 - o.x, o.y2 - o.y)
          let steps = gr_max_i(1, (len / (cell * 0.75)).ceil().to_int())
          let mut s = 0
          while s <= steps {
            let t = s.to_double() / steps.to_double()
            self.mark_pen(
              o.x + (o.x2 - o.x) * t,
              o.y + (o.y2 - o.y) * t,
              o.r,
              li,
              o.id,
              o.val,
            )
            s += 1
          }
        }
      }
    }
  }
}

///|
/// 在 lis（层下标数组，保持请求顺序）指定的层上解除圆内阻挡
fn GrCtx::release_disc(
  self : GrCtx,
  px : Double,
  py : Double,
  rad : Double,
  lis : Array[Int],
) -> Unit {
  let cell = self.cell
  let x0 = self.x0
  let y0 = self.y0
  let nx = self.nx
  let ny = self.ny
  let blocked = self.blocked
  let rad2 = rad * rad
  for m in 0..<lis.length() {
    let li = lis[m]
    let base = li * self.stride
    let i0 = gr_max_i(0, ((px - rad - x0) / cell).floor().to_int())
    let i1 = gr_min_i(nx - 1, ((px + rad - x0) / cell).ceil().to_int())
    let j0 = gr_max_i(0, ((py - rad - y0) / cell).floor().to_int())
    let j1 = gr_min_i(ny - 1, ((py + rad - y0) / cell).ceil().to_int())
    let mut i = i0
    while i <= i1 {
      let dx = x0 + i.to_double() * cell - px
      let mut j = j0
      while j <= j1 {
        let dy = y0 + j.to_double() * cell - py
        if dx * dx + dy * dy <= rad2 {
          blocked[base + j * nx + i] = b'\x00'
        }
        j += 1
      }
      i += 1
    }
  }
}

///|
/// 焊盘松绑：铜皮圆（无 shapeReleases 时才用 r + cell 大圆）+ 过孔禁孔圈（全层）
fn GrCtx::release_pad(self : GrCtx, pad : GrPad, lis : Array[Int], has_shape_releases : Bool) -> Unit {
  if !has_shape_releases {
    self.release_disc(pad.x, pad.y, pad.r + self.cell, lis)
  }
  if self.has_via_blocked && pad.via_keepout_r > 0.0 {
    let vk = pad.via_keepout_r
    let cell = self.cell
    let x0 = self.x0
    let y0 = self.y0
    let nx = self.nx
    let ny = self.ny
    let vb = self.via_blocked
    let i0 = gr_max_i(0, ((pad.x - vk - x0) / cell).floor().to_int())
    let i1 = gr_min_i(nx - 1, ((pad.x + vk - x0) / cell).ceil().to_int())
    let j0 = gr_max_i(0, ((pad.y - vk - y0) / cell).floor().to_int())
    let j1 = gr_min_i(ny - 1, ((pad.y + vk - y0) / cell).ceil().to_int())
    for li in 0..<self.n_layers {
      let base = li * self.stride
      let mut i = i0
      while i <= i1 {
        let dx = x0 + i.to_double() * cell - pad.x
        let mut j = j0
        while j <= j1 {
          let dy = y0 + j.to_double() * cell - pad.y
          if dx * dx + dy * dy <= vk * vk {
            vb[base + j * nx + i] = b'\x01'
          }
          j += 1
        }
        i += 1
      }
    }
  }
}

///|
/// 由焊盘允许起的层列表算出请求层下标列表（空 → 全部层；过滤不在请求层里的 id）
fn gr_pad_lis(par : GrParsed, pad_layers : Array[Int]) -> Array[Int] {
  let out : Array[Int] = []
  if pad_layers.length() > 0 {
    for k in 0..<pad_layers.length() {
      let li = par.layer_index(pad_layers[k])
      if li >= 0 {
        out.push(li)
      }
    }
  } else {
    for k in 0..<par.layers.length() {
      out.push(k)
    }
  }
  out
}

///|
/// 起点种子表：按插入顺序保存（对应 JS Map 迭代顺序），同格保留最小代价
priv struct GrSeeds {
  i : Array[Int]
  j : Array[Int]
  li : Array[Int]
  cost : Array[Double]
  has_stub : Array[Bool]
  stx : Array[Double]
  sty : Array[Double]
  by_id : @hashmap.HashMap[Int, Int]
}

///|
fn gr_seeds_new() -> GrSeeds {
  {
    i: [],
    j: [],
    li: [],
    cost: [],
    has_stub: [],
    stx: [],
    sty: [],
    by_id: @hashmap.HashMap::new(),
  }
}

///|
fn GrSeeds::add(
  self : GrSeeds,
  id : Int,
  i : Int,
  j : Int,
  li : Int,
  has_stub : Bool,
  sx : Double,
  sy : Double,
  cost : Double,
  blocked : FixedArray[Byte],
) -> Unit {
  if blocked[id] != b'\x00' {
    return
  }
  match self.by_id.get(id) {
    Some(idx) => {
      if self.cost[idx] <= cost {
        return
      }
      // 覆盖值时保留原插入位置（JS Map.set 语义）
      self.i[idx] = i
      self.j[idx] = j
      self.li[idx] = li
      self.cost[idx] = cost
      self.has_stub[idx] = has_stub
      self.stx[idx] = sx
      self.sty[idx] = sy
    }
    None => {
      let idx = self.i.length()
      self.i.push(i)
      self.j.push(j)
      self.li.push(li)
      self.cost.push(cost)
      self.has_stub.push(has_stub)
      self.stx.push(sx)
      self.sty.push(sy)
      self.by_id.set(id, idx)
    }
  }
}

///|
/// 终点表：有序集合 + 引入段长度 + 候选点
priv struct GrGoals {
  cost : @hashmap.HashMap[Int, Double]
  stub : @hashmap.HashMap[Int, GrStub]
  seen : @hashmap.HashMap[Int, Bool]
  order : Array[Int]
}

///|
fn gr_goals_new() -> GrGoals {
  {
    cost: @hashmap.HashMap::new(),
    stub: @hashmap.HashMap::new(),
    seen: @hashmap.HashMap::new(),
    order: [],
  }
}

///|
fn GrGoals::add(
  self : GrGoals,
  id : Int,
  has_stub : Bool,
  sx : Double,
  sy : Double,
  cost : Double,
  goal_mark : FixedArray[Byte],
) -> Unit {
  match self.seen.get(id) {
    Some(_) => ()
    None => {
      self.seen.set(id, true)
      self.order.push(id)
    }
  }
  goal_mark[id] = b'\x01'
  self.cost.set(id, cost)
  if has_stub {
    self.stub.set(id, { sx, sy })
  }
}

///|
/// 可达性预检 BFS 状态
priv struct GrBfs {
  mut ah : Int
  mut at : Int
  mut bh : Int
  mut bt : Int
  mut live : Bool
  mut inited : Bool
  mut vis : FixedArray[Byte]
  mut qa : FixedArray[Int]
  mut qb : FixedArray[Int]
  after_pops : Int
  ratio : Int
}

///|
fn gr_bfs_new(live : Bool, eager : Bool) -> GrBfs {
  {
    ah: 0,
    at: 0,
    bh: 0,
    bt: 0,
    live,
    inited: false,
    vis: FixedArray::make(0, b'\x00'),
    qa: FixedArray::make(0, 0),
    qb: FixedArray::make(0, 0),
    after_pops: if eager {
      1
    } else {
      1500
    },
    ratio: if eager {
      1
    } else {
      3
    },
  }
}

///|
/// 从 cur 扩一格（同层八邻 + 同格跨层，均要求目标格空、斜走不切角）；
/// 返回新队尾，-1 = 与对端相遇
fn GrCtx::bfs_expand(
  self : GrCtx,
  bfs : GrBfs,
  cur : Int,
  q : FixedArray[Int],
  tail_in : Int,
  mine : Int,
  other : Int,
) -> Int {
  let stride = self.stride
  let nx = self.nx
  let ny = self.ny
  let blocked = self.blocked
  let vis = bfs.vis
  let li = cur / stride
  let rem = cur - li * stride
  let j = rem / nx
  let i = rem - j * nx
  let base = li * stride
  let mut tail = tail_in
  let mut k = 0
  while k < 8 {
    let dx = gr_d8dx[k]
    let dy = gr_d8dy[k]
    let ni = i + dx
    let nj = j + dy
    if ni >= 0 && nj >= 0 && ni < nx && nj < ny {
      let nid = base + nj * nx + ni
      let mut ok = blocked[nid] == b'\x00'
      if ok && dx != 0 && dy != 0 {
        if blocked[base + j * nx + ni] != b'\x00' || blocked[base + nj * nx + i] != b'\x00' {
          ok = false
        }
      }
      if ok {
        let v = vis[nid].to_int()
        if (v & mine) != 0 {
          // 已在本侧
        } else if (v & other) != 0 {
          return -1
        } else {
          vis[nid] = (v | mine).to_byte()
          q[tail] = nid
          tail += 1
        }
      }
    }
    k += 1
  }
  let mut l2 = 0
  while l2 < self.n_layers {
    if l2 != li {
      let nid = l2 * stride + rem
      let mut ok = blocked[nid] == b'\x00'
      if ok && self.has_via_blocked {
        if self.via_blocked[nid] != b'\x00' || self.via_blocked[cur] != b'\x00' {
          ok = false
        }
      }
      if ok {
        let v = vis[nid].to_int()
        if (v & mine) != 0 {
          // 已在本侧
        } else if (v & other) != 0 {
          return -1
        } else {
          vis[nid] = (v | mine).to_byte()
          q[tail] = nid
          tail += 1
        }
      }
    }
    l2 += 1
  }
  tail
}

///|
/// BFS 初始化；返回 true = 起点即命中目标（可达，无需再跑）
fn GrCtx::bfs_init(
  self : GrCtx,
  bfs : GrBfs,
  seeds : GrSeeds,
  goals : GrGoals,
) -> Bool {
  if !bfs.inited {
    bfs.vis = FixedArray::make(self.total, b'\x00')
    bfs.qa = FixedArray::make(self.total, 0)
    bfs.qb = FixedArray::make(self.total, 0)
    bfs.inited = true
  }
  let blocked = self.blocked
  let vis = bfs.vis
  let nx = self.nx
  let stride = self.stride
  let mut at = 0
  for k in 0..<seeds.i.length() {
    let id = seeds.li[k] * stride + seeds.j[k] * nx + seeds.i[k]
    let v = vis[id].to_int()
    if (v & 1) == 0 {
      vis[id] = (v | 1).to_byte()
      bfs.qa[at] = id
      at += 1
    }
  }
  let mut bt = 0
  for k in 0..<goals.order.length() {
    let id = goals.order[k]
    if blocked[id] != b'\x00' {
      continue
    }
    let v = vis[id].to_int()
    if (v & 1) != 0 {
      return true
    }
    if (v & 2) == 0 {
      vis[id] = (v | 2).to_byte()
      bfs.qb[bt] = id
      bt += 1
    }
  }
  bfs.ah = 0
  bfs.at = at
  bfs.bh = 0
  bfs.bt = bt
  false
}

///|
/// 推进至多 steps 轮（每轮两端各扩一格）。-1 = 证明不可达，1 = 相遇，0 = 未决
fn GrCtx::bfs_advance(self : GrCtx, bfs : GrBfs, steps : Int) -> Int {
  let mut n = 0
  while n < steps {
    if bfs.ah >= bfs.at || bfs.bh >= bfs.bt {
      return -1
    }
    let cur_a = bfs.qa[bfs.ah]
    bfs.ah += 1
    let ta = self.bfs_expand(bfs, cur_a, bfs.qa, bfs.at, 1, 2)
    if ta < 0 {
      return 1
    }
    bfs.at = ta
    let cur_b = bfs.qb[bfs.bh]
    bfs.bh += 1
    let tb = self.bfs_expand(bfs, cur_b, bfs.qb, bfs.bt, 2, 1)
    if tb < 0 {
      return 1
    }
    bfs.bt = tb
    n += 1
  }
  0
}

///|
/// 逐格采样 LOS（对照/慢速路径）
fn GrCtx::los_plain(
  self : GrCtx,
  base : Int,
  ax : Double,
  ay : Double,
  ddx : Double,
  ddy : Double,
  steps : Int,
) -> Bool {
  let x0 = self.x0
  let y0 = self.y0
  let cell = self.cell
  let nx = self.nx
  let ny = self.ny
  let blocked = self.blocked
  let mut t = 0
  while t <= steps {
    let f = t.to_double() / steps.to_double()
    let px = ax + ddx * f
    let py = ay + ddy * f
    let ci = gr_js_round((px - x0) / cell).to_int()
    let cj = gr_js_round((py - y0) / cell).to_int()
    if ci < 0 || cj < 0 || ci >= nx || cj >= ny {
      return false
    }
    if blocked[base + cj * nx + ci] != b'\x00' {
      return false
    }
    t += 1
  }
  true
}

///|
/// 清距跳采样 LOS（结果与 los_plain 逐位一致）
fn GrCtx::los_skip(
  self : GrCtx,
  c : FixedArray[Byte],
  base : Int,
  ax : Double,
  ay : Double,
  ddx : Double,
  ddy : Double,
  steps : Int,
) -> Bool {
  let x0 = self.x0
  let y0 = self.y0
  let cell = self.cell
  let nx = self.nx
  let ny = self.ny
  let mut t = 0
  while t <= steps {
    let f = t.to_double() / steps.to_double()
    let px = ax + ddx * f
    let py = ay + ddy * f
    let ci = gr_js_round((px - x0) / cell).to_int()
    let cj = gr_js_round((py - y0) / cell).to_int()
    if ci < 0 || cj < 0 || ci >= nx || cj >= ny {
      return false
    }
    let cc = c[base + cj * nx + ci].to_int()
    if cc == 0 {
      return false
    }
    t += gr_los_jump[cc] + 1
  }
  true
}

///|
/// 构建某层的切比雪夫清距表（8 邻两遍扫描）
fn GrCtx::build_clr(self : GrCtx, li : Int) -> Unit {
  if self.clr.length() == 0 {
    self.clr = FixedArray::make(self.total, b'\x00')
  }
  let c = self.clr
  let blocked = self.blocked
  let nx = self.nx
  let ny = self.ny
  let base = li * self.stride
  let mut j = 0
  while j < ny {
    let row = base + j * nx
    let mut i = 0
    while i < nx {
      let id = row + i
      if blocked[id] != b'\x00' {
        c[id] = b'\x00'
        i += 1
        continue
      }
      let mut v = 255
      if i > 0 {
        let cand = c[id - 1].to_int() + 1
        if cand < v {
          v = cand
        }
      }
      if j > 0 {
        let u = id - nx
        let cand = c[u].to_int() + 1
        if cand < v {
          v = cand
        }
        if i > 0 {
          let cand2 = c[u - 1].to_int() + 1
          if cand2 < v {
            v = cand2
          }
        }
        if i < nx - 1 {
          let cand3 = c[u + 1].to_int() + 1
          if cand3 < v {
            v = cand3
          }
        }
      }
      c[id] = v.to_byte()
      i += 1
    }
    j += 1
  }
  let mut j = ny - 1
  while j >= 0 {
    let row = base + j * nx
    let mut i = nx - 1
    while i >= 0 {
      let id = row + i
      let mut v = c[id].to_int()
      if v != 0 {
        if i < nx - 1 {
          let cand = c[id + 1].to_int() + 1
          if cand < v {
            v = cand
          }
        }
        if j < ny - 1 {
          let u = id + nx
          let cand = c[u].to_int() + 1
          if cand < v {
            v = cand
          }
          if i < nx - 1 {
            let cand2 = c[u + 1].to_int() + 1
            if cand2 < v {
              v = cand2
            }
          }
          if i > 0 {
            let cand3 = c[u - 1].to_int() + 1
            if cand3 < v {
              v = cand3
            }
          }
        }
        c[id] = v.to_byte()
      }
      i -= 1
    }
    j -= 1
  }
  self.clr_ready[li] = b'\x01'
}

///|
/// 光栅 LOS：格 a → 格 b 是否全在空闲格上
fn GrCtx::raster_los(self : GrCtx, a : Int, b : Int, li : Int) -> Bool {
  let base = li * self.stride
  let rem_a = a - base
  let rem_b = b - base
  if rem_a < 0 || rem_a >= self.stride || rem_b < 0 || rem_b >= self.stride {
    return false
  }
  let nx = self.nx
  let aj = rem_a / nx
  let ai = rem_a - aj * nx
  let bj = rem_b / nx
  let bi = rem_b - bj * nx
  let ax = self.x0 + ai.to_double() * self.cell
  let ay = self.y0 + aj.to_double() * self.cell
  let bx = self.x0 + bi.to_double() * self.cell
  let by = self.y0 + bj.to_double() * self.cell
  let ddx = bx - ax
  let ddy = by - ay
  let dist = hypot2(ddx, ddy)
  let steps = gr_max_i(1, (dist / (self.cell * 0.4)).ceil().to_int())
  if self.los_fast {
    if self.clr_ready[li] == b'\x00' {
      // 清距表建一层约等于 ~stride 次采样的开销：累计采样量够了再建
      self.los_work += steps
      if self.los_work * 2 >= self.stride {
        self.build_clr(li)
      }
    }
    if self.clr_ready[li] != b'\x00' {
      return self.los_skip(self.clr, base, ax, ay, ddx, ddy, steps)
    }
  }
  self.los_plain(base, ax, ay, ddx, ddy, steps)
}

///|
/// 最终图元几何校验：线段到非 soft、异网、同层障碍保持 r + 0.4 净距
fn GrCtx::seg_clear(
  self : GrCtx,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  layer_id : Int,
) -> Bool {
  let par = self.par
  let cell = self.cell
  for k in 0..<par.obstacles.length() {
    let o = par.obstacles[k]
    if o.soft {
      continue
    }
    if o.same_net {
      continue
    }
    if o.layer >= 0 && o.layer != layer_id {
      continue
    }
    let rr = o.r + 0.4
    if o.is_circle {
      if gr_point_seg_dist(o.x, o.y, ax, ay, bx, by) < rr {
        return false
      }
    } else {
      let ox1 = o.x1
      let oy1 = o.y1
      let ox2 = o.x2
      let oy2 = o.y2
      let len = hypot2(ox2 - ox1, oy2 - oy1)
      let steps = gr_min_i(96, gr_max_i(1, (len / (cell * 0.75)).ceil().to_int()))
      let mut s = 0
      while s <= steps {
        let t = s.to_double() / steps.to_double()
        if gr_point_seg_dist(
          ox1 + (ox2 - ox1) * t,
          oy1 + (oy2 - oy1) * t,
          ax,
          ay,
          bx,
          by,
        ) < rr {
          return false
        }
        s += 1
      }
    }
  }
  true
}

///|
/// 求解结果（由 grid_wasm_api.mbt 写回 out_buf）
priv struct GrOut {
  ok : Bool
  reason : Int
  cell : Double
  prims : Array[GrPrim]
  vias : Array[GrStub]
  crossed_present : Bool
  crossed : Array[Int]
  nx : Int
  ny : Int
  mut pops : Int
  mut start_blocked : Int
  mut goal_blocked : Int
}

///|
fn gr_out_fail(reason : Int, cell : Double, nx : Int, ny : Int) -> GrOut {
  {
    ok: false,
    reason,
    cell,
    prims: [],
    vias: [],
    crossed_present: false,
    crossed: [],
    nx,
    ny,
    pops: 0,
    start_blocked: 0,
    goal_blocked: 0,
  }
}

///|
/// 核心入口：gridRouteCore 的移植
fn gr_route(par : GrParsed) -> GrOut {
  let raw_cell = par.raw_cell
  let n_layers = par.layers.length()
  if n_layers == 0 {
    return gr_out_fail(gr_reason_no_layers, raw_cell, 0, 0)
  }
  let src_x = par.src_x
  let src_y = par.src_y
  let dst_x = par.dst_x
  let dst_y = par.dst_y
  let span = hypot2(dst_x - src_x, dst_y - src_y)
  // 走廊外扩：留出绕行余量（最短直线距离的 60% + 150mil）
  let margin = span * 0.6 + 150.0
  let x0 = (gr_min_d(src_x, dst_x) - margin).floor()
  let x1 = (gr_max_d(src_x, dst_x) + margin).ceil()
  let y0 = (gr_min_d(src_y, dst_y) - margin).floor()
  let y1 = (gr_max_d(src_y, dst_y) + margin).ceil()
  let max_cells = par.max_cells
  let mut cell = gr_max_d(4.0, raw_cell)
  let mut nx = 0
  let mut ny = 0
  while true {
    nx = ((x1 - x0) / cell).ceil().to_int() + 1
    ny = ((y1 - y0) / cell).ceil().to_int() + 1
    if nx * ny <= max_cells {
      break
    }
    cell = cell * 1.35
    if cell > 60.0 {
      // TS 这里直接 return fail（cell 字段仍是 req.cell ?? 8）
      return gr_out_fail(gr_reason_cell_too_big, raw_cell, 0, 0)
    }
  }
  let stride = nx * ny
  let total = stride * n_layers
  let inflate = cell * 0.5
  let via_extra = gr_max_d(0.0, par.via_extra)
  let has_via_blocked = via_extra > 0.0
  let has_penalty = (par.flags & gr_flag_pen_present) != 0
  let inf = 1.0 / 0.0
  let blocked = FixedArray::make(total, b'\x00')
  let via_blocked = if has_via_blocked {
    FixedArray::make(total, b'\x00')
  } else {
    FixedArray::make(0, b'\x00')
  }
  let penalty = if has_penalty {
    FixedArray::make(total, 0.0)
  } else {
    FixedArray::make(0, 0.0)
  }
  let stamp = if has_penalty {
    FixedArray::make(total, 0)
  } else {
    FixedArray::make(0, 0)
  }
  let g_score = FixedArray::make(total, inf)
  let lazy_g = FixedArray::make(total, inf)
  let came_from = FixedArray::make(total, -1)
  let lazy_parent = FixedArray::make(total, -1)
  let closed = FixedArray::make(total, b'\x00')
  let goal_mark = FixedArray::make(total, b'\x00')
  let ctx : GrCtx = {
    par,
    x0,
    y0,
    cell,
    nx,
    ny,
    n_layers,
    stride,
    total,
    inflate,
    via_extra,
    via_extra_pad: par.via_extra_pad,
    has_via_extra_pad: (par.flags & gr_flag_has_via_extra_pad) != 0,
    via_in_pad: (par.flags & gr_flag_via_in_pad) != 0,
    has_via_blocked,
    via_blocked,
    blocked,
    has_penalty,
    penalty,
    stamp,
    g_score,
    lazy_g,
    came_from,
    lazy_parent,
    closed,
    goal_mark,
    any_angle: (par.flags & gr_flag_any_angle) != 0,
    los_fast: (par.flags & gr_flag_los_fast) != 0,
    clr_ready: FixedArray::make(n_layers, b'\x00'),
    clr: FixedArray::make(0, b'\x00'),
    los_work: 0,
  }

  // ── 光栅化 ──
  ctx.raster_obstacles()
  ctx.raster_penalties()

  // ── 端点松绑 ──
  let src_lis = gr_pad_lis(par, par.src_pad_layers)
  let dst_lis = gr_pad_lis(par, par.dst_pad_layers)
  let has_src_releases = par.src_releases.length() > 0
  let has_dst_releases = par.dst_releases.length() > 0
  match par.src_pad {
    Some(pad) => ctx.release_pad(pad, src_lis, has_src_releases)
    None => ()
  }
  match par.dst_pad {
    Some(pad) => ctx.release_pad(pad, dst_lis, has_dst_releases)
    None => ()
  }
  for k in 0..<par.src_releases.length() {
    let p = par.src_releases[k]
    ctx.release_disc(p.x, p.y, p.r, src_lis)
  }
  for k in 0..<par.dst_releases.length() {
    let p = par.dst_releases[k]
    ctx.release_disc(p.x, p.y, p.r, dst_lis)
  }
  for k in 0..<par.src_stubs.length() {
    let p = par.src_stubs[k]
    ctx.release_disc(p.sx, p.sy, cell, src_lis)
  }
  for k in 0..<par.dst_stubs.length() {
    let p = par.dst_stubs[k]
    ctx.release_disc(p.sx, p.sy, cell, dst_lis)
  }

  let s_i = gr_clamp_i(gr_js_round((src_x - x0) / cell).to_int(), 0, nx - 1)
  let s_j = gr_clamp_i(gr_js_round((src_y - y0) / cell).to_int(), 0, ny - 1)
  let d_i = gr_clamp_i(gr_js_round((dst_x - x0) / cell).to_int(), 0, nx - 1)
  let d_j = gr_clamp_i(gr_js_round((dst_y - y0) / cell).to_int(), 0, ny - 1)
  let s_id = s_j * nx + s_i
  let d_id = d_j * nx + d_i

  // ── 起点种子 / 终点 ──
  let seeds = gr_seeds_new()
  for k in 0..<src_lis.length() {
    let li = src_lis[k]
    let id = li * stride + s_j * nx + s_i
    seeds.add(id, s_i, s_j, li, false, 0.0, 0.0, 0.0, blocked)
  }
  for k in 0..<par.src_stubs.length() {
    let p = par.src_stubs[k]
    let ci = gr_clamp_i(gr_js_round((p.sx - x0) / cell).to_int(), 0, nx - 1)
    let cj = gr_clamp_i(gr_js_round((p.sy - y0) / cell).to_int(), 0, ny - 1)
    let cost = hypot2(p.sx - src_x, p.sy - src_y)
    for m in 0..<src_lis.length() {
      let li = src_lis[m]
      let id = li * stride + cj * nx + ci
      seeds.add(id, ci, cj, li, true, p.sx, p.sy, cost, blocked)
    }
  }
  let goals = gr_goals_new()
  for k in 0..<dst_lis.length() {
    let li = dst_lis[k]
    let id = li * stride + d_j * nx + d_i
    goals.add(id, false, 0.0, 0.0, 0.0, goal_mark)
  }
  for k in 0..<par.dst_stubs.length() {
    let p = par.dst_stubs[k]
    let ci = gr_clamp_i(gr_js_round((p.sx - x0) / cell).to_int(), 0, nx - 1)
    let cj = gr_clamp_i(gr_js_round((p.sy - y0) / cell).to_int(), 0, ny - 1)
    let sc = hypot2(p.sx - dst_x, p.sy - dst_y)
    for m in 0..<dst_lis.length() {
      let li = dst_lis[m]
      let id = li * stride + cj * nx + ci
      goals.add(id, true, p.sx, p.sy, sc, goal_mark)
    }
  }
  if seeds.i.length() == 0 {
    let out = gr_out_fail(gr_reason_no_seeds, cell, nx, ny)
    out.start_blocked = blocked[s_id].to_int()
    out.goal_blocked = blocked[d_id].to_int()
    return out
  }

  // ── A* / Lazy Theta* ──
  let heap = gr_heap_new()
  let seed_stub_map : @hashmap.HashMap[Int, GrStub] = @hashmap.HashMap::new()
  for k in 0..<seeds.i.length() {
    let si = seeds.i[k]
    let sj = seeds.j[k]
    let li = seeds.li[k]
    let id = li * stride + sj * nx + si
    g_score[id] = seeds.cost[k]
    if seeds.has_stub[k] {
      seed_stub_map.set(id, { sx: seeds.stx[k], sy: seeds.sty[k] })
    }
    let h = hypot2((si - d_i).to_double(), (sj - d_j).to_double()) * cell
    heap.push(seeds.cost[k] + h, id)
  }

  let pre_enabled = (par.flags & gr_flag_precheck) != 0
  let pre_eager = (par.flags & gr_flag_precheck_eager) != 0
  let bfs = gr_bfs_new(pre_enabled, pre_eager)
  let max_pops = par.max_pops
  let mut best = -1
  let mut best_cost = inf
  let mut pops = 0
  while heap.n > 0 {
    pops += 1
    if (pops & 255) == 0 {
      // TS 此处查墙钟 budgetMs 与 isCancelled；WASM 侧改用确定性的 max_pops 上限
      if max_pops > 0 && pops > max_pops {
        break
      }
    }
    if bfs.live && pops >= bfs.after_pops {
      let mut r = 0
      if pops == bfs.after_pops && ctx.bfs_init(bfs, seeds, goals) {
        r = 1
      }
      if r == 0 {
        r = ctx.bfs_advance(bfs, bfs.ratio)
      }
      if r < 0 {
        let out = gr_out_fail(gr_reason_unreachable, cell, nx, ny)
        out.pops = pops
        out.start_blocked = blocked[s_id].to_int()
        out.goal_blocked = blocked[d_id].to_int()
        return out
      }
      if r > 0 {
        bfs.live = false
      }
    }
    let cur = heap.pop()
    if closed[cur] != b'\x00' {
      continue
    }
    closed[cur] = b'\x01'
    let li = cur / stride
    let rem = cur - li * stride
    let j = rem / nx
    let i = rem - j * nx
    if ctx.any_angle && lazy_parent[cur] >= 0 && lazy_g[cur] < g_score[cur] - 1.0e-9 {
      let p = lazy_parent[cur]
      if p / stride == li && ctx.raster_los(p, cur, li) {
        g_score[cur] = lazy_g[cur]
        came_from[cur] = p
      }
      lazy_parent[cur] = -1
    }
    let g = g_score[cur]
    if goal_mark[cur] != b'\x00' {
      let extra = match goals.cost.get(cur) {
        Some(v) => v
        None => 0.0
      }
      let tot = g + extra
      if tot < best_cost {
        best_cost = tot
        best = cur
      }
      // 目标格命中：八字邻接的最优性足够，直接收手
      break
    }
    let base = li * stride
    let p = if ctx.any_angle {
      came_from[cur]
    } else {
      -1
    }
    let p_rem = if p >= 0 {
      p - base
    } else {
      -1
    }
    let has_p = ctx.any_angle && p_rem >= 0 && p_rem < stride
    let mut pj = 0
    let mut pi = 0
    let mut gp = 0.0
    if has_p {
      pj = p_rem / nx
      pi = p_rem - pj * nx
      gp = g_score[p]
    }
    // 同层八邻
    let mut k = 0
    while k < 8 {
      let dx = gr_d8dx[k]
      let dy = gr_d8dy[k]
      let ni = i + dx
      let nj = j + dy
      if ni >= 0 && nj >= 0 && ni < nx && nj < ny {
        let nid = base + nj * nx + ni
        let mut ok = blocked[nid] == b'\x00' && closed[nid] == b'\x00'
        // 斜走禁止切角：两个正交邻格必须都空
        if ok && dx != 0 && dy != 0 {
          if blocked[base + j * nx + ni] != b'\x00' || blocked[base + nj * nx + i] != b'\x00' {
            ok = false
          }
        }
        if ok {
          let w = if k < 4 {
            1.0
          } else {
            gr_sqrt2
          }
          let pen = if ctx.has_penalty {
            ctx.penalty[nid]
          } else {
            0.0
          }
          let ng = g + w * cell + pen
          if ng < g_score[nid] - 1.0e-9 {
            g_score[nid] = ng
            came_from[nid] = cur
            heap.push(
              ng + hypot2((ni - d_i).to_double(), (nj - d_j).to_double()) * cell,
              nid,
            )
          }
          // Lazy Theta* 捷径候选：祖父格直连邻格（同层），弹出时验 LOS
          if has_p {
            let cand = gp + hypot2((ni - pi).to_double(), (nj - pj).to_double()) * cell
            if cand < g_score[nid] - 1.0e-9 && cand < lazy_g[nid] - 1.0e-9 {
              lazy_g[nid] = cand
              lazy_parent[nid] = p
              heap.push(
                cand + hypot2((ni - d_i).to_double(), (nj - d_j).to_double()) * cell,
                nid,
              )
            }
          }
        }
      }
      k += 1
    }
    // 层间过孔边（同格跨层）
    let mut l2 = 0
    while l2 < n_layers {
      if l2 != li {
        let nid = l2 * stride + rem
        let mut ok = blocked[nid] == b'\x00' && closed[nid] == b'\x00'
        if ok && ctx.has_via_blocked {
          if ctx.via_blocked[nid] != b'\x00' || ctx.via_blocked[cur] != b'\x00' {
            ok = false
          }
        }
        if ok {
          let pen = if ctx.has_penalty {
            ctx.penalty[nid]
          } else {
            0.0
          }
          let ng = g + par.via_cost + pen
          if ng < g_score[nid] - 1.0e-9 {
            g_score[nid] = ng
            came_from[nid] = cur
            heap.push(ng + hypot2((i - d_i).to_double(), (j - d_j).to_double()) * cell, nid)
          }
        }
      }
      l2 += 1
    }
  }
  if best < 0 {
    let out = gr_out_fail(gr_reason_no_path, cell, nx, ny)
    out.pops = pops
    out.start_blocked = blocked[s_id].to_int()
    out.goal_blocked = blocked[d_id].to_int()
    return out
  }

  // ── 回溯 ──
  let cells : Array[GrCell] = []
  let mut cur = best
  let mut seed_cell = -1
  while cur != -1 {
    let li = cur / stride
    let rem = cur - li * stride
    let j = rem / nx
    let i = rem - j * nx
    cells.push({ x: x0 + i.to_double() * cell, y: y0 + j.to_double() * cell, layer: par.layers[li] })
    seed_cell = cur
    cur = came_from[cur]
  }
  // reverse
  let mut l = 0
  let mut r = cells.length() - 1
  while l < r {
    let tmp = cells[l]
    cells[l] = cells[r]
    cells[r] = tmp
    l += 1
    r -= 1
  }
  let start_stub : GrStub? = if seed_cell >= 0 {
    seed_stub_map.get(seed_cell)
  } else {
    None
  }
  let goal_stub : GrStub? = goals.stub.get(best)
  match start_stub {
    Some(s) => {
      let c0 = cells[0]
      cells[0] = { x: s.sx, y: s.sy, layer: c0.layer }
    }
    None => ()
  }
  match goal_stub {
    Some(s) => {
      let last = cells[cells.length() - 1]
      cells[cells.length() - 1] = { x: s.sx, y: s.sy, layer: last.layer }
    }
    None => ()
  }

  // ── 化简：去重、去共线 ──
  let pts : Array[GrCell] = []
  for k in 0..<cells.length() {
    let c = cells[k]
    let mut dup = false
    if pts.length() > 0 {
      let last = pts[pts.length() - 1]
      if last.x == c.x && last.y == c.y && last.layer == c.layer {
        dup = true
      }
    }
    if !dup {
      pts.push(c)
    }
  }
  let simplified : Array[GrCell] = []
  simplified.push(pts[0])
  let mut k = 1
  while k < pts.length() - 1 {
    let a = simplified[simplified.length() - 1]
    let b = pts[k]
    let c = pts[k + 1]
    let same_layer = a.layer == b.layer && b.layer == c.layer
    let mut skip = false
    if same_layer {
      let abx = b.x - a.x
      let aby = b.y - a.y
      let bcx = c.x - b.x
      let bcy = c.y - b.y
      let cross = abx * bcy - aby * bcx
      let dot = abx * bcx + aby * bcy
      if cross.abs() < 1.0e-6 && dot > 0.0 {
        skip = true
      }
    }
    if !skip {
      simplified.push(b)
    }
    k += 1
  }
  simplified.push(pts[pts.length() - 1])

  // ── 视线拉直（string pull）──
  let mut pulled : Array[GrCell] = []
  let mut i = 0
  while i < simplified.length() {
    pulled.push(simplified[i])
    let mut run = i + 1
    while run < simplified.length() && simplified[run].layer == simplified[i].layer {
      run += 1
    }
    let mut j = run - 1
    while j > i + 1 &&
      !ctx.seg_clear(
        simplified[i].x,
        simplified[i].y,
        simplified[j].x,
        simplified[j].y,
        simplified[i].layer,
      ) {
      j -= 1
    }
    i = if j > i + 1 {
      j
    } else {
      i + 1
    }
  }

  // ── 生成图元与过孔 ──
  let mut prims : Array[GrPrim] = []
  let vias : Array[GrStub] = []
  if pulled.length() > 0 {
    match start_stub {
      None => {
        let first_layer = pulled[0].layer
        let mut start_idx = -1
        let mut q = 0
        while q < pulled.length() {
          if pulled[q].layer != first_layer {
            break
          }
          if ctx.seg_clear(src_x, src_y, pulled[q].x, pulled[q].y, first_layer) {
            start_idx = q
            break
          }
          q += 1
        }
        if start_idx < 0 {
          return gr_out_fail(gr_reason_start_unreachable, cell, nx, ny)
        }
        if start_idx > 0 {
          let np : Array[GrCell] = []
          let mut z = start_idx
          while z < pulled.length() {
            np.push(pulled[z])
            z += 1
          }
          pulled = np
        }
      }
      Some(_) => ()
    }
    match goal_stub {
      None => {
        let last_layer = pulled[pulled.length() - 1].layer
        let mut end_idx = -1
        let mut q = pulled.length() - 1
        while q >= 0 {
          if pulled[q].layer != last_layer {
            break
          }
          if ctx.seg_clear(dst_x, dst_y, pulled[q].x, pulled[q].y, last_layer) {
            end_idx = q
            break
          }
          q -= 1
        }
        if end_idx < 0 {
          return gr_out_fail(gr_reason_end_unreachable, cell, nx, ny)
        }
        if end_idx + 1 < pulled.length() {
          let np : Array[GrCell] = []
          let mut z = 0
          while z <= end_idx {
            np.push(pulled[z])
            z += 1
          }
          pulled = np
        }
      }
      Some(_) => ()
    }
    // 重新生成图元/过孔（起止格被修剪过）
    let mut k2 = 1
    while k2 < pulled.length() {
      let a = pulled[k2 - 1]
      let b = pulled[k2]
      if a.layer == b.layer {
        if a.x != b.x || a.y != b.y {
          prims.push({ layer: a.layer, x1: a.x, y1: a.y, x2: b.x, y2: b.y })
        }
      } else {
        vias.push({ sx: a.x, sy: a.y })
      }
      k2 += 1
    }
    let first = pulled[0]
    match start_stub {
      None => if hypot2(first.x - src_x, first.y - src_y) > 0.5 {
        let np : Array[GrPrim] = [
          { layer: first.layer, x1: src_x, y1: src_y, x2: first.x, y2: first.y },
        ]
        for z in 0..<prims.length() {
          np.push(prims[z])
        }
        prims = np
      }
      Some(_) => ()
    }
    let last = pulled[pulled.length() - 1]
    match goal_stub {
      None => if hypot2(last.x - dst_x, last.y - dst_y) > 0.5 {
        prims.push({ layer: last.layer, x1: last.x, y1: last.y, x2: dst_x, y2: dst_y })
      }
      Some(_) => ()
    }
  }

  // ── 终检：每段直线逐一过净距 ──
  for k in 0..<prims.length() {
    let p = prims[k]
    if !ctx.seg_clear(p.x1, p.y1, p.x2, p.y2, p.layer) {
      return gr_out_fail(gr_reason_validate_line, cell, nx, ny)
    }
  }
  // 引出段最后拼接（调用方已按真实焊盘轮廓验证）
  match start_stub {
    Some(s) => {
      let layer = if pulled.length() > 0 {
        pulled[0].layer
      } else {
        par.layers[0]
      }
      let np : Array[GrPrim] = [{ layer, x1: src_x, y1: src_y, x2: s.sx, y2: s.sy }]
      for z in 0..<prims.length() {
        np.push(prims[z])
      }
      prims = np
    }
    None => ()
  }
  match goal_stub {
    Some(s) => {
      let layer = if pulled.length() > 0 {
        pulled[pulled.length() - 1].layer
      } else {
        par.layers[0]
      }
      prims.push({ layer, x1: s.sx, y1: s.sy, x2: dst_x, y2: dst_y })
    }
    None => ()
  }

  // ── 协商拥挤：按最终图元统计穿越的罚分网 ──
  let crossed_present = (par.flags & gr_flag_pen_present) != 0
  let crossed : Array[Int] = []
  if crossed_present {
    let seen : @hashmap.HashMap[Int, Bool] = @hashmap.HashMap::new()
    for k in 0..<prims.length() {
      let p = prims[k]
      let minx = gr_min_d(p.x1, p.x2)
      let maxx = gr_max_d(p.x1, p.x2)
      let miny = gr_min_d(p.y1, p.y2)
      let maxy = gr_max_d(p.y1, p.y2)
      for q in 0..<par.pens.length() {
        let o = par.pens[q]
        match seen.get(o.id) {
          Some(_) => continue
          None => ()
        }
        if o.layer >= 0 && o.layer != p.layer {
          continue
        }
        if o.x + o.r < minx ||
          o.x - o.r > maxx ||
          o.y + o.r < miny ||
          o.y - o.r > maxy {
          continue
        }
        if o.is_circle && gr_point_seg_dist(o.x, o.y, p.x1, p.y1, p.x2, p.y2) < o.r {
          seen.set(o.id, true)
          crossed.push(o.id)
        }
      }
    }
    for k in 0..<vias.length() {
      let v = vias[k]
      for q in 0..<par.pens.length() {
        let o = par.pens[q]
        match seen.get(o.id) {
          Some(_) => continue
          None => ()
        }
        if o.is_circle && hypot2(o.x - v.sx, o.y - v.sy) < o.r + via_extra {
          seen.set(o.id, true)
          crossed.push(o.id)
        }
      }
    }
  }
  {
    ok: prims.length() > 0,
    reason: gr_reason_ok,
    cell,
    prims,
    vias,
    crossed_present,
    crossed,
    nx,
    ny,
    pops,
    start_blocked: 0,
    goal_blocked: 0,
  }
}
