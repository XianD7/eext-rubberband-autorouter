///|
/// 全局协商网格（TS `src/router/negotiated-grid.ts` 的逐位移植，rb_ng_*）
///
/// 契约（ABI blob 布局）定义在 `src/router/wasm-ngrid-abi.ts`；本文件只做纯几何/搜索，
/// 不碰 ABI 缓冲区（解码/编码在 `ngrid_wasm_api.mbt`）。
///
/// 逐位对齐要点（与 TS 逐条对应，改任一环都要重跑对拍）：
///  - 坐标/距离一律 f64；`hypot2` 与 V8 `Math.hypot` 逐位一致（与 geom.mbt 同源）
///  - `Math.round` 按 JS 规范（floor 后判 diff >= 0.5，见 ng_js_round）
///  - 二叉堆比较序列与 TS Heap 完全一致（keys → seq 入堆顺序 → 确定性弹出）
///  - 拥挤历史 hTrk/hVia 按 Float32Array 口径累加：先 f64 相加再舍入 f32（ng_f32_round）
///  - 焊盘形状在 TS 侧解析成 (kind, a, b, cos, sin)（cos/sin 由宿主 V8 的 Math.cos/sin
///    算好后传入，避免 WASM libm 与 V8 的末位差异）；距离公式逐条对应 padShapeDistance
///  - 搜索/扩展只依赖迭代与弹出计数，不读墙钟、不回调取消（isCancelled 仅宿主侧把关）
///  - 残余冲突诊断日志（req.debug / log）不实现，不影响 NGResult 任何字段

///|
let ng_dx : Array[Int] = [1, -1, 0, 0, 1, 1, -1, -1]

///|
let ng_dy : Array[Int] = [0, 0, 1, -1, 1, -1, 1, -1]

///|
/// Math.SQRT2 的 f64 位模式（与 V8 常量逐位一致）
let ng_sqrt2 : Double = 1.4142135623730951

///|
/// 拉紧采纳新线段时的浮点余量（TS pullTaut 的 EPS_PULL）
let ng_eps_pull : Double = 0.05

///|
let ng_last_fail_unreachable : Int = 0

///|
let ng_last_fail_expand : Int = 1

///|
let ng_last_fail_budget : Int = 2

///|
let ng_shape_none : Int = 0

///|
let ng_shape_rect : Int = 1

///|
let ng_shape_oval : Int = 2

///|
let ng_shape_roundrect : Int = 3

///|
let ng_shape_ellipse : Int = 4

///|
/// 焊盘（ABI 解码后的形状已归一化：a/b 为半尺寸，cos_r/sin_r 为旋转）
priv struct NgPad {
  x : Double
  y : Double
  extent : Double
  hole_d : Double
  a : Double
  b : Double
  cos_r : Double
  sin_r : Double
  net_id : Int
  /// 0 NONE / 1 RECT / 2 OVAL / 3 ROUNDRECT / 4 ELLIPSE
  shape_kind : Int
  /// bit0 = 层 1，bit1 = 层 2
  layer_mask : Int
}

///|
priv struct NgSeg {
  layer : Int
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
}

///|
priv struct NgFixed {
  net_id : Int
  segs : Array[NgSeg]
  vias : Array[Pt]
  /// 宿主已合并 `fx.escalatable && netByName.has(name)`
  escalatable : Bool
}

///|
priv struct NgStatic {
  is_capsule : Bool
  x : Double
  y : Double
  r : Double
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
  layer : Int
  has_layer : Bool
  /// -1 = 无网
  net_id : Int
  board : Bool
}

///|
priv struct NgNet {
  pads : Array[Int]
}

///|
priv struct NgParticipant {
  net_id : Int
  /// 网络名是否在 req.nets 中（决定是否进入参与者集合）
  in_nets : Bool
}

///|
priv struct NgRules {
  trk_trk : Double
  trk_pad : Double
  trk_hole_extra : Double
  trk_via : Double
  via_via : Double
  via_via_same : Double
  via_pad : Double
  via_pad_same : Double
  via_hole_extra : Double
  static_trk_extra : Double
  static_via_extra : Double
  slack : Double
}

///|
priv struct NgParsed {
  cell : Double
  via_cost : Double
  max_total_expand : Double
  fixed_penalty : Double
  max_cell : Double
  max_iter : Int
  max_expand : Int
  max_escalate : Int
  max_nodes : Int
  layer_count : Int
  via_in_pad : Bool
  pads : Array[NgPad]
  nets : Array[NgNet]
  participants : Array[NgParticipant]
  fixed : Array[NgFixed]
  statics : Array[NgStatic]
  rules : NgRules
}

///|
priv struct NgStamp {
  trk : Array[Int]
  via : Array[Int]
}

///|
priv struct NgChain {
  layer : Int
  pts : Array[Pt]
}

///|
priv struct NgRoute {
  chains : Array[NgChain]
  vias : Array[Pt]
  trk_nodes : Array[Int]
  via_cols : Array[Int]
  stamp : NgStamp
}

///|
priv struct NgJoin {
  pad : Int
  node : Int
}

///|
priv struct NgCand {
  k : Int
  d : Double
}

///|
priv struct NgGeo {
  chains : Array[NgChain]
  vias : Array[Pt]
  trk_nodes : Array[Int]
  via_cols : Array[Int]
}

///|
priv struct NgRouted {
  net_id : Int
  chains : Array[NgChain]
  vias : Array[Pt]
}

///|
priv struct NgResult {
  ok : Bool
  /// 0 ok / 1 empty bbox / 2 grid too large
  reason : Int
  iterations : Int
  converged : Bool
  expansions : Int
  cell : Double
  w : Int
  h : Int
  routed : Array[NgRouted]
  failed : Array[Int]
  escalated : Array[Int]
}

///|
/// 求解上下文：网格几何 + 占据/历史/搜索/协商状态（对应 TS negotiatedGridRoute 的闭包变量）
priv struct NgCtx {
  par : NgParsed
  l : Int
  w : Int
  h : Int
  n : Int
  ln : Int
  x0 : Double
  y0 : Double
  cell : Double
  slack : Double
  mut total_expand : Int
  mut fix_pen : Double
  mut pf : Double
  mut last_fail : Int
  s_trk : FixedArray[Int]
  s_via : FixedArray[Int]
  mark_t : FixedArray[Int]
  mark_v : FixedArray[Int]
  mut m_epoch : Int
  f_trk : FixedArray[Int]
  f_via : FixedArray[Int]
  f_own_t : FixedArray[Int]
  f_own_v : FixedArray[Int]
  f_stamps : Array[NgStamp?]
  f_sorted : Array[NgStamp?]
  f_active : FixedArray[Bool]
  fixed_of_net : FixedArray[Int]
  o_trk : FixedArray[Int]
  o_via : FixedArray[Int]
  h_trk : FixedArray[Double]
  h_via : FixedArray[Double]
  routes : Array[NgRoute?]
  pad_node_cache : Array[Array[Int]?]
  g_arr : FixedArray[Double]
  par_arr : FixedArray[Int]
  dir_of : FixedArray[Int]
  seen : FixedArray[Int]
  closed : FixedArray[Int]
  goal : FixedArray[Int]
  mut s_epoch : Int
  heap : NgHeap
  turn_tab : FixedArray[Double]
  step : FixedArray[Double]
  tree_mark : FixedArray[Int]
  path_mark : FixedArray[Int]
  mut t_epoch : Int
  mark_own_t : FixedArray[Int]
  mark_own_v : FixedArray[Int]
  mut o_epoch : Int
  conf_cnt : FixedArray[Int]
  conf_flag : FixedArray[Bool]
  cross_fixed : FixedArray[Bool]
  part : Array[Int]
  part_set : FixedArray[Bool]
  escalated : FixedArray[Bool]
  mut escalated_count : Int
  escalated_order : Array[Int]
  restored : FixedArray[Bool]
  dead : FixedArray[Bool]
  dropped : FixedArray[Bool]
}

///|
/// 把 f64 舍入到 f32 再提升回 f64（精确模拟 TS Float32Array 的读写）
extern "wasm" fn ng_f32_round(x : Double) -> Double =
  #|(func (param f64) (result f64) local.get 0 f32.demote_f64 f64.promote_f32)

///|
fn ng_min_i(a : Int, b : Int) -> Int {
  if a < b {
    a
  } else {
    b
  }
}

///|
fn ng_max_i(a : Int, b : Int) -> Int {
  if a > b {
    a
  } else {
    b
  }
}

///|
/// JS Math.round（半值朝 +∞，避免 `x + 0.5` 在 0.49999999999999994 处双舍入）
fn ng_js_round(x : Double) -> Double {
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
/// TS segDist：点 (px,py) 到线段 (a,b)
fn ng_seg_dist(
  px : Double,
  py : Double,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
) -> Double {
  let dx = bx - ax
  let dy = by - ay
  let l2 = dx * dx + dy * dy
  let mut t = if l2 > 0.0 {
    ((px - ax) * dx + (py - ay) * dy) / l2
  } else {
    0.0
  }
  if t < 0.0 {
    t = 0.0
  } else if t > 1.0 {
    t = 1.0
  }
  hypot2(px - (ax + dx * t), py - (ay + dy * t))
}

///|
/// TS segSegDist：相交（严格异号）→ 0；否则四个端点到对边距离的最小值。
/// 注意与 tgeom.mbt 的 seg_seg_dist 不同（后者把共线/端点接触也算相交）。
fn ng_seg_seg_dist(
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  cx : Double,
  cy : Double,
  dx : Double,
  dy : Double,
) -> Double {
  let o = fn(
    px : Double,
    py : Double,
    qx : Double,
    qy : Double,
    rx : Double,
    ry : Double,
  ) -> Double {
    (qx - px) * (ry - py) - (qy - py) * (rx - px)
  }
  let d1 = o(ax, ay, bx, by, cx, cy)
  let d2 = o(ax, ay, bx, by, dx, dy)
  let d3 = o(cx, cy, dx, dy, ax, ay)
  let d4 = o(cx, cy, dx, dy, bx, by)
  if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
    ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
    return 0.0
  }
  ng_seg_dist(ax, ay, cx, cy, dx, dy)
  .min(ng_seg_dist(bx, by, cx, cy, dx, dy))
  .min(ng_seg_dist(cx, cy, ax, ay, bx, by))
  .min(ng_seg_dist(dx, dy, ax, ay, bx, by))
}

///|
/// TS padShapeDistance 的 WASM 侧等价（形状已由宿主归一化并编码 cos/sin）
fn ng_pad_dist(pd : NgPad, x : Double, y : Double) -> Double {
  let dx = x - pd.x
  let dy = y - pd.y
  if pd.shape_kind == ng_shape_none {
    return hypot2(dx, dy)
  }
  let lx = dx * pd.cos_r + dy * pd.sin_r
  let ly = -dx * pd.sin_r + dy * pd.cos_r
  let a = pd.a
  let b = pd.b
  if pd.shape_kind == ng_shape_rect {
    let qx = lx.abs() - a
    let qy = ly.abs() - b
    if qx <= 0.0 && qy <= 0.0 {
      return qx.max(qy)
    }
    return hypot2(qx.max(0.0), qy.max(0.0))
  } else if pd.shape_kind == ng_shape_oval || pd.shape_kind == ng_shape_roundrect {
    let r = a.min(b)
    let half = a.max(b) - r
    let along = if b >= a {
      ly
    } else {
      lx
    }
    let perp = if b >= a {
      lx
    } else {
      ly
    }
    hypot2(perp, (along.abs() - half).max(0.0)) - r
  } else {
    // ELLIPSE（含近圆与未知形状名）
    if (a - b).abs() < 0.01 {
      return hypot2(lx, ly) - a
    }
    let k = hypot2(lx / a, ly / b)
    (k - 1.0) * a.min(b)
  }
}

///|
/// TS padSegMin：线段到焊盘铜皮的最小有符号距离（粗采样 + 黄金分割细化）
fn ng_pad_seg_min(
  pd : NgPad,
  ax : Double,
  ay : Double,
  bx : Double,
  by : Double,
  reach : Double,
) -> Double {
  let dx = bx - ax
  let dy = by - ay
  let a = dx * dx + dy * dy
  let mut t0 = 0.0
  let mut t1 = 1.0
  if a > 1.0e-12 {
    let rr = pd.extent + reach + 1.0
    let fx = ax - pd.x
    let fy = ay - pd.y
    let b = 2.0 * (fx * dx + fy * dy)
    let c = fx * fx + fy * fy - rr * rr
    let disc = b * b - 4.0 * a * c
    if disc < 0.0 {
      return 1.0 / 0.0
    }
    let sq = disc.sqrt()
    t0 = 0.0.max((-b - sq) / (2.0 * a))
    t1 = 1.0.min((-b + sq) / (2.0 * a))
    if t0 > t1 {
      return 1.0 / 0.0
    }
  } else {
    return ng_pad_dist(pd, ax, ay)
  }
  let n = ng_max_i(1, (a.sqrt() * (t1 - t0) / 0.5).ceil().to_int())
  let mut best = 1.0 / 0.0
  let mut bk = 0
  let mut k = 0
  while k <= n {
    let t = t0 + (t1 - t0) * k.to_double() / n.to_double()
    let d = ng_pad_dist(pd, ax + dx * t, ay + dy * t)
    if d < best {
      best = d
      bk = k
    }
    k += 1
  }
  let bk_lo = if bk > 0 {
    bk - 1
  } else {
    0
  }
  let bk_hi = if bk + 1 < n {
    bk + 1
  } else {
    n
  }
  let mut lo = t0 + (t1 - t0) * bk_lo.to_double() / n.to_double()
  let mut hi = t0 + (t1 - t0) * bk_hi.to_double() / n.to_double()
  let g = (5.0.sqrt() - 1.0) / 2.0
  let mut c1 = hi - g * (hi - lo)
  let mut c2 = lo + g * (hi - lo)
  let mut f1 = ng_pad_dist(pd, ax + dx * c1, ay + dy * c1)
  let mut f2 = ng_pad_dist(pd, ax + dx * c2, ay + dy * c2)
  let mut it = 0
  while it < 40 && hi - lo > 1.0e-6 {
    if f1 <= f2 {
      hi = c2
      c2 = c1
      f2 = f1
      c1 = hi - g * (hi - lo)
      f1 = ng_pad_dist(pd, ax + dx * c1, ay + dy * c1)
    } else {
      lo = c1
      c1 = c2
      f1 = f2
      c2 = lo + g * (hi - lo)
      f2 = ng_pad_dist(pd, ax + dx * c2, ay + dy * c2)
    }
    it += 1
  }
  best.min(f1).min(f2)
}

///|
/// TS orderChains：相邻两链尽量不首尾相接（≤15mil 会被 mergePrims 合并共线段）
fn ng_order_chains(chains : Array[NgChain]) -> Array[NgChain] {
  if chains.length() <= 1 {
    return chains
  }
  let n = chains.length()
  let used = FixedArray::make(n, false)
  let out : Array[NgChain] = []
  let far = fn(a : Pt, b : Pt) -> Bool {
    hypot2(a.x - b.x, a.y - b.y) > 15.0
  }
  let mut cur = chains[0]
  used[0] = true
  out.push(cur)
  let mut count = 1
  while count < n {
    let end = cur.pts[cur.pts.length() - 1]
    let mut pick = -1
    let mut rev = false
    let mut k = 0
    while k < n {
      if !used[k] {
        let c = chains[k]
        let st = c.pts[0]
        let en = c.pts[c.pts.length() - 1]
        if far(st, end) && far(en, end) {
          pick = k
          rev = false
          break
        }
      }
      k += 1
    }
    if pick < 0 {
      let mut k2 = 0
      while k2 < n {
        if !used[k2] {
          let c = chains[k2]
          if far(c.pts[0], end) {
            pick = k2
            rev = false
            break
          }
          if far(c.pts[c.pts.length() - 1], end) {
            pick = k2
            rev = true
            break
          }
        }
        k2 += 1
      }
    }
    if pick < 0 {
      let mut k3 = 0
      while k3 < n {
        if !used[k3] {
          pick = k3
          break
        }
        k3 += 1
      }
    }
    used[pick] = true
    let picked = chains[pick]
    if rev {
      let pts : Array[Pt] = []
      let mut i = picked.pts.length() - 1
      while i >= 0 {
        pts.push(picked.pts[i])
        i -= 1
      }
      cur = { layer: picked.layer, pts }
    } else {
      cur = picked
    }
    out.push(cur)
    count += 1
  }
  out
}

///|
/// 二叉最小堆（与 TS Heap 比较序列一致：keys 升序，同键按入堆 seq 升序）
priv struct NgHeap {
  mut keys : FixedArray[Double]
  mut vals : FixedArray[Int]
  mut seq : FixedArray[Double]
  mut n : Int
  mut counter : Int
}

///|
fn ng_heap_new() -> NgHeap {
  {
    keys: FixedArray::make(16384, 0.0),
    vals: FixedArray::make(16384, 0),
    seq: FixedArray::make(16384, 0.0),
    n: 0,
    counter: 0,
  }
}

///|
fn NgHeap::clear(self : NgHeap) -> Unit {
  self.n = 0
  self.counter = 0
}

///|
fn NgHeap::less(self : NgHeap, i : Int, j : Int) -> Bool {
  let a = self.keys[i]
  let b = self.keys[j]
  a < b || (a == b && self.seq[i] < self.seq[j])
}

///|
fn NgHeap::swap(self : NgHeap, i : Int, j : Int) -> Unit {
  let k = self.keys[i]
  self.keys[i] = self.keys[j]
  self.keys[j] = k
  let v = self.vals[i]
  self.vals[i] = self.vals[j]
  self.vals[j] = v
  let s = self.seq[i]
  self.seq[i] = self.seq[j]
  self.seq[j] = s
}

///|
fn NgHeap::push(self : NgHeap, key : Double, val : Int) -> Unit {
  if self.n == self.keys.length() {
    let m = self.n * 2
    let nk = FixedArray::make(m, 0.0)
    let nv = FixedArray::make(m, 0)
    let ns = FixedArray::make(m, 0.0)
    for i in 0..<self.n {
      nk[i] = self.keys[i]
      nv[i] = self.vals[i]
      ns[i] = self.seq[i]
    }
    self.keys = nk
    self.vals = nv
    self.seq = ns
  }
  let mut i = self.n
  self.n = i + 1
  self.keys[i] = key
  self.vals[i] = val
  self.seq[i] = self.counter.to_double()
  self.counter += 1
  while i > 0 {
    let p = (i - 1) / 2
    if !self.less(i, p) {
      break
    }
    self.swap(i, p)
    i = p
  }
}

///|
fn NgHeap::pop_val(self : NgHeap) -> Int {
  let top = self.vals[0]
  let n = self.n - 1
  self.n = n
  if n > 0 {
    self.keys[0] = self.keys[n]
    self.vals[0] = self.vals[n]
    self.seq[0] = self.seq[n]
    let mut i = 0
    while true {
      let l = 2 * i + 1
      let r = l + 1
      let mut m = i
      if l < n && self.less(l, m) {
        m = l
      }
      if r < n && self.less(r, m) {
        m = r
      }
      if m == i {
        break
      }
      self.swap(i, m)
      i = m
    }
  }
  top
}

///|
fn ng_pad_has_layer(pd : NgPad, layer : Int) -> Bool {
  if layer == 1 {
    (pd.layer_mask & 1) != 0
  } else if layer == 2 {
    (pd.layer_mask & 2) != 0
  } else {
    false
  }
}

///|
/// 搜索启发式（TS hOf：sqrt(dx²+dy²) - treach，>0 时乘 HW=1.25）
fn ng_h_of(x : Double, y : Double, tx : Double, ty : Double, treach : Double) -> Double {
  let dx = x - tx
  let dy = y - ty
  let d = (dx * dx + dy * dy).sqrt() - treach
  if d > 0.0 {
    d * 1.25
  } else {
    0.0
  }
}

///|
fn NgCtx::gx(self : NgCtx, i : Int) -> Double {
  self.x0 + (i % self.w).to_double() * self.cell
}

///|
fn NgCtx::gy(self : NgCtx, i : Int) -> Double {
  self.y0 + (i / self.w).to_double() * self.cell
}

///|
fn NgCtx::node_at(self : NgCtx, x : Double, y : Double) -> Int {
  let ix = ng_js_round((x - self.x0) / self.cell).to_int()
  let iy = ng_js_round((y - self.y0) / self.cell).to_int()
  if ix < 0 || iy < 0 || ix >= self.w || iy >= self.h {
    return -1
  }
  iy * self.w + ix
}

///|
fn NgCtx::merge_trk(self : NgCtx, k : Int, owner : Int) -> Unit {
  let cur = self.s_trk[k]
  if cur == -1 {
    return
  }
  if owner == -1 {
    self.s_trk[k] = -1
    return
  }
  if cur == 0 {
    self.s_trk[k] = owner
  } else if cur != owner {
    self.s_trk[k] = -1
  }
}

///|
fn NgCtx::merge_via(self : NgCtx, k : Int, owner : Int) -> Unit {
  let cur = self.s_via[k]
  if cur == -1 {
    return
  }
  if owner == -1 {
    self.s_via[k] = -1
    return
  }
  if cur == 0 {
    self.s_via[k] = owner
  } else if cur != owner {
    self.s_via[k] = -1
  }
}

///|
fn NgCtx::apply_stamp(self : NgCtx, st : NgStamp, sgn : Int) -> Unit {
  let trk = st.trk
  let mut i = 0
  while i < trk.length() {
    let k = trk[i]
    self.o_trk[k] += sgn
    i += 1
  }
  let via = st.via
  let mut j = 0
  while j < via.length() {
    let k = via[j]
    self.o_via[k] += sgn
    j += 1
  }
}

///|
/// TS computeStamp：把网几何（segs/vias）光栅化成禁区节点集（带 epoch 去重）
fn NgCtx::compute_stamp(self : NgCtx, segs : Array[NgSeg], vias : Array[Pt]) -> NgStamp {
  self.m_epoch += 1
  let e = self.m_epoch
  let rules = self.par.rules
  let trk : Array[Int] = []
  let via : Array[Int] = []
  let t_tt = rules.trk_trk + self.slack
  let t_tv = rules.trk_via + self.slack
  let t_vv = rules.via_via + self.slack
  let m_seg = t_tt.max(t_tv)
  let mut si = 0
  while si < segs.length() {
    let s = segs[si]
    si += 1
    if s.layer < 1 || s.layer > self.l {
      continue
    }
    let base = (s.layer - 1) * self.n
    let ax = s.x1.min(s.x2) - m_seg
    let bx = s.x1.max(s.x2) + m_seg
    let ay = s.y1.min(s.y2) - m_seg
    let by = s.y1.max(s.y2) + m_seg
    let ix0 = ng_max_i(0, ((ax - self.x0) / self.cell).ceil().to_int())
    let ix1 = ng_min_i(self.w - 1, ((bx - self.x0) / self.cell).floor().to_int())
    let iy0 = ng_max_i(0, ((ay - self.y0) / self.cell).ceil().to_int())
    let iy1 = ng_min_i(self.h - 1, ((by - self.y0) / self.cell).floor().to_int())
    let mut iy = iy0
    while iy <= iy1 {
      let y = self.y0 + iy.to_double() * self.cell
      let row = iy * self.w
      let mut ix = ix0
      while ix <= ix1 {
        let i = row + ix
        let x = self.x0 + ix.to_double() * self.cell
        let d = ng_seg_dist(x, y, s.x1, s.y1, s.x2, s.y2)
        if d < t_tt && self.mark_t[base + i] != e {
          self.mark_t[base + i] = e
          trk.push(base + i)
        }
        if d < t_tv && self.mark_v[i] != e {
          self.mark_v[i] = e
          via.push(i)
        }
        ix += 1
      }
      iy += 1
    }
  }
  let m_via = t_tv.max(t_vv)
  let mut vi = 0
  while vi < vias.length() {
    let v = vias[vi]
    vi += 1
    let ax = v.x - m_via
    let bx = v.x + m_via
    let ay = v.y - m_via
    let by = v.y + m_via
    let ix0 = ng_max_i(0, ((ax - self.x0) / self.cell).ceil().to_int())
    let ix1 = ng_min_i(self.w - 1, ((bx - self.x0) / self.cell).floor().to_int())
    let iy0 = ng_max_i(0, ((ay - self.y0) / self.cell).ceil().to_int())
    let iy1 = ng_min_i(self.h - 1, ((by - self.y0) / self.cell).floor().to_int())
    let mut iy = iy0
    while iy <= iy1 {
      let y = self.y0 + iy.to_double() * self.cell
      let row = iy * self.w
      let mut ix = ix0
      while ix <= ix1 {
        let i = row + ix
        let x = self.x0 + ix.to_double() * self.cell
        let d = hypot2(x - v.x, y - v.y)
        if d < t_tv {
          let mut l = 0
          while l < self.l {
            let k = l * self.n + i
            if self.mark_t[k] != e {
              self.mark_t[k] = e
              trk.push(k)
            }
            l += 1
          }
        }
        if d < t_vv && self.mark_v[i] != e {
          self.mark_v[i] = e
          via.push(i)
        }
        ix += 1
      }
      iy += 1
    }
  }
  { trk, via }
}

///|
/// TS joinStaticClear：焊盘中心 → 起落节点的接线段对异网焊盘/静态障碍的精确净距
fn NgCtx::join_static_clear(self : NgCtx, p : Int, layer : Int, x : Double, y : Double) -> Bool {
  let pads = self.par.pads
  let pd = pads[p]
  if hypot2(x - pd.x, y - pd.y) < 1.0e-9 {
    return true
  }
  let min_x = pd.x.min(x)
  let max_x = pd.x.max(x)
  let min_y = pd.y.min(y)
  let max_y = pd.y.max(y)
  let rules = self.par.rules
  let mut qi = 0
  while qi < pads.length() {
    let q = pads[qi]
    qi += 1
    if q.net_id == pd.net_id {
      continue
    }
    let hole_need = if q.hole_d > 0.0 {
      q.hole_d / 2.0 + rules.trk_hole_extra
    } else {
      0.0
    }
    let reach = q.extent + rules.trk_pad.max(hole_need) + 1.0
    if q.x + reach < min_x || q.x - reach > max_x || q.y + reach < min_y ||
      q.y - reach > max_y {
      continue
    }
    if ng_pad_has_layer(q, layer) &&
      ng_pad_seg_min(q, pd.x, pd.y, x, y, rules.trk_pad) < rules.trk_pad {
      return false
    }
    if q.hole_d > 0.0 &&
      ng_seg_dist(q.x, q.y, pd.x, pd.y, x, y) < q.hole_d / 2.0 + rules.trk_hole_extra {
      return false
    }
  }
  let statics = self.par.statics
  let mut oi = 0
  while oi < statics.length() {
    let o = statics[oi]
    oi += 1
    if o.net_id >= 0 && o.net_id == pd.net_id {
      continue
    }
    if o.has_layer && o.layer != layer {
      continue
    }
    let need = o.r + rules.static_trk_extra
    let ox0 = if o.is_capsule {
      o.x1.min(o.x2)
    } else {
      o.x
    }
    let ox1 = if o.is_capsule {
      o.x1.max(o.x2)
    } else {
      o.x
    }
    let oy0 = if o.is_capsule {
      o.y1.min(o.y2)
    } else {
      o.y
    }
    let oy1 = if o.is_capsule {
      o.y1.max(o.y2)
    } else {
      o.y
    }
    if ox1 + need < min_x || ox0 - need > max_x || oy1 + need < min_y ||
      oy0 - need > max_y {
      continue
    }
    let d = if o.is_capsule {
      ng_seg_seg_dist(pd.x, pd.y, x, y, o.x1, o.y1, o.x2, o.y2)
    } else {
      ng_seg_dist(o.x, o.y, pd.x, pd.y, x, y)
    }
    if d < need {
      return false
    }
  }
  true
}

///|
/// 焊盘铜皮节点（起落点集合）：0 / 2 / 4 mil 三档放宽，按 (距离, 节点编码) 升序
fn NgCtx::pad_nodes(self : NgCtx, p : Int) -> Array[Int] {
  match self.pad_node_cache[p] {
    Some(arr) => return arr
    None => ()
  }
  let pd = self.par.pads[p]
  let own = pd.net_id + 1
  let thrs : Array[Int] = [0, 2, 4]
  let res : Array[Int] = []
  let mut found = false
  let mut ti = 0
  while ti < 3 && !found {
    let thr = thrs[ti]
    ti += 1
    let cands : Array[NgCand] = []
    let reach = pd.extent + thr.to_double() + self.cell
    let ax = pd.x - reach
    let bx = pd.x + reach
    let ay = pd.y - reach
    let by = pd.y + reach
    let ix0 = ng_max_i(0, ((ax - self.x0) / self.cell).ceil().to_int())
    let ix1 = ng_min_i(self.w - 1, ((bx - self.x0) / self.cell).floor().to_int())
    let iy0 = ng_max_i(0, ((ay - self.y0) / self.cell).ceil().to_int())
    let iy1 = ng_min_i(self.h - 1, ((by - self.y0) / self.cell).floor().to_int())
    let mut iy = iy0
    while iy <= iy1 {
      let y = self.y0 + iy.to_double() * self.cell
      let row = iy * self.w
      let mut ix = ix0
      while ix <= ix1 {
        let i = row + ix
        let x = self.x0 + ix.to_double() * self.cell
        let d = ng_pad_dist(pd, x, y)
        if d <= thr.to_double() {
          let dc = hypot2(x - pd.x, y - pd.y)
          if !(thr > 0 && d > 0.0 && dc < 2.5) {
            let mut l = 1
            while l <= self.l {
              if ng_pad_has_layer(pd, l) {
                let k = (l - 1) * self.n + i
                let s = self.s_trk[k]
                if (s == 0 || s == own) && self.join_static_clear(p, l, x, y) {
                  cands.push({ k, d: dc })
                }
              }
              l += 1
            }
          }
        }
        ix += 1
      }
      iy += 1
    }
    if cands.length() > 0 {
      found = true
      cands.sort_by(fn(a : NgCand, b : NgCand) -> Int {
        if a.d < b.d {
          -1
        } else if a.d > b.d {
          1
        } else if a.k < b.k {
          -1
        } else if a.k > b.k {
          1
        } else {
          0
        }
      })
      let mut ci = 0
      while ci < cands.length() {
        res.push(cands[ci].k)
        ci += 1
      }
    }
  }
  self.pad_node_cache[p] = Some(res)
  res
}

///|
/// 多源 A*（TS search 的逐位移植）。返回节点序列（源 → 目标）或 None；
/// 失败原因写入 self.last_fail（0 无路 / 1 单次弹出上限 / 2 总量上限）。
fn NgCtx::search(
  self : NgCtx,
  own : Int,
  sources : Array[Int],
  goals : Array[Int],
  tx : Double,
  ty : Double,
  treach : Double,
  own_vias : Array[Int],
) -> Array[Int]? {
  self.s_epoch += 1
  let e = self.s_epoch
  self.heap.clear()
  self.last_fail = ng_last_fail_unreachable
  let mut gi = 0
  while gi < goals.length() {
    self.goal[goals[gi]] = e
    gi += 1
  }
  let mut si = 0
  while si < sources.length() {
    let s = sources[si]
    si += 1
    if self.seen[s] == e {
      continue
    }
    self.seen[s] = e
    self.g_arr[s] = 0.0
    self.par_arr[s] = -1
    self.dir_of[s] = -1
    let i = s % self.n
    self.heap.push(ng_h_of(self.gx(i), self.gy(i), tx, ty, treach), s)
  }
  let v_same = self.par.rules.via_via_same / self.cell
  let v_same2 = v_same * v_same
  let mut pops = 0
  while self.heap.n > 0 {
    let u = self.heap.pop_val()
    if self.closed[u] == e {
      continue
    }
    self.closed[u] = e
    if self.goal[u] == e {
      let path : Array[Int] = []
      let mut c = u
      while c != -1 {
        path.push(c)
        c = self.par_arr[c]
      }
      let mut li = 0
      let mut ri = path.length() - 1
      while li < ri {
        let tmp = path[li]
        path[li] = path[ri]
        path[ri] = tmp
        li += 1
        ri -= 1
      }
      self.total_expand += pops
      return Some(path)
    }
    pops += 1
    if pops > self.par.max_expand {
      self.last_fail = ng_last_fail_expand
      break
    }
    if self.total_expand.to_double() + pops.to_double() > self.par.max_total_expand {
      self.last_fail = ng_last_fail_budget
      break
    }
    let lyr = if u >= self.n {
      1
    } else {
      0
    }
    let base = lyr * self.n
    let i = u - base
    let iy = i / self.w
    let ix = i - iy * self.w
    let gu = self.g_arr[u]
    let du = self.dir_of[u]
    let mut d = 0
    while d < 8 {
      let nx = ix + ng_dx[d]
      let ny = iy + ng_dy[d]
      if nx < 0 || ny < 0 || nx >= self.w || ny >= self.h {
        d += 1
        continue
      }
      let v = base + ny * self.w + nx
      if self.closed[v] == e {
        d += 1
        continue
      }
      let st = self.s_trk[v]
      if st == -1 || (st != 0 && st != own) {
        d += 1
        continue
      }
      let len = self.step[d]
      let mut c = len * (1.0 + self.h_trk[v]) *
        (1.0 + self.pf * self.o_trk[v].to_double())
      if self.f_trk[v] > 0 {
        c += self.fix_pen * (len / self.cell)
      }
      if du >= 0 {
        c += self.turn_tab[du * 8 + d]
      }
      let ng = gu + c
      if self.seen[v] != e || ng < self.g_arr[v] {
        self.seen[v] = e
        self.g_arr[v] = ng
        self.par_arr[v] = u
        self.dir_of[v] = d
        let hv = ng_h_of(
          self.x0 + nx.to_double() * self.cell,
          self.y0 + ny.to_double() * self.cell,
          tx,
          ty,
          treach,
        )
        self.heap.push(ng + hv, v)
      }
      d += 1
    }
    if self.l == 2 {
      let v = (1 - lyr) * self.n + i
      let mut ok_via = self.closed[v] != e
      if ok_via {
        let sv = self.s_via[i]
        if sv == -1 || (sv != 0 && sv != own) {
          ok_via = false
        }
      }
      if ok_via {
        let st = self.s_trk[v]
        if st == -1 || (st != 0 && st != own) {
          ok_via = false
        }
      }
      if ok_via {
        let mut jj = 0
        while jj < own_vias.length() {
          let j = own_vias[jj]
          jj += 1
          if j == i {
            continue
          }
          let jy = j / self.w
          let jx = j - jy * self.w
          let ddx = (jx - ix).to_double()
          let ddy = (jy - iy).to_double()
          if ddx * ddx + ddy * ddy < v_same2 {
            ok_via = false
            break
          }
        }
      }
      if ok_via {
        let mut c = self.par.via_cost * (1.0 + self.h_via[i]) *
          (1.0 + self.pf * self.o_via[i].to_double()) +
          self.cell * (1.0 + self.h_trk[v]) * (1.0 + self.pf * self.o_trk[v].to_double())
        if self.f_via[i] > 0 {
          c += self.fix_pen * 4.0
        }
        if self.f_trk[v] > 0 {
          c += self.fix_pen
        }
        let ng = gu + c
        if self.seen[v] != e || ng < self.g_arr[v] {
          self.seen[v] = e
          self.g_arr[v] = ng
          self.par_arr[v] = u
          self.dir_of[v] = -1
          let hv = ng_h_of(
            self.x0 + ix.to_double() * self.cell,
            self.y0 + iy.to_double() * self.cell,
            tx,
            ty,
            treach,
          )
          self.heap.push(ng + hv, v)
        }
      }
    }
  }
  self.total_expand += pops
  None
}

///|
/// TS buildGeometry：路径节点图 → 同层折线链（共线内点化简）+ 接入段 + 占据节点
fn NgCtx::build_geometry(
  self : NgCtx,
  paths : Array[Array[Int]],
  joins : Array[NgJoin],
) -> NgGeo {
  let a_ids : @hashmap.HashMap[Int, Int] = @hashmap.HashMap::new()
  let a_nbrs : Array[Array[Int]] = []
  let a_used : Array[Array[Bool]] = []
  let a_verts : Array[Int] = []
  let get_idx = fn(v : Int) -> Int {
    match a_ids.get(v) {
      Some(i) => i
      None => {
        let i = a_verts.length()
        a_ids.set(v, i)
        a_verts.push(v)
        let nb : Array[Int] = []
        a_nbrs.push(nb)
        let us : Array[Bool] = []
        a_used.push(us)
        i
      }
    }
  }
  let find_nbr = fn(v : Int, w : Int) -> Int {
    match a_ids.get(v) {
      None => -1
      Some(iv) => {
        let nb = a_nbrs[iv]
        let mut res = -1
        let mut k = 0
        while k < nb.length() {
          if nb[k] == w {
            res = k
            break
          }
          k += 1
        }
        res
      }
    }
  }
  let add_edge = fn(a : Int, b : Int) -> Unit {
    if find_nbr(a, b) >= 0 {
      return
    }
    let ia = get_idx(a)
    let ib = get_idx(b)
    a_nbrs[ia].push(b)
    a_used[ia].push(false)
    a_nbrs[ib].push(a)
    a_used[ib].push(false)
  }
  let mark_dir = fn(a : Int, b : Int) -> Unit {
    let k = find_nbr(a, b)
    if k >= 0 {
      match a_ids.get(a) {
        Some(ia) => a_used[ia][k] = true
        None => ()
      }
    }
  }
  let mark_used = fn(a : Int, b : Int) -> Unit {
    mark_dir(a, b)
    mark_dir(b, a)
  }
  let is_used = fn(a : Int, b : Int) -> Bool {
    let k = find_nbr(a, b)
    if k < 0 {
      false
    } else {
      match a_ids.get(a) {
        Some(ia) => a_used[ia][k]
        None => false
      }
    }
  }
  let via_set : @hashmap.HashMap[Int, Bool] = @hashmap.HashMap::new()
  let via_cols : Array[Int] = []
  let has_via = fn(c : Int) -> Bool {
    match via_set.get(c) {
      Some(_) => true
      None => false
    }
  }
  let trk_list : Array[Int] = []
  let mut pi = 0
  while pi < paths.length() {
    let path = paths[pi]
    pi += 1
    let mut k = 0
    while k < path.length() {
      let node = path[k]
      trk_list.push(node)
      if k > 0 {
        let a = path[k - 1]
        let b = node
        if a % self.n == b % self.n {
          let col = a % self.n
          if !has_via(col) {
            via_set.set(col, true)
            via_cols.push(col)
          }
        } else {
          add_edge(a, b)
        }
      }
      k += 1
    }
  }
  let mut ji = 0
  while ji < joins.length() {
    let j = joins[ji]
    ji += 1
    trk_list.push(j.node)
    let pd = self.par.pads[j.pad]
    let lidx = j.node / self.n
    let nx = self.gx(j.node % self.n)
    let ny = self.gy(j.node % self.n)
    if hypot2(nx - pd.x, ny - pd.y) < 1.0e-6 {
      continue
    }
    add_edge(self.ln + j.pad * 2 + lidx, j.node)
  }
  let degree = fn(v : Int) -> Int {
    match a_ids.get(v) {
      Some(iv) => a_nbrs[iv].length()
      None => 0
    }
  }
  let is_break = fn(v : Int) -> Bool {
    if v >= self.ln {
      true
    } else if has_via(v % self.n) {
      true
    } else {
      degree(v) != 2
    }
  }
  let walk = fn(start : Int, next : Int) -> Array[Int] {
    let out : Array[Int] = [start]
    let mut prev = start
    let mut cur = next
    mark_used(prev, cur)
    while true {
      out.push(cur)
      if is_break(cur) {
        break
      }
      let nb : Array[Int] = match a_ids.get(cur) {
        Some(ic) => a_nbrs[ic]
        None => []
      }
      let nxt = if nb[0] == prev {
        nb[1]
      } else {
        nb[0]
      }
      if is_used(cur, nxt) {
        break
      }
      mark_used(cur, nxt)
      prev = cur
      cur = nxt
    }
    out
  }
  let chains : Array[Array[Int]] = []
  let sorted : Array[Int] = []
  let mut vi = 0
  while vi < a_verts.length() {
    sorted.push(a_verts[vi])
    vi += 1
  }
  sorted.sort_by(fn(a : Int, b : Int) -> Int {
    if a < b {
      -1
    } else if a > b {
      1
    } else {
      0
    }
  })
  let mut si = 0
  while si < sorted.length() {
    let v = sorted[si]
    si += 1
    if !is_break(v) {
      continue
    }
    let nb : Array[Int] = match a_ids.get(v) {
      Some(iv) => a_nbrs[iv]
      None => []
    }
    let mut k = 0
    while k < nb.length() {
      let nbu = nb[k]
      k += 1
      if is_used(v, nbu) {
        continue
      }
      chains.push(walk(v, nbu))
    }
  }
  let mut si2 = 0
  while si2 < sorted.length() {
    let v = sorted[si2]
    si2 += 1
    let nb : Array[Int] = match a_ids.get(v) {
      Some(iv) => a_nbrs[iv]
      None => []
    }
    let mut k = 0
    while k < nb.length() {
      let nbu = nb[k]
      k += 1
      if is_used(v, nbu) {
        continue
      }
      chains.push(walk(v, nbu))
    }
  }
  let vx = fn(v : Int) -> Double {
    if v < self.ln {
      self.gx(v % self.n)
    } else {
      self.par.pads[(v - self.ln) / 2].x
    }
  }
  let vy = fn(v : Int) -> Double {
    if v < self.ln {
      self.gy(v % self.n)
    } else {
      self.par.pads[(v - self.ln) / 2].y
    }
  }
  let v_layer = fn(v : Int) -> Int {
    if v < self.ln {
      v / self.n + 1
    } else {
      ((v - self.ln) % 2) + 1
    }
  }
  let out_chains : Array[NgChain] = []
  let mut ci = 0
  while ci < chains.length() {
    let ch = chains[ci]
    ci += 1
    let pts : Array[Pt] = []
    let mut k = 0
    while k < ch.length() {
      let v = ch[k]
      k += 1
      let px = vx(v)
      let py = vy(v)
      if pts.length() >= 2 {
        let a = pts[pts.length() - 2]
        let b = pts[pts.length() - 1]
        let ux = b.x - a.x
        let uy = b.y - a.y
        let wx = px - b.x
        let wy = py - b.y
        if (ux * wy - uy * wx).abs() < 1.0e-6 && ux * wx + uy * wy > 0.0 {
          pts[pts.length() - 1] = { x: px, y: py }
          continue
        }
      }
      pts.push({ x: px, y: py })
    }
    let first = if ch[0] < self.ln {
      ch[0]
    } else {
      ch[1]
    }
    out_chains.push({ layer: v_layer(first), pts })
  }
  // 接线段经过的格点也计入本网占据
  let mut jj = 0
  while jj < joins.length() {
    let j = joins[jj]
    jj += 1
    let pd = self.par.pads[j.pad]
    let lidx = j.node / self.n
    let ax = pd.x
    let ay = pd.y
    let bx = self.gx(j.node % self.n)
    let by = self.gy(j.node % self.n)
    let ink = self.cell * 0.5
    let ix0 = ng_max_i(0, ((ax.min(bx) - self.cell - self.x0) / self.cell).ceil().to_int())
    let ix1 = ng_min_i(self.w - 1, ((ax.max(bx) + self.cell - self.x0) / self.cell).floor().to_int())
    let iy0 = ng_max_i(0, ((ay.min(by) - self.cell - self.y0) / self.cell).ceil().to_int())
    let iy1 = ng_min_i(self.h - 1, ((ay.max(by) + self.cell - self.y0) / self.cell).floor().to_int())
    let mut iy = iy0
    while iy <= iy1 {
      let y = self.y0 + iy.to_double() * self.cell
      let row = iy * self.w
      let mut ix = ix0
      while ix <= ix1 {
        let i = row + ix
        let x = self.x0 + ix.to_double() * self.cell
        if ng_seg_dist(x, y, ax, ay, bx, by) < ink {
          trk_list.push(lidx * self.n + i)
        }
        ix += 1
      }
      iy += 1
    }
  }
  trk_list.sort_by(fn(a : Int, b : Int) -> Int {
    if a < b {
      -1
    } else if a > b {
      1
    } else {
      0
    }
  })
  let trk_nodes : Array[Int] = []
  let mut has_last = false
  let mut last = -1
  let mut ti = 0
  while ti < trk_list.length() {
    let v = trk_list[ti]
    ti += 1
    if !has_last || v != last {
      trk_nodes.push(v)
      last = v
      has_last = true
    }
  }
  let vias : Array[Pt] = []
  let mut vj = 0
  while vj < via_cols.length() {
    let col = via_cols[vj]
    vj += 1
    vias.push({ x: self.gx(col), y: self.gy(col) })
  }
  {
    chains: ng_order_chains(out_chains),
    vias,
    trk_nodes,
    via_cols,
  }
}
