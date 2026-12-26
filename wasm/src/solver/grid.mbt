///|
/// 碰撞查询网格（TS `CircleGrid` 的移植）
///
/// 扁平化 CSR：圆放进它 bbox 覆盖的每个格子；线段用 Amanatides-Woo DDA
/// 只走真正穿过的格子；点是点所在格。
///
/// 阻挡判据（与 TS 一致）：
///  - 圆非 soft、非 skip、`r - bulge - EPS_TOUCH > 0` 才能阻挡（can_block）
///  - `pointSegDist(圆心, 线段) < (r - bulge) - EPS_TOUCH - 链容差` 即挡死
///
/// 坐标跨度异常（格子数 > 2M）时 `legacy = true`，退回对所有可阻挡圆线性扫描。
priv struct Grid {
  n_total : Int
  px : FixedArray[Double]
  py : FixedArray[Double]
  pr : FixedArray[Double]
  thr : FixedArray[Double]
  thr_sq : FixedArray[Double]
  deep_sq : FixedArray[Double]
  layer : FixedArray[Int]
  net_id : FixedArray[Int]
  can_block : FixedArray[Bool]
  legacy : Bool
  min_gx : Int
  min_gy : Int
  w : Int
  h : Int
  cell_start : FixedArray[Int]
  cell_items : FixedArray[Int]
  stamp : FixedArray[Int]
  mut stamp_no : Int
}

///|
fn grid_new(circles : Array[CircleInfo], blockers : Array[CircleInfo]) -> Grid {
  let n1 = circles.length()
  let n2 = blockers.length()
  let n = n1 + n2
  let px = FixedArray::make(n, 0.0)
  let py = FixedArray::make(n, 0.0)
  let pr = FixedArray::make(n, 0.0)
  let thr = FixedArray::make(n, 0.0)
  let thr_sq = FixedArray::make(n, -1.0)
  let deep_sq = FixedArray::make(n, -1.0)
  let layer = FixedArray::make(n, -1)
  let net_id = FixedArray::make(n, 0)
  let can_block = FixedArray::make(n, false)
  let ranges_i0 = FixedArray::make(n, 0)
  let ranges_i1 = FixedArray::make(n, 0)
  let ranges_j0 = FixedArray::make(n, 0)
  let ranges_j1 = FixedArray::make(n, 0)
  let mut min_gx = 0
  let mut max_gx = 0
  let mut min_gy = 0
  let mut max_gy = 0
  let mut has_range = false
  for k in 0..<n {
    let c = if k < n1 {
      circles[k]
    } else {
      blockers[k - n1]
    }
    px[k] = c.x
    py[k] = c.y
    pr[k] = c.r
    layer[k] = c.layer
    net_id[k] = c.net_id
    let th = c.r - c.bulge - eps_touch
    let is_soft = (c.flags & flag_soft) != 0
    let is_skip = (c.flags & flag_skip) != 0
    if !is_soft && !is_skip && th > 0.0 {
      can_block[k] = true
      thr[k] = th
      let s = th * (1.0 + 1.0e-9)
      thr_sq[k] = s * s
      if th - chain_tol_const > 1.0e-3 {
        let dp = (th - chain_tol_const) * (1.0 - 1.0e-9)
        deep_sq[k] = dp * dp
      }
    } else {
      thr[k] = -1.0 / 0.0
      thr_sq[k] = -1.0
    }
    // bbox 覆盖范围（插入半径上限 400mil，防异常数据撑爆）
    let r = if c.r < 0.0 {
      0.0
    } else if c.r > 400.0 {
      400.0
    } else {
      c.r
    }
    let i0 = cell_of(c.x - r)
    let i1 = cell_of(c.x + r)
    let j0 = cell_of(c.y - r)
    let j1 = cell_of(c.y + r)
    ranges_i0[k] = i0
    ranges_i1[k] = i1
    ranges_j0[k] = j0
    ranges_j1[k] = j1
    if !has_range {
      has_range = true
      min_gx = i0
      max_gx = i1
      min_gy = j0
      max_gy = j1
    } else {
      if i0 < min_gx {
        min_gx = i0
      }
      if i1 > max_gx {
        max_gx = i1
      }
      if j0 < min_gy {
        min_gy = j0
      }
      if j1 > max_gy {
        max_gy = j1
      }
    }
  }
  let w = max_gx - min_gx + 1
  let h = max_gy - min_gy + 1
  let total = w * h
  if total > 2000000 || !has_range {
    return {
      n_total: n,
      px,
      py,
      pr,
      thr,
      thr_sq,
      deep_sq,
      layer,
      net_id,
      can_block,
      legacy: true,
      min_gx,
      min_gy,
      w,
      h,
      cell_start: FixedArray::make(0, 0),
      cell_items: FixedArray::make(0, 0),
      stamp: FixedArray::make(0, 0),
      stamp_no: 0,
    }
  }
  // CSR 两遍：先数后填
  let start = FixedArray::make(total + 1, 0)
  for k in 0..<n {
    if !can_block[k] {
      continue
    }
    let i0 = ranges_i0[k]
    let i1 = ranges_i1[k]
    let j0 = ranges_j0[k]
    let j1 = ranges_j1[k]
    let mut gx = i0
    while gx <= i1 {
      let lx = gx - min_gx
      let mut gy = j0
      while gy <= j1 {
        start[lx + (gy - min_gy) * w + 1] += 1
        gy += 1
      }
      gx += 1
    }
  }
  for k in 0..<total {
    start[k + 1] += start[k]
  }
  let items = FixedArray::make(start[total], 0)
  let fill = FixedArray::make(total, 0)
  for k in 0..<total {
    fill[k] = start[k]
  }
  for k in 0..<n {
    if !can_block[k] {
      continue
    }
    let i0 = ranges_i0[k]
    let i1 = ranges_i1[k]
    let j0 = ranges_j0[k]
    let j1 = ranges_j1[k]
    let mut gx = i0
    while gx <= i1 {
      let lx = gx - min_gx
      let mut gy = j0
      while gy <= j1 {
        let idx = lx + (gy - min_gy) * w
        items[fill[idx]] = k
        fill[idx] += 1
        gy += 1
      }
      gx += 1
    }
  }
  {
    n_total: n,
    px,
    py,
    pr,
    thr,
    thr_sq,
    deep_sq,
    layer,
    net_id,
    can_block,
    legacy: false,
    min_gx,
    min_gy,
    w,
    h,
    cell_start: start,
    cell_items: items,
    stamp: FixedArray::make(total, 0),
    stamp_no: 0,
  }
}

///|
fn Grid::key(self : Grid, gx : Int, gy : Int) -> Int {
  let lx = gx - self.min_gx
  let ly = gy - self.min_gy
  if lx < 0 || ly < 0 || lx >= self.w || ly >= self.h {
    return -1
  }
  ly * self.w + lx
}

///|
/// 阻挡圆 k 对被切圆 t 的链容差（同网同层且圆盘相交 → CHAIN_TOL）
fn Grid::chain_tol(self : Grid, k : Int, t : Int) -> Double {
  if t < 0 {
    return 0.0
  }
  let nk = self.net_id[k]
  if nk == 0 || nk != self.net_id[t] {
    return 0.0
  }
  if self.layer[k] != self.layer[t] {
    return 0.0
  }
  if hypot2(self.px[k] - self.px[t], self.py[k] - self.py[t]) >= self.pr[k] + self.pr[t] {
    return 0.0
  }
  chain_tol_const
}

///|
/// 圆 k（已确认不是 touched）是否挡住线段
fn Grid::seg_hit(
  self : Grid,
  k : Int,
  x1 : Double,
  y1 : Double,
  dx : Double,
  dy : Double,
  len2 : Double,
  t_a : Int,
  t_b : Int,
) -> Bool {
  let cx = self.px[k]
  let cy = self.py[k]
  let mut qx = 0.0
  let mut qy = 0.0
  if len2 < 1.0e-12 {
    qx = cx - x1
    qy = cy - y1
  } else {
    let mut t = ((cx - x1) * dx + (cy - y1) * dy) / len2
    if t < 0.0 {
      t = 0.0
    } else if t > 1.0 {
      t = 1.0
    }
    qx = cx - (x1 + t * dx)
    qy = cy - (y1 + t * dy)
  }
  let q2 = qx * qx + qy * qy
  if !(q2 <= self.thr_sq[k]) {
    return false
  }
  if q2 < self.deep_sq[k] {
    return true
  }
  let th = self.thr[k]
  let d = hypot2(qx, qy)
  if !(d < th) {
    return false
  }
  let tol_a = self.chain_tol(k, t_a)
  let tol_b = self.chain_tol(k, t_b)
  let tol = if tol_a > tol_b {
    tol_a
  } else {
    tol_b
  }
  d < th - tol
}

///|
fn Grid::scan_cell(
  self : Grid,
  key : Int,
  x1 : Double,
  y1 : Double,
  dx : Double,
  dy : Double,
  len2 : Double,
  t_a : Int,
  t_b : Int,
) -> Bool {
  if key < 0 {
    return false
  }
  if self.stamp[key] == self.stamp_no {
    return false
  }
  self.stamp[key] = self.stamp_no
  let start = self.cell_start[key]
  let end = self.cell_start[key + 1]
  let mut p = start
  while p < end {
    let k = self.cell_items[p]
    if k != t_a && k != t_b && self.seg_hit(k, x1, y1, dx, dy, len2, t_a, t_b) {
      return true
    }
    p += 1
  }
  false
}

///|
/// 线段是否被任一圆挡住（t_a/t_b 为允许相切的圆下标，-1 = 无）
fn Grid::seg_blocked(
  self : Grid,
  x1 : Double,
  y1 : Double,
  x2 : Double,
  y2 : Double,
  t_a : Int,
  t_b : Int,
) -> Bool {
  // 全 NaN 线段（重合等半径圆的退化切线）：与 TS 一致直接短路
  if x1.is_nan() && y1.is_nan() && x2.is_nan() && y2.is_nan() {
    return false
  }
  let dx = x2 - x1
  let dy = y2 - y1
  let len2 = dx * dx + dy * dy
  if self.legacy {
    let mut k = 0
    while k < self.n_total {
      if self.can_block[k] && k != t_a && k != t_b &&
        self.seg_hit(k, x1, y1, dx, dy, len2, t_a, t_b) {
        return true
      }
      k += 1
    }
    return false
  }
  self.stamp_no = self.stamp_no + 1
  let mut gx = cell_of(x1)
  let mut gy = cell_of(y1)
  let gx_end = cell_of(x2)
  let gy_end = cell_of(y2)
  let step_x = if dx > 0.0 {
    1
  } else if dx < 0.0 {
    -1
  } else {
    0
  }
  let step_y = if dy > 0.0 {
    1
  } else if dy < 0.0 {
    -1
  } else {
    0
  }
  let inf = 1.0 / 0.0
  let mut t_max_x = if step_x == 0 {
    inf
  } else {
    let boundary = if step_x > 0 {
      (gx + 1).to_double() * grid_cell
    } else {
      gx.to_double() * grid_cell
    }
    (boundary - x1) / dx
  }
  let mut t_max_y = if step_y == 0 {
    inf
  } else {
    let boundary = if step_y > 0 {
      (gy + 1).to_double() * grid_cell
    } else {
      gy.to_double() * grid_cell
    }
    (boundary - y1) / dy
  }
  let t_delta_x = if step_x == 0 {
    inf
  } else {
    (grid_cell / dx).abs()
  }
  let t_delta_y = if step_y == 0 {
    inf
  } else {
    (grid_cell / dy).abs()
  }
  if self.scan_cell(self.key(gx, gy), x1, y1, dx, dy, len2, t_a, t_b) {
    return true
  }
  let mut dda_steps = 0
  while (gx != gx_end || gy != gy_end) && dda_steps < 20000 {
    dda_steps += 1
    if t_max_x < t_max_y {
      gx += step_x
      t_max_x += t_delta_x
    } else if t_max_y < t_max_x {
      gy += step_y
      t_max_y += t_delta_y
    } else {
      // 正好穿过格点：两个方向依次走，避免漏格
      gx += step_x
      t_max_x += t_delta_x
      if self.scan_cell(self.key(gx, gy), x1, y1, dx, dy, len2, t_a, t_b) {
        return true
      }
      gy += step_y
      t_max_y += t_delta_y
    }
    if self.scan_cell(self.key(gx, gy), x1, y1, dx, dy, len2, t_a, t_b) {
      return true
    }
  }
  false
}

///|
/// 点所在格子里是否有圆挡住该点（self_idx = 圆弧自身所在圆，-1 = 无）
fn Grid::point_blocked(self : Grid, qx0 : Double, qy0 : Double, self_idx : Int) -> Bool {
  if self.legacy {
    let mut k = 0
    while k < self.n_total {
      if self.can_block[k] && k != self_idx {
        let qx = qx0 - self.px[k]
        let qy = qy0 - self.py[k]
        let q2 = qx * qx + qy * qy
        if q2 <= self.thr_sq[k] {
          if q2 < self.deep_sq[k] {
            return true
          }
          let th = self.thr[k]
          let d = hypot2(qx, qy)
          if d < th && d < th - self.chain_tol(k, self_idx) {
            return true
          }
        }
      }
      k += 1
    }
    return false
  }
  let key = self.key(cell_of(qx0), cell_of(qy0))
  if key < 0 {
    return false
  }
  let start = self.cell_start[key]
  let end = self.cell_start[key + 1]
  let mut p = start
  while p < end {
    let k = self.cell_items[p]
    if k != self_idx {
      let qx = qx0 - self.px[k]
      let qy = qy0 - self.py[k]
      let q2 = qx * qx + qy * qy
      if q2 <= self.thr_sq[k] {
        if q2 < self.deep_sq[k] {
          return true
        }
        let th = self.thr[k]
        let d = hypot2(qx, qy)
        if d < th && d < th - self.chain_tol(k, self_idx) {
          return true
        }
      }
    }
    p += 1
  }
  false
}

///|
/// 圆弧（从 a1 扫过 sweep）是否不侵入其他圆（逐点采样，与 TS makeArcChecker 一致）
fn Grid::arc_ok(
  self : Grid,
  cx : Double,
  cy : Double,
  r : Double,
  a1 : Double,
  sweep : Double,
  self_idx : Int,
) -> Bool {
  let raw = (sweep.abs() * r / (grid_cell * 0.5)).ceil()
  let steps = if raw > 4.0 {
    raw.to_int()
  } else {
    4
  }
  let mut s = 0
  while s <= steps {
    let a = a1 + (sweep * s.to_double()) / steps.to_double()
    let px = cx + r * @math.cos(a)
    let py = cy + r * @math.sin(a)
    if self.point_blocked(px, py, self_idx) {
      return false
    }
    s += 1
  }
  true
}
