///|
/// 可视图最短路求解器（TS `solveMulti` 的逐位移植）
///
/// 流程：
///  1. 直连快判（单源单目标 + 直线合法 → 直接返回）
///  2. 建切点图：终端↔圆切线、源↔目标直连、圆↔圆公切线（x 序扫描 + 距离截断）
///  3. 连通性快败（BFS；源分量不到目标 → 无解）
///  4. 同圆相邻切点之间的弧边
///  5. Dijkstra（状态 = 节点×3 + 到达旋转侧；二叉堆）
///  6. 回溯 → 图元序列
priv struct Endpoint {
  x : Double
  y : Double
  cost : Double
}

///|
priv struct SolveResult {
  ok : Bool
  src_index : Int
  dst_index : Int
  total_length : Double
  prims : Array[Edge]
}

///|
fn fail_result() -> SolveResult {
  { ok: false, src_index: -1, dst_index: -1, total_length: 0.0, prims: [] }
}

///|
priv struct Solver {
  n : Int
  c_x : FixedArray[Double]
  c_y : FixedArray[Double]
  c_r : FixedArray[Double]
  c_skip : FixedArray[Bool]
  grid : Grid
  nodes : Array[Node]
  pts_by_circle : Array[Array[Int]]
  pt_index : @hashmap.HashMap[Int, Int]
  nan_pt : @hashmap.HashMap[Int, Int]
}

///|
fn solver_new(
  circles : Array[CircleInfo],
  blockers : Array[CircleInfo],
) -> Solver {
  let n = circles.length()
  let c_x = FixedArray::make(n, 0.0)
  let c_y = FixedArray::make(n, 0.0)
  let c_r = FixedArray::make(n, 0.0)
  let c_skip = FixedArray::make(n, false)
  for i in 0..<n {
    let c = circles[i]
    c_x[i] = c.x
    c_y[i] = c.y
    c_r[i] = c.r
    c_skip[i] = (c.flags & flag_skip) != 0
  }
  let pts_by_circle : Array[Array[Int]] = []
  for _ in 0..<n {
    let empty : Array[Int] = []
    pts_by_circle.push(empty)
  }
  let pt_index : @hashmap.HashMap[Int, Int] = @hashmap.HashMap::new()
  let nan_pt : @hashmap.HashMap[Int, Int] = @hashmap.HashMap::new()
  {
    n,
    c_x,
    c_y,
    c_r,
    c_skip,
    grid: grid_new(circles, blockers),
    nodes: [],
    pts_by_circle,
    pt_index,
    nan_pt,
  }
}

///|
/// 切点去重：键 = 圆下标×8192 + (量化角+4096)；NaN 角按圆单独占槽。
/// 新建节点时用精确 cos/sin 重新计算切点坐标（与 TS 一致）。
fn Solver::get_or_create_pt(self : Solver, ci : Int, x : Double, y : Double) -> Int {
  let angle = @math.atan2(y - self.c_y[ci], x - self.c_x[ci])
  let q = (angle * 1000.0).round()
  if q.is_nan() {
    match self.nan_pt.get(ci) {
      Some(idx) => return idx
      None => ()
    }
    let idx = self.nodes.length()
    let nx = self.c_x[ci] + self.c_r[ci] * @math.cos(angle)
    let ny = self.c_y[ci] + self.c_r[ci] * @math.sin(angle)
    self.nodes.push({ circle: ci, x: nx, y: ny, angle, adj: [] })
    self.nan_pt.set(ci, idx)
    self.pts_by_circle[ci].push(idx)
    return idx
  } else {
    let key = ci * 8192 + (q.to_int() + 4096)
    match self.pt_index.get(key) {
      Some(idx) => return idx
      None => ()
    }
    let idx = self.nodes.length()
    let nx = self.c_x[ci] + self.c_r[ci] * @math.cos(angle)
    let ny = self.c_y[ci] + self.c_r[ci] * @math.sin(angle)
    self.nodes.push({ circle: ci, x: nx, y: ny, angle, adj: [] })
    self.pt_index.set(key, idx)
    self.pts_by_circle[ci].push(idx)
    return idx
  }
}

///|
/// 终端（出线候选）↔ 圆切线
fn Solver::connect_terminal(self : Solver, term_idx : Int) -> Unit {
  let tmx = self.nodes[term_idx].x
  let tmy = self.nodes[term_idx].y
  let mut i = 0
  while i < self.n {
    if !self.c_skip[i] {
      let cix = self.c_x[i]
      let ciy = self.c_y[i]
      let cir = self.c_r[i]
      let d_term = hypot2(tmx - cix, tmy - ciy)
      // 终端在圆内/圆上：切线退化（NaN 时与 TS 一样不跳过）
      if !(d_term < cir + eps_touch) {
        let vx = (cix - tmx) / d_term
        let vy = (ciy - tmy) / d_term
        let mut li = 0
        while li < 2 {
          let l = li == 0
          let adj_r2 = if l {
            -cir
          } else {
            cir
          }
          let c_val = (0.0 - adj_r2) / d_term
          let mut h = 1.0 - c_val * c_val
          if h < 0.0 {
            h = 0.0
          }
          h = h.sqrt() * 1.0
          let nx = vx * c_val - h * vy
          let ny = vy * c_val + h * vx
          let tx1 = tmx
          let ty1 = tmy
          let tx2 = cix + adj_r2 * nx
          let ty2 = ciy + adj_r2 * ny
          if !self.grid.seg_blocked(tx1, ty1, tx2, ty2, -1, i) {
            let len = hypot2(tx2 - tx1, ty2 - ty1)
            if !(len < 1.0e-6) {
              let pi = self.get_or_create_pt(i, tx2, ty2)
              self.nodes[term_idx].adj.push(edge_line(pi, len, tx1, ty1, tx2, ty2))
              self.nodes[pi].adj.push(edge_line(term_idx, len, tx2, ty2, tx1, ty1))
            }
          }
          li += 1
        }
      }
    }
    i += 1
  }
}

///|
/// 按 x 升序的稳定下标序（等价 TS `orderByX`：以 x 为主键、下标兜底）
fn order_by_x(xs : FixedArray[Double], n : Int) -> Array[Int] {
  let idx : Array[Int] = []
  for i in 0..<n {
    idx.push(i)
  }
  idx.sort_by(fn(a : Int, b : Int) -> Int {
    let xa = xs[a]
    let xb = xs[b]
    if xa < xb {
      -1
    } else if xa > xb {
      1
    } else if a < b {
      -1
    } else if a > b {
      1
    } else {
      0
    }
  })
  idx
}

///|
/// 二叉堆上浮（与 TS heapPush 一致：父 <= 子 即停）
fn heap_push(heap_d : Array[Double], heap_v : Array[Int], d : Double, v : Int) -> Unit {
  heap_d.push(d)
  heap_v.push(v)
  let mut i = heap_d.length() - 1
  while i > 0 {
    let p = (i - 1) / 2
    if heap_d[p] <= heap_d[i] {
      break
    }
    let td = heap_d[p]
    heap_d[p] = heap_d[i]
    heap_d[i] = td
    let tv = heap_v[p]
    heap_v[p] = heap_v[i]
    heap_v[i] = tv
    i = p
  }
}

///|
/// 二叉堆下沉（与 TS heapPop 一致：先取根，最后元素补根后下沉；
/// 子节点相等时取左）
fn heap_pop(heap_d : Array[Double], heap_v : Array[Int]) -> (Double, Int)? {
  if heap_d.length() == 0 {
    return None
  }
  let pop_d = heap_d[0]
  let pop_v = heap_v[0]
  let last_d : Double = match heap_d.pop() {
    Some(x) => x
    None => 0.0
  }
  let last_v : Int = match heap_v.pop() {
    Some(x) => x
    None => 0
  }
  let len = heap_d.length()
  if len > 0 {
    heap_d[0] = last_d
    heap_v[0] = last_v
    let mut i = 0
    let mut sifting = true
    while sifting {
      let l = 2 * i + 1
      let r = 2 * i + 2
      let mut s = i
      if l < len && heap_d[l] < heap_d[s] {
        s = l
      }
      if r < len && heap_d[r] < heap_d[s] {
        s = r
      }
      if s == i {
        sifting = false
      } else {
        let td = heap_d[s]
        heap_d[s] = heap_d[i]
        heap_d[i] = td
        let tv = heap_v[s]
        heap_v[s] = heap_v[i]
        heap_v[i] = tv
        i = s
      }
    }
  }
  Some((pop_d, pop_v))
}

///|
/// 可视图最短路求解：src/dst 为出线候选（带代价），circles 为可绕行圆，
/// blockers 为只阻挡不建图的圆；circles 与 blockers 的顺序即 TS 的
/// `[...circles, ...blockers]` 顺序（决定网格下标与 netId 对应关系）。
fn solve(
  src : Array[Endpoint],
  dst : Array[Endpoint],
  circles : Array[CircleInfo],
  blockers : Array[CircleInfo],
  inner : Bool,
  reach : Double,
) -> SolveResult {
  let s_count = src.length()
  let d_count = dst.length()
  if s_count == 0 || d_count == 0 {
    return fail_result()
  }
  let solver = solver_new(circles, blockers)
  for e in src {
    solver.nodes.push({ circle: -1, x: e.x, y: e.y, angle: 0.0, adj: [] })
  }
  for e in dst {
    solver.nodes.push({ circle: -1, x: e.x, y: e.y, angle: 0.0, adj: [] })
  }
  // ── 直连快判（单源单目标 + 直线合法 → 全局最优）──
  if s_count == 1 && d_count == 1 {
    let a = solver.nodes[0]
    let b = solver.nodes[1]
    if !solver.grid.seg_blocked(a.x, a.y, b.x, b.y, -1, -1) {
      return {
        ok: true,
        src_index: 0,
        dst_index: 0,
        total_length: hypot2(b.x - a.x, b.y - a.y),
        prims: [edge_line(0, 0.0, a.x, a.y, b.x, b.y)],
      }
    }
  }
  let n = solver.n
  let c_x = solver.c_x
  let c_y = solver.c_y
  let c_r = solver.c_r
  let c_skip = solver.c_skip
  // ── 终端 ↔ 圆切线 ──
  let mut tk = 0
  while tk < s_count + d_count {
    solver.connect_terminal(tk)
    tk += 1
  }
  // ── 源候选 ↔ 目标候选 直连 ──
  let mut si = 0
  while si < s_count {
    let a = solver.nodes[si]
    let mut di = 0
    while di < d_count {
      let b = solver.nodes[s_count + di]
      if !solver.grid.seg_blocked(a.x, a.y, b.x, b.y, -1, -1) {
        let len = hypot2(b.x - a.x, b.y - a.y)
        if !(len < 1.0e-6) {
          solver.nodes[si].adj.push(edge_line(s_count + di, len, a.x, a.y, b.x, b.y))
          solver.nodes[s_count + di].adj.push(edge_line(si, len, b.x, b.y, a.x, a.y))
        }
      }
      di += 1
    }
    si += 1
  }
  // ── 封死快败：任一侧终端完全无出边 ──
  let mut src_has_edge = false
  let mut q = 0
  while q < s_count {
    if solver.nodes[q].adj.length() > 0 {
      src_has_edge = true
    }
    q += 1
  }
  let mut dst_has_edge = false
  let mut q2 = 0
  while q2 < d_count {
    if solver.nodes[s_count + q2].adj.length() > 0 {
      dst_has_edge = true
    }
    q2 += 1
  }
  if !src_has_edge || !dst_has_edge {
    return fail_result()
  }
  // ── 圆 ↔ 圆公切线（x 序扫描 + 距离截断）──
  let x_order = order_by_x(c_x, n)
  let xs = FixedArray::make(n, 0.0)
  for k in 0..<n {
    xs[k] = c_x[x_order[k]]
  }
  let mut max_r = 0.0
  for i in 0..<n {
    if c_r[i] > max_r {
      max_r = c_r[i]
    }
  }
  let mut oi = 0
  while oi < n {
    let i = x_order[oi]
    if !c_skip[i] {
      let cix = c_x[i]
      let ciy = c_y[i]
      let cir = c_r[i]
      let reach_i = cir + max_r + reach
      let mut oj = oi + 1
      while oj < n {
        if xs[oj] - cix > reach_i {
          break
        }
        let j = x_order[oj]
        let cjx = c_x[j]
        let cjy = c_y[j]
        let cjr = c_r[j]
        let dy = cjy - ciy
        if !(dy > reach_i || dy < -reach_i) && !c_skip[j] {
          let d = hypot2(cix - cjx, ciy - cjy)
          let vx = (cjx - cix) / d
          let vy = dy / d
          let mut lv = 0
          while lv < 4 {
            let l1 = lv < 2
            let l2 = (lv & 1) == 0
            if inner || l1 == l2 {
              let adj_r2 = if l1 == l2 {
                cjr
              } else {
                -cjr
              }
              let c_val = (cir - adj_r2) / d
              if !(c_val.abs() > 1.0) {
                let mut hs = (1.0 - c_val * c_val).sqrt()
                if l1 {
                  hs = -hs
                }
                let nx = vx * c_val - hs * vy
                let ny = vy * c_val + hs * vx
                let tx1 = cix + cir * nx
                let ty1 = ciy + cir * ny
                let tx2 = cjx + adj_r2 * nx
                let ty2 = cjy + adj_r2 * ny
                if !solver.grid.seg_blocked(tx1, ty1, tx2, ty2, i, j) {
                  let len = hypot2(tx2 - tx1, ty2 - ty1)
                  if !(len < 1.0e-6) {
                    let pi = solver.get_or_create_pt(i, tx1, ty1)
                    let pj = solver.get_or_create_pt(j, tx2, ty2)
                    solver.nodes[pi].adj.push(edge_line(pj, len, tx1, ty1, tx2, ty2))
                    solver.nodes[pj].adj.push(edge_line(pi, len, tx2, ty2, tx1, ty1))
                  }
                }
              }
            }
            lv += 1
          }
        }
        oj += 1
      }
    }
    oi += 1
  }
  // ── 连通性快败：同圆切点视为互通，BFS 看能否到达任意目标候选 ──
  let total_nodes = solver.nodes.length()
  let seen = FixedArray::make(total_nodes, false)
  let circle_seen = FixedArray::make(n, false)
  let queue = FixedArray::make(total_nodes, 0)
  let mut qh = 0
  let mut qt = 0
  for i in 0..<s_count {
    seen[i] = true
    queue[qt] = i
    qt += 1
  }
  while qh < qt {
    let u = queue[qh]
    qh += 1
    let nu = solver.nodes[u]
    let mut k = 0
    while k < nu.adj.length() {
      let v = nu.adj[k].to
      if !seen[v] {
        seen[v] = true
        queue[qt] = v
        qt += 1
      }
      k += 1
    }
    let ci = nu.circle
    if ci >= 0 && !circle_seen[ci] {
      circle_seen[ci] = true
      let pts = solver.pts_by_circle[ci]
      let mut pk = 0
      while pk < pts.length() {
        let v = pts[pk]
        if !seen[v] {
          seen[v] = true
          queue[qt] = v
          qt += 1
        }
        pk += 1
      }
    }
  }
  let mut dst_reached = false
  for j in 0..<d_count {
    if seen[s_count + j] {
      dst_reached = true
    }
  }
  if !dst_reached {
    return fail_result()
  }
  // ── 同圆弧边：切点按角度排序，相邻切点之间双向连弧 ──
  let mut ci = 0
  while ci < n {
    let pts = solver.pts_by_circle[ci]
    if pts.length() >= 2 && circle_seen[ci] {
      pts.sort_by(fn(a : Int, b : Int) -> Int {
        let aa = solver.nodes[a].angle
        let bb = solver.nodes[b].angle
        if aa < bb {
          -1
        } else if aa > bb {
          1
        } else {
          0
        }
      })
      let m = pts.length()
      let mut k = 0
      while k < m {
        let a = pts[k]
        let b = pts[(k + 1) % m]
        if a != b {
          let mut sweep_ccw = solver.nodes[b].angle - solver.nodes[a].angle
          while sweep_ccw <= 0.0 {
            sweep_ccw += 2.0 * @math.PI
          }
          if !(sweep_ccw < 1.0e-9) {
            let cx = c_x[ci]
            let cy = c_y[ci]
            let r = c_r[ci]
            if solver.grid.arc_ok(cx, cy, r, solver.nodes[a].angle, sweep_ccw, ci) {
              solver.nodes[a].adj.push(
                edge_arc(b, sweep_ccw * r, cx, cy, r, solver.nodes[a].angle, sweep_ccw),
              )
            }
            if solver.grid.arc_ok(cx, cy, r, solver.nodes[b].angle, -sweep_ccw, ci) {
              solver.nodes[b].adj.push(
                edge_arc(a, sweep_ccw * r, cx, cy, r, solver.nodes[b].angle, -sweep_ccw),
              )
            }
          }
        }
        k += 1
      }
    }
    ci += 1
  }
  // 图规模上限
  if total_nodes > 250000 {
    return fail_result()
  }
  // ── Dijkstra：状态 = 节点×3 + 到达旋转侧（0=CCW 1=CW 2=无约束）──
  let total3 = total_nodes * 3
  let inf = 1.0 / 0.0
  let dist = FixedArray::make(total3, inf)
  let prev_node = FixedArray::make(total3, -1)
  let prev_edge : Array[Edge?] = []
  for _ in 0..<total3 {
    prev_edge.push(None)
  }
  let settled = FixedArray::make(total3, false)
  let heap_d : Array[Double] = []
  let heap_v : Array[Int] = []
  for i in 0..<s_count {
    dist[i * 3 + 2] = src[i].cost
    heap_push(heap_d, heap_v, src[i].cost, i * 3 + 2)
  }
  let mut best_dst = -1
  let mut best_total = inf
  let mut running = true
  while running {
    match heap_pop(heap_d, heap_v) {
      None => running = false
      Some((du, s)) => {
        if !settled[s] {
          settled[s] = true
          let u = s / 3
          let arr_r = s % 3
          if du >= best_total {
            running = false
          } else {
            if u >= s_count && u < s_count + d_count {
              let cand = du + dst[u - s_count].cost
              if cand < best_total {
                best_total = cand
                best_dst = s
              }
            }
            let nu = solver.nodes[u]
            let mut tx = 0.0
            let mut ty = 0.0
            if arr_r != 2 && nu.circle >= 0 {
              let au = nu.angle
              if arr_r == 0 {
                tx = -@math.sin(au)
                ty = @math.cos(au)
              } else {
                tx = @math.sin(au)
                ty = -@math.cos(au)
              }
            }
            let mut ei = 0
            while ei < nu.adj.length() {
              let e = nu.adj[ei]
              ei += 1
              if !(settled[e.to * 3] &&
                settled[e.to * 3 + 1] &&
                settled[e.to * 3 + 2]) {
                // 旋转连续性：本边出发方向与到达切向同向（点积 / 长度 > 0.5）
                let mut allowed = true
                if arr_r != 2 && nu.circle >= 0 {
                  let mut dx = 0.0
                  let mut dy = 0.0
                  if e.is_arc {
                    if e.sweep >= 0.0 {
                      dx = -@math.sin(e.start_angle)
                      dy = @math.cos(e.start_angle)
                    } else {
                      dx = @math.sin(e.start_angle)
                      dy = -@math.cos(e.start_angle)
                    }
                  } else {
                    dx = e.x2 - e.x1
                    dy = e.y2 - e.y1
                  }
                  let dl = len_or_one(hypot2(dx, dy))
                  if (dx * tx + dy * ty) / dl < 0.5 {
                    allowed = false
                  }
                }
                if allowed {
                  // 新状态的到达旋转侧：弧 = 自身扫向；线 = 到达方向与目标切点切向的匹配
                  let mut nr = 2
                  let nw = solver.nodes[e.to]
                  if nw.circle >= 0 {
                    if e.is_arc {
                      nr = if e.sweep >= 0.0 {
                        0
                      } else {
                        1
                      }
                    } else {
                      let aw = nw.angle
                      let ccwx = -@math.sin(aw)
                      let ccwy = @math.cos(aw)
                      let dx = e.x2 - e.x1
                      let dy = e.y2 - e.y1
                      let dl = len_or_one(hypot2(dx, dy))
                      let d_ccw = (dx * ccwx + dy * ccwy) / dl
                      nr = if d_ccw >= 0.0 {
                        0
                      } else {
                        1
                      }
                    }
                  }
                  let ns = e.to * 3 + nr
                  let nd = du + e.cost
                  if nd < dist[ns] - 1.0e-9 {
                    dist[ns] = nd
                    prev_node[ns] = s
                    prev_edge[ns] = Some(e)
                    heap_push(heap_d, heap_v, nd, ns)
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  if best_dst < 0 {
    return fail_result()
  }
  // ── 回溯 → 精确图元（边自带几何）──
  let rev : Array[Edge] = []
  let mut src_node = best_dst / 3
  let mut cur = best_dst
  let mut done = false
  while !done && prev_node[cur] != -1 {
    match prev_edge[cur] {
      Some(e) => {
        rev.push(e)
        src_node = prev_node[cur] / 3
        cur = prev_node[cur]
      }
      None => done = true
    }
  }
  let prims : Array[Edge] = []
  let mut k = rev.length() - 1
  while k >= 0 {
    let e = rev[k]
    if e.is_arc {
      prims.push(edge_arc(0, e.cost, e.cx, e.cy, e.r, e.start_angle, e.sweep))
    } else {
      prims.push(edge_line(0, e.cost, e.x1, e.y1, e.x2, e.y2))
    }
    k -= 1
  }
  {
    ok: true,
    src_index: src_node,
    dst_index: best_dst / 3 - s_count,
    total_length: best_total,
    prims,
  }
}
