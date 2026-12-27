///|
/// 拓扑点 / 切线渲染 / 拉紧 / 圆角（TS `tighten-core.ts` pb+C 段移植）
priv struct TPt {
  x : Double
  y : Double
  item : Int
  wid : Int
}

///|
priv struct PtGrid {
  pts : Array[TPt]
  cell : Double
  cells : @hashmap.HashMap[Int, Array[Int]]
}

///|
fn pt_grid_new(pts : Array[TPt], cell : Double) -> PtGrid {
  let cells : @hashmap.HashMap[Int, Array[Int]] = @hashmap.HashMap::new()
  for i in 0..<pts.length() {
    let p = pts[i]
    let k = world_key(
      (p.x / cell).floor().to_int(),
      (p.y / cell).floor().to_int(),
    )
    match cells.get(k) {
      Some(arr) => arr.push(i)
      None => cells.set(k, [i])
    }
  }
  { pts, cell, cells }
}

///|
fn pt_grid_for_box(
  grid : PtGrid,
  x0 : Double,
  y0 : Double,
  x1 : Double,
  y1 : Double,
  cb : (Int) -> Unit,
) -> Unit {
  let c = grid.cell
  let ix0 = (x0 / c).floor().to_int()
  let iy0 = (y0 / c).floor().to_int()
  let ix1 = (x1 / c).floor().to_int()
  let iy1 = (y1 / c).floor().to_int()
  if (ix1 - ix0 + 1) * (iy1 - iy0 + 1) > grid.cells.size() * 2 {
    for arr in grid.cells.values() {
      for i in arr {
        cb(i)
      }
    }
    return
  }
  for ix in ix0..=ix1 {
    for iy in iy0..=iy1 {
      match grid.cells.get(world_key(ix, iy)) {
        Some(arr) => {
          for i in arr {
            cb(i)
          }
        }
        None => ()
      }
    }
  }
}

///|
fn push_arc_pts(
  out : Array[TPt],
  cx : Double,
  cy : Double,
  s : Double,
  a0 : Double,
  span : Double,
  sag : Double,
  item : Int,
  wid : Int,
) -> Unit {
  if s <= 1.0e-9 {
    out.push({ x: cx, y: cy, item, wid })
    return
  }
  let n = arc_steps(s, span, sag)
  for k in 0..=n {
    let a = a0 + span * k.to_double() / n.to_double()
    out.push({ x: cx + s * @math.cos(a), y: cy + s * @math.sin(a), item, wid })
  }
}

///|
fn item_topo_points(it : WItem, ww : Double, out : Array[TPt]) -> Unit {
  let sh = it.shape
  let id = 0
  match sh {
    Disc(sx, sy, rho) => {
      let s = rho + ww
      if s <= 1.0e-9 {
        out.push({ x: sx, y: sy, item: id, wid: 0 })
        return
      }
      let n = arc_steps(s, 2.0 * @math.PI, topo_sag)
      for k in 0..<n {
        let a = 2.0 * @math.PI * k.to_double() / n.to_double()
        out.push({ x: sx + s * @math.cos(a), y: sy + s * @math.sin(a), item: id, wid: 0 })
      }
    }
    Seg(x1, y1, x2, y2, rho) => {
      let s = 0.0.max(rho + ww)
      let ln = hypot2(x2 - x1, y2 - y1)
      if ln < 1.0e-9 {
        push_arc_pts(out, x1, y1, s, 0.0, 2.0 * @math.PI, topo_sag, id, 0)
        return
      }
      let th = @math.atan2(y2 - y1, x2 - x1)
      push_arc_pts(out, x1, y1, s, th + @math.PI / 2.0, @math.PI, topo_sag, id, 0)
      push_arc_pts(out, x2, y2, s, th - @math.PI / 2.0, @math.PI, topo_sag, id, 1)
    }
    Box(bx, by, hx0, hy0, c, s) => {
      let sr = 0.0.max(ww)
      let hx = 0.0.max(hx0 + 0.0.min(ww))
      let hy = 0.0.max(hy0 + 0.0.min(ww))
      let corners = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
      for k in 0..<4 {
        let (sx, sy) = corners[k]
        let lx = sx * hx
        let ly = sy * hy
        let gx = bx + lx * c - ly * s
        let gy = by + lx * s + ly * c
        let rot = @math.atan2(s, c)
        push_arc_pts(out, gx, gy, sr, rot + k.to_double() * @math.PI / 2.0, @math.PI / 2.0, topo_sag, id, k)
      }
    }
    Arc(cx, cy, r, a0, sw, rho) => {
      let sr = 0.0.max(rho + ww)
      let span = sw.abs()
      let b0 = if sw >= 0.0 { a0 } else { a0 + sw }
      let b1 = b0 + span
      let w0 = if sw >= 0.0 { 0 } else { 1 }
      let w1 = 1 - w0
      let e0 = { x: cx + r * @math.cos(b0), y: cy + r * @math.sin(b0) }
      let e1 = { x: cx + r * @math.cos(b1), y: cy + r * @math.sin(b1) }
      if sr <= 1.0e-9 {
        push_arc_pts(out, cx, cy, r, b0, span, flatten_sag, id, -1)
        return
      }
      push_arc_pts(out, cx, cy, r + sr, b0, span, topo_sag, id, 2)
      push_arc_pts(out, e1.x, e1.y, sr, b1, @math.PI, topo_sag, id, w1)
      if r - sr > 0.3 {
        let n = arc_steps(r - sr, span, flatten_sag)
        for k in 0..=n {
          let a = b1 - span * k.to_double() / n.to_double()
          out.push({ x: cx + (r - sr) * @math.cos(a), y: cy + (r - sr) * @math.sin(a), item: id, wid: -1 })
        }
      } else {
        out.push({ x: cx, y: cy, item: id, wid: -1 })
      }
      push_arc_pts(out, e0.x, e0.y, sr, b0 + @math.PI, @math.PI, topo_sag, id, w0)
    }
    Poly(pts) => {
      let sr = 0.0.max(ww)
      let n = pts.length()
      for k in 0..<n {
        let a = pts[k]
        let b = pts[(k + 1) % n]
        let ln = hypot2(b.x - a.x, b.y - a.y)
        if ln < 1.0e-9 {
          continue
        }
        let th = @math.atan2(b.y - a.y, b.x - a.x)
        push_arc_pts(out, a.x, a.y, sr, th + @math.PI / 2.0, @math.PI, topo_sag, id, k)
        push_arc_pts(out, b.x, b.y, sr, th - @math.PI / 2.0, @math.PI, topo_sag, id, (k + 1) % n)
      }
    }
  }
}

///|
priv struct Wrap {
  x : Double
  y : Double
  r : Double
}

///|
fn wrap_circle(sh : Shape, wid : Int, ww : Double) -> Option[Wrap] {
  match sh {
    Disc(x, y, rho) => Some({ x, y, r: 0.0.max(rho + ww) })
    Seg(x1, y1, x2, y2, rho) => if wid == 0 {
      Some({ x: x1, y: y1, r: 0.0.max(rho + ww) })
    } else {
      Some({ x: x2, y: y2, r: 0.0.max(rho + ww) })
    }
    Box(bx, by, hx0, hy0, c, s) => {
      let corners = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
      if wid < 0 || wid >= 4 {
        return None
      }
      let (cx, cy) = corners[wid]
      let hx = 0.0.max(hx0 + 0.0.min(ww))
      let hy = 0.0.max(hy0 + 0.0.min(ww))
      let lx = cx * hx
      let ly = cy * hy
      Some({ x: bx + lx * c - ly * s, y: by + lx * s + ly * c, r: 0.0.max(ww) })
    }
    Arc(cx, cy, r, a0, sw, rho) => if wid == 2 {
      Some({ x: cx, y: cy, r: r + 0.0.max(rho + ww) })
    } else {
      let a = if wid == 0 { a0 } else { a0 + sw }
      Some({
        x: cx + r * @math.cos(a),
        y: cy + r * @math.sin(a),
        r: 0.0.max(rho + ww),
      })
    }
    Poly(pts) => if wid >= 0 && wid < pts.length() {
      Some({ x: pts[wid].x, y: pts[wid].y, r: 0.0.max(ww) })
    } else {
      None
    }
  }
}

///|
priv struct RunEnv {
  world : World
  net : Int
  layer : Int
  width : Double
  self_group : Int
  slack : SlackTable
}

///|
priv struct TopoCtx {
  grid : PtGrid
  render_w : @hashmap.HashMap[Int, Double]
  env : RunEnv
}

///|
fn build_topo(
  env : RunEnv,
  start : Array[TPrim],
  region : BBox,
  override : @hashmap.HashMap[Int, Double]?,
) -> TopoCtx {
  let w = env.width
  let start_slack = slack_by_group(
    env.world,
    start,
    w,
    env.net,
    env.layer,
    env.self_group,
    render_margin + writer_err + 1.0,
  )
  let pts : Array[TPt] = []
  let render_w : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
  let reg = bbox_grow(region, 0.5)
  let hits = world_query(env.world, bbox_grow(reg, w / 2.0 + env.world.max_r0 + 1.0))
  for id in hits {
    let it = env.world.items[id]
    if !world_relevant(it, env.net, env.layer, env.self_group) {
      continue
    }
    let rr = it.r0 + w / 2.0
    let ss = match start_slack.get(it.group) {
      Some(v) => v
      None => 1.0e9
    }
    let extra = if it.kind == 0 { writer_err } else { 0.0 }
    let render = render_margin + extra
    let mut m_r = render
    if ss < render {
      let so = slack_lookup(env.slack, it.group)
      if so < 0.0 {
        m_r = render.min(ss).max(so)
      }
    }
    match override {
      Some(ov) => match ov.get(it.group) {
        Some(v) => m_r = m_r.min(v + extra)
        None => ()
      }
      None => ()
    }
    if m_r < 0.0 {
      m_r = m_r.max(0.0.min(slack_lookup(env.slack, it.group)))
    }
    let topo = m_r.min(ss - topo_shrink)
    if bbox_gap(reg, it.bbox) > rr + m_r + 0.1 {
      continue
    }
    render_w.set(id, rr + m_r)
    let before = pts.length()
    item_topo_points(it, rr + topo, pts)
    // 补写 item id（item_topo_points 里用 0 占位）
    for j in before..<pts.length() {
      let p = pts[j]
      pts[j] = { x: p.x, y: p.y, item: id, wid: p.wid }
    }
    let mut k = before
    for j in before..<pts.length() {
      let p = pts[j]
      if p.x >= reg.x0 && p.x <= reg.x1 && p.y >= reg.y0 && p.y <= reg.y1 {
        pts[k] = p
        k += 1
      }
    }
    while pts.length() > k {
      pts.pop() |> ignore
    }
  }
  let span = (region.x1 - region.x0).max(region.y1 - region.y0).max(1.0)
  let cell = 2.0.max(50.0.min(span / 64.0))
  { grid: pt_grid_new(pts, cell), render_w, env }
}

///|
priv struct PV {
  x : Double
  y : Double
  pi : Int
}

///|
fn tri_points(pa : PV, pk : PV, pb : PV, grid : PtGrid, exclude : Int) -> Array[Int] {
  let o = (pk.x - pa.x) * (pb.y - pa.y) - (pk.y - pa.y) * (pb.x - pa.x)
  let out : Array[Int] = []
  if o.abs() < 1.0e-12 {
    return out
  }
  let sg = if o > 0.0 { 1.0 } else { -1.0 }
  let x0 = pa.x.min(pk.x).min(pb.x)
  let x1 = pa.x.max(pk.x).max(pb.x)
  let y0 = pa.y.min(pk.y).min(pb.y)
  let y1 = pa.y.max(pk.y).max(pb.y)
  let e = -1.0e-9
  pt_grid_for_box(grid, x0, y0, x1, y1, fn(i : Int) {
    let p = grid.pts[i]
    if p.x < x0 || p.x > x1 || p.y < y0 || p.y > y1 {
      return
    }
    if hypot2(p.x - pa.x, p.y - pa.y) < 1.0e-7 || hypot2(p.x - pb.x, p.y - pb.y) < 1.0e-7 {
      return
    }
    if exclude >= 0 &&
      (i == exclude || hypot2(p.x - pk.x, p.y - pk.y) < 1.0e-7) {
      return
    }
    let o1 = ((pk.x - pa.x) * (p.y - pa.y) - (pk.y - pa.y) * (p.x - pa.x)) * sg
    if o1 < e {
      return
    }
    let o2 = ((pb.x - pk.x) * (p.y - pk.y) - (pb.y - pk.y) * (p.x - pk.x)) * sg
    if o2 < e {
      return
    }
    let o3 = ((pa.x - pb.x) * (p.y - pb.y) - (pa.y - pb.y) * (p.x - pb.x)) * sg
    if o3 < e {
      return
    }
    out.push(i)
  })
  out
}

///|
priv struct HullQ {
  x : Double
  y : Double
  i : Int
}

///|
fn hull_chain(pa : PV, pb : PV, pk : PV, idxs : Array[Int], pts : Array[TPt]) -> Array[Int] {
  let ln = hypot2(pb.x - pa.x, pb.y - pa.y)
  let ux = (pb.x - pa.x) / ln
  let uy = (pb.y - pa.y) / ln
  let side = if (pb.x - pa.x) * (pk.y - pa.y) - (pb.y - pa.y) * (pk.x - pa.x) >= 0.0 {
    1.0
  } else {
    -1.0
  }
  let qs : Array[HullQ] = [
    { x: 0.0, y: 0.0, i: -10 },
    { x: ln, y: 0.0, i: -11 },
  ]
  for i in idxs {
    let dx = pts[i].x - pa.x
    let dy = pts[i].y - pa.y
    qs.push({
      x: dx * ux + dy * uy,
      y: 0.0.max(side * (ux * dy - uy * dx)),
      i,
    })
  }
  qs.sort_by(fn(p : HullQ, q : HullQ) -> Int {
    if p.x < q.x {
      return -1
    }
    if p.x > q.x {
      return 1
    }
    if p.y < q.y {
      return -1
    }
    if p.y > q.y {
      return 1
    }
    0
  })
  let cr = fn(o : HullQ, a : HullQ, b : HullQ) {
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
  }
  let lower : Array[HullQ] = []
  for q in qs {
    while lower.length() >= 2 &&
      cr(lower[lower.length() - 2], lower[lower.length() - 1], q) <= 1.0e-12 {
      lower.pop() |> ignore
    }
    lower.push(q)
  }
  let upper : Array[HullQ] = []
  let mut k = qs.length() - 1
  while k >= 0 {
    let q = qs[k]
    while upper.length() >= 2 &&
      cr(upper[upper.length() - 2], upper[upper.length() - 1], q) <= 1.0e-12 {
      upper.pop() |> ignore
    }
    upper.push(q)
    k -= 1
  }
  lower.pop() |> ignore
  upper.pop() |> ignore
  let hull : Array[HullQ] = []
  for q in lower {
    hull.push(q)
  }
  for q in upper {
    hull.push(q)
  }
  let mut ia = -1
  let mut ib = -1
  for idx in 0..<hull.length() {
    if hull[idx].i == -10 {
      ia = idx
    }
    if hull[idx].i == -11 {
      ib = idx
    }
  }
  let chain : Array[Int] = []
  if ia < 0 || ib < 0 {
    return chain
  }
  let mut kk = (ib + 1) % hull.length()
  while kk != ia {
    if hull[kk].i >= 0 {
      chain.push(hull[kk].i)
    }
    kk = (kk + 1) % hull.length()
  }
  // reverse
  let rev : Array[Int] = []
  for idx in 0..<chain.length() {
    rev.push(chain[chain.length() - 1 - idx])
  }
  rev
}

///|
fn splice_pv(arr : Array[PV], start : Int, del : Int, repl : Array[PV]) -> Array[PV] {
  let out : Array[PV] = []
  for i in 0..<arr.length() {
    if i == start {
      for r in repl {
        out.push(r)
      }
    }
    if i >= start && i < start + del {
      continue
    }
    out.push(arr[i])
  }
  if start >= arr.length() {
    for r in repl {
      out.push(r)
    }
  }
  out
}

///|
fn topo_inner(topo : TopoCtx, pi : Int) -> Option[Pt] {
  let tp = topo.grid.pts[pi]
  let it = topo.env.world.items[tp.item]
  if tp.wid < 0 {
    match it.shape {
      Arc(cx, cy, r, _, _, _) => {
        let d = hypot2(tp.x - cx, tp.y - cy)
        if d < 1.0e-9 {
          None
        } else {
          Some({ x: cx + (tp.x - cx) * r / d, y: cy + (tp.y - cy) * r / d })
        }
      }
      _ => Some(shape_center(it.shape))
    }
  } else {
    let ww = match topo.render_w.get(tp.item) {
      Some(v) => v
      None => 0.0
    }
    match wrap_circle(it.shape, tp.wid, ww) {
      Some(c) => if hypot2(c.x - tp.x, c.y - tp.y) > 1.0e-6 {
        Some({ x: c.x, y: c.y })
      } else {
        Some(shape_center(it.shape))
      }
      None => Some(shape_center(it.shape))
    }
  }
}

///|
fn relax_path(path0 : Array[PV], topo : TopoCtx) -> Array[PV] {
  let pts = topo.grid.pts
  let mut path = path0
  let max_ops = 40 * path.length() + 20000
  let mut ops = 0
  let mut i = 1
  while i < path.length() - 1 && ops < max_ops {
    let pk = path[i]
    if pk.pi == -2 {
      i += 1
      continue
    }
    let pa = path[i - 1]
    let pb = path[i + 1]
    if hypot2(pa.x - pb.x, pa.y - pb.y) < 1.0e-9 {
      path = splice_pv(path, i, 2, [])
      ops += 1
      i = if i - 1 < 1 { 1 } else { i - 1 }
      continue
    }
    let mut exclude = -1
    if pk.pi >= 0 {
      let c = topo_inner(topo, pk.pi)
      let t = cross2(pk.x - pa.x, pk.y - pa.y, pb.x - pk.x, pb.y - pk.y)
      let s1 = match c {
        Some(cc) => cross2(pk.x - pa.x, pk.y - pa.y, cc.x - pk.x, cc.y - pk.y)
        None => 0.0
      }
      let s2 = match c {
        Some(cc) => cross2(pb.x - pk.x, pb.y - pk.y, cc.x - pk.x, cc.y - pk.y)
        None => 0.0
      }
      match c {
        None => exclude = pk.pi
        Some(_) => if !(s1 * t > 0.0 || s2 * t > 0.0) {
          exclude = pk.pi
        }
      }
    }
    let inside = tri_points(pa, pk, pb, topo.grid, exclude)
    let chain = if inside.length() > 0 {
      hull_chain(pa, pb, pk, inside, pts)
    } else {
      []
    }
    if chain.length() == 1 && chain[0] == pk.pi {
      i += 1
      continue
    }
    if chain.length() == 0 {
      path = splice_pv(path, i, 1, [])
      ops += 1
      i = if i - 1 < 1 { 1 } else { i - 1 }
      continue
    }
    let mut new_len = 0.0
    let mut prev = Pt::{ x: pa.x, y: pa.y }
    for c in chain {
      new_len += hypot2(pts[c].x - prev.x, pts[c].y - prev.y)
      prev = { x: pts[c].x, y: pts[c].y }
    }
    new_len += hypot2(pb.x - prev.x, pb.y - prev.y)
    let old_len = hypot2(pk.x - pa.x, pk.y - pa.y) + hypot2(pb.x - pk.x, pb.y - pk.y)
    if new_len > old_len - 1.0e-9 {
      i += 1
      continue
    }
    let repl : Array[PV] = []
    for c in chain {
      repl.push({ x: pts[c].x, y: pts[c].y, pi: c })
    }
    path = splice_pv(path, i, 1, repl)
    ops += 1
    i = if i - 1 < 1 { 1 } else { i - 1 }
  }
  path
}

///|
fn get_tangents(
  x1 : Double, y1 : Double, r1 : Double, l1 : Bool,
  x2 : Double, y2 : Double, r2 : Double, l2 : Bool,
) -> (Double, Double, Double, Double) {
  let d = hypot2(x1 - x2, y1 - y2)
  if d < 1.0e-9 {
    return (x1, y1, x2, y2)
  }
  let vx = (x2 - x1) / d
  let vy = (y2 - y1) / d
  let adj_r2 = r2 * (if l1 == l2 { 1.0 } else { -1.0 })
  let c = (r1 - adj_r2) / d
  let mut h = 1.0 - c * c
  if h < 0.0 {
    h = 0.0
  }
  h = h.sqrt() * (if l1 { -1.0 } else { 1.0 })
  let nx = vx * c - h * vy
  let ny = vy * c + h * vx
  (x1 + r1 * nx, y1 + r1 * ny, x2 + adj_r2 * nx, y2 + adj_r2 * ny)
}

///|
priv struct RNode {
  x : Double
  y : Double
  r : Double
  ccw : Bool
  turn : Double
  ki : Int
  kw : Int
  kc : Bool
}

///|
fn render_nodes(nodes0 : Array[RNode]) -> Option[Array[TPrim]] {
  let nodes = nodes0
  let n = nodes.length()
  if n < 2 {
    return None
  }
  let tans : Array[(Double, Double, Double, Double)] = []
  for i in 0..<(n - 1) {
    let a = nodes[i]
    let b = nodes[i + 1]
    let d = hypot2(b.x - a.x, b.y - a.y)
    if a.r > 0.0 && b.r > 0.0 {
      if (if a.ccw == b.ccw { d <= (a.r - b.r).abs() + 1.0e-9 } else { d <= a.r + b.r + 1.0e-9 }) {
        return None
      }
    } else if d <= a.r.max(b.r) + 1.0e-9 {
      return None
    }
    tans.push(get_tangents(a.x, a.y, a.r, a.ccw, b.x, b.y, b.r, b.ccw))
  }
  let out : Array[TPrim] = []
  for i in 0..<(n - 1) {
    let t = tans[i]
    if i > 0 {
      let nd = nodes[i]
      if nd.r > 0.0 {
        let prev_t = tans[i - 1]
        let a1 = @math.atan2(prev_t.3 - nd.y, prev_t.2 - nd.x)
        let a2 = @math.atan2(t.1 - nd.y, t.0 - nd.x)
        let mut sw = a2 - a1
        if !nd.ccw {
          while sw > 1.0e-12 {
            sw -= 2.0 * @math.PI
          }
          while sw <= -(2.0 * @math.PI) {
            sw += 2.0 * @math.PI
          }
        } else {
          while sw < -1.0e-12 {
            sw += 2.0 * @math.PI
          }
          while sw >= 2.0 * @math.PI {
            sw -= 2.0 * @math.PI
          }
        }
        if sw.abs() > 2.0 * @math.PI - 1.0e-6 {
          sw = 0.0
        }
        if (sw - nd.turn).abs() > 0.6 {
          return None
        }
        if sw.abs() * nd.r > 1.0e-7 {
          out.push(tp_arc(nd.x, nd.y, nd.r, a1, sw))
        }
      }
    }
    if hypot2(t.2 - t.0, t.3 - t.1) > 1.0e-7 {
      out.push(tp_line(t.0, t.1, t.2, t.3))
    }
  }
  Some(out)
}

///|
fn taut_sub(env : RunEnv, topo : TopoCtx, sub : Array[TPrim]) -> Option[Array[TPrim]] {
  if sub.length() == 0 {
    return None
  }
  let pa = tp_start(sub[0])
  let pb = tp_end(sub[sub.length() - 1])
  if hypot2(pa.x - pb.x, pa.y - pb.y) < 1.0e-3 {
    return None
  }
  let poly = flatten_chain(sub, flatten_sag)
  if poly.length() < 2 {
    return None
  }
  let path0 : Array[PV] = []
  for i in 0..<poly.length() {
    path0.push({
      x: if i == 0 { pa.x } else if i == poly.length() - 1 { pb.x } else { poly[i].x },
      y: if i == 0 { pa.y } else if i == poly.length() - 1 { pb.y } else { poly[i].y },
      pi: if i == 0 || i == poly.length() - 1 { -2 } else { -1 },
    })
  }
  let relaxed = relax_path(path0, topo)
  let pts = topo.grid.pts
  let nodes : Array[RNode] = [
    { x: pa.x, y: pa.y, r: 0.0, ccw: false, turn: 0.0, ki: -1, kw: 0, kc: false },
  ]
  for k in 1..<(relaxed.length() - 1) {
    let pp = relaxed[k - 1]
    let pk = relaxed[k]
    let pn = relaxed[k + 1]
    let ux = pk.x - pp.x
    let uy = pk.y - pp.y
    let vx = pn.x - pk.x
    let vy = pn.y - pk.y
    let turn = @math.atan2(cross2(ux, uy, vx, vy), ux * vx + uy * vy)
    if turn.abs() < 1.0e-9 {
      continue
    }
    let ccw = turn > 0.0
    let has_tp = pk.pi >= 0
    if !has_tp || pts[pk.pi].wid < 0 {
      nodes.push({
        x: pk.x,
        y: pk.y,
        r: 0.0,
        ccw,
        turn: 0.0,
        ki: -3,
        kw: k,
        kc: false,
      })
      continue
    }
    let tp = pts[pk.pi]
    let last = nodes[nodes.length() - 1]
    if last.ki == tp.item && last.kw == tp.wid && last.kc == ccw {
      nodes[nodes.length() - 1] = { x: last.x, y: last.y, r: last.r, ccw: last.ccw, turn: last.turn + turn, ki: last.ki, kw: last.kw, kc: last.kc }
      continue
    }
    let it = env.world.items[tp.item]
    let ww = match topo.render_w.get(tp.item) {
      Some(v) => v
      None => 0.0
    }
    let c = wrap_circle(it.shape, tp.wid, ww)
    match c {
      None => return None
      Some(cc) => {
        if nodes.length() > 1 && last.ccw == ccw && last.r > 0.0 {
          let d = hypot2(cc.x - last.x, cc.y - last.y)
          if d + cc.r <= last.r + 1.0e-6 {
            nodes[nodes.length() - 1] = { x: last.x, y: last.y, r: last.r, ccw: last.ccw, turn: last.turn + turn, ki: last.ki, kw: last.kw, kc: last.kc }
            continue
          }
          if d + last.r <= cc.r + 1.0e-6 {
            nodes[nodes.length() - 1] = { x: cc.x, y: cc.y, r: cc.r, ccw, turn: last.turn + turn, ki: tp.item, kw: tp.wid, kc: ccw }
            continue
          }
        }
        nodes.push({ x: cc.x, y: cc.y, r: cc.r, ccw, turn, ki: tp.item, kw: tp.wid, kc: ccw })
      }
    }
  }
  nodes.push({ x: pb.x, y: pb.y, r: 0.0, ccw: false, turn: 0.0, ki: -2, kw: 0, kc: false })
  match render_nodes(nodes) {
    None => return None
    Some(out) => {
      if out.length() == 0 {
        return Some([tp_line(pa.x, pa.y, pb.x, pb.y)])
      }
      let s0 = tp_start(out[0])
      let e0 = tp_end(out[out.length() - 1])
      if hypot2(s0.x - pa.x, s0.y - pa.y) > 1.0e-6 || hypot2(e0.x - pb.x, e0.y - pb.y) > 1.0e-6 {
        return None
      }
      if chain_max_gap(out) > 1.0e-6 {
        return None
      }
      Some(out)
    }
  }
}
