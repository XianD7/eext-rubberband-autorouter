///|
/// 拉紧内核几何原语（TS `tighten-core.ts` 的 MoonBit 移植）
///
/// 与 TS 保持同一套数值口径：WRITER_ERR=0.1 / MIN_MARGIN=0.15 / RENDER_MARGIN=0.20，
/// 距离函数逐位对应（hypot 用与 V8 一致的缩放实现 hypot2）。
priv struct Pt {
  x : Double
  y : Double
}

///|
priv struct BBox {
  x0 : Double
  y0 : Double
  x1 : Double
  y1 : Double
}

///|
/// 图元：kind = 0 直线（x1,y1,x2,y2）/ 1 圆弧（cx,cy,r,a0,sw）
priv struct TPrim {
  kind : Int
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
  cx : Double
  cy : Double
  r : Double
  a0 : Double
  sw : Double
}

///|
let writer_err : Double = 0.1

///|
let min_margin : Double = 0.15

///|
let render_margin : Double = 0.2

///|
let trace_tau : Double = 0.002

///|
let check_tol : Double = 0.008

///|
let topo_shrink : Double = 0.006

///|
let flatten_sag : Double = 0.002

///|
let topo_sag : Double = 0.02

///|
let kink_rad : Double = 2.0 * @math.PI / 180.0

///|
fn tp_line(x1 : Double, y1 : Double, x2 : Double, y2 : Double) -> TPrim {
  { kind: 0, x1, y1, x2, y2, cx: 0.0, cy: 0.0, r: 0.0, a0: 0.0, sw: 0.0 }
}

///|
fn tp_arc(cx : Double, cy : Double, r : Double, a0 : Double, sw : Double) -> TPrim {
  { kind: 1, x1: 0.0, y1: 0.0, x2: 0.0, y2: 0.0, cx, cy, r, a0, sw }
}

///|
fn tp_clone(p : TPrim) -> TPrim {
  {
    kind: p.kind,
    x1: p.x1,
    y1: p.y1,
    x2: p.x2,
    y2: p.y2,
    cx: p.cx,
    cy: p.cy,
    r: p.r,
    a0: p.a0,
    sw: p.sw,
  }
}

///|
fn mod2pi(a : Double) -> Double {
  let mut x = a % (2.0 * @math.PI)
  if x < 0.0 {
    x += 2.0 * @math.PI
  }
  x
}

///|
fn cross2(ax : Double, ay : Double, bx : Double, by : Double) -> Double {
  ax * by - ay * bx
}

///|
fn orient_pt(a : Pt, b : Pt, c : Pt) -> Double {
  (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

///|
fn tp_start(p : TPrim) -> Pt {
  if p.kind == 0 {
    { x: p.x1, y: p.y1 }
  } else {
    { x: p.cx + p.r * @math.cos(p.a0), y: p.cy + p.r * @math.sin(p.a0) }
  }
}

///|
fn tp_end(p : TPrim) -> Pt {
  if p.kind == 0 {
    { x: p.x2, y: p.y2 }
  } else {
    let a = p.a0 + p.sw
    { x: p.cx + p.r * @math.cos(a), y: p.cy + p.r * @math.sin(a) }
  }
}

///|
fn tp_len(p : TPrim) -> Double {
  if p.kind == 0 {
    hypot2(p.x2 - p.x1, p.y2 - p.y1)
  } else {
    p.sw.abs() * p.r
  }
}

///|
fn tp_dir_start(p : TPrim) -> Pt {
  if p.kind == 0 {
    let dx = p.x2 - p.x1
    let dy = p.y2 - p.y1
    let l = hypot2(dx, dy)
    if l < 1.0e-12 {
      { x: 1.0, y: 0.0 }
    } else {
      { x: dx / l, y: dy / l }
    }
  } else if p.sw >= 0.0 {
    { x: -@math.sin(p.a0), y: @math.cos(p.a0) }
  } else {
    { x: @math.sin(p.a0), y: -@math.cos(p.a0) }
  }
}

///|
fn tp_dir_end(p : TPrim) -> Pt {
  if p.kind == 0 {
    tp_dir_start(p)
  } else {
    let a1 = p.a0 + p.sw
    if p.sw >= 0.0 {
      { x: -@math.sin(a1), y: @math.cos(a1) }
    } else {
      { x: @math.sin(a1), y: -@math.cos(a1) }
    }
  }
}

///|
fn tp_at(p : TPrim, s : Double) -> Pt {
  if p.kind == 0 {
    let ln = tp_len(p)
    let t = if ln > 1.0e-18 { s / ln } else { 0.0 }
    { x: p.x1 + (p.x2 - p.x1) * t, y: p.y1 + (p.y2 - p.y1) * t }
  } else {
    let r = if p.r.abs() < 1.0e-18 { 1.0 } else { p.r }
    // 弧长参数化：角度推进只取扫向符号（与 TS primAt 一致）；乘上 |sw| 会让采样点
    // 在弧上反复/超速绕行，primShapeMin 步进得到的距离严重偏小（实测 6.99 vs 11.20）。
    let sgn = if p.sw > 0.0 { 1.0 } else if p.sw < 0.0 { -1.0 } else { 0.0 }
    let a = p.a0 + sgn * s / r
    { x: p.cx + p.r * @math.cos(a), y: p.cy + p.r * @math.sin(a) }
  }
}

///|
fn tp_reverse(p : TPrim) -> TPrim {
  if p.kind == 0 {
    {
      kind: 0,
      x1: p.x2,
      y1: p.y2,
      x2: p.x1,
      y2: p.y1,
      cx: 0.0,
      cy: 0.0,
      r: 0.0,
      a0: 0.0,
      sw: 0.0,
    }
  } else {
    tp_arc(p.cx, p.cy, p.r, p.a0 + p.sw, -p.sw)
  }
}

///|
fn point_seg_dist(px : Double, py : Double, x1 : Double, y1 : Double, x2 : Double, y2 : Double) -> Double {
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
fn segs_intersect_proper(
  x1 : Double, y1 : Double, x2 : Double, y2 : Double,
  x3 : Double, y3 : Double, x4 : Double, y4 : Double,
) -> Bool {
  let ccw = fn(ax : Double, ay : Double, bx : Double, by : Double, cx : Double, cy : Double) {
    (cy - ay) * (bx - ax) - (by - ay) * (cx - ax)
  }
  let d1 = ccw(x3, y3, x4, y4, x1, y1)
  let d2 = ccw(x3, y3, x4, y4, x2, y2)
  let d3r = ccw(x1, y1, x2, y2, x3, y3)
  let d4 = ccw(x1, y1, x2, y2, x4, y4)
  if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
    ((d3r > 0.0 && d4 < 0.0) || (d3r < 0.0 && d4 > 0.0)) {
    return true
  }
  let on = fn(ax : Double, ay : Double, bx : Double, by : Double, cx : Double, cy : Double) {
    bx >= ax.min(cx) && bx <= ax.max(cx) && by >= ay.min(cy) && by <= ay.max(cy)
  }
  if d1 == 0.0 && on(x3, y3, x1, y1, x4, y4) {
    return true
  }
  if d2 == 0.0 && on(x3, y3, x2, y2, x4, y4) {
    return true
  }
  if d3r == 0.0 && on(x1, y1, x3, y3, x2, y2) {
    return true
  }
  if d4 == 0.0 && on(x1, y1, x4, y4, x2, y2) {
    return true
  }
  false
}

///|
fn seg_seg_dist(
  x1 : Double, y1 : Double, x2 : Double, y2 : Double,
  x3 : Double, y3 : Double, x4 : Double, y4 : Double,
) -> Double {
  if segs_intersect_proper(x1, y1, x2, y2, x3, y3, x4, y4) {
    return 0.0
  }
  let a = point_seg_dist(x1, y1, x3, y3, x4, y4)
  let b = point_seg_dist(x2, y2, x3, y3, x4, y4)
  let c = point_seg_dist(x3, y3, x1, y1, x2, y2)
  let d = point_seg_dist(x4, y4, x1, y1, x2, y2)
  a.min(b).min(c).min(d)
}

///|
fn point_arc_dist(x : Double, y : Double, cx : Double, cy : Double, r : Double, a0 : Double, sw : Double) -> Double {
  let ang = @math.atan2(y - cy, x - cx)
  let d = if sw >= 0.0 {
    mod2pi(ang - a0)
  } else {
    mod2pi(a0 - ang)
  }
  if d <= sw.abs() {
    return (hypot2(x - cx, y - cy) - r).abs()
  }
  let a1 = a0 + sw
  let d0 = hypot2(x - cx - r * @math.cos(a0), y - cy - r * @math.sin(a0))
  let d1 = hypot2(x - cx - r * @math.cos(a1), y - cy - r * @math.sin(a1))
  d0.min(d1)
}

///|
fn rect_dist(lx : Double, ly : Double, hx : Double, hy : Double) -> Double {
  let qx = lx.abs() - hx
  let qy = ly.abs() - hy
  if qx <= 0.0 && qy <= 0.0 {
    return qx.max(qy)
  }
  hypot2(qx.max(0.0), qy.max(0.0))
}

///|
fn point_in_poly(px : Double, py : Double, pts : Array[Pt]) -> Bool {
  let mut inside = false
  let n = pts.length()
  if n < 3 {
    return false
  }
  let mut j = n - 1
  for i in 0..<n {
    let pi = pts[i]
    let pj = pts[j]
    if ((pi.y > py) != (pj.y > py)) &&
      px < (pj.x - pi.x) * (py - pi.y) / (pj.y - pi.y) + pi.x {
      inside = !inside
    }
    j = i
  }
  inside
}

///|
/// 铜皮形状（与 TS Shape 一一对应；rho = 铜皮半宽）
priv enum Shape {
  Disc(Double, Double, Double)
  Seg(Double, Double, Double, Double, Double)
  Arc(Double, Double, Double, Double, Double, Double)
  Box(Double, Double, Double, Double, Double, Double)
  Poly(Array[Pt])
}

///|
fn shape_dist(sh : Shape, x : Double, y : Double) -> Double {
  match sh {
    Disc(sx, sy, rho) => hypot2(x - sx, y - sy) - rho
    Seg(x1, y1, x2, y2, rho) => point_seg_dist(x, y, x1, y1, x2, y2) - rho
    Arc(cx, cy, r, a0, sw, rho) => point_arc_dist(x, y, cx, cy, r, a0, sw) - rho
    Box(bx, by, hx, hy, c, s) => {
      let dx = x - bx
      let dy = y - by
      rect_dist(dx * c + dy * s, -dx * s + dy * c, hx, hy)
    }
    Poly(pts) => {
      let mut d = 1.0 / 0.0
      let n = pts.length()
      if n >= 2 {
        for i in 0..<n {
          let a = pts[i]
          let b = pts[(i + 1) % n]
          d = d.min(point_seg_dist(x, y, a.x, a.y, b.x, b.y))
        }
      }
      if point_in_poly(x, y, pts) {
        -d
      } else {
        d
      }
    }
  }
}

///|
fn arc_bbox(cx : Double, cy : Double, r : Double, a0 : Double, sw : Double) -> BBox {
  let s = { x: cx + r * @math.cos(a0), y: cy + r * @math.sin(a0) }
  let e = { x: cx + r * @math.cos(a0 + sw), y: cy + r * @math.sin(a0 + sw) }
  let mut x0 = s.x.min(e.x)
  let mut y0 = s.y.min(e.y)
  let mut x1 = s.x.max(e.x)
  let mut y1 = s.y.max(e.y)
  for k in 0..<4 {
    let ang = k.to_double() * @math.PI / 2.0
    let d = if sw >= 0.0 {
      mod2pi(ang - a0)
    } else {
      mod2pi(a0 - ang)
    }
    if d <= sw.abs() {
      let x = cx + r * @math.cos(ang)
      let y = cy + r * @math.sin(ang)
      x0 = x0.min(x)
      x1 = x1.max(x)
      y0 = y0.min(y)
      y1 = y1.max(y)
    }
  }
  { x0, y0, x1, y1 }
}

///|
fn shape_bbox(sh : Shape) -> BBox {
  match sh {
    Disc(x, y, rho) => { x0: x - rho, y0: y - rho, x1: x + rho, y1: y + rho }
    Seg(x1, y1, x2, y2, rho) => {
      { x0: x1.min(x2) - rho, y0: y1.min(y2) - rho, x1: x1.max(x2) + rho, y1: y1.max(y2) + rho }
    }
    Arc(cx, cy, r, a0, sw, rho) => {
      let b = arc_bbox(cx, cy, r, a0, sw)
      { x0: b.x0 - rho, y0: b.y0 - rho, x1: b.x1 + rho, y1: b.y1 + rho }
    }
    Box(x, y, hx, hy, c, s) => {
      let ex = (hx * c).abs() + (hy * s).abs()
      let ey = (hx * s).abs() + (hy * c).abs()
      { x0: x - ex, y0: y - ey, x1: x + ex, y1: y + ey }
    }
    Poly(pts) => {
      let mut x0 = 1.0 / 0.0
      let mut y0 = 1.0 / 0.0
      let mut x1 = -1.0 / 0.0
      let mut y1 = -1.0 / 0.0
      for p in pts {
        x0 = x0.min(p.x)
        y0 = y0.min(p.y)
        x1 = x1.max(p.x)
        y1 = y1.max(p.y)
      }
      { x0, y0, x1, y1 }
    }
  }
}

///|
fn shape_center(sh : Shape) -> Pt {
  match sh {
    Disc(x, y, _) => { x, y }
    Box(x, y, _, _, _, _) => { x, y }
    Seg(x1, y1, x2, y2, _) => { x: (x1 + x2) / 2.0, y: (y1 + y2) / 2.0 }
    Arc(cx, cy, r, a0, sw, _) => {
      let a = a0 + sw / 2.0
      { x: cx + r * @math.cos(a), y: cy + r * @math.sin(a) }
    }
    Poly(pts) => if pts.length() > 0 { pts[0] } else { { x: 0.0, y: 0.0 } }
  }
}

///|
fn bbox_grow(a : BBox, g : Double) -> BBox {
  { x0: a.x0 - g, y0: a.y0 - g, x1: a.x1 + g, y1: a.y1 + g }
}

///|
fn bbox_gap(a : BBox, b : BBox) -> Double {
  let dx = 0.0.max(a.x0 - b.x1).max(b.x0 - a.x1)
  let dy = 0.0.max(a.y0 - b.y1).max(b.y0 - a.y1)
  hypot2(dx, dy)
}

///|
fn tp_bbox(p : TPrim) -> BBox {
  if p.kind == 0 {
    {
      x0: p.x1.min(p.x2),
      y0: p.y1.min(p.y2),
      x1: p.x1.max(p.x2),
      y1: p.y1.max(p.y2),
    }
  } else {
    arc_bbox(p.cx, p.cy, p.r, p.a0, p.sw)
  }
}

///|
fn tp_project(p : TPrim, x : Double, y : Double) -> (Double, Double) {
  if p.kind == 0 {
    let dx = p.x2 - p.x1
    let dy = p.y2 - p.y1
    let l2 = dx * dx + dy * dy
    let mut t = if l2 > 1.0e-18 { ((x - p.x1) * dx + (y - p.y1) * dy) / l2 } else { 0.0 }
    if t < 0.0 {
      t = 0.0
    } else if t > 1.0 {
      t = 1.0
    }
    let d = hypot2(x - p.x1 - dx * t, y - p.y1 - dy * t)
    (d, t * l2.sqrt())
  } else {
    let ang = @math.atan2(y - p.cy, x - p.cx)
    let d = if p.sw >= 0.0 {
      mod2pi(ang - p.a0)
    } else {
      mod2pi(p.a0 - ang)
    }
    if d <= p.sw.abs() {
      ((hypot2(x - p.cx, y - p.cy) - p.r).abs(), d * p.r)
    } else {
      let ps = tp_start(p)
      let pe = tp_end(p)
      let ds = hypot2(x - ps.x, y - ps.y)
      let de = hypot2(x - pe.x, y - pe.y)
      if ds <= de {
        (ds, 0.0)
      } else {
        (de, tp_len(p))
      }
    }
  }
}

///|
fn tp_split(p : TPrim, s : Double) -> (TPrim, TPrim) {
  if p.kind == 0 {
    let ln = tp_len(p)
    let t = if ln < 1.0e-18 { 0.0 } else { s / ln }
    let m = { x: p.x1 + (p.x2 - p.x1) * t, y: p.y1 + (p.y2 - p.y1) * t }
    (tp_line(p.x1, p.y1, m.x, m.y), tp_line(m.x, m.y, p.x2, p.y2))
  } else {
    let r = if p.r == 0.0 { 1.0 } else { p.r }
    let ds = (if p.sw >= 0.0 { 1.0 } else { -1.0 }) * s / r
    (tp_arc(p.cx, p.cy, p.r, p.a0, ds), tp_arc(p.cx, p.cy, p.r, p.a0 + ds, p.sw - ds))
  }
}

///|
fn line_box_min(x1 : Double, y1 : Double, x2 : Double, y2 : Double, sh : Shape) -> Double {
  let dx = x2 - x1
  let dy = y2 - y1
  let f = fn(t : Double) {
    shape_dist(sh, x1 + dx * t, y1 + dy * t)
  }
  let mut lo = 0.0
  let mut hi = 1.0
  let mut best = f(0.0).min(f(1.0))
  for _ in 0..<70 {
    let a = lo + (hi - lo) / 3.0
    let b = hi - (hi - lo) / 3.0
    let fa = f(a)
    let fb = f(b)
    if fa < best {
      best = fa
    }
    if fb < best {
      best = fb
    }
    if fa < fb {
      hi = b
    } else {
      lo = a
    }
  }
  best
}

///|
/// 图元中心线到形状的最小有符号距离（TS primShapeMin 同口径）
fn prim_shape_min(p : TPrim, sh : Shape, cap : Double) -> Double {
  if p.kind == 0 {
    match sh {
      Disc(sx, sy, rho) => point_seg_dist(sx, sy, p.x1, p.y1, p.x2, p.y2) - rho
      Seg(x1, y1, x2, y2, rho) => seg_seg_dist(p.x1, p.y1, p.x2, p.y2, x1, y1, x2, y2) - rho
      Box(_, _, _, _, _, _) => line_box_min(p.x1, p.y1, p.x2, p.y2, sh)
      _ => prim_shape_min_stepping(p, sh, cap)
    }
  } else {
    match sh {
      Disc(sx, sy, rho) => point_arc_dist(sx, sy, p.cx, p.cy, p.r, p.a0, p.sw) - rho
      _ => prim_shape_min_stepping(p, sh, cap)
    }
  }
}

///|
fn prim_shape_min_stepping(p : TPrim, sh : Shape, cap : Double) -> Double {
  let ln = tp_len(p)
  let mut s = 0.0
  let mut m = 1.0 / 0.0
  let mut v = 1.0 / 0.0
  for _ in 0..<2000000 {
    let q = tp_at(p, s)
    v = shape_dist(sh, q.x, q.y)
    if v < m {
      m = v
    }
    if s >= ln {
      return m
    }
    let step = (v - cap).max(v - m + 2.0 * trace_tau)
    s = (s + step).min(ln)
  }
  m.min(v - (ln - s))
}

///|
fn chain_length(prims : Array[TPrim]) -> Double {
  let mut s = 0.0
  for p in prims {
    s += tp_len(p)
  }
  s
}

///|
let max_arc_steps : Int = 200000

///|
fn arc_steps(s : Double, span : Double, sag : Double) -> Int {
  if s <= sag {
    let n = (span / (@math.PI / 2.0)).ceil().to_int()
    return if n < 1 { 1 } else { n }
  }
  let d = 2.0 * @math.acos(1.0 - sag / s)
  let n = (span / d).ceil().to_int()
  let nn = if n < 1 { 1 } else { n }
  if nn > max_arc_steps {
    max_arc_steps
  } else {
    nn
  }
}
