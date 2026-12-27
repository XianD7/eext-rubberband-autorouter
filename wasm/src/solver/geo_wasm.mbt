///|
/// 几何批处理核心（rb_geo_*）：焊盘净距违规计数 / 铜皮连通判定
///
/// 把 planning-engine 里最热的点采样 × 焊盘精确形状距离循环搬到 WASM：
///  - geo_pad_violations：与 TS countPadViolations 同口径（1.5mil / 0.3rad 采样，
///    padShapeDistance 距离、异网/同层过滤、通孔 hole-to-hole 检查）
///  - geo_copper_connected：与 TS netCopperConnected 同口径（图元/过孔/焊盘并查集，
///    线 3 点 + 弧 12° 采样，bbox 快拒）
/// 形状距离公式与 ngrid_wasm.mbt 的 ng_pad_dist / TS padShapeDistance 逐条一致。

///|
priv struct GeoPrim {
  kind : Int
  layer : Int
  a : Double
  b : Double
  c : Double
  d : Double
  e : Double
}

///|
priv struct GeoPad {
  x : Double
  y : Double
  hole_d : Double
  a : Double
  b : Double
  cos_r : Double
  sin_r : Double
  shape_kind : Int
  layer_mask : Int
}

///|
priv struct GeoVia {
  x : Double
  y : Double
  dia : Double
}

///|
let geo_shape_none : Int = 0

///|
let geo_shape_rect : Int = 1

///|
let geo_shape_oval : Int = 2

///|
let geo_shape_roundrect : Int = 3

///|
let geo_shape_ellipse : Int = 4

///|
/// 点到焊盘铜皮的有符号距离（TS padShapeDistance / WASM ng_pad_dist 同式）
fn geo_pad_dist(pd : GeoPad, x : Double, y : Double) -> Double {
  let dx = x - pd.x
  let dy = y - pd.y
  if pd.shape_kind == geo_shape_none {
    return hypot2(dx, dy)
  }
  let lx = dx * pd.cos_r + dy * pd.sin_r
  let ly = -dx * pd.sin_r + dy * pd.cos_r
  let a = pd.a
  let b = pd.b
  if pd.shape_kind == geo_shape_rect {
    let qx = lx.abs() - a
    let qy = ly.abs() - b
    if qx <= 0.0 && qy <= 0.0 {
      return qx.max(qy)
    }
    return hypot2(qx.max(0.0), qy.max(0.0))
  } else if pd.shape_kind == geo_shape_oval || pd.shape_kind == geo_shape_roundrect {
    let r = a.min(b)
    let half = a.max(b) - r
    let along = if b >= a { ly } else { lx }
    let perp = if b >= a { lx } else { ly }
    hypot2(perp, (along.abs() - half).max(0.0)) - r
  } else {
    if (a - b).abs() < 0.01 {
      return hypot2(lx, ly) - a
    }
    let k = hypot2(lx / a, ly / b)
    (k - 1.0) * a.min(b)
  }
}

///|
fn geo_layer_bit(layer : Int) -> Int {
  if layer == 1 {
    1
  } else if layer == 2 {
    2
  } else {
    0
  }
}

///|
/// 单个采样点是否与任一焊盘净距不足（countPadViolations 内层判定）
fn geo_point_hits_pad(
  x : Double,
  y : Double,
  layer : Int,
  pads : Array[GeoPad],
  need : Double,
) -> Bool {
  let bit = geo_layer_bit(layer)
  if bit == 0 {
    return false
  }
  for pd in pads {
    if (pd.layer_mask & bit) == 0 {
      continue
    }
    if geo_pad_dist(pd, x, y) < need {
      return true
    }
    if pd.layer_mask == 3 && pd.hole_d > 0.0 &&
      hypot2(x - pd.x, y - pd.y) < pd.hole_d / 2.0 + need {
      return true
    }
  }
  false
}

///|
/// 焊盘净距违规采样点数（TS countPadViolations 同口径）
fn geo_pad_violations(
  prims : Array[GeoPrim],
  pads : Array[GeoPad],
  half_w : Double,
  track_to_pad : Double,
) -> Int {
  let need = track_to_pad + half_w
  let mut bad = 0
  for p in prims {
    if p.kind == 0 {
      let x1 = p.a
      let y1 = p.b
      let x2 = p.c
      let y2 = p.d
      let len = hypot2(x2 - x1, y2 - y1)
      let n = 1.0.max((len / 1.5).ceil()).to_int()
      let mut k = 0
      while k <= n {
        let t = k.to_double() / n.to_double()
        let x = x1 + (x2 - x1) * t
        let y = y1 + (y2 - y1) * t
        if geo_point_hits_pad(x, y, p.layer, pads, need) {
          bad += 1
        }
        k += 1
      }
    } else {
      let cx = p.a
      let cy = p.b
      let r = p.c
      let a0 = p.d
      let sw = p.e
      let n = (2.0).max((sw.abs() / 0.3).ceil()).to_int()
      let mut k = 0
      while k <= n {
        let ang = a0 + sw * k.to_double() / n.to_double()
        let x = cx + r * @math.cos(ang)
        let y = cy + r * @math.sin(ang)
        if geo_point_hits_pad(x, y, p.layer, pads, need) {
          bad += 1
        }
        k += 1
      }
    }
  }
  bad
}

///|
/// 图元采样点（TS primPts / arcPts 同口径：线 3 点，弧 12° 步长）
fn geo_prim_pts(p : GeoPrim) -> Array[Pt] {
  let out : Array[Pt] = []
  if p.kind == 0 {
    out.push({ x: p.a, y: p.b })
    out.push({ x: (p.a + p.c) / 2.0, y: (p.b + p.d) / 2.0 })
    out.push({ x: p.c, y: p.d })
    return out
  }
  let n = (2.0).max((p.e.abs() / (@math.PI / 15.0)).ceil()).to_int()
  let mut k = 0
  while k <= n {
    let ang = p.d + p.e * k.to_double() / n.to_double()
    out.push({ x: p.a + p.c * @math.cos(ang), y: p.b + p.c * @math.sin(ang) })
    k += 1
  }
  out
}

///|
/// 两图元铜皮是否搭接（TS 两两循环同口径）
fn geo_prim_touch(
  pi : GeoPrim,
  pj : GeoPrim,
  pi_pts : Array[Pt],
  pj_pts : Array[Pt],
  w : Double,
) -> Bool {
  for a in pi_pts {
    for b in pj_pts {
      if pj.kind == 0 {
        if point_seg_dist(a.x, a.y, pj.a, pj.b, pj.c, pj.d) <= w {
          return true
        }
      } else if hypot2(a.x - b.x, a.y - b.y) <= w {
        return true
      }
    }
  }
  for a in pj_pts {
    for b in pi_pts {
      if pi.kind == 0 {
        if point_seg_dist(a.x, a.y, pi.a, pi.b, pi.c, pi.d) <= w {
          return true
        }
      } else if hypot2(a.x - b.x, a.y - b.y) <= w {
        return true
      }
    }
  }
  false
}

///|
fn geo_find(parent : FixedArray[Int], i : Int) -> Int {
  let mut r = i
  while parent[r] != r {
    r = parent[r]
  }
  let mut c = i
  while parent[c] != r {
    let nx = parent[c]
    parent[c] = r
    c = nx
  }
  r
}

///|
fn geo_union(parent : FixedArray[Int], a : Int, b : Int) -> Unit {
  let ra = geo_find(parent, a)
  let rb = geo_find(parent, b)
  if ra != rb {
    parent[ra] = rb
  }
}

///|
/// 铜皮连通判定（TS netCopperConnected 同口径；焊盘数 ≤ 1 恒真）
fn geo_copper_connected(
  prims : Array[GeoPrim],
  vias : Array[GeoVia],
  pads : Array[GeoPad],
  width : Double,
) -> Bool {
  if pads.length() <= 1 {
    return true
  }
  let n = prims.length()
  let nv = vias.length()
  let np = pads.length()
  let total = n + nv + np
  let parent = FixedArray::make(total, 0)
  for i in 0..<total {
    parent[i] = i
  }
  // 包围盒（含线宽）与采样点
  let boxes = FixedArray::make(n * 4, 0.0)
  let pts_arr : Array[Array[Pt]] = []
  for i in 0..<n {
    let p = prims[i]
    pts_arr.push(geo_prim_pts(p))
    if p.kind == 0 {
      boxes[i * 4] = p.a.min(p.c) - width
      boxes[i * 4 + 1] = p.b.min(p.d) - width
      boxes[i * 4 + 2] = p.a.max(p.c) + width
      boxes[i * 4 + 3] = p.b.max(p.d) + width
    } else {
      let r = p.c + width
      boxes[i * 4] = p.a - r
      boxes[i * 4 + 1] = p.b - r
      boxes[i * 4 + 2] = p.a + r
      boxes[i * 4 + 3] = p.b + r
    }
  }
  // 图元两两搭接
  for i in 0..<n {
    for j in (i + 1)..<n {
      if boxes[i * 4 + 2] < boxes[j * 4] || boxes[j * 4 + 2] < boxes[i * 4] ||
        boxes[i * 4 + 3] < boxes[j * 4 + 1] || boxes[j * 4 + 3] < boxes[i * 4 + 1] {
        continue
      }
      if prims[i].layer != prims[j].layer {
        continue
      }
      if geo_prim_touch(prims[i], prims[j], pts_arr[i], pts_arr[j], width) {
        geo_union(parent, i, j)
      }
    }
  }
  // 过孔：中心到图元≤铜环外半径；过孔-过孔同位叠放
  for vi in 0..<nv {
    let v = vias[vi]
    let vr = if v.dia == 0.0 { 12.0 } else { v.dia / 2.0 }
    for i in 0..<n {
      if boxes[i * 4] - vr > v.x || boxes[i * 4 + 1] - vr > v.y ||
        boxes[i * 4 + 2] + vr < v.x || boxes[i * 4 + 3] + vr < v.y {
        continue
      }
      let ly = prims[i].layer
      if ly != 0 && ly != 1 && ly != 2 {
        continue
      }
      let pts = pts_arr[i]
      let mut ok = false
      if prims[i].kind == 0 {
        if point_seg_dist(v.x, v.y, prims[i].a, prims[i].b, prims[i].c, prims[i].d) <= vr {
          ok = true
        }
      } else {
        for q in pts {
          if hypot2(q.x - v.x, q.y - v.y) <= vr {
            ok = true
            break
          }
        }
      }
      if ok {
        geo_union(parent, n + vi, i)
      }
    }
    for vj in 0..<nv {
      if vj == vi {
        continue
      }
      let w = vias[vj]
      let wr = if w.dia == 0.0 { 12.0 } else { w.dia / 2.0 }
      if hypot2(w.x - v.x, w.y - v.y) <= vr + wr {
        geo_union(parent, n + vi, n + vj)
      }
    }
  }
  // 焊盘：铜皮与图元/过孔搭接（精确形状距离）
  for pi in 0..<np {
    let pd = pads[pi]
    let pad_node = n + nv + pi
    for i in 0..<n {
      let bit = geo_layer_bit(prims[i].layer)
      if bit == 0 || (pd.layer_mask & bit) == 0 {
        continue
      }
      let reach = pd.hole_d + width
      if boxes[i * 4 + 2] < pd.x - reach || boxes[i * 4] > pd.x + reach ||
        boxes[i * 4 + 3] < pd.y - reach || boxes[i * 4 + 1] > pd.y + reach {
        continue
      }
      let p = prims[i]
      let mut ok = false
      if p.kind == 0 {
        let dx = p.c - p.a
        let dy = p.d - p.b
        let len2 = dx * dx + dy * dy
        let mut t = 0.0
        if len2 > 0.0 {
          t = ((pd.x - p.a) * dx + (pd.y - p.b) * dy) / len2
          if t < 0.0 {
            t = 0.0
          } else if t > 1.0 {
            t = 1.0
          }
        }
        if geo_pad_dist(pd, p.a, p.b) <= width / 2.0 ||
          geo_pad_dist(pd, p.a + dx * t, p.b + dy * t) <= width / 2.0 ||
          geo_pad_dist(pd, p.c, p.d) <= width / 2.0 {
          ok = true
        }
      } else {
        for q in pts_arr[i] {
          if geo_pad_dist(pd, q.x, q.y) <= width / 2.0 {
            ok = true
            break
          }
        }
      }
      if ok {
        geo_union(parent, pad_node, i)
      }
    }
    for vi in 0..<nv {
      let v = vias[vi]
      let vr = if v.dia == 0.0 { 12.0 } else { v.dia / 2.0 }
      if geo_pad_dist(pd, v.x, v.y) <= vr {
        geo_union(parent, pad_node, n + vi)
      }
    }
  }
  let root0 = geo_find(parent, n + nv)
  for pi in 1..<np {
    if geo_find(parent, n + nv + pi) != root0 {
      return false
    }
  }
  true
}
