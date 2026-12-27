///|
/// 拉紧链工具（TS `tighten-core.ts` 链工具段移植）
priv struct FixedPt {
  x : Double
  y : Double
  kind : Int
  anchor : Shape?
}

///|
fn fixed_end(x : Double, y : Double) -> FixedPt {
  { x, y, kind: 0, anchor: None }
}

///|
fn fixed_plain(x : Double, y : Double, kind : Int) -> FixedPt {
  { x, y, kind, anchor: None }
}

///|
fn fixed_pad(x : Double, y : Double, anchor : Shape?) -> FixedPt {
  { x, y, kind: 2, anchor }
}

///|
fn flatten_chain(prims : Array[TPrim], sag : Double) -> Array[Pt] {
  let out : Array[Pt] = []
  let push = fn(p : Pt) {
    if out.length() > 0 {
      let l = out[out.length() - 1]
      if hypot2(l.x - p.x, l.y - p.y) <= 1.0e-9 {
        return
      }
    }
    out.push(p)
  }
  for p in prims {
    push(tp_start(p))
    if p.kind == 1 {
      let r = p.r
      let sw = p.sw
      let n = arc_steps(r, sw.abs(), sag)
      for k in 1..<n {
        let a = p.a0 + sw * k.to_double() / n.to_double()
        push({ x: p.cx + r * @math.cos(a), y: p.cy + r * @math.sin(a) })
      }
    }
    push(tp_end(p))
  }
  out
}

///|
fn normalize_chain(
  prims : Array[TPrim],
  a : Pt,
  b : Pt?,
  _net : Int,
  _layer : Int,
) -> Array[TPrim] {
  let rest : Array[TPrim] = []
  for p in prims {
    if tp_len(p) > 1.0e-9 || p.kind == 0 {
      rest.push(p)
    }
  }
  let out : Array[TPrim] = []
  let mut cur = a
  let used = FixedArray::make(rest.length(), false)
  let mut used_count = 0
  while used_count < rest.length() {
    let mut pick = -1
    let mut rev = false
    let mut best = 0.8
    for i in 0..<rest.length() {
      if used[i] {
        continue
      }
      let s = tp_start(rest[i])
      let e = tp_end(rest[i])
      let ds = hypot2(s.x - cur.x, s.y - cur.y)
      let de = hypot2(e.x - cur.x, e.y - cur.y)
      if ds < best {
        best = ds
        pick = i
        rev = false
      }
      if de < best {
        best = de
        pick = i
        rev = true
      }
    }
    if pick < 0 {
      break
    }
    used[pick] = true
    used_count += 1
    let q = if rev {
      tp_reverse(rest[pick])
    } else {
      rest[pick]
    }
    let qs = tp_start(q)
    if hypot2(qs.x - cur.x, qs.y - cur.y) > 1.0e-9 {
      out.push(tp_line(cur.x, cur.y, qs.x, qs.y))
    }
    out.push(q)
    cur = tp_end(q)
  }
  for i in 0..<rest.length() {
    if used[i] {
      continue
    }
    let q = rest[i]
    let qs = tp_start(q)
    if hypot2(qs.x - cur.x, qs.y - cur.y) > 1.0e-9 {
      out.push(tp_line(cur.x, cur.y, qs.x, qs.y))
    }
    out.push(q)
    cur = tp_end(q)
  }
  match b {
    Some(bb) => if hypot2(bb.x - cur.x, bb.y - cur.y) > 1.0e-9 {
      out.push(tp_line(cur.x, cur.y, bb.x, bb.y))
    }
    None => ()
  }
  out
}

///|
fn merge_chain(prims : Array[TPrim]) -> Array[TPrim] {
  let out : Array[TPrim] = []
  for p in prims {
    if tp_len(p) < 1.0e-7 {
      continue
    }
    if out.length() > 0 {
      let last = out[out.length() - 1]
      if last.kind == 0 && p.kind == 0 {
        let e = tp_end(last)
        let s = tp_start(p)
        if hypot2(e.x - s.x, e.y - s.y) < 1.0e-7 {
          let u = tp_dir_start(last)
          let v = tp_dir_start(p)
          if cross2(u.x, u.y, v.x, v.y).abs() < 1.0e-9 && u.x * v.x + u.y * v.y > 0.0 {
            out[out.length() - 1] = tp_line(last.x1, last.y1, p.x2, p.y2)
            continue
          }
        }
      }
      if last.kind == 1 &&
        p.kind == 1 &&
        (last.cx - p.cx).abs() < 1.0e-7 &&
        (last.cy - p.cy).abs() < 1.0e-7 &&
        (last.r - p.r).abs() < 1.0e-7 &&
        last.sw.signum() == p.sw.signum() {
        let e = tp_end(last)
        let s = tp_start(p)
        if hypot2(e.x - s.x, e.y - s.y) < 1.0e-7 && (last.sw + p.sw).abs() < 2.0 * @math.PI - 1.0e-6 {
          out[out.length() - 1] = tp_arc(last.cx, last.cy, last.r, last.a0, last.sw + p.sw)
          continue
        }
      }
    }
    out.push(p)
  }
  out
}

///|
fn chain_max_gap(prims : Array[TPrim]) -> Double {
  let mut g = 0.0
  for i in 1..<prims.length() {
    let e = tp_end(prims[i - 1])
    let s = tp_start(prims[i])
    g = g.max(hypot2(e.x - s.x, e.y - s.y))
  }
  g
}

///|
fn near_fixed(fixed : Array[FixedPt], p : Pt, tol : Double) -> FixedPt? {
  let mut best : FixedPt? = None
  let mut bd = tol
  for f in fixed {
    let d = hypot2(f.x - p.x, f.y - p.y)
    if d <= bd {
      bd = d
      best = Some(f)
    }
  }
  best
}

///|
fn corner_stats(prims : Array[TPrim], fixed : Array[FixedPt]) -> (Int, Int) {
  let mut sharp = 0
  let mut kinks = 0
  for i in 1..<prims.length() {
    let j = tp_start(prims[i])
    match near_fixed(fixed, j, 0.05) {
      Some(_) => continue
      None => ()
    }
    let u = tp_dir_end(prims[i - 1])
    let v = tp_dir_start(prims[i])
    let t = @math.atan2(cross2(u.x, u.y, v.x, v.y), u.x * v.x + u.y * v.y).abs()
    if t >= 30.0 * @math.PI / 180.0 - 1.0e-9 {
      sharp += 1
    }
    if t >= kink_rad {
      kinks += 1
    }
  }
  (sharp, kinks)
}

///|
fn locate_on_chain(prims : Array[TPrim], x : Double, y : Double) -> (Int, Double, Double) {
  let mut bi = 0
  let mut bs = 0.0
  let mut bd = 1.0 / 0.0
  for i in 0..<prims.length() {
    let (d, s) = tp_project(prims[i], x, y)
    if d < bd - 1.0e-12 {
      bi = i
      bs = s
      bd = d
    }
  }
  (bi, bs, bd)
}

///|
fn chain_shape_min(prims : Array[TPrim], sh : Shape) -> Double {
  let mut m = 1.0 / 0.0
  for p in prims {
    m = m.min(prim_shape_min(p, sh, 1.0 / 0.0))
  }
  m
}

///|
fn split_at_fixed(prims : Array[TPrim], fixed : Array[FixedPt]) -> (Array[Array[TPrim]], Array[FixedPt]) {
  let locs : Array[(Int, Double, FixedPt)] = []
  for f in fixed {
    if f.kind == 0 {
      continue
    }
    let (i, s, d) = locate_on_chain(prims, f.x, f.y)
    if !d.is_finite() {
      continue
    }
    locs.push((i, s, f))
  }
  locs.sort_by(fn(a : (Int, Double, FixedPt), b : (Int, Double, FixedPt)) -> Int {
    if a.0 != b.0 {
      return a.0 - b.0
    }
    if a.1 < b.1 {
      return -1
    }
    if a.1 > b.1 {
      return 1
    }
    0
  })
  let subs : Array[Array[TPrim]] = []
  let joints : Array[FixedPt] = []
  let mut cur_sub : Array[TPrim] = []
  let cut = fn(f : FixedPt, at : Pt) {
    if cur_sub.length() == 0 {
      return
    }
    subs.push(cur_sub)
    cur_sub = []
    joints.push({ x: at.x, y: at.y, kind: f.kind, anchor: f.anchor })
  }
  let mut li = 0
  for i in 0..<prims.length() {
    let mut p : TPrim? = Some(prims[i])
    let mut off = 0.0
    while li < locs.length() && locs[li].0 == i {
      let (_, s, f) = locs[li]
      li += 1
      match p {
        None => continue
        Some(pp) => {
          let sl = s - off
          let ln = tp_len(pp)
          if sl <= 1.0e-6 {
            cut(f, tp_start(pp))
            continue
          }
          if sl >= ln - 1.0e-6 {
            cur_sub.push(pp)
            cut(f, tp_end(pp))
            p = None
            continue
          }
          let (h, t) = tp_split(pp, sl)
          cur_sub.push(h)
          cut(f, tp_end(h))
          p = Some(t)
          off = s
        }
      }
    }
    match p {
      Some(pp) => if tp_len(pp) > 1.0e-9 || cur_sub.length() == 0 {
        cur_sub.push(pp)
      }
      None => ()
    }
  }
  if cur_sub.length() > 0 {
    subs.push(cur_sub)
  } else if subs.length() > 0 {
    joints.pop() |> ignore
  }
  (subs, joints)
}
