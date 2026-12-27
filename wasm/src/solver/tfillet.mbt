///|
/// 圆角 + 整段拉紧（TS `tighten-core.ts` C 段与 tightenChain/tightenCandidate 移植）
fn shape_probe_pts(sh : Shape) -> Array[Pt] {
  let out : Array[Pt] = []
  let with_rho = fn(c : Pt, rho : Double) {
    out.push(c)
    if rho > 0.0 {
      out.push({ x: c.x + rho, y: c.y })
      out.push({ x: c.x - rho, y: c.y })
      out.push({ x: c.x, y: c.y + rho })
      out.push({ x: c.x, y: c.y - rho })
    }
  }
  match sh {
    Disc(x, y, rho) => with_rho({ x, y }, rho)
    Seg(x1, y1, x2, y2, rho) => {
      with_rho({ x: x1, y: y1 }, rho)
      with_rho({ x: x2, y: y2 }, rho)
      with_rho({ x: (x1 + x2) / 2.0, y: (y1 + y2) / 2.0 }, rho)
    }
    Arc(cx, cy, r, a0, sw, rho) => {
      let fs = [0.0, 0.25, 0.5, 0.75, 1.0]
      for f in fs {
        let a = a0 + sw * f
        with_rho({ x: cx + r * @math.cos(a), y: cy + r * @math.sin(a) }, rho)
      }
    }
    Box(x, y, hx, hy, c, s) => {
      out.push({ x, y })
      let signs = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
      for sg in signs {
        let lx = sg.0 * hx
        let ly = sg.1 * hy
        out.push({ x: x + lx * c - ly * s, y: y + lx * s + ly * c })
      }
    }
    Poly(pts) => for p in pts {
      out.push(p)
    }
  }
  out
}

///|
fn region_swallows(env : RunEnv, poly : Array[Pt]) -> Bool {
  let mut x0 = 1.0 / 0.0
  let mut y0 = 1.0 / 0.0
  let mut x1 = -1.0 / 0.0
  let mut y1 = -1.0 / 0.0
  for p in poly {
    x0 = x0.min(p.x)
    y0 = y0.min(p.y)
    x1 = x1.max(p.x)
    y1 = y1.max(p.y)
  }
  let hits = world_query(env.world, { x0, y0, x1, y1 })
  for id in hits {
    let it = env.world.items[id]
    if !world_relevant(it, env.net, env.layer, env.self_group) {
      continue
    }
    for rp in shape_probe_pts(it.shape) {
      if point_in_poly(rp.x, rp.y, poly) {
        return true
      }
    }
  }
  false
}

///|
fn arc_poly_pts(cx : Double, cy : Double, r : Double, a0 : Double, sw : Double) -> Array[Pt] {
  let n0 = (sw.abs() / 0.05).ceil().to_int()
  let n = if n0 < 2 { 2 } else { n0 }
  let out : Array[Pt] = []
  for k in 0..=n {
    let a = a0 + sw * k.to_double() / n.to_double()
    out.push({ x: cx + r * @math.cos(a), y: cy + r * @math.sin(a) })
  }
  out
}

///|
fn radius_ladder(r_max : Double) -> Array[Double] {
  let out : Array[Double] = []
  let mut r = 400.0.min(r_max)
  while r >= 0.25 && out.length() < 40 {
    out.push(r)
    r *= 0.8
  }
  out
}

///|
fn fillet_ll(
  env : RunEnv,
  pp : TPrim,
  qq : TPrim,
  avail_p : Double,
  avail_q : Double,
  pad : Option[Shape],
) -> Option[Array[TPrim]] {
  let j = tp_end(pp)
  let u = tp_dir_end(pp)
  let v = tp_dir_start(qq)
  let dot = (u.x * v.x + u.y * v.y).max(-1.0).min(1.0)
  let phi = @math.acos(dot)
  if phi < kink_rad || phi > @math.PI - 0.02 {
    return None
  }
  let tan_h = @math.tan(phi / 2.0)
  let t_max = avail_p.min(avail_q)
  if t_max <= 1.0e-4 {
    return None
  }
  let sgn = if cross2(u.x, u.y, v.x, v.y) >= 0.0 { 1.0 } else { -1.0 }
  let pad_need = match pad {
    Some(anchor) => shape_dist(anchor, j.x, j.y).max(-env.width / 2.0)
    None => 0.0
  }
  for r in radius_ladder(t_max / tan_h) {
    let t = r * tan_h
    let t1 = { x: j.x - u.x * t, y: j.y - u.y * t }
    let t2 = { x: j.x + v.x * t, y: j.y + v.y * t }
    match pad {
      Some(anchor) => {
        if shape_dist(anchor, t1.x, t1.y) > pad_need ||
          shape_dist(anchor, t2.x, t2.y) > pad_need {
          continue
        }
      }
      None => ()
    }
    let n1x = -sgn * u.y
    let n1y = sgn * u.x
    let cx = t1.x + n1x * r
    let cy = t1.y + n1y * r
    let a0 = @math.atan2(t1.y - cy, t1.x - cx)
    let arc = tp_arc(cx, cy, r, a0, sgn * phi)
    let ae = tp_end(arc)
    if hypot2(ae.x - t2.x, ae.y - t2.y) > 1.0e-6 {
      continue
    }
    if validate_prims(
      env.world,
      env.net,
      env.layer,
      env.width,
      env.self_group,
      env.slack,
      [arc],
      true,
    ).length() > 0 {
      continue
    }
    let region : Array[Pt] = [t1, j, t2]
    for pt in arc_poly_pts(cx, cy, r, a0 + sgn * phi, -sgn * phi) {
      region.push(pt)
    }
    if region_swallows(env, region) {
      continue
    }
    let out : Array[TPrim] = []
    let ps = tp_start(pp)
    let qe = tp_end(qq)
    let mut arc_out = arc
    if hypot2(t1.x - ps.x, t1.y - ps.y) > 1.0e-7 {
      out.push(tp_line(pp.x1, pp.y1, t1.x, t1.y))
    } else {
      arc_out = tp_arc(cx, cy, r, @math.atan2(ps.y - cy, ps.x - cx), sgn * phi)
    }
    out.push(arc_out)
    if hypot2(qe.x - t2.x, qe.y - t2.y) > 1.0e-7 {
      out.push(tp_line(t2.x, t2.y, qq.x2, qq.y2))
    }
    return Some(out)
  }
  None
}

///|
fn fillet_la(
  env : RunEnv,
  ll : TPrim,
  cc : TPrim,
  avail_l : Double,
  avail_arc : Double,
  pad : Option[Shape],
) -> Option[Array[TPrim]] {
  let p0 = tp_start(ll)
  let j = tp_end(ll)
  let ln_l = tp_len(ll)
  let u = tp_dir_end(ll)
  let v = tp_dir_start(cc)
  let turn = @math.atan2(cross2(u.x, u.y, v.x, v.y), u.x * v.x + u.y * v.y)
  if turn.abs() < kink_rad || turn.abs() > @math.PI - 0.02 {
    return None
  }
  let s = if turn > 0.0 { 1.0 } else { -1.0 }
  let o = { x: cc.cx, y: cc.cy }
  let ra = cc.r
  let al0 = cc.a0
  let sw_a = cc.sw
  let sa = if sw_a >= 0.0 { 1.0 } else { -1.0 }
  let nlx = -u.y
  let nly = u.x
  let pad_need = match pad {
    Some(anchor) => shape_dist(anchor, j.x, j.y).max(-env.width / 2.0)
    None => 0.0
  }
  let r_cap = 400.0.min(
    avail_l / @math.tan(turn.abs().min(3.0) / 2.0) + 1.0,
  ).min(if s == sa { ra * 0.98 } else { 400.0 })
  for r in radius_ladder(r_cap) {
    let d = if s == sa { ra - r } else { ra + r }
    if d <= 1.0e-6 {
      continue
    }
    let wx = p0.x + s * nlx * r - o.x
    let wy = p0.y + s * nly * r - o.y
    let b = u.x * wx + u.y * wy
    let c = wx * wx + wy * wy - d * d
    let disc = b * b - c
    if disc < 0.0 {
      continue
    }
    let sq = disc.sqrt()
    let lams : Array[Double] = []
    let l1 = -b + sq
    let l2 = -b - sq
    if l1 <= ln_l + 1.0e-7 && l1 >= ln_l - avail_l - 1.0e-7 {
      lams.push(l1)
    }
    if l2 <= ln_l + 1.0e-7 && l2 >= ln_l - avail_l - 1.0e-7 {
      lams.push(l2)
    }
    lams.sort_by(fn(x : Double, y : Double) -> Int {
      if x > y {
        -1
      } else if x < y {
        1
      } else {
        0
      }
    })
    for lam in lams {
      let t1 = { x: p0.x + u.x * lam, y: p0.y + u.y * lam }
      let c_c = { x: t1.x + s * nlx * r, y: t1.y + s * nly * r }
      let d_oc = hypot2(c_c.x - o.x, c_c.y - o.y)
      if d_oc < 1.0e-9 {
        continue
      }
      let t2 = {
        x: o.x + (c_c.x - o.x) * ra / d_oc,
        y: o.y + (c_c.y - o.y) * ra / d_oc,
      }
      let beta = @math.atan2(t2.y - o.y, t2.x - o.x)
      let delta = if sa > 0.0 { mod2pi(beta - al0) } else { mod2pi(al0 - beta) }
      if delta > avail_arc + 1.0e-9 || delta > @math.PI {
        continue
      }
      let f1 = @math.atan2(t1.y - c_c.y, t1.x - c_c.x)
      let f2 = @math.atan2(t2.y - c_c.y, t2.x - c_c.x)
      let fsw = if s > 0.0 { mod2pi(f2 - f1) } else { -mod2pi(f1 - f2) }
      let tv = if sa > 0.0 {
        { x: -@math.sin(beta), y: @math.cos(beta) }
      } else {
        { x: @math.sin(beta), y: -@math.cos(beta) }
      }
      let ca = @math.cos(fsw)
      let sn = @math.sin(fsw)
      let rx = u.x * ca - u.y * sn
      let ry = u.x * sn + u.y * ca
      if hypot2(rx - tv.x, ry - tv.y) > 1.0e-4 {
        continue
      }
      match pad {
        Some(anchor) => {
          if shape_dist(anchor, t1.x, t1.y) > pad_need ||
            shape_dist(anchor, t2.x, t2.y) > pad_need {
            continue
          }
        }
        None => ()
      }
      let fil = tp_arc(c_c.x, c_c.y, r, f1, fsw)
      if validate_prims(
        env.world,
        env.net,
        env.layer,
        env.width,
        env.self_group,
        env.slack,
        [fil],
        true,
      ).length() > 0 {
        continue
      }
      let region : Array[Pt] = [t1, j]
      for pt in arc_poly_pts(o.x, o.y, ra, al0, sa * delta) {
        region.push(pt)
      }
      for pt in arc_poly_pts(c_c.x, c_c.y, r, f1 + fsw, -fsw) {
        region.push(pt)
      }
      if region_swallows(env, region) {
        continue
      }
      let out : Array[TPrim] = []
      let mut fil_out = fil
      if lam > 1.0e-7 {
        out.push(tp_line(ll.x1, ll.y1, t1.x, t1.y))
      } else {
        fil_out = tp_arc(c_c.x, c_c.y, r, @math.atan2(p0.y - c_c.y, p0.x - c_c.x), fsw)
      }
      out.push(fil_out)
      let rest = sw_a - sa * delta
      if rest.abs() * ra > 1.0e-7 {
        out.push(tp_arc(cc.cx, cc.cy, cc.r, beta, rest))
      }
      return Some(out)
    }
  }
  None
}

///|
fn joint_turn(pp : TPrim, qq : TPrim) -> Double {
  let u = tp_dir_end(pp)
  let v = tp_dir_start(qq)
  @math.atan2(cross2(u.x, u.y, v.x, v.y), u.x * v.x + u.y * v.y).abs()
}

///|
fn splice_tp(arr : Array[TPrim], start : Int, del : Int, repl : Array[TPrim]) -> Array[TPrim] {
  let out : Array[TPrim] = []
  for i in 0..<arr.length() {
    if i == start {
      for p in repl {
        out.push(p)
      }
    }
    if i >= start && i < start + del {
      continue
    }
    out.push(arr[i])
  }
  if start >= arr.length() {
    for p in repl {
      out.push(p)
    }
  }
  out
}

///|
fn needs_round(out : Array[TPrim], fixed : Array[FixedPt], k : Int) -> Bool {
  if k < 0 || k + 1 >= out.length() {
    return false
  }
  let j = tp_end(out[k])
  match near_fixed(fixed, j, 0.02) {
    Some(f) => if f.kind != 2 {
      return false
    }
    None => ()
  }
  joint_turn(out[k], out[k + 1]) >= kink_rad
}

///|
fn round_corners(env : RunEnv, prims : Array[TPrim], fixed : Array[FixedPt]) -> Array[TPrim] {
  let mut out = prims
  let mut k = 0
  while k + 1 < out.length() {
    if !needs_round(out, fixed, k) {
      k += 1
      continue
    }
    let pp = out[k]
    let qq = out[k + 1]
    let j = tp_end(pp)
    let f = near_fixed(fixed, j, 0.02)
    let anchor : Option[Shape] = match f {
      Some(ff) => if ff.kind == 2 {
        ff.anchor
      } else {
        None
      }
      None => None
    }
    match f {
      Some(ff) => if ff.kind == 2 {
        match ff.anchor {
          None => {
            k += 1
            continue
          }
          Some(_) => ()
        }
      }
      None => ()
    }
    let next_round = needs_round(out, fixed, k + 1)
    let res : Option[Array[TPrim]] = if pp.kind == 0 && qq.kind == 0 {
      fillet_ll(
        env,
        pp,
        qq,
        tp_len(pp),
        tp_len(qq) * (if next_round { 0.5 } else { 1.0 }),
        anchor,
      )
    } else if pp.kind == 0 && qq.kind == 1 {
      fillet_la(
        env,
        pp,
        qq,
        tp_len(pp),
        qq.sw.abs() * (if next_round { 0.5 } else { 1.0 }),
        anchor,
      )
    } else if pp.kind == 1 && qq.kind == 0 {
      let r = fillet_la(
        env,
        tp_reverse(qq),
        tp_reverse(pp),
        tp_len(qq) * (if next_round { 0.5 } else { 1.0 }),
        pp.sw.abs(),
        anchor,
      )
      match r {
        None => None
        Some(arr) => {
          let rev : Array[TPrim] = []
          for i in 0..<arr.length() {
            rev.push(tp_reverse(arr[arr.length() - 1 - i]))
          }
          Some(rev)
        }
      }
    } else {
      None
    }
    match res {
      None => {
        k += 1
        continue
      }
      Some(rr) => {
        out = splice_tp(out, k, 2, rr)
        k = k + rr.length() - 1
      }
    }
  }
  out
}

///|
/// 整段拉紧 + 圆角（TS tightenChain；返回 (prims, tautChanged)）
fn tighten_chain(
  env : RunEnv,
  cur : Array[TPrim],
  fixed : Array[FixedPt],
  do_taut_opt : Bool,
  candidate : Bool,
) -> Option[(Array[TPrim], Bool)] {
  if cur.length() == 0 {
    return None
  }
  let a = tp_start(cur[0])
  let b = tp_end(cur[cur.length() - 1])
  let do_taut = do_taut_opt && hypot2(a.x - b.x, a.y - b.y) > 1.0e-3
  let (subs, joints) = split_at_fixed(cur, fixed)
  let joint_fixed : Array[FixedPt] = [fixed_end(a.x, a.y), fixed_end(b.x, b.y)]
  for j in joints {
    joint_fixed.push(j)
  }
  let new_subs = subs
  let resolved = FixedArray::make(subs.length(), false)
  let mut taut_changed = false
  if do_taut {
    let region = chain_bbox(cur)
    let mut override_map : @hashmap.HashMap[Int, Double]? = None
    for _ in 0..<2 {
      let topo = build_topo(env, cur, region, override_map)
      let bad : Array[Int] = []
      let mut pending = false
      for k in 0..<subs.length() {
        if resolved[k] {
          continue
        }
        let sub = subs[k]
        match taut_sub(env, topo, sub) {
          None => ()
          Some(cand) => {
            if !candidate && chain_length(cand) > chain_length(sub) + 1.0e-6 {
              continue
            }
            let bad_groups = validate_prims(
              env.world,
              env.net,
              env.layer,
              env.width,
              env.self_group,
              env.slack,
              cand,
              false,
            )
            if bad_groups.length() == 0 {
              new_subs[k] = merge_chain(cand)
              taut_changed = true
              resolved[k] = true
            } else {
              for g in bad_groups {
                bad.push(g)
              }
              pending = true
            }
          }
        }
      }
      if !pending {
        break
      }
      let ov : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
      match override_map {
        Some(m) => match m.get(0) {
          Some(_) => ()
          None => ()
        }
        None => ()
      }
      // 复制上一轮覆盖表
      match override_map {
        Some(m) => for k in m.keys() {
          match m.get(k) {
            Some(v) => ov.set(k, v)
            None => ()
          }
        }
        None => ()
      }
      for g in bad {
        ov.set(g, min_margin)
      }
      override_map = Some(ov)
    }
  }
  let chain0 : Array[TPrim] = []
  for s in new_subs {
    for p in s {
      chain0.push(p)
    }
  }
  let chain = merge_chain(chain0)
  let rounded = merge_chain(round_corners(env, chain, joint_fixed))
  if rounded.length() == 0 {
    return None
  }
  Some((rounded, taut_changed))
}

///|
fn chain_bbox(prims : Array[TPrim]) -> BBox {
  if prims.length() == 0 {
    return { x0: 0.0, y0: 0.0, x1: 0.0, y1: 0.0 }
  }
  let b = tp_bbox(prims[0])
  let mut x0 = b.x0
  let mut y0 = b.y0
  let mut x1 = b.x1
  let mut y1 = b.y1
  for i in 1..<prims.length() {
    let q = tp_bbox(prims[i])
    x0 = x0.min(q.x0)
    y0 = y0.min(q.y0)
    x1 = x1.max(q.x1)
    y1 = y1.max(q.y1)
  }
  { x0, y0, x1, y1 }
}

///|
fn tighten_candidate(
  env : RunEnv,
  cand : Array[TPrim],
  fixed : Array[FixedPt],
) -> Option[Array[TPrim]] {
  let t = tighten_chain(env, cand, fixed, true, true)
  let best = match t {
    Some((prims, _)) => prims
    None => cand
  }
  let bad = validate_prims(
    env.world,
    env.net,
    env.layer,
    env.width,
    env.self_group,
    env.slack,
    best,
    false,
  )
  if bad.length() == 0 {
    return Some(best)
  }
  let bad_cand = validate_prims(
    env.world,
    env.net,
    env.layer,
    env.width,
    env.self_group,
    env.slack,
    cand,
    false,
  )
  match t {
    Some(_) => if bad_cand.length() == 0 {
      Some(cand)
    } else {
      None
    }
    None => None
  }
}
