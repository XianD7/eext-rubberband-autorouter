///|
/// 拉紧内核 ABI（与 rb_solve 共用 in_buf/out_buf，独立 magic/版本）
///
/// 编码（小端）：
///  - rb_tw_load 输入：magic u32, version u32, itemCount u32, pad u32；
///    每个条目 96 字节固定头：shapeType u32, group u32, net i32, layer i32,
///    kind u32, polyCount u32, R0 f64, a0..a7 f64×8；poly 再跟 polyCount 个 (x,y) f64。
///  - rb_tw_validate 输入：magic u32, version u32, net i32, layer i32, width f64,
///    selfGroup u32, early u32, slackCount u32, pad u32；slack 表每项 16 字节
///    （group u32, pad u32, slack f64）；随后 primCount u32，prim 每项 64 字节：
///    kind u32, pad u32, 5 个 f64（直线 x1,y1,x2,y2；圆弧 cx,cy,r,a0,sw）。
///  - rb_tw_validate 输出：magic u32, version u32, ok u32, badCount u32, badGroup u32...
let tw_magic : Int = 0x32545752

///|
let tw_version : Int = 1

///|
priv struct TwState {
  mut w : World
  mut snapshot : @hashmap.HashMap[Int, Array[WItem]]
  mut slack_caches : @hashmap.HashMap[Int, @hashmap.HashMap[Int, Double]]
}

let tw_state : TwState = {
  w: world_new(),
  snapshot: @hashmap.HashMap::new(),
  slack_caches: @hashmap.HashMap::new(),
}

///|
#export_name("rb_tw_abi_version")
pub fn rb_tw_abi_version() -> Int {
  tw_version
}

///|
fn tw_read_shape(base : Int, off : Int) -> (Shape, Int, Int) {
  let stype = load_u32(base + off)
  let poly_count = load_u32(base + off + 20)
  let mut next = off + 96
  let a0 = load_f64(base + off + 32)
  let a1 = load_f64(base + off + 40)
  let a2 = load_f64(base + off + 48)
  let a3 = load_f64(base + off + 56)
  let a4 = load_f64(base + off + 64)
  let a5 = load_f64(base + off + 72)
  let sh = if stype == 0 {
    Disc(a0, a1, a2)
  } else if stype == 1 {
    Seg(a0, a1, a2, a3, a4)
  } else if stype == 2 {
    Arc(a0, a1, a2, a3, a4, a5)
  } else if stype == 3 {
    Box(a0, a1, a2, a3, a4, a5)
  } else {
    let pts : Array[Pt] = []
    for k in 0..<poly_count {
      pts.push({ x: load_f64(base + next), y: load_f64(base + next + 8) })
      next += 16
    }
    Poly(pts)
  }
  (sh, next, poly_count)
}

///|
/// 加载世界（覆盖旧世界）
#export_name("rb_tw_load")
pub fn rb_tw_load() -> Int {
  let base = addr_of(in_buf)
  let magic = load_u32(base)
  let version = load_u32(base + 4)
  if magic != tw_magic || version != tw_version {
    return -1
  }
  let count = load_u32(base + 8)
  if count < 0 || count > 1000000 {
    return -1
  }
  let w = world_new()
  let mut off = 16
  for _ in 0..<count {
    if off + 96 > in_buf.length() {
      return -1
    }
    let (sh, next, _) = tw_read_shape(base, off)
    if next > in_buf.length() {
      return -1
    }
    let group = load_u32(base + off + 4)
    let net = load_u32(base + off + 8)
    let layer = load_u32(base + off + 12)
    let kind = load_u32(base + off + 16)
    let r0 = load_f64(base + off + 24)
    world_add(w, sh, group, net, layer, kind, r0) |> ignore
    off = next
  }
  let snap : @hashmap.HashMap[Int, Array[WItem]] = @hashmap.HashMap::new()
  for g in w.group_items.keys() {
    snap.set(g, world_group_items(w, g))
  }
  tw_state.w = w
  tw_state.snapshot = snap
  tw_state.slack_caches = @hashmap.HashMap::new()
  count
}

///|
fn tw_read_prim(base : Int, off : Int) -> TPrim {
  let kind = load_u32(base + off)
  if kind == 0 {
    tp_line(
      load_f64(base + off + 8),
      load_f64(base + off + 16),
      load_f64(base + off + 24),
      load_f64(base + off + 32),
    )
  } else {
    tp_arc(
      load_f64(base + off + 8),
      load_f64(base + off + 16),
      load_f64(base + off + 24),
      load_f64(base + off + 32),
      load_f64(base + off + 40),
    )
  }
}

///|
/// 精确校验（返回输出 blob 字节数；0 = 输入非法）
#export_name("rb_tw_validate")
pub fn rb_tw_validate() -> Int {
  let base = addr_of(in_buf)
  let magic = load_u32(base)
  let version = load_u32(base + 4)
  if magic != tw_magic || version != tw_version {
    return 0
  }
  let net = load_u32(base + 8)
  let layer = load_u32(base + 12)
  let width = load_f64(base + 16)
  let self_group = load_u32(base + 24)
  let early = load_u32(base + 28) != 0
  let slack_count = load_u32(base + 32)
  if slack_count < 0 || slack_count > 1000000 {
    return 0
  }
  let slack_map : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
  let mut off = 40
  for _ in 0..<slack_count {
    if off + 16 > in_buf.length() {
      return 0
    }
    let g = load_u32(base + off)
    let v = load_f64(base + off + 8)
    slack_map.set(g, v)
    off += 16
  }
  if off + 4 > in_buf.length() {
    return 0
  }
  let prim_count = load_u32(base + off)
  off += 4
  if prim_count < 0 || off + prim_count * 64 > in_buf.length() {
    return 0
  }
  let prims : Array[TPrim] = []
  for _ in 0..<prim_count {
    prims.push(tw_read_prim(base, off))
    off += 64
  }
  let bad = validate_prims(
    tw_state.w,
    net,
    layer,
    width,
    self_group,
    slack_table_explicit(slack_map),
    prims,
    early,
  )
  let obase = addr_of(out_buf)
  store_u32(obase, tw_magic)
  store_u32(obase + 4, tw_version)
  store_u32(obase + 8, if bad.length() == 0 { 1 } else { 0 })
  store_u32(obase + 12, bad.length())
  let mut ooff = 16
  for g in bad {
    if ooff + 4 > out_buf.length() {
      return 0
    }
    store_u32(obase + ooff, g)
    ooff += 4
  }
  ooff
}

///|
fn tw_write_prim(obase : Int, ooff : Int, p : TPrim) -> Unit {
  if p.kind == 0 {
    store_u32(obase + ooff, 0)
    store_u32(obase + ooff + 4, 0)
    store_f64(obase + ooff + 8, p.x1)
    store_f64(obase + ooff + 16, p.y1)
    store_f64(obase + ooff + 24, p.x2)
    store_f64(obase + ooff + 32, p.y2)
  } else {
    store_u32(obase + ooff, 1)
    store_u32(obase + ooff + 4, 0)
    store_f64(obase + ooff + 8, p.cx)
    store_f64(obase + ooff + 16, p.cy)
    store_f64(obase + ooff + 24, p.r)
    store_f64(obase + ooff + 32, p.a0)
    store_f64(obase + ooff + 40, p.sw)
  }
}

///|
/// 在已加载世界上对一条链执行 tightenChain（试运行 / 后续主链复用）
/// 输入：magic, version, net i32, layer i32, width f64, selfGroup u32,
///       doTaut u32, candidate u32, slackCount u32, fixedCount u32, primCount u32,
///       slack 表（16B×N）, fixed（24B + 可选 96B/多边形的 shape 块）, prim（64B×M）
/// 输出：magic, version, status u32, taut u32, primCount u32, pad u32, prim（64B×M）
#export_name("rb_tw_tighten_chain")
pub fn rb_tw_tighten_chain() -> Int {
  let base = addr_of(in_buf)
  if load_u32(base) != tw_magic || load_u32(base + 4) != tw_version {
    return 0
  }
  let net = load_u32(base + 8)
  let layer = load_u32(base + 12)
  let width = load_f64(base + 16)
  let self_group = load_u32(base + 24)
  let do_taut = load_u32(base + 28) != 0
  let candidate = load_u32(base + 32) != 0
  let slack_count = load_u32(base + 36)
  let fixed_count = load_u32(base + 40)
  let prim_count = load_u32(base + 44)
  if slack_count < 0 || fixed_count < 0 || prim_count < 0 {
    return 0
  }
  let mut off = 48
  if off + slack_count * 16 > in_buf.length() {
    return 0
  }
  let slack_map : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
  for _ in 0..<slack_count {
    slack_map.set(load_u32(base + off), load_f64(base + off + 8))
    off += 16
  }
  let fixed : Array[FixedPt] = []
  for _ in 0..<fixed_count {
    if off + 24 > in_buf.length() {
      return 0
    }
    let fx = load_f64(base + off)
    let fy = load_f64(base + off + 8)
    let kind = load_u32(base + off + 16)
    let has_anchor = load_u32(base + off + 20) != 0
    off += 24
    if has_anchor {
      if off + 96 > in_buf.length() {
        return 0
      }
      let (sh, next, _) = tw_read_shape(base, off)
      off = next
      fixed.push({ x: fx, y: fy, kind, anchor: Some(sh) })
    } else {
      fixed.push({ x: fx, y: fy, kind, anchor: None })
    }
  }
  if off + prim_count * 64 > in_buf.length() {
    return 0
  }
  let prims : Array[TPrim] = []
  for _ in 0..<prim_count {
    prims.push(tw_read_prim(base, off))
    off += 64
  }
  let orig : Array[TPrim] = []
  if off + 4 <= in_buf.length() {
    let orig_count = load_u32(base + off)
    off += 4
    if orig_count >= 0 && off + orig_count * 64 <= in_buf.length() {
      for _ in 0..<orig_count {
        orig.push(tw_read_prim(base, off))
        off += 64
      }
    }
  }
  let cache_key = if off + 4 <= in_buf.length() {
    load_u32(base + off)
  } else {
    -1
  }
  let cache : @hashmap.HashMap[Int, Double] = if cache_key >= 0 {
    match tw_state.slack_caches.get(cache_key) {
      Some(m) => m
      None => {
        let m : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
        tw_state.slack_caches.set(cache_key, m)
        m
      }
    }
  } else {
    @hashmap.HashMap::new()
  }
  let env : RunEnv = {
    world: tw_state.w,
    net,
    layer,
    width,
    self_group,
    slack: slack_table_with_orig(slack_map, orig, width, tw_state.snapshot, cache),
  }
  let res = tighten_chain(env, prims, fixed, do_taut, candidate)
  let obase = addr_of(out_buf)
  store_u32(obase, tw_magic)
  store_u32(obase + 4, tw_version)
  let mut ooff = 24
  match res {
    None => {
      store_u32(obase + 8, 0)
      store_u32(obase + 12, 0)
      store_u32(obase + 16, 0)
      store_u32(obase + 20, 0)
    }
    Some((out, taut)) => {
      if ooff + out.length() * 64 > out_buf.length() {
        return 0
      }
      store_u32(obase + 8, 1)
      store_u32(obase + 12, if taut { 1 } else { 0 })
      store_u32(obase + 16, out.length())
      store_u32(obase + 20, 0)
      for p in out {
        tw_write_prim(obase, ooff, p)
        ooff += 64
      }
    }
  }
  ooff
}

///|
/// 替换某一组在世界里的当前条目（采纳新几何时调用；不动 orig 快照）
/// 输入：magic, version, groupId u32, pad u32, itemCount u32, pad u32，
///       随后 itemCount 个条目（布局同 rb_tw_load）；返回新条目数或 -1
#export_name("rb_tw_group_replace")
pub fn rb_tw_group_replace() -> Int {
  let base = addr_of(in_buf)
  if load_u32(base) != tw_magic || load_u32(base + 4) != tw_version {
    return -1
  }
  let group = load_u32(base + 8)
  let count = load_u32(base + 16)
  if count < 0 || count > 1000000 {
    return -1
  }
  world_remove_group(tw_state.w, group)
  let mut off = 24
  for _ in 0..<count {
    if off + 96 > in_buf.length() {
      return -1
    }
    let (sh, next, _) = tw_read_shape(base, off)
    if next > in_buf.length() {
      return -1
    }
    let g = load_u32(base + off + 4)
    let net = load_u32(base + off + 8)
    let layer = load_u32(base + off + 12)
    let kind = load_u32(base + off + 16)
    let r0 = load_f64(base + off + 24)
    world_add(tw_state.w, sh, g, net, layer, kind, r0) |> ignore
    off = next
  }
  count
}

///|
/// 候选链 B + C + 校验（对应 TS tightenCandidate）；输入/输出布局同 rb_tw_tighten_chain
#export_name("rb_tw_tighten_candidate")
pub fn rb_tw_tighten_candidate() -> Int {
  let base = addr_of(in_buf)
  if load_u32(base) != tw_magic || load_u32(base + 4) != tw_version {
    return 0
  }
  let net = load_u32(base + 8)
  let layer = load_u32(base + 12)
  let width = load_f64(base + 16)
  let self_group = load_u32(base + 24)
  let slack_count = load_u32(base + 36)
  let fixed_count = load_u32(base + 40)
  let prim_count = load_u32(base + 44)
  if slack_count < 0 || fixed_count < 0 || prim_count < 0 {
    return 0
  }
  let mut off = 48
  if off + slack_count * 16 > in_buf.length() {
    return 0
  }
  let slack_map : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
  for _ in 0..<slack_count {
    slack_map.set(load_u32(base + off), load_f64(base + off + 8))
    off += 16
  }
  let fixed : Array[FixedPt] = []
  for _ in 0..<fixed_count {
    if off + 24 > in_buf.length() {
      return 0
    }
    let fx = load_f64(base + off)
    let fy = load_f64(base + off + 8)
    let kind = load_u32(base + off + 16)
    let has_anchor = load_u32(base + off + 20) != 0
    off += 24
    if has_anchor {
      if off + 96 > in_buf.length() {
        return 0
      }
      let (sh, next, _) = tw_read_shape(base, off)
      off = next
      fixed.push({ x: fx, y: fy, kind, anchor: Some(sh) })
    } else {
      fixed.push({ x: fx, y: fy, kind, anchor: None })
    }
  }
  if off + prim_count * 64 > in_buf.length() {
    return 0
  }
  let prims : Array[TPrim] = []
  for _ in 0..<prim_count {
    prims.push(tw_read_prim(base, off))
    off += 64
  }
  let orig : Array[TPrim] = []
  if off + 4 <= in_buf.length() {
    let orig_count = load_u32(base + off)
    off += 4
    if orig_count >= 0 && off + orig_count * 64 <= in_buf.length() {
      for _ in 0..<orig_count {
        orig.push(tw_read_prim(base, off))
        off += 64
      }
    }
  }
  let cache_key = if off + 4 <= in_buf.length() {
    load_u32(base + off)
  } else {
    -1
  }
  let cache : @hashmap.HashMap[Int, Double] = if cache_key >= 0 {
    match tw_state.slack_caches.get(cache_key) {
      Some(m) => m
      None => {
        let m : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
        tw_state.slack_caches.set(cache_key, m)
        m
      }
    }
  } else {
    @hashmap.HashMap::new()
  }
  let env : RunEnv = {
    world: tw_state.w,
    net,
    layer,
    width,
    self_group,
    slack: slack_table_with_orig(slack_map, orig, width, tw_state.snapshot, cache),
  }
  let obase = addr_of(out_buf)
  store_u32(obase, tw_magic)
  store_u32(obase + 4, tw_version)
  match tighten_candidate(env, prims, fixed) {
    None => {
      store_u32(obase + 8, 0)
      store_u32(obase + 12, 0)
      store_u32(obase + 16, 0)
      store_u32(obase + 20, 0)
      24
    }
    Some(out) => {
      if 24 + out.length() * 64 > out_buf.length() {
        return 0
      }
      store_u32(obase + 8, 1)
      store_u32(obase + 12, 0)
      store_u32(obase + 16, out.length())
      store_u32(obase + 20, 0)
      let mut ooff = 24
      for p in out {
        tw_write_prim(obase, ooff, p)
        ooff += 64
      }
      ooff
    }
  }
}
