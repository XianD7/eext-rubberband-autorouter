///|
/// 拉紧精确世界 + 精确校验（TS `TightenWorld` / `validatePrims` 的 MoonBit 移植）
///
/// 条目字段编码：group/net/layer 全部用整数（宿主负责把字符串映射成稳定 id），
/// layer = -1 表示全层；net = -1 表示无网络；kind：0 track、1 pad、2 via、3 hole、4 static。
priv struct WItem {
  alive : Bool
  shape : Shape
  bbox : BBox
  group : Int
  net : Int
  layer : Int
  kind : Int
  r0 : Double
}

///|
priv struct World {
  items : Array[WItem]
  mut max_r0 : Double
  cells : @hashmap.HashMap[Int, Array[Int]]
  big : Array[Int]
  mark : Array[Int]
  mut stamp : Int
  group_items : @hashmap.HashMap[Int, Array[Int]]
}

///|
fn world_new() -> World {
  {
    items: [],
    max_r0: 0.0,
    cells: @hashmap.HashMap::new(),
    big: [],
    mark: [],
    stamp: 1,
    group_items: @hashmap.HashMap::new(),
  }
}

///|
fn world_key(ix : Int, iy : Int) -> Int {
  ix * 1000003 + iy
}

///|
fn world_range(b : BBox) -> (Int, Int, Int, Int) {
  let c = 40.0
  let ix0 = (b.x0 / c).floor().to_int()
  let iy0 = (b.y0 / c).floor().to_int()
  let ix1 = (b.x1 / c).floor().to_int()
  let iy1 = (b.y1 / c).floor().to_int()
  (ix0, iy0, ix1, iy1)
}

///|
fn world_add(
  w : World,
  shape : Shape,
  group : Int,
  net : Int,
  layer : Int,
  kind : Int,
  r0 : Double,
) -> Int {
  let bbox = shape_bbox(shape)
  let id = w.items.length()
  w.items.push({
    alive: true,
    shape,
    bbox,
    group,
    net,
    layer,
    kind,
    r0,
  })
  w.mark.push(0)
  if r0 > w.max_r0 {
    w.max_r0 = r0
  }
  let (ix0, iy0, ix1, iy1) = world_range(bbox)
  if (ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 4000 {
    w.big.push(id)
  } else {
    for ix in ix0..=ix1 {
      for iy in iy0..=iy1 {
        let k = world_key(ix, iy)
        match w.cells.get(k) {
          Some(arr) => arr.push(id)
          None => w.cells.set(k, [id])
        }
      }
    }
  }
  match w.group_items.get(group) {
    Some(g) => g.push(id)
    None => w.group_items.set(group, [id])
  }
  id
}

///|
fn world_remove(w : World, id : Int) -> Unit {
  if id < 0 || id >= w.items.length() {
    return
  }
  let it = w.items[id]
  if !it.alive {
    return
  }
  w.items[id] = {
    alive: false,
    shape: it.shape,
    bbox: it.bbox,
    group: it.group,
    net: it.net,
    layer: it.layer,
    kind: it.kind,
    r0: it.r0,
  }
  let (ix0, iy0, ix1, iy1) = world_range(it.bbox)
  if (ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 4000 {
    for k in 0..<w.big.length() {
      if w.big[k] == id {
        for j in k..<(w.big.length() - 1) {
          w.big[j] = w.big[j + 1]
        }
        w.big.pop() |> ignore
        break
      }
    }
    return
  }
  for ix in ix0..=ix1 {
    for iy in iy0..=iy1 {
      match w.cells.get(world_key(ix, iy)) {
        Some(arr) => {
          for j in 0..<arr.length() {
            if arr[j] == id {
              for q in j..<(arr.length() - 1) {
                arr[q] = arr[q + 1]
              }
              arr.pop() |> ignore
              break
            }
          }
        }
        None => ()
      }
    }
  }
}

///|
fn world_remove_group(w : World, group : Int) -> Unit {
  match w.group_items.get(group) {
    Some(ids) => {
      for id in ids {
        world_remove(w, id)
      }
    }
    None => ()
  }
}

///|
fn world_group_items(w : World, group : Int) -> Array[WItem] {
  let out : Array[WItem] = []
  match w.group_items.get(group) {
    Some(ids) => {
      for id in ids {
        let it = w.items[id]
        if it.alive {
          out.push(it)
        }
      }
    }
    None => ()
  }
  out
}

///|
fn world_query(w : World, b : BBox) -> Array[Int] {
  let out : Array[Int] = []
  w.stamp += 1
  let st = w.stamp
  let visit = fn(id : Int) {
    if id < 0 || id >= w.items.length() {
      return
    }
    if w.mark[id] == st {
      return
    }
    w.mark[id] = st
    let it = w.items[id]
    if !it.alive {
      return
    }
    if it.bbox.x0 > b.x1 || it.bbox.x1 < b.x0 || it.bbox.y0 > b.y1 || it.bbox.y1 < b.y0 {
      return
    }
    out.push(id)
  }
  let (ix0, iy0, ix1, iy1) = world_range(b)
  if (ix1 - ix0 + 1) * (iy1 - iy0 + 1) > 20000 {
    for id in 0..<w.items.length() {
      visit(id)
    }
    return out
  }
  for ix in ix0..=ix1 {
    for iy in iy0..=iy1 {
      match w.cells.get(world_key(ix, iy)) {
        Some(arr) => {
          for id in arr {
            visit(id)
          }
        }
        None => ()
      }
    }
  }
  for id in w.big {
    visit(id)
  }
  out
}

///|
fn slack_of_prims_vs_items(prims : Array[TPrim], width : Double, items : Array[WItem]) -> Double {
  let mut best = 1.0 / 0.0
  for p in prims {
    let pb = tp_bbox(p)
    for it in items {
      let rr = it.r0 + width / 2.0
      let lb = bbox_gap(pb, it.bbox) - rr
      if lb >= best || lb > 2.0 {
        continue
      }
      let cap = rr + best.min(2.0)
      let m = prim_shape_min(p, it.shape, cap) - rr
      if m < best {
        best = m
      }
    }
  }
  if best.is_inf() || best.is_nan() {
    1.0e9
  } else {
    best
  }
}

///|
fn slack_by_group(
  w : World,
  prims : Array[TPrim],
  width : Double,
  net : Int,
  layer : Int,
  self_group : Int,
  cap : Double,
) -> @hashmap.HashMap[Int, Double] {
  let out : @hashmap.HashMap[Int, Double] = @hashmap.HashMap::new()
  let grow = width / 2.0 + w.max_r0 + cap + 0.5
  for p in prims {
    let pb = tp_bbox(p)
    let hits = world_query(w, bbox_grow(pb, grow))
    for id in hits {
      let it = w.items[id]
      if !world_relevant(it, net, layer, self_group) {
        continue
      }
      let rr = it.r0 + width / 2.0
      let lb = bbox_gap(pb, it.bbox) - rr
      let prev = match out.get(it.group) {
        Some(v) => v
        None => 1.0 / 0.0
      }
      let lim = prev.min(cap)
      if lb >= lim {
        match out.get(it.group) {
          Some(_) => ()
          None => out.set(it.group, lb.max(cap))
        }
        continue
      }
      let m = prim_shape_min(p, it.shape, rr + lim) - rr
      if m < prev {
        out.set(it.group, m)
      }
    }
  }
  out
}

///|
fn world_relevant(it : WItem, net : Int, layer : Int, self_group : Int) -> Bool {
  if it.net >= 0 && it.net == net {
    return false
  }
  if it.group == self_group {
    return false
  }
  if it.layer >= 0 && it.layer != layer {
    return false
  }
  true
}

///|
/// 原始余量查询：宿主可显式给 map；未命中且给了 orig 几何与快照时，
/// 按 TS origSlack 口径（原始几何对该组原始条目的最小余量）现算并缓存。
struct SlackTable {
  map : @hashmap.HashMap[Int, Double]
  cache : @hashmap.HashMap[Int, Double]
  orig : Array[TPrim]
  orig_width : Double
  snapshot : @hashmap.HashMap[Int, Array[WItem]]
}

///|
fn slack_table_explicit(map : @hashmap.HashMap[Int, Double]) -> SlackTable {
  {
    map,
    cache: @hashmap.HashMap::new(),
    orig: [],
    orig_width: 0.0,
    snapshot: @hashmap.HashMap::new(),
  }
}

///|
fn slack_table_with_orig(
  map : @hashmap.HashMap[Int, Double],
  orig : Array[TPrim],
  orig_width : Double,
  snapshot : @hashmap.HashMap[Int, Array[WItem]],
  cache : @hashmap.HashMap[Int, Double],
) -> SlackTable {
  { map, cache, orig, orig_width, snapshot }
}

///|
fn slack_lookup(t : SlackTable, group : Int) -> Double {
  match t.map.get(group) {
    Some(v) => v
    None => {
      match t.cache.get(group) {
        Some(v) => v
        None => {
          match t.snapshot.get(group) {
            Some(items) => {
              if t.orig.length() == 0 {
                1.0e9
              } else {
                let v = slack_of_prims_vs_items(t.orig, t.orig_width, items)
                t.cache.set(group, v)
                v
              }
            }
            None => 1.0e9
          }
        }
      }
    }
  }
}

///|
/// 校验 A（与 TS validatePrims 同口径）：返回失败条目组列表
fn validate_prims(
  w : World,
  net : Int,
  layer : Int,
  width : Double,
  self_group : Int,
  slack : SlackTable,
  prims : Array[TPrim],
  early : Bool,
) -> Array[Int] {
  let bad : Array[Int] = []
  let grow = width / 2.0 + w.max_r0 + min_margin + writer_err + 0.1
  for p in prims {
    let pb = tp_bbox(p)
    let hits = world_query(w, bbox_grow(pb, grow))
    for id in hits {
      if early && bad.length() > 0 {
        break
      }
      let it = w.items[id]
      if !world_relevant(it, net, layer, self_group) {
        continue
      }
      let mut dup = false
      for g in bad {
        if g == it.group {
          dup = true
          break
        }
      }
      if dup {
        continue
      }
      let rr = it.r0 + width / 2.0
      let extra = if it.kind == 0 { writer_err } else { 0.0 }
      let t0 = rr + min_margin + extra - check_tol
      if bbox_gap(pb, it.bbox) >= t0 + 0.01 {
        continue
      }
      let m = prim_shape_min(p, it.shape, t0) - trace_tau
      if m >= t0 {
        continue
      }
      let so = slack_lookup(slack, it.group)
      if so < 0.0 && m >= rr + so - check_tol {
        continue
      }
      bad.push(it.group)
    }
    if early && bad.length() > 0 {
      break
    }
  }
  bad
}
