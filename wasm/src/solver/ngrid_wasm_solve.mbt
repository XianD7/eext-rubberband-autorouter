///|
/// 全局协商网格求解主体（`ngrid_wasm.mbt` 的续篇）
/// 包含：上下文构造、静态图/固定网光栅化、单网多源 A* 树生长、协商迭代、
/// 贪心剔除、精确拉紧 pullTaut（与 TS negotiated-grid.ts 逐条对应）。

///|
priv struct NgObj {
  kind : Int
  net : Int
  layer : Int
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
  x : Double
  y : Double
  pad : Int
  st_idx : Int
  mut dead : Bool
}

///|
fn ng_cmp_int(a : Int, b : Int) -> Int {
  if a < b {
    -1
  } else if a > b {
    1
  } else {
    0
  }
}

///|
fn ng_own1(cur : Int, k : Int) -> Int {
  if cur == 0 {
    k
  } else if cur == k {
    k
  } else {
    -1
  }
}

///|
fn ng_bsearch(a : Array[Int], v : Int) -> Bool {
  let mut lo = 0
  let mut hi = a.length() - 1
  while lo <= hi {
    let m = (lo + hi) / 2
    let x = a[m]
    if x == v {
      return true
    }
    if x < v {
      lo = m + 1
    } else {
      hi = m - 1
    }
  }
  false
}

///|
/// 构造求解上下文（工作区数组一次分配；实际数值都由后续方法填充）
fn ng_make_ctx(
  par : NgParsed,
  l : Int,
  w : Int,
  h : Int,
  n : Int,
  ln : Int,
  x0 : Double,
  y0 : Double,
  cell : Double,
  slack : Double,
) -> NgCtx {
  let net_count = par.nets.length()
  let fixed_count = par.fixed.length()
  let pad_count = par.pads.length()
  let turn_tab = FixedArray::make(64, 0.0)
  let mut a = 0
  while a < 8 {
    let mut b = 0
    while b < 8 {
      let c = (ng_dx[a] * ng_dx[b] + ng_dy[a] * ng_dy[b]).to_double() /
        (hypot2(ng_dx[a].to_double(), ng_dy[a].to_double()) *
        hypot2(ng_dx[b].to_double(), ng_dy[b].to_double()))
      let v = if c > 0.99 {
        0.0
      } else if c > 0.6 {
        0.15 * cell
      } else if c > -0.1 {
        0.4 * cell
      } else if c > -0.9 {
        1.0 * cell
      } else {
        2.0 * cell
      }
      turn_tab[a * 8 + b] = v
      b += 1
    }
    a += 1
  }
  let step = FixedArray::make(8, cell)
  step[4] = cell * ng_sqrt2
  step[5] = cell * ng_sqrt2
  step[6] = cell * ng_sqrt2
  step[7] = cell * ng_sqrt2
  let f_stamps : Array[NgStamp?] = []
  let f_sorted : Array[NgStamp?] = []
  let mut fi = 0
  while fi < fixed_count {
    f_stamps.push(None)
    f_sorted.push(None)
    fi += 1
  }
  let routes : Array[NgRoute?] = []
  let pad_node_cache : Array[Array[Int]?] = []
  let mut ri = 0
  while ri < net_count {
    routes.push(None)
    ri += 1
  }
  let mut pi = 0
  while pi < pad_count {
    pad_node_cache.push(None)
    pi += 1
  }
  {
    par,
    l,
    w,
    h,
    n,
    ln,
    x0,
    y0,
    cell,
    slack,
    total_expand: 0,
    fix_pen: par.fixed_penalty,
    pf: 0.5,
    last_fail: ng_last_fail_unreachable,
    s_trk: FixedArray::make(ln, 0),
    s_via: FixedArray::make(n, 0),
    mark_t: FixedArray::make(ln, 0),
    mark_v: FixedArray::make(n, 0),
    m_epoch: 0,
    f_trk: FixedArray::make(ln, 0),
    f_via: FixedArray::make(n, 0),
    f_own_t: FixedArray::make(ln, 0),
    f_own_v: FixedArray::make(n, 0),
    f_stamps,
    f_sorted,
    f_active: FixedArray::make(fixed_count, false),
    fixed_of_net: FixedArray::make(net_count, -1),
    o_trk: FixedArray::make(ln, 0),
    o_via: FixedArray::make(n, 0),
    h_trk: FixedArray::make(ln, 0.0),
    h_via: FixedArray::make(n, 0.0),
    routes,
    pad_node_cache,
    g_arr: FixedArray::make(ln, 0.0),
    par_arr: FixedArray::make(ln, -1),
    dir_of: FixedArray::make(ln, -1),
    seen: FixedArray::make(ln, 0),
    closed: FixedArray::make(ln, 0),
    goal: FixedArray::make(ln, 0),
    s_epoch: 0,
    heap: ng_heap_new(),
    turn_tab,
    step,
    tree_mark: FixedArray::make(ln, 0),
    path_mark: FixedArray::make(ln, 0),
    t_epoch: 0,
    mark_own_t: FixedArray::make(ln, 0),
    mark_own_v: FixedArray::make(n, 0),
    o_epoch: 0,
    conf_cnt: FixedArray::make(net_count, 0),
    conf_flag: FixedArray::make(net_count, false),
    cross_fixed: FixedArray::make(fixed_count, false),
    part: [],
    part_set: FixedArray::make(net_count, false),
    escalated: FixedArray::make(net_count, false),
    escalated_count: 0,
    escalated_order: [],
    restored: FixedArray::make(net_count, false),
    dead: FixedArray::make(net_count, false),
    dropped: FixedArray::make(net_count, false),
  }
}

///|
/// TS 静态图构建：焊盘铜皮/钻孔 + 静态障碍光栅化 + 板框连通域封死
fn NgCtx::build_static_graph(self : NgCtx) -> Unit {
  let rules = self.par.rules
  let pads = self.par.pads
  let mut pi = 0
  while pi < pads.length() {
    let pd = pads[pi]
    pi += 1
    let own = pd.net_id + 1
    let t_t = rules.trk_pad + self.slack
    let t_v = rules.via_pad + self.slack
    let t_vs = rules.via_pad_same + self.slack
    let h_t = if pd.hole_d > 0.0 {
      pd.hole_d / 2.0 + rules.trk_hole_extra + self.slack
    } else {
      -1.0
    }
    let h_v = if pd.hole_d > 0.0 {
      pd.hole_d / 2.0 + rules.via_hole_extra + self.slack
    } else {
      -1.0
    }
    let reach = pd.extent + t_t.max(t_v).max(t_vs).max(h_t).max(h_v) + self.cell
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
        if d < t_t {
          let mut l = 1
          while l <= self.l {
            if ng_pad_has_layer(pd, l) {
              self.merge_trk((l - 1) * self.n + i, own)
            }
            l += 1
          }
        }
        if d < t_v {
          self.merge_via(i, own)
        }
        if !self.par.via_in_pad && d < t_vs {
          self.merge_via(i, -1)
        }
        if h_t > 0.0 {
          let dc = hypot2(x - pd.x, y - pd.y)
          if dc < h_t {
            let mut l2 = 0
            while l2 < self.l {
              self.merge_trk(l2 * self.n + i, own)
              l2 += 1
            }
          }
          if dc < h_v {
            self.merge_via(i, own)
          }
        }
        ix += 1
      }
      iy += 1
    }
  }
  let statics = self.par.statics
  let mut boards_count = 0
  let mut bi = 0
  while bi < statics.length() {
    if statics[bi].board {
      boards_count += 1
    }
    bi += 1
  }
  let board_mask = if boards_count > 0 {
    FixedArray::make(self.n, false)
  } else {
    FixedArray::make(0, false)
  }
  let mut oi = 0
  while oi < statics.length() {
    let o = statics[oi]
    oi += 1
    let own = if o.net_id >= 0 {
      o.net_id + 1
    } else {
      -1
    }
    let t_t = o.r + rules.static_trk_extra + self.slack
    let t_v = o.r + rules.static_via_extra + self.slack
    let m = t_t.max(t_v)
    let ax = if o.is_capsule {
      o.x1.min(o.x2)
    } else {
      o.x
    }
    let bx = if o.is_capsule {
      o.x1.max(o.x2)
    } else {
      o.x
    }
    let ay = if o.is_capsule {
      o.y1.min(o.y2)
    } else {
      o.y
    }
    let by = if o.is_capsule {
      o.y1.max(o.y2)
    } else {
      o.y
    }
    let ix0 = ng_max_i(0, ((ax - m - self.x0) / self.cell).ceil().to_int())
    let ix1 = ng_min_i(self.w - 1, ((bx + m - self.x0) / self.cell).floor().to_int())
    let iy0 = ng_max_i(0, ((ay - m - self.y0) / self.cell).ceil().to_int())
    let iy1 = ng_min_i(self.h - 1, ((by + m - self.y0) / self.cell).floor().to_int())
    let mut iy = iy0
    while iy <= iy1 {
      let y = self.y0 + iy.to_double() * self.cell
      let row = iy * self.w
      let mut ix = ix0
      while ix <= ix1 {
        let i = row + ix
        let x = self.x0 + ix.to_double() * self.cell
        let d = if o.is_capsule {
          ng_seg_dist(x, y, o.x1, o.y1, o.x2, o.y2)
        } else {
          hypot2(x - o.x, y - o.y)
        }
        if d < t_t {
          if !o.has_layer {
            let mut l = 0
            while l < self.l {
              self.merge_trk(l * self.n + i, own)
              l += 1
            }
          } else if o.layer >= 1 && o.layer <= self.l {
            self.merge_trk((o.layer - 1) * self.n + i, own)
          }
          if o.board && boards_count > 0 {
            board_mask[i] = true
          }
        }
        if d < t_v {
          self.merge_via(i, own)
        }
        ix += 1
      }
      iy += 1
    }
  }
  if boards_count > 0 {
    let reach_mask = FixedArray::make(self.n, false)
    let q = FixedArray::make(self.n, 0)
    let mut qh = 0
    let mut qt = 0
    let mut pi2 = 0
    while pi2 < pads.length() {
      let pd = pads[pi2]
      pi2 += 1
      let i = self.node_at(pd.x, pd.y)
      if i >= 0 && !reach_mask[i] && !board_mask[i] {
        reach_mask[i] = true
        q[qt] = i
        qt += 1
      }
    }
    while qh < qt {
      let i = q[qh]
      qh += 1
      let ix = i % self.w
      let iy = (i - ix) / self.w
      if ix > 0 && !reach_mask[i - 1] && !board_mask[i - 1] {
        reach_mask[i - 1] = true
        q[qt] = i - 1
        qt += 1
      }
      if ix < self.w - 1 && !reach_mask[i + 1] && !board_mask[i + 1] {
        reach_mask[i + 1] = true
        q[qt] = i + 1
        qt += 1
      }
      if iy > 0 && !reach_mask[i - self.w] && !board_mask[i - self.w] {
        reach_mask[i - self.w] = true
        q[qt] = i - self.w
        qt += 1
      }
      if iy < self.h - 1 && !reach_mask[i + self.w] && !board_mask[i + self.w] {
        reach_mask[i + self.w] = true
        q[qt] = i + self.w
        qt += 1
      }
    }
    let mut i = 0
    while i < self.n {
      if reach_mask[i] || board_mask[i] {
        i += 1
        continue
      }
      self.s_via[i] = -1
      let mut l = 0
      while l < self.l {
        self.s_trk[l * self.n + i] = -1
        l += 1
      }
      i += 1
    }
  }
}

///|
/// TS 固定网处理：可升级固定网记入 fStamps/fTrk/fOwn，其余并入静态图
fn NgCtx::build_fixed(self : NgCtx) -> Unit {
  let fixed = self.par.fixed
  let mut f = 0
  while f < fixed.length() {
    let fx = fixed[f]
    let st = self.compute_stamp(fx.segs, fx.vias)
    if !fx.escalatable {
      let own = fx.net_id + 1
      let mut ti = 0
      while ti < st.trk.length() {
        self.merge_trk(st.trk[ti], own)
        ti += 1
      }
      let mut vi = 0
      while vi < st.via.length() {
        self.merge_via(st.via[vi], own)
        vi += 1
      }
      f += 1
      continue
    }
    self.f_stamps[f] = Some(st)
    let st_trk : Array[Int] = []
    let mut ti2 = 0
    while ti2 < st.trk.length() {
      st_trk.push(st.trk[ti2])
      ti2 += 1
    }
    st_trk.sort_by(ng_cmp_int)
    let st_via : Array[Int] = []
    let mut vi2 = 0
    while vi2 < st.via.length() {
      st_via.push(st.via[vi2])
      vi2 += 1
    }
    st_via.sort_by(ng_cmp_int)
    self.f_sorted[f] = Some({ trk: st_trk, via: st_via })
    self.f_active[f] = true
    let mut ti3 = 0
    while ti3 < st.trk.length() {
      let k = st.trk[ti3]
      ti3 += 1
      self.f_trk[k] += 1
      self.f_own_t[k] = ng_own1(self.f_own_t[k], f + 1)
    }
    let mut vi3 = 0
    while vi3 < st.via.length() {
      let k = st.via[vi3]
      vi3 += 1
      self.f_via[k] += 1
      self.f_own_v[k] = ng_own1(self.f_own_v[k], f + 1)
    }
    f += 1
  }
  let mut f2 = 0
  while f2 < fixed.length() {
    match self.f_stamps[f2] {
      Some(_) => self.fixed_of_net[fixed[f2].net_id] = f2
      None => ()
    }
    f2 += 1
  }
}

///|
/// 固定网从占据中移除（升级时）；与 TS removeFixed 同语义（不重算重叠节点的 -1 归属）
fn NgCtx::remove_fixed(self : NgCtx, f : Int) -> Unit {
  match self.f_stamps[f] {
    None => ()
    Some(st) => {
      if !self.f_active[f] {
        return
      }
      self.f_active[f] = false
      let mut i = 0
      while i < st.trk.length() {
        let k = st.trk[i]
        i += 1
        self.f_trk[k] -= 1
        if self.f_own_t[k] == f + 1 {
          self.f_own_t[k] = 0
        }
      }
      let mut j = 0
      while j < st.via.length() {
        let k = st.via[j]
        j += 1
        self.f_via[k] -= 1
        if self.f_own_v[k] == f + 1 {
          self.f_own_v[k] = 0
        }
      }
    }
  }
}

///|
/// 升级失败的网退回固定网：原铜皮重新计入固定占据（TS restoreFixed）
fn NgCtx::restore_fixed(self : NgCtx, f : Int) -> Unit {
  match self.f_stamps[f] {
    None => ()
    Some(st) => {
      if self.f_active[f] {
        return
      }
      self.f_active[f] = true
      let mut i = 0
      while i < st.trk.length() {
        let k = st.trk[i]
        i += 1
        self.f_trk[k] += 1
        self.f_own_t[k] = ng_own1(self.f_own_t[k], f + 1)
      }
      let mut j = 0
      while j < st.via.length() {
        let k = st.via[j]
        j += 1
        self.f_via[k] += 1
        self.f_own_v[k] = ng_own1(self.f_own_v[k], f + 1)
      }
    }
  }
}

///|
/// TS fixedOwners：节点 k 上的活跃固定网（唯一集合追加到 owners）
fn NgCtx::add_fixed_owners(self : NgCtx, k : Int, is_via : Bool, owners : Array[Int]) -> Unit {
  let o = if is_via {
    self.f_own_v[k]
  } else {
    self.f_own_t[k]
  }
  if o > 0 {
    let f = o - 1
    if self.f_active[f] {
      let mut found = false
      let mut i = 0
      while i < owners.length() {
        if owners[i] == f {
          found = true
          break
        }
        i += 1
      }
      if !found {
        owners.push(f)
      }
    }
    return
  }
  let fixed = self.par.fixed
  let mut f = 0
  while f < fixed.length() {
    if self.f_active[f] {
      match self.f_sorted[f] {
        Some(s) => {
          let arr = if is_via {
            s.via
          } else {
            s.trk
          }
          if ng_bsearch(arr, k) {
            let mut found = false
            let mut i = 0
            while i < owners.length() {
              if owners[i] == f {
                found = true
                break
              }
              i += 1
            }
            if !found {
              owners.push(f)
            }
          }
        }
        None => ()
      }
    }
    f += 1
  }
}

///|
/// TS evaluate：统计冲突网（confCnt/confFlag）与穿越的固定网（crossFixed）
fn NgCtx::evaluate(self : NgCtx, part : Array[Int], bump_hist : Bool) -> Int {
  let net_count = self.routes.length()
  let mut ri = 0
  while ri < net_count {
    self.conf_cnt[ri] = 0
    self.conf_flag[ri] = false
    ri += 1
  }
  let fixed_count = self.par.fixed.length()
  let mut fi = 0
  while fi < fixed_count {
    self.cross_fixed[fi] = false
    fi += 1
  }
  let mut conf_count = 0
  let mut pi = 0
  while pi < part.length() {
    let id = part[pi]
    pi += 1
    let r = match self.routes[id] {
      Some(r) => r
      None => continue
    }
    self.o_epoch += 1
    let e = self.o_epoch
    let mut si = 0
    while si < r.stamp.trk.length() {
      self.mark_own_t[r.stamp.trk[si]] = e
      si += 1
    }
    si = 0
    while si < r.stamp.via.length() {
      self.mark_own_v[r.stamp.via[si]] = e
      si += 1
    }
    let mut cnt = 0
    let owners : Array[Int] = []
    let mut k = 0
    while k < r.trk_nodes.length() {
      let node = r.trk_nodes[k]
      k += 1
      let others = self.o_trk[node] -
        (if self.mark_own_t[node] == e { 1 } else { 0 })
      if others > 0 {
        cnt += 1
        if bump_hist {
          self.h_trk[node] = ng_f32_round(self.h_trk[node] + 0.5)
        }
      }
      if self.f_trk[node] > 0 {
        self.add_fixed_owners(node, false, owners)
      }
    }
    let mut vi = 0
    while vi < r.via_cols.length() {
      let col = r.via_cols[vi]
      vi += 1
      let others = self.o_via[col] -
        (if self.mark_own_v[col] == e { 1 } else { 0 })
      if others > 0 {
        cnt += 1
        if bump_hist {
          self.h_via[col] = ng_f32_round(self.h_via[col] + 0.5)
        }
      }
      if self.f_via[col] > 0 {
        self.add_fixed_owners(col, true, owners)
      }
    }
    if owners.length() > 0 {
      cnt += owners.length()
    }
    if cnt > 0 {
      self.conf_cnt[id] = cnt
      self.conf_flag[id] = true
      conf_count += 1
    }
    if owners.length() > 0 {
      let mut oi = 0
      while oi < owners.length() {
        self.cross_fixed[owners[oi]] = true
        oi += 1
      }
    }
  }
  conf_count
}

///|
/// TS retire：连续 3 次求解失败且无旧路由 → 判死（升级网退回固定网）
fn NgCtx::retire(self : NgCtx, id : Int) -> Unit {
  self.dead[id] = true
  match self.routes[id] {
    Some(r) => self.apply_stamp(r.stamp, -1)
    None => ()
  }
  self.routes[id] = None
  if self.escalated[id] {
    self.escalated[id] = false
    self.escalated_count -= 1
    self.restored[id] = true
    let f = self.fixed_of_net[id]
    self.restore_fixed(f)
  }
}

///|
/// TS dropOne：未收敛贪心剔除（升级网退回固定网，原铜皮重新占位）
fn NgCtx::drop_one(self : NgCtx, victim : Int) -> Unit {
  match self.routes[victim] {
    Some(r) => self.apply_stamp(r.stamp, -1)
    None => ()
  }
  self.routes[victim] = None
  self.dropped[victim] = true
  if self.escalated[victim] {
    self.escalated[victim] = false
    self.escalated_count -= 1
    self.restored[victim] = true
    let f = self.fixed_of_net[victim]
    self.restore_fixed(f)
  }
}

///|
/// pullTaut 的 onReject：非升级网判失败；升级网退回固定网并返回 fixed 下标
fn NgCtx::on_reject(self : NgCtx, id : Int, failed : Array[Int]) -> Int {
  if !self.escalated[id] {
    failed.push(id)
    return -1
  }
  self.escalated[id] = false
  self.escalated_count -= 1
  self.restored[id] = true
  let f = self.fixed_of_net[id]
  self.restore_fixed(f)
  f
}

///|
/// TS routeNet：Prim 顺序 + 多源 A* 逐焊盘长树 → 路径节点图 → 折线链 + 占据戳
fn NgCtx::route_net(self : NgCtx, nid : Int) -> NgRoute? {
  let own = nid + 1
  let pads_arr = self.par.nets[nid].pads
  if pads_arr.length() < 2 {
    return Some({
      chains: [],
      vias: [],
      trk_nodes: [],
      via_cols: [],
      stamp: { trk: [], via: [] },
    })
  }
  let mut pi = 0
  while pi < pads_arr.length() {
    let p = pads_arr[pi]
    pi += 1
    if self.pad_nodes(p).length() == 0 {
      return None
    }
  }
  self.t_epoch += 1
  let te = self.t_epoch
  let tree : Array[Int] = []
  let pad_of : @hashmap.HashMap[Int, Int] = @hashmap.HashMap::new()
  let tree_pts : Array[Pt] = []
  let paths : Array[Array[Int]] = []
  let joins : Array[NgJoin] = []
  let own_vias : Array[Int] = []
  let connected : Array[Int] = []
  let in_connected = fn(p : Int) -> Bool {
    let mut found = false
    let mut k = 0
    while k < connected.length() {
      if connected[k] == p {
        found = true
        break
      }
      k += 1
    }
    found
  }
  let add_pad = fn(p : Int) -> Unit {
    connected.push(p)
    tree_pts.push({ x: self.par.pads[p].x, y: self.par.pads[p].y })
    let kn = self.pad_nodes(p)
    let mut ki = 0
    while ki < kn.length() {
      let k = kn[ki]
      ki += 1
      match pad_of.get(k) {
        Some(_) => ()
        None => pad_of.set(k, p)
      }
      if self.tree_mark[k] != te {
        self.tree_mark[k] = te
        tree.push(k)
      }
    }
  }
  add_pad(pads_arr[0])
  while connected.length() < pads_arr.length() {
    let mut t = -1
    let mut best = 1.0 / 0.0
    let mut pi2 = 0
    while pi2 < pads_arr.length() {
      let p = pads_arr[pi2]
      pi2 += 1
      if in_connected(p) {
        continue
      }
      let pd = self.par.pads[p]
      let mut d = 1.0 / 0.0
      let mut qi = 0
      while qi < tree_pts.length() {
        let q = tree_pts[qi]
        qi += 1
        let dd = hypot2(q.x - pd.x, q.y - pd.y)
        if dd < d {
          d = dd
        }
      }
      if d < best {
        best = d
        t = p
      }
    }
    let tnodes = self.pad_nodes(t)
    let mut hit = -1
    let mut hi = 0
    while hi < tnodes.length() {
      let k = tnodes[hi]
      hi += 1
      if self.tree_mark[k] == te {
        hit = k
        break
      }
    }
    if hit >= 0 {
      if self.path_mark[hit] != te {
        match pad_of.get(hit) {
          Some(pp) => joins.push({ pad: pp, node: hit })
          None => ()
        }
      }
      joins.push({ pad: t, node: hit })
      add_pad(t)
      continue
    }
    let pd = self.par.pads[t]
    if self.total_expand.to_double() > self.par.max_total_expand {
      self.last_fail = ng_last_fail_budget
      return None
    }
    let mut path_opt : Array[Int]? = None
    let extra : Array[Int] = []
    let mut attempt = 0
    while attempt < 3 {
      let vias_arg = if extra.length() > 0 {
        let all : Array[Int] = []
        let mut vi = 0
        while vi < own_vias.length() {
          all.push(own_vias[vi])
          vi += 1
        }
        let mut ei = 0
        while ei < extra.length() {
          all.push(extra[ei])
          ei += 1
        }
        all
      } else {
        own_vias
      }
      let res = self.search(own, tree, tnodes, pd.x, pd.y, pd.extent, vias_arg)
      match res {
        None => {
          path_opt = None
          break
        }
        Some(p) => {
          path_opt = Some(p)
          let cols : Array[Int] = []
          let mut k = 1
          while k < p.length() {
            if p[k - 1] % self.n == p[k] % self.n {
              cols.push(p[k] % self.n)
            }
            k += 1
          }
          let too_close = fn(a : Int, b : Int) -> Bool {
            if a == b {
              false
            } else {
              hypot2(self.gx(a) - self.gx(b), self.gy(a) - self.gy(b)) <
              self.par.rules.via_via_same
            }
          }
          let mut bad = false
          let mut ai = 0
          while ai < cols.length() && !bad {
            let mut bi = ai + 1
            while bi < cols.length() && !bad {
              if too_close(cols[ai], cols[bi]) {
                bad = true
              }
              bi += 1
            }
            if !bad {
              let mut oi = 0
              while oi < own_vias.length() && !bad {
                if too_close(cols[ai], own_vias[oi]) {
                  bad = true
                }
                oi += 1
              }
            }
            ai += 1
          }
          if !bad {
            break
          }
          let mut ci = 0
          while ci < cols.length() {
            extra.push(cols[ci])
            ci += 1
          }
          path_opt = None
          self.last_fail = ng_last_fail_unreachable
        }
      }
      attempt += 1
    }
    match path_opt {
      None => return None
      Some(path) => {
        let s = path[0]
        if self.path_mark[s] != te {
          match pad_of.get(s) {
            Some(pp) => joins.push({ pad: pp, node: s })
            None => ()
          }
        }
        joins.push({ pad: t, node: path[path.length() - 1] })
        paths.push(path)
        let mut k = 0
        while k < path.length() {
          let v = path[k]
          if k > 0 && path[k - 1] % self.n == v % self.n {
            own_vias.push(v % self.n)
          }
          self.path_mark[v] = te
          if self.tree_mark[v] != te {
            self.tree_mark[v] = te
            tree.push(v)
          }
          if k % 8 == 0 {
            tree_pts.push({ x: self.gx(v % self.n), y: self.gy(v % self.n) })
          }
          k += 1
        }
        add_pad(t)
      }
    }
  }
  let uj : Array[NgJoin] = []
  let mut ji = 0
  while ji < joins.length() {
    let j = joins[ji]
    ji += 1
    let mut seen = false
    let mut ui = 0
    while ui < uj.length() {
      let u = uj[ui]
      if u.pad == j.pad && u.node == j.node {
        seen = true
        break
      }
      ui += 1
    }
    if !seen {
      uj.push(j)
    }
  }
  let geo = self.build_geometry(paths, uj)
  let segs : Array[NgSeg] = []
  let mut ci = 0
  while ci < geo.chains.length() {
    let ch = geo.chains[ci]
    ci += 1
    let mut k = 1
    while k < ch.pts.length() {
      let a = ch.pts[k - 1]
      let b = ch.pts[k]
      segs.push({ layer: ch.layer, x1: a.x, y1: a.y, x2: b.x, y2: b.y })
      k += 1
    }
  }
  let stamp = self.compute_stamp(segs, geo.vias)
  Some({
    chains: geo.chains,
    vias: geo.vias,
    trk_nodes: geo.trk_nodes,
    via_cols: geo.via_cols,
    stamp,
  })
}

///|
/// TS pullTaut：收敛后按真实几何精确复核 + 逐网 string-pulling（网格楼梯 → 任意角折线）
fn NgCtx::pull_taut(
  self : NgCtx,
  ids0 : Array[Int],
  failed : Array[Int],
) -> Array[Array[NgChain]?] {
  let rules = self.par.rules
  let net_count = self.routes.length()
  let out_map : Array[Array[NgChain]?] = []
  let mut oi = 0
  while oi < net_count {
    out_map.push(None)
    oi += 1
  }
  let mut ids : Array[Int] = []
  let mut ii = 0
  while ii < ids0.length() {
    ids.push(ids0[ii])
    ii += 1
  }
  let objs : Array[NgObj] = []
  let buckets : @hashmap.HashMap[Int, Array[Int]] = @hashmap.HashMap::new()
  let bc = 48.0
  let bw = (self.w.to_double() * self.cell / bc).ceil().to_int() + 2
  let reach_max = rules.trk_trk.max(rules.trk_via).max(rules.trk_pad) + 2.0
  let bucket_add = fn(k : Int, oid : Int) -> Unit {
    match buckets.get(k) {
      Some(b) => b.push(oid)
      None => {
        let b : Array[Int] = [oid]
        buckets.set(k, b)
      }
    }
  }
  let insert = fn(o : NgObj, ax : Double, ay : Double, bx : Double, by : Double) -> Int {
    let id = objs.length()
    objs.push(o)
    let i0 = ((ax - self.x0 - reach_max) / bc).floor().to_int()
    let i1 = ((bx - self.x0 + reach_max) / bc).floor().to_int()
    let j0 = ((ay - self.y0 - reach_max) / bc).floor().to_int()
    let j1 = ((by - self.y0 + reach_max) / bc).floor().to_int()
    let mut j = j0
    while j <= j1 {
      let mut i = i0
      while i <= i1 {
        bucket_add(j * bw + i, id)
        i += 1
      }
      j += 1
    }
    id
  }
  let add_seg = fn(
    net : Int,
    layer : Int,
    x1 : Double,
    y1 : Double,
    x2 : Double,
    y2 : Double,
  ) -> Int {
    insert(
      {
        kind: 0,
        net,
        layer,
        x1,
        y1,
        x2,
        y2,
        x: 0.0,
        y: 0.0,
        pad: -1,
        st_idx: -1,
        dead: false,
      },
      x1.min(x2),
      y1.min(y2),
      x1.max(x2),
      y1.max(y2),
    )
  }
  let add_fixed = fn(f : Int) -> Unit {
    let fx = self.par.fixed[f]
    let nid = fx.net_id
    let mut si = 0
    while si < fx.segs.length() {
      let sg = fx.segs[si]
      si += 1
      add_seg(nid, sg.layer, sg.x1, sg.y1, sg.x2, sg.y2) |> ignore
    }
    let mut vi = 0
    while vi < fx.vias.length() {
      let v = fx.vias[vi]
      vi += 1
      insert(
        {
          kind: 1,
          net: nid,
          layer: 0,
          x1: 0.0,
          y1: 0.0,
          x2: 0.0,
          y2: 0.0,
          x: v.x,
          y: v.y,
          pad: -1,
          st_idx: -1,
          dead: false,
        },
        v.x,
        v.y,
        v.x,
        v.y,
      )
      |> ignore
    }
  }
  let fixed_count = self.par.fixed.length()
  let mut fi = 0
  while fi < fixed_count {
    let has_stamp = match self.f_stamps[fi] {
      Some(_) => true
      None => false
    }
    if !(has_stamp && !self.f_active[fi]) {
      add_fixed(fi)
    }
    fi += 1
  }
  let pads = self.par.pads
  let mut pi = 0
  while pi < pads.length() {
    let pd = pads[pi]
    let ext = pd.extent +
      0.0.max(pd.hole_d / 2.0 + rules.trk_hole_extra - pd.extent)
    insert(
      {
        kind: 2,
        net: pd.net_id,
        layer: 0,
        x1: 0.0,
        y1: 0.0,
        x2: 0.0,
        y2: 0.0,
        x: 0.0,
        y: 0.0,
        pad: pi,
        st_idx: -1,
        dead: false,
      },
      pd.x - ext,
      pd.y - ext,
      pd.x + ext,
      pd.y + ext,
    )
    |> ignore
    pi += 1
  }
  let statics = self.par.statics
  let mut si = 0
  while si < statics.length() {
    let o = statics[si]
    let ax = if o.is_capsule {
      o.x1.min(o.x2)
    } else {
      o.x
    }
    let bx = if o.is_capsule {
      o.x1.max(o.x2)
    } else {
      o.x
    }
    let ay = if o.is_capsule {
      o.y1.min(o.y2)
    } else {
      o.y
    }
    let by = if o.is_capsule {
      o.y1.max(o.y2)
    } else {
      o.y
    }
    insert(
      {
        kind: 3,
        net: o.net_id,
        layer: 0,
        x1: 0.0,
        y1: 0.0,
        x2: 0.0,
        y2: 0.0,
        x: 0.0,
        y: 0.0,
        pad: -1,
        st_idx: si,
        dead: false,
      },
      ax - o.r,
      ay - o.r,
      bx + o.r,
      by + o.r,
    )
    |> ignore
    si += 1
  }
  let seg_ids : Array[Array[Int]?] = []
  let mut rinit = 0
  while rinit < net_count {
    seg_ids.push(None)
    rinit += 1
  }
  let via_ids : Array[(Int, Int)] = []
  let mut ri = 0
  while ri < ids.length() {
    let id = ids[ri]
    ri += 1
    let r = match self.routes[id] {
      Some(r) => r
      None => continue
    }
    let list : Array[Int] = []
    let mut ci = 0
    while ci < r.chains.length() {
      let ch = r.chains[ci]
      ci += 1
      let mut k = 1
      while k < ch.pts.length() {
        let a = ch.pts[k - 1]
        let b = ch.pts[k]
        list.push(add_seg(id, ch.layer, a.x, a.y, b.x, b.y))
        k += 1
      }
    }
    let mut vi = 0
    while vi < r.vias.length() {
      let v = r.vias[vi]
      vi += 1
      let oid = insert(
        {
          kind: 1,
          net: id,
          layer: 0,
          x1: 0.0,
          y1: 0.0,
          x2: 0.0,
          y2: 0.0,
          x: v.x,
          y: v.y,
          pad: -1,
          st_idx: -1,
          dead: false,
        },
        v.x,
        v.y,
        v.x,
        v.y,
      )
      via_ids.push((id, oid))
    }
    seg_ids[id] = Some(list)
  }
  let clear = fn(
    net : Int,
    layer : Int,
    ax : Double,
    ay : Double,
    bx : Double,
    by : Double,
    eps : Double,
  ) -> Bool {
    let i0 = ((ax.min(bx) - self.x0) / bc).floor().to_int()
    let i1 = ((ax.max(bx) - self.x0) / bc).floor().to_int()
    let j0 = ((ay.min(by) - self.y0) / bc).floor().to_int()
    let j1 = ((ay.max(by) - self.y0) / bc).floor().to_int()
    let mut j = j0
    while j <= j1 {
      let mut i = i0
      while i <= i1 {
        match buckets.get(j * bw + i) {
          Some(b) => {
            let mut bi = 0
            while bi < b.length() {
              let oid = b[bi]
              bi += 1
              let o = objs[oid]
              if o.dead || o.net == net {
                continue
              }
              if o.kind == 0 {
                if o.layer != layer {
                  continue
                }
                if ng_seg_seg_dist(ax, ay, bx, by, o.x1, o.y1, o.x2, o.y2) <
                  rules.trk_trk + eps {
                  return false
                }
              } else if o.kind == 1 {
                if ng_seg_dist(o.x, o.y, ax, ay, bx, by) < rules.trk_via + eps {
                  return false
                }
              } else if o.kind == 2 {
                let pd = pads[o.pad]
                if ng_pad_has_layer(pd, layer) &&
                  ng_pad_seg_min(pd, ax, ay, bx, by, rules.trk_pad) <
                  rules.trk_pad + eps {
                  return false
                }
                if pd.hole_d > 0.0 &&
                  ng_seg_dist(pd.x, pd.y, ax, ay, bx, by) <
                  pd.hole_d / 2.0 + rules.trk_hole_extra + eps {
                  return false
                }
              } else {
                let st = statics[o.st_idx]
                if st.has_layer && st.layer != layer {
                  continue
                }
                let d = if st.is_capsule {
                  ng_seg_seg_dist(ax, ay, bx, by, st.x1, st.y1, st.x2, st.y2)
                } else {
                  ng_seg_dist(st.x, st.y, ax, ay, bx, by)
                }
                if d < st.r + rules.static_trk_extra + eps {
                  return false
                }
              }
            }
          }
          None => ()
        }
        i += 1
      }
      j += 1
    }
    true
  }
  let via_clear = fn(net : Int, x : Double, y : Double) -> Bool {
    let qv = rules.via_via.max(rules.trk_via).max(rules.via_pad).max(rules.via_pad_same) +
      2.0
    let i0 = ((x - qv - self.x0) / bc).floor().to_int()
    let i1 = ((x + qv - self.x0) / bc).floor().to_int()
    let j0 = ((y - qv - self.y0) / bc).floor().to_int()
    let j1 = ((y + qv - self.y0) / bc).floor().to_int()
    let mut j = j0
    while j <= j1 {
      let mut i = i0
      while i <= i1 {
        match buckets.get(j * bw + i) {
          Some(b) => {
            let mut bi = 0
            while bi < b.length() {
              let oid = b[bi]
              bi += 1
              let o = objs[oid]
              if o.dead {
                continue
              }
              if o.kind == 2 {
                let pd = pads[o.pad]
                let d = ng_pad_dist(pd, x, y)
                if o.net == net {
                  if !self.par.via_in_pad && d < rules.via_pad_same {
                    return false
                  }
                  continue
                }
                if d < rules.via_pad {
                  return false
                }
                if pd.hole_d > 0.0 &&
                  hypot2(pd.x - x, pd.y - y) <
                  pd.hole_d / 2.0 + rules.via_hole_extra {
                  return false
                }
                continue
              }
              if o.net == net {
                continue
              }
              if o.kind == 0 {
                if ng_seg_dist(x, y, o.x1, o.y1, o.x2, o.y2) < rules.trk_via {
                  return false
                }
              } else if o.kind == 1 {
                if hypot2(o.x - x, o.y - y) < rules.via_via {
                  return false
                }
              } else {
                let st = statics[o.st_idx]
                let d = if st.is_capsule {
                  ng_seg_dist(x, y, st.x1, st.y1, st.x2, st.y2)
                } else {
                  hypot2(st.x - x, st.y - y)
                }
                if d < st.r + rules.static_via_extra {
                  return false
                }
              }
            }
          }
          None => ()
        }
        i += 1
      }
      j += 1
    }
    true
  }
  let mut changed = true
  while changed {
    changed = false
    let mut idx = 0
    while idx < ids.length() {
      let id = ids[idx]
      let r = match self.routes[id] {
        Some(r) => r
        None => {
          idx += 1
          continue
        }
      }
      let mut ok = true
      let mut ci = 0
      while ci < r.chains.length() && ok {
        let ch = r.chains[ci]
        ci += 1
        let mut k = 1
        while k < ch.pts.length() && ok {
          let a = ch.pts[k - 1]
          let b = ch.pts[k]
          ok = clear(id, ch.layer, a.x, a.y, b.x, b.y, 0.0)
          k += 1
        }
      }
      if ok {
        let mut vi = 0
        while vi < r.vias.length() && ok {
          let v = r.vias[vi]
          vi += 1
          ok = via_clear(id, v.x, v.y)
        }
      }
      if ok {
        idx += 1
        continue
      }
      match seg_ids[id] {
        Some(list) => {
          let mut li = 0
          while li < list.length() {
            objs[list[li]].dead = true
            li += 1
          }
        }
        None => ()
      }
      let mut vi2 = 0
      while vi2 < via_ids.length() {
        let pair = via_ids[vi2]
        vi2 += 1
        if pair.0 == id {
          objs[pair.1].dead = true
        }
      }
      let f = self.on_reject(id, failed)
      if f >= 0 {
        add_fixed(f)
      }
      let nids : Array[Int] = []
      let mut xi = 0
      while xi < ids.length() {
        if ids[xi] != id {
          nids.push(ids[xi])
        }
        xi += 1
      }
      ids = nids
      changed = true
      break
    }
  }
  let mut ai = 0
  while ai < ids.length() {
    let id = ids[ai]
    ai += 1
    let r = match self.routes[id] {
      Some(r) => r
      None => continue
    }
    let chains : Array[NgChain] = []
    match seg_ids[id] {
      Some(list) => {
        let mut li = 0
        while li < list.length() {
          objs[list[li]].dead = true
          li += 1
        }
      }
      None => ()
    }
    let fresh : Array[Int] = []
    let mut ci = 0
    while ci < r.chains.length() {
      let ch = r.chains[ci]
      ci += 1
      let pts = ch.pts
      let np : Array[Pt] = []
      np.push(pts[0])
      let mut i = 0
      while i < pts.length() - 1 {
        let mut j = pts.length() - 1
        while j > i + 1 &&
          !clear(
            id,
            ch.layer,
            pts[i].x,
            pts[i].y,
            pts[j].x,
            pts[j].y,
            ng_eps_pull,
          ) {
          j -= 1
        }
        np.push(pts[j])
        i = j
      }
      chains.push({ layer: ch.layer, pts: np })
      let mut k = 1
      while k < np.length() {
        let a = np[k - 1]
        let b = np[k]
        fresh.push(add_seg(id, ch.layer, a.x, a.y, b.x, b.y))
        k += 1
      }
    }
    seg_ids[id] = Some(fresh)
    out_map[id] = Some(chains)
  }
  out_map
}

///|
/// 核心入口：negotiatedGridRoute 的移植（WASM 侧无日志/无取消回调，确定性上限）
fn ng_solve(par : NgParsed) -> NgResult {
  let fail_ids = fn(reason : Int, w : Int, h : Int, cell : Double) -> NgResult {
    let failed : Array[Int] = []
    let mut i = 0
    while i < par.participants.length() {
      failed.push(par.participants[i].net_id)
      i += 1
    }
    {
      ok: false,
      reason,
      iterations: 0,
      converged: false,
      expansions: 0,
      cell,
      w,
      h,
      routed: [],
      failed,
      escalated: [],
    }
  }
  let mut cell = par.cell
  let l = ng_max_i(1, ng_min_i(2, par.layer_count))
  let rules = par.rules
  let mut slack = rules.slack
  let mut minx = 1.0 / 0.0
  let mut miny = 1.0 / 0.0
  let mut maxx = 0.0 - 1.0 / 0.0
  let mut maxy = 0.0 - 1.0 / 0.0
  let grow = fn(x : Double, y : Double) -> Unit {
    if x < minx {
      minx = x
    }
    if x > maxx {
      maxx = x
    }
    if y < miny {
      miny = y
    }
    if y > maxy {
      maxy = y
    }
  }
  let mut boards_count = 0
  let mut si = 0
  while si < par.statics.length() {
    if par.statics[si].board {
      boards_count += 1
    }
    si += 1
  }
  if boards_count > 0 {
    si = 0
    while si < par.statics.length() {
      let o = par.statics[si]
      si += 1
      if o.board {
        grow(o.x, o.y)
        if o.is_capsule {
          grow(o.x1, o.y1)
          grow(o.x2, o.y2)
        }
      }
    }
  } else {
    si = 0
    while si < par.statics.length() {
      let o = par.statics[si]
      si += 1
      grow(o.x - o.r, o.y - o.r)
      grow(o.x + o.r, o.y + o.r)
    }
  }
  let mut pi = 0
  while pi < par.pads.length() {
    let p = par.pads[pi]
    pi += 1
    grow(p.x - p.extent - 60.0, p.y - p.extent - 60.0)
    grow(p.x + p.extent + 60.0, p.y + p.extent + 60.0)
  }
  if boards_count > 0 {
    let mut bx0 = 1.0 / 0.0
    let mut by0 = 1.0 / 0.0
    let mut bx1 = 0.0 - 1.0 / 0.0
    let mut by1 = 0.0 - 1.0 / 0.0
    si = 0
    while si < par.statics.length() {
      let o = par.statics[si]
      si += 1
      if o.board {
        bx0 = bx0.min(o.x).min(o.x1).min(o.x2)
        bx1 = bx1.max(o.x).max(o.x1).max(o.x2)
        by0 = by0.min(o.y).min(o.y1).min(o.y2)
        by1 = by1.max(o.y).max(o.y1).max(o.y2)
      }
    }
    minx = minx.max(bx0)
    miny = miny.max(by0)
    maxx = maxx.min(bx1)
    maxy = maxy.min(by1)
  }
  if !(maxx > minx && maxy > miny) {
    return fail_ids(1, 0, 0, cell)
  }
  let max_nodes_d = par.max_nodes.to_double()
  let max_cell = par.max_cell
  while (((maxx - minx) / cell).floor() + 2.0) *
    (((maxy - miny) / cell).floor() + 2.0) > max_nodes_d && cell < max_cell {
    cell += 0.5
  }
  let x0 = (minx / cell).floor() * cell
  let y0 = (miny / cell).floor() * cell
  let wd = ((maxx - x0) / cell).floor() + 1.0
  let hd = ((maxy - y0) / cell).floor() + 1.0
  if wd * hd > max_nodes_d {
    return fail_ids(2, wd.to_int(), hd.to_int(), cell)
  }
  let w = wd.to_int()
  let h = hd.to_int()
  let n = w * h
  if n.to_double() > max_nodes_d {
    return fail_ids(2, w, h, cell)
  }
  let ln = l * n
  let d_min = rules.trk_pad.min(rules.trk_trk).min(rules.trk_via).min(rules.trk_hole_extra)
  let half = cell * ng_sqrt2 / 2.0
  let sag = if d_min > half {
    d_min - (d_min * d_min - half * half).sqrt()
  } else {
    half
  }
  if sag + 0.01 > slack {
    slack = sag + 0.01
  }
  let ctx = ng_make_ctx(par, l, w, h, n, ln, x0, y0, cell, slack)
  ctx.build_static_graph()
  ctx.build_fixed()
  let net_count = par.nets.length()
  let fixed_count = par.fixed.length()
  // 参与者集合（顺序与去重同 TS partSet/part）
  let mut pti = 0
  while pti < par.participants.length() {
    let p = par.participants[pti]
    pti += 1
    if !p.in_nets {
      continue
    }
    if par.nets[p.net_id].pads.length() < 2 {
      continue
    }
    if !ctx.part_set[p.net_id] {
      ctx.part_set[p.net_id] = true
      ctx.part.push(p.net_id)
    }
  }
  let mut to_route : Array[Int] = []
  let mut pj = 0
  while pj < ctx.part.length() {
    to_route.push(ctx.part[pj])
    pj += 1
  }
  let mut it = 0
  let mut converged = false
  let mut best_conf = 1.0 / 0.0
  let mut best_routes : Array[NgRoute?]? = None
  let mut stagnant = 0
  let fail_count = FixedArray::make(net_count, 0)
  let mut budget_out = false
  while it < par.max_iter {
    if ctx.total_expand.to_double() > par.max_total_expand {
      budget_out = true
      break
    }
    let mut ti = 0
    while ti < to_route.length() {
      let id = to_route[ti]
      if ctx.total_expand.to_double() > par.max_total_expand {
        budget_out = true
        break
      }
      let old = ctx.routes[id]
      match old {
        Some(r) => ctx.apply_stamp(r.stamp, -1)
        None => ()
      }
      ctx.routes[id] = None
      let r_opt = ctx.route_net(id)
      match r_opt {
        None => {
          match old {
            Some(r) => {
              ctx.routes[id] = Some(r)
              ctx.apply_stamp(r.stamp, 1)
            }
            None => ()
          }
          if ctx.last_fail == ng_last_fail_budget {
            budget_out = true
            break
          }
          let cnt = fail_count[id] + 1
          fail_count[id] = cnt
          let has_old = match old {
            Some(_) => true
            None => false
          }
          if cnt >= 3 && !has_old {
            ctx.retire(id)
          }
        }
        Some(r) => {
          fail_count[id] = 0
          ctx.routes[id] = Some(r)
          ctx.apply_stamp(r.stamp, 1)
        }
      }
      ti += 1
    }
    if budget_out {
      break
    }
    let conf_count = ctx.evaluate(ctx.part, true)
    // 升级被穿越的固定网（crossFixed 下标递增即 TS 的 sort((a,b)=>a-b)）
    let newly : Array[Int] = []
    let mut blocked = false
    let mut fi = 0
    while fi < fixed_count {
      if !ctx.cross_fixed[fi] {
        fi += 1
        continue
      }
      let nid = par.fixed[fi].net_id
      if ctx.restored[nid] || ctx.escalated_count >= par.max_escalate {
        blocked = true
        fi += 1
        continue
      }
      ctx.remove_fixed(fi)
      if !ctx.escalated[nid] {
        ctx.escalated[nid] = true
        ctx.escalated_count += 1
        ctx.escalated_order.push(nid)
      }
      if !ctx.part_set[nid] {
        ctx.part_set[nid] = true
        ctx.part.push(nid)
        newly.push(nid)
      }
      fi += 1
    }
    if blocked {
      ctx.fix_pen = ctx.fix_pen * 1.5
    }
    let unrouted : Array[Int] = []
    let mut upi = 0
    while upi < ctx.part.length() {
      let id = ctx.part[upi]
      upi += 1
      let is_none = match ctx.routes[id] {
        None => true
        Some(_) => false
      }
      if is_none && !ctx.dead[id] {
        unrouted.push(id)
      }
    }
    if conf_count == 0 && newly.length() == 0 && unrouted.length() == 0 {
      converged = true
      it += 1
      break
    }
    if newly.length() > 0 {
      best_conf = 1.0 / 0.0
      best_routes = None
      stagnant = 0
    } else if (conf_count + unrouted.length()).to_double() < best_conf {
      best_conf = (conf_count + unrouted.length()).to_double()
      let cp : Array[NgRoute?] = []
      let mut ci = 0
      while ci < ctx.routes.length() {
        cp.push(ctx.routes[ci])
        ci += 1
      }
      best_routes = Some(cp)
      stagnant = 0
    } else {
      stagnant += 1
    }
    ctx.pf = (ctx.pf * 1.4).min(1000.0)
    let mut full = false
    if stagnant >= 2 {
      full = true
      stagnant = 0
    }
    let next_flag = FixedArray::make(net_count, false)
    let mut ni = 0
    while ni < newly.length() {
      next_flag[newly[ni]] = true
      ni += 1
    }
    ni = 0
    while ni < unrouted.length() {
      next_flag[unrouted[ni]] = true
      ni += 1
    }
    ni = 0
    while ni < ctx.part.length() {
      let id = ctx.part[ni]
      ni += 1
      if ctx.conf_flag[id] {
        next_flag[id] = true
      }
    }
    let ntr : Array[Int] = []
    let mut pj2 = 0
    while pj2 < ctx.part.length() {
      let id = ctx.part[pj2]
      pj2 += 1
      if (full || next_flag[id]) && !ctx.dead[id] {
        ntr.push(id)
      }
    }
    to_route = ntr
    it += 1
  }
  if !converged {
    match best_routes {
      Some(br) => {
        let mut ri = 0
        while ri < ctx.part.length() {
          let id = ctx.part[ri]
          ri += 1
          match ctx.routes[id] {
            Some(r) => ctx.apply_stamp(r.stamp, -1)
            None => ()
          }
        }
        let mut ri2 = 0
        while ri2 < ctx.part.length() {
          let id = ctx.part[ri2]
          ri2 += 1
          let r_opt : NgRoute? = if ctx.dead[id] {
            None
          } else {
            br[id]
          }
          ctx.routes[id] = r_opt
          match r_opt {
            Some(r) => ctx.apply_stamp(r.stamp, 1)
            None => ()
          }
        }
      }
      None => ()
    }
  }
  // 未收敛：贪心剔除冲突网
  let mut di = 0
  while di < net_count {
    if ctx.dead[di] {
      ctx.dropped[di] = true
    }
    di += 1
  }
  if !converged {
    let mut pi2 = 0
    while pi2 < ctx.part.length() {
      let id = ctx.part[pi2]
      pi2 += 1
      let is_none = match ctx.routes[id] {
        None => true
        Some(_) => false
      }
      if is_none && !ctx.dropped[id] {
        ctx.drop_one(id)
      }
    }
    let mut gd = 0
    let limit = ctx.part.length() + 1
    while gd < limit {
      let conf = ctx.evaluate(ctx.part, false)
      if conf == 0 {
        break
      }
      let mut victim = -1
      let mut vk0 = 2
      let mut vk1 = 0
      let mut pj3 = 0
      while pj3 < ctx.part.length() {
        let id = ctx.part[pj3]
        pj3 += 1
        let c = ctx.conf_cnt[id]
        if c == 0 {
          continue
        }
        let k0 = if ctx.escalated[id] {
          1
        } else {
          0
        }
        let k1 = -c
        if victim < 0 || k0 < vk0 || (k0 == vk0 && k1 < vk1) {
          victim = id
          vk0 = k0
          vk1 = k1
        }
      }
      ctx.drop_one(victim)
      gd += 1
    }
  }
  let failed : Array[Int] = []
  let mut final_ids : Array[Int] = []
  let mut pfi = 0
  while pfi < ctx.part.length() {
    let id = ctx.part[pfi]
    pfi += 1
    if ctx.restored[id] {
      continue
    }
    let is_some = match ctx.routes[id] {
      Some(_) => true
      None => false
    }
    if !is_some || ctx.dropped[id] {
      failed.push(id)
      continue
    }
    final_ids.push(id)
  }
  let pt = ctx.pull_taut(final_ids, failed)
  let filtered : Array[Int] = []
  let mut fi2 = 0
  while fi2 < final_ids.length() {
    let id = final_ids[fi2]
    fi2 += 1
    match pt[id] {
      Some(_) => filtered.push(id)
      None => ()
    }
  }
  final_ids = filtered
  let routed : Array[NgRouted] = []
  let mut fi3 = 0
  while fi3 < final_ids.length() {
    let id = final_ids[fi3]
    fi3 += 1
    let r = match ctx.routes[id] {
      Some(r) => r
      None => continue
    }
    match pt[id] {
      Some(chains) => routed.push({ net_id: id, chains, vias: r.vias })
      None => ()
    }
  }
  let escalated_out : Array[Int] = []
  let mut ei = 0
  while ei < ctx.escalated_order.length() {
    let id = ctx.escalated_order[ei]
    ei += 1
    if ctx.escalated[id] {
      escalated_out.push(id)
    }
  }
  {
    ok: true,
    reason: 0,
    iterations: it,
    converged,
    expansions: ctx.total_expand,
    cell,
    w,
    h,
    routed,
    failed,
    escalated: escalated_out,
  }
}
