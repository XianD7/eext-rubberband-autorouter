///|
/// 几何常量与数值工具（与 TS `visibility-router.ts` 逐位对应）
///
/// - 碰撞查询网格边长（TS: GRID_CELL = 100）
/// - 相切容差（TS: EPS_TOUCH = 0.02）
/// - 同链容差（TS: CHAIN_TOL = 0.05）
let grid_cell : Double = 100.0

///|
let eps_touch : Double = 0.02

///|
let chain_tol_const : Double = 0.05

///|
/// Math.hypot(a, b) 的两参数等价实现（TS 的 hypotFast：取 max 缩放 + sqrt）。
/// 与 V8 Math.hypot 逐位一致 → 与 TS 侧逐位一致。
fn hypot2(a : Double, b : Double) -> Double {
  let aa = a.abs()
  let bb = b.abs()
  let mut m = 0.0
  if !aa.is_nan() && aa > m {
    m = aa
  }
  if !bb.is_nan() && bb > m {
    m = bb
  }
  if m.is_pos_inf() {
    return m
  }
  if aa.is_nan() || bb.is_nan() {
    return 0.0 / 0.0
  }
  if m == 0.0 {
    return 0.0
  }
  let n1 = aa / m
  let n2 = bb / m
  (n1 * n1 + n2 * n2).sqrt() * m
}

///|
/// JS 的 `x || 1`（NaN / 0 → 1；用作方向向量的长度兜底）
fn len_or_one(x : Double) -> Double {
  if x == 0.0 || x.is_nan() {
    1.0
  } else {
    x
  }
}

///|
/// JS Math.floor(x / cell) 转 Int（TS 网格坐标）
fn cell_of(x : Double) -> Int {
  (x / grid_cell).floor().to_int()
}
