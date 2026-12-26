///|
/// 一个圆障碍（ABI 输入里的圆记录）
priv struct CircleInfo {
  x : Double
  y : Double
  r : Double
  bulge : Double
  flags : Int
  group_id : Int
  net_id : Int
  layer : Int
}

///|
let flag_blocker_only : Int = 0b0001

///|
let flag_soft : Int = 0b0010

///|
let flag_force_block : Int = 0b0100

///|
let flag_skip : Int = 0b1000

///|
/// 切点图节点：障碍圆上的切点（circle >= 0）或终端候选（circle = -1）
priv struct Node {
  circle : Int
  x : Double
  y : Double
  angle : Double
  adj : Array[Edge]
}

///|
/// 切点图的有向边（线或弧）。arc 的几何自带在边里，渲染时无需重算。
priv struct Edge {
  to : Int
  cost : Double
  is_arc : Bool
  x1 : Double
  y1 : Double
  x2 : Double
  y2 : Double
  cx : Double
  cy : Double
  r : Double
  start_angle : Double
  sweep : Double
}

///|
fn edge_line(to_ : Int, cost : Double, x1 : Double, y1 : Double, x2 : Double, y2 : Double) -> Edge {
  {
    to: to_,
    cost,
    is_arc: false,
    x1,
    y1,
    x2,
    y2,
    cx: 0.0,
    cy: 0.0,
    r: 0.0,
    start_angle: 0.0,
    sweep: 0.0,
  }
}

///|
fn edge_arc(
  to_ : Int,
  cost : Double,
  cx : Double,
  cy : Double,
  r : Double,
  start_angle : Double,
  sweep : Double,
) -> Edge {
  {
    to: to_,
    cost,
    is_arc: true,
    x1: 0.0,
    y1: 0.0,
    x2: 0.0,
    y2: 0.0,
    cx,
    cy,
    r,
    start_angle,
    sweep,
  }
}
