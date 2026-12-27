const __edaShim = (globalThis.eda ?? null);

// src/router/polygon-parse.ts
function parsePolygonPath(polygon) {
  if (!Array.isArray(polygon) || polygon.length < 3)
    return [];
  const head = typeof polygon[0] === "string" ? String(polygon[0]).toUpperCase() : "";
  if (head === "R" && polygon.length >= 5) {
    const X = Number(polygon[1]), Y = Number(polygon[2]);
    const w = Number(polygon[3]), h = Number(polygon[4]);
    const rot = (Number(polygon[5]) || 0) * Math.PI / 180;
    const c = Math.cos(rot), s = Math.sin(rot);
    const toWorld = (dx, dy) => ({ x: X + dx * c - dy * s, y: Y + dx * s + dy * c });
    const pts2 = [toWorld(0, 0), toWorld(w, 0), toWorld(w, -h), toWorld(0, -h)];
    pts2.push({ ...pts2[0] });
    return pts2;
  }
  if (head === "CIRCLE" && polygon.length >= 4) {
    const cx = Number(polygon[1]), cy = Number(polygon[2]), r = Number(polygon[3]);
    const pts2 = [];
    for (let k = 0; k <= 24; k++) {
      const a = k / 24 * Math.PI * 2;
      pts2.push({ x: cx + r * Math.cos(a), y: cy + r * Math.sin(a) });
    }
    return pts2;
  }
  const pts = [];
  const ARC_STEP = Math.PI / 12;
  let i = 0;
  let curX = 0, curY = 0;
  while (i < polygon.length) {
    const tok = polygon[i];
    if (typeof tok === "number" && typeof polygon[i + 1] === "number") {
      curX = tok;
      curY = polygon[i + 1];
      pts.push({ x: curX, y: curY });
      i += 2;
      continue;
    }
    const kind = typeof tok === "string" ? tok.toUpperCase() : "";
    if (kind === "L") {
      i += 1;
      continue;
    }
    if (kind === "C") {
      const c1x = Number(polygon[i + 1]), c1y = Number(polygon[i + 2]);
      const c2x = Number(polygon[i + 3]), c2y = Number(polygon[i + 4]);
      const ex = Number(polygon[i + 5]), ey = Number(polygon[i + 6]);
      const sx = curX, sy = curY;
      for (let k = 1; k <= 8; k++) {
        const t = k / 8, u = 1 - t;
        pts.push({
          x: u * u * u * sx + 3 * u * u * t * c1x + 3 * u * t * t * c2x + t * t * t * ex,
          y: u * u * u * sy + 3 * u * u * t * c1y + 3 * u * t * t * c2y + t * t * t * ey
        });
      }
      curX = ex;
      curY = ey;
      i += 7;
      continue;
    }
    if (kind === "ARC" || kind === "CARC") {
      const angle = (Number(polygon[i + 1]) || 0) * Math.PI / 180;
      const ex = Number(polygon[i + 2]), ey = Number(polygon[i + 3]);
      const sx = curX, sy = curY;
      const chord = Math.hypot(ex - sx, ey - sy);
      if (chord > 1e-6 && Math.abs(Math.sin(angle / 2)) > 1e-6) {
        const R = chord / (2 * Math.abs(Math.sin(angle / 2)));
        const sgn = angle > 0 ? 1 : -1;
        const hh = sgn * R * Math.cos(angle / 2);
        const nx = -(ey - sy) / chord, ny = (ex - sx) / chord;
        const ccx = (sx + ex) / 2 + hh * nx, ccy = (sy + ey) / 2 + hh * ny;
        const a0 = Math.atan2(sy - ccy, sx - ccx);
        const steps = Math.max(2, Math.ceil(Math.abs(angle) / ARC_STEP));
        for (let k = 1; k <= steps; k++) {
          const a = a0 + angle * k / steps;
          pts.push({ x: ccx + R * Math.cos(a), y: ccy + R * Math.sin(a) });
        }
      } else {
        pts.push({ x: ex, y: ey });
      }
      curX = ex;
      curY = ey;
      i += 4;
      continue;
    }
    i += 1;
  }
  return pts;
}

// src/router/rubberband-engine.ts
function dist(ax, ay, bx, by) {
  return Math.hypot(ax - bx, ay - by);
}
function pointSegDist(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1;
  const len2 = dx * dx + dy * dy;
  if (len2 < 1e-12)
    return Math.hypot(px - x1, py - y1);
  let t = ((px - x1) * dx + (py - y1) * dy) / len2;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - (x1 + t * dx), py - (y1 + t * dy));
}
function segsIntersectProper(x1, y1, x2, y2, x3, y3, x4, y4) {
  const ccw = (ax, ay, bx, by, cx, cy) => (cy - ay) * (bx - ax) - (by - ay) * (cx - ax);
  const d1 = ccw(x3, y3, x4, y4, x1, y1);
  const d2 = ccw(x3, y3, x4, y4, x2, y2);
  const d3r = ccw(x1, y1, x2, y2, x3, y3);
  const d4 = ccw(x1, y1, x2, y2, x4, y4);
  if ((d1 > 0 && d2 < 0 || d1 < 0 && d2 > 0) && (d3r > 0 && d4 < 0 || d3r < 0 && d4 > 0))
    return true;
  const on = (ax, ay, bx, by, cx, cy) => Math.min(ax, cx) <= bx && bx <= Math.max(ax, cx) && Math.min(ay, cy) <= by && by <= Math.max(ay, cy);
  if (d1 === 0 && on(x3, y3, x1, y1, x4, y4))
    return true;
  if (d2 === 0 && on(x3, y3, x2, y2, x4, y4))
    return true;
  if (d3r === 0 && on(x1, y1, x3, y3, x2, y2))
    return true;
  if (d4 === 0 && on(x1, y1, x4, y4, x2, y2))
    return true;
  return false;
}
function segSegDist(x1, y1, x2, y2, x3, y3, x4, y4) {
  if (segsIntersectProper(x1, y1, x2, y2, x3, y3, x4, y4))
    return 0;
  return Math.min(
    pointSegDist(x1, y1, x3, y3, x4, y4),
    pointSegDist(x2, y2, x3, y3, x4, y4),
    pointSegDist(x3, y3, x1, y1, x2, y2),
    pointSegDist(x4, y4, x1, y1, x2, y2)
  );
}
function capsuleToCircles(x1, y1, x2, y2, r) {
  const len = Math.hypot(x2 - x1, y2 - y1);
  if (len < 1e-9)
    return [{ x: x1, y: y1, r }];
  const spacing = Math.max(1.8 * r, 0.5);
  const n = Math.max(1, Math.ceil(len / spacing));
  const out = [];
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    out.push({ x: x1 + (x2 - x1) * t, y: y1 + (y2 - y1) * t, r });
  }
  return out;
}
function polygonToRect(shape) {
  const raw = Array.isArray(shape[1]) ? shape[1] : null;
  if (!raw)
    return null;
  const pts = [];
  for (let i = 0; i + 1 < raw.length; i++) {
    if (typeof raw[i] === "number" && typeof raw[i + 1] === "number") {
      pts.push({ x: raw[i], y: raw[i + 1] });
      i++;
    }
  }
  if (pts.length >= 2) {
    const f = pts[0], l = pts[pts.length - 1];
    if (Math.abs(f.x - l.x) < 0.01 && Math.abs(f.y - l.y) < 0.01)
      pts.pop();
  }
  if (pts.length < 3)
    return null;
  let cx = 0, cy = 0;
  for (const p of pts) {
    cx += p.x;
    cy += p.y;
  }
  cx /= pts.length;
  cy /= pts.length;
  let bestLen2 = -1, theta = 0;
  for (let i = 0; i < pts.length; i++) {
    const q = pts[(i + 1) % pts.length];
    const ex = q.x - pts[i].x, ey = q.y - pts[i].y;
    const l2 = ex * ex + ey * ey;
    if (l2 > bestLen2) {
      bestLen2 = l2;
      theta = Math.atan2(ey, ex);
    }
  }
  const cosT = Math.cos(-theta), sinT = Math.sin(-theta);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of pts) {
    const px = p.x - cx, py = p.y - cy;
    const rx = px * cosT - py * sinT;
    const ry = px * sinT + py * cosT;
    if (rx < minX)
      minX = rx;
    if (rx > maxX)
      maxX = rx;
    if (ry < minY)
      minY = ry;
    if (ry > maxY)
      maxY = ry;
  }
  return { w: maxX - minX, h: maxY - minY, rotationDeg: theta * 180 / Math.PI };
}
function normalizeEllipseUnits(shape) {
  if (!Array.isArray(shape) || String(shape[0] ?? "").toUpperCase() !== "ELLIPSE")
    return shape;
  const a = shape[1], b = shape[2];
  if (!(a > 0) || !(b > 0))
    return shape;
  if (Math.abs(a * 39.3701 - b) <= Math.max(2.5, b * 0.02))
    return ["ELLIPSE", Math.max(b, a * 39.3701), Math.max(b, a * 39.3701)];
  if (Math.abs(a - b) <= 0.01 && a < 1)
    return ["ELLIPSE", a * 39.3701, b * 39.3701];
  return shape;
}
function slotCoverHalfExtents(pad) {
  const hole = pad.hole;
  if (!Array.isArray(hole) || String(hole[0] ?? "").toUpperCase() !== "SLOT")
    return null;
  const hw = Number(hole[1]) || 0, hh = Number(hole[2]) || 0;
  if (!(hw > 0) || !(hh > 0))
    return null;
  const shape = Array.isArray(pad.pad) ? pad.pad : [];
  const name = String(shape[0] ?? "").toUpperCase();
  const d1 = Number(shape[1]) || 0, d2 = Number(shape[2]) || 0;
  const p1 = name === "OVAL" ? d1 : d1 / 2;
  const p2 = name === "OVAL" ? d2 : d2 / 2;
  const RING = 2.2;
  return {
    hx: Math.max(p1, hw / 2 + RING),
    hy: Math.max(p2, hh / 2 + RING),
    rotDeg: Number(pad.holeRotation) || 0
  };
}
function padShapeToCircles(pad) {
  const rawShape = Array.isArray(pad.pad) ? pad.pad : [];
  let shape = normalizeEllipseUnits(rawShape);
  let rotationDeg = pad.rotation ?? 0;
  if (String(shape[0] ?? "").toUpperCase() === "POLYGON") {
    const rect = polygonToRect(rawShape);
    if (!rect)
      return [];
    shape = ["RECT", rect.w, rect.h];
    rotationDeg = rect.rotationDeg;
  }
  const w = shape[1] ?? 0;
  const h = shape[2] ?? 0;
  const shapeName = String(shape[0] ?? "ELLIPSE").toUpperCase();
  const rot = (rotationDeg ?? 0) * Math.PI / 180;
  const cosR = Math.cos(rot), sinR = Math.sin(rot);
  const rotAll = (arr) => arr.map((c) => {
    const o = {
      x: c.x * cosR - c.y * sinR,
      y: c.x * sinR + c.y * cosR,
      r: c.r
    };
    if (c.blockerOnly)
      o.blockerOnly = true;
    return o;
  });
  const hole = pad.hole;
  const slot = slotCoverHalfExtents(pad);
  if (slot) {
    const out = capsuleOutline(slot.hx * 2, slot.hy * 2);
    const srot = slot.rotDeg * Math.PI / 180;
    const cs = Math.cos(srot), sn = Math.sin(srot);
    return out.map((c) => {
      const o = {
        x: c.x * cs - c.y * sn,
        y: c.x * sn + c.y * cs,
        r: c.r
      };
      if (c.blockerOnly)
        o.blockerOnly = true;
      return o;
    });
  }
  if (!(w > 0) || !(h > 0)) {
    const r = Array.isArray(hole) && hole.length >= 2 ? Math.max(0, hole[1] ?? 0) / 2 : 0;
    return r > 0 ? [{ x: 0, y: 0, r }] : [];
  }
  if (shapeName === "RECT" || shapeName === "ROUNDRECT") {
    if (Math.abs(w - h) <= Math.min(w, h) * 0.3) {
      const rBody = w / 2;
      const out2 = [
        { x: 0, y: h / 2 - rBody, r: rBody },
        { x: 0, y: 0, r: rBody },
        { x: 0, y: -(h / 2 - rBody), r: rBody }
      ];
      const k = 0.65;
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          const cxp = sx * w / 2 * k;
          const cyp = sy * h / 2 * k;
          const rc = (1 - k) * Math.hypot(w / 2, h / 2);
          out2.push({ x: cxp, y: cyp, r: rc });
        }
      }
      return rotAll(out2);
    }
    const out = capsuleOutline(w, h);
    const rCorner = Math.min(w, h) / 2 * Math.SQRT2;
    const halfC = Math.max(w, h) / 2 - Math.min(w, h) / 2;
    const vertical = h >= w;
    for (const s of [-1, 1]) {
      out.push(vertical ? { x: 0, y: s * halfC, r: rCorner, blockerOnly: true } : { x: s * halfC, y: 0, r: rCorner, blockerOnly: true });
    }
    return rotAll(out);
  }
  return rotAll(capsuleOutline(w, h));
}
function padShapeDistance(pad, dx, dy) {
  const rawShape = Array.isArray(pad.pad) ? pad.pad : [];
  const slot = slotCoverHalfExtents(pad);
  if (slot) {
    const srot = slot.rotDeg * Math.PI / 180;
    const cs = Math.cos(srot), sn = Math.sin(srot);
    const lx2 = dx * cs + dy * sn;
    const ly2 = -dx * sn + dy * cs;
    const qx = Math.abs(lx2) - slot.hx, qy = Math.abs(ly2) - slot.hy;
    if (qx <= 0 && qy <= 0)
      return Math.max(qx, qy);
    return Math.hypot(Math.max(qx, 0), Math.max(qy, 0));
  }
  let shape = normalizeEllipseUnits(rawShape);
  let rotationDeg = pad.rotation ?? 0;
  if (String(shape[0] ?? "").toUpperCase() === "POLYGON") {
    const rect = polygonToRect(rawShape);
    if (!rect)
      return Math.hypot(dx, dy);
    shape = ["RECT", rect.w, rect.h];
    rotationDeg = rect.rotationDeg;
  }
  const w = shape[1] ?? 0, h = shape[2] ?? 0;
  const shapeName = String(shape[0] ?? "ELLIPSE").toUpperCase();
  if (!(w > 0) || !(h > 0))
    return Math.hypot(dx, dy);
  const rot = (rotationDeg ?? 0) * Math.PI / 180;
  const cosR = Math.cos(rot), sinR = Math.sin(rot);
  const lx = dx * cosR + dy * sinR;
  const ly = -dx * sinR + dy * cosR;
  const a = w / 2, b = h / 2;
  const rectDist = (x, y, ra, rb) => {
    const qx = Math.abs(x) - ra, qy = Math.abs(y) - rb;
    if (qx <= 0 && qy <= 0)
      return Math.max(qx, qy);
    return Math.hypot(Math.max(qx, 0), Math.max(qy, 0));
  };
  if (shapeName === "RECT")
    return rectDist(lx, ly, a, b);
  if (shapeName === "OVAL" || shapeName === "ROUNDRECT") {
    const r = Math.min(a, b);
    const half = Math.max(a, b) - r;
    const along = b >= a ? ly : lx;
    const perp = b >= a ? lx : ly;
    return Math.hypot(perp, Math.max(Math.abs(along) - half, 0)) - r;
  }
  if (Math.abs(a - b) < 0.01)
    return Math.hypot(lx, ly) - a;
  const k = Math.hypot(lx / a, ly / b);
  return (k - 1) * Math.min(a, b);
}
function capsuleOutline(w, h) {
  const r = Math.min(w, h) / 2;
  const half = Math.max(w, h) / 2 - r;
  const vertical = h >= w;
  const P = (t, rr, blockerOnly) => ({
    x: vertical ? 0 : t,
    y: vertical ? t : 0,
    r: rr,
    ...blockerOnly ? { blockerOnly: true } : {}
  });
  if (half <= 1e-6)
    return [P(0, r)];
  const out = [P(half, r), P(-half, r)];
  const spacing = Math.max(0.5, r * 0.4);
  const n = Math.max(2, Math.ceil(2 * half / spacing));
  const d = 2 * half / n;
  const sag = r - Math.sqrt(Math.max(0, r * r - d / 2 * (d / 2)));
  for (let i = 1; i < n; i++)
    out.push(P(-half + d * i, r + sag, true));
  return out;
}
var __obsSeq = 0;
function nextObsId(prefix) {
  return `${prefix}${__obsSeq++}`;
}
function buildPolygonObstacle(pts, r, net, layer, group, noPrune = false) {
  const out = [];
  for (let i = 0; i < pts.length - 1; i++) {
    out.push({ id: nextObsId("w"), kind: "circle", x: pts[i].x, y: pts[i].y, r, net, layer, group, noPrune });
  }
  for (let i = 0; i < pts.length - 1; i++) {
    for (const c of capsuleToCircles(pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, r)) {
      out.push({ id: nextObsId("b"), kind: "circle", x: c.x, y: c.y, r, net, layer, group, noPrune, blockerOnly: true });
    }
  }
  if (pts.length >= 3) {
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const mnX = Math.min(...xs), mxX = Math.max(...xs), mnY = Math.min(...ys), mxY = Math.max(...ys);
    const step = r * 1.2;
    const nx = Math.max(1, Math.ceil((mxX - mnX) / step));
    const ny = Math.max(1, Math.ceil((mxY - mnY) / step));
    for (let gx = 0; gx <= nx; gx++) {
      for (let gy = 0; gy <= ny; gy++) {
        const px = mnX + (mxX - mnX) * gx / nx;
        const py = mnY + (mxY - mnY) * gy / ny;
        if (pointInPolygonPx(px, py, pts)) {
          out.push({ id: nextObsId("b"), kind: "circle", x: px, y: py, r, net, layer, group, noPrune, blockerOnly: true });
        }
      }
    }
  }
  return out;
}
function pointInPolygonPx(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i].x, yi = poly[i].y;
    const xj = poly[j].x, yj = poly[j].y;
    if (yi > py !== yj > py && px < (xj - xi) * (py - yi) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}
function buildPolylineObstacle(pts, r, net, layer, group, noPrune = false) {
  const out = [];
  for (const p of pts) {
    out.push({ id: nextObsId("w"), kind: "circle", x: p.x, y: p.y, r, net, layer, group, noPrune });
  }
  for (let i = 0; i < pts.length - 1; i++) {
    for (const c of capsuleToCircles(pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, r)) {
      out.push({ id: nextObsId("b"), kind: "circle", x: c.x, y: c.y, r, net, layer, group, noPrune, blockerOnly: true });
    }
  }
  return out;
}
function cornerFillet(px, py, dx1, dy1, dx2, dy2, radius) {
  const l1 = Math.hypot(dx1, dy1), l2 = Math.hypot(dx2, dy2);
  if (l1 < 1e-9 || l2 < 1e-9)
    return null;
  const ux1 = dx1 / l1, uy1 = dy1 / l1;
  const ux2 = dx2 / l2, uy2 = dy2 / l2;
  const dot = Math.max(-1, Math.min(1, ux1 * ux2 + uy1 * uy2));
  const phi = Math.acos(dot);
  if (phi < 0.06)
    return null;
  if (phi > Math.PI - 0.06)
    return null;
  const half = phi / 2;
  const tanHalf = Math.tan(half);
  if (tanHalf < 1e-6)
    return null;
  const t = radius * tanHalf;
  const cross = ux1 * uy2 - uy1 * ux2;
  const sgn = cross >= 0 ? 1 : -1;
  const ax = px - ux1 * t, ay = py - uy1 * t;
  const bx = px + ux2 * t, by = py + uy2 * t;
  const n1x = -sgn * uy1, n1y = sgn * ux1;
  const cx = ax + radius * n1x;
  const cy = ay + radius * n1y;
  const rErr = Math.abs(Math.hypot(bx - cx, by - cy) - radius);
  if (rErr > 0.5)
    return null;
  const startAngle = Math.atan2(ay - cy, ax - cx);
  const endAngle = Math.atan2(by - cy, bx - cx);
  const sweep = sgn > 0 ? phi : -phi;
  return {
    trimIn: { x: ax, y: ay },
    arc: { kind: "arc", cx, cy, r: radius, startAngle, sweep },
    trimOut: { x: bx, y: by }
  };
}
function fanoutFillet(stub, first, radius) {
  const d1x = stub.x2 - stub.x1, d1y = stub.y2 - stub.y1;
  const d2x = first.x2 - first.x1, d2y = first.y2 - first.y1;
  const stubLen = Math.hypot(d1x, d1y);
  const firstLen = Math.hypot(d2x, d2y);
  if (stubLen < 2 || firstLen < 2)
    return null;
  const dot = (d1x * d2x + d1y * d2y) / (stubLen * firstLen);
  const phi = Math.acos(Math.max(-1, Math.min(1, dot)));
  if (phi < 0.06 || phi > Math.PI - 0.06)
    return null;
  const tanHalf = Math.tan(phi / 2);
  const R = Math.min(radius, (stubLen - 1) / tanHalf, (firstLen - 1) / tanHalf);
  if (R < 1)
    return null;
  const f = cornerFillet(stub.x2, stub.y2, d1x, d1y, d2x, d2y, R);
  if (!f)
    return null;
  return {
    prims: [
      { kind: "line", x1: stub.x1, y1: stub.y1, x2: f.trimIn.x, y2: f.trimIn.y },
      f.arc,
      { kind: "line", x1: f.trimOut.x, y1: f.trimOut.y, x2: first.x2, y2: first.y2 }
    ]
  };
}
function padExitModel(padX, padY, pad, sideHint) {
  const shape = normalizeEllipseUnits(Array.isArray(pad.pad) ? pad.pad : []);
  let w = shape[1] ?? 0;
  let h = shape[2] ?? 0;
  let rotation = pad.rotation ?? 0;
  const shapeName = String(shape[0] ?? "ELLIPSE").toUpperCase();
  if (shapeName === "POLYGON") {
    const rect = polygonToRect(shape);
    if (!rect)
      return null;
    w = rect.w;
    h = rect.h;
    rotation = rect.rotationDeg;
  } else if (Array.isArray(pad.hole) && pad.hole.length >= 2 && pad.hole[1] > 0) {
    return null;
  }
  const longAx = Math.max(w, h), shortAx = Math.min(w, h);
  if (!Number.isFinite(longAx) || longAx < shortAx * 1.4 || shortAx < 1e-6)
    return null;
  const rot = rotation * Math.PI / 180;
  let axLocal, ayLocal;
  if (h >= w) {
    axLocal = 0;
    ayLocal = 1;
  } else {
    axLocal = 1;
    ayLocal = 0;
  }
  const cosR = Math.cos(rot), sinR = Math.sin(rot);
  let axisX = axLocal * cosR - ayLocal * sinR;
  let axisY = axLocal * sinR + ayLocal * cosR;
  const al = Math.hypot(axisX, axisY);
  if (al < 1e-9)
    return null;
  axisX /= al;
  axisY /= al;
  if (axisX * sideHint.x + axisY * sideHint.y < 0) {
    axisX = -axisX;
    axisY = -axisY;
  }
  const off = longAx / 2 - shortAx / 2;
  const r = shortAx / 2;
  return {
    capX: padX + axisX * off,
    capY: padY + axisY * off,
    axisX,
    axisY,
    r
  };
}

// src/router/drc-rules.ts
var MM_TO_MIL = 39.3701;
function traceWidthForNet(drc, net) {
  const w = net ? drc?.netSizing?.[net]?.traceWidthMil : void 0;
  return typeof w === "number" && w > 0 ? w : drc?.traceWidthMil ?? 10;
}
function viaSizeForNet(drc, net) {
  const d = drc?.traceWidthMil ?? 10;
  const baseDia = drc?.viaDiaMil ?? Math.max(24, d * 2);
  const baseHole = drc?.viaHoleMil ?? Math.max(12, d);
  const s = net ? drc?.netSizing?.[net] : void 0;
  return {
    dia: s?.viaDiaMil ?? baseDia,
    hole: s?.viaHoleMil ?? baseHole
  };
}
function maxTraceWidth(drc) {
  let w = drc?.traceWidthMil ?? 10;
  if (drc?.netSizing) {
    for (const s of Object.values(drc.netSizing)) {
      if (typeof s?.traceWidthMil === "number" && s.traceWidthMil > w)
        w = s.traceWidthMil;
    }
  }
  return w;
}
var FALLBACK_TRACE_WIDTH_MIL = 8;
var FALLBACK_CLEARANCE_MIL = 8;
var FALLBACK_DRC_RULES = {
  traceWidthMil: FALLBACK_TRACE_WIDTH_MIL,
  clearanceMil: FALLBACK_CLEARANCE_MIL,
  trackToTrackMil: FALLBACK_CLEARANCE_MIL,
  trackToLineMil: FALLBACK_CLEARANCE_MIL,
  trackToBoardMil: 12,
  trackToPadMil: FALLBACK_CLEARANCE_MIL,
  trackToFillMil: FALLBACK_CLEARANCE_MIL,
  holeToHoleMil: 12
  // JLC 标准钻孔边距 0.3mm ≈ 11.8mil，取整 12
};
function ruleValueToMil(value, unit) {
  switch (String(unit ?? "mm").toLowerCase()) {
    case "mil":
      return value;
    case "inch":
    case "in":
      return value * 1e3;
    case "cm":
      return value * MM_TO_MIL * 10;
    case "mm":
    default:
      return value * MM_TO_MIL;
  }
}
async function fetchDRCRules(onLog) {
  try {
    const config = await eda.pcb_Drc.getCurrentRuleConfiguration();
    const cfg = config?.config;
    const spacing = cfg?.Spacing?.["Safe Spacing"];
    let trackToTrackMm = 0.1016;
    let trackToPadMm = 0.1524;
    let trackToLineMm = 0.1524;
    let trackToBoardMm = 0.3;
    let trackToFillMm = 0.254;
    let spacingUnit = "mm";
    if (spacing) {
      const tableKey = Object.keys(spacing).find((k) => spacing[k].isSetDefault) ?? Object.keys(spacing)[0];
      const tbl = spacing[tableKey];
      const content = tbl?.tables?.["1"]?.content ?? [];
      const cols = tbl?.column ?? [];
      const rows = tbl?.row ?? [];
      const trackColIdx = cols.indexOf("Track");
      spacingUnit = tbl?.unit;
      const readSpacing = (rowName) => {
        const rowIdx = rows.indexOf(rowName);
        if (rowIdx < 0)
          return null;
        const val = content[rowIdx]?.[Math.min(trackColIdx, content[rowIdx]?.length - 1)];
        return typeof val === "number" && val > 0 ? val : null;
      };
      trackToTrackMm = readSpacing("Track") ?? trackToTrackMm;
      const padVal = Math.max(
        readSpacing("SMD Pad") ?? 0,
        readSpacing("TH Pad") ?? 0,
        readSpacing("Via") ?? 0
      );
      if (padVal > 0)
        trackToPadMm = padVal;
      trackToLineMm = readSpacing("Line") ?? trackToLineMm;
      trackToBoardMm = readSpacing("Board Outline") ?? trackToBoardMm;
      trackToFillMm = readSpacing("Copper/Plane Zone") ?? readSpacing("Fill Region/Teardrop") ?? trackToFillMm;
    }
    const trackRules = cfg?.Physics?.Track;
    const trackRuleWidth = /* @__PURE__ */ new Map();
    let traceWidthMm = 0.254;
    let trackUnit = "mm";
    if (trackRules) {
      for (const [name, rule] of Object.entries(trackRules)) {
        const tw2 = rule?.form?.data?.["1"]?.defaultValue;
        if (typeof tw2 === "number" && tw2 > 0) {
          trackRuleWidth.set(name, ruleValueToMil(tw2, rule?.unit));
        }
      }
      const defaultKey = Object.keys(trackRules).find((k) => trackRules[k]?.isSetDefault) ?? Object.keys(trackRules)[0];
      const tw = trackRules[defaultKey]?.form?.data?.["1"]?.defaultValue;
      if (typeof tw === "number" && tw > 0)
        traceWidthMm = tw;
      trackUnit = trackRules[defaultKey]?.unit;
    }
    const viaSizeRules = cfg?.Physics?.["Via Size"];
    const viaRuleSize = /* @__PURE__ */ new Map();
    let viaDiaMil = null;
    let viaHoleMil = null;
    if (viaSizeRules && typeof viaSizeRules === "object") {
      for (const [name, rule] of Object.entries(viaSizeRules)) {
        const f = rule?.form ?? {};
        const dia = f.viaOuterdiameterDefault;
        const hole = f.viaInnerdiameterDefault;
        if (typeof dia === "number" && dia > 0 && typeof hole === "number" && hole > 0) {
          viaRuleSize.set(name, {
            dia: ruleValueToMil(dia, rule?.unit),
            hole: ruleValueToMil(hole, rule?.unit)
          });
        }
      }
      const viaDefaultKey = Object.keys(viaSizeRules).find((k) => viaSizeRules[k]?.isSetDefault) ?? Object.keys(viaSizeRules)[0];
      const def = viaDefaultKey ? viaRuleSize.get(viaDefaultKey) : void 0;
      if (def) {
        viaDiaMil = def.dia;
        viaHoleMil = def.hole;
      }
    }
    let holeToHoleMil = ruleValueToMil(0.3, "mm");
    {
      const other = cfg?.Spacing?.["Other Spacing"];
      const ocKey = other ? Object.keys(other).find((k) => other[k]?.isSetDefault) ?? Object.keys(other)[0] : void 0;
      const oc = ocKey ? other[ocKey] : void 0;
      const v = oc?.form?.hole2Hole;
      if (typeof v === "number" && v > 0)
        holeToHoleMil = ruleValueToMil(v, oc?.unit ?? "mm");
    }
    const rules = {
      traceWidthMil: ruleValueToMil(traceWidthMm, trackUnit),
      clearanceMil: Math.max(
        ruleValueToMil(trackToTrackMm, spacingUnit),
        ruleValueToMil(trackToPadMm, spacingUnit)
      ),
      trackToTrackMil: ruleValueToMil(trackToTrackMm, spacingUnit),
      trackToLineMil: ruleValueToMil(trackToLineMm, spacingUnit),
      trackToBoardMil: ruleValueToMil(trackToBoardMm, spacingUnit),
      trackToPadMil: ruleValueToMil(trackToPadMm, spacingUnit),
      trackToFillMil: ruleValueToMil(trackToFillMm, spacingUnit),
      holeToHoleMil,
      viaDiaMil: viaDiaMil ?? void 0,
      viaHoleMil: viaHoleMil ?? void 0
    };
    const netSizing = {};
    try {
      const netRules = await eda.pcb_Drc.getNetRules();
      const ruleRef = (v) => typeof v === "string" && v && v.toLowerCase() !== "default" ? v : null;
      const applyEntry = (net, trackRef, viaRef) => {
        if (!net)
          return;
        const s = netSizing[net] ?? (netSizing[net] = {});
        const tr = ruleRef(trackRef);
        if (tr) {
          const w = trackRuleWidth.get(tr);
          if (typeof w === "number" && w > 0)
            s.traceWidthMil = w;
        }
        const vr = ruleRef(viaRef);
        if (vr) {
          const v = viaRuleSize.get(vr);
          if (v) {
            s.viaDiaMil = v.dia;
            s.viaHoleMil = v.hole;
          }
        }
        if (s.traceWidthMil === void 0 && s.viaDiaMil === void 0 && s.viaHoleMil === void 0) {
          delete netSizing[net];
        }
      };
      if (Array.isArray(netRules)) {
        for (const item of netRules) {
          if (!item)
            continue;
          const type = String(item.type ?? "");
          if (type === "net") {
            applyEntry(String(item.name ?? ""), item.Track, item["Via Size"]);
          } else if (Array.isArray(item.sub)) {
            for (const sub of item.sub) {
              if (!sub)
                continue;
              const subTrack = ruleRef(sub.Track) ? sub.Track : item.Track;
              const subVia = ruleRef(sub["Via Size"]) ? sub["Via Size"] : item["Via Size"];
              applyEntry(String(sub.name ?? ""), subTrack, subVia);
            }
          }
        }
      }
    } catch (err) {
      console.warn("[RRouter] [DRCRules] \u8BFB\u53D6\u7F51\u7EDC\u89C4\u5219\u5931\u8D25\uFF08\u6309\u9ED8\u8BA4\u7EBF\u5BBD/\u8FC7\u5B54\uFF09\uFF1A", err);
    }
    if (Object.keys(netSizing).length)
      rules.netSizing = netSizing;
    const netSizeDesc = Object.entries(netSizing).slice(0, 8).map(([n, s]) => {
      const parts = [];
      if (s.traceWidthMil !== void 0)
        parts.push(`\u7EBF\u5BBD ${s.traceWidthMil.toFixed(2)}`);
      if (s.viaDiaMil !== void 0 && s.viaHoleMil !== void 0)
        parts.push(`\u8FC7\u5B54 ${s.viaDiaMil.toFixed(1)}/${s.viaHoleMil.toFixed(1)}`);
      return `${n}: ${parts.join(" ")}`;
    }).join("\uFF0C");
    const viaDesc = `${(rules.viaDiaMil ?? Math.max(24, rules.traceWidthMil * 2)).toFixed(1)}/${(rules.viaHoleMil ?? Math.max(12, rules.traceWidthMil)).toFixed(1)}mil`;
    onLog?.(
      `DRC \u89C4\u5219\uFF1A\u7EBF\u5BBD ${rules.traceWidthMil.toFixed(2)}mil\uFF0C\u8FC7\u5B54 ${viaDesc}\uFF0CTrack \u95F4\u8DDD ${rules.trackToTrackMil.toFixed(2)}mil\uFF0CPad \u95F4\u8DDD ${rules.trackToPadMil.toFixed(2)}mil\uFF0C\u677F\u6846\u95F4\u8DDD ${rules.trackToBoardMil.toFixed(2)}mil` + (netSizeDesc ? `\uFF1B\u7F51\u7EDC\u89C4\u5219\uFF1A${netSizeDesc}${Object.keys(netSizing).length > 8 ? " \u2026" : ""}` : ""),
      "info"
    );
    return rules;
  } catch (err) {
    console.warn("[RRouter] [DRCRules] \u83B7\u53D6 DRC \u89C4\u5219\u5931\u8D25\uFF0C\u4F7F\u7528\u9ED8\u8BA4\u503C:", err);
    onLog?.("\u8BFB\u53D6 DRC \u89C4\u5219\u5931\u8D25\uFF0C\u4F7F\u7528\u9ED8\u8BA4\u503C", "warn");
    return { ...FALLBACK_DRC_RULES };
  }
}

// src/router/wasm-ngrid-abi.ts
function normalizeEllipseUnits2(shape) {
  if (!Array.isArray(shape) || String(shape[0] ?? "").toUpperCase() !== "ELLIPSE")
    return shape;
  const a = shape[1], b = shape[2];
  if (!(a > 0) || !(b > 0))
    return shape;
  const mm = a * 39.3701;
  if (Math.abs(mm - b) <= Math.max(2.5, b * 0.02))
    return ["ELLIPSE", Math.max(b, mm), Math.max(b, mm)];
  if (Math.abs(a - b) <= 0.01 && a < 1)
    return ["ELLIPSE", a * 39.3701, b * 39.3701];
  return shape;
}
function ngPadShapeFromRaw(pad) {
  const rawShape = Array.isArray(pad.pad) ? pad.pad : [];
  const slot = slotCoverHalfExtents(pad);
  if (slot) {
    return {
      kind: "RECT",
      w: slot.hx * 2,
      h: slot.hy * 2,
      rot: (slot.rotDeg ?? 0) * Math.PI / 180
    };
  }
  let shape = normalizeEllipseUnits2(rawShape);
  let rotationDeg = pad.rotation ?? 0;
  if (String(shape[0] ?? "").toUpperCase() === "POLYGON") {
    const rect = polygonToRect(rawShape);
    if (!rect)
      return { kind: "NONE", w: 0, h: 0, rot: 0 };
    shape = ["RECT", rect.w, rect.h];
    rotationDeg = rect.rotationDeg;
  }
  const w = shape[1] ?? 0, h = shape[2] ?? 0;
  const shapeName = String(shape[0] ?? "ELLIPSE").toUpperCase();
  if (!(w > 0) || !(h > 0))
    return { kind: "NONE", w: 0, h: 0, rot: 0 };
  const rot = (rotationDeg ?? 0) * Math.PI / 180;
  let kind;
  if (shapeName === "RECT")
    kind = "RECT";
  else if (shapeName === "OVAL")
    kind = "OVAL";
  else if (shapeName === "ROUNDRECT")
    kind = "ROUNDRECT";
  else
    kind = "ELLIPSE";
  return { kind, w: Number(w), h: Number(h), rot };
}

// src/router/wasm-ngrid.ts
var current = null;
function getNgridWasm() {
  return current;
}

// src/router/path-solver.ts
var current2 = null;
function getPathSolver() {
  return current2;
}

// src/router/visibility-router.ts
var warnedNoSolver = false;
var vrStats = {
  calls: 0,
  failCalls: 0,
  solveMs: 0,
  pairMs: 0,
  termMs: 0,
  arcMs: 0,
  dijMs: 0,
  maxN: 0,
  sumN: 0,
  pairsVisited: 0,
  tubeTries: 0,
  tubePaths: 0,
  tubeSolveOk: 0
};
var EPS_TOUCH = 0.02;
var GRID_CELL = 100;
var CHAIN_TOL = 0.05;
function hypotFast(a, b) {
  a = Math.abs(a);
  b = Math.abs(b);
  let m = 0;
  if (a === a && a > m)
    m = a;
  if (b === b && b > m)
    m = b;
  if (m === Infinity)
    return Infinity;
  if (a !== a || b !== b)
    return NaN;
  if (m === 0)
    return 0;
  const n1 = a / m, n2 = b / m;
  return Math.sqrt(n1 * n1 + n2 * n2) * m;
}
function hypotSelfCheck() {
  const special = [0, -0, 1, -1, 1e-310, 1e300, -1e300, 5e-324, Infinity, -Infinity, NaN, 0.1, 3, 4, 1234.5678];
  for (const a of special)
    for (const b of special) {
      if (!Object.is(Math.hypot(a, b), hypotFast(a, b)))
        return false;
    }
  let st = 2654435769;
  const rnd = () => {
    st ^= st << 13;
    st >>>= 0;
    st ^= st >>> 17;
    st ^= st << 5;
    st >>>= 0;
    return st / 4294967296;
  };
  for (let i = 0; i < 2e4; i++) {
    const sc = Math.pow(10, Math.floor(rnd() * 9) - 3);
    const a = (rnd() - 0.5) * sc * 1e3, b = (rnd() - 0.5) * sc * 1e3;
    if (Math.hypot(a, b) !== hypotFast(a, b))
      return false;
  }
  return true;
}
var HYPOT_FAST_OK = hypotSelfCheck();
function hyp2(a, b) {
  return HYPOT_FAST_OK ? hypotFast(a, b) : Math.hypot(a, b);
}
var CircleGrid = class {
  // 稠密局部网格：桶坐标以所有圆的包围盒为原点重新编号。
  // 旧实现用 (gx+2048)*4096+(gy+2048) 的稀疏键，buckets.length 恒为
  // ~8.4M，每个求解器都要 new Int32Array(8.4M)（~33MB）——case12 这种
  // 大板 200+ 次求解时是纯 GC/清零开销。稠密网格的格子数只有
  // (板宽/100)×(板高/100)（~25×22），分配和查表都便宜一个数量级。
  cellStart = new Int32Array(2);
  cellItems = new Int32Array(0);
  stamp;
  curStamp = 0;
  minGx = 0;
  minGy = 0;
  w = 1;
  h = 1;
  /** 异常大坐标范围时退回旧的稀疏桶（避免 w*h 爆内存） */
  legacy = false;
  legacyBuckets = [];
  // 每圆扁平数据（下标 = 构造时 circles 的下标）
  px;
  py;
  pr;
  // 原始半径（链容差用）
  thr;
  // r - bulge - EPS_TOUCH（不可能挡住 = -Infinity）
  thrSq;
  // 预拒用：(thr*(1+1e-9))²；不可能挡住 = -1
  deepSq;
  // 必挡用：((thr-CHAIN_TOL)*(1-1e-9))²（thr-CHAIN_TOL ≤ 1e-3 时 = -1，不启用）
  layer;
  // layer ?? -1
  netId;
  // 0 = 无网络
  cacheable;
  blk = new Int32Array(8).fill(-1);
  // 最近挡路者环形缓存（8 槽）
  blkPos = 0;
  key(gx, gy) {
    const lx = gx - this.minGx, ly = gy - this.minGy;
    if (lx < 0 || ly < 0 || lx >= this.w || ly >= this.h)
      return -1;
    return ly * this.w + lx;
  }
  constructor(circles, net = "") {
    const n = circles.length;
    this.px = new Float64Array(n);
    this.py = new Float64Array(n);
    this.pr = new Float64Array(n);
    this.thr = new Float64Array(n);
    this.thrSq = new Float64Array(n);
    this.deepSq = new Float64Array(n).fill(-1);
    this.layer = new Float64Array(n);
    this.netId = new Int32Array(n);
    this.cacheable = new Uint8Array(n);
    const netIds = /* @__PURE__ */ new Map();
    const canBlock = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      const c = circles[i];
      this.px[i] = c.x;
      this.py[i] = c.y;
      this.pr[i] = c.r;
      this.layer[i] = c.layer ?? -1;
      if (c.net) {
        let id = netIds.get(c.net);
        if (id === void 0) {
          id = netIds.size + 1;
          netIds.set(c.net, id);
        }
        this.netId[i] = id;
      }
      const th = c.r - (c.bulge ?? 0) - EPS_TOUCH;
      const ok = !c.soft && !(net && c.net === net && !c.forceBlock) && th > 0;
      if (ok) {
        canBlock[i] = 1;
        this.thr[i] = th;
        const s = th * (1 + 1e-9);
        this.thrSq[i] = s * s;
        if (th - CHAIN_TOL > 1e-3) {
          const dp = (th - CHAIN_TOL) * (1 - 1e-9);
          this.deepSq[i] = dp * dp;
        }
        this.cacheable[i] = c.r <= 400 && th <= c.r ? 1 : 0;
      } else {
        this.thr[i] = -Infinity;
        this.thrSq[i] = -1;
      }
    }
    if (!n) {
      this.stamp = new Int32Array(0);
      return;
    }
    const ranges = new Float64Array(n * 4);
    let minGx = Infinity, maxGx = -Infinity, minGy = Infinity, maxGy = -Infinity;
    for (let i = 0; i < n; i++) {
      const c = circles[i];
      const r = Math.min(Math.max(c.r, 0), 400);
      const i0 = Math.floor((c.x - r) / GRID_CELL), i1 = Math.floor((c.x + r) / GRID_CELL);
      const j0 = Math.floor((c.y - r) / GRID_CELL), j1 = Math.floor((c.y + r) / GRID_CELL);
      ranges[i * 4] = i0;
      ranges[i * 4 + 1] = i1;
      ranges[i * 4 + 2] = j0;
      ranges[i * 4 + 3] = j1;
      if (i0 < minGx)
        minGx = i0;
      if (i1 > maxGx)
        maxGx = i1;
      if (j0 < minGy)
        minGy = j0;
      if (j1 > maxGy)
        maxGy = j1;
    }
    this.minGx = minGx;
    this.minGy = minGy;
    this.w = maxGx - minGx + 1;
    this.h = maxGy - minGy + 1;
    const total = this.w * this.h;
    if (total > 2e6) {
      this.legacy = true;
      for (let i = 0; i < n; i++) {
        const c = circles[i];
        const k = (Math.floor(c.x / GRID_CELL) + 2048) * 4096 + (Math.floor(c.y / GRID_CELL) + 2048);
        let arr = this.legacyBuckets[k];
        if (!arr) {
          arr = [];
          this.legacyBuckets[k] = arr;
        }
        arr.push(i);
      }
      this.stamp = new Int32Array(0);
      return;
    }
    const start = new Int32Array(total + 1);
    const w = this.w;
    for (let i = 0; i < n; i++) {
      if (!canBlock[i])
        continue;
      const i0 = ranges[i * 4], i1 = ranges[i * 4 + 1], j0 = ranges[i * 4 + 2], j1 = ranges[i * 4 + 3];
      for (let gx = i0; gx <= i1; gx++) {
        const lx = gx - minGx;
        for (let gy = j0; gy <= j1; gy++)
          start[lx + (gy - minGy) * w + 1]++;
      }
    }
    for (let k = 0; k < total; k++)
      start[k + 1] += start[k];
    const items = new Int32Array(start[total]);
    const fill = start.slice(0, total);
    for (let i = 0; i < n; i++) {
      if (!canBlock[i])
        continue;
      const i0 = ranges[i * 4], i1 = ranges[i * 4 + 1], j0 = ranges[i * 4 + 2], j1 = ranges[i * 4 + 3];
      for (let gx = i0; gx <= i1; gx++) {
        const lx = gx - minGx;
        for (let gy = j0; gy <= j1; gy++)
          items[fill[lx + (gy - minGy) * w]++] = i;
      }
    }
    this.cellStart = start;
    this.cellItems = items;
    this.stamp = new Int32Array(total);
  }
  /** 阻挡圆 k 对被切圆 t 的链容差（与 chainTolFor 同义：同网同层且圆盘相交 → CHAIN_TOL） */
  chainTol(k, t) {
    if (t < 0)
      return 0;
    const nk = this.netId[k];
    if (nk === 0 || nk !== this.netId[t])
      return 0;
    if (this.layer[k] !== this.layer[t])
      return 0;
    if (hyp2(this.px[k] - this.px[t], this.py[k] - this.py[t]) >= this.pr[k] + this.pr[t])
      return 0;
    return CHAIN_TOL;
  }
  /** 圆 k（已确认不是 touched）是否挡住线段；与 pointSegDist(...) < thr - tol 同值 */
  segHit(k, x1, y1, dx, dy, len2, tA, tB) {
    const cx = this.px[k], cy = this.py[k];
    let qx, qy;
    if (len2 < 1e-12) {
      qx = cx - x1;
      qy = cy - y1;
    } else {
      let t = ((cx - x1) * dx + (cy - y1) * dy) / len2;
      t = Math.max(0, Math.min(1, t));
      qx = cx - (x1 + t * dx);
      qy = cy - (y1 + t * dy);
    }
    const q2 = qx * qx + qy * qy;
    if (!(q2 <= this.thrSq[k]))
      return false;
    if (q2 < this.deepSq[k])
      return true;
    const th = this.thr[k];
    const d = hyp2(qx, qy);
    if (!(d < th))
      return false;
    const tol = Math.max(this.chainTol(k, tA), this.chainTol(k, tB));
    return d < th - tol;
  }
  /** 扫一个格子里的圆（桶内去重靠格子戳记）；有圆挡住返回 true */
  scanCell(key, x1, y1, dx, dy, len2, tA, tB) {
    if (key < 0)
      return false;
    if (this.stamp[key] === this.curStamp)
      return false;
    this.stamp[key] = this.curStamp;
    const items = this.cellItems;
    for (let p = this.cellStart[key], e = this.cellStart[key + 1]; p < e; p++) {
      const k = items[p];
      if (k === tA || k === tB)
        continue;
      if (this.segHit(k, x1, y1, dx, dy, len2, tA, tB)) {
        if (this.cacheable[k]) {
          this.blkPos = this.blkPos + 1 & 7;
          this.blk[this.blkPos] = k;
        }
        return true;
      }
    }
    return false;
  }
  /**
   * 线段是否被任一圆挡住（touchedA/B 为允许相切的圆下标，-1 = 无）。
   * 等价于旧 nearSegment + 回调谓词的「是否 blocked」。
   */
  segBlocked(x1, y1, x2, y2, tA, tB) {
    if (x1 !== x1 && y1 !== y1 && x2 !== x2 && y2 !== y2)
      return false;
    const dx = x2 - x1, dy = y2 - y1;
    const len2 = dx * dx + dy * dy;
    if (this.legacy)
      return this.segBlockedLegacy(x1, y1, x2, y2, dx, dy, len2, tA, tB);
    const blk = this.blk;
    for (let s = 0; s < 8; s++) {
      const slot = this.blkPos - s & 7;
      const lb = blk[slot];
      if (lb >= 0 && lb !== tA && lb !== tB && this.segHit(lb, x1, y1, dx, dy, len2, tA, tB)) {
        if (s > 0) {
          const fs = this.blkPos & 7;
          blk[slot] = blk[fs];
          blk[fs] = lb;
        }
        return true;
      }
    }
    ++this.curStamp;
    let gx = Math.floor(x1 / GRID_CELL), gy = Math.floor(y1 / GRID_CELL);
    const gxEnd = Math.floor(x2 / GRID_CELL), gyEnd = Math.floor(y2 / GRID_CELL);
    const stepX = dx > 0 ? 1 : dx < 0 ? -1 : 0;
    const stepY = dy > 0 ? 1 : dy < 0 ? -1 : 0;
    let tMaxX = stepX === 0 ? Infinity : ((stepX > 0 ? (gx + 1) * GRID_CELL : gx * GRID_CELL) - x1) / dx;
    let tMaxY = stepY === 0 ? Infinity : ((stepY > 0 ? (gy + 1) * GRID_CELL : gy * GRID_CELL) - y1) / dy;
    const tDeltaX = stepX === 0 ? Infinity : Math.abs(GRID_CELL / dx);
    const tDeltaY = stepY === 0 ? Infinity : Math.abs(GRID_CELL / dy);
    if (this.scanCell(this.key(gx, gy), x1, y1, dx, dy, len2, tA, tB))
      return true;
    let guard = 0;
    while ((gx !== gxEnd || gy !== gyEnd) && guard++ < 2e4) {
      if (tMaxX < tMaxY) {
        gx += stepX;
        tMaxX += tDeltaX;
      } else if (tMaxY < tMaxX) {
        gy += stepY;
        tMaxY += tDeltaY;
      } else {
        gx += stepX;
        tMaxX += tDeltaX;
        if (this.scanCell(this.key(gx, gy), x1, y1, dx, dy, len2, tA, tB))
          return true;
        gy += stepY;
        tMaxY += tDeltaY;
      }
      if (this.scanCell(this.key(gx, gy), x1, y1, dx, dy, len2, tA, tB))
        return true;
    }
    return false;
  }
  /** 旧稀疏路径（极少触发）：按采样点查 3×3，Set 按稀疏键去重；不用缓存 */
  segBlockedLegacy(x1, y1, x2, y2, dx, dy, len2, tA, tB) {
    const seen = /* @__PURE__ */ new Set();
    const d = Math.hypot(x2 - x1, y2 - y1);
    const steps = Math.max(1, Math.ceil(d / (GRID_CELL * 0.8)));
    for (let s = 0; s <= steps; s++) {
      const t = s / steps;
      const px = x1 + (x2 - x1) * t, py = y1 + (y2 - y1) * t;
      const gx = Math.floor(px / GRID_CELL), gy = Math.floor(py / GRID_CELL);
      for (let ox = -1; ox <= 1; ox++)
        for (let oy = -1; oy <= 1; oy++) {
          const key = (gx + ox + 2048) * 4096 + (gy + oy + 2048);
          if (key < 0 || seen.has(key))
            continue;
          seen.add(key);
          const arr = this.legacyBuckets[key];
          if (!arr)
            continue;
          for (let q = 0; q < arr.length; q++) {
            const k = arr[q];
            if (k === tA || k === tB)
              continue;
            if (this.segHit(k, x1, y1, dx, dy, len2, tA, tB))
              return true;
          }
        }
    }
    return false;
  }
  /**
   * 表面经过点 p 的第一个圆下标（|dist - r| ≤ eps），找不到 -1；与 findSurfaceCircle 线性扫描同值
   * （下标 = 构造时 circles 的下标，取最小者）。先用 |Δx|、|Δy| ≤ r+eps（+1e-7 盖住 hypot 舍入）
   * 在 Float64Array 上预拒，只对幸存者算 Math.hypot。
   */
  findSurface(x, y, eps = 0.05) {
    const px = this.px, py = this.py, pr = this.pr;
    for (let i = 0, n = pr.length; i < n; i++) {
      const m = pr[i] + eps + 1e-7;
      const dx = x - px[i];
      if (dx > m || dx < -m)
        continue;
      const dy = y - py[i];
      if (dy > m || dy < -m)
        continue;
      if (Math.abs(hyp2(dx, dy) - pr[i]) <= eps)
        return i;
    }
    return -1;
  }
  /** 点所在格子里是否有圆挡住该点（selfIdx 为圆弧自身所在圆，-1 = 无）；多格插入保证覆盖 */
  pointBlocked(px, py, selfIdx) {
    const gx = Math.floor(px / GRID_CELL), gy = Math.floor(py / GRID_CELL);
    let arr, p, e;
    if (this.legacy) {
      const key = (gx + 2048) * 4096 + (gy + 2048);
      if (key < 0)
        return false;
      const b = this.legacyBuckets[key];
      if (!b)
        return false;
      arr = b;
      p = 0;
      e = b.length;
    } else {
      const key = this.key(gx, gy);
      if (key < 0)
        return false;
      arr = this.cellItems;
      p = this.cellStart[key];
      e = this.cellStart[key + 1];
    }
    for (; p < e; p++) {
      const k = arr[p];
      if (k === selfIdx)
        continue;
      const qx = px - this.px[k], qy = py - this.py[k];
      const q2 = qx * qx + qy * qy;
      if (!(q2 <= this.thrSq[k]))
        continue;
      if (q2 < this.deepSq[k])
        return true;
      const th = this.thr[k];
      const d = hyp2(qx, qy);
      if (!(d < th))
        continue;
      if (d < th - this.chainTol(k, selfIdx))
        return true;
    }
    return false;
  }
};
function makeSegmentChecker(grid) {
  return (x1, y1, x2, y2, touchedA, touchedB) => !grid.segBlocked(x1, y1, x2, y2, touchedA, touchedB);
}
function makeArcChecker(grid) {
  return (cx, cy, r, a1, sweep, selfIdx) => {
    const steps = Math.max(4, Math.ceil(Math.abs(sweep) * r / (GRID_CELL * 0.5)));
    for (let s = 0; s <= steps; s++) {
      const a = a1 + sweep * s / steps;
      const px = cx + r * Math.cos(a), py = cy + r * Math.sin(a);
      if (grid.pointBlocked(px, py, selfIdx))
        return false;
    }
    return true;
  };
}
var __yieldChannel = null;
var __yieldResolvers = [];
function ensureYieldChannel() {
  if (__yieldChannel)
    return __yieldChannel;
  if (typeof MessageChannel !== "function")
    return null;
  const ch = new MessageChannel();
  ch.port1.onmessage = () => {
    const rs = __yieldResolvers;
    __yieldResolvers = [];
    for (const r of rs)
      r();
    if (__yieldResolvers.length === 0)
      ch.port1.unref?.();
  };
  ch.port1.unref?.();
  ch.port2.unref?.();
  __yieldChannel = ch;
  return ch;
}
function yieldToHost() {
  const ch = ensureYieldChannel();
  if (!ch)
    return new Promise((resolve) => setTimeout(resolve, 0));
  return new Promise((resolve) => {
    __yieldResolvers.push(resolve);
    ch.port1.ref?.();
    ch.port2.postMessage(0);
  });
}
var SOLVE_BUDGET_MS = 3e3;
var YIELD_INTERVAL_MS = 16;
var lastExtYield = 0;
async function routeConnection(src, dst, obstacles, net = "", expands = [150, 500], budgetMs = SOLVE_BUDGET_MS, isCancelled, directOnly = false) {
  const res = await routeBetweenEndpoints(
    [{ x: src.x, y: src.y, cost: 0 }],
    [{ x: dst.x, y: dst.y, cost: 0 }],
    obstacles,
    net,
    expands,
    budgetMs,
    void 0,
    void 0,
    isCancelled,
    directOnly
  );
  return { ok: res.ok, prims: res.prims };
}
function coarseTube(all, net, src, dst) {
  if (all.length < 8)
    return null;
  const CELL = Number(globalThis.__RB_TUBE_CELL__) || 16;
  const span = Math.hypot(dst.x - src.x, dst.y - src.y);
  if (span < 1)
    return null;
  const margin = Math.min(span * 0.4 + 150, 600);
  const x0 = Math.floor(Math.min(src.x, dst.x) - margin);
  const x1 = Math.ceil(Math.max(src.x, dst.x) + margin);
  const y0 = Math.floor(Math.min(src.y, dst.y) - margin);
  const y1 = Math.ceil(Math.max(src.y, dst.y) + margin);
  const nx = Math.ceil((x1 - x0) / CELL) + 1;
  const ny = Math.ceil((y1 - y0) / CELL) + 1;
  if (nx * ny > 15e5)
    return null;
  const hasL2 = all.some((o) => o.layer === 2);
  const nl = hasL2 ? 2 : 1;
  const stride = nx * ny;
  const total = stride * nl;
  const blocked = new Uint8Array(total);
  const INFL = CELL * 0.5;
  const xMax = x0 + (nx - 1) * CELL, yMax = y0 + (ny - 1) * CELL;
  for (const o of all) {
    if (o.soft)
      continue;
    if (o.net && o.net === net)
      continue;
    const lis = o.layer === void 0 ? [0, 1] : o.layer === 1 ? [0] : o.layer === 2 ? [1] : [];
    if (!lis.length)
      continue;
    const rr = o.r + INFL;
    if (o.x + rr < x0 - 1e-6 || o.x - rr > xMax + 1e-6 || o.y + rr < y0 - 1e-6 || o.y - rr > yMax + 1e-6)
      continue;
    const i0 = Math.max(0, Math.floor((o.x - rr - x0) / CELL));
    const i1 = Math.min(nx - 1, Math.ceil((o.x + rr - x0) / CELL));
    const j0 = Math.max(0, Math.floor((o.y - rr - y0) / CELL));
    const j1 = Math.min(ny - 1, Math.ceil((o.y + rr - y0) / CELL));
    const rr2 = rr * rr;
    for (const li of lis) {
      const base = li * stride;
      for (let i = i0; i <= i1; i++) {
        const dx = x0 + i * CELL - o.x, dx2 = dx * dx;
        if (dx2 > rr2)
          continue;
        for (let j = j0; j <= j1; j++) {
          const dy = y0 + j * CELL - o.y;
          if (dx2 + dy * dy <= rr2)
            blocked[base + j * nx + i] = 1;
        }
      }
    }
  }
  const release = (px, py) => {
    let rr = 24;
    for (const o of all) {
      if (o.soft || o.net && o.net === net)
        continue;
      const lim = o.r + 2 + 1e-6;
      const ex = o.x - px, ey = o.y - py;
      if (ex > lim || ex < -lim || ey > lim || ey < -lim)
        continue;
      const d2 = hyp2(o.x - px, o.y - py);
      if (d2 < o.r + 2)
        rr = Math.max(rr, Math.min(120, o.r - d2 + CELL + 4));
    }
    const i0 = Math.max(0, Math.floor((px - rr - x0) / CELL));
    const i1 = Math.min(nx - 1, Math.ceil((px + rr - x0) / CELL));
    const j0 = Math.max(0, Math.floor((py - rr - y0) / CELL));
    const j1 = Math.min(ny - 1, Math.ceil((py + rr - y0) / CELL));
    const rr2 = rr * rr;
    for (let li = 0; li < nl; li++) {
      const base = li * stride;
      for (let i = i0; i <= i1; i++) {
        const dx = x0 + i * CELL - px, dx2 = dx * dx;
        for (let j = j0; j <= j1; j++) {
          const dy = y0 + j * CELL - py;
          if (dx2 + dy * dy <= rr2)
            blocked[base + j * nx + i] = 0;
        }
      }
    }
  };
  release(src.x, src.y);
  release(dst.x, dst.y);
  const toCell = (p) => ({
    i: Math.max(0, Math.min(nx - 1, Math.round((p.x - x0) / CELL))),
    j: Math.max(0, Math.min(ny - 1, Math.round((p.y - y0) / CELL)))
  });
  const s = toCell(src), d = toCell(dst);
  const D8X = [1, -1, 0, 0, 1, 1, -1, -1], D8Y = [0, 0, 1, -1, 1, -1, 1, -1];
  const idxOf = (i, j, li) => li * stride + j * nx + i;
  const gScore = new Float64Array(total).fill(Infinity);
  const cameFrom = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);
  const heapK = [], heapV = [];
  const push = (k, v) => {
    heapK.push(k);
    heapV.push(v);
    let i = heapK.length - 1;
    while (i > 0) {
      const p = i - 1 >> 1;
      if (heapK[p] <= heapK[i])
        break;
      const tk = heapK[p];
      heapK[p] = heapK[i];
      heapK[i] = tk;
      const tv = heapV[p];
      heapV[p] = heapV[i];
      heapV[i] = tv;
      i = p;
    }
  };
  const pop = () => {
    const top = heapV[0];
    const lk = heapK.pop(), lv = heapV.pop();
    if (heapK.length) {
      heapK[0] = lk;
      heapV[0] = lv;
      let i = 0;
      for (; ; ) {
        const l = 2 * i + 1, r = l + 1;
        let m = i;
        if (l < heapK.length && heapK[l] < heapK[m])
          m = l;
        if (r < heapK.length && heapK[r] < heapK[m])
          m = r;
        if (m === i)
          break;
        const tk = heapK[m];
        heapK[m] = heapK[i];
        heapK[i] = tk;
        const tv = heapV[m];
        heapV[m] = heapV[i];
        heapV[i] = tv;
        i = m;
      }
    }
    return top;
  };
  const viaCost = 200;
  for (let li = 0; li < nl; li++) {
    const id = idxOf(s.i, s.j, li);
    if (blocked[id])
      continue;
    gScore[id] = 0;
    push(hyp2(s.i - d.i, s.j - d.j) * CELL, id);
  }
  let best = -1;
  let pops = 0;
  while (heapK.length) {
    if ((++pops & 1023) === 0 && pops > 4e5)
      break;
    const cur = pop();
    if (closed[cur])
      continue;
    closed[cur] = 1;
    const li = Math.floor(cur / stride);
    const rem = cur - li * stride;
    const j = Math.floor(rem / nx);
    const i = rem - j * nx;
    if (i === d.i && j === d.j) {
      best = cur;
      break;
    }
    const g = gScore[cur];
    for (let q = 0; q < 8; q++) {
      const ni = i + D8X[q], nj = j + D8Y[q], w = q < 4 ? 1 : Math.SQRT2;
      if (ni < 0 || nj < 0 || ni >= nx || nj >= ny)
        continue;
      const nid = idxOf(ni, nj, li);
      if (blocked[nid] || closed[nid])
        continue;
      const ng = g + w * CELL;
      if (ng < gScore[nid] - 1e-9) {
        gScore[nid] = ng;
        cameFrom[nid] = cur;
        push(ng + hyp2(ni - d.i, nj - d.j) * CELL, nid);
      }
    }
    if (nl > 1) {
      const nid = idxOf(i, j, 1 - li);
      if (!blocked[nid] && !closed[nid] && g + viaCost < gScore[nid] - 1e-9) {
        gScore[nid] = g + viaCost;
        cameFrom[nid] = cur;
        push(gScore[nid] + hyp2(i - d.i, j - d.j) * CELL, nid);
      }
    }
  }
  if (best < 0)
    return null;
  const pts = [];
  for (let cur = best; cur !== -1; cur = cameFrom[cur]) {
    const li = Math.floor(cur / stride);
    const rem = cur - li * stride;
    const j = Math.floor(rem / nx);
    const i = rem - j * nx;
    pts.push({ x: x0 + i * CELL, y: y0 + j * CELL });
  }
  pts.reverse();
  const simp = [pts[0]];
  for (let k = 1; k < pts.length - 1; k++) {
    const a = simp[simp.length - 1], b = pts[k], c = pts[k + 1];
    const cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
    const dot = (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y);
    if (Math.abs(cross) < 1e-6 && dot > 0)
      continue;
    simp.push(b);
  }
  simp.push(pts[pts.length - 1]);
  return simp;
}
function canonicalCmpOld(a, b) {
  return a.x - b.x || a.y - b.y || a.r - b.r || (a.net || "").localeCompare(b.net || "");
}
function canonicalSort(all) {
  const n = all.length;
  if (n < 2)
    return all;
  const kx = new Float64Array(n), ky = new Float64Array(n), kr = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const o = all[i];
    const x = o.x, y = o.y, r = o.r;
    kx[i] = x;
    ky[i] = y;
    kr[i] = r;
    const vx = kx[i], vy = ky[i], vr = kr[i];
    if (vx - vx !== 0 || vy - vy !== 0 || vr - vr !== 0)
      return all.sort(canonicalCmpOld);
  }
  const idx = new Array(n);
  for (let i = 0; i < n; i++)
    idx[i] = i;
  idx.sort((a, b) => {
    const dx = kx[a] - kx[b];
    if (dx !== 0)
      return dx;
    const dy = ky[a] - ky[b];
    if (dy !== 0)
      return dy;
    const dr = kr[a] - kr[b];
    if (dr !== 0)
      return dr;
    const na = all[a].net || "", nb = all[b].net || "";
    if (na !== nb) {
      const c = na.localeCompare(nb);
      if (c !== 0)
        return c;
    }
    return a - b;
  });
  const out = new Array(n);
  for (let i = 0; i < n; i++)
    out[i] = all[idx[i]];
  return out;
}
function routeBetweenEndpoints(srcCands, dstCands, obstacles, net = "", expands = [150, 500], budgetMs = SOLVE_BUDGET_MS, refA, refB, isCancelled, directOnly = false) {
  const vf = globalThis.__RB_VR_VERIFY__;
  if (vf)
    return vf([srcCands, dstCands, obstacles, net, expands, budgetMs, refA, refB, isCancelled, directOnly], routeBetweenEndpointsImpl);
  return routeBetweenEndpointsImpl(srcCands, dstCands, obstacles, net, expands, budgetMs, refA, refB, isCancelled, directOnly);
}
async function routeBetweenEndpointsImpl(srcCands, dstCands, obstacles, net = "", expands = [150, 500], budgetMs = SOLVE_BUDGET_MS, refA, refB, isCancelled, directOnly = false) {
  if (!srcCands.length || !dstCands.length)
    return { ok: false, prims: [] };
  let all = [];
  for (const o of obstacles) {
    if (o.kind === "circle") {
      all.push(o);
    } else {
      for (const c of capsuleToCircles(o.x1, o.y1, o.x2, o.y2, o.r)) {
        all.push({ ...o, kind: "circle", x: c.x, y: c.y, r: c.r });
      }
    }
  }
  if (directOnly) {
    if (srcCands.length === 1 && dstCands.length === 1) {
      const grid = new CircleGrid(all, net);
      const segOK = makeSegmentChecker(grid);
      const a = srcCands[0], b = dstCands[0];
      if (segOK(a.x, a.y, b.x, b.y, -1, -1)) {
        return { ok: true, prims: [{ kind: "line", x1: a.x, y1: a.y, x2: b.x, y2: b.y }] };
      }
    }
    return { ok: false, prims: [] };
  }
  all = canonicalSort(all);
  const ax = refA ?? { x: srcCands[0].x, y: srcCands[0].y };
  const bx = refB ?? { x: dstCands[0].x, y: dstCands[0].y };
  let vgrid = null;
  const tubePathsBefore = vrStats.tubePaths;
  if (!globalThis.__RB_NO_TUBE__) {
    vrStats.tubeTries++;
    const tube = coarseTube(all, net, ax, bx);
    if (tube) {
      vrStats.tubePaths++;
      const kept = [];
      const picked = [];
      pruneByTube(all, tube, kept, picked);
      const subset = kept.concat(picked);
      if (globalThis.__RB_DEBUG__) {
        console.log(`[RRouter] [VR][dbg] \u7BA1\u9053\u7EA7: \u6298\u7EBF${tube.length}\u70B9 \u5B50\u96C6=${subset.length}`);
      }
      const deadline = Date.now() + budgetMs;
      globalThis.__RB_PHASE__ = "vr:solve";
      const res = await solveMulti(srcCands, dstCands, subset, net, deadline, isCancelled);
      globalThis.__RB_PHASE__ = "vr:validate";
      if (res.ok && await validatePrimsWithGrid(res.prims, all, vgrid ??= new CircleGrid(all, net))) {
        vrStats.tubeSolveOk++;
        return res;
      }
    }
  }
  const tubeExisted = vrStats.tubePaths > tubePathsBefore;
  const fallbackExpands = tubeExisted ? expands.filter((e) => e !== 150) : expands;
  for (let ei = 0; ei < fallbackExpands.length; ei++) {
    const expand = fallbackExpands[ei];
    let subset = all;
    if (expand !== Infinity) {
      subset = corridorSubset(all, ax, bx, expand);
    }
    if (ei > 0)
      await yieldToHost();
    if (globalThis.__RB_DEBUG__) {
      const wr = subset.filter((o) => !o.blockerOnly).length;
      const np = subset.filter((o) => o.noPrune).length;
      console.log(`[RRouter] [VR][dbg] \u8D70\u5ECA\u7EA7\u522B${ei} expand=${expand}: \u5B50\u96C6=${subset.length} \u53EF\u7ED5=${wr} noPrune=${np}`);
    }
    const deadline = Date.now() + budgetMs;
    globalThis.__RB_PHASE__ = "vr:solve";
    const res = await solveMulti(srcCands, dstCands, subset, net, deadline, isCancelled);
    globalThis.__RB_PHASE__ = "vr:validate";
    if (res.ok && await validatePrimsWithGrid(res.prims, all, vgrid ??= new CircleGrid(all, net)))
      return res;
  }
  return { ok: false, prims: [] };
}
function corridorSubset(all, ax, bx, expand) {
  const kept = [];
  const candidates = [];
  const bx0 = Math.min(ax.x, bx.x), bx1 = Math.max(ax.x, bx.x);
  const by0 = Math.min(ax.y, bx.y), by1 = Math.max(ax.y, bx.y);
  for (const c of all) {
    if (c.noPrune) {
      kept.push(c);
      continue;
    }
    const tm = c.r + expand + 1e-6;
    if (c.x < bx0 - tm || c.x > bx1 + tm || c.y < by0 - tm || c.y > by1 + tm)
      continue;
    const dSeg = pointSegDist(c.x, c.y, ax.x, ax.y, bx.x, bx.y);
    if (dSeg < c.r + expand || dist(c.x, c.y, ax.x, ax.y) < c.r + expand || dist(c.x, c.y, bx.x, bx.y) < c.r + expand) {
      candidates.push({ o: c, d: dSeg });
    }
  }
  const MAX_SUBSET = 1400;
  if (candidates.length > MAX_SUBSET) {
    candidates.sort((a, b) => a.d - b.d);
    candidates.length = MAX_SUBSET;
  }
  return kept.concat(candidates.map((c) => c.o));
}
function pruneByTube(all, tube, kept, picked) {
  const ns = tube.length - 1;
  const sx1 = new Float64Array(Math.max(ns, 0)), sy1 = new Float64Array(Math.max(ns, 0));
  const sx2 = new Float64Array(Math.max(ns, 0)), sy2 = new Float64Array(Math.max(ns, 0));
  const mnx = new Float64Array(Math.max(ns, 0)), mxx = new Float64Array(Math.max(ns, 0));
  const mny = new Float64Array(Math.max(ns, 0)), mxy = new Float64Array(Math.max(ns, 0));
  let gx0 = Infinity, gx1 = -Infinity, gy0 = Infinity, gy1 = -Infinity;
  for (let k = 0; k < ns; k++) {
    const a = tube[k], b = tube[k + 1];
    sx1[k] = a.x;
    sy1[k] = a.y;
    sx2[k] = b.x;
    sy2[k] = b.y;
    const lx = Math.min(a.x, b.x), hx = Math.max(a.x, b.x), ly = Math.min(a.y, b.y), hy = Math.max(a.y, b.y);
    mnx[k] = lx;
    mxx[k] = hx;
    mny[k] = ly;
    mxy[k] = hy;
    if (lx < gx0)
      gx0 = lx;
    if (hx > gx1)
      gx1 = hx;
    if (ly < gy0)
      gy0 = ly;
    if (hy > gy1)
      gy1 = hy;
  }
  for (const c of all) {
    if (c.noPrune) {
      kept.push(c);
      continue;
    }
    const px = c.x, py = c.y;
    const T = c.r + 80, tm = T + 1e-6;
    if (px < gx0 - tm || px > gx1 + tm || py < gy0 - tm || py > gy1 + tm)
      continue;
    for (let k = 0; k < ns; k++) {
      if (px < mnx[k] - tm || px > mxx[k] + tm || py < mny[k] - tm || py > mxy[k] + tm)
        continue;
      if (pointSegDist(px, py, sx1[k], sy1[k], sx2[k], sy2[k]) < T) {
        picked.push(c);
        break;
      }
    }
  }
}
async function validatePrimsAgainst(prims, all, net = "") {
  return validatePrimsWithGrid(prims, all, new CircleGrid(all, net));
}
async function validatePrimsWithGrid(prims, all, grid) {
  const segOK = makeSegmentChecker(grid);
  const arcOK = makeArcChecker(grid);
  let vLastYield = Date.now();
  for (let i = 0; i < prims.length; i++) {
    if ((i & 15) === 0) {
      const now = Date.now();
      if (now - vLastYield >= YIELD_INTERVAL_MS) {
        vLastYield = now;
        await yieldToHost();
      }
    }
    const pr = prims[i];
    if (pr.kind === "line") {
      const tA = grid.findSurface(pr.x1, pr.y1);
      const tB = grid.findSurface(pr.x2, pr.y2);
      if (!segOK(pr.x1, pr.y1, pr.x2, pr.y2, tA, tB)) {
        if (globalThis.__RB_VERBOSE__) {
          let worst = null;
          let wd = Infinity;
          for (const o of all) {
            const d = pointSegDist(o.x, o.y, pr.x1, pr.y1, pr.x2, pr.y2) - o.r;
            if (d < wd) {
              wd = d;
              worst = o;
            }
          }
          console.log(`[RRouter] [VR] \u7EBF\u6BB5\u88AB\u62D2 #${i}: (${pr.x1.toFixed(0)},${pr.y1.toFixed(0)})\u2192(${pr.x2.toFixed(0)},${pr.y2.toFixed(0)}) \u4FB5\u5165 ${worst?.group} @(${worst?.x.toFixed(0)},${worst?.y.toFixed(0)}) r=${worst?.r.toFixed(1)} \u8D8A\u754C ${(-wd).toFixed(2)}`);
        }
        return false;
      }
    } else {
      const startPt = { x: pr.cx + pr.r * Math.cos(pr.startAngle), y: pr.cy + pr.r * Math.sin(pr.startAngle) };
      const selfIdx = grid.findSurface(startPt.x, startPt.y);
      if (!arcOK(pr.cx, pr.cy, pr.r, pr.startAngle, pr.sweep, selfIdx)) {
        if (globalThis.__RB_VERBOSE__)
          console.log(`[RRouter] [VR] \u5F27\u88AB\u62D2 #${i}: c=(${pr.cx.toFixed(0)},${pr.cy.toFixed(0)}) r=${pr.r.toFixed(1)}`);
        return false;
      }
    }
  }
  return true;
}
async function solveMulti(srcCands, dstCands, obstacles, net = "", deadline = Date.now() + SOLVE_BUDGET_MS, isCancelled) {
  const cancelled = () => {
    try {
      return isCancelled?.() === true;
    } catch {
      return false;
    }
  };
  const solver = getPathSolver();
  if (!solver) {
    if (!warnedNoSolver) {
      warnedNoSolver = true;
      console.warn("[RRouter] [WASM] \u6C42\u89E3\u5668\u672A\u6CE8\u518C \u2014\u2014 \u76F4\u63A5\u5224\u65E0\u89E3\uFF08\u68C0\u67E5 dist/rb-solver.wasm \u4E0E\u521D\u59CB\u5316\u65E5\u5FD7\uFF09");
    }
    return { ok: false, prims: [] };
  }
  try {
    if (cancelled())
      return { ok: false, prims: [] };
    const ext = await solver({
      srcCands,
      dstCands,
      obstacles,
      net,
      reach: Number(globalThis.__RB_VR_REACH__) || 800,
      budgetMs: Math.max(0, deadline - Date.now()),
      allowInnerTangent: !!globalThis.__RB_VR_INNER__
    });
    const nowExt = Date.now();
    if (nowExt - lastExtYield >= YIELD_INTERVAL_MS) {
      lastExtYield = nowExt;
      await yieldToHost();
      if (cancelled())
        return { ok: false, prims: [] };
    }
    if (ext && ext.ok && ext.prims.length)
      return ext;
  } catch (err) {
    console.warn("[RRouter] [WASM] \u6C42\u89E3\u5668\u5F02\u5E38\uFF0C\u672C\u6B21\u5224\u65E0\u89E3:", err);
  }
  return { ok: false, prims: [] };
}

// src/router/planning-core.ts
var VIA_WALL_EXTRA = 1.2;
function isGroundNetName(name) {
  const upper = name.trim().toUpperCase();
  if (!upper)
    return false;
  if (upper === "0V" || upper === "\u5730" || upper === "EARTH")
    return true;
  return /(^|[_\-. /])(A|D|P|S|CHASSIS)?(GND|VSS)([_\-. 0-9]|$)/.test(upper);
}
function isPowerNetName(name) {
  if (isGroundNetName(name))
    return false;
  const upper = name.trim().toUpperCase();
  if (!upper)
    return false;
  return /^(VCC|VDD|VBAT|VBUS|VIN|VOUT|VREF|PWR|VSYS)([_\-. 0-9]|$)/.test(upper) || /^[+-]\d/.test(upper) || /^\d+V\d*$/.test(upper);
}
function getRoutingLayer(pad1, pad2) {
  const l1 = pad1.layer, l2 = pad2.layer;
  if (l1 === 12 && l2 === 12)
    return 1;
  if (l1 === 12)
    return l2 === 2 ? 2 : 1;
  if (l2 === 12)
    return l1 === 2 ? 2 : 1;
  return l1;
}
function bottomCapable(pad) {
  return pad.layer === 12 || pad.layer === 2;
}
function arcTangent(a, sweep) {
  return sweep >= 0 ? { x: -Math.sin(a), y: Math.cos(a) } : { x: Math.sin(a), y: -Math.cos(a) };
}
function stubEndDir(stub) {
  const p = stub[stub.length - 1];
  if (!p)
    return null;
  if (p.kind === "line") {
    const dx = (p.x2 ?? 0) - (p.x1 ?? 0), dy = (p.y2 ?? 0) - (p.y1 ?? 0);
    const l = Math.hypot(dx, dy);
    return l > 1e-6 ? { x: dx / l, y: dy / l } : null;
  }
  return arcTangent((p.startAngle ?? 0) + (p.sweep ?? 0), p.sweep ?? 0);
}
function primDepartDir(p, px, py, tol = 2) {
  if (p.layer !== 1)
    return null;
  if (p.kind === "line") {
    const x1 = p.x1 ?? 0, y1 = p.y1 ?? 0, x2 = p.x2 ?? 0, y2 = p.y2 ?? 0;
    const l = Math.hypot(x2 - x1, y2 - y1);
    if (l < 1e-6)
      return null;
    if (Math.hypot(x1 - px, y1 - py) <= tol)
      return { x: (x2 - x1) / l, y: (y2 - y1) / l };
    if (Math.hypot(x2 - px, y2 - py) <= tol)
      return { x: (x1 - x2) / l, y: (y1 - y2) / l };
    return null;
  }
  const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0, a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
  const a1 = a0 + sw;
  if (Math.hypot(cx + r * Math.cos(a0) - px, cy + r * Math.sin(a0) - py) <= tol)
    return arcTangent(a0, sw);
  if (Math.hypot(cx + r * Math.cos(a1) - px, cy + r * Math.sin(a1) - py) <= tol) {
    const t = arcTangent(a1, sw);
    return { x: -t.x, y: -t.y };
  }
  return null;
}
function mergePrims(prims) {
  const out = [];
  for (const p of prims) {
    if (p.kind === "line" && Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0)) < 2)
      continue;
    const last = out[out.length - 1];
    if (p.kind === "arc" && last && last.kind === "arc" && last.layer === p.layer && Math.abs((last.cx ?? 0) - (p.cx ?? 0)) < 0.01 && Math.abs((last.cy ?? 0) - (p.cy ?? 0)) < 0.01 && Math.abs((last.r ?? 0) - (p.r ?? 0)) < 0.01) {
      const lastEnd = (last.startAngle ?? 0) + (last.sweep ?? 0);
      let diff = Math.abs(lastEnd - (p.startAngle ?? 0)) % (Math.PI * 2);
      if (diff > Math.PI)
        diff = Math.PI * 2 - diff;
      if (diff < 0.03) {
        out[out.length - 1] = { ...last, sweep: (last.sweep ?? 0) + (p.sweep ?? 0) };
        continue;
      }
    }
    if (p.kind === "line" && last && last.kind === "line" && last.layer === p.layer) {
      const sameEnd = Math.hypot((last.x2 ?? 0) - (p.x1 ?? 0), (last.y2 ?? 0) - (p.y1 ?? 0)) < 0.3;
      if (sameEnd) {
        const ax = (p.x2 ?? 0) - (p.x1 ?? 0), ay = (p.y2 ?? 0) - (p.y1 ?? 0);
        const bx = (last.x2 ?? 0) - (last.x1 ?? 0), by = (last.y2 ?? 0) - (last.y1 ?? 0);
        const cross = ax * by - ay * bx;
        const dot = ax * bx + ay * by;
        const la = Math.hypot(ax, ay), lb = Math.hypot(bx, by);
        if (la > 1e-6 && lb > 1e-6 && Math.abs(cross) / (la * lb) < 0.01 && dot > 0) {
          out[out.length - 1] = { ...last, x2: p.x2, y2: p.y2 };
          continue;
        }
      }
    }
    out.push(p);
  }
  return out;
}
function renderedLength(prims) {
  let total = 0;
  for (const p of prims) {
    if (p.kind === "line") {
      total += Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0));
    } else {
      total += Math.abs(p.sweep ?? 0) * (p.r ?? 0);
    }
  }
  return total;
}
function reversePrim(p) {
  if (p.kind === "line")
    return { ...p, x1: p.x2, y1: p.y2, x2: p.x1, y2: p.y1 };
  return { ...p, startAngle: (p.startAngle ?? 0) + (p.sweep ?? 0), sweep: -(p.sweep ?? 0) };
}
function orderRunChain(seq, sx, sy) {
  const sOf = (p) => p.kind === "line" ? { x: p.x1 ?? 0, y: p.y1 ?? 0 } : { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) };
  const eOf = (p) => p.kind === "line" ? { x: p.x2 ?? 0, y: p.y2 ?? 0 } : { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) };
  const out = [];
  const rest = new Set(seq.map((_, i) => i));
  let cx = sx, cy = sy;
  while (rest.size) {
    let pick = -1, fromStart = true, best = 0.8;
    for (const i of rest) {
      const p = seq[i];
      const ds = Math.hypot(sOf(p).x - cx, sOf(p).y - cy), de = Math.hypot(eOf(p).x - cx, eOf(p).y - cy);
      if (ds < best) {
        best = ds;
        pick = i;
        fromStart = true;
      }
      if (de < best) {
        best = de;
        pick = i;
        fromStart = false;
      }
    }
    if (pick < 0)
      break;
    rest.delete(pick);
    const ori = fromStart ? seq[pick] : reversePrim(seq[pick]);
    out.push(ori);
    const e = eOf(ori);
    cx = e.x;
    cy = e.y;
  }
  for (const i of rest)
    out.push(seq[i]);
  return out;
}
function primsSeqEqual(a, b) {
  if (a.length !== b.length)
    return false;
  const eq = (x, y) => Math.abs((x ?? 0) - (y ?? 0)) < 1e-6;
  for (let i = 0; i < a.length; i++) {
    const p = a[i], q = b[i];
    if (p.kind !== q.kind || p.layer !== q.layer)
      return false;
    if (p.kind === "line") {
      if (!eq(p.x1, q.x1) || !eq(p.y1, q.y1) || !eq(p.x2, q.x2) || !eq(p.y2, q.y2))
        return false;
    } else if (!eq(p.cx, q.cx) || !eq(p.cy, q.cy) || !eq(p.r, q.r) || !eq(p.startAngle, q.startAngle) || !eq(p.sweep, q.sweep))
      return false;
  }
  return true;
}
function geoPrimInput(p, layer = p.layer ?? 1) {
  if (p.kind === "line") {
    return { kind: 0, layer, a: p.x1 ?? 0, b: p.y1 ?? 0, c: p.x2 ?? 0, d: p.y2 ?? 0, e: 0 };
  }
  return { kind: 1, layer, a: p.cx ?? 0, b: p.cy ?? 0, c: p.r ?? 0, d: p.startAngle ?? 0, e: p.sweep ?? 0 };
}
var GEO_SHAPE_KIND = { NONE: 0, RECT: 1, OVAL: 2, ROUNDRECT: 3, ELLIPSE: 4 };
function geoPadShapeFields(shape) {
  const sh = ngPadShapeFromRaw(shape);
  const cosR = Math.cos(sh.rot), sinR = Math.sin(sh.rot);
  return { a: sh.w / 2, b: sh.h / 2, cosR, sinR, shapeKind: GEO_SHAPE_KIND[sh.kind] ?? 0 };
}
function geoPadInput(pad, shapeFields, holeD, layerMask) {
  return {
    x: pad.x,
    y: pad.y,
    holeD,
    a: shapeFields.a,
    b: shapeFields.b,
    cosR: shapeFields.cosR,
    sinR: shapeFields.sinR,
    shapeKind: shapeFields.shapeKind,
    layerMask
  };
}

// src/router/planning-engine-plan.ts
var methods = {
  /** 执行完整规划：排序 → 逐网 → 撕毁重布 → 成组重布 */
  async plan(input, callbacks = {}) {
    this.drc = input.drc;
    this.allPads = input.allPads;
    this.staticObstacles = this.triageBoardObstacles(input.staticObstacles);
    this.padShapes = input.padShapes || {};
    this.padGrid.clear();
    for (const p of this.allPads) {
      const ext = this.padHalfExtent(p) + 4;
      const i0 = Math.floor((p.x - ext) / this.PAD_GRID_CELL);
      const i1 = Math.floor((p.x + ext) / this.PAD_GRID_CELL);
      const j0 = Math.floor((p.y - ext) / this.PAD_GRID_CELL);
      const j1 = Math.floor((p.y + ext) / this.PAD_GRID_CELL);
      for (let i = i0; i <= i1; i++) {
        for (let j = j0; j <= j1; j++) {
          const k = `${i},${j}`;
          const b = this.padGrid.get(k);
          if (b)
            b.push(p);
          else
            this.padGrid.set(k, [p]);
        }
      }
    }
    this.padObstacleCache.clear();
    this.padViolationGrid.clear();
    this.padExtentCache.clear();
    this.rowInfo.clear();
    this.callbacks = callbacks;
    this.planOptions = input.options ?? {};
    {
      const sweepMs = Number(globalThis.__RB_SWEEP_EDGE_MS__);
      this.sweepEdgeBudget = Number.isFinite(sweepMs) && sweepMs > 0 ? sweepMs : 200;
    }
    this.copperLayers = Math.max(1, Math.round(input.copperLayers ?? 2));
    this.dynamicObstacles = [];
    this.obstacleIdCounter = 0;
    this.evictionTried.clear();
    this.evictionAttempts = 0;
    this.planDeadline = Number.POSITIVE_INFINITY;
    this.netRendered.clear();
    this.routedEdges.clear();
    this.edgeSoloCache.clear();
    this.edgeCacheStats = { hit: 0, stale: 0 };
    this.routedOrder = [];
    this.plannedVias = [];
    this.logs = [];
    this.cancelled = false;
    const UNLIMITED_CAP_MS = 60 * 6e4;
    const budgetMs = input.budgetMs && input.budgetMs > 0 ? input.budgetMs : UNLIMITED_CAP_MS;
    const deadline = Date.now() + budgetMs;
    this.planDeadline = deadline;
    this.hoistAttempts = 0;
    const tailReserve = Number.isFinite(deadline) && budgetMs > 0 ? Math.min(6e5, Math.max(3e4, budgetMs * 0.2)) : 0;
    let mainDeadline = deadline - tailReserve;
    const negEnabled = !globalThis.__RB_NO_NEG__;
    {
      const frac = Number(globalThis.__RB_MAIN_FRAC__) || (negEnabled ? 0.55 : 0);
      if (frac > 0 && Number.isFinite(mainDeadline) && budgetMs > 0) {
        mainDeadline = Math.min(mainDeadline, Date.now() + budgetMs * frac);
      }
    }
    const softMain = mainDeadline + tailReserve * 0.5;
    this.optDeadline = mainDeadline;
    this.gridBudgetMs = Number.isFinite(budgetMs) && budgetMs > 0 ? Math.max(6e4, budgetMs * 0.2) : 6e5;
    this.gridBudgetTotal = this.gridBudgetMs;
    const networks = this.sortNetworks(input.networks);
    if (globalThis.__RB_BUNDLE__ === 1 && networks.length > 8) {
      const bundled = this.reorderByBundles(networks);
      if (bundled) {
        networks.length = 0;
        networks.push(...bundled);
        this.log(`[bundle] \u603B\u7EBF\u675F\u524D\u7F6E\u91CD\u6392\uFF1A${bundled.map((n) => n.name).join(" \u2192 ")}`, "info");
      }
    }
    this.log(`\u7F51\u7EDC\u987A\u5E8F\uFF08${this.planOptions.netOrder ?? "auto"}\uFF09\uFF1A${networks.map((n) => n.name).join(" \u2192 ")}`, "info");
    const pendingNets = [];
    if (globalThis.__RB_LANE_RESERVE__ && !this.checkCancelled()) {
      const t0r = Date.now();
      const laneCap = t0r + 3e4;
      let reservedNets = 0;
      for (const net of networks) {
        if (this.checkCancelled() || Date.now() > laneCap)
          break;
        if (!net.pads.some((p) => this.rowInfo.get(p.id) && (this.rowInfo.get(p.id)?.gap ?? 99) <= 47))
          continue;
        if (this.routedOrder.includes(net.name))
          continue;
        const solo = await this.soloRoute(net);
        if (!solo)
          continue;
        const laneR = this.maxW() / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + 2;
        for (const p of solo.prims) {
          if (p.kind !== "line")
            continue;
          this.dynamicObstacles.push(...buildPolylineObstacle(
            [{ x: p.x1, y: p.y1 }, { x: p.x2, y: p.y2 }],
            laneR,
            net.name,
            void 0,
            `lane:${net.name}`
          ));
        }
        reservedNets++;
      }
      if (reservedNets)
        this.log(`[lane] \u8F66\u9053\u9884\u7EA6\uFF1A${reservedNets} \u4E2A\u884C\u7F51\u7684 solo \u8D70\u5ECA\u5DF2\u6CE8\u518C\uFF08${Date.now() - t0r}ms\uFF09`, "info");
    }
    let __tPhase = Date.now();
    const __t0 = __tPhase;
    const __phase = (label) => {
      const now = Date.now();
      const total = ((now - __t0) / 1e3).toFixed(0);
      const cap = budgetMs > 0 ? ` /${(budgetMs / 1e3).toFixed(0)}s` : "\uFF08\u4E0D\u9650\u65F6\uFF09";
      this.log(`[\u8017\u65F6] ${label}: ${((now - __tPhase) / 1e3).toFixed(1)}s\uFF08\u7D2F\u8BA1 ${total}s${cap}\uFF09`, "info");
      __tPhase = now;
    };
    const sweepStart = Date.now();
    const sweepDeadline = Number.isFinite(mainDeadline) ? Math.min(mainDeadline, sweepStart + budgetMs / 3) : sweepStart + 12 * 6e4;
    let sweepSkipped = 0;
    for (let ni = 0; ni < networks.length; ni++) {
      if (this.checkCancelled())
        break;
      if (Date.now() > sweepDeadline) {
        this.log(`\u9996\u8F6E\u5FEB\u626B\u8D85\u65F6\uFF08${Math.round((Date.now() - sweepStart) / 1e3)}s\uFF09\uFF0C\u5269\u4F59 ${networks.length - ni} \u4E2A\u7F51\u7EDC\u8F6C\u4EA4\u6495\u6BC1\u91CD\u5E03\u8F6E`, "warn");
        for (let k = ni; k < networks.length; k++)
          pendingNets.push(networks[k]);
        sweepSkipped = networks.length - ni;
        break;
      }
      const net = networks[ni];
      this.progress(
        this.routedPct(networks),
        `\u5E03\u7EBF\u7F51\u7EDC ${ni + 1}/${networks.length}: ${net.name}\uFF08\u5DF2\u5E03\u901A ${this.routedOrder.length}/${networks.length}\uFF09`
      );
      const ok = await this.routeNetEdges(net, "quick");
      if (!ok)
        pendingNets.push(net);
    }
    this.log(`\u9996\u8F6E\u5FEB\u626B\u5B8C\u6210\uFF1A\u5E03\u901A ${this.routedOrder.length}/${networks.length}${sweepSkipped ? `\uFF08\u8DF3\u8FC7 ${sweepSkipped} \u4E2A\u7F51\u7EDC\uFF09` : ""}`, "info");
    __phase("\u9996\u8F6E\u5FEB\u626B");
    if (globalThis.__RB_GRID_EARLY__ && !this.checkCancelled()) {
      this.gridBudgetMs = Math.max(this.gridBudgetMs, Math.min(this.gridBudgetTotal * 0.5, 9e4));
      await this.gridRescuePhase(networks);
      __phase("\u65E9\u9E1F\u7F51\u683C\u62A2\u6551");
    }
    const ripupRounds = Math.max(0, Math.round(this.planOptions.ripupRounds ?? 3));
    const ripupPhaseStart = Date.now();
    const stagnationMs = Number.isFinite(mainDeadline) ? Math.min(6e4, Math.max(2e4, budgetMs * 0.22)) : 45e3;
    const stagOverride = Number(globalThis.__RB_STAG_MS__);
    const stagMs = Number.isFinite(stagOverride) && stagOverride > 0 ? stagOverride : stagnationMs;
    let lastRoutedCount = this.routedOrder.length;
    let lastNewNetAt = Date.now();
    {
      const seen0 = /* @__PURE__ */ new Set();
      const uniq0 = pendingNets.filter((n) => !seen0.has(n.name) && (seen0.add(n.name), true));
      pendingNets.length = 0;
      pendingNets.push(...uniq0);
    }
    for (let pass = 0; pass < ripupRounds && pendingNets.length; pass++) {
      if (this.checkCancelled())
        break;
      if (!Number.isFinite(mainDeadline) && Date.now() - ripupPhaseStart > 30 * 6e4) {
        this.log("\u6495\u6BC1\u91CD\u5E03\u7D2F\u8BA1\u8D85\u8FC7 30 \u5206\u949F\uFF0C\u63D0\u524D\u7ED3\u675F\uFF08\u5269\u4F59\u7F51\u8F6C\u4EA4\u6210\u7EC4\u91CD\u5E03/\u515C\u5E95\uFF09", "warn");
        break;
      }
      const roundStart = Date.now();
      const routedBefore = this.routedOrder.length;
      const partialBefore = new Set(pendingNets.filter((n) => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0).map((n) => n.name)).size;
      const roundCapMs = Number.isFinite(mainDeadline) ? Infinity : 8 * 6e4;
      pendingNets.sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b));
      if (Date.now() > mainDeadline) {
        this.log("\u89C4\u5212\u65F6\u95F4\u9884\u7B97\u7528\u5C3D\uFF0C\u505C\u6B62\u6495\u6BC1\u91CD\u5E03", "warn");
        break;
      }
      const next = [];
      for (let pi = 0; pi < pendingNets.length; pi++) {
        if (roundCapMs !== Infinity && Date.now() - roundStart > roundCapMs) {
          this.log(`\u7B2C ${pass + 1} \u8F6E\u8D85\u8FC7 ${Math.round(roundCapMs / 6e4)} \u5206\u949F\u4E0A\u9650\uFF0C\u5269\u4F59 ${pendingNets.length - pi} \u4E2A\u7F51\u7559\u5F85\u540E\u7EED\u9636\u6BB5`, "warn");
          for (let k = pi; k < pendingNets.length; k++)
            next.push(pendingNets[k]);
          break;
        }
        const net = pendingNets[pi];
        if (this.checkCancelled())
          break;
        if (this.routedOrder.includes(net.name))
          continue;
        if (this.routedOrder.length > lastRoutedCount) {
          lastRoutedCount = this.routedOrder.length;
          lastNewNetAt = Date.now();
        }
        if (Date.now() - lastNewNetAt > stagMs) {
          this.log(`\u8FDE\u7EED ${Math.round(stagMs / 1e3)}s \u6CA1\u6709\u65B0\u5E03\u901A\u7F51\u7EDC\uFF0C\u63D0\u524D\u7ED3\u675F\u6495\u6BC1\u91CD\u5E03\uFF08\u5269\u4F59 ${pendingNets.length - pi} \u4E2A\u7F51\u8F6C\u4EA4\u7F51\u683C\u62A2\u6551/\u515C\u5E95\uFF09`, "warn");
          for (let k = pi; k < pendingNets.length; k++)
            next.push(pendingNets[k]);
          break;
        }
        if (Date.now() > mainDeadline) {
          this.log("\u89C4\u5212\u65F6\u95F4\u9884\u7B97\u7528\u5C3D\uFF0C\u5269\u4F59\u7F51\u7EDC\u4E0D\u518D\u91CD\u8BD5", "warn");
          for (let k = pi; k < pendingNets.length; k++)
            next.push(pendingNets[k]);
          break;
        }
        const ends = [net.pads[0], net.pads[net.pads.length - 1]];
        let rip = [];
        if (globalThis.__RB_SOLO_RIP__ && net.pads.length <= 6) {
          const solo = await this.soloRoute(net);
          if (solo && solo.prims.length) {
            const hits = /* @__PURE__ */ new Map();
            for (const p of solo.prims) {
              const layer = p.layer;
              const pts = this.primPoints([{ ...p, layer }], 6);
              for (const o of this.dynamicObstacles) {
                if (o.soft || !o.net || o.net === net.name)
                  continue;
                const g = o.group ?? "";
                if (!g.startsWith("trk:") && !g.startsWith("via:"))
                  continue;
                if (!this.netRendered.has(o.net))
                  continue;
                if (o.layer !== void 0 && layer !== void 0 && o.layer !== layer)
                  continue;
                for (const pt of pts) {
                  if (Math.hypot(o.x - pt.x, o.y - pt.y) < o.r) {
                    hits.set(o.net, (hits.get(o.net) ?? 0) + 1);
                    break;
                  }
                }
              }
            }
            rip = [...hits.entries()].map(([n, h]) => ({ n, h, pads: networks.find((x) => x.name === n)?.pads.length ?? 99 })).sort((a, b) => a.pads - b.pads || b.h - a.h || (a.n < b.n ? -1 : 1)).slice(0, Number(globalThis.__RB_RIP_TOP__) || 3).map((e) => e.n);
          }
        }
        if (!rip.length) {
          const corridor = this.drc.trackToTrackMil + this.maxW() + 20;
          const fanHw = this.maxW() / 2;
          const fans = [];
          for (const e of ends) {
            const row = this.rowInfo.get(e.id);
            if (!row)
              continue;
            const L = row.gap * 1.5 + 40 + (e.bodyRadius || e.radius);
            const nx = -row.dy, ny = row.dx;
            fans.push({ ax: e.x, ay: e.y, bx: e.x + nx * L, by: e.y + ny * L });
            fans.push({ ax: e.x, ay: e.y, bx: e.x - nx * L, by: e.y - ny * L });
          }
          const mst = this.computeMST(net.pads);
          const score = /* @__PURE__ */ new Map();
          for (const o of this.dynamicObstacles) {
            if (o.soft || !o.net || o.net === net.name)
              continue;
            const g = o.group ?? "";
            if (!g.startsWith("trk:") && !g.startsWith("via:"))
              continue;
            if (!this.netRendered.has(o.net))
              continue;
            let w = 0;
            if (ends.some((e) => Math.hypot(o.x - e.x, o.y - e.y) < o.r + 70))
              w += 2;
            for (const f of fans) {
              if (pointSegDist(o.x, o.y, f.ax, f.ay, f.bx, f.by) < o.r + fanHw) {
                w += 3;
                break;
              }
            }
            for (const [ia, ib] of mst) {
              const pa = net.pads[ia], pb = net.pads[ib];
              if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) {
                w += 1;
                break;
              }
            }
            if (w > 0)
              score.set(o.net, w);
          }
          const scored = [...score.entries()].sort((a, b) => b[1] - a[1] || (a[0] < b[0] ? -1 : 1)).slice(0, Number(globalThis.__RB_RIP_TOP__) || 3).map(([n]) => n);
          rip = scored;
        }
        if (!rip.length) {
          const rok = await this.routeNetEdges(net, "full", this.netSoft(softMain));
          if (rok)
            continue;
          if (this.hoistAttempts < (Number(globalThis.__RB_HOIST_MAX__) || 16) && Date.now() < mainDeadline - 15e3) {
            this.hoistAttempts++;
            if (await this.tryHoistReroute(net, networks))
              continue;
          }
          next.push(net);
          continue;
        }
        if (globalThis.__RB_BYPASS__ && Date.now() < mainDeadline - 1e4) {
          let bypassed = false;
          for (const b of rip.slice(0, 4)) {
            if (await this.tryBypassReroute(net, b, networks)) {
              bypassed = true;
              break;
            }
          }
          if (bypassed)
            continue;
        }
        this.log(`\u7B2C ${pass + 1} \u8F6E\uFF1A\u7F51\u7EDC ${net.name} \u6495\u6BC1 ${rip.join(", ")} \u91CD\u8BD5`, "warn");
        const savedOrder = [...this.routedOrder];
        const saved = /* @__PURE__ */ new Map();
        for (const n of rip) {
          saved.set(n, {
            prims: [...this.netRendered.get(n) ?? []],
            vias: this.plannedVias.filter((v) => v.net === n),
            // 部分走线网也在撕毁之列：按快照恢复已完成的边集合，
            // 不能 markAllEdgesDone（会把残段误标成整网布通）
            doneEdges: new Set(this.routedEdges.get(n) ?? [])
          });
        }
        for (const n of rip)
          this.ripupNet(n);
        const savedPending = {
          prims: [...this.netRendered.get(net.name) ?? []],
          vias: this.plannedVias.filter((v) => v.net === net.name),
          doneEdges: new Set(this.routedEdges.get(net.name) ?? [])
        };
        const ok = await this.routeNetEdges(net, "full", this.netSoft(softMain));
        let sealFailed = false;
        for (let i = rip.length - 1; i >= 0; i--) {
          const ripped = networks.find((nn) => nn.name === rip[i]);
          const rok = await this.routeNetEdges(ripped, "full", this.netSoft(softMain));
          if (!rok) {
            next.push(ripped);
            sealFailed = true;
          }
        }
        if (sealFailed) {
          let unrecoverable = false;
          for (let i = rip.length - 1; i >= 0; i--) {
            const n = rip[i];
            if (this.routedOrder.includes(n))
              continue;
            if (!savedOrder.includes(n))
              continue;
            if (Date.now() > softMain) {
              unrecoverable = true;
              break;
            }
            const wn = networks.find((nn) => nn.name === n);
            if (wn.pads.length === 2 && await this.tryViaFallback(wn))
              continue;
            unrecoverable = true;
          }
          if (!unrecoverable) {
            if (!ok)
              next.push(net);
            continue;
          }
        } else {
          if (!ok)
            next.push(net);
          continue;
        }
        this.ripupNetInternal(net.name, true);
        if (savedPending.prims.length) {
          this.netRendered.set(net.name, [...savedPending.prims]);
          this.addRenderedToObstacles(mergePrims(savedPending.prims));
        }
        this.routedEdges.set(net.name, new Set(savedPending.doneEdges));
        this.plannedVias = this.plannedVias.filter((v) => v.net !== net.name).concat(savedPending.vias);
        for (const n of rip)
          this.ripupNetInternal(n, true);
        for (const n of rip) {
          const sv = saved.get(n);
          if (sv.prims.length) {
            this.netRendered.set(n, [...sv.prims]);
            this.addRenderedToObstacles(mergePrims(sv.prims));
          }
          this.plannedVias = this.plannedVias.filter((v) => v.net !== n).concat(sv.vias);
          this.routedEdges.set(n, new Set(sv.doneEdges));
          const idx = savedOrder.indexOf(n);
          if (idx >= 0)
            this.routedOrder.splice(Math.min(idx, this.routedOrder.length), 0, n);
        }
        for (const v of this.plannedVias) {
          if (!rip.includes(v.net) && v.net !== net.name)
            continue;
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: v.net,
            layer: void 0,
            group: `via:${v.net}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        for (const n of rip) {
          const sv = saved.get(n);
          const nn = networks.find((x) => x.name === n);
          this.callbacks.onNetUpdate?.(
            n,
            mergePrims(sv.prims),
            sv.vias,
            sv.prims.length > 0,
            nn ? this.padProgress(nn) : void 0
          );
        }
        this.callbacks.onNetUpdate?.(
          net.name,
          mergePrims(savedPending.prims),
          savedPending.vias,
          savedPending.prims.length > 0,
          this.padProgress(net)
        );
        next.push(net);
      }
      pendingNets.length = 0;
      {
        const seenNext = /* @__PURE__ */ new Set();
        for (const n of next) {
          if (seenNext.has(n.name) || this.routedOrder.includes(n.name))
            continue;
          seenNext.add(n.name);
          pendingNets.push(n);
        }
      }
      this.repairViaClearance();
      for (const nm of this.droppedNets) {
        if (this.routedOrder.includes(nm))
          continue;
        const dn = networks.find((n) => n.name === nm);
        if (dn && !pendingNets.some((p) => p.name === nm))
          pendingNets.push(dn);
      }
      this.droppedNets.clear();
      const routedAfter = this.routedOrder.length;
      const partialAfter = pendingNets.filter((n) => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0).length;
      this.log(`\u7B2C ${pass + 1} \u8F6E\u7ED3\u675F\uFF1A\u5E03\u901A ${routedBefore} \u2192 ${routedAfter}\uFF0C\u90E8\u5206\u8D70\u7EBF\u7F51 ${partialBefore} \u2192 ${partialAfter}\uFF08${Math.round((Date.now() - roundStart) / 1e3)}s\uFF09`, "info");
      this.progress(this.routedPct(networks), `\u6495\u6BC1\u91CD\u5E03\u7B2C ${pass + 1} \u8F6E\uFF1A\u5DF2\u5E03\u901A ${routedAfter}/${networks.length}`);
      if (routedAfter === routedBefore && partialAfter <= partialBefore) {
        this.log("\u672C\u8F6E\u65E0\u4EFB\u4F55\u8FDB\u5C55\uFF0C\u63D0\u524D\u7ED3\u675F\u6495\u6BC1\u91CD\u5E03\uFF08\u5269\u4F59\u7F51\u8F6C\u4EA4\u6210\u7EC4\u91CD\u5E03/\u8FC7\u5B54\u515C\u5E95\uFF09", "warn");
        break;
      }
    }
    __phase("\u6495\u6BC1\u91CD\u5E03\u8F6E");
    if (pendingNets.length && Date.now() <= mainDeadline && !!globalThis.__RB_GROUP_REROUTE__) {
      const sealsAll = /* @__PURE__ */ new Set();
      const corridor = this.drc.trackToTrackMil + this.maxW() + 30;
      for (const net of pendingNets) {
        for (const [ia, ib] of this.computeMST(net.pads)) {
          const pa = net.pads[ia], pb = net.pads[ib];
          for (const o of this.dynamicObstacles) {
            if (o.soft)
              continue;
            if (!o.net || o.net === net.name)
              continue;
            if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) {
              sealsAll.add(o.net);
            }
          }
        }
      }
      for (const n of [...sealsAll])
        if (pendingNets.some((pn) => pn.name === n))
          sealsAll.delete(n);
      const rip = this.routedOrder.filter((n) => sealsAll.has(n)).slice(0, 8);
      if (rip.length) {
        this.log(`\u6210\u7EC4\u91CD\u5E03\uFF1A\u62C6\u9664 ${rip.join(", ")}`, "warn");
        const savedOrder = [...this.routedOrder];
        const saved = /* @__PURE__ */ new Map();
        for (const n of rip) {
          saved.set(n, {
            prims: [...this.netRendered.get(n) ?? []],
            vias: this.plannedVias.filter((v) => v.net === n)
          });
        }
        for (const n of rip)
          this.ripupNet(n);
        const ordered = [...pendingNets].sort((na, nb) => {
          const xa = Math.max(...na.pads.map((p) => p.x));
          const xb = Math.max(...nb.pads.map((p) => p.x));
          return xa - xb;
        });
        const savedPending = /* @__PURE__ */ new Map();
        for (const net of ordered) {
          savedPending.set(net.name, {
            prims: [...this.netRendered.get(net.name) ?? []],
            vias: this.plannedVias.filter((v) => v.net === net.name),
            doneEdges: new Set(this.routedEdges.get(net.name) ?? [])
          });
        }
        for (const net of ordered) {
          if (!await this.routeNetEdges(net, "full", this.netSoft(softMain)))
            this.log(`\u6210\u7EC4\u91CD\u5E03\uFF1A${net.name} \u4ECD\u5931\u8D25`, "error");
        }
        const failedWalls = [];
        for (const n of rip) {
          const ripped = networks.find((nn) => nn.name === n);
          if (!await this.routeNetEdges(ripped, "full", this.netSoft(softMain))) {
            this.log(`\u6210\u7EC4\u91CD\u5E03\uFF1A\u91CD\u5E03 ${n} \u5931\u8D25`, "error");
            failedWalls.push(n);
          }
        }
        let unrecoverable = false;
        for (const n of failedWalls) {
          if (this.routedOrder.includes(n))
            continue;
          if (Date.now() > softMain) {
            unrecoverable = true;
            break;
          }
          const wn = networks.find((nn) => nn.name === n);
          if (wn.pads.length === 2 && await this.tryViaFallback(wn))
            continue;
          unrecoverable = true;
        }
        if (failedWalls.length && !unrecoverable) {
          this.log(`\u6210\u7EC4\u91CD\u5E03\uFF1A\u88AB\u62C6\u7F51\u7ECF\u5E95\u5C42\u515C\u5E95\u5168\u90E8\u6551\u56DE\uFF0C\u63A5\u53D7\u65B0\u5E03\u5C40\uFF08${failedWalls.join(", ")}\uFF09`, "success");
        }
        if (unrecoverable) {
          for (const net of ordered)
            this.ripupNetInternal(net.name, true);
          for (const n of rip)
            this.ripupNetInternal(n, true);
          for (const n of rip) {
            const sv = saved.get(n);
            if (sv.prims.length) {
              this.netRendered.set(n, [...sv.prims]);
              this.addRenderedToObstacles(mergePrims(sv.prims));
            }
            this.plannedVias = this.plannedVias.filter((v) => v.net !== n).concat(sv.vias);
            const nn = networks.find((x) => x.name === n);
            if (nn)
              this.markAllEdgesDone(nn);
          }
          for (const net of ordered) {
            const sp = savedPending.get(net.name);
            if (sp.prims.length) {
              this.netRendered.set(net.name, [...sp.prims]);
              this.addRenderedToObstacles(mergePrims(sp.prims));
            }
            this.routedEdges.set(net.name, new Set(sp.doneEdges));
            this.plannedVias = this.plannedVias.filter((v) => v.net !== net.name).concat(sp.vias);
          }
          for (const v of this.plannedVias) {
            if (!rip.includes(v.net) && !savedPending.has(v.net))
              continue;
            this.dynamicObstacles.push({
              id: `via${this.obstacleIdCounter++}`,
              kind: "circle",
              x: v.x,
              y: v.y,
              r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
              net: v.net,
              layer: void 0,
              group: `via:${v.net}:${v.x},${v.y}`,
              noPrune: true
            });
          }
          this.routedOrder = savedOrder;
          for (const n of rip) {
            const sv = saved.get(n);
            const nn = networks.find((x) => x.name === n);
            this.callbacks.onNetUpdate?.(
              n,
              mergePrims(sv.prims),
              sv.vias,
              sv.prims.length > 0,
              nn ? this.padProgress(nn) : void 0
            );
          }
          for (const net of ordered) {
            const sp = savedPending.get(net.name);
            this.callbacks.onNetUpdate?.(
              net.name,
              mergePrims(sp.prims),
              sp.vias,
              sp.prims.length > 0,
              this.padProgress(net)
            );
          }
        }
        pendingNets.length = 0;
      }
    }
    __phase("\u6210\u7EC4\u91CD\u5E03");
    if (!this.checkCancelled() && Date.now() <= deadline) {
      this.gridBudgetMs = Math.max(this.gridBudgetMs, Math.min(this.gridBudgetTotal * 0.4, 12e4));
      await this.gridRescuePhase(networks);
    }
    __phase("\u7F51\u683C\u62A2\u6551");
    if (!globalThis.__RB_NO_NGRID__ && !this.checkCancelled() && networks.some((n) => n.pads.length >= 2 && !this.routedOrder.includes(n.name))) {
      await this.negotiatedGridPhase(networks, this.netSoft(softMain));
      __phase("\u5168\u5C40\u534F\u5546\u7F51\u683C\u6536\u5C3E");
    }
    if (!globalThis.__RB_NO_NEG__ && !this.checkCancelled() && networks.some((n) => !this.routedOrder.includes(n.name))) {
      const pfOn = !!globalThis.__RB_PF__;
      const pfReserve = pfOn ? Number(globalThis.__RB_PF_RESERVE__) || 75e3 : 3e4;
      const negDeadline = Number.isFinite(deadline) ? deadline - pfReserve : Date.now() + 10 * 6e4;
      if (Date.now() < negDeadline)
        await this.negotiatePhase(networks, negDeadline);
      __phase("\u62E5\u6324\u534F\u5546");
    }
    if (globalThis.__RB_PF__ && !this.checkCancelled() && networks.some((n) => !this.routedOrder.includes(n.name)) && Date.now() < deadline - 25e3) {
      this.pfTentative.clear();
      if (globalThis.__RB_PF_ZONE__) {
        await this.pfZonePhase(networks, deadline - 25e3);
      } else {
        await this.pathfinderPhase(networks, deadline - 25e3);
      }
      __phase("PathFinder");
    }
    if (globalThis.__RB_OPT_TAIL__ && this.planOptions.optimize === true) {
      this.optDeadline = Math.min(deadline - 8e3, Date.now() + budgetMs * 0.15);
    }
    if (this.planOptions.optimize === true && this.routedOrder.length > 0 && !this.checkCancelled() && Date.now() <= deadline) {
      await this.optimizeRoutes(networks);
    }
    __phase("\u6700\u7EC8\u4F18\u5316");
    if (!this.checkCancelled() && Date.now() <= this.optDeadline) {
      await this.resolveContention(networks);
    }
    __phase("\u51B2\u7A81\u6D88\u9664");
    const rescueRound = async () => {
      this.repairViaClearance();
      for (const nm of [...this.droppedNets]) {
        if (this.checkCancelled() || Date.now() > this.planDeadline - 2e3)
          break;
        const dn = networks.find((n) => n.name === nm);
        if (!dn || this.routedOrder.includes(nm))
          continue;
        if (!await this.tryViaFallback(dn))
          await this.routeNetEdges(dn);
        this.sanitizeNet(nm);
      }
      this.droppedNets.clear();
      this.tailWide = true;
      if (this.planOptions.allowViaFallback !== false && !this.checkCancelled() && Date.now() <= deadline) {
        const partialNets = networks.filter((n) => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0);
        for (const net of partialNets) {
          if (this.checkCancelled())
            break;
          if (Date.now() > this.planDeadline)
            break;
          await this.routeNetEdges(net, "full", Math.min(this.planDeadline - 8e3, this.netSoft(softMain)));
        }
        const stillFailed = networks.filter((n) => !this.routedOrder.includes(n.name) && // 已部分布通的网络已保留有效走线，逐边重试时已包含过孔候选；
        // 再跑「首尾焊盘」兜底会在已有铜皮上重复叠线。
        (this.netRendered.get(n.name) ?? []).length === 0);
        for (const net of stillFailed) {
          if (this.checkCancelled())
            break;
          if (Date.now() > this.planDeadline - 8e3)
            break;
          if (!await this.tryViaSlotEviction(net, networks)) {
            await this.tryViaFallback(net);
          }
          this.sanitizeNet(net.name);
        }
      }
      this.tailWide = false;
      this.repairViaClearance(this.planDeadline - Date.now() < 15e3);
      return this.routedOrder.length;
    };
    let prevRoutedNets = -1;
    for (let rr = 0; rr < 4; rr++) {
      const rrT0 = Date.now();
      const routedNow = await rescueRound();
      this.log(`\u5C3E\u90E8\u62A2\u6551\u7B2C ${rr + 1} \u8F6E\uFF1A\u5E03\u901A ${routedNow}/${networks.length}\uFF08${Date.now() - rrT0}ms\uFF09`, "info");
      if (routedNow <= prevRoutedNets)
        break;
      prevRoutedNets = routedNow;
      if (this.checkCancelled() || Date.now() > this.planDeadline - 1e4)
        break;
    }
    if (this.droppedNets.size && !this.checkCancelled() && Date.now() < this.planDeadline - 2e3) {
      for (const nm of [...this.droppedNets]) {
        if (Date.now() > this.planDeadline - 1e3)
          break;
        const dn = networks.find((n) => n.name === nm);
        if (!dn || this.routedOrder.includes(nm))
          continue;
        const saved = {
          prims: [...this.netRendered.get(nm) ?? []],
          vias: this.plannedVias.filter((v) => v.net === nm)
        };
        this.ripupNetInternal(nm, true);
        let ok = await this.tryViaFallback(dn);
        if (!ok)
          ok = await this.routeNetEdges(dn, "full", this.planDeadline);
        this.sanitizeNet(nm);
        if (!ok && !this.routedOrder.includes(nm) && saved.prims.length) {
          this.ripupNetInternal(nm, true);
          this.netRendered.set(nm, saved.prims);
          this.addRenderedToObstacles(mergePrims(saved.prims));
          this.plannedVias = this.plannedVias.filter((v) => v.net !== nm).concat(saved.vias);
          this.markAllEdgesDone(dn);
          this.callbacks.onNetUpdate?.(
            nm,
            mergePrims(saved.prims),
            saved.vias,
            true,
            this.padProgress(dn)
          );
        }
      }
      this.droppedNets.clear();
    }
    if (globalThis.__RB_OPT_TAIL__ !== false && this.planOptions.optimize === true && !this.checkCancelled() && Date.now() < this.planDeadline - 15e3) {
      const remain = this.planDeadline - Date.now();
      this.optDeadline = Math.min(this.planDeadline - 5e3, Date.now() + remain * 0.5);
      this.log(`\u5C3E\u90E8\u4F59\u91CF ${Math.round(remain / 1e3)}s \u2192 \u5F62\u6001\u4F18\u5316`, "info");
      await this.optimizeRoutes(networks);
    }
    if (globalThis.__RB_AUDIT_FINAL__) {
      globalThis.__RB_FINAL_STATE__ = {
        vias: this.plannedVias.map((v) => ({ net: v.net, x: +v.x.toFixed(2), y: +v.y.toFixed(2), dia: v.dia })),
        v5v: (this.netRendered.get("+5V") ?? []).map((p) => p.kind === "line" ? [p.layer, +p.x1.toFixed(1), +p.y1.toFixed(1), +p.x2.toFixed(1), +p.y2.toFixed(1)] : [p.layer, "arc"]),
        netCount: this.netRendered.size
      };
    }
    this.repairViaClearance(true);
    if (this.edgeCacheStats.hit || this.edgeCacheStats.stale) {
      this.log(`\u5355\u8FB9\u590D\u7528\u7F13\u5B58\uFF1A\u547D\u4E2D ${this.edgeCacheStats.hit} \u6B21\uFF0C\u5931\u6548 ${this.edgeCacheStats.stale} \u6B21`, "info");
    }
    this.pruneDanglingFragments();
    {
      const tautened = [];
      for (const nm of [...this.netRendered.keys()]) {
        if (this.tautenNet(nm))
          tautened.push(nm);
      }
      if (tautened.length) {
        this.log(`\u6A61\u76AE\u7B4B\u62C9\u7D27\uFF1A${tautened.length} \u4E2A\u7F51\u7EDC\u5220\u9876\u70B9\u62C9\u76F4`, "info");
        for (const nm of tautened) {
          const ps = this.netRendered.get(nm) ?? [];
          this.callbacks.onNetUpdate?.(
            nm,
            mergePrims(ps),
            this.plannedVias.filter((v) => v.net === nm),
            ps.length > 0,
            void 0
          );
        }
      }
    }
    this.cosmeticPass();
    for (const nm of [...this.routedOrder]) {
      if (this.allPads.filter((p) => p.net === nm).length <= 1)
        continue;
      const ps = this.netRendered.get(nm) ?? [];
      const vs = this.plannedVias.filter((v) => v.net === nm);
      if (ps.length && this.netCopperConnected(nm, ps, vs))
        continue;
      const i = this.routedOrder.indexOf(nm);
      if (i >= 0)
        this.routedOrder.splice(i, 1);
      this.routedEdges.delete(nm);
      if (globalThis.__RB_AUDIT_COPPER__) {
        const pads = this.allPads.filter((p) => p.net === nm);
        const pdDesc = pads.slice(0, 6).map((pd) => {
          let best = 1e9, bestWhat = "";
          for (const p of ps) {
            if (p.layer !== pd.layer && pd.layer !== 12)
              continue;
            if (p.kind === "line") {
              const d = Math.min(
                Math.hypot(p.x1 - pd.x, p.y1 - pd.y),
                Math.hypot(p.x2 - pd.x, p.y2 - pd.y),
                pointSegDist(pd.x, pd.y, p.x1, p.y1, p.x2, p.y2)
              );
              if (d < best) {
                best = d;
                bestWhat = `line@(${p.x1.toFixed(0)},${p.y1.toFixed(0)})`;
              }
            }
          }
          for (const v of vs) {
            const d = Math.hypot(v.x - pd.x, v.y - pd.y);
            if (d < best) {
              best = d;
              bestWhat = "via";
            }
          }
          return `${pd.id.slice(-4)}L${pd.layer}:\u6700\u8FD1=${best.toFixed(1)}mil(${bestWhat})body=${(pd.bodyRadius || pd.radius).toFixed(1)}`;
        });
        this.log(`[\u5BA1\u8BA1\u8BCA\u65AD] ${nm}: ${pdDesc.join(" | ")}`, "warn");
      }
      this.log(`\u7EC8\u5BA1: ${nm} \u710A\u76D8\u8986\u76D6\u4E0D\u5B8C\u6574\uFF08\u51E0\u4F55\u4E0E\u8D26\u76EE\u4E0D\u7B26\uFF09\uFF0C\u964D\u7EA7\u4E3A\u5931\u8D25`, "warn");
    }
    if (globalThis.__RB_AUDIT_FINAL__) {
      const viaR = this.maxVia().dia / 2;
      for (const v of this.plannedVias) {
        for (const [name, prims] of this.netRendered) {
          if (name === v.net)
            continue;
          for (const p of prims) {
            if (p.kind !== "line")
              continue;
            const d = pointSegDist(v.x, v.y, p.x1, p.y1, p.x2, p.y2);
            const need = viaR + this.drc.trackToPadMil + this.maxW() / 2 + 1.2;
            if (d < need) {
              this.log(`[\u5BA1\u8BA1] \u8FC7\u5B54 ${v.net}(${v.x.toFixed(0)},${v.y.toFixed(0)}) \u2194 ${name} \u8D70\u7EBF \u4E2D\u5FC3\u8DDD ${d.toFixed(2)} < ${need.toFixed(2)}`, "warn");
            }
          }
        }
      }
    }
    const failed = networks.filter((n) => !this.routedOrder.includes(n.name)).map((n) => n.name);
    const partial = networks.filter((n) => !this.routedOrder.includes(n.name) && (this.netRendered.get(n.name) ?? []).length > 0).map((n) => n.name);
    return {
      nets: networks.filter((n) => (this.netRendered.get(n.name) ?? []).length > 0).map((n) => ({
        name: n.name,
        prims: mergePrims(this.netRendered.get(n.name) ?? [])
      })),
      vias: [...this.plannedVias],
      failed,
      partial,
      routedNets: [...this.routedOrder],
      logs: [...this.logs]
    };
  },
  cancel() {
    this.cancelled = true;
  },
  checkCancelled() {
    if (Date.now() > this.cutoff)
      return true;
    if (this.cancelled || this.callbacks.isCancelled?.()) {
      this.cancelled = true;
      return true;
    }
    return false;
  },
  log(message, level) {
    this.logs.push({ level, message });
    this.callbacks.onLog?.(message, level);
  },
  progress(percentage, message) {
    this.callbacks.onProgress?.(percentage, message);
  },
  /**
   * 进度百分比口径：**已整网布通的网络数 / 总网络数**。
   * 旧实现按「处理到第几个网」算（20 + index/total×55），处理完快扫后
   * 无论布通多少都显示到 75%，用户看到画布上大量飞线却显示 88%。
   */
  routedPct(networks) {
    const total = Math.max(1, networks.length);
    return Math.min(99, Math.floor(this.routedOrder.length / total * 100));
  },
  isGroundNet(name) {
    return isGroundNetName(name);
  },
  isPowerNet(name) {
    return isPowerNetName(name);
  }
};
function installPlanMethods(proto) {
  Object.assign(proto, methods);
}

// src/router/planning-engine-order.ts
var methods2 = {
  // ── 内部实现 ─────────────────────────────
  /**
   * 网络排序：布线顺序直接决定绕路总量与拓扑美观度。
   *
   * auto（默认，按 PCB 布局专业规则自动规划）分四层：
   *  0. 短小两焊盘连接 —— 可动空间最小，先布最稳（如串阻、去耦短线）；
   *  1. 一般信号 —— 区域内按 river 束状排序，同源扇出逐级向外嵌套；
   *  2. 电源（非地）—— 走线通常较宽、跨距大，放在信号之后；
   *  3. 地（GND / VSS / AGND / DGND ...）—— **永远最后布**。地网络焊盘多、
   *     覆盖全板，先布会像围墙一样把后来的信号全部封死；最后布时其余网络
   *     已经定型，地网络再沿剩余通道或底层收尾。
   *
   * 无论用户选哪种显式顺序，地网络都保持在最后 —— 这是硬约束。
   * 显式几何顺序仍可指定 river / shortest / longest / max-x / reverse，
   * 层内比较规则与 river 相同（按 minX 聚束），只是全局扫描方向不同。
   */
  /**
   * 总线束重排：识别「同向 + 同源行 + 同目标带」的两焊盘网聚成束，
   * 束内按目标横向位置排序（逃逸不交叉），大束优先置前；其余网保持
   * 原相对顺序。无束则返回 null（不重排）。
   */
  reorderByBundles(networks) {
    const PAR = 0.26;
    const SRC_BAND = 130;
    const DST_BAND = 220;
    const two = networks.filter((n) => n.pads.length === 2);
    if (two.length < 3)
      return null;
    const vecOf = (n) => {
      const dx = n.pads[1].x - n.pads[0].x, dy = n.pads[1].y - n.pads[0].y;
      const len = Math.hypot(dx, dy) || 1;
      return { dx, dy, len };
    };
    const perpOf = (p, o, dir) => ((p.x - o.x) * dir.dy - (p.y - o.y) * dir.dx) / dir.len;
    const used = /* @__PURE__ */ new Set();
    const bundles = [];
    for (const seed of two) {
      if (used.has(seed.name))
        continue;
      const sv = vecOf(seed);
      if (sv.len < 150)
        continue;
      const members = [seed];
      used.add(seed.name);
      for (const cand of two) {
        if (used.has(cand.name))
          continue;
        const cv = vecOf(cand);
        const cross = Math.abs(sv.dx * cv.dy - sv.dy * cv.dx) / (sv.len * cv.len);
        const dot = (sv.dx * cv.dx + sv.dy * cv.dy) / (sv.len * cv.len);
        if (cross > PAR || dot < 0.9)
          continue;
        if (Math.abs(perpOf(cand.pads[0], seed.pads[0], sv)) > SRC_BAND)
          continue;
        if (Math.abs(perpOf(cand.pads[1], seed.pads[1], sv)) > DST_BAND)
          continue;
        members.push(cand);
        used.add(cand.name);
      }
      if (members.length >= 3)
        bundles.push(members);
      else
        members.forEach((m) => used.delete(m.name));
    }
    if (!bundles.length)
      return null;
    for (const b of bundles) {
      const dir = vecOf(b[0]);
      b.sort((a, c) => perpOf(a.pads[1], b[0].pads[1], dir) - perpOf(c.pads[1], b[0].pads[1], dir));
    }
    bundles.sort((a, c) => c.length - a.length);
    const front = /* @__PURE__ */ new Map();
    for (const b of bundles)
      for (const m of b)
        front.set(m.name, m);
    const rest = networks.filter((n) => !front.has(n.name));
    return [...bundles.flat(), ...rest];
  },
  sortNetworks(nets) {
    const mode = this.planOptions.netOrder ?? "auto";
    const span = (n) => {
      const edges = this.computeMST(n.pads);
      let total = 0;
      for (const [i, j] of edges)
        total += Math.hypot(n.pads[i].x - n.pads[j].x, n.pads[i].y - n.pads[j].y);
      return total;
    };
    const allX = nets.flatMap((n) => n.pads.map((p) => p.x));
    const allY = nets.flatMap((n) => n.pads.map((p) => p.y));
    const boardDiag = allX.length ? Math.hypot(Math.max(...allX) - Math.min(...allX), Math.max(...allY) - Math.min(...allY)) : 0;
    const shortLimit = boardDiag * 0.22;
    const keyed = nets.map((n) => {
      const xs = n.pads.map((p) => p.x);
      const len = span(n);
      const ground = this.isGroundNet(n.name);
      const power = !ground && this.isPowerNet(n.name);
      let tier;
      if (mode === "auto") {
        tier = ground ? 3 : power ? 2 : n.pads.length === 2 && len <= shortLimit ? 0 : 1;
      } else {
        tier = ground ? 3 : this.planOptions.powerNetsFirst !== false && power ? 0 : 1;
      }
      return {
        net: n,
        minX: Math.min(...xs),
        maxX: Math.max(...xs),
        len,
        tier,
        ground
      };
    });
    keyed.sort((a, b) => {
      if (a.tier !== b.tier)
        return a.tier - b.tier;
      switch (mode) {
        case "longest":
          return b.len - a.len;
        case "shortest":
          return a.len - b.len;
        case "max-x":
          return b.maxX - a.maxX;
        case "reverse":
          return b.maxX - a.maxX || b.minX - a.minX;
        case "river":
        case "auto":
        default:
          return a.minX - b.minX || a.maxX - b.maxX;
      }
    });
    const rowCount = mode === "auto" || mode === "river" ? this.prioritizeRowInteriorPads(keyed) : 0;
    if (globalThis.__RB_ROW_FIRST__ && (mode === "auto" || mode === "river")) {
      const isRowNet = (k) => {
        if (k.tier >= 2)
          return false;
        return k.net.pads.some((p) => {
          const r = this.rowInfo.get(p.id);
          return !!r && r.gap <= 47;
        });
      };
      keyed.sort((a, b) => a.tier - b.tier || (isRowNet(b) ? 0 : 1) - (isRowNet(a) ? 0 : 1));
    }
    if (mode === "auto") {
      const count = (t) => keyed.filter((k) => k.tier === t).length;
      this.log(
        `\u81EA\u52A8\u89C4\u5212\uFF1A\u77ED\u8FDE\u63A5 ${count(0)} \u2192 \u4E00\u822C\u4FE1\u53F7 ${count(1)} \u2192 \u7535\u6E90 ${count(2)} \u2192 \u5730 ${count(3)}` + (count(3) ? "\uFF08\u5730\u7F51\u7EDC\u6700\u540E\u5E03\uFF0C\u907F\u514D\u5148\u5E03\u5C01\u8DEF\uFF09" : ""),
        "info"
      );
      if (rowCount)
        this.log(`\u5E76\u6392\u710A\u76D8\uFF1A${rowCount} \u4E2A\u7F51\u7EDC\u6539\u4E3A\u4E2D\u95F4\u710A\u76D8\u4F18\u5148\u51FA\u7EBF`, "info");
    }
    return keyed.map((k) => k.net);
  },
  /**
   * 检测共线焊盘排，并把排内网络按「中间 → 两端」重排。
   *
   * 返回被重排的网络数量（0 表示没有检测到并排焊盘）。
   * 同层级的网络才会互相换位，避免把地/电源提前。
   */
  prioritizeRowInteriorPads(keyed) {
    const pads = keyed.flatMap((k) => k.net.pads);
    if (pads.length < 3)
      return 0;
    const rowScore = /* @__PURE__ */ new Map();
    const parent = /* @__PURE__ */ new Map();
    const find = (x) => {
      let r = x;
      while (parent.get(r) !== void 0 && parent.get(r) !== r)
        r = parent.get(r);
      while (parent.get(x) !== void 0 && parent.get(x) !== x) {
        const nx = parent.get(x);
        parent.set(x, r);
        x = nx;
      }
      return r;
    };
    const union = (a, b) => {
      if (!parent.has(a))
        parent.set(a, a);
      if (!parent.has(b))
        parent.set(b, b);
      const ra = find(a), rb = find(b);
      if (ra !== rb)
        parent.set(ra, rb);
    };
    const markRow = (run, crossAxis, gap) => {
      if (run.length < 3)
        return;
      if (new Set(run.map((p) => p.net)).size < 2)
        return;
      const mid = (run.length - 1) / 2;
      const rdx = crossAxis === "x" ? 1 : 0;
      const rdy = crossAxis === "y" ? 1 : 0;
      run.forEach((p, i) => {
        const t = 1 - Math.abs(i - mid) / Math.max(mid, 1);
        rowScore.set(p.net, Math.max(rowScore.get(p.net) ?? 0, t));
        this.rowInfo.set(p.id, { dx: rdx, dy: rdy, gap, depth: t });
        if (!parent.has(p.net))
          parent.set(p.net, p.net);
        if (i > 0)
          union(run[0].net, p.net);
      });
    };
    const scanRows = (axis) => {
      const cross = axis === "x" ? "y" : "x";
      const sorted = [...pads].sort((a, b) => a[axis] - b[axis]);
      const aligned = [];
      let clusterCoord = Number.NaN;
      const flushCluster = () => {
        if (aligned.length < 3)
          return;
        const runPads = [...aligned].sort((a, b) => a[cross] - b[cross]);
        const gaps = [];
        for (let i = 1; i < runPads.length; i++) {
          gaps.push(runPads[i][cross] - runPads[i - 1][cross]);
        }
        const medianGap = [...gaps].sort((a, b) => a - b)[Math.floor(gaps.length / 2)];
        let run = [runPads[0]];
        for (let i = 1; i < runPads.length; i++) {
          const gap = runPads[i][cross] - runPads[i - 1][cross];
          if (gap > medianGap * 1.8 + 2 || gap < medianGap * 0.4) {
            markRow(run, cross, medianGap);
            run = [];
          }
          run.push(runPads[i]);
        }
        markRow(run, cross, medianGap);
      };
      for (const p of sorted) {
        if (Number.isNaN(clusterCoord)) {
          clusterCoord = p[axis];
        } else if (p[axis] - clusterCoord > 4) {
          flushCluster();
          aligned.length = 0;
          clusterCoord = p[axis];
        }
        aligned.push(p);
      }
      flushCluster();
    };
    scanRows("x");
    scanRows("y");
    if (rowScore.size < 2)
      return 0;
    let moved = 0;
    const components = /* @__PURE__ */ new Map();
    for (const name of rowScore.keys()) {
      const root = find(name);
      let set = components.get(root);
      if (!set) {
        set = /* @__PURE__ */ new Set();
        components.set(root, set);
      }
      set.add(name);
    }
    const byInteriority = (a, b) => {
      const s = (rowScore.get(b.net.name) ?? 0) - (rowScore.get(a.net.name) ?? 0);
      return globalThis.__RB_ROW_EDGE_FIRST__ ? -s : s;
    };
    for (const members of components.values()) {
      const signalSlots = [];
      const powerSlots = [];
      keyed.forEach((k, i) => {
        if (!members.has(k.net.name))
          return;
        if (k.tier <= 1)
          signalSlots.push(i);
        else if (k.tier === 2)
          powerSlots.push(i);
      });
      for (const slots of [signalSlots, powerSlots]) {
        if (slots.length < 2)
          continue;
        const ordered = slots.map((i) => keyed[i]).sort(byInteriority);
        slots.forEach((slot, i) => {
          keyed[slot] = ordered[i];
        });
        moved += slots.length;
      }
    }
    return moved;
  },
  /** Prim MST：网络内连接顺序 */
  computeMST(pads) {
    const n = pads.length;
    if (n < 2)
      return [];
    const inMST = new Array(n).fill(false);
    const minDist = new Array(n).fill(Number.POSITIVE_INFINITY);
    const minFrom = new Array(n).fill(-1);
    minDist[0] = 0;
    const edges = [];
    const xPen = globalThis.__RB_NO_XPEN__ ? 0 : this.drc ? this.maxVia().dia : 24;
    const smdSide = (p) => p.padType === "smd" && (p.layer === 1 || p.layer === 2);
    for (let iter = 0; iter < n; iter++) {
      let u = -1;
      for (let i = 0; i < n; i++) {
        if (!inMST[i] && (u === -1 || minDist[i] < minDist[u]))
          u = i;
      }
      inMST[u] = true;
      if (minFrom[u] !== -1)
        edges.push([minFrom[u], u]);
      for (let v = 0; v < n; v++) {
        if (inMST[v])
          continue;
        const d = Math.hypot(pads[u].x - pads[v].x, pads[u].y - pads[v].y) + (smdSide(pads[u]) && smdSide(pads[v]) && pads[u].layer !== pads[v].layer ? xPen : 0);
        if (d < minDist[v]) {
          minDist[v] = d;
          minFrom[v] = u;
        }
      }
    }
    return edges;
  },
  /** 校验模式：用同一谓词的「索引路径」与「线性路径」各算一遍，不一致立即抛错 */
  verified(what, fn) {
    const cnt = globalThis.__RB_VERIFY_COUNT__ ??= {};
    cnt[what] = (cnt[what] ?? 0) + 1;
    this.verifying.add(what);
    let fast;
    try {
      fast = fn();
    } finally {
      this.verifying.delete(what);
    }
    const was = this.verifyLinear;
    this.verifyLinear = true;
    let lin;
    try {
      lin = fn();
    } finally {
      this.verifyLinear = was;
    }
    if (fast !== lin)
      throw new Error(`[RB_VERIFY_INDEX] ${what}: indexed=${String(fast)} linear=${String(lin)}`);
    return fast;
  },
  /**
   * 焊盘级飞线进度。
   *
   * 「已布线焊盘」= 该焊盘在 MST 上的每条飞线都已布通（不再有飞线残留）；
   * 多焊盘网络上只连了一部分的焊盘不计入，避免出现「100% 但仍有飞线」。
   */
  padProgress(net, edges = this.computeMST(net.pads)) {
    const done = this.routedEdges.get(net.name) ?? /* @__PURE__ */ new Set();
    const degree = new Array(net.pads.length).fill(0);
    const doneDegree = new Array(net.pads.length).fill(0);
    for (const [si, di] of edges) {
      degree[si]++;
      degree[di]++;
      const key = `${net.pads[si].id}->${net.pads[di].id}`;
      if (done.has(key)) {
        doneDegree[si]++;
        doneDegree[di]++;
      }
    }
    let routed = 0;
    for (let i = 0; i < net.pads.length; i++) {
      if (doneDegree[i] >= degree[i])
        routed++;
    }
    return { total: net.pads.length, routed };
  },
  /**
   * 布一个网络的全部 MST 连接（纯规划；单条失败不再丢弃整网已布部分）。
   *
   * mode：
   *  - 'quick'：线段级快扫 —— 每条边只试最便宜的单层直连（两级走廊在
   *    同一次求解里），失败立即放弃此边，绝不烧退避/换层链。全网先扫完
   *    一遍收割「一布就通」的边（用户策略：先完成能完成的，不追求单网
   *    完整再下一网）。
   *  - 'full'：完整链（边界候选退避 + 底层 + 过孔换层候选），收尾轮用。
   */
  /** 单网限时：取「阶段软截止」与「本网起算 netCapMs」的较早者。0/负数表示不限（调试） */
  netSoft(soft) {
    const cap = typeof process !== "undefined" ? Number(process.env.__RB_NETCAP__) : NaN;
    const ms = Number.isFinite(cap) ? cap : this.netCapMs;
    return ms > 0 ? Math.min(soft, Date.now() + ms) : soft;
  }
};
function installOrderMethods(proto) {
  Object.assign(proto, methods2);
}

// src/router/spatial-index.ts
var DEFAULT_CELL = 40;
var MAX_CELLS_PER_ITEM = 400;
var KEY_OFF = 1 << 15;
var KEY_MUL = 1 << 16;
function cellKey(ix, iy) {
  return (ix + KEY_OFF) * KEY_MUL + (iy + KEY_OFF);
}
var SpatialGrid = class {
  cell;
  cells = /* @__PURE__ */ new Map();
  /** id → [minx,miny,maxx,maxy,layer(-1=all)] */
  boxes = /* @__PURE__ */ new Map();
  /** 不入格的条目（非有限 / 超大）：每次查询逐个按盒判定 */
  always = /* @__PURE__ */ new Set();
  /** 查询去重戳（id 按非负整数使用） */
  stamps = new Int32Array(64);
  stampNo = 0;
  constructor(cell = DEFAULT_CELL) {
    this.cell = cell > 0 ? cell : DEFAULT_CELL;
  }
  get size() {
    return this.boxes.size;
  }
  has(id) {
    return this.boxes.has(id);
  }
  clear() {
    this.cells.clear();
    this.boxes.clear();
    this.always.clear();
  }
  range(min, max) {
    const a = Math.floor(min / this.cell), b = Math.floor(max / this.cell);
    if (a < -KEY_OFF + 1 || b > KEY_OFF - 2)
      return null;
    return [a, b];
  }
  /** 插入条目；同 id 已存在则先移除（等价于替换） */
  insert(id, minx, miny, maxx, maxy, layer) {
    if (this.boxes.has(id))
      this.remove(id);
    if (!(Number.isFinite(minx) && Number.isFinite(miny) && Number.isFinite(maxx) && Number.isFinite(maxy))) {
      minx = miny = -Infinity;
      maxx = maxy = Infinity;
    }
    this.boxes.set(id, [minx, miny, maxx, maxy, layer === void 0 ? -1 : layer]);
    const rx = Number.isFinite(minx) && Number.isFinite(maxx) ? this.range(minx, maxx) : null;
    const ry = Number.isFinite(miny) && Number.isFinite(maxy) ? this.range(miny, maxy) : null;
    if (!rx || !ry || (rx[1] - rx[0] + 1) * (ry[1] - ry[0] + 1) > MAX_CELLS_PER_ITEM) {
      this.always.add(id);
      return;
    }
    for (let ix = rx[0]; ix <= rx[1]; ix++) {
      for (let iy = ry[0]; iy <= ry[1]; iy++) {
        const k = cellKey(ix, iy);
        const b = this.cells.get(k);
        if (b)
          b.push(id);
        else
          this.cells.set(k, [id]);
      }
    }
  }
  remove(id) {
    const box = this.boxes.get(id);
    if (!box)
      return false;
    this.boxes.delete(id);
    if (this.always.delete(id))
      return true;
    const rx = this.range(box[0], box[2]), ry = this.range(box[1], box[3]);
    for (let ix = rx[0]; ix <= rx[1]; ix++) {
      for (let iy = ry[0]; iy <= ry[1]; iy++) {
        const k = cellKey(ix, iy);
        const b = this.cells.get(k);
        if (!b)
          continue;
        const p = b.indexOf(id);
        if (p >= 0) {
          b[p] = b[b.length - 1];
          b.pop();
        }
        if (b.length === 0)
          this.cells.delete(k);
      }
    }
    return true;
  }
  /**
   * 返回包围盒与 [minx,maxx]×[miny,maxy] 相交（闭区间）且层兼容的条目 id。
   * 返回顺序未定义；需要原始顺序时用 querySorted。
   */
  query(minx, miny, maxx, maxy, layer, out = []) {
    if (this.always.size) {
      for (const id of this.always) {
        const bx = this.boxes.get(id);
        if (bx[2] < minx || bx[0] > maxx || bx[3] < miny || bx[1] > maxy)
          continue;
        if (layer !== void 0 && bx[4] !== -1 && bx[4] !== layer)
          continue;
        out.push(id);
      }
    }
    if (!(minx <= maxx) || !(miny <= maxy)) {
      if (!Number.isFinite(minx) || !Number.isFinite(maxx) || !Number.isFinite(miny) || !Number.isFinite(maxy)) {
        return this.queryAll(minx, miny, maxx, maxy, layer, out);
      }
      return out;
    }
    const rx = this.range(minx, maxx), ry = this.range(miny, maxy);
    if (!rx || !ry || (rx[1] - rx[0] + 1) * (ry[1] - ry[0] + 1) > this.cells.size + 64) {
      return this.queryAll(minx, miny, maxx, maxy, layer, out);
    }
    const sn = ++this.stampNo;
    for (let ix = rx[0]; ix <= rx[1]; ix++) {
      for (let iy = ry[0]; iy <= ry[1]; iy++) {
        const b = this.cells.get(cellKey(ix, iy));
        if (!b)
          continue;
        for (let i = 0; i < b.length; i++) {
          const id = b[i];
          if (id >= this.stamps.length) {
            const ns = new Int32Array(Math.max(id + 1, this.stamps.length * 2));
            ns.set(this.stamps);
            this.stamps = ns;
          }
          if (this.stamps[id] === sn)
            continue;
          this.stamps[id] = sn;
          const bx = this.boxes.get(id);
          if (bx[2] < minx || bx[0] > maxx || bx[3] < miny || bx[1] > maxy)
            continue;
          if (layer !== void 0 && bx[4] !== -1 && bx[4] !== layer)
            continue;
          out.push(id);
        }
      }
    }
    return out;
  }
  /** 同 query，但按 id 升序返回（用于「首个违规者」依赖遍历顺序的场合） */
  querySorted(minx, miny, maxx, maxy, layer) {
    const r = this.query(minx, miny, maxx, maxy, layer);
    r.sort((a, b) => a - b);
    return r;
  }
  /** 全表回退（查询盒超出键空间时） */
  queryAll(minx, miny, maxx, maxy, layer, out) {
    const seen = new Set(out);
    for (const [id, bx] of this.boxes) {
      if (seen.has(id))
        continue;
      if (bx[2] < minx || bx[0] > maxx || bx[3] < miny || bx[1] > maxy)
        continue;
      if (layer !== void 0 && bx[4] !== -1 && bx[4] !== layer)
        continue;
      out.push(id);
    }
    return out;
  }
};
function obstacleBox(o) {
  const r = Math.abs(o.r) + 0.05;
  if (o.kind === "capsule") {
    const x1 = o.x1 ?? o.x, y1 = o.y1 ?? o.y;
    const x2 = o.x2 ?? x1, y2 = o.y2 ?? y1;
    return [
      Math.min(o.x, x1, x2) - r,
      Math.min(o.y, y1, y2) - r,
      Math.max(o.x, x1, x2) + r,
      Math.max(o.y, y1, y2) + r
    ];
  }
  return [o.x - r, o.y - r, o.x + r, o.y + r];
}
var ObstacleIndex = class _ObstacleIndex {
  grid;
  list;
  length;
  constructor(list, cell = DEFAULT_CELL) {
    this.list = list;
    this.length = list.length;
    this.grid = new SpatialGrid(cell);
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (!o)
        continue;
      const b = obstacleBox(o);
      this.grid.insert(i, b[0], b[1], b[2], b[3]);
    }
  }
  /** 候选障碍（盒相交，层不过滤）；顺序未定义 */
  near(minx, miny, maxx, maxy) {
    const ids = this.grid.query(minx, miny, maxx, maxy);
    const out = new Array(ids.length);
    for (let i = 0; i < ids.length; i++)
      out[i] = this.list[ids[i]];
    return out;
  }
  static cache = /* @__PURE__ */ new WeakMap();
  /** 取（或建）数组的缓存索引；长度变化即重建 */
  static of(list) {
    const hit = _ObstacleIndex.cache.get(list);
    if (hit && hit.length === list.length)
      return hit;
    const idx = new _ObstacleIndex(list);
    _ObstacleIndex.cache.set(list, idx);
    return idx;
  }
};

// src/router/planning-engine-geo.ts
var methods3 = {
  /** 焊盘 → 障碍圆群（不含指定网络的焊盘） */
  /**
   * 板框层内部圈线甄别：板框层折线统一按「阻挡所有层 + 走廊不剪枝」收集，
   * 这对外轮廓是正确的，但拼版 V-CUT / 网格填充线也会落在板框层 ——
   * 它们横贯板面、首尾顶到板边，把板面切成互不连通的条带，任何跨条带
   * 网络都无解（实测某拼版工程 0% 布通）。布线以整份工程为一张板，
   * 内部切割线不是电气障碍：只保留贴着整体包围盒边缘的圈（真外轮廓），
   * 内部圈丢弃。纯外轮廓的板一个圈都不会丢，零行为差异。
   */
  triageBoardObstacles(obs) {
    const board = obs.filter((o) => o.group === "board");
    if (!board.length)
      return obs;
    let mnx = Infinity, mxx = -Infinity, mny = Infinity, mxy = -Infinity;
    for (const o of board) {
      mnx = Math.min(mnx, o.x - o.r);
      mxx = Math.max(mxx, o.x + o.r);
      mny = Math.min(mny, o.y - o.r);
      mxy = Math.max(mxy, o.y + o.r);
    }
    const BAND = 60;
    const bw = mxx - mnx, bh = mxy - mny;
    if (globalThis.__RB_DROP_CUTOUTS__ === true) {
      const kept = obs.filter((o) => {
        if (o.group !== "board")
          return true;
        const de = Math.min(o.x - mnx, mxx - o.x, o.y - mny, mxy - o.y);
        return de <= BAND;
      });
      if (kept.length < obs.length) {
        this.log(`\u677F\u6846\u5C42\u5185\u90E8\u5708\u7EBF ${obs.length - kept.length} \u5904\u975E\u5916\u8F6E\u5ED3\uFF0C\u6309\u975E\u7535\u6C14\u969C\u788D\u5FFD\u7565\uFF08\u62FC\u7248/V-CUT \u7EBF\uFF09`, "info");
      }
      return kept;
    }
    const internal = [];
    const keep = new Array(obs.length).fill(true);
    for (let i = 0; i < obs.length; i++) {
      const o = obs[i];
      if (o.group !== "board")
        continue;
      const de = Math.min(o.x - mnx, mxx - o.x, o.y - mny, mxy - o.y);
      if (de <= BAND)
        continue;
      internal.push({ o, idx: i });
    }
    if (internal.length) {
      const parent = new Int32Array(internal.length);
      for (let i = 0; i < parent.length; i++)
        parent[i] = i;
      const find = (x) => {
        let r = x;
        while (parent[r] !== r)
          r = parent[r];
        let c = x;
        while (parent[c] !== c) {
          const p = parent[c];
          parent[c] = r;
          c = p;
        }
        return r;
      };
      const uni = (a, b) => {
        const ra = find(a), rb = find(b);
        if (ra !== rb)
          parent[ra] = rb;
      };
      for (let i = 0; i < internal.length; i++) {
        for (let j = i + 1; j < internal.length; j++) {
          const a = internal[i].o, b = internal[j].o;
          if (Math.hypot(a.x - b.x, a.y - b.y) <= a.r + b.r + 10)
            uni(i, j);
        }
      }
      const clusters = /* @__PURE__ */ new Map();
      for (let i = 0; i < internal.length; i++) {
        const r = find(i);
        const o = internal[i].o;
        let c = clusters.get(r);
        if (!c) {
          c = { minx: Infinity, maxx: -Infinity, miny: Infinity, maxy: -Infinity, members: [] };
          clusters.set(r, c);
        }
        c.minx = Math.min(c.minx, o.x - o.r);
        c.maxx = Math.max(c.maxx, o.x + o.r);
        c.miny = Math.min(c.miny, o.y - o.r);
        c.maxy = Math.max(c.maxy, o.y + o.r);
        c.members.push(internal[i].idx);
      }
      let dropped = 0;
      for (const c of clusters.values()) {
        const spansBoard = c.maxx - c.minx > bw * 0.6 || c.maxy - c.miny > bh * 0.6;
        if (spansBoard) {
          for (const idx of c.members)
            keep[idx] = false;
          dropped += c.members.length;
        }
      }
      if (dropped) {
        this.log(`\u677F\u6846\u5C42\u5185\u90E8\u5708\u7EBF ${dropped} \u5904\u8DE8\u677F\uFF08\u62FC\u7248/V-CUT \u7EBF\uFF09\uFF0C\u6309\u975E\u7535\u6C14\u969C\u788D\u5FFD\u7565\uFF1B\u5176\u4F59 ${internal.length - dropped} \u5904\u5185\u90E8\u5F00\u69FD\u4FDD\u7559`, "info");
      }
    }
    return obs.filter((_, i) => keep[i]);
  },
  padObstacles(pads, excludeNet) {
    const hit = this.padObstacleCache.get(excludeNet);
    if (hit)
      return hit;
    const out = [];
    let id = 0;
    const drc = this.drc;
    const infl = drc.trackToPadMil + traceWidthForNet(drc, excludeNet) / 2 + 0.3;
    for (const p of pads) {
      if (p.net === excludeNet)
        continue;
      const layer = p.layer === 12 ? void 0 : p.layer;
      const group = `pad:${p.net}:${p.x},${p.y}`;
      const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
      const shape = {
        pad: cached?.pad ?? ["ELLIPSE", p.radius * 2, p.radius * 2],
        hole: cached?.hole ?? (p.holeDiameter > 0 ? ["ROUND", p.holeDiameter] : null),
        rotation: cached?.rotation ?? p.rotation ?? 0,
        holeRotation: cached?.holeRotation ?? 0
      };
      for (const c of padShapeToCircles(shape)) {
        out.push({
          id: `p${id++}`,
          kind: "circle",
          x: p.x + c.x,
          y: p.y + c.y,
          r: c.r + infl,
          net: p.net,
          layer,
          group,
          ...c.blockerOnly ? { blockerOnly: true } : {}
        });
      }
      const holeD = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0) || p.holeDiameter || 0;
      if (holeD > 0) {
        out.push({
          id: `h${id++}`,
          kind: "circle",
          x: p.x,
          y: p.y,
          r: holeD / 2 + Math.max(drc.trackToPadMil, 6) + 0.3,
          net: p.net,
          layer: void 0,
          group,
          blockerOnly: true
        });
      }
    }
    this.padObstacleCache.set(excludeNet, out);
    return out;
  },
  /** 点到焊盘铜皮的有符号距离（内部为负），用于过孔落点校验 */
  padCopperDistance(pad, x, y) {
    return padShapeDistance(this.padDistInfo(pad).shape, x - pad.x, y - pad.y);
  },
  /**
   * padCopperDistance 的形状对象 + 钻孔直径（viaExactBad 同口径）的记忆化：
   * 原实现每次调用都 toFixed×2 拼键 + 建对象，过孔扫描每候选点 × 每焊盘都要付一次。
   * 键 = 焊盘对象；坐标/旋转/半径与 padShapes 引用任一变化即失效（padShapes 只在
   * 规划入口整体替换，从不原地改写）。
   */
  padDistInfo(pad) {
    let m = this.padDistMemo;
    if (!m || m.src !== this.padShapes) {
      m = { src: this.padShapes, map: /* @__PURE__ */ new WeakMap() };
      this.padDistMemo = m;
    }
    const hit = m.map.get(pad);
    if (hit && hit.x === pad.x && hit.y === pad.y && hit.rot === pad.rotation && hit.radius === pad.radius)
      return hit;
    const key = `${pad.x.toFixed(2)},${pad.y.toFixed(2)}`;
    const cached = this.padShapes[key];
    const shape = {
      pad: cached?.pad ?? ["ELLIPSE", pad.radius * 2, pad.radius * 2],
      hole: cached?.hole ?? null,
      rotation: cached?.rotation ?? pad.rotation ?? 0,
      holeRotation: cached?.holeRotation ?? 0
    };
    const cachedHole = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0);
    const info = {
      x: pad.x,
      y: pad.y,
      rot: pad.rotation,
      radius: pad.radius,
      shape,
      holeD: (pad.holeDiameter ?? 0) || cachedHole
    };
    m.map.set(pad, info);
    return info;
  },
  /**
   * 过孔落点 → 全部焊盘的精确间距校验（直通孔在顶层/底层都有铜皮）。
   *
   *  - 异网焊盘：过孔铜环到焊盘铜皮 ≥ Track↔Pad DRC 间距，避免贴边违规；
   *  - 同网焊盘：默认同样要求过孔铜环完全离开焊盘铜皮（不允许焊盘打孔）；
   *    只有显式开启 allowViaInPad 后才放开同网焊盘。
   *
   * 这里按焊盘真实形状（矩形/椭圆/旋转）计算，而不是障碍圆近似，
   * 避免矩形焊盘角部被圆群低估后过孔压进隔壁焊盘。
   */
  /** 查询点 3×3 邻域格内的焊盘（viaPadClear 的空间索引） */
  nearPads(x, y) {
    const cs = this.PAD_GRID_CELL;
    const gx = Math.floor(x / cs), gy = Math.floor(y / cs);
    const seen = /* @__PURE__ */ new Set();
    const out = [];
    for (let i = gx - 1; i <= gx + 1; i++) {
      for (let j = gy - 1; j <= gy + 1; j++) {
        const b = this.padGrid.get(`${i},${j}`);
        if (!b)
          continue;
        for (const p of b) {
          if (seen.has(p.id))
            continue;
          seen.add(p.id);
          out.push(p);
        }
      }
    }
    return out;
  },
  /**
   * 焊盘外形的外接半对角线（对任意旋转的保守上界）。
   * ⚠ 必须与 padCopperDistance 同一口径读 padShapes 缓存：形状字段缺失的
   * 焊盘 p.radius 回退成 32×34 半值（~17mil），而邻近缓存会把真实长盘形状
   * （LED/LCD 连接器 300mil）补给 padCopperDistance —— 用 p.radius 做预筛/
   * 入格时，长盘远端对过孔校验整块隐形（实测过孔放到距 LED2/LCD4 焊盘
   * 17.94mil 处放置放行、终检才被拆，网降级失败）。
   */
  padHalfExtent(p) {
    let half = Math.max(p.radius, p.bodyRadius ?? 0, p.holeDiameter / 2);
    const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
    const sh = cached?.pad;
    if (Array.isArray(sh)) {
      if (sh[0] === "POLYGON") {
        const r = polygonToRect(sh);
        if (r)
          half = Math.max(half, Math.hypot(r.w, r.h) / 2);
      } else {
        const w = Number(sh[1]) || 0;
        const h = Number(sh[2]) || 0;
        if (w > 0 && h > 0)
          half = Math.max(half, Math.hypot(w, h) / 2);
      }
    }
    const hd = Math.max(Number(cached?.hole?.[1]) || 0, Number(cached?.hole?.[2]) || 0);
    if (hd > 0)
      half = Math.max(half, hd / 2);
    const slot = slotCoverHalfExtents({ pad: sh ?? [], hole: cached?.hole ?? null, holeRotation: cached?.holeRotation ?? 0 });
    if (slot)
      half = Math.max(half, Math.hypot(slot.hx, slot.hy));
    return half;
  },
  /** padHalfExtent 的记忆化版本：viaPadClear 每候选点 × 每焊盘都要调用，
   * 形状查找/开方成本不可忽略（焊盘静态，整轮缓存有效） */
  padExtentOf(p) {
    const key = p.index ?? -1;
    if (key >= 0) {
      const hit = this.padExtentCache.get(key);
      if (hit !== void 0)
        return hit;
    }
    const e = this.padHalfExtent(p);
    if (key >= 0)
      this.padExtentCache.set(key, e);
    return e;
  },
  /**
   * 焊盘可落线层：TH（layer 12 / padType th）双层；SMD 只能自己的层。
   * 网格求解必须按它限制起点/终点的层，否则顶层 SMD 会直接生成没有
   * 过孔的底层走线（EDA 判「底层导线未打孔 → 断网」）。
   */
  padLayers(p) {
    if (p.layer === 12 || p.padType === "th")
      return this.hasBottomLayer ? [1, 2] : [1];
    if (p.layer === 2 && this.hasBottomLayer)
      return [2];
    return [1];
  },
  /** 焊盘禁孔半径（via-in-pad 关闭时）：过孔中心必须离焊盘铜皮 ≥ viaR + trackToPad */
  padViaKeepout(p) {
    if (this.allowViaInPad)
      return 0;
    const viaR = this.maxVia().dia / 2;
    return this.padHalfExtent(p) + viaR + this.drc.trackToPadMil + 0.5;
  },
  /**
   * 网格求解的焊盘解禁圆：覆盖焊盘整条铜皮（形状缓存里的圆群），
   * 不是只解禁中心一个小圆。长焊盘（0.5mm 排的 45×10mil 竖条）用中心
   * 圆解禁时，起点会被左右邻盘的净距圈困在 12mil 的「口袋」里，
   * A* 只能弹出个位数节点（case12 实测 pops=8）。
   */
  padReleases(p, cell) {
    const cached = this.padShapes[`${p.x.toFixed(2)},${p.y.toFixed(2)}`];
    const shape = {
      pad: cached?.pad ?? ["ELLIPSE", p.radius * 2, p.radius * 2],
      hole: cached?.hole ?? null,
      rotation: cached?.rotation ?? p.rotation ?? 0,
      holeRotation: cached?.holeRotation ?? 0
    };
    let circles = padShapeToCircles(shape);
    if (!circles.length)
      circles = [{ x: 0, y: 0, r: p.bodyRadius || p.radius }];
    if (circles.length > 12) {
      const step = Math.ceil(circles.length / 12);
      circles = circles.filter((_, i) => i % step === 0);
    }
    const rr = 1;
    const out = circles.map((c) => ({ x: p.x + c.x, y: p.y + c.y, r: c.r + rr }));
    out.push({ x: p.x, y: p.y, r: 6 });
    return out;
  },
  /** 网格求解的过孔额外净空（与 viaObstacleClear / viaPadClear 同口径） */
  gridViaExtras() {
    const viaR = this.maxVia().dia / 2;
    const halfW = this.maxW() / 2;
    return {
      viaExtraMil: viaR - halfW + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) - this.drc.trackToTrackMil + VIA_WALL_EXTRA - 0.1,
      // 与 viaPadClear 的口径对齐：pad 障碍 = 铜皮 + tp + halfW + 0.3，
      // viaPadClear 要求 铜皮 + viaR + tp + 1.2 → 额外补 viaR-halfW+0.9
      //（旧值 +0.1 少 0.8mil，网格放过、viaPadClear 判死，case12 SD_CMD 实锤）。
      viaExtraPadMil: viaR - halfW + 0.9
    };
  },
  /** allPads 的包围盒网格（+ 带孔焊盘列表）；allPads / padShapes 引用或长度变化即重建 */
  padClearIndex() {
    const c = this.padClearCache;
    if (c && c.pads === this.allPads && c.len === this.allPads.length && c.shapes === this.padShapes)
      return c;
    const grid = new SpatialGrid(64);
    const holePads = [];
    for (let i = 0; i < this.allPads.length; i++) {
      const p = this.allPads[i];
      const ext = Math.max(this.padExtentOf(p), p.radius, p.bodyRadius ?? 0);
      grid.insert(i, p.x - ext, p.y - ext, p.x + ext, p.y + ext);
      const holeD = this.padDistInfo(p).holeD;
      if (holeD > 0)
        holePads.push({ pd: p, holeD });
    }
    const n = { pads: this.allPads, len: this.allPads.length, shapes: this.padShapes, grid, holePads };
    this.padClearCache = n;
    return n;
  },
  padsNearPoint(x, y, reach) {
    const ids = this.padClearIndex().grid.query(x - reach, y - reach, x + reach, y + reach);
    const out = new Array(ids.length);
    for (let i = 0; i < ids.length; i++)
      out[i] = this.allPads[ids[i]];
    return out;
  },
  viaPadClear(x, y, viaR, netName) {
    if (globalThis.__RB_VERIFY_INDEX__ && !this.verifyLinear && !this.verifying.has("viaPadClear")) {
      return this.verified("viaPadClear", () => this.viaPadClear(x, y, viaR, netName));
    }
    const drc = this.drc;
    const need0 = viaR + drc.trackToPadMil + 1;
    const cand = this.verifyLinear ? this.allPads : this.padsNearPoint(x, y, need0);
    for (const p of cand) {
      if (p.layer !== 1 && p.layer !== 2 && p.layer !== 12 && p.padType !== "th")
        continue;
      const sameNet = p.net === netName;
      if (sameNet && this.allowViaInPad)
        continue;
      const maxExtent = Math.max(this.padExtentOf(p), p.radius, p.bodyRadius ?? 0);
      if (Math.hypot(p.x - x, p.y - y) - maxExtent > need0)
        continue;
      const d = this.padCopperDistance(p, x, y);
      const need = sameNet ? viaR + 4 : viaR + drc.trackToPadMil + 1.2;
      if (d < need)
        return false;
    }
    return true;
  },
  /**
   * 焊盘终端：出线候选点的几何依据。
   *  - 铜皮轮廓（圆群）由焊盘形状推出，用于确定各方向的出线边界
   *  - 长焊盘的长轴方向作为常规出线方向（额外候选）
   */
  padTerminal(pad) {
    const cached = this.padShapes[`${pad.x.toFixed(2)},${pad.y.toFixed(2)}`];
    const shape = {
      pad: cached?.pad ?? ["ELLIPSE", pad.radius * 2, pad.radius * 2],
      hole: cached?.hole ?? (pad.holeDiameter > 0 ? ["ROUND", pad.holeDiameter] : null),
      rotation: cached?.rotation ?? 0,
      holeRotation: cached?.holeRotation ?? 0
    };
    const outline = padShapeToCircles(shape);
    const em = padExitModel(pad.x, pad.y, shape, { x: 1, y: 0 });
    return {
      x: pad.x,
      y: pad.y,
      net: pad.net,
      outline: outline.length ? outline : [{ x: 0, y: 0, r: Math.max(1, pad.bodyRadius || pad.radius) }],
      axisX: em ? em.axisX : void 0,
      axisY: em ? em.axisY : void 0
    };
  },
  /** 逃逸通道预约已废弃：新算法由最短路自行决定出线方向 */
  /** 过孔 → 动态障碍（两层通挡；半径与主管线过孔入账同式） */
  viaObstacleOf(v) {
    return {
      id: `via${this.obstacleIdCounter++}`,
      kind: "circle",
      x: v.x,
      y: v.y,
      r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
      net: v.net,
      layer: void 0,
      group: `via:${v.net}:${v.x},${v.y}`,
      noPrune: true
    };
  },
  /** 渲染图元 → 动态障碍（端点圆可绕行 + 沿线阻挡） */
  addRenderedToObstacles(prims) {
    const drc = this.drc;
    const maxHalfW = maxTraceWidth(drc) / 2;
    for (const pr of prims) {
      const r = traceWidthForNet(drc, pr.net) / 2 + drc.trackToTrackMil + maxHalfW + 0.1;
      const group = `trk:${this.obstacleIdCounter++}`;
      if (pr.kind === "line") {
        this.dynamicObstacles.push(...buildPolylineObstacle(
          [{ x: pr.x1, y: pr.y1 }, { x: pr.x2, y: pr.y2 }],
          r,
          pr.net,
          pr.layer,
          group
        ));
      } else {
        const nSeg = Math.max(2, Math.ceil(Math.abs(pr.sweep) / 0.35));
        const dTheta = pr.sweep / nSeg;
        const bulge = pr.r * (1 - Math.cos(Math.abs(dTheta) / 2));
        const rr = r + bulge;
        let px = pr.cx + pr.r * Math.cos(pr.startAngle);
        let py = pr.cy + pr.r * Math.sin(pr.startAngle);
        this.dynamicObstacles.push({ id: `dw${this.obstacleIdCounter++}`, kind: "circle", x: px, y: py, r, net: pr.net, layer: pr.layer, group });
        for (let sIdx = 1; sIdx <= nSeg; sIdx++) {
          const a = pr.startAngle + pr.sweep * sIdx / nSeg;
          const nx = pr.cx + pr.r * Math.cos(a);
          const ny = pr.cy + pr.r * Math.sin(a);
          this.dynamicObstacles.push({
            id: `db${this.obstacleIdCounter++}`,
            kind: "circle",
            x: nx,
            y: ny,
            r: rr,
            net: pr.net,
            layer: pr.layer,
            group,
            blockerOnly: true,
            bulge
          });
          px = nx;
          py = ny;
        }
        this.dynamicObstacles.push({ id: `dw${this.obstacleIdCounter++}`, kind: "circle", x: px, y: py, r, net: pr.net, layer: pr.layer, group });
        this.dynamicObstacles.push({
          id: `do${this.obstacleIdCounter++}`,
          kind: "circle",
          x: pr.cx,
          y: pr.cy,
          r: pr.r + rr,
          net: pr.net,
          layer: pr.layer,
          group,
          soft: true
        });
      }
    }
    const rank = (o) => o.soft ? 2 : o.blockerOnly ? 1 : 0;
    const uniq = /* @__PURE__ */ new Map();
    for (const o of this.dynamicObstacles) {
      if (!o || !Number.isFinite(o.x) || !Number.isFinite(o.y) || !Number.isFinite(o.r))
        continue;
      const key = `${o.layer ?? ""}|${o.net ?? ""}|${o.x.toFixed(1)}|${o.y.toFixed(1)}|${o.r.toFixed(2)}${o.forceBlock ? "|f" : ""}`;
      const prev = uniq.get(key);
      if (!prev || rank(o) < rank(prev))
        uniq.set(key, o);
    }
    this.dynamicObstacles = [...uniq.values()];
  },
  /** 当前层障碍全集（静态 + 其它网络焊盘 [+ 动态]） */
  layerObstacles(netName, layer, includeDynamic) {
    const obs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, netName),
      ...includeDynamic ? this.dynamicObstacles : []
    ];
    return obs.filter((o) => o.layer === void 0 || o.layer === layer);
  }
};
function installGeoMethods(proto) {
  Object.assign(proto, methods3);
}

// src/router/edge-router.ts
var UNIFORM_DIRS = 8;
var DEFAULT_MARGIN_MIL = 0.05;
function rayExitDistance(outline, ux, uy) {
  let best = 0;
  for (const c of outline) {
    const along = c.x * ux + c.y * uy;
    const perp = c.x * uy - c.y * ux;
    const d2 = c.r * c.r - perp * perp;
    if (d2 < 0)
      continue;
    const t = along + Math.sqrt(d2);
    if (t > best)
      best = t;
  }
  return best;
}
function buildExitCandidates(pad, toward, marginMil = DEFAULT_MARGIN_MIL) {
  const dirs = [];
  for (let k = 0; k < UNIFORM_DIRS; k++) {
    const a = k * Math.PI / (UNIFORM_DIRS / 2);
    dirs.push([Math.cos(a), Math.sin(a)]);
  }
  if (pad.axisX !== void 0 && pad.axisY !== void 0) {
    dirs.push([pad.axisX, pad.axisY], [-pad.axisX, -pad.axisY]);
  }
  const dx = toward.x - pad.x, dy = toward.y - pad.y;
  const dl = Math.hypot(dx, dy);
  if (dl > 1e-6)
    dirs.push([dx / dl, dy / dl]);
  const out = [];
  const seen = /* @__PURE__ */ new Set();
  for (const [ux, uy] of dirs) {
    const key = `${Math.round(ux * 1e3)},${Math.round(uy * 1e3)}`;
    if (seen.has(key))
      continue;
    seen.add(key);
    const t = rayExitDistance(pad.outline, ux, uy);
    if (t <= 1e-6)
      continue;
    const len = t + marginMil;
    out.push({ x: pad.x + ux * len, y: pad.y + uy * len, dirX: ux, dirY: uy, length: len });
  }
  return out;
}
function buildPadKeepout(pad, layer) {
  return pad.outline.map((c, i) => ({
    id: `ko${i}:${pad.x.toFixed(1)},${pad.y.toFixed(1)}`,
    kind: "circle",
    x: pad.x + c.x,
    y: pad.y + c.y,
    r: c.r,
    net: pad.net,
    layer,
    group: `ko:${pad.net}:${pad.x.toFixed(1)},${pad.y.toFixed(1)}`,
    blockerOnly: true,
    forceBlock: true,
    noPrune: true
  }));
}
function stubFeasible(pad, x2, y2, obstacles, net, index) {
  const dx = x2 - pad.x, dy = y2 - pad.y;
  const len = Math.hypot(dx, dy);
  if (len < 1e-9)
    return true;
  const ux = dx / len, uy = dy / len;
  const exit = rayExitDistance(pad.outline, ux, uy) - 0.5;
  const rayInterval = (cx, cy, r) => {
    const wx = cx - pad.x, wy = cy - pad.y;
    const b = wx * ux + wy * uy;
    const c2 = wx * wx + wy * wy - r * r;
    let t0, t1;
    if (c2 < 0) {
      t0 = 0;
      t1 = b + Math.sqrt(Math.max(0, b * b - c2));
    } else {
      const disc = b * b - c2;
      if (disc < 0)
        return null;
      const sq = Math.sqrt(disc);
      t0 = b - sq;
      t1 = b + sq;
    }
    if (t1 < 0 || t0 > len)
      return null;
    t0 = Math.max(0, t0);
    t1 = Math.min(len, t1);
    return t1 - t0 < 0.01 ? null : [t0, t1];
  };
  const sx0 = Math.min(pad.x, x2) - 1e-6, sx1 = Math.max(pad.x, x2) + 1e-6;
  const sy0 = Math.min(pad.y, y2) - 1e-6, sy1 = Math.max(pad.y, y2) + 1e-6;
  const scan = (list) => {
    for (const o of list) {
      if (o.soft)
        continue;
      if (o.net === net)
        continue;
      if (o.forceBlock)
        continue;
      const r = o.r - 0.02;
      if (o.kind !== "capsule") {
        const ar = Math.abs(r);
        if (o.x + ar < sx0 || o.x - ar > sx1 || o.y + ar < sy0 || o.y - ar > sy1)
          continue;
        const iv = rayInterval(o.x, o.y, r);
        if (iv && iv[1] > exit)
          return false;
        continue;
      }
      const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
      const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
      const segLen = Math.hypot(ox2 - ox1, oy2 - oy1);
      const steps = Math.min(64, Math.max(1, Math.ceil(segLen / Math.max(0.9 * r, 0.5))));
      for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const iv = rayInterval(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, r);
        if (iv && iv[1] > exit)
          return false;
      }
    }
    return true;
  };
  if (!index)
    return scan(obstacles);
  const res = scan(index.near(sx0, sy0, sx1, sy1));
  if (globalThis.__RB_VERIFY_INDEX__) {
    const cnt = globalThis.__RB_VERIFY_COUNT__ ??= {};
    cnt.stubFeasible = (cnt.stubFeasible ?? 0) + 1;
  }
  if (globalThis.__RB_VERIFY_INDEX__ && res !== scan(obstacles)) {
    throw new Error(`[RB_VERIFY_INDEX] stubFeasible mismatch pad(${pad.x},${pad.y})->(${x2},${y2}) idx=${res}`);
  }
  return res;
}
function filletJoin(a, b, radius) {
  if (radius <= 0)
    return null;
  if (a.kind !== "line" || b.kind !== "line")
    return null;
  const f = fanoutFillet(
    { x1: a.x1, y1: a.y1, x2: a.x2, y2: a.y2 },
    { x1: b.x1, y1: b.y1, x2: b.x2, y2: b.y2 },
    radius
  );
  return f ? f.prims : null;
}
function primsLength(prims) {
  let total = 0;
  for (const p of prims) {
    if (p.kind === "line")
      total += Math.hypot(p.x2 - p.x1, p.y2 - p.y1);
    else
      total += Math.abs(p.sweep) * p.r;
  }
  return total;
}
async function routePadEdge(src, dst, obstacles, net, opts = {}) {
  const expands = opts.expands ?? [150, 500];
  const margin = opts.marginMil ?? DEFAULT_MARGIN_MIL;
  const allSrc = buildExitCandidates(src, dst, margin);
  const allDst = buildExitCandidates(dst, src, margin);
  const srcCands = allSrc.filter((c) => stubFeasible(src, c.x, c.y, obstacles, net));
  const dstCands = allDst.filter((c) => stubFeasible(dst, c.x, c.y, obstacles, net));
  if (!srcCands.length || !dstCands.length)
    return { ok: false, prims: [], length: 0 };
  const keepouts = [...buildPadKeepout(src), ...buildPadKeepout(dst)];
  const routeObs = [...obstacles, ...keepouts];
  const res = await routeBetweenEndpoints(
    srcCands.map((c) => ({ x: c.x, y: c.y, cost: c.length })),
    dstCands.map((c) => ({ x: c.x, y: c.y, cost: c.length })),
    routeObs,
    net,
    expands,
    opts.budgetMs,
    { x: src.x, y: src.y },
    { x: dst.x, y: dst.y },
    opts.isCancelled
  );
  if (!res.ok || !res.src || !res.dst)
    return { ok: false, prims: [], length: 0 };
  const srcCand = srcCands.find((c) => c.x === res.src.x && c.y === res.src.y) ?? srcCands[0];
  const dstCand = dstCands.find((c) => c.x === res.dst.x && c.y === res.dst.y) ?? dstCands[0];
  const stubIn = { kind: "line", x1: src.x, y1: src.y, x2: srcCand.x, y2: srcCand.y };
  const stubOut = { kind: "line", x1: dstCand.x, y1: dstCand.y, x2: dst.x, y2: dst.y };
  const path = res.prims.slice();
  const plain = [stubIn, ...path, stubOut];
  const prims = [];
  const R = opts.filletRadiusMil ?? 0;
  if (path.length) {
    const head = filletJoin(stubIn, path[0], R);
    if (head) {
      prims.push(head[0], head[1]);
      path[0] = head[2];
    } else {
      prims.push(stubIn);
    }
    const last = path[path.length - 1];
    const tail = filletJoin(last, stubOut, R);
    if (tail) {
      prims.push(...path.slice(0, -1), tail[0], tail[1], tail[2]);
    } else {
      prims.push(...path, stubOut);
    }
  } else {
    prims.push(stubIn, stubOut);
  }
  let finalPrims = prims;
  if (R > 0 && prims.length !== plain.length) {
    const legal = await validatePrimsAgainst(prims, obstacles, net);
    if (!legal)
      finalPrims = plain;
  }
  return { ok: true, prims: finalPrims, length: primsLength(finalPrims) };
}

// src/router/wasm-grid.ts
var current3 = null;
function getGridWasm() {
  return current3;
}
var gridStats = {
  calls: 0,
  ok: 0,
  ms: 0,
  cells: 0,
  maxCellsSeen: 0,
  capped: 0,
  rasterMs: 0,
  astarMs: 0,
  byCell: {}
};
async function gridRoute(req) {
  const __t0 = Date.now();
  try {
    const wa = getGridWasm();
    const wres = wa ? wa.solve(req) : null;
    const res = wres ?? {
      ok: false,
      prims: [],
      vias: [],
      cell: req.cell ?? 8,
      debug: "wasm-grid-unavailable"
    };
    gridStats.calls++;
    if (res.ok)
      gridStats.ok++;
    return res;
  } finally {
    gridStats.ms += Date.now() - __t0;
  }
}

// src/router/planning-engine-route.ts
var methods4 = {
  /**
   * 布网入口：把本动作的截止时间挂到 cutoff 上，求解器内部的
   * checkCancelled() 才能及时退出（否则单条边里的十几个候选会连跑几分钟，
   * 单网限时形同虚设 —— 实测 F407 30 分钟预算下一轮仍烧 1320s）。
   */
  async routeNetEdges(net, mode = "full", softDeadline) {
    const prev = this.cutoff;
    this.cutoff = softDeadline ?? this.planDeadline;
    const __t0 = Date.now();
    try {
      return await this.routeNetEdgesInner(net, mode, softDeadline);
    } finally {
      this.cutoff = prev;
      if (globalThis.__RB_PROFILE__) {
        this.log(`[prof] ${net.name} ${mode} ${Date.now() - __t0}ms pads=${net.pads.length}`, "info");
      }
    }
  },
  async routeNetEdgesInner(net, mode = "full", softDeadline) {
    const drc = this.drc;
    const edgeDeadline = softDeadline ?? this.planDeadline;
    const __vb = typeof process !== "undefined" ? Number(process.env.__RB_VIABREADTH__) : NaN;
    this.viaBreadth = Number.isFinite(__vb) && __vb > 0 ? __vb : this.tailWide ? 12 : 8;
    const edges = this.computeMST(net.pads);
    const edgeKey = (si, di) => `${net.pads[si].id}->${net.pads[di].id}`;
    const done = this.routedEdges.get(net.name) ?? /* @__PURE__ */ new Set();
    const attemptRendered = [];
    const attemptVias = [];
    const work = edges.map(([si, di]) => ({ si, di, key: edgeKey(si, di) }));
    let altQueued = false;
    for (let wi = 0; ; wi++) {
      if (wi >= work.length) {
        if (altQueued || mode !== "full" || globalThis.__RB_NO_ALT_ENDPOINT__)
          break;
        altQueued = true;
        work.push(...this.altEndpointItems(net, edges, done, edgeKey));
        if (wi >= work.length)
          break;
      }
      if (this.checkCancelled() || Date.now() > edgeDeadline)
        return false;
      if (Date.now() > edgeDeadline)
        return false;
      const { si, di, key } = work[wi];
      if (done.has(key))
        continue;
      const src = net.pads[si], dst = net.pads[di];
      const routingLayer = getRoutingLayer(src, dst);
      const srcLayer = src.layer === 12 ? routingLayer : src.layer;
      const dstLayer = dst.layer === 12 ? routingLayer : dst.layer;
      const crossLayerSmd = src.padType === "smd" && dst.padType === "smd" && (src.layer === 1 || src.layer === 2) && (dst.layer === 1 || dst.layer === 2) && src.layer !== dst.layer;
      let rendered = null;
      const edgeVias = [];
      const cacheKey = `${net.name}|${src.id}|${dst.id}|${routingLayer}`;
      if (!crossLayerSmd) {
        const hit = this.edgeSoloCache.get(cacheKey);
        if (hit) {
          if (this.countPadViolations(hit, net.name) === 0 && this.primsClearOfDynamic(hit, net.name)) {
            rendered = hit.map((p) => ({ ...p }));
            this.edgeCacheStats.hit++;
          } else {
            this.edgeCacheStats.stale++;
          }
        }
      }
      if (!rendered) {
        if (mode === "quick") {
          if (crossLayerSmd && !this.allowViaInPad)
            continue;
          if (globalThis.__RB_MAZE_SWEEP__) {
            const g = await this.mazeSweepEdge(src, dst, net.name);
            if (g) {
              rendered = g.prims;
              edgeVias.push(...g.vias);
            } else if (!globalThis.__RB_MAZE_FALLBACK__) {
              continue;
            }
          }
          if (!rendered)
            rendered = await this.directEdgeRoute(
              src,
              dst,
              net.name,
              routingLayer,
              void 0,
              !globalThis.__RB_SWEEP_FULL__,
              this.sweepEdgeBudget
            );
          if (!rendered)
            continue;
        } else if (crossLayerSmd && !this.allowViaInPad) {
          const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
          if (viaCand) {
            rendered = viaCand.prims;
            edgeVias.push(...viaCand.vias);
          }
        } else {
          if (!globalThis.__RB_NO_DIRECT_FIRST__ && srcLayer === dstLayer && this.directLineClear(src, dst, routingLayer, net.name)) {
            rendered = [{ kind: "line", net: net.name, layer: routingLayer, x1: src.x, y1: src.y, x2: dst.x, y2: dst.y }];
            if (globalThis.__RB_PROFILE__)
              this.log(`[prof] ${net.name}: \u76F4\u8FDE\u5FEB\u5224\u547D\u4E2D ${src.id}\u2192${dst.id}`, "info");
          }
          if (!rendered && (!globalThis.__RB_NO_GRID_PRIMARY__ || globalThis.__RB_GRID_ONLY__)) {
            const g = await this.gridFallbackEdge(src, dst, net.name);
            if (g) {
              rendered = g.prims;
              edgeVias.push(...g.vias);
            }
          }
          if (!rendered && !globalThis.__RB_GRID_ONLY__) {
            let topSolution = await this.directEdgeRoute(src, dst, net.name, routingLayer) ?? await this.candidateEdgeRoute(src, dst, net.name, routingLayer);
            rendered = topSolution;
            const srcRow = this.rowInfo.get(src.id);
            if (srcRow && srcRow.depth > 0.4) {
              const hugsRow = !rendered || this.exitHugsRow(rendered[0], src, srcRow);
              if (hugsRow) {
                const stubSol = await this.rowEscapeRoute(src, dst, srcRow, net.name, routingLayer);
                if (stubSol && (!rendered || renderedLength(stubSol) < renderedLength(rendered) * 1.35 + 20)) {
                  topSolution = stubSol;
                  rendered = stubSol;
                }
              }
            }
            const lb = Math.hypot(dst.x - src.x, dst.y - src.y);
            const topDetoured = rendered !== null && renderedLength(rendered) > lb * 1.55;
            if ((!rendered || topDetoured) && routingLayer === 1 && this.hasBottomLayer) {
              let altPrims = null;
              let altVias = [];
              if (bottomCapable(src) && bottomCapable(dst)) {
                altPrims = await this.directEdgeRoute(src, dst, net.name, 2) ?? await this.candidateEdgeRoute(src, dst, net.name, 2);
              } else {
                const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
                if (viaCand) {
                  altPrims = viaCand.prims;
                  altVias = viaCand.vias;
                }
              }
              if (altPrims && (!rendered || renderedLength(altPrims) < renderedLength(rendered) - 50)) {
                rendered = altPrims;
                edgeVias.push(...altVias);
              }
            }
            if (!rendered && this.hasBottomLayer && globalThis.__RB_GRID_GATE__) {
              const g = await this.gridFallbackEdge(src, dst, net.name);
              if (g) {
                rendered = g.prims;
                edgeVias.push(...g.vias);
              }
            }
            if (!rendered && this.hasBottomLayer) {
              const viaCand = await this.viaEdgeCandidate(src, dst, net.name, attemptRendered);
              if (viaCand) {
                rendered = viaCand.prims;
                edgeVias.push(...viaCand.vias);
              }
            }
            if (rendered && srcLayer !== dstLayer) {
              const vs = this.netVia(net.name);
              const dia = vs.dia;
              const hole = vs.hole;
              if (!this.viaPadClear(dst.x, dst.y, dia / 2, net.name) || this.viaExactBad(dst.x, dst.y, net.name, dia / 2, hole)) {
                rendered = null;
                edgeVias.length = 0;
              } else {
                edgeVias.push({ net: net.name, x: dst.x, y: dst.y, dia, hole });
              }
            }
          }
        }
      }
      if (!rendered && mode !== "quick") {
        const g = await this.gridFallbackEdge(src, dst, net.name);
        if (g) {
          rendered = g.prims;
          edgeVias.push(...g.vias);
        }
      }
      if (!rendered) {
        if (globalThis.__RB_BLOCKERS__)
          this.logEdgeBlockers(src, dst, net.name);
        this.log(`\u7F51\u7EDC ${net.name}: ${src.id}(${src.x.toFixed(0)},${src.y.toFixed(0)}) \u2192 ${dst.id}(${dst.x.toFixed(0)},${dst.y.toFixed(0)}) \u672A\u627E\u5230\u8DEF\u5F84`, "warn");
        continue;
      }
      if (!this.primsClearOfDynamic(rendered, net.name)) {
        this.log(`\u7F51\u7EDC ${net.name}: ${src.id}\u2192${dst.id} \u63D0\u4EA4\u4E92\u68C0\u53D1\u73B0\u95F4\u8DDD\u8FDD\u89C4\uFF0C\u5F03\u7528\u672C\u8FB9`, "warn");
        continue;
      }
      if (!edgeVias.length && rendered.length <= 64) {
        this.edgeSoloCache.set(cacheKey, rendered.map((p) => ({ ...p })));
      }
      attemptRendered.push(...rendered);
      attemptVias.push(...edgeVias);
      this.plannedVias.push(...edgeVias);
      for (const v of edgeVias) {
        this.dynamicObstacles.push({
          id: `via${this.obstacleIdCounter++}`,
          kind: "circle",
          x: v.x,
          y: v.y,
          r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
          net: net.name,
          layer: void 0,
          group: `via:${net.name}:${v.x},${v.y}`,
          noPrune: true
        });
      }
      if (work[wi].alt)
        this.log(`\u7F51\u7EDC ${net.name}: \u6362\u7AEF\u70B9\u5907\u9009 ${src.id}\u2192${dst.id} \u5E03\u901A\uFF08\u4EE3\u66FF ${key}\uFF09`, "info");
      done.add(key);
    }
    this.routedEdges.set(net.name, done);
    const complete = edges.every(([si, di]) => done.has(edgeKey(si, di)));
    if (attemptRendered.length || attemptVias.length) {
      const bad = attemptRendered.filter((p) => p.layer === void 0);
      if (bad.length) {
        this.log(`\u7F51\u7EDC ${net.name}: ${bad.length} \u4E2A\u65E0\u5C42\u56FE\u5143\u88AB\u62E6\u622A\uFF08\u6784\u9020\u7F3A\u9677\uFF0C\u52FF\u63D0\u4EA4\uFF09`, "warn");
        for (const p of bad)
          attemptRendered.splice(attemptRendered.indexOf(p), 1);
        if (!attemptRendered.length) {
          const vset = new Set(attemptVias);
          this.plannedVias = this.plannedVias.filter((v) => !vset.has(v));
          const vkeys = new Set(attemptVias.map((v) => `via:${net.name}:${v.x},${v.y}`));
          this.dynamicObstacles = this.dynamicObstacles.filter((o) => !vkeys.has(o.group ?? ""));
          this.routedEdges.set(net.name, done);
          return false;
        }
      }
      const mergedEdge = this.smoothCorners(mergePrims(attemptRendered), net.name);
      const rds = this.netRendered.get(net.name) ?? [];
      rds.push(...mergedEdge);
      this.netRendered.set(net.name, rds);
      this.addRenderedToObstacles(mergedEdge);
      if (this.dynamicObstacles.some((o) => o.group === `lane:${net.name}`)) {
        this.dynamicObstacles = this.dynamicObstacles.filter((o) => o.group !== `lane:${net.name}`);
      }
    }
    if (complete && !this.routedOrder.includes(net.name))
      this.routedOrder.push(net.name);
    this.sanitizeNet(net.name);
    const prims = mergePrims(this.netRendered.get(net.name) ?? []);
    this.callbacks.onNetUpdate?.(
      net.name,
      prims,
      this.plannedVias.filter((v) => v.net === net.name),
      prims.length > 0,
      this.padProgress(net, edges)
    );
    this.log(
      complete ? `\u7F51\u7EDC ${net.name} \u5E03\u7EBF\u5B8C\u6210\uFF08${edges.length} \u6761\u8FDE\u63A5\uFF0C${prims.length} \u6BB5\u56FE\u5F62\uFF09` : `\u7F51\u7EDC ${net.name} \u90E8\u5206\u8FDE\u63A5\u5931\u8D25\uFF08\u5DF2\u5E03 ${done.size}/${edges.length} \u6761\uFF0C\u4FDD\u7559\u6709\u6548\u8D70\u7EBF\uFF09`,
      complete ? "success" : "warn"
    );
    return complete;
  },
  /**
   * 换端点备选：MST 边 (si,di) 只是「把 si 所在分量与 di 所在分量连起来」的
   * 一个代表 —— 任何一对 (a∈分量(si), b∈分量(di)) 连通都等价。MST 按直线距离
   * 选端点，不知道端点能否出线：实测 clock-pcb3 的 LCD 网，排阻中间引脚只有
   * 朝板边一个出口，MST 却要求它再引一条 2300mil 的长线去板另一侧（要掉头
   * 穿过同排引脚出线），而同网板边双面焊盘（已与引脚连通）的底层孪生盘到
   * 对侧底层孪生盘可以纯底层直走。这里按 已完成边 求分量，为每条未完成
   * 边取至多 2 对最近备选（同层优先：跨层 SMD 对加一个过孔直径罚分；长度
   * 不超过原边 1.5 倍 + 100mil），交给同一条标准求解链。
   */
  altEndpointItems(net, edges, done, edgeKey) {
    const n = net.pads.length;
    if (n < 3)
      return [];
    const par = Array.from({ length: n }, (_, i) => i);
    const find = (i) => {
      while (par[i] !== i) {
        par[i] = par[par[i]];
        i = par[i];
      }
      return i;
    };
    for (const [a, b] of edges)
      if (done.has(edgeKey(a, b)))
        par[find(a)] = find(b);
    const xPen = this.netVia(net.name).dia;
    const smdSide = (p) => p.padType === "smd" && (p.layer === 1 || p.layer === 2);
    const out = [];
    for (const [si, di] of edges) {
      const key = edgeKey(si, di);
      if (done.has(key))
        continue;
      const ra = find(si), rb = find(di);
      if (ra === rb)
        continue;
      const base = Math.hypot(net.pads[si].x - net.pads[di].x, net.pads[si].y - net.pads[di].y);
      const cands = [];
      for (let a = 0; a < n; a++) {
        if (find(a) !== ra)
          continue;
        for (let b = 0; b < n; b++) {
          if (find(b) !== rb || a === si && b === di)
            continue;
          const pa = net.pads[a], pb = net.pads[b];
          const d = Math.hypot(pa.x - pb.x, pa.y - pb.y);
          if (d > base * 1.5 + 100)
            continue;
          cands.push({
            a,
            b,
            cost: d + (smdSide(pa) && smdSide(pb) && pa.layer !== pb.layer ? xPen : 0),
            // 与原边共用端点的备选排后：失败的往往正是那个端点（出线被封）
            shared: a === si || b === di
          });
        }
      }
      cands.sort((p, q) => Number(p.shared) - Number(q.shared) || p.cost - q.cost);
      for (const c of cands.slice(0, 2))
        out.push({ si: c.a, di: c.b, key, alt: true });
    }
    return out;
  },
  /**
   * 网格抢救阶段：对每个仍有缺失边的网络，逐边用网格 A* 再试一次。
   *
   * 设计要点（实测教训）：网格求解的代价是「光栅化 + A*」，若放在
   * routeNetEdges 的重试链里，同一条边会在每轮重试中反复光栅化，
   * 大板上直接把整轮预算顶穿（F407 实测 30 分钟预算跑出 40 分钟 CPU）。
   * 因此改为**一次性**：每条缺失边最多尝试一次，且受 gridBudgetMs 约束。
   */
  async gridRescuePhase(networks) {
    const __gdbg = !!globalThis.__RB_GRID_DEBUG__;
    if (__gdbg)
      this.log(`[grid-debug] \u62A2\u6551\u5165\u53E3 budget=${Math.round(this.gridBudgetMs / 1e3)}s routed=${this.routedOrder.length} nets=${networks.length}`, "info");
    let __tried = 0, __ok = 0;
    for (const net of networks) {
      if (this.checkCancelled())
        break;
      if (this.gridBudgetMs <= 0)
        break;
      if (Date.now() > this.planDeadline - 5e3)
        break;
      if (this.routedOrder.includes(net.name))
        continue;
      const edges = this.computeMST(net.pads);
      const done = this.routedEdges.get(net.name) ?? /* @__PURE__ */ new Set();
      const missing = edges.filter(([si, di]) => !done.has(`${net.pads[si].id}->${net.pads[di].id}`));
      if (__gdbg)
        this.log(`[grid-debug] ${net.name} edges=${edges.length} done=${done.size} missing=${missing.length}`, "info");
      if (!missing.length)
        continue;
      let rescued = 0;
      for (const [si, di] of missing) {
        if (this.checkCancelled() || this.gridBudgetMs <= 0)
          break;
        const src = net.pads[si], dst = net.pads[di];
        if (__gdbg)
          __tried++;
        const g = await this.gridFallbackEdge(src, dst, net.name);
        if (!g)
          continue;
        if (__gdbg)
          __ok++;
        if (!this.primsClearOfDynamic(g.prims, net.name))
          continue;
        const rds = this.netRendered.get(net.name) ?? [];
        const smoothG = this.smoothCorners(mergePrims(g.prims), net.name);
        rds.push(...smoothG);
        this.netRendered.set(net.name, rds);
        this.addRenderedToObstacles(smoothG);
        this.plannedVias.push(...g.vias);
        for (const v of g.vias) {
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: v.net,
            layer: void 0,
            group: `via:${v.net}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        done.add(`${src.id}->${dst.id}`);
        rescued++;
      }
      if (rescued) {
        this.routedEdges.set(net.name, done);
        const complete = edges.every(([si, di]) => done.has(`${net.pads[si].id}->${net.pads[di].id}`));
        if (complete && !this.routedOrder.includes(net.name))
          this.routedOrder.push(net.name);
        this.sanitizeNet(net.name);
        this.callbacks.onNetUpdate?.(
          net.name,
          mergePrims(this.netRendered.get(net.name) ?? []),
          this.plannedVias.filter((v) => v.net === net.name),
          true,
          this.padProgress(net, edges)
        );
        if (complete)
          this.log(`\u7F51\u7EDC ${net.name} \u7531\u7F51\u683C\u62A2\u6551\u5E03\u901A`, "success");
      }
    }
    if (__gdbg)
      this.log(`[grid-debug] \u62A2\u6551\u7ED3\u675F tried=${__tried} ok=${__ok} budget=${Math.round(this.gridBudgetMs / 1e3)}s`, "info");
  },
  /**
   * 图元 ↔ 静态障碍（板框/禁布/既有走线）的精确净距：中心线距离 ≥ o.r + 0.4
   * （与互检同口径）。胶囊按线段–线段真实距离（不是只量两个端点：长胶囊中段
   * 被横穿也要拦下）；圆弧按弦折线（弦垂 ≤ 0.02mil，计入阈值）。
   * 返回违规描述，合法返回 null。
   */
  primsStaticViolation(prims, netName) {
    const segs = [];
    for (const p of prims) {
      if (p.kind === "line") {
        segs.push([p.x1, p.y1, p.x2, p.y2, p.layer, 0]);
        continue;
      }
      const r = Math.abs(p.r ?? 0), a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
      const sag = 0.02;
      const step = r > sag ? 2 * Math.acos(1 - sag / r) : Math.PI;
      const n = Math.max(1, Math.ceil(Math.abs(sw) / step));
      let px = (p.cx ?? 0) + r * Math.cos(a0), py = (p.cy ?? 0) + r * Math.sin(a0);
      for (let k = 1; k <= n; k++) {
        const a = a0 + sw * k / n;
        const nx = (p.cx ?? 0) + r * Math.cos(a), ny = (p.cy ?? 0) + r * Math.sin(a);
        segs.push([px, py, nx, ny, p.layer, sag]);
        px = nx;
        py = ny;
      }
    }
    for (const [ax, ay, bx, by, layer, sag] of segs) {
      for (const o of this.staticObstacles) {
        if (o.soft || o.net && o.net === netName)
          continue;
        if (o.layer !== void 0 && o.layer !== layer)
          continue;
        const need = o.r + 0.4 + sag;
        if (o.kind === "capsule") {
          const cx1 = o.x1 ?? o.x, cy1 = o.y1 ?? o.y, cx2 = o.x2 ?? o.x, cy2 = o.y2 ?? o.y;
          if (Math.max(cx1, cx2) + need < Math.min(ax, bx) || Math.min(cx1, cx2) - need > Math.max(ax, bx) || Math.max(cy1, cy2) + need < Math.min(ay, by) || Math.min(cy1, cy2) - need > Math.max(ay, by))
            continue;
          if (segSegDist(ax, ay, bx, by, cx1, cy1, cx2, cy2) < need)
            return `\u9759\u6001\u969C\u788D ${o.group ?? ""}`;
        } else {
          if (o.x + need < Math.min(ax, bx) || o.x - need > Math.max(ax, bx) || o.y + need < Math.min(ay, by) || o.y - need > Math.max(ay, by))
            continue;
          if (pointSegDist(o.x, o.y, ax, ay, bx, by) < need)
            return `\u9759\u6001\u969C\u788D ${o.group ?? ""}`;
        }
      }
    }
    return null;
  },
  /**
   * 全局协商网格收尾（negotiated-grid.ts）。
   *
   * 顺序撕毁 / 拥挤协商都是「一次挪一个网」：引脚被邻网斜线封死、板边孪生盘
   * 各要一个过孔这类局面，必须几个网同时让位才有解。这里把剩余失败网（残段
   * 撕掉、整网重布）放到整板统一网格上做 PathFinder 协商；已布网的真实几何是
   * 可付罚分穿越的禁区，被穿越者升级为参与者一起重布，其余网几何逐字不动。
   *
   * 净距规则全部从引擎自己的提交口径换算（互检 r+0.4、viaExactBad、
   * viaObstacleClear、viaPadClear），产出的折线/过孔再逐网过同一套精确检查
   * 才提交；不过检的网不留假布通（撕掉 → 普通 routeNetEdges → 仍失败就失败）。
   * 整阶段快照，布通网数下降则整体回滚。
   */
  async negotiatedGridPhase(networks, softDeadline) {
    const pending = networks.filter((n) => n.pads.length >= 2 && !this.routedOrder.includes(n.name));
    if (!pending.length)
      return;
    const drc = this.drc;
    const w = maxTraceWidth(drc), tt = drc.trackToTrackMil, tp = drc.trackToPadMil;
    const h2h = drc.holeToHoleMil ?? 12;
    const viaSz0 = this.maxVia();
    const viaDia = viaSz0.dia, viaR = viaDia / 2, viaHole = viaSz0.hole;
    const maxTT = Math.max(tt, tp);
    const viaExtra = viaR - w / 2;
    const trkObsR = w + tt + 0.1;
    const viaObsR = viaR + maxTT + w / 2 + VIA_WALL_EXTRA;
    const viaVsObs = (r) => r + viaExtra + Math.max(0, tp - tt) + VIA_WALL_EXTRA;
    const rules = {
      trkTrk: trkObsR + 0.4,
      // 互检 o.r + 0.4
      trkPad: tp + w / 2 + 0.2,
      // 互检焊盘精确距离
      trkHoleExtra: Math.max(tp, 6) + w / 2 + 0.2,
      // 互检钻孔
      trkVia: Math.max(viaObsR + 0.4, viaVsObs(trkObsR), viaR + tp + w / 2 + 0.1),
      viaVia: Math.max(viaVsObs(viaObsR), viaR + viaR + maxTT + 0.4),
      viaViaSame: viaHole + h2h + 0.2,
      // viaExactBad 同网孔壁
      viaPad: viaR + tp + 1.2,
      // viaPadClear 异网
      viaPadSame: viaR + 4,
      // viaPadClear 同网
      viaHoleExtra: viaHole / 2 + h2h + 0.2,
      // viaExactBad 钻孔
      staticTrkExtra: 0.4,
      staticViaExtra: viaExtra + Math.max(0, tp - tt) + VIA_WALL_EXTRA,
      slack: 0.4
    };
    const padIdx = /* @__PURE__ */ new Map();
    const ngPads = this.allPads.map((p, i) => {
      if (!padIdx.has(p.id))
        padIdx.set(p.id, i);
      const info = this.padDistInfo(p);
      return {
        x: p.x,
        y: p.y,
        net: p.net,
        layers: this.padLayers(p),
        extent: Math.max(this.padHalfExtent(p), p.radius, p.bodyRadius ?? 0, info.holeD / 2),
        holeD: info.holeD,
        shape: ngPadShapeFromRaw(info.shape),
        dist: (x, y) => this.padCopperDistance(p, x, y)
      };
    });
    const statics = this.staticObstacles.filter((o) => !o.soft && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r)).map((o) => ({
      kind: o.kind,
      x: o.x,
      y: o.y,
      r: o.r,
      x1: o.x1,
      y1: o.y1,
      x2: o.x2,
      y2: o.y2,
      layer: o.layer,
      net: o.net,
      board: o.group === "board"
    }));
    const partSet = new Set(pending.map((n) => n.name));
    const netNames = new Set(networks.filter((n) => n.pads.length >= 2).map((n) => n.name));
    const fixed = [];
    for (const [name, prims] of this.netRendered) {
      if (partSet.has(name) || !prims.length)
        continue;
      const segs = [];
      for (const p of prims) {
        if (p.kind === "line") {
          segs.push({ layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 });
          continue;
        }
        const r = Math.abs(p.r ?? 0), a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
        const step = r > 0.05 ? 2 * Math.acos(Math.max(-1, 1 - 0.02 / r)) : Math.PI;
        const n = Math.max(1, Math.ceil(Math.abs(sw) / Math.max(step, 1e-3)));
        let px = (p.cx ?? 0) + r * Math.cos(a0), py = (p.cy ?? 0) + r * Math.sin(a0);
        for (let k = 1; k <= n; k++) {
          const a = a0 + sw * k / n;
          const nx = (p.cx ?? 0) + r * Math.cos(a), ny = (p.cy ?? 0) + r * Math.sin(a);
          segs.push({ layer: p.layer, x1: px, y1: py, x2: nx, y2: ny });
          px = nx;
          py = ny;
        }
      }
      fixed.push({
        name,
        segs,
        vias: this.plannedVias.filter((v) => v.net === name).map((v) => ({ x: v.x, y: v.y })),
        escalatable: netNames.has(name)
      });
    }
    for (const v of this.plannedVias) {
      if (partSet.has(v.net) || this.netRendered.has(v.net))
        continue;
      let f = fixed.find((x) => x.name === v.net);
      if (!f) {
        f = { name: v.net, segs: [], vias: [], escalatable: netNames.has(v.net) };
        fixed.push(f);
      }
      f.vias.push({ x: v.x, y: v.y });
    }
    const cellEnv = Number(globalThis.__RB_NGRID_CELL__);
    const t0 = Date.now();
    const prevCutoff = this.cutoff;
    this.cutoff = Math.min(prevCutoff, this.planDeadline - 15e3);
    const ngridRemainMs = Number.isFinite(this.cutoff) ? Math.max(1e3, this.cutoff - Date.now()) : 6e4;
    const ngridMaxExpEnv = Number(globalThis.__RB_NGRID_MAXEXP__);
    const ngridMaxTotalExpand = Number.isFinite(ngridMaxExpEnv) && ngridMaxExpEnv > 0 ? ngridMaxExpEnv : Math.max(25e4, Math.min(25e6, Math.round(ngridRemainMs * 450)));
    let res;
    try {
      res = this.ngridSolver({
        maxTotalExpand: ngridMaxTotalExpand,
        cell: Number.isFinite(cellEnv) && cellEnv > 0 ? cellEnv : 4,
        layerCount: this.hasBottomLayer ? 2 : 1,
        pads: ngPads,
        nets: networks.map((n) => ({ name: n.name, pads: n.pads.map((p) => padIdx.get(p.id) ?? -1).filter((i) => i >= 0) })),
        participants: pending.map((n) => n.name),
        fixed,
        statics,
        rules,
        viaInPad: this.allowViaInPad,
        isCancelled: () => this.checkCancelled(),
        log: (m) => this.log(m, "info"),
        debug: !!globalThis.__RB_NGRID_DEBUG__,
        maxEscalate: Number(globalThis.__RB_NGRID_ESC__) || void 0,
        fixedPenalty: Number(globalThis.__RB_NGRID_FIXPEN__) || void 0
      });
    } finally {
      this.cutoff = prevCutoff;
    }
    if (this.checkCancelled() || Date.now() > this.planDeadline - 15e3) {
      this.log("[ngrid] \u9884\u7B97\u89C1\u5E95/\u5DF2\u53D6\u6D88\uFF1A\u6C42\u89E3\u7ED3\u679C\u4E0D\u63D0\u4EA4", "warn");
      return;
    }
    this.log(`[ngrid] \u6C42\u89E3 ${Date.now() - t0}ms\uFF1A${res.ok ? `\u5E03\u901A ${res.routed.length}\uFF0C\u5931\u8D25 ${res.failed.length}\uFF08${res.failed.join(", ")}\uFF09\uFF0C\u5347\u7EA7 ${res.escalated.length}\uFF08${res.escalated.join(", ")}\uFF09\uFF0C${res.iterations} \u8F6E${res.converged ? "\u6536\u655B" : "\u672A\u6536\u655B"}\uFF0C\u6269\u5C55 ${res.expansions}` : `\u653E\u5F03\uFF1A${res.reason}`}`, "info");
    if (!res.ok || !res.routed.length)
      return;
    const touched = [.../* @__PURE__ */ new Set([...pending.map((n) => n.name), ...res.escalated])];
    const snap = this.snapshotNets(touched);
    const savedOrder = [...this.routedOrder];
    const routedBefore = this.routedOrder.length;
    const netOf = (nm) => networks.find((n) => n.name === nm);
    const padsOf = (names) => names.reduce((s, nm) => {
      const n = netOf(nm);
      return s + (n ? this.padProgress(n).routed : 0);
    }, 0);
    const padsBefore = padsOf(touched);
    for (const n of touched)
      this.ripupNetInternal(n, true);
    const viaOf = (name, x, y) => {
      const s = this.netVia(name);
      return { net: name, x, y, dia: s.dia, hole: s.hole };
    };
    const validate = (name, prims, vias, requireConnected = true) => {
      if (prims.some((p) => p.layer === void 0))
        return "\u65E0\u5C42\u56FE\u5143";
      if (!this.primsClearOfDynamic(prims, name))
        return "\u4E92\u68C0";
      if (this.countPadViolations(prims, name) > 0)
        return "\u710A\u76D8\u51C0\u8DDD";
      const sBad = this.primsStaticViolation(prims, name);
      if (sBad)
        return sBad;
      const obs = [...this.staticObstacles, ...this.padObstacles(this.allPads, name), ...this.dynamicObstacles];
      const vsN = this.netVia(name);
      const vRN = vsN.dia / 2;
      for (let i = 0; i < vias.length; i++) {
        const v = vias[i];
        if (!this.viaObstacleClear(v.x, v.y, obs, vRN, name)) {
          return `\u8FC7\u5B54(${v.x.toFixed(0)},${v.y.toFixed(0)}) ${this.viaExactBad(v.x, v.y, name, vRN, vsN.hole) ?? (this.viaPadClear(v.x, v.y, vRN, name) ? "\u969C\u788D" : "\u710A\u76D8")}`;
        }
        for (let j = 0; j < i; j++) {
          if (Math.hypot(vias[j].x - v.x, vias[j].y - v.y) < vsN.hole + h2h + 0.2)
            return "\u540C\u7F51\u8FC7\u5B54\u5B54\u58C1";
        }
      }
      if (requireConnected && !this.netCopperConnected(name, prims, vias))
        return "\u94DC\u76AE\u4E0D\u8FDE\u901A";
      return null;
    };
    const commit = (net, prims, vias, complete, done) => {
      if (prims.length) {
        this.netRendered.set(net.name, prims);
        this.addRenderedToObstacles(mergePrims(prims));
      }
      this.plannedVias.push(...vias);
      for (const v of vias)
        this.dynamicObstacles.push(this.viaObstacleOf(v));
      if (complete) {
        this.markAllEdgesDone(net);
        if (!this.routedOrder.includes(net.name))
          this.routedOrder.push(net.name);
      } else if (done) {
        this.routedEdges.set(net.name, new Set(done));
      }
    };
    const uncommit = (nm) => {
      this.ripupNetInternal(nm, true);
      const i = committed.indexOf(nm);
      if (i >= 0)
        committed.splice(i, 1);
    };
    const committed = [];
    for (const r of res.routed) {
      const net = netOf(r.name);
      if (!net || !snap.has(r.name))
        continue;
      const prims = [];
      for (const ch of r.chains) {
        for (let k = 1; k < ch.pts.length; k++) {
          prims.push({ kind: "line", net: r.name, layer: ch.layer, x1: ch.pts[k - 1].x, y1: ch.pts[k - 1].y, x2: ch.pts[k].x, y2: ch.pts[k].y });
        }
      }
      const vias = r.vias.map((v) => viaOf(r.name, v.x, v.y));
      const why = validate(r.name, prims, vias);
      if (why) {
        this.log(`[ngrid] ${r.name} \u63D0\u4EA4\u590D\u6838\u672A\u8FC7\uFF08${why}\uFF09\uFF0C\u8F6C\u4EA4\u5E38\u89C4\u6C42\u89E3`, "warn");
        continue;
      }
      commit(net, prims, vias, true);
      committed.push(r.name);
    }
    const leftovers = [];
    const restoreSnap = (nm) => {
      const net = netOf(nm);
      const sv = snap.get(nm);
      if (!net || !sv || !sv.prims.length && !sv.vias.length)
        return false;
      const wasRouted = savedOrder.includes(nm);
      if (validate(nm, sv.prims, sv.vias, wasRouted))
        return false;
      commit(net, [...sv.prims], [...sv.vias], wasRouted, sv.doneEdges);
      this.callbacks.onNetUpdate?.(nm, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, this.padProgress(net));
      return true;
    };
    for (const nm of touched) {
      if (committed.includes(nm) || !savedOrder.includes(nm))
        continue;
      if (restoreSnap(nm))
        continue;
      const sv = snap.get(nm);
      const near = (a, b, reach2) => a.some((p) => b.some((q) => {
        const pa = this.primPoints([p], 4), pb = this.primPoints([q], 4);
        return pa.some((u) => pb.some((w2) => Math.hypot(u.x - w2.x, u.y - w2.y) < reach2));
      }));
      const reach = viaR * 2 + maxTT + w + 4;
      const blockers = committed.filter((c) => {
        const cp = this.netRendered.get(c) ?? [];
        const cv = this.plannedVias.filter((v) => v.net === c);
        const vp = (vs) => vs.map((v) => ({ kind: "line", net: "", layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y }));
        return near([...sv.prims, ...vp(sv.vias)], [...cp, ...vp(cv)], reach);
      });
      if (!blockers.length) {
        leftovers.push(nm);
        continue;
      }
      for (const b of blockers)
        uncommit(b);
      if (!restoreSnap(nm))
        leftovers.push(nm);
      this.log(`[ngrid] ${nm} \u65B0\u51E0\u4F55\u672A\u8FC7\u590D\u6838\uFF0C\u64A4\u56DE\u5360\u5176\u65E7\u8D70\u5ECA\u7684 ${blockers.join(", ")} \u540E${leftovers.includes(nm) ? "\u4ECD\u65E0\u6CD5" : ""}\u539F\u6837\u653E\u56DE`, "warn");
      leftovers.push(...blockers);
    }
    for (const nm of committed) {
      const ps = this.netRendered.get(nm) ?? [];
      const sm = this.smoothCorners(mergePrims(ps), nm);
      if (primsSeqEqual(mergePrims(ps), sm))
        continue;
      if (!this.netCopperConnected(nm, sm, this.plannedVias.filter((v) => v.net === nm)))
        continue;
      this.netRendered.set(nm, sm);
      this.dynamicObstacles = this.dynamicObstacles.filter((o) => !(o.net === nm && o.group?.startsWith("trk:")));
      this.addRenderedToObstacles(mergePrims(sm));
    }
    for (const nm of touched)
      if (!committed.includes(nm) && !leftovers.includes(nm) && !this.netRendered.has(nm) && !this.routedOrder.includes(nm))
        leftovers.push(nm);
    for (const nm of leftovers) {
      const net = netOf(nm);
      if (!net || committed.includes(nm))
        continue;
      if (this.netRendered.has(nm) || this.routedOrder.includes(nm))
        continue;
      const wasRouted = savedOrder.includes(nm);
      if (restoreSnap(nm) && wasRouted)
        continue;
      if (this.checkCancelled())
        continue;
      await this.routeNetEdges(net, "full", softDeadline);
    }
    const padsAfter = padsOf(touched);
    if (this.routedOrder.length < routedBefore || padsAfter < padsBefore) {
      this.log(`[ngrid] \u5E03\u901A ${routedBefore} \u2192 ${this.routedOrder.length}\u3001\u710A\u76D8\u8FDE\u63A5 ${padsBefore} \u2192 ${padsAfter}\uFF0C\u6709\u4E0B\u964D\uFF0C\u6574\u4F53\u56DE\u6EDA`, "warn");
      this.restoreNets(snap, savedOrder, networks);
      return;
    }
    for (const nm of committed) {
      const net = netOf(nm);
      const ps = mergePrims(this.netRendered.get(nm) ?? []);
      this.callbacks.onNetUpdate?.(nm, ps, this.plannedVias.filter((v) => v.net === nm), ps.length > 0, this.padProgress(net));
    }
    this.log(`[ngrid] \u5168\u5C40\u534F\u5546\u7F51\u683C\u6536\u5C3E\uFF1A\u63D0\u4EA4 ${committed.length} \u7F51\uFF0C\u5E03\u901A ${routedBefore} \u2192 ${this.routedOrder.length}\uFF0C\u710A\u76D8\u8FDE\u63A5 ${padsBefore} \u2192 ${padsAfter}`, "success");
  },
  /**
   * 网级净化：删除冗余过孔回路。
   * 兜底链（过孔候选/换层兜底/成组回滚）可能留下「pad→via→pad 小环」：
   * 过孔及其全部衔接段移除后网络依然全连通，它们就是纯浪费 —— 多余的
   * 过孔/接缝/铜皮，还占着走线空间。逐过孔试删（并查集连通性判定，
   * 焊盘按铜皮半径容差接入；TH 焊盘桶壁连通双层），连通即删，直到稳定。
   */
  sanitizeNet(name) {
    const prims = this.netRendered.get(name);
    if (!prims || prims.length < 2)
      return;
    if (!this.plannedVias.some((v) => v.net === name))
      return;
    const pads = this.allPads.filter((p) => p.net === name);
    if (!pads.length)
      return;
    const round = (v) => Math.round(v * 10) / 10;
    const key = (x, y, layer) => `${round(x)}|${round(y)}|${layer}`;
    const endsOf = (p) => {
      if (p.kind === "line")
        return [{ x: p.x1, y: p.y1 }, { x: p.x2, y: p.y2 }];
      const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
      return [
        { x: (p.cx ?? 0) + r * Math.cos(a0), y: (p.cy ?? 0) + r * Math.sin(a0) },
        { x: (p.cx ?? 0) + r * Math.cos(a0 + sw), y: (p.cy ?? 0) + r * Math.sin(a0 + sw) }
      ];
    };
    const parent = /* @__PURE__ */ new Map();
    const find = (k) => {
      let r = k;
      while (parent.get(r) !== r)
        r = parent.get(r);
      let c = k;
      while (parent.get(c) !== c) {
        const n = parent.get(c);
        parent.set(c, r);
        c = n;
      }
      return r;
    };
    const union = (a, b) => {
      const ra = find(a), rb = find(b);
      if (ra !== rb)
        parent.set(ra, rb);
    };
    const node = (k) => {
      if (!parent.has(k))
        parent.set(k, k);
      return k;
    };
    const buildUF = (ps, vs) => {
      parent.clear();
      for (const p of ps) {
        const e = endsOf(p);
        union(node(key(e[0].x, e[0].y, p.layer)), node(key(e[1].x, e[1].y, p.layer)));
      }
      for (const v of vs)
        union(node(key(v.x, v.y, 1)), node(key(v.x, v.y, 2)));
      for (const pd of pads) {
        const th = pd.layer === 12;
        const layers = th ? [1, 2] : [pd.layer];
        const body = pd.bodyRadius || pd.radius;
        const roots = layers.map((L) => node(key(pd.x, pd.y, L)));
        for (let i = 1; i < roots.length; i++)
          union(roots[0], roots[i]);
        for (const p of ps) {
          if (!layers.includes(p.layer))
            continue;
          for (const e of endsOf(p)) {
            if (Math.hypot(e.x - pd.x, e.y - pd.y) <= body)
              union(roots[0], node(key(e.x, e.y, p.layer)));
          }
        }
      }
    };
    const allConnected = (ps, vs) => {
      if (pads.length <= 1)
        return true;
      buildUF(ps, vs);
      const roots = /* @__PURE__ */ new Set();
      for (const pd of pads) {
        const L = pd.layer === 12 ? 1 : pd.layer;
        roots.add(find(node(key(pd.x, pd.y, L))));
      }
      return roots.size <= 1;
    };
    let removed = 0;
    for (let guard = 0; guard < 4; guard++) {
      let changed = false;
      for (const v of this.plannedVias.filter((x) => x.net === name)) {
        const cur = this.netRendered.get(name) ?? [];
        const incident = cur.filter((p) => endsOf(p).some((e) => Math.hypot(e.x - v.x, e.y - v.y) < 0.6));
        const keptVias = this.plannedVias.filter((x) => x.net === name && x !== v);
        if (!incident.length) {
          this.plannedVias = this.plannedVias.filter((x) => x !== v);
          changed = true;
          removed++;
          continue;
        }
        const trial = cur.filter((p) => !incident.includes(p));
        if (!allConnected(trial, keptVias))
          continue;
        this.netRendered.set(name, trial);
        this.plannedVias = this.plannedVias.filter((x) => x !== v);
        changed = true;
        removed++;
      }
      if (!changed)
        break;
    }
    if (!removed)
      return;
    this.dynamicObstacles = this.dynamicObstacles.filter((o) => !(o.net === name && (o.group?.startsWith("trk:") || o.group?.startsWith("via:"))));
    const kept = this.netRendered.get(name) ?? [];
    if (kept.length)
      this.addRenderedToObstacles(mergePrims(kept));
    for (const v of this.plannedVias.filter((x) => x.net === name)) {
      this.dynamicObstacles.push({
        id: `via${this.obstacleIdCounter++}`,
        kind: "circle",
        x: v.x,
        y: v.y,
        r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
        net: name,
        layer: void 0,
        group: `via:${name}:${v.x},${v.y}`,
        noPrune: true
      });
    }
    this.log(`\u51C0\u5316 ${name}: \u79FB\u9664 ${removed} \u4E2A\u5197\u4F59\u8FC7\u5B54\u53CA\u5176\u8854\u63A5\u6BB5`, "info");
  },
  /**
   * 快扫专用迷宫求解（B 实验）：细格（默认 4mil）+ 出线候选点起步 +
   * 更高单边预算。与 gridFallbackEdge 的差异只在求解参数——障碍集、
   * 净距语义完全一致。__RB_MAZE_CELL__ 可调格距。
   */
  async mazeSweepEdge(src, dst, netName) {
    if (this.checkCancelled())
      return null;
    const layers = this.hasBottomLayer ? [1, 2] : [1];
    const obstacles = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, netName),
      ...this.dynamicObstacles
    ];
    const vs = this.netVia(netName);
    const viaDia = vs.dia;
    const viaHole = vs.hole;
    const srcTerm = this.padTerminal(src);
    const dstTerm = this.padTerminal(dst);
    const srcStubs = buildExitCandidates(srcTerm, { x: dst.x, y: dst.y }).filter((c) => stubFeasible(srcTerm, c.x, c.y, obstacles, netName)).slice(0, 8).map((c) => ({ x: c.x, y: c.y }));
    const dstStubs = buildExitCandidates(dstTerm, { x: src.x, y: src.y }).filter((c) => stubFeasible(dstTerm, c.x, c.y, obstacles, netName)).slice(0, 8).map((c) => ({ x: c.x, y: c.y }));
    const cell = Number(globalThis.__RB_MAZE_CELL__) || 4;
    const t0 = Date.now();
    const res = await gridRoute({
      src: { x: src.x, y: src.y },
      dst: { x: dst.x, y: dst.y },
      srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
      dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
      srcPadLayers: this.padLayers(src),
      dstPadLayers: this.padLayers(dst),
      srcStubs,
      dstStubs,
      obstacles,
      net: netName,
      layers,
      cell,
      maxCells: 12e5,
      viaCostMil: Math.max(150, this.maxW() * 22),
      ...this.gridViaExtras(),
      viaInPad: this.allowViaInPad,
      budgetMs: 1500,
      isCancelled: () => this.checkCancelled()
    });
    this.gridBudgetMs -= Date.now() - t0;
    if (!res.ok || !res.prims.length)
      return null;
    const vias = [];
    for (const v of res.vias) {
      if (!this.viaPadClear(v.x, v.y, viaDia / 2, netName))
        return null;
      if (!this.viaObstacleClear(v.x, v.y, obstacles, viaDia / 2, netName))
        return null;
      vias.push({ net: netName, x: v.x, y: v.y, dia: viaDia, hole: viaHole });
    }
    const prims = res.prims.map((p) => p.kind === "line" ? { kind: "line", net: netName, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 } : {
      kind: "arc",
      net: netName,
      layer: p.layer,
      cx: p.cx,
      cy: p.cy,
      r: p.r,
      startAngle: p.startAngle,
      sweep: p.sweep
    });
    return { prims, vias };
  }
};
function installRouteMethods(proto) {
  Object.assign(proto, methods4);
}

// src/router/wasm-geo.ts
var current4 = null;
function getGeoWasm() {
  return current4;
}

// src/router/planning-engine-clean.ts
var methods5 = {
  /**
   * 提交前互检：新图元逐段对动态障碍（其它网的已布铜皮）做胶囊间距检查。
   * 不变量 = 「已提交铜皮永不互相违规」——无论哪个求解器产出（可视图/
   * 迷宫/兜底链），只要记账链路有任何时序漏洞，这里当场拦下。
   * 违规时返回 false（调用方丢弃该边）。
   */
  primsClearOfDynamic(prims, netName, obsOverride) {
    const obs = obsOverride ?? this.dynamicObstacles;
    const segs = [];
    for (const p of prims) {
      if (p.kind === "line") {
        segs.push([p.x1, p.y1, p.x2, p.y2, p.layer]);
        continue;
      }
      const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
      const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
      const steps = Math.max(2, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
      let px = cx + r * Math.cos(a0), py = cy + r * Math.sin(a0);
      for (let k = 1; k <= steps; k++) {
        const ang = a0 + sw * k / steps;
        const nx = cx + r * Math.cos(ang), ny = cy + r * Math.sin(ang);
        segs.push([px, py, nx, ny, p.layer]);
        px = nx;
        py = ny;
      }
    }
    for (const [ax, ay, bx, by, layer] of segs) {
      const segLen = Math.hypot(bx - ax, by - ay);
      const midX = (ax + bx) / 2, midY = (ay + by) / 2;
      const reach = segLen / 2 + 1;
      for (const o of obs) {
        if (o.soft)
          continue;
        if (o.net === netName)
          continue;
        if (o.layer !== void 0 && o.layer !== layer)
          continue;
        const rr = o.r + 0.4;
        if (Math.abs(o.x - midX) > reach + rr + 2 || Math.abs(o.y - midY) > reach + rr + 2)
          continue;
        let hit = false;
        if (o.kind === "circle") {
          hit = pointSegDist(o.x, o.y, ax, ay, bx, by) < rr;
        } else {
          const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
          const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
          const oLen = Math.hypot(ox2 - ox1, oy2 - oy1);
          const oSteps = Math.min(64, Math.max(1, Math.ceil(oLen / Math.max(0.9 * o.r, 0.5))));
          for (let s = 0; s <= oSteps && !hit; s++) {
            const u = s / oSteps;
            hit = pointSegDist(ox1 + (ox2 - ox1) * u, oy1 + (oy2 - oy1) * u, ax, ay, bx, by) < rr;
          }
        }
        if (hit) {
          this.log(`\u4E92\u68C0\u8FDD\u89C4: ${netName} L${layer}(${ax.toFixed(0)},${ay.toFixed(0)})\u2192(${bx.toFixed(0)},${by.toFixed(0)}) \u649E ${o.group ?? o.kind}@(${o.x.toFixed(0)},${o.y.toFixed(0)}) r=${o.r.toFixed(1)} net=${o.net ?? "-"} L${o.layer ?? "*"}`, "warn");
          return false;
        }
      }
      const nPts = Math.max(1, Math.ceil(segLen / 4));
      for (let s = 0; s <= nPts; s++) {
        const t = s / nPts;
        const px = ax + (bx - ax) * t, py = ay + (by - ay) * t;
        for (const pd of this.nearPads(px, py)) {
          if (pd.net === netName)
            continue;
          if (pd.layer !== 12 && pd.layer !== layer)
            continue;
          const need = this.drc.trackToPadMil + this.netW(netName) / 2 + 0.2;
          if (this.padCopperDistance(pd, px, py) < need) {
            this.log(`\u4E92\u68C0\u8FDD\u89C4: ${netName} L${layer}(${ax.toFixed(0)},${ay.toFixed(0)})\u2192(${bx.toFixed(0)},${by.toFixed(0)}) \u649E\u710A\u76D8 ${pd.net}@(${pd.x.toFixed(0)},${pd.y.toFixed(0)})`, "warn");
            return false;
          }
          const cachedHole = Math.max(
            Number(this.padShapes[`${pd.x.toFixed(2)},${pd.y.toFixed(2)}`]?.hole?.[1]) || 0,
            Number(this.padShapes[`${pd.x.toFixed(2)},${pd.y.toFixed(2)}`]?.hole?.[2]) || 0
          );
          const holeD = (pd.holeDiameter ?? 0) || cachedHole;
          if (holeD > 0) {
            const needH = holeD / 2 + Math.max(this.drc.trackToPadMil, 6) + this.netW(netName) / 2 + 0.2;
            if (Math.hypot(pd.x - px, pd.y - py) < needH) {
              this.log(`\u4E92\u68C0\u8FDD\u89C4: ${netName} L${layer} \u649E\u94BB\u5B54 ${pd.net}@(${pd.x.toFixed(0)},${pd.y.toFixed(0)})`, "warn");
              return false;
            }
          }
        }
      }
    }
    return true;
  },
  /**
   * 拐角圆角化（提交前）：相邻直线折角 > 20° 时插入切线圆弧。
   * 只做「安全」圆角——圆弧逐点过障碍检查（障碍半径已含线宽+间距），
   * 任何一点越界就保留原折角。R 受两段长度限制（≤ 40% 段长）。
   *
   * 为什么在提交前做：可视图路径除绕障圆弧外天然平滑，锐角主要来自
   * 迷宫兜底/逃逸段/撕毁重布的拼接；这里统一收敛，E2E 与离线同源。
   */
  smoothCorners(prims, netName) {
    if (prims.length < 2)
      return prims;
    const drc = this.drc;
    const wNet = traceWidthForNet(drc, netName);
    const rMax = Math.min(30, Math.max(20, wNet * 3));
    const obsCache = /* @__PURE__ */ new Map();
    const obsFor = (layer) => {
      let o = obsCache.get(layer);
      if (!o) {
        o = this.layerObstacles(netName, layer, true).filter((ob) => !ob.group?.startsWith("pad:"));
        obsCache.set(layer, o);
      }
      return o;
    };
    const arcPadClear = (cx, cy, r, a0, sw, layer) => {
      const needCu = this.drc.trackToPadMil + wNet / 2;
      const near = this.allPads.filter((pd) => pd.net !== netName && (pd.layer === 12 || pd.padType === "th" || pd.layer === layer) && Math.hypot(pd.x - cx, pd.y - cy) < r + 150);
      if (!near.length)
        return true;
      const steps = Math.max(3, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
      for (let k = 0; k <= steps; k++) {
        const a = a0 + sw * k / steps;
        const px = cx + r * Math.cos(a), py = cy + r * Math.sin(a);
        for (const pd of near) {
          if (this.padCopperDistance(pd, px, py) < needCu)
            return false;
          if (pd.layer === 12 || pd.padType === "th") {
            const holeD = Math.max(pd.holeDiameter, 0);
            if (holeD > 0 && Math.hypot(pd.x - px, pd.y - py) < holeD / 2 + needCu)
              return false;
          }
        }
      }
      return true;
    };
    const arcClear = (cx, cy, r, a0, sw, layer) => {
      const obs = obsFor(layer);
      const steps = Math.max(3, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
      for (let k = 0; k <= steps; k++) {
        const a = a0 + sw * k / steps;
        const px = cx + r * Math.cos(a), py = cy + r * Math.sin(a);
        for (const o of obs) {
          if (o.soft)
            continue;
          if (o.net && o.net === netName)
            continue;
          if (o.layer !== void 0 && o.layer !== layer)
            continue;
          const rr = o.r;
          if (Math.abs(o.x - px) > rr + 1 || Math.abs(o.y - py) > rr + 1)
            continue;
          if (Math.hypot(o.x - px, o.y - py) < rr)
            return false;
        }
      }
      return true;
    };
    const out = [];
    const seq = [...prims];
    const prot = /* @__PURE__ */ new Set();
    const kOf = (x, y) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;
    for (const v of this.plannedVias)
      if (v.net === netName)
        prot.add(kOf(v.x, v.y));
    {
      const padKeys = /* @__PURE__ */ new Set();
      for (const pd of this.allPads)
        if (pd.net === netName)
          padKeys.add(kOf(pd.x, pd.y));
      const endCount = /* @__PURE__ */ new Map();
      for (const p of prims) {
        if (p.kind !== "line")
          continue;
        for (const k of [kOf(p.x1, p.y1), kOf(p.x2, p.y2)])
          endCount.set(k, (endCount.get(k) ?? 0) + 1);
      }
      for (const [k, c] of endCount)
        if (c >= 3 && !padKeys.has(k))
          prot.add(k);
    }
    const padAt = /* @__PURE__ */ new Map();
    for (const pd of this.allPads)
      if (pd.net === netName)
        padAt.set(kOf(pd.x, pd.y), { radius: pd.radius ?? 0, bodyRadius: pd.bodyRadius ?? 0 });
    for (let i = 0; i < seq.length; i++) {
      const cur = seq[i];
      const nxt = seq[i + 1];
      if (!nxt || cur.kind !== "line" || nxt.kind !== "line" || cur.layer !== nxt.layer) {
        out.push(cur);
        continue;
      }
      if (Math.hypot((cur.x2 ?? 0) - (nxt.x1 ?? 0), (cur.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6) {
        out.push(cur);
        continue;
      }
      if (prot.has(kOf(cur.x2, cur.y2))) {
        out.push(cur);
        continue;
      }
      let picked = null;
      const padHere = padAt.get(kOf(cur.x2, cur.y2));
      for (const rr of [rMax, rMax * 0.7, rMax * 0.5, rMax * 0.35, rMax * 0.25, 8, 5, 3]) {
        const ff = fanoutFillet(
          { x1: cur.x1, y1: cur.y1, x2: cur.x2, y2: cur.y2 },
          { x1: nxt.x1, y1: nxt.y1, x2: nxt.x2, y2: nxt.y2 },
          rr
        );
        if (!ff || ff.prims.length < 3)
          continue;
        const aa = ff.prims[1];
        if (aa.kind !== "arc")
          continue;
        const sw = Math.abs((aa.sweep ?? 0) * 180) / Math.PI;
        if (sw < 12 || sw > 120 || (aa.r ?? 0) < 3)
          continue;
        if (padHere) {
          const t = (aa.r ?? 0) * Math.tan(Math.abs(aa.sweep ?? 0) / 2);
          if (t > Math.min(padHere.radius, padHere.bodyRadius) - 1)
            continue;
        }
        if (!arcClear(aa.cx, aa.cy, aa.r, aa.startAngle, aa.sweep, cur.layer))
          continue;
        if (!arcPadClear(aa.cx, aa.cy, aa.r, aa.startAngle, aa.sweep, cur.layer))
          continue;
        picked = ff;
        break;
      }
      if (!picked) {
        out.push(cur);
        continue;
      }
      const f = picked;
      const arc = f.prims[1];
      out.push(
        { ...f.prims[0], net: netName, layer: cur.layer },
        { ...arc, net: netName, layer: cur.layer }
      );
      seq[i + 1] = { ...f.prims[2], net: netName, layer: cur.layer };
    }
    return out;
  },
  /**
   * 收尾形态整备：对每个网络按**最终铜皮**再做一次圆角化。
   * 提交期的 smoothCorners 每次只看到本次新增的 attemptRendered，
   * 多次尝试/撕毁重布拼出来的网内接缝（旧链尾 → 新链头）从未被圆角化；
   * 实测 240s 基准仍剩 46 处 >30° 硬折角，多数在这类接缝上。
   * 净距逐点复核（越界保留原角），不会引入 DRC 违规。
   */
  /**
   * 橡皮筋拉紧（几何版 string-pulling）：同层连续直线链上，若隔点直连
   * 不侵入任何障碍，就删掉中间顶点。网格兜底的 45° 楼梯、兜底链拼接的
   * 小折弯都会被拉成最紧的折线 —— 这是「橡皮筋」形态的最后一道工序。
   * 只删顶点、不动端点，连通性不变；逐段净距复核，不产生 DRC 违规。
   */
  tautenNet(name) {
    const prims = this.netRendered.get(name);
    if (!prims || prims.length < 3)
      return false;
    const obsCache = /* @__PURE__ */ new Map();
    const obsFor = (layer) => {
      let o = obsCache.get(layer);
      if (!o) {
        o = this.layerObstacles(name, layer, true);
        obsCache.set(layer, o);
      }
      return o;
    };
    const segClear = (x1, y1, x2, y2, layer) => {
      let minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
      let miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
      for (const o of obsFor(layer)) {
        if (o.soft)
          continue;
        if (o.net && o.net === name)
          continue;
        if (o.layer !== void 0 && o.layer !== layer)
          continue;
        const rr = o.r + 0.2;
        if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy)
          continue;
        if (o.kind === "circle") {
          if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr)
            return false;
        } else {
          const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
          const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
          const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
          for (let s = 0; s <= steps; s++) {
            const t = s / steps;
            if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, x1, y1, x2, y2) < rr)
              return false;
          }
        }
      }
      return true;
    };
    const merged = mergePrims(prims);
    const prot = /* @__PURE__ */ new Set();
    const kOf = (x, y) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;
    for (const v of this.plannedVias)
      if (v.net === name)
        prot.add(kOf(v.x, v.y));
    for (const pd of this.allPads)
      if (pd.net === name)
        prot.add(kOf(pd.x, pd.y));
    const endCount = /* @__PURE__ */ new Map();
    for (const p of merged) {
      if (p.kind !== "line")
        continue;
      const a = kOf(p.x1, p.y1), b = kOf(p.x2, p.y2);
      endCount.set(a, (endCount.get(a) ?? 0) + 1);
      endCount.set(b, (endCount.get(b) ?? 0) + 1);
    }
    for (const [k, c] of endCount)
      if (c >= 3)
        prot.add(k);
    const out = [];
    let i = 0;
    let changed = false;
    while (i < merged.length) {
      const cur = merged[i];
      if (cur.kind !== "line") {
        out.push(cur);
        i++;
        continue;
      }
      const chain = [cur];
      let j = i + 1;
      while (j < merged.length) {
        const nxt = merged[j];
        if (nxt.kind !== "line" || nxt.layer !== cur.layer)
          break;
        const tail = chain[chain.length - 1];
        if (Math.hypot((tail.x2 ?? 0) - (nxt.x1 ?? 0), (tail.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6)
          break;
        chain.push(nxt);
        j++;
      }
      if (chain.length >= 2) {
        const pts = [{ x: chain[0].x1, y: chain[0].y1 }];
        for (const c of chain)
          pts.push({ x: c.x2, y: c.y2 });
        for (let pass = 0; pass < 4; pass++) {
          let removed = false;
          for (let k = 1; k < pts.length - 1; k++) {
            if (prot.has(kOf(pts[k].x, pts[k].y)))
              continue;
            if (segClear(pts[k - 1].x, pts[k - 1].y, pts[k + 1].x, pts[k + 1].y, cur.layer)) {
              pts.splice(k, 1);
              removed = true;
              changed = true;
              k--;
            }
          }
          if (!removed)
            break;
        }
        const dedup = [pts[0]];
        for (const q of pts) {
          const l = dedup[dedup.length - 1];
          if (Math.hypot(q.x - l.x, q.y - l.y) > 0.05)
            dedup.push(q);
        }
        for (let k = 1; k < dedup.length; k++) {
          out.push({ kind: "line", net: name, layer: cur.layer, x1: dedup[k - 1].x, y1: dedup[k - 1].y, x2: dedup[k].x, y2: dedup[k].y });
        }
      } else {
        out.push(cur);
      }
      i = j;
    }
    if (!changed)
      return false;
    if (renderedLength(out) >= renderedLength(merged) - 0.5)
      return false;
    this.netRendered.set(name, out);
    this.dynamicObstacles = this.dynamicObstacles.filter((o) => !(o.net === name && o.group?.startsWith("trk:")));
    this.addRenderedToObstacles(mergePrims(out));
    return true;
  },
  cosmeticPass() {
    const touchedNames = [];
    for (const [name, prims] of [...this.netRendered]) {
      if (prims.length < 2)
        continue;
      const merged = mergePrims(prims);
      const smoothed = this.smoothCorners(merged, name);
      if (primsSeqEqual(merged, smoothed))
        continue;
      this.netRendered.set(name, smoothed);
      touchedNames.push(name);
    }
    if (!touchedNames.length)
      return;
    this.log(`\u6536\u5C3E\u5F62\u6001\u6574\u5907\uFF1A${touchedNames.length} \u4E2A\u7F51\u7EDC\u91CD\u65B0\u5706\u89D2\u5316`, "info");
    for (const name of touchedNames) {
      const prims = this.netRendered.get(name) ?? [];
      this.callbacks.onNetUpdate?.(
        name,
        mergePrims(prims),
        this.plannedVias.filter((v) => v.net === name),
        prims.length > 0,
        void 0
      );
    }
  },
  /**
   * 剪掉「不接任何焊盘」的悬空碎片。
   *
   * 部分布通/兜底链会留下「一段底层线 + 两个过孔 + 两截引出段」的
   * 孤岛：几何上彼此相连，但不通到本网任何焊盘（EDA 报这些过孔/
   * 线段未连接），画布上是悬空的短管——用户反馈的「异常打孔绕线」。
   * 只保留至少含一个焊盘的连通分量；连通性不变，视觉/DRC 噪声大减。
   */
  pruneDanglingFragments() {
    const touched = [];
    for (const [name, prims] of [...this.netRendered]) {
      if (!prims.length)
        continue;
      const pads = this.allPads.filter((p) => p.net === name);
      if (!pads.length)
        continue;
      const vias = this.plannedVias.filter((v) => v.net === name);
      const n = prims.length, nv = vias.length;
      const parent = new Int32Array(n + nv);
      for (let i = 0; i < parent.length; i++)
        parent[i] = i;
      const find = (x) => {
        let r = x;
        while (parent[r] !== r)
          r = parent[r];
        let c = x;
        while (parent[c] !== c) {
          const p = parent[c];
          parent[c] = r;
          c = p;
        }
        return r;
      };
      const uni = (a, b) => {
        const ra = find(a), rb = find(b);
        if (ra !== rb)
          parent[ra] = rb;
      };
      const ends = (p) => p.kind === "line" ? [{ x: p.x1, y: p.y1 }, { x: p.x2, y: p.y2 }] : [
        { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) },
        { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) }
      ];
      for (let i = 0; i < n; i++) {
        for (const e of ends(prims[i])) {
          for (let j = i + 1; j < n; j++) {
            if (prims[i].layer !== prims[j].layer)
              continue;
            if (ends(prims[j]).some((q) => Math.hypot(q.x - e.x, q.y - e.y) < 0.8))
              uni(i, j);
          }
          for (let k = 0; k < nv; k++) {
            if (Math.hypot(vias[k].x - e.x, vias[k].y - e.y) < 0.8)
              uni(i, n + k);
          }
        }
      }
      const anchored = /* @__PURE__ */ new Set();
      for (let i = 0; i < n; i++) {
        for (const e of ends(prims[i])) {
          for (const pd of pads) {
            if (pd.layer !== 12 && pd.layer !== prims[i].layer)
              continue;
            if (Math.hypot(pd.x - e.x, pd.y - e.y) <= this.padHalfExtent(pd) + 0.5)
              anchored.add(find(i));
          }
        }
      }
      const keepPrim = prims.map((_, i) => anchored.has(find(i)));
      const keepVia = vias.map((_, k) => anchored.has(find(n + k)));
      if (keepPrim.every(Boolean) && keepVia.every(Boolean))
        continue;
      const newPrims = prims.filter((_, i) => keepPrim[i]);
      const newVias = vias.filter((_, k) => keepVia[k]);
      const removed = n - newPrims.length + (nv - newVias.length);
      if (!removed)
        continue;
      if (newPrims.length)
        this.netRendered.set(name, newPrims);
      else
        this.netRendered.delete(name);
      this.plannedVias = this.plannedVias.filter((v) => v.net !== name).concat(newVias);
      touched.push(name);
      this.log(`\u6536\u5C3E\u526A\u679D ${name}: \u79FB\u9664 ${removed} \u4E2A\u4E0D\u63A5\u710A\u76D8\u7684\u60AC\u7A7A\u56FE\u5143`, "info");
    }
    for (const name of touched) {
      const ps = this.netRendered.get(name) ?? [];
      this.callbacks.onNetUpdate?.(name, mergePrims(ps), this.plannedVias.filter((v) => v.net === name), ps.length > 0, void 0);
    }
  },
  /** 点到图元的最近距离（圆弧按 ≤15° 采样） */
  primPointDist(p, x, y) {
    if (p.kind === "line") {
      return pointSegDist(x, y, p.x1, p.y1, p.x2, p.y2);
    }
    const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
    const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
    const steps = Math.max(2, Math.ceil(Math.abs(sw) / (Math.PI / 12)));
    let best = Infinity;
    for (let k = 0; k <= steps; k++) {
      const a = a0 + sw * k / steps;
      const d = Math.hypot(cx + r * Math.cos(a) - x, cy + r * Math.sin(a) - y);
      if (d < best)
        best = d;
    }
    return best;
  },
  /** 图元任一端点是否落在 (x,y) 附近 */
  primEndsNear(p, x, y, tol) {
    if (p.kind === "line") {
      return Math.hypot(p.x1 - x, p.y1 - y) <= tol || Math.hypot(p.x2 - x, p.y2 - y) <= tol;
    }
    const cx = p.cx ?? 0, cy = p.cy ?? 0, r = p.r ?? 0;
    const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0;
    const a1 = a0 + sw;
    return Math.hypot(cx + r * Math.cos(a0) - x, cy + r * Math.sin(a0) - y) <= tol || Math.hypot(cx + r * Math.cos(a1) - x, cy + r * Math.sin(a1) - y) <= tol;
  },
  /**
   * 终局过孔净距修复。
   *
   * 为什么需要：过孔放置时的校验（viaPadClear / viaObstacleClear）只看当时
   * 的世界；撕毁重布的**回滚恢复**会把旧图元放回一个已经变化的世界（别的网
   * 新增了走线/过孔），绕过校验。实测 EDA DRC 报 Track to Via / SMD Pad to
   * Via 各若干处，间距缺口仅 0.3mil（临界）。
   *
   * 做法：用与放置同口径的模型复算「过孔 ↔ 异网走线/过孔」，违规的过孔连同
   * 衔接段一起拆除；若该网因此不连通则退回部分布通（宁可少布，不出违规）。
   */
  /**
   * 线段平移后的复检：是否仍与所有异网非软障碍保持 o.r 清距。
   * 与提交时的建模口径一致（障碍 r 已含对方半宽+间距+0.1 余量）；
   * 焊盘障碍的圆近似偏保守，复检误拒只会让微移退回拆除（安全方向）。
   */
  lineStillClear(x1, y1, x2, y2, layer, netName) {
    const minX = Math.min(x1, x2), maxX = Math.max(x1, x2);
    const minY = Math.min(y1, y2), maxY = Math.max(y1, y2);
    for (const o of this.dynamicObstacles) {
      if (o.soft || !o.net || o.net === netName)
        continue;
      if (o.layer !== void 0 && layer !== void 0 && o.layer !== layer)
        continue;
      if (o.x + o.r < minX || o.x - o.r > maxX || o.y + o.r < minY || o.y - o.r > maxY)
        continue;
      if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < o.r)
        return false;
    }
    return true;
  },
  repairViaClearance(final = false) {
    if (!this.plannedVias.length)
      return;
    {
      const seen = /* @__PURE__ */ new Set();
      this.plannedVias = this.plannedVias.filter((v) => {
        const k = `${v.net}|${v.x.toFixed(2)}|${v.y.toFixed(2)}`;
        if (seen.has(k))
          return false;
        seen.add(k);
        return true;
      });
    }
    const viaR = this.maxVia().dia / 2;
    const touched = /* @__PURE__ */ new Set();
    let removed = 0;
    let nudged = 0;
    const badAt = (v, x, y) => {
      const vR = (v.dia || 24) / 2;
      const exact = this.viaExactBad(x, y, v.net, vR, v.hole || 12, v);
      if (exact)
        return exact;
      for (const pd of this.allPads) {
        if (pd.net === v.net)
          continue;
        if (pd.layer !== 1 && pd.layer !== 2 && pd.layer !== 12 && pd.padType !== "th")
          continue;
        const d = this.padCopperDistance(pd, x, y);
        if (d < vR + this.drc.trackToPadMil + 0.4)
          return `${pd.net} \u710A\u76D8 ${d.toFixed(2)}mil`;
      }
      return null;
    };
    for (const v of [...this.plannedVias]) {
      const bad = badAt(v, v.x, v.y);
      if (!bad)
        continue;
      let moved = false;
      for (const dist2 of [0.4, 0.8, 1.2, 1.8]) {
        for (let k = 0; k < 16 && !moved; k++) {
          const a = k * Math.PI / 8;
          const nx = v.x + Math.cos(a) * dist2, ny = v.y + Math.sin(a) * dist2;
          if (badAt(v, nx, ny))
            continue;
          const prims2 = this.netRendered.get(v.net) ?? [];
          const oldX = v.x, oldY = v.y;
          const incident = prims2.filter((p) => this.primEndsNear(p, oldX, oldY, 1));
          if (incident.some((p) => p.kind !== "line"))
            continue;
          for (const p of incident) {
            if (p.kind !== "line")
              continue;
            if (Math.hypot((p.x1 ?? 0) - oldX, (p.y1 ?? 0) - oldY) < 1) {
              p.x1 = nx;
              p.y1 = ny;
            } else if (Math.hypot((p.x2 ?? 0) - oldX, (p.y2 ?? 0) - oldY) < 1) {
              p.x2 = nx;
              p.y2 = ny;
            }
          }
          const swept = incident.filter((p) => p.kind === "line").filter((p) => !this.lineStillClear(p.x1 ?? 0, p.y1 ?? 0, p.x2 ?? 0, p.y2 ?? 0, p.layer, v.net));
          if (swept.length) {
            for (const p of incident) {
              if (p.kind !== "line")
                continue;
              if (Math.hypot((p.x1 ?? 0) - nx, (p.y1 ?? 0) - ny) < 1) {
                p.x1 = oldX;
                p.y1 = oldY;
              } else if (Math.hypot((p.x2 ?? 0) - nx, (p.y2 ?? 0) - ny) < 1) {
                p.x2 = oldX;
                p.y2 = oldY;
              }
            }
            continue;
          }
          this.log(`\u7EC8\u68C0: \u8FC7\u5B54 ${v.net}(${oldX.toFixed(1)},${oldY.toFixed(1)}) \u8DDD ${bad}\uFF0C\u5FAE\u79FB\u81F3 (${nx.toFixed(1)},${ny.toFixed(1)})`, "info");
          v.x = nx;
          v.y = ny;
          moved = true;
          nudged++;
          touched.add(v.net);
        }
        if (moved)
          break;
      }
      if (moved)
        continue;
      this.log(`\u7EC8\u68C0: \u8FC7\u5B54 ${v.net}(${v.x.toFixed(0)},${v.y.toFixed(0)}) \u8DDD ${bad}\uFF0C\u62C6\u9664`, "warn");
      const prims = this.netRendered.get(v.net) ?? [];
      const keep = prims.filter((p) => !this.primEndsNear(p, v.x, v.y, 1));
      this.netRendered.set(v.net, keep);
      this.plannedVias = this.plannedVias.filter((x) => x !== v);
      touched.add(v.net);
      removed++;
    }
    if (!removed && !nudged)
      return;
    for (const nm of touched) {
      const ps = this.netRendered.get(nm) ?? [];
      const vs = this.plannedVias.filter((v) => v.net === nm);
      if (!this.netIsConnected(nm, ps, vs)) {
        const i = this.routedOrder.indexOf(nm);
        if (i >= 0)
          this.routedOrder.splice(i, 1);
        this.droppedNets.add(nm);
        if (final) {
          this.routedEdges.delete(nm);
          this.log(`\u7EC8\u68C0: ${nm} \u62C6\u9664\u8FDD\u89C4\u8FC7\u5B54\u540E\u4E0D\u518D\u8FDE\u901A\uFF0C\u4FDD\u7559\u90E8\u5206\u8D70\u7EBF`, "warn");
          continue;
        }
        this.netRendered.delete(nm);
        this.routedEdges.delete(nm);
        this.plannedVias = this.plannedVias.filter((v) => v.net !== nm);
        this.dynamicObstacles = this.dynamicObstacles.filter((o) => o.net !== nm);
        this.log(`\u7EC8\u68C0: ${nm} \u62C6\u9664\u8FDD\u89C4\u8FC7\u5B54\u540E\u4E0D\u518D\u8FDE\u901A\uFF0C\u6E05\u7A7A\u91CD\u5E03`, "warn");
      }
    }
    for (const nm of touched) {
      const ps = this.netRendered.get(nm) ?? [];
      this.dynamicObstacles = this.dynamicObstacles.filter(
        (o) => !(o.net === nm && (o.group?.startsWith("trk:") || o.group?.startsWith("via:")))
      );
      if (ps.length)
        this.addRenderedToObstacles(mergePrims(ps));
      for (const v of this.plannedVias) {
        if (v.net !== nm)
          continue;
        this.dynamicObstacles.push({
          id: `via${this.obstacleIdCounter++}`,
          kind: "circle",
          x: v.x,
          y: v.y,
          r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
          net: nm,
          layer: void 0,
          group: `via:${nm}:${v.x},${v.y}`,
          noPrune: true
        });
      }
      this.callbacks.onNetUpdate?.(
        nm,
        mergePrims(ps),
        this.plannedVias.filter((v) => v.net === nm),
        ps.length > 0,
        void 0
      );
    }
  },
  /**
   * 网内连通性（并查集）：图元端点按 0.1mil 量化；过孔 L1/L2 桥接；
   * 焊盘按铜皮半径接入（TH 焊盘双层互连）。
   */
  netIsConnected(name, ps, vs) {
    const pads = this.allPads.filter((p) => p.net === name);
    if (pads.length <= 1)
      return true;
    const round = (v) => Math.round(v * 10) / 10;
    const key = (x, y, layer) => `${round(x)}|${round(y)}|${layer}`;
    const parent = /* @__PURE__ */ new Map();
    const find = (k) => {
      let r = k;
      while (parent.get(r) !== r)
        r = parent.get(r);
      let c = k;
      while (parent.get(c) !== c) {
        const n = parent.get(c);
        parent.set(c, r);
        c = n;
      }
      return r;
    };
    const node = (k) => {
      if (!parent.has(k))
        parent.set(k, k);
      return k;
    };
    const union = (a, b) => {
      const ra = find(a), rb = find(b);
      if (ra !== rb)
        parent.set(ra, rb);
    };
    const endsOf = (p) => {
      if (p.kind === "line")
        return [{ x: p.x1, y: p.y1 }, { x: p.x2, y: p.y2 }];
      const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
      return [
        { x: (p.cx ?? 0) + r * Math.cos(a0), y: (p.cy ?? 0) + r * Math.sin(a0) },
        { x: (p.cx ?? 0) + r * Math.cos(a0 + sw), y: (p.cy ?? 0) + r * Math.sin(a0 + sw) }
      ];
    };
    for (const p of ps) {
      const e = endsOf(p);
      union(node(key(e[0].x, e[0].y, p.layer)), node(key(e[1].x, e[1].y, p.layer)));
    }
    for (const v of vs)
      union(node(key(v.x, v.y, 1)), node(key(v.x, v.y, 2)));
    for (const pd of pads) {
      const th = pd.layer === 12;
      const layers = th ? [1, 2] : [pd.layer];
      const body = pd.bodyRadius || pd.radius;
      const roots2 = layers.map((L) => node(key(pd.x, pd.y, L)));
      for (let i = 1; i < roots2.length; i++)
        union(roots2[0], roots2[i]);
      for (const p of ps) {
        if (!layers.includes(p.layer))
          continue;
        for (const e of endsOf(p)) {
          if (Math.hypot(e.x - pd.x, e.y - pd.y) <= body)
            union(roots2[0], node(key(e.x, e.y, p.layer)));
        }
      }
    }
    const roots = /* @__PURE__ */ new Set();
    for (const pd of pads) {
      const L = pd.layer === 12 ? 1 : pd.layer;
      roots.add(find(node(key(pd.x, pd.y, L))));
    }
    return roots.size <= 1;
  },
  /**
   * 铜皮级连通复审（终审谓词）：并查集节点 = 走线/圆弧/过孔/焊盘，
   * 按**铜皮实际搭接**合并 —— 走线端点搭接、走线中段跨过焊盘铜皮、
   * 圆角接缝的 ≤2mil 端点错位（铜皮仍重叠）都算连通。与 EDA 的
   * Connectivity 口径对齐；netIsConnected 的端点量化图在此会误杀
   * 圆角化网络，只适合「宁可错杀」的拆除决策。
   */
  /**
   * 铜皮级连通判定（原 TS 实现已迁入 WASM rb_geo_copper_connected）：
   * 图元 3 点 / 弧 12° 采样 + 过孔/焊盘精确形状距离并查集，判定全部焊盘是否同分量。
   * 无 TS 回退：WASM 不可用判不连通（保守拒绝候选）。
   */
  netCopperConnected(name, ps, vs) {
    const pads = this.allPads.filter((p) => p.net === name);
    if (pads.length <= 1)
      return true;
    const w = this.netW(name);
    const geo = getGeoWasm();
    if (!geo)
      return false;
    const primsIn = ps.map((p) => geoPrimInput(p, p.layer ?? 0));
    const viasIn = vs.map((v) => ({ x: v.x, y: v.y, dia: v.dia || 24 }));
    const padsIn = pads.map((pd) => {
      const sf = geoPadShapeFields(this.padDistInfo(pd).shape);
      const layerMask = pd.layer === 12 ? 3 : pd.layer === 1 ? 1 : pd.layer === 2 ? 2 : 0;
      return geoPadInput(pd, sf, pd.bodyRadius || pd.radius, layerMask);
    });
    const res = geo.copperConnected(primsIn, padsIn, viasIn, w);
    return res === null ? false : res;
  }
};
function installCleanMethods(proto) {
  Object.assign(proto, methods5);
}

// src/router/planning-engine-grid.ts
var methods6 = {
  /**
   * 网格 A* 兜底（单条连接）：可视图失败后接管。
   *
   * 网格求解把障碍光栅化成占据图，从焊盘内部多点起步，因此能处理
   * 可视图的固有盲区：端点被邻盘净距圈覆盖、路径需要从任意点穿过。
   * 返回的折线/过孔在生成时已按膨胀障碍避让，最后再做一次焊盘净距复核。
   */
  /**
   * 网格分辨率：按「走廊面积 + 焊盘密度」动态选择，让单次 A* 的格数可控。
   *
   * 旧实现固定 cell=4：1200mil 跨度走廊 ≈ 55 万格/层，实测单板 1321 次网格
   * 调用累计 3.4 亿格、78s（占总时长 65%）。格数按面积反比于 cell²，所以
   * 只要把「每格能表达的最小缝隙」交给焊盘密度决定，长走廊就能用粗格跑。
   *
   *  - byArea：按目标格数（默认 12 万/次）反解 cell；
   *  - byDensity：走廊附近焊盘铜皮的最小缝隙（格距大于缝隙就表达不出通道），
   *    夹在 [4, 12]；
   * 最终 clamp 到 [4, 16]。真密集区（0.5mm 排）缝隙 ~4mil → 仍是 4。
   */
  gridCellFor(a, b) {
    const env = Number(globalThis.__RB_GRID_CELL__);
    if (Number.isFinite(env) && env > 0)
      return env;
    const span = Math.hypot(b.x - a.x, b.y - a.y);
    const margin = span * 0.6 + 150;
    const w = Math.abs(b.x - a.x) + 2 * margin;
    const h = Math.abs(b.y - a.y) + 2 * margin;
    const target = Number(globalThis.__RB_GRID_TARGET_CELLS__) || 12e4;
    const byArea = Math.sqrt(w * h / Math.max(1e4, target));
    const near = [];
    for (const pd of this.allPads) {
      if (pointSegDist(pd.x, pd.y, a.x, a.y, b.x, b.y) < (pd.radius || 0) + 90)
        near.push(pd);
    }
    let gap = Infinity;
    const limit = Math.min(near.length, 120);
    for (let i = 0; i < limit; i++) {
      for (let j = i + 1; j < limit; j++) {
        const d = Math.hypot(near[i].x - near[j].x, near[i].y - near[j].y) - (near[i].radius || 0) - (near[j].radius || 0);
        if (d < gap)
          gap = d;
      }
    }
    const byDensity = Number.isFinite(gap) ? Math.max(4, Math.min(12, gap)) : 4;
    return Math.max(4, Math.min(16, Math.max(byArea, byDensity)));
  },
  /**
   * 直连快判：两点之间的直线是否已经满足净距（障碍半径已含线宽/2 + 间距）。
   * 用于跳过「网格 A* 布线 → 再优化」里最贵的一步：能直连的边占大多数，
   * 单次网格要 10~300ms，而这里是 O(障碍数) 的纯几何判断（~0.1ms）。
   */
  directLineClear(a, b, layer, netName) {
    const obs = this.layerObstacles(netName, layer, true);
    for (const o of obs) {
      if (o.soft)
        continue;
      if (o.net && o.net === netName)
        continue;
      if (o.layer !== void 0 && o.layer !== layer)
        continue;
      if (o.kind === "circle") {
        if (pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < o.r)
          return false;
      } else {
        const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
        const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
        const steps = Math.min(48, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
        for (let s = 0; s <= steps; s++) {
          const t = s / steps;
          if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, a.x, a.y, b.x, b.y) < o.r)
            return false;
        }
      }
    }
    return true;
  },
  async gridFallbackEdge(src, dst, netName) {
    if (this.checkCancelled())
      return null;
    if (this.gridBudgetMs <= 0)
      return null;
    const layers = this.hasBottomLayer ? [1, 2] : [1];
    const obstacles = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, netName),
      ...this.dynamicObstacles
    ];
    const vs = this.netVia(netName);
    const viaDia = vs.dia;
    const viaHole = vs.hole;
    const t0 = Date.now();
    const gridCell = this.gridCellFor({ x: src.x, y: src.y }, { x: dst.x, y: dst.y });
    const res = await gridRoute({
      src: { x: src.x, y: src.y },
      dst: { x: dst.x, y: dst.y },
      srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
      dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
      srcReleases: this.padReleases(src, gridCell),
      dstReleases: this.padReleases(dst, gridCell),
      srcPadLayers: this.padLayers(src),
      dstPadLayers: this.padLayers(dst),
      obstacles,
      net: netName,
      layers,
      cell: gridCell,
      viaCostMil: Math.max(150, this.maxW() * 22),
      ...this.gridViaExtras(),
      viaInPad: this.allowViaInPad,
      budgetMs: Math.min(2e3, Math.max(400, this.gridBudgetMs)),
      isCancelled: () => this.checkCancelled()
    });
    this.gridBudgetMs -= Date.now() - t0;
    if (!res.ok || !res.prims.length) {
      if (globalThis.__RB_GRID_DEBUG__) {
        this.log(`[grid-debug] ${netName} ${src.id}(L${src.layer}\u2192[${this.padLayers(src)}]) \u2192 ${dst.id}(L${dst.layer}\u2192[${this.padLayers(dst)}]) \u5931\u8D25 ok=${res.ok} prims=${res.prims.length} cell=${res.cell} ${res.debug ?? ""}`, "warn");
      }
      return null;
    }
    const vias = [];
    const needVV = (viaHole || 12) + (this.drc.holeToHoleMil ?? 12) + 0.2;
    const viaOk = (x, y) => {
      if (!this.viaPadClear(x, y, viaDia / 2, netName))
        return false;
      if (!this.viaObstacleClear(x, y, obstacles, viaDia / 2, netName))
        return false;
      for (const w of vias)
        if (Math.hypot(w.x - x, w.y - y) < needVV)
          return false;
      return true;
    };
    const segClearObs = (x1, y1, x2, y2, layer) => {
      const minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
      const miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
      for (const o of obstacles) {
        if (o.soft || o.net === netName)
          continue;
        if (o.layer !== void 0 && o.layer !== layer)
          continue;
        const rr = o.r + 0.4;
        if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy)
          continue;
        if (o.kind === "circle") {
          if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr)
            return false;
        } else {
          const ox2 = o.x2 ?? o.x, oy2 = o.y2 ?? o.y;
          const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - o.x, oy2 - o.y) / Math.max(0.9 * o.r, 0.5))));
          for (let s = 0; s <= steps; s++) {
            const t = s / steps;
            if (pointSegDist(o.x + (ox2 - o.x) * t, o.y + (oy2 - o.y) * t, x1, y1, x2, y2) < rr)
              return false;
          }
        }
      }
      return true;
    };
    for (const v of res.vias) {
      let vx = v.x, vy = v.y;
      if (!viaOk(vx, vy)) {
        const endsNear = (p) => {
          if (p.kind === "line") {
            return Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1 || Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1;
          }
          const a0 = p.startAngle ?? 0, sw = p.sweep ?? 0, r = p.r ?? 0;
          const sx = (p.cx ?? 0) + r * Math.cos(a0), sy = (p.cy ?? 0) + r * Math.sin(a0);
          const ex = (p.cx ?? 0) + r * Math.cos(a0 + sw), ey = (p.cy ?? 0) + r * Math.sin(a0 + sw);
          return Math.hypot(sx - v.x, sy - v.y) < 1 || Math.hypot(ex - v.x, ey - v.y) < 1;
        };
        const incident = res.prims.filter(endsNear);
        const inc = incident.filter((p) => p.kind === "line");
        let moved = false;
        if (inc.length === incident.length) {
          for (const dist2 of [0.4, 0.8, 1.2, 1.8, 2.4, 3]) {
            for (let k = 0; k < 16 && !moved; k++) {
              const a = k * Math.PI / 8;
              const nx = v.x + Math.cos(a) * dist2, ny = v.y + Math.sin(a) * dist2;
              if (!viaOk(nx, ny))
                continue;
              let ok = true;
              for (const p of inc) {
                const ax = Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1 ? nx : p.x1;
                const ay = Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1 ? ny : p.y1;
                const bx = Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1 ? nx : p.x2;
                const by = Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1 ? ny : p.y2;
                if (!segClearObs(ax, ay, bx, by, p.layer)) {
                  ok = false;
                  break;
                }
              }
              if (!ok)
                continue;
              for (const p of inc) {
                if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1) {
                  p.x1 = nx;
                  p.y1 = ny;
                } else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1) {
                  p.x2 = nx;
                  p.y2 = ny;
                }
              }
              vx = nx;
              vy = ny;
              moved = true;
            }
            if (moved)
              break;
          }
        }
        if (!moved) {
          if (globalThis.__RB_GRID_DEBUG__)
            this.log(`[grid-debug] ${netName} \u7F51\u683C\u7ED3\u679C\u8FC7\u5B54(${v.x.toFixed(0)},${v.y.toFixed(0)}) \u7CBE\u786E\u51C0\u8DDD\u4E0D\u8FC7\u4E14\u65E0\u6CD5\u5FAE\u79FB`, "warn");
          return null;
        }
      }
      vias.push({ net: netName, x: vx, y: vy, dia: viaDia, hole: viaHole });
    }
    const prims = res.prims.map((p) => p.kind === "line" ? { kind: "line", net: netName, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 } : {
      kind: "arc",
      net: netName,
      layer: p.layer,
      cx: p.cx,
      cy: p.cy,
      r: p.r,
      startAngle: p.startAngle,
      sweep: p.sweep
    });
    this.log(`\u7F51\u7EDC ${netName}: ${src.id}\u2192${dst.id} \u7531\u7F51\u683C\u515C\u5E95\u5E03\u901A\uFF08${prims.length} \u6BB5${vias.length ? `\uFF0C${vias.length} \u8FC7\u5B54` : ""}\uFF09`, "info");
    return { prims, vias };
  },
  /** 多网快照（撕毁类动作回滚用）：图元、过孔、已完成边 */
  snapshotNets(names) {
    const snap = /* @__PURE__ */ new Map();
    for (const n of names) {
      snap.set(n, {
        prims: [...this.netRendered.get(n) ?? []],
        vias: this.plannedVias.filter((v) => v.net === n),
        doneEdges: new Set(this.routedEdges.get(n) ?? [])
      });
    }
    return snap;
  },
  /** 按快照整体恢复（含过孔障碍重登与画布同步） */
  restoreNets(snap, savedOrder, networks) {
    for (const n of snap.keys())
      this.ripupNetInternal(n, true);
    for (const [n, sv] of snap) {
      if (sv.prims.length) {
        this.netRendered.set(n, [...sv.prims]);
        this.addRenderedToObstacles(mergePrims(sv.prims));
      }
      this.routedEdges.set(n, new Set(sv.doneEdges));
      this.plannedVias = this.plannedVias.filter((v) => v.net !== n).concat(sv.vias);
      for (const v of sv.vias) {
        this.dynamicObstacles.push({
          id: `via${this.obstacleIdCounter++}`,
          kind: "circle",
          x: v.x,
          y: v.y,
          r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
          net: v.net,
          layer: void 0,
          group: `via:${v.net}:${v.x},${v.y}`,
          noPrune: true
        });
      }
    }
    this.routedOrder = [...savedOrder];
    for (const [n, sv] of snap) {
      const nn = networks.find((x) => x.name === n);
      this.callbacks.onNetUpdate?.(n, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, nn ? this.padProgress(nn) : void 0);
    }
  },
  /**
   * 拥挤协商终局（PathFinder 式）。
   *
   * 逐网单跑实测：case12 全部 40 个失败网、case9 全部 10 个失败网单独放在
   * 洁净板上都能布通 —— 差的不是几何，是「谁占走廊」的联合收敛。顺序撕毁
   * 的「绝不净损失已布网」约束让每个局部动作都滚不动全局（局部最小值）。
   *
   * 这里换成协商：失败网的缺失边在「异网铜皮只计罚分、不硬挡」的网格上
   * 求最小代价路径，得到必须让路的网集合；撕掉它们 → 布本网 → 重布被撕网。
   * 采纳条件是**整板布通数严格增加**（允许拿一个网换两个网，这是与撕毁
   * 动作的本质区别）；否则整体回滚，并给被穿越网加历史罚分 —— 下一轮
   * A* 会主动绕开反复冲突的网，逐轮把拥挤摊开。所有提交仍走 routeNetEdges
   * 的标准链（含提交互检），DRC 口径不变。
   */
  async negotiatePhase(networks, deadline) {
    const hist = /* @__PURE__ */ new Map();
    const padCount = new Map(networks.map((n) => [n.name, n.pads.length]));
    const maxIter = Number(globalThis.__RB_NEG_ITERS__) || 6;
    let clusterTried = 0;
    const swapHist = /* @__PURE__ */ new Map();
    const failedThisPhase = /* @__PURE__ */ new Set();
    this.gridBudgetMs = Math.max(this.gridBudgetMs, 6e4);
    for (let it = 0; it < maxIter; it++) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const pending = networks.filter((n) => !this.routedOrder.includes(n.name));
      if (!pending.length)
        break;
      pending.sort((a, b) => {
        const fa = failedThisPhase.has(a.name) ? 1 : 0;
        const fb = failedThisPhase.has(b.name) ? 1 : 0;
        return fa - fb || this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
      });
      const before = this.routedOrder.length;
      let tried = 0, accepted = 0, swaps = 0;
      const ripCache = /* @__PURE__ */ new Map();
      for (const net of pending) {
        if (this.checkCancelled() || Date.now() > deadline)
          break;
        if (this.routedOrder.includes(net.name))
          continue;
        tried++;
        const r = await this.negotiateNet(net, networks, hist, padCount, deadline, ripCache, swapHist);
        if (r) {
          accepted++;
          if (r === 2)
            swaps++;
          failedThisPhase.delete(net.name);
          ripCache.clear();
        } else {
          failedThisPhase.add(net.name);
        }
      }
      if (pending.length >= 2 && clusterTried < 2 && !this.checkCancelled() && deadline - Date.now() > 4e4 && globalThis.__RB_NEG_NO_CLUSTER__ !== 1 && (!accepted || swaps >= 2)) {
        clusterTried++;
        const memberPool = [...pending].sort((a, b) => (swapHist.get(b.name) ?? 0) - (swapHist.get(a.name) ?? 0) || this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));
        const clusterGroup = memberPool.slice(0, 4);
        const histBlockers = [...swapHist.keys()].filter((n) => this.routedOrder.includes(n));
        tried++;
        if (await this.negotiateCluster(clusterGroup, networks, hist, padCount, deadline, ripCache, histBlockers))
          accepted++;
      }
      this.log(`\u62E5\u6324\u534F\u5546\u7B2C ${it + 1} \u8F6E\uFF1A\u5C1D\u8BD5 ${tried}\uFF0C\u91C7\u7EB3 ${accepted}\uFF0C\u5E03\u901A ${before} \u2192 ${this.routedOrder.length}`, "info");
      if (!accepted)
        break;
    }
  },
  /**
   * 单边独走路径的让路集合：可视图在「只有静态障碍+焊盘」的世界里求本边
   * 最短路（与 soloRoute 同口径，但只算这一条边），返回路径图元、过孔与
   * 压到的异网名单。无独走路径返回 null。
   * PathFinder 的意向路由复用同一世界口径（异网铜皮可压，清判再结算）。
   */
  async soloEdgeCrossing(src, dst, netName, soft) {
    const layer = getRoutingLayer(src, dst);
    const attempt = async (ly) => {
      const obs = this.layerObstacles(netName, ly, false);
      return await this.directEdgeRoute(src, dst, netName, ly, obs) ?? await this.candidateEdgeRoute(src, dst, netName, ly, obs);
    };
    let prims = await attempt(layer);
    if (!prims && layer === 1 && this.hasBottomLayer && bottomCapable(src) && bottomCapable(dst))
      prims = await attempt(2);
    let vias = [];
    if (!prims && this.hasBottomLayer) {
      const saved = this.dynamicObstacles;
      const movable = (o) => {
        const g = o.group ?? "";
        return !!o.net && o.net !== netName && (g.startsWith("trk:") || g.startsWith("via:"));
      };
      this.dynamicObstacles = saved.filter((o) => !movable(o));
      const savedVias = this.plannedVias;
      this.plannedVias = savedVias.filter((v) => v.net === netName);
      try {
        const vc = await this.viaEdgeCandidate(src, dst, netName);
        if (vc) {
          prims = vc.prims;
          vias = vc.vias;
          for (const v of vc.vias) {
            prims = [
              ...prims,
              { kind: "line", net: netName, layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y },
              { kind: "line", net: netName, layer: 2, x1: v.x, y1: v.y, x2: v.x, y2: v.y }
            ];
          }
        }
      } finally {
        this.dynamicObstacles = saved;
        this.plannedVias = savedVias;
      }
    }
    if (!prims)
      return null;
    const out = /* @__PURE__ */ new Set();
    const probe = [...prims];
    for (const v of vias) {
      probe.push({ kind: "line", net: netName, layer: 1, x1: v.x, y1: v.y, x2: v.x, y2: v.y });
      probe.push({ kind: "line", net: netName, layer: 2, x1: v.x, y1: v.y, x2: v.x, y2: v.y });
    }
    for (const p of probe) {
      const pts = this.primPoints([p], 5);
      for (const o of soft) {
        if (!o.net || o.net === netName || out.has(o.net))
          continue;
        if (o.layer !== void 0 && o.layer !== p.layer)
          continue;
        for (const pt of pts) {
          if (Math.abs(o.x - pt.x) > o.r || Math.abs(o.y - pt.y) > o.r)
            continue;
          if (Math.hypot(o.x - pt.x, o.y - pt.y) < o.r) {
            out.add(o.net);
            break;
          }
        }
      }
    }
    return { prims, vias, crossed: [...out] };
  }
};
function installGridMethods(proto) {
  Object.assign(proto, methods6);
}

// src/router/planning-engine-negotiate.ts
var methods7 = {
  /**
   * 让路集合：缺失边在「异网铜皮只计罚分、不硬挡」的罚分网格上求
   * 「撕谁最便宜」的路径（网格表示不了的边回退可视图独走路径），
   * 返回需要让路的网络名（升序）。null = 某条缺失边在洁净世界里都
   * 无路（不是拥挤问题，协商帮不上）。
   */
  async computeNetRipSet(net, hist, padCount, deadline) {
    const __nd = !!globalThis.__RB_NEG_DEBUG__;
    const edges = this.computeMST(net.pads);
    const done = this.routedEdges.get(net.name) ?? /* @__PURE__ */ new Set();
    const missing = edges.filter(([si, di]) => !done.has(`${net.pads[si].id}->${net.pads[di].id}`));
    if (!missing.length)
      return [];
    const hard = [...this.staticObstacles, ...this.padObstacles(this.allPads, net.name)];
    const soft = [];
    for (const o of this.dynamicObstacles) {
      const g = o.group ?? "";
      if (o.net && o.net !== net.name && (g.startsWith("trk:") || g.startsWith("via:")))
        soft.push(o);
      else
        hard.push(o);
    }
    const penaltyOf = (n) => {
      const routed = this.routedOrder.includes(n);
      const base = routed ? 70 + 12 * (padCount.get(n) ?? 4) : 25;
      return base * (1 + (hist.get(n) ?? 0));
    };
    const layers = this.hasBottomLayer ? [1, 2] : [1];
    const gridCell = Number(globalThis.__RB_GRID_CELL__) || 4;
    const crossed = /* @__PURE__ */ new Set();
    for (const [si, di] of missing) {
      if (this.checkCancelled() || Date.now() > deadline)
        return null;
      const src = net.pads[si], dst = net.pads[di];
      const res = await gridRoute({
        src: { x: src.x, y: src.y },
        dst: { x: dst.x, y: dst.y },
        srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
        dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
        srcReleases: this.padReleases(src, gridCell),
        dstReleases: this.padReleases(dst, gridCell),
        srcPadLayers: this.padLayers(src),
        dstPadLayers: this.padLayers(dst),
        obstacles: hard,
        penaltyObstacles: soft,
        penaltyOf,
        net: net.name,
        layers,
        cell: gridCell,
        viaCostMil: Math.max(150, this.maxW() * 22),
        ...this.gridViaExtras(),
        viaInPad: this.allowViaInPad,
        budgetMs: 1500,
        isCancelled: () => this.checkCancelled()
      });
      if (!res.ok) {
        const solo = await this.soloEdgeCrossing(src, dst, net.name, soft);
        if (!solo) {
          if (__nd)
            this.log(`[neg] ${net.name} ${src.id}\u2192${dst.id} \u7F51\u683C\u4E0E\u72EC\u8D70\u90FD\u65E0\u8DEF\uFF08${res.debug ?? ""}\uFF09`, "info");
          return null;
        }
        for (const c of solo.crossed)
          crossed.add(c);
        continue;
      }
      for (const c of res.crossed ?? [])
        crossed.add(c);
    }
    return [...crossed].filter((n) => n !== net.name).sort();
  },
  /**
   * 单网协商动作。返回 0=拒绝（回滚），1=严格增益采纳，2=换位采纳
   *（布通数持平、目标进一网掉一网 —— 乒乓死锁的信号，调用方据此升级
   * 集群协商）。
   */
  async negotiateNet(net, networks, hist, padCount, deadline, ripCache, swapHist) {
    const __nd = !!globalThis.__RB_NEG_DEBUG__;
    let rip0 = ripCache?.get(net.name);
    if (rip0 === void 0) {
      rip0 = await this.computeNetRipSet(net, hist, padCount, deadline);
      ripCache?.set(net.name, rip0);
    }
    if (rip0 === null)
      return 0;
    const rip = rip0;
    const maxRip = Number(globalThis.__RB_NEG_MAXRIP__) || 10;
    if (rip.length > maxRip) {
      if (__nd)
        this.log(`[neg] ${net.name} \u9700\u8BA9\u8DEF ${rip.length} \u7F51\uFF08>${maxRip}\uFF09\uFF0C\u8DF3\u8FC7`, "info");
      for (const c of rip)
        hist.set(c, (hist.get(c) ?? 0) + 0.5);
      return 0;
    }
    const savedOrder = [...this.routedOrder];
    const snap = this.snapshotNets([net.name, ...rip]);
    const before = this.routedOrder.length;
    for (const c of rip)
      this.ripupNet(c);
    const perNet = Number(globalThis.__RB_NEG_NET_MS__) || 5e3;
    const capAt = () => Math.min(deadline, Date.now() + perNet);
    await this.routeNetEdges(net, "full", capAt());
    const ripNets = rip.map((c) => networks.find((x) => x.name === c)).filter((x) => !!x).sort((a, b) => a.pads.length - b.pads.length);
    for (const rn of ripNets) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const ok = await this.routeNetEdges(rn, "full", capAt());
      if (!ok && rn.pads.length === 2 && Date.now() < deadline)
        await this.tryViaFallback(rn);
    }
    const targetGained = this.routedOrder.includes(net.name);
    const lost = savedOrder.filter((n) => !this.routedOrder.includes(n));
    let after = this.routedOrder.length;
    if (after > before || targetGained && after === before && lost.length === 1) {
      if (after === before) {
        hist.set(lost[0], (hist.get(lost[0]) ?? 0) + 0.5);
        if (swapHist) {
          swapHist.set(lost[0], (swapHist.get(lost[0]) ?? 0) + 1);
          swapHist.set(net.name, (swapHist.get(net.name) ?? 0) + 1);
        }
        const ln = networks.find((x) => x.name === lost[0]);
        if (ln && !this.checkCancelled() && Date.now() < deadline) {
          await this.routeNetEdges(ln, "full", Math.min(deadline, Date.now() + perNet * 2));
          after = this.routedOrder.length;
        }
      }
      this.log(`\u62E5\u6324\u534F\u5546\uFF1A${net.name} \u8BA9\u8DEF [${rip.join(", ") || "\u65E0"}]\uFF0C\u5E03\u901A ${before} \u2192 ${after}${lost.length ? `\uFF08\u6389\u51FA\uFF1A${lost.join(", ")}${after > before ? "\uFF0C\u5DF2\u6551\u56DE" : ""}\uFF09` : ""}`, "success");
      return after === before ? 2 : 1;
    }
    this.restoreNets(snap, savedOrder, networks);
    for (const c of rip)
      hist.set(c, (hist.get(c) ?? 0) + 1);
    if (__nd)
      this.log(`[neg] ${net.name} \u8BA9\u8DEF [${rip.join(", ")}] \u65E0\u51C0\u589E\u76CA\uFF08${before}\u2192${after}\uFF09\uFF0C\u56DE\u6EDA`, "info");
    return 0;
  },
  /**
   * 软提交缺失边：硬障碍只剩静态+焊盘（异网铜皮全软化计罚分），过孔
   * 只查焊盘净距与同网孔距（绝对 DRC），跨网重叠交给阶段末清判。
   * 提交即入账 netRendered/plannedVias/动态障碍 —— 后续意向路径看得见
   * 先行的重叠态，历史罚分逼惯犯走廊让位。
   */
  async pfTentativeRoute(net, hist, deadline) {
    const edges = this.computeMST(net.pads);
    const done = this.routedEdges.get(net.name) ?? /* @__PURE__ */ new Set();
    const edgeKey = (si, di) => `${net.pads[si].id}->${net.pads[di].id}`;
    const missing = edges.filter(([si, di]) => !done.has(edgeKey(si, di)));
    if (!missing.length)
      return true;
    const gridCell = Number(globalThis.__RB_GRID_CELL__) || 4;
    const layers = this.hasBottomLayer ? [1, 2] : [1];
    const penaltyOf = (n) => {
      const h = hist.get(n) ?? 0;
      return (40 + 8 * this.allPads.filter((p) => p.net === n).length) * (1 + h) * (1 + h * 0.5);
    };
    let anyCommitted = false;
    for (const [si, di] of missing) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const src = net.pads[si], dst = net.pads[di];
      const t0 = Date.now();
      const res = await gridRoute({
        src: { x: src.x, y: src.y },
        dst: { x: dst.x, y: dst.y },
        srcPad: { x: src.x, y: src.y, r: src.bodyRadius || src.radius, viaKeepoutR: this.padViaKeepout(src) },
        dstPad: { x: dst.x, y: dst.y, r: dst.bodyRadius || dst.radius, viaKeepoutR: this.padViaKeepout(dst) },
        srcReleases: this.padReleases(src, gridCell),
        dstReleases: this.padReleases(dst, gridCell),
        srcPadLayers: this.padLayers(src),
        dstPadLayers: this.padLayers(dst),
        obstacles: [...this.staticObstacles, ...this.padObstacles(this.allPads, net.name)],
        penaltyObstacles: this.dynamicObstacles,
        penaltyOf,
        net: net.name,
        layers,
        cell: gridCell,
        viaCostMil: Math.max(150, this.maxW() * 22),
        ...this.gridViaExtras(),
        viaInPad: this.allowViaInPad,
        budgetMs: Math.min(2500, Math.max(600, deadline - Date.now())),
        isCancelled: () => this.checkCancelled()
      });
      this.gridBudgetMs -= Date.now() - t0;
      if (!res.ok || !res.prims.length) {
        const soft = this.dynamicObstacles;
        const solo = await this.soloEdgeCrossing(src, dst, net.name, soft);
        if (!solo)
          continue;
        const rds2 = this.netRendered.get(net.name) ?? [];
        rds2.push(...solo.prims);
        this.netRendered.set(net.name, rds2);
        this.addRenderedToObstacles(solo.prims);
        this.plannedVias.push(...solo.vias);
        for (const v of solo.vias) {
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: net.name,
            layer: void 0,
            group: `via:${net.name}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        done.add(edgeKey(si, di));
        anyCommitted = true;
        for (const c of solo.crossed)
          hist.set(c, (hist.get(c) ?? 0) + 0.5);
        continue;
      }
      const vs = this.netVia(net.name);
      const viaDia = vs.dia;
      const viaHole = vs.hole;
      const needVV = viaHole + (this.drc.holeToHoleMil ?? 12) + 0.2;
      const newVias = [];
      let viaOk = true;
      for (const v of res.vias) {
        if (!this.viaPadClear(v.x, v.y, viaDia / 2, net.name)) {
          viaOk = false;
          break;
        }
        for (const w of [...this.plannedVias.filter((x) => x.net === net.name), ...newVias]) {
          if (Math.hypot(w.x - v.x, w.y - v.y) < needVV) {
            viaOk = false;
            break;
          }
        }
        if (!viaOk)
          break;
        newVias.push({ net: net.name, x: v.x, y: v.y, dia: viaDia, hole: viaHole });
      }
      if (!viaOk)
        continue;
      const prims = res.prims.map((p) => p.kind === "line" ? { kind: "line", net: net.name, layer: p.layer, x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2 } : { kind: "arc", net: net.name, layer: p.layer, cx: p.cx, cy: p.cy, r: p.r, startAngle: p.startAngle, sweep: p.sweep });
      const rds = this.netRendered.get(net.name) ?? [];
      rds.push(...prims);
      this.netRendered.set(net.name, rds);
      this.addRenderedToObstacles(prims);
      this.plannedVias.push(...newVias);
      for (const v of newVias) {
        this.dynamicObstacles.push({
          id: `via${this.obstacleIdCounter++}`,
          kind: "circle",
          x: v.x,
          y: v.y,
          r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
          net: net.name,
          layer: void 0,
          group: `via:${net.name}:${v.x},${v.y}`,
          noPrune: true
        });
      }
      done.add(edgeKey(si, di));
      anyCommitted = true;
      for (const c of res.crossed ?? [])
        hist.set(c, (hist.get(c) ?? 0) + 0.5);
    }
    this.routedEdges.set(net.name, done);
    this.pfTentative.add(net.name);
    return anyCommitted;
  },
  /** 跨网铜皮搭接检测（清判用）：本网任一图元与**已合法世界**的铜皮重叠即为脏 */
  pfOverlapsOther(name, legalNets) {
    const w = this.maxW();
    const mine = this.netRendered.get(name) ?? [];
    const myVias = this.plannedVias.filter((v) => v.net === name);
    for (const other of legalNets) {
      if (other === name)
        continue;
      const op = this.netRendered.get(other) ?? [];
      if (!op.length)
        continue;
      const ov = this.plannedVias.filter((v) => v.net === other);
      for (const p of mine) {
        if (p.kind !== "line")
          continue;
        const pminx = Math.min(p.x1, p.x2) - w, pmaxx = Math.max(p.x1, p.x2) + w;
        const pminy = Math.min(p.y1, p.y2) - w, pmaxy = Math.max(p.y1, p.y2) + w;
        const midX = (p.x1 + p.x2) / 2, midY = (p.y1 + p.y2) / 2;
        for (const q of op) {
          if (q.kind !== "line" || q.layer !== p.layer)
            continue;
          if (pmaxx < Math.min(q.x1, q.x2) || pminx > Math.max(q.x1, q.x2))
            continue;
          if (pmaxy < Math.min(q.y1, q.y2) || pminy > Math.max(q.y1, q.y2))
            continue;
          if (pointSegDist(midX, midY, q.x1, q.y1, q.x2, q.y2) <= w)
            return true;
          if (pointSegDist(p.x1, p.y1, q.x1, q.y1, q.x2, q.y2) <= w)
            return true;
          if (pointSegDist(p.x2, p.y2, q.x1, q.y1, q.x2, q.y2) <= w)
            return true;
        }
        for (const v of ov) {
          if (v.x < pminx || v.x > pmaxx || v.y < pminy || v.y > pmaxy)
            continue;
          if (Math.hypot(v.x - midX, v.y - midY) <= (v.dia || 24) / 2 + w / 2)
            return true;
          if (Math.hypot(v.x - p.x1, v.y - p.y1) <= (v.dia || 24) / 2 + w / 2)
            return true;
          if (Math.hypot(v.x - p.x2, v.y - p.y2) <= (v.dia || 24) / 2 + w / 2)
            return true;
        }
      }
      for (const v of myVias) {
        for (const q of op) {
          if (q.kind !== "line")
            continue;
          if (pointSegDist(v.x, v.y, q.x1, q.y1, q.x2, q.y2) <= (v.dia || 24) / 2 + w / 2)
            return true;
        }
      }
    }
    return false;
  },
  /**
   * PathFinder 相位：软提交意向 → 迭代（历史罚分驱动换位）→ 清判。
   * 清判按提交顺序贪心：与「已合法世界」无重叠的意向网转正；重叠网用
   * 标准严格口径重布一次，仍不行则拆除（回到失败网，残段语义）。
   */
  async pathfinderPhase(networks, deadline) {
    const iters = Number(globalThis.__RB_PF_ITERS__) || 3;
    const hist = /* @__PURE__ */ new Map();
    this.gridBudgetMs = Math.max(this.gridBudgetMs, 6e4);
    const legalNames = [...this.routedOrder];
    const worldSnap = this.snapshotNets(legalNames);
    const savedOrder = [...this.routedOrder];
    this.pfTentative.clear();
    for (let it = 0; it < iters; it++) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const all = [...networks].sort((a, b) => {
        const pa = this.routedOrder.includes(a.name) || this.pfTentative.has(a.name) ? 1 : 0;
        const pb = this.routedOrder.includes(b.name) || this.pfTentative.has(b.name) ? 1 : 0;
        return pa - pb || (hist.get(b.name) ?? 0) - (hist.get(a.name) ?? 0) || this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
      });
      let rerouted2 = 0;
      for (const net of all) {
        if (this.checkCancelled() || Date.now() > deadline)
          break;
        this.ripupNetInternal(net.name, true);
        if (await this.pfTentativeRoute(net, hist, deadline))
          rerouted2++;
      }
      this.log(`PathFinder \u7B2C ${it + 1} \u8F6E\uFF1A\u5168\u7F51\u91CD\u5E03 ${rerouted2}/${all.length}\uFF08tentative ${this.pfTentative.size}\uFF09`, "info");
    }
    const legal = /* @__PURE__ */ new Set();
    let keptLegal = 0, restoredLegal = 0, promoted = 0, rerouted = 0, demoted = 0;
    for (const name of legalNames) {
      if (this.checkCancelled() || Date.now() > this.planDeadline - 5e3)
        break;
      const net = networks.find((n) => n.name === name);
      if (!net) {
        legal.add(name);
        continue;
      }
      const prims = this.netRendered.get(name) ?? [];
      const vias = this.plannedVias.filter((v) => v.net === name);
      const complete = this.computeMST(net.pads).every(([si, di]) => (this.routedEdges.get(name) ?? /* @__PURE__ */ new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
      const routedSet = new Set(legal);
      const strictObs = this.dynamicObstacles.filter((o) => !o.net || routedSet.has(o.net));
      let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
      if (ok) {
        for (const v of vias) {
          if (this.viaPadClear(v.x, v.y, v.dia / 2, name) && this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name))
            continue;
          let placed = false;
          const primsArr = this.netRendered.get(name) ?? [];
          const incident = primsArr.filter((p) => p.kind === "line" && this.primEndsNear(p, v.x, v.y, 1));
          if (incident.length && incident.every((p) => p.kind === "line")) {
            for (const dist2 of [0.4, 0.8, 1.2, 1.8, 2.4, 3]) {
              for (let k = 0; k < 16 && !placed; k++) {
                const a = k * Math.PI / 8;
                const nx = v.x + Math.cos(a) * dist2, ny = v.y + Math.sin(a) * dist2;
                if (!this.viaPadClear(nx, ny, v.dia / 2, name) || !this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name))
                  continue;
                let swept = false;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
                  const sx = Math.hypot(ox - v.x, oy - v.y) < 1 ? nx : ox;
                  const sy = Math.hypot(ox - v.x, oy - v.y) < 1 ? ny : oy;
                  const tx = Math.hypot(ex - v.x, ey - v.y) < 1 ? nx : ex;
                  const ty = Math.hypot(ex - v.x, ey - v.y) < 1 ? ny : ey;
                  if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) {
                    swept = true;
                    break;
                  }
                }
                if (swept)
                  continue;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1) {
                    p.x1 = nx;
                    p.y1 = ny;
                  } else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1) {
                    p.x2 = nx;
                    p.y2 = ny;
                  }
                }
                v.x = nx;
                v.y = ny;
                placed = true;
              }
              if (placed)
                break;
            }
          }
          if (!placed) {
            ok = false;
            break;
          }
        }
      }
      if (!ok) {
        this.ripupNetInternal(name, true);
        ok = await this.routeNetEdges(net, "full", Math.min(this.planDeadline - 5e3, Date.now() + 5e3));
        if (!ok) {
          const sv = worldSnap.get(name);
          this.ripupNetInternal(name, true);
          if (sv && sv.prims.length) {
            this.netRendered.set(name, [...sv.prims]);
            this.addRenderedToObstacles(mergePrims(sv.prims));
          }
          this.routedEdges.set(name, new Set(sv?.doneEdges ?? []));
          this.plannedVias = this.plannedVias.filter((v) => v.net !== name).concat(sv?.vias ?? []);
          for (const v of sv?.vias ?? []) {
            this.dynamicObstacles.push({
              id: `via${this.obstacleIdCounter++}`,
              kind: "circle",
              x: v.x,
              y: v.y,
              r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
              net: name,
              layer: void 0,
              group: `via:${name}:${v.x},${v.y}`,
              noPrune: true
            });
          }
          restoredLegal++;
        } else {
          rerouted++;
        }
      } else {
        keptLegal++;
      }
      legal.add(name);
      if (!this.routedOrder.includes(name))
        this.routedOrder.push(name);
    }
    for (const name of [...this.pfTentative]) {
      if (this.checkCancelled() || Date.now() > this.planDeadline - 5e3)
        break;
      if (legal.has(name) || this.routedOrder.includes(name))
        continue;
      const net = networks.find((n) => n.name === name);
      if (!net)
        continue;
      const prims = this.netRendered.get(name) ?? [];
      const vias = this.plannedVias.filter((v) => v.net === name);
      const complete = this.computeMST(net.pads).every(([si, di]) => (this.routedEdges.get(name) ?? /* @__PURE__ */ new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
      const routedSet = new Set(legal);
      const strictObs = this.dynamicObstacles.filter((o) => !o.net || routedSet.has(o.net));
      let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
      if (ok) {
        for (const v of vias) {
          if (this.viaPadClear(v.x, v.y, v.dia / 2, name) && this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name))
            continue;
          let placed = false;
          const primsArr = this.netRendered.get(name) ?? [];
          const incident = primsArr.filter((p) => p.kind === "line" && this.primEndsNear(p, v.x, v.y, 1));
          if (incident.length && incident.every((p) => p.kind === "line")) {
            for (const dist2 of [0.4, 0.8, 1.2, 1.8, 2.4, 3]) {
              for (let k = 0; k < 16 && !placed; k++) {
                const a = k * Math.PI / 8;
                const nx = v.x + Math.cos(a) * dist2, ny = v.y + Math.sin(a) * dist2;
                if (!this.viaPadClear(nx, ny, v.dia / 2, name) || !this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name))
                  continue;
                let swept = false;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
                  const sx = Math.hypot(ox - v.x, oy - v.y) < 1 ? nx : ox;
                  const sy = Math.hypot(ox - v.x, oy - v.y) < 1 ? ny : oy;
                  const tx = Math.hypot(ex - v.x, ey - v.y) < 1 ? nx : ex;
                  const ty = Math.hypot(ex - v.x, ey - v.y) < 1 ? ny : ey;
                  if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) {
                    swept = true;
                    break;
                  }
                }
                if (swept)
                  continue;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1) {
                    p.x1 = nx;
                    p.y1 = ny;
                  } else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1) {
                    p.x2 = nx;
                    p.y2 = ny;
                  }
                }
                v.x = nx;
                v.y = ny;
                placed = true;
              }
              if (placed)
                break;
            }
          }
          if (!placed) {
            ok = false;
            break;
          }
        }
      }
      if (ok) {
        if (!this.routedOrder.includes(name))
          this.routedOrder.push(name);
        legal.add(name);
        promoted++;
        continue;
      }
      this.ripupNetInternal(name, true);
      this.pfTentative.delete(name);
      if (await this.routeNetEdges(net, "full", Math.min(this.planDeadline - 5e3, Date.now() + 5e3))) {
        legal.add(name);
        rerouted++;
      } else {
        demoted++;
      }
    }
    this.pfTentative.clear();
    this.log(`PathFinder \u6E05\u5224\uFF1A\u5408\u6CD5\u4FDD\u6301 ${keptLegal}\uFF0C\u6062\u590D\u539F\u72B6 ${restoredLegal}\uFF0C\u8F6C\u6B63 ${promoted}\uFF0C\u91CD\u5E03 ${rerouted}\uFF0C\u62C6\u9664 ${demoted}`, promoted || rerouted ? "success" : "info");
  },
  /**
   * 冲突区限定版 PathFinder（__RB_PF_ZONE__=N 时替代全量版）：
   * 只让「pending 网 + 被它们压到的合法网」进战区（cap N，实测 ~10-14 网），
   * 战区内全网每轮重布（收敛力完整），区外冻结为合法背景。每轮成本
   * 10-14s（对比全量版 40s）—— 4-5 轮装进 80s 窗口，结构性超支的解法。
   * 原合法战区网有快照兜底：清判不达标恢复原状，相位绝不净损失。
   */
  async pfZonePhase(networks, deadline) {
    const iters = Number(globalThis.__RB_PF_ITERS__) || 5;
    const zoneCap = Number(globalThis.__RB_PF_ZONE__) || 14;
    const hist = /* @__PURE__ */ new Map();
    this.gridBudgetMs = Math.max(this.gridBudgetMs, 45e3);
    const pending0 = networks.filter((n) => !this.routedOrder.includes(n.name) && this.allPads.filter((p) => p.net === n.name).length > 1).sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));
    if (!pending0.length)
      return;
    this.pfTentative.clear();
    for (const net of pending0) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      await this.pfTentativeRoute(net, hist, deadline);
    }
    const crossedLegal = [...hist.entries()].filter(([n]) => this.routedOrder.includes(n)).sort((a, b) => b[1] - a[1]).slice(0, Math.max(4, zoneCap - pending0.length)).map(([n]) => n);
    const zone = /* @__PURE__ */ new Set([...pending0.map((n) => n.name), ...crossedLegal]);
    const zoneLegalNames = crossedLegal.filter((n) => this.routedOrder.includes(n));
    const zoneSnap = this.snapshotNets(zoneLegalNames);
    const savedOrder = [...this.routedOrder];
    this.log(`[pf-zone] \u6218\u533A ${zone.size} \u7F51\uFF08pending ${pending0.length} + \u88AB\u538B\u5408\u6CD5 ${crossedLegal.length}\uFF09\uFF1A${[...zone].join(", ")}`, "info");
    for (let it = 0; it < iters; it++) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const order = [...zone].map((n) => networks.find((x) => x.name === n)).filter((x) => !!x).sort((a, b) => {
        const pa = this.routedOrder.includes(a.name) ? 1 : 0;
        const pb = this.routedOrder.includes(b.name) ? 1 : 0;
        return pa - pb || (hist.get(b.name) ?? 0) - (hist.get(a.name) ?? 0) || this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1);
      });
      let moved = 0;
      for (const net of order) {
        if (this.checkCancelled() || Date.now() > deadline)
          break;
        this.ripupNetInternal(net.name, true);
        if (await this.pfTentativeRoute(net, hist, deadline))
          moved++;
      }
      this.log(`PathFinder(zone) \u7B2C ${it + 1} \u8F6E\uFF1A\u6218\u533A\u91CD\u5E03 ${moved}/${zone.size}`, "info");
    }
    const legal = new Set(this.routedOrder.filter((n) => !zone.has(n)));
    let kept = 0, restored = 0, promoted = 0, rerouted = 0, demoted = 0;
    const settleOne = async (name, snapshot) => {
      if (this.checkCancelled() || Date.now() > this.planDeadline - 5e3) {
        legal.add(name);
        return;
      }
      const net = networks.find((n) => n.name === name);
      if (!net) {
        legal.add(name);
        return;
      }
      const prims = this.netRendered.get(name) ?? [];
      const vias = this.plannedVias.filter((v) => v.net === name);
      const complete = this.computeMST(net.pads).every(([si, di]) => (this.routedEdges.get(name) ?? /* @__PURE__ */ new Set()).has(`${net.pads[si].id}->${net.pads[di].id}`));
      const routedSet = new Set(legal);
      const strictObs = this.dynamicObstacles.filter((o) => !o.net || routedSet.has(o.net));
      let ok = complete && prims.length > 0 && this.primsClearOfDynamic(mergePrims(prims), name, strictObs);
      if (ok) {
        for (const v of vias) {
          if (this.viaPadClear(v.x, v.y, v.dia / 2, name) && this.viaObstacleClear(v.x, v.y, strictObs, v.dia / 2, name))
            continue;
          let placed = false;
          const primsArr = this.netRendered.get(name) ?? [];
          const incident = primsArr.filter((p) => p.kind === "line" && this.primEndsNear(p, v.x, v.y, 1));
          if (incident.length && incident.every((p) => p.kind === "line")) {
            for (const dist2 of [0.4, 0.8, 1.2, 1.8, 2.4, 3]) {
              for (let k = 0; k < 16 && !placed; k++) {
                const a = k * Math.PI / 8;
                const nx = v.x + Math.cos(a) * dist2, ny = v.y + Math.sin(a) * dist2;
                if (!this.viaPadClear(nx, ny, v.dia / 2, name) || !this.viaObstacleClear(nx, ny, strictObs, v.dia / 2, name))
                  continue;
                let swept = false;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  const ox = p.x1 ?? 0, oy = p.y1 ?? 0, ex = p.x2 ?? 0, ey = p.y2 ?? 0;
                  const sx = Math.hypot(ox - v.x, oy - v.y) < 1 ? nx : ox;
                  const sy = Math.hypot(ox - v.x, oy - v.y) < 1 ? ny : oy;
                  const tx = Math.hypot(ex - v.x, ey - v.y) < 1 ? nx : ex;
                  const ty = Math.hypot(ex - v.x, ey - v.y) < 1 ? ny : ey;
                  if (!this.lineStillClear(sx, sy, tx, ty, p.layer, name)) {
                    swept = true;
                    break;
                  }
                }
                if (swept)
                  continue;
                for (const p of incident) {
                  if (p.kind !== "line")
                    continue;
                  if (Math.hypot((p.x1 ?? 0) - v.x, (p.y1 ?? 0) - v.y) < 1) {
                    p.x1 = nx;
                    p.y1 = ny;
                  } else if (Math.hypot((p.x2 ?? 0) - v.x, (p.y2 ?? 0) - v.y) < 1) {
                    p.x2 = nx;
                    p.y2 = ny;
                  }
                }
                v.x = nx;
                v.y = ny;
                placed = true;
              }
              if (placed)
                break;
            }
          }
          if (!placed) {
            ok = false;
            break;
          }
        }
      }
      if (!ok) {
        this.ripupNetInternal(name, true);
        ok = await this.routeNetEdges(net, "full", Math.min(this.planDeadline - 5e3, Date.now() + 4e3));
      }
      if (!ok && snapshot) {
        this.ripupNetInternal(name, true);
        const sv = snapshot.get(name);
        if (sv && sv.prims.length) {
          this.netRendered.set(name, [...sv.prims]);
          this.addRenderedToObstacles(mergePrims(sv.prims));
        }
        this.routedEdges.set(name, new Set(sv?.doneEdges ?? []));
        this.plannedVias = this.plannedVias.filter((v) => v.net !== name).concat(sv?.vias ?? []);
        for (const v of sv?.vias ?? []) {
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: name,
            layer: void 0,
            group: `via:${name}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        ok = true;
        restored++;
      }
      if (ok) {
        if (!this.routedOrder.includes(name))
          this.routedOrder.push(name);
        legal.add(name);
        if (snapshot)
          kept++;
        else
          promoted++;
      } else {
        demoted++;
      }
    };
    for (const name of zoneLegalNames)
      await settleOne(name, zoneSnap);
    for (const name of [...this.pfTentative]) {
      if (legal.has(name))
        continue;
      await settleOne(name);
    }
    this.pfTentative.clear();
    this.log(`PathFinder(zone) \u6E05\u5224\uFF1A\u5408\u6CD5\u4FDD\u6301 ${kept}\uFF0C\u6062\u590D ${restored}\uFF0C\u8F6C\u6B63 ${promoted}\uFF0C\u91CD\u5E03 ${rerouted}\uFF0C\u62C6\u9664 ${demoted}`, promoted || rerouted ? "success" : "info");
  },
  /**
   * 集群协商：互为让路对象的一批失败网（ pairwise 协商里 A 布通挤掉 B、
   * B 重来又挤掉 A 的死循环，case9 LCD 排 / case12 DVP 排的实测形态）
   * 整体撕掉，按「缺边少先走」重排，再重布被连带撕掉的已布网。
   * 采纳条件 = 整板布通数严格增加；否则整体回滚 + 历史罚分。
   */
  async negotiateCluster(group, networks, hist, padCount, deadline, ripCache, extraBlockers) {
    const __nd = !!globalThis.__RB_NEG_DEBUG__;
    const blockerHits = /* @__PURE__ */ new Map();
    for (const n of extraBlockers ?? []) {
      if (group.some((g) => g.name === n))
        continue;
      blockerHits.set(n, 2);
    }
    const members = [];
    for (const m of group) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      let rs = ripCache?.get(m.name);
      if (rs === void 0) {
        rs = await this.computeNetRipSet(m, hist, padCount, deadline);
        ripCache?.set(m.name, rs);
      }
      if (rs === null)
        continue;
      members.push(m);
      for (const r of rs) {
        if (group.some((g) => g.name === r))
          continue;
        blockerHits.set(r, (blockerHits.get(r) ?? 0) + 1);
      }
    }
    if (members.length < 2)
      return false;
    const maxBlockers = Number(globalThis.__RB_NEG_MAXRIP__) || 10;
    const blockers = [...blockerHits.entries()].sort((a, b) => b[1] - a[1] || (padCount.get(a[0]) ?? 9) - (padCount.get(b[0]) ?? 9) || (a[0] < b[0] ? -1 : 1)).slice(0, maxBlockers).map(([n]) => n);
    const ordered = [...members].sort((a, b) => this.netPendingEdges(a) - this.netPendingEdges(b) || (a.name < b.name ? -1 : 1));
    const savedOrder = [...this.routedOrder];
    const names = [...members.map((m) => m.name), ...blockers];
    const snap = this.snapshotNets(names);
    const before = this.routedOrder.length;
    for (const n of names)
      this.ripupNet(n);
    const perNet = Number(globalThis.__RB_NEG_NET_MS__) || 5e3;
    const capAt = () => Math.min(deadline, Date.now() + perNet);
    for (const m of ordered) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      await this.routeNetEdges(m, "full", capAt());
    }
    const blockerNets = blockers.map((c) => networks.find((x) => x.name === c)).filter((x) => !!x).sort((a, b) => a.pads.length - b.pads.length);
    for (const bn of blockerNets) {
      if (this.checkCancelled() || Date.now() > deadline)
        break;
      const ok = await this.routeNetEdges(bn, "full", capAt());
      if (!ok && bn.pads.length === 2 && Date.now() < deadline)
        await this.tryViaFallback(bn);
    }
    const after = this.routedOrder.length;
    if (after > before) {
      this.log(`\u62E5\u6324\u534F\u5546(\u96C6\u7FA4)\uFF1A[${members.map((m) => m.name).join(", ")}] \u8BA9\u8DEF [${blockers.join(", ") || "\u65E0"}]\uFF0C\u5E03\u901A ${before} \u2192 ${after}`, "success");
      return true;
    }
    this.restoreNets(snap, savedOrder, networks);
    for (const c of blockers)
      hist.set(c, (hist.get(c) ?? 0) + 1);
    if (__nd)
      this.log(`[neg] \u96C6\u7FA4 [${members.map((m) => m.name).join(", ")}] \u65E0\u51C0\u589E\u76CA\uFF08${before}\u2192${after}\uFF09\uFF0C\u56DE\u6EDA`, "info");
    return false;
  }
};
function installNegotiateMethods(proto) {
  Object.assign(proto, methods7);
}

// src/router/planning-engine-reroute.ts
var methods8 = {
  /**
   * 「借道」重排：挡路网只拆**本网独走路径上的那一段**，本网走过去后把
   * 挡路网的断口在原地重新接上。
   *
   * 整网重排在密板上经常无处可去（长网要整体搬家，搬不动 → 整场回滚，
   * 这是占满局部最小值的典型形态）；而断口重连只是「两个切口之间的局部
   * 布线」，成功率高一个量级。安全约束与其它拆网动作一致：挡路网拆段后
   * 接不回就整体回滚，绝不净损失已布铜皮；重连段过提交互检（含焊盘）。
   */
  async tryBypassReroute(net, blockerName, networks) {
    const __bd = !!globalThis.__RB_BYPASS_DEBUG__;
    const giveup = (why) => {
      if (__bd)
        this.log(`[bypass] ${net.name}\u2190${blockerName} \u653E\u5F03: ${why}`, "info");
      return false;
    };
    if (this.checkCancelled() || Date.now() > this.planDeadline)
      return giveup("\u622A\u6B62");
    const blocker = networks.find((n) => n.name === blockerName);
    if (!blocker || blocker.pads.length > 12)
      return giveup(`\u65E0\u7F51/\u710A\u76D8\u591A ${blocker?.pads.length ?? "?"}`);
    const prims = this.netRendered.get(blockerName) ?? [];
    if (!prims.length)
      return giveup("\u6321\u8DEF\u7F51\u65E0\u94DC\u76AE");
    const solo = await this.soloRoute(net);
    if (!solo || !solo.prims.length)
      return giveup("\u65E0\u72EC\u8D70\u8DEF\u5F84");
    const soloPts = this.primPoints(solo.prims, 5);
    const sep = this.maxW() + this.drc.trackToTrackMil;
    const blocked = prims.filter((p) => {
      if (p.kind === "arc")
        return false;
      const pts = this.primPoints([p], 4);
      for (const pt of pts) {
        for (const sp of soloPts) {
          if (Math.hypot(pt.x - sp.x, pt.y - sp.y) < sep)
            return true;
        }
      }
      return false;
    });
    if (!blocked.length)
      return giveup("\u6321\u8DEF\u7F51\u4E0D\u5728\u72EC\u8D70\u8DEF\u5F84\u4E0A");
    const layers = new Set(blocked.map((p) => p.layer));
    if (layers.size !== 1) {
      if (globalThis.__RB_BYPASS_DEBUG__)
        this.log(`[bypass] ${net.name}\u2190${blockerName} \u8DE8\u5C42\u6BB5 ${layers.size} \u5C42\uFF0C\u653E\u5F03`, "info");
      return false;
    }
    const layer = [...layers][0];
    const savedBlocker = {
      prims: [...prims],
      vias: this.plannedVias.filter((v) => v.net === blockerName),
      doneEdges: new Set(this.routedEdges.get(blockerName) ?? []),
      order: this.routedOrder.includes(blockerName)
    };
    const savedSelf = {
      prims: [...this.netRendered.get(net.name) ?? []],
      vias: this.plannedVias.filter((v) => v.net === net.name),
      doneEdges: new Set(this.routedEdges.get(net.name) ?? [])
    };
    const savedOrder = [...this.routedOrder];
    const blockedSet = new Set(blocked);
    const kept = prims.filter((p) => !blockedSet.has(p));
    this.dynamicObstacles = this.dynamicObstacles.filter((o) => !(o.net === blockerName && o.group?.startsWith("trk:")));
    if (kept.length)
      this.addRenderedToObstacles(mergePrims(kept));
    this.netRendered.set(blockerName, kept);
    const ok = await this.routeNetEdges(net, "full", this.netSoft(this.planDeadline));
    const padKeys = new Set(blocker.pads.map((p) => `${p.x.toFixed(1)},${p.y.toFixed(1)}`));
    const viaKeys = new Set(this.plannedVias.filter((v) => v.net === blockerName).map((v) => `${v.x.toFixed(1)},${v.y.toFixed(1)}`));
    const sharedWithKept = (px, py) => {
      for (const q of kept) {
        if (Math.hypot((q.x1 ?? 0) - px, (q.y1 ?? 0) - py) < 0.6)
          return true;
        if (Math.hypot((q.x2 ?? 0) - px, (q.y2 ?? 0) - py) < 0.6)
          return true;
      }
      return false;
    };
    const freeEnds = [];
    const seenEnd = /* @__PURE__ */ new Set();
    for (const p of blocked) {
      for (const [ex, ey] of [[p.x1 ?? 0, p.y1 ?? 0], [p.x2 ?? 0, p.y2 ?? 0]]) {
        const key = `${ex.toFixed(1)},${ey.toFixed(1)}`;
        if (seenEnd.has(key))
          continue;
        seenEnd.add(key);
        if (sharedWithKept(ex, ey) || padKeys.has(key) || viaKeys.has(key))
          freeEnds.push({ x: ex, y: ey });
      }
    }
    let repaired = false;
    let reconnect = [];
    if (freeEnds.length >= 2 && freeEnds.length % 2 === 0 && freeEnds.length <= 6) {
      const pts = [...freeEnds];
      const pairs = [];
      while (pts.length) {
        const a = pts.shift();
        let bi = 0, bd2 = Infinity;
        for (let i = 0; i < pts.length; i++) {
          const d = Math.hypot(pts[i].x - a.x, pts[i].y - a.y);
          if (d < bd2) {
            bd2 = d;
            bi = i;
          }
        }
        pairs.push([a, pts.splice(bi, 1)[0]]);
      }
      const obs = this.layerObstacles(blockerName, layer, true);
      let allOk = true;
      for (const [A, B] of pairs) {
        const r = await routeConnection(
          { x: A.x, y: A.y },
          { x: B.x, y: B.y },
          obs,
          blockerName,
          [150, 500],
          2500,
          () => this.checkCancelled()
        );
        if (!r.ok || !r.prims.length) {
          allOk = false;
          if (__bd)
            this.log(`[bypass] ${net.name}\u2190${blockerName} \u5207\u53E3(${A.x.toFixed(0)},${A.y.toFixed(0)})\u2192(${B.x.toFixed(0)},${B.y.toFixed(0)}) L${layer} \u91CD\u8FDE\u5931\u8D25`, "info");
          break;
        }
        reconnect.push(...r.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: blockerName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : { kind: "arc", net: blockerName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep }));
      }
      if (allOk && this.primsClearOfDynamic(reconnect, blockerName))
        repaired = true;
      else if (allOk && __bd)
        this.log(`[bypass] ${net.name}\u2190${blockerName} \u91CD\u8FDE\u6BB5\u672A\u8FC7\u4E92\u68C0\uFF08${reconnect.length} \u6BB5\uFF09`, "info");
    } else if (__bd) {
      this.log(`[bypass] ${net.name}\u2190${blockerName} \u5207\u53E3\u6570 ${freeEnds.length}\uFF08blocked=${blocked.length}\uFF09`, "info");
    }
    if (ok && repaired) {
      const merged = this.smoothCorners(mergePrims([...kept, ...reconnect]), blockerName);
      this.netRendered.set(blockerName, merged);
      this.addRenderedToObstacles(merged);
      this.markAllEdgesDone(blocker);
      if (!savedBlocker.order && !this.routedOrder.includes(blockerName))
        this.routedOrder.push(blockerName);
      if (!this.netIsConnected(blockerName, merged, this.plannedVias.filter((v) => v.net === blockerName))) {
        repaired = false;
      }
    }
    if (ok && repaired) {
      this.log(`\u501F\u9053\uFF1A${net.name} \u4ECE ${blockerName} \u7684\u8D70\u5ECA\u901A\u8FC7\uFF0C\u65AD\u53E3\u5DF2\u91CD\u8FDE`, "success");
      this.callbacks.onNetUpdate?.(blockerName, mergePrims(this.netRendered.get(blockerName) ?? []), this.plannedVias.filter((v) => v.net === blockerName), true, this.padProgress(blocker));
      return true;
    }
    this.ripupNetInternal(net.name, true);
    if (savedSelf.prims.length) {
      this.netRendered.set(net.name, [...savedSelf.prims]);
      this.addRenderedToObstacles(mergePrims(savedSelf.prims));
    }
    this.routedEdges.set(net.name, new Set(savedSelf.doneEdges));
    this.plannedVias = this.plannedVias.filter((v) => v.net !== net.name).concat(savedSelf.vias);
    this.ripupNetInternal(blockerName, true);
    if (savedBlocker.prims.length) {
      this.netRendered.set(blockerName, [...savedBlocker.prims]);
      this.addRenderedToObstacles(mergePrims(savedBlocker.prims));
    }
    this.routedEdges.set(blockerName, new Set(savedBlocker.doneEdges));
    this.plannedVias = this.plannedVias.filter((v) => v.net !== blockerName).concat(savedBlocker.vias);
    for (const v of this.plannedVias) {
      if (v.net !== blockerName)
        continue;
      this.dynamicObstacles.push({
        id: `via${this.obstacleIdCounter++}`,
        kind: "circle",
        x: v.x,
        y: v.y,
        r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
        net: v.net,
        layer: void 0,
        group: `via:${v.net}:${v.x},${v.y}`,
        noPrune: true
      });
    }
    this.routedOrder = savedOrder;
    this.callbacks.onNetUpdate?.(blockerName, mergePrims(savedBlocker.prims), savedBlocker.vias, savedBlocker.prims.length > 0, this.padProgress(blocker));
    this.callbacks.onNetUpdate?.(net.name, mergePrims(savedSelf.prims), savedSelf.vias, savedSelf.prims.length > 0, this.padProgress(net));
    return false;
  },
  /**
   * hoist 重排：把沿本网 MST 走廊阻挡的已布网络挪到本网之后。
   *
   * 与「撕毁重布」的区别：后者按端点附近的封口挑对象（局部），hoist 按
   * **整条走廊的遮挡量**挑对象（全局）——拥塞板上失败网常被中段的一两条
   * 长线挡住，端点处却什么都没抓到。
   *
   * 安全约束与其它拆网动作一致：先快照，本网布通且被挪网全部布回才接受，
   * 否则整体回滚，绝不净损失已布网络。被挪网最多 2 个、焊盘数 ≤12
   * （重布代价与焊盘数成正比），全局尝试次数受限。
   */
  async tryHoistReroute(net, networks) {
    if (this.checkCancelled() || Date.now() > this.planDeadline)
      return false;
    const corridor = this.drc.trackToTrackMil + this.maxW() + 20;
    const score = /* @__PURE__ */ new Map();
    for (const [ia, ib] of this.computeMST(net.pads)) {
      const pa = net.pads[ia], pb = net.pads[ib];
      for (const o of this.dynamicObstacles) {
        if (o.soft || !o.net || o.net === net.name)
          continue;
        if (!this.routedOrder.includes(o.net))
          continue;
        if (pointSegDist(o.x, o.y, pa.x, pa.y, pb.x, pb.y) < o.r + corridor) {
          score.set(o.net, (score.get(o.net) ?? 0) + 1);
        }
      }
    }
    if (!score.size)
      return false;
    const picks = [...score.entries()].sort((a, b) => b[1] - a[1]).slice(0, Number(globalThis.__RB_HOIST_PICKS__) || 2).map(([n]) => networks.find((x) => x.name === n)).filter((n) => !!n).filter((n) => n.pads.length <= (Number(globalThis.__RB_HOIST_PADS__) || 12));
    if (!picks.length)
      return false;
    const savedOrder = [...this.routedOrder];
    const saved = /* @__PURE__ */ new Map();
    for (const p of picks) {
      saved.set(p.name, {
        prims: [...this.netRendered.get(p.name) ?? []],
        vias: this.plannedVias.filter((v) => v.net === p.name),
        idx: this.routedOrder.indexOf(p.name),
        doneEdges: new Set(this.routedEdges.get(p.name) ?? [])
      });
    }
    const savedSelf = {
      prims: [...this.netRendered.get(net.name) ?? []],
      vias: this.plannedVias.filter((v) => v.net === net.name),
      doneEdges: new Set(this.routedEdges.get(net.name) ?? [])
    };
    for (const p of picks)
      this.ripupNet(p.name);
    const okNet = await this.routeNetEdges(net);
    let okAll = okNet;
    if (okNet) {
      for (let i = picks.length - 1; i >= 0; i--) {
        if (!await this.routeNetEdges(picks[i])) {
          okAll = false;
          break;
        }
      }
    }
    if (okNet && okAll) {
      this.log(`hoist\uFF1A${net.name} \u63D0\u524D\u4E8E ${picks.map((p) => p.name).join(", ")} \u5E03\u901A`, "success");
      return true;
    }
    this.ripupNetInternal(net.name, true);
    for (const p of picks)
      this.ripupNetInternal(p.name, true);
    if (savedSelf.prims.length) {
      this.netRendered.set(net.name, [...savedSelf.prims]);
      this.addRenderedToObstacles(mergePrims(savedSelf.prims));
    }
    this.routedEdges.set(net.name, new Set(savedSelf.doneEdges));
    this.plannedVias = this.plannedVias.filter((v) => v.net !== net.name).concat(savedSelf.vias);
    for (const p of picks) {
      const sv = saved.get(p.name);
      if (sv.prims.length) {
        this.netRendered.set(p.name, [...sv.prims]);
        this.addRenderedToObstacles(mergePrims(sv.prims));
      }
      this.plannedVias = this.plannedVias.filter((v) => v.net !== p.name).concat(sv.vias);
      this.routedEdges.set(p.name, new Set(sv.doneEdges));
    }
    for (const v of this.plannedVias) {
      if (v.net !== net.name && !picks.some((p) => p.name === v.net))
        continue;
      this.dynamicObstacles.push({
        id: `via${this.obstacleIdCounter++}`,
        kind: "circle",
        x: v.x,
        y: v.y,
        r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
        net: v.net,
        layer: void 0,
        group: `via:${v.net}:${v.x},${v.y}`,
        noPrune: true
      });
    }
    this.routedOrder = savedOrder;
    for (const p of picks) {
      const sv = saved.get(p.name);
      this.callbacks.onNetUpdate?.(p.name, mergePrims(sv.prims), sv.vias, sv.prims.length > 0, this.padProgress(p));
    }
    this.callbacks.onNetUpdate?.(net.name, mergePrims(savedSelf.prims), savedSelf.vias, savedSelf.prims.length > 0, this.padProgress(net));
    return false;
  },
  /** 把一个网络的全部 MST 连接登记为已完成（回滚「原本已完整布通」的走线时用） */
  markAllEdgesDone(net) {
    const done = /* @__PURE__ */ new Set();
    for (const [si, di] of this.computeMST(net.pads)) {
      done.add(`${net.pads[si].id}->${net.pads[di].id}`);
    }
    this.routedEdges.set(net.name, done);
  },
  /** 网络还剩多少条 MST 连接未布通（易网优先排序用） */
  netPendingEdges(net) {
    const edges = this.computeMST(net.pads);
    const done = this.routedEdges.get(net.name);
    if (!done)
      return edges.length;
    let pending = 0;
    for (const [si, di] of edges) {
      if (!done.has(`${net.pads[si].id}->${net.pads[di].id}`))
        pending++;
    }
    return pending;
  },
  /**
   * 单层直连：焊盘中心 → 可视图最短路 → 焊盘中心（同一层，无过孔）。
   *
   * 本网络的焊盘不作为障碍（padObstacles 按网络排除），因此出线段与
   * 路径首段天然共线/相切，整条走线除绕障必需的圆弧外没有任何折角。
   */
  async directEdgeRoute(src, dst, netName, layer, obs, directOnly = false, budgetMs = 3e3) {
    const o = obs ?? this.layerObstacles(netName, layer, true);
    const r = await routeConnection(
      { x: src.x, y: src.y },
      { x: dst.x, y: dst.y },
      o,
      netName,
      [150, 500],
      budgetMs,
      () => this.checkCancelled(),
      directOnly
    );
    if (!r.ok || !r.prims.length)
      return null;
    return r.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : { kind: "arc", net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
  },
  /**
   * 同层退避：焊盘边界出线候选 + 引出段 + 切线圆角（仅中心直连失败时使用）。
   * 密集焊盘排里，邻焊盘的外扩间距圈会吞没本焊盘中心（间距 < 两焊盘半径+
   * 外扩之和），中心起点的任何线段都判侵入 —— 此时从焊盘轮廓边界出线。
   */
  async candidateEdgeRoute(src, dst, netName, layer, obs) {
    const o = obs ?? this.layerObstacles(netName, layer, true);
    const edge = await routePadEdge(
      this.padTerminal(src),
      this.padTerminal(dst),
      o,
      netName,
      {
        expands: [150, 500],
        budgetMs: 3e3,
        filletRadiusMil: Math.min(40, traceWidthForNet(this.drc, netName) * 4),
        marginMil: this.escapeMargin,
        isCancelled: () => this.checkCancelled()
      }
    );
    if (!edge.ok || !edge.prims.length)
      return null;
    return edge.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : { kind: "arc", net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
  },
  /**
   * 并排焊盘（连接器/IC 引脚排，贴片、间距近）的出线预留：
   * 中部焊盘沿排法向先冲出引脚区，再交给可视图最短路。
   * 直连最短路的出线方向是自由的，常贴着排向滑出去，正好把侧边
   * 焊盘唯一的垂直出口封死（实测 FPC/排针/排阻区域）。
   * 冲出长度 ≈ 焊盘包络 + 间距余量，让侧边焊盘随后能平行出线。
   */
  async rowEscapeRoute(pad, other, row, netName, layer, asDst = false) {
    const vx = other.x - pad.x, vy = other.y - pad.y;
    const dist2 = Math.hypot(vx, vy);
    if (dist2 < 1)
      return null;
    const nx = -row.dy, ny = row.dx;
    const perp = Math.abs(vx * nx + vy * ny);
    if (perp < dist2 * 0.3)
      return null;
    const drc = this.drc;
    const L = Math.min(
      row.gap * 1.5,
      (pad.bodyRadius || pad.radius) + drc.trackToPadMil + traceWidthForNet(drc, netName) / 2 + Math.max(10, row.gap * 0.5)
    );
    const term = this.padTerminal(pad);
    const obs = this.layerObstacles(netName, layer, true);
    const side = vx * nx + vy * ny >= 0 ? 1 : -1;
    const filletR = Math.min(24, traceWidthForNet(this.drc, netName) * 3);
    const mapPath = (prims) => prims.map((pr) => pr.kind === "line" ? { kind: "line", net: netName, layer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : { kind: "arc", net: netName, layer, cx: pr.cx, cy: pr.cy, r: pr.r, startAngle: pr.startAngle, sweep: pr.sweep });
    const stubOf = (ex, ey) => asDst ? { kind: "line", net: netName, layer, x1: ex, y1: ey, x2: pad.x, y2: pad.y } : { kind: "line", net: netName, layer, x1: pad.x, y1: pad.y, x2: ex, y2: ey };
    for (const s of [side, -side]) {
      const ex = pad.x + nx * s * L, ey = pad.y + ny * s * L;
      if (!stubFeasible(term, ex, ey, obs, netName))
        continue;
      const r = asDst ? await routeConnection({ x: other.x, y: other.y }, { x: ex, y: ey }, obs, netName, [150, 500], 3e3, () => this.checkCancelled()) : await routeConnection({ x: ex, y: ey }, { x: other.x, y: other.y }, obs, netName, [150, 500], 3e3, () => this.checkCancelled());
      if (!r.ok || !r.prims.length)
        continue;
      const path = mapPath(r.prims);
      const stub = stubOf(ex, ey);
      let prims;
      if (asDst) {
        const last = path[path.length - 1];
        const head = last && last.kind === "line" ? fanoutFillet(
          { x1: last.x1, y1: last.y1, x2: last.x2, y2: last.y2 },
          { x1: stub.x1, y1: stub.y1, x2: stub.x2, y2: stub.y2 },
          filletR
        ) : null;
        prims = head ? [...path.slice(0, -1), ...head.prims.map((q) => ({ ...q, net: netName, layer }))] : [...path, stub];
      } else {
        const head = path.length >= 1 && path[0].kind === "line" ? fanoutFillet(
          { x1: stub.x1, y1: stub.y1, x2: stub.x2, y2: stub.y2 },
          { x1: path[0].x1, y1: path[0].y1, x2: path[0].x2, y2: path[0].y2 },
          filletR
        ) : null;
        prims = head ? [...head.prims.map((q) => ({ ...q, net: netName, layer })), ...path.slice(1)] : [stub, ...path];
      }
      return prims;
    }
    return null;
  },
  /**
   * 失败边诊断（__RB_BLOCKERS__=1 时启用）：本边两端扇出带与全走廊上
   * 分别被哪些已布网络占据（按采样点命中率排序）。用于设计挡路网撕毁
   * 策略——数据先行，不猜。
   */
  logEdgeBlockers(src, dst, netName) {
    const segBlocked = (ax, ay, bx, by) => {
      const len = Math.hypot(bx - ax, by - ay);
      const steps = Math.max(2, Math.ceil(len / 6));
      const perNet = /* @__PURE__ */ new Map();
      for (let s = 0; s <= steps; s++) {
        const px = ax + (bx - ax) * (s / steps), py = ay + (by - ay) * (s / steps);
        for (const o of this.dynamicObstacles) {
          if (o.soft || !o.net || o.net === netName)
            continue;
          const g = o.group ?? "";
          if (!g.startsWith("trk:") && !g.startsWith("via:"))
            continue;
          if (Math.hypot(o.x - px, o.y - py) < o.r)
            perNet.set(o.net, (perNet.get(o.net) ?? 0) + 1);
        }
      }
      return { perNet, steps };
    };
    const fmt = (r) => {
      const total = r.steps + 1;
      return [...r.perNet.entries()].sort((a, b) => b[1] - a[1]).slice(0, 3).map(([n, c]) => `${n}:${Math.round(100 * c / total)}%`).join(",") || "clear";
    };
    const parts = [];
    for (const [tag, pad] of [["src", src], ["dst", dst]]) {
      const row = this.rowInfo.get(pad.id);
      if (!row)
        continue;
      const L = row.gap * 1.5 + 40;
      const nx = -row.dy, ny = row.dx;
      for (const s of [1, -1]) {
        const r = segBlocked(pad.x, pad.y, pad.x + nx * s * L, pad.y + ny * s * L);
        parts.push(`${tag}-fan${s > 0 ? "+" : "-"}@${Math.round(L)}=${fmt(r)}`);
      }
    }
    parts.push(`corridor=${fmt(segBlocked(src.x, src.y, dst.x, dst.y))}`);
    this.log(`[blockers] ${netName} ${src.id}\u2192${dst.id} ${parts.join(" ")}`, "info");
  },
  /** 首段出线方向是否贴着排向滑出（|dot| > 0.5·|dir|）—— 会封死同排侧边焊盘的垂直出口 */
  exitHugsRow(first, pad, row) {
    let dx = 0, dy = 0;
    if (first.kind === "line") {
      dx = (first.x2 ?? 0) - (first.x1 ?? 0);
      dy = (first.y2 ?? 0) - (first.y1 ?? 0);
    } else {
      const a0 = first.startAngle ?? 0;
      const a1 = a0 + (first.sweep ?? 0) * 0.25;
      const cx = first.cx ?? 0, cy = first.cy ?? 0, r = first.r ?? 0;
      dx = cx + r * Math.cos(a1) - (cx + r * Math.cos(a0));
      dy = cy + r * Math.sin(a1) - (cy + r * Math.sin(a0));
    }
    const len = Math.hypot(dx, dy);
    if (len < 1e-6)
      return true;
    return Math.abs(dx * row.dx + dy * row.dy) > len * 0.5;
  }
};
function installRerouteMethods(proto) {
  Object.assign(proto, methods8);
}

// src/router/planning-engine-via.ts
var methods9 = {
  /**
   * 「过孔换层」候选走线（单条连接，兜底）：
   *   顶层引出段 → 过孔 → 底层路径 →（过孔）→ 顶层引出段
   *
   * 只在两个单层（顶层、底层直连）都走不通时才使用 —— 优先单层布线，
   * 能不换层就不换层。顶层被先布的网络占满时，这是最后的通路。
   */
  /** 过孔铜环间距判定（障碍圆半径已含对方半宽+间距，过孔比走线粗要补差值） */
  /**
   * 过孔落点精确净距（与终检 repairViaClearance.badAt 完全同口径）：
   * 走线按 netRendered 真实图元求距、钻孔-钻孔、过孔-过孔。
   * 焊盘由 viaPadClear 负责（精确形状），不含在此。
   *
   * 为什么必须精确：提交链旧口径 viaObstacleClear 用的是采样圆障碍，
   * 圆与圆之间有采样缝 —— 过孔从缝里漏过去（实测 case12 提交时 20~22mil
   * 的过孔-走线对多达十几个），终检按真实几何一查一个准，拆孔断网，
   * 拥挤协商赚到的 71~73 网被拆回 67。提交口径必须 ≥ 终检口径，
   * 违规才会在**求解时**被拒（换个落点），而不是提交后被拆（整网损失）。
   */
  viaExactBad(x, y, netName, viaR, viaHole, skipVia) {
    if (globalThis.__RB_VERIFY_INDEX__ && !this.verifyLinear && !this.verifying.has("viaExactBad")) {
      return this.verified("viaExactBad", () => this.viaExactBad(x, y, netName, viaR, viaHole, skipVia));
    }
    const drc = this.drc;
    const need = viaR + drc.trackToPadMil + this.netW(netName) / 2 + 0.1;
    const fr = this.exactScope && !this.verifyLinear ? this.exactFrameOf() : null;
    if (fr) {
      for (const id of fr.grid.querySorted(x - need, y - need, x + need, y + need)) {
        if (fr.nets[id] === netName)
          continue;
        const d = this.primPointDist(fr.prims[id], x, y);
        if (d < need)
          return `${fr.nets[id]} \u8D70\u7EBF ${d.toFixed(2)}mil`;
      }
    } else
      for (const [nm, prims] of this.netRendered) {
        if (nm === netName)
          continue;
        for (const p of prims) {
          if (p.kind === "line") {
            const minx = Math.min(p.x1, p.x2), maxx = Math.max(p.x1, p.x2);
            const miny = Math.min(p.y1, p.y2), maxy = Math.max(p.y1, p.y2);
            if (x + need < minx || x - need > maxx || y + need < miny || y - need > maxy)
              continue;
          } else {
            const r = (p.r ?? 0) + need;
            if (Math.abs((p.cx ?? 0) - x) > r || Math.abs((p.cy ?? 0) - y) > r) {
              const inner = Math.abs(Math.hypot((p.cx ?? 0) - x, (p.cy ?? 0) - y) - (p.r ?? 0));
              if (inner >= need)
                continue;
            }
          }
          const d = this.primPointDist(p, x, y);
          if (d < need)
            return `${nm} \u8D70\u7EBF ${d.toFixed(2)}mil`;
        }
      }
    const h2h = drc.holeToHoleMil ?? 12;
    const viaHoleR = (viaHole || 12) / 2;
    for (const { pd, holeD } of this.padClearIndex().holePads) {
      if (pd.net === netName)
        continue;
      const d = Math.hypot(pd.x - x, pd.y - y);
      const needHH = holeD / 2 + viaHoleR + h2h + 0.2;
      if (d < needHH)
        return `${pd.net} \u94BB\u5B54 ${d.toFixed(2)}mil`;
    }
    for (const w of this.plannedVias) {
      if (w === skipVia)
        continue;
      const d = Math.hypot(w.x - x, w.y - y);
      const needVV = w.net === netName ? viaHoleR + (w.hole || 12) / 2 + h2h + 0.2 : viaR + w.dia / 2 + Math.max(drc.trackToTrackMil, drc.trackToPadMil) + 0.4;
      if (d < needVV)
        return `${w.net} \u8FC7\u5B54 ${d.toFixed(2)}mil`;
    }
    return null;
  },
  /**
   * viaExactBad 的 netRendered 索引帧。**仅在 exactScope（viaSlotCandidates 网格扫描的纯同步段）内使用**：
   * 该段内只调用纯判定函数，不可能改写 netRendered 及其图元；作用域由 try/finally 严格收口
   * （任何 await / return / throw 之前都已关闭），所以帧不可能陈旧。
   * 额外保险：每次取帧都比对 netRendered 的 条目数 + 每网数组引用与长度，不符即重建。
   */
  exactFrameOf() {
    let f = this.exactFrame;
    if (f && f.size === this.netRendered.size) {
      let ok = true, i = 0;
      for (const arr of this.netRendered.values()) {
        const e = f.fp[i++];
        if (e[0] !== arr || e[1] !== arr.length) {
          ok = false;
          break;
        }
      }
      if (ok)
        return f;
    }
    const prims = [];
    const nets = [];
    const grid = new SpatialGrid(40);
    const fp = [];
    for (const [nm, arr] of this.netRendered) {
      fp.push([arr, arr.length]);
      for (const p of arr) {
        const id = prims.length;
        prims.push(p);
        nets.push(nm);
        if (p.kind === "line") {
          grid.insert(id, Math.min(p.x1, p.x2), Math.min(p.y1, p.y2), Math.max(p.x1, p.x2), Math.max(p.y1, p.y2));
        } else {
          const r = Math.abs(p.r ?? 0), cx = p.cx ?? 0, cy = p.cy ?? 0;
          grid.insert(id, cx - r, cy - r, cx + r, cy + r);
        }
      }
    }
    f = { prims, nets, grid, fp, size: this.netRendered.size };
    this.exactFrame = f;
    return f;
  },
  /**
   * @param idx 可选：obs 的 ObstacleIndex（必须由同一数组建出且数组此后未被改写）。
   *            仅用于缩小候选集；判定是「任一障碍过近」的布尔或，与遍历顺序无关。
   */
  viaObstacleClear(x, y, obs, viaR, netName, idx) {
    if (globalThis.__RB_VERIFY_INDEX__ && idx && !this.verifyLinear && !this.verifying.has("viaObstacleClear")) {
      return this.verified("viaObstacleClear", () => this.viaObstacleClear(x, y, obs, viaR, netName, idx));
    }
    if (!this.viaPadClear(x, y, viaR, netName))
      return false;
    const vs = this.netVia(netName);
    if (this.viaExactBad(x, y, netName, viaR, vs.hole))
      return false;
    const viaExtra = viaR - this.netW(netName) / 2;
    const reach = viaExtra + Math.max(0, this.drc.trackToPadMil - this.drc.trackToTrackMil) + VIA_WALL_EXTRA;
    const q = Math.max(reach, 0);
    const cand = idx && !this.verifyLinear ? idx.near(x - q, y - q, x + q, y + q) : obs;
    for (const o of cand) {
      if (o.soft)
        continue;
      if (o.net === netName)
        continue;
      if (o.group?.startsWith("pad:"))
        continue;
      if (Math.hypot(x - o.x, y - o.y) < o.r + viaExtra + Math.max(0, this.drc.trackToPadMil - this.drc.trackToTrackMil) + VIA_WALL_EXTRA)
        return false;
    }
    return true;
  },
  /**
   * 顶层 SMD 焊盘的过孔落点候选（焊盘外）：
   *  1. 出线射线步进（原模型，每方向只留最近可行点）
   *  2. 射线全军覆没时局部网格回���——密集焊盘排/大工艺焊盘封死外围时，
   *     合法落点只剩相邻焊盘之间的毫米级窄缝，从焊盘中心出发的任何射线
   *     都会先撞进邻盘的净距圈；网格直接在缝隙里找落点，按距焊盘距离排序。
   * 落点均通过：自家铜皮距离、全盘净距（viaPadClear）、引出段可行、
   * 顶层+底层过孔净距。
   */
  async viaSlotCandidates(pad, other, netName, topObs, bottomObs, viaR) {
    const term = this.padTerminal(pad);
    const topIdx = ObstacleIndex.of(topObs), bottomIdx = ObstacleIndex.of(bottomObs);
    const cands = buildExitCandidates(term, other, this.escapeMargin);
    const out = [];
    const lineStub = (x, y) => [{ kind: "line", net: netName, layer: 1, x1: pad.x, y1: pad.y, x2: x, y2: y }];
    const slotSteps = [
      viaR + 4,
      viaR + 16,
      viaR + 32,
      viaR + 52,
      viaR + 78,
      viaR + 112,
      viaR + 152,
      viaR + 200,
      viaR + 256,
      viaR + 320,
      viaR + 400
    ];
    const dbg = !!globalThis.__RB_DEBUG__;
    const rayDiag = [];
    for (const c of cands) {
      const deg = Math.round(Math.atan2(c.dirY, c.dirX) * 180 / Math.PI);
      if (!stubFeasible(term, c.x, c.y, topObs, netName, topIdx)) {
        if (dbg)
          rayDiag.push(`${deg}\xB0:\u51FA\u7EBF\u5373\u6321`);
        continue;
      }
      let placed = false;
      for (const step of slotSteps) {
        let x = c.x + c.dirX * step, y = c.y + c.dirY * step;
        for (let i = 0; i < 16 && this.padCopperDistance(pad, x, y) < viaR + 4; i++) {
          x += c.dirX * 4;
          y += c.dirY * 4;
        }
        if (this.padCopperDistance(pad, x, y) < viaR + 4) {
          if (dbg)
            rayDiag.push(`${deg}\xB0:\u81EA\u5BB6\u94DC\u76AE@${step.toFixed(0)}`);
          continue;
        }
        if (!this.viaPadClear(x, y, viaR, netName)) {
          if (dbg)
            rayDiag.push(`${deg}\xB0:\u710A\u76D8\u51C0\u8DDD@${step.toFixed(0)}`);
          continue;
        }
        if (!stubFeasible(term, x, y, topObs, netName, topIdx)) {
          if (dbg)
            rayDiag.push(`${deg}\xB0:\u5F15\u51FA\u6BB5\u88AB\u6321@${step.toFixed(0)}`);
          continue;
        }
        if (!this.viaObstacleClear(x, y, topObs, viaR, netName, topIdx)) {
          if (dbg)
            rayDiag.push(`${deg}\xB0:\u9876\u5C42\u51C0\u8DDD@${step.toFixed(0)}`);
          continue;
        }
        if (!this.viaObstacleClear(x, y, bottomObs, viaR, netName, bottomIdx)) {
          if (dbg)
            rayDiag.push(`${deg}\xB0:\u5E95\u5C42\u51C0\u8DDD@${step.toFixed(0)}`);
          continue;
        }
        out.push({ x, y, stub: lineStub(x, y) });
        placed = true;
        break;
      }
      if (dbg && !placed && rayDiag[rayDiag.length - 1]?.startsWith(`${deg}\xB0`) === false) {
        rayDiag.push(`${deg}\xB0:\u9636\u68AF\u5C3D@400`);
      }
    }
    if (dbg && out.length === 0 && rayDiag.length) {
      console.warn(`[RRouter] [viaSlot] ${netName} pad(${pad.x.toFixed(0)},${pad.y.toFixed(0)}) \u5C04\u7EBF\u5168\u706D: ${rayDiag.join(" ")}`);
    }
    if (out.length === 0) {
      const R = Math.max(150, (pad.radius + viaR) * 2 + 40);
      const step = 8;
      const x0 = Math.ceil((pad.x - R) / step) * step;
      const y0 = Math.ceil((pad.y - R) / step) * step;
      const cornerTerm = (cx, cy) => ({
        ...term,
        x: cx,
        y: cy,
        outline: [{ x: 0, y: 0, r: 0.5 }]
      });
      const nearBox = (o) => Math.abs(o.x - pad.x) <= R + 120 && Math.abs(o.y - pad.y) <= R + 120;
      const localTop = topObs.filter(nearBox);
      const localBottom = bottomObs.filter(nearBox);
      const localTopIdx = new ObstacleIndex(localTop), localBottomIdx = new ObstacleIndex(localBottom);
      const lFeasible = (cx, cy, gx2, gy2) => stubFeasible(term, cx, cy, localTop, netName, localTopIdx) && stubFeasible(cornerTerm(cx, cy), gx2, gy2, localTop, netName, localTopIdx);
      const grid = [];
      let rej = { own: 0, pads: 0, via: 0 };
      this.exactScope = true;
      this.exactFrame = null;
      try {
        for (let gx = x0; gx <= pad.x + R; gx += step) {
          if (this.checkCancelled() || Date.now() > this.planDeadline)
            return out;
          for (let gy = y0; gy <= pad.y + R; gy += step) {
            const d = Math.hypot(gx - pad.x, gy - pad.y);
            if (d < pad.radius || d > R)
              continue;
            if (this.padCopperDistance(pad, gx, gy) < viaR + 4) {
              rej.own++;
              continue;
            }
            if (!this.viaPadClear(gx, gy, viaR, netName)) {
              rej.pads++;
              continue;
            }
            let slot;
            if (stubFeasible(term, gx, gy, localTop, netName, localTopIdx)) {
              slot = { x: gx, y: gy, d, kind: "line" };
            } else if (lFeasible(gx, pad.y, gx, gy)) {
              slot = { x: gx, y: gy, d, kind: "bend", bend: { x: gx, y: pad.y } };
            } else if (lFeasible(pad.x, gy, gx, gy)) {
              slot = { x: gx, y: gy, d, kind: "bend", bend: { x: pad.x, y: gy } };
            } else {
              slot = { x: gx, y: gy, d, kind: "router" };
            }
            if (!this.viaObstacleClear(gx, gy, localTop, viaR, netName, localTopIdx) || !this.viaObstacleClear(gx, gy, localBottom, viaR, netName, localBottomIdx)) {
              rej.via++;
              continue;
            }
            grid.push(slot);
          }
        }
      } finally {
        this.exactScope = false;
        this.exactFrame = null;
      }
      const rank = (s) => s.kind === "line" ? 0 : s.kind === "bend" ? 1 : 2;
      grid.sort((p, q) => rank(p) - rank(q) || p.d - q.d);
      const good = grid.filter((s) => s.kind !== "router").slice(0, this.viaBreadth >= 12 ? 10 : 6);
      for (const g of good) {
        let stub;
        if (g.kind === "line") {
          stub = lineStub(g.x, g.y);
        } else {
          const s1 = { kind: "line", net: netName, layer: 1, x1: pad.x, y1: pad.y, x2: g.bend.x, y2: g.bend.y };
          const s2 = { kind: "line", net: netName, layer: 1, x1: g.bend.x, y1: g.bend.y, x2: g.x, y2: g.y };
          const f = fanoutFillet(
            { x1: s1.x1, y1: s1.y1, x2: s1.x2, y2: s1.y2 },
            { x1: s2.x1, y1: s2.y1, x2: s2.x2, y2: s2.y2 },
            Math.min(24, traceWidthForNet(this.drc, netName) * 3)
          );
          stub = f ? f.prims.map((q) => ({ ...q, net: netName, layer: 1 })) : [s1, s2];
        }
        out.push({ x: g.x, y: g.y, stub });
      }
      if (good.length === 0) {
        let routerOk = 0;
        for (const g of grid.filter((s) => s.kind === "router").slice(0, 6)) {
          if (this.checkCancelled() || Date.now() > this.planDeadline)
            return out;
          const r = await routePadEdge(
            term,
            cornerTerm(g.x, g.y),
            localTop,
            netName,
            { isCancelled: () => this.checkCancelled() }
          );
          if (!r.ok || r.prims.length === 0)
            continue;
          out.push({
            x: g.x,
            y: g.y,
            stub: r.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: netName, layer: 1, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : {
              kind: "arc",
              net: netName,
              layer: 1,
              cx: pr.cx,
              cy: pr.cy,
              r: pr.r,
              startAngle: pr.startAngle,
              sweep: pr.sweep
            })
          });
          routerOk++;
          if (routerOk >= 3)
            break;
        }
        if (routerOk === 0) {
          console.warn(`[RRouter] [viaSlot] ${netName} pad(${pad.x.toFixed(0)},${pad.y.toFixed(0)}) \u7F51\u683C\u5168\u706D(\u542B\u8DEF\u7531\u5668\u515C\u5E95): own=${rej.own} pads=${rej.pads} via=${rej.via} R=${R.toFixed(0)}`);
        }
      }
    }
    return out;
  },
  async viaEdgeCandidate(src, dst, netName, pending) {
    if (!this.hasBottomLayer)
      return null;
    const drc = this.drc;
    const topLayer = 1, bottomLayer = 2;
    const vs = this.netVia(netName);
    const viaDia = vs.dia;
    const viaHole = vs.hole;
    const viaR = viaDia / 2;
    const allObs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, netName),
      ...this.dynamicObstacles
    ];
    const topObs = allObs.filter((o) => o.layer === void 0 || o.layer === topLayer);
    const bottomObs = allObs.filter((o) => o.layer === void 0 || o.layer === bottomLayer);
    const viaClear = (x, y, obs) => this.viaObstacleClear(x, y, obs, viaR, netName);
    const stubLenOf = (prims2) => prims2.reduce((s, p) => p.kind === "line" ? s + Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0)) : s + Math.abs(p.sweep ?? 0) * (p.r ?? 0), 0);
    const endAnchors = async (pad, other) => {
      if (pad.layer === 12 || pad.layer === bottomLayer) {
        return [{ x: pad.x, y: pad.y, stub: [], via: null, stubLen: 0 }];
      }
      if (pad.layer !== topLayer)
        return [];
      const out = [];
      if (this.allowViaInPad && this.viaPadClear(pad.x, pad.y, viaR, netName) && viaClear(pad.x, pad.y, topObs) && viaClear(pad.x, pad.y, bottomObs)) {
        out.push({
          x: pad.x,
          y: pad.y,
          stub: [],
          via: { x: pad.x, y: pad.y },
          stubLen: 0
        });
      }
      for (const c of await this.viaSlotCandidates(pad, other, netName, topObs, bottomObs, viaR)) {
        out.push({
          x: c.x,
          y: c.y,
          stub: c.stub,
          via: { x: c.x, y: c.y },
          stubLen: stubLenOf(c.stub)
        });
      }
      return out;
    };
    const anchorsA = await endAnchors(src, dst);
    const anchorsB = await endAnchors(dst, src);
    if (globalThis.__RB_GRID_DEBUG__) {
      this.log(`[via-debug] ${netName} ${src.id}(L${src.layer})\u2192${dst.id}(L${dst.layer}) anchorsA=${anchorsA.length} anchorsB=${anchorsB.length}`, "info");
    }
    if (!anchorsA.length || !anchorsB.length) {
      if (globalThis.__RB_TIGHTEN_DIAG__) {
        this.log(`[via-diag] ${netName} ${src.id}(L${src.layer})\u2192${dst.id}(L${dst.layer}) \u951A\u70B9\u4E0D\u8DB3 A=${anchorsA.length} B=${anchorsB.length}`, "info");
      }
      return null;
    }
    const existing = [...this.netRendered.get(netName) ?? [], ...pending ?? []];
    const turnPenalty = (a, b) => {
      let pen = 0;
      const bx = b.x - a.x, by = b.y - a.y;
      const bl = Math.hypot(bx, by);
      const turnAt = (d1, d2x, d2y) => {
        if (!d1 || bl < 1)
          return 0;
        const c = (d1.x * d2x + d1.y * d2y) / bl;
        const deg = Math.acos(Math.max(-1, Math.min(1, c))) * 180 / Math.PI;
        return deg > 45 ? (deg - 45) * 1.5 : 0;
      };
      if (a.via)
        pen += turnAt(stubEndDir(a.stub), bx, by);
      if (b.via) {
        const d = stubEndDir(b.stub);
        pen += turnAt(d ? { x: -d.x, y: -d.y } : null, bx, by);
      }
      pen += wedgePenalty(src, a.stub) + wedgePenalty(dst, b.stub);
      return pen;
    };
    const wedgePenalty = (pad, stub) => {
      if (!stub.length)
        return 0;
      const s = primDepartDir(stub[0], pad.x, pad.y);
      if (!s)
        return 0;
      let pen = 0;
      for (const p of existing) {
        const e = primDepartDir(p, pad.x, pad.y);
        if (!e)
          continue;
        const incl = Math.acos(Math.max(-1, Math.min(1, s.x * e.x + s.y * e.y))) * 180 / Math.PI;
        if (incl < 90)
          pen += (90 - incl) * 2;
      }
      return pen;
    };
    const pairs = [];
    for (const a of anchorsA) {
      for (const b of anchorsB) {
        pairs.push({ a, b, est: a.stubLen + b.stubLen + Math.hypot(a.x - b.x, a.y - b.y) + turnPenalty(a, b) });
      }
    }
    pairs.sort((p, q) => p.est - q.est);
    const bottomFor = async (A, B) => {
      const blockedBy = (o) => !o.soft && o.net !== netName && pointSegDist(o.x, o.y, A.x, A.y, B.x, B.y) < o.r - 0.05;
      const bottomBlocked = ObstacleIndex.of(bottomObs).near(
        Math.min(A.x, B.x) - 1e-6,
        Math.min(A.y, B.y) - 1e-6,
        Math.max(A.x, B.x) + 1e-6,
        Math.max(A.y, B.y) + 1e-6
      ).some(blockedBy);
      if (globalThis.__RB_VERIFY_INDEX__ && bottomBlocked !== bottomObs.some(blockedBy)) {
        throw new Error("[RB_VERIFY_INDEX] bottomFor mismatch");
      }
      if (!bottomBlocked) {
        return [{
          kind: "line",
          net: netName,
          layer: bottomLayer,
          x1: A.x,
          y1: A.y,
          x2: B.x,
          y2: B.y
        }];
      }
      const r = await routeConnection(
        { x: A.x, y: A.y },
        { x: B.x, y: B.y },
        bottomObs,
        netName,
        [150, 500],
        1500,
        () => this.checkCancelled()
      );
      if (!r.ok || r.prims.length === 0)
        return null;
      return r.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: netName, layer: bottomLayer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : {
        kind: "arc",
        net: netName,
        layer: bottomLayer,
        cx: pr.cx,
        cy: pr.cy,
        r: pr.r,
        startAngle: pr.startAngle,
        sweep: pr.sweep
      });
    };
    let pickA = null, pickB = null;
    let bottomPrims = null;
    let tried = 0;
    for (const { a, b } of pairs.slice(0, this.viaBreadth)) {
      if (this.checkCancelled())
        return null;
      tried++;
      const bp = await bottomFor(a, b);
      if (bp) {
        pickA = a;
        pickB = b;
        bottomPrims = bp;
        break;
      }
      if (globalThis.__RB_GRID_DEBUG__) {
        this.log(`[via-debug] ${netName} pair#${tried} A(${a.x.toFixed(0)},${a.y.toFixed(0)}) B(${b.x.toFixed(0)},${b.y.toFixed(0)}) \u5E95\u5C42\u8DEF\u5F84\u5931\u8D25`, "warn");
      }
    }
    if (!pickA || !pickB || !bottomPrims) {
      if (globalThis.__RB_GRID_DEBUG__) {
        this.log(`[via-debug] ${netName} ${src.id}\u2192${dst.id} \u5168\u90E8 ${tried} \u5BF9\u5019\u9009\u5931\u8D25`, "warn");
      }
      if (globalThis.__RB_TIGHTEN_DIAG__) {
        this.log(`[via-diag] ${netName} ${src.id}(L${src.layer})\u2192${dst.id}(L${dst.layer}) ${tried} \u5BF9\u5019\u9009\u5168\u8D25\uFF08\u5E95\u5C42\u8DEF\u5F84\u4E0D\u901A/\u5FAE\u79FB\u5931\u8D25\uFF09`, "info");
      }
      return null;
    }
    const prims = [];
    if (pickA.stub.length)
      prims.push(...pickA.stub);
    prims.push(...bottomPrims);
    if (pickB.stub.length)
      prims.push(...pickB.stub);
    const vias = [];
    if (pickA.via)
      vias.push({ net: netName, x: pickA.via.x, y: pickA.via.y, dia: viaDia, hole: viaHole });
    if (pickB.via)
      vias.push({ net: netName, x: pickB.via.x, y: pickB.via.y, dia: viaDia, hole: viaHole });
    let length = pickA.stubLen + pickB.stubLen;
    for (const p of bottomPrims) {
      length += p.kind === "line" ? Math.hypot((p.x2 ?? 0) - (p.x1 ?? 0), (p.y2 ?? 0) - (p.y1 ?? 0)) : Math.abs(p.sweep ?? 0) * (p.r ?? 0);
    }
    return { prims, vias, length };
  },
  /**
   * 过孔槽位驱逐：失败网的顶层过孔落点若被「单一其它网络的已布铜皮」独占封死
   * （剔除该网全部障碍后槽位即可用），撕毁该网重排 —— 过孔槽位是跨网互斥的
   * 稀缺资源，贪心顺序一旦错位就会把后来者全部封死（62 板 6 网全要过孔、
   * 槽位列完全重叠时，任何固定顺序都收敛在 3/6）。
   *
   * 条件从严（不为 hopeless 几何白拆已布网）：
   *  - 只看完全未布的网络（零图元）；
   *  - 只统计「直线 / L 形引出段可行 + 焊盘过滤通过」的落点，且其过孔净距
   *    违反障碍恰好全部属于单一其它网络（板边圈等无主障碍视为永久阻挡）；
   *  - 每对「失败网 × 被拆网」只试一次（防乒乓），每网最多拆 3 个对象网。
   *
   * 返回 true 表示本网已借此布通（被拆网已就地重布，失败则留待后续兜底）。
   */
  async tryViaSlotEviction(net, networks) {
    if (!this.hasBottomLayer)
      return false;
    if (this.evictionAttempts >= 6)
      return false;
    if (Date.now() > this.planDeadline - 12e4)
      return false;
    const drc = this.drc;
    const vs = this.netVia(net.name);
    const viaDia = vs.dia;
    const viaR = viaDia / 2;
    const viaExtra = viaR - this.netW(net.name) / 2;
    const bonus = Math.max(0, drc.trackToPadMil - drc.trackToTrackMil);
    const topObs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, net.name),
      ...this.dynamicObstacles
    ].filter((o) => o.layer === void 0 || o.layer === 1);
    const bottomObs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, net.name),
      ...this.dynamicObstacles
    ].filter((o) => o.layer === void 0 || o.layer === 2);
    const topSmd = net.pads.filter((p) => p.layer === 1 && p.padType === "smd");
    if (!topSmd.length)
      return false;
    const freedBy = /* @__PURE__ */ new Map();
    for (const pad of topSmd) {
      const other = [...net.pads].filter((p) => p !== pad).sort((a, b) => Math.hypot(a.x - pad.x, a.y - pad.y) - Math.hypot(b.x - pad.x, b.y - pad.y))[0];
      if (!other)
        continue;
      const term = this.padTerminal(pad);
      const cornerTerm = (cx, cy) => ({
        ...term,
        x: cx,
        y: cy,
        outline: [{ x: 0, y: 0, r: 0.5 }]
      });
      const R = Math.max(150, (pad.radius + viaR) * 2 + 40);
      const nearBox = (o) => Math.abs(o.x - pad.x) <= R + 120 && Math.abs(o.y - pad.y) <= R + 120;
      const localTop = topObs.filter(nearBox);
      const localBottom = bottomObs.filter(nearBox);
      const lFeasible = (cx, cy, gx2, gy2) => stubFeasible(term, cx, cy, localTop, net.name) && stubFeasible(cornerTerm(cx, cy), gx2, gy2, localTop, net.name);
      const step = 8;
      for (let gx = Math.ceil((pad.x - R) / step) * step; gx <= pad.x + R; gx += step) {
        if (this.checkCancelled() || Date.now() > this.planDeadline)
          return false;
        for (let gy = Math.ceil((pad.y - R) / step) * step; gy <= pad.y + R; gy += step) {
          const d = Math.hypot(gx - pad.x, gy - pad.y);
          if (d < pad.radius || d > R)
            continue;
          if (this.padCopperDistance(pad, gx, gy) < viaR + 4)
            continue;
          if (!this.viaPadClear(gx, gy, viaR, net.name))
            continue;
          const stubOk = stubFeasible(term, gx, gy, localTop, net.name) || lFeasible(gx, pad.y, gx, gy) || lFeasible(pad.x, gy, gx, gy);
          if (!stubOk)
            continue;
          if (this.viaObstacleClear(gx, gy, localTop, viaR, net.name) && this.viaObstacleClear(gx, gy, localBottom, viaR, net.name))
            continue;
          const violating = /* @__PURE__ */ new Set();
          let permanent = false;
          for (const o of [...topObs, ...bottomObs]) {
            if (o.soft || o.net === net.name)
              continue;
            if (o.group?.startsWith("pad:"))
              continue;
            if (Math.hypot(gx - o.x, gy - o.y) < o.r + viaExtra + bonus + 0.1) {
              if (o.net)
                violating.add(o.net);
              else
                permanent = true;
            }
          }
          if (permanent || violating.size !== 1)
            continue;
          const b = [...violating][0];
          freedBy.set(b, (freedBy.get(b) ?? 0) + 1);
        }
      }
    }
    if (!freedBy.size)
      return false;
    const blockers = [...freedBy.entries()].sort((a, b) => b[1] - a[1]).slice(0, 3);
    for (const [blocker, slots] of blockers) {
      if (!this.routedOrder.includes(blocker))
        continue;
      if (slots < 2)
        continue;
      const blockerNet = networks.find((n) => n.name === blocker);
      if (blockerNet && blockerNet.pads.length > 8)
        continue;
      const key = `${net.name}|${blocker}`;
      if (this.evictionTried.has(key))
        continue;
      this.evictionTried.add(key);
      this.evictionAttempts++;
      this.log(`\u8FC7\u5B54\u69FD\u4F4D\u9A71\u9010\uFF1A${net.name} \u7684\u843D\u70B9\u88AB ${blocker} \u72EC\u5360\u5C01\u6B7B\uFF08\u53EF\u89E3\u9501 ${slots} \u4E2A\uFF09\uFF0C\u62C6\u7F51\u91CD\u6392`, "warn");
      const savedBlocker = {
        prims: [...this.netRendered.get(blocker) ?? []],
        vias: this.plannedVias.filter((v) => v.net === blocker)
      };
      const savedOrderIdx = this.routedOrder.indexOf(blocker);
      this.ripupNet(blocker);
      const ok = await this.routeNetEdges(net);
      const rok = blockerNet ? await this.routeNetEdges(blockerNet) : false;
      if (!rok) {
        this.log(`\u8FC7\u5B54\u69FD\u4F4D\u9A71\u9010\uFF1A\u91CD\u5E03 ${blocker} \u5931\u8D25\uFF0C\u8F6C\u8FC7\u5B54\u515C\u5E95`, "warn");
        if (blockerNet)
          await this.tryViaFallback(blockerNet);
      }
      if (ok) {
        this.log(`\u8FC7\u5B54\u69FD\u4F4D\u9A71\u9010\uFF1A${net.name} \u5E03\u901A`, "success");
        return true;
      }
      if (blockerNet && !this.routedOrder.includes(blocker)) {
        this.ripupNetInternal(blocker, true);
        if (savedBlocker.prims.length) {
          this.netRendered.set(blocker, [...savedBlocker.prims]);
          this.addRenderedToObstacles(mergePrims(savedBlocker.prims));
        }
        this.plannedVias = this.plannedVias.filter((v) => v.net !== blocker).concat(savedBlocker.vias);
        for (const v of savedBlocker.vias) {
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: v.net,
            layer: void 0,
            group: `via:${v.net}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        this.markAllEdgesDone(blockerNet);
        if (savedOrderIdx >= 0) {
          this.routedOrder.splice(Math.min(savedOrderIdx, this.routedOrder.length), 0, blocker);
        }
        this.callbacks.onNetUpdate?.(
          blocker,
          mergePrims(savedBlocker.prims),
          savedBlocker.vias,
          savedBlocker.prims.length > 0,
          this.padProgress(blockerNet)
        );
      }
    }
    return false;
  },
  /**
   * 过孔换层兜底：顶层 SMD 焊盘 → 顶层引出段 → 过孔 → 底层最短路径 → 过孔 → 顶层引出段 → 顶层焊盘。
   * 出线方向取自出线候选集（朝目标方向优先），仅在底层成功、且过孔/顶层引出段满足间距时提交。
   */
  async tryViaFallback(net) {
    if (net.pads.length < 2)
      return false;
    if (!this.hasBottomLayer)
      return false;
    const a = net.pads[0], b = net.pads[net.pads.length - 1];
    const topLayer = 1, bottomLayer = 2;
    const drc = this.drc;
    const vs = this.netVia(net.name);
    const viaDia = vs.dia;
    const viaHole = vs.hole;
    const viaR = viaDia / 2;
    const viaExtra = viaR - traceWidthForNet(drc, net.name) / 2;
    const topObs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, net.name),
      ...this.dynamicObstacles
    ].filter((o) => o.layer === void 0 || o.layer === topLayer);
    const bottomObs = [
      ...this.staticObstacles,
      ...this.padObstacles(this.allPads, net.name),
      ...this.dynamicObstacles
    ].filter((o) => o.layer === void 0 || o.layer === bottomLayer);
    const viaClear = (x, y, obs) => {
      if (this.viaExactBad(x, y, net.name, viaR, viaHole))
        return false;
      for (const o of obs) {
        if (o.soft)
          continue;
        if (o.net === net.name)
          continue;
        if (o.group?.startsWith("pad:"))
          continue;
        if (Math.hypot(x - o.x, y - o.y) < o.r + viaExtra + Math.max(0, drc.trackToPadMil - drc.trackToTrackMil) + 0.1)
          return false;
      }
      return true;
    };
    const setupEnds = async (pad, other) => {
      if (pad.layer === 12 || pad.layer === bottomLayer) {
        return [{ via: null, stub: [], bottom: { x: pad.x, y: pad.y } }];
      }
      if (pad.layer !== topLayer)
        return [];
      const ends = [];
      if (this.allowViaInPad && this.viaPadClear(pad.x, pad.y, viaR, net.name) && viaClear(pad.x, pad.y, topObs) && viaClear(pad.x, pad.y, bottomObs)) {
        ends.push({ via: { x: pad.x, y: pad.y }, stub: [], bottom: { x: pad.x, y: pad.y } });
      }
      const cands = await this.viaSlotCandidates(pad, other, net.name, topObs, bottomObs, viaR);
      for (const c of cands.slice(0, 9)) {
        ends.push({
          via: { x: c.x, y: c.y },
          stub: c.stub,
          bottom: { x: c.x, y: c.y }
        });
      }
      return ends;
    };
    const stubLen = (e) => e.stub.reduce((s, pr) => pr.kind === "line" ? s + Math.hypot((pr.x2 ?? 0) - (pr.x1 ?? 0), (pr.y2 ?? 0) - (pr.y1 ?? 0)) : pr.kind === "arc" ? s + Math.abs((pr.r ?? 0) * (pr.sweep ?? 0)) : s, 0);
    const endAs = await setupEnds(a, b);
    const endBs = await setupEnds(b, a);
    if (!endAs.length || !endBs.length) {
      this.log(`\u8FC7\u5B54\u515C\u5E95 ${net.name}\uFF1A\u9876\u5C42\u51FA\u7EBF\u6216\u8FC7\u5B54\u4F4D\u7F6E\u4E0D\u53EF\u7528`, "info");
      return false;
    }
    const pairs = [];
    for (const ea of endAs) {
      for (const eb of endBs)
        pairs.push([ea, eb]);
    }
    const pairCost = (p) => stubLen(p[0]) + stubLen(p[1]) + Math.hypot(p[0].bottom.x - p[1].bottom.x, p[0].bottom.y - p[1].bottom.y);
    pairs.sort((p, q) => pairCost(p) - pairCost(q));
    let routed = false;
    for (const [endA, endB] of pairs.slice(0, this.viaBreadth >= 12 ? 10 : 4)) {
      if (this.checkCancelled() || Date.now() > this.planDeadline)
        return false;
      const bottomBlocked = bottomObs.some((o) => !o.soft && o.net !== net.name && pointSegDist(o.x, o.y, endA.bottom.x, endA.bottom.y, endB.bottom.x, endB.bottom.y) < o.r - 0.05);
      let bottomPrims;
      if (!bottomBlocked) {
        bottomPrims = [{
          kind: "line",
          net: net.name,
          layer: bottomLayer,
          x1: endA.bottom.x,
          y1: endA.bottom.y,
          x2: endB.bottom.x,
          y2: endB.bottom.y
        }];
      } else {
        const bottomRoute = await routeConnection(
          endA.bottom,
          endB.bottom,
          bottomObs,
          net.name,
          [150, 500],
          3e3,
          () => this.checkCancelled()
        );
        if (!bottomRoute.ok || bottomRoute.prims.length === 0)
          continue;
        bottomPrims = bottomRoute.prims.map((pr) => pr.kind === "line" ? { kind: "line", net: net.name, layer: bottomLayer, x1: pr.x1, y1: pr.y1, x2: pr.x2, y2: pr.y2 } : {
          kind: "arc",
          net: net.name,
          layer: bottomLayer,
          cx: pr.cx,
          cy: pr.cy,
          r: pr.r,
          startAngle: pr.startAngle,
          sweep: pr.sweep
        });
      }
      const rendered = [];
      if (endA.stub.length)
        rendered.push(...endA.stub);
      rendered.push(...bottomPrims);
      if (endB.stub.length)
        rendered.push(...endB.stub);
      const vias = [];
      if (endA.via)
        vias.push({ net: net.name, x: endA.via.x, y: endA.via.y, dia: viaDia, hole: viaHole });
      if (endB.via)
        vias.push({ net: net.name, x: endB.via.x, y: endB.via.y, dia: viaDia, hole: viaHole });
      const mergedRender = mergePrims(rendered);
      if (!this.primsClearOfDynamic(mergedRender, net.name)) {
        this.log(`\u8FC7\u5B54\u515C\u5E95 ${net.name}\uFF1A\u63D0\u4EA4\u4E92\u68C0\u53D1\u73B0\u95F4\u8DDD\u8FDD\u89C4\uFF0C\u6362\u4E0B\u4E00\u7EC4\u5019\u9009`, "warn");
        continue;
      }
      let viaBlocked = false;
      for (const v of vias) {
        if (!this.viaObstacleClear(v.x, v.y, this.dynamicObstacles, viaR, net.name)) {
          viaBlocked = true;
          break;
        }
      }
      if (viaBlocked) {
        this.log(`\u8FC7\u5B54\u515C\u5E95 ${net.name}\uFF1A\u8FC7\u5B54\u843D\u70B9\u4E0E\u65E2\u6709\u94DC\u76AE\u8FC7\u8FD1\uFF0C\u6362\u4E0B\u4E00\u7EC4\u5019\u9009`, "warn");
        continue;
      }
      const rds = this.netRendered.get(net.name) ?? [];
      rds.push(...mergedRender);
      this.netRendered.set(net.name, rds);
      this.plannedVias.push(...vias);
      this.addRenderedToObstacles(mergedRender);
      for (const v of vias) {
        this.dynamicObstacles.push({
          id: `via${this.obstacleIdCounter++}`,
          kind: "circle",
          x: v.x,
          y: v.y,
          r: viaR + Math.max(drc.trackToTrackMil, drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
          net: net.name,
          layer: void 0,
          group: `via:${net.name}:${v.x},${v.y}`,
          noPrune: true
        });
      }
      if (!this.routedOrder.includes(net.name))
        this.routedOrder.push(net.name);
      this.callbacks.onNetUpdate?.(
        net.name,
        mergePrims(rds),
        this.plannedVias.filter((v) => v.net === net.name),
        true,
        { total: net.pads.length, routed: net.pads.length }
      );
      this.log(`\u7F51\u7EDC ${net.name} ${vias.length ? "\u901A\u8FC7\u8FC7\u5B54\u6362\u5C42" : "\u8D70\u5E95\u5C42"}\u5E03\u901A`, "success");
      routed = true;
      break;
    }
    if (!routed) {
      this.log(`\u8FC7\u5B54\u515C\u5E95 ${net.name}\uFF1A\u5E95\u5C42\u5BFB\u8DEF\u5931\u8D25`, "info");
      return false;
    }
    return true;
  }
};
function installViaMethods(proto) {
  Object.assign(proto, methods9);
}

// src/router/planning-engine-post.ts
var methods10 = {
  /** 撕毁网络：只撤销内存记录 */
  ripupNet(netName) {
    this.ripupNetInternal(netName, true);
  },
  ripupNetInternal(netName, notify) {
    if (notify)
      this.callbacks.onRipup?.([netName]);
    this.netRendered.delete(netName);
    this.routedEdges.delete(netName);
    this.plannedVias = this.plannedVias.filter((v) => v.net !== netName);
    this.dynamicObstacles = this.dynamicObstacles.filter((o) => o.net !== netName);
    const ro = this.routedOrder.indexOf(netName);
    if (ro >= 0)
      this.routedOrder.splice(ro, 1);
  },
  // ── 冲突消除 ─────────────────────────────
  /** 网络的直线下界（MST 各边直线距离之和） */
  netLowerBound(net) {
    let lb = 0;
    for (const [i, j] of this.computeMST(net.pads)) {
      lb += Math.hypot(net.pads[i].x - net.pads[j].x, net.pads[i].y - net.pads[j].y);
    }
    return lb;
  },
  /**
   * 「独走最优」：只考虑静态障碍与其它网络焊盘（不考虑其它网络的走线）时的最短路径。
   * 这是每条连接在当前板子上能达到的真正下界 —— 直线被焊盘挡住时，
   * 绕开该焊盘的最小绕行量就在这里给出。
   */
  async soloRoute(net) {
    const prims = [];
    let length = 0;
    for (const [si, di] of this.computeMST(net.pads)) {
      const src = net.pads[si], dst = net.pads[di];
      const layer = getRoutingLayer(src, dst);
      const soloObs = (ly) => this.layerObstacles(net.name, ly, false);
      const attempt = async (ly) => await this.directEdgeRoute(src, dst, net.name, ly, soloObs(ly)) ?? await this.candidateEdgeRoute(src, dst, net.name, ly, soloObs(ly));
      let r = await attempt(layer);
      if (!r && layer === 1 && this.hasBottomLayer && bottomCapable(src) && bottomCapable(dst)) {
        r = await attempt(2);
      }
      if (!r)
        return null;
      for (const p of r) {
        length += p.kind === "line" ? Math.hypot(p.x2 - p.x1, p.y2 - p.y1) : Math.abs(p.sweep) * p.r;
      }
      prims.push(...r);
    }
    return { prims, length };
  },
  /** 图元采样成点列（用于近似距离判定） */
  primPoints(prims, step = 3) {
    const pts = [];
    for (const p of prims) {
      if (p.kind === "line") {
        const d = Math.hypot(p.x2 - p.x1, p.y2 - p.y1);
        const n = Math.max(1, Math.ceil(d / step));
        for (let i = 0; i <= n; i++) {
          const t = i / n;
          pts.push({ x: p.x1 + (p.x2 - p.x1) * t, y: p.y1 + (p.y2 - p.y1) * t });
        }
      } else {
        const n = Math.max(2, Math.ceil(Math.abs(p.sweep) * p.r / step));
        for (let i = 0; i <= n; i++) {
          const a = p.startAngle + p.sweep * i / n;
          pts.push({ x: p.cx + p.r * Math.cos(a), y: p.cy + p.r * Math.sin(a) });
        }
      }
    }
    return pts;
  },
  /** 找出挡在 path 前面的其它网络（走线靠得太近即为阻挡） */
  findBlockers(path, excludeNet, layer) {
    const drc = this.drc;
    const clear = drc.trackToTrackMil + this.maxW();
    const pathPts = this.primPoints(path.map((p) => ({ ...p })));
    const out = [];
    for (const name of this.routedOrder) {
      if (name === excludeNet)
        continue;
      const trks = (this.netRendered.get(name) ?? []).filter((t) => t.layer === layer);
      const vias = this.plannedVias.filter((v) => v.net === name).map((v) => ({ x: v.x, y: v.y }));
      if (!trks.length && !vias.length)
        continue;
      const trkPts = [...this.primPoints(trks), ...vias];
      let hit = false;
      for (const a of pathPts) {
        for (const b of trkPts) {
          if (Math.hypot(a.x - b.x, a.y - b.y) < clear) {
            hit = true;
            break;
          }
        }
        if (hit)
          break;
      }
      if (hit)
        out.push(name);
    }
    return out;
  },
  /**
   * 冲突消除阶段。
   *
   * 单网的最短路一旦被别的网络挡住，最短路就会退化成绕远路；而这条最短通道
   * 往往只能被一条网络占用（窄走廊）。典型场景（离线基准实测）：
   *   $H1_6 需要从 $H1_7 焊盘下方穿过，$H1_5/$H1_4 先走了并占了这条通道；
   *   $H2_4 需要从铺铜左端穿过，$H2_5 先走了并占了这条通道。
   * 逐网独立求解无法解决 —— 必须把「占道的网络」和「需要通道的网络」一起重排。
   *
   * 做法：
   *  1. 找出实际长度明显超过直线下界的网络（可能绕远）
   *  2. 计算它的「独走最优」；若实际并不比独走最优差 ⇒ 绕远是几何必然，跳过
   *  3. 找出挡住独走通道的其它网络
   *  4. 撕掉这一组，按「独走最优长度升序」（最受限的先走）重布
   *  5. 组内总长变短才接受，否则整组回滚
   */
  async resolveContention(networks) {
    const maxIter = Math.max(0, Math.round(this.planOptions.ripupRounds ?? 3)) + 2;
    const soloCache = /* @__PURE__ */ new Map();
    const soloOf = async (name) => {
      if (soloCache.has(name))
        return soloCache.get(name);
      const net = networks.find((n) => n.name === name);
      const v = net ? await this.soloRoute(net) : null;
      soloCache.set(name, v);
      return v;
    };
    const examined = /* @__PURE__ */ new Set();
    for (let iter = 0; iter < maxIter; iter++) {
      if (this.checkCancelled())
        break;
      if (Date.now() > this.optDeadline - 5e3) {
        this.log("\u51B2\u7A81\u6D88\u9664\uFF1A\u65F6\u95F4\u9884\u7B97\u7528\u5C3D\uFF0C\u63D0\u524D\u6536\u5C3E", "warn");
        break;
      }
      let worst = null;
      for (const name of this.routedOrder) {
        if (examined.has(name))
          continue;
        const net = networks.find((n) => n.name === name);
        if (!net)
          continue;
        const len = renderedLength(this.netRendered.get(name) ?? []);
        const lb = this.netLowerBound(net);
        if (lb <= 0 || len < lb * 1.08)
          continue;
        const gap = len / lb;
        if (!worst || gap > worst.gap)
          worst = { name, gap };
      }
      if (!worst)
        break;
      examined.add(worst.name);
      const solo = await soloOf(worst.name);
      if (!solo)
        break;
      const actual = renderedLength(this.netRendered.get(worst.name) ?? []);
      if (actual <= solo.length + Math.max(20, solo.length * 0.05))
        continue;
      const worstNet = networks.find((n) => n.name === worst.name);
      const layer = getRoutingLayer(worstNet.pads[0], worstNet.pads[worstNet.pads.length - 1]);
      const blockers = this.findBlockers(solo.prims, worst.name, layer);
      if (!blockers.length)
        continue;
      const group = [worst.name, ...blockers];
      const soloLens = /* @__PURE__ */ new Map();
      for (const n of group) {
        const s = n === worst.name ? solo : await soloOf(n);
        soloLens.set(n, s ? s.length : Infinity);
      }
      const savedOrder = [...this.routedOrder];
      const saved = /* @__PURE__ */ new Map();
      let savedTotal = 0;
      for (const n of group) {
        const prims = [...this.netRendered.get(n) ?? []];
        saved.set(n, { prims, vias: this.plannedVias.filter((v) => v.net === n) });
        savedTotal += renderedLength(prims);
      }
      for (const n of group)
        this.ripupNetInternal(n, false);
      const prevOptions = this.planOptions;
      this.planOptions = { ...prevOptions, connectivityFirst: false, optimize: false };
      const asc = [...group].sort((a, b) => (soloLens.get(a) ?? 0) - (soloLens.get(b) ?? 0));
      const desc = [...group].sort((a, b) => (soloLens.get(b) ?? 0) - (soloLens.get(a) ?? 0));
      let bestOrder = null;
      let lastOrder = null;
      let newTotal = Infinity;
      let bestViaCount = Infinity;
      for (const ordered of [asc, desc]) {
        lastOrder = ordered;
        for (const n of group)
          this.ripupNetInternal(n, false);
        let good = true;
        for (const n of ordered) {
          const nn = networks.find((x) => x.name === n);
          if (!nn) {
            good = false;
            break;
          }
          let r = await this.routeNetEdges(nn);
          if (!r)
            r = await this.tryViaFallback(nn);
          if (!r) {
            good = false;
            break;
          }
        }
        const t = good ? group.reduce((a, n) => a + renderedLength(this.netRendered.get(n) ?? []), 0) : Infinity;
        const vc = good ? group.reduce((a, n) => a + this.plannedVias.filter((v) => v.net === n).length, 0) : Infinity;
        if (good && (t < newTotal || t === newTotal && vc < bestViaCount)) {
          newTotal = t;
          bestViaCount = vc;
          bestOrder = ordered;
        }
      }
      this.planOptions = prevOptions;
      const rerunOrder = async (ordered) => {
        for (const n of group)
          this.ripupNetInternal(n, false);
        for (const n of ordered) {
          const nn = networks.find((x) => x.name === n);
          if (!nn)
            return false;
          let r = await this.routeNetEdges(nn);
          if (!r)
            r = await this.tryViaFallback(nn);
          if (!r)
            return false;
        }
        return true;
      };
      const newLens = new Map(group.map((n) => [n, renderedLength(this.netRendered.get(n) ?? [])]));
      const savedViaCount = group.reduce((a, n) => a + (saved.get(n)?.vias.length ?? 0), 0);
      if (bestOrder && newTotal < savedTotal - Math.max(8, savedTotal * 0.02) && bestViaCount <= savedViaCount && (bestOrder === lastOrder || await rerunOrder(bestOrder)) && group.every((n) => (this.netRendered.get(n) ?? []).length > 0)) {
        this.log(`\u51B2\u7A81\u6D88\u9664\uFF1A${worst.name} \u7EC4\uFF08${group.join(", ")}\uFF09\u603B\u957F ${savedTotal.toFixed(0)} \u2192 ${newTotal.toFixed(0)} mil`, "success");
        soloCache.clear();
      } else {
        for (const n of group)
          this.ripupNetInternal(n, false);
        for (const n of group) {
          const sv = saved.get(n);
          if (sv.prims.length) {
            this.netRendered.set(n, [...sv.prims]);
            this.addRenderedToObstacles(mergePrims(sv.prims));
          }
          this.plannedVias = this.plannedVias.filter((v) => v.net !== n).concat(sv.vias);
          const nn = networks.find((x) => x.name === n);
          if (nn)
            this.markAllEdgesDone(nn);
        }
        for (const v of this.plannedVias) {
          if (!group.includes(v.net))
            continue;
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: v.net,
            layer: void 0,
            group: `via:${v.net}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        this.routedOrder = savedOrder;
        const detail = group.map((n) => `${n}:\u72EC\u8D70${(soloLens.get(n) ?? 0).toFixed(0)}/\u539F${renderedLength(saved.get(n).prims).toFixed(0)}/\u65B0${(newLens.get(n) ?? 0).toFixed(0)}`).join(" ");
        this.log(`\u51B2\u7A81\u6D88\u9664\uFF1A${worst.name} \u7EC4\u91CD\u6392\u65E0\u6539\u5584\uFF08${newTotal.toFixed(0)} vs ${savedTotal.toFixed(0)} mil\uFF09[${detail}]`, "info");
        for (const n of group) {
          const sv = saved.get(n);
          const nn = networks.find((x) => x.name === n);
          this.callbacks.onNetUpdate?.(
            n,
            mergePrims(sv.prims),
            sv.vias,
            sv.prims.length > 0,
            nn ? this.padProgress(nn) : void 0
          );
        }
        soloCache.clear();
      }
    }
  },
  /**
   * 最终优化：逐个网络拆除后重布（中心到中心最短路）。
   * 只有重布成功且总长不增加才替换；否则恢复首轮走线，
   * 绝不降低连通率、也绝不增加走线长度。
   */
  async optimizeRoutes(networks) {
    const names = [...this.routedOrder];
    const prevOptions = this.planOptions;
    for (let i = 0; i < names.length; i++) {
      if (this.checkCancelled())
        break;
      if (Date.now() > this.optDeadline - 5e3) {
        this.log("\u6700\u7EC8\u4F18\u5316\uFF1A\u65F6\u95F4\u9884\u7B97\u7528\u5C3D\uFF0C\u63D0\u524D\u6536\u5C3E", "warn");
        break;
      }
      const name = names[i];
      if (!this.routedOrder.includes(name))
        continue;
      const net = networks.find((n) => n.name === name);
      if (!net)
        continue;
      this.progress(
        this.routedPct(networks),
        `\u4F18\u5316\u7F51\u7EDC ${i + 1}/${names.length}: ${name}\uFF08\u5DF2\u5E03\u901A ${this.routedOrder.length}/${networks.length}\uFF09`
      );
      const savedPrims = [...this.netRendered.get(name) ?? []];
      const savedVias = this.plannedVias.filter((v) => v.net === name);
      const savedLen = renderedLength(savedPrims);
      const optLb = this.netLowerBound(net);
      if (optLb > 0 && savedLen <= optLb * 1.02 + 8)
        continue;
      this.ripupNetInternal(name, false);
      this.planOptions = { ...prevOptions, connectivityFirst: false, optimize: false };
      const ok = await this.routeNetEdges(net);
      this.planOptions = prevOptions;
      const newLen = ok ? renderedLength(this.netRendered.get(name) ?? []) : Infinity;
      const newViaCount = ok ? this.plannedVias.filter((v) => v.net === name).length : Infinity;
      if (!ok || newLen > savedLen - Math.max(8, savedLen * 0.02) || newViaCount > savedVias.length) {
        this.dynamicObstacles = this.dynamicObstacles.filter((o) => o.net !== name);
        this.netRendered.set(name, savedPrims);
        this.plannedVias = this.plannedVias.filter((v) => v.net !== name).concat(savedVias);
        this.addRenderedToObstacles(mergePrims(savedPrims));
        this.markAllEdgesDone(net);
        for (const v of savedVias) {
          this.dynamicObstacles.push({
            id: `via${this.obstacleIdCounter++}`,
            kind: "circle",
            x: v.x,
            y: v.y,
            r: v.dia / 2 + Math.max(this.drc.trackToTrackMil, this.drc.trackToPadMil) + this.maxW() / 2 + VIA_WALL_EXTRA,
            net: v.net,
            layer: void 0,
            group: `via:${v.net}:${v.x},${v.y}`,
            noPrune: true
          });
        }
        if (!this.routedOrder.includes(name))
          this.routedOrder.push(name);
        this.log(`\u7F51\u7EDC ${name} \u4F18\u5316\u672A\u91C7\u7EB3\uFF08${ok ? newLen.toFixed(0) : "\u5931\u8D25"} vs ${savedLen.toFixed(0)} mil\uFF09\uFF0C\u4FDD\u7559\u539F\u8D70\u7EBF`, "info");
        this.callbacks.onNetUpdate?.(name, mergePrims(savedPrims), savedVias, true, this.padProgress(net));
      }
    }
    this.progress(this.routedPct(networks), `\u4F18\u5316\u5B8C\u6210\uFF1A\u5DF2\u5E03\u901A ${this.routedOrder.length}/${networks.length}`);
  },
  /**
   * J/H 引擎结果的后处理入口（多引擎架构）：外部引擎（内置自动布线等）
   * 的走线读回后，登记障碍并逐网做拉紧（tauten）+ 圆润（smoothCorners）
   * —— 让三个引擎的产物共享同一套形态优化管线。
   *
   * 输入的 prims 直接来自画布读回（pcb_PrimitiveLine/Arc.getAll 按 net
   * 分组），vias 同理。处理在内存完成，调用方负责回写画布。
   */
  async postProcessImportedNets(entries, drc, allPads, baseWorld, onLog, onNet, isCancelled) {
    this.drc = drc;
    this.allPads = allPads;
    this.callbacks = { onLog, isCancelled };
    this.planOptions = { connectivityFirst: true, optimize: false };
    this.rowInfo.clear();
    {
      const byNetPads = /* @__PURE__ */ new Map();
      for (const p of allPads) {
        const arr = byNetPads.get(p.net);
        if (arr)
          arr.push(p);
        else
          byNetPads.set(p.net, [p]);
      }
      this.prioritizeRowInteriorPads(
        [...byNetPads.values()].map((ps) => ({ net: { name: ps[0].net, pads: ps }, tier: 1 }))
      );
    }
    this.netRendered.clear();
    const rawWorld = baseWorld ?? [];
    const world = rawWorld.filter((o) => !!o && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r));
    if (world.length !== rawWorld.length) {
      this.log(`\u9759\u6001\u4E16\u754C\u5254\u9664 ${rawWorld.length - world.length} \u4E2A\u5750\u6807\u975E\u6CD5\u7684\u969C\u788D\uFF08\u753B\u5E03\u51E0\u4F55\u810F\u70B9\uFF09`, "warn");
    }
    this.dynamicObstacles = world;
    this.gridBudgetMs = Number(globalThis.__RB_TIGHTEN_GRID_MS__) || 9e4;
    this.plannedVias = [];
    this.routedEdges.clear();
    this.routedOrder = [];
    const out = [];
    const obsByNet = /* @__PURE__ */ new Map();
    for (const e of entries) {
      this.netRendered.set(e.name, e.prims);
      this.plannedVias.push(...e.vias);
      const mark = this.dynamicObstacles.length;
      if (e.prims.length)
        this.addRenderedToObstacles(mergePrims(e.prims));
      for (const v of e.vias)
        this.dynamicObstacles.push(this.viaObstacleOf(v));
      obsByNet.set(e.name, this.dynamicObstacles.slice(mark));
    }
    const order = [...entries].sort((a, b) => renderedLength(a.prims) - renderedLength(b.prims));
    let adoptedN = 0, tautenN = 0;
    const failHist = /* @__PURE__ */ new Map();
    for (const e of order) {
      if (this.checkCancelled())
        break;
      const before = renderedLength(e.prims);
      let prims = e.prims;
      let vias = e.vias;
      try {
        const own = new Set(obsByNet.get(e.name) ?? []);
        this.dynamicObstacles = this.dynamicObstacles.filter((o) => !own.has(o));
        this.plannedVias = this.plannedVias.filter((v) => v.net !== e.name);
        let adopted = null;
        try {
          adopted = await this.resolveImportedNet(e.name, e.vias);
        } catch {
          adopted = null;
        }
        if (adopted) {
          prims = adopted.prims;
          vias = adopted.vias;
          adoptedN++;
        } else {
          this.tautenNet(e.name);
          prims = this.netRendered.get(e.name) ?? e.prims;
          tautenN++;
          failHist.set(this.resolveFail || "\u5F02\u5E38", (failHist.get(this.resolveFail || "\u5F02\u5E38") ?? 0) + 1);
        }
        const smoothed = this.smoothCorners(mergePrims(prims), e.name);
        if (renderedLength(smoothed) <= renderedLength(prims) + 0.5)
          prims = smoothed;
        if (this.countPadViolations(prims, e.name) > this.countPadViolations(e.prims, e.name)) {
          prims = e.prims;
          vias = e.vias;
        }
      } catch {
      }
      this.netRendered.set(e.name, prims);
      if (prims.length)
        this.addRenderedToObstacles(mergePrims(prims));
      for (const v of vias)
        this.dynamicObstacles.push(this.viaObstacleOf(v));
      this.plannedVias.push(...vias);
      if (onNet)
        await onNet(e.name, prims, vias);
      out.push({ name: e.name, prims, vias, changed: renderedLength(prims) < before - 0.5 });
    }
    this.log(`\u540E\u5904\u7406\uFF1A\u771F\u62C9\u7D27\u91C7\u7EB3 ${adoptedN} \u7F51 / \u9694\u70B9\u62C9\u76F4 ${tautenN} \u7F51\uFF08\u5171 ${order.length}\uFF09`, "info");
    this.log(`\u6BB5\u7EA7\u91CD\u89E3\uFF1A\u5C1D\u8BD5 ${this.runStats.tried} \u6BB5 / \u91C7\u7EB3 ${this.runStats.adopted}\uFF08\u5176\u4E2D\u4FEE\u590D ${this.runStats.repaired}\uFF09/ \u8FD1\u76F4\u7EBF\u8DF3\u8FC7 ${this.runStats.skipped} / \u65E0\u89E3 ${this.runStats.noPath}`, "info");
    if (failHist.size) {
      this.log(`\u91CD\u89E3\u672A\u91C7\u7EB3\uFF1A${[...failHist.entries()].map(([k, n]) => `${k}\xD7${n}`).join("\uFF0C")}`, "info");
    }
    return out;
  }
};
function installPostMethods(proto) {
  Object.assign(proto, methods10);
}

// src/router/planning-engine-tighten.ts
var methods11 = {
  // ── 按段拉紧的公开接口（topological-router 逐段增量处理用） ──
  /** 初始化拉紧世界（全画布静态铜 + 焊盘形状上下文） */
  initTightenWorld(drc, allPads, baseWorld, padShapes) {
    this.drc = drc;
    this.allPads = allPads;
    this.padShapes = padShapes ?? {};
    this.callbacks = {};
    this.planOptions = { connectivityFirst: true, optimize: false };
    this.padObstacleCache.clear();
    this.padViolationGrid.clear();
    this.padExtentCache.clear();
    this.rowInfo.clear();
    const byNetPads = /* @__PURE__ */ new Map();
    for (const p of allPads) {
      const arr = byNetPads.get(p.net);
      if (arr)
        arr.push(p);
      else
        byNetPads.set(p.net, [p]);
    }
    this.prioritizeRowInteriorPads(
      [...byNetPads.values()].map((ps) => ({ net: { name: ps[0].net, pads: ps }, tier: 1 }))
    );
    this.dynamicObstacles = baseWorld.filter((o) => !!o && Number.isFinite(o.x) && Number.isFinite(o.y) && Number.isFinite(o.r));
  },
  /** 把一段铜皮登记进世界，返回其障碍组（撤销用） */
  addRunToWorld(prims) {
    const before = new Set(this.dynamicObstacles);
    this.addRenderedToObstacles(mergePrims(prims));
    const added = this.dynamicObstacles.filter((o) => !before.has(o));
    return [...new Set(added.map((o) => o.group ?? ""))].filter((g) => !!g);
  },
  /** 登记过孔障碍 */
  addViaToWorld(v) {
    this.dynamicObstacles.push(this.viaObstacleOf(v));
  },
  /** 撤销障碍组 */
  removeWorldGroups(groups) {
    if (!groups.length)
      return;
    const set = new Set(groups);
    this.dynamicObstacles = this.dynamicObstacles.filter((o) => !set.has(o.group ?? ""));
  },
  /** 原走线按节点图切「连续导线段」（分支/过孔为边界） */
  splitRunsForTighten(prims, vias) {
    const split = this.splitIntoRuns(prims, vias);
    return split.segments.map((s) => ({ prims: s.prims, a: s.a, b: s.b, layer: s.layer }));
  },
  /** 单段求解：tier-1 焊盘为墙，tier-2 无墙（由调用方做焊盘零违规门） */
  async solveRunSegment(a, b, layer, netName) {
    const obsAt = (ly) => this.dynamicObstacles.filter((o) => !(o.net && o.net === netName) && (o.layer === void 0 || o.layer === ly));
    const run = async (obs) => {
      const r = await routeConnection(a, b, obs, netName, [150, 500], 1200, () => false);
      if (!r.ok || !r.prims.length)
        return null;
      return r.prims.map((p) => ({ ...p, net: netName, layer }));
    };
    const padWalls = this.padObstacles(this.allPads, netName).filter((o) => o.layer === void 0 || o.layer === layer);
    const t1 = await run([...padWalls, ...obsAt(layer)]);
    if (t1)
      return t1;
    return await run(obsAt(layer));
  },
  /**
   * 整网拆线重布（拉紧菜单用）：按 MST 取焊盘对，逐边可视图重解。
   *
   * 逐「连续导线段」拉直只能删段内顶点——只要网里有一个 T 型分支，绕路
   * 就横跨多个 run，单段求解永远够不到（用户实测：两个焊盘的网被布成
   * 大兜圈，拉紧后只在钝角处加了圆弧）。整网按「两两最近焊盘」重布才能
   * 把这个兜圈换成直连。
   *
   * 只处理「整网都在同一层、且所有焊盘都能落在该层」的网；有跨层焊盘
   * 或已有过孔的网由调用方跳过（换层拓扑不在本函数职责内）。
   */
  async rerouteNetMST(netName, layer) {
    const all = this.allPads.filter((p) => p.net === netName);
    if (all.length < 2)
      return null;
    const usable = all.filter((p) => p.layer === 12 || p.padType === "th" || p.layer === layer);
    if (usable.length !== all.length)
      return null;
    const edges = this.computeMST(usable);
    const out = [];
    for (const [i, j] of edges) {
      const seg = await this.solveRunSegment(usable[i], usable[j], layer, netName);
      if (!seg)
        return null;
      const merged = mergePrims(seg);
      const sm = this.smoothCorners(merged, netName);
      out.push(...sm.length ? sm : merged);
    }
    return out.length ? out : null;
  },
  /** 焊盘违规计数（公开包装） */
  padViolations(prims, netName) {
    return this.countPadViolations(prims, netName);
  },
  /** 外网铜皮校验（公开包装） */
  async primsClearOfOthers(prims, netName) {
    const layers = new Set(prims.map((p) => p.layer ?? 1));
    const padObs = this.padObstacles(this.allPads, netName);
    for (const ly of layers) {
      const pr = prims.filter((p) => (p.layer ?? 1) === ly);
      if (!pr.length)
        continue;
      const obs = [
        ...this.dynamicObstacles.filter((o) => !(o.net && o.net === netName) && (o.layer === void 0 || o.layer === ly)),
        ...padObs.filter((o) => o.layer === void 0 || o.layer === ly)
      ];
      if (!await validatePrimsAgainst(pr, obs, netName))
        return false;
    }
    return true;
  },
  /** 拐角圆弧圆润（公开包装） */
  smoothRun(prims, netName) {
    return this.smoothCorners(mergePrims(prims), netName);
  },
  /**
   * 段内橡皮筋拉紧（string-pulling）：同层连续直线链上，若「隔点直连」不侵入
   * 任何障碍，就删掉中间顶点——45° 楼梯、兜底小折弯被拉成最紧折线。只删顶点、
   * 不动端点与受保护顶点（焊盘/过孔/分支点），逐段净距复核，不产生 DRC 违规。
   * 这是「两两导线段之间求最短距离」的几何实现；与 tautenNet 同构，只是
   * 作用在任意一段 prims 上并返回结果（拉紧菜单逐段调用）。
   */
  tautenRun(prims, netName) {
    if (prims.length < 3)
      return prims;
    const obsCache = /* @__PURE__ */ new Map();
    const obsFor = (layer) => {
      let o = obsCache.get(layer);
      if (!o) {
        o = this.layerObstacles(netName, layer, true);
        obsCache.set(layer, o);
      }
      return o;
    };
    const segClear = (x1, y1, x2, y2, layer) => {
      const minx = Math.min(x1, x2), maxx = Math.max(x1, x2);
      const miny = Math.min(y1, y2), maxy = Math.max(y1, y2);
      for (const o of obsFor(layer)) {
        if (o.soft)
          continue;
        if (o.net && o.net === netName)
          continue;
        if (o.layer !== void 0 && o.layer !== layer)
          continue;
        const rr = o.r + 0.2;
        if (o.x + rr < minx || o.x - rr > maxx || o.y + rr < miny || o.y - rr > maxy)
          continue;
        if (o.kind === "circle") {
          if (pointSegDist(o.x, o.y, x1, y1, x2, y2) < rr)
            return false;
        } else {
          const ox1 = o.x1 ?? o.x, oy1 = o.y1 ?? o.y;
          const ox2 = o.x2 ?? ox1, oy2 = o.y2 ?? oy1;
          const steps = Math.min(64, Math.max(1, Math.ceil(Math.hypot(ox2 - ox1, oy2 - oy1) / Math.max(0.9 * o.r, 0.5))));
          for (let s = 0; s <= steps; s++) {
            const t = s / steps;
            if (pointSegDist(ox1 + (ox2 - ox1) * t, oy1 + (oy2 - oy1) * t, x1, y1, x2, y2) < rr)
              return false;
          }
        }
      }
      return true;
    };
    const merged = mergePrims(prims);
    const prot = /* @__PURE__ */ new Set();
    const kOf = (x, y) => `${Math.round(x * 2)}|${Math.round(y * 2)}`;
    for (const v of this.plannedVias)
      if (v.net === netName)
        prot.add(kOf(v.x, v.y));
    for (const pd of this.allPads)
      if (pd.net === netName)
        prot.add(kOf(pd.x, pd.y));
    const endCount = /* @__PURE__ */ new Map();
    for (const p of merged) {
      if (p.kind !== "line")
        continue;
      const a = kOf(p.x1, p.y1), b = kOf(p.x2, p.y2);
      endCount.set(a, (endCount.get(a) ?? 0) + 1);
      endCount.set(b, (endCount.get(b) ?? 0) + 1);
    }
    for (const [k, c] of endCount)
      if (c >= 3)
        prot.add(k);
    const out = [];
    let i = 0;
    let changed = false;
    while (i < merged.length) {
      const cur = merged[i];
      if (cur.kind !== "line") {
        out.push(cur);
        i++;
        continue;
      }
      const chain = [cur];
      let j = i + 1;
      while (j < merged.length) {
        const nxt = merged[j];
        if (nxt.kind !== "line" || nxt.layer !== cur.layer)
          break;
        const tail = chain[chain.length - 1];
        if (Math.hypot((tail.x2 ?? 0) - (nxt.x1 ?? 0), (tail.y2 ?? 0) - (nxt.y1 ?? 0)) > 0.6)
          break;
        chain.push(nxt);
        j++;
      }
      if (chain.length >= 2) {
        const pts = [{ x: chain[0].x1, y: chain[0].y1 }];
        for (const c of chain)
          pts.push({ x: c.x2, y: c.y2 });
        for (let pass = 0; pass < 4; pass++) {
          let removed = false;
          for (let k = 1; k < pts.length - 1; k++) {
            if (prot.has(kOf(pts[k].x, pts[k].y)))
              continue;
            if (segClear(pts[k - 1].x, pts[k - 1].y, pts[k + 1].x, pts[k + 1].y, cur.layer)) {
              pts.splice(k, 1);
              removed = true;
              changed = true;
              k--;
            }
          }
          if (!removed)
            break;
        }
        const dedup = [pts[0]];
        for (const q of pts) {
          const l = dedup[dedup.length - 1];
          if (Math.hypot(q.x - l.x, q.y - l.y) > 0.05)
            dedup.push(q);
        }
        for (let k = 1; k < dedup.length; k++) {
          out.push({ kind: "line", net: netName, layer: cur.layer, x1: dedup[k - 1].x, y1: dedup[k - 1].y, x2: dedup[k].x, y2: dedup[k].y });
        }
      } else {
        out.push(cur);
      }
      i = j;
    }
    if (!changed)
      return prims;
    if (renderedLength(out) >= renderedLength(merged) - 0.5)
      return prims;
    return out;
  },
  /**
   * 带过孔网的真拉紧（逐段重解）：原走线链按过孔断点切成同层段，
   * 过孔位置保持不动（不找新槽位——EDA 的过孔本就合法，且槽位搜索
   * 在密排区必然失败），逐段在「其它网铜皮 + 本网其它段」世界里重解，
   * 更短且复验通过才采纳，任一段失败保留原段——不整网回退。
   * 返回 null = 链断裂/分支（调用方落到 MST 全网重解路径）。
   */
  async solveViaRuns(name, orig, origVias) {
    const split = this.splitIntoRuns(orig, origVias);
    if (!split)
      return null;
    const { segments, leftover } = split;
    if (!segments.length)
      return null;
    const obsAt = (ly) => this.dynamicObstacles.filter((o) => !(o.net && o.net === name) && (o.layer === void 0 || o.layer === ly));
    const padWalls = this.padObstacles(this.allPads, name);
    const obsWithPads = (ly) => [
      ...padWalls,
      ...this.dynamicObstacles
    ].filter((o) => !(o.net && o.net === name) && (o.layer === void 0 || o.layer === ly));
    const solveSegment = async (a, b, ly) => {
      const run = async (obs) => {
        const r = await routeConnection(
          a,
          b,
          obs,
          name,
          [150, 500],
          3e3,
          () => this.checkCancelled()
        );
        if (!r.ok || !r.prims.length)
          return null;
        return r.prims.map((p) => ({ ...p, net: name, layer: ly }));
      };
      const t1 = await run(obsWithPads(ly));
      if (t1)
        return t1;
      return await run(obsAt(ly));
    };
    const temp = [];
    const addTemp = (prims) => {
      const before = new Set(this.dynamicObstacles);
      this.addRenderedToObstacles(prims);
      const added = this.dynamicObstacles.filter((o) => !before.has(o));
      temp.push(...added);
      return [...new Set(added.map((o) => o.group ?? ""))].filter((g) => !!g);
    };
    const removeGroups = (groups) => {
      const set = new Set(groups);
      this.dynamicObstacles = this.dynamicObstacles.filter((o) => !set.has(o.group ?? ""));
    };
    try {
      if (leftover.length)
        addTemp(leftover);
      for (const seg of segments)
        seg.groups = addTemp(seg.prims);
      const t0 = Date.now();
      for (const seg of segments) {
        if (this.checkCancelled())
          break;
        const straight = Math.hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
        const oldLen = renderedLength(seg.prims);
        if (oldLen - straight < 25 || Date.now() - t0 > 1e4) {
          this.runStats.skipped++;
          continue;
        }
        this.runStats.tried++;
        const origSegPrims = seg.prims;
        removeGroups(seg.groups);
        const cand = await solveSegment(seg.a, seg.b, seg.layer);
        const __diag = !!globalThis.__RB_TIGHTEN_DIAG__;
        const candPad = cand ? this.countPadViolations(cand, name) : 0;
        const origPad = this.countPadViolations(origSegPrims, name);
        const okShorter = !!cand && renderedLength(cand) < oldLen - 0.5 && candPad === 0;
        const okRepair = !!cand && candPad === 0 && origPad > 0;
        if (cand && (okShorter || okRepair) && await validatePrimsAgainst(cand, obsAt(seg.layer), name)) {
          seg.prims = cand;
          this.runStats.adopted++;
          if (okRepair)
            this.runStats.repaired = (this.runStats.repaired ?? 0) + 1;
        } else {
          this.runStats.noPath++;
          if (__diag) {
            this.log(`[\u6BB5\u8BCA\u65AD] ${name} (${seg.a.x.toFixed(0)},${seg.a.y.toFixed(0)})\u2192(${seg.b.x.toFixed(0)},${seg.b.y.toFixed(0)}) L${seg.layer} \u539F\u957F${oldLen.toFixed(0)} \u76F4\u8DDD${straight.toFixed(0)} \u65B0\u957F${cand ? renderedLength(cand).toFixed(0) : "\u65E0\u8DEF"}${cand && !okShorter && !okRepair ? `(\u4E0D\u91C7\u7EB3 \u710A\u76D8${candPad}/\u539F${origPad})` : ""}`, "info");
          }
        }
        seg.groups = addTemp(seg.prims);
      }
      return {
        prims: [...segments.flatMap((s) => s.prims), ...leftover],
        vias: origVias.map((v) => ({ ...v }))
      };
    } finally {
      const tset = new Set(temp);
      this.dynamicObstacles = this.dynamicObstacles.filter((o) => !tset.has(o));
    }
  },
  /**
   * 原走线按「节点图」切同层段：节点 = 图元端点聚类（0.8mil）；度≠2 的
   * 节点与过孔位置为段边界。段 = 两个边界节点之间的图元链。EDA 产物
   * 常有分支（T 型接续）——分支臂各自成段，独立重解；环（全度 2）进
   * leftover 原样保留。过孔处强制切段（过孔位置保持不动）。
   */
  splitIntoRuns(prims, vias) {
    const startOf = (p) => p.kind === "line" ? { x: p.x1 ?? 0, y: p.y1 ?? 0 } : { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos(p.startAngle ?? 0), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin(p.startAngle ?? 0) };
    const endOf = (p) => p.kind === "line" ? { x: p.x2 ?? 0, y: p.y2 ?? 0 } : { x: (p.cx ?? 0) + (p.r ?? 0) * Math.cos((p.startAngle ?? 0) + (p.sweep ?? 0)), y: (p.cy ?? 0) + (p.r ?? 0) * Math.sin((p.startAngle ?? 0) + (p.sweep ?? 0)) };
    const eps = [];
    const findNode = (p) => {
      for (let i = 0; i < eps.length; i++) {
        if (Math.hypot(eps[i].x - p.x, eps[i].y - p.y) < 0.8)
          return i;
      }
      eps.push({ x: p.x, y: p.y });
      return eps.length - 1;
    };
    const ends = prims.map((p) => [findNode(startOf(p)), findNode(endOf(p))]);
    const exactCount = (q) => {
      let n = 0;
      for (const p of prims) {
        if (Math.hypot(startOf(p).x - q.x, startOf(p).y - q.y) < 0.01)
          n++;
        if (Math.hypot(endOf(p).x - q.x, endOf(p).y - q.y) < 0.01)
          n++;
      }
      return n;
    };
    const bestCount = eps.map((q) => exactCount(q));
    prims.forEach((p, i) => {
      for (const [k, q] of [[ends[i][0], startOf(p)], [ends[i][1], endOf(p)]]) {
        const c = exactCount(q);
        if (c > bestCount[k]) {
          bestCount[k] = c;
          eps[k] = { x: q.x, y: q.y };
        }
      }
    });
    const net = prims[0]?.net;
    const anchors = [
      ...this.allPads.filter((pd) => pd.net === net).map((pd) => ({ x: pd.x, y: pd.y })),
      ...vias.map((v) => ({ x: v.x, y: v.y }))
    ];
    eps.forEach((q, k) => {
      for (const c of anchors) {
        if (Math.hypot(c.x - q.x, c.y - q.y) >= 0.8)
          continue;
        const hit = prims.some((p, i) => ends[i][0] === k && Math.hypot(startOf(p).x - c.x, startOf(p).y - c.y) < 0.01 || ends[i][1] === k && Math.hypot(endOf(p).x - c.x, endOf(p).y - c.y) < 0.01);
        if (hit) {
          eps[k] = { x: c.x, y: c.y };
          break;
        }
      }
    });
    const micro = /* @__PURE__ */ new Set();
    ends.forEach(([a, b], i) => {
      if (a === b && renderedLength([prims[i]]) < 2)
        micro.add(i);
    });
    const sharedBy = (q) => {
      let n = 0;
      prims.forEach((p, j) => {
        if (micro.has(j))
          return;
        if (Math.hypot(startOf(p).x - q.x, startOf(p).y - q.y) < 0.05)
          n++;
        if (Math.hypot(endOf(p).x - q.x, endOf(p).y - q.y) < 0.05)
          n++;
      });
      return n;
    };
    const deg = /* @__PURE__ */ new Map();
    ends.forEach(([a, b], i) => {
      if (micro.has(i))
        return;
      deg.set(a, (deg.get(a) ?? 0) + 1);
      deg.set(b, (deg.get(b) ?? 0) + 1);
    });
    const viaNodes = /* @__PURE__ */ new Set();
    for (const v of vias) {
      let best = -1, bd = 2;
      for (let i = 0; i < eps.length; i++) {
        const d = Math.hypot(eps[i].x - v.x, eps[i].y - v.y);
        if (d < bd) {
          bd = d;
          best = i;
        }
      }
      if (best >= 0)
        viaNodes.add(best);
    }
    const isBoundary = (n) => (deg.get(n) ?? 0) !== 2 || viaNodes.has(n);
    const usedPrim = /* @__PURE__ */ new Set();
    const walkOut = (i, node) => {
      const seq = [];
      let cur = node;
      let guard = prims.length + 4;
      let curPt = ends[i][0] === node ? startOf(prims[i]) : endOf(prims[i]);
      const absorb = (n) => {
        for (let again = true; again; ) {
          again = false;
          if (sharedBy(curPt) > 1)
            return;
          for (const j of micro) {
            if (usedPrim.has(j) || ends[j][0] !== n)
              continue;
            const s0 = startOf(prims[j]), e0 = endOf(prims[j]);
            if (Math.hypot(s0.x - curPt.x, s0.y - curPt.y) < 0.05)
              curPt = e0;
            else if (Math.hypot(e0.x - curPt.x, e0.y - curPt.y) < 0.05)
              curPt = s0;
            else
              continue;
            usedPrim.add(j);
            seq.push(prims[j]);
            again = true;
            break;
          }
        }
      };
      absorb(cur);
      while (!isBoundary(cur) && guard-- > 0) {
        let found = -1, next = -1;
        for (let j = 0; j < prims.length; j++) {
          if (usedPrim.has(j) || micro.has(j))
            continue;
          const [ja, jb] = ends[j];
          if (ja === cur) {
            found = j;
            next = jb;
            break;
          }
          if (jb === cur) {
            found = j;
            next = ja;
            break;
          }
        }
        if (found < 0)
          break;
        usedPrim.add(found);
        seq.push(prims[found]);
        curPt = ends[found][0] === cur ? endOf(prims[found]) : startOf(prims[found]);
        cur = next;
        absorb(cur);
      }
      return { prims: seq, end: cur };
    };
    const segments = [];
    const leftover = [];
    const visitOrder = [...prims.keys()].filter((i) => !micro.has(i)).concat([...micro]);
    for (const i of visitOrder) {
      if (usedPrim.has(i))
        continue;
      usedPrim.add(i);
      const [pa, pb] = ends[i];
      const left = walkOut(i, pa);
      const right = walkOut(i, pb);
      const seq = [...left.prims, prims[i], ...right.prims];
      if (left.end === right.end) {
        const ln = eps[left.end];
        const loopLayer = seq[0].layer ?? 1;
        segments.push({ prims: orderRunChain(seq, ln.x, ln.y), a: { x: ln.x, y: ln.y }, b: { x: ln.x, y: ln.y }, layer: loopLayer });
        continue;
      }
      const na = eps[left.end], nb = eps[right.end];
      const layer = seq[0].layer;
      const ordered = orderRunChain(seq, na.x, na.y);
      if (ordered.some((q) => q.layer !== ordered[0].layer)) {
        let curLayer = ordered[0].layer ?? 1;
        let grp = [];
        const flush = () => {
          if (!grp.length)
            return;
          const s = grp[0], e0 = grp[grp.length - 1];
          const sPt = s.kind === "line" ? { x: s.x1, y: s.y1 } : { x: s.cx + s.r * Math.cos(s.startAngle), y: s.cy + s.r * Math.sin(s.startAngle) };
          const ePt = e0.kind === "line" ? { x: e0.x2, y: e0.y2 } : { x: e0.cx + e0.r * Math.cos(e0.startAngle + e0.sweep), y: e0.cy + e0.r * Math.sin(e0.startAngle + e0.sweep) };
          segments.push({ prims: grp, a: sPt, b: ePt, layer: curLayer });
          grp = [];
        };
        for (const q of ordered) {
          if ((q.layer ?? 1) !== curLayer) {
            flush();
            curLayer = q.layer ?? 1;
          }
          grp.push(q);
        }
        flush();
        continue;
      }
      segments.push({
        prims: ordered,
        a: { x: na.x, y: na.y },
        b: { x: nb.x, y: nb.y },
        layer: layer ?? 1
      });
    }
    return { segments, leftover };
  },
  /**
   * 图元采样点对异网焊盘（含钻孔）的净距违规计数（1.5mil 采样——4mil
   * 会漏掉细条重叠，实测 +5V 重写后 EDA 报 7 处 d=0 而计数通过）。
   * 「不恶化」口径的精确度前提；tier-2 采纳要求新路径计数为 0。
   */
  countPadViolations(prims, netName) {
    if (!prims.length)
      return 0;
    const pads = this.allPads.filter((pd) => pd.net !== netName);
    if (!pads.length)
      return 0;
    const geo = getGeoWasm();
    if (!geo)
      return 1;
    const primsIn = prims.map((p) => geoPrimInput(p, p.layer ?? 1));
    const padsIn = pads.map((pd) => {
      const sf = geoPadShapeFields(this.padDistInfo(pd).shape);
      const through = pd.layer === 12 || pd.padType === "th";
      const layerMask = through ? 3 : pd.layer === 1 ? 1 : pd.layer === 2 ? 2 : 0;
      return geoPadInput(pd, sf, Math.max(pd.holeDiameter ?? 0, 0), layerMask);
    });
    const bad = geo.padViolations(primsIn, padsIn, this.netW(netName) / 2, this.drc.trackToPadMil);
    return bad === null ? 1 : bad;
  },
  async resolveImportedNet(name, origVias) {
    this.resolveFail = "";
    const fail = (why) => {
      this.resolveFail = why;
      return null;
    };
    const orig0 = this.netRendered.get(name);
    if (orig0 && orig0.length && origVias.length) {
      const runs = await this.solveViaRuns(name, orig0, origVias);
      if (runs) {
        if (renderedLength(runs.prims) < renderedLength(orig0) - 0.5)
          return runs;
      }
    }
    const allP = this.allPads.filter((p) => p.net === name);
    const pads = [];
    for (const p of allP) {
      if (!pads.some((q) => Math.abs(q.x - p.x) < 0.5 && Math.abs(q.y - p.y) < 0.5))
        pads.push(p);
    }
    if (pads.length < 2)
      return fail("\u5355\u710A\u76D8");
    const edges = this.computeMST(pads);
    const obsAt = (ly) => this.dynamicObstacles.filter((o) => !(o.net && o.net === name) && (o.layer === void 0 || o.layer === ly));
    const routeEdgeAt = async (a, b, ly) => {
      const obs = obsAt(ly);
      const obsPad = [...this.padObstacles(this.allPads, name).filter((o) => o.layer === void 0 || o.layer === ly), ...obs];
      const run = async (o) => {
        const r = await routeConnection(
          { x: a.x, y: a.y },
          { x: b.x, y: b.y },
          o,
          name,
          [150, 500],
          3e3,
          () => this.checkCancelled()
        );
        if (r.ok && r.prims.length) {
          return r.prims.map((p) => ({ ...p, net: name, layer: ly }));
        }
        return null;
      };
      const t1 = await run(obsPad);
      if (t1)
        return t1;
      let prims = await run(obs);
      if (!prims)
        prims = await this.candidateEdgeRoute(a, b, name, ly, obs);
      const srcRow = this.rowInfo.get(a.id);
      if (!prims && srcRow && srcRow.depth > 0.4) {
        prims = await this.rowEscapeRoute(a, b, srcRow, name, ly);
      }
      const dstRow = this.rowInfo.get(b.id);
      if (!prims && dstRow && dstRow.depth > 0.4) {
        prims = await this.rowEscapeRoute(b, a, dstRow, name, ly, true);
      }
      return prims;
    };
    const solveEdge = async (a, b) => {
      const layer = getRoutingLayer(a, b);
      const __diag = !!globalThis.__RB_TIGHTEN_DIAG__;
      const stages = [];
      const crossLayer = bottomCapable(a) !== bottomCapable(b) && layer === 1 && a.layer !== 12 && b.layer !== 12;
      let prims = null;
      let vias = [];
      if (!crossLayer) {
        prims = await routeEdgeAt(a, b, layer);
        stages.push(`vis${layer}:${prims ? "OK" : "x"}`);
        if (!prims && layer === 1 && this.hasBottomLayer && bottomCapable(a) && bottomCapable(b)) {
          prims = await routeEdgeAt(a, b, 2);
          stages.push(`vis2:${prims ? "OK" : "x"}`);
        }
      } else {
        stages.push("cross");
      }
      if (!prims) {
        let g = null;
        try {
          g = await this.gridFallbackEdge(a, b, name);
        } catch (e) {
          g = "THROW:" + String(e?.message ?? e).slice(0, 90);
        }
        if (g && typeof g !== "string" && g.prims.length) {
          prims = g.prims;
          vias = g.vias;
        }
        stages.push(`grid:${typeof g === "string" ? g : g ? g.prims.length ? "OK" : "x" : "null"}`);
      }
      if (!prims && this.hasBottomLayer) {
        let vc = null;
        try {
          vc = await this.viaEdgeCandidate(a, b, name);
        } catch (e) {
          vc = "THROW:" + String(e).slice(0, 60);
        }
        if (vc && typeof vc !== "string") {
          prims = vc.prims;
          vias = vc.vias;
        }
        stages.push(`via:${typeof vc === "string" ? vc : vc ? "OK" : "x"}`);
      }
      if (!prims && __diag) {
        const near = obsAt(layer).filter((o) => !o.soft && pointSegDist(o.x, o.y, a.x, a.y, b.x, b.y) < o.r + 25);
        const byKind = /* @__PURE__ */ new Map();
        for (const o of near) {
          const k = o.group?.startsWith("pad:") ? "pad" : o.group?.startsWith("via:") ? "via" : o.group?.startsWith("fill") ? "fill" : o.group === "board" ? "board" : "trk";
          byKind.set(k, (byKind.get(k) ?? 0) + 1);
        }
        const epNear = (px, py) => obsAt(layer).filter((o) => !o.soft && Math.hypot(o.x - px, o.y - py) < o.r + 20).length;
        this.log(`[\u62C9\u7D27\u8BCA\u65AD] ${name} (${a.x.toFixed(0)},${a.y.toFixed(0)})L${a.layer}\u2192(${b.x.toFixed(0)},${b.y.toFixed(0)})L${b.layer} L${layer} ${stages.join(" ")} \u7AEF\u70B9\u90BB\u57DF ${epNear(a.x, a.y)}/${epNear(b.x, b.y)} \u8D70\u5ECA: ${[...byKind.entries()].map(([k, n]) => `${k}=${n}`).join(" ") || "\u65E0"}`, "info");
      }
      return prims ? { prims, vias } : null;
    };
    const out = [];
    const outVias = [];
    const savedVias = this.plannedVias;
    this.plannedVias = savedVias.filter((v) => v.net !== name);
    try {
      for (const [ia, ib] of edges) {
        if (this.checkCancelled())
          return fail("\u53D6\u6D88");
        const pa = pads[ia], pb = pads[ib];
        if (Math.hypot(pa.x - pb.x, pa.y - pb.y) < 1)
          continue;
        const solved = await solveEdge(pa, pb);
        if (!solved)
          return fail("\u8FB9\u65E0\u89E3");
        const prims = solved.prims;
        const vias = solved.vias;
        if (prims.some((p) => p.layer === void 0))
          return fail("\u65E0\u5C42\u56FE\u5143");
        out.push(...prims);
        outVias.push(...vias);
        this.plannedVias.push(...vias);
      }
      const orig = this.netRendered.get(name);
      if (!orig || !orig.length)
        return fail("\u65E0\u539F\u56FE\u5143");
      const viaCost = Math.max(150, this.netW(name) * 22);
      if (renderedLength(out) + outVias.length * viaCost >= renderedLength(orig) + origVias.length * viaCost - 0.5) {
        return fail(`\u4E0D\u591F\u77ED(${(renderedLength(orig) - renderedLength(out)).toFixed(0)}mil,\u5B54${outVias.length}/${origVias.length})`);
      }
      for (const ly of this.hasBottomLayer ? [1, 2] : [1]) {
        const pr = out.filter((p) => p.layer === ly);
        if (!pr.length)
          continue;
        if (!await validatePrimsAgainst(pr, obsAt(ly), name))
          return fail(`\u590D\u9A8C\u62D2L${ly}`);
      }
      if (this.countPadViolations(out, name) > 0) {
        return fail(`\u710A\u76D8\u8FDD\u89C4${this.countPadViolations(out, name)}`);
      }
      for (const v of outVias) {
        if (!this.viaObstacleClear(v.x, v.y, obsAt(1), v.dia / 2, name) || !this.viaObstacleClear(v.x, v.y, obsAt(2), v.dia / 2, name))
          return fail("\u8FC7\u5B54\u51C0\u8DDD");
      }
      return { prims: out, vias: outVias };
    } finally {
      this.plannedVias = savedVias;
    }
  }
};
function installTightenMethods(proto) {
  Object.assign(proto, methods11);
}

// src/router/planning-engine.ts
var PlanningEngine = class {
  drc;
  /** 该网络的走线宽度（设计规则网络规则优先，否则全局默认） */
  netW(net) {
    return traceWidthForNet(this.drc, net);
  }
  /** 该网络的过孔尺寸（设计规则网络规则优先，否则 DRC Via Size 默认） */
  netVia(net) {
    return viaSizeForNet(this.drc, net);
  }
  /** 全局最大走线宽度：与网络无关的障碍外扩保守量 */
  maxW() {
    return maxTraceWidth(this.drc);
  }
  /** 全局最大过孔尺寸：多网共享规则（协商网格/焊盘禁孔）的保守量 */
  maxVia() {
    const base = viaSizeForNet(this.drc, null);
    let dia = base.dia, hole = base.hole;
    for (const n of Object.keys(this.drc?.netSizing ?? {})) {
      const v = viaSizeForNet(this.drc, n);
      if (v.dia > dia)
        dia = v.dia;
      if (v.hole > hole)
        hole = v.hole;
    }
    return { dia, hole };
  }
  allPads = [];
  staticObstacles = [];
  padShapes = {};
  callbacks = {};
  /** 已布走线的动态障碍 */
  dynamicObstacles = [];
  obstacleIdCounter = 0;
  /** 焊盘障碍缓存（键 = 排除网络名；焊盘在规划期间不变） */
  padObstacleCache = /* @__PURE__ */ new Map();
  /** padHalfExtent 记忆化（按 allPads 下标；焊盘静态，整轮有效） */
  padExtentCache = /* @__PURE__ */ new Map();
  /** 焊盘违规计数的空间网格（键 = 排除网络名；cell=256，避免每采样点扫全部焊盘） */
  padViolationGrid = /* @__PURE__ */ new Map();
  /** 并排焊盘行信息（键 = 焊盘 id）：排向单位向量 + 中位间距 + 排内深度（0 端点 → 1 中心） */
  rowInfo = /* @__PURE__ */ new Map();
  /** 全盘焊盘空间网格（加速过孔落点的近邻净距查询） */
  padGrid = /* @__PURE__ */ new Map();
  PAD_GRID_CELL = 64;
  /**
   * 过孔净距加速结构（纯缓存，不改变任何判定）：
   *  - padClearCache：allPads 包围盒网格 + 带孔焊盘列表，键 = allPads/padShapes 引用与长度
   *  - padDistMemo：焊盘形状对象（padShapes 查表结果）按焊盘对象记忆化
   *  - exactScope / exactFrame：viaExactBad 的「同步作用域」netRendered 索引，
   *    只在 viaSlotCandidates 网格扫描的同步段内开启（见 viaSlotCandidates）
   */
  padClearCache = null;
  padDistMemo = null;
  exactScope = false;
  /** 校验模式（globalThis.__RB_VERIFY_INDEX__）：索引结果与线性扫描逐查询对拍 */
  verifyLinear = false;
  verifying = /* @__PURE__ */ new Set();
  exactFrame = null;
  /** 每网络的规划图元 */
  netRendered = /* @__PURE__ */ new Map();
  /** 每个网络已完成的 MST 连接（键 = 两个焊盘 id），用于部分连通后继续重试 */
  routedEdges = /* @__PURE__ */ new Map();
  /**
   * 单边求解结果缓存（只存无过孔的方案）：撕毁重布轮会把同一对焊盘反复
   * 重解（网格 10~300ms + 可视图 ~100ms/次）。命中后先按当前世界复验净距，
   * 仍合法就直接复用，省掉整次求解。
   */
  edgeSoloCache = /* @__PURE__ */ new Map();
  edgeCacheStats = { hit: 0, stale: 0 };
  /** 已布网络顺序 */
  routedOrder = [];
  /** 规划的过孔 */
  plannedVias = [];
  /** 过孔槽位驱逐已试组合（「失败网|被拆网」），防乒乓 */
  evictionTried = /* @__PURE__ */ new Set();
  /** 过孔槽位驱逐总尝试次数上限（每次尝试 = 拆网 + 两次重布，代价大） */
  evictionAttempts = 0;
  /** 当前规划截止时间（驱逐等尾段逻辑也需要感知预算） */
  planDeadline = Number.POSITIVE_INFINITY;
  /** 优化/冲突消除阶段的截止（= mainDeadline，留出尾部兜底预算）：
   * 实测最终优化用整轮 deadline 判断，会把 tailReserve 吃干，导致
   * 过孔兜底/终检补救阶段 0 秒进场 */
  optDeadline = Number.POSITIVE_INFINITY;
  /** 终检清空重布的网（优先补救：本来是布通的，只差过孔落点） */
  droppedNets = /* @__PURE__ */ new Set();
  /** 网格兜底的总时间预算（毫秒）：占整轮预算的一小部分，防止兜底吃掉主线时间 */
  /** 网格 A* 兜底的剩余 ms 预算池（链内兜底与抢救阶段共享） */
  gridBudgetMs = 0;
  /** 本轮网格兜底预算总额（网格抢救阶段按比例保底用） */
  gridBudgetTotal = 0;
  /** 过孔候选搜索宽度：首次尝试 8（快），重试 12（准）——宽搜索单网更慢，
   * 只在重试时用，避免吃光首轮预算（实测 case9 宽搜索全程 42/64 vs 自适应 55+） */
  viaBreadth = 8;
  /** 尾部宽搜开关：换层兜底阶段对「屡试屡败」的网放宽过孔候选（12 个）。
   * 宽搜索单网慢 3 倍，放在中段会拖垮轮次（case9 50→42），放在末尾
   * 则是纯赚——这段时间本来就要花在同一批网身上。 */
  tailWide = false;
  /** 首轮快扫单边求解预算（ms）：快扫只收「一布就通」的边，宁可放过也不要
   * 在难边上耗 3 秒 —— 实测 F407 快扫 192s/240s 吃光预算，撕毁重布轮拿到 0s */
  sweepEdgeBudget = 200;
  /** 撕毁重布阶段单网限时（ms，0 = 不限）：实测收紧到 3s 反而少布通
   *（F407 30 分钟 82→78、case9 54→49）—— 难网本来就该多花时间，切时间
   * 只是把「能布通」变成「布一半」。预算保障交给 cutoff（求解器按阶段
   * 截止退出），不必逐网切。保留 __RB_NETCAP__ 环境变量供实验。 */
  netCapMs = 0;
  /** 当前求解动作的硬截止：所有求解器都通过 checkCancelled() 感知，
   * 到点即中止（返回「失败」而不是异常），这样单网限时才算真正生效——
   * 只在边循环头查预算时，一条边内部的十几个候选仍会连跑几分钟。 */
  cutoff = Number.POSITIVE_INFINITY;
  /** hoist 重排已尝试次数（全局限次，防时间失控） */
  hoistAttempts = 0;
  logs = [];
  cancelled = false;
  planOptions = {};
  /** 板子铜层数（1 = 单面板，没有底层可用） */
  copperLayers = 2;
  /** 全局协商网格求解器（测试可替换，用于构造失败/取消路径） */
  /**
   * 协商网格求解入口：固定走 WASM rb_ng_*（输入含 shape 描述时）。
   * 未注册 WASM / 焊盘缺 shape / 超缓冲 / 非法输入一律返回 ok:false（无 TS 回退）。
   */
  ngridSolver = (req) => {
    const wa = getNgridWasm();
    const r = wa ? wa.solve(req) : null;
    if (r)
      return r;
    return {
      ok: false,
      reason: "wasm-ngrid-unavailable",
      routed: [],
      failed: [],
      escalated: [],
      iterations: 0,
      converged: false,
      expansions: 0
    };
  };
  /**
   * 出线额外余量（mil）：出线候选点在焊盘边界之外的额外外扩量。
   * 0 = 严格按「最短距离」出线（默认值），正值会让走线略微变长但更宽松。
   */
  get escapeMargin() {
    const v = this.planOptions.escapeClearanceMil;
    return typeof v === "number" && v > 0 ? v : 0;
  }
  /** 是否有底层可供换层走线（单面板时不能往 layer 2 出图） */
  get hasBottomLayer() {
    return this.copperLayers >= 2;
  }
  get allowViaInPad() {
    return this.planOptions.allowViaInPad === true;
  }
  // ── PathFinder 终局（__RB_PF__=1）────────────────────
  // 与协商「全或无」接受的本质差异：失败网先**软提交**意向路径（重叠在
  // 阶段内合法存在），每个重叠独立解决，阶段末统一清判。实测前提：
  // case9/12 的失败网单独都能布通，卡点纯是「谁占走廊」的联合收敛。
  pfTentative = /* @__PURE__ */ new Set();
  /**
   * 导入网的可视图重解（真拉紧）：按 MST 逐边在「其它网铜皮」世界求
   * 最短路。同层边中心直连（失败退避焊盘边界出线）；同层堵死且两端
   * 都能底层接入时底层重试；跨层边（顶层 SMD ↔ 底层 SMD）走过孔
   * 换层链 viaEdgeCandidate——原先带过孔的网整网跳过重解（拉紧菜单
   * 「完全没有拉紧」的根源），现在逐边真实重布。更短（计过孔代价）
   * 且 validatePrimsAgainst 全量复验通过才采纳，否则返回 null。
   * 新落过孔即时入账 plannedVias（同网跨边 Hole to Hole 互查依赖），
   * 未采纳在 finally 里整体回滚。
   */
  /** 当前网重解未采纳的原因（resolveImportedNet 写入，诊断用） */
  resolveFail = "";
  /** 段级重解计数（solveViaRuns 累计，诊断用）：近直线跳过/尝试/采纳/无解/修复 */
  runStats = { skipped: 0, tried: 0, adopted: 0, noPath: 0, repaired: 0 };
};
installPlanMethods(PlanningEngine.prototype);
installOrderMethods(PlanningEngine.prototype);
installGeoMethods(PlanningEngine.prototype);
installRouteMethods(PlanningEngine.prototype);
installCleanMethods(PlanningEngine.prototype);
installGridMethods(PlanningEngine.prototype);
installNegotiateMethods(PlanningEngine.prototype);
installRerouteMethods(PlanningEngine.prototype);
installViaMethods(PlanningEngine.prototype);
installPostMethods(PlanningEngine.prototype);
installTightenMethods(PlanningEngine.prototype);

// scripts/eda-dump-driver.ts
function setup(eda2) {
  globalThis.eda = eda2;
}
async function sleep(ms) {
  const t = Date.now();
  while (Date.now() - t < ms)
    await new Promise((r) => setTimeout(r, 0));
}
async function ensurePcbTab(timeoutMs = 6e4) {
  const eda2 = globalThis.eda;
  const t0 = Date.now();
  let opened = false;
  for (; ; ) {
    if (!opened) {
      try {
        const pcbs = await eda2.dmt_Pcb.getAllPcbsInfo();
        const uuid = Array.isArray(pcbs) ? pcbs[0]?.uuid : void 0;
        if (uuid) {
          await eda2.dmt_EditorControl.openDocument(uuid);
          opened = true;
        }
      } catch {
      }
    }
    try {
      const nets = await eda2.pcb_Net.getAllNetsName();
      if (Array.isArray(nets))
        return;
    } catch {
    }
    if (Date.now() - t0 > timeoutMs)
      throw new Error("\u7B49\u5F85 PCB \u6587\u6863\u5C31\u7EEA\u8D85\u65F6");
    await sleep(500);
  }
}
var parsePath = parsePolygonPath;
async function dumpInput(opts = {}) {
  const eda2 = globalThis.eda;
  const drc = await fetchDRCRules();
  const padShapes = {};
  try {
    const padPrims = await eda2.pcb_PrimitivePad.getAll();
    for (const sp of padPrims ?? []) {
      const p = sp;
      if (Array.isArray(p.pad)) {
        const key = `${(p.x ?? 0).toFixed(2)},${(p.y ?? 0).toFixed(2)}`;
        padShapes[key] = {
          pad: p.pad,
          hole: Array.isArray(p.hole) ? p.hole : null,
          rotation: p.rotation ?? 0
        };
      }
    }
  } catch {
  }
  const allNets = await eda2.pcb_Net.getAllNetsName();
  const padMap = /* @__PURE__ */ new Map();
  const allPads = [];
  for (const netName of allNets ?? []) {
    try {
      const primitives = await eda2.pcb_Net.getAllPrimitivesByNet(netName);
      if (!primitives || primitives.length === 0)
        continue;
      const netPads = [];
      for (const prim of primitives) {
        const p = prim;
        if (p.type !== void 0 && p.type !== 1 && p.type !== 2)
          continue;
        const x = p.center?.x ?? p.x ?? p.startX ?? 0;
        const y = p.center?.y ?? p.y ?? p.startY ?? 0;
        if (x === 0 && y === 0 && !p.center)
          continue;
        const id = p.globalIndex || p.uuid || `${netName}_${allPads.length}`;
        const padShape = p.pad ?? p.defaultPadShapeAspect ?? [];
        let wMil = 0, hMil = 0;
        if (Array.isArray(padShape) && padShape.length >= 3) {
          wMil = padShape[1] ?? 0;
          hMil = padShape[2] ?? 0;
        }
        const hole = p.hole ?? p.holeAspect ?? [];
        const holeMil = Array.isArray(hole) && hole.length >= 2 ? hole[1] ?? 0 : 0;
        if (wMil === 0 && hMil === 0) {
          const cached = padShapes[`${x.toFixed(2)},${y.toFixed(2)}`];
          let shape = cached?.pad;
          if (!Array.isArray(shape)) {
            let best = null, bd = 2;
            for (const k of Object.keys(padShapes)) {
              const [kx, ky] = k.split(",").map(Number);
              const dd = Math.hypot(kx - x, ky - y);
              if (dd < bd) {
                bd = dd;
                best = padShapes[k].pad;
              }
            }
            shape = best;
          }
          if (Array.isArray(shape) && shape.length >= 3) {
            wMil = shape[1] ?? 0;
            hMil = shape[2] ?? 0;
          }
        }
        if (wMil === 0 && hMil === 0) {
          wMil = 32;
          hMil = 34;
        }
        const rawLayer = p.layerId ?? p.layer ?? 1;
        let padType = "smd";
        if (holeMil > 0 || rawLayer === 12)
          padType = "th";
        else if (p.isVia || p.type === "via")
          padType = "via";
        let layer = rawLayer;
        if (padType === "smd" && (rawLayer === 12 || rawLayer > 2))
          layer = 1;
        const info = {
          x,
          y,
          net: netName,
          id,
          layer,
          padType,
          holeDiameter: holeMil,
          radius: Math.max(wMil / 2, hMil / 2, holeMil / 2),
          bodyRadius: Math.max(Math.min(wMil, hMil) / 2, holeMil / 2),
          index: allPads.length
        };
        allPads.push(info);
        netPads.push(info);
      }
      if (netPads.length >= 1)
        padMap.set(netName, netPads);
    } catch {
    }
  }
  const obstacles = [];
  const lineClear = Math.max(drc.trackToLineMil, 8);
  const fillClear = Math.max(drc.trackToFillMil, 10);
  const polylines = await eda2.pcb_PrimitivePolyline.getAll();
  for (const pl of polylines ?? []) {
    const p = pl;
    const layer = p.layerId ?? p.layer ?? 1;
    const lw = p.lineWidth ?? 10;
    const net = p.net ?? "";
    if (layer === 11) {
      const r2 = lw / 2 + drc.trackToBoardMil + drc.traceWidthMil / 2;
      const pts2 = parsePath(p.polygon?.polygon ?? p.polygon ?? []);
      if (pts2.length >= 2)
        obstacles.push(...buildPolylineObstacle(pts2, r2, void 0, void 0, "board", true));
      continue;
    }
    if (layer !== 1 && layer !== 2 && layer !== 12)
      continue;
    const r = lw / 2 + lineClear + drc.traceWidthMil / 2 + 2;
    const pts = parsePath(p.polygon?.polygon ?? p.polygon ?? []);
    if (pts.length >= 2) {
      obstacles.push(...buildPolylineObstacle(pts, r, net || void 0, layer, `poly:${pts[0]?.x},${pts[0]?.y}`));
    }
  }
  const lines = await eda2.pcb_PrimitiveLine.getAll();
  for (const line of lines ?? []) {
    const l = line;
    const net = l.net ?? "";
    const layer = l.layerId ?? l.layer ?? 1;
    if (layer === 11) {
      const lw2 = l.lineWidth ?? 10;
      const r2 = lw2 / 2 + drc.trackToBoardMil + drc.traceWidthMil / 2;
      obstacles.push(...buildPolylineObstacle(
        [{ x: l.startX ?? 0, y: l.startY ?? 0 }, { x: l.endX ?? 0, y: l.endY ?? 0 }],
        r2,
        void 0,
        void 0,
        "board",
        true
      ));
      continue;
    }
    if (layer !== 1 && layer !== 2 && layer !== 12)
      continue;
    const lw = l.lineWidth ?? 10;
    const r = lw / 2 + lineClear + drc.traceWidthMil / 2 + 2;
    obstacles.push(...buildPolylineObstacle(
      [{ x: l.startX ?? 0, y: l.startY ?? 0 }, { x: l.endX ?? 0, y: l.endY ?? 0 }],
      r,
      net || void 0,
      layer,
      `line:${l.primitiveId ?? ""}`
    ));
  }
  const arcs = await eda2.pcb_PrimitiveArc.getAll();
  for (const arc of arcs ?? []) {
    const o = arc;
    const net = o.net ?? "";
    const layer = o.layerId ?? o.layer ?? 1;
    const lw = o.lineWidth ?? 10;
    const sx = o.startX ?? 0, sy = o.startY ?? 0;
    const ex = o.endX ?? 0, ey = o.endY ?? 0;
    const sweep = (o.arcAngle ?? 0) * Math.PI / 180;
    const L = Math.hypot(ex - sx, ey - sy);
    if (!sweep || Math.abs(Math.sin(sweep / 2)) < 1e-6 || L < 1e-6)
      continue;
    const R = L / (2 * Math.abs(Math.sin(sweep / 2)));
    const sgn = sweep > 0 ? 1 : -1;
    const h = sgn * R * Math.cos(sweep / 2);
    const nx = -(ey - sy) / L, ny = (ex - sx) / L;
    const cx = (sx + ex) / 2 + h * nx, cy = (sy + ey) / 2 + h * ny;
    const a0 = Math.atan2(sy - cy, sx - cx);
    const pts = [];
    const steps = Math.max(6, Math.ceil(Math.abs(sweep) / (Math.PI / 12)));
    for (let k = 0; k <= steps; k++) {
      const ang = a0 + Math.abs(sweep) * k / steps * sgn;
      pts.push({ x: cx + R * Math.cos(ang), y: cy + R * Math.sin(ang) });
    }
    if (layer === 11) {
      const r = lw / 2 + drc.trackToBoardMil + drc.traceWidthMil / 2;
      obstacles.push(...buildPolylineObstacle(pts, r, void 0, void 0, "board", true));
    } else if (layer === 1 || layer === 2 || layer === 12) {
      const r = lw / 2 + lineClear + drc.traceWidthMil / 2 + 2;
      obstacles.push(...buildPolylineObstacle(pts, r, net || void 0, layer, `arc:${sx.toFixed(0)},${sy.toFixed(0)}`));
    }
  }
  const fills = await eda2.pcb_PrimitiveFill.getAll();
  for (const fill of fills ?? []) {
    const f = fill;
    const layer = f.layerId ?? f.layer ?? 1;
    if (layer !== 1 && layer !== 2 && layer !== 12)
      continue;
    const lw = f.lineWidth ?? 0;
    const net = f.net ?? "";
    const r = lw / 2 + fillClear + drc.traceWidthMil / 2 + 2;
    const poly = f.complexPolygon?.polygon ?? f.complexPolygon ?? f.polygon?.polygon ?? f.polygon ?? [];
    const pts = parsePath(poly);
    if (pts.length >= 3) {
      obstacles.push(...buildPolygonObstacle(pts, r, net || void 0, layer, `fill:${pts[0]?.x},${pts[0]?.y}`, true));
    }
  }
  const viaPrims = await eda2.pcb_PrimitiveVia.getAll();
  const viaClear = Math.max(drc.trackToTrackMil, drc.trackToPadMil);
  for (const v of viaPrims ?? []) {
    const vp = v;
    const vx = vp.x ?? vp.center?.x;
    const vy = vp.y ?? vp.center?.y;
    if (typeof vx !== "number" || typeof vy !== "number")
      continue;
    const dia = Number(vp.diameter) || 24;
    obstacles.push({
      id: "via" + obstacles.length,
      kind: "circle",
      x: vx,
      y: vy,
      r: dia / 2 + viaClear + drc.traceWidthMil / 2 + 0.1,
      net: vp.net || void 0,
      layer: void 0,
      group: "via:" + (vp.net ?? "") + ":" + vx.toFixed(1) + "," + vy.toFixed(1),
      noPrune: true
    });
  }
  let copperLayers = 2;
  try {
    const all = await eda2.pcb_Layer.getAllLayers();
    const copper = (all || []).filter((l) => l?.type === "SIGNAL" && l.layerStatus === 1);
    if (copper.length >= 1)
      copperLayers = copper.length;
  } catch {
  }
  const networks = Array.from(padMap.entries()).map(([name, pads]) => ({ name, pads }));
  return {
    input: {
      drc,
      allPads,
      networks,
      staticObstacles: obstacles,
      padShapes,
      copperLayers,
      options: {
        ripupRounds: opts.ripupRounds ?? 5,
        optimize: opts.optimize ?? true,
        allowViaFallback: opts.allowViaFallback ?? true,
        allowViaInPad: opts.allowViaInPad ?? false,
        netOrder: opts.netOrder ?? "auto"
      }
    },
    totalNetted: allPads.length,
    netCount: networks.length,
    groundNets: networks.filter((n) => isGroundNetName(n.name)).length,
    powerNets: networks.filter((n) => isPowerNetName(n.name) && !isGroundNetName(n.name)).length
  };
}
export {
  dumpInput,
  ensurePcbTab,
  setup
};
