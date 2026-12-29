"""网页 3D 检查工作台的内嵌实时自碰撞检测（3D GJK 凸窄相）与关节限位锁定/TOML 补丁生成纯 JS 模块。

零导入纯标准库叶子模块：
1. VIEWER_JS_COLLIDE：支持 CoACD 凸包网格、box、cylinder、capsule、sphere 精确凸支撑函数与分八叉树视觉网格回退；
2. VIEWER_JS_LIMITS：支持 revolute / prismatic / continuous 交互锁定「设为下限 / 设为上限 / 重置限位」与限位 TOML 补丁导出。
"""

__all__ = ["VIEWER_JS_COLLIDE", "VIEWER_JS_LIMITS"]

VIEWER_JS_COLLIDE = r"""// ==== COLLIDE-BEGIN ====
var SelfCollide = (function () {
  var DIRS26 = [];
  (function () {
    for (var x = -1; x <= 1; x++) { for (var y = -1; y <= 1; y++) { for (var z = -1; z <= 1; z++) { if (x || y || z) { DIRS26.push([x, y, z]); } } } }
  })();
  function pairKey(a, b) { return a < b ? (a + "\0" + b) : (b + "\0" + a); }
  function buildExcludeSet(excludes, joints) {
    var set = {};
    (excludes || []).forEach(function (p) { if (p && p.length >= 2 && p[0] && p[1] && p[0] !== p[1]) { set[pairKey(String(p[0]), String(p[1]))] = true; } });
    (joints || []).forEach(function (j) { if (j && j.parent && j.child && j.parent !== j.child) { set[pairKey(String(j.parent), String(j.child))] = true; } });
    return set;
  }
  function applyPt(F, x, y, z) { return [F[0] * x + F[4] * y + F[8] * z + F[12], F[1] * x + F[5] * y + F[9] * z + F[13], F[2] * x + F[6] * y + F[10] * z + F[14]]; }
  function invDir(F, dx, dy, dz) { return [F[0] * dx + F[1] * dy + F[2] * dz, F[4] * dx + F[5] * dy + F[6] * dz, F[8] * dx + F[9] * dy + F[10] * dz]; }
  function worldAabb(lo, hi, F) {
    var cx = 0.5 * (lo[0] + hi[0]), cy = 0.5 * (lo[1] + hi[1]), cz = 0.5 * (lo[2] + hi[2]);
    var ex = 0.5 * (hi[0] - lo[0]), ey = 0.5 * (hi[1] - lo[1]), ez = 0.5 * (hi[2] - lo[2]), wc = applyPt(F, cx, cy, cz);
    var wx = Math.abs(F[0]) * ex + Math.abs(F[4]) * ey + Math.abs(F[8]) * ez;
    var wy = Math.abs(F[1]) * ex + Math.abs(F[5]) * ey + Math.abs(F[9]) * ez;
    var wz = Math.abs(F[2]) * ex + Math.abs(F[6]) * ey + Math.abs(F[10]) * ez;
    return [[wc[0] - wx, wc[1] - wy, wc[2] - wz], [wc[0] + wx, wc[1] + wy, wc[2] + wz]];
  }
  function aabbOverlap(a, b) { return a[1][0] >= b[0][0] && a[0][0] <= b[1][0] && a[1][1] >= b[0][1] && a[0][1] <= b[1][1] && a[1][2] >= b[0][2] && a[0][2] <= b[1][2]; }
  function makeBox(center, size) {
    var cx = center[0], cy = center[1], cz = center[2], hx = Math.max(1e-6, size[0] * 0.5), hy = Math.max(1e-6, size[1] * 0.5), hz = Math.max(1e-6, size[2] * 0.5);
    return { kind: "box", center: [cx, cy, cz], half: [hx, hy, hz], radius: Math.sqrt(hx * hx + hy * hy + hz * hz), lo: [cx - hx, cy - hy, cz - hz], hi: [cx + hx, cy + hy, cz + hz] };
  }
  function makeSphere(center, radius) {
    var cx = center[0], cy = center[1], cz = center[2], r = Math.max(1e-6, radius);
    return { kind: "sphere", center: [cx, cy, cz], r: r, radius: r, lo: [cx - r, cy - r, cz - r], hi: [cx + r, cy + r, cz + r] };
  }
  function orthoPerp(u) {
    var rx = Math.abs(u[0]) < 0.9 ? 1 : 0, ry = rx ? 0 : 1;
    var px = -u[2] * ry, py = u[2] * rx, pz = u[0] * ry - u[1] * rx, l = Math.sqrt(px * px + py * py + pz * pz) || 1;
    return [px / l, py / l, pz / l];
  }
  function makeCylinder(center, axis, radius, length) {
    var cx = center[0], cy = center[1], cz = center[2], u = FK.unit(axis || [0, 0, 1]), r = Math.max(1e-6, radius), hl = Math.max(1e-6, length * 0.5);
    var e0 = hl * Math.abs(u[0]) + r * Math.sqrt(Math.max(0, 1 - u[0] * u[0]));
    var e1 = hl * Math.abs(u[1]) + r * Math.sqrt(Math.max(0, 1 - u[1] * u[1]));
    var e2 = hl * Math.abs(u[2]) + r * Math.sqrt(Math.max(0, 1 - u[2] * u[2]));
    return { kind: "cylinder", center: [cx, cy, cz], axis: u, perp: orthoPerp(u), r: r, hl: hl, radius: Math.sqrt(r * r + hl * hl), lo: [cx - e0, cy - e1, cz - e2], hi: [cx + e0, cy + e1, cz + e2] };
  }
  function makeCapsule(center, axis, radius, halfLen) {
    var cx = center[0], cy = center[1], cz = center[2], u = FK.unit(axis || [0, 0, 1]), r = Math.max(1e-6, radius), hc = Math.max(0, halfLen);
    var e0 = hc * Math.abs(u[0]) + r, e1 = hc * Math.abs(u[1]) + r, e2 = hc * Math.abs(u[2]) + r;
    return { kind: "capsule", center: [cx, cy, cz], axis: u, r: r, hc: hc, radius: hc + r, lo: [cx - e0, cy - e1, cz - e2], hi: [cx + e0, cy + e1, cz + e2] };
  }
  function makeHull(vertsInput, transformM, maxVerts) {
    if (!vertsInput) { return null; }
    var raw = [];
    if (Array.isArray(vertsInput) && vertsInput.length && Array.isArray(vertsInput[0])) {
      for (var k = 0; k < vertsInput.length; k++) { raw.push(vertsInput[k][0], vertsInput[k][1], vertsInput[k][2]); }
    } else { raw = vertsInput; }
    if (raw.length < 3) { return null; }
    var seen = {}, uniq = [], cap = maxVerts || 128;
    for (var i = 0; i + 2 < raw.length; i += 3) {
      var x = raw[i], y = raw[i + 1], z = raw[i + 2];
      if (transformM) { var p = applyPt(transformM, x, y, z); x = p[0]; y = p[1]; z = p[2]; }
      var key = Math.round(x * 1e5) + "," + Math.round(y * 1e5) + "," + Math.round(z * 1e5);
      if (!seen[key]) { seen[key] = true; uniq.push(x, y, z); }
    }
    var n = uniq.length / 3; if (!n) { return null; }
    var chosen = uniq;
    if (n > cap) {
      var picked = new Uint8Array(n), sub = [];
      for (var d = 0; d < DIRS26.length; d++) {
        var dir = DIRS26[d], best = -1, bestVal = -Infinity;
        for (var vi = 0; vi < n; vi++) { var b3 = vi * 3, val = uniq[b3] * dir[0] + uniq[b3 + 1] * dir[1] + uniq[b3 + 2] * dir[2]; if (val > bestVal) { bestVal = val; best = vi; } }
        if (best >= 0 && !picked[best]) { picked[best] = 1; sub.push(uniq[best * 3], uniq[best * 3 + 1], uniq[best * 3 + 2]); }
      }
      var rem = cap - (sub.length / 3);
      for (var s = 0; s < rem; s++) { var idx = Math.floor((s * n) / rem); if (!picked[idx]) { picked[idx] = 1; sub.push(uniq[idx * 3], uniq[idx * 3 + 1], uniq[idx * 3 + 2]); } }
      chosen = sub;
    }
    var verts = new Float32Array(chosen), lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (var j = 0; j < verts.length; j += 3) {
      var vx = verts[j], vy = verts[j + 1], vz = verts[j + 2];
      if (vx < lo[0]) { lo[0] = vx; } if (vx > hi[0]) { hi[0] = vx; } if (vy < lo[1]) { lo[1] = vy; } if (vy > hi[1]) { hi[1] = vy; } if (vz < lo[2]) { lo[2] = vz; } if (vz > hi[2]) { hi[2] = vz; }
    }
    var cx = 0.5 * (lo[0] + hi[0]), cy = 0.5 * (lo[1] + hi[1]), cz = 0.5 * (lo[2] + hi[2]), r2 = 0;
    for (var m = 0; m < verts.length; m += 3) { var dx = verts[m] - cx, dy = verts[m + 1] - cy, dz = verts[m + 2] - cz, d2 = dx * dx + dy * dy + dz * dz; if (d2 > r2) { r2 = d2; } }
    return { kind: "hull", verts: verts, center: [cx, cy, cz], radius: Math.max(1e-6, Math.sqrt(r2)), lo: lo, hi: hi };
  }
  function supportLocal(shape, dx, dy, dz) {
    var c = shape.center, cx = c[0], cy = c[1], cz = c[2];
    if (shape.kind === "hull") {
      var v = shape.verts, bestI = 0, bestD = v[0] * dx + v[1] * dy + v[2] * dz;
      for (var i = 3; i < v.length; i += 3) { var sc = v[i] * dx + v[i + 1] * dy + v[i + 2] * dz; if (sc > bestD) { bestD = sc; bestI = i; } }
      return [v[bestI], v[bestI + 1], v[bestI + 2]];
    }
    if (shape.kind === "box") { var h = shape.half; return [cx + (dx >= 0 ? h[0] : -h[0]), cy + (dy >= 0 ? h[1] : -h[1]), cz + (dz >= 0 ? h[2] : -h[2])]; }
    if (shape.kind === "sphere") { var ls = Math.sqrt(dx * dx + dy * dy + dz * dz), rs = shape.r; return ls > 1e-12 ? [cx + rs * dx / ls, cy + rs * dy / ls, cz + rs * dz / ls] : [cx + rs, cy, cz]; }
    var u = shape.axis, da = dx * u[0] + dy * u[1] + dz * u[2];
    if (shape.kind === "capsule") {
      var sgnC = da >= 0 ? shape.hc : -shape.hc, lc = Math.sqrt(dx * dx + dy * dy + dz * dz), rc = shape.r;
      var ex = cx + u[0] * sgnC, ey = cy + u[1] * sgnC, ez = cz + u[2] * sgnC;
      return lc > 1e-12 ? [ex + rc * dx / lc, ey + rc * dy / lc, ez + rc * dz / lc] : [ex + rc, ey, ez];
    }
    var sgnY = da >= 0 ? shape.hl : -shape.hl, ry = shape.r;
    var px = dx - da * u[0], py = dy - da * u[1], pz = dz - da * u[2], pl = Math.sqrt(px * px + py * py + pz * pz), ox, oy, oz;
    if (pl > 1e-12) { var inv = ry / pl; ox = px * inv; oy = py * inv; oz = pz * inv; } else { ox = shape.perp[0] * ry; oy = shape.perp[1] * ry; oz = shape.perp[2] * ry; }
    return [cx + u[0] * sgnY + ox, cy + u[1] * sgnY + oy, cz + u[2] * sgnY + oz];
  }
  function supportWorld(shape, F, dx, dy, dz) { var ld = invDir(F, dx, dy, dz), lp = supportLocal(shape, ld[0], ld[1], ld[2]); return applyPt(F, lp[0], lp[1], lp[2]); }
  function minkowski(sa, Fa, sb, Fb, dx, dy, dz) { var pa = supportWorld(sa, Fa, dx, dy, dz), pb = supportWorld(sb, Fb, -dx, -dy, -dz); return [pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]]; }
  function dot3(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function sub3(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function cross3(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function closestSeg(a, b) {
    var ab = sub3(b, a), t = -(a[0] * ab[0] + a[1] * ab[1] + a[2] * ab[2]);
    if (t <= 0) { return { v: a, pts: [a] }; }
    var denom = dot3(ab, ab); if (t >= denom || denom <= 1e-18) { return { v: b, pts: [b] }; }
    var s = t / denom; return { v: [a[0] + ab[0] * s, a[1] + ab[1] * s, a[2] + ab[2] * s], pts: [a, b] };
  }
  function closestTri(a, b, c) {
    var ab = sub3(b, a), ac = sub3(c, a);
    var d1 = -(ab[0] * a[0] + ab[1] * a[1] + ab[2] * a[2]), d2 = -(ac[0] * a[0] + ac[1] * a[1] + ac[2] * a[2]);
    if (d1 <= 0 && d2 <= 0) { return { v: a, pts: [a] }; }
    var d3 = -(ab[0] * b[0] + ab[1] * b[1] + ab[2] * b[2]), d4 = -(ac[0] * b[0] + ac[1] * b[1] + ac[2] * b[2]);
    if (d3 >= 0 && d4 <= d3) { return { v: b, pts: [b] }; }
    var vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { var w1 = (d1 - d3) > 1e-18 ? d1 / (d1 - d3) : 0; return { v: [a[0] + ab[0] * w1, a[1] + ab[1] * w1, a[2] + ab[2] * w1], pts: [a, b] }; }
    var d5 = -(ab[0] * c[0] + ab[1] * c[1] + ab[2] * c[2]), d6 = -(ac[0] * c[0] + ac[1] * c[1] + ac[2] * c[2]);
    if (d6 >= 0 && d5 <= d6) { return { v: c, pts: [c] }; }
    var vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { var w2 = (d2 - d6) > 1e-18 ? d2 / (d2 - d6) : 0; return { v: [a[0] + ac[0] * w2, a[1] + ac[1] * w2, a[2] + ac[2] * w2], pts: [a, c] }; }
    var va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) { var dn = (d4 - d3) + (d5 - d6), w3 = dn > 1e-18 ? (d4 - d3) / dn : 0, bc = sub3(c, b); return { v: [b[0] + bc[0] * w3, b[1] + bc[1] * w3, b[2] + bc[2] * w3], pts: [b, c] }; }
    var sum = va + vb + vc;
    if (sum <= 1e-18) {
      var s1 = closestSeg(a, b), s2 = closestSeg(b, c), s3 = closestSeg(c, a), best = s1;
      if (dot3(s2.v, s2.v) < dot3(best.v, best.v)) { best = s2; } if (dot3(s3.v, s3.v) < dot3(best.v, best.v)) { best = s3; }
      return best;
    }
    var inv = 1 / sum, ub = vb * inv, uc = vc * inv;
    return { v: [a[0] + ab[0] * ub + ac[0] * uc, a[1] + ab[1] * ub + ac[1] * uc, a[2] + ab[2] * ub + ac[2] * uc], pts: [a, b, c] };
  }
  function closestTet(a, b, c, d) {
    var faces = [[a, b, c, d], [a, c, d, b], [a, d, b, c], [b, d, c, a]], degenerate = false, outside = [];
    for (var i = 0; i < 4; i++) {
      var f = faces[i], p = f[0], n = cross3(sub3(f[1], p), sub3(f[2], p)), sOpp = dot3(n, sub3(f[3], p)), s0 = -dot3(n, p);
      if (Math.abs(sOpp) <= 1e-18) { degenerate = true; } else if (s0 * sOpp < 0) { outside.push(f); }
    }
    if (!degenerate && !outside.length) { return { v: [0, 0, 0], pts: [a, b, c, d], inside: true }; }
    var pool = degenerate ? faces : outside, best = null, bestD2 = Infinity;
    for (var k = 0; k < pool.length; k++) { var res = closestTri(pool[k][0], pool[k][1], pool[k][2]), d2 = dot3(res.v, res.v); if (d2 < bestD2) { bestD2 = d2; best = res; } }
    return best;
  }
  function gjkIntersect(sa, Fa, sb, Fb, eps) {
    var tol = (typeof eps === "number" && eps >= 0) ? eps : 1e-4;
    var ca = applyPt(Fa, sa.center[0], sa.center[1], sa.center[2]), cb = applyPt(Fb, sb.center[0], sb.center[1], sb.center[2]);
    var dx = cb[0] - ca[0], dy = cb[1] - ca[1], dz = cb[2] - ca[2], dl2 = dx * dx + dy * dy + dz * dz;
    if (dl2 < 1e-16) { dx = 1; dy = 0; dz = 0; dl2 = 1; }
    var w0 = minkowski(sa, Fa, sb, Fb, dx, dy, dz);
    if ((w0[0] * dx + w0[1] * dy + w0[2] * dz) <= tol * Math.sqrt(dl2)) { return false; }
    var pts = [w0], v = w0;
    for (var it = 0; it < 36; it++) {
      var v2 = dot3(v, v); if (v2 <= 1e-12) { return true; }
      var vLen = Math.sqrt(v2), sx = -v[0], sy = -v[1], sz = -v[2], w = minkowski(sa, Fa, sb, Fb, sx, sy, sz);
      if ((w[0] * sx + w[1] * sy + w[2] * sz) <= tol * vLen) { return false; }
      for (var p = 0; p < pts.length; p++) { var qx = w[0] - pts[p][0], qy = w[1] - pts[p][1], qz = w[2] - pts[p][2]; if (qx * qx + qy * qy + qz * qz <= 1e-14) { return vLen <= tol; } }
      pts.push(w);
      var red = pts.length === 2 ? closestSeg(pts[0], pts[1]) : (pts.length === 3 ? closestTri(pts[0], pts[1], pts[2]) : closestTet(pts[0], pts[1], pts[2], pts[3]));
      if (red.inside || dot3(red.v, red.v) <= 1e-12) { return true; }
      v = red.v; pts = red.pts;
    }
    return dot3(v, v) <= tol * tol;
  }
  function visualOctantHulls(pos, idxs, vo) {
    if (!pos || pos.length < 9) { return []; }
    var nv = (pos.length / 3) | 0, lpos = new Float32Array(nv * 3), sx = 0, sy = 0, sz = 0;
    for (var i = 0; i < nv; i++) {
      var b = i * 3, p = vo ? applyPt(vo, pos[b], pos[b + 1], pos[b + 2]) : [pos[b], pos[b + 1], pos[b + 2]];
      lpos[b] = p[0]; lpos[b + 1] = p[1]; lpos[b + 2] = p[2]; sx += p[0]; sy += p[1]; sz += p[2];
    }
    var mx = sx / nv, my = sy / nv, mz = sz / nv, octs = [[], [], [], [], [], [], [], []], mask = new Uint8Array(nv), hasTri = false;
    function addTri(a, b, c) {
      if (a === b || b === c || a === c) { return; }
      hasTri = true;
      var a3 = a * 3, b3 = b * 3, c3 = c * 3;
      var cx = (lpos[a3] + lpos[b3] + lpos[c3]) / 3, cy = (lpos[a3 + 1] + lpos[b3 + 1] + lpos[c3 + 1]) / 3, cz = (lpos[a3 + 2] + lpos[b3 + 2] + lpos[c3 + 2]) / 3;
      var oi = (cx >= mx ? 1 : 0) | (cy >= my ? 2 : 0) | (cz >= mz ? 4 : 0), bit = 1 << oi, bucket = octs[oi];
      if (!(mask[a] & bit)) { mask[a] |= bit; bucket.push(lpos[a3], lpos[a3 + 1], lpos[a3 + 2]); }
      if (!(mask[b] & bit)) { mask[b] |= bit; bucket.push(lpos[b3], lpos[b3 + 1], lpos[b3 + 2]); }
      if (!(mask[c] & bit)) { mask[c] |= bit; bucket.push(lpos[c3], lpos[c3 + 1], lpos[c3 + 2]); }
    }
    if (idxs && idxs.length) { for (var g = 0; g < idxs.length; g++) { var arr = idxs[g]; for (var t = 0; t + 2 < arr.length; t += 3) { addTri(arr[t], arr[t + 1], arr[t + 2]); } } }
    else { for (var u = 0; u + 2 < nv; u += 3) { addTri(u, u + 1, u + 2); } }
    var out = [];
    if (!hasTri) { var h0 = makeHull(lpos, null, 96); if (h0) { out.push(h0); } return out; }
    for (var o = 0; o < 8; o++) { if (octs[o].length >= 9) { var h = makeHull(octs[o], null, 96); if (h) { out.push(h); } } }
    return out;
  }
  function buildLinkProxy(L, bin) {
    var isCol = (typeof L.collidable === "boolean") ? L.collidable : (L.collision !== false && !L.frame_only);
    if (!isCol) { return null; }
    var vo = L.vo || (L.visual_origin ? FK.origin(L.visual_origin) : FK.ident()), shapes = [], cols = L.collisions || [];
    for (var i = 0; i < cols.length; i++) {
      var c = cols[i];
      if (c.kind === "mesh") { var cp = c.verts || ((bin && typeof MeshDec !== "undefined" && c.pos) ? MeshDec.decodePos(bin, c) : null), hm = cp ? makeHull(cp, vo, 128) : null; if (hm) { shapes.push(hm); } }
      else if (c.kind === "box") { shapes.push(makeBox(c.center, c.size)); }
      else if (c.kind === "sphere") { shapes.push(makeSphere(c.center, c.size[0])); }
      else if (c.kind === "cylinder") { shapes.push(makeCylinder(c.center, c.axis, c.size[0], c.size[1])); }
      else if (c.kind === "capsule") { shapes.push(makeCapsule(c.center, c.axis, c.size[0], c.size[1])); }
    }
    if (!shapes.length) {
      if (L.pickVis && L.pickVis.pos) { shapes = visualOctantHulls(L.pickVis.pos, L.pickVis.idxs, vo); }
      else if (L.visual_mesh && bin && typeof MeshDec !== "undefined") {
        var vp = MeshDec.decodePos(bin, L.visual_mesh), idxType = L.visual_mesh.idx_type || "u32", idxs = [];
        (L.visual_groups || []).forEach(function (g) { idxs.push(MeshDec.decodeIdx(bin, g.idx, g.idx_type || idxType)); });
        shapes = visualOctantHulls(vp, idxs, vo);
      }
    }
    if (!shapes.length) { return null; }
    var lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (var s = 0; s < shapes.length; s++) { var sh = shapes[s]; for (var a = 0; a < 3; a++) { if (sh.lo[a] < lo[a]) { lo[a] = sh.lo[a]; } if (sh.hi[a] > hi[a]) { hi[a] = sh.hi[a]; } } }
    var ctr = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2])], rad = 0;
    for (var k = 0; k < shapes.length; k++) {
      var sk = shapes[k], dx = sk.center[0] - ctr[0], dy = sk.center[1] - ctr[1], dz = sk.center[2] - ctr[2], rk = Math.sqrt(dx * dx + dy * dy + dz * dz) + sk.radius;
      if (rk > rad) { rad = rk; }
    }
    return { shapes: shapes, center: ctr, radius: rad, lo: lo, hi: hi };
  }
  function prepareLinks(links, bin) { (links || []).forEach(function (L) { L.colProxy = buildLinkProxy(L, bin); }); return links; }
  function linksCollide(pa, Fa, pb, Fb, tol) {
    for (var i = 0; i < pa.shapes.length; i++) {
      var sa = pa.shapes[i], ca = applyPt(Fa, sa.center[0], sa.center[1], sa.center[2]), wa = null;
      for (var j = 0; j < pb.shapes.length; j++) {
        var sb = pb.shapes[j], cb = applyPt(Fb, sb.center[0], sb.center[1], sb.center[2]);
        var dx = ca[0] - cb[0], dy = ca[1] - cb[1], dz = ca[2] - cb[2], rs = sa.radius + sb.radius;
        if (dx * dx + dy * dy + dz * dz > rs * rs) { continue; }
        if (!wa) { wa = worldAabb(sa.lo, sa.hi, Fa); }
        if (!aabbOverlap(wa, worldAabb(sb.lo, sb.hi, Fb))) { continue; }
        if (gjkIntersect(sa, Fa, sb, Fb, tol)) { return true; }
      }
    }
    return false;
  }
  function detect(links, frames, excludeSet, restSet, eps) {
    var active = [], wCenters = [], wBoxes = [], excl = excludeSet || {}, rest = restSet || null;
    for (var i = 0; i < (links || []).length; i++) {
      var L = links[i], F = frames && frames[L.name];
      if (!F || !L.colProxy) { continue; }
      active.push({ L: L, F: F, P: L.colProxy });
      wCenters.push(applyPt(F, L.colProxy.center[0], L.colProxy.center[1], L.colProxy.center[2]));
      wBoxes.push(worldAabb(L.colProxy.lo, L.colProxy.hi, F));
    }
    var pairs = [], newPairs = [], restPairs = [], collidingLinks = new Set();
    for (var a = 0; a < active.length; a++) {
      var A = active[a], ca = wCenters[a], ba = wBoxes[a];
      for (var b = a + 1; b < active.length; b++) {
        var B = active[b], key = pairKey(A.L.name, B.L.name);
        if (excl[key]) { continue; }
        var cb = wCenters[b], dx = ca[0] - cb[0], dy = ca[1] - cb[1], dz = ca[2] - cb[2], rs = A.P.radius + B.P.radius;
        if (dx * dx + dy * dy + dz * dz > rs * rs || !aabbOverlap(ba, wBoxes[b])) { continue; }
        if (linksCollide(A.P, A.F, B.P, B.F, eps)) {
          var pair = A.L.name < B.L.name ? [A.L.name, B.L.name] : [B.L.name, A.L.name];
          pairs.push(pair); collidingLinks.add(pair[0]); collidingLinks.add(pair[1]);
          if (rest && rest[key]) { restPairs.push(pair); } else { newPairs.push(pair); }
        }
      }
    }
    pairs.sort(function (x, y) { return x[0] < y[0] ? -1 : (x[0] > y[0] ? 1 : (x[1] < y[1] ? -1 : (x[1] > y[1] ? 1 : 0))); });
    return { pairs: pairs, newPairs: newPairs, restPairs: restPairs, collidingLinks: collidingLinks };
  }
  function computeRestSet(links, frames, excludeSet) {
    var res = detect(links, frames, excludeSet, null, 5e-4), out = {};
    for (var i = 0; i < res.pairs.length; i++) { out[pairKey(res.pairs[i][0], res.pairs[i][1])] = true; }
    return out;
  }
  function formatStatus(res) {
    if (!res || !res.pairs || !res.pairs.length) { return "✓ 当前姿态无自碰撞"; }
    var shown = res.pairs.slice(0, 4).map(function (p) { return p[0] + " ↔ " + p[1]; }).join("、");
    if (res.pairs.length > 4) { shown += " 等"; }
    return "⚠️ 自碰撞 (" + res.pairs.length + " 对): " + shown;
  }
  return { pairKey: pairKey, buildExcludeSet: buildExcludeSet, worldAabb: worldAabb, aabbOverlap: aabbOverlap,
           makeBox: makeBox, makeSphere: makeSphere, makeCylinder: makeCylinder, makeCapsule: makeCapsule, makeHull: makeHull,
           supportLocal: supportLocal, gjkIntersect: gjkIntersect, buildLinkProxy: buildLinkProxy, prepareLinks: prepareLinks,
           detect: detect, computeRestSet: computeRestSet, formatStatus: formatStatus };
})();
// ==== COLLIDE-END ===="""

VIEWER_JS_LIMITS = r"""// ==== LIMITS-BEGIN ====
var LimitTuner = (function () {
  var DEG = 180 / Math.PI;
  function roundDisp(v) { var r = Math.round(v * 100) / 100; return r === 0 ? 0 : r; }
  function fmt1(v) { var r = Math.round(v * 10) / 10; return (r === 0 ? 0 : r).toFixed(1); }
  function fmtTomlNum(v) {
    var r = roundDisp(v);
    return Math.abs(r * 10 - Math.round(r * 10)) > 1e-6 ? String(Number(r.toFixed(2))) : (r === 0 ? 0 : r).toFixed(1);
  }
  function fmtDegSigned(v) { var r = Math.round(v * 10) / 10, z = r === 0 ? 0 : r; return (z > 0 ? "+" : "") + z.toFixed(1) + "°"; }
  function createState(joints) {
    var by = {}, map = {};
    (joints || []).forEach(function (j) { by[j.name] = j; });
    (joints || []).forEach(function (j) {
      if (!j || j.type === "fixed" || (j.mimic && by[j.mimic.joint])) { return; }
      var rot = j.type === "revolute" || j.type === "continuous", k = rot ? DEG : 1000;
      var origLocked = j.type !== "continuous" && !!j.limit;
      var lo = j.limit ? j.limit.lower : (rot ? -Math.PI : -0.1), hi = j.limit ? j.limit.upper : (rot ? Math.PI : 0.1);
      map[j.name] = {
        name: j.name, origType: j.type, type: j.type, rot: rot, k: k, unit: rot ? "°" : "mm",
        origLocked: origLocked, locked: origLocked, origLower: lo, origUpper: hi, lower: lo, upper: hi,
        effort: (j.limit && typeof j.limit.effort === "number") ? j.limit.effort : null,
        velKey: (j.limit && typeof j.limit.vel_key === "string") ? j.limit.vel_key : null,
        velVal: (j.limit && typeof j.limit.vel_val === "number") ? j.limit.vel_val : null,
        modified: false, converted: false
      };
    });
    return map;
  }
  function formatBadge(st) {
    if (!st || !st.locked) { return "无上下限 (continuous)"; }
    var lo = st.lower * st.k, hi = st.upper * st.k;
    if (st.rot) { return "[" + fmtDegSigned(lo) + ", " + fmtDegSigned(hi) + "]"; }
    return "[" + fmt1(lo) + " mm, " + fmt1(hi) + " mm]";
  }
  function applyAction(stateMap, jointName, act, curValSI) {
    var st = stateMap && stateMap[jointName];
    if (!st) { return null; }
    if (act === "reset") {
      st.type = st.origType; st.locked = st.origLocked; st.lower = st.origLower; st.upper = st.origUpper;
      st.modified = false; st.converted = false;
      return { state: st, note: "已重置 " + jointName + " 的限位", bumped: null };
    }
    if (act !== "lower" && act !== "upper") { return null; }
    var rawSI = (typeof curValSI === "number" && isFinite(curValSI)) ? curValSI : 0;
    var vDisp = roundDisp(rawSI * st.k), vSI = vDisp / st.k, bumped = null, note = "";
    if (!st.locked) {
      st.locked = true; st.type = "revolute"; st.converted = true;
      st.lower = st.origLower; st.upper = st.origUpper;
    }
    var uSuffix = st.rot ? "°" : " mm";
    if (act === "lower") {
      st.lower = vSI;
      if (vSI > st.upper + 1e-12) { st.upper = vSI; bumped = "upper"; note = "下限高于原上限，已同步上推上限"; }
      else { note = "已设 " + jointName + " 下限为 " + fmtTomlNum(vDisp) + uSuffix; }
    } else {
      st.upper = vSI;
      if (vSI < st.lower - 1e-12) { st.lower = vSI; bumped = "lower"; note = "上限低于原下限，已同步下推下限"; }
      else { note = "已设 " + jointName + " 上限为 " + fmtTomlNum(vDisp) + uSuffix; }
    }
    st.modified = st.converted || Math.abs(st.lower - st.origLower) > 1e-7 || Math.abs(st.upper - st.origUpper) > 1e-7;
    return { state: st, note: note, bumped: bumped };
  }
  function formatJointPatch(st) {
    var lo = fmtTomlNum(st.lower * st.k), hi = fmtTomlNum(st.upper * st.k);
    var fields = st.rot ? ("lower_deg = " + lo + ", upper_deg = " + hi) : ("lower_mm = " + lo + ", upper_mm = " + hi);
    if (st.effort !== null) { fields += ", effort = " + String(Number(st.effort.toFixed(4))); }
    if (st.velKey && st.velVal !== null) { fields += ", " + st.velKey + " = " + String(Number(st.velVal.toFixed(4))); }
    if (st.converted) {
      return "# [[joint]] name = " + JSON.stringify(st.name) + "（原 continuous 改为有限位 revolute）\ntype = \"revolute\"\nlimit = { " + fields + " }";
    }
    return "# [[joint]] name = " + JSON.stringify(st.name) + "\nlimit = { " + fields + " }";
  }
  function formatLimitToml(joints, stateMap) {
    var modList = [], boundedList = [];
    (joints || []).forEach(function (j) {
      var st = stateMap && stateMap[j.name];
      if (!st) { return; }
      if (st.modified) { modList.push(st); }
      if (st.locked) { boundedList.push(st); }
    });
    if (modList.length > 0) {
      return { toml: modList.map(formatJointPatch).join("\n\n") + "\n", modifiedCount: modList.length, totalCount: modList.length };
    }
    if (boundedList.length > 0) {
      return { toml: "# 当前未修改限位，以下为现有有限位关节配置\n" + boundedList.map(formatJointPatch).join("\n\n") + "\n",
               modifiedCount: 0, totalCount: boundedList.length };
    }
    return { toml: "# 当前模型没有有限位活动关节\n", modifiedCount: 0, totalCount: 0 };
  }
  return { roundDisp: roundDisp, fmtTomlNum: fmtTomlNum, createState: createState, formatBadge: formatBadge,
           applyAction: applyAction, formatJointPatch: formatJointPatch, formatLimitToml: formatLimitToml };
})();
// ==== LIMITS-END ===="""
