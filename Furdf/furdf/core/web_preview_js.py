"""网页 3D 检查工作台的内嵌纯 JS 模块与 WebGL1/WebGL2 交互脚本。只用标准库（零外部依赖）。

包含六个逻辑段：FK（3D 正运动学与 mimic 从动链）、Inflate（RFC 1950/1951 纯 JS zlib 解压回退）、
MeshDec（Uint16/Int8/Uint32 量化网格解包）、Workbench（朝向罗盘、相机反投影射线、刚体逆变换 + AABB +
Möller–Trumbore 射线拾取、[[pose]] TOML 片段生成）、SelfCollide（3D GJK 实时自碰撞检测）与查看器主循环。
"""
import importlib

__all__ = ["VIEWER_JS_FK", "VIEWER_JS_INFLATE", "VIEWER_JS_MESHDEC", "VIEWER_JS_WORKBENCH", "VIEWER_JS_COLLIDE", "VIEWER_JS_LIMITS", "VIEWER_JS", "_JS", "build_viewer_js"]

_COL_MOD = importlib.import_module(".web_preview_col_js", __package__ or "furdf.core")
VIEWER_JS_COLLIDE = _COL_MOD.VIEWER_JS_COLLIDE
VIEWER_JS_LIMITS = _COL_MOD.VIEWER_JS_LIMITS

VIEWER_JS_FK = r"""// ==== FK-BEGIN ====
var FK = (function () {
  function ident() { return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; }
  function mul(a, b) {
    var o = new Array(16);
    for (var c = 0; c < 4; c++) { for (var r = 0; r < 4; r++) { o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3]; } }
    return o;
  }
  function trans(x, y, z) { return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1]; }
  function rpy(r, p, y) {
    var cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return [cy * cp, sy * cp, -sp, 0, cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr, 0, cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr, 0, 0, 0, 0, 1];
  }
  function unit(v) { var n = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); return n > 0 ? [v[0] / n, v[1] / n, v[2] / n] : [0, 0, 1]; }
  function axisAngle(axis, q) {
    var k = unit(axis), x = k[0], y = k[1], z = k[2], c = Math.cos(q), s = Math.sin(q), u = 1 - c;
    return [c + x * x * u, y * x * u + z * s, z * x * u - y * s, 0, x * y * u - z * s, c + y * y * u, z * y * u + x * s, 0, x * z * u + y * s, y * z * u - x * s, c + z * z * u, 0, 0, 0, 0, 1];
  }
  function origin(j) { return mul(trans(j.xyz_m[0], j.xyz_m[1], j.xyz_m[2]), rpy(j.rpy_rad[0], j.rpy_rad[1], j.rpy_rad[2])); }
  function isRot(t) { return t === "revolute" || t === "continuous"; }
  function motion(j, v) { return isRot(j.type) ? axisAngle(j.axis || [0, 0, 1], v) : (j.type === "prismatic" ? (function (a) { return trans(a[0] * v, a[1] * v, a[2] * v); })(unit(j.axis || [0, 0, 1])) : ident()); }
  function values(joints, q) {
    var by = {}, out = {};
    joints.forEach(function (j) { by[j.name] = j; });
    function val(j, seen) {
      var m = j.mimic, master = m ? by[m.joint] : null;
      if (!master || seen.indexOf(j.name) >= 0) { var v = q[j.name]; return (typeof v === "number" && isFinite(v)) ? v : 0; }
      return m.multiplier * val(master, seen.concat([j.name])) + m.offset;
    }
    joints.forEach(function (j) { if (j.type !== "fixed") { out[j.name] = val(j, []); } });
    return out;
  }
  function forward(model, q) {
    var vals = values(model.joints, q), kids = {}, frames = {}, stack = [model.root];
    model.joints.forEach(function (j) { (kids[j.parent] = kids[j.parent] || []).push(j); });
    frames[model.root] = ident();
    while (stack.length) {
      var link = stack.pop();
      (kids[link] || []).forEach(function (j) {
        if (!frames[j.child]) { frames[j.child] = mul(mul(frames[link], origin(j)), motion(j, vals[j.name] || 0)); stack.push(j.child); }
      });
    }
    return { frames: frames, values: vals };
  }
  function apply(m, p) { return [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13], m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]]; }
  function dir(m, v) { return [m[0] * v[0] + m[4] * v[1] + m[8] * v[2], m[1] * v[0] + m[5] * v[1] + m[9] * v[2], m[2] * v[0] + m[6] * v[1] + m[10] * v[2]]; }
  return { ident: ident, mul: mul, trans: trans, rpy: rpy, unit: unit, axisAngle: axisAngle, origin: origin, isRot: isRot,
           motion: motion, values: values, forward: forward, apply: apply, dir: dir };
})();
// ==== FK-END ===="""

VIEWER_JS_INFLATE = r"""// ==== INFLATE-BEGIN ====
var Inflate = (function () {
  var LBASE = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
  var LEXT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
  var DBASE = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
  var DEXT = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];
  var ORDER = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
  function huff(lengths, n) {
    var count = new Uint16Array(16), offs = new Uint16Array(16), symbol = new Uint16Array(n), i;
    for (i = 0; i < n; i++) { count[lengths[i]]++; } count[0] = 0;
    for (i = 1; i < 16; i++) { offs[i] = offs[i - 1] + count[i - 1]; }
    for (i = 0; i < n; i++) { if (lengths[i]) { symbol[offs[lengths[i]]++] = i; } }
    return { count: count, symbol: symbol };
  }
  var FIXL, FIXD;
  (function () {
    var l = new Uint8Array(288), d = new Uint8Array(30), i;
    for (i = 0; i < 144; i++) { l[i] = 8; } for (; i < 256; i++) { l[i] = 9; } for (; i < 280; i++) { l[i] = 7; } for (; i < 288; i++) { l[i] = 8; }
    for (i = 0; i < 30; i++) { d[i] = 5; } FIXL = huff(l, 288); FIXD = huff(d, 30);
  })();
  function adler32(data) {
    var s1 = 1, s2 = 0, n = data.length, i = 0;
    while (i < n) { var end = Math.min(i + 5552, n); while (i < end) { s1 += data[i++]; s2 += s1; } s1 %= 65521; s2 %= 65521; }
    return ((s2 << 16) | s1) >>> 0;
  }
  function inflate(src) {
    if (src.length < 6 || (src[0] & 15) !== 8 || ((src[0] << 8) | src[1]) % 31 !== 0) { throw new Error("不是 zlib 数据"); }
    if (src[1] & 32) { throw new Error("不支持带预置字典的 zlib 数据"); }
    var pos = 2, buf = 0, cnt = 0, out = new Uint8Array(Math.max(64, (src.length - 6) * 4)), op = 0;
    function bits(n) {
      while (cnt < n) { if (pos >= src.length) { throw new Error("压缩数据不完整"); } buf |= src[pos++] << cnt; cnt += 8; }
      var v = buf & ((1 << n) - 1); buf >>>= n; cnt -= n; return v;
    }
    function room(n) { if (op + n > out.length) { var nb = new Uint8Array(Math.max(out.length * 2, op + n)); nb.set(out.subarray(0, op)); out = nb; } }
    function decode(h) {
      var code = 0, first = 0, index = 0, len, count;
      for (len = 1; len < 16; len++) {
        code |= bits(1); count = h.count[len];
        if (code - count < first) { return h.symbol[index + (code - first)]; }
        index += count; first = (first + count) << 1; code <<= 1;
      }
      throw new Error("压缩数据里有坏的霍夫曼码");
    }
    function codes(lc, dc) {
      for (;;) {
        var s = decode(lc);
        if (s < 256) { room(1); out[op++] = s; } else if (s === 256) { return; }
        else {
          s -= 257; if (s >= 29) { throw new Error("压缩数据里有坏的长度码"); }
          var len = LBASE[s] + bits(LEXT[s]), ds = decode(dc); if (ds >= 30) { throw new Error("压缩数据里有坏的距离码"); }
          var dist = DBASE[ds] + bits(DEXT[ds]); if (dist > op) { throw new Error("压缩数据里的距离超出范围"); }
          room(len); for (var i = 0; i < len; i++) { out[op] = out[op - dist]; op++; }
        }
      }
    }
    function dynamic() {
      var nlen = bits(5) + 257, ndist = bits(5) + 1, ncode = bits(4) + 4, lengths = new Uint8Array(320), i;
      if (nlen > 286 || ndist > 30) { throw new Error("压缩数据里的码表太长"); }
      for (i = 0; i < ncode; i++) { lengths[ORDER[i]] = bits(3); }
      var lc = huff(lengths, 19), idx = 0, total = nlen + ndist; lengths = new Uint8Array(320);
      while (idx < total) {
        var sym = decode(lc); if (sym < 16) { lengths[idx++] = sym; continue; }
        var len = 0, rep;
        if (sym === 16) { if (idx === 0) { throw new Error("压缩数据里的码表有误"); } len = lengths[idx - 1]; rep = 3 + bits(2); }
        else if (sym === 17) { rep = 3 + bits(3); } else { rep = 11 + bits(7); }
        if (idx + rep > total) { throw new Error("压缩数据里的码表有误"); }
        while (rep--) { lengths[idx++] = len; }
      }
      codes(huff(lengths.subarray(0, nlen), nlen), huff(lengths.subarray(nlen, total), ndist));
    }
    var last;
    do {
      last = bits(1); var type = bits(2);
      if (type === 0) {
        buf = 0; cnt = 0; if (pos + 4 > src.length) { throw new Error("压缩数据不完整"); }
        var n = src[pos] | (src[pos + 1] << 8), nn = src[pos + 2] | (src[pos + 3] << 8);
        if ((n ^ 0xffff) !== nn) { throw new Error("压缩数据里的原样块长度不对"); }
        pos += 4; if (pos + n > src.length) { throw new Error("压缩数据不完整"); }
        room(n); out.set(src.subarray(pos, pos + n), op); op += n; pos += n;
      } else if (type === 1) { codes(FIXL, FIXD); } else if (type === 2) { dynamic(); }
      else { throw new Error("压缩数据里有坏的块类型"); }
    } while (!last);
    pos -= (cnt >> 3); if (pos + 4 > src.length) { throw new Error("缺少 zlib 校验尾"); }
    var res = out.slice(0, op), want = ((src[pos] << 24) | (src[pos + 1] << 16) | (src[pos + 2] << 8) | src[pos + 3]) >>> 0;
    if (adler32(res) !== want) { throw new Error("zlib 校验和不符"); }
    return res;
  }
  function fromBase64(s) { var bin = atob(s), out = new Uint8Array(bin.length); for (var i = 0; i < bin.length; i++) { out[i] = bin.charCodeAt(i); } return out; }
  function inflateAsync(u8, forceJs) {
    if (!forceJs && typeof DecompressionStream === "function" && typeof Response === "function" && typeof Blob === "function") {
      try {
        var stream = new Blob([u8]).stream().pipeThrough(new DecompressionStream("deflate"));
        return new Response(stream).arrayBuffer().then(function (b) { return new Uint8Array(b); }, function () { return inflate(u8); });
      } catch (e) { /* 退回纯 JS */ }
    }
    return Promise.resolve().then(function () { return inflate(u8); });
  }
  return { inflate: inflate, inflateAsync: inflateAsync, fromBase64: fromBase64, adler32: adler32 };
})();
// ==== INFLATE-END ===="""

VIEWER_JS_MESHDEC = r"""// ==== MESHDEC-BEGIN ====
var MeshDec = (function () {
  function decodePos(bin, obj) {
    var ref = obj.pos;
    if (obj.pos_type === "u16" && obj.pos_min && obj.pos_scale) {
      var src = new Uint16Array(bin.buffer, bin.byteOffset + ref[0], ref[1]), out = new Float32Array(ref[1]);
      var m0 = obj.pos_min[0], m1 = obj.pos_min[1], m2 = obj.pos_min[2], s0 = obj.pos_scale[0], s1 = obj.pos_scale[1], s2 = obj.pos_scale[2];
      for (var i = 0; i < ref[1]; i += 3) { out[i] = m0 + src[i] * s0; out[i + 1] = m1 + src[i + 1] * s1; out[i + 2] = m2 + src[i + 2] * s2; }
      return out;
    }
    return new Float32Array(bin.buffer, bin.byteOffset + ref[0], ref[1]);
  }
  function decodeNrm(bin, obj) {
    var ref = obj.nrm;
    if (obj.nrm_type === "i8") {
      var src = new Int8Array(bin.buffer, bin.byteOffset + ref[0], ref[1]), out = new Float32Array(ref[1]);
      for (var i = 0; i < ref[1]; i += 3) {
        var x = src[i], y = src[i + 1], z = src[i + 2], l = Math.sqrt(x * x + y * y + z * z);
        if (l > 0) { var inv = 1 / l; out[i] = x * inv; out[i + 1] = y * inv; out[i + 2] = z * inv; } else { out[i] = 0; out[i + 1] = 0; out[i + 2] = 1; }
      }
      return out;
    }
    return new Float32Array(bin.buffer, bin.byteOffset + ref[0], ref[1]);
  }
  function decodeIdx(bin, ref, idxType) { return idxType === "u16" ? new Uint16Array(bin.buffer, bin.byteOffset + ref[0], ref[1]) : new Uint32Array(bin.buffer, bin.byteOffset + ref[0], ref[1]); }
  return { decodePos: decodePos, decodeNrm: decodeNrm, decodeIdx: decodeIdx };
})();
// ==== MESHDEC-END ===="""

VIEWER_JS_WORKBENCH = r"""// ==== WORKBENCH-BEGIN ====
var Workbench = (function () {
  function unprojectRay(clientX, clientY, rect, eye, target, up, fov, aspect) {
    var w = Math.max(1, rect.width), h = Math.max(1, rect.height), asp = (typeof aspect === "number" && aspect > 0) ? aspect : (w / h);
    var ndcX = ((clientX - rect.left) / w) * 2 - 1, ndcY = 1 - ((clientY - rect.top) / h) * 2, u0 = up || [0, 0, 1];
    var fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2], fl = Math.sqrt(fx * fx + fy * fy + fz * fz) || 1;
    fx /= fl; fy /= fl; fz /= fl;
    var sx = fy * u0[2] - fz * u0[1], sy = fz * u0[0] - fx * u0[2], sz = fx * u0[1] - fy * u0[0], sl = Math.sqrt(sx * sx + sy * sy + sz * sz);
    if (sl < 1e-12) { sx = 1; sy = 0; sz = 0; sl = 1; } sx /= sl; sy /= sl; sz /= sl;
    var ux = sy * fz - sz * fy, uy = sz * fx - sx * fz, uz = sx * fy - sy * fx, th = Math.tan(fov * 0.5), xc = ndcX * asp * th, yc = ndcY * th;
    var dx = fx + sx * xc + ux * yc, dy = fy + sy * xc + uy * yc, dz = fz + sz * xc + uz * yc, dl = Math.sqrt(dx * dx + dy * dy + dz * dz) || 1;
    return { orig: [eye[0], eye[1], eye[2]], dir: [dx / dl, dy / dl, dz / dl] };
  }
  function invRigidRay(M, orig, dir) {
    var px = orig[0] - M[12], py = orig[1] - M[13], pz = orig[2] - M[14];
    return { orig: [M[0] * px + M[1] * py + M[2] * pz, M[4] * px + M[5] * py + M[6] * pz, M[8] * px + M[9] * py + M[10] * pz],
             dir: [M[0] * dir[0] + M[1] * dir[1] + M[2] * dir[2], M[4] * dir[0] + M[5] * dir[1] + M[6] * dir[2], M[8] * dir[0] + M[9] * dir[1] + M[10] * dir[2]] };
  }
  function computeAabb(pos) {
    if (!pos || pos.length < 3) { return null; }
    var lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (var i = 0; i < pos.length; i += 3) {
      var x = pos[i], y = pos[i + 1], z = pos[i + 2];
      if (x < lo[0]) { lo[0] = x; } if (x > hi[0]) { hi[0] = x; } if (y < lo[1]) { lo[1] = y; } if (y > hi[1]) { hi[1] = y; } if (z < lo[2]) { lo[2] = z; } if (z > hi[2]) { hi[2] = z; }
    }
    return lo[0] <= hi[0] ? [lo, hi] : null;
  }
  function rayHitsAabb(orig, dir, aabb, maxT) {
    var tmin = 0, tmax = maxT, lo = aabb[0], hi = aabb[1];
    for (var a = 0; a < 3; a++) {
      var o = orig[a], d = dir[a], mn = lo[a] - 1e-6, mx = hi[a] + 1e-6;
      if (Math.abs(d) < 1e-12) { if (o < mn || o > mx) { return false; } }
      else { var inv = 1 / d, t1 = (mn - o) * inv, t2 = (mx - o) * inv; if (t1 > t2) { var tp = t1; t1 = t2; t2 = tp; } if (t1 > tmin) { tmin = t1; } if (t2 < tmax) { tmax = t2; } if (tmin > tmax) { return false; } }
    }
    return tmax >= 0;
  }
  function rayTri(ox, oy, oz, dx, dy, dz, ax, ay, az, bx, by, bz, cx, cy, cz, maxT) {
    var e1x = bx - ax, e1y = by - ay, e1z = bz - az, e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
    var px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x, det = e1x * px + e1y * py + e1z * pz;
    if (det > -1e-12 && det < 1e-12) { return -1; }
    var inv = 1 / det, tx = ox - ax, ty = oy - ay, tz = oz - az, u = (tx * px + ty * py + tz * pz) * inv;
    if (u < 0 || u > 1) { return -1; }
    var qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x, v = (dx * qx + dy * qy + dz * qz) * inv;
    if (v < 0 || u + v > 1) { return -1; }
    var t = (e2x * qx + e2y * qy + e2z * qz) * inv;
    return (t > 1e-5 && t < maxT) ? t : -1;
  }
  function rayMeshHit(orig, dir, pos, idxList, aabb, maxT) {
    if (!pos || !aabb || !rayHitsAabb(orig, dir, aabb, maxT)) { return -1; }
    var ox = orig[0], oy = orig[1], oz = orig[2], dx = dir[0], dy = dir[1], dz = dir[2], best = maxT, hit = false;
    if (idxList && idxList.length) {
      for (var g = 0; g < idxList.length; g++) {
        var idx = idxList[g];
        for (var i = 0; i + 2 < idx.length; i += 3) {
          var a = idx[i] * 3, b = idx[i + 1] * 3, c = idx[i + 2] * 3;
          var t = rayTri(ox, oy, oz, dx, dy, dz, pos[a], pos[a + 1], pos[a + 2], pos[b], pos[b + 1], pos[b + 2], pos[c], pos[c + 1], pos[c + 2], best);
          if (t > 0) { best = t; hit = true; }
        }
      }
    } else {
      for (var j = 0; j + 8 < pos.length; j += 9) {
        var t2 = rayTri(ox, oy, oz, dx, dy, dz, pos[j], pos[j + 1], pos[j + 2], pos[j + 3], pos[j + 4], pos[j + 5], pos[j + 6], pos[j + 7], pos[j + 8], best);
        if (t2 > 0) { best = t2; hit = true; }
      }
    }
    return hit ? best : -1;
  }
  function pickLink(links, frames, rayOrig, rayDir, showVisual, showColl) {
    if (!showVisual && !showColl) { return null; }
    var bestLink = null, bestT = Infinity;
    for (var i = 0; i < links.length; i++) {
      var L = links[i], F = frames[L.name]; if (!F) { continue; }
      if (showVisual && L.pickVis) {
        var lr = invRigidRay(L.vo ? FK.mul(F, L.vo) : F, rayOrig, rayDir);
        var t = rayMeshHit(lr.orig, lr.dir, L.pickVis.pos, L.pickVis.idxs, L.pickVis.aabb, bestT);
        if (t > 0 && t < bestT) { bestT = t; bestLink = L; }
      } else if (showColl && L.pickColl && L.pickColl.length) {
        for (var k = 0; k < L.pickColl.length; k++) {
          var pc = L.pickColl[k], lrc = invRigidRay((pc.design && L.vo) ? FK.mul(F, L.vo) : F, rayOrig, rayDir);
          var tc = rayMeshHit(lrc.orig, lrc.dir, pc.pos, null, pc.aabb, bestT);
          if (tc > 0 && tc < bestT) { bestT = tc; bestLink = L; }
        }
      }
    }
    return bestLink ? { link: bestLink, name: bestLink.name, distance: bestT } : null;
  }
  function projectPoint(VP, p, width, height) {
    var cx = VP[0] * p[0] + VP[4] * p[1] + VP[8] * p[2] + VP[12], cy = VP[1] * p[0] + VP[5] * p[1] + VP[9] * p[2] + VP[13];
    var cz = VP[2] * p[0] + VP[6] * p[1] + VP[10] * p[2] + VP[14], cw = VP[3] * p[0] + VP[7] * p[1] + VP[11] * p[2] + VP[15];
    if (cw <= 1e-5 || cz < -cw || cz > cw) { return { visible: false, x: 0, y: 0 }; }
    var nx = cx / cw, ny = cy / cw;
    if (Math.abs(nx) > 1.2 || Math.abs(ny) > 1.2) { return { visible: false, x: 0, y: 0 }; }
    return { visible: true, x: (nx * 0.5 + 0.5) * width, y: (0.5 - ny * 0.5) * height };
  }
  function compassSpec(sceneR, floorZ) {
    var z = floorZ + 0.0006, cR = Math.max(0.06, sceneR * 1.15);
    var xL = cR, yL = cR * 0.84, zL = cR * 0.66, w = cR * 0.022, hL = cR * 0.20, hW = cR * 0.11, tk = cR * 0.06;
    var xN = xL - hL * 0.68, xB = xL - hL, zTop = z + zL, ring = [], rn = 48, rr = cR * 0.72;
    var xTris = [0, -w, z, xN, -w, z, xN, w, z, 0, -w, z, xN, w, z, 0, w, z, xN, 0, z, xB, -hW, z, xL, 0, z, xN, 0, z, xL, 0, z, xB, hW, z];
    var xLines = [0, 0, z, xL, 0, z, xB, -hW, z, xL, 0, z, xL, 0, z, xB, hW, z];
    var yLines = [0, 0, z, 0, yL, z, -tk, yL, z, tk, yL, z, -tk * 0.6, yL * 0.5, z, tk * 0.6, yL * 0.5, z];
    var zLines = [0, 0, z, 0, 0, zTop, -tk * 0.6, 0, zTop, tk * 0.6, 0, zTop, 0, -tk * 0.6, zTop, 0, tk * 0.6, zTop];
    for (var i = 0; i < rn; i++) { var a0 = 2 * Math.PI * i / rn, a1 = 2 * Math.PI * (i + 1) / rn; ring.push(rr * Math.cos(a0), rr * Math.sin(a0), z, rr * Math.cos(a1), rr * Math.sin(a1), z); }
    return { z: z, radius: cR, xTris: xTris, xLines: xLines, yLines: yLines, zLines: zLines, ring: ring,
             tips: { x: [xL * 1.08, 0, z], y: [0, yL * 1.10, z], z: [0, 0, z + zL * 1.09] } };
  }
  function formatPoseToml(joints, q, poses, poseName) {
    var by = {}, used = {};
    (joints || []).forEach(function (j) { by[j.name] = j; });
    (poses || []).forEach(function (p) { if (p && p.name) { used[p.name] = true; } });
    var drivers = (joints || []).filter(function (j) { return j.type !== "fixed" && !(j.mimic && by[j.mimic.joint]); });
    var name = poseName || "custom_pose";
    if (!poseName && used[name]) { var idx = 2; while (used["custom_pose_" + idx]) { idx++; } name = "custom_pose_" + idx; }
    if (!drivers.length) { return "# 当前模型没有活动关节\n# [[pose]]\n# name = " + JSON.stringify(name) + "\n"; }
    var pairs = drivers.map(function (j) {
      var rot = j.type === "revolute" || j.type === "continuous", k = rot ? (180 / Math.PI) : 1000;
      var defV = j.limit ? Math.min(j.limit.upper, Math.max(j.limit.lower, 0)) : 0;
      var v = (q && typeof q[j.name] === "number" && isFinite(q[j.name])) ? q[j.name] : defV, val = Number((v * k).toFixed(2));
      if (j.limit) {
        var lo = j.limit.lower * k, hi = j.limit.upper * k;
        if (val < lo) { val = Math.ceil(lo * 100 - 1e-9) / 100; }
        if (val > hi) { val = Math.floor(hi * 100 + 1e-9) / 100; }
      }
      if (val === 0) { val = 0; }
      return (/^[A-Za-z0-9_-]+$/.test(j.name) ? j.name : JSON.stringify(j.name)) + " = " + String(Number(val.toFixed(2)));
    });
    return "[[pose]]\nname = " + JSON.stringify(name) + "\njoints = { " + pairs.join(", ") + " }\n";
  }
  return { unprojectRay: unprojectRay, invRigidRay: invRigidRay, computeAabb: computeAabb, rayHitsAabb: rayHitsAabb,
           rayTri: rayTri, rayMeshHit: rayMeshHit, pickLink: pickLink, projectPoint: projectPoint,
           compassSpec: compassSpec, formatPoseToml: formatPoseToml };
})();
// ==== WORKBENCH-END ===="""

_VIEWER_JS_HEAD = r"""(function () {
"use strict";
var $ = function (id) { return document.getElementById(id); };
var P = JSON.parse($("furdf-payload").textContent);
"""

_VIEWER_JS_RUNTIME = r"""// ---------------------------------------------------------------- 小工具与侧栏
function sub3(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function add3(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function scale3(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function dot3(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function cross3(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function basis(u) { u = FK.unit(u); var ref = Math.abs(u[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0], e2 = FK.unit(cross3(u, ref)); return [cross3(e2, u), e2, u]; }
function placeZ(p, d, sx, sy, sz) { var b = basis(d); return [b[0][0] * sx, b[0][1] * sx, b[0][2] * sx, 0, b[1][0] * sy, b[1][1] * sy, b[1][2] * sy, 0, b[2][0] * sz, b[2][1] * sz, b[2][2] * sz, 0, p[0], p[1], p[2], 1]; }
function normalMat3(m) {
  var a00 = m[0], a01 = m[4], a02 = m[8], a10 = m[1], a11 = m[5], a12 = m[9], a20 = m[2], a21 = m[6], a22 = m[10];
  var b01 = a22 * a11 - a12 * a21, b11 = -a22 * a10 + a12 * a20, b21 = a21 * a10 - a11 * a20, det = a00 * b01 + a01 * b11 + a02 * b21;
  if (Math.abs(det) < 1e-15) { return [1, 0, 0, 0, 1, 0, 0, 0, 1]; }
  var inv = 1 / det;
  return [b01 * inv, b11 * inv, b21 * inv, (-a22 * a01 + a02 * a21) * inv, (a22 * a00 - a02 * a20) * inv, (-a21 * a00 + a01 * a20) * inv,
          (a12 * a01 - a02 * a11) * inv, (-a12 * a00 + a02 * a10) * inv, (a11 * a00 - a01 * a10) * inv];
}
function fmt(v, nd) { var s = v.toFixed(nd); return (s.replace(/^-/, "").replace(/[0.]/g, "") === "") ? s.replace(/^-/, "") : s; }
function el(tag, cls, text) { var e = document.createElement(tag); if (cls) { e.className = cls; } if (text != null) { e.textContent = text; } return e; }
function attr(e, k, v) { if (e.setAttribute) { e.setAttribute(k, v); } e[k] = v; }
function say(t) { var m = $("msg"); m.textContent = t || ""; m.style.display = t ? "block" : "none"; }
var DEG = 180 / Math.PI, robot = P.robot || {}, joints = P.joints || [], links = P.links || [];
var jointBy = {}, linkBy = {}, JTYPE_ZH = { revolute: "转动", continuous: "连续转动", prismatic: "滑动", fixed: "固定" };
joints.forEach(function (j) { jointBy[j.name] = j; });
links.forEach(function (L) { linkBy[L.name] = L; });
var drivers = joints.filter(function (j) { return j.type !== "fixed" && !(j.mimic && jointBy[j.mimic.joint]); });
var followers = joints.filter(function (j) { return j.type !== "fixed" && j.mimic && jointBy[j.mimic.joint]; });
var q = {}, view = { color: robot.visual_colors === "links" ? "link" : "real", visual: true, coll: false, axes: true, marks: false, compass: true, selfColl: false };
var dirty = true, R = 0.3, groundZ = 0, activePose = null, selectedLink = null, flashedRow = null, meshesReady = false;
var excludeSet = SelfCollide.buildExcludeSet(P.collision_excludes, joints), restCollSet = {}, collState = null;
function refreshSelfColl(frames) {
  var pill = $("self-coll-status");
  if (!view.selfColl) { collState = null; if (pill) { pill.style.display = "none"; } return; }
  if (!meshesReady) { return; }
  collState = SelfCollide.detect(links, frames || FK.forward(P, q).frames, excludeSet, restCollSet);
  if (pill) { var hit = collState.pairs.length > 0; pill.style.display = "block"; pill.className = "coll-pill " + (hit ? "hit" : "ok"); pill.classList.toggle("hit", hit); pill.classList.toggle("ok", !hit); pill.textContent = SelfCollide.formatStatus(collState); }
}
$("title").textContent = robot.name || "robot"; document.title = (robot.name || "robot") + " · 3D 预览";
$("subtitle").textContent = (robot.generator || "Furdf") + " 生成 · 根 link：" + P.root + " · 单位：米 / 度";
var triCount = 0;
links.forEach(function (L) { (L.visual_groups || []).forEach(function (g) { triCount += g.triangles || 0; }); });
(function () {
  var s = $("stats");
  function stat(v, k) { var d = el("div", "stat"); d.appendChild(el("b", null, v)); d.appendChild(el("span", null, k)); s.appendChild(d); }
  stat(fmt(robot.total_mass_kg || 0, 3) + " kg", "总质量"); stat(String(links.length), "link");
  stat(String(drivers.length) + (followers.length ? " + " + followers.length : ""), "活动关节");
})();
$("corner").textContent = (triCount ? (triCount >= 10000 ? (triCount / 10000).toFixed(1) + " 万" : triCount) + " 个三角形 · " : "") + "点击模型检查 link · Z 轴朝上";
if ((P.warnings || []).length) { $("warns").textContent = "提示：\n" + P.warnings.join("\n"); }
function jointUnit(j) { return FK.isRot(j.type) ? { k: DEG, u: "°", step: 0.1, nd: 1 } : { k: 1000, u: "mm", step: 0.1, nd: 1 }; }
function jointRange(j) { return j.limit ? [j.limit.lower, j.limit.upper] : (FK.isRot(j.type) ? [-Math.PI, Math.PI] : [-0.1, 0.1]); }
var limStates = LimitTuner.createState(joints), sliders = {};
function activeRange(j) { var s = limStates[j.name]; return (s && s.locked) ? [s.lower, s.upper] : jointRange(j); }
function poseJointsView() { return joints.map(function (j) { var s = limStates[j.name]; return (s && s.modified) ? { name: j.name, type: s.type, mimic: j.mimic, limit: s.locked ? { lower: s.lower, upper: s.upper } : null } : j; }); }
function refreshPoseTomlIfOpen() { var box = $("pose-toml-box"); if (box && box.style.display === "block") { var txt = Workbench.formatPoseToml(poseJointsView(), q, P.poses), ta = $("pose-toml-text"); ta.value = txt; ta.textContent = txt; } }
function refreshLimitTomlIfOpen() { var box = $("limit-toml-box"); if (box && box.style.display === "block") { var txt = LimitTuner.formatLimitToml(joints, limStates).toml, ta = $("limit-toml-preview"); ta.value = txt; ta.textContent = txt; } }
function copyWithFallback(snippet, boxId, taId, stId, label, alsoLimSt) {
  var box = $(boxId), ta = $(taId), st = $(stId), fb = "已生成 " + label + "，请复制下方文本", ok = "已复制 " + label + " 到剪贴板";
  box.style.display = "block"; ta.value = snippet; ta.textContent = snippet; if (ta.select) { try { ta.select(); } catch (e) { /* ignore */ } }
  function put(msg) { st.textContent = msg; if (alsoLimSt) { $("limit-status").textContent = msg; } }
  if (typeof navigator !== "undefined" && navigator.clipboard && typeof navigator.clipboard.writeText === "function") {
    put("正在复制…");
    try { Promise.resolve(navigator.clipboard.writeText(snippet)).then(function () { put(ok); }, function () { put(fb); }); } catch (e) { put(fb); }
  } else { put(fb); }
}
function lockJointLimit(jName, act, optValSI) {
  var sl = sliders[jName], j = jointBy[jName]; if (!sl || !j) { return null; }
  if (typeof optValSI === "number" && isFinite(optValSI)) { q[jName] = Math.min(sl.origRg[1], Math.max(sl.origRg[0], optValSI)); }
  var res = LimitTuner.applyAction(limStates, jName, act, q[jName]); if (!res) { return null; }
  var st = res.state, u = sl.u, rgNow = activeRange(j);
  sl.range.min = String(LimitTuner.roundDisp((st.modified ? st.lower : sl.origRg[0]) * u.k));
  sl.range.max = String(LimitTuner.roundDisp((st.modified ? st.upper : sl.origRg[1]) * u.k));
  var v = Math.min(rgNow[1], Math.max(rgNow[0], q[jName])); q[jName] = v;
  sl.range.value = String(LimitTuner.roundDisp(v * u.k)); sl.num.value = fmt(v * u.k, u.nd);
  sl.badge.textContent = LimitTuner.formatBadge(st); sl.badge.classList.toggle("mod", st.modified);
  sl.row.classList.toggle("lim-mod", st.modified); sl.jtypeEl.textContent = st.converted ? "连续→转动" : (JTYPE_ZH[j.type] || j.type);
  sl.bRst.disabled = !st.modified; sl.bRst.style.display = st.modified ? "inline-block" : "none";
  $("limit-status").textContent = res.note;
  updateFollowers(); refreshPoseTomlIfOpen(); refreshLimitTomlIfOpen(); refreshSelfColl(); dirty = true;
  return { name: st.name, type: st.type, locked: st.locked, modified: st.modified, converted: st.converted, lower: st.lower, upper: st.upper,
           lowerDisp: LimitTuner.roundDisp(st.lower * u.k), upperDisp: LimitTuner.roundDisp(st.upper * u.k), badge: sl.badge.textContent, note: res.note, bumped: res.bumped };
}
drivers.forEach(function (j, idx) {
  var u = jointUnit(j), rg = jointRange(j), row = el("div", "jrow"), head = el("div", "jhead"), ctl = el("div", "jctl"), limBar = el("div", "jlim");
  var jtypeEl = el("span", "jtype", JTYPE_ZH[j.type] || j.type);
  head.appendChild(el("span", "jname", j.name)); head.appendChild(jtypeEl);
  var r = el("input"); r.type = "range"; r.min = String(LimitTuner.roundDisp(rg[0] * u.k)); r.max = String(LimitTuner.roundDisp(rg[1] * u.k)); r.step = String(u.step);
  var n = el("input"); n.type = "number"; n.step = String(u.step); n.min = r.min; n.max = r.max;
  var badge = el("span", "lim-badge", LimitTuner.formatBadge(limStates[j.name])); badge.id = "lim-badge-" + idx; attr(badge, "data-lim-badge", j.name);
  var bLo = el("button", "btn-lim", "设为下限"); bLo.type = "button"; attr(bLo, "data-lim-act", "lower"); attr(bLo, "data-joint", j.name);
  var bHi = el("button", "btn-lim", "设为上限"); bHi.type = "button"; attr(bHi, "data-lim-act", "upper"); attr(bHi, "data-joint", j.name);
  var bRst = el("button", "btn-lim btn-lim-rst", "↺"); bRst.type = "button"; bRst.title = "重置限位"; attr(bRst, "data-lim-act", "reset"); attr(bRst, "data-joint", j.name); bRst.disabled = true; bRst.style.display = "none";
  ctl.appendChild(r); ctl.appendChild(n); ctl.appendChild(el("span", "unit", u.u));
  limBar.appendChild(badge); limBar.appendChild(bLo); limBar.appendChild(bHi); limBar.appendChild(bRst);
  row.appendChild(head); row.appendChild(ctl); row.appendChild(limBar); $("joints").appendChild(row);
  function set(v, from) {
    if (!isFinite(v)) { return; }
    var lim = (from === n) ? rg : activeRange(j), v0 = v;
    v = Math.min(lim[1], Math.max(lim[0], v)); q[j.name] = v;
    if (from !== r || Math.abs(v - v0) > 1e-12) { r.value = String(LimitTuner.roundDisp(v * u.k)); }
    if (from !== n) { n.value = fmt(v * u.k, u.nd); }
    activePose = null; markPose(); updateFollowers(); refreshPoseTomlIfOpen(); refreshSelfColl(); dirty = true;
  }
  r.addEventListener("input", function () { set(parseFloat(r.value) / u.k, r); });
  n.addEventListener("change", function () { set(parseFloat(n.value) / u.k, n); n.value = fmt(q[j.name] * u.k, u.nd); });
  bLo.addEventListener("click", function () { lockJointLimit(j.name, "lower"); });
  bHi.addEventListener("click", function () { lockJointLimit(j.name, "upper"); });
  bRst.addEventListener("click", function () { lockJointLimit(j.name, "reset"); });
  sliders[j.name] = { set: set, range: r, num: n, u: u, row: row, origRg: rg, badge: badge, bLo: bLo, bHi: bHi, bRst: bRst, jtypeEl: jtypeEl };
});
if (!drivers.length) { $("joints").appendChild(el("div", "sub", "没有活动关节")); }
var followRows = {};
followers.forEach(function (j) {
  var d = el("div", "follow"), u = jointUnit(j), c = el("code", null, "");
  d.appendChild(el("span", null, j.name + " 跟随 " + j.mimic.joint + " ×" + fmt(j.mimic.multiplier, 4))); d.appendChild(c); $("follow").appendChild(d);
  followRows[j.name] = { code: c, u: u, row: d };
});
function updateFollowers() { var vals = FK.values(joints, q); followers.forEach(function (j) { var f = followRows[j.name]; f.code.textContent = fmt(vals[j.name] * f.u.k, f.u.nd) + " " + f.u.u; }); }
var poseButtons = [];
function applyPose(p) {
  drivers.forEach(function (j) { q[j.name] = 0; });
  if (p) { Object.keys(p.joints).forEach(function (k) { if (jointBy[k] && !(jointBy[k].mimic && jointBy[jointBy[k].mimic.joint])) { q[k] = p.joints[k]; } }); }
  drivers.forEach(function (j) {
    var s = sliders[j.name], rg = activeRange(j), v = Math.min(rg[1], Math.max(rg[0], q[j.name]));
    q[j.name] = v; s.range.value = String(v * s.u.k); s.num.value = fmt(v * s.u.k, s.u.nd);
  });
  activePose = p ? p.name : "__zero__"; markPose(); updateFollowers(); refreshPoseTomlIfOpen(); refreshSelfColl(); dirty = true;
}
function markPose() { poseButtons.forEach(function (b) { b.btn.classList.toggle("on", b.key === activePose); }); }
(function () {
  var box = $("poses"), z = el("button", null, "归零 (0)"); z.type = "button"; box.appendChild(z);
  z.addEventListener("click", function () { applyPose(null); }); poseButtons.push({ btn: z, key: "__zero__" });
  (P.poses || []).forEach(function (p) {
    var b = el("button", null, p.name + (p.default ? "（默认）" : "")); b.type = "button"; box.appendChild(b);
    b.addEventListener("click", function () { applyPose(p); }); poseButtons.push({ btn: b, key: p.name });
  });
})();
applyPose((P.poses || []).filter(function (p) { return p.default; })[0] || null);
$("btn-copy-pose").addEventListener("click", function () {
  copyWithFallback(Workbench.formatPoseToml(poseJointsView(), q, P.poses), "pose-toml-box", "pose-toml-text", "pose-copy-status", "[[pose]]", false);
});
$("pose-toml-close").addEventListener("click", function () { $("pose-toml-box").style.display = "none"; });
$("btn-copy-limits").addEventListener("click", function () {
  var out = LimitTuner.formatLimitToml(joints, limStates);
  var lbl = out.modifiedCount > 0 ? ("限位 TOML（" + out.modifiedCount + " 个已调关节）") : "当前有限位关节 TOML（尚未改动限位）";
  copyWithFallback(out.toml, "limit-toml-box", "limit-toml-preview", "limit-copy-status", lbl, true);
});
$("limit-toml-close").addEventListener("click", function () { $("limit-toml-box").style.display = "none"; });
if (typeof window !== "undefined") {
  window.__furdfLockJointLimit = lockJointLimit;
  window.__furdfBuildLimitToml = function () { return LimitTuner.formatLimitToml(joints, limStates).toml; };
  window.__furdfGetLimitState = function (jn) { return jn ? limStates[jn] : limStates; };
}
function focusJointControl(jName) {
  var j = jointBy[jName]; if (!j || j.type === "fixed") { return; }
  var sl = sliders[(j.mimic && sliders[j.mimic.joint]) ? j.mimic.joint : j.name], row = sl ? sl.row : (followRows[j.name] ? followRows[j.name].row : null);
  if (!row) { return; } if (flashedRow) { flashedRow.classList.remove("flash"); } flashedRow = row; row.classList.add("flash");
  if (row.scrollIntoView) { try { row.scrollIntoView({ behavior: "smooth", block: "center" }); } catch (e) { row.scrollIntoView(); } }
  if (sl && sl.range && sl.range.focus) { try { sl.range.focus(); } catch (e) { /* ignore */ } }
}
function selectLink(L) {
  selectedLink = L ? L.name : null; var card = $("link-inspector");
  if (!L) { card.style.display = "none"; dirty = true; return; }
  card.style.display = "block"; $("insp-name").textContent = L.name;
  var jBox = $("insp-joint"); jBox.textContent = ""; if (Array.isArray(jBox.children)) { jBox.children.length = 0; }
  var pj = L.parent_joint != null ? jointBy[L.parent_joint] : null;
  if (!pj) { jBox.textContent = L.name === P.root ? "根 link（无父关节）" : "无"; }
  else {
    jBox.appendChild(el("span", null, pj.name + "（" + (JTYPE_ZH[pj.type] || pj.type) + "）"));
    if (pj.type !== "fixed") { var jump = el("button", "insp-jump", "定位滑块"); jump.type = "button"; jump.addEventListener("click", function () { focusJointControl(pj.name); }); jBox.appendChild(jump); }
  }
  $("insp-mass").textContent = fmt(typeof L.mass === "number" ? L.mass : (L.inertial ? L.inertial.mass_kg : 0), 4) + " kg";
  $("insp-tris").textContent = String(typeof L.tris === "number" ? L.tris : (L.visual_mesh ? L.visual_mesh.triangles : 0));
  var pBox = $("insp-parts"); pBox.textContent = ""; if (Array.isArray(pBox.children)) { pBox.children.length = 0; }
  var parts = L.parts || [], pCount = typeof L.part_count === "number" ? L.part_count : parts.length;
  pBox.appendChild(el("div", "insp-pcount", "共 " + pCount + " 个零件"));
  if (parts.length) {
    var chips = el("div", "chips"); parts.forEach(function (lb) { chips.appendChild(el("span", "chip", lb)); });
    if (pCount > parts.length) { chips.appendChild(el("span", "chip more", "+" + (pCount - parts.length) + " 更多")); }
    pBox.appendChild(chips);
  }
  dirty = true;
}
$("inspector-close").addEventListener("click", function () { selectLink(null); });
function setColor(mode) { view.color = mode; $("col-real").classList.toggle("on", mode === "real"); $("col-link").classList.toggle("on", mode === "link"); dirty = true; }
$("col-real").addEventListener("click", function () { setColor("real"); }); $("col-link").addEventListener("click", function () { setColor("link"); });
setColor(view.color);
[["show-visual", "visual"], ["show-coll", "coll"], ["show-axes", "axes"], ["show-marks", "marks"], ["chk-compass", "compass"]].forEach(function (p) {
  var c = $(p[0]); view[p[1]] = !!c.checked; c.addEventListener("change", function () { view[p[1]] = !!c.checked; dirty = true; });
});
var cSelf = $("chk-self-coll"); if (cSelf.tagName === "div") { cSelf.checked = false; } view.selfColl = !!cSelf.checked;
cSelf.addEventListener("change", function () { view.selfColl = !!cSelf.checked; refreshSelfColl(); dirty = true; });
if (!links.some(function (L) { return !!L.visual_mesh; })) { $("lab-visual").classList.add("off"); $("lab-visual").appendChild(el("span", "sub", "（没有网格）")); }
if (!links.some(function (L) { return (L.collisions || []).length > 0; })) { $("show-coll").disabled = true; $("lab-coll").classList.add("off"); $("lab-coll").appendChild(el("span", "sub", "（没有碰撞体）")); }

// ---------------------------------------------------------------- WebGL
var canvas = $("gl"), gl = null, GL2 = false;
try { gl = canvas.getContext("webgl2", { antialias: true }); GL2 = !!gl; } catch (e) { gl = null; }
if (!gl) { try { gl = canvas.getContext("webgl", { antialias: true }) || canvas.getContext("experimental-webgl"); } catch (e) { gl = null; } }
if (!gl) { say("这个浏览器不支持 WebGL，看不了 3D 画面（关节和姿势列表照常可用）。请换新版 Chrome / Edge / Firefox / Safari 打开。"); return; }
var UINT = GL2 || !!gl.getExtension("OES_element_index_uint");
var PREC = "#ifdef GL_FRAGMENT_PRECISION_HIGH\nprecision highp float;\n#else\nprecision mediump float;\n#endif\n";
var VS_LIT = "attribute vec3 aPos;\nattribute vec3 aNrm;\nuniform mat4 uVP;\nuniform mat4 uM;\nuniform mat3 uN;\nvarying vec3 vW;\nvarying vec3 vN;\nvoid main() { vec4 w = uM * vec4(aPos, 1.0); vW = w.xyz; vN = normalize(uN * aNrm); gl_Position = uVP * w; }\n";
var FS_LIT = "uniform vec4 uColor;\nuniform vec3 uEye;\nuniform vec4 uHighlight;\nvarying vec3 vW;\nvarying vec3 vN;\nvoid main() {\n  vec3 n = normalize(vN), v = normalize(uEye - vW);\n  if (dot(n, v) < 0.0) { n = -n; }\n  vec3 l1 = normalize(vec3(0.45, 0.35, 0.82)), l2 = normalize(vec3(-0.6, -0.3, 0.4));\n  float d = 0.28 + 0.52 * max(dot(n, l1), 0.0) + 0.18 * max(dot(n, l2), 0.0) + 0.20 * max(dot(n, v), 0.0);\n  float s = pow(max(dot(n, normalize(l1 + v)), 0.0), 48.0) * 0.22;\n  vec3 col = uColor.rgb * d + vec3(s);\n  if (uHighlight.a > 0.0) {\n    float rim = pow(1.0 - max(dot(n, v), 0.0), 2.2);\n    col = mix(col, uHighlight.rgb, 0.34 * uHighlight.a) + uHighlight.rgb * (0.44 * rim * uHighlight.a);\n  }\n  gl_FragColor = vec4(col, uColor.a);\n}\n";
var VS_FLAT = "attribute vec3 aPos;\nuniform mat4 uVP;\nuniform mat4 uM;\nvoid main() { gl_Position = uVP * (uM * vec4(aPos, 1.0)); }\n";
var FS_FLAT = "uniform vec4 uColor;\nvoid main() { gl_FragColor = uColor; }\n";
function source(src, frag) {
  if (!GL2) { return frag ? PREC + src : src; }
  src = src.replace(/attribute /g, "in ").replace(/varying /g, frag ? "in " : "out ");
  return "#version 300 es\n" + (frag ? PREC + "out vec4 fragColor;\n" + src.replace(/gl_FragColor/g, "fragColor") : src);
}
function program(vs, fs) {
  function sh(type, src) {
    var s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) { throw new Error("着色器编译失败：" + gl.getShaderInfoLog(s)); }
    return s;
  }
  var p = gl.createProgram(); gl.attachShader(p, sh(gl.VERTEX_SHADER, source(vs, false))); gl.attachShader(p, sh(gl.FRAGMENT_SHADER, source(fs, true))); gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) { throw new Error("着色器链接失败：" + gl.getProgramInfoLog(p)); }
  return { p: p, aPos: gl.getAttribLocation(p, "aPos"), aNrm: gl.getAttribLocation(p, "aNrm"), uVP: gl.getUniformLocation(p, "uVP"), uM: gl.getUniformLocation(p, "uM"),
           uN: gl.getUniformLocation(p, "uN"), uColor: gl.getUniformLocation(p, "uColor"), uEye: gl.getUniformLocation(p, "uEye"), uHighlight: gl.getUniformLocation(p, "uHighlight") };
}
var LIT, FLAT, HI_ON = new Float32Array([1.0, 0.72, 0.22, 1.0]), HI_COL = new Float32Array([1.0, 0.2, 0.2, 0.78]), HI_COL_SEL = new Float32Array([1.0, 0.18, 0.18, 0.96]), HI_OFF = new Float32Array([0, 0, 0, 0]);
function linkHi(name) { var col = view.selfColl && collState && collState.collidingLinks.has(name), sel = name === selectedLink; return col ? (sel ? HI_COL_SEL : HI_COL) : (sel ? HI_ON : null); }
try { LIT = program(VS_LIT, FS_LIT); FLAT = program(VS_FLAT, FS_FLAT); } catch (e) { say(String(e.message || e)); return; }
function buffer(data) { var b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW); return b; }
function expand(arr, idx) { var out = new Float32Array(idx.length * 3); for (var i = 0; i < idx.length; i++) { var k = idx[i] * 3; out[i * 3] = arr[k]; out[i * 3 + 1] = arr[k + 1]; out[i * 3 + 2] = arr[k + 2]; } return out; }
function mesh(pos, nrm, idx, sharedPos, sharedNrm) {
  if (idx && !(idx instanceof Uint16Array) && !UINT && pos.length / 3 > 65535) { pos = expand(pos, idx); nrm = nrm ? expand(nrm, idx) : null; idx = null; sharedPos = null; sharedNrm = null; }
  var m = { vbo: sharedPos || buffer(pos), nbo: nrm ? (sharedNrm || buffer(nrm)) : null, ibo: null, n: 0, type: 0 };
  if (idx) {
    var ebuf = (idx instanceof Uint16Array) ? idx : (UINT ? idx : new Uint16Array(idx));
    m.ibo = gl.createBuffer(); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, m.ibo); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, ebuf, gl.STATIC_DRAW);
    m.n = ebuf.length; m.type = (ebuf instanceof Uint16Array) ? gl.UNSIGNED_SHORT : gl.UNSIGNED_INT;
  } else { m.n = pos.length / 3; }
  return m;
}
function lineMesh(pts) { return mesh(new Float32Array(pts), null, null); }
var curProg = null;
function use(pr, VP, eye) {
  curProg = pr; gl.useProgram(pr.p); gl.uniformMatrix4fv(pr.uVP, false, new Float32Array(VP));
  if (pr.uEye) { gl.uniform3fv(pr.uEye, new Float32Array(eye)); } if (pr.uHighlight) { gl.uniform4fv(pr.uHighlight, HI_OFF); }
}
function draw(m, M, color, mode, hi) {
  var pr = curProg; gl.uniformMatrix4fv(pr.uM, false, new Float32Array(M));
  if (pr.uN) { gl.uniformMatrix3fv(pr.uN, false, new Float32Array(normalMat3(M))); }
  if (pr.uHighlight) { gl.uniform4fv(pr.uHighlight, hi ? (hi === true ? HI_ON : hi) : HI_OFF); }
  gl.uniform4fv(pr.uColor, new Float32Array(color));
  gl.bindBuffer(gl.ARRAY_BUFFER, m.vbo); gl.enableVertexAttribArray(pr.aPos); gl.vertexAttribPointer(pr.aPos, 3, gl.FLOAT, false, 0, 0);
  if (pr.aNrm >= 0 && m.nbo) { gl.bindBuffer(gl.ARRAY_BUFFER, m.nbo); gl.enableVertexAttribArray(pr.aNrm); gl.vertexAttribPointer(pr.aNrm, 3, gl.FLOAT, false, 0, 0); }
  else if (pr.aNrm >= 0) { gl.disableVertexAttribArray(pr.aNrm); gl.vertexAttrib3f(pr.aNrm, 0, 0, 1); }
  if (m.ibo) { gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, m.ibo); gl.drawElements(mode, m.n, m.type, 0); } else { gl.drawArrays(mode, 0, m.n); }
}
function revolve(profile, seg, toLink, dirToLink) {
  var pos = [], nrm = [];
  function pt(r, z, j) { var a = 2 * Math.PI * j / seg; return toLink(r * Math.cos(a), r * Math.sin(a), z); }
  function nm(nr, nz, j) { var a = 2 * Math.PI * j / seg; return dirToLink(nr * Math.cos(a), nr * Math.sin(a), nz); }
  function push(p, n) { pos.push(p[0], p[1], p[2]); nrm.push(n[0], n[1], n[2]); }
  for (var i = 0; i + 1 < profile.length; i++) {
    var r0 = profile[i][0], z0 = profile[i][1], r1 = profile[i + 1][0], z1 = profile[i + 1][1];
    var dr = r1 - r0, dz = z1 - z0, dl = Math.sqrt(dr * dr + dz * dz) || 1, nr = dz / dl, nz = -dr / dl;
    for (var j = 0; j < seg; j++) {
      var a = pt(r0, z0, j), b = pt(r0, z0, j + 1), c = pt(r1, z1, j + 1), d = pt(r1, z1, j), na = nm(nr, nz, j), nb = nm(nr, nz, j + 1);
      if (r0 > 0) { push(a, na); push(b, nb); push(c, nb); } if (r1 > 0) { push(a, na); push(c, nb); push(d, na); }
    }
  }
  return { pos: new Float32Array(pos), nrm: new Float32Array(nrm) };
}
function arc(r0, z0, a0, a1, n) { var o = []; for (var i = 0; i <= n; i++) { var t = a0 + (a1 - a0) * i / n; o.push([r0 * Math.cos(t), z0 + r0 * Math.sin(t)]); } return o; }
function idLocal(x, y, z) { return [x, y, z]; }
var SPH_BUF = revolve(arc(1, 0, -Math.PI / 2, Math.PI / 2, 12), 24, idLocal, idLocal), CONE_BUF = revolve([[0, 0], [1, 0], [0, 1]], 20, idLocal, idLocal);
var sphereMesh = mesh(SPH_BUF.pos, SPH_BUF.nrm, null), coneMesh = mesh(CONE_BUF.pos, CONE_BUF.nrm, null);
function triWire(pos) {
  var lines = [];
  for (var i = 0; i + 8 < pos.length; i += 9) { lines.push(pos[i], pos[i + 1], pos[i + 2], pos[i + 3], pos[i + 4], pos[i + 5], pos[i + 3], pos[i + 4], pos[i + 5], pos[i + 6], pos[i + 7], pos[i + 8], pos[i + 6], pos[i + 7], pos[i + 8], pos[i], pos[i + 1], pos[i + 2]); }
  return lineMesh(lines);
}
function primitive(c) {
  var C = c.center, S = c.size, seg = c.seg || 36, hseg = c.hseg || 8;
  if (c.kind === "box") {
    var h = [S[0] / 2, S[1] / 2, S[2] / 2], pos = [], nrm = [], wire = [], ax = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (var a = 0; a < 3; a++) {
      for (var sgn = -1; sgn <= 1; sgn += 2) {
        var uI = (a + 1) % 3, vI = (a + 2) % 3; if (sgn < 0) { var t = uI; uI = vI; vI = t; }
        var fn = scale3(ax[a], sgn), ctr = add3(C, scale3(ax[a], sgn * h[a])), U = scale3(ax[uI], h[uI]), V = scale3(ax[vI], h[vI]);
        var p0 = sub3(sub3(ctr, U), V), p1 = sub3(add3(ctr, U), V), p2 = add3(add3(ctr, U), V), p3 = add3(sub3(ctr, U), V);
        pos.push(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], p2[0], p2[1], p2[2], p0[0], p0[1], p0[2], p2[0], p2[1], p2[2], p3[0], p3[1], p3[2]);
        for (var k = 0; k < 6; k++) { nrm.push(fn[0], fn[1], fn[2]); }
        wire.push(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], p1[0], p1[1], p1[2], p2[0], p2[1], p2[2], p2[0], p2[1], p2[2], p3[0], p3[1], p3[2], p3[0], p3[1], p3[2], p0[0], p0[1], p0[2]);
      }
    }
    var fPos = new Float32Array(pos); return { solid: mesh(fPos, new Float32Array(nrm), null), wire: lineMesh(wire), pos: fPos };
  }
  var b = basis(c.axis || [0, 0, 1]), r = S[0], wire2 = [], rev;
  function toLink(x, y, z) { return [C[0] + b[0][0] * x + b[1][0] * y + b[2][0] * z, C[1] + b[0][1] * x + b[1][1] * y + b[2][1] * z, C[2] + b[0][2] * x + b[1][2] * y + b[2][2] * z]; }
  function dirToLink(x, y, z) { return [b[0][0] * x + b[1][0] * y + b[2][0] * z, b[0][1] * x + b[1][1] * y + b[2][1] * z, b[0][2] * x + b[1][2] * y + b[2][2] * z]; }
  function addRing(z0) { for (var j = 0; j < seg; j++) { var a0 = 2 * Math.PI * j / seg, a1 = 2 * Math.PI * (j + 1) / seg, q0 = toLink(r * Math.cos(a0), r * Math.sin(a0), z0), q1 = toLink(r * Math.cos(a1), r * Math.sin(a1), z0); wire2.push(q0[0], q0[1], q0[2], q1[0], q1[1], q1[2]); } }
  if (c.kind === "sphere") {
    rev = revolve(arc(r, 0, -Math.PI / 2, Math.PI / 2, 16), seg, toLink, dirToLink); addRing(0);
    for (var j2 = 0; j2 < seg; j2++) {
      var u0 = 2 * Math.PI * j2 / seg, u1 = 2 * Math.PI * (j2 + 1) / seg;
      var xz0 = toLink(r * Math.cos(u0), 0, r * Math.sin(u0)), xz1 = toLink(r * Math.cos(u1), 0, r * Math.sin(u1)), yz0 = toLink(0, r * Math.cos(u0), r * Math.sin(u0)), yz1 = toLink(0, r * Math.cos(u1), r * Math.sin(u1));
      wire2.push(xz0[0], xz0[1], xz0[2], xz1[0], xz1[1], xz1[2], yz0[0], yz0[1], yz0[2], yz1[0], yz1[1], yz1[2]);
    }
  } else if (c.kind === "cylinder") {
    var hl = S[1] / 2; rev = revolve([[0, -hl], [r, -hl], [r, hl], [0, hl]], seg, toLink, dirToLink); addRing(-hl); addRing(hl);
    for (var m = 0; m < 4; m++) { var ang = Math.PI * m / 2, g0 = toLink(r * Math.cos(ang), r * Math.sin(ang), -hl), g1 = toLink(r * Math.cos(ang), r * Math.sin(ang), hl); wire2.push(g0[0], g0[1], g0[2], g1[0], g1[1], g1[2]); }
  } else {
    var hc = S[1]; rev = revolve(arc(r, -hc, -Math.PI / 2, 0, hseg).concat(arc(r, hc, 0, Math.PI / 2, hseg)), seg, toLink, dirToLink); addRing(-hc); addRing(hc);
    for (var m2 = 0; m2 < 4; m2++) { var ang2 = Math.PI * m2 / 2, h0 = toLink(r * Math.cos(ang2), r * Math.sin(ang2), -hc), h1 = toLink(r * Math.cos(ang2), r * Math.sin(ang2), hc); wire2.push(h0[0], h0[1], h0[2], h1[0], h1[1], h1[2]); }
  }
  return { solid: mesh(rev.pos, rev.nrm, null), wire: lineMesh(wire2), pos: rev.pos };
}
var bin = null;
function setupMeshes() {
  links.forEach(function (L) {
    L.vo = FK.origin(L.visual_origin); L.gpu = []; L.cgpu = []; L.box = null; L.pickVis = null; L.pickColl = [];
    if (L.visual_mesh && bin) {
      var pos = MeshDec.decodePos(bin, L.visual_mesh), nrm = MeshDec.decodeNrm(bin, L.visual_mesh);
      var idxType = L.visual_mesh.idx_type || "u32", canShare = UINT || idxType === "u16" || pos.length / 3 <= 65535;
      var sharedPos = canShare ? buffer(pos) : null, sharedNrm = canShare ? buffer(nrm) : null, idxs = [];
      L.visual_groups.forEach(function (g) { var idx = MeshDec.decodeIdx(bin, g.idx, g.idx_type || idxType); idxs.push(idx); L.gpu.push({ m: mesh(pos, nrm, idx, sharedPos, sharedNrm), rgba: g.rgba }); });
      L.pickVis = { pos: pos, idxs: idxs, aabb: Workbench.computeAabb(pos) };
      var lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity], vo = L.vo;
      for (var i = 0; i < pos.length; i += 3) {
        var x = pos[i], y = pos[i + 1], z = pos[i + 2];
        var px = vo[0] * x + vo[4] * y + vo[8] * z + vo[12], py = vo[1] * x + vo[5] * y + vo[9] * z + vo[13], pz = vo[2] * x + vo[6] * y + vo[10] * z + vo[14];
        if (px < lo[0]) { lo[0] = px; } if (px > hi[0]) { hi[0] = px; } if (py < lo[1]) { lo[1] = py; } if (py > hi[1]) { hi[1] = py; } if (pz < lo[2]) { lo[2] = pz; } if (pz > hi[2]) { hi[2] = pz; }
      }
      if (lo[0] <= hi[0]) { L.box = [lo, hi]; }
    }
    (L.collisions || []).forEach(function (c, ci) {
      if (c.kind === "mesh") {
        if (bin) { var cp = MeshDec.decodePos(bin, c), cn = MeshDec.decodeNrm(bin, c); L.cgpu.push({ m: mesh(cp, cn, null), w: triWire(cp), design: true, idx: ci }); L.pickColl.push({ pos: cp, aabb: Workbench.computeAabb(cp), design: true }); }
      } else { var pr = primitive(c); L.cgpu.push({ m: pr.solid, w: pr.wire, design: false, idx: ci }); L.pickColl.push({ pos: pr.pos, aabb: Workbench.computeAabb(pr.pos), design: false }); }
    });
  });
  SelfCollide.prepareLinks(links, bin); restCollSet = SelfCollide.computeRestSet(links, FK.forward(P, {}).frames, excludeSet); meshesReady = true; refreshSelfColl();
}

// ---------------------------------------------------------------- 相机、罗盘、辅助轴与绘制
var cam = { az: 0.6, el: 0.42, dist: 1, target: [0, 0, 0], fov: 40 * Math.PI / 180 };
function eyePos() { var ce = Math.cos(cam.el); return [cam.target[0] + cam.dist * ce * Math.cos(cam.az), cam.target[1] + cam.dist * ce * Math.sin(cam.az), cam.target[2] + cam.dist * Math.sin(cam.el)]; }
function lookAt(e, t) { var f = FK.unit(sub3(t, e)), s = FK.unit(cross3(f, [0, 0, 1])), u = cross3(s, f); return [s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0, -dot3(s, e), -dot3(u, e), dot3(f, e), 1]; }
function perspective(fovy, aspect, n, f) { var t = 1 / Math.tan(fovy / 2); return [t / aspect, 0, 0, 0, 0, t, 0, 0, 0, 0, (f + n) / (n - f), -1, 0, 0, 2 * f * n / (n - f), 0]; }
function bounds(frames) {
  var lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  function addp(p) { for (var a = 0; a < 3; a++) { lo[a] = Math.min(lo[a], p[a]); hi[a] = Math.max(hi[a], p[a]); } }
  links.forEach(function (L) {
    var F = frames[L.name]; if (!F) { return; }
    addp(FK.apply(F, [0, 0, 0]));
    if (L.box) { for (var i = 0; i < 8; i++) { addp(FK.apply(F, [L.box[i & 1][0], L.box[(i >> 1) & 1][1], L.box[(i >> 2) & 1][2]])); } }
  });
  if (!(lo[0] <= hi[0])) { lo = [-0.1, -0.1, -0.1]; hi = [0.1, 0.1, 0.1]; }
  return [lo, hi];
}
function resetView() {
  var b = bounds(FK.forward(P, q).frames), c = scale3(add3(b[0], b[1]), 0.5), rad = Math.max(0.03, 0.5 * Math.sqrt(dot3(sub3(b[1], b[0]), sub3(b[1], b[0]))));
  cam.target = c; cam.az = 0.6; cam.el = 0.42;
  var aspect = Math.max(0.3, canvas.clientWidth / Math.max(1, canvas.clientHeight));
  cam.dist = rad / Math.sin(Math.min(cam.fov / 2, Math.atan(Math.tan(cam.fov / 2) * aspect))) * 1.08; dirty = true;
}
$("reset").addEventListener("click", resetView);
var gizmos = [], grid = null, gridStep = 0.1, triad = null, rootTriad = null, markSize = 0.02, compass = null;
function plusLines(center, e1, e2, arm) { var a0 = sub3(center, scale3(e1, arm)), a1 = add3(center, scale3(e1, arm)), b0 = sub3(center, scale3(e2, arm)), b1 = add3(center, scale3(e2, arm)); return [a0[0], a0[1], a0[2], a1[0], a1[1], a1[2], b0[0], b0[1], b0[2], b1[0], b1[1], b1[2]]; }
function setupScene() {
  var f0 = FK.forward(P, q).frames, b = bounds(f0);
  R = Math.max(0.03, 0.5 * Math.sqrt(dot3(sub3(b[1], b[0]), sub3(b[1], b[0]))));
  groundZ = (typeof robot.ground_z_m === "number") ? robot.ground_z_m : b[0][2];
  var steps = [0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5];
  gridStep = steps.filter(function (s) { return 1.6 * R / s <= 12; })[0] || 5;
  var n = Math.ceil(1.6 * R / gridStep), pts = [], cx = Math.round(((b[0][0] + b[1][0]) / 2) / gridStep) * gridStep, cy = Math.round(((b[0][1] + b[1][1]) / 2) / gridStep) * gridStep;
  for (var i = -n; i <= n; i++) { pts.push(cx + i * gridStep, cy - n * gridStep, 0, cx + i * gridStep, cy + n * gridStep, 0, cx - n * gridStep, cy + i * gridStep, 0, cx + n * gridStep, cy + i * gridStep, 0); }
  grid = lineMesh(pts);
  var cs = Workbench.compassSpec(R, groundZ);
  compass = { xTris: lineMesh(cs.xTris), xLines: lineMesh(cs.xLines), yLines: lineMesh(cs.yLines), zLines: lineMesh(cs.zLines), ring: lineMesh(cs.ring), tips: cs.tips };
  var s = Math.max(0.012, Math.min(0.25, R * 0.16));
  joints.forEach(function (j) {
    if (j.type === "fixed") { return; }
    var a = FK.unit(j.axis || [0, 0, 1]), bb = basis(a), g = { j: j, s: s };
    if (FK.isRot(j.type)) {
      var r = s * 0.55, pts2 = [], N = 40, end = 1.35 * Math.PI, pAng = 1.62 * Math.PI, prev;
      for (var k = 0; k <= N; k++) { var t = end * k / N, p = add3(scale3(bb[0], r * Math.cos(t)), scale3(bb[1], r * Math.sin(t))); if (k) { pts2.push(prev[0], prev[1], prev[2], p[0], p[1], p[2]); } prev = p; }
      var erP = add3(scale3(bb[0], Math.cos(pAng)), scale3(bb[1], Math.sin(pAng))), etP = add3(scale3(bb[0], -Math.sin(pAng)), scale3(bb[1], Math.cos(pAng)));
      g.arc = lineMesh(pts2.concat(plusLines(scale3(erP, r), erP, etP, s * 0.09)));
      g.axis = lineMesh([-a[0] * s, -a[1] * s, -a[2] * s, a[0] * s * 1.1, a[1] * s * 1.1, a[2] * s * 1.1]);
      g.tipAt = add3(scale3(bb[0], r * Math.cos(end)), scale3(bb[1], r * Math.sin(end)));
      g.tipDir = add3(scale3(bb[0], -Math.sin(end)), scale3(bb[1], Math.cos(end))); g.headLen = s * 0.22; g.headRad = s * 0.08;
    } else {
      g.axis = lineMesh([0, 0, 0, a[0] * s * 1.1, a[1] * s * 1.1, a[2] * s * 1.1].concat(plusLines(scale3(a, s * 1.52), bb[0], a, s * 0.09)));
      g.tipAt = scale3(a, s * 1.1); g.tipDir = a; g.headLen = s * 0.24; g.headRad = s * 0.08;
      g.back = lineMesh([0, 0, 0, -a[0] * s * 0.4, -a[1] * s * 0.4, -a[2] * s * 0.4]);
    }
    gizmos.push(g);
  });
  var t = s * 0.6;
  triad = { x: lineMesh([0, 0, 0, t, 0, 0]), y: lineMesh([0, 0, 0, 0, t, 0]), z: lineMesh([0, 0, 0, 0, 0, t]) };
  rootTriad = { x: lineMesh([0, 0, 0, s * 1.5, 0, 0]), y: lineMesh([0, 0, 0, 0, s * 1.5, 0]), z: lineMesh([0, 0, 0, 0, 0, s * 1.5]) };
  markSize = s;
}
var ORANGE = [1.0, 0.604, 0.235, 1], CYAN = [0.22, 0.84, 0.91, 1], GOLD = [0.96, 0.77, 0.26, 1];
var CMP_X = [1.0, 0.353, 0.322, 1], CMP_Y = [0.243, 0.812, 0.557, 1], CMP_Z = [0.302, 0.639, 1.0, 1];
var COLL_PAL = [[1.0, 0.46, 0.20], [0.24, 0.82, 0.92], [0.62, 0.88, 0.28], [0.94, 0.42, 0.74], [0.58, 0.56, 0.98], [1.0, 0.76, 0.24]];
var SITE_COL = { touch: [0.29, 0.87, 0.5, 1], force: [0.96, 0.45, 0.71, 1], point: [0.38, 0.65, 0.98, 1] }, SENSOR_COL = [0.65, 0.55, 0.98, 1];
var picks = [], VPcur = null;
function updateCompassLabels(VP) {
  var wrap = $("compass-labels");
  if (!view.compass || !compass) { wrap.style.display = "none"; return; }
  wrap.style.display = "block";
  var w = Math.max(1, canvas.clientWidth || canvas.width), h = Math.max(1, canvas.clientHeight || canvas.height);
  [["cmp-x", compass.tips.x], ["cmp-y", compass.tips.y], ["cmp-z", compass.tips.z]].forEach(function (pair) {
    var badge = $(pair[0]), pr = Workbench.projectPoint(VP, pair[1], w, h);
    if (!pr.visible) { badge.style.display = "none"; return; }
    badge.style.display = "block"; badge.style.left = pr.x.toFixed(1) + "px"; badge.style.top = pr.y.toFixed(1) + "px";
  });
}
function resize() {
  var dpr = Math.min(window.devicePixelRatio || 1, 2), w = Math.max(1, Math.round(canvas.clientWidth * dpr)), h = Math.max(1, Math.round(canvas.clientHeight * dpr));
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
}
function render() {
  dirty = false; resize();
  gl.viewport(0, 0, canvas.width, canvas.height); gl.clearColor(0.071, 0.094, 0.122, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL); gl.depthMask(true); gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE);
  var st = FK.forward(P, q), F = st.frames, e = eyePos(), aspect = canvas.width / canvas.height;
  var VP = FK.mul(perspective(cam.fov, aspect, Math.max(1e-4, cam.dist * 0.01), cam.dist * 20 + R * 20), lookAt(e, cam.target));
  VPcur = VP; picks = [];
  use(FLAT, VP, e); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  draw(grid, FK.trans(0, 0, groundZ), [0.55, 0.65, 0.78, 0.16], gl.LINES);
  if (view.compass && compass) {
    var idM = FK.ident();
    draw(compass.ring, idM, [0.58, 0.68, 0.82, 0.28], gl.LINES); draw(compass.xTris, idM, [CMP_X[0], CMP_X[1], CMP_X[2], 0.92], gl.TRIANGLES);
    draw(compass.xLines, idM, CMP_X, gl.LINES); draw(compass.yLines, idM, CMP_Y, gl.LINES); draw(compass.zLines, idM, CMP_Z, gl.LINES);
  }
  gl.disable(gl.BLEND); updateCompassLabels(VP); use(LIT, VP, e);
  var later = [];
  if (view.visual) {
    links.forEach(function (L) {
      if (!F[L.name] || !L.gpu.length) { return; }
      var M = FK.mul(F[L.name], L.vo), hi = linkHi(L.name);
      L.gpu.forEach(function (g) { var c = view.color === "link" && L.palette_color ? L.palette_color : g.rgba; if (c[3] < 0.999) { later.push([g.m, M, c, hi]); } else { draw(g.m, M, c, gl.TRIANGLES, hi); } });
    });
  }
  gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
  later.forEach(function (x) { draw(x[0], x[1], x[2], gl.TRIANGLES, x[3]); });
  if (view.coll) {
    var alpha = view.visual ? 0.30 : 0.56;
    links.forEach(function (L) { if (!F[L.name]) { return; } var hi = linkHi(L.name); L.cgpu.forEach(function (c) { var rgb = COLL_PAL[c.idx % COLL_PAL.length]; draw(c.m, c.design ? FK.mul(F[L.name], L.vo) : F[L.name], [rgb[0], rgb[1], rgb[2], alpha], gl.TRIANGLES, hi); }); });
    use(FLAT, VP, e);
    links.forEach(function (L) { if (!F[L.name]) { return; } L.cgpu.forEach(function (c) { if (c.w) { var rgb = COLL_PAL[c.idx % COLL_PAL.length]; draw(c.w, c.design ? FK.mul(F[L.name], L.vo) : F[L.name], [rgb[0], rgb[1], rgb[2], view.visual ? 0.62 : 0.85], gl.LINES); } }); });
  }
  gl.depthMask(true); gl.disable(gl.BLEND); gl.disable(gl.DEPTH_TEST); use(FLAT, VP, e);
  draw(rootTriad.x, FK.ident(), [0.94, 0.33, 0.31, 1], gl.LINES); draw(rootTriad.y, FK.ident(), [0.4, 0.85, 0.35, 1], gl.LINES); draw(rootTriad.z, FK.ident(), [0.35, 0.6, 1.0, 1], gl.LINES);
  if (view.axes) {
    gizmos.forEach(function (g) {
      var M = F[g.j.child]; if (!M) { return; } var col = FK.isRot(g.j.type) ? ORANGE : CYAN;
      draw(g.axis, M, [col[0], col[1], col[2], 0.68], gl.LINES); if (g.arc) { draw(g.arc, M, col, gl.LINES); } if (g.back) { draw(g.back, M, [col[0], col[1], col[2], 0.38], gl.LINES); }
      picks.push({ p: FK.apply(M, [0, 0, 0]), r: 0, text: jointLabel(g.j, st.values[g.j.name]) });
    });
  }
  if (view.marks) { links.forEach(function (L) { var M = F[L.name]; if (M && L.frame_only) { draw(triad.x, M, [0.94, 0.33, 0.31, 1], gl.LINES); draw(triad.y, M, [0.4, 0.85, 0.35, 1], gl.LINES); draw(triad.z, M, [0.35, 0.6, 1.0, 1], gl.LINES); } }); }
  use(LIT, VP, e); gl.enable(gl.CULL_FACE); gl.cullFace(gl.BACK);
  if (view.axes) { gizmos.forEach(function (g) { var M = F[g.j.child]; if (M) { draw(coneMesh, FK.mul(M, placeZ(g.tipAt, g.tipDir, g.headRad, g.headRad, g.headLen)), FK.isRot(g.j.type) ? ORANGE : CYAN, gl.TRIANGLES); } }); }
  if (view.marks) {
    links.forEach(function (L) {
      var M = F[L.name]; if (!M) { return; }
      if (L.inertial && L.inertial.mass_kg > 0) {
        var p = FK.apply(M, L.inertial.com_m), r = markSize * 0.13; draw(sphereMesh, placeZ(p, [0, 0, 1], r, r, r), GOLD, gl.TRIANGLES);
        picks.push({ p: p, r: r, text: "质心 · " + L.name + "\n质量 " + fmt(L.inertial.mass_kg * 1000, 1) + " g" });
      }
      if (L.site_kind || L.sensor_type || L.is_imu) {
        var o = FK.apply(M, [0, 0, 0]), rr = L.site_kind ? L.site_radius_m : markSize * 0.1;
        draw(sphereMesh, placeZ(o, [0, 0, 1], rr, rr, rr), L.site_kind ? (SITE_COL[L.site_kind] || SITE_COL.point) : SENSOR_COL, gl.TRIANGLES);
        picks.push({ p: o, r: rr, text: L.site_kind ? ("感应点 · " + L.name + "（" + L.site_kind + "）\n半径 " + fmt(L.site_radius_m * 1000, 1) + " mm") : ("传感器 · " + L.name + (L.sensor_type ? "（" + L.sensor_type + "）" : L.is_imu ? "（IMU）" : "")) });
      }
    });
  }
  gl.disable(gl.CULL_FACE); gl.enable(gl.DEPTH_TEST);
}
function jointLabel(j, v) {
  var u = jointUnit(j), ls = limStates[j.name], t = "关节 · " + j.name + "（" + (ls ? ls.type : j.type) + "）\n当前 " + fmt((v || 0) * u.k, u.nd) + " " + u.u;
  if (ls && ls.locked) { t += "\n限位 " + fmt(ls.lower * u.k, 1) + " ~ " + fmt(ls.upper * u.k, 1) + " " + u.u; }
  else if (j.limit) { t += "\n限位 " + fmt(j.limit.lower * u.k, 1) + " ~ " + fmt(j.limit.upper * u.k, 1) + " " + u.u; }
  if (j.mimic) { t += "\n跟随 " + j.mimic.joint + " ×" + fmt(j.mimic.multiplier, 4); }
  return t + "\n" + (FK.isRot(j.type) ? "橙色弧箭头 (+) = 正方向（右手定则）" : "青色直箭头 (+) = 正方向");
}
function loop() { if (dirty) { try { render(); } catch (e) { say("画面出错：" + (e.message || e)); } } window.requestAnimationFrame(loop); }

// ---------------------------------------------------------------- 鼠标点击拾取、拖拽与启动
function pickAt(clientX, clientY) {
  var rect = canvas.getBoundingClientRect(), asp = (canvas.width && canvas.height) ? (canvas.width / canvas.height) : (rect.width / Math.max(1, rect.height));
  var ray = Workbench.unprojectRay(clientX, clientY, rect, eyePos(), cam.target, [0, 0, 1], cam.fov, asp);
  var hit = Workbench.pickLink(links, FK.forward(P, q).frames, ray.orig, ray.dir, view.visual, view.coll);
  selectLink(hit ? hit.link : null);
}
var drag = null;
canvas.addEventListener("contextmenu", function (ev) { ev.preventDefault(); });
canvas.addEventListener("pointerdown", function (ev) {
  drag = { x: ev.clientX, y: ev.clientY, downX: ev.clientX, downY: ev.clientY, travel: 0, btn: ev.button, pan: ev.button === 2 || ev.button === 1 || (ev.button === 0 && ev.shiftKey) };
  canvas.classList.add("drag"); $("tip").style.display = "none"; if (canvas.setPointerCapture) { try { canvas.setPointerCapture(ev.pointerId); } catch (e) { /* ignore */ } } ev.preventDefault();
});
function clearDrag() { drag = null; canvas.classList.remove("drag"); }
canvas.addEventListener("pointerup", function (ev) {
  if (!drag) { return; }
  var dEnd = Math.sqrt((ev.clientX - drag.downX) * (ev.clientX - drag.downX) + (ev.clientY - drag.downY) * (ev.clientY - drag.downY));
  var isClick = drag.btn === 0 && !drag.pan && Math.max(drag.travel, dEnd) < 5; clearDrag(); if (isClick) { pickAt(ev.clientX, ev.clientY); }
});
canvas.addEventListener("pointercancel", clearDrag);
canvas.addEventListener("pointermove", function (ev) {
  if (!drag) { hover(ev); return; }
  var d0 = Math.sqrt((ev.clientX - drag.downX) * (ev.clientX - drag.downX) + (ev.clientY - drag.downY) * (ev.clientY - drag.downY)); if (d0 > drag.travel) { drag.travel = d0; }
  var dx = ev.clientX - drag.x, dy = ev.clientY - drag.y; drag.x = ev.clientX; drag.y = ev.clientY;
  if (drag.pan) {
    var e = eyePos(), f = FK.unit(sub3(cam.target, e)), s = FK.unit(cross3(f, [0, 0, 1])), u = cross3(s, f), k = 2 * cam.dist * Math.tan(cam.fov / 2) / Math.max(1, canvas.clientHeight);
    cam.target = add3(cam.target, add3(scale3(s, -dx * k), scale3(u, dy * k)));
  } else { cam.az -= dx * 0.008; cam.el = Math.max(-1.55, Math.min(1.55, cam.el + dy * 0.008)); }
  dirty = true;
});
canvas.addEventListener("wheel", function (ev) {
  ev.preventDefault(); var d = ev.deltaY * (ev.deltaMode === 1 ? 16 : ev.deltaMode === 2 ? 400 : 1);
  cam.dist = Math.max(R * 0.02, Math.min(R * 60, cam.dist * Math.exp(d * 0.0015))); dirty = true;
}, { passive: false });
canvas.addEventListener("pointerleave", function () { $("tip").style.display = "none"; });
function hover(ev) {
  var tip = $("tip"), rect = canvas.getBoundingClientRect(), mx = ev.clientX - rect.left, my = ev.clientY - rect.top, best = null, bestD = 1e9;
  if (!VPcur) { return; }
  picks.forEach(function (p) {
    var v = VPcur, x = p.p[0], y = p.p[1], z = p.p[2], cw = v[3] * x + v[7] * y + v[11] * z + v[15]; if (cw <= 0) { return; }
    var sx = ((v[0] * x + v[4] * y + v[8] * z + v[12]) / cw * 0.5 + 0.5) * rect.width, sy = (0.5 - (v[1] * x + v[5] * y + v[9] * z + v[13]) / cw * 0.5) * rect.height;
    var pr = p.r * v[5] / cw * 0.5 * rect.height, d = Math.sqrt((sx - mx) * (sx - mx) + (sy - my) * (sy - my));
    if (d <= Math.max(9, pr) && d < bestD) { best = p; bestD = d; }
  });
  if (!best) { tip.style.display = "none"; return; }
  tip.textContent = best.text; tip.style.display = "block"; tip.style.left = Math.min(rect.width - tip.offsetWidth - 6, mx + 14) + "px"; tip.style.top = Math.min(rect.height - tip.offsetHeight - 6, my + 14) + "px";
}
if (typeof ResizeObserver === "function") { new ResizeObserver(function () { dirty = true; }).observe(canvas); }
window.addEventListener("resize", function () { dirty = true; });
function start() { setupMeshes(); setupScene(); resize(); resetView(); say(""); window.requestAnimationFrame(loop); }
var blob = P.blob || { raw_bytes: 0, data: "" };
if (!blob.raw_bytes) { start(); } else {
  say("正在解压网格…"); var packed;
  try { packed = Inflate.fromBase64(blob.data); } catch (e) { say("网格数据坏了：" + (e.message || e)); start(); return; }
  Inflate.inflateAsync(packed).then(function (raw) {
    if (raw.length !== blob.raw_bytes) { raw = Inflate.inflate(packed); }
    if (raw.length !== blob.raw_bytes) { throw new Error("长度不对"); }
    bin = raw.byteOffset % 4 ? raw.slice() : raw; start();
  }).catch(function (e) { bin = null; say("网格解压失败（" + (e.message || e) + "），只显示关节和标记"); start(); });
}
})();
"""


def build_viewer_js() -> str:
    """拼装完整的内联查看器 JS（含 FK / INFLATE / MESHDEC / WORKBENCH / COLLIDE / LIMITS 标记段与 WebGL1/WebGL2 渲染器）。"""
    return "\n".join((_VIEWER_JS_HEAD, VIEWER_JS_FK, "", VIEWER_JS_INFLATE, "", VIEWER_JS_MESHDEC, "", VIEWER_JS_WORKBENCH, "", VIEWER_JS_COLLIDE, "", VIEWER_JS_LIMITS, "", _VIEWER_JS_RUNTIME))


VIEWER_JS = build_viewer_js()
_JS = VIEWER_JS
