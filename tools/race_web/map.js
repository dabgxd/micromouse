/* Dựng bản đồ lượt 1 từ các khung quét SC của xe, tìm box và đối chiếu với map chuẩn (course.json).
 * Thuần tính toán, không đụng DOM: dùng được ở index.html và trang thử nghiệm.
 *
 * Khung quét (README.md): {seq, t (ms), x, y (mm), th (rad), r[5] (mm; -1 ngoài tầm, -2 không có số đo mới),
 * a[5] (tuổi số đo, ms)}. Mỗi số đo được gán vị trí xe tại thời điểm đo thật = t - tuổi - trễ cảm biến, nội suy
 * từ vị trí của các khung (xe chạy chậm, khung 10 Hz).
 *
 * Mô hình cảm biến (chép từ tools/hwtest_web, đã chạy tốt khi quét tay): cả nón dùng để xoá ô trống; vật cản chỉ
 * ghi ở phần giữa nón (ToF trả về vật gần nhất trong nón, ghi cả cung sẽ làm box bị nhoè); số đo ở mép vật (khoảng
 * cách nhảy so với số đo kề bên của cùng cảm biến) bị giảm độ tin. */
(function (root) {
  'use strict';

  const SM = { occ: 0.9, free: -0.25, occFrac: 0.35, freeFrac: 0.5, edgeW: 0.15 };
  const L_MIN = -4, L_MAX = 4.5, L_SHOW_OCC = 0.85;
  const RES = 10;          // mm mỗi ô
  const MARGIN = 150;      // lưới phủ biên sân thêm chừng này mm
  const FREE_MAX = 800;    // số đo "ngoài tầm": chỉ xoá ô trống tới chừng này mm
  const W_READ = 0.6;      // độ tin mỗi số đo khi quét lúc chạy (nhiều số đo gần nhau)
  const MATCH_MM = 70;     // box đo cách box chuẩn hơn chừng này thì không coi là cùng một box
  const OK_MM = 20;        // lệch nhỏ hơn: "khớp"

  /* ---------------- lưới ---------------- */
  function makeGrid(course) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const [x, y] of course.polygon) { x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y); }
    x0 -= MARGIN; y0 -= MARGIN; x1 += MARGIN; y1 += MARGIN;
    const W = Math.ceil((x1 - x0) / RES), H = Math.ceil((y1 - y0) / RES);
    return { res: RES, ox: x0, oy: y0, W, H, g: new Float32Array(W * H), st: new Uint32Array(W * H),
             os: new Uint32Array(W * H), rid: 0, n: 0 };
  }
  const cellIdx = (G, x, y) => {
    const cx = Math.floor((x - G.ox) / G.res), cy = Math.floor((y - G.oy) / G.res);
    return cx < 0 || cy < 0 || cx >= G.W || cy >= G.H ? -1 : cy * G.W + cx;
  };

  /* Ghi một số đo ToF (nón) vào lưới. r < 0 = ngoài tầm: chỉ xoá ô trống. w = độ tin. */
  function integrateReading(G, sx, sy, ang, r, w, fov, maxr) {
    const res = G.res, half = fov / 2;
    const hit = r > 25 && r <= maxr;
    const rr = hit ? r : (r < 0 || r > maxr) ? Math.min(maxr, FREE_MAX) : 0;
    if (!rr) return;
    const id = ++G.rid, g = G.g, st = G.st, os = G.os;
    const lfree = SM.free * w * (hit ? 1 : 0.5), fend = hit ? rr - res * 1.5 : rr, step = res * 0.7;
    const span = half * Math.max(SM.freeFrac, SM.occFrac), fh = half * SM.freeFrac + 1e-9;
    const n = Math.max(2, Math.ceil(2 * span * rr / res * 1.5));
    for (let k = 0; k <= n; k++) {
      const phi = -span + 2 * span * k / n, ca = Math.cos(ang + phi), sa = Math.sin(ang + phi);
      if (Math.abs(phi) <= fh) for (let d = 0; d < fend; d += step) {
        const i = cellIdx(G, sx + ca * d, sy + sa * d);
        if (i < 0) break;
        if (st[i] !== id) { st[i] = id; if (os[i] !== id) g[i] = Math.max(L_MIN, g[i] + lfree); }
      }
      const u = Math.abs(phi) / (half * SM.occFrac);
      if (hit && u <= 1) {
        const i = cellIdx(G, sx + ca * rr, sy + sa * rr);
        if (i >= 0 && os[i] !== id) { os[i] = id; g[i] = Math.min(L_MAX, g[i] + SM.occ * w * (1 - 0.5 * u * u)); }
      }
    }
    G.n++;
  }

  function sensorPose(course, p, i) {
    const m = course.tof.mount[i], c = Math.cos(p.th), s = Math.sin(p.th);
    return [p.x + m.x * c - m.y * s, p.y + m.x * s + m.y * c, p.th + m.a];
  }

  const wrapPi = a => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));

  /* Vị trí xe tại thời điểm t (ms), nội suy giữa các khung (đã sắp theo t). */
  function poseAt(fr, t) {
    if (!fr.length) return null;
    if (t <= fr[0].t) return fr[0];
    if (t >= fr[fr.length - 1].t) return fr[fr.length - 1];
    let lo = 0, hi = fr.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (fr[mid].t <= t) lo = mid; else hi = mid; }
    const a = fr[lo], b = fr[hi], u = (t - a.t) / Math.max(1, b.t - a.t);
    return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, th: a.th + wrapPi(b.th - a.th) * u };
  }

  /* Dựng lại toàn bộ lưới từ các khung (sắp theo seq). */
  function buildMap(course, frames) {
    const G = makeGrid(course);
    const fr = frames.filter(Boolean).slice().sort((a, b) => a.seq - b.seq);
    const lat = course.tof.latency_ms || 25, fov = course.tof.fov, maxr = course.tof.max_mm;
    // độ tin theo mép vật: mỗi cảm biến xét dãy số đo theo thời gian
    const wt = fr.map(() => [1, 1, 1, 1, 1]);
    for (let i = 0; i < 5; i++) {
      const idx = [];
      fr.forEach((f, k) => { if (f.r[i] !== -2) idx.push(k); });
      for (let j = 0; j < idx.length; j++) {
        const b = fr[idx[j]].r[i];
        if (b < 0) continue;
        const J = Math.max(30, 0.06 * b), jump = o => o < 0 || Math.abs(b - o) > J;
        if ((j > 0 && jump(fr[idx[j - 1]].r[i])) || (j < idx.length - 1 && jump(fr[idx[j + 1]].r[i]))) wt[idx[j]][i] = SM.edgeW;
      }
    }
    fr.forEach((f, k) => {
      for (let i = 0; i < 5; i++) {
        const r = f.r[i];
        if (r === -2) continue;
        const p = poseAt(fr, f.t - (f.a ? f.a[i] : 0) - lat);
        const [sx, sy, ang] = sensorPose(course, p, i);
        integrateReading(G, sx, sy, ang, r, W_READ * wt[k][i], fov, maxr);
      }
    });
    G.frames = fr;
    return G;
  }

  /* ---------------- tìm box 100 mm (khớp mẫu hình vuông song song trục sân) ---------------- */
  function detectBoxes(G, boxMm) {
    const { W, H, g, res } = G, half = Math.round(boxMm / 2 / res), n = W * H;
    const P = new Float32Array(n), F = new Float32Array(n), cand = new Uint8Array(n);
    for (let i = 0; i < n; i++) { const v = g[i]; P[i] = v > 0 ? Math.min(v, 3) : 0; F[i] = v < 0 ? Math.min(-v, 3) : 0; }
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) if (g[y * W + x] > L_SHOW_OCC)
      for (let dy = -half - 1; dy <= half + 1; dy++) for (let dx = -half - 1; dx <= half + 1; dx++) {
        const X = x + dx, Y = y + dy;
        if (X > half + 2 && Y > half + 2 && X < W - half - 2 && Y < H - half - 2) cand[Y * W + X] = 1;
      }
    const score = (X, Y) => { // tâm thử = góc ô (X, Y): box chiếm các cột X-half .. X+half-1
      const L = X - half, R = X + half - 1, B = Y - half, T = Y + half - 1;
      let s = 0, nOcc = 0;
      const edge = (i, j) => {
        const a = P[i] > P[j] ? P[i] : P[j];
        if (a > L_SHOW_OCC) { nOcc++; s += a; }
        s -= 1.5 * Math.min(F[i], F[j]);
      };
      for (let y = B; y <= T; y++) { edge(y * W + L - 1, y * W + L); edge(y * W + R + 1, y * W + R); }
      for (let x = L; x <= R; x++) { edge((B - 1) * W + x, B * W + x); edge((T + 1) * W + x, T * W + x); }
      for (let y = B + 2; y <= T - 2; y++) for (let x = L + 2; x <= R - 2; x++) { const i = y * W + x; s -= 0.6 * F[i] + (P[i] > 1.5 ? 0.4 * P[i] : 0); }
      return nOcc >= 4 ? s : -1e9;
    };
    const S = new Float32Array(n).fill(-1e9), list = [];
    for (let i = 0; i < n; i++) if (cand[i]) { const v = score(i % W, (i / W) | 0); S[i] = v; if (v >= 8) list.push(i); }
    list.sort((a, b) => S[b] - S[a]);
    const out = [];
    for (const i of list) {
      const X = i % W, Y = (i / W) | 0;
      let peak = true;
      for (let dy = -1; dy <= 1 && peak; dy++) for (let dx = -1; dx <= 1; dx++) if ((dx || dy) && S[i + dy * W + dx] > S[i]) { peak = false; break; }
      if (!peak) continue;
      const sub = (m, z, p) => { const d = m - 2 * z + p; return d < 0 ? Math.max(-0.5, Math.min(0.5, (m - p) / (2 * d))) : 0; };
      const fx = sub(S[i - 1], S[i], S[i + 1]), fy = sub(S[i - W], S[i], S[i + W]);
      const bx = G.ox + (X + fx) * res, by = G.oy + (Y + fy) * res;
      if (out.some(b => Math.abs(b.x - bx) < 95 && Math.abs(b.y - by) < 95)) continue; // box không chồng nhau
      out.push({ x: bx, y: by, s: S[i] });
    }
    return out;
  }

  function inPolygon(poly, x, y) {
    let c = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const [xi, yi] = poly[i], [xj, yj] = poly[j];
      if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) c = !c;
    }
    return c;
  }

  /* Phần xung quanh box chuẩn đã được quét tới: tỉ lệ ô trong vành 0..40 mm quanh mép box có số đo (|g| đáng kể),
   * và số ô "vật cản" sát mép box. */
  function coverage(G, b, h) {
    let seen = 0, tot = 0, occ = 0;
    for (let y = b.y - h - 40; y <= b.y + h + 40; y += G.res) for (let x = b.x - h - 40; x <= b.x + h + 40; x += G.res) {
      const dx = Math.max(Math.abs(x - b.x) - h, 0), dy = Math.max(Math.abs(y - b.y) - h, 0), d = Math.hypot(dx, dy);
      const inside = Math.abs(x - b.x) < h - 10 && Math.abs(y - b.y) < h - 10;
      if (inside) continue;
      const i = cellIdx(G, x, y);
      if (i < 0) continue;
      if (d <= 40) { tot++; if (Math.abs(G.g[i]) > 0.3) seen++; }
      if (d <= 15 && G.g[i] > L_SHOW_OCC) occ++;
    }
    return { frac: tot ? seen / tot : 0, occ };
  }

  /* Đối chiếu box đo được với box chuẩn: ghép tham lam theo khoảng cách (mỗi box dùng một lần). */
  function matchBoxes(course, G, det) {
    const h = course.box_mm / 2;
    const inField = det.filter(d => inPolygon(course.polygon, d.x, d.y));
    const pairs = [];
    course.static_boxes.forEach((b, bi) => inField.forEach((d, di) => {
      const dist = Math.hypot(d.x - b.x, d.y - b.y);
      if (dist <= MATCH_MM) pairs.push({ bi, di, dist });
    }));
    pairs.sort((a, b) => a.dist - b.dist);
    const usedB = new Set(), usedD = new Set(), match = {};
    for (const p of pairs) if (!usedB.has(p.bi) && !usedD.has(p.di)) { usedB.add(p.bi); usedD.add(p.di); match[p.bi] = p.di; }
    const rows = course.static_boxes.map((b, bi) => {
      const row = { id: b.id, x: b.x, y: b.y };
      if (bi in match) {
        const d = inField[match[bi]];
        Object.assign(row, { mx: d.x, my: d.y, dx: d.x - b.x, dy: d.y - b.y, d: Math.hypot(d.x - b.x, d.y - b.y), conf: d.s });
        row.status = row.d < OK_MM ? 'khop' : 'lech';
      } else {
        const c = coverage(G, b, h);
        row.cov = c.frac;
        row.status = c.occ >= 3 ? 'mot_phan' : c.frac >= 0.35 ? 'khong_thay' : 'chua_quet';
      }
      return row;
    });
    const extras = inField.filter((d, di) => !usedD.has(di)).map(d => ({ x: d.x, y: d.y, conf: d.s }));
    return { rows, extras };
  }

  /* ---------------- đo vị trí từng box chuẩn bằng mô hình tia ---------------- */
  /* Lúc chạy ngang qua, ToF thường chỉ thấy MỘT mặt box: khớp mẫu trên lưới khi đó đặt tâm lệch theo chiều sâu.
   * Ở đây, với mỗi box chuẩn, tìm tâm c (trong ±FIT_SPAN mm) sao cho khoảng cách dự đoán (raycast cả nón ToF tới box
   * tại c và các box chuẩn khác, như bộ phát hiện box trên xe) khớp nhất với số đo. Độ cong của hàm chi phí theo x,
   * y cho biết trục nào thật sự đo được (chỉ thấy mặt dưới -> chỉ đo được y). */
  const RAYS = 5, FIT_SPAN = 80, FIT_STEP = 8, FIT_FINE = 2, SIG_OBS = 20, FREE_RANGE = 900;

  function rayBox(ox, oy, dx, dy, cx, cy, h) {
    let tmin = -Infinity, tmax = Infinity;
    if (Math.abs(dx) < 1e-9) { if (ox < cx - h || ox > cx + h) return -1; }
    else { let t1 = (cx - h - ox) / dx, t2 = (cx + h - ox) / dx; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = t1; tmax = t2; }
    if (Math.abs(dy) < 1e-9) { if (oy < cy - h || oy > cy + h) return -1; }
    else { let t1 = (cy - h - oy) / dy, t2 = (cy + h - oy) / dy; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2); }
    if (tmax < tmin || tmax < 0) return -1;
    return tmin < 0 ? 0 : tmin;
  }

  /* Danh sách số đo (vị trí cảm biến, hướng các tia, khoảng cách) + 2 box chuẩn gần nhất mà mỗi tia trúng. */
  function readingsOf(course, G) {
    const fr = G.frames, lat = course.tof.latency_ms || 25, fov = course.tof.fov, h = course.box_mm / 2;
    const out = [];
    fr.forEach(f => {
      for (let i = 0; i < 5; i++) {
        const r = f.r[i];
        if (r === -2 || (r >= 0 && r <= 25)) continue;
        const [sx, sy, ang] = sensorPose(course, poseAt(fr, f.t - (f.a ? f.a[i] : 0) - lat), i);
        const rays = [];
        for (let k = 0; k < RAYS; k++) {
          const a = ang - fov / 2 + fov * k / (RAYS - 1), dx = Math.cos(a), dy = Math.sin(a);
          let t1 = Infinity, id1 = -1, t2 = Infinity;
          course.static_boxes.forEach((b, bi) => {
            const t = rayBox(sx, sy, dx, dy, b.x, b.y, h);
            if (t < 0) return;
            if (t < t1) { t2 = t1; t1 = t; id1 = bi; } else if (t < t2) t2 = t;
          });
          rays.push({ dx, dy, t1, id1, t2 });
        }
        out.push({ sx, sy, r, rays, w: 1 });
      }
    });
    return out;
  }

  function fitBox(course, R, bi) {
    const b = course.static_boxes[bi], h = course.box_mm / 2, reach = h * 1.5 + FIT_SPAN;
    // chỉ các số đo có nón đi qua gần box
    const near = R.filter(q => q.rays.some(ry => {
      const len = q.r > 0 ? q.r + 60 : course.tof.max_mm;
      const px = b.x - q.sx, py = b.y - q.sy, t = Math.max(0, Math.min(len, px * ry.dx + py * ry.dy));
      return Math.hypot(px - t * ry.dx, py - t * ry.dy) < reach;
    }));
    const cost = (cx, cy, none) => {
      let s = 0;
      for (const q of near) {
        let pred = Infinity;
        for (const ry of q.rays) {
          let t = ry.id1 === bi ? ry.t2 : ry.t1;
          if (!none) { const tb = rayBox(q.sx, q.sy, ry.dx, ry.dy, cx, cy, h); if (tb >= 0 && tb < t) t = tb; }
          if (t < pred) pred = t;
        }
        let e;
        if (q.r < 0) e = pred < FREE_RANGE ? (FREE_RANGE - pred) / 30 : 0;        // ngoài tầm: không được có vật gần
        else e = (q.r - Math.min(pred, course.tof.max_mm + 300)) / (0.03 * q.r + 8);
        s += q.w * Math.min(e * e, 9);
      }
      return s;
    };
    const row = { id: b.id, x: b.x, y: b.y, n: near.length };
    if (near.length < 3) { row.status = 'chua_quet'; return row; }
    let best = { c: Infinity, x: b.x, y: b.y };
    for (let ox = -FIT_SPAN; ox <= FIT_SPAN; ox += FIT_STEP) for (let oy = -FIT_SPAN; oy <= FIT_SPAN; oy += FIT_STEP) {
      const c = cost(b.x + ox, b.y + oy, false);
      if (c < best.c) best = { c, x: b.x + ox, y: b.y + oy };
    }
    const cx0 = best.x, cy0 = best.y;
    for (let ox = -FIT_STEP; ox <= FIT_STEP; ox += FIT_FINE) for (let oy = -FIT_STEP; oy <= FIT_STEP; oy += FIT_FINE) {
      const c = cost(cx0 + ox, cy0 + oy, false);
      if (c < best.c) best = { c, x: cx0 + ox, y: cy0 + oy };
    }
    const cNone = cost(0, 0, true), cStd = cost(b.x, b.y, false);
    // độ cong theo từng trục -> độ bất định (cost ~ tổng bình phương sai số chuẩn hoá: sigma = sqrt(2 / H))
    const d = 6, sig = (ex, ey) => {
      const H = (cost(best.x + ex * d, best.y + ey * d) + cost(best.x - ex * d, best.y - ey * d) - 2 * best.c) / (d * d);
      return H > 1e-6 ? Math.sqrt(2 / H) : Infinity;
    };
    row.sx = sig(1, 0), row.sy = sig(0, 1);
    row.support = cNone - best.c; // box ở chỗ đo được giải thích số đo tốt hơn bao nhiêu so với không có box
    if (row.support < 4) { row.status = cStd - cNone > 9 ? 'khong_thay' : 'chua_quet'; return row; }
    const obsX = row.sx <= SIG_OBS, obsY = row.sy <= SIG_OBS;
    row.mx = best.x, row.my = best.y;
    row.dx = obsX ? best.x - b.x : null;
    row.dy = obsY ? best.y - b.y : null;
    row.conf = Math.round(row.support);
    if (!obsX && !obsY) { row.status = 'mot_phan'; return row; }
    row.d = Math.hypot(row.dx || 0, row.dy || 0);
    row.edge = Math.abs(best.x - b.x) >= FIT_SPAN - FIT_STEP / 2 || Math.abs(best.y - b.y) >= FIT_SPAN - FIT_STEP / 2;
    row.status = row.d < OK_MM && !row.edge ? 'khop' : 'lech';
    return row;
  }

  function analyze(course, frames) {
    const G = buildMap(course, frames);
    const R = readingsOf(course, G);
    const rows = course.static_boxes.map((b, bi) => fitBox(course, R, bi));
    // vật lạ: box tìm được trên lưới, trong sân, cách mọi box chuẩn xa (không phải box chuẩn bị đo lệch)
    const det = detectBoxes(G, course.box_mm);
    const extras = det.filter(dd => inPolygon(course.polygon, dd.x, dd.y) &&
      course.static_boxes.every(b => Math.hypot(dd.x - b.x, dd.y - b.y) > 2 * course.box_mm))
      .map(dd => ({ x: dd.x, y: dd.y, conf: dd.s }));
    return { grid: G, detected: det, rows, extras };
  }

  /* Dòng SC -> khung. */
  function parseSC(p) {
    const v = p.slice(1).map(Number);
    if (v.length < 15 || v.some(Number.isNaN)) return null;
    return { seq: v[0], t: v[1], x: v[2], y: v[3], th: v[4] / 1000, r: v.slice(5, 10), a: v.slice(10, 15) };
  }

  const RaceMap = { analyze, buildMap, detectBoxes, matchBoxes, parseSC, inPolygon, L_SHOW_OCC, L_MIN, L_MAX, OK_MM, MATCH_MM };
  root.RaceMap = RaceMap;
})(typeof window !== 'undefined' ? window : globalThis);
