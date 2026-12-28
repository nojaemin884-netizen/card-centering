// 카드 외곽과 인쇄 테두리를 찾는 계산 모듈. 화면(DOM)에는 손대지 않는다.
// 이미지 형식은 {data: RGBA 배열, width, height}, 꼭짓점 순서는 좌상-우상-우하-좌하.
(function (root) {
  const CARD_W = 63, CARD_H = 88; // 포켓몬·원피스 공통 규격(mm)
  const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
  const dist = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]);
  const median = a => { const s = Array.from(a).sort((x, y) => x - y); return s.length ? s[s.length >> 1] : 0; };

  // ---------- 기하 ----------
  // src 네 점을 dst 네 점으로 보내는 원근 변환
  function homography(src, dst) {
    const A = [];
    for (let i = 0; i < 4; i++) {
      const [x, y] = src[i], [u, v] = dst[i];
      A.push([x, y, 1, 0, 0, 0, -u * x, -u * y, u], [0, 0, 0, x, y, 1, -v * x, -v * y, v]);
    }
    for (let c = 0; c < 8; c++) {
      let p = c;
      for (let r = c + 1; r < 8; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
      [A[c], A[p]] = [A[p], A[c]];
      if (Math.abs(A[c][c]) < 1e-12) return null;
      for (let r = 0; r < 8; r++) {
        if (r === c) continue;
        const f = A[r][c] / A[c][c];
        for (let k = c; k < 9; k++) A[r][k] -= f * A[c][k];
      }
    }
    return A.map((r, i) => r[8] / r[i]).concat(1);
  }
  const project = (H, x, y) => {
    const w = H[6] * x + H[7] * y + H[8];
    return [(H[0] * x + H[1] * y + H[2]) / w, (H[3] * x + H[4] * y + H[5]) / w];
  };

  // 점들에 직선을 맞춘다. 튀는 점은 RANSAC으로 버린다. 결과: {p, d, inliers, res}
  function fitLine(pts, tol) {
    if (pts.length < 6) return null;
    let best = null, bestN = -1, seed = 7;
    const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    for (let k = 0; k < 80; k++) {
      const a = pts[(rnd() * pts.length) | 0], b = pts[(rnd() * pts.length) | 0], L = dist(a, b);
      if (L < 1e-6) continue;
      const nx = -(b[1] - a[1]) / L, ny = (b[0] - a[0]) / L;
      let n = 0;
      for (const p of pts) if (Math.abs((p[0] - a[0]) * nx + (p[1] - a[1]) * ny) < tol) n++;
      if (n > bestN) { bestN = n; best = { p: a, nx, ny }; }
    }
    if (!best) return null;
    let inl = [], line = null;
    for (let it = 0; it < 4; it++) {
      inl = pts.filter(p => Math.abs((p[0] - best.p[0]) * best.nx + (p[1] - best.p[1]) * best.ny) < tol);
      if (inl.length < 4) return null;
      let mx = 0, my = 0;
      for (const p of inl) { mx += p[0]; my += p[1]; }
      mx /= inl.length; my /= inl.length;
      let xx = 0, xy = 0, yy = 0;
      for (const p of inl) { const u = p[0] - mx, v = p[1] - my; xx += u * u; xy += u * v; yy += v * v; }
      const th = 0.5 * Math.atan2(2 * xy, xx - yy), d = [Math.cos(th), Math.sin(th)];
      line = { p: [mx, my], d };
      best = { p: line.p, nx: -d[1], ny: d[0] };
    }
    let s = 0;
    for (const p of inl) s += ((p[0] - best.p[0]) * best.nx + (p[1] - best.p[1]) * best.ny) ** 2;
    return { p: line.p, d: line.d, inliers: inl.length / pts.length, res: Math.sqrt(s / inl.length) };
  }
  function meet(a, b) {
    const den = a.d[0] * b.d[1] - a.d[1] * b.d[0];
    if (Math.abs(den) < 1e-6) return null;
    const t = ((b.p[0] - a.p[0]) * b.d[1] - (b.p[1] - a.p[1]) * b.d[0]) / den;
    return [a.p[0] + a.d[0] * t, a.p[1] + a.d[1] * t];
  }
  // 시계 방향, 좌상부터. 가로로 누운 카드는 긴 변이 세로가 되게 돌린다.
  function orderQuad(q) {
    const cx = q.reduce((s, p) => s + p[0], 0) / 4, cy = q.reduce((s, p) => s + p[1], 0) / 4;
    let o = q.slice().sort((a, b) => Math.atan2(a[1] - cy, a[0] - cx) - Math.atan2(b[1] - cy, b[0] - cx));
    let i0 = 0;
    for (let i = 1; i < 4; i++) if (o[i][0] + o[i][1] < o[i0][0] + o[i0][1]) i0 = i;
    o = o.slice(i0).concat(o.slice(0, i0));
    if (dist(o[0], o[1]) + dist(o[2], o[3]) > dist(o[1], o[2]) + dist(o[3], o[0])) o = [o[3], o[0], o[1], o[2]];
    return o;
  }
  const quadArea = q => Math.abs(q.reduce((s, p, i) => { const n = q[(i + 1) % 4]; return s + p[0] * n[1] - n[0] * p[1]; }, 0)) / 2;

  // ---------- 카드 찾기(작은 이미지) ----------
  function smooth(im) {
    const { width: w, height: h, data: d } = im, out = new Float32Array(w * h * 3);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let r = 0, g = 0, b = 0, n = 0;
      for (let j = y ? -1 : 0; j <= (y < h - 1 ? 1 : 0); j++) for (let i = x ? -1 : 0; i <= (x < w - 1 ? 1 : 0); i++) {
        const k = ((y + j) * w + x + i) * 4; r += d[k]; g += d[k + 1]; b += d[k + 2]; n++;
      }
      const o = (y * w + x) * 3; out[o] = r / n; out[o + 1] = g / n; out[o + 2] = b / n;
    }
    return out;
  }
  // 사진 가장자리 띠에서 바탕색을 몇 가지로 추린다
  function backgroundColors(px, w, h) {
    const band = Math.max(2, Math.round(Math.min(w, h) * 0.02)), cl = [];
    let total = 0;
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      if (x >= band && x < w - band && y >= band && y < h - band) { x = w - band - 1; continue; }
      const o = (y * w + x) * 3, c = [px[o], px[o + 1], px[o + 2]];
      total++;
      let hit = null;
      for (const k of cl) if (Math.max(Math.abs(k.c[0] - c[0]), Math.abs(k.c[1] - c[1]), Math.abs(k.c[2] - c[2])) < 24) { hit = k; break; }
      if (hit) { hit.n++; for (let i = 0; i < 3; i++) hit.c[i] += (c[i] - hit.c[i]) / hit.n; }
      else if (cl.length < 24) cl.push({ c, n: 1 });
    }
    cl.sort((a, b) => b.n - a.n);
    return cl.filter((k, i) => i === 0 || k.n > total * 0.07).slice(0, 5).map(k => k.c);
  }
  function hull(pts) {
    pts.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const half = ps => { const s = []; for (const p of ps) { while (s.length > 1 && cr(s[s.length - 2], s[s.length - 1], p) <= 0) s.pop(); s.push(p); } s.pop(); return s; };
    return half(pts).concat(half(pts.slice().reverse()));
  }
  function minRectAngle(hp) {
    let best = Infinity, ang = 0;
    for (let i = 0; i < hp.length; i++) {
      const a = hp[i], b = hp[(i + 1) % hp.length], th = Math.atan2(b[1] - a[1], b[0] - a[0]), c = Math.cos(th), s = Math.sin(th);
      let u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
      for (const p of hp) {
        const u = p[0] * c + p[1] * s, v = -p[0] * s + p[1] * c;
        if (u < u0) u0 = u; if (u > u1) u1 = u; if (v < v0) v0 = v; if (v > v1) v1 = v;
      }
      const ar = (u1 - u0) * (v1 - v0);
      if (ar < best) { best = ar; ang = th; }
    }
    return ang;
  }
  function findCard(im) {
    const { width: w, height: h } = im, n = w * h, px = smooth(im), bg = backgroundColors(px, w, h);
    const dm = new Float32Array(n);
    for (let i = 0, o = 0; i < n; i++, o += 3) {
      let m = 1e9;
      for (const c of bg) { const e = Math.max(Math.abs(px[o] - c[0]), Math.abs(px[o + 1] - c[1]), Math.abs(px[o + 2] - c[2])); if (e < m) m = e; }
      dm[i] = m;
    }
    let best = null;
    const stack = new Int32Array(n);
    for (const T of [11, 17, 26, 40]) {
      // 1 = 바탕. 가장자리에서 번져 들어간다.
      const mark = new Uint8Array(n);
      let sp = 0;
      const seed = i => { if (!mark[i] && dm[i] < T) { mark[i] = 1; stack[sp++] = i; } };
      for (let x = 0; x < w; x++) { seed(x); seed((h - 1) * w + x); }
      for (let y = 0; y < h; y++) { seed(y * w); seed(y * w + w - 1); }
      while (sp) {
        const i = stack[--sp], x = i % w;
        for (const j of [x ? i - 1 : -1, x < w - 1 ? i + 1 : -1, i - w, i + w]) {
          if (j < 0 || j >= n || mark[j]) continue;
          const a = i * 3, b = j * 3;
          const step = Math.max(Math.abs(px[a] - px[b]), Math.abs(px[a + 1] - px[b + 1]), Math.abs(px[a + 2] - px[b + 2]));
          if (dm[j] < T || (step < 3.5 && dm[j] < T * 2.2)) { mark[j] = 1; stack[sp++] = j; }
        }
      }
      // 얇은 잡티 제거 후 가장 큰 덩어리
      const solid = new Uint8Array(n);
      for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
        const i = y * w + x;
        if (!mark[i] && !mark[i - 1] && !mark[i + 1] && !mark[i - w] && !mark[i + w]) solid[i] = 1;
      }
      let top = null;
      for (let s = 0; s < n; s++) {
        if (solid[s] !== 1) continue;
        const from = sp = 0, list = [];
        stack[sp++] = s; solid[s] = 2;
        while (sp > from) {
          const i = stack[--sp]; list.push(i);
          for (const j of [i - 1, i + 1, i - w, i + w]) if (solid[j] === 1) { solid[j] = 2; stack[sp++] = j; }
        }
        if (!top || list.length > top.length) top = list;
      }
      if (!top || top.length < n * 0.05) continue;
      const lo = new Int32Array(h).fill(1e9), hi = new Int32Array(h).fill(-1), ends = [];
      for (const i of top) { const y = (i / w) | 0, x = i - y * w; if (x < lo[y]) lo[y] = x; if (x > hi[y]) hi[y] = x; }
      for (let y = 0; y < h; y++) if (hi[y] >= 0) ends.push([lo[y], y], [hi[y], y]);
      const hp = hull(ends);
      if (hp.length < 4) continue;
      const th = minRectAngle(hp), c = Math.cos(th), s = Math.sin(th);
      let u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
      const uv = top.map(i => { const y = (i / w) | 0, x = i - y * w, u = x * c + y * s, v = -x * s + y * c; if (u < u0) u0 = u; if (u > u1) u1 = u; if (v < v0) v0 = v; if (v > v1) v1 = v; return [u, v]; });
      const nu = Math.ceil(u1 - u0) + 1, nv = Math.ceil(v1 - v0) + 1;
      const Vlo = new Float32Array(nu).fill(1e9), Vhi = new Float32Array(nu).fill(-1e9), Ulo = new Float32Array(nv).fill(1e9), Uhi = new Float32Array(nv).fill(-1e9);
      for (const [u, v] of uv) {
        const a = (u - u0) | 0, b = (v - v0) | 0;
        if (v < Vlo[a]) Vlo[a] = v; if (v > Vhi[a]) Vhi[a] = v; if (u < Ulo[b]) Ulo[b] = u; if (u > Uhi[b]) Uhi[b] = u;
      }
      // 침식으로 1px 줄어든 만큼 되돌린다
      const side = (arr, n0, mk) => { const ps = []; for (let i = Math.round(n0 * 0.14); i < n0 * 0.86; i++) if (Math.abs(arr[i]) < 1e8) ps.push(mk(i)); return fitLine(ps, Math.max(1.2, Math.min(w, h) * 0.006)); };
      const T0 = side(Vlo, nu, i => [i + u0 + 0.5, Vlo[i] - 0.4]), B0 = side(Vhi, nu, i => [i + u0 + 0.5, Vhi[i] + 0.4]);
      const L0 = side(Ulo, nv, i => [Ulo[i] - 0.4, i + v0 + 0.5]), R0 = side(Uhi, nv, i => [Uhi[i] + 0.4, i + v0 + 0.5]);
      if (!T0 || !B0 || !L0 || !R0) continue;
      const raw = [meet(T0, L0), meet(T0, R0), meet(B0, R0), meet(B0, L0)];
      if (raw.some(p => !p)) continue;
      const q = orderQuad(raw.map(([u, v]) => [u * c - v * s, u * s + v * c]));
      if (q.some(p => p[0] < -2 || p[1] < -2 || p[0] > w + 1 || p[1] > h + 1)) continue;
      const area = quadArea(q);
      if (area < n * 0.06 || area > n * 0.96) continue;
      const ratio = (dist(q[0], q[1]) + dist(q[3], q[2])) / (dist(q[1], q[2]) + dist(q[0], q[3]));
      const inl = (T0.inliers + B0.inliers + L0.inliers + R0.inliers) / 4;
      const score = Math.exp(-Math.abs(Math.log(ratio / (CARD_W / CARD_H))) * 7) * clamp(top.length / area, 0, 1) * inl;
      if (!best || score > best.score) best = { quad: q, score, area: area / n };
    }
    return best && best.score > 0.55 ? best : null;
  }

  // ---------- 외곽선 정밀 보정(원본 해상도) ----------
  function sampler(im) {
    const { width: w, height: h, data: d } = im;
    return (x, y, out) => {
      x = clamp(x, 0, w - 1.001); y = clamp(y, 0, h - 1.001);
      const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = (y0 * w + x0) * 4, j = i + w * 4;
      const a = (1 - fx) * (1 - fy), b = fx * (1 - fy), c = (1 - fx) * fy, e = fx * fy;
      out[0] += d[i] * a + d[i + 4] * b + d[j] * c + d[j + 4] * e;
      out[1] += d[i + 1] * a + d[i + 5] * b + d[j + 1] * c + d[j + 5] * e;
      out[2] += d[i + 2] * a + d[i + 6] * b + d[j + 2] * c + d[j + 6] * e;
    };
  }
  // 뚜렷한 경계 찾기: g에서 thr보다 큰 극대점의 소수점 위치와 세기
  function peaksOf(g, thr) {
    const r = [];
    for (let i = 1; i < g.length - 1; i++) if (g[i] > thr && g[i] >= g[i - 1] && g[i] > g[i + 1]) {
      const den = g[i - 1] - 2 * g[i] + g[i + 1];
      r.push([i + (den ? clamp((g[i - 1] - g[i + 1]) / (2 * den), -0.5, 0.5) : 0), g[i]]);
    }
    return r;
  }
  // 기울기까지 포함한 투표: 여러 줄에서 같은 직선 위에 놓이는 경계를 깊이 순으로 돌려준다.
  // peaks: {k: 줄 번호, a: 변을 따라간 위치, d: 깊이, w: 0~1}
  function voteLines(peaks, L, depth, slope, S, bin) {
    const nb = Math.ceil(depth / bin) + 3, W = new Float32Array(nb), M = new Float32Array(nb);
    for (let s = -S; s <= S; s++) {
      const m = slope * s / S, v = new Float32Array(nb), last = new Int16Array(nb).fill(-1), lw = new Float32Array(nb);
      for (const p of peaks) {
        const b0 = Math.round((p.d - m * (p.a - L / 2)) / bin);
        for (let b = b0 - 1; b <= b0 + 1; b++) {
          if (b < 0 || b >= nb) continue;
          const w = b === b0 ? p.w : p.w * 0.6;
          if (last[b] !== p.k) { last[b] = p.k; lw[b] = w; v[b] += w; } else if (w > lw[b]) { v[b] += w - lw[b]; lw[b] = w; }
        }
      }
      for (let b = 0; b < nb; b++) if (v[b] > W[b]) { W[b] = v[b]; M[b] = m; }
    }
    const out = [], reach = Math.max(2, Math.round(0.4 / bin));
    for (let b = 0; b < nb; b++) {
      let top = W[b] > 0;
      for (let c = Math.max(0, b - reach); c <= Math.min(nb - 1, b + reach) && top; c++) if (W[c] > W[b] || (W[c] === W[b] && c < b)) top = false;
      if (top) out.push({ d: b * bin, m: M[b], w: W[b] });
    }
    return out;
  }

  // 변마다 후보 선을 뽑고, 네 변의 조합 가운데 실제 카드 비율(63:88)에 가장 맞는 것을 고른다.
  // 그림자나 인쇄 테두리를 카드 끝으로 착각하는 일을 막는다.
  function refineQuad(im, quad) {
    const get = sampler(im), N = 72;
    let q = quad.map(p => p.slice()), weak = 0;
    const ratioErr = c => Math.log((dist(c[0], c[1]) + dist(c[3], c[2])) / (dist(c[1], c[2]) + dist(c[0], c[3])) / (CARD_W / CARD_H));
    // [안쪽 범위, 바깥 범위(mm), 허용 기울기]
    for (const [inn, outw, slope] of [[4.2, 1.8, 0.05], [0.8, 0.8, 0.01]]) {
      const mm = (dist(q[0], q[1]) + dist(q[2], q[3])) / 2 / CARD_W, step = Math.max(0.5, mm / 24), gap = Math.max(2, Math.round(mm * 0.1 / step));
      const cx = (q[0][0] + q[2][0]) / 2, cy = (q[0][1] + q[2][1]) / 2, sides = [];
      const from = Math.floor(-inn * mm / step), to = Math.ceil(outw * mm / step);
      weak = 0;
      for (let s = 0; s < 4; s++) {
        const A = q[s], B = q[(s + 1) % 4], L = dist(A, B), dx = (B[0] - A[0]) / L, dy = (B[1] - A[1]) / L;
        let nx = -dy, ny = dx;
        if ((cx - A[0]) * nx + (cy - A[1]) * ny > 0) { nx = -nx; ny = -ny; } // 바깥 방향
        const peaks = [];
        for (let k = 0; k < N; k++) {
          const t = L * (0.11 + 0.78 * k / (N - 1)), ox = A[0] + dx * t, oy = A[1] + dy * t, prof = [], g = [];
          for (let i = to + gap; i >= from - gap; i--) { // 바깥에서 안쪽으로
            const c = [0, 0, 0];
            for (let j = -2; j <= 2; j++) get(ox + nx * i * step + dx * j * 1.5, oy + ny * i * step + dy * j * 1.5, c);
            prof.push(c);
          }
          for (let i = gap; i < prof.length - gap; i++) { const a = prof[i - gap], b = prof[i + gap]; g.push((Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]) + Math.abs(a[2] - b[2])) / 5); }
          // 카드 끝은 색이 한 번에 바뀌고 그림자는 서서히 바뀐다: 좁은 폭과 넓은 폭의 색 차이를 견준다
          const sharp = i => { const a = prof[Math.max(0, i - 2 * gap)], b = prof[Math.min(prof.length - 1, i + 4 * gap)]; return g[i] * 5 / Math.max(1, Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]) + Math.abs(a[2] - b[2])); };
          for (const [i, v] of peaksOf(g, Math.max(8, 2.2 * median(g)))) peaks.push({ k, a: t / mm, d: i * step / mm, w: Math.min(1, v / 36) * (0.2 + 0.8 * clamp((sharp(Math.round(i)) - 0.36) / 0.22, 0, 1)), x: ox + nx * (to - i) * step, y: oy + ny * (to - i) * step });
        }
        const cands = [];
        for (const v of voteLines(peaks, L / mm, inn + outw, slope, 12, 0.12)) {
          if (v.w < N * 0.16) continue;
          const near = peaks.filter(p => Math.abs(p.d - v.d - v.m * (p.a - L / mm / 2)) < 0.3), f = fitLine(near.map(p => [p.x, p.y]), Math.max(0.8, mm * 0.1));
          if (f && f.inliers * near.length > N * 0.4 && Math.abs(f.d[0] * dx + f.d[1] * dy) > 0.99) cands.push(Object.assign(f, { w: v.w / N }));
        }
        const strong = cands.slice().sort((a, b) => b.w - a.w).slice(0, 5);
        const keep = cands.filter(c => strong.includes(c)).map((c, i) => Object.assign(c, { cost: 0.22 * i + 0.8 * (1 - c.w) }));
        if (!keep.length) { weak++; keep.push({ p: A, d: [dx, dy], cost: 1 }); }
        sides.push(keep);
      }
      let best = null;
      for (const t of sides[0]) for (const r of sides[1]) for (const b of sides[2]) for (const l of sides[3]) {
        const c = [meet(l, t), meet(t, r), meet(r, b), meet(b, l)];
        if (c.some(p => !p)) continue;
        const cost = Math.abs(ratioErr(c)) * 34 + t.cost + r.cost + b.cost + l.cost;
        if (!best || cost < best.cost) best = { c, cost };
      }
      if (!best || best.c.some((p, i) => dist(p, q[i]) > mm * 9)) { weak = 4; break; }
      q = best.c;
    }
    return { quad: q, weak, ratioErr: ratioErr(q) };
  }

  // ---------- 정면으로 펴기 ----------
  function rectify(im, quad, ppm, margin) {
    const W = Math.round((CARD_W + margin * 2) * ppm), H = Math.round((CARD_H + margin * 2) * ppm);
    const M = homography([[0, 0], [CARD_W, 0], [CARD_W, CARD_H], [0, CARD_H]], quad), out = new Uint8ClampedArray(W * H * 4);
    const { width: w, height: h, data: d } = im;
    let o = 0;
    for (let y = 0; y < H; y++) {
      const Y = (y + 0.5) / ppm - margin;
      for (let x = 0; x < W; x++, o += 4) {
        const X = (x + 0.5) / ppm - margin, z = M[6] * X + M[7] * Y + 1;
        const sx = clamp((M[0] * X + M[1] * Y + M[2]) / z, 0, w - 1.001), sy = clamp((M[3] * X + M[4] * Y + M[5]) / z, 0, h - 1.001);
        const x0 = sx | 0, y0 = sy | 0, fx = sx - x0, fy = sy - y0, i = (y0 * w + x0) * 4, j = i + w * 4;
        const a = (1 - fx) * (1 - fy), b = fx * (1 - fy), c = (1 - fx) * fy, e = fx * fy;
        out[o] = d[i] * a + d[i + 4] * b + d[j] * c + d[j + 4] * e;
        out[o + 1] = d[i + 1] * a + d[i + 5] * b + d[j + 1] * c + d[j + 5] * e;
        out[o + 2] = d[i + 2] * a + d[i + 6] * b + d[j + 2] * c + d[j + 6] * e;
        out[o + 3] = 255;
      }
    }
    return { data: out, width: W, height: H };
  }

  // ---------- 인쇄 테두리 찾기 ----------
  // 변마다 [시작 깊이, 끝 깊이](mm)와 신뢰도를 돌려준다. 좌우 변은 위→아래, 위아래 변은 왼쪽→오른쪽.
  function findInner(rect, ppm, margin) {
    const out = {}, get = sampler(rect), N = 96, D0 = 0.7, D1 = 9.5, step = 1 / ppm, gap = 2;
    for (const side of ['l', 'r', 't', 'b']) {
      const L = side === 'l' || side === 'r' ? CARD_H : CARD_W;
      const at = (a, d) => side === 'l' ? [d, a] : side === 'r' ? [CARD_W - d, a] : side === 't' ? [a, d] : [a, CARD_H - d];
      const peaks = [];
      for (let k = 0; k < N; k++) {
        const a = L * (0.1 + 0.8 * k / (N - 1)), prof = [], g = [];
        for (let d = D0 - gap * step; d <= D1 + gap * step; d += step) {
          const c = [0, 0, 0];
          for (let j = -4; j <= 4; j++) { const [x, y] = at(a + j * step * 1.5, d); get((x + margin) * ppm - 0.5, (y + margin) * ppm - 0.5, c); }
          prof.push(c);
        }
        for (let i = gap; i < prof.length - gap; i++) { const p = prof[i - gap], q = prof[i + gap]; g.push((Math.abs(p[0] - q[0]) + Math.abs(p[1] - q[1]) + Math.abs(p[2] - q[2])) / 9); }
        for (const [i, v] of peaksOf(g, 7)) peaks.push({ k, a, d: D0 + i * step, w: Math.min(1, v / 28) });
      }
      const lines = voteLines(peaks, L, D1, 0.02, 11, 0.1).filter(v => v.d > D0 + 0.05), top = Math.max(0, ...lines.map(v => v.w));
      // 가장 센 선의 절반 넘게 표를 얻은 선 가운데 카드 끝에 가장 가까운 것
      const pick = lines.find(v => v.w > top * 0.55);
      let r = { a: 3, b: 3, conf: 0 };
      if (pick && pick.w > N * 0.12) {
        const near = peaks.filter(p => Math.abs(p.d - (pick.d + pick.m * (p.a - L / 2))) < 0.24), ks = new Set(near.map(p => p.k)).size;
        const f = fitLine(near.map(p => [p.a, p.d]), 0.12);
        if (f && Math.abs(f.d[0]) > 0.9) {
          const sl = f.d[1] / f.d[0], z = x => f.p[1] + sl * (x - f.p[0]);
          r = { a: z(0), b: z(L), conf: clamp(ks / N * f.inliers * Math.min(1, pick.w / (ks * 0.35)), 0, 1) };
        }
      }
      out[side] = r;
    }
    return out;
  }

  // ---------- 비율 ----------
  const SECT = [0.15, 0.5, 0.85];
  function measure(inner) {
    const z = (s, t) => Math.max(0.01, inner[s].a + (inner[s].b - inner[s].a) * t);
    const pair = (s1, s2) => SECT.map(t => { const x = z(s1, t), y = z(s2, t); return { x, y, p: 100 * x / (x + y) }; });
    const lr = pair('l', 'r'), tb = pair('t', 'b'), deg = 180 / Math.PI;
    const skew = ((inner.r.b - inner.r.a) / CARD_H - (inner.l.b - inner.l.a) / CARD_H + (inner.t.b - inner.t.a) / CARD_W - (inner.b.b - inner.b.a) / CARD_W) / 4 * deg;
    return { lr, tb, skew };
  }
  const worse = p => Math.max(p, 100 - p);

  // 카드의 원근 왜곡으로 어림한 기울기(도). f는 초점거리(px)
  function tiltFromQuad(q, f) {
    const l = dist(q[0], q[3]), r = dist(q[1], q[2]), t = dist(q[0], q[1]), b = dist(q[3], q[2]);
    const x = 2 * ((l - r) / (l + r)) * f / ((t + b) / 2), y = 2 * ((t - b) / (t + b)) * f / ((l + r) / 2);
    return [Math.asin(clamp(x, -1, 1)) * 57.2958, Math.asin(clamp(y, -1, 1)) * 57.2958];
  }

  const api = { CARD_W, CARD_H, SECT, homography, project, orderQuad, dist, findCard, refineQuad, rectify, findInner, measure, worse, tiltFromQuad, fitLine, median };
  if (typeof module === 'object' && module.exports) module.exports = api;
  root.Vision = api;
})(typeof self !== 'undefined' ? self : globalThis);
