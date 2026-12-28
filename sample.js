// 첫 화면에 보여줄 가상의 예시 카드. 실제 사진과 똑같은 인식 과정을 거친다.
(function (root) {
  const { homography } = Vision, K = 16; // 16px = 1mm
  const mk = (w, h) => Object.assign(document.createElement('canvas'), { width: w, height: h });

  // inner: {l,r,t,b} 각각 [시작 깊이, 끝 깊이](mm)
  function flatCard(kind, inner, colors) {
    const c = mk(63 * K, 88 * K), g = c.getContext('2d');
    g.scale(K, K);
    const col = Object.assign(kind === 'front' ? { edge: '#f1c232', a: '#8fd3e8', b: '#f7f1dc' } : { edge: '#16264f', a: '#3f7fc4', b: '#a9d3ee' }, colors);
    g.fillStyle = col.edge; g.fillRect(0, 0, 63, 88);
    const P = [[inner.l[0], inner.t[0]], [63 - inner.r[0], inner.t[1]], [63 - inner.r[1], 88 - inner.b[1]], [inner.l[1], 88 - inner.b[0]]];
    g.beginPath(); P.forEach((p, i) => (i ? g.lineTo(...p) : g.moveTo(...p))); g.closePath();
    g.save(); g.clip();
    if (kind === 'front') {
      g.fillStyle = col.b; g.fillRect(0, 0, 63, 88);
      g.fillStyle = '#d9472b'; g.fillRect(0, 0, 63, 11);
      const sky = g.createLinearGradient(0, 11, 0, 50); sky.addColorStop(0, col.a); sky.addColorStop(1, '#dff3f4');
      g.fillStyle = sky; g.fillRect(6, 12, 51, 36);
      g.save(); g.beginPath(); g.rect(6, 12, 51, 36); g.clip();
      g.fillStyle = '#5fa3b5'; g.beginPath(); g.moveTo(4, 44); g.quadraticCurveTo(18, 24, 31, 40); g.quadraticCurveTo(44, 26, 60, 42); g.lineTo(60, 50); g.lineTo(4, 50); g.fill();
      g.fillStyle = '#2f6f86'; g.fillRect(4, 42, 60, 8);
      g.fillStyle = '#23324f'; g.beginPath(); g.ellipse(32, 34, 10, 9, 0, 0, 7); g.fill();
      g.beginPath(); g.moveTo(24, 29); g.lineTo(22, 18); g.lineTo(30, 26); g.fill(); g.beginPath(); g.moveTo(40, 29); g.lineTo(43, 18); g.lineTo(34, 26); g.fill();
      g.fillStyle = '#f6e7c4'; g.beginPath(); g.ellipse(32, 38, 6, 5, 0, 0, 7); g.fill();
      g.fillStyle = '#fff'; g.beginPath(); g.arc(28, 32, 2, 0, 7); g.arc(36, 32, 2, 0, 7); g.fill();
      g.fillStyle = '#111'; g.beginPath(); g.arc(28.4, 32.2, 1, 0, 7); g.arc(35.6, 32.2, 1, 0, 7); g.fill();
      g.restore();
      g.fillStyle = '#fff'; g.font = '700 5px sans-serif'; g.fillText('예시 카드', 7, 8);
      g.fillStyle = '#5b5446'; for (const [y, w] of [[54, 40], [58, 49], [62, 45], [69, 36], [73, 48], [77, 30]]) g.fillRect(7, y, w, 1.3);
    } else {
      const bg = g.createRadialGradient(31.5, 44, 4, 31.5, 44, 52); bg.addColorStop(0, col.b); bg.addColorStop(1, col.a);
      g.fillStyle = bg; g.fillRect(0, 0, 63, 88);
      g.translate(31.5, 44);
      g.strokeStyle = '#f4f7fb'; g.lineWidth = 1.2; for (const r of [21, 17]) { g.beginPath(); g.arc(0, 0, r, 0, 7); g.stroke(); }
      for (let i = 0; i < 8; i++) { g.rotate(Math.PI / 4); g.fillStyle = i % 2 ? '#d9472b' : '#f4f7fb'; g.beginPath(); g.moveTo(0, i % 2 ? -13 : -20); g.lineTo(3, -3); g.lineTo(-3, -3); g.fill(); }
      g.fillStyle = '#16264f'; g.beginPath(); g.arc(0, 0, 4, 0, 7); g.fill();
    }
    g.restore();
    return c;
  }

  // 카드를 비스듬히 놓고 찍은 사진처럼 합성한다
  function photograph(flat, quad, W, H, opt = {}) {
    const c = mk(W, H), g = c.getContext('2d', { willReadFrequently: true });
    const bg = g.createLinearGradient(0, 0, W, H);
    (opt.desk || ['#5c4a3d', '#46372d']).forEach((k, i) => bg.addColorStop(i, k));
    g.fillStyle = bg; g.fillRect(0, 0, W, H);
    if (opt.shadow !== 0) {
      g.save(); g.shadowColor = 'rgba(0,0,0,.55)'; g.shadowBlur = opt.shadow || 26; g.shadowOffsetX = 8; g.shadowOffsetY = 12;
      g.fillStyle = '#333'; g.beginPath(); quad.forEach((p, i) => (i ? g.lineTo(...p) : g.moveTo(...p))); g.fill(); g.restore();
    }
    const out = g.getImageData(0, 0, W, H), d = out.data, s = flat.getContext('2d').getImageData(0, 0, flat.width, flat.height).data, fw = flat.width;
    const M = homography(quad, [[0, 0], [63, 0], [63, 88], [0, 88]]), rad = 3, noise = opt.noise ?? 5, sub = [0.17, 0.5, 0.83];
    let seed = opt.seed || 11; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 - 0.5;
    const xs = quad.map(p => p[0]), ys = quad.map(p => p[1]);
    const x0 = Math.max(0, Math.floor(Math.min(...xs)) - 1), x1 = Math.min(W, Math.ceil(Math.max(...xs)) + 1), y0 = Math.max(0, Math.floor(Math.min(...ys)) - 1), y1 = Math.min(H, Math.ceil(Math.max(...ys)) + 1);
    for (let y = y0; y < y1; y++) for (let x = x0; x < x1; x++) {
      let r = 0, gg = 0, b = 0, n = 0;
      for (const j of sub) for (const i of sub) {
        const px = x + i, py = y + j, w = M[6] * px + M[7] * py + 1, X = (M[0] * px + M[1] * py + M[2]) / w, Y = (M[3] * px + M[4] * py + M[5]) / w;
        if (X < 0 || Y < 0 || X >= 63 || Y >= 88) continue;
        const cx = X < rad ? rad - X : X > 63 - rad ? X - 63 + rad : 0, cy = Y < rad ? rad - Y : Y > 88 - rad ? Y - 88 + rad : 0;
        if (cx * cx + cy * cy > rad * rad) continue;
        const k = (((Y * K) | 0) * fw + ((X * K) | 0)) * 4; r += s[k]; gg += s[k + 1]; b += s[k + 2]; n++;
      }
      if (!n) continue;
      const o = (y * W + x) * 4, m = 9 - n;
      d[o] = (d[o] * m + r) / 9; d[o + 1] = (d[o + 1] * m + gg) / 9; d[o + 2] = (d[o + 2] * m + b) / 9;
    }
    if (noise) for (let i = 0; i < d.length; i += 4) { const e = rnd() * noise * 2; d[i] += e; d[i + 1] += e; d[i + 2] += e; }
    g.putImageData(out, 0, 0);
    if (opt.blur) { const t = mk(W, H), q = t.getContext('2d', { willReadFrequently: true }); q.filter = `blur(${opt.blur}px)`; q.drawImage(c, 0, 0); return t; }
    return c;
  }

  const demo = {
    front: () => photograph(flatCard('front', { l: [2.62, 2.8], r: [3.38, 3.2], t: [2.95, 2.83], b: [3.2, 3.32] }), [[196, 176], [1003, 203], [1018, 1338], [172, 1322]], 1200, 1540),
    back: () => photograph(flatCard('back', { l: [2.4, 2.4], r: [3.9, 3.9], t: [3.3, 3.3], b: [2.9, 2.9] }), [[188, 210], [1010, 190], [1022, 1336], [190, 1352]], 1200, 1540, { seed: 5 }),
  };
  root.Sample = { flatCard, photograph, demo };
})(self);
