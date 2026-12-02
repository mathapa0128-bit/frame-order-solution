import {readdirSync, readFileSync} from 'node:fs';
import {join} from 'node:path';
import {PNG} from 'pngjs';

const G = 24; // feature grid: G x G blocks x 3 channels

function features(path) {
  const {width: w, height: h, data} = PNG.sync.read(readFileSync(path));
  const f = new Float32Array(G * G * 3);
  const cnt = new Float32Array(G * G);
  for (let y = 0; y < h; y++) {
    const gy = Math.min(G - 1, Math.floor(y * G / h));
    for (let x = 0; x < w; x++) {
      const cell = gy * G + Math.min(G - 1, Math.floor(x * G / w));
      const i = (y * w + x) * 4;
      const a = data[i + 3] / 255;
      f[cell * 3] += data[i] * a;
      f[cell * 3 + 1] += data[i + 1] * a;
      f[cell * 3 + 2] += data[i + 2] * a;
      cnt[cell]++;
    }
  }
  for (let c = 0; c < G * G; c++) {
    if (cnt[c]) for (let k = 0; k < 3; k++) f[c * 3 + k] /= cnt[c];
  }
  return f;
}

function distMatrix(feats) {
  const n = feats.length, m = n + 1; // index n is a dummy node: turns open path into a cycle
  const d = new Float64Array(m * m);
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      const a = feats[i], b = feats[j];
      let s = 0;
      for (let k = 0; k < a.length; k++) { const t = a[k] - b[k]; s += t * t; }
      d[i * m + j] = d[j * m + i] = Math.sqrt(s / a.length);
    }
  }
  return {d, m};
}

function cost(tour, d, m) {
  let s = 0;
  for (let i = 0; i < tour.length; i++) s += d[tour[i] * m + tour[(i + 1) % tour.length]];
  return s;
}

function nearestNeighbour(start, d, m) {
  const seen = new Uint8Array(m), tour = [start];
  seen[start] = 1;
  for (let k = 1; k < m; k++) {
    const last = tour[k - 1];
    let best = -1, bd = Infinity;
    for (let j = 0; j < m; j++) {
      if (!seen[j] && d[last * m + j] < bd) { bd = d[last * m + j]; best = j; }
    }
    seen[best] = 1;
    tour.push(best);
  }
  return tour;
}

function twoOpt(t, d, m) {
  const n = t.length;
  let improved = true;
  while (improved) {
    improved = false;
    for (let i = 0; i < n - 1; i++) {
      for (let j = i + 2; j < n; j++) {
        if (i === 0 && j === n - 1) continue;
        const a = t[i], b = t[i + 1], c = t[j], e = t[(j + 1) % n];
        if (d[a * m + c] + d[b * m + e] < d[a * m + b] + d[c * m + e] - 1e-9) {
          for (let l = i + 1, r = j; l < r; l++, r--) { const x = t[l]; t[l] = t[r]; t[r] = x; }
          improved = true;
        }
      }
    }
  }
}

// Move segments of 1..3 nodes (optionally reversed) to a better position.
function orOpt(t, d, m) {
  const n = t.length;
  let improved = false;
  for (let len = 1; len <= 3 && len < n - 2; len++) {
    for (let i = 0; i < n; i++) {
      const seg = [];
      for (let k = 0; k < len; k++) seg.push(t[(i + k) % n]);
      const rest = [];
      for (let k = len; k < n; k++) rest.push(t[(i + k) % n]);
      const p = rest[rest.length - 1], q = rest[0];
      const removeGain = d[p * m + seg[0]] + d[seg[len - 1] * m + q] - d[p * m + q];
      let bestDelta = -1e-9, bestPos = -1, bestRev = false;
      for (let k = 0; k < rest.length - 1; k++) {
        const u = rest[k], v = rest[k + 1];
        const fw = d[u * m + seg[0]] + d[seg[len - 1] * m + v] - d[u * m + v] - removeGain;
        const rv = d[u * m + seg[len - 1]] + d[seg[0] * m + v] - d[u * m + v] - removeGain;
        if (fw < bestDelta) { bestDelta = fw; bestPos = k; bestRev = false; }
        if (rv < bestDelta) { bestDelta = rv; bestPos = k; bestRev = true; }
      }
      if (bestPos >= 0) {
        const s = bestRev ? seg.slice().reverse() : seg;
        const out = [...rest.slice(0, bestPos + 1), ...s, ...rest.slice(bestPos + 1)];
        for (let k = 0; k < n; k++) t[k] = out[k];
        improved = true;
      }
    }
  }
  return improved;
}

function optimise(t, d, m) {
  do { twoOpt(t, d, m); } while (orOpt(t, d, m));
}

// Exact Held-Karp for small inputs.
function exact(d, m) {
  const n = m - 1;
  if (n <= 1) return [...Array(n).keys()];
  const full = 1 << n, dp = new Float64Array(full * n).fill(Infinity), par = new Int8Array(full * n).fill(-1);
  for (let i = 0; i < n; i++) dp[(1 << i) * n + i] = 0;
  for (let s = 1; s < full; s++) {
    for (let i = 0; i < n; i++) {
      const cur = dp[s * n + i];
      if (!(s & (1 << i)) || cur === Infinity) continue;
      for (let j = 0; j < n; j++) {
        if (s & (1 << j)) continue;
        const ns = s | (1 << j), v = cur + d[i * m + j];
        if (v < dp[ns * n + j]) { dp[ns * n + j] = v; par[ns * n + j] = i; }
      }
    }
  }
  let bi = 0;
  for (let i = 1; i < n; i++) if (dp[(full - 1) * n + i] < dp[(full - 1) * n + bi]) bi = i;
  const path = [];
  for (let s = full - 1, i = bi; i >= 0;) { path.push(i); const p = par[s * n + i]; s ^= 1 << i; i = p; }
  return path.reverse();
}

function solve(feats) {
  const n = feats.length;
  if (n <= 2) return [...Array(n).keys()];
  const {d, m} = distMatrix(feats);
  if (n <= 12) return exact(d, m);
  let best = null, bc = Infinity;
  const starts = Math.min(m, 30);
  for (let s = 0; s < starts; s++) {
    const t = nearestNeighbour(Math.floor(s * m / starts), d, m);
    optimise(t, d, m);
    const c = cost(t, d, m);
    if (c < bc) { bc = c; best = t; }
  }
  const at = best.indexOf(n);
  return [...best.slice(at + 1), ...best.slice(0, at)];
}

const dir = process.argv[2] ?? '/frames';
const names = readdirSync(dir).filter(name => name.toLowerCase().endsWith('.png')).sort();
const feats = names.map(name => features(join(dir, name)));
const order = solve(feats);

// A path has no inherent direction; weak prior: videos tend to start darker (fade-in) than they end.
function luma(f) {
  let s = 0;
  for (let c = 0; c < f.length; c += 3) s += 0.299 * f[c] + 0.587 * f[c + 1] + 0.114 * f[c + 2];
  return s / (f.length / 3);
}
if (order.length > 1 && luma(feats[order[0]]) > luma(feats[order[order.length - 1]])) order.reverse();
process.stdout.write(order.map(i => names[i] + '\n').join(''));

