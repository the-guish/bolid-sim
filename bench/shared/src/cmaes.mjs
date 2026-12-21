// A plain (mu/mu_w, lambda) CMA-ES (Hansen's tutorial, 2016) on the unit
// box, seeded so a fit can be repeated. Candidates outside the box are
// evaluated at their projection onto it, with a penalty on the distance.

export function rng(seed) {
  let a = seed >>> 0;
  const uniform = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = null;
  const normal = () => {
    if (spare !== null) { const s = spare; spare = null; return s; }
    let u = 0;
    while (u === 0) u = uniform();
    const v = uniform();
    const r = Math.sqrt(-2 * Math.log(u));
    spare = r * Math.sin(2 * Math.PI * v);
    return r * Math.cos(2 * Math.PI * v);
  };
  return { uniform, normal };
}

/** Eigen-decomposition of a symmetric matrix (cyclic Jacobi). Returns { values, vectors (columns) }. */
export function eigSym(A) {
  const n = A.length;
  const a = A.map((r) => r.slice());
  const v = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) off += a[p][q] * a[p][q];
    if (off < 1e-22) break;
    for (let p = 0; p < n; p++) {
      for (let q = p + 1; q < n; q++) {
        if (Math.abs(a[p][q]) < 1e-300) continue;
        const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1);
        const s = t * c;
        for (let k = 0; k < n; k++) {
          const akp = a[k][p];
          const akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < n; k++) {
          const apk = a[p][k];
          const aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (let k = 0; k < n; k++) {
          const vkp = v[k][p];
          const vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  return { values: a.map((r, i) => r[i]), vectors: v };
}

/**
 * Minimise f over [0, 1]^n.
 * evaluateBatch(points[]) -> Promise<number[]> evaluates a population (in parallel if it likes).
 */
export async function cmaes(evaluateBatch, x0, { sigma = 0.2, budget = 600, seed = 1, lambda, onGeneration } = {}) {
  const n = x0.length;
  const R = rng(seed);
  lambda ??= 4 + Math.floor(3 * Math.log(n));
  const mu = Math.floor(lambda / 2);
  const wRaw = Array.from({ length: mu }, (_, i) => Math.log(mu + 0.5) - Math.log(i + 1));
  const wSum = wRaw.reduce((a, b) => a + b, 0);
  const w = wRaw.map((x) => x / wSum);
  const mueff = 1 / w.reduce((a, x) => a + x * x, 0);
  const cc = (4 + mueff / n) / (n + 4 + (2 * mueff) / n);
  const cs = (mueff + 2) / (n + mueff + 5);
  const c1 = 2 / ((n + 1.3) ** 2 + mueff);
  const cmu = Math.min(1 - c1, (2 * (mueff - 2 + 1 / mueff)) / ((n + 2) ** 2 + mueff));
  const damps = 1 + 2 * Math.max(0, Math.sqrt((mueff - 1) / (n + 1)) - 1) + cs;
  const chiN = Math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n));

  let mean = x0.slice();
  const pc = new Array(n).fill(0);
  const ps = new Array(n).fill(0);
  let C = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));
  let B = C.map((r) => r.slice());
  let D = new Array(n).fill(1);
  let evals = 0;
  let gen = 0;
  const clip = (x) => x.map((v) => Math.min(1, Math.max(0, v)));
  const [raw0] = await evaluateBatch([clip(x0)]);
  const f0 = Number.isFinite(raw0) ? raw0 : Infinity;
  evals++;
  let best = { x: clip(x0), f: f0 };

  while (evals + lambda <= budget) {
    gen++;
    const zs = [];
    const ys = [];
    const xs = [];
    for (let k = 0; k < lambda; k++) {
      const z = Array.from({ length: n }, () => R.normal());
      const y = new Array(n).fill(0);
      for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) y[i] += B[i][j] * D[j] * z[j];
      zs.push(z);
      ys.push(y);
      xs.push(mean.map((m, i) => m + sigma * y[i]));
    }
    const feas = xs.map(clip);
    // A loss that is not a number ranks last.
    const fs = (await evaluateBatch(feas)).map((f) => (Number.isFinite(f) ? f : Infinity));
    evals += lambda;
    const pen = xs.map((x, k) => fs[k] + 10 * x.reduce((a, v, i) => a + (v - feas[k][i]) ** 2, 0));
    const order = pen.map((_, k) => k).sort((a, b) => pen[a] - pen[b]);
    for (let k = 0; k < lambda; k++) if (fs[k] < best.f && Number.isFinite(fs[k])) best = { x: feas[k], f: fs[k] };

    const old = mean;
    const yw = new Array(n).fill(0);
    for (let i = 0; i < mu; i++) for (let j = 0; j < n; j++) yw[j] += w[i] * ys[order[i]][j];
    mean = old.map((m, j) => m + sigma * yw[j]);
    // C^(-1/2) yw = B D^-1 B^T yw
    const bt = new Array(n).fill(0);
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) bt[i] += B[j][i] * yw[j];
    const invsq = new Array(n).fill(0);
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) invsq[i] += (B[i][j] * bt[j]) / D[j];
    for (let i = 0; i < n; i++) ps[i] = (1 - cs) * ps[i] + Math.sqrt(cs * (2 - cs) * mueff) * invsq[i];
    const psNorm = Math.sqrt(ps.reduce((a, x) => a + x * x, 0));
    const hsig = psNorm / Math.sqrt(1 - (1 - cs) ** (2 * gen)) / chiN < 1.4 + 2 / (n + 1) ? 1 : 0;
    for (let i = 0; i < n; i++) pc[i] = (1 - cc) * pc[i] + hsig * Math.sqrt(cc * (2 - cc) * mueff) * yw[i];
    const dh = (1 - hsig) * cc * (2 - cc);
    const Cn = C.map((r) => r.slice());
    for (let i = 0; i < n; i++) {
      for (let j = 0; j <= i; j++) {
        let rankMu = 0;
        for (let k = 0; k < mu; k++) rankMu += w[k] * ys[order[k]][i] * ys[order[k]][j];
        const v = (1 - c1 - cmu) * C[i][j] + c1 * (pc[i] * pc[j] + dh * C[i][j]) + cmu * rankMu;
        Cn[i][j] = v;
        Cn[j][i] = v;
      }
    }
    C = Cn;
    sigma *= Math.exp((cs / damps) * (psNorm / chiN - 1));
    sigma = Math.min(sigma, 1);
    const e = eigSym(C);
    B = e.vectors;
    D = e.values.map((v) => Math.sqrt(Math.max(v, 1e-20)));
    onGeneration?.({ gen, evals, sigma, best: best.f, mean: Math.min(...fs) });
    if (sigma * Math.max(...D) < 1e-4) break;
  }
  return { x: best.x, f: best.f, evals, generations: gen, sigma };
}
