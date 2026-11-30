// 骨格の座標の揺れを抑える One Euro フィルタ（Casiez ら 2012）。
// 止まっているときは強く、速く動くときは弱くかかるので、揺れは減らしつつ素早い動きは遅れにくい。

const alpha = (cutoff, dt) => {
  const tau = 1 / (2 * Math.PI * cutoff);
  return 1 / (1 + tau / dt);
};

export class OneEuro {
  // minCutoff：止まっているときの強さ（Hz、小さいほど強い）
  // beta：速さに応じてどれだけ弱めるか（大きいほど速い動きに追いつく）
  constructor({ minCutoff = 1.5, beta = 0.02, dCutoff = 1.0, maxGap = 0.3 } = {}) {
    Object.assign(this, { minCutoff, beta, dCutoff, maxGap });
    this.reset();
  }

  reset() {
    this.x = null;
    this.dx = 0;
    this.t = null;
  }

  filter(x, t) {
    if (this.t === null || t - this.t > this.maxGap || t <= this.t) {
      this.x = x; this.dx = 0; this.t = t;
      return x;
    }
    const dt = t - this.t;
    const dxRaw = (x - this.x) / dt;
    this.dx += alpha(this.dCutoff, dt) * (dxRaw - this.dx);
    const cutoff = this.minCutoff + this.beta * Math.abs(this.dx);
    this.x += alpha(cutoff, dt) * (x - this.x);
    this.t = t;
    return this.x;
  }
}

export class OneEuro2D {
  constructor(opts) {
    this.fx = new OneEuro(opts);
    this.fy = new OneEuro(opts);
  }

  reset() { this.fx.reset(); this.fy.reset(); }

  filter(p, t) {
    return { x: this.fx.filter(p.x, t), y: this.fy.filter(p.y, t) };
  }
}

// 記録した値の列を、前から・後ろからの両方向にかけて平均する。
// 片方向だと少し遅れるが、両方向にすると遅れが打ち消され、動き出しの時刻がずれない。
// null の所で区切る。
export function smoothSeries(values, times, opts = {}) {
  const out = values.map(() => null);
  let i = 0;
  while (i < values.length) {
    if (values[i] === null || values[i] === undefined) { i++; continue; }
    let j = i;
    while (j + 1 < values.length && values[j + 1] !== null && values[j + 1] !== undefined) j++;
    const fwd = new OneEuro({ ...opts, maxGap: Infinity });
    const bwd = new OneEuro({ ...opts, maxGap: Infinity });
    const a = [], b = [];
    for (let k = i; k <= j; k++) a[k] = fwd.filter(values[k], times[k]);
    // 後ろからは時刻を反転して同じようにかける
    for (let k = j; k >= i; k--) b[k] = bwd.filter(values[k], -times[k]);
    for (let k = i; k <= j; k++) out[k] = (a[k] + b[k]) / 2;
    i = j + 1;
  }
  return out;
}
