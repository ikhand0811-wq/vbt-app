// GKモードの計算。画面には依存しない。
// ゴール面の座標はシューターから見た向き：横 x = 0（左ポスト）〜 3.0m、縦 y = 0（床）〜 2.0m。

export const GOAL_W = 3.0;
export const GOAL_H = 2.0;

// MediaPipe の番号。left/right は GK 本人から見た左右
export const HIP_L = 23, HIP_R = 24;
export const LIMBS = { left_hand: 15, right_hand: 16, left_foot: 27, right_foot: 28 };
export const LIMB_NAMES = { left_hand: '左手', right_hand: '右手', left_foot: '左足', right_foot: '右足' };
export const VISIBLE = 0.5;         // 標準の「見えている度合い」の基準
export const VISIBLE_NET = 0.3;     // ネット越しで撮るときの基準
export const FILL_MAX = 3;          // 何コマまでの欠けを補うか（標準）

// ---- 射影変換 ----
// src の4点を dst の4点に移す 3×3 行列（h33 = 1）
export function solveHomography(src, dst) {
  const A = [], b = [];
  for (let i = 0; i < 4; i++) {
    const { x, y } = src[i], { x: u, y: v } = dst[i];
    A.push([x, y, 1, 0, 0, 0, -u * x, -u * y]); b.push(u);
    A.push([0, 0, 0, x, y, 1, -v * x, -v * y]); b.push(v);
  }
  const h = solveLinear(A, b);
  if (!h) throw new Error('ゴールの4隅から変換を作れません。4隅をもう一度タップしてください');
  return [h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], 1];
}

function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-10) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return M.map((row, i) => row[n] / row[i]);
}

export function applyHomography(H, p) {
  const w = H[6] * p.x + H[7] * p.y + H[8];
  return { x: (H[0] * p.x + H[1] * p.y + H[2]) / w, y: (H[3] * p.x + H[4] * p.y + H[5]) / w };
}

// 画面でタップしたゴールの4隅（画像座標）から、ゴール面との変換を作る。
// カメラはゴール裏にあるので、画面の左上はシューターから見て右上になる。
export class GoalCalibration {
  constructor({ topLeft, topRight, bottomLeft, bottomRight }) {
    this.corners = { topLeft, topRight, bottomLeft, bottomRight };
    const goal = [{ x: GOAL_W, y: GOAL_H }, { x: 0, y: GOAL_H }, { x: GOAL_W, y: 0 }, { x: 0, y: 0 }];
    const img = [topLeft, topRight, bottomLeft, bottomRight];
    this.toGoalH = solveHomography(img, goal);
    this.toImageH = solveHomography(goal, img);
    // 4点が一直線に近いと変換が壊れるので、中央が枠の中に来るかで確かめる
    const c = this.toGoal(this.toImage({ x: GOAL_W / 2, y: GOAL_H / 2 }));
    if (!(Math.abs(c.x - GOAL_W / 2) < 0.01 && Math.abs(c.y - GOAL_H / 2) < 0.01)) {
      throw new Error('ゴールの4隅から変換を作れません。4隅をもう一度タップしてください');
    }
  }

  toGoal(p) { return applyHomography(this.toGoalH, p); }
  toImage(g) { return applyHomography(this.toImageH, g); }
}

// ---- 線で合わせる ----
// ゴールの4辺（左ポスト・右ポスト・クロスバー・ゴールライン）の見えている所を2点ずつ取り、
// 線をのばして交わる所を角とする。角が画面の外にあっても求められる。
export const LINE_KEYS = ['left', 'right', 'top', 'bottom'];

export function lineIntersect([a, b], [c, d]) {
  const r = { x: b.x - a.x, y: b.y - a.y }, s = { x: d.x - c.x, y: d.y - c.y };
  const den = r.x * s.y - r.y * s.x;
  if (Math.abs(den) < 1e-9) return null;
  const t = ((c.x - a.x) * s.y - (c.y - a.y) * s.x) / den;
  return { x: a.x + t * r.x, y: a.y + t * r.y };
}

// lines: { left: [p, q], right, top, bottom }（画像座標）。width/height は画面の大きさ（のばしすぎの確認用）
export function cornersFromLines(lines, width, height) {
  const size = Math.max(width, height);
  const names = { left: '左ポスト', right: '右ポスト', top: 'クロスバー', bottom: 'ゴールライン' };
  for (const k of LINE_KEYS) {
    const [p, q] = lines[k] ?? [];
    if (!p || !q || Math.hypot(q.x - p.x, q.y - p.y) < size * 0.02) {
      throw new Error(`「${names[k]}」の2点が近すぎます。線の上で離れた2か所をタップしてください`);
    }
  }
  // ポストと横の線がほぼ平行だと交わる所が定まらない（20°未満は不可）
  const sinAngle = (l1, l2) => {
    const u = { x: l1[1].x - l1[0].x, y: l1[1].y - l1[0].y }, v = { x: l2[1].x - l2[0].x, y: l2[1].y - l2[0].y };
    return Math.abs(u.x * v.y - u.y * v.x) / (Math.hypot(u.x, u.y) * Math.hypot(v.x, v.y));
  };
  const corners = {};
  const pairs = { topLeft: ['left', 'top'], topRight: ['right', 'top'], bottomLeft: ['left', 'bottom'], bottomRight: ['right', 'bottom'] };
  for (const [key, [v, h]] of Object.entries(pairs)) {
    const p = sinAngle(lines[v], lines[h]) > Math.sin(Math.PI / 9) ? lineIntersect(lines[v], lines[h]) : null;
    if (!p) throw new Error(`「${names[v]}」と「${names[h]}」がほぼ平行で、角を求められません。タップし直してください`);
    // 画面の大きさの2倍より遠くまでのばすと誤差が大きすぎる
    if (p.x < -size * 2 || p.x > width + size * 2 || p.y < -size * 2 || p.y > height + size * 2) {
      throw new Error('求めた角が画面から離れすぎています。カメラを下げるか、超広角にしてください');
    }
    corners[key] = p;
  }
  return corners;
}

// ---- 高精度で解析し直すときの切り出し ----
// ゴールの4隅（画像座標）から、GK が入りそうな範囲を切り出す。
// GK はポストの外まで手足を伸ばし、ゴールより手前・奥にも動くので、ゴールより広めに取る。
export function roiFromCorners(corners, width, height, { padX = 0.6, padTop = 0.6, padBottom = 0.35 } = {}) {
  if (!corners) return { x: 0, y: 0, w: width, h: height };
  // 角が画面の外にあるときは、画面の端に寄せてから範囲を決める
  const pts = Object.values(corners).map((p) => ({ x: Math.min(width, Math.max(0, p.x)), y: Math.min(height, Math.max(0, p.y)) }));
  const minX = Math.min(...pts.map((p) => p.x)), maxX = Math.max(...pts.map((p) => p.x));
  const minY = Math.min(...pts.map((p) => p.y)), maxY = Math.max(...pts.map((p) => p.y));
  const gw = maxX - minX, gh = maxY - minY;
  const x0 = Math.max(0, Math.floor(minX - gw * padX)), x1 = Math.min(width, Math.ceil(maxX + gw * padX));
  const y0 = Math.max(0, Math.floor(minY - gh * padTop)), y1 = Math.min(height, Math.ceil(maxY + gh * padBottom));
  if (x1 - x0 < 32 || y1 - y0 < 32) return { x: 0, y: 0, w: width, h: height };
  return { x: x0, y: y0, w: x1 - x0, h: y1 - y0 };
}

// 切り出した画像の中の位置（0〜1）を、元の画像の座標に戻す
export function mapFromRoi(p, roi) {
  return [roi.x + p.x * roi.w, roi.y + p.y * roi.h, p.visibility ?? 1];
}

// ---- 骨格 ----
const seen = (p, vis = VISIBLE) => Boolean(p) && (p[2] ?? 1) >= vis;

// 1コマの骨格（[x, y, 見えている度合い] × 33、画像座標）から重心（左右の腰の中点）を出す
export function comOf(lm, vis = VISIBLE) {
  if (!lm) return null;
  const a = lm[HIP_L], b = lm[HIP_R];
  if (!seen(a, vis) || !seen(b, vis)) return null;
  return { x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2 };
}

// ネットなどで一瞬見えなくなった関節を、前後の見えているコマから直線で補う。
// maxGap コマまでの欠けだけを補い、補った関節は frame.interp（関節番号の配列）に記録する。
// 元の frames は変えずに、新しい配列を返す。
export function fillGaps(frames, { maxGap = FILL_MAX, visibility = VISIBLE } = {}) {
  const out = frames.map((f) => ({ ...f, lm: f.lm ? f.lm.map((p) => (p ? [...p] : p)) : null, interp: [] }));
  if (maxGap <= 0) return out;
  for (let j = 0; j < 33; j++) {
    let last = -1; // 最後に見えていたコマ
    for (let i = 0; i < out.length; i++) {
      const p = out[i].lm?.[j];
      if (!seen(p, visibility)) continue;
      const gap = i - last - 1;
      if (last >= 0 && gap > 0 && gap <= maxGap) {
        const a = out[last].lm[j], ta = out[last].t, tb = out[i].t;
        for (let k = last + 1; k < i; k++) {
          const u = (out[k].t - ta) / (tb - ta);
          out[k].lm ??= Array.from({ length: 33 }, () => null);
          // 見えている度合いは基準ちょうどにして、補ったものだと分かるようにする
          out[k].lm[j] = [a[0] + (p[0] - a[0]) * u, a[1] + (p[1] - a[1]) * u, visibility];
          out[k].interp.push(j);
        }
      }
      last = i;
    }
  }
  return out;
}

// 記録した全コマの関節を、前後の両方向から揺れを抑える（動き出しの時刻がずれないように）。
// 見えている度合いが基準未満の関節は使わず、そこで区切る。元の frames は変えない。
export function smoothFrames(frames, { visibility = VISIBLE_NET, smoothSeries } = {}) {
  const out = frames.map((f) => ({
    ...f,
    lm: f.lm ? f.lm.map((p) => (p ? [...p] : p)) : null,
    world: f.world ? f.world.map((p) => (p ? [...p] : p)) : null,
  }));
  const times = frames.map((f) => f.t);
  for (const [key, dims] of [['lm', [0, 1]], ['world', [0, 1, 2]]]) {
    // world の見えている度合いは 4 番目
    const visIdx = key === 'lm' ? 2 : 3;
    for (let j = 0; j < 33; j++) {
      for (const d of dims) {
        const series = frames.map((f) => {
          const p = f[key]?.[j];
          return p && (p[visIdx] ?? 1) >= visibility ? p[d] : null;
        });
        const sm = smoothSeries(series, times);
        sm.forEach((v, i) => { if (v !== null) out[i][key][j][d] = v; });
      }
    }
  }
  return out;
}

// 中央3コマの移動平均（欠けたコマは使わない）
function smooth(samples) {
  return samples.map((s, i) => {
    if (!s.p) return s;
    const w = [samples[i - 1], s, samples[i + 1]].filter((q) => q?.p);
    return { t: s.t, p: { x: w.reduce((a, q) => a + q.p.x, 0) / w.length, y: w.reduce((a, q) => a + q.p.y, 0) / w.length } };
  });
}

// 前後のコマとの差から速さ（m/s）を出す
function speeds(samples) {
  return samples.map((s, i) => {
    const a = samples[i - 1], b = samples[i + 1];
    if (!s.p || !a?.p || !b?.p) return { t: s.t, v: null };
    const dt = b.t - a.t;
    return { t: s.t, v: dt > 0 ? Math.hypot(b.p.x - a.p.x, b.p.y - a.p.y) / dt : null };
  });
}

export const ONSET_DEFAULTS = {
  baseFrom: 1.0,   // 静止区間の始まり（リリースの何秒前）
  baseTo: 0.4,     // 静止区間の終わり（リリースの何秒前）
  k: 3,            // しきい値 = 平均 + k×SD
  n: 3,            // 何コマ続けて超えたら動き出しとするか
  minThreshold: 0.15, // しきい値の下限（m/s）。静止がきれいすぎると揺れだけで超えてしまうため
  maxBaseline: 0.3,   // 静止区間の平均速度がこれを超えたら「静止していない」とする（m/s）
  searchTo: null,     // 探す終わりの時刻（省略時は最後のコマまで）
};

// samples: [{ t, p: {x, y} | null }]（ゴール面座標、m）。リリースを 0ms とした動き出しを返す
export function detectOnset(samples, releaseT, options = {}) {
  const o = { ...ONSET_DEFAULTS, ...options };
  const v = speeds(smooth(samples));
  const fail0 = (error) => ({ ms: null, t: null, error });
  // 記録の始まりが静止区間より後なら、骨格が見えなかったのではなく撮れていない
  if (!samples.length || samples[0].t > releaseT - o.baseFrom + 0.05) {
    return fail0(`記録の始まりがリリースの${o.baseFrom}秒前より後のため、動き出しを出せません（リリースの${o.baseFrom}秒以上前から記録してください）`);
  }
  const base = v.filter((s) => s.t >= releaseT - o.baseFrom - 1e-9 && s.t <= releaseT - o.baseTo + 1e-9);
  const baseOk = base.filter((s) => s.v !== null);
  const fail = (error) => ({ ms: null, t: null, error });

  if (baseOk.length < 5 || baseOk.length < base.length * 0.7) {
    return fail(`静止区間（リリースの${o.baseFrom}〜${o.baseTo}秒前）で骨格が見えていないため、動き出しを出せません`);
  }
  const mean = baseOk.reduce((a, s) => a + s.v, 0) / baseOk.length;
  const sd = Math.sqrt(baseOk.reduce((a, s) => a + (s.v - mean) ** 2, 0) / baseOk.length);
  if (mean > o.maxBaseline) {
    return fail(`静止区間（リリースの${o.baseFrom}〜${o.baseTo}秒前）にすでに動いているため、動き出しを出せません`);
  }
  const threshold = Math.max(mean + o.k * sd, o.minThreshold);
  const end = o.searchTo ?? Infinity;
  const search = v.filter((s) => s.t > releaseT - o.baseTo + 1e-9 && s.t <= end + 1e-9);
  for (let i = 0; i + o.n <= search.length; i++) {
    if (search.slice(i, i + o.n).every((s) => s.v !== null && s.v > threshold)) {
      const t = search[i].t;
      return { ms: Math.round((t - releaseT) * 1000), t, threshold, baseline: { mean, sd } };
    }
  }
  return { ...fail('動き出しが見つかりません（しきい値を超える動きがありません）'), threshold, baseline: { mean, sd } };
}

// 到達の前後 window コマで、基準点（重心）から最も遠くへ届いた手足
export function reachPoint(frames, calib, arrivalT, ref, { window = 3, visibility = VISIBLE } = {}) {
  const idx = frames.findIndex((f) => f.t >= arrivalT - 1e-9);
  const at = idx < 0 ? frames.length - 1 : idx;
  let best = null;
  for (let i = Math.max(0, at - window); i <= Math.min(frames.length - 1, at + window); i++) {
    const lm = frames[i].lm;
    if (!lm) continue;
    for (const [limb, j] of Object.entries(LIMBS)) {
      if (!seen(lm[j], visibility)) continue;
      const g = calib.toGoal({ x: lm[j][0], y: lm[j][1] });
      const d = Math.hypot(g.x - ref.x, g.y - ref.y);
      if (!best || d > best.d) best = { d, x: g.x, y: g.y, limb, t: frames[i].t };
    }
  }
  return best ? { x: best.x, y: best.y, limb: best.limb, t: best.t } : null;
}

const round = (v, d = 3) => (v === null || v === undefined || !Number.isFinite(v) ? null : Number(v.toFixed(d)));

function nearestFrame(frames, t) {
  let best = null;
  for (const f of frames) if (!best || Math.abs(f.t - t) < Math.abs(best.t - t)) best = f;
  return best;
}

// 1本のシュートを解析する。frames: [{ t, lm }]（時刻順、lm は画像座標）
export function analyzeShot(rawFrames, calib, releaseT, arrivalT, { fps = null, onset = {}, visibility = VISIBLE, fillMax = FILL_MAX } = {}) {
  if (!(arrivalT > releaseT)) throw new Error('到達はリリースより後のコマにしてください');
  const warnings = [];
  const frames = fillGaps(rawFrames, { maxGap: fillMax, visibility });
  const used = [HIP_L, HIP_R, ...Object.values(LIMBS)];
  const interpolated = frames.filter((f) => f.t >= releaseT - 1.0 - 1e-9 && f.t <= arrivalT + 1e-9
    && f.interp.some((j) => used.includes(j))).length;
  if (interpolated) warnings.push(`見えなかった関節を前後のコマから補ったコマが ${interpolated} コマあります`);
  const com = frames.map((f) => {
    const c = comOf(f.lm, visibility);
    return { t: f.t, p: c ? calib.toGoal(c) : null };
  });

  const window = com.filter((s) => s.t >= releaseT - 1.0 - 1e-9 && s.t <= arrivalT + 1e-9);
  const occluded = window.filter((s) => !s.p).length;
  const visList = frames
    .filter((f) => f.t >= releaseT - 1.0 - 1e-9 && f.t <= arrivalT + 1e-9 && f.lm)
    .flatMap((f) => [f.lm[HIP_L], f.lm[HIP_R], ...Object.values(LIMBS).map((j) => f.lm[j])])
    .filter(Boolean)
    .map((p) => p[2] ?? 1);
  const visMean = visList.length ? visList.reduce((a, b) => a + b, 0) / visList.length : null;
  if (occluded) warnings.push(`リリース前後で骨格（腰）が見えないコマが ${occluded} コマあります`);

  const f = fps ?? estimateFps(frames);
  if (f && f < 50) warnings.push(`${Math.round(f)}コマ/秒のため、動き出しの誤差は ±${Math.round(1000 / f)}ms 程度です`);

  const relCom = nearestFrame(com.filter((s) => s.p), releaseT);
  const stance = relCom && Math.abs(relCom.t - releaseT) < 0.1 ? relCom.p : null;
  if (!stance) warnings.push('リリースの時点で重心が見えないため、構えの位置を出せません');

  const on = detectOnset(com, releaseT, { ...onset, searchTo: arrivalT });
  if (on.error) warnings.push(on.error);

  const startT = on.t ?? releaseT;
  const startCom = nearestFrame(com.filter((s) => s.p), startT);
  const endCom = nearestFrame(com.filter((s) => s.p), arrivalT);
  const disp = startCom && endCom && Math.abs(endCom.t - arrivalT) < 0.1 && Math.abs(startCom.t - startT) < 0.1
    ? { dx: endCom.p.x - startCom.p.x, dy: endCom.p.y - startCom.p.y } : null;
  if (!disp) warnings.push('動き出しか到達の時点で重心が見えないため、重心の移動を出せません');

  const reach = reachPoint(frames, calib, arrivalT, stance ?? startCom?.p ?? { x: GOAL_W / 2, y: GOAL_H / 2 }, { visibility });
  if (!reach) warnings.push('到達の前後で手足が見えないため、到達点を出せません');

  return {
    fps: f ? Math.round(f) : null,
    release_t: releaseT,
    arrival_t: arrivalT,
    stance_position_m: stance ? { lateral_from_center: round(stance.x - GOAL_W / 2), height: round(stance.y) } : null,
    movement_onset_ms: on.ms,
    onset_detail: on.ms === null ? null : { threshold_mps: round(on.threshold), baseline_mean_mps: round(on.baseline.mean), baseline_sd_mps: round(on.baseline.sd) },
    com_displacement_m: disp ? { dx: round(disp.dx), dy: round(disp.dy) } : null,
    reach_point_goal_m: reach ? { x: round(reach.x), y: round(reach.y), limb: reach.limb } : null,
    quality: { pose_visibility_mean: round(visMean, 2), occluded_frames: occluded, interpolated_frames: interpolated, visibility_threshold: visibility, fill_max_frames: fillMax, warnings },
  };
}

function estimateFps(frames) {
  if (frames.length < 3) return null;
  const span = frames.at(-1).t - frames[0].t;
  return span > 0 ? (frames.length - 1) / span : null;
}

// ---- CSV ----
const cell = (v) => {
  if (v === null || v === undefined) return '';
  const s = typeof v === 'number' ? String(round(v, 3)) : String(v);
  return /[",\n\r]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
};
const line = (cells) => cells.map(cell).join(',');

export const SHOT_COLUMNS = [
  'n', 'recorded_at', 'result', 'fps',
  'stance_lateral_from_center_m', 'stance_height_m', 'movement_onset_ms',
  'com_dx_m', 'com_dy_m', 'reach_x_m', 'reach_y_m', 'reach_limb',
  'pose_visibility_mean', 'occluded_frames', 'interpolated_frames', 'visibility_threshold', 'fill_max_frames', 'pose_model', 'warnings', 'note',
];

export function shotsCsv(records) {
  const rows = records.map((r) => {
    const a = r.analysis ?? {};
    return line([
      r.n, r.recorded_at, r.result, a.fps,
      a.stance_position_m?.lateral_from_center, a.stance_position_m?.height, a.movement_onset_ms,
      a.com_displacement_m?.dx, a.com_displacement_m?.dy,
      a.reach_point_goal_m?.x, a.reach_point_goal_m?.y, a.reach_point_goal_m?.limb,
      a.quality?.pose_visibility_mean, a.quality?.occluded_frames, a.quality?.interpolated_frames,
      a.quality?.visibility_threshold, a.quality?.fill_max_frames, r.pose_model, (a.quality?.warnings ?? []).join(' / '), r.note,
    ]);
  });
  return `${SHOT_COLUMNS.join(',')}\n${rows.join('\n')}\n`;
}

// 研究用：1本ごと・1コマごと・33点の座標（画像座標とゴール面座標）
export function jointsCsv(records) {
  // world_* は骨格検出が推定した3D座標（腰が原点、m）。x＝映像の右、y＝上、z＝カメラから遠ざかる向き（シューターの方）
  const head = ['shot_n', 't_sec', 'rel_ms', 'joint', 'img_x', 'img_y', 'visibility', 'goal_x_m', 'goal_y_m', 'world_x_m', 'world_y_m', 'world_z_m', 'interpolated'];
  const rows = [];
  for (const r of records) {
    for (const f of r.joints ?? []) {
      for (let j = 0; j < 33; j++) {
        const p = f.lm?.[j], g = f.goal?.[j];
        const w = f.world?.[j];
        rows.push(line([r.n, f.t, f.rel_ms, j, p?.[0], p?.[1], p?.[2], g?.x, g?.y, w?.[0], w === null || w === undefined ? null : -w[1], w === null || w === undefined ? null : -w[2], f.interp?.includes(j) ? 1 : 0]));
      }
    }
  }
  return `${head.join(',')}\n${rows.join('\n')}\n`;
}
