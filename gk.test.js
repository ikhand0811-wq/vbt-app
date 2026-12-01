import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  solveHomography, applyHomography, GoalCalibration, detectOnset, reachPoint, analyzeShot,
  shotsCsv, jointsCsv, LIMBS, GOAL_W, GOAL_H, fillGaps, VISIBLE_NET,
  roiFromCorners, mapFromRoi, smoothFrames, lineIntersect, cornersFromLines,
} from './gk.js';
import { smoothSeries } from './filters.js';

const near = (a, b, tol, msg) =>
  assert.ok(Math.abs(a - b) <= tol, `${msg ?? ''} expected ${b}±${tol}, got ${a}`);

// ゴール裏のカメラの見え方を作る：ゴール面（シューターから見た座標）→ 画像
// カメラはゴール裏なので左右が逆になり、少し斜めから見ている
const camera = solveHomography(
  [{ x: 3, y: 2 }, { x: 0, y: 2 }, { x: 3, y: 0 }, { x: 0, y: 0 }],
  [{ x: 380, y: 150 }, { x: 930, y: 170 }, { x: 360, y: 560 }, { x: 960, y: 540 }],
);
const toImage = (g) => applyHomography(camera, g);
const corners = {
  topLeft: toImage({ x: 3, y: 2 }), topRight: toImage({ x: 0, y: 2 }),
  bottomLeft: toImage({ x: 3, y: 0 }), bottomRight: toImage({ x: 0, y: 0 }),
};

test('ゴール中央などの既知の位置を 5cm 以内で変換する', () => {
  const calib = new GoalCalibration(corners);
  for (const g of [{ x: 1.5, y: 1 }, { x: 0.2, y: 0.3 }, { x: 2.8, y: 1.9 }, { x: 0, y: 0 }, { x: 3, y: 2 }]) {
    const back = calib.toGoal(toImage(g));
    near(back.x, g.x, 0.05, 'x');
    near(back.y, g.y, 0.05, 'y');
  }
});

test('ゴール面から画像へも戻せる（枠を描くため）', () => {
  const calib = new GoalCalibration(corners);
  const p = calib.toImage({ x: 1.5, y: 1 });
  const q = toImage({ x: 1.5, y: 1 });
  near(p.x, q.x, 0.5); near(p.y, q.y, 0.5);
});

test('映像の左はシューターから見て右になる', () => {
  const calib = new GoalCalibration(corners);
  assert.ok(calib.toGoal(corners.topLeft).x > 2.9);
  assert.ok(calib.toGoal(corners.topRight).x < 0.1);
});

test('4点が一直線などで変換が作れないときは知らせる', () => {
  const bad = { topLeft: { x: 0, y: 0 }, topRight: { x: 1, y: 0 }, bottomLeft: { x: 2, y: 0 }, bottomRight: { x: 3, y: 0 } };
  assert.throws(() => new GoalCalibration(bad));
});

// 30 コマ/秒の重心の動き。moveAt から横へ動き出す
function comSeries({ moveAt, from = 0, to = 3, fps = 30, noise = 0.003, seed = 3, gaps = [] }) {
  let s = seed;
  const rand = () => ((s = (s * 16807) % 2147483647) / 2147483647) - 0.5;
  const out = [];
  for (let i = 0; i <= (to - from) * fps; i++) {
    const t = from + i / fps;
    const dt = t - moveAt;
    const x = 1.5 + (dt > 0 ? 2.5 * dt * dt : 0) + rand() * noise; // 加速して動く
    const missing = gaps.some(([a, b]) => t >= a && t <= b);
    out.push({ t, p: missing ? null : { x, y: 0.9 + rand() * noise } });
  }
  return out;
}

test('リリースの 200ms 前の動き出しを 2 コマ以内で捉える', () => {
  const r = detectOnset(comSeries({ moveAt: 1.8 }), 2.0);
  assert.equal(r.error, undefined, r.error);
  assert.ok(Math.abs(r.ms - -200) <= 67, `got ${r.ms}`);
});

test('リリース後の動き出しはプラスになる', () => {
  const r = detectOnset(comSeries({ moveAt: 2.1 }), 2.0);
  assert.ok(Math.abs(r.ms - 100) <= 67, `got ${r.ms}`);
});

test('動かなければ動き出しは出さない', () => {
  const r = detectOnset(comSeries({ moveAt: 99 }), 2.0, { searchTo: 2.5 });
  assert.equal(r.ms, null);
  assert.match(r.error, /動き出し/);
});

test('静止区間で骨格を見失っていたら推測しない', () => {
  const r = detectOnset(comSeries({ moveAt: 1.8, gaps: [[1.0, 1.6]] }), 2.0);
  assert.equal(r.ms, null);
  assert.match(r.error, /静止区間/);
});

test('静止区間で動いていたら推測しない', () => {
  const r = detectOnset(comSeries({ moveAt: 1.0 }), 2.0);
  assert.equal(r.ms, null);
  assert.match(r.error, /静止区間/);
});

// 骨格のコマを作る：重心（腰）と手足をゴール面座標で与え、画像座標に直す
function poseFrame(t, { hip, lw, rw, la, ra }, vis = 0.9) {
  const lm = Array.from({ length: 33 }, () => null);
  const put = (i, g) => { const p = toImage(g); lm[i] = [p.x, p.y, vis]; };
  put(23, { x: hip.x - 0.1, y: hip.y }); put(24, { x: hip.x + 0.1, y: hip.y });
  put(LIMBS.left_hand, lw); put(LIMBS.right_hand, rw);
  put(LIMBS.left_foot, la); put(LIMBS.right_foot, ra);
  return { t, lm };
}

test('到達のころに最も遠くへ届いた手足を返す', () => {
  const calib = new GoalCalibration(corners);
  const frames = [];
  for (let i = 0; i <= 90; i++) {
    const t = i / 30;
    const reach = t > 2.2 ? Math.min(1, (t - 2.2) * 3) : 0;
    frames.push(poseFrame(t, {
      hip: { x: 1.5, y: 0.9 },
      lw: { x: 1.2, y: 1.2 }, rw: { x: 1.8, y: 1.2 },
      la: { x: 1.3 - 1.0 * reach, y: 0.05 + 0.25 * reach }, ra: { x: 1.7, y: 0.05 },
    }));
  }
  const r = reachPoint(frames, calib, 2.6, { x: 1.5, y: 0.9 });
  assert.equal(r.limb, 'left_foot');
  near(r.x, 0.3, 0.06); near(r.y, 0.3, 0.06);
});

test('1本を解析すると指示書の項目がそろう', () => {
  const calib = new GoalCalibration(corners);
  const frames = [];
  for (let i = 0; i <= 90; i++) {
    const t = i / 30;
    const dx = t > 1.8 ? -2.5 * (t - 1.8) ** 2 : 0; // シューターから見て左へ
    frames.push(poseFrame(t, {
      hip: { x: 1.2 + dx, y: 0.9 },
      lw: { x: 0.9 + dx, y: 1.2 }, rw: { x: 1.5 + dx, y: 1.2 },
      la: { x: 1.0 + dx * 1.5, y: 0.05 }, ra: { x: 1.4, y: 0.05 },
    }));
  }
  const r = analyzeShot(frames, calib, 2.0, 2.4, { fps: 30 });
  near(r.stance_position_m.lateral_from_center, -0.3 - 0.1, 0.06); // リリース時点で少し動いている
  assert.ok(Math.abs(r.movement_onset_ms - -200) <= 67, `onset ${r.movement_onset_ms}`);
  assert.ok(r.com_displacement_m.dx < -0.3);
  assert.equal(r.reach_point_goal_m.limb, 'left_foot');
  assert.equal(r.quality.occluded_frames, 0);
  assert.ok(r.quality.warnings.some((w) => /33ms/.test(w)));
});

test('到達がリリースより前なら解析しない', () => {
  const calib = new GoalCalibration(corners);
  assert.throws(() => analyzeShot([], calib, 2.0, 1.5), /到達/);
});

test('CSV は数値を丸め、カンマや改行を含む値を囲む', () => {
  const rec = {
    n: 1, recorded_at: '2026-11-30T10:00:00', result: 'セーブ',
    note: 'a,b\nc',
    analysis: {
      fps: 30, stance_position_m: { lateral_from_center: -0.3214 }, movement_onset_ms: -183,
      com_displacement_m: { dx: -0.85, dy: -0.2 }, reach_point_goal_m: { x: 0.45, y: 0.3, limb: 'left_foot' },
      quality: { pose_visibility_mean: 0.88, occluded_frames: 3, warnings: ['x'] },
    },
    joints: [{ t: 1.0, rel_ms: -1000, lm: Array.from({ length: 33 }, () => [1.23456, 2, 0.9]), goal: Array.from({ length: 33 }, () => ({ x: 1.5, y: 1 })) }],
  };
  const a = shotsCsv([rec]);
  assert.match(a.split('\n')[0], /movement_onset_ms/);
  assert.match(a, /-0\.321/);
  assert.match(a, /"a,b\nc"/);
  const b = jointsCsv([rec]);
  assert.equal(b.trim().split('\n').length, 1 + 33);
  assert.match(b.split('\n')[0], /interpolated$/);
  assert.match(b, /1\.23/);
});

test('ゴールの大きさは 3m×2m', () => {
  assert.equal(GOAL_W, 3);
  assert.equal(GOAL_H, 2);
});

// 1つの関節だけの、等速で動くコマ列（missing のコマは見えない）
function track(n, missing = [], vis = 0.9) {
  return Array.from({ length: n }, (_, i) => {
    const lm = Array.from({ length: 33 }, () => null);
    lm[23] = missing.includes(i) ? [0, 0, 0.1] : [100 + 10 * i, 200, vis];
    return { t: i / 30, lm };
  });
}

test('3コマまでの欠けは前後から直線で補い、補ったことを記録する', () => {
  const out = fillGaps(track(10, [4, 5, 6]), { maxGap: 3 });
  assert.deepEqual(out[5].lm[23].slice(0, 2), [150, 200]);
  assert.deepEqual(out[5].interp, [23]);
  assert.deepEqual(out[3].interp, []);
});

test('長い欠けは補わない', () => {
  const out = fillGaps(track(12, [3, 4, 5, 6, 7]), { maxGap: 3 });
  assert.equal(out[5].lm[23][2], 0.1);
  assert.deepEqual(out[5].interp, []);
});

test('補う設定を 0 にすれば補わない', () => {
  const out = fillGaps(track(10, [5]), { maxGap: 0 });
  assert.deepEqual(out[5].interp, []);
});

test('元のコマは書き換えない', () => {
  const frames = track(10, [5]);
  fillGaps(frames, { maxGap: 3 });
  assert.equal(frames[5].lm[23][2], 0.1);
});

test('両端の欠けは補わない（前後のどちらかがないため）', () => {
  const out = fillGaps(track(8, [0, 1, 7]), { maxGap: 3 });
  assert.deepEqual(out[0].interp, []);
  assert.deepEqual(out[7].interp, []);
});

test('ネット越しの基準なら、見えている度合いが低い関節も使う', () => {
  const calib = new GoalCalibration(corners);
  const frames = [];
  for (let i = 0; i <= 90; i++) {
    const t = i / 30;
    const dx = t > 1.8 ? -2.5 * (t - 1.8) ** 2 : 0;
    frames.push(poseFrame(t, {
      hip: { x: 1.2 + dx, y: 0.9 }, lw: { x: 0.9 + dx, y: 1.2 }, rw: { x: 1.5 + dx, y: 1.2 },
      la: { x: 1.0 + dx * 1.5, y: 0.05 }, ra: { x: 1.4, y: 0.05 },
    }, 0.4));
  }
  const std = analyzeShot(frames, calib, 2.0, 2.4, { fps: 30 });
  assert.equal(std.movement_onset_ms, null);
  const net = analyzeShot(frames, calib, 2.0, 2.4, { fps: 30, visibility: VISIBLE_NET });
  assert.ok(Math.abs(net.movement_onset_ms - -200) <= 67, `onset ${net.movement_onset_ms}`);
  assert.equal(net.quality.visibility_threshold, VISIBLE_NET);
});

test('静止区間の短い欠けは補って、動き出しを出す', () => {
  const calib = new GoalCalibration(corners);
  const frames = [];
  for (let i = 0; i <= 90; i++) {
    const t = i / 30;
    const dx = t > 1.8 ? -2.5 * (t - 1.8) ** 2 : 0;
    const f = poseFrame(t, {
      hip: { x: 1.2 + dx, y: 0.9 }, lw: { x: 0.9 + dx, y: 1.2 }, rw: { x: 1.5 + dx, y: 1.2 },
      la: { x: 1.0 + dx * 1.5, y: 0.05 }, ra: { x: 1.4, y: 0.05 },
    });
    // ネットで 2 コマずつ腰が隠れる
    if ([33, 34, 42, 43].includes(i)) { f.lm[23] = null; f.lm[24] = null; }
    frames.push(f);
  }
  const r = analyzeShot(frames, calib, 2.0, 2.4, { fps: 30 });
  assert.ok(Math.abs(r.movement_onset_ms - -200) <= 67, `onset ${r.movement_onset_ms}`);
  assert.equal(r.quality.interpolated_frames, 4);
  assert.ok(r.quality.warnings.some((w) => /補った/.test(w)));
  const none = analyzeShot(frames, calib, 2.0, 2.4, { fps: 30, fillMax: 0 });
  assert.equal(none.quality.interpolated_frames, 0);
  assert.equal(none.quality.occluded_frames, 4);
});

test('記録の始まりが遅くて静止区間がないときは、そう伝える', () => {
  const r = detectOnset(comSeries({ moveAt: 1.8, from: 1.5 }), 2.0);
  assert.equal(r.ms, null);
  assert.match(r.error, /記録の始まり/);
});

test('ゴールより広めに切り出し、画面からははみ出さない', () => {
  const roi = roiFromCorners(corners, 1280, 720);
  assert.ok(roi.x >= 0 && roi.y >= 0 && roi.x + roi.w <= 1280 && roi.y + roi.h <= 720);
  for (const p of Object.values(corners)) {
    assert.ok(p.x > roi.x && p.x < roi.x + roi.w && p.y > roi.y && p.y < roi.y + roi.h);
  }
  assert.ok(roi.w < 1280 || roi.h < 720, '少しは切り出している');
});

test('ゴールを合わせていなければ画面全体', () => {
  assert.deepEqual(roiFromCorners(null, 1280, 720), { x: 0, y: 0, w: 1280, h: 720 });
});

test('切り出した中の位置を元の画像の座標に戻す', () => {
  assert.deepEqual(mapFromRoi({ x: 0.5, y: 0.25, visibility: 0.8 }, { x: 100, y: 40, w: 600, h: 400 }), [400, 140, 0.8]);
});

test('揺れを抑えても動き出しの時刻はずれず、揺れは減る', () => {
  const calib = new GoalCalibration(corners);
  let s = 5;
  const rand = () => ((s = (s * 16807) % 2147483647) / 2147483647) - 0.5;
  const frames = [];
  for (let i = 0; i <= 90; i++) {
    const t = i / 30;
    const dx = t > 1.8 ? -2.5 * (t - 1.8) ** 2 : 0;
    const f = poseFrame(t, {
      hip: { x: 1.2 + dx, y: 0.9 }, lw: { x: 0.9 + dx, y: 1.2 }, rw: { x: 1.5 + dx, y: 1.2 },
      la: { x: 1.0 + dx * 1.5, y: 0.05 }, ra: { x: 1.4, y: 0.05 },
    });
    for (const j of [23, 24]) { f.lm[j][0] += rand() * 6; f.lm[j][1] += rand() * 6; } // ±3px の揺れ
    frames.push(f);
  }
  const sm = smoothFrames(frames, { smoothSeries });
  const r = analyzeShot(sm, calib, 2.0, 2.4, { fps: 30 });
  assert.ok(Math.abs(r.movement_onset_ms - -200) <= 67, `onset ${r.movement_onset_ms}`);
  // 静止区間の腰の揺れが減っている
  const spread = (fs) => { const xs = fs.slice(20, 50).map((f) => f.lm[23][0]); const m = xs.reduce((a, b) => a + b, 0) / xs.length; return Math.sqrt(xs.reduce((a, b) => a + (b - m) ** 2, 0) / xs.length); };
  assert.ok(spread(sm) < spread(frames) * 0.6, `${spread(sm)} vs ${spread(frames)}`);
  // 元のコマは書き換えない
  assert.notEqual(sm[30].lm[23][0], frames[30].lm[23][0]);
});

test('線で合わせる：見えている所の2点ずつから、画面の外の角も求める', () => {
  // 本当の角（上の2つは画面の外、y < 0）
  const tl = { x: 200, y: -80 }, tr = { x: 1100, y: -60 }, bl = { x: 150, y: 650 }, br = { x: 1150, y: 680 };
  const on = (a, b, t) => ({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t });
  const lines = {
    left: [on(tl, bl, 0.3), on(tl, bl, 0.9)],
    right: [on(tr, br, 0.2), on(tr, br, 0.8)],
    top: [on(tl, tr, 0.4), on(tl, tr, 0.6)],
    bottom: [on(bl, br, 0.1), on(bl, br, 0.7)],
  };
  const c = cornersFromLines(lines, 1280, 720);
  for (const [k, want] of Object.entries({ topLeft: tl, topRight: tr, bottomLeft: bl, bottomRight: br })) {
    assert.ok(Math.hypot(c[k].x - want.x, c[k].y - want.y) < 1e-6, `${k}`);
  }
  // そのままゴールの変換に使える
  const g = new GoalCalibration(c);
  const m = g.toGoal(on(on(tl, br, 0.5), on(tr, bl, 0.5), 0.5));
  assert.ok(Math.abs(m.x - 1.5) < 0.2 && Math.abs(m.y - 1.0) < 0.2, JSON.stringify(m));
});

test('線で合わせる：2点が近すぎる、平行に近いときは断る', () => {
  const ok = { left: [{ x: 100, y: 100 }, { x: 100, y: 600 }], right: [{ x: 1100, y: 100 }, { x: 1100, y: 600 }],
    top: [{ x: 300, y: 80 }, { x: 900, y: 80 }], bottom: [{ x: 300, y: 650 }, { x: 900, y: 650 }] };
  assert.doesNotThrow(() => cornersFromLines(ok, 1280, 720));
  assert.throws(() => cornersFromLines({ ...ok, top: [{ x: 300, y: 80 }, { x: 305, y: 80 }] }, 1280, 720), /近すぎ/);
  assert.throws(() => cornersFromLines({ ...ok, top: [{ x: 100, y: 100 }, { x: 102, y: 700 }] }, 1280, 720), /平行/);
  assert.equal(lineIntersect([{ x: 0, y: 0 }, { x: 1, y: 0 }], [{ x: 0, y: 1 }, { x: 1, y: 1 }]), null);
});

test('角が画面の外でも、切り出しは画面の中に収まる', () => {
  const r = roiFromCorners({ topLeft: { x: -300, y: -200 }, topRight: { x: 1500, y: -200 }, bottomLeft: { x: 100, y: 650 }, bottomRight: { x: 1200, y: 650 } }, 1280, 720);
  assert.ok(r.x >= 0 && r.y >= 0 && r.x + r.w <= 1280 && r.y + r.h <= 720, JSON.stringify(r));
});
