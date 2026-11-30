// GKモードの画面と操作。計算は gk.js、カメラと骨格検出は app.js が受け持つ。
import {
  GoalCalibration, analyzeShot, comOf, shotsCsv, jointsCsv, GOAL_W, GOAL_H, LIMBS, LIMB_NAMES, VISIBLE,
  fillGaps, VISIBLE_NET, FILL_MAX, roiFromCorners, mapFromRoi, smoothFrames,
} from './gk.js?v=14';
import { worldOf, project, VIEWS } from './gk3d.js?v=14';
import { smoothSeries } from './filters.js?v=14';

const REC_MAX_SEC = 60;           // 1回の記録の最長（秒）
const IMAGE_LONG_SIDE = 640;      // 見返し用に貯める画像の大きさ
const ROI_LONG_SIDE = 960;        // 高精度で解析し直すために貯める、ゴール周りの切り出しの大きさ
const JOINTS_BEFORE = 1.0;        // 研究用CSVに残す範囲（リリースの何秒前から）
const JOINTS_AFTER = 0.5;         // 〃（到達の何秒後まで）
const BONES = [
  [11, 12], [11, 13], [13, 15], [12, 14], [14, 16], [11, 23], [12, 24], [23, 24],
  [23, 25], [25, 27], [24, 26], [26, 28], [27, 29], [28, 30], [29, 31], [30, 32],
];
const CORNER_NAMES = ['左上', '右上', '左下', '右下'];
const CORNER_KEYS = ['topLeft', 'topRight', 'bottomLeft', 'bottomRight'];

const $ = (id) => document.getElementById(id);

// makeRefiner：高精度モデル（heavy）の骨格検出を作って返す（app.js から）。使えなければ null
export function createGKMode({ canvas, settings, save, getFps, setStatusText, makeRefiner }) {
  const ctx = canvas.getContext('2d');
  const ui = Object.fromEntries([
    'gkPanel', 'gkBar', 'gkCalib', 'gkStatus', 'gkRec', 'gkLive', 'gkPlay', 'gkBack', 'gkFwd', 'gkSeek', 'gkMarks',
    'gkRelease', 'gkArrival', 'gkPos', 'gkGoal', 'gkOnset', 'gkOnsetNote', 'gkStance', 'gkDisp',
    'gkReach', 'gkWarn', 'gkRecord', 'gkList', 'gkCsvShots', 'gkCsvJoints', 'gkClear', 'gkHint',
    'gkVis', 'gkFill', 'gkRate', 'gk3d', 'gk3dNote',
    'gkRefine', 'gkRefineBox', 'gkRefineText', 'gkRefineProg', 'gkRefineSkip', 'gkModel',
  ].map((id) => [id, $(id)]));
  const goalCtx = ui.gkGoal.getContext('2d');
  // 見えている度合いの基準（標準 0.5／ネット越し 0.3）と、何コマまでの欠けを補うか
  const vis = () => settings.gkVis ?? VISIBLE;
  const fillMax = () => settings.gkFill ?? FILL_MAX;
  const seen = (p) => Boolean(p) && (p[2] ?? 1) >= vis();
  const recent = [];             // 直近のコマで腰が取れたか（検出率の表示用）
  const ctx3d = ui.gk3d.getContext('2d');
  const view3d = { ...VIEWS.shooter };   // 初めはシューター側（GK の正面）から見る
  const capCanvas = document.createElement('canvas');
  const capCtx = capCanvas.getContext('2d');

  let active = false;
  let calib = null;
  let calibrating = null;        // { pts: [] }
  let frames = [];               // 記録したコマ { t, lm: [[x,y,v]×33] | null, world, blob, w, h }
  let inflight = 0;
  let state = 'live';            // 'live'（映すだけ）| 'rec'（記録中）| 'review'（記録を見返す）
  let viewT = null;              // 見返しているコマの時刻
  let playing = false;           // 見返し中に再生しているか
  let rate = 1;                  // 再生の速さ
  let lastTick = null;           // 再生の時間を進めるための前回の時刻（ms）
  let recRoi = null;             // 記録中のゴール周りの切り出し範囲
  let poseModel = null;          // この記録の骨格をどのモデルで出したか
  let refiner = null;            // 高精度モデル（一度作ったら使い回す）
  let refinerTs = 0;             // 高精度モデルに渡す時刻（増え続けないといけない）
  let skipRefine = false;
  const refineOn = () => settings.gkRefine !== false;
  let marks = { release: null, arrival: null };
  let analysis = null;
  let analysisError = null;
  let liveCom = null;
  let shown = { t: null, bmp: null };
  let decoding = false;
  const input = { result: null, goal_zone: null, consistency: null };
  const records = [];

  try {
    if (settings.gkCorners) calib = new GoalCalibration(settings.gkCorners);
  } catch { calib = null; }

  // ---- 表示の切り替え ----
  function activate() {
    active = true;
    ui.gkPanel.hidden = false;
    ui.gkBar.hidden = false;
    updateStatus();
    renderPanel();
  }

  function deactivate() {
    if (state === 'analyzing') skipRefine = true;
    active = false;
    state = 'live';
    playing = false;
    calibrating = null;
    ui.gkPanel.hidden = true;
    ui.gkBar.hidden = true;
    frames = [];
  }

  function updateStatus() {
    if (calibrating) {
      setStatusText(`ゴール：画面で見て「${CORNER_NAMES[calibrating.pts.length]}」の角をタップ（${calibrating.pts.length + 1}/4）`, 'ng');
    } else if (calib) {
      setStatusText('ゴール：設定済み', 'ok');
    } else {
      setStatusText('ゴール：未設定（「ゴールを合わせる」）', 'ng');
    }
  }

  // ---- 毎コマ（app.js から） ----
  // src: 今のコマを描いたキャンバス、lms: MediaPipe の結果（0〜1 の座標）
  function onFrame(t, lms, src, world) {
    if (!active) return;
    const w = src.width, h = src.height;
    const lm = lms ? lms.map((p) => [p.x * w, p.y * h, p.visibility ?? 1]) : null;
    const wl = world ? world.map((p) => [p.x, p.y, p.z, p.visibility ?? 1]) : null;
    const frame = { t, lm, world: wl, blob: null, w, h };
    if (state === 'analyzing') return;
    if (state === 'rec') {
      frames.push(frame);
      storeImage(frame, src);
      if (refineOn()) storeRoi(frame, src);
      if (t - frames[0].t >= REC_MAX_SEC) stopRec(true);
    }

    const c = comOf(lm, vis());
    liveCom = c && calib ? calib.toGoal(c) : null;
    recent.push(Boolean(c));
    if (recent.length > 60) recent.shift();
    if (recent.length >= 10 && frames.length % 10 === 0) {
      const rate = Math.round((recent.filter(Boolean).length / recent.length) * 100);
      ui.gkRate.textContent = `検出率 ${rate}%（直近2秒）`;
      ui.gkRate.className = rate >= 90 ? 'ok' : rate >= 70 ? 'mid' : 'ng';
    }

    if (state === 'review') {
      advancePlayback();
      drawPaused();
      return;
    }
    ctx.drawImage(src, 0, 0, canvas.width, canvas.height);
    drawOverlay(lm);
    drawGoal();
    draw3d(frame);
    updateBar();
    ui.gkPos.textContent = state === 'rec' ? `● 記録中 ${(t - frames[0].t).toFixed(1)}秒` : 'ライブ';
  }

  // ゴール周りを、なるべく元の解像度のまま切り出して残す
  function storeRoi(frame, src) {
    recRoi ??= roiFromCorners(calib?.corners ?? null, src.width, src.height);
    const roi = recRoi;
    const k = Math.min(1, ROI_LONG_SIDE / Math.max(roi.w, roi.h));
    const c = document.createElement('canvas');
    c.width = Math.round(roi.w * k);
    c.height = Math.round(roi.h * k);
    c.getContext('2d').drawImage(src, roi.x, roi.y, roi.w, roi.h, 0, 0, c.width, c.height);
    frame.roi = roi;
    c.toBlob((blob) => { frame.roiBlob = blob; }, 'image/jpeg', 0.85);
  }

  // 記録したコマの画像の圧縮が終わるのを待つ（コマを作り直す前に。最長3秒）
  async function waitImages() {
    for (let w = 0; w < 150 && frames.some((f) => !f.blob || (refineOn() && !f.roiBlob)); w++) {
      await new Promise((r) => setTimeout(r, 20));
    }
  }

  // ---- 記録したあと、高精度モデルで解析し直す ----
  async function refine() {
    state = 'analyzing';
    skipRefine = false;
    ui.gkRefineBox.hidden = false;
    ui.gkRefineProg.value = 0;
    ui.gkRefineText.textContent = '高精度モデルを準備中…（初回は約30MBを読み込みます）';
    updateBar();
    let used = false;
    try {
      refiner ??= await makeRefiner?.();
    } catch (err) { console.error(err); refiner = null; }
    if (refiner && !skipRefine) {
      used = true;
      for (let i = 0; i < frames.length; i++) {
        if (skipRefine) { used = false; break; }
        const f = frames[i];
        // 切り出しの圧縮が終わるのを待つ
        for (let w = 0; !f.roiBlob && w < 50; w++) await new Promise((r) => setTimeout(r, 20));
        f.lmLive = f.lm;
        f.worldLive = f.world;
        if (!f.roiBlob) continue;
        try {
          const bmp = await createImageBitmap(f.roiBlob);
          refinerTs = Math.max(refinerTs + 1, Math.round(f.t * 1000));
          const res = refiner.detectForVideo(bmp, refinerTs);
          bmp.close?.();
          const p = res.landmarks?.[0];
          const wl = res.worldLandmarks?.[0];
          f.lm = p ? p.map((q) => mapFromRoi(q, f.roi)) : null;
          f.world = wl ? wl.map((q) => [q.x, q.y, q.z, q.visibility ?? 1]) : null;
        } catch (err) {
          console.error(err);
          f.lm = f.lmLive;
          f.world = f.worldLive;
        }
        ui.gkRefineProg.value = (i + 1) / frames.length;
        ui.gkRefineText.textContent = `高精度で解析し直しています… ${i + 1} / ${frames.length} コマ`;
        await new Promise((r) => setTimeout(r, 0)); // 画面が固まらないように
      }
      // 途中でやめたときは、すべてその場の検出に戻す（混ざらないように）
      if (!used) for (const f of frames) { if (f.lmLive !== undefined) { f.lm = f.lmLive; f.world = f.worldLive; } }
    }
    poseModel = used ? 'heavy（記録後に解析し直し）' : 'full（その場の検出）';
    // どちらの場合も、前後の両方向から揺れを抑える
    await waitImages();
    frames = smoothFrames(frames, { visibility: VISIBLE_NET, smoothSeries });
    ui.gkRefineBox.hidden = true;
    ui.gkModel.textContent = `骨格：${used ? '高精度モデルで解析済み・揺れ補正あり' : refineOn() && !refiner ? '高精度モデルを読み込めなかったため、その場の検出・揺れ補正あり' : 'その場の検出・揺れ補正あり'}`;
    enterReview();
  }

  // 見返し中の再生：経過時間 × 速さだけ進める
  function advancePlayback() {
    const now = performance.now();
    if (playing && lastTick !== null && frames.length) {
      viewT += ((now - lastTick) / 1000) * rate;
      if (viewT >= frames.at(-1).t) { viewT = frames.at(-1).t; playing = false; }
    }
    lastTick = now;
  }

  // 記録したコマは全部、縮小した画像も残す（見返すときに骨格と画像のコマがずれないように）。
  // 圧縮は順番待ちになるだけなので、間引かない
  function storeImage(frame, src) {
    const k = Math.min(1, IMAGE_LONG_SIDE / Math.max(src.width, src.height));
    const w = Math.round(src.width * k), h = Math.round(src.height * k);
    if (capCanvas.width !== w || capCanvas.height !== h) { capCanvas.width = w; capCanvas.height = h; }
    capCtx.drawImage(src, 0, 0, w, h);
    inflight++;
    // 同じキャンバスを使い回すと前のコマの絵で上書きされるので、コマごとに複製してから圧縮する
    const c = document.createElement('canvas');
    c.width = w; c.height = h;
    c.getContext('2d').drawImage(capCanvas, 0, 0);
    c.toBlob((blob) => { inflight--; frame.blob = blob; }, 'image/jpeg', 0.75);
  }

  // ---- 描画 ----
  function drawOverlay(lm, highlight = null) {
    const unit = Math.max(2, canvas.width / 400);
    if (calib) {
      const c = ['topLeft', 'topRight', 'bottomRight', 'bottomLeft'].map((k) => calib.corners[k]);
      ctx.strokeStyle = 'rgba(255, 210, 63, .9)';
      ctx.lineWidth = unit;
      ctx.beginPath();
      c.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
      ctx.closePath();
      ctx.stroke();
    }
    if (calibrating) {
      ctx.fillStyle = '#ffd23f';
      for (const p of calibrating.pts) { ctx.beginPath(); ctx.arc(p.x, p.y, unit * 4, 0, Math.PI * 2); ctx.fill(); }
    }
    if (!lm) return;
    ctx.strokeStyle = highlight ?? 'rgba(255,255,255,.6)';
    ctx.lineWidth = unit;
    ctx.beginPath();
    for (const [a, b] of BONES) {
      if (!seen(lm[a]) || !seen(lm[b])) continue;
      ctx.moveTo(lm[a][0], lm[a][1]);
      ctx.lineTo(lm[b][0], lm[b][1]);
    }
    ctx.stroke();
    const c = comOf(lm, vis());
    if (c) {
      ctx.fillStyle = '#35d6a4';
      ctx.beginPath();
      ctx.arc(c.x, c.y, unit * 4, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  function frameAt(t) {
    let best = null;
    for (const f of frames) if (!best || Math.abs(f.t - t) < Math.abs(best.t - t)) best = f;
    return best;
  }

  async function drawPaused() {
    const f = viewT === null ? null : frameAt(viewT);
    if (!f) return;
    if (shown.t !== f.t && f.blob && !decoding) {
      decoding = true;
      try {
        const bmp = await createImageBitmap(f.blob);
        shown.bmp?.close?.();
        shown = { t: f.t, bmp };
      } catch (err) { console.error(err); } finally { decoding = false; }
    }
    // 違うコマの画像は出さない（骨格と画像のコマがずれるため）
    if (shown.bmp && shown.t === f.t) {
      ctx.drawImage(shown.bmp, 0, 0, canvas.width, canvas.height);
    } else {
      ctx.fillStyle = '#000';
      ctx.fillRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = '#8d99a5';
      ctx.font = `${Math.round(canvas.width / 40)}px sans-serif`;
      ctx.fillText(f.blob ? '画像を読み込み中…' : '画像の準備中…', 20, canvas.height / 2);
    }
    const color = f.t === marks.release ? '#ff9f43' : f.t === marks.arrival ? '#ff4d4d' : null;
    drawOverlay(f.lm, color);
    draw3d(f);
    updateBar();
    ui.gkPos.textContent = posText(f.t);
  }

  // ---- 3D表示 ----
  // 左右は GK 本人の左（MediaPipe の奇数番号）をオレンジ、右を青で描く
  const sideColor = (a, b) => (a % 2 === 1 && b % 2 === 1 ? '#ff9f43' : a % 2 === 0 && b % 2 === 0 && a > 10 ? '#4da3ff' : '#eef2f5');
  let last3d = null;

  function draw3d(frame) {
    if (frame) last3d = frame;
    const f = last3d;
    const W = ui.gk3d.width, H = ui.gk3d.height;
    ctx3d.fillStyle = '#0e1113';
    ctx3d.fillRect(0, 0, W, H);
    const opt = { scale: H / 2.4, cx: W / 2, cy: H * 0.42 };
    const pts = f?.world ? worldOf(f.world, vis()) : null;

    // 床（足の一番低いところ）に 0.5m ごとの格子を描く
    const feet = pts ? [27, 28, 29, 30, 31, 32].map((j) => pts[j]).filter(Boolean) : [];
    const floorY = feet.length ? Math.min(...feet.map((p) => p.y)) : -0.9;
    ctx3d.strokeStyle = '#232a31';
    ctx3d.lineWidth = 1;
    for (let i = -2; i <= 2; i++) {
      for (const [a, b] of [[{ x: i * 0.5, z: -1 }, { x: i * 0.5, z: 1 }], [{ x: -1, z: i * 0.5 }, { x: 1, z: i * 0.5 }]]) {
        const [p, q] = project([{ ...a, y: floorY }, { ...b, y: floorY }], view3d, opt);
        ctx3d.beginPath(); ctx3d.moveTo(p.sx, p.sy); ctx3d.lineTo(q.sx, q.sy); ctx3d.stroke();
      }
    }
    // シューターの方向を示す矢印（床の上）
    const [s0, s1] = project([{ x: 0, y: floorY, z: 0.6 }, { x: 0, y: floorY, z: 1.0 }], view3d, opt);
    ctx3d.strokeStyle = '#8d99a5';
    ctx3d.beginPath(); ctx3d.moveTo(s0.sx, s0.sy); ctx3d.lineTo(s1.sx, s1.sy); ctx3d.stroke();
    ctx3d.fillStyle = '#8d99a5';
    ctx3d.font = '11px sans-serif';
    ctx3d.fillText('シューター', s1.sx + 4, s1.sy);

    // リリースのコマの姿勢を薄く重ねる（止めて別のコマを見ているとき）
    if (state === 'review' && marks.release !== null && f && f.t !== marks.release) {
      const r = frameAt(marks.release);
      if (r?.world) drawSkeleton3d(project(worldOf(r.world, vis()), view3d, opt), 'rgba(255, 159, 67, .28)', true);
    }
    if (!pts) {
      ctx3d.fillStyle = '#8d99a5';
      ctx3d.fillText('骨格が見つかりません', 10, H - 10);
    } else {
      drawSkeleton3d(project(pts, view3d, opt), null, false);
    }
    ctx3d.fillStyle = '#8d99a5';
    ctx3d.font = '11px sans-serif';
    ctx3d.fillText(`${view3d.label ?? '自由な向き'}から`, 10, 14);
  }

  function drawSkeleton3d(sp, ghostColor, ghost) {
    // 奥のものから描く
    const bones = BONES.filter(([a, b]) => sp[a] && sp[b])
      .sort((u, v) => (sp[v[0]].depth + sp[v[1]].depth) - (sp[u[0]].depth + sp[u[1]].depth));
    ctx3d.lineCap = 'round';
    for (const [a, b] of bones) {
      ctx3d.strokeStyle = ghostColor ?? sideColor(a, b);
      ctx3d.lineWidth = ghost ? 3 : 4;
      ctx3d.beginPath(); ctx3d.moveTo(sp[a].sx, sp[a].sy); ctx3d.lineTo(sp[b].sx, sp[b].sy); ctx3d.stroke();
    }
    if (ghost) return;
    // 頭（鼻）と重心（腰の中点）
    if (sp[0]) { ctx3d.fillStyle = '#eef2f5'; ctx3d.beginPath(); ctx3d.arc(sp[0].sx, sp[0].sy, 6, 0, Math.PI * 2); ctx3d.fill(); }
    if (sp[23] && sp[24]) {
      ctx3d.fillStyle = '#35d6a4';
      ctx3d.beginPath(); ctx3d.arc((sp[23].sx + sp[24].sx) / 2, (sp[23].sy + sp[24].sy) / 2, 5, 0, Math.PI * 2); ctx3d.fill();
    }
  }

  function setView(key) {
    Object.assign(view3d, VIEWS[key]);
    for (const b of document.querySelectorAll('[data-view]')) b.setAttribute('aria-checked', String(b.dataset.view === key));
    draw3d();
  }

  // ドラッグで回す
  let drag = null;
  ui.gk3d.addEventListener('pointerdown', (ev) => { drag = { x: ev.clientX, y: ev.clientY }; ui.gk3d.setPointerCapture(ev.pointerId); });
  ui.gk3d.addEventListener('pointermove', (ev) => {
    if (!drag) return;
    view3d.yaw += (ev.clientX - drag.x) * 0.6;
    view3d.pitch = Math.max(-10, Math.min(90, view3d.pitch + (ev.clientY - drag.y) * 0.6));
    view3d.label = null;
    drag = { x: ev.clientX, y: ev.clientY };
    for (const b of document.querySelectorAll('[data-view]')) b.setAttribute('aria-checked', 'false');
    draw3d();
  });
  ui.gk3d.addEventListener('pointerup', () => { drag = null; });
  for (const b of document.querySelectorAll('[data-view]')) b.addEventListener('click', () => setView(b.dataset.view));

  function posText(t) {
    const i = frames.indexOf(frameAt(t));
    const base = `${(t - frames[0].t).toFixed(2)}秒（${i + 1}/${frames.length}コマ）`;
    return marks.release !== null ? `${base}　リリースから ${Math.round((t - marks.release) * 1000)}ms` : base;
  }

  // ゴール面の図（シューターから見た向き）
  function drawGoal() {
    const W = ui.gkGoal.width, H = ui.gkGoal.height;
    const pad = 14;
    const sx = (W - pad * 2) / GOAL_W, sy = (H - pad * 2) / GOAL_H;
    const X = (x) => pad + x * sx, Y = (y) => H - pad - y * sy;
    goalCtx.clearRect(0, 0, W, H);
    goalCtx.fillStyle = '#0e1113';
    goalCtx.fillRect(0, 0, W, H);
    goalCtx.strokeStyle = '#2a3138';
    goalCtx.lineWidth = 1;
    for (let i = 1; i < 3; i++) {
      goalCtx.beginPath(); goalCtx.moveTo(X(i), Y(0)); goalCtx.lineTo(X(i), Y(GOAL_H)); goalCtx.stroke();
      goalCtx.beginPath(); goalCtx.moveTo(X(0), Y((GOAL_H * i) / 3)); goalCtx.lineTo(X(GOAL_W), Y((GOAL_H * i) / 3)); goalCtx.stroke();
    }
    goalCtx.strokeStyle = '#eef2f5';
    goalCtx.lineWidth = 3;
    goalCtx.strokeRect(X(0), Y(GOAL_H), GOAL_W * sx, GOAL_H * sy);

    const dot = (p, color, r = 6) => { goalCtx.fillStyle = color; goalCtx.beginPath(); goalCtx.arc(X(p.x), Y(p.y), r, 0, Math.PI * 2); goalCtx.fill(); };

    if (analysis && marks.release !== null && marks.arrival !== null) {
      // 動き出し〜到達の重心の軌跡
      const path = frames
        .filter((f) => f.t >= (analysis.onsetT ?? marks.release) - 1e-9 && f.t <= marks.arrival + 1e-9)
        .map((f) => comOf(f.lm, vis())).filter(Boolean).map((c) => calib.toGoal(c));
      if (path.length > 1) {
        goalCtx.strokeStyle = '#35d6a4';
        goalCtx.lineWidth = 2;
        goalCtx.beginPath();
        path.forEach((p, i) => (i ? goalCtx.lineTo(X(p.x), Y(p.y)) : goalCtx.moveTo(X(p.x), Y(p.y))));
        goalCtx.stroke();
      }
      const s = analysis.result.stance_position_m;
      if (s) dot({ x: s.lateral_from_center + GOAL_W / 2, y: s.height }, '#35d6a4', 7);
      const r = analysis.result.reach_point_goal_m;
      if (r) {
        goalCtx.strokeStyle = '#ff4d4d';
        goalCtx.lineWidth = 3;
        const x = X(r.x), y = Y(r.y);
        goalCtx.beginPath(); goalCtx.moveTo(x - 7, y - 7); goalCtx.lineTo(x + 7, y + 7); goalCtx.moveTo(x + 7, y - 7); goalCtx.lineTo(x - 7, y + 7); goalCtx.stroke();
      }
    } else if (liveCom) {
      dot(liveCom, '#35d6a4');
    }
    goalCtx.fillStyle = '#8d99a5';
    goalCtx.font = '11px sans-serif';
    goalCtx.fillText('シューターから見た向き', pad, 11);
  }

  function updateBar() {
    const review = state === 'review';
    ui.gkRec.textContent = state === 'rec' ? '■ 記録終了' : review ? '● 撮り直す' : '● 記録開始';
    ui.gkRec.disabled = state === 'analyzing';
    ui.gkRec.classList.toggle('recording', state === 'rec');
    ui.gkLive.hidden = !review;
    for (const b of [ui.gkPlay, ui.gkBack, ui.gkFwd, ui.gkRelease, ui.gkArrival, ui.gkSeek]) b.disabled = !review;
    for (const b of document.querySelectorAll('[data-rate]')) {
      b.disabled = !review;
      b.setAttribute('aria-checked', String(Number(b.dataset.rate) === rate));
    }
    ui.gkPlay.textContent = playing ? '⏸ 止める' : '▶ 再生';
    ui.gkMarks.textContent = '';
    if (!frames.length) { ui.gkSeek.value = 0; return; }
    ui.gkSeek.min = frames[0].t;
    ui.gkSeek.max = frames.at(-1).t;
    if (review && viewT !== null && !seeking) ui.gkSeek.value = viewT;
    if (state === 'rec') ui.gkSeek.value = frames.at(-1).t;
    // 印の位置
    const span = frames.at(-1).t - frames[0].t || 1;
    for (const [key, color] of [['release', '#ff9f43'], ['arrival', '#ff4d4d']]) {
      const t = marks[key];
      if (t === null || t < frames[0].t) continue;
      const m = document.createElement('span');
      m.style.left = `${((t - frames[0].t) / span) * 100}%`;
      m.style.background = color;
      ui.gkMarks.append(m);
    }
  }

  // ---- 操作 ----
  const hasUnsaved = () => marks.release !== null || marks.arrival !== null;

  function startRec() {
    if (state === 'review' && hasUnsaved() && !confirm('印を付けたまま記録していないシュートがあります。この記録を消して撮り直しますか？')) return;
    frames = [];
    marks = { release: null, arrival: null };
    analysis = null;
    analysisError = null;
    playing = false;
    viewT = null;
    shown = { t: null, bmp: shown.bmp };
    recRoi = null;
    poseModel = null;
    ui.gkModel.textContent = '';
    state = 'rec';
    renderPanel();
    updateBar();
  }

  async function stopRec(byLimit = false) {
    if (state !== 'rec') return;
    if (frames.length < 2) { state = 'live'; frames = []; updateBar(); renderPanel(); return; }
    if (byLimit) alert(`記録は最長${REC_MAX_SEC}秒です。ここで記録を止めました。`);
    if (refineOn()) { refine(); return; }
    poseModel = 'full（その場の検出）';
    state = 'analyzing';
    updateBar();
    await waitImages();
    frames = smoothFrames(frames, { visibility: VISIBLE_NET, smoothSeries });
    ui.gkModel.textContent = '骨格：その場の検出・揺れ補正あり';
    enterReview();
  }

  function enterReview() {
    state = 'review';
    playing = false;
    viewT = frames.at(-1).t;   // シュートは記録の終わりのほうにあることが多いので、最後のコマから見る
    lastTick = null;
    shown = { t: null, bmp: shown.bmp };
    renderPanel();
    updateBar();
  }

  function toggleRec() {
    if (state === 'analyzing') return;
    if (state === 'rec') stopRec(); else startRec();
  }

  function backToLive() {
    if (hasUnsaved() && !confirm('印を付けたまま記録していないシュートがあります。この記録を消してライブに戻りますか？')) return;
    state = 'live';
    frames = [];
    marks = { release: null, arrival: null };
    analysis = null;
    playing = false;
    viewT = null;
    renderPanel();
    updateBar();
  }

  function togglePlay() {
    if (state !== 'review') return;
    if (!playing && viewT >= frames.at(-1).t) viewT = frames[0].t; // 最後まで来ていたら最初から
    playing = !playing;
    lastTick = null;
    updateBar();
  }

  function setRate(r) {
    rate = r;
    updateBar();
  }

  function step(n) {
    if (state !== 'review' || !frames.length) return;
    playing = false;
    let i = frames.indexOf(frameAt(viewT));
    i = Math.max(0, Math.min(frames.length - 1, i + n));
    viewT = frames[i].t;
  }

  let seeking = false;
  function onSeek() {
    if (state !== 'review') return;
    playing = false;
    viewT = frameAt(Number(ui.gkSeek.value))?.t ?? viewT;
  }

  function mark(key) {
    if (state !== 'review' || viewT === null) return;
    playing = false;
    marks[key] = frameAt(viewT).t;
    compute();
  }

  function compute() {
    analysis = null;
    analysisError = null;
    if (marks.release === null || marks.arrival === null) { renderPanel(); return; }
    if (!calib) { analysisError = 'ゴールを合わせてから印を付けてください'; renderPanel(); return; }
    try {
      const result = analyzeShot(frames, calib, marks.release, marks.arrival, { fps: getFps() || null, visibility: vis(), fillMax: fillMax() });
      analysis = { result, onsetT: result.movement_onset_ms === null ? null : marks.release + result.movement_onset_ms / 1000 };
    } catch (err) {
      analysisError = err.message;
    }
    renderPanel();
  }

  function zoneOf(p) {
    if (!p) return null;
    const col = p.x < GOAL_W / 3 ? 'L' : p.x < (GOAL_W * 2) / 3 ? 'C' : 'R';
    const row = p.y > (GOAL_H * 2) / 3 ? 'T' : p.y > GOAL_H / 3 ? 'M' : 'B';
    return row + col;
  }

  const side = (v) => (v === null || v === undefined ? '—' : Math.abs(v) < 0.005 ? '中央' : `${v < 0 ? '左' : '右'} ${Math.abs(v).toFixed(2)} m`);

  function renderPanel() {
    drawGoal();
    const r = analysis?.result;
    ui.gkWarn.textContent = '';
    if (analysisError) {
      ui.gkWarn.textContent = analysisError;
    } else if (r) {
      for (const w of r.quality.warnings) {
        const li = document.createElement('li');
        li.textContent = w;
        ui.gkWarn.append(li);
      }
    }
    if (!r) {
      ui.gkOnset.textContent = '—';
      ui.gkOnsetNote.textContent = state === 'live' ? '「● 記録開始」で撮り、シュートのあと「■ 記録終了」を押してください'
        : state === 'rec' ? 'シュートのあと「■ 記録終了」を押すと、コマ送りで見返せます'
          : marks.release === null ? 'コマ送りで、ボールが手から離れたコマに「リリース」を付けてください'
            : marks.arrival === null ? 'ボールがGKかゴールに届いたコマに「到達」を付けてください' : '';
      ui.gkStance.textContent = ui.gkDisp.textContent = ui.gkReach.textContent = '—';
    } else {
      ui.gkOnset.textContent = r.movement_onset_ms === null ? '—' : `${r.movement_onset_ms > 0 ? '+' : ''}${r.movement_onset_ms} ms`;
      ui.gkOnsetNote.textContent = r.movement_onset_ms === null ? ''
        : r.movement_onset_ms < 0 ? 'リリースより前に動き出し' : 'リリースより後に動き出し';
      ui.gkStance.textContent = r.stance_position_m ? side(r.stance_position_m.lateral_from_center) : '—';
      ui.gkDisp.textContent = r.com_displacement_m
        ? `${side(r.com_displacement_m.dx)}・${r.com_displacement_m.dy < 0 ? '下' : '上'} ${Math.abs(r.com_displacement_m.dy).toFixed(2)} m` : '—';
      const rp = r.reach_point_goal_m;
      ui.gkReach.textContent = rp ? `${LIMB_NAMES[rp.limb]}（${zoneOf(rp)}・横 ${rp.x.toFixed(2)} 高さ ${rp.y.toFixed(2)} m）` : '—';
    }
    ui.gkRecord.disabled = !r;
    for (const b of document.querySelectorAll('[data-gk]')) {
      b.setAttribute('aria-checked', String(input[b.dataset.gk] === b.dataset.value));
    }
    ui.gkCsvShots.disabled = ui.gkCsvJoints.disabled = ui.gkClear.disabled = records.length === 0;
  }

  function recordShot() {
    if (!analysis) return;
    const r = analysis.result;
    const joints = fillGaps(frames, { maxGap: fillMax(), visibility: vis() })
      .filter((f) => f.t >= marks.release - JOINTS_BEFORE - 1e-9 && f.t <= marks.arrival + JOINTS_AFTER + 1e-9)
      .map((f) => ({
        t: f.t,
        rel_ms: Math.round((f.t - marks.release) * 1000),
        lm: f.lm,
        world: f.world,
        interp: f.interp,
        goal: f.lm ? f.lm.map((p) => (p ? calib.toGoal({ x: p[0], y: p[1] }) : null)) : null,
      }));
    const rec = {
      pose_model: poseModel,
      n: records.length + 1,
      recorded_at: new Date().toISOString(),
      result: input.result,
      goal_zone: input.goal_zone,
      consistency: input.consistency,
      analysis: r,
      joints,
    };
    records.push(rec);
    const li = document.createElement('li');
    const onset = r.movement_onset_ms === null ? '—' : `${r.movement_onset_ms > 0 ? '+' : ''}${r.movement_onset_ms}ms`;
    const reach = r.reach_point_goal_m ? LIMB_NAMES[r.reach_point_goal_m.limb] : '—';
    li.textContent = `${rec.n}本目　${onset}　${reach}　${rec.result ?? ''} ${rec.goal_zone ?? ''} ${rec.consistency ?? ''}`;
    ui.gkList.prepend(li);
    // 同じ記録の中で次のシュートに印を付けられるよう、記録は残す
    marks = { release: null, arrival: null };
    analysis = null;
    input.result = input.goal_zone = input.consistency = null;
    renderPanel();
    updateBar();
  }

  function download(text, name) {
    // Excel で文字化けしないよう BOM を付ける
    const blob = new Blob(['﻿', text], { type: 'text/csv;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = Object.assign(document.createElement('a'), { href: url, download: name });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
  }

  const stamp = () => {
    const d = new Date(), p = (n) => String(n).padStart(2, '0');
    return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}`;
  };

  // ---- キャリブレーション ----
  function startCalib() {
    if (state === 'analyzing') return;
    if (state !== 'live') backToLive();
    if (state !== 'live') return;
    calibrating = { pts: [] };
    updateStatus();
  }

  // 画面のタップ（app.js から）。キャリブレーション中なら角、見返し中なら再生／停止
  function onTap(p) {
    if (!active) return false;
    if (calibrating) {
      calibrating.pts.push(p);
      if (calibrating.pts.length === 4) {
        const corners = Object.fromEntries(CORNER_KEYS.map((k, i) => [k, calibrating.pts[i]]));
        calibrating = null;
        try {
          calib = new GoalCalibration(corners);
          settings.gkCorners = corners;
          save();
          compute();
        } catch (err) {
          calib = null;
          alert(err.message);
        }
      }
      updateStatus();
      return true;
    }
    if (state === 'review') togglePlay();
    return true;
  }

  function onKey(ev) {
    if (!active) return false;
    if (ev.key === 'Enter') toggleRec();
    else if (ev.key === ' ') togglePlay();
    else if (ev.key === 'Escape' && state === 'review') backToLive();
    else if (ev.key === 'ArrowLeft') step(-1);
    else if (ev.key === 'ArrowRight') step(1);
    else if (ev.key === 'r' || ev.key === 'R') mark('release');
    else if (ev.key === 'a' || ev.key === 'A') mark('arrival');
    else return false;
    ev.preventDefault();
    return true;
  }

  // ---- 割り当て ----
  ui.gkCalib.addEventListener('click', startCalib);
  ui.gkRec.addEventListener('click', toggleRec);
  ui.gkLive.addEventListener('click', backToLive);
  ui.gkPlay.addEventListener('click', togglePlay);
  for (const b of document.querySelectorAll('[data-rate]')) b.addEventListener('click', () => setRate(Number(b.dataset.rate)));
  ui.gkBack.addEventListener('click', () => step(-1));
  ui.gkFwd.addEventListener('click', () => step(1));
  ui.gkSeek.addEventListener('pointerdown', () => { seeking = true; });
  window.addEventListener('pointerup', () => { seeking = false; });
  ui.gkSeek.addEventListener('input', onSeek);
  ui.gkRelease.addEventListener('click', () => mark('release'));
  ui.gkArrival.addEventListener('click', () => mark('arrival'));
  ui.gkRecord.addEventListener('click', recordShot);
  ui.gkCsvShots.addEventListener('click', () => download(shotsCsv(records), `gk-shots-${stamp()}.csv`));
  ui.gkCsvJoints.addEventListener('click', () => download(jointsCsv(records), `gk-joints-${stamp()}.csv`));
  ui.gkClear.addEventListener('click', () => {
    if (!confirm('記録した一覧を消しますか？（CSVに書き出していない分は戻せません）')) return;
    records.length = 0;
    ui.gkList.textContent = '';
    renderPanel();
  });
  setView('shooter');
  ui.gkRefine.checked = refineOn();
  ui.gkRefine.addEventListener('change', () => { settings.gkRefine = ui.gkRefine.checked; save(); });
  ui.gkRefineSkip.addEventListener('click', () => { skipRefine = true; ui.gkRefineText.textContent = 'やめています…'; });
  ui.gkVis.value = String(vis());
  ui.gkFill.value = String(fillMax());
  ui.gkVis.addEventListener('change', () => { settings.gkVis = Number(ui.gkVis.value); save(); recent.length = 0; compute(); });
  ui.gkFill.addEventListener('change', () => { settings.gkFill = Number(ui.gkFill.value); save(); compute(); });
  for (const b of document.querySelectorAll('[data-gk]')) {
    b.addEventListener('click', () => {
      const k = b.dataset.gk;
      input[k] = input[k] === b.dataset.value ? null : b.dataset.value;
      renderPanel();
    });
  }

  updateBar();
  return { activate, deactivate, onFrame, onTap, onKey, state: () => state };
}
