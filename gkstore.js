// GKモードの記録の保存。
// ・端末の中（ブラウザの IndexedDB）に貯める
// ・1つのファイル（.gkrec）に書き出し、別の端末で読み込む
//
// ファイルの形：先頭に「GKREC1」と見出しの長さ（4バイト）、続けて見出し（JSON）、最後にコマの画像をつなげたもの。
// 見出しの中で、各コマの画像は「何バイト目から何バイト」で指す。

export const FILE_EXT = '.gkrec';
const MAGIC = 'GKREC1';

export async function packShots(shots) {
  const parts = [];
  let offset = 0;
  const header = shots.map((s) => ({
    ...s,
    frames: s.frames.map((f) => {
      const { blob, ...rest } = f;
      if (!blob) return { ...rest, img: null };
      const img = { offset, size: blob.size, type: blob.type || 'image/jpeg' };
      parts.push(blob);
      offset += blob.size;
      return { ...rest, img };
    }),
  }));
  const head = new TextEncoder().encode(JSON.stringify({ version: 1, shots: header }));
  const len = new Uint8Array(4);
  new DataView(len.buffer).setUint32(0, head.length, true);
  return new Blob([MAGIC, len, head, ...parts], { type: 'application/octet-stream' });
}

export async function unpackShots(buffer) {
  const bytes = new Uint8Array(buffer);
  const magic = new TextDecoder().decode(bytes.slice(0, MAGIC.length));
  if (magic !== MAGIC || bytes.length < MAGIC.length + 4) throw new Error('このアプリで書き出したファイルではありません');
  const headLen = new DataView(buffer, MAGIC.length, 4).getUint32(0, true);
  const headStart = MAGIC.length + 4;
  let header;
  try {
    header = JSON.parse(new TextDecoder().decode(bytes.slice(headStart, headStart + headLen)));
  } catch {
    throw new Error('このアプリで書き出したファイルではありません（中身が壊れています）');
  }
  const dataStart = headStart + headLen;
  return header.shots.map((s) => ({
    ...s,
    frames: s.frames.map(({ img, ...rest }) => ({
      ...rest,
      blob: img ? new Blob([bytes.slice(dataStart + img.offset, dataStart + img.offset + img.size)], { type: img.type }) : null,
    })),
  }));
}

// 一覧に出すための要約（画像は持たない）
export function shotSummary(s) {
  return {
    id: s.id,
    created_at: s.created_at,
    result: s.result ?? null,
    onset_ms: s.analysis?.movement_onset_ms ?? null,
    limb: s.analysis?.reach_point_goal_m?.limb ?? null,
    pose_model: s.pose_model ?? null,
    frame_count: s.frames.length,
  };
}

// ---- 端末の中に貯める（ブラウザだけで動く） ----
const DB_NAME = 'vbt-gk';
const DB_VERSION = 1;

function openDb() {
  return new Promise((resolve, reject) => {
    if (typeof indexedDB === 'undefined') { reject(new Error('この端末（ブラウザ）では保存できません')); return; }
    const req = indexedDB.open(DB_NAME, DB_VERSION);
    req.onupgradeneeded = () => {
      const db = req.result;
      if (!db.objectStoreNames.contains('shots')) db.createObjectStore('shots', { keyPath: 'id' });
      if (!db.objectStoreNames.contains('summaries')) db.createObjectStore('summaries', { keyPath: 'id' });
    };
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error ?? new Error('保存先を開けませんでした'));
  });
}

function tx(db, stores, mode, fn) {
  return new Promise((resolve, reject) => {
    const t = db.transaction(stores, mode);
    const result = fn(t);
    t.oncomplete = () => resolve(result?.result ?? result);
    t.onerror = () => reject(t.error);
    t.onabort = () => reject(t.error ?? new Error('保存できませんでした（容量が足りない可能性があります）'));
  });
}

export async function saveShot(shot) {
  const db = await openDb();
  // 一度保存したデータが勝手に消されにくくする（対応している端末だけ）
  try { await navigator.storage?.persist?.(); } catch { /* 使えなければ何もしない */ }
  await tx(db, ['shots', 'summaries'], 'readwrite', (t) => {
    t.objectStore('shots').put(shot);
    t.objectStore('summaries').put(shotSummary(shot));
  });
}

export async function listSummaries() {
  const db = await openDb();
  const req = await tx(db, ['summaries'], 'readonly', (t) => t.objectStore('summaries').getAll());
  return (req ?? []).sort((a, b) => (a.created_at < b.created_at ? 1 : -1));
}

export async function loadShots(ids) {
  const db = await openDb();
  const out = [];
  await tx(db, ['shots'], 'readonly', (t) => {
    const store = t.objectStore('shots');
    for (const id of ids) {
      const r = store.get(id);
      r.onsuccess = () => { if (r.result) out.push(r.result); };
    }
  });
  // 指定した順に並べ直す
  return ids.map((id) => out.find((s) => s.id === id)).filter(Boolean);
}

export async function deleteShots(ids) {
  const db = await openDb();
  await tx(db, ['shots', 'summaries'], 'readwrite', (t) => {
    for (const id of ids) { t.objectStore('shots').delete(id); t.objectStore('summaries').delete(id); }
  });
}

export async function storageEstimate() {
  try {
    const e = await navigator.storage?.estimate?.();
    return e ? { usage: e.usage, quota: e.quota } : null;
  } catch { return null; }
}
