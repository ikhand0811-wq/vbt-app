// GKモードの3D骨格。MediaPipe の3D座標（腰が原点、m）を回して2Dの画面に描く。
// MediaPipe の向き：x＝映像の右、y＝下、z＝カメラに近いほど小さい。
// ここでは扱いやすいように、x＝映像の右、y＝上、z＝カメラから遠ざかる向き（＝シューターの方）にそろえる。

export function toUp(p) {
  return { x: p[0], y: -p[1], z: -p[2] };
}

// 見えている関節だけを {x, y, z} にする（見えていなければ null）
export function worldOf(world, visibility = 0.5) {
  return world.map((p) => (p && (p[3] ?? 1) >= visibility ? toUp(p) : null));
}

// 視点：yaw＝上から見た回転（度）、pitch＝見下ろす角度（度）
export const VIEWS = {
  camera: { yaw: 0, pitch: 0, label: 'カメラ側' },     // ゴール裏から（映像と同じ向き）
  shooter: { yaw: 180, pitch: 0, label: 'シューター側' }, // GK の正面から
  side: { yaw: 90, pitch: 0, label: '横' },
  top: { yaw: 0, pitch: 90, label: '上' },
};

// 1点を視点に合わせて回す。x＝画面の右、y＝画面の上、depth＝画面の奥
export function viewPoint(p, { yaw, pitch }) {
  const a = (yaw * Math.PI) / 180, b = (pitch * Math.PI) / 180;
  // 上から見て回す（y 軸まわり）
  const x1 = p.x * Math.cos(a) - p.z * Math.sin(a);
  const z1 = p.x * Math.sin(a) + p.z * Math.cos(a);
  // 見下ろす（x 軸まわり）
  const y2 = p.y * Math.cos(b) - z1 * Math.sin(b);
  const z2 = p.y * Math.sin(b) + z1 * Math.cos(b);
  return { x: x1, y: y2, depth: z2 };
}

// 画面の座標に直す（平行投影）。sx, sy は画面の座標（y は下向き）
export function project(points, view, { scale, cx, cy }) {
  return points.map((p) => {
    if (!p) return null;
    const v = viewPoint(p, view);
    return { sx: cx + v.x * scale, sy: cy - v.y * scale, depth: v.depth };
  });
}
