// The MoveIt tab: the arm, the target and the plan on a canvas, and the drag of the target. The same plan is an overlay of the 3D view
import { t, tr } from 'srf-viz/i18n';
import { drawParts, type Part } from 'srf-viz/mesh3d';
import type { ArmHost } from './move_group.ts';
import type { MoveIt } from './MoveIt.ts';

type Point = { x: number; y: number; z: number };
type Projected = { x: number; y: number; depth: number };
type Orientation = Point & { w: number };
type Matrix = readonly (readonly number[])[];
type Primitive = ReturnType<SrfViz.Host['urdfPrimitives']>[number];
type Links = Parameters<SrfViz.Host['urdfVisuals']>[0];
export type ViewHost = {
  latest(name: 'moveit_path' | 'moveit_arm'): SrfViz.Messages[9] | undefined;
  latest(name: 'moveit_target_pose'): SrfViz.Messages[12] | undefined;
  urdfArmOrigin(): Point;
  /** where the tip gets with this pitch */
  urdfWorkspace(pitch: number, q1: number, steps: number): number[][];
  /** the links as in moveit_arm, only those that are elsewhere now */
  urdfPosedLinks(path: SrfViz.Messages[9]): Links;
  draw: { layers3d(context: CanvasRenderingContext2D, keys: string[], view: { camera: object; width: number; height: number }, frame: string): void };
} & ArmHost;

/** What the target follows now. follow: the tip of the arm · dragging · hold: dragged, until the App has the new target (holdKey = the one before) · at: when it was edited last (performance.now) · turned: roll, pitch, yaw of the tip now (degrees) · tcp: the tip now · touch: boxes the hand may touch */
export interface Edit { follow: boolean; dragging: boolean; hold: boolean; holdKey: string; at: number; turned: readonly number[]; tcp: Point | null; touch: number[][] }

const FAR = 2;  // m: how far a target of an arm of another size may be dragged
const all = <T>(list: (T | null)[]): list is T[] => list.every(Boolean);

/** preview: the target was moved by hand. Gives the yaw of the arm toward a place */
export function moveitView(host: ViewHost, panel: MoveIt, edit: Edit, preview: () => void) {
  const view = host.addView({ id: 'moveit', title: 'MoveIt' });
  const canvas = document.createElement('canvas');
  canvas.className = 'moveit-canvas';
  view.panel.append(canvas);
  const context = canvas.getContext('2d')!;

  const camera = { yaw: -0.6, pitch: 0.45, distance: 1.05, tx: 0.15, ty: 0.0, tz: 0.18 };
  // joint1 회전축의 base_link 좌표. workspace 평면과 target yaw를 IK와 같은 기준으로 맞춘다.
  const armYaw = (x: number, y: number) => {
    const origin = host.urdfArmOrigin();  // URDF 는 화면이 열린 뒤에 온다: 쓸 때마다 읽는다
    return Math.atan2(y - origin.y, x - origin.x);
  };
  let targetScreenPoint: Projected | null = null;
  let workspacePoints: number[][] = [];
  let workspaceKey = '';

  const targetKey = (target: SrfViz.Messages[12] | undefined) => {
    if (!target || !target.pose || !target.pose.position || !target.pose.orientation) return '';
    const p = target.pose.position;
    const q = target.pose.orientation;
    return [p.x, p.y, p.z, q.x, q.y, q.z, q.w].map((value) => Number(value).toFixed(5)).join(',');
  };

  function project(point: Point, width: number, height: number): Projected | null {
    const dx = (Number(point.x) || 0) - camera.tx;
    const dy = (Number(point.y) || 0) - camera.ty;
    const dz = (Number(point.z) || 0) - camera.tz;
    const cy = Math.cos(camera.yaw);
    const sy = Math.sin(camera.yaw);
    const rx = cy * dx + sy * dy;
    const ry = -sy * dx + cy * dy;
    const cp = Math.cos(camera.pitch);
    const sp = Math.sin(camera.pitch);
    const depth = ry * sp - dz * cp + camera.distance;
    if (depth <= 0.05) return null;
    const scale = Math.min(width, height) * 0.95 / depth;  // 3D 화면 · mesh3d.js 와 같은 투영
    return { x: width * 0.5 + rx * scale, y: height * 0.56 - (ry * cp + dz * sp) * scale, depth };
  }

  function drawBox(box: { corners: number[][] }, width: number, height: number) {
    const edges = [[0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6], [3, 7],
                   [4, 5], [4, 6], [5, 7], [6, 7]];
    const points = box.corners.map((corner) => project(
        { x: corner[0], y: corner[1], z: corner[2] }, width, height));
    if (!all(points)) return;
    context.strokeStyle = '#b8c2d2';
    context.lineWidth = 1.5;
    context.beginPath();
    for (const [a, b] of edges) {
      context.moveTo(points[a].x, points[a].y);
      context.lineTo(points[b].x, points[b].y);
    }
    context.stroke();
    context.fillStyle = 'rgba(160, 175, 195, 0.12)';
    context.beginPath();
    context.moveTo(points[0].x, points[0].y);
    for (const point of points.slice(1)) context.lineTo(point.x, point.y);
    context.closePath();
    context.fill();
  }

  // 이 목표에서 손이 닿아도 되는 물체 (moveit_state 의 touch, base_link 기준): 반투명 상자
  function drawTouchBox([x, y, z, qx, qy, qz, qw, ...size]: number[], width: number, height: number) {
    const corners: (Projected | null)[] = [];
    for (const sx of [-0.5, 0.5]) for (const sy of [-0.5, 0.5]) for (const sz of [-0.5, 0.5]) {
      const v = [sx * size[0], sy * size[1], sz * size[2]];
      const c = [qy * v[2] - qz * v[1], qz * v[0] - qx * v[2], qx * v[1] - qy * v[0]].map((value) => 2 * value);
      corners.push(project({
        x: x + v[0] + qw * c[0] + qy * c[2] - qz * c[1],
        y: y + v[1] + qw * c[1] + qz * c[0] - qx * c[2],
        z: z + v[2] + qw * c[2] + qx * c[1] - qy * c[0],
      }, width, height));
    }
    if (!all(corners)) return;
    context.fillStyle = 'rgba(255, 179, 107, 0.14)';
    context.strokeStyle = 'rgba(255, 179, 107, 0.9)';
    context.lineWidth = 1;
    for (const face of [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]) {
      context.beginPath();
      face.forEach((index, i) => (i ? context.lineTo(corners[index].x, corners[index].y) : context.moveTo(corners[index].x, corners[index].y)));
      context.closePath();
      context.fill();
      context.stroke();
    }
  }

  function applyMatrix(matrix: Matrix, point: readonly number[]) {
    return [
      matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2] + matrix[0][3],
      matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2] + matrix[1][3],
      matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2] + matrix[2][3],
    ];
  }

  // 로컬 입력값(위치/pitch)으로 목표 자세 행렬을 만든다.
  // 드래그 중에는 서버 응답을 기다리지 않고 이 값으로 원반을 즉시 회전시킨다.
  function localRotation(x: number, y: number, [rollDegrees, pitchDegrees, yawDegrees]: readonly number[]) {
    const pitch = pitchDegrees * Math.PI / 180.0;
    const yaw = panel.free ? yawDegrees * Math.PI / 180.0 : armYaw(x, y);
    const cr = Math.cos(panel.free ? rollDegrees * Math.PI / 180.0 : 0), sr = Math.sin(panel.free ? rollDegrees * Math.PI / 180.0 : 0);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    // Rz(yaw) * Ry(+pitch) * Rx(roll): pitch_down(+가 아래) 규약과 맞춘다.
    return [
      [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
      [-sp, cp * sr, cp * cr],
    ];
  }
  function quatToMatrix(quaternion: Orientation | null) {
    if (!quaternion || ![quaternion.x, quaternion.y, quaternion.z, quaternion.w].every(Number.isFinite)) {
      return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    }
    const length = Math.hypot(quaternion.x, quaternion.y, quaternion.z, quaternion.w) || 1;
    const x = quaternion.x / length;
    const y = quaternion.y / length;
    const z = quaternion.z / length;
    const w = quaternion.w / length;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ];
  }

  function drawPrimitive(primitive: Primitive, width: number, height: number) {
    if (primitive.type === 'box') {
      drawBox(primitive, width, height);
      return;
    }
    if (primitive.type === 'cylinder') {
      const count = 12;
      const top: number[][] = [];
      const bottom: number[][] = [];
      for (let i = 0; i < count; ++i) {
        const angle = (i / count) * Math.PI * 2;
        const x = Math.cos(angle) * primitive.radius;
        const y = Math.sin(angle) * primitive.radius;
        top.push(applyMatrix(primitive.transform, [x, y, primitive.length / 2]));
        bottom.push(applyMatrix(primitive.transform, [x, y, -primitive.length / 2]));
      }
      const projectedTop = top.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      const projectedBottom = bottom.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      if (!all(projectedTop) || !all(projectedBottom)) return;
      context.strokeStyle = '#b8c2d2';
      context.lineWidth = 1.2;
      context.beginPath();
      for (let i = 0; i < count; ++i) {
        const next = (i + 1) % count;
        context.moveTo(projectedTop[i].x, projectedTop[i].y);
        context.lineTo(projectedTop[next].x, projectedTop[next].y);
        context.moveTo(projectedBottom[i].x, projectedBottom[i].y);
        context.lineTo(projectedBottom[next].x, projectedBottom[next].y);
        context.moveTo(projectedTop[i].x, projectedTop[i].y);
        context.lineTo(projectedBottom[i].x, projectedBottom[i].y);
      }
      context.stroke();
      return;
    }
    if (primitive.type === 'sphere') {
      const center = project({ x: primitive.center[0], y: primitive.center[1], z: primitive.center[2] }, width, height);
      const edge = project({
        x: primitive.center[0] + primitive.radius,
        y: primitive.center[1],
        z: primitive.center[2],
      }, width, height);
      if (!center || !edge) return;
      context.strokeStyle = '#b8c2d2';
      context.beginPath();
      context.arc(center.x, center.y, Math.max(1, Math.hypot(edge.x - center.x, edge.y - center.y)), 0, Math.PI * 2);
      context.stroke();
    }
  }

  // URDF STL mesh: 3D 뷰와 같은 정점/삼각형을 이 뷰의 카메라로 투영해 깊이 정렬 후 채운다.
  function drawMeshes(items: Part[], width: number, height: number, options: { color?: number[]; alpha?: number } = {}) {
    if (drawParts(context, items, { camera, width, height }, options)) return;
    // WebGL 이 없다: 성긴 메시를 canvas 로
    const alpha = options.alpha ?? 1.0;  // 3D 뷰는 불투명
    const light = [0.35, -0.45, 0.82];
    const faces: { depth: number; shade: number; color: readonly number[]; points: Projected[] }[] = [];
    for (const item of items) for (const triangle of item.triangles) {
      const base = triangle.map((vertex) => applyMatrix(item.transform, vertex));
      const projected = base.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      if (!all(projected)) continue;
      const area = (projected[1].x - projected[0].x) * (projected[2].y - projected[0].y) -
                   (projected[2].x - projected[0].x) * (projected[1].y - projected[0].y);
      if (Math.abs(area) < 0.08) continue;
      const ux = base[1][0] - base[0][0], uy = base[1][1] - base[0][1], uz = base[1][2] - base[0][2];
      const vx = base[2][0] - base[0][0], vy = base[2][1] - base[0][1], vz = base[2][2] - base[0][2];
      const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const length = Math.hypot(nx, ny, nz) || 1;
      const dot = (nx / length) * light[0] + (ny / length) * light[1] + (nz / length) * light[2];
      const shade = 0.5 + 0.5 * Math.min(1, Math.abs(dot));
      const depth = (projected[0].depth + projected[1].depth + projected[2].depth) / 3;
      faces.push({ depth, shade, color: options.color || item.color || [185, 195, 210], points: projected });
    }
    faces.sort((a, b) => b.depth - a.depth);
    context.lineJoin = 'round';
    for (const face of faces) {
      const [r, g, b] = face.color;
      context.fillStyle = `rgba(${Math.round(r * face.shade)},${Math.round(g * face.shade)},${Math.round(b * face.shade)},${alpha})`;
      context.beginPath();
      context.moveTo(face.points[0].x, face.points[0].y);
      context.lineTo(face.points[1].x, face.points[1].y);
      context.lineTo(face.points[2].x, face.points[2].y);
      context.closePath();
      context.fill();
    }
  }

  function draw() {
    try {
    const ratio = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (width > 0 && height > 0) {
      if (canvas.width !== Math.floor(width * ratio) || canvas.height !== Math.floor(height * ratio)) {
        canvas.width = Math.floor(width * ratio);
        canvas.height = Math.floor(height * ratio);
      }
      context.setTransform(ratio, 0, 0, ratio, 0, 0);
      context.clearRect(0, 0, width, height);
      context.fillStyle = '#5f7188';
      context.font = '12px system-ui';
      context.fillText(tr('srf-manipulation.moveit.drag_the_tcp_shift_z'),
                       12, height - 12);

      context.strokeStyle = '#141c27';
      context.lineWidth = 1;
      for (let i = -1; i <= 4; ++i) {
        const a = project({ x: i * 0.1, y: -0.3, z: 0 }, width, height);
        const b = project({ x: i * 0.1, y: 0.3, z: 0 }, width, height);
        const c = project({ x: -0.1, y: i * 0.1, z: 0 }, width, height);
        const d = project({ x: 0.4, y: i * 0.1, z: 0 }, width, height);
        if (a && b) { context.beginPath(); context.moveTo(a.x, a.y); context.lineTo(b.x, b.y); context.stroke(); }
        if (c && d) { context.beginPath(); context.moveTo(c.x, c.y); context.lineTo(d.x, d.y); context.stroke(); }
      }

      // 플래너가 피하는 것: 3D 지도 · 카메라 점 (3D 화면에서 켜 둔 것만)
      host.draw.layers3d(context, ['map_surface', 'map_surface_loaded', 'camera_points'], { camera, width, height }, 'base_link');

      // 계획된 TCP 궤적 (Qt Viz와 동일한 moveit_path).
      const path = host.latest('moveit_path');
      if (path && path.poses.length > 1) {
        context.strokeStyle = 'rgba(95, 211, 160, 0.9)';
        context.lineWidth = 2;
        context.beginPath();
        let started = false;
        for (const stamped of path.poses) {
          const point = project(stamped.pose.position, width, height);
          if (!point) {
            started = false;
            continue;
          }
          if (started) context.lineTo(point.x, point.y);
          else { context.moveTo(point.x, point.y); started = true; }
        }
        context.stroke();
        const end = project(path.poses[path.poses.length - 1].pose.position, width, height);
        if (end) {
          context.fillStyle = '#5fd3a0';
          context.beginPath(); context.arc(end.x, end.y, 3.5, 0, Math.PI * 2); context.fill();
        }
      }

      // 미리보기/스크럽 자세의 링크 체인 (계획 시점의 moveit_arm).
      const previewArm = host.latest('moveit_arm');
      if (previewArm && previewArm.poses.length > 1) {
        const points = previewArm.poses.map((stamped) => project(stamped.pose.position, width, height))
            .filter((point) => point !== null);
        if (points.length > 1) {
          context.strokeStyle = '#6aa9ff';
          context.lineWidth = 1.5;
          context.setLineDash([4, 3]);
          context.beginPath();
          context.moveTo(points[0].x, points[0].y);
          for (let i = 1; i < points.length; ++i) context.lineTo(points[i].x, points[i].y);
          context.stroke();
          context.setLineDash([]);
        }
      }

      for (const box of edit.touch) drawTouchBox(box, width, height);

      // 현재 target pitch에서 4DOF wrist가 실제로 닿는 공간. FK 샘플 → 2cm 셀 영역.
      if (!panel.workspace || panel.free) workspaceKey = '';
      else {
        updateWorkspace();
        if (workspacePoints.length > 0) {
          const cell = 0.02;
          const cells = new Map<string, number[]>();
          for (const point of workspacePoints) {
            // 3D 셀. x/z만 묶으면 다른 y의 점이 한 평면에 겹쳐 보여
            // 실제로는 닿지 않는 목표가 범위 안처럼 보인다.
            const key = `${Math.round(point[0] / cell)}|${Math.round(point[1] / cell)}|${Math.round(point[2] / cell)}`;
            if (!cells.has(key)) cells.set(key, point);
          }
          const edges = [[0, 1], [1, 3], [3, 2], [2, 0], [4, 5], [5, 7], [7, 6], [6, 4],
                         [0, 4], [1, 5], [2, 6], [3, 7]];
          context.strokeStyle = 'rgba(90, 170, 255, 0.32)';
          context.lineWidth = 0.6;
          for (const point of cells.values()) {
            const [x, y, z] = point;
            const corners = [
              [x - cell / 2, y - cell / 2, z - cell / 2],
              [x + cell / 2, y - cell / 2, z - cell / 2],
              [x - cell / 2, y + cell / 2, z - cell / 2],
              [x + cell / 2, y + cell / 2, z - cell / 2],
              [x - cell / 2, y - cell / 2, z + cell / 2],
              [x + cell / 2, y - cell / 2, z + cell / 2],
              [x - cell / 2, y + cell / 2, z + cell / 2],
              [x + cell / 2, y + cell / 2, z + cell / 2],
            ].map((corner) => project({ x: corner[0], y: corner[1], z: corner[2] }, width, height));
            if (!all(corners)) continue;
            context.beginPath();
            for (const [a, b] of edges) {
              context.moveTo(corners[a].x, corners[a].y);
              context.lineTo(corners[b].x, corners[b].y);
            }
            context.stroke();
          }
        }
      }

      if (host.settings.urdf_visual) {
        const visuals = host.urdfVisuals();
        drawMeshes(visuals, width, height);
        const arm = host.armPoints();
        const points = visuals.some((item) => host.isArmLink(item.name)) ? []  // URDF 가 아직 없으면 팔은 선으로
          : arm.map((point) => project(point, width, height)).filter((point) => point !== null);
        if (points.length > 1) {
          context.strokeStyle = '#d7dde8';
          context.lineWidth = 2;
          context.beginPath();
          context.moveTo(points[0].x, points[0].y);
          for (let i = 1; i < points.length; ++i) context.lineTo(points[i].x, points[i].y);
          context.stroke();
          context.fillStyle = '#9aa6b9';
          for (const point of points) {
            context.beginPath(); context.arc(point.x, point.y, 3, 0, Math.PI * 2); context.fill();
          }
        }
        // 계획 · 미리보기 자세의 팔 (유령): 지금 자세와 다른 링크만 같은 메시로 비쳐 보인다
        if (previewArm) drawMeshes(host.urdfVisuals(host.urdfPosedLinks(previewArm)), width, height, { color: [106, 169, 255], alpha: 0.35 });
      }

      if (host.settings.urdf_collision) {
        for (const primitive of host.urdfPrimitives()) {
          drawPrimitive(primitive, width, height);
        }
        drawMeshes(host.urdfMeshItems(null, false), width, height, { color: [255, 107, 107], alpha: 0.30 });
      }

      if (host.settings.axes) {
        const origin = project({ x: 0, y: 0, z: 0 }, width, height);
        const axes: [Projected | null, string][] = [
          [project({ x: 0.08, y: 0, z: 0 }, width, height), '#ff6b6b'],
          [project({ x: 0, y: 0.08, z: 0 }, width, height), '#54d18c'],
          [project({ x: 0, y: 0, z: 0.08 }, width, height), '#6aa9ff'],
        ];
        if (origin) {
          context.lineWidth = 1.5;
          for (const [end, color] of axes) {
            if (!end) continue;
            context.strokeStyle = color;
            context.beginPath(); context.moveTo(origin.x, origin.y); context.lineTo(end.x, end.y); context.stroke();
          }
        }
      }
      if (host.settings.joint_axes) {
        // 관절의 실제 회전축(URDF axis)을 그린다. 전역 XYZ가 아니다.
        for (const joint of host.urdfJointAxes()) {
          const origin = project(joint.point, width, height);
          if (!origin) continue;
          const length = 0.045;
          const a = project({ x: joint.point.x + joint.axis.x * length,
                              y: joint.point.y + joint.axis.y * length,
                              z: joint.point.z + joint.axis.z * length }, width, height);
          const b = project({ x: joint.point.x - joint.axis.x * length,
                              y: joint.point.y - joint.axis.y * length,
                              z: joint.point.z - joint.axis.z * length }, width, height);
          if (a && b) {
            context.strokeStyle = '#ff7bd5';
            context.lineWidth = 2;
            context.beginPath();
            context.moveTo(a.x, a.y);
            context.lineTo(b.x, b.y);
            context.stroke();
          }
          context.fillStyle = '#ff7bd5';
          context.beginPath(); context.arc(origin.x, origin.y, 2.5, 0, Math.PI * 2); context.fill();
        }
      }

      const target = host.latest('moveit_target_pose');
      targetScreenPoint = null;
      // 드래그 중에는 네트워크 왕복을 기다리지 않고 입력값으로 즉시 그린다.
      // 드래그가 끝난 뒤에도 서버가 새 target을 발행할 때까지 로컬 값을 유지한다.
      // (preview가 늦거나 IK 실패일 때 옛 위치로 순간적으로 튀는 것을 막는다.)
      if (edit.hold && targetKey(target) !== edit.holdKey) {
        edit.hold = false;
      }
      // 현재 TCP는 하드코딩 체인이 아니라 URDF end_effector_link의 FK를 쓴다.
      // moveit_arm/preview와 같은 링크 기준이라 카메라 회전 중에도 마커가 붙어 있다.
      const linkFrames = host.urdfLinkFrames();
      const tip = linkFrames.find((frame) => frame.name === 'end_effector_link')?.point;
      const currentTcp = tip ? { x: tip[0], y: tip[1], z: tip[2] } : edit.tcp;
      let pose: Point | null = target ? target.pose.position : null;
      let orientation: Orientation | null = target ? target.pose.orientation : null;
      if (edit.follow && currentTcp) {
        // 뷰에 처음 들어왔을 때는 서버에 남아 있는 옛 moveit_target_pose가 아니라
        // 지금 팔끝(TCP)에 목표 원반을 둔다.
        pose = currentTcp;
      } else if (!pose && currentTcp) {
        pose = currentTcp;
        orientation = { x: 0, y: 0, z: 0, w: 1 };
      }
      const editing = edit.dragging || edit.hold || performance.now() - edit.at < 250, local = edit.follow || editing;
      if (editing && !edit.follow) {
        pose = { x: Number(panel.values.x), y: Number(panel.values.y), z: Number(panel.values.z) };
      }
      if (pose && Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.z)) {
        const point = project(pose, width, height);
        if (point) {
          targetScreenPoint = point;
          // Qt Viz처럼 목표 자세 평면에 놓인 동그란 판(링) + 3축으로 그린다.
          // 드래그/입력 중에는 로컬 pitch로 즉시 회전한다 (응답 대기 없음).
          const r = edit.follow ? localRotation(pose.x, pose.y, edit.turned)
                    : local ? localRotation(pose.x, pose.y, [panel.values.roll, panel.values.pitch, panel.values.yaw].map((value) => Number(value) || 0))
                            : quatToMatrix(orientation);
          const at = pose, toWorld = (local: number[]) => ({
            x: at.x + r[0][0] * local[0] + r[0][1] * local[1] + r[0][2] * local[2],
            y: at.y + r[1][0] * local[0] + r[1][1] * local[1] + r[1][2] * local[2],
            z: at.z + r[2][0] * local[0] + r[2][1] * local[1] + r[2][2] * local[2],
          });
          const ring: (Projected | null)[] = [];
          for (let i = 0; i <= 32; ++i) {
            const angle = (i / 32) * Math.PI * 2;
            ring.push(project(toWorld([0.042 * Math.cos(angle), 0.042 * Math.sin(angle), 0]),
                              width, height));
          }
          if (all(ring)) {
            context.beginPath();
            context.moveTo(ring[0].x, ring[0].y);
            for (const item of ring.slice(1)) context.lineTo(item.x, item.y);
            context.closePath();
            context.fillStyle = 'rgba(255, 220, 90, 0.16)';
            context.fill();
            context.strokeStyle = 'rgba(255, 220, 90, 0.85)';
            context.lineWidth = 1.8;
            context.stroke();
          }
          // 자세가 카메라를 향해 링이 edge-on이 되면 원이 선으로 보인다.
          // 화면 기준 원을 항상 같이 그려서 목표 위치/드래그 핸들을 보이게 한다.
          context.beginPath();
          context.arc(point.x, point.y, 15, 0, Math.PI * 2);
          context.fillStyle = 'rgba(255, 220, 90, 0.12)';
          context.fill();
          context.strokeStyle = 'rgba(255, 220, 90, 0.9)';
          context.lineWidth = 1.8;
          context.stroke();
          const axes: [Point, string][] = [
            [toWorld([0.055, 0, 0]), '#ff6b6b'],
            [toWorld([0, 0.055, 0]), '#54d18c'],
            [toWorld([0, 0, 0.055]), '#6aa9ff'],
          ];
          context.lineWidth = 1.6;
          for (const [end, color] of axes) {
            const projected = project(end, width, height);
            if (!projected) continue;
            context.strokeStyle = color;
            context.beginPath(); context.moveTo(point.x, point.y); context.lineTo(projected.x, projected.y);
            context.stroke();
          }
          context.strokeStyle = '#ffdc5a';
          context.lineWidth = 1.6;
          context.beginPath(); context.moveTo(point.x - 6, point.y); context.lineTo(point.x + 6, point.y);
          context.moveTo(point.x, point.y - 6); context.lineTo(point.x, point.y + 6); context.stroke();

          // 목표 그리퍼 크기: TCP 링 안의 작은 원이 grip(0~27mm)에 비례해 차오른다.
          // 0mm=작은 점, 27mm=바깥 링을 거의 꽉 채움. 방향/자세와 무관하게 크기만 보여준다.
          const gripMm = Math.max(0, Number(panel.values.grip) || 0);
          const gripRatio = Math.min(1, gripMm / 27);
          const innerRadius = 0.004 + (0.042 - 0.004) * gripRatio;
          const inner: (Projected | null)[] = [];
          for (let i = 0; i <= 32; ++i) {
            const angle = (i / 32) * Math.PI * 2;
            inner.push(project(toWorld([innerRadius * Math.cos(angle), innerRadius * Math.sin(angle), 0]),
                               width, height));
          }
          if (all(inner)) {
            context.beginPath();
            context.moveTo(inner[0].x, inner[0].y);
            for (const item of inner.slice(1)) context.lineTo(item.x, item.y);
            context.closePath();
            context.fillStyle = 'rgba(255, 179, 107, 0.32)';
            context.fill();
            context.strokeStyle = '#ffb36b';
            context.lineWidth = 1.5;
            context.stroke();
          }
          const labelRight = point.x + 14 + 76 < width;
          const labelX = labelRight ? point.x + 14 : point.x - 90;
          context.font = '10px system-ui';
          context.lineWidth = 3;
          context.strokeStyle = 'rgba(0, 0, 0, 0.72)';
          context.strokeText(tr('srf-manipulation.moveit.grip_mm', gripMm.toFixed(1)), labelX, point.y + 18);
          context.fillStyle = '#ffb36b';
          context.fillText(tr('srf-manipulation.moveit.grip_mm', gripMm.toFixed(1)), labelX, point.y + 18);

          context.font = '11px system-ui';
          context.lineWidth = 3;
          context.strokeStyle = 'rgba(0, 0, 0, 0.72)';
          context.strokeText(tr('srf-manipulation.moveit.tcp_target'), labelX, point.y - 10);
          context.fillStyle = '#ffe178';
          context.fillText(tr('srf-manipulation.moveit.tcp_target'), labelX, point.y - 10);
        }
      }

      if (currentTcp) {
        const tcp = project(currentTcp, width, height);
        if (tcp) {
          context.fillStyle = '#ffb36b';
          context.beginPath(); context.arc(tcp.x, tcp.y, 6, 0, Math.PI * 2); context.fill();
        }
      }
    }
    } catch (error) {
      console.error('moveit draw', error);
    }
    requestAnimationFrame(draw);
  }
  requestAnimationFrame(draw);

  // 3D 화면에도 (Qt 와 같다): 계획한 손끝 길 · 목표 · 계획 자세의 팔
  host.addOverlay({
    key: 'moveit', topics: ['moveit_path', 'moveit_target_pose', 'moveit_arm'], label: t('srf-manipulation.moveit.plan_and_target'), tool: 'MoveIt', color: '#5fd3a0', order: 85, draw2d() {},
    draw3d(ctx, { project3d }) {
      const base = host.frameTransform('base_link');
      if (!base) return;
      const c = Math.cos(base.yaw), s = Math.sin(base.yaw);
      const at = ({ x, y, z }: Point) => project3d(base.x + c * x - s * y, base.y + s * x + c * y, (base.z || 0) + z);
      const arm = host.latest('moveit_arm');
      if (arm?.poses.length) host.draw.mesh3d(host.urdfVisuals(host.urdfPosedLinks(arm)), base, { color: [106, 169, 255], alpha: 0.35 });
      const points = (host.latest('moveit_path')?.poses ?? []).map((stamped) => at(stamped.pose.position)).filter((point) => point !== null);
      ctx.save();
      if (points.length > 1) {
        ctx.strokeStyle = '#5fd3a0', ctx.lineWidth = 2;
        ctx.beginPath();
        for (const point of points) ctx.lineTo(point.x, point.y);
        ctx.stroke();
      }
      const target = host.latest('moveit_target_pose')?.pose.position, point = target && at(target);
      if (point) {
        ctx.strokeStyle = '#ffdc5a', ctx.lineWidth = 1.8;
        ctx.beginPath(); ctx.arc(point.x, point.y, 8, 0, Math.PI * 2); ctx.stroke();
      }
      ctx.restore();
    },
  });

  function updateWorkspace() {
    const pitchDeg = Number(panel.values.pitch) || 0;
    const x = Number(panel.values.x) || 0;
    const y = Number(panel.values.y) || 0;
    const q1 = armYaw(x, y);
    const key = `${pitchDeg.toFixed(1)}|${q1.toFixed(2)}`;
    if (key === workspaceKey) return;
    workspaceKey = key;
    // 공간은 joint1 축으로 돌리기만 하면 같다 — pitch 마다 joint1=0 에서 한 번 (URDF FK 19³ 번) 구하고, 드래그 중에는 돌리기만 한다 (매번 구하면 버벅였다)
    const pitchKey = pitchDeg.toFixed(1);
    if (pitchKey !== workspaceBaseKey) {
      workspaceBaseKey = pitchKey;
      workspaceBase = host.urdfWorkspace(pitchDeg * Math.PI / 180, 0, 18);
    }
    const yaw = Math.max(-2.8274, Math.min(2.8274, q1));  // joint1 한계 (±162°)
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const armOrigin = host.urdfArmOrigin();
    workspacePoints = workspaceBase.map(([px, py, pz]) => {
      const dx = px - armOrigin.x, dy = py - armOrigin.y;
      return [armOrigin.x + c * dx - s * dy, armOrigin.y + s * dx + c * dy, pz];
    });
  }
  let workspaceBase: number[][] = [];
  let workspaceBaseKey = '';

  // MoveIt 뷰에서 TCP target을 직접 드래그한다.
  // Ctrl+가로=Pitch, Ctrl+세로=Grip, Shift=Z, Alt=Grip.
  let dragView = false;
  let dragMode = 'xy';  // 손가락으로는 패널의 XY · Z · Pitch · Grip 단추가 고른다 (panel.mode)
  let dragAxis: 'pitch' | 'grip' | null = null;      // Ctrl 드래그에서 첫 이동 방향으로 축을 고정
  let dragLast = { x: 0, y: 0 };
  const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));
  canvas.style.touchAction = 'none';
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('pointerdown', (event) => {
    const rect = canvas.getBoundingClientRect();
    const localX = event.clientX - rect.left;
    const localY = event.clientY - rect.top;
    const hit = targetScreenPoint !== null &&
      Math.hypot(localX - targetScreenPoint.x, localY - targetScreenPoint.y) <= 34;
    if (hit) edit.follow = false;  // 필드는 state 핸들러가 현재 TCP로 계속 맞춰 놓았다. 여기서는 추적만 끈다
    dragView = true;
    dragMode = event.button === 2 || !hit ? 'orbit'
      : event.altKey ? 'grip'
      : event.shiftKey ? 'z'
      : event.ctrlKey || event.metaKey ? 'pitch_grip' : panel.mode;
    dragAxis = null;
    dragLast = { x: event.clientX, y: event.clientY };
    edit.dragging = dragMode !== 'orbit';
    canvas.setPointerCapture(event.pointerId);
    event.preventDefault();
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!dragView) return;
    const dx = event.clientX - dragLast.x;
    const dy = event.clientY - dragLast.y;
    dragLast = { x: event.clientX, y: event.clientY };
    const step = 0.0015;
    if (dragMode === 'orbit') {
      camera.yaw -= dx * 0.008;
      camera.pitch = clamp(camera.pitch - dy * 0.008, 0.12, 1.25);
    } else if (dragMode === 'grip') {
      panel.set('grip', clamp(Number(panel.values.grip) - dy * 0.1, 0, 27).toFixed(1));
      preview();
    } else if (dragMode === 'z') {
      panel.set('z', clamp(Number(panel.values.z) - dy * step, panel.free ? -FAR : 0.02, panel.free ? FAR : 0.7).toFixed(4));
    } else if (dragMode === 'pitch') {
      panel.set('pitch', clamp(Number(panel.values.pitch) + dx * 0.25, -90, 90).toFixed(2));
    } else if (dragMode === 'pitch_grip') {
      // Ctrl 드래그: 처음 움직인 축으로 고정한다. 가로=Pitch, 세로=Grip.
      if (dragAxis === null && (Math.abs(dx) > 1 || Math.abs(dy) > 1)) {
        dragAxis = Math.abs(dx) >= Math.abs(dy) ? 'pitch' : 'grip';
      }
      if (dragAxis === 'pitch') {
        panel.set('pitch', clamp(Number(panel.values.pitch) + dx * 0.25, -90, 90).toFixed(2));
      } else if (dragAxis === 'grip') {
        panel.set('grip', clamp(Number(panel.values.grip) - dy * 0.1, 0, 27).toFixed(1));
      }
      preview();
    } else {
      // 화면에서 끈 방향 그대로 TCP가 따라오도록 현재 카메라 yaw/pitch 기준으로
      // 월드 XY를 계산한다. 카메라를 돌린 뒤에도 '보고 있는 화면' 기준으로 움직인다.
      const cy = Math.cos(camera.yaw);
      const sy = Math.sin(camera.yaw);
      const cp = Math.cos(camera.pitch);
      const right = dx * step;
      const down = (dy / Math.max(0.2, cp)) * step;
      const moveX = cy * right + sy * down;
      const moveY = sy * right - cy * down;
      panel.set('x', clamp(Number(panel.values.x) + moveX, panel.free ? -FAR : -0.40, panel.free ? FAR : 0.55).toFixed(4));
      panel.set('y', clamp(Number(panel.values.y) + moveY, panel.free ? -FAR : -0.45, panel.free ? FAR : 0.45).toFixed(4));
    }
    // 드래그 중에는 네트워크로 보내지 않는다. 마커는 로컬 입력값으로 즉시 움직이고
    // (draw()가 edit.dragging일 때 입력값을 그린다), 손을 뗄 때 한 번만 보낸다.
    // orbit 중에는 local edit로 취급하면 안 된다. 그러면 회전 중 TCP target이
    // 입력 필드 값으로 250ms 동안 튀었다가 제자리로 돌아온다.
    if (dragMode !== 'orbit') {
      edit.at = performance.now();
    }
    event.preventDefault();
  });
  canvas.addEventListener('pointerup', (event) => {
    edit.dragging = false;  // 끄는 동안은 preview 가 보내지 않는다: 먼저 내린다
    if (dragView && dragMode !== 'orbit') {
      edit.at = performance.now();
      edit.hold = true;
      edit.holdKey = targetKey(host.latest('moveit_target_pose'));
      preview();
    }
    dragView = false;
    event.preventDefault();
  });
  canvas.addEventListener('pointercancel', () => { dragView = false; edit.dragging = false; });
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    camera.distance = clamp(camera.distance * (event.deltaY < 0 ? 0.9 : 1.1), 0.35, 4.0);
  }, { passive: false });

  return armYaw;
}
