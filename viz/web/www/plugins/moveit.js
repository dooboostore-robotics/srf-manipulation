import { say, t, tr } from '../i18n.js';
import { button, buttonRow, parseFields, row, setLevel } from './util.js';
import { drawParts } from '../mesh3d.js';
import { goalError, keptSelect, onMoveGroup, poseButtons } from './move_group.js';

// 플래너 고르기 (nav 의 경로 계획기 칸과 같다): 목록 · 지금 것은 앱이 말하고 (moveit_planner/list_plugins), 고르면 바로 바꾼다 (moveit_planner/set_plugin).
// 플래너를 안 적은 모든 목표가 이것을 쓴다. 플러그인은 App 마다 다르니 기준 ★ 에게만
function plannerChoice(host, grid, changed) {
  const field = document.createElement('div');
  field.className = 'moveit-field';
  const name = say(document.createElement('label'), t('srf-manipulation.moveit.planner'));
  const select = document.createElement('select');
  select.className = 'value-button';
  const note = document.createElement('div');
  note.className = 'muted';
  note.style.cssText = 'font-size:11px;line-height:1.4';
  field.append(name, select, note);
  grid.append(field);
  let turn = 0, shown = '';  // 늦게 온 옛 답은 버린다 · 같은 목록이면 다시 그리지 않는다 (펼쳐 둔 칸이 닫힌다)
  const read = async () => {
    const mine = ++turn;
    let answer = {}, problem = '';
    try { answer = await host.rpc('moveit/list_plugins'); } catch (error) { problem = error.message; }
    if (mine !== turn) return;
    const { available = [], current = '' } = answer;  // id 는 type 그대로라 available 이 목록의 전부다
    const types = available.map((item) => item.type);
    if (shown !== JSON.stringify(types)) {
      shown = JSON.stringify(types);
      select.replaceChildren(...types.map((type) => new Option(type.replace(/^.*\//, ''), type)));
    }
    select.value = current;
    select.disabled = !types.length;
    say(note, problem ? t('srf-manipulation.moveit.cannot_read', problem) : t(available.find((item) => item.type === current)?.description ?? ''));
  };
  select.addEventListener('change', async () => {
    const plugin = select.value;
    ++turn;
    select.disabled = true;
    host.noteReferenceOnly(t('srf-manipulation.moveit.planner'));
    try {
      const answer = await host.rpc('moveit/set_plugin', { plugin });
      if (!answer.ok) throw new Error(answer.error);
      changed();
    } catch (error) {
      host.toast(t('srf-manipulation.moveit.not_switched', error.message));
    }
    read();
  });
  setInterval(() => { if (grid.offsetParent !== null) read(); }, 2000);  // 다른 화면에서 바꾼 것도 보인다
  window.addEventListener('app-reference', read);
  read();
}

export function init(host, entry = {}) {
  // MoveIt 뷰가 구독하는 토픽을 Subscriptions 패널에 MoveIt 소유로 표시한다.
  // 이미 gateways가 구독 중이면 재구독하지 않는다.
  host.registerTopic({ name: 'moveit_target_pose', kind: 12, source: 'MoveIt' }).catch(() => {});
  host.registerTopic({ name: 'moveit_arm', kind: 9, source: 'MoveIt' }).catch(() => {});
  host.registerTopic({ name: 'moveit_path', kind: 9, source: 'MoveIt' }).catch(() => {});
  const view = host.addView({ id: 'moveit', title: 'MoveIt' });
  const canvas = document.createElement('canvas');
  canvas.className = 'moveit-canvas';
  view.panel.append(canvas);
  const context = canvas.getContext('2d');

  const camera = { yaw: -0.6, pitch: 0.45, distance: 1.05, tx: 0.15, ty: 0.0, tz: 0.18 };
  // joint1 회전축의 base_link 좌표. workspace 평면과 target yaw를 IK와 같은 기준으로 맞춘다.
  const armYaw = (x, y) => {
    const origin = host.urdfArmOrigin();  // URDF 는 화면이 열린 뒤에 온다: 쓸 때마다 읽는다
    return Math.atan2(y - origin.y, x - origin.x);
  };
  let targetScreenPoint = null;
  let workspacePoints = [];
  let workspaceKey = '';
  let draggingTarget = false;
  let targetHold = false;       // 드래그 후 서버 target 갱신 전까지 로컬 목표 유지
  let targetHoldKey = '';
  let lastLocalEdit = 0;

  const targetKey = (target) => {
    if (!target || !target.pose || !target.pose.position || !target.pose.orientation) return '';
    const p = target.pose.position;
    const q = target.pose.orientation;
    return [p.x, p.y, p.z, q.x, q.y, q.z, q.w].map((value) => Number(value).toFixed(5)).join(',');
  };

  function project(point, width, height) {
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

  function drawBox(box, width, height) {
    const edges = [[0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6], [3, 7],
                   [4, 5], [4, 6], [5, 7], [6, 7]];
    const points = box.corners.map((corner) => project(
        { x: corner[0], y: corner[1], z: corner[2] }, width, height));
    if (points.some((point) => point === null)) return;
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
  let touchBoxes = [];
  function drawTouchBox([x, y, z, qx, qy, qz, qw, ...size], width, height) {
    const corners = [];
    for (const sx of [-0.5, 0.5]) for (const sy of [-0.5, 0.5]) for (const sz of [-0.5, 0.5]) {
      const v = [sx * size[0], sy * size[1], sz * size[2]];
      const c = [qy * v[2] - qz * v[1], qz * v[0] - qx * v[2], qx * v[1] - qy * v[0]].map((value) => 2 * value);
      corners.push(project({
        x: x + v[0] + qw * c[0] + qy * c[2] - qz * c[1],
        y: y + v[1] + qw * c[1] + qz * c[0] - qx * c[2],
        z: z + v[2] + qw * c[2] + qx * c[1] - qy * c[0],
      }, width, height));
    }
    if (corners.some((corner) => !corner)) return;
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

  function applyMatrix(matrix, point) {
    return [
      matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2] + matrix[0][3],
      matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2] + matrix[1][3],
      matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2] + matrix[2][3],
    ];
  }

  // 로컬 입력값(위치/pitch)으로 목표 자세 행렬을 만든다.
  // 드래그 중에는 서버 응답을 기다리지 않고 이 값으로 원반을 즉시 회전시킨다.
  function localRotation(x, y, pitchDegrees) {
    const pitch = pitchDegrees * Math.PI / 180.0;
    const yaw = armYaw(x, y);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    // Rz(yaw) * Ry(+pitch): pitch_down(+가 아래) 규약과 맞춘다.
    return [
      [cy * cp, -sy, cy * sp],
      [sy * cp, cy, sy * sp],
      [-sp, 0, cp],
    ];
  }
  function quatToMatrix(quaternion) {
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

  function drawPrimitive(primitive, width, height) {
    if (primitive.type === 'box') {
      drawBox(primitive, width, height);
      return;
    }
    if (primitive.type === 'cylinder') {
      const count = 12;
      const top = [];
      const bottom = [];
      for (let i = 0; i < count; ++i) {
        const angle = (i / count) * Math.PI * 2;
        const x = Math.cos(angle) * primitive.radius;
        const y = Math.sin(angle) * primitive.radius;
        top.push(applyMatrix(primitive.transform, [x, y, primitive.length / 2]));
        bottom.push(applyMatrix(primitive.transform, [x, y, -primitive.length / 2]));
      }
      const projectedTop = top.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      const projectedBottom = bottom.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      if (projectedTop.some((point) => !point) || projectedBottom.some((point) => !point)) return;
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

  function applyMat4(matrix, point) {
    return [
      matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2] + matrix[0][3],
      matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2] + matrix[1][3],
      matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2] + matrix[2][3],
    ];
  }

  // URDF STL mesh: 3D 뷰와 같은 정점/삼각형을 이 뷰의 카메라로 투영해 깊이 정렬 후 채운다.
  function drawMeshes(items, width, height, options = {}) {
    if (drawParts(context, items, { camera, width, height }, options)) return;
    // WebGL 이 없다: 성긴 메시를 canvas 로
    const alpha = options.alpha ?? 1.0;  // 3D 뷰는 불투명
    const light = [0.35, -0.45, 0.82];
    const faces = [];
    for (const item of items) for (const triangle of item.triangles) {
      const base = triangle.map((vertex) => applyMat4(item.transform, vertex));
      const projected = base.map((point) => project({ x: point[0], y: point[1], z: point[2] }, width, height));
      if (projected.some((point) => !point)) continue;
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
      if (path && Array.isArray(path.poses) && path.poses.length > 1) {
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
      if (previewArm && Array.isArray(previewArm.poses) && previewArm.poses.length > 1) {
        const points = previewArm.poses.map((stamped) => project(stamped.pose.position, width, height))
            .filter(Boolean);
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

      for (const box of touchBoxes) drawTouchBox(box, width, height);

      // 현재 target pitch에서 4DOF wrist가 실제로 닿는 공간. FK 샘플 → 2cm 셀 영역.
      if (workspaceToggle && workspaceToggle.checked) {
        updateWorkspace();
        if (workspacePoints.length > 0) {
          const cell = 0.02;
          const cells = new Map();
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
            if (corners.some((corner) => !corner)) continue;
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
        const arm = host.armPoints ? host.armPoints() : [];
        const points = visuals.some((item) => host.isArmLink(item.name)) ? []  // URDF 가 아직 없으면 팔은 선으로
          : arm.map((point) => project(point, width, height)).filter(Boolean);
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
        if (previewArm?.poses) drawMeshes(host.urdfVisuals(host.urdfPosedLinks(previewArm)), width, height, { color: [106, 169, 255], alpha: 0.35 });
      }

      if (host.settings.urdf_collision) {
        for (const primitive of (host.urdfPrimitives ? host.urdfPrimitives() : [])) {
          drawPrimitive(primitive, width, height);
        }
        drawMeshes(host.urdfMeshItems(null, false), width, height, { color: [255, 107, 107], alpha: 0.30 });
      }

      if (host.settings.axes) {
        const origin = project({ x: 0, y: 0, z: 0 }, width, height);
        const axes = [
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
        for (const joint of (host.urdfJointAxes ? host.urdfJointAxes() : [])) {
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
      if (targetHold && targetKey(target) !== targetHoldKey) {
        targetHold = false;
      }
      // 현재 TCP는 하드코딩 체인이 아니라 URDF end_effector_link의 FK를 쓴다.
      // moveit_arm/preview와 같은 링크 기준이라 카메라 회전 중에도 마커가 붙어 있다.
      const linkFrames = host.urdfLinkFrames ? host.urdfLinkFrames() : [];
      const endFrame = linkFrames.find((frame) => frame.name === 'end_effector_link');
      // urdfLinkFrames().point 는 [x,y,z] 배열이다. draw/project는 {x,y,z}를 쓴다.
      const currentTcp = endFrame && Array.isArray(endFrame.point)
        ? { x: endFrame.point[0], y: endFrame.point[1], z: endFrame.point[2] }
        : endFrame ? endFrame.point : null;
      let pose = target ? target.pose.position : null;
      let orientation = target ? target.pose.orientation : null;
      if (followCurrent && currentTcp) {
        // 뷰에 처음 들어왔을 때는 서버에 남아 있는 옛 moveit_target_pose가 아니라
        // 지금 팔끝(TCP)에 목표 원반을 둔다.
        pose = currentTcp;
      } else if (!pose && currentTcp) {
        pose = currentTcp;
        orientation = { x: 0, y: 0, z: 0, w: 1 };
      }
      const local = followCurrent || draggingTarget || targetHold || performance.now() - lastLocalEdit < 250;
      if ((draggingTarget || targetHold || performance.now() - lastLocalEdit < 250) && !followCurrent) {
        pose = { x: Number(xInput.value), y: Number(yInput.value), z: Number(zInput.value) };
      }
      if (pose && Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.z)) {
        const point = project(pose, width, height);
        if (point) {
          targetScreenPoint = point;
          // Qt Viz처럼 목표 자세 평면에 놓인 동그란 판(링) + 3축으로 그린다.
          // 드래그/입력 중에는 로컬 pitch로 즉시 회전한다 (응답 대기 없음).
          const r = followCurrent ? localRotation(pose.x, pose.y, currentPitch)
                    : local ? localRotation(pose.x, pose.y, Number(pitchInput.value) || 0)
                            : quatToMatrix(orientation);
          const toWorld = (local) => ({
            x: pose.x + r[0][0] * local[0] + r[0][1] * local[1] + r[0][2] * local[2],
            y: pose.y + r[1][0] * local[0] + r[1][1] * local[1] + r[1][2] * local[2],
            z: pose.z + r[2][0] * local[0] + r[2][1] * local[1] + r[2][2] * local[2],
          });
          const ring = [];
          for (let i = 0; i <= 32; ++i) {
            const angle = (i / 32) * Math.PI * 2;
            ring.push(project(toWorld([0.042 * Math.cos(angle), 0.042 * Math.sin(angle), 0]),
                              width, height));
          }
          const ringOk = ring.every(Boolean);
          if (ringOk) {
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
          const axes = [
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
          const gripMm = Math.max(0, Number(gripInput.value) || 0);
          const gripRatio = Math.min(1, gripMm / 27);
          const innerRadius = 0.004 + (0.042 - 0.004) * gripRatio;
          const inner = [];
          for (let i = 0; i <= 32; ++i) {
            const angle = (i / 32) * Math.PI * 2;
            inner.push(project(toWorld([innerRadius * Math.cos(angle), innerRadius * Math.sin(angle), 0]),
                               width, height));
          }
          if (inner.every(Boolean)) {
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
      const at = ({ x, y, z }) => project3d(base.x + c * x - s * y, base.y + s * x + c * y, (base.z || 0) + z);
      const arm = host.latest('moveit_arm');
      if (arm?.poses?.length) host.draw.mesh3d(host.urdfVisuals(host.urdfPosedLinks(arm)), base, { color: [106, 169, 255], alpha: 0.35 });
      const points = (host.latest('moveit_path')?.poses ?? []).map((stamped) => at(stamped.pose.position)).filter(Boolean);
      ctx.save();
      if (points.length > 1) {
        ctx.strokeStyle = '#5fd3a0', ctx.lineWidth = 2;
        ctx.beginPath();
        for (const point of points) ctx.lineTo(point.x, point.y);
        ctx.stroke();
      }
      const target = host.latest('moveit_target_pose')?.pose?.position, point = target && at(target);
      if (point) {
        ctx.strokeStyle = '#ffdc5a', ctx.lineWidth = 1.8;
        ctx.beginPath(); ctx.arc(point.x, point.y, 8, 0, Math.PI * 2); ctx.stroke();
      }
      ctx.restore();
    },
  });

  const body = host.addPanel('MoveIt');
  const status = row(body, t('srf-manipulation.moveit.status'));
  const state = row(body, t('srf-manipulation.common.arm'));

  const grid = document.createElement('div');
  grid.className = 'moveit-grid';
  body.append(grid);
  // 숫자 입력은 라이브 input 대신 클릭 → 확인 다이얼로그로 받는다 (costmap과 같은 패턴).
  const editDialog = document.createElement('dialog');
  editDialog.className = 'edit-dialog';
  const editForm = document.createElement('form');
  const editTitle = document.createElement('div');
  editTitle.className = 'edit-title';
  const editCurrent = document.createElement('div');
  editCurrent.className = 'edit-current';
  const editLabel = document.createElement('label');
  const editCaption = document.createElement('span');
  say(editCaption, t('srf-manipulation.moveit.new_value'));
  const editInput = document.createElement('input');
  editInput.type = 'number';
  editInput.step = 'any';
  editInput.required = true;
  editLabel.append(editCaption, editInput);
  const editButtons = document.createElement('div');
  editButtons.className = 'btn-row';
  editForm.append(editTitle, editCurrent, editLabel, editButtons);
  editDialog.append(editForm);
  body.append(editDialog);

  let editResolve = null;
  const finishEdit = (value) => {
    if (!editResolve) return;
    const resolve = editResolve;
    editResolve = null;
    if (editDialog.open) editDialog.close();
    resolve(value);
  };
  editForm.addEventListener('submit', (event) => {
    event.preventDefault();
    const value = Number(editInput.value);
    if (!Number.isFinite(value)) {
      editInput.reportValidity();
      return;
    }
    finishEdit(value);
  });
  editDialog.addEventListener('cancel', (event) => {
    event.preventDefault();
    finishEdit(null);
  });
  editDialog.addEventListener('close', () => finishEdit(null));
  const cancelEdit = document.createElement('button');
  cancelEdit.type = 'button';
  say(cancelEdit, t('srf-manipulation.moveit.cancel'));
  cancelEdit.addEventListener('click', () => finishEdit(null));
  const applyEdit = document.createElement('button');
  applyEdit.type = 'button';
  applyEdit.className = 'primary';
  say(applyEdit, t('srf-manipulation.moveit.ok'));
  applyEdit.addEventListener('click', () => editForm.requestSubmit());
  editButtons.append(cancelEdit, applyEdit);

  const openNumberDialog = (caption, value, step) => new Promise((resolve) => {
    editResolve = resolve;
    say(editTitle, caption);
    say(editCurrent, t('srf-manipulation.moveit.now', value));
    say(editCaption, t('srf-manipulation.moveit.new_value'));
    editInput.step = step > 0 ? String(step) : 'any';
    editInput.value = String(value);
    editDialog.showModal();
    editInput.focus();
    editInput.select();
  });

  const numeric = (label, value, step) => {
    const wrapper = document.createElement('div');
    wrapper.className = 'moveit-field';
    const name = document.createElement('label');
    say(name, label);
    const field = document.createElement('button');
    field.type = 'button';
    field.className = 'value-button';
    say(field, t('srf-manipulation.moveit.click_to_change_it'), 'title');
    const input = document.createElement('input');
    input.type = 'number';
    input.step = String(step);
    input.hidden = true;
    let current = String(value);
    // 기존 코드는 input.value를 읽고 쓴다. 드래그/Current/상태 갱신도
    // 버튼 텍스트에 바로 반영되도록 value를 own accessor로 가린다.
    Object.defineProperty(input, 'value', {
      configurable: true,
      get() { return current; },
      set(next) {
        current = String(next);
        field.textContent = current;
      },
    });
    field.textContent = current;
    field.addEventListener('click', async () => {
      const next = await openNumberDialog(label, current, step);
      if (next === null) return;
      input.value = String(next);
      input.dispatchEvent(new Event('input', { bubbles: true }));
    });
    wrapper.append(name, field, input);
    grid.append(wrapper);
    return input;
  };
  const xInput = numeric('X', 0.334, 0.0001);
  const yInput = numeric('Y', 0.0, 0.0001);
  const zInput = numeric('Z', 0.318, 0.0001);
  const pitchInput = numeric(t('srf-manipulation.moveit.pitch'), 0.0, 0.01);
  const toleranceInput = numeric(t('srf-manipulation.moveit.pitch_3'), Number(host.router.getSearchParams().get('pitch_tolerance')) || 0, 1);  // goal_orientation_tolerance
  say(toleranceInput.parentElement, t('srf-manipulation.moveit.may_tilt_this_much_from'), 'title');
  const gripInput = numeric(t('srf-manipulation.moveit.grip'), 0.0, 0.1);
  const speedInput = numeric(t('srf-manipulation.moveit.speed'), 1.0, 0.1);
  plannerChoice(host, grid, () => schedulePreview());
  const controllerWrap = document.createElement('div');
  controllerWrap.className = 'moveit-field';
  const controllerLabel = document.createElement('label');
  say(controllerLabel, t('srf-manipulation.moveit.controller'));
  const controller = keptSelect(host, 'controller');
  const controllerSelect = controller.select;
  controllerWrap.append(controllerLabel, controllerSelect);
  grid.append(controllerWrap);
  const cartesianRow = document.createElement('label');
  cartesianRow.className = 'moveit-check';
  const cartesian = document.createElement('input');
  cartesian.type = 'checkbox';
  cartesian.checked = !host.router.getSearchParams().getAll('moveit').includes('-cartesian');
  cartesianRow.append(cartesian, say(document.createElement('span'), t('srf-manipulation.moveit.straight_line_cartesian')));
  grid.append(cartesianRow);
  const workspaceRow = document.createElement('label');
  workspaceRow.className = 'moveit-check';
  const workspaceToggle = document.createElement('input');
  workspaceToggle.type = 'checkbox';
  workspaceToggle.checked = !host.router.getSearchParams().getAll('moveit').includes('-workspace');
  workspaceRow.append(workspaceToggle, say(document.createElement('span'), t('srf-manipulation.moveit.reachable_space')));
  grid.append(workspaceRow);
  const keepOff = () => host.router.replaceUpsertSearchParam({ moveit: [...(cartesian.checked ? [] : ['-cartesian']), ...(workspaceToggle.checked ? [] : ['-workspace'])] });
  workspaceToggle.addEventListener('change', () => {
    workspaceKey = '';
    keepOff();
  });
  function updateWorkspace() {
    if (!workspaceToggle.checked) {
      workspacePoints = [];
      workspaceKey = 'off';
      return;
    }
    const pitchDeg = Number(pitchInput.value) || 0;
    const x = Number(xInput.value) || 0;
    const y = Number(yInput.value) || 0;
    const q1 = armYaw(x, y);
    const key = `${pitchDeg.toFixed(1)}|${q1.toFixed(2)}`;
    if (key === workspaceKey) return;
    workspaceKey = key;
    // 공간은 joint1 축으로 돌리기만 하면 같다 — pitch 마다 joint1=0 에서 한 번 (URDF FK 19³ 번) 구하고, 드래그 중에는 돌리기만 한다 (매번 구하면 버벅였다)
    const pitchKey = pitchDeg.toFixed(1);
    if (pitchKey !== workspaceBaseKey) {
      workspaceBaseKey = pitchKey;
      workspaceBase = host.urdfWorkspace ? host.urdfWorkspace(pitchDeg * Math.PI / 180, 0, 18) : [];
    }
    const yaw = Math.max(-2.8274, Math.min(2.8274, q1));  // joint1 한계 (±162°)
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const armOrigin = host.urdfArmOrigin();
    workspacePoints = workspaceBase.map(([px, py, pz]) => {
      const dx = px - armOrigin.x, dy = py - armOrigin.y;
      return [armOrigin.x + c * dx - s * dy, armOrigin.y + s * dx + c * dy, pz];
    });
  }
  let workspaceBase = [];
  let workspaceBaseKey = '';

  let updating = false;
  let targetInitialized = false;
  let followCurrent = true;   // 첫 진입: 서버의 옛 target 대신 실제 TCP에 마커
  let currentPitch = 0;
  let previewTimer = null;
  let currentGoal = null;
  const sendGoal = async (planOnly, preset = '') => {
    if (updating) return;
    // 필드를 건드리지 않았으면 moveit_state 처리기가 맞춰 둔 지금 TCP 가 목표다
    followCurrent = false;
    const params = {
      x: Number(xInput.value),
      y: Number(yInput.value),
      z: Number(zInput.value),
      pitch: Number(pitchInput.value),
      yaw: armYaw(Number(xInput.value), Number(yInput.value)),
      pitch_tolerance: Number(toleranceInput.value),
      grip: Number(gripInput.value),
      speed: Number(speedInput.value) || 1.0,
      controller: controllerSelect.value,
      cartesian: cartesian.checked,
      plan_only: planOnly,
    };
    if (preset) params.preset = preset;
    setLevel(status, planOnly ? t('srf-manipulation.moveit.planning') : t('srf-manipulation.moveit.executing'), 'warn');  // 답이 늦어도 (최대 10 초) 눌린 것은 보인다
    try {
      const response = await host.rpc('moveit/send_goal', params);
      if (!response.accepted) {
        setLevel(status, t((tr) => `MoveIt: ${response.error || tr('srf-manipulation.common.goal_rejected')}`), 'warn');
        return;
      }
      currentGoal = response.goal_id;
      const error = await goalError(host, response.goal_id);
      if (error && !status.textContent.includes(error.replace(/ \(error_code \d+\)$/, ''))) setLevel(status, t('srf-manipulation.common.moveit_failed_2', error), 'bad');  // 같은 까닭이 moveit_status 로 벌써 왔으면 그대로 둔다
    } catch (error) {
      setLevel(status, t('srf-manipulation.common.moveit_failed_2', error.message), 'bad');
    }
  };
  const schedulePreview = () => {
    if (updating || draggingTarget) return;
    if (previewTimer) clearTimeout(previewTimer);
    previewTimer = setTimeout(() => sendGoal(true), 180);
  };
  for (const input of [xInput, yInput, zInput, pitchInput, gripInput]) {
    input.addEventListener('input', () => {
      followCurrent = false;
      lastLocalEdit = performance.now();
      schedulePreview();
    });
  }
  toleranceInput.addEventListener('input', () => {
    toleranceInput.value = String(Math.min(90, Math.max(0, Number(toleranceInput.value) || 0)));
    host.router.replaceUpsertSearchParam({ pitch_tolerance: Number(toleranceInput.value) ? [toleranceInput.value] : [] });
    schedulePreview();
  });
  cartesian.addEventListener('change', () => {
    keepOff();
    schedulePreview();
  });

  const gripRow = document.createElement('div');
  gripRow.className = 'field';
  const gripLabel = document.createElement('label');
  say(gripLabel, t('srf-manipulation.moveit.grip'));
  const gripSlider = document.createElement('input');
  gripSlider.type = 'range';
  gripSlider.min = '0';
  gripSlider.max = '27';
  gripSlider.step = '0.1';
  gripSlider.value = gripInput.value;
  const gripValue = document.createElement('div');
  gripValue.className = 'moveit-grip-value';
  const gripVisual = document.createElement('div');
  gripVisual.className = 'moveit-grip-visual';
  const jawLeft = document.createElement('span');
  jawLeft.className = 'jaw';
  const jawRight = document.createElement('span');
  jawRight.className = 'jaw';
  gripVisual.append(jawLeft, jawRight);
  gripRow.append(gripLabel, gripSlider, gripVisual, gripValue);
  body.append(gripRow);
  const updateGripUi = () => {
    const value = Number(gripInput.value);
    const valid = Number.isFinite(value) ? value : 0;
    gripValue.textContent = `${valid.toFixed(1)} mm`;
    gripSlider.value = gripInput.value;
    gripVisual.style.setProperty('--grip-gap', `${2 + Math.max(0, valid) * 0.8}px`);
  };
  gripSlider.addEventListener('input', () => {
    gripInput.value = gripSlider.value;
    updateGripUi();
    schedulePreview();
  });
  gripInput.addEventListener('input', () => {
    updateGripUi();
  });
  updateGripUi();

  const modeRow = buttonRow(body);
  const modeHint = document.createElement('div');
  modeHint.className = 'muted';
  say(modeHint, t('srf-manipulation.moveit.choose_what_a_drag_of'));
  body.append(modeHint);
  const modeButtons = new Map();
  for (const [label, mode] of [['XY', 'xy'], ['Z', 'z'], [t('srf-manipulation.moveit.pitch'), 'pitch'], [t('srf-manipulation.moveit.grip'), 'grip']]) {
    const modeButton = button(modeRow, label, () => {
      dragOverride = mode;
      for (const [key, item] of modeButtons) item.className = key === mode ? 'primary' : '';
    });
    if (mode === 'xy') modeButton.className = 'primary';
    modeButtons.set(mode, modeButton);
  }

  // MoveIt 뷰에서 TCP target을 직접 드래그한다.
  // Ctrl+가로=Pitch, Ctrl+세로=Grip, Shift=Z, Alt=Grip.
  let dragView = false;
  let dragMode = 'xy';
  let dragOverride = 'xy';  // 모바일용: XY/Z/Pitch/Grip 모드 버튼
  let dragAxis = null;      // Ctrl 드래그에서 첫 이동 방향으로 축을 고정
  let dragLast = { x: 0, y: 0 };
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
  canvas.style.touchAction = 'none';
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('pointerdown', (event) => {
    const rect = canvas.getBoundingClientRect();
    const localX = event.clientX - rect.left;
    const localY = event.clientY - rect.top;
    const hit = targetScreenPoint !== null &&
      Math.hypot(localX - targetScreenPoint.x, localY - targetScreenPoint.y) <= 34;
    if (hit && followCurrent) {
      // 필드는 state 핸들러가 현재 TCP로 계속 맞춰 놓았다. 여기서는 추적만 끈다.
      followCurrent = false;
    }
    dragView = true;
    dragMode = event.button === 2 || !hit ? 'orbit'
      : event.altKey ? 'grip'
      : event.shiftKey ? 'z'
      : event.ctrlKey || event.metaKey ? 'pitch_grip' : dragOverride;
    dragAxis = null;
    dragLast = { x: event.clientX, y: event.clientY };
    draggingTarget = dragMode !== 'orbit';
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
      gripInput.value = clamp(Number(gripInput.value) - dy * 0.1, 0, 27).toFixed(1);
      updateGripUi();
      schedulePreview();
    } else if (dragMode === 'z') {
      zInput.value = clamp(Number(zInput.value) - dy * step, 0.02, 0.7).toFixed(4);
    } else if (dragMode === 'pitch') {
      pitchInput.value = clamp(Number(pitchInput.value) + dx * 0.25, -90, 90).toFixed(2);
    } else if (dragMode === 'pitch_grip') {
      // Ctrl 드래그: 처음 움직인 축으로 고정한다. 가로=Pitch, 세로=Grip.
      if (dragAxis === null && (Math.abs(dx) > 1 || Math.abs(dy) > 1)) {
        dragAxis = Math.abs(dx) >= Math.abs(dy) ? 'pitch' : 'grip';
      }
      if (dragAxis === 'pitch') {
        pitchInput.value = clamp(Number(pitchInput.value) + dx * 0.25, -90, 90).toFixed(2);
      } else if (dragAxis === 'grip') {
        gripInput.value = clamp(Number(gripInput.value) - dy * 0.1, 0, 27).toFixed(1);
        updateGripUi();
      }
      schedulePreview();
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
      xInput.value = clamp(Number(xInput.value) + moveX, -0.40, 0.55).toFixed(4);
      yInput.value = clamp(Number(yInput.value) + moveY, -0.45, 0.45).toFixed(4);
    }
    // 드래그 중에는 네트워크로 보내지 않는다. 마커는 로컬 입력값으로 즉시 움직이고
    // (draw()가 draggingTarget일 때 입력값을 그린다), 손을 뗄 때 한 번만 보낸다.
    // orbit 중에는 local edit로 취급하면 안 된다. 그러면 회전 중 TCP target이
    // 입력 필드 값으로 250ms 동안 튀었다가 제자리로 돌아온다.
    if (dragMode !== 'orbit') {
      lastLocalEdit = performance.now();
    }
    event.preventDefault();
  });
  canvas.addEventListener('pointerup', (event) => {
    draggingTarget = false;  // 끄는 동안은 schedulePreview 가 보내지 않는다: 먼저 내린다
    if (dragView && dragMode !== 'orbit') {
      lastLocalEdit = performance.now();
      targetHold = true;
      targetHoldKey = targetKey(host.latest('moveit_target_pose'));
      schedulePreview();
    }
    dragView = false;
    event.preventDefault();
  });
  canvas.addEventListener('pointercancel', () => { dragView = false; draggingTarget = false; });
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    camera.distance = clamp(camera.distance * (event.deltaY < 0 ? 0.9 : 1.1), 0.35, 4.0);
  }, { passive: false });

  const presetRow = buttonRow(body);
  const preset = async (mode) => {
    followCurrent = false;
    host.setArmTorque(true);
    sendGoal(false, mode);  // 컨트롤러 전환 없음 — 실행 노드 (또는 joint_state_mux) 가 MoveIt · 손 조작을 고른다
  };

  // 3D 지도를 읽는 플래너 (read_esdf_world) 는 못 본 곳을 막힌 것으로 본다: 팔 둘레를 먼저 봐야 한다. 못 본 곳을 지나므로 사람만 시작한다
  const lookRow = buttonRow(body);
  lookRow.style.display = 'none';  // .btn-row 의 display 가 hidden 을 이긴다
  const look = async (on) => {
    if (on && !window.confirm(tr('srf-manipulation.moveit.the_arm_will_move_is'))) return;
    try {
      const response = await host.rpc('moveit/look_around', { on });
      setLevel(status, t((tr) => `${tr('srf-manipulation.moveit.look_around_the_arm')}: ${response.message || (on ? tr('srf-manipulation.moveit.started') : tr('srf-manipulation.moveit.stopped'))}`), response.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(status, t((tr) => `${tr('srf-manipulation.moveit.look_around_the_arm')}: ${error.message}`), 'bad');
    }
  };
  say(button(lookRow, t('srf-manipulation.moveit.look_around_the_arm'), () => look(true)), t('srf-manipulation.moveit.looks_around_with_the_wrist'), 'title');
  button(lookRow, t('srf-manipulation.common.stop'), () => look(false), 'danger');
  const lookNote = document.createElement('span');
  lookNote.className = 'muted';
  lookNote.style.cssText = 'grid-column: 1 / -1; flex-basis: 100%';  // 단추 아래 한 줄: 옆에 두면 단추가 글 높이만큼 늘어난다
  say(lookNote, t('srf-manipulation.moveit.the_arm_passes_places_it'));
  lookRow.append(lookNote);

  onMoveGroup(host, (robot) => {
    poseButtons(presetRow, robot.poses, entry.options || {}, preset);
    lookRow.style.display = robot.readsWorld ? '' : 'none';
  });

  const actionRow = buttonRow(body);
  button(actionRow, t('srf-manipulation.moveit.current_pose'), () => {
    targetHold = false;
    lastLocalEdit = 0;
    followCurrent = true;
    const values = parseFields(host.latest('moveit_state')?.data);
    const tcp = (values.get('tcp') || '0,0,0').split(',').map(Number);
    updating = true;
    xInput.value = String(tcp[0] || 0);
    yInput.value = String(tcp[1] || 0);
    zInput.value = String(tcp[2] || 0);
    pitchInput.value = String(Number(values.get('pitch')) || 0);
    gripInput.value = String(Number(values.get('grip')) || 0);
    updating = false;
    schedulePreview();
  });
  const goalButtons = [button(actionRow, t('srf-manipulation.moveit.plan_motion'), () => sendGoal(true)), button(actionRow, t('srf-manipulation.moveit.execute'), () => sendGoal(false), 'primary')];
  button(actionRow, t('srf-manipulation.moveit.cancel'), async () => {
    try {
      const response = await host.rpc('moveit/cancel', { goal_id: currentGoal || '' });
      setLevel(status, response.ok ? t('srf-manipulation.moveit.cancelling') : t('srf-manipulation.moveit.there_is_no_goal_to'), response.ok ? 'warn' : 'bad');
    } catch (error) {
      setLevel(status, t('srf-manipulation.moveit.not_cancelled', error.message), 'bad');
    }
  }, 'danger');

  const scrubRow = document.createElement('div');
  scrubRow.className = 'field';
  const scrubLabel = document.createElement('label');
  say(scrubLabel, t('srf-manipulation.moveit.trajectory'));
  const scrub = document.createElement('input');
  scrub.type = 'range';
  scrub.min = '0';
  scrub.max = '0';
  scrub.value = '0';
  scrub.disabled = true;
  scrubRow.append(scrubLabel, scrub);
  body.append(scrubRow);
  let scrubTimer = null;
  scrub.addEventListener('input', () => {
    if (scrubTimer) clearTimeout(scrubTimer);
    scrubTimer = setTimeout(() => {
      host.rpc('moveit/scrub', { index: Number(scrub.value) }).catch((error) => {
        setLevel(status, t('srf-manipulation.moveit.the_preview_did_not_move_3', error.message), 'bad');
      });
    }, 60);
  });

  host.onEvent('moveit/feedback', (params) => {
    setLevel(status, `MoveIt: ${params.state || '-'} ${Math.round((params.progress || 0) * 100)}%`, 'warn');
  });
  host.onTopic('moveit_status', (message) => {
    const text = message.data || '-';
    const level = /fail|error|reject|abort/i.test(text) ? 'bad'
      : /ok|done|succeed|ready|완료/i.test(text) ? 'ok' : 'warn';
    // 위치는 가까운데 pitch만 안 맞는 경우가 많다 — 4DOF wrist 한계.
    const ik = /IK 도달 불가 \(pos err ([\d.]+) m, pitch err ([\d.]+)°\)/.exec(text);
    const hint = ik && Number(ik[1]) < 0.06 && Number(ik[2]) > 1
      ? t((tr) => `${text} · ${tr('srf-manipulation.moveit.the_place_is_in_reach')}`)
      : text;
    setLevel(status, hint, level);
  });
  host.onTopic('moveit/controller_list', (message) => controller.fill(String(message.data || '').split(',').filter(Boolean)));
  host.onTopic('moveit_state', (message) => {
    const values = parseFields(message.data);
    const tcp = values.get('tcp') || '-';
    const pitch = values.get('pitch') || '-';
    const grip = values.get('grip') || '-';
    const points = Number(values.get('points') || 0);
    const index = Number(values.get('index') || 0);
    const executing = values.get('executing') === '1';
    const hasPlan = values.get('has_plan') === '1';
    for (const one of [...goalButtons, ...presetRow.querySelectorAll('[data-pose]')]) one.disabled = executing;  // 실행 중에는 거부된다 (Qt 와 같다)
    touchBoxes = (values.get('touch') || '').split('|').map((box) => box.split(',').map(Number)).filter((box) => box.length === 10 && box.every(Number.isFinite));
    if (Number.isFinite(Number(pitch))) currentPitch = Number(pitch);
    setLevel(state, t((tr) => tr('srf-manipulation.moveit.tcp_pitch_grip_mm_points', tcp, pitch, grip, points) +
                    `${executing ? ` · ${tr('srf-manipulation.moveit.executing_2')}` : hasPlan ? ` · ${tr('srf-manipulation.moveit.plan_ready')}` : ''}`),
             executing ? 'warn' : hasPlan ? 'ok' : '');
    scrub.max = String(Math.max(0, points - 1));
    scrub.value = String(Math.min(index, Number(scrub.max)));
    scrub.disabled = executing || !hasPlan || points <= 1;
    if ((followCurrent || !targetInitialized) && tcp !== '-') {
      const parts = tcp.split(',').map(Number);
      if (parts.length >= 3 && parts.every(Number.isFinite)) {
        updating = true;
        xInput.value = String(parts[0]);
        yInput.value = String(parts[1]);
        zInput.value = String(parts[2]);
        if (Number.isFinite(Number(pitch))) pitchInput.value = String(pitch);
        if (Number.isFinite(Number(grip))) {
          gripInput.value = String(grip);
          gripSlider.value = gripInput.value;
          updateGripUi();
        }
        updating = false;
        targetInitialized = true;
      }
    }
  });
}
