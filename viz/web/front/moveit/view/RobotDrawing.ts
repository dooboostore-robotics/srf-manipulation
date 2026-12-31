import { drawParts, type Part as Shape } from 'srf-viz/mesh3d';
import type { Matrix } from 'srf-viz/pose';
import type { Projected, Scene3d } from 'srf-viz/scene3d';
import type { MoveItHost } from '../MoveItHost.ts';
import { all, projector } from './geometry.ts';

type Primitive = ReturnType<SrfViz.Host['urdfPrimitives']>[number];

function applyMatrix(matrix: Matrix, point: readonly number[]) {
  return [
    matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2] + matrix[0][3],
    matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2] + matrix[1][3],
    matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2] + matrix[2][3],
  ];
}

/** The robot as it stands now and as it is planned: its look, its collision shapes and its axes, each when its switch (host.settings) is on */
export class RobotDrawing {
  private readonly context: CanvasRenderingContext2D;
  private readonly project: ReturnType<typeof projector>;

  constructor(private readonly host: MoveItHost, private readonly scene: Scene3d) {
    this.context = scene.context;
    this.project = projector(scene);
  }

  draw() {
    const { host, context, project } = this;
    if (host.settings.urdf_visual) {
      const visuals = host.urdfVisuals();
      this.meshes(visuals);
      const arm = host.armPoints();
      const points = visuals.some((item) => host.isArmLink(item.name)) ? []  // URDF 가 아직 없으면 팔은 선으로
        : arm.map((point) => project(point)).filter((point) => point !== null);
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
      const posed = host.latest('moveit_arm');
      if (posed) this.meshes(host.urdfVisuals(host.urdfPosedLinks(posed)), { color: [106, 169, 255], alpha: 0.35 });
    }

    if (host.settings.urdf_collision) {
      for (const primitive of host.urdfPrimitives()) {
        this.primitive(primitive);
      }
      this.meshes(host.urdfMeshItems(null, false), { color: [255, 107, 107], alpha: 0.30 });
    }

    if (host.settings.axes) {
      const origin = project({ x: 0, y: 0, z: 0 });
      const axes: [Projected | null, string][] = [
        [project({ x: 0.08, y: 0, z: 0 }), '#ff6b6b'],
        [project({ x: 0, y: 0.08, z: 0 }), '#54d18c'],
        [project({ x: 0, y: 0, z: 0.08 }), '#6aa9ff'],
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
        const origin = project(joint.point);
        if (!origin) continue;
        const length = 0.045;
        const a = project({ x: joint.point.x + joint.axis.x * length,
                            y: joint.point.y + joint.axis.y * length,
                            z: joint.point.z + joint.axis.z * length });
        const b = project({ x: joint.point.x - joint.axis.x * length,
                            y: joint.point.y - joint.axis.y * length,
                            z: joint.point.z - joint.axis.z * length });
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
  }

  private box(box: { corners: number[][] }) {
    const { project, context } = this;
    const edges = [[0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6], [3, 7],
                   [4, 5], [4, 6], [5, 7], [6, 7]];
    const points = box.corners.map((corner) => project(
        { x: corner[0], y: corner[1], z: corner[2] }));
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

  private primitive(primitive: Primitive) {
    const { project, context } = this;
    if (primitive.type === 'box') {
      this.box(primitive);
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
      const projectedTop = top.map((point) => project({ x: point[0], y: point[1], z: point[2] }));
      const projectedBottom = bottom.map((point) => project({ x: point[0], y: point[1], z: point[2] }));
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
      const center = project({ x: primitive.center[0], y: primitive.center[1], z: primitive.center[2] });
      const edge = project({
        x: primitive.center[0] + primitive.radius,
        y: primitive.center[1],
        z: primitive.center[2],
      });
      if (!center || !edge) return;
      context.strokeStyle = '#b8c2d2';
      context.beginPath();
      context.arc(center.x, center.y, Math.max(1, Math.hypot(edge.x - center.x, edge.y - center.y)), 0, Math.PI * 2);
      context.stroke();
    }
  }

  // URDF STL mesh: 3D 뷰와 같은 정점/삼각형을 이 뷰의 카메라로 투영해 깊이 정렬 후 채운다.
  private meshes(items: Shape[], options: { color?: number[]; alpha?: number } = {}) {
    const { project, context, scene: { camera, canvas } } = this;
    if (drawParts(context, items, { camera, width: canvas.clientWidth, height: canvas.clientHeight }, options)) return;
    // WebGL 이 없다: 성긴 메시를 canvas 로
    const alpha = options.alpha ?? 1.0;  // 3D 뷰는 불투명
    const light = [0.35, -0.45, 0.82];
    const faces: { depth: number; shade: number; color: readonly number[]; points: Projected[] }[] = [];
    for (const item of items) for (const triangle of item.triangles) {
      const base = triangle.map((vertex) => applyMatrix(item.transform, vertex));
      const projected = base.map((point) => project({ x: point[0], y: point[1], z: point[2] }));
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
}
