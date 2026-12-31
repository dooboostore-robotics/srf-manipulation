import type { Projected, Scene3d } from 'srf-viz/scene3d';
import type { MoveItHost } from '../MoveItHost.ts';
import { projector } from './geometry.ts';

/** The robot as it stands now and as it is planned: its look, its collision shapes and its axes, each when its switch (host.settings) is on */
export class RobotDrawing {
  private readonly context: CanvasRenderingContext2D;
  private readonly project: ReturnType<typeof projector>;

  constructor(private readonly host: MoveItHost, private readonly scene: Scene3d) {
    this.context = scene.context;
    this.project = projector(scene);
  }

  draw() {
    const { host, context, project, scene } = this;
    if (host.settings.urdf_visual) {
      const visuals = host.urdfVisuals();
      scene.parts(visuals);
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
      if (posed) scene.parts(host.urdfVisuals(host.urdfPosedLinks(posed)), { color: [106, 169, 255], alpha: 0.35 });
    }

    if (host.settings.urdf_collision) {
      for (const primitive of host.urdfPrimitives()) scene.primitive(primitive);
      scene.parts(host.urdfMeshItems(null, false), { color: [255, 107, 107], alpha: 0.30 });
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
}
