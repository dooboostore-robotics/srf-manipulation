import type { Projected, Scene3d } from 'srf-viz/scene3d';
import type { MoveItHost } from '../MoveItHost.ts';
import type { Target } from '../Target.ts';
import { all, projector } from './geometry.ts';

/** What MoveIt planned: the way of the tip, the arm at the point the slider shows, and what the hand may touch there */
export class PlanDrawing {
  private readonly context: CanvasRenderingContext2D;
  private readonly project: ReturnType<typeof projector>;

  constructor(private readonly host: MoveItHost, scene: Scene3d, private readonly target: Target) {
    this.context = scene.context;
    this.project = projector(scene);
  }

  draw() {
    const { host, context, project } = this;
    // 계획된 TCP 궤적 (Qt Viz와 동일한 moveit_path).
    const path = host.latest('moveit_path');
    if (path && path.poses.length > 1) {
      context.strokeStyle = 'rgba(95, 211, 160, 0.9)';
      context.lineWidth = 2;
      context.beginPath();
      let started = false;
      for (const stamped of path.poses) {
        const point = project(stamped.pose.position);
        if (!point) {
          started = false;
          continue;
        }
        if (started) context.lineTo(point.x, point.y);
        else { context.moveTo(point.x, point.y); started = true; }
      }
      context.stroke();
      const end = project(path.poses[path.poses.length - 1].pose.position);
      if (end) {
        context.fillStyle = '#5fd3a0';
        context.beginPath(); context.arc(end.x, end.y, 3.5, 0, Math.PI * 2); context.fill();
      }
    }

    // 미리보기/스크럽 자세의 링크 체인 (계획 시점의 moveit_arm).
    const previewArm = host.latest('moveit_arm');
    if (previewArm && previewArm.poses.length > 1) {
      const points = previewArm.poses.map((stamped) => project(stamped.pose.position))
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

    for (const box of this.target.touch) this.touchBox(box);
  }

  // 이 목표에서 손이 닿아도 되는 물체 (moveit_state 의 touch, base_link 기준): 반투명 상자
  private touchBox([x, y, z, qx, qy, qz, qw, ...size]: number[]) {
    const { project, context } = this;
    const corners: (Projected | null)[] = [];
    for (const sx of [-0.5, 0.5]) for (const sy of [-0.5, 0.5]) for (const sz of [-0.5, 0.5]) {
      const v = [sx * size[0], sy * size[1], sz * size[2]];
      const c = [qy * v[2] - qz * v[1], qz * v[0] - qx * v[2], qx * v[1] - qy * v[0]].map((value) => 2 * value);
      corners.push(project({
        x: x + v[0] + qw * c[0] + qy * c[2] - qz * c[1],
        y: y + v[1] + qw * c[1] + qz * c[0] - qx * c[2],
        z: z + v[2] + qw * c[2] + qx * c[1] - qy * c[0],
      }));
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
}
