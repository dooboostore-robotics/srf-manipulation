import { t } from 'srf-viz/i18n';
import type { MoveItHost } from '../MoveItHost.ts';
import type { Point } from './geometry.ts';

/** 3D 화면에도 (Qt 와 같다): 계획한 손끝 길 · 목표 · 계획 자세의 팔 */
export class PlanOverlay implements SrfViz.Overlay {
  readonly key = 'moveit';
  readonly topics = ['moveit_path', 'moveit_target_pose', 'moveit_arm'];
  readonly label = t('srf-manipulation.moveit.plan_and_target');
  readonly tool = 'MoveIt';
  readonly color = '#5fd3a0';
  readonly order = 85;

  constructor(private readonly host: MoveItHost) {}

  draw2d() {}

  draw3d(ctx: CanvasRenderingContext2D, { project3d }: SrfViz.View3d) {
    const { host } = this;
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
  }
}
