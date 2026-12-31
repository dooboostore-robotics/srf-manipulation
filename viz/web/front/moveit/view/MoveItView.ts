import { tr } from 'srf-viz/i18n';
import { Scene3d } from 'srf-viz/scene3d';
import type { MoveIt } from '../MoveIt.ts';
import type { MoveItHost } from '../MoveItHost.ts';
import type { Target } from '../Target.ts';
import { PlanDrawing } from './PlanDrawing.ts';
import { RobotDrawing } from './RobotDrawing.ts';
import { TargetHandle } from './TargetHandle.ts';
import { Workspace } from './Workspace.ts';

/** The MoveIt tab: the arm, the target and the plan on a canvas, and the drag of the target. It draws from start() to stop() */
export class MoveItView {
  private readonly scene = new Scene3d({ yaw: -0.6, pitch: 0.45, distance: 1.05, tx: 0.15, ty: 0.0, tz: 0.18 });
  private readonly plan: PlanDrawing;
  private readonly workspace: Workspace;
  private readonly robot: RobotDrawing;
  private readonly handle: TargetHandle;
  private frame = 0;

  /** preview: the target was moved by hand */
  constructor(private readonly host: MoveItHost, panel: MoveIt, target: Target, preview: () => void) {
    const { scene } = this;
    this.plan = new PlanDrawing(host, scene, target);
    this.workspace = new Workspace(host, scene, panel);
    this.robot = new RobotDrawing(host, scene);
    this.handle = new TargetHandle(host, scene, panel, target, preview);
  }

  get canvas() { return this.scene.canvas; }

  start() {
    this.frame = this.host.window.requestAnimationFrame(() => this.start());
    try {
      this.draw();
    } catch (error) {
      console.error('moveit draw', error);
    }
  }

  /** a handle that is still held is let go: nothing is sent when the hand opens on another tab */
  stop() {
    this.host.window.cancelAnimationFrame(this.frame);
    this.giveUp();
  }

  giveUp() { this.handle.giveUp(); }

  private draw() {
    const { host, scene, scene: { canvas, context, camera } } = this, width = canvas.clientWidth, height = canvas.clientHeight;
    if (!scene.begin(0.1)) return;
    context.fillStyle = '#5f7188';
    context.font = '12px system-ui';
    context.fillText(tr('srf-manipulation.moveit.how_to_drag'), 12, height - 12);
    // 플래너가 피하는 것: 3D 지도 · 카메라 점 (3D 화면에서 켜 둔 것만)
    host.draw.layers3d(context, ['map_surface', 'map_surface_loaded', 'camera_points'], { camera, width, height }, 'base_link');
    this.plan.draw();
    this.workspace.draw();
    this.robot.draw();
    this.handle.draw();
  }
}
