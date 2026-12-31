import type { Scene3d } from 'srf-viz/scene3d';
import type { MoveIt } from '../MoveIt.ts';
import type { MoveItHost } from '../MoveItHost.ts';
import { all, armYaw, projector } from './geometry.ts';

/** 현재 target pitch에서 4DOF wrist가 실제로 닿는 공간. FK 샘플 → 2cm 셀 영역 */
export class Workspace {
  private points: number[][] = [];
  private key = '';
  /** with joint1 at 0 */
  private base: number[][] = [];
  private baseKey = '';
  private readonly project: ReturnType<typeof projector>;

  constructor(private readonly host: MoveItHost, private readonly scene: Scene3d, private readonly panel: MoveIt) { this.project = projector(scene); }

  draw() {
    if (!this.panel.workspace || this.panel.free) return void (this.key = '');
    this.update();
    const { project, scene: { context } } = this;
    const cell = 0.02;
    const cells = new Map<string, number[]>();
    for (const point of this.points) {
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
      ].map((corner) => project({ x: corner[0], y: corner[1], z: corner[2] }));
      if (!all(corners)) continue;
      context.beginPath();
      for (const [a, b] of edges) {
        context.moveTo(corners[a].x, corners[a].y);
        context.lineTo(corners[b].x, corners[b].y);
      }
      context.stroke();
    }
  }

  private update() {
    const pitchDeg = Number(this.panel.values.pitch) || 0;
    const x = Number(this.panel.values.x) || 0;
    const y = Number(this.panel.values.y) || 0;
    const q1 = armYaw(this.host, x, y);
    const key = `${pitchDeg.toFixed(1)}|${q1.toFixed(2)}`;
    if (key === this.key) return;
    this.key = key;
    // 공간은 joint1 축으로 돌리기만 하면 같다 — pitch 마다 joint1=0 에서 한 번 (URDF FK 19³ 번) 구하고, 드래그 중에는 돌리기만 한다 (매번 구하면 버벅였다)
    const pitchKey = pitchDeg.toFixed(1);
    if (pitchKey !== this.baseKey) {
      this.baseKey = pitchKey;
      this.base = this.host.urdfWorkspace(pitchDeg * Math.PI / 180, 0, 18);
    }
    const yaw = Math.max(-2.8274, Math.min(2.8274, q1));  // joint1 한계 (±162°)
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const armOrigin = this.host.urdfArmOrigin();
    this.points = this.base.map(([px, py, pz]) => {
      const dx = px - armOrigin.x, dy = py - armOrigin.y;
      return [armOrigin.x + c * dx - s * dy, armOrigin.y + s * dx + c * dy, pz];
    });
  }
}
