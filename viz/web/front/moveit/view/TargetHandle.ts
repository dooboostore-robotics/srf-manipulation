import { tr } from 'srf-viz/i18n';
import { place, type Matrix } from 'srf-viz/pose';
import type { Scene3d } from 'srf-viz/scene3d';
import { TipHandle, type Part } from 'srf-viz/tip_handle';
import type { Field, MoveIt } from '../MoveIt.ts';
import type { MoveItHost } from '../MoveItHost.ts';
import type { Target } from '../Target.ts';
import { armYaw, poseOf, projector, quatToMatrix, type Orientation, type Point } from './geometry.ts';

const GRIP_MM = 27;  // as the slider of the panel
const FAR = 2;  // m: how far a target of an arm of another size may be dragged
const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value)), degrees = (angle: number) => (angle * 180 / Math.PI).toFixed(2);

/** the target the App has, '' = none */
const keyOf = (target: SrfViz.Messages[12] | undefined) => {
  if (!target || !target.pose || !target.pose.position || !target.pose.orientation) return '';
  const p = target.pose.position;
  const q = target.pose.orientation;
  return [p.x, p.y, p.z, q.x, q.y, q.z, q.w].map((value) => Number(value).toFixed(5)).join(',');
};

/** The target as a handle at the tip of the arm. It is dragged with the values of the panel; they are sent when it is let go */
export class TargetHandle {
  private readonly handle: TipHandle;
  private readonly project: ReturnType<typeof projector>;
  /** where the handle is, null = not drawn */
  private shown: Matrix | null = null;
  private drag: { pointer: number; part: Part | null; shift: boolean; x: number; y: number } | null = null;
  private over: Part | null = null;
  /** the target as it was when the drag began */
  private before: { values: Partial<Record<Field, string>>; target: Pick<Target, 'follow' | 'hold' | 'holdKey' | 'at'> } | null = null;

  /** preview: the target was moved by hand */
  constructor(private readonly host: MoveItHost, private readonly scene: Scene3d, private readonly panel: MoveIt, private readonly target: Target, private readonly preview: () => void) {
    const { canvas } = scene, { window } = host, { document } = window;
    this.handle = new TipHandle(scene, { size: 0.11, turns: [1], ahead: 0, across: 1 });
    this.project = projector(scene);
    canvas.addEventListener('pointerdown', (event) => this.down(event));
    canvas.addEventListener('pointermove', (event) => this.move(event));
    canvas.addEventListener('pointerup', (event) => this.up(event));
    canvas.addEventListener('pointercancel', (event) => { if (this.drag?.pointer === event.pointerId) this.giveUp(); });
    // no pointercancel comes when the window is left: the hand opens later, and nothing is to be planned then
    window.addEventListener('blur', () => this.giveUp());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.giveUp(); });
  }

  /** given up: the target is again the one before the drag, also in the panel: Execute sends what is there */
  giveUp() {
    if (this.before) {
      for (const [field, value] of Object.entries(this.before.values)) this.panel.set(field as Field, value);
      Object.assign(this.target, this.before.target);
    }
    this.before = null;
    this.drag = this.over = this.shown = null;
    this.target.dragging = false;
  }

  draw() {
    const { host, panel, target, project, scene: { context } } = this;
    const server = host.latest('moveit_target_pose');
    this.shown = null;
    // 드래그 중에는 네트워크 왕복을 기다리지 않고 입력값으로 즉시 그린다.
    // 드래그가 끝난 뒤에도 서버가 새 target을 발행할 때까지 로컬 값을 유지한다.
    // (preview가 늦거나 IK 실패일 때 옛 위치로 순간적으로 튀는 것을 막는다.)
    if (target.hold && keyOf(server) !== target.holdKey) {
      target.hold = false;
    }
    // 현재 TCP는 하드코딩 체인이 아니라 URDF end_effector_link의 FK를 쓴다.
    // moveit_arm/preview와 같은 링크 기준이라 카메라 회전 중에도 마커가 붙어 있다.
    const linkFrames = host.urdfLinkFrames();
    const tip = linkFrames.find((frame) => frame.name === 'end_effector_link')?.point;
    const currentTcp = tip ? { x: tip[0], y: tip[1], z: tip[2] } : target.tcp;
    if (currentTcp) {
      const tcp = project(currentTcp);
      if (tcp) {
        context.fillStyle = '#ffb36b';
        context.beginPath(); context.arc(tcp.x, tcp.y, 6, 0, Math.PI * 2); context.fill();
      }
    }
    let pose: Point | null = server ? server.pose.position : null;
    let orientation: Orientation | null = server ? server.pose.orientation : null;
    if (target.follow && currentTcp) {
      // 뷰에 처음 들어왔을 때는 서버에 남아 있는 옛 moveit_target_pose가 아니라
      // 지금 팔끝(TCP)에 목표 원반을 둔다.
      pose = currentTcp;
    } else if (!pose && currentTcp) {
      pose = currentTcp;
      orientation = { x: 0, y: 0, z: 0, w: 1 };
    }
    const editing = target.dragging || target.hold || performance.now() - target.at < 250, local = target.follow || editing;
    if (editing && !target.follow) {
      pose = { x: Number(panel.values.x), y: Number(panel.values.y), z: Number(panel.values.z) };
    }
    if (pose && Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.z)) {
      // 끄는 중에는 서버의 답을 기다리지 않고 입력값으로 그린다
      const r = target.follow ? this.rotation(pose.x, pose.y, target.turned) : local ? this.rotation(pose.x, pose.y, this.turned) : quatToMatrix(orientation);
      this.shown = poseOf(pose, r);
      this.handle.hand.turns = panel.free ? [0, 1, 2] : [1];  // an arm of 4 joints only chooses its pitch
      this.handle.draw(this.shown, this.grip, this.drag?.part ?? this.over, tr('srf-manipulation.moveit.tcp_target'));
    }
  }

  private down(event: PointerEvent) {
    const { scene, scene: { canvas }, panel, target } = this;
    if (this.drag) return;
    const [x, y] = scene.inside(event), part = event.button === 0 && this.shown ? this.handle.pick(this.shown, this.grip, x, y, event.pointerType === 'touch') : null;
    if (part) {
      const { x, y, z, roll, pitch, yaw, grip } = panel.values, { follow, hold, holdKey, at } = target;
      this.before = { values: { x, y, z, roll, pitch, yaw, grip }, target: { follow, hold, holdKey, at } };
      // what is seen is what is dragged, also when another page gave the target
      if (!target.follow && !target.hold) {
        this.moveTo(this.shown!);
        if (!Number(panel.values.tolerance)) this.turnTo(this.shown!);  // else the App shows the pitch it chose, not the one that was asked for
      }
      target.follow = false;
    }
    this.drag = { pointer: event.pointerId, part, shift: event.button === 2 || event.shiftKey, x, y };
    target.dragging = !!part;
    canvas.setPointerCapture(event.pointerId);
    event.preventDefault();
  }

  private move(event: PointerEvent) {
    const { scene, scene: { canvas }, panel, target } = this;
    const [x, y] = scene.inside(event);
    if (!this.drag) {
      this.over = this.shown && this.handle.pick(this.shown, this.grip, x, y, false);
      canvas.style.cursor = this.over ? 'grab' : 'default';
      return;
    }
    if (this.drag.pointer !== event.pointerId) return;  // a second finger
    const { part } = this.drag;
    if (!part) scene.look(x - this.drag.x, y - this.drag.y, this.drag.shift);
    else if (this.shown) {
      if (part.kind === 'finger') panel.set('grip', (this.handle.open(this.shown, this.grip, part.side, x - this.drag.x, y - this.drag.y) * 1000).toFixed(1));
      else {
        const pose = this.handle.drag(this.shown, part, this.drag, x, y);
        if (part.kind === 'around') this.turnTo(pose);
        else this.moveTo(pose);
        const at = { x: Number(panel.values.x), y: Number(panel.values.y), z: Number(panel.values.z) };
        this.shown = poseOf(at, this.rotation(at.x, at.y, this.turned));  // the next move may come before it is drawn
      }
      target.at = performance.now();
    }
    [this.drag.x, this.drag.y] = [x, y];
  }

  private up(event: PointerEvent) {
    const { host, target } = this;
    if (this.drag?.pointer !== event.pointerId) return;
    this.before = null;
    target.dragging = false;  // 끄는 동안은 preview 가 보내지 않는다: 먼저 내린다
    if (this.drag.part) {
      target.at = performance.now();
      target.hold = true;
      target.holdKey = keyOf(host.latest('moveit_target_pose'));
      this.preview();
    }
    this.drag = null;
  }

  private get turned() { return [this.panel.values.roll, this.panel.values.pitch, this.panel.values.yaw].map((value) => Number(value) || 0); }

  private get grip() {
    const open = Math.max(0, Number(this.panel.values.grip) || 0);
    return { open: open / 1000, least: 0, most: GRIP_MM / 1000, label: tr('srf-manipulation.moveit.grip_mm', open.toFixed(1)) };
  }

  private moveTo(pose: Matrix) {
    const { panel } = this;
    const [x, y, z] = place(pose), { free } = panel;
    panel.set('x', clamp(x, free ? -FAR : -0.40, free ? FAR : 0.55).toFixed(4));
    panel.set('y', clamp(y, free ? -FAR : -0.45, free ? FAR : 0.45).toFixed(4));
    panel.set('z', clamp(z, free ? -FAR : 0.02, free ? FAR : 0.7).toFixed(4));
  }

  private turnTo(r: Matrix) {
    const { panel } = this;
    if (!panel.free) {  // it has no roll and its yaw is where it points: only the pitch counts, also past straight down
      const yaw = armYaw(this.host, Number(panel.values.x), Number(panel.values.y));
      return panel.set('pitch', degrees(clamp(Math.atan2(-r[2][0], r[0][0] * Math.cos(yaw) + r[1][0] * Math.sin(yaw)), -Math.PI / 2, Math.PI / 2)));
    }
    const level = Math.hypot(r[0][0], r[1][0]), straight = level < 1e-4;  // straight up or down roll and yaw are the same turn
    panel.set('pitch', degrees(Math.atan2(-r[2][0], level)));
    panel.set('roll', degrees(straight ? Math.atan2(-r[1][2], r[1][1]) : Math.atan2(r[2][1], r[2][2])));
    panel.set('yaw', degrees(straight ? 0 : Math.atan2(r[1][0], r[0][0])));
  }

  // 로컬 입력값(위치/pitch)으로 목표 자세 행렬을 만든다.
  // 드래그 중에는 서버 응답을 기다리지 않고 이 값으로 원반을 즉시 회전시킨다.
  private rotation(x: number, y: number, [rollDegrees, pitchDegrees, yawDegrees]: readonly number[]) {
    const { panel } = this;
    const pitch = pitchDegrees * Math.PI / 180.0;
    const yaw = panel.free ? yawDegrees * Math.PI / 180.0 : armYaw(this.host, x, y);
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
}
