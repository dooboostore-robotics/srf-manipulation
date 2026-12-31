import { t } from 'srf-viz/i18n';
import type { MoveGroup } from '../move_group.ts';
import type { EStop } from './EStop.ts';
import { GRIPPER, NAMES, type Joint } from './joints.ts';
import type { Manipulator } from './Manipulator.ts';
import type { ManipulatorHost } from './ManipulatorHost.ts';
import type { Robot } from './Robot.ts';
import type { Torque } from './Torque.ts';

/** Where the sliders have the arm go, and what of it is sent */
export class HandControl {
  /** what onMoveGroup has read */
  group: MoveGroup | null = null;
  speed = 0.35;
  readonly measured = [0, 0, 0, 0];
  /** what was sent last, NaN = not known: such a joint is never sent */
  readonly output: number[] = Array(5).fill(NaN);
  private readonly target: number[] = Array(5).fill(NaN);
  private moving = false;
  private servoUntil = 0;  // servo: the target goes to arm_servo/joint_target until then (arm_servo follows it within its limits, and stands still 0.5 s after the last one)
  /** how often the motion was ended: what waits for an answer of the robot is not sent after it */
  halts = 0;
  /** and how often by "Stop arm", the E-STOP or torque off: then a goal of the MoveIt panel that waits is not sent either */
  stops = 0;

  constructor(private readonly host: ManipulatorHost, private readonly robot: Robot, private readonly eStop: EStop, private readonly torque: Torque, private readonly panel: Manipulator, private readonly commandTopic: string) {}

  /** Nothing goes on moving. The next motion starts from where joint_states says the arm is, not from the target of this one */
  halt() {
    ++this.halts;
    this.moving = false;
    this.servoUntil = 0;
    this.output.fill(NaN);
    this.target.fill(NaN);
  }

  stop() {
    ++this.stops;
    this.halt();
    this.panel.letGo();
  }

  /** the servo switch was pressed: the target of before is not followed any more */
  endServo() { this.servoUntil = 0; }

  slide(index: number, value: number) {
    this.robot.follow();
    if (this.eStop.level || Number.isNaN(this.output[index])) return;  // the slider goes back to where the arm is
    if (!this.torque.on[index]) void this.torque.joint(index, true);
    void this.startManual();
    this.target[index] = value;
    if (this.panel.servo && index < GRIPPER) this.servoUntil = Date.now() + 8000;
    else this.moving = true;
  }

  // A robot with a controller of its own for the sliders: they switch to it when they are taken (the executor of MoveIt switches back when it runs).
  // Without one (no name) it is sent as it is: joint_state_mux puts the hand above MoveIt
  private async startManual() {
    if (this.moving || !this.group?.manualController) return;
    const { app } = this.robot, tell = (why?: string) => { if (app === this.robot.app) this.panel.tell(t('srf-manipulation.manipulator.controller_not_switched_2', why), 'bad'); };
    try {
      const { ok, message } = await this.host.callService('controller/switch', { start: [this.group.manualController], stop: [this.group.trajectoryController], strictness: 1 }, { app });
      if (!ok) tell(message);
    } catch (error) {
      tell((error as Error).message);
    }
  }

  /** where the arm is now. false: the sliders lead it */
  hear(joints: readonly (Joint | null)[]) {
    joints.forEach((joint, index) => { if (joint && index < GRIPPER) this.measured[index] = joint.value; });
    if (this.moving) return false;
    joints.forEach((joint, index) => { if (joint) this.output[index] = joint.value; });
    if (Date.now() < this.servoUntil) return false;
    joints.forEach((joint, index) => { if (joint) this.target[index] = joint.value; });
    return true;
  }

  /** what is known: a joint that is not in joint_states is left out, never sent as 0 */
  private send(topic: string, values: readonly number[]) {
    const known = [...values.keys()].filter((index) => Number.isFinite(values[index]));
    this.host.publishJointState(topic, known.map((index) => NAMES[index]), known.map((index) => values[index]));
  }

  /** every 50 ms: the next step */
  tick() {
    this.robot.follow();
    const { target, output, measured } = this;
    if (Date.now() < this.servoUntil) {
      // there: no more of it, arm_servo stands still and leaves the arm to MoveIt
      if (measured.every((value, index) => !(Math.abs(value - target[index]) >= 0.01))) this.servoUntil = 0;
      else this.send('arm_servo/joint_target', target.slice(0, GRIPPER));
    }
    if (!this.moving) return;
    let moved = false;
    for (let index = 0; index < 5; ++index) {
      const delta = target[index] - output[index];
      const step = (index === GRIPPER ? 0.04 : this.speed) * 0.05;
      if (Math.abs(delta) > step) {
        output[index] += Math.sign(delta) * step;
        moved = true;
      } else if (Math.abs(delta) > 1e-6) {
        output[index] = target[index];
        moved = true;
      }
    }
    if (!moved) {
      this.moving = false;
      return;
    }
    this.send(this.commandTopic, output);
  }
}
