import { t } from 'srf-viz/i18n';
import { setTorque } from '../move_group.ts';
import type { EStop } from './EStop.ts';
import type { Manipulator } from './Manipulator.ts';
import type { ManipulatorHost } from './ManipulatorHost.ts';
import type { Robot } from './Robot.ts';

/** The torque of the joints, as it was asked for */
export class Torque {
  readonly on = [true, true, true, true, true];

  /** each: this robot switches it for one joint. refused: it stays off, so nothing may go on moving */
  constructor(private readonly host: ManipulatorHost, private readonly robot: Robot, private readonly eStop: EStop, private readonly panel: Manipulator, private readonly each: boolean, private readonly refused: () => void) {}

  show() { this.panel.torques(this.on, this.eStop.level); }

  /** the robot said no: it is as it was, and nothing moves without torque */
  private refuse(why: string, on: boolean, app: string, joints: readonly number[]) {
    const { host, robot } = this, said = t('srf-manipulation.manipulator.torque_not_changed_2', t(why));
    host.toast(app === robot.app ? said : t((tr) => `${host.appLabel(app)}: ${tr(said)}`));
    if (app !== robot.app) return;
    for (const index of joints) this.on[index] = !on;
    if (on) this.refused();
    this.show();
  }

  /** → why the robot refused, '' = it did not */
  async all(on: boolean, app = this.robot.app) {
    if (app === this.robot.app) {
      this.on.fill(on);
      this.show();
    }
    const why = await setTorque(this.host, on, app);
    if (why) this.refuse(why, on, app, [0, 1, 2, 3, 4]);
    return why;
  }

  async joint(index: number, on: boolean, app = this.robot.app) {
    if (!this.each) return void this.all(on, app);
    if (app === this.robot.app) {
      this.on[index] = on;
      this.show();
    }
    try {
      const { success, message } = await this.host.callService('arm/set_torque_joints', { mask: this.on.map((_, k) => (k === index ? (on ? '1' : '0') : '')).join(',') }, { app });
      if (success === false && message) this.refuse(message, on, app, [index]);
    } catch (error) {
      if (app === this.robot.app) this.panel.tell(t('srf-manipulation.manipulator.torque_not_changed_2', (error as Error).message), 'bad');
    }
  }
}
