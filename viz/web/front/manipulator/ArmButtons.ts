import { t } from 'srf-viz/i18n';
import { goalError, progressText } from '../move_group.ts';
import type { HandControl } from './HandControl.ts';
import { RESET_TARGETS } from './joints.ts';
import type { Manipulator } from './Manipulator.ts';
import type { ManipulatorHost } from './ManipulatorHost.ts';
import type { Robot } from './Robot.ts';
import type { Torque } from './Torque.ts';

const RESET_MS = 2000;  // the motors start again

/** What the buttons of the panel do: torque, stop, a pose, reset */
export class ArmButtons {
  /** why a pose or Stop arm did not work: stands before the joints until something is pressed */
  problem: SrfViz.Said = '';

  constructor(private readonly host: ManipulatorHost, private readonly robot: Robot, private readonly torque: Torque, private readonly control: HandControl, private readonly panel: Manipulator) {}

  async press(what: 'torque' | 'stop') {
    const { host, robot, torque, control, panel } = this;
    robot.follow();
    if (what === 'torque') {
      const on = !torque.on.some(Boolean);
      if (!on) control.stop();
      return void torque.all(on);
    }
    // Only the arm. The E-STOP, which stops the whole robot, is in the window that chooses the App
    const mine = robot.turn;
    control.stop();
    panel.tell(t('srf-manipulation.manipulator.stopping_the_arm'), 'warn');
    const { success, message } = await host.stopArm();
    if (mine !== robot.turn) return;
    const answer = t('srf-manipulation.manipulator.stop_arm_answer_2', t(message || (success ? '' : 'srf-manipulation.manipulator.it_did_not_reach_the')));
    this.problem = success ? '' : answer;  // the joints do not cover it
    panel.tell(answer, success ? 'warn' : 'bad');
  }

  async pose(name: string) {
    const { host, robot, control, panel } = this;
    robot.follow();
    const { app, turn: mine } = robot;
    control.halt();
    this.problem = '';
    const now = control.halts, torqueOn = this.torque.all(true);
    panel.tell(`${name} …`, 'warn');
    const why = await torqueOn;
    if (!why && now !== control.halts) return;  // stopped, or another robot, before it was sent
    let problem: SrfViz.Said = why && t('srf-manipulation.manipulator.torque_not_changed_2', t(why));
    if (!why) try {
      const response = await host.sendGoal('moveit/send_goal', { preset: name, plan_only: false, cartesian: false, grip: -1 }, { app, feedback: (now) => { if (mine === robot.turn) panel.tell(`${name} → MoveIt: ${progressText(now)}`); } });
      if (now !== control.halts && response.accepted) void host.cancelGoal('moveit/cancel', { goal_id: response.goal_id }, { app }).catch(() => {});  // stopped while it was on its way
      if (mine !== robot.turn) return;
      control.halt();
      if (response.accepted) panel.tell(`${name} → MoveIt`);
      const error = response.accepted ? await goalError(response) : response.error || t('srf-manipulation.common.goal_rejected');
      if (error) problem = t((tr) => `${name}: ${tr(error)}`);
    } catch (error) {
      problem = t('srf-manipulation.common.moveit_failed_2', (error as Error).message);
    }
    if (!problem || mine !== robot.turn) return;
    this.problem = problem;
    panel.tell(problem, 'bad');
  }

  torqueOf(index: number) {
    this.robot.follow();
    void this.torque.joint(index, !this.torque.on[index]);
  }

  /** clears the errors of the motors, then switches their torque on again: on the same robot, whichever is the reference by then */
  async reset(motor: string) {
    const { host, robot, torque, control, panel } = this;
    robot.follow();
    const { app } = robot, index = RESET_TARGETS.indexOf(motor), single = index >= 0;
    control.halt();
    void host.resetArm(motor);
    panel.tell(t((tr) => `${tr('srf-manipulation.manipulator.reset')} ${motor} …`), 'warn');
    await new Promise((resolve) => host.window.setTimeout(resolve, RESET_MS));
    void (single ? torque.joint(index, true, app) : torque.all(true, app));
  }
}
