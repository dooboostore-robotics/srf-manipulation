import { t, tr } from 'srf-viz/i18n';
import type { ManipulatorApi } from '../manipulator/ManipulatorHost.ts';
import { goalError, progressText, setTorque } from '../move_group.ts';
import type { MoveIt } from './MoveIt.ts';
import type { MoveItHost } from './MoveItHost.ts';
import type { Target } from './Target.ts';
import { armYaw } from './view/geometry.ts';

/** What MoveIt is asked: plan, execute, cancel, a pose by its name, a look around, a point of the planned path */
export class Goals {
  /** the values of the panel are of this arm: its moveit_state has come */
  ready = false;
  /** where the target is measured: the base of the arm */
  frame = '';
  private goal = { id: '', app: '' };  // the last one that was taken and is not over, for Cancel
  private cancels = 0;
  private previewTimer = 0;
  private scrubTimer = 0;

  constructor(private readonly host: MoveItHost, private readonly panel: MoveIt, private readonly target: Target) {}

  /** a goal that was not sent before this changed is dropped: Cancel here, or what stops the arm in the manipulator panel */
  private get ended() { return this.cancels + ((this.host.plugin('manipulator')?.api as ManipulatorApi | undefined)?.stops ?? 0); }

  async send(planOnly: boolean, preset = '') {
    const { host, panel, target } = this;
    const app = host.reference(), here = () => app === host.reference(), before = this.ended, { values } = panel;
    if (!preset && !this.ready) return panel.tell(t('srf-manipulation.moveit.now_waiting_for_the_tcp'), 'warn');  // the values are not of this arm yet
    // when no value was touched, the handler of moveit_state has put the tip of the arm in them
    target.follow = false;
    const params = {
      x: Number(values.x),
      y: Number(values.y),
      z: Number(values.z),
      pitch: Number(values.pitch),
      ...(panel.free ? { roll: Number(values.roll), yaw: Number(values.yaw) } : { yaw: armYaw(host, Number(values.x), Number(values.y)) * 180 / Math.PI }),
      ...(this.frame && { frame: this.frame }),
      pitch_tolerance: Number(values.tolerance),
      grip: Number(values.grip),
      speed: Number(values.speed) || 1.0,
      controller: panel.controller,
      cartesian: panel.cartesian,
      plan_only: planOnly,
      ...(preset && { preset }),
    };
    panel.tell(planOnly ? t('srf-manipulation.moveit.planning') : t('srf-manipulation.moveit.executing'), 'warn');  // the answer can take 10 s: the press is seen
    try {
      const refused = preset && await setTorque(host, true, app);
      if (refused) {
        const why = t('srf-manipulation.manipulator.torque_not_changed_2', t(refused));
        host.toast(here() ? why : t((tr) => `${host.appLabel(app)}: ${tr(why)}`));
        if (here()) panel.tell(why, 'bad');
        return;
      }
      if (!here() || before !== this.ended) return;  // another robot, or stopped, before it was sent
      const response = await host.sendGoal('moveit/send_goal', params, { app, feedback: (now) => { if (here()) panel.tell(`MoveIt: ${progressText(now)}`, 'warn'); } });
      if (response.accepted) {
        const goal = this.goal = { id: response.goal_id, app };
        void goalError(response).then(() => { if (this.goal === goal) this.goal = { id: '', app: '' }; });  // then Cancel is for the last goal of any panel
        if (before !== this.ended) void host.cancelGoal('moveit/cancel', { goal_id: goal.id }, { app }).catch(() => {});  // cancelled while it was on its way
      }
      if (!here()) return;
      if (!response.accepted) return panel.tell(t((tr) => `MoveIt: ${response.error || tr('srf-manipulation.common.goal_rejected')}`), 'warn');
      const error = await goalError(response);
      if (error && here() && !panel.tells(error.replace(/ \(error_code \d+\)$/, ''))) panel.tell(t('srf-manipulation.common.moveit_failed_2', error), 'bad');  // moveit_status may have said it already
    } catch (error) {
      if (here()) panel.tell(t('srf-manipulation.common.moveit_failed_2', (error as Error).message), 'bad');
    }
  }

  /** plans to the target a moment later, not while it is dragged */
  preview() {
    if (this.target.dragging) return;
    const { window } = this.host;
    window.clearTimeout(this.previewTimer);
    this.previewTimer = window.setTimeout(() => { if (!this.target.dragging) void this.send(true); }, 180);  // it may have been taken again: it is planned when that is let go
  }

  /** another App: what was about to go to the one before is not for it */
  forget() {
    const { window } = this.host;
    window.clearTimeout(this.previewTimer);
    window.clearTimeout(this.scrubTimer);
    this.ready = false;
  }

  async cancel() {
    const { host, panel, goal } = this;
    ++this.cancels;
    try {
      const response = await host.cancelGoal('moveit/cancel', { goal_id: goal.id }, { app: goal.id ? goal.app : host.reference() });
      panel.tell(response.ok ? t('srf-manipulation.moveit.cancelling') : response.app ? t('srf-manipulation.moveit.the_goal_is_at_another', host.appLabel(response.app)) : t('srf-manipulation.moveit.there_is_no_goal_to'), response.ok ? 'warn' : 'bad');
    } catch (error) {
      panel.tell(t('srf-manipulation.moveit.not_cancelled', (error as Error).message), 'bad');
    }
  }

  // A planner that reads the 3D map (read_esdf_world) takes what it has not seen for blocked: the arm looks around first. It passes places it has not seen, so only a person starts it
  async look(on: boolean) {
    const { host, panel } = this;
    if (on && !host.window.confirm(tr('srf-manipulation.moveit.the_arm_will_move_is'))) return;
    const app = host.reference(), tell = (text: (say: typeof tr) => string, level: string) => { if (app === host.reference()) panel.tell(t((tr) => `${tr('srf-manipulation.moveit.look_around_the_arm')}: ${text(tr)}`), level); };
    try {
      const response = await host.callService('moveit/look_around', { on });
      tell((tr) => response.message || (on ? tr('srf-manipulation.moveit.started') : tr('srf-manipulation.moveit.stopped')), response.success ? 'warn' : 'bad');
    } catch (error) {
      tell(() => (error as Error).message, 'bad');
    }
  }

  /** shows a point of the planned path, a moment later */
  scrub(index: number) {
    const { host, panel } = this;
    host.window.clearTimeout(this.scrubTimer);
    this.scrubTimer = host.window.setTimeout(() => {
      host.callService('moveit/scrub', { index }).catch((error: Error) => panel.tell(t('srf-manipulation.moveit.the_preview_did_not_move_3', error.message), 'bad'));
    }, 60);
  }
}
