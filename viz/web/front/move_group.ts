// What the MoveIt of the reference App has (the plugins of moveit/ and manipulator/ use it): names of poses, joint limits, the controller of the hand sliders.
//   No name is written in the page. It is asked when moveit_state comes, again every 3 s while there is no answer (no planner node yet), and anew when the reference changes
import { say, t } from 'srf-viz/i18n';
import { elementOf } from 'srf-viz/util';

const RETRY_MS = 3000;

export interface MoveGroup {
  poses: string[];
  lower?: number[];
  upper?: number[];
  readsWorld: boolean;
  trajectoryController?: string;
  /** empty: a robot that does not switch controllers (its mux chooses) */
  manualController?: string;
}
export type Reply = { success: boolean; message?: string };
export type Progress = { state?: string; progress?: number };
export type ArmHost = {
  subscribe(name: 'moveit_state', callback: (message: SrfViz.Messages[2]) => void): () => void;
  getParameters(node: string, names: string[]): Promise<{ values: Record<string, unknown> }>;
  /** app = the tag of the App that is asked, without it the reference */
  sendGoal(action: 'moveit/send_goal', goal: Record<string, unknown>, options: SrfViz.GoalOptions<Progress> & { app: string }): Promise<SrfViz.Goal>;
  cancelGoal(action: 'moveit/cancel', params: { goal_id: string }, options: { app: string }): Promise<{ ok: boolean; app?: string }>;
  callService(name: 'arm/set_torque', request: { on: boolean }, options: { app: string }): Promise<Reply>;
} & SrfViz.Host;
/** what the App gives the panels (ManipulatorWebOptions) */
export type Options = Record<string, string | undefined>;

export function onMoveGroup(host: ArmHost, callback: (robot: MoveGroup) => void) {
  let loaded: string | undefined;
  let retryAt = 0;
  host.subscribe('moveit_state', async () => {
    const origin = host.reference();
    if (origin === loaded || Date.now() < retryAt) return;
    retryAt = Date.now() + RETRY_MS;
    try {
      const [planner, executor] = await Promise.all([
        host.getParameters('moveit_planner', ['pose_names', 'lower_limits', 'upper_limits', 'read_esdf_world']),
        host.getParameters('moveit_executor', ['controller_manager.trajectory_controller', 'controller_manager.manual_controller']),
      ]);
      if (origin !== host.reference()) return;
      loaded = origin;
      callback({
        poses: (planner.values.pose_names || []) as string[],
        lower: planner.values.lower_limits as number[] | undefined,
        upper: planner.values.upper_limits as number[] | undefined,
        readsWorld: planner.values.read_esdf_world === true,
        trajectoryController: executor.values['controller_manager.trajectory_controller'] as string | undefined,
        manualController: executor.values['controller_manager.manual_controller'] as string | undefined,
      });
    } catch (error) {
      console.debug('move_group', (error as Error).message);
    }
  });
}

/** how far a goal is, in words of the robot */
export const progressText = ({ state, progress }: Progress) => `${state || '-'} ${Math.round((progress || 0) * 100)}%`;

/** waits until an accepted goal is over → why it failed ('' = it went well) */
export const goalError = ({ result }: SrfViz.Goal) => result.then(() => '', (error: Error) => error.message);

/** Torque of the whole arm of one App → why the robot refused ('' = done, or it could not be asked, which a toast says) */
export async function setTorque(host: ArmHost, on: boolean, app: string): Promise<string> {
  try {
    const { success, message } = await host.callService('arm/set_torque', { on }, { app });
    return success === false && message || '';
  } catch (error) {
    host.toast(`arm torque: ${(error as Error).message}`);
    return '';
  }
}

/** a button for each pose of the robot. titles: the names the App gave them, { 'pose.<name>': text } */
export const poseButtons = (document: Document, names: readonly string[], titles: Options) => names.map((name, index) => {
  const button = elementOf(document)('button', index === 0 ? 'primary' : '', t(titles['pose.' + name] || name.toUpperCase()));
  button.type = 'button';
  button.dataset.pose = name;
  return say(button, t('srf-manipulation.move_group.pose_moveit', name), 'title');
});
