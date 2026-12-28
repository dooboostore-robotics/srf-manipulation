// What the MoveIt of the reference App has (moveit_panel.ts and manipulator_panel.ts use it): names of poses, joint limits, the controller of the hand sliders.
//   No name is written in the page. It is asked when moveit_state comes, again every 3 s while there is no answer (no planner node yet), and anew when the reference changes
import { say, t } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';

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
/** "Stop arm", the E-STOP and torque off of the manipulator panel: a goal of either panel that has not been sent yet is dropped */
export const stops = { count: 0 };
export type Reply = { success: boolean; message?: string };
export type ArmHost = {
  onTopic(name: 'moveit_state', callback: (message: SrfViz.Messages[2]) => void): () => void;
  getParameters(node: string, names: string[]): Promise<{ values: Record<string, unknown> }>;
  /** app = the tag of the App that is asked, without it the reference */
  rpc(method: 'moveit/get_result', params: { goal_id: string }): Promise<{ done: boolean; error: string }>;
  rpc(method: 'moveit/send_goal', params: Record<string, unknown>, timeoutMs: undefined, app: string): Promise<{ accepted: boolean; goal_id: string; error?: string }>;
  rpc(method: 'moveit/cancel', params: { goal_id: string }, timeoutMs: undefined, app: string): Promise<{ ok: boolean }>;
  rpc(method: 'arm/set_torque', params: { on: boolean }, timeoutMs: undefined, app: string): Promise<Reply>;
} & SrfViz.Host;
/** what the App gives the panels (ManipulatorWebOptions) */
export type Options = Record<string, string | undefined>;

export function onMoveGroup(host: ArmHost, callback: (robot: MoveGroup) => void) {
  let loaded: string | undefined;
  let retryAt = 0;
  host.onTopic('moveit_state', async () => {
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

/** waits until an accepted goal is over → why it failed ('' = it went well) */
export async function goalError(host: ArmHost, goalId: string) {
  for (;;) {
    await new Promise((resolve) => setTimeout(resolve, 300));
    const { done, error } = await host.rpc('moveit/get_result', { goal_id: goalId });
    if (done) return error;
  }
}

/** Torque of the whole arm of one App → why the robot refused ('' = done, or it could not be asked, which a toast says) */
export async function setTorque(host: ArmHost, on: boolean, app: string): Promise<string> {
  try {
    const { success, message } = await host.rpc('arm/set_torque', { on }, undefined, app);
    return success === false && message || '';
  } catch (error) {
    host.toast(`arm torque: ${(error as Error).message}`);
    return '';
  }
}

/** a button for each pose of the robot. titles: the names the App gave them, { 'pose.<name>': text } */
export const poseButtons = (names: readonly string[], titles: Options) => names.map((name, index) => {
  const button = element('button', index === 0 ? 'primary' : '', t(titles['pose.' + name] || name.toUpperCase()));
  button.type = 'button';
  button.dataset.pose = name;
  return say(button, t('srf-manipulation.move_group.pose_moveit', name), 'title');
});
