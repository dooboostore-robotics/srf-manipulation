import { t, tr } from 'srf-viz/i18n';
import { parseFields } from 'srf-viz/util';
import { goalError, onMoveGroup, setTorque, stops, type Options } from './move_group.ts';
import defineMoveIt, { type MoveIt } from './MoveIt.ts';
import { moveitView, type Edit, type ViewHost } from './moveit_view.ts';

type Plugins = { available?: { type: string; description?: string }[]; current?: string };
type MoveItHost = {
  onTopic(name: 'moveit_status' | 'moveit_state' | 'moveit/controller_list', callback: (message: SrfViz.Messages[2]) => void): () => void;
  onEvent(name: 'moveit/feedback', callback: (params: { state?: string; progress?: number }) => void): () => void;
  latest(name: 'moveit_state'): SrfViz.Messages[2] | undefined;
  rpc(method: 'moveit/list_plugins'): Promise<Plugins>;
  rpc(method: 'moveit/set_plugin', params: { plugin: string }): Promise<{ ok: boolean; error?: string }>;
  rpc(method: 'moveit/look_around', params: { on: boolean }): Promise<{ success: boolean; message?: string }>;
  rpc(method: 'moveit/scrub', params: { index: number }): Promise<{ ok: boolean }>;
  /** tells that only the reference gets it, when there are more targets */
  noteReferenceOnly(what: SrfViz.Said): void;
} & ViewHost;

// Choosing the planner (as the path planner of nav): the App says which there are and which is used (moveit_planner/list_plugins), and changes it at once (moveit_planner/set_plugin).
// Every goal that names no planner uses it. The plugins differ between Apps, so only the reference is asked
function plannerChoice(host: MoveItHost, panel: MoveIt, changed: () => void) {
  let turn = 0;  // a late answer to an older question is dropped
  const read = async () => {
    const mine = ++turn;
    let answer: Plugins = {}, problem = '';
    try { answer = await host.rpc('moveit/list_plugins'); } catch (error) { problem = (error as Error).message; }
    if (mine !== turn) return;
    const { available = [], current = '' } = answer;
    panel.planners(available.map((item) => item.type), current, problem ? t('srf-manipulation.moveit.cannot_read', problem) : t(available.find((item) => item.type === current)?.description ?? ''));
  };
  panel.choosePlanner = async (plugin) => {
    ++turn;
    panel.plannersOff();
    host.noteReferenceOnly(t('srf-manipulation.moveit.planner'));
    try {
      const answer = await host.rpc('moveit/set_plugin', { plugin });
      if (!answer.ok) throw new Error(answer.error);
      changed();
    } catch (error) {
      host.toast(t('srf-manipulation.moveit.not_switched', (error as Error).message));
    }
    void read();
  };
  setInterval(() => { if (panel.visible) void read(); }, 2000);  // what another page changed is seen too
  window.addEventListener('app-reference', () => void read());
  void read();
}

export function moveit(host: MoveItHost, entry: { options?: Options } = {}) {
  // Shown as topics of MoveIt in the Subscriptions panel; one that the gateway has already is not subscribed again
  host.registerTopic({ name: 'moveit_target_pose', kind: 12, source: 'MoveIt' }).catch(() => {});
  host.registerTopic({ name: 'moveit_arm', kind: 9, source: 'MoveIt' }).catch(() => {});
  host.registerTopic({ name: 'moveit_path', kind: 9, source: 'MoveIt' }).catch(() => {});

  const panel = document.createElement(defineMoveIt(window)) as MoveIt, kept = host.router.getSearchParams();
  panel.titles = entry.options || {};
  panel.robot = host.reference();
  panel.set('tolerance', String(Number(kept.get('pitch_tolerance')) || 0));  // goal_orientation_tolerance
  panel.cartesian = !kept.getAll('moveit').includes('-cartesian');
  panel.workspace = !kept.getAll('moveit').includes('-workspace');
  // the first target is where the tip is now, not an old one that the App still has
  const edit: Edit = { follow: true, dragging: false, hold: false, holdKey: '', at: 0, turned: [0, 0, 0], tcp: null, touch: [] };
  let frame = '';  // where the target is measured: the base of the arm
  let initialized = false;
  let previewTimer = 0;
  let goal = { id: '', app: '' };  // the last one that was taken, for Cancel
  let cancels = 0;
  const ended = () => cancels + stops.count;

  const armYaw = moveitView(host, panel, edit, () => preview());
  host.addPanel('MoveIt').append(panel);

  const turn = (turned: readonly number[]) => (['roll', 'pitch', 'yaw'] as const).forEach((axis, i) => panel.set(axis, String(turned[i])));
  async function sendGoal(planOnly: boolean, preset = '') {
    const app = host.reference(), here = () => app === host.reference(), before = ended(), { values } = panel;
    if (!preset && !initialized) return panel.tell(t('srf-manipulation.moveit.now_waiting_for_the_tcp'), 'warn');  // the values are not of this arm yet
    // when no value was touched, the handler of moveit_state has put the tip of the arm in them
    edit.follow = false;
    const params = {
      x: Number(values.x),
      y: Number(values.y),
      z: Number(values.z),
      pitch: Number(values.pitch),
      ...(panel.free ? { roll: Number(values.roll), yaw: Number(values.yaw) } : { yaw: armYaw(Number(values.x), Number(values.y)) * 180 / Math.PI }),
      ...(frame && { frame }),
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
      if (!here() || before !== ended()) return;  // another robot, or stopped, before it was sent
      const response = await host.rpc('moveit/send_goal', params, undefined, app);
      if (response.accepted) goal = { id: response.goal_id, app };
      if (response.accepted && before !== ended()) void host.rpc('moveit/cancel', { goal_id: goal.id }, undefined, app).catch(() => {});  // cancelled while it was on its way
      if (!here()) return;
      if (!response.accepted) return panel.tell(t((tr) => `MoveIt: ${response.error || tr('srf-manipulation.common.goal_rejected')}`), 'warn');
      const error = await goalError(host, response.goal_id);
      if (error && here() && !panel.tells(error.replace(/ \(error_code \d+\)$/, ''))) panel.tell(t('srf-manipulation.common.moveit_failed_2', error), 'bad');  // moveit_status may have said it already
    } catch (error) {
      if (here()) panel.tell(t('srf-manipulation.common.moveit_failed_2', (error as Error).message), 'bad');
    }
  }
  function preview() {
    if (edit.dragging) return;
    clearTimeout(previewTimer);
    previewTimer = window.setTimeout(() => void sendGoal(true), 180);
  }
  plannerChoice(host, panel, preview);

  panel.edited = (field) => {
    if (field === 'speed') return;
    if (field === 'tolerance') {
      const { tolerance } = panel.values;
      panel.set('tolerance', String(Math.min(90, Math.max(0, Number(tolerance) || 0))));
      host.router.replaceUpsertSearchParam({ pitch_tolerance: Number(panel.values.tolerance) ? [panel.values.tolerance] : [] });
    } else {
      edit.follow = false;
      edit.at = performance.now();
    }
    preview();
  };
  panel.checked = (which) => {
    host.router.replaceUpsertSearchParam({ moveit: [...(panel.cartesian ? [] : ['-cartesian']), ...(panel.workspace ? [] : ['-workspace'])] });
    if (which === 'cartesian') preview();
  };
  // '' = the default of the robot. The choice stays in the address, also while this robot has no such controller
  panel.chooseController = (name) => host.router.replaceUpsertSearchParam({ controller: name ? [name] : [] });
  // no controller is switched here: the executor (or joint_state_mux) chooses between MoveIt and the hand
  panel.pose = (name) => void sendGoal(false, name);

  // A planner that reads the 3D map (read_esdf_world) takes what it has not seen for blocked: the arm looks around first. It passes places it has not seen, so only a person starts it
  const look = async (on: boolean) => {
    if (on && !window.confirm(tr('srf-manipulation.moveit.the_arm_will_move_is'))) return;
    const app = host.reference(), tell = (text: (say: typeof tr) => string, level: string) => { if (app === host.reference()) panel.tell(t((tr) => `${tr('srf-manipulation.moveit.look_around_the_arm')}: ${text(tr)}`), level); };
    try {
      const response = await host.rpc('moveit/look_around', { on });
      tell((tr) => response.message || (on ? tr('srf-manipulation.moveit.started') : tr('srf-manipulation.moveit.stopped')), response.success ? 'warn' : 'bad');
    } catch (error) {
      tell(() => (error as Error).message, 'bad');
    }
  };
  panel.press = async (what) => {
    if (what === 'plan' || what === 'execute') return void sendGoal(what === 'plan');
    if (what === 'look' || what === 'look-stop') return look(what === 'look');
    if (what === 'cancel') {
      ++cancels;
      try {
        const response = await host.rpc('moveit/cancel', { goal_id: goal.id }, undefined, goal.id ? goal.app : host.reference());
        panel.tell(response.ok ? t('srf-manipulation.moveit.cancelling') : t('srf-manipulation.moveit.there_is_no_goal_to'), response.ok ? 'warn' : 'bad');
      } catch (error) {
        panel.tell(t('srf-manipulation.moveit.not_cancelled', (error as Error).message), 'bad');
      }
      return;
    }
    edit.hold = false;
    edit.at = 0;
    edit.follow = true;
    const now = parseFields(host.latest('moveit_state')?.data), tcp = (now.get('tcp') || '0,0,0').split(',').map(Number);
    (['x', 'y', 'z'] as const).forEach((axis, i) => panel.set(axis, String(tcp[i] || 0)));
    turn(edit.turned);
    panel.set('grip', String(Number(now.get('grip')) || 0));
    preview();
  };

  let scrubTimer = 0;
  panel.scrub = (index) => {
    clearTimeout(scrubTimer);
    scrubTimer = window.setTimeout(() => {
      host.rpc('moveit/scrub', { index }).catch((error: Error) => panel.tell(t('srf-manipulation.moveit.the_preview_did_not_move_3', error.message), 'bad'));
    }, 60);
  };
  window.addEventListener('app-reference', () => {  // what was about to go to the App before is not for this one
    clearTimeout(previewTimer);
    clearTimeout(scrubTimer);
    edit.follow = true;  // nor is a target typed or dragged for the other arm: the values are those of this arm
    edit.hold = false;
    edit.at = 0;
    initialized = false;
    panel.robot = host.reference();
    panel.busy(true);  // until its moveit_state says where it is
  });

  onMoveGroup(host, (robot) => panel.poses(robot.poses, robot.readsWorld));
  host.onEvent('moveit/feedback', (params) => panel.tell(`MoveIt: ${params.state || '-'} ${Math.round((params.progress || 0) * 100)}%`, 'warn'));
  host.onTopic('moveit_status', (message) => {
    const text = message.data || '-';
    const level = /fail|error|reject|abort/i.test(text) ? 'bad' : /ok|done|succeed|ready|완료/i.test(text) ? 'ok' : 'warn';
    // often the place is close and only the pitch is not: the wrist has 4 degrees of freedom
    const ik = /IK 도달 불가 \(pos err ([\d.]+) m, pitch err ([\d.]+)°\)/.exec(text);
    panel.tell(ik && Number(ik[1]) < 0.06 && Number(ik[2]) > 1 ? t((tr) => `${text} · ${tr('srf-manipulation.moveit.the_place_is_in_reach')}`) : text, level);
  });
  const controllers = (names: string[]) => panel.controllers(names, host.router.getSearchParams().get('controller') || '');
  controllers([]);
  host.onTopic('moveit/controller_list', (message) => controllers(String(message.data || '').split(',').filter(Boolean)));
  host.onTopic('moveit_state', (message) => {
    const now = parseFields(message.data);
    const tcp = now.get('tcp') || '-', pitch = now.get('pitch') || '-', grip = now.get('grip') || '-';
    const points = Number(now.get('points') || 0), executing = now.get('executing') === '1', hasPlan = now.get('has_plan') === '1';
    panel.busy(executing);  // refused while one is carried out (as in Qt)
    edit.touch = (now.get('touch') || '').split('|').map((box) => box.split(',').map(Number)).filter((box) => box.length === 10 && box.every(Number.isFinite));
    const rpy = (now.get('rpy') || '').split(',').map(Number);
    panel.free = rpy.length === 3 && rpy.every(Number.isFinite);
    frame = now.get('frame') || '';
    if (panel.free) edit.turned = rpy;
    else if (Number.isFinite(Number(pitch))) edit.turned = [0, Number(pitch), 0];
    panel.arm(t((tr) => tr('srf-manipulation.moveit.tcp_pitch_grip_mm_points', tcp, pitch, grip, points)
      + (executing ? ` · ${tr('srf-manipulation.moveit.executing_2')}` : hasPlan ? ` · ${tr('srf-manipulation.moveit.plan_ready')}` : '')), executing ? 'warn' : hasPlan ? 'ok' : '');
    panel.trajectory(points, Number(now.get('index') || 0), executing || !hasPlan || points <= 1);
    const at = tcp.split(',').map(Number);
    edit.tcp = at.length === 3 && at.every(Number.isFinite) ? { x: at[0], y: at[1], z: at[2] } : null;
    if (!(edit.follow || !initialized) || at.length < 3 || !at.every(Number.isFinite)) return;
    (['x', 'y', 'z'] as const).forEach((axis, i) => panel.set(axis, String(at[i])));
    turn(edit.turned);
    if (Number.isFinite(Number(grip))) panel.set('grip', grip);
    initialized = true;
  });
}
