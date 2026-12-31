import { t } from 'srf-viz/i18n';
import { parseFields } from 'srf-viz/util';
import { onMoveGroup, type Options } from '../move_group.ts';
import { Goals } from './Goals.ts';
import defineMoveIt, { type Field, type MoveIt, type Pressed } from './MoveIt.ts';
import type { MoveItHost } from './MoveItHost.ts';
import { PlannerChoice } from './PlannerChoice.ts';
import { Target } from './Target.ts';
import { MoveItView } from './view/MoveItView.ts';
import { PlanOverlay } from './view/PlanOverlay.ts';

/** The panel MoveIt, the tab with the arm and the target, and the plan in the 3D view. The panel listens also while it is not shown: the tab uses its values */
export class MoveItPlugin implements SrfViz.PluginDefinition {
  private readonly panel: MoveIt;
  private readonly target = new Target();
  private readonly goals: Goals;
  readonly main: SrfViz.PluginMain;
  readonly menu: SrfViz.PluginMenu;
  readonly overlays: SrfViz.Overlay[];

  constructor(private readonly host: MoveItHost, titles: Options = {}) {
    // Shown as topics of MoveIt in the Subscriptions panel; one that the gateway has already is not subscribed again
    host.registerTopic({ name: 'moveit_target_pose', kind: 12, source: 'MoveIt' }).catch(() => {});
    host.registerTopic({ name: 'moveit_arm', kind: 9, source: 'MoveIt' }).catch(() => {});
    host.registerTopic({ name: 'moveit_path', kind: 9, source: 'MoveIt' }).catch(() => {});

    const { window, router } = host, panel = this.panel = window.document.createElement(defineMoveIt(window)) as MoveIt, kept = router.getSearchParams();
    panel.titles = titles;
    panel.robot = host.reference();
    panel.set('tolerance', String(Number(kept.get('pitch_tolerance')) || 0));  // goal_orientation_tolerance
    panel.cartesian = !kept.getAll('moveit').includes('-cartesian');
    panel.workspace = !kept.getAll('moveit').includes('-workspace');
    const goals = this.goals = new Goals(host, panel, this.target), planner = new PlannerChoice(host, panel, () => goals.preview());
    const view = new MoveItView(host, panel, this.target, () => goals.preview());
    this.main = { title: 'MoveIt', tools: true, factory: view.canvas, connected: () => view.start(), disconnected: () => view.stop() };
    this.menu = { title: 'MoveIt', factory: panel, connected: () => planner.start(), disconnected: () => planner.stop() };
    this.overlays = [new PlanOverlay(host)];
    this.command(planner);
    host.references.subscribe(() => {
      view.giveUp();  // it was the target of the other arm
      void planner.read();
      goals.forget();
      this.target.letGo();  // nor is a target typed or dragged for the other arm: the values are those of this arm
      panel.robot = host.reference();
      panel.busy(true);  // until its moveit_state says where it is
    });
    void planner.read();
    this.listen();
  }

  /** what the hands do on the panel */
  private command(planner: PlannerChoice) {
    const { host, panel, target, goals } = this;
    panel.choosePlanner = (type) => void planner.choose(type);
    panel.edited = (field) => this.edited(field);
    panel.checked = (which) => {
      host.router.replaceUpsertSearchParam({ moveit: [...(panel.cartesian ? [] : ['-cartesian']), ...(panel.workspace ? [] : ['-workspace'])] });
      if (which === 'cartesian') goals.preview();
    };
    // '' = the default of the robot. The choice stays in the address, also while this robot has no such controller
    panel.chooseController = (name) => host.router.replaceUpsertSearchParam({ controller: name ? [name] : [] });
    // no controller is switched here: the executor (or joint_state_mux) chooses between MoveIt and the hand
    panel.pose = (name) => void goals.send(false, name);
    const presses: Record<Pressed, () => void> = {
      plan: () => void goals.send(true), execute: () => void goals.send(false), cancel: () => void goals.cancel(),
      look: () => void goals.look(true), 'look-stop': () => void goals.look(false),
      current: () => {
        target.letGo();
        const now = parseFields(host.latest('moveit_state')?.data), tcp = (now.get('tcp') || '0,0,0').split(',').map(Number);
        this.place([0, 1, 2].map((i) => tcp[i] || 0));
        panel.set('grip', String(Number(now.get('grip')) || 0));
        goals.preview();
      },
    };
    panel.press = (what) => presses[what]();
    panel.scrub = (index) => goals.scrub(index);
  }

  private edited(field: Field) {
    const { host, panel, target } = this;
    if (field === 'speed') return;
    if (field === 'tolerance') {
      const { tolerance } = panel.values;
      panel.set('tolerance', String(Math.min(90, Math.max(0, Number(tolerance) || 0))));
      host.router.replaceUpsertSearchParam({ pitch_tolerance: Number(panel.values.tolerance) ? [panel.values.tolerance] : [] });
    } else {
      target.follow = false;
      target.at = performance.now();
    }
    this.goals.preview();
  }

  /** the values of the target: at this place, turned as the tip is now */
  private place(at: readonly number[]) {
    (['x', 'y', 'z'] as const).forEach((axis, i) => this.panel.set(axis, String(at[i])));
    (['roll', 'pitch', 'yaw'] as const).forEach((axis, i) => this.panel.set(axis, String(this.target.turned[i])));
  }

  private listen() {
    const { host, panel } = this;
    onMoveGroup(host, (robot) => panel.poses(robot.poses, robot.readsWorld));
    host.subscribe('moveit_status', (message) => {
      const text = message.data || '-';
      const level = /fail|error|reject|abort/i.test(text) ? 'bad' : /\b(ok|done|succeeded|ready)\b/i.test(text) ? 'ok' : 'warn';
      // often the place is close and only the pitch is not: the wrist has 4 degrees of freedom
      const ik = /IK out of reach \(pos err ([\d.]+) m, pitch err ([\d.]+)°\)/.exec(text);
      const said = (tr: (words: string) => string) => text.split(/(: | \(|\)|\n| → | \/ )/).map((piece, i) => (i % 2 ? piece : tr(piece))).join('');  // the robot says it in English
      panel.tell(ik && Number(ik[1]) < 0.06 && Number(ik[2]) > 1 ? t((tr) => `${said(tr)} · ${tr('srf-manipulation.moveit.the_place_is_in_reach')}`) : t(said), level);
    });
    const controllers = (names: string[]) => panel.controllers(names, host.router.getSearchParams().get('controller') || '');
    controllers([]);
    host.subscribe('moveit/controller_list', (message) => controllers(String(message.data || '').split(',').filter(Boolean)));
    host.subscribe('moveit_state', (message) => this.hearState(message));
  }

  private hearState(message: SrfViz.Messages[2]) {
    const { panel, target, goals } = this, now = parseFields(message.data);
    const tcp = now.get('tcp') || '-', pitch = now.get('pitch') || '-', grip = now.get('grip') || '-';
    const points = Number(now.get('points') || 0), executing = now.get('executing') === '1', hasPlan = now.get('has_plan') === '1';
    panel.busy(executing);  // refused while one is carried out (as in Qt)
    target.touch = (now.get('touch') || '').split('|').map((box) => box.split(',').map(Number)).filter((box) => box.length === 10 && box.every(Number.isFinite));
    const rpy = (now.get('rpy') || '').split(',').map(Number);
    panel.free = rpy.length === 3 && rpy.every(Number.isFinite);
    goals.frame = now.get('frame') || '';
    if (panel.free) target.turned = rpy;
    else if (Number.isFinite(Number(pitch))) target.turned = [0, Number(pitch), 0];
    panel.arm(t((tr) => tr('srf-manipulation.moveit.tcp_pitch_grip_mm_points', tcp, pitch, grip, points)
      + (executing ? ` · ${tr('srf-manipulation.moveit.executing_2')}` : hasPlan ? ` · ${tr('srf-manipulation.moveit.plan_ready')}` : '')), executing ? 'warn' : hasPlan ? 'ok' : '');
    panel.trajectory(points, Number(now.get('index') || 0), executing || !hasPlan || points <= 1);
    const at = tcp.split(',').map(Number);
    target.tcp = at.length === 3 && at.every(Number.isFinite) ? { x: at[0], y: at[1], z: at[2] } : null;
    if (!(target.follow || !goals.ready) || at.length < 3 || !at.every(Number.isFinite)) return;
    this.place(at);
    if (Number.isFinite(Number(grip))) panel.set('grip', grip);
    goals.ready = true;
  }
}
