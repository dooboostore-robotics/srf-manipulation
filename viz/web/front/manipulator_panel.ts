import { t } from 'srf-viz/i18n';
import defineManipulator, { NAMES, RESET_TARGETS, type EStopLevel, type Joint, type Manipulator } from './Manipulator.ts';
import { goalError, onMoveGroup, setTorque, stops, type ArmHost, type MoveGroup, type Options, type Reply } from './move_group.ts';

const RESET_MS = 2000;  // the motors start again
const FAULTS = [[1, 'voltage'], [4, 'too_hot'], [8, 'encoder'], [16, 'electric_shock'], [32, 'overload']] as const;  // the hardware error bits of a Dynamixel

type ManipulatorHost = {
  onTopic(name: 'joint_states', callback: (message: SrfViz.Messages[7]) => void): () => void;
  onTopic(name: 'arm_status', callback: (message: SrfViz.Messages[2]) => void): () => void;
  onTopic(name: 'hardware/e_stop_level', callback: (message: SrfViz.Messages[2]) => void, options: SrfViz.TopicOptions): () => void;
  rpc(method: 'arm/set_torque_joints', params: { mask: string }, timeoutMs: undefined, app: string): Promise<Reply>;
  rpc(method: 'controller/switch', params: { start: string[]; stop: (string | undefined)[]; strictness: number }, timeoutMs: undefined, app: string): Promise<{ ok: boolean; message?: string }>;
  stopArm(): Promise<Reply>;
  resetArm(target: string): Promise<Reply>;
  sendJointState(topic: string, names: string[], positions: number[]): boolean;
  beep(frequency: number, ms: number): Promise<unknown>;
} & ArmHost;

// entry.options (the App gives them, ManipulatorWebOptions): command_topic, where the sliders publish · joint_torque, a torque button for each joint · arm_servo, the servo switch · pose.<name>, the text of a button
export function manipulator(host: ManipulatorHost, entry: { options?: Options } = {}) {
  const options = entry.options || {};
  const panel = document.createElement(defineManipulator(window)) as Manipulator;
  Object.assign(panel, { jointTorque: Boolean(options.joint_torque), armServo: Boolean(options.arm_servo), titles: options });
  panel.servo = panel.armServo && host.router.getSearchParams().getAll('manipulator').includes('servo');

  let group: MoveGroup | null = null;  // what onMoveGroup has read
  const torque = [true, true, true, true, true];
  let eStop: EStopLevel = '', eStopTimer = 0;
  // Where the sliders have the arm go. output: what was sent last, NaN = not known: such a joint is never sent
  const output: number[] = Array(5).fill(NaN), target: number[] = Array(5).fill(NaN), measured = [0, 0, 0, 0];
  let moving = false;
  let servoUntil = 0;  // servo: the target goes to arm_servo/joint_target until then (arm_servo follows it within its limits, and stands still 0.5 s after the last one)
  let speed = 0.35;
  let moveError: SrfViz.Said = '';  // why a pose or Stop arm did not work: stands before the joints until something is pressed
  let halts = 0, turn = 0, robot = panel.robot = host.reference();

  /** Nothing goes on moving. The next motion starts from where joint_states says the arm is, not from the target of this one */
  function halt() {
    ++halts;
    moving = false;
    servoUntil = 0;
    output.fill(NaN);
    target.fill(NaN);
  }
  /** and a goal of the MoveIt panel that waits is not sent */
  function stop() {
    ++stops.count;
    halt();
  }
  /** Another reference: the angles and late answers of the one before are not for it */
  function followRobot() {
    if (robot === host.reference()) return;
    robot = panel.robot = host.reference();
    ++turn;
    halt();
    moveError = '';
    clearTimeout(eStopTimer);
    showEStop('');
  }
  window.addEventListener('app-reference', followRobot);

  const showTorque = () => panel.torques(torque, eStop);
  /** the robot said no: it is as it was, and nothing moves without torque */
  function refused(why: string, on: boolean, app: string, joints: readonly number[]) {
    const said = t('srf-manipulation.manipulator.torque_not_changed_2', t(why));
    host.toast(app === robot ? said : t((tr) => `${host.appLabel(app)}: ${tr(said)}`));
    if (app !== robot) return;
    for (const index of joints) torque[index] = !on;
    if (on) halt();
    showTorque();
  }
  /** → why the robot refused, '' = it did not */
  async function setAllTorque(on: boolean, app = robot) {
    if (app === robot) {
      torque.fill(on);
      showTorque();
    }
    const why = await setTorque(host, on, app);
    if (why) refused(why, on, app, [0, 1, 2, 3, 4]);
    return why;
  }
  async function setJointTorque(index: number, on: boolean, app = robot) {
    if (!options.joint_torque) return void setAllTorque(on, app);
    if (app === robot) {
      torque[index] = on;
      showTorque();
    }
    try {
      const { success, message } = await host.rpc('arm/set_torque_joints', { mask: torque.map((_, k) => (k === index ? (on ? '1' : '0') : '')).join(',') }, undefined, app);
      if (success === false && message) refused(message, on, app, [index]);
    } catch (error) {
      if (app === robot) panel.tell(t('srf-manipulation.manipulator.torque_not_changed_2', (error as Error).message), 'bad');
    }
  }

  // A robot with a controller of its own for the sliders: they switch to it when they are taken (the executor of MoveIt switches back when it runs).
  // Without one (no name) it is sent as it is: joint_state_mux puts the hand above MoveIt
  async function startManual() {
    if (moving || !group?.manualController) return;
    const app = robot, tell = (why?: string) => { if (app === robot) panel.tell(t('srf-manipulation.manipulator.controller_not_switched_2', why), 'bad'); };
    try {
      const { ok, message } = await host.rpc('controller/switch', { start: [group.manualController], stop: [group.trajectoryController], strictness: 1 }, undefined, app);
      if (!ok) tell(message);
    } catch (error) {
      tell((error as Error).message);
    }
  }

  panel.press = async (what) => {
    followRobot();
    if (what === 'torque') {
      const on = !torque.some(Boolean);
      if (!on) stop();
      return void setAllTorque(on);
    }
    // Only the arm. The E-STOP, which stops the whole robot, is in the window that chooses the App
    const mine = turn;
    stop();
    panel.tell(t('srf-manipulation.manipulator.stopping_the_arm'), 'warn');
    const { success, message } = await host.stopArm();
    if (mine !== turn) return;
    const answer = t('srf-manipulation.manipulator.stop_arm_answer_2', t(message || (success ? '' : 'srf-manipulation.manipulator.it_did_not_reach_the')));
    moveError = success ? '' : answer;  // the joints do not cover it
    panel.tell(answer, success ? 'warn' : 'bad');
  };

  panel.pose = async (name) => {
    followRobot();
    const app = robot, mine = turn;
    halt();
    moveError = '';
    const now = halts, torqueOn = setAllTorque(true);
    panel.tell(`${name} …`, 'warn');
    const why = await torqueOn;
    if (!why && now !== halts) return;  // stopped, or another robot, before it was sent
    let problem: SrfViz.Said = why && t('srf-manipulation.manipulator.torque_not_changed_2', t(why));
    if (!why) try {
      const response = await host.rpc('moveit/send_goal', { preset: name, plan_only: false, cartesian: false, grip: -1 }, undefined, app);
      if (now !== halts && response.accepted) void host.rpc('moveit/cancel', { goal_id: response.goal_id }, undefined, app).catch(() => {});  // stopped while it was on its way
      if (mine !== turn) return;
      halt();
      if (response.accepted) panel.tell(`${name} → MoveIt`);
      const error = response.accepted ? await goalError(host, response.goal_id) : response.error || t('srf-manipulation.common.goal_rejected');
      if (error) problem = t((tr) => `${name}: ${tr(error)}`);
    } catch (error) {
      problem = t('srf-manipulation.common.moveit_failed_2', (error as Error).message);
    }
    if (!problem || mine !== turn) return;
    moveError = problem;
    panel.tell(problem, 'bad');
  };

  panel.torqueOf = (index) => {
    followRobot();
    void setJointTorque(index, !torque[index]);
  };
  // clears the errors of the motors, then switches their torque on again: on the same robot, whichever is the reference by then
  panel.reset = async (motor) => {
    followRobot();
    const app = robot, index = RESET_TARGETS.indexOf(motor), single = index >= 0;
    halt();
    void host.resetArm(motor);
    panel.tell(t((tr) => `${tr('srf-manipulation.manipulator.reset')} ${motor} …`), 'warn');
    await new Promise((resolve) => setTimeout(resolve, RESET_MS));
    void (single ? setJointTorque(index, true, app) : setAllTorque(true, app));
  };
  panel.follow = (on) => {
    servoUntil = 0;
    host.router.replaceUpsertSearchParam({ manipulator: on ? ['servo'] : [] });
  };
  panel.slide = (index, value) => {
    followRobot();
    if (eStop || Number.isNaN(output[index])) return;  // the slider goes back to where the arm is
    if (!torque[index]) void setJointTorque(index, true);
    void startManual();
    target[index] = value;
    if (panel.servo && index < 4) servoUntil = Date.now() + 8000;
    else moving = true;
  };
  panel.speed = (value) => { speed = value; };
  panel.beep = (frequency, ms) => void host.beep(frequency, ms);
  host.addPanel(t('srf-manipulation.manipulator.manipulator')).append(panel);

  onMoveGroup(host, (found) => {
    group = found;
    panel.poses(found.poses);
    panel.limits(found.lower ?? [], found.upper ?? []);
  });

  const faults: SrfViz.Said[] = ['', '', '', '', ''];
  const celsius: number[] = [];
  host.onTopic('joint_states', (message) => {
    if (!message || !Array.isArray(message.names) || !Array.isArray(message.positions)) return;
    followRobot();
    const joints = NAMES.map((name, index): Joint | null => {
      const at = message.names.lastIndexOf(name), value = message.positions[at], amps = message.efforts?.[at];
      return Number.isFinite(value) ? { value, amps: Number.isFinite(amps) ? amps : undefined, celsius: celsius[index], fault: faults[index] } : null;
    });
    joints.forEach((joint, index) => { if (joint && index < 4) measured[index] = joint.value; });
    panel.record(measured, joints[4]?.value ?? NaN);
    if (moving) return;
    joints.forEach((joint, index) => { if (joint) output[index] = joint.value; });
    if (Date.now() < servoUntil) return;
    joints.forEach((joint, index) => { if (joint) target[index] = joint.value; });
    panel.show(joints, measured);
    const angle = (value: number) => `${Math.round((value || 0) * (180 / Math.PI))}`.padStart(4, ' ');
    const at = [...output];
    panel.tell(t((tr) => `${moveError && `${tr(moveError)}  |  `}j1 ${angle(at[0])}°  j2 ${angle(at[1])}°  j3 ${angle(at[2])}°  j4 ${angle(at[3])}°  grip ${((at[4] || 0) * 1000).toFixed(1).padStart(5, ' ')} mm`), moveError ? 'bad' : '');
  });

  function showEStop(level: EStopLevel) {
    if (level === eStop) return;
    eStop = level;
    if (level) stop();  // when it is pressed, not when it is reset: after the reset nothing goes on
    showTorque();
  }
  host.onTopic('hardware/e_stop_level', (message) => {  // every 0.5 s. Silence: not known, so the buttons are free again. It is the robot that refuses
    followRobot();
    clearTimeout(eStopTimer);
    eStopTimer = window.setTimeout(() => showEStop(''), 2000);
    showEStop(message.data as EStopLevel);
  }, { kind: 2, qos: 'latched' });
  host.onTopic('arm_status', (message) => {  // err= and temp=, joint1~4 and the gripper
    const text = String(message?.data || '');
    const error = /err=([^;]+)/.exec(text)?.[1], temperatures = /temp=([^;]+)/.exec(text)?.[1].split(',').map(Number) ?? [];
    for (let index = 0; index < 5; ++index) {
      celsius[index] = temperatures[index];
      const bits = Number(error?.split(',')[index]);  // x: not known, just switched on
      const names: string[] = Number.isFinite(bits) ? FAULTS.filter(([bit]) => bits & bit).map(([, name]) => `srf-manipulation.manipulator.${name}`) : [];
      if (celsius[index] >= 70) names.push(`${celsius[index]}°C`);  // the limit of an XM430 is 80 °C
      faults[index] = names.length ? t((tr) => names.map((name) => tr(name)).join(' · ')) : '';
    }
    if (error && !/^[0x](,[0x])*$/.test(error)) panel.tell(`ARM ERR ${error}  |  ${text}`, 'bad');
  });

  /** what is known: a joint that is not in joint_states is left out, never sent as 0 */
  const send = (topic: string, values: readonly number[]) => {
    const known = [...values.keys()].filter((index) => Number.isFinite(values[index]));
    host.sendJointState(topic, known.map((index) => NAMES[index]), known.map((index) => values[index]));
  };
  setInterval(() => {
    followRobot();
    if (Date.now() < servoUntil) {
      // there: no more of it, arm_servo stands still and leaves the arm to MoveIt
      if (measured.every((value, index) => !(Math.abs(value - target[index]) >= 0.01))) servoUntil = 0;
      else send('arm_servo/joint_target', target.slice(0, 4));
    }
    if (!moving) return;
    let moved = false;
    for (let index = 0; index < 5; ++index) {
      const delta = target[index] - output[index];
      const step = (index === 4 ? 0.04 : speed) * 0.05;
      if (Math.abs(delta) > step) {
        output[index] += Math.sign(delta) * step;
        moved = true;
      } else if (Math.abs(delta) > 1e-6) {
        output[index] = target[index];
        moved = true;
      }
    }
    if (!moved) {
      moving = false;
      return;
    }
    send(options.command_topic || 'arm_joint_command', output);
  }, 50);
}
