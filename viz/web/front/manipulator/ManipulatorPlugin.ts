import { t } from 'srf-viz/i18n';
import { onMoveGroup, type Options } from '../move_group.ts';
import { ArmButtons } from './ArmButtons.ts';
import { EStop, type EStopLevel } from './EStop.ts';
import { HandControl } from './HandControl.ts';
import { DEG, GRIPPER, NAMES, type Joint } from './joints.ts';
import defineManipulator, { type Manipulator } from './Manipulator.ts';
import type { ManipulatorApi, ManipulatorHost } from './ManipulatorHost.ts';
import { Motors } from './Motors.ts';
import { Robot } from './Robot.ts';
import { Torque } from './Torque.ts';

const TICK_MS = 50;

/** The panel that moves the arm by hand. It listens and sends also while it is not shown: a motion that was begun goes to its end, and the E-STOP or another robot ends it */
export class ManipulatorPlugin implements SrfViz.PluginDefinition {
  private readonly panel: Manipulator;
  private readonly robot: Robot;
  private readonly eStop: EStop;
  private readonly torque: Torque;
  private readonly control: HandControl;
  private readonly buttons: ArmButtons;
  private readonly motors = new Motors();
  readonly menu: SrfViz.PluginMenu;
  readonly api: ManipulatorApi;

  /** options: command_topic, where the sliders publish · joint_torque, a torque button for each joint · arm_servo, the servo switch · pose.<name>, the text of a button */
  constructor(private readonly host: ManipulatorHost, options: Options = {}) {
    const { window, router } = host, panel = this.panel = window.document.createElement(defineManipulator(window)) as Manipulator;
    Object.assign(panel, { jointTorque: Boolean(options.joint_torque), armServo: Boolean(options.arm_servo), titles: options });
    panel.servo = panel.armServo && router.getSearchParams().getAll('manipulator').includes('servo');
    const robot = this.robot = new Robot(host, () => this.another());
    panel.robot = robot.app;
    const eStop = this.eStop = new EStop(window, () => {
      if (eStop.level) control.stop();  // when it is pressed, not when it is reset: after the reset nothing goes on
      torque.show();
    });
    const torque = this.torque = new Torque(host, robot, eStop, panel, Boolean(options.joint_torque), () => { control.halt(); panel.letGo(); });
    const control = this.control = new HandControl(host, robot, eStop, torque, panel, options.command_topic || 'arm_joint_command');
    this.buttons = new ArmButtons(host, robot, torque, control, panel);
    this.menu = { title: t('srf-manipulation.manipulator.manipulator'), factory: panel };
    this.api = { get stops() { return control.stops; } };
    this.command();
    this.listen();
    window.setInterval(() => control.tick(), TICK_MS);
  }

  /** Another reference: the angles and late answers of the one before are not for it, nor is a slider that is still held */
  private another() {
    const { panel, robot, control, buttons, eStop } = this;
    panel.robot = robot.app;
    control.halt();
    panel.letGo();
    buttons.problem = '';
    eStop.forget();
  }

  /** what the hands do on the panel */
  private command() {
    const { host, panel, control, buttons } = this;
    panel.press = (what) => void buttons.press(what);
    panel.pose = (name) => void buttons.pose(name);
    panel.torqueOf = (index) => buttons.torqueOf(index);
    panel.reset = (motor) => buttons.reset(motor);
    panel.follow = (on) => {
      control.endServo();
      host.router.replaceUpsertSearchParam({ manipulator: on ? ['servo'] : [] });
    };
    panel.slide = (index, value) => control.slide(index, value);
    panel.speed = (value) => { control.speed = value; };
    panel.beep = (frequency, ms) => void host.beep(frequency, ms);
  }

  private listen() {
    const { host, panel, robot } = this;
    host.references.subscribe(() => robot.follow());
    onMoveGroup(host, (found) => {
      this.control.group = found;
      panel.poses(found.poses);
      panel.limits(found.lower ?? [], found.upper ?? []);
    });
    host.subscribe('joint_states', (message) => this.hearJoints(message));
    host.subscribe('hardware/e_stop_level', ({ data }) => {
      robot.follow();
      this.eStop.hear(data as EStopLevel);
    }, { kind: 2, qos: 'latched' });
    host.subscribe('arm_status', (message) => {
      const text = String(message?.data || ''), error = this.motors.hear(text);
      if (error) panel.tell(`ARM ERR ${error}  |  ${text}`, 'bad');
    });
  }

  private hearJoints(message: SrfViz.Messages[7]) {
    if (!message || !Array.isArray(message.names) || !Array.isArray(message.positions)) return;
    this.robot.follow();
    const { panel, control, control: { measured }, buttons: { problem } } = this;
    const joints = NAMES.map((name, index): Joint | null => {
      const at = message.names.lastIndexOf(name), value = message.positions[at], amps = message.efforts?.[at];
      return Number.isFinite(value) ? { value, amps: Number.isFinite(amps) ? amps : undefined, ...this.motors.of(index) } : null;
    });
    const stands = control.hear(joints);
    panel.record(measured, joints[GRIPPER]?.value ?? NaN);
    if (!stands) return;
    panel.show(joints, measured);
    const angle = (value: number) => `${Math.round((value || 0) * DEG)}`.padStart(4, ' ');
    const at = [...control.output];
    panel.tell(t((tr) => `${problem && `${tr(problem)}  |  `}j1 ${angle(at[0])}°  j2 ${angle(at[1])}°  j3 ${angle(at[2])}°  j4 ${angle(at[3])}°  grip ${((at[4] || 0) * 1000).toFixed(1).padStart(5, ' ')} mm`), problem ? 'bad' : '');
  }
}
