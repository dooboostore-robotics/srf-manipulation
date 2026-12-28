// <srf-manipulator>: the sliders and buttons of the arm, and the recording of its angles. It only says what the hands do: what is sent, and when it stops, is in manipulator_panel.ts
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventFocusinDelegateLight, eventInputDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { numberDialog, setLevel } from 'srf-viz/util';
import { poseButtons, type Options } from './move_group.ts';

export interface Joint {
  /** rad, the gripper m */
  value: number;
  amps?: number;
  celsius?: number;
  /** what the motor reports, '' = nothing */
  fault: SrfViz.Said;
}

export const RELEASE_TORQUE = '0', HOLD_TORQUE = '1';  // hardware/e_stop_level: srf_engine::hardware::EStop. '' = off
export type EStopLevel = '' | typeof RELEASE_TORQUE | typeof HOLD_TORQUE;

export interface Manipulator extends HTMLElement {
  /** All of these are set before the element is on the page. jointTorque: a torque button for each joint · armServo: the robot has the servo switch · servo: it is on */
  jointTorque: boolean;
  armServo: boolean;
  servo: boolean;
  titles: Options;
  /** the App these joints belong to: an angle typed for another one is dropped */
  robot: string;

  press(what: 'torque' | 'stop'): void;
  pose(name: string): void;
  torqueOf(index: number): void;
  /** clears the errors of motors; the button rests until it is done */
  reset(target: string): Promise<void>;
  /** the servo switch */
  follow(on: boolean): void;
  /** a slider of a joint (rad, the gripper m) */
  slide(index: number, value: number): void;
  speed(radPerSecond: number): void;
  beep(frequency: number, ms: number): void;

  tell(text: SrfViz.Said, level?: string): void;
  /** eStop: its level, '' = off */
  torques(on: readonly boolean[], eStop: EStopLevel): void;
  poses(names: readonly string[]): void;
  /** the ends of the sliders, rad */
  limits(lower: readonly number[], upper: readonly number[]): void;
  /** where the arm is, one message each: a line while it is recorded */
  record(measured: readonly number[], grip: number): void;
  /** puts the sliders where the arm is. null: not in the message */
  show(joints: readonly (Joint | null)[], measured: readonly number[]): void;
}

const DEG = 180 / Math.PI;
export const NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'];
export const RESET_TARGETS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper'];
const GRIPPER = 4;
const copy = (from: HTMLInputElement | HTMLTextAreaElement) => {
  from.select();
  navigator.clipboard?.writeText(from.value).catch(() => document.execCommand('copy'));
};

export default (w: Window) => {
  const tagName = 'srf-manipulator';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class ManipulatorImpl extends w.HTMLElement implements Manipulator {
    jointTorque = false;
    armServo = false;
    servo = false;
    titles: Options = {};
    robot = '';
    press!: Manipulator['press'];
    pose!: Manipulator['pose'];
    torqueOf!: Manipulator['torqueOf'];
    reset!: Manipulator['reset'];
    follow!: Manipulator['follow'];
    slide!: Manipulator['slide'];
    speed!: Manipulator['speed'];
    beep!: Manipulator['beep'];
    private status: [SrfViz.Said, string] = ['-', ''];
    private on: readonly boolean[] = [true, true, true, true, true];
    private eStop: EStopLevel = '';
    private names: readonly string[] = [];
    // until the robot answers; its own limits are lower_limits and upper_limits of moveit_planner
    private ends = [['-180', '180'], ['-180', '180'], ['-180', '180'], ['-180', '180'], ['0', '27']];
    private values = ['0', '0', '0', '0', '0'];
    private texts: { text: SrfViz.Said; color: string }[] = ['0.0°', '0.0°', '0.0°', '0.0°', '0.0 mm'].map((text) => ({ text, color: '' }));
    private resting = new Set<string>();
    private resetOf = 'all';
    private now = '';
    private velocity = '35';
    private recording: { start: number; last: number; lines: number } | null = null;
    private countdown: { left: number; timer: number } | null = null;
    private recorded = '';
    private recordState: SrfViz.Said = '';
    private ask!: ReturnType<typeof numberDialog>;

    @onConnectedBody
    render() {
      const button = (attribute: string, label: SrfViz.Said, className = '') => `<button type="button" ${attribute} class="${className}">${label}</button>`;
      const joint = (label: SrfViz.Said, index: number) => `<div class="field" data-joint="${index}"><label>${label}</label><input type="range" step="0.1"><div class="value"></div>${button('data-torque', '')}${button('data-reset', 'R')}</div>`;
      return `
        <style>
          srf-manipulator { display: contents; }
          srf-manipulator [data-now] { flex: 1; min-width: 0; font: 11px monospace; }
          srf-manipulator [data-joint] { padding: 6px 0; border-bottom: 1px solid #2c3440; }  /* a line between the joints: they are easily mixed up */
          srf-manipulator [data-joint] > .value { cursor: pointer; }
          srf-manipulator [data-joint] > button { flex: none; min-width: 34px; padding: 2px 4px; font-size: 11px; }
          srf-manipulator [data-joint] > [data-reset] { min-width: 26px; }
          srf-manipulator [data-recording] { margin-top: 8px; padding-top: 6px; border-top: 1px solid #3a4250; }
          srf-manipulator [data-recording] > .muted { font-size: 11px; margin-bottom: 4px; }
          srf-manipulator [data-recording] span.muted { font-size: 11px; align-self: center; }
          srf-manipulator textarea { width: 100%; box-sizing: border-box; font: 11px monospace; white-space: pre; }
        </style>
        <div class="field"><label>${t('srf-manipulation.common.arm')}</label><div class="value nowrap" data-status></div></div>
        <div class="btn-row"><input type="text" readonly data-now>${button('data-copy', t('srf-manipulation.manipulator.copy'))}</div>
        <div class="btn-row">${button('data-press="torque"', '')}${button('data-press="stop"', t('srf-manipulation.manipulator.stop_arm'))}</div>
        <div class="field"><label>${t('srf-manipulation.manipulator.reset')}</label><select>${['all', ...RESET_TARGETS].map((name) => `<option>${name}</option>`).join('')}</select>${button('data-reset', t('srf-manipulation.manipulator.reset_ar'))}</div>
        ${this.armServo ? '<div class="field"><label>servo</label><input type="checkbox"></div>' : ''}
        ${NAMES.map((name, index) => joint(index === GRIPPER ? t('srf-manipulation.manipulator.gripper') : name, index)).join('')}
        <div class="field"><label>${t('srf-manipulation.manipulator.speed')}</label><input type="range" min="10" max="80" data-speed><div class="value"></div></div>
        <div data-recording>
          <div class="muted">${t('srf-manipulation.manipulator.record_the_arm')}</div>
          <div class="btn-row">
            ${button('data-record="0"', t((tr) => `● ${tr('srf-manipulation.manipulator.record_now')}`), 'primary')}
            ${button('data-record="5"', t('srf-manipulation.manipulator.in_s', 5))}
            ${button('data-record="10"', t('srf-manipulation.manipulator.in_s', 10))}
            ${button('data-record-stop', t((tr) => `■ ${tr('srf-manipulation.common.stop')}`), 'danger')}
            ${button('data-record-copy', t('srf-manipulation.manipulator.copy'))}
            ${button('data-record-clear', t('srf-manipulation.manipulator.clear'))}
            <span class="muted"></span>
          </div>
          <textarea rows="10" spellcheck="false"></textarea>
        </div>
      `;
    }

    private find<E extends Element = HTMLElement>(selector: string) { return this.querySelector<E>(selector)!; }

    /** also what was shown before there was a body */
    @onConnectedAfter
    fill() {
      this.ask = numberDialog(this);
      setLevel(this.find('[data-status]'), ...this.status);
      this.find<HTMLInputElement>('[data-now]').value = this.now;
      this.find<HTMLSelectElement>('select').value = this.resetOf;
      if (this.armServo) {
        const box = this.find<HTMLInputElement>('[type=checkbox]');
        box.checked = this.servo;
        say(box, t('srf-manipulation.manipulator.sends_the_joint_sliders_to'), 'title');
      }
      for (let index = 0; index <= GRIPPER; ++index) {
        const row = `[data-joint="${index}"] > `;
        say(this.find(row + '.value'), index === GRIPPER ? t('srf-manipulation.manipulator.click_to_type_the_opening') : t('srf-manipulation.manipulator.click_to_type_the_angle'), 'title');
        say(this.find(row + '[data-reset]'), t('srf-manipulation.manipulator.resets_only_clears_a_motor', RESET_TARGETS[index]), 'title');
        this.drawJoint(index);
      }
      this.find<HTMLInputElement>('[data-speed]').value = this.velocity;
      this.drawTorques();
      this.drawPoses();
      this.drawResets();
      this.drawSpeed();
      this.drawRecording();
    }

    tell(text: SrfViz.Said, level = '') {
      this.status = [text, level];
      if (this.firstElementChild) setLevel(this.find('[data-status]'), text, level);
    }

    torques(on: readonly boolean[], eStop: EStopLevel) {
      this.on = on.map((one) => one && eStop !== RELEASE_TORQUE);  // the E-STOP has taken it
      this.eStop = eStop;
      if (this.firstElementChild) this.drawTorques();
    }

    // RELEASE_TORQUE: the torque comes back with the reset. HOLD_TORQUE: it stays on, so the arm does not fall
    private drawTorques() {
      const any = this.on.some(Boolean), all = this.find<HTMLButtonElement>('[data-press=torque]'), locked = (on: boolean) => this.eStop === RELEASE_TORQUE || (this.eStop === HOLD_TORQUE && on), refused = t('srf-manipulation.manipulator.torque_refused');
      say(all, any ? t('srf-manipulation.manipulator.torque_on') : t('srf-manipulation.manipulator.torque_off'));
      all.className = any ? 'primary' : 'danger';
      all.disabled = locked(any);
      say(all, all.disabled ? refused : '', 'title');
      this.on.forEach((on, index) => {
        const one = this.find<HTMLButtonElement>(`[data-joint="${index}"] > [data-torque]`);
        one.hidden = !this.jointTorque;
        say(one, on ? 'T' : t('srf-manipulation.manipulator.off'));
        one.className = on ? '' : 'danger';
        one.disabled = locked(on);
        say(one, one.disabled ? refused : t((tr) => `${NAMES[index]}: ${on ? tr('srf-manipulation.manipulator.torque_on') : tr('srf-manipulation.manipulator.torque_off_the_arm_moves')} (${tr('srf-manipulation.manipulator.press_to_change_it')})`), 'title');
      });
    }

    poses(names: readonly string[]) {
      this.names = names;
      if (this.firstElementChild) this.drawPoses();
    }

    private drawPoses() {
      for (const old of this.querySelectorAll('[data-pose]')) old.remove();
      this.find('[data-press=stop]').before(...poseButtons(this.names, this.titles));
    }

    limits(lower: readonly number[], upper: readonly number[]) {
      for (let index = 0; index < GRIPPER; ++index) {
        if (!Number.isFinite(lower[index]) || !Number.isFinite(upper[index])) continue;
        this.ends[index] = [lower[index], upper[index]].map((end) => (end * DEG).toFixed(1));
        if (this.firstElementChild) this.drawJoint(index);
      }
    }

    private slider(index: number) { return this.find<HTMLInputElement>(`[data-joint="${index}"] > input`); }

    private drawJoint(index: number) {
      const slider = this.slider(index), value = slider.nextElementSibling as HTMLElement, { text, color } = this.texts[index];
      [slider.min, slider.max] = this.ends[index];
      slider.value = this.values[index];
      say(value, text);
      value.style.color = color;
    }

    show(joints: readonly (Joint | null)[], measured: readonly number[]) {
      joints.forEach((joint, index) => {
        if (!joint) return;
        const { value, amps, celsius, fault } = joint, load = Math.abs(amps ?? 0), gripper = index === GRIPPER;
        this.values[index] = gripper ? String(Math.round(value * 1000)) : (value * DEG).toFixed(1);  // tenths of a degree: the dialog shows this number
        this.texts[index] = {
          text: t((tr) => (gripper ? `${(value * 1000).toFixed(1)} mm` : `${(value * DEG).toFixed(1)}°`) + (amps === undefined ? '' : ` · ${load.toFixed(2)} A`)
            + (Number.isFinite(celsius) ? ` · ${celsius}°C` : '') + (fault ? ` · ⚠ ${tr(fault)}` : '')),
          color: fault || load >= 1.0 ? '#ff6b6b' : load >= 0.5 ? '#ffb84d' : '',
        };
        if (this.firstElementChild) this.drawJoint(index);
      });
      // to be copied: degrees · rad (as in the joints of manipulator.json) · gripper. It stays while somebody is in it
      const box = this.querySelector<HTMLInputElement>('[data-now]'), grip = joints[GRIPPER];
      if (box && document.activeElement === box) return;
      this.now = `deg ${measured.map((v) => (v * DEG).toFixed(1)).join(', ')} | rad [${measured.map((v) => v.toFixed(4)).join(', ')}] | grip ${grip ? (grip.value * 1000).toFixed(1) : '-'} mm`;
      if (box) box.value = this.now;
    }

    private index(event: Event) { return Number((event.target as HTMLElement).closest<HTMLElement>('[data-joint]')!.dataset.joint); }

    @eventInputDelegateLight('[data-joint] > input')
    onSlide(event: Event) { this.moved(this.index(event)); }

    private moved(index: number) {
      const slider = this.slider(index), at = Number(slider.value), gripper = index === GRIPPER;
      this.values[index] = slider.value;
      this.texts[index].text = gripper ? `${at.toFixed(1)} mm` : `${at.toFixed(1)}°`;
      say(slider.nextElementSibling as HTMLElement, this.texts[index].text);
      this.slide(index, gripper ? at / 1000 : at * (Math.PI / 180));
    }

    @eventClickDelegateLight('[data-joint] > .value')
    async onType(event: Event) {
      const index = this.index(event), { value, min, max } = this.slider(index), { robot } = this;
      const typed = await this.ask(index === GRIPPER ? t('srf-manipulation.manipulator.gripper_opening_mm_0_27') : t('srf-manipulation.manipulator.joint_angle_degrees', index + 1, min, max), Number(value));
      if (typed === null || robot !== this.robot) return;
      this.slider(index).value = String(typed);  // past the end: the end of the slider
      this.moved(index);
    }

    @eventInputDelegateLight('[data-speed]')
    onSpeed(event: Event) {
      this.velocity = (event.target as HTMLInputElement).value;
      this.drawSpeed();
      this.speed(Number(this.velocity) / 100);
    }

    private drawSpeed() { this.find('[data-speed] + .value').textContent = `${(Number(this.velocity) / 100).toFixed(2)} rad/s`; }

    @eventClickDelegateLight('[data-press]')
    onPress(event: Event) { this.press((event.target as HTMLElement).closest<HTMLElement>('[data-press]')!.dataset.press as 'torque' | 'stop'); }

    @eventClickDelegateLight('[data-pose]')
    onPose(event: Event) { this.pose((event.target as HTMLElement).closest<HTMLElement>('[data-pose]')!.dataset.pose!); }

    @eventClickDelegateLight('[data-torque]')
    onTorque(event: Event) { this.torqueOf(this.index(event)); }

    @eventChangeDelegateLight('select')
    onResetOf(event: Event) { this.resetOf = (event.target as HTMLSelectElement).value; }

    @eventClickDelegateLight('[data-reset]')
    async onReset(event: Event) {
      const which = (event.target as HTMLElement).closest<HTMLElement>('[data-joint]')?.dataset.joint ?? 'all';
      this.resting.add(which);
      this.drawResets();
      await this.reset(which === 'all' ? this.resetOf : RESET_TARGETS[Number(which)]);
      this.resting.delete(which);
      if (this.firstElementChild) this.drawResets();
    }

    private drawResets() {
      for (const button of this.querySelectorAll<HTMLButtonElement>('[data-reset]')) button.disabled = this.resting.has(button.closest<HTMLElement>('[data-joint]')?.dataset.joint ?? 'all');
    }

    @eventChangeDelegateLight('[type=checkbox]')
    onServo(event: Event) {
      this.servo = (event.target as HTMLInputElement).checked;
      this.follow(this.servo);
    }

    @eventFocusinDelegateLight('[data-now]')
    onNow(event: Event) { (event.target as HTMLInputElement).select(); }

    @eventClickDelegateLight('[data-copy]')
    onCopy() { copy(this.find<HTMLInputElement>('[data-now]')); }

    // Recording: with the torque off the arm is moved by hand, and every 0.1 s its angles go into the box as a line, to be copied into a pose or an action.
    // At once or after 5 or 10 s, the time to put a hand on the arm. Pressed again while it counts or records: it stops
    record(measured: readonly number[], grip: number) {
      const { recording } = this;
      if (!recording || Date.now() - recording.last < 100) return;
      recording.last = Date.now();
      ++recording.lines;
      const joints = measured.map((value, index) => `j${index + 1} ${(value * DEG).toFixed(1).padStart(6, ' ')}`).join('  ');
      this.recorded += `${((recording.last - recording.start) / 1000).toFixed(1).padStart(5, ' ')}s  ${joints}  grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'}mm\n`;
      this.recordState = t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', recording.lines)}`);
      if (this.firstElementChild) this.drawRecording();
    }

    private drawRecording() {
      const box = this.find<HTMLTextAreaElement>('textarea');
      box.style.display = this.recorded ? '' : 'none';
      if (box.value !== this.recorded) {
        box.value = this.recorded;
        if (this.recording) box.scrollTop = box.scrollHeight;
      }
      say(this.find('[data-recording] span.muted'), this.recordState);
    }

    @eventInputDelegateLight('textarea')
    onWritten(event: Event) { this.recorded = (event.target as HTMLTextAreaElement).value; }

    private start() {
      this.countdown = null;
      this.recording = { start: Date.now(), last: 0, lines: 0 };
      this.recorded = `# arm ${new Date().toISOString()}: time (s) · joint1~4 (degrees) · gripper (mm)\n`;
      this.recordState = t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', 0)}`);
      if (this.firstElementChild) this.drawRecording();
      this.beep(2000, 150);  // the robot says: move it now
    }

    private wait(left: number) {
      this.recordState = t('srf-manipulation.manipulator.recording_in_s', left);
      if (this.firstElementChild) this.drawRecording();
      this.beep(1000, 80);
    }

    @eventClickDelegateLight('[data-record]')
    onRecord(event: Event) {
      const seconds = Number((event.target as HTMLElement).closest<HTMLElement>('[data-record]')!.dataset.record);
      if (this.recording || this.countdown) return this.onRecordStop();
      if (!seconds) return this.start();
      const countdown = { left: seconds, timer: window.setInterval(() => {
        if (--countdown.left > 0) return this.wait(countdown.left);
        clearInterval(countdown.timer);
        this.start();
      }, 1000) };
      this.countdown = countdown;
      this.wait(seconds);
    }

    @eventClickDelegateLight('[data-record-stop]')
    onRecordStop() {
      const { recording, countdown } = this;
      if (countdown) clearInterval(countdown.timer);
      if (recording) {
        this.recorded += `# end: ${recording.lines} lines (${((Date.now() - recording.start) / 1000).toFixed(1)} s)\n`;
        this.beep(1500, 100);  // twice: it has stopped
        setTimeout(() => this.beep(1500, 100), 250);
      }
      this.recordState = recording ? t('srf-manipulation.manipulator.stopped_lines', recording.lines) : t('srf-manipulation.manipulator.cancelled');
      this.countdown = this.recording = null;
      this.drawRecording();
    }

    @eventClickDelegateLight('[data-record-copy]')
    onRecordCopy() { copy(this.find<HTMLTextAreaElement>('textarea')); }

    @eventClickDelegateLight('[data-record-clear]')
    onRecordClear() {
      if (this.recording) return;
      this.recorded = '';
      this.recordState = '';
      this.drawRecording();
    }
  }

  return tagName;
};
