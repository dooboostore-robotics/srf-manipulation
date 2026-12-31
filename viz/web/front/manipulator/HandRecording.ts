import { t } from 'srf-viz/i18n';
import { DEG } from './joints.ts';

const LINE_MS = 100;

/**
 * With the torque off the arm is moved by hand, and every 0.1 s its angles go into the text as a line, to be copied into a pose or an action.
 * At once or after some seconds, the time to put a hand on the arm. Pressed again while it counts or records: it stops
 */
export class HandRecording {
  text = '';
  state: SrfViz.Said = '';
  private recording: { start: number; last: number; lines: number } | null = null;
  private countdown: { left: number; timer: number } | null = null;

  constructor(private readonly window: Window, private readonly beep: (frequency: number, ms: number) => void, private readonly changed: () => void) {}

  get running() { return this.recording !== null; }

  /** where the arm is, one message each */
  hear(measured: readonly number[], grip: number) {
    const { recording } = this;
    if (!recording || Date.now() - recording.last < LINE_MS) return;
    recording.last = Date.now();
    ++recording.lines;
    const joints = measured.map((value, index) => `j${index + 1} ${(value * DEG).toFixed(1).padStart(6, ' ')}`).join('  ');
    this.text += `${((recording.last - recording.start) / 1000).toFixed(1).padStart(5, ' ')}s  ${joints}  grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'}mm\n`;
    this.state = t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', recording.lines)}`);
    this.changed();
  }

  press(seconds: number) {
    if (this.recording || this.countdown) return this.stop();
    if (!seconds) return this.start();
    const countdown = { left: seconds, timer: this.window.setInterval(() => {
      if (--countdown.left > 0) return this.wait(countdown.left);
      this.window.clearInterval(countdown.timer);
      this.start();
    }, 1000) };
    this.countdown = countdown;
    this.wait(seconds);
  }

  private wait(left: number) {
    this.state = t('srf-manipulation.manipulator.recording_in_s', left);
    this.changed();
    this.beep(1000, 80);
  }

  private start() {
    this.countdown = null;
    this.recording = { start: Date.now(), last: 0, lines: 0 };
    this.text = `# arm ${new Date().toISOString()}: time (s) · joint1~4 (degrees) · gripper (mm)\n`;
    this.state = t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', 0)}`);
    this.changed();
    this.beep(2000, 150);  // the robot says: move it now
  }

  stop() {
    const { recording, countdown } = this;
    if (countdown) this.window.clearInterval(countdown.timer);
    if (recording) {
      this.text += `# end: ${recording.lines} lines (${((Date.now() - recording.start) / 1000).toFixed(1)} s)\n`;
      this.beep(1500, 100);  // twice: it has stopped
      this.window.setTimeout(() => this.beep(1500, 100), 250);
    }
    this.state = recording ? t('srf-manipulation.manipulator.stopped_lines', recording.lines) : t('srf-manipulation.manipulator.cancelled');
    this.countdown = this.recording = null;
    this.changed();
  }

  clear() {
    if (this.recording) return;
    this.text = '';
    this.state = '';
    this.changed();
  }
}
