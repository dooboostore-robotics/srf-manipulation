export const RELEASE_TORQUE = '0', HOLD_TORQUE = '1';  // hardware/e_stop_level: srf_engine::hardware::EStop. '' = off
export type EStopLevel = '' | typeof RELEASE_TORQUE | typeof HOLD_TORQUE;

const SILENT_MS = 2000;

/** The E-STOP of the robot as it tells it, every 0.5 s. Silence: not known, so the buttons are free again. It is the robot that refuses */
export class EStop {
  level: EStopLevel = '';
  private timer = 0;

  constructor(private readonly window: Window, private readonly changed: () => void) {}

  hear(level: EStopLevel) {
    this.window.clearTimeout(this.timer);
    this.timer = this.window.setTimeout(() => this.set(''), SILENT_MS);
    this.set(level);
  }

  forget() {
    this.window.clearTimeout(this.timer);
    this.set('');
  }

  private set(level: EStopLevel) {
    if (level === this.level) return;
    this.level = level;
    this.changed();
  }
}
