import { t } from 'srf-viz/i18n';
import type { Joint } from './joints.ts';

const FAULTS = [[1, 'srf-manipulation.manipulator.voltage'], [4, 'srf-manipulation.manipulator.too_hot'], [8, 'srf-manipulation.manipulator.encoder'], [16, 'srf-manipulation.manipulator.electric_shock'], [32, 'srf-manipulation.manipulator.overload']] as const;  // the hardware error bits of a Dynamixel

/** What the motors say of themselves (arm_status): err= and temp=, joint1~4 and the gripper */
export class Motors {
  private readonly faults: SrfViz.Said[] = ['', '', '', '', ''];
  private readonly celsius: number[] = [];

  of(index: number): Pick<Joint, 'celsius' | 'fault'> { return { celsius: this.celsius[index], fault: this.faults[index] }; }

  /** → the errors as the robot wrote them, '' = none */
  hear(text: string) {
    const error = /err=([^;]+)/.exec(text)?.[1], temperatures = /temp=([^;]+)/.exec(text)?.[1].split(',').map(Number) ?? [];
    for (let index = 0; index < 5; ++index) {
      this.celsius[index] = temperatures[index];
      const bits = Number(error?.split(',')[index]);  // x: not known, just switched on
      const names: string[] = Number.isFinite(bits) ? FAULTS.filter(([bit]) => bits & bit).map(([, name]) => name) : [];
      if (this.celsius[index] >= 70) names.push(`${this.celsius[index]}°C`);  // the limit of an XM430 is 80 °C
      this.faults[index] = names.length ? t((tr) => names.map((name) => tr(name)).join(' · ')) : '';
    }
    return error && !/^[0x](,[0x])*$/.test(error) ? error : '';
  }
}
