import type { Point } from './view/geometry.ts';

/** What the target follows now. The panel (numbers) and the tab (handle) share it */
export class Target {
  /** the tip of the arm: the first target is where it is now, not an old one that the App still has */
  follow = true;
  dragging = false;
  /** dragged, until the App has the new target (holdKey = the one before) */
  hold = false;
  holdKey = '';
  /** when it was edited last (performance.now) */
  at = 0;
  /** roll, pitch, yaw of the tip now (degrees) */
  turned: readonly number[] = [0, 0, 0];
  /** the tip now */
  tcp: Point | null = null;
  /** boxes the hand may touch */
  touch: number[][] = [];

  /** back to the tip of the arm */
  letGo() {
    this.follow = true;
    this.hold = false;
    this.at = 0;
  }
}
