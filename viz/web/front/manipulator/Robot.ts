import type { ManipulatorHost } from './ManipulatorHost.ts';

/** The App whose arm this is: the reference */
export class Robot {
  app: string;
  /** how often another one was chosen: an answer that comes later is not for it */
  turn = 0;

  constructor(private readonly host: ManipulatorHost, private readonly changed: () => void) { this.app = host.reference(); }

  /** looked at each time something is heard or sent, so nothing meant for the one before goes to the new one */
  follow() {
    if (this.app === this.host.reference()) return;
    this.app = this.host.reference();
    ++this.turn;
    this.changed();
  }
}
