import { t } from 'srf-viz/i18n';
import type { MoveIt } from './MoveIt.ts';
import type { MoveItHost, Plugins } from './MoveItHost.ts';

const READ_MS = 2000;

/**
 * Choosing the planner (as the path planner of nav): the App says which there are and which is used (moveit_planner/list_plugins), and changes it at once (moveit_planner/set_plugin).
 * Every goal that names no planner uses it. The plugins differ between Apps, so only the reference is asked
 */
export class PlannerChoice {
  private turn = 0;  // a late answer to an older question is dropped
  private timer = 0;

  constructor(private readonly host: MoveItHost, private readonly panel: MoveIt, private readonly changed: () => void) {}

  /** what another page changed is seen too, while the panel is shown */
  start() { this.timer = this.host.window.setInterval(() => void this.read(), READ_MS); }
  stop() { this.host.window.clearInterval(this.timer); }

  async read() {
    const mine = ++this.turn;
    let answer: Plugins = {}, problem = '';
    try { answer = await this.host.callService('moveit/list_plugins'); } catch (error) { problem = (error as Error).message; }
    if (mine !== this.turn) return;
    const { available = [], current = '' } = answer;
    this.panel.planners(available.map((item) => item.type), current, problem ? t('srf-manipulation.moveit.cannot_read', problem) : t(available.find((item) => item.type === current)?.description ?? ''));
  }

  async choose(plugin: string) {
    const { host, panel } = this;
    ++this.turn;
    panel.plannersOff();
    host.noteReferenceOnly(t('srf-manipulation.moveit.planner'));
    try {
      const answer = await host.callService('moveit/set_plugin', { plugin });
      if (!answer.ok) throw new Error(answer.error);
      this.changed();
    } catch (error) {
      host.toast(t('srf-manipulation.moveit.not_switched', (error as Error).message));
    }
    void this.read();
  }
}
