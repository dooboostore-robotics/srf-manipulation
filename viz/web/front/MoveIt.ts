// <srf-moveit>: the target in numbers, the planner and the buttons of the MoveIt panel. It only says what was changed and pressed: what is sent is in moveit_panel.ts
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventInputDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { element, numberDialog, setLevel } from 'srf-viz/util';
import { poseButtons, type Options } from './move_group.ts';

const FIELDS = { x: ['X', 0.0001], y: ['Y', 0.0001], z: ['Z', 0.0001], roll: [t('srf-manipulation.moveit.roll'), 0.01], pitch: [t('srf-manipulation.moveit.pitch'), 0.01], yaw: [t('srf-manipulation.moveit.yaw'), 0.01], tolerance: [t('srf-manipulation.moveit.pitch_3'), 1], grip: [t('srf-manipulation.moveit.grip'), 0.1], speed: [t('srf-manipulation.moveit.speed'), 0.1] } as const;
const MODES = { xy: 'XY', z: 'Z', pitch: t('srf-manipulation.moveit.pitch'), grip: t('srf-manipulation.moveit.grip') } as const;
export type Field = keyof typeof FIELDS;
export type Pressed = 'current' | 'plan' | 'execute' | 'cancel' | 'look' | 'look-stop';

export interface MoveIt extends HTMLElement {
  /** m, degrees, the grip mm: as they stand on the buttons */
  readonly values: Readonly<Record<Field, string>>;
  set(field: Field, value: string): void;
  cartesian: boolean;
  /** draw the reachable space */
  workspace: boolean;
  /** the tip turns any way, so roll and yaw are chosen too: an arm that does not have 4 joints. The reachable space is only known of one with 4 */
  free: boolean;
  /** what a drag of the target changes */
  mode: keyof typeof MODES;
  /** '' = the default of the robot */
  controller: string;
  /** set before the element is on the page */
  titles: Options;

  press(what: Pressed): void;
  pose(name: string): void;
  /** a value was typed, or the grip slider moved */
  edited(field: Field): void;
  /** one of the two boxes */
  checked(which: 'cartesian' | 'workspace'): void;
  choosePlanner(type: string): void;
  chooseController(name: string): void;
  scrub(index: number): void;

  /** the line of the last goal */
  tell(text: SrfViz.Said, level?: string): void;
  /** does that line hold this text? */
  tells(text: string): boolean;
  /** the line of the arm */
  arm(text: SrfViz.Said, level: string): void;
  /** the types to choose from, the one in use, what it is (or why there is none) */
  planners(types: readonly string[], current: string, note: SrfViz.Said): void;
  plannersOff(): void;
  controllers(names: readonly string[], chosen: string): void;
  poses(names: readonly string[], lookAround: boolean): void;
  /** a goal is carried out: no other one is taken */
  busy(on: boolean): void;
  trajectory(points: number, index: number, off: boolean): void;
  /** the App whose values these are */
  robot: string;
  readonly visible: boolean;
}

export default (w: Window) => {
  const tagName = 'srf-moveit';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class MoveItImpl extends w.HTMLElement implements MoveIt {
    values: Record<Field, string> = { x: '0.334', y: '0', z: '0.318', roll: '0', pitch: '0', yaw: '0', tolerance: '0', grip: '0', speed: '1' };
    cartesian = true;
    workspace = true;
    private turns = false;
    mode: keyof typeof MODES = 'xy';
    controller = '';
    titles: Options = {};
    robot = '';
    press!: MoveIt['press'];
    pose!: MoveIt['pose'];
    edited!: MoveIt['edited'];
    checked!: MoveIt['checked'];
    choosePlanner!: MoveIt['choosePlanner'];
    chooseController!: MoveIt['chooseController'];
    scrub!: MoveIt['scrub'];
    private lines: Record<'status' | 'arm', [SrfViz.Said, string]> = { status: ['-', ''], arm: ['-', ''] };
    private types: readonly string[] = [];
    private current = '';
    private note: SrfViz.Said = '';
    private noPlanner = false;
    private controllerNames: readonly string[] = [];
    private names: readonly string[] = [];
    private lookAround = false;
    private executing = false;
    private path = { points: 0, index: 0, off: true };
    private ask!: ReturnType<typeof numberDialog>;

    @onConnectedBody
    render() {
      const button = (what: Pressed, label: SrfViz.Said, className = '') => `<button type="button" data-press="${what}" class="${className}">${label}</button>`;
      const line = (name: string, label: SrfViz.Said) => `<div class="field"><label>${label}</label><div class="value" data-line="${name}"></div></div>`;
      const check = (name: string, label: SrfViz.Said) => `<label class="moveit-check"><input type="checkbox" data-check="${name}"><span>${label}</span></label>`;
      return `
        <style>
          srf-moveit { display: contents; }
          srf-moveit [data-note] { font-size: 11px; line-height: 1.4; }
          srf-moveit [data-look] > span { grid-column: 1 / -1; flex-basis: 100%; }  /* a line below the buttons: beside them they would grow with it */
        </style>
        ${line('status', t('srf-manipulation.moveit.status'))}
        ${line('arm', t('srf-manipulation.common.arm'))}
        <div class="moveit-grid">
          ${Object.entries(FIELDS).map(([name, [label]]) => `<div class="moveit-field"><label>${label}</label><button type="button" class="value-button" data-field="${name}"></button></div>`).join('')}
          <div class="moveit-field"><label>${t('srf-manipulation.moveit.planner')}</label><select class="value-button" data-planner></select><div class="muted" data-note></div></div>
          <div class="moveit-field"><label>${t('srf-manipulation.moveit.controller')}</label><select class="value-button" data-controller></select></div>
          ${check('cartesian', t('srf-manipulation.moveit.straight_line_cartesian'))}
          ${check('workspace', t('srf-manipulation.moveit.reachable_space'))}
        </div>
        <div class="field"><label>${t('srf-manipulation.moveit.grip')}</label><input type="range" min="0" max="27" step="0.1" data-grip><div class="moveit-grip-visual"><span class="jaw"></span><span class="jaw"></span></div><div class="moveit-grip-value"></div></div>
        <div class="btn-row">${Object.entries(MODES).map(([mode, label]) => `<button type="button" data-mode="${mode}">${label}</button>`).join('')}</div>
        <div class="muted">${t('srf-manipulation.moveit.choose_what_a_drag_of')}</div>
        <div class="btn-row" data-poses></div>
        <div class="btn-row" data-look>${button('look', t('srf-manipulation.moveit.look_around_the_arm'))}${button('look-stop', t('srf-manipulation.common.stop'), 'danger')}<span class="muted">${t('srf-manipulation.moveit.the_arm_passes_places_it')}</span></div>
        <div class="btn-row">${button('current', t('srf-manipulation.moveit.current_pose'))}${button('plan', t('srf-manipulation.moveit.plan_motion'))}${button('execute', t('srf-manipulation.moveit.execute'), 'primary')}${button('cancel', t('srf-manipulation.moveit.cancel'), 'danger')}</div>
        <div class="field"><label>${t('srf-manipulation.moveit.trajectory')}</label><input type="range" min="0" data-scrub></div>
      `;
    }

    private find<E extends Element = HTMLElement>(selector: string) { return this.querySelector<E>(selector)!; }

    /** also what was shown before there was a body */
    @onConnectedAfter
    fill() {
      this.ask = numberDialog(this);
      this.drawLine('status');
      this.drawLine('arm');
      for (const field of Object.keys(FIELDS) as Field[]) {
        say(this.find(`[data-field=${field}]`), t('srf-manipulation.moveit.click_to_change_it'), 'title');
        this.set(field, this.values[field]);
      }
      say(this.find('[data-field=tolerance]').parentElement!, t('srf-manipulation.moveit.may_tilt_this_much_from'), 'title');
      say(this.find('[data-press=look]'), t('srf-manipulation.moveit.looks_around_with_the_wrist'), 'title');
      this.find<HTMLInputElement>('[data-check=cartesian]').checked = this.cartesian;
      this.find<HTMLInputElement>('[data-check=workspace]').checked = this.workspace;
      this.drawFree();
      this.drawTypes();
      this.drawPlanner();
      this.drawControllers();
      this.drawMode();
      this.drawPoses();
      this.drawPath();
    }

    get free() { return this.turns; }
    set free(on: boolean) {
      if (on === this.turns) return;
      this.turns = on;
      if (this.firstElementChild) this.drawFree();
    }

    private drawFree() {
      for (const field of ['roll', 'yaw']) this.find(`[data-field=${field}]`).parentElement!.style.display = this.turns ? '' : 'none';
      this.find('[data-check=workspace]').parentElement!.style.display = this.turns ? 'none' : '';
    }

    get visible() { return Boolean(this.querySelector<HTMLElement>('.moveit-grid')?.offsetParent); }

    set(field: Field, value: string) {
      this.values[field] = value;
      if (!this.firstElementChild) return;
      this.find(`[data-field=${field}]`).textContent = value;
      if (field !== 'grip') return;
      const mm = Number.isFinite(Number(value)) ? Number(value) : 0;
      this.find('.moveit-grip-value').textContent = `${mm.toFixed(1)} mm`;
      this.find<HTMLInputElement>('[data-grip]').value = value;
      this.find('.moveit-grip-visual').style.setProperty('--grip-gap', `${2 + Math.max(0, mm) * 0.8}px`);
    }

    tell(text: SrfViz.Said, level = '') {
      this.lines.status = [text, level];
      this.drawLine('status');
    }

    tells(text: string) { return String(this.querySelector('[data-line=status]')?.textContent).includes(text); }

    arm(text: SrfViz.Said, level: string) {
      this.lines.arm = [text, level];
      this.drawLine('arm');
    }

    private drawLine(name: 'status' | 'arm') { if (this.firstElementChild) setLevel(this.find(`[data-line=${name}]`), ...this.lines[name]); }

    planners(types: readonly string[], current: string, note: SrfViz.Said) {
      const same = JSON.stringify(types) === JSON.stringify(this.types);  // the same list is left alone: an open one would close
      Object.assign(this, { types, current, note, noPlanner: !types.length });
      if (!this.firstElementChild) return;
      if (!same) this.drawTypes();
      this.drawPlanner();
    }

    plannersOff() {
      this.noPlanner = true;
      if (this.firstElementChild) this.drawPlanner();
    }

    private drawTypes() { this.find('[data-planner]').replaceChildren(...this.types.map((type) => new Option(type.replace(/^.*\//, ''), type))); }

    private drawPlanner() {
      const select = this.find<HTMLSelectElement>('[data-planner]');
      select.value = this.current;
      select.disabled = this.noPlanner;
      say(this.find('[data-note]'), this.note);
    }

    controllers(names: readonly string[], chosen: string) {
      this.controllerNames = names;
      this.controller = names.includes(chosen) ? chosen : '';
      if (this.firstElementChild) this.drawControllers();
    }

    private drawControllers() {
      const select = this.find<HTMLSelectElement>('[data-controller]');
      select.replaceChildren(...['', ...this.controllerNames].map((name) => {
        const option = element('option');
        option.value = name;
        return say(option, name ? name.replace(/^.*\//, '') : t('srf-manipulation.common.default'));
      }));
      select.value = this.controller;
    }

    poses(names: readonly string[], lookAround: boolean) {
      this.names = names;
      this.lookAround = lookAround;
      if (this.firstElementChild) this.drawPoses();
    }

    private drawPoses() {
      this.find('[data-poses]').replaceChildren(...poseButtons(this.names, this.titles));
      this.find('[data-look]').style.display = this.lookAround ? '' : 'none';
      this.drawBusy();
    }

    busy(on: boolean) {
      this.executing = on;
      if (this.firstElementChild) this.drawBusy();
    }

    private drawBusy() { for (const button of this.querySelectorAll<HTMLButtonElement>('[data-press=plan], [data-press=execute], [data-pose]')) button.disabled = this.executing; }

    trajectory(points: number, index: number, off: boolean) {
      this.path = { points, index, off };
      if (this.firstElementChild) this.drawPath();
    }

    private drawPath() {
      const { points, index, off } = this.path, slider = this.find<HTMLInputElement>('[data-scrub]');
      slider.max = String(Math.max(0, points - 1));
      slider.value = String(Math.min(index, Number(slider.max)));
      slider.disabled = off;
    }

    private drawMode() { for (const button of this.querySelectorAll<HTMLElement>('[data-mode]')) button.className = button.dataset.mode === this.mode ? 'primary' : ''; }

    private pressed(event: Event, name: string) { return (event.target as HTMLElement).closest<HTMLElement>(`[data-${name}]`)!.dataset[name]!; }

    @eventClickDelegateLight('[data-press]')
    onPress(event: Event) { this.press(this.pressed(event, 'press') as Pressed); }

    @eventClickDelegateLight('[data-pose]')
    onPose(event: Event) { this.pose(this.pressed(event, 'pose')); }

    @eventClickDelegateLight('[data-mode]')
    onMode(event: Event) {
      this.mode = this.pressed(event, 'mode') as keyof typeof MODES;
      this.drawMode();
    }

    @eventClickDelegateLight('[data-field]')
    async onField(event: Event) {
      const field = this.pressed(event, 'field') as Field, [label, step] = FIELDS[field], value = this.values[field], { robot } = this;
      const answer = this.ask(label, value), dialog = this.find('dialog');
      dialog.querySelector('input')!.step = String(step);
      say(dialog.querySelector<HTMLElement>('.edit-current')!, t('srf-manipulation.moveit.now', value));
      say(dialog.querySelector<HTMLElement>('label > span')!, t('srf-manipulation.moveit.new_value'));
      const next = await answer;
      if (next === null || robot !== this.robot) return;
      this.set(field, String(next));
      this.edited(field);
    }

    @eventInputDelegateLight('[data-grip]')
    onGrip(event: Event) {
      this.set('grip', (event.target as HTMLInputElement).value);
      this.edited('grip');
    }

    @eventInputDelegateLight('[data-scrub]')
    onScrub(event: Event) { this.scrub(Number((event.target as HTMLInputElement).value)); }

    @eventChangeDelegateLight('[data-check]')
    onCheck(event: Event) {
      const box = event.target as HTMLInputElement, which = box.dataset.check as 'cartesian' | 'workspace';
      this[which] = box.checked;
      this.checked(which);
    }

    @eventChangeDelegateLight('[data-planner]')
    onPlanner(event: Event) {
      this.current = (event.target as HTMLSelectElement).value;
      this.choosePlanner(this.current);
    }

    @eventChangeDelegateLight('[data-controller]')
    onController(event: Event) {
      this.controller = (event.target as HTMLSelectElement).value;
      this.chooseController(this.controller);
    }
  }

  return tagName;
};
