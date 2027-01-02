// The arm panels in a real Chrome, with two played Apps: node test_web.mjs <srf_manipulation_viz_web_viewer> <srf-viz>
// What the page sends to the arm, and when it stops: Stop arm, the E-STOP, a refused torque, another reference. Nothing leaves the page
import assert from 'node:assert/strict';
import { pathToFileURL } from 'node:url';

const { hasChrome, open, sleep } = await import(pathToFileURL(process.argv[3] + '/tests/web/browser.mjs'));
const { gateway } = await import(pathToFileURL(process.argv[3] + '/tests/web/gateway.mjs'));
if (!hasChrome()) { console.log('skipped: no Chrome'); process.exit(77); }
const A = 'robot_a#aaaaaaaaaaaaaaaa', B = 'robot_b#bbbbbbbbbbbbbbbb';
const TEXTS = { en: { refused: 'torque not changed: motor 2 is hot', off: 'Torque off', on: 'Torque on' }, ko: { refused: '토크를 바꾸지 못했다: motor 2 is hot', off: '토크 꺼짐', on: '토크 켜짐' } };
const PAGE = `{
  Object.assign(globalThis, { star: '${A}', sent: [], asked: [], toasts: [], refuse: '', slow: 0, elsewhere: '', over: undefined });
  const { host, state } = srfViz;
  const topics = document.querySelector('#app').simpleApplication.sim(Symbol.for('TopicService'));
  globalThis.feed = (topic, message) => topics.arrived(topic, star, message);
  globalThis.joints = (...degrees) => feed('joint_states', { names: ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'], positions: [...degrees.map((d) => d * Math.PI / 180), 0.01], efforts: [] });
  globalThis.slide = (index, value) => { const slider = document.querySelector(\`srf-manipulation-manipulator [data-joint="\${index}"] > input\`); slider.value = value; slider.dispatchEvent(new Event('input', { bubbles: true })); };
  globalThis.look = (app) => { star = app; topics.references.next(app); };
  globalThis.press = (what) => document.querySelector(what).click();
  const answer = async (method, app, params) => {
    asked.push([method, app, params]);
    const said = refuse;
    await new Promise((ok) => setTimeout(ok, slow));
    if (method === 'moveit/cancel' && elsewhere) return { ok: false, app: elsewhere };
    return method.startsWith('arm/set_torque') && said ? { success: false, message: said } : { success: true, ok: true, accepted: true, goal_id: 'goal of ' + app, message: 'done' };
  };
  host.reference = () => star;
  host.callService = (method, params, { app = star } = {}) => answer(method, app, params);
  host.sendGoal = async (action, goal, { app }) => ({ ...await answer(action, app, goal), result: over ? new Promise((ok) => { over = ok; }) : Promise.resolve({}) });
  host.cancelGoal = (action, params, { app }) => answer(action, app, params);
  host.stopArm = () => answer('arm/stop', star);
  host.resetArm = (target) => answer('arm/reset', star, { target });
  host.toast = (text) => toasts.push(typeof text === 'string' ? text : text.in[document.documentElement.lang] ?? text.in.en);
  host.publishJointState = (topic, names, positions) => { sent.push([topic, star, names, positions]); return true; };
  host.getParameters = async (node) => ({ values: node === 'moveit_planner' ? { pose_names: ['home'] } : {} });
} 0`;
/** the ways to leave the window; each gives the way back */
const leaving = {
  nothing: () => {},
  'another window': async ({ evaluate }) => void await evaluate("window.dispatchEvent(new Event('blur')); 0"),
  'another tab': async ({ send }) => {
    const { targetId } = await send('Target.createTarget', { url: 'about:blank' });
    await sleep(200);
    return async () => { await send('Target.closeTarget', { targetId }); await send('Page.bringToFront'); await sleep(200); };
  },
};
const server = await gateway(process.argv[2]);
try {
  for (const [lang, text] of Object.entries(TEXTS)) {
    const page = await open(`${server.url}?debug&lang=${lang}`);
    const { evaluate } = page;
    const until = async (is) => { for (let i = 0; i < 100; ++i) { if (await evaluate(is).catch(() => false)) return; await sleep(100); } assert.fail('never: ' + is); };
    const take = async () => evaluate('sent.splice(0)'), asked = async () => evaluate("asked.splice(0).filter(([method]) => !method.startsWith('moveit/list'))");
    /** what still goes out from now on */
    const later = async () => { await evaluate('sent.length = 0; 0'); await sleep(400); return take(); };
    const read = (selector) => evaluate(`(() => { const node = document.querySelector('${selector}'); return (node.querySelector('[lang=${lang}]') ?? node).textContent; })()`);  // the tab may be a hidden one: no innerText
    const label = () => read('srf-manipulation-manipulator [data-press=torque]');
    const go = async (name = 'arm_joint_command') => { await sleep(200); const out = await take(); assert.ok(out.length > 1 && out.every(([topic]) => topic === name), 'the arm moves: ' + JSON.stringify(out[0])); return out; };
    await until('Boolean(globalThis.srfViz?.host.plugin("moveit") && srfViz.host.plugin("manipulator"))');
    await evaluate("for (const name of ['moveit', 'manipulator']) srfViz.host.plugin(name).activate(); 0");  // a panel is made when it is first shown
    await until("Boolean(document.querySelector('srf-manipulation-manipulator [data-joint] > input') && document.querySelector('srf-manipulation-moveit [data-press]'))");
    await evaluate(PAGE);

    // before the robot has said where its arm is, nothing goes there
    await evaluate('slide(0, 60); 0');
    assert.deepEqual(await later(), []);
    await evaluate("joints(10, 20, 30, 40); feed('moveit_state', { data: 'points=0' }); slide(0, 60); 0");
    assert.deepEqual((await go())[0][2], ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']);
    assert.ok((await evaluate('asked')).some(([method]) => method === 'moveit/cancel'), 'the hand ends what MoveIt does');

    // Stop arm, and with it the servo target that would go on for 8 s
    await evaluate("press('srf-manipulation-manipulator [data-press=stop]')");
    assert.deepEqual(await later(), []);
    await evaluate("joints(12, 20, 30, 40); press('srf-manipulation-manipulator [type=checkbox]'); slide(0, 60); 0");
    await go('arm_servo/joint_target');
    await evaluate("press('srf-manipulation-manipulator [data-press=stop]')");
    assert.deepEqual(await later(), [], 'servo');
    for (const way of ["press('srf-manipulation-manipulator [data-reset]')", "press('srf-manipulation-manipulator [data-pose=home]')", "press('srf-manipulation-manipulator [data-press=torque]')"]) {
      await evaluate("joints(12, 20, 30, 40); slide(0, 60); 0");
      await go('arm_servo/joint_target');
      await evaluate(way);
      assert.deepEqual(await later(), [], way);
    }

    // The E-STOP, without torque ('0') and with it ('1'): what was going out ends, a slider does nothing, and after the reset nothing goes on
    for (const [topic, level] of [['arm_servo/joint_target', '0'], ['arm_joint_command', '0'], ['arm_joint_command', '1']]) {
      await evaluate("joints(12, 20, 30, 40); slide(0, 60); 0");
      await go(topic);
      await evaluate(`feed('hardware/e_stop_level', { data: '${level}' }); 0`);
      assert.deepEqual(await later(), [], `E-STOP ${level}`);
      assert.equal(await label(), level === '0' ? text.off : text.on);  // the E-STOP has taken the torque
      assert.ok(await evaluate("document.querySelector('srf-manipulation-manipulator [data-press=torque]').disabled"));
      await evaluate("joints(12, 20, 30, 40); slide(1, 50); 0");
      assert.deepEqual(await later(), [], 'a slider while it is on');
      await evaluate(`joints(12, 20, 30, 40); feed('hardware/e_stop_level', { data: '' }); joints(12, 20, 30, 40); 0`);
      assert.deepEqual(await later(), [], 'after the reset');
      if (topic.includes('servo')) await evaluate("press('srf-manipulation-manipulator [type=checkbox]')");
    }
    // a pose that waits for the torque when the E-STOP comes is not sent
    await sleep(2100);  // the reset of above switches the torque on
    await asked();
    await evaluate("slow = 200; joints(12, 20, 30, 40); press('srf-manipulation-manipulator [data-pose=home]'); feed('hardware/e_stop_level', { data: '0' }); 0");
    await sleep(600);
    assert.deepEqual((await asked()).map(([method]) => method), ['arm/set_torque']);
    await evaluate("slow = 0; feed('hardware/e_stop_level', { data: '' }); 0");

    // torque that is refused: the reason, the button as it was, and no motion
    await evaluate("joints(12, 20, 30, 40); press('srf-manipulation-manipulator [data-press=torque]')");
    assert.equal(await label(), text.off);
    await evaluate("refuse = 'motor 2 is hot'; toasts.length = 0; press('srf-manipulation-manipulator [data-press=torque]')");
    await sleep(100);
    assert.deepEqual([await label(), await evaluate('toasts')], [text.off, [text.refused]]);
    await evaluate('joints(12, 20, 30, 40); slide(0, 60); 0');
    await sleep(100);
    assert.deepEqual([await later(), await label()], [[], text.off]);
    await asked();
    for (const [panel, line] of [['srf-manipulation-manipulator', '[data-status]'], ['srf-manipulation-moveit', '[data-line=status]']]) {
      await evaluate(`joints(12, 20, 30, 40); press('${panel} [data-pose=home]')`);
      await sleep(100);
      assert.deepEqual((await asked()).map(([method]) => method), ['arm/set_torque'], panel);
      assert.equal(await read(`${panel} ${line}`), text.refused);
    }
    await evaluate("refuse = ''; press('srf-manipulation-manipulator [data-press=torque]')");
    assert.equal(await label(), text.on);

    // another reference: the angles of the one before are not for it
    for (const servo of [false, true]) {
      if (servo) await evaluate("press('srf-manipulation-manipulator [type=checkbox]')");
      await evaluate(`look('${A}'); joints(10, 20, 30, 40); slide(0, 60); 0`);
      assert.ok((await go(servo ? 'arm_servo/joint_target' : undefined)).every(([, app]) => app === A));
      await evaluate(`sent.length = 0; look('${B}'); 0`);
      await sleep(300);
      await evaluate('slide(1, 50); 0');  // before it has said where its arm is
      assert.deepEqual(await later(), [], 'nothing to the new one');
      await evaluate('joints(-10, -20, -30, -40); slide(1, -15); 0');
      const [, app, names, positions] = (await go(servo ? 'arm_servo/joint_target' : undefined))[0], at = positions.map((value) => Math.round(value * 180 / Math.PI));
      assert.deepEqual([app, at[0], at[2], at[3]], [B, -10, -30, -40], names.join());
      await evaluate("press('srf-manipulation-manipulator [data-press=stop]'); sent.length = 0; 0");  // the last one before the stop is not of the next round
    }
    // a slider that is held with the mouse while another robot is chosen, or while the arm is stopped: it moves nothing until it is taken again
    await page.evaluate("srfViz.host.plugin('manipulator').activate(); document.querySelector('srf-manipulation-manipulator [data-joint=\"0\"]').scrollIntoView({ block: 'center' }); 0");
    const mouse = (type, x, y) => page.send('Input.dispatchMouseEvent', { type, x, y, button: 'left', buttons: type === 'mouseReleased' ? 0 : 1, clickCount: 1 });
    for (const [what, happens] of Object.entries({ nothing: '', 'another robot': `look('${B}');`, 'the E-STOP and its reset': "feed('hardware/e_stop_level', { data: '1' }); feed('hardware/e_stop_level', { data: '' });" })) {
      const [x, y] = await evaluate(`look('${A}'); joints(0, 20, 30, 40); (() => { const { left, top, width, height } = document.querySelector('srf-manipulation-manipulator [data-joint="0"] > input').getBoundingClientRect(); return [left + width / 2, top + height / 2]; })()`);
      await mouse('mousePressed', x, y);
      await mouse('mouseMoved', x + 10, y);
      await go('arm_servo/joint_target');  // the servo is on since above
      await evaluate(`${happens} joints(0, 20, 30, 40); sent.length = 0; 0`);
      await mouse('mouseMoved', x + 20, y);
      await sleep(200);
      await mouse('mouseReleased', x + 20, y);
      assert.equal((await take()).length > 0, what === 'nothing', what);
      await evaluate("press('srf-manipulation-manipulator [data-press=stop]'); 0");
    }
    await evaluate(`look('${B}'); srfViz.host.plugin('moveit').activate(); 0`);
    // also without the event: the reference is looked at each time something is sent
    await evaluate(`joints(10, 20, 30, 40); slide(0, 60); star = '${A}'; 0`);
    assert.deepEqual(await later(), []);

    // what still waits when the reference changes stays with its App: the torque after a reset, a pose
    await sleep(100);
    await asked();
    await evaluate(`look('${A}'); joints(10, 20, 30, 40); press('srf-manipulation-manipulator [data-joint="1"] > [data-reset]'); look('${B}'); 0`);
    await sleep(2300);
    assert.deepEqual(await asked(), [['arm/reset', A, { target: 'joint2' }], ['arm/set_torque_joints', A, { mask: ',1,,,' }]]);
    // "Stop arm" while a pose waits for the torque, in either panel: nothing is sent after it
    for (const panel of ['srf-manipulation-manipulator', 'srf-manipulation-moveit']) {
      await evaluate(`slow = 200; look('${A}'); joints(10, 20, 30, 40); feed('moveit_state', { data: 'points=0' }); press('${panel} [data-pose=home]'); press('srf-manipulation-manipulator [data-press=stop]'); 0`);
      await sleep(600);
      assert.ok(!(await asked()).some(([method]) => method === 'moveit/send_goal'), panel);
      await evaluate('slow = 0; 0');
    }
    for (const panel of ['srf-manipulation-manipulator', 'srf-manipulation-moveit']) {
      await evaluate(`slow = 200; look('${A}'); joints(10, 20, 30, 40); feed('moveit_state', { data: 'points=0' }); press('${panel} [data-pose=home]'); look('${B}'); 0`);
      await sleep(600);
      assert.deepEqual((await asked()).map(([method, app]) => [method, app]), [['arm/set_torque', A]], panel);
      await evaluate('slow = 0; 0');
    }

    // nor does the target typed for one arm go to the other
    await evaluate(`look('${A}'); feed('moveit_state', { data: 'tcp=0.2,0,0.2;pitch=0;grip=5' }); const moveit = document.querySelector('srf-manipulation-moveit'); moveit.set('x', '0.31'); moveit.edited('x'); look('${B}'); press('srf-manipulation-moveit [data-press=execute]'); 0`);
    await sleep(400);
    assert.deepEqual(await asked(), [], 'before the arm has said where it is');
    await evaluate("feed('moveit_state', { data: 'tcp=0.12,0,0.2;pitch=0;grip=5' }); press('srf-manipulation-moveit [data-press=execute]'); 0");
    await sleep(100);
    assert.deepEqual((await asked()).map(([method, app, { x }]) => [method, app, x]), [['moveit/send_goal', B, 0.12]]);

    // an arm that does not have 4 joints turns its tip any way: roll and yaw are chosen too, in the frame of that arm
    const shows = "['roll', 'yaw', 'x'].map((field) => document.querySelector(`srf-manipulation-moveit [data-field=${field}]`).getClientRects().length > 0)";
    assert.deepEqual(await evaluate(shows), [false, false, true]);
    await evaluate("feed('moveit_state', { data: 'tcp=0.2,0.3,0.1;pitch=20;rpy=10,20,-60;frame=arm_base;grip=5' }); press('srf-manipulation-moveit [data-press=current]'); press('srf-manipulation-moveit [data-press=execute]'); 0");
    await sleep(100);
    assert.deepEqual(await evaluate(shows), [true, true, true]);
    const [, , turned] = (await asked()).findLast(([method]) => method === 'moveit/send_goal');
    assert.deepEqual([turned.roll, turned.pitch, turned.yaw, turned.frame], [10, 20, -60, 'arm_base']);
    await evaluate("feed('moveit_state', { data: 'tcp=0.12,0,0.2;pitch=0;grip=5' }); 0");
    assert.deepEqual(await evaluate(shows), [false, false, true]);

    // the handle at the tip: held without moving it changes nothing; an arrow only the place, a ring only the turn, a finger only the grip
    await evaluate(`[...document.querySelectorAll('.view-tab')].find((tab) => tab.textContent.includes('MoveIt')).click();
      globalThis.pointer = (type, x, y) => canvas.dispatchEvent(new PointerEvent(type, { pointerId: 1, button: 0, clientX: x, clientY: y, bubbles: true }));
      globalThis.grabbed = () => {  // where the handle can be taken
        const box = canvas.getBoundingClientRect();
        for (let y = box.top + 5; y < box.bottom; y += 14) for (let x = box.left + 5; x < box.right; x += 14) if (pointer('pointermove', x, y), canvas.style.cursor === 'grab') return [x, y];
      };
      globalThis.numbers = () => ['x', 'y', 'z', 'roll', 'pitch', 'yaw', 'grip'].map((field) => Number(document.querySelector('srf-manipulation-moveit').values[field])); 0`);
    for (const rpy of ['10,20,-60', '0,90,0', '-120,-35,170', '']) {
      const state = `feed('moveit_state', { data: 'tcp=0.2,0.1,0.15;pitch=20;${rpy && `rpy=${rpy};`}frame=arm_base;grip=5' });`;
      await evaluate(`${state} press('srf-manipulation-moveit [data-press=current]'); ${state} 0`);
      await sleep(200);
      const moved = await evaluate(`(() => {
        globalThis.canvas = [...document.querySelectorAll('canvas')].find((canvas) => canvas.style.touchAction === 'none' && canvas.clientWidth > 200);
        canvas.setPointerCapture = () => {};
        const box = canvas.getBoundingClientRect(), kinds = {};
        let to = 1;
        const far = (a, b) => a.map((value, i) => Math.abs(i > 2 && i < 6 ? (value - b[i] + 540) % 360 - 180 : value - b[i]) > (i < 3 ? 0.0002 : 0.03));
        for (let y = box.top + 5; y < box.bottom; y += 14) for (let x = box.left + 5; x < box.right; x += 14) {
          pointer('pointermove', x, y);
          if (canvas.style.cursor !== 'grab') continue;
          pointer('pointerdown', x, y);
          const before = numbers();
          pointer('pointermove', x, y);
          if (far(before, numbers()).some(Boolean)) kinds.still = [before, numbers()];
          pointer('pointermove', x + 6 * to, y + 4 * to);
          const changed = far(before, numbers()), kind = [changed.slice(0, 3), changed.slice(3, 6), changed.slice(6)].map((some) => Number(some.some(Boolean))).join('');
          kinds[kind] = (kinds[kind] ?? 0) + 1;
          globalThis.last = [x, y];
          pointer('pointerup', x, y);
          to = -to;
        }
        return kinds;
      })()`);
      assert.deepEqual(Object.keys(moved).filter((kind) => !['000', '100', '010', '001'].includes(kind)), [], JSON.stringify(moved));
      assert.ok(moved['100'] && moved['010'] && moved['001'], JSON.stringify(moved));
      // held while the tab is left: nothing is planned when the hand opens, and the target is the one from before the drag
      await sleep(300);
      await asked();
      const dropped = await evaluate('numbers()');
      await evaluate(`pointer('pointerdown', ...last), pointer('pointermove', last[0] + 40, last[1] + 30); srfViz.host.view('map')?.activate(); srfViz.host.view('moveit').activate(); pointer('pointerup', ...last); ${state} 0`);
      await sleep(300);
      assert.deepEqual([await asked(), await evaluate('numbers()')], [[], dropped]);
      // given up while it was dragged: the same
      await evaluate(`pointer('pointerdown', ...last), pointer('pointermove', last[0] + 40, last[1] + 30), pointer('pointercancel', ...last); ${state} 0`);
      assert.deepEqual(await evaluate('numbers()'), dropped);
      // let go and taken again at once: what is planned is where it is let go at last
      await sleep(200);
      await evaluate(`last = grabbed(); pointer('pointerdown', ...last), pointer('pointerup', ...last), pointer('pointerdown', ...last), pointer('pointermove', last[0] + 6, last[1] + 4); 0`);
      await sleep(300);
      assert.deepEqual(await asked(), []);
      await evaluate("pointer('pointerup', last[0] + 6, last[1] + 4); 0");
      await sleep(300);
      assert.deepEqual((await asked()).filter(([method]) => method === 'moveit/send_goal').length, 1);
      await evaluate(`press('srf-manipulation-moveit [data-press=current]'); ${state} 0`);
      // held with the mouse while the window is left: nothing is planned when the hand opens, and Execute, also before the arm says where it is, has the target from before the drag
      await evaluate('delete canvas.setPointerCapture; 0');
      for (const [what, leave, typed] of Object.entries(leaving).flatMap(([what, leave]) => ['', '0.25'].map((typed) => [what, leave, typed]))) {
        if (typed) await evaluate(`{ const moveit = document.querySelector('srf-manipulation-moveit'); moveit.set('x', '${typed}'); moveit.edited('x'); } 0`);
        await sleep(300);
        await asked();
        const target = await evaluate('numbers()');
        const [x, y] = await evaluate('grabbed()');
        await mouse('mousePressed', x, y);
        await mouse('mouseMoved', x + 40, y + 30);
        const back = await leave(page);
        await mouse('mouseReleased', x + 40, y + 30);
        await sleep(300);
        assert.deepEqual([(await asked()).map(([method]) => method), await evaluate('String(numbers())') === String(target)], what === 'nothing' ? [['moveit/send_goal'], false] : [[], true], what);
        if (what !== 'nothing') {
          await evaluate("press('srf-manipulation-moveit [data-press=execute]'); 0");
          await sleep(100);
          const { x, y, z, pitch, grip, plan_only } = (await asked()).find(([method]) => method === 'moveit/send_goal')[2];
          assert.deepEqual([x, y, z, pitch, grip, plan_only], [...[0, 1, 2, 4, 6].map((i) => target[i]), false], what);
        }
        await back?.();
        await evaluate(`${state} press('srf-manipulation-moveit [data-press=current]'); ${state} 0`);
      }
    }

    // Cancel is for the goal of this panel while it is on its way, then for the last one of any panel (no number). The last one is at another robot: said
    const cancelled = async () => { await asked(); await evaluate("press('srf-manipulation-moveit [data-press=cancel]'); 0"); await sleep(100); return (await asked()).filter(([method]) => method === 'moveit/cancel').map(([, app, { goal_id }]) => [app, goal_id]); };
    await evaluate(`over = () => {}; look('${A}'); joints(10, 20, 30, 40); feed('moveit_state', { data: 'tcp=0.2,0.1,0.15;pitch=20;frame=arm_base;grip=5' }); press('srf-manipulation-moveit [data-press=execute]'); 0`);
    await sleep(300);
    assert.deepEqual(await cancelled(), [[A, 'goal of ' + A]]);
    await evaluate('over({}); over = undefined; 0');
    assert.deepEqual(await cancelled(), [[A, '']]);
    await evaluate(`elsewhere = '${B}'; 0`);
    assert.deepEqual(await cancelled(), [[A, '']]);
    assert.match(await read('srf-manipulation-moveit [data-line=status]'), /robot_b#bbbbbb/);
    await evaluate("elsewhere = ''; 0");

    // off the page and on it again: the same as before
    const shown = "[...document.querySelectorAll('srf-manipulation-manipulator input, srf-manipulation-manipulator button, srf-manipulation-moveit input, srf-manipulation-moveit button, srf-manipulation-moveit select')].map((node) => [node.value, node.checked, node.className, node.disabled, node.textContent])";
    await evaluate("joints(5, 6, 7, 8); const speed = document.querySelector('[data-speed]'); speed.value = 60; speed.dispatchEvent(new Event('input', { bubbles: true })); 0");
    const before = await evaluate(shown);
    await evaluate("for (const panel of document.querySelectorAll('srf-manipulation-manipulator, srf-manipulation-moveit')) { const body = panel.parentNode; panel.remove(); body.append(panel); } 0");
    await sleep(500);
    assert.deepEqual(await evaluate(shown), before);
    assert.deepEqual(page.troubles, []);
    await page.close();
  }
} finally {
  await server.stop();
}
