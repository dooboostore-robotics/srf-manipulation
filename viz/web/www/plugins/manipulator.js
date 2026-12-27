import { say, t } from '../i18n.js';
import { button, buttonRow, row, setLevel, select, numberDialog } from './util.js';
import { goalError, onMoveGroup, poseButtons } from './move_group.js';

const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;
const NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'];
const RANGES = [[-180, 180], [-180, 180], [-180, 180], [-180, 180]];  // 로봇이 답하기 전까지. 진짜 한계는 moveit_planner 의 lower_limits · upper_limits

// entry.options (App 이 준다, ManipulatorWebOptions): command_topic 손 조작이 나갈 토픽 · joint_torque 관절마다 토크 단추 · arm_servo servo 칸 · pose.<이름> 단추 글
export function init(host, entry = {}) {
  const options = entry.options || {};
  let robot = null;  // onMoveGroup 이 읽은 것
  const body = host.addPanel(t('srf-manipulation.manipulator.manipulator'));
  const openNumber = numberDialog(body);  // 값 숫자를 누르면 정확한 값을 넣는다
  const status = row(body, t('srf-manipulation.common.arm'));
  status.classList.add('nowrap');
  // 지금 값 (복사용): 도 · rad (manipulator.json joints 꼴) · 그리퍼 — 누르고 있는 동안은 안 바꾼다
  const nowRow = buttonRow(body);
  const nowText = document.createElement('input');
  nowText.type = 'text';
  nowText.readOnly = true;
  nowText.style.cssText = 'flex:1;min-width:0;font:11px monospace';
  nowText.addEventListener('focus', () => nowText.select());
  nowRow.append(nowText);
  button(nowRow, t('srf-manipulation.manipulator.copy'), () => { nowText.select(); navigator.clipboard?.writeText(nowText.value).catch(() => document.execCommand('copy')); });

  const actions = buttonRow(body);
  let torqueOn = true;  // 하나라도 켜져 있다
  let eStop = false, eStopTimer = 0;  // 걸린 동안 토크를 끌 수 없다 (켤 수는 있다)
  // 관절별 토크 (토크 먹힌 관절만 따로) — joint1~4 · 그리퍼. 줄마다 [T] 버튼
  const jointTorque = [true, true, true, true, true];
  const torqueToggles = [];
  function renderJointTorque() {
    torqueToggles.forEach((b, i) => {
      say(b, jointTorque[i] ? 'T' : t('srf-manipulation.manipulator.off'));
      b.className = jointTorque[i] ? '' : 'danger';
      say(b, t((tr) => `${NAMES[i]}: ${jointTorque[i] ? tr('srf-manipulation.manipulator.torque_on') : tr('srf-manipulation.manipulator.torque_off_the_arm_moves')} (${tr('srf-manipulation.manipulator.press_to_change_it')})`), 'title');
      b.disabled = eStop && jointTorque[i];
      if (b.disabled) say(b, t('srf-manipulation.manipulator.torque_stays_on'), 'title');
    });
  }
  function setAllTorque(on) {
    torqueOn = on;
    jointTorque.fill(on);
    host.setArmTorque(on).then((reply) => { if (!on) refused(reply, () => { torqueOn = true; jointTorque.fill(true); }); });
    renderTorque();
    renderJointTorque();
  }
  function refused(reply, undo) {
    if (reply?.success !== false || !reply.message) return;
    undo();
    host.toast(t('srf-manipulation.manipulator.torque_not_changed_2', t(reply.message)));
    renderTorque();
    renderJointTorque();
  }
  function setJointTorque(index, on) {
    if (!options.joint_torque) return setAllTorque(on);
    jointTorque[index] = on;
    host.rpc('arm/set_torque_joints', { mask: jointTorque.map((_, k) => (k === index ? (on ? '1' : '0') : '')).join(',') })
      .then((reply) => refused(reply, () => { jointTorque[index] = !on; torqueOn = jointTorque.some(Boolean); }))
      .catch((error) => setLevel(status, t('srf-manipulation.manipulator.torque_not_changed_2', error.message), 'bad'));
    torqueOn = jointTorque.some(Boolean);
    renderTorque();
    renderJointTorque();
  }
  const torqueButton = button(actions, t('srf-manipulation.manipulator.torque_on'), () => {
    setAllTorque(!torqueOn);
    if (!torqueOn) moving = false;
  }, 'primary');
  function renderTorque() {
    say(torqueButton, torqueOn ? t('srf-manipulation.manipulator.torque_on') : t('srf-manipulation.manipulator.torque_off'));
    torqueButton.className = torqueOn ? 'primary' : 'danger';
    torqueButton.disabled = eStop && torqueOn;
    say(torqueButton, torqueButton.disabled ? t('srf-manipulation.manipulator.torque_stays_on') : '', 'title');
  }
  renderTorque();

  // 손 조작 컨트롤러가 따로 있는 로봇이면 슬라이더를 잡을 때 그것으로 바꾼다 (MoveIt 은 실행할 때 실행 노드가 되돌린다).
  // 없는 로봇 (이름이 비었다) 은 그대로 보낸다: joint_state_mux 가 손 조작을 MoveIt 보다 위에 둔다
  const startManual = async () => {
    if (moving || !robot?.manualController) return;
    try {
      const response = await host.rpc('controller/switch', { start: [robot.manualController], stop: [robot.trajectoryController], strictness: 1 });
      if (!response.ok) setLevel(status, t('srf-manipulation.manipulator.controller_not_switched_2', response.message), 'bad');
    } catch (error) {
      setLevel(status, t('srf-manipulation.manipulator.controller_not_switched_2', error.message), 'bad');
    }
  };
  let moveError = '';  // 자세 단추 · 팔 멈추기가 안 된 까닭: 다음에 누를 때까지 관절 글 앞에 보인다
  const preset = async (mode) => {
    moveError = '';
    setAllTorque(true);
    setLevel(status, `${mode} …`, 'warn');
    try {
      const response = await host.rpc('moveit/send_goal', {
        preset: mode,
        plan_only: false,
        cartesian: false,
        grip: -1,
      });
      moving = false;
      if (response.accepted) setLevel(status, `${mode} → MoveIt`);
      const error = response.accepted ? await goalError(host, response.goal_id) : response.error || t('srf-manipulation.common.goal_rejected');
      if (error) moveError = t((tr) => `${mode}: ${tr(error)}`);
    } catch (error) {
      moveError = t('srf-manipulation.common.moveit_failed_2', error.message);
    }
    if (moveError) setLevel(status, moveError, 'bad');
  };
  // 팔만 멈춘다. 로봇을 통째로 세우는 E-STOP 은 App 고르는 창에 있다
  const stopArm = button(actions, t('srf-manipulation.manipulator.stop_arm'), async () => {
    moving = false;
    setLevel(status, t('srf-manipulation.manipulator.stopping_the_arm'), 'warn');
    const response = await host.stopArm();
    moveError = response.success ? '' : t('srf-manipulation.manipulator.stop_arm_answer_2', t(response.message || 'srf-manipulation.manipulator.it_did_not_reach_the'));  // 관절 글이 덮지 않게 남긴다
    setLevel(status, moveError || t('srf-manipulation.manipulator.stop_arm_answer_2', t(response.message)), moveError ? 'bad' : 'warn');
  });

  const resetRow = document.createElement('div');
  resetRow.className = 'field';
  const resetLabel = document.createElement('label');
  say(resetLabel, t('srf-manipulation.manipulator.reset'));
  const resetTarget = select(resetRow, ['all', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper']);
  const resetButton = document.createElement('button');
  resetButton.type = 'button';
  say(resetButton, t('srf-manipulation.manipulator.reset_ar'));
  resetRow.append(resetTarget, resetButton);
  body.append(resetRow);
  resetButton.addEventListener('click', () => {
    moving = false;
    host.resetArm(resetTarget.value);
    setLevel(status, t((tr) => `${tr('srf-manipulation.manipulator.reset')} ${resetTarget.value} …`), 'warn');
    resetButton.disabled = true;
    setTimeout(() => {
      resetButton.disabled = false;
      setAllTorque(true);
    }, 2000);
  });

  // 관절 줄마다 [R]: 그 모터만 reset (에러 난 관절만), 2 s 뒤 그 관절 토크를 다시 켠다
  const RESET_TARGETS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper'];
  function jointResetButton(index) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = 'R';
    say(b, t('srf-manipulation.manipulator.resets_only_clears_a_motor', RESET_TARGETS[index]), 'title');
    b.style.cssText = 'flex:none;min-width:26px;padding:2px 4px;font-size:11px';
    b.addEventListener('click', () => {
      moving = false;
      host.resetArm(RESET_TARGETS[index]);
      setLevel(status, t((tr) => `${tr('srf-manipulation.manipulator.reset')} ${RESET_TARGETS[index]} …`), 'warn');
      b.disabled = true;
      setTimeout(() => { b.disabled = false; setJointTorque(index, true); }, 2000);
    });
    return b;
  }

  const output = [0, 0, 0, 0, 0];
  const target = [0, 0, 0, 0, 0];
  const sliders = [];
  const labels = [];
  let moving = false;
  let updating = false;
  let speed = 0.35;
  // servo: 켜면 joint 슬라이더 목표를 arm_servo/joint_target 으로 바로 보낸다 — 부드럽게 따라가는 건 엔진 arm_servo (속도·가속 한계)
  let servo = false;
  let servoUntil = 0;  // 이때까지 목표를 계속 보낸다 (arm_servo 는 입력이 0.5 s 끊기면 선다)
  const measured = [0, 0, 0, 0];

  const servoWrapper = document.createElement('div');
  servoWrapper.className = 'field';
  const servoLabel = document.createElement('label');
  servoLabel.textContent = 'servo';
  const servoBox = document.createElement('input');
  servoBox.type = 'checkbox';
  say(servoBox, t('srf-manipulation.manipulator.sends_the_joint_sliders_to'), 'title');
  servoWrapper.append(servoLabel, servoBox);
  if (options.arm_servo) body.append(servoWrapper);
  servo = servoBox.checked = Boolean(options.arm_servo) && host.router.getSearchParams().getAll('manipulator').includes('servo');
  servoBox.addEventListener('change', () => {
    servo = servoBox.checked;
    servoUntil = 0;
    host.router.replaceUpsertSearchParam({ manipulator: servo ? ['servo'] : [] });
  });

  const JOINT_ROW = 'padding:6px 0;border-bottom:1px solid #2c3440';  // 관절 줄마다 간격 · 구분선 (헷갈린다)
  for (let index = 0; index < 4; ++index) {
    const wrapper = document.createElement('div');
    wrapper.className = 'field';
    wrapper.style.cssText = JOINT_ROW;
    const label = document.createElement('label');
    label.textContent = `joint${index + 1}`;
    const range = document.createElement('input');
    range.type = 'range';
    range.min = String(RANGES[index][0]);
    range.max = String(RANGES[index][1]);
    range.step = '0.1';
    range.value = '0';
    const value = document.createElement('div');
    value.className = 'value';
    value.textContent = '0.0°';
    value.style.cursor = 'pointer';
    say(value, t('srf-manipulation.manipulator.click_to_type_the_angle'), 'title');
    value.addEventListener('click', async () => {
      const v = await openNumber(t('srf-manipulation.manipulator.joint_angle_degrees', index + 1, range.min, range.max), Number(range.value));
      if (v === null) return;
      range.value = String(v);  // 범위 밖이면 슬라이더 끝으로
      range.dispatchEvent(new Event('input'));
    });
    const toggle = document.createElement('button');
    toggle.type = 'button';
    toggle.hidden = !options.joint_torque;
    toggle.style.cssText = 'flex:none;min-width:34px;padding:2px 4px;font-size:11px';
    toggle.addEventListener('click', () => setJointTorque(index, !jointTorque[index]));
    torqueToggles[index] = toggle;
    wrapper.append(label, range, value, toggle, jointResetButton(index));
    body.append(wrapper);
    sliders.push(range);
    labels.push(value);
    range.addEventListener('input', () => {
      const degrees = Number(range.value);
      value.textContent = `${degrees.toFixed(1)}°`;
      if (updating) return;
      if (!jointTorque[index]) setJointTorque(index, true);  // 이 관절만 켠다
      startManual();
      target[index] = degrees * RAD;
      if (servo) servoUntil = Date.now() + 8000;
      else moving = true;
    });
  }

  const gripperWrapper = document.createElement('div');
  gripperWrapper.className = 'field';
  gripperWrapper.style.cssText = JOINT_ROW;
  const gripperLabel = document.createElement('label');
  say(gripperLabel, t('srf-manipulation.manipulator.gripper'));
  const gripper = document.createElement('input');
  gripper.type = 'range';
  gripper.min = '0';
  gripper.max = '27';
  gripper.value = '0';
  gripper.step = '0.1';
  const gripperValue = document.createElement('div');
  gripperValue.className = 'value';
  gripperValue.textContent = '0.0 mm';
  gripperValue.style.cursor = 'pointer';
  say(gripperValue, t('srf-manipulation.manipulator.click_to_type_the_opening'), 'title');
  gripperValue.addEventListener('click', async () => {
    const v = await openNumber(t('srf-manipulation.manipulator.gripper_opening_mm_0_27'), Number(gripper.value));
    if (v === null) return;
    gripper.value = String(v);
    gripper.dispatchEvent(new Event('input'));
  });
  const gripperToggle = document.createElement('button');
  gripperToggle.type = 'button';
  gripperToggle.hidden = !options.joint_torque;
  gripperToggle.style.cssText = 'flex:none;min-width:34px;padding:2px 4px;font-size:11px';
  gripperToggle.addEventListener('click', () => setJointTorque(4, !jointTorque[4]));
  torqueToggles[4] = gripperToggle;
  gripperWrapper.append(gripperLabel, gripper, gripperValue, gripperToggle, jointResetButton(4));
  renderJointTorque();
  body.append(gripperWrapper);
  gripper.addEventListener('input', () => {
    const mm = Number(gripper.value);
    gripperValue.textContent = `${mm.toFixed(1)} mm`;
    if (updating) return;
    if (!jointTorque[4]) setJointTorque(4, true);
    startManual();
    target[4] = mm / 1000;
    moving = true;
  });

  const speedWrapper = document.createElement('div');
  speedWrapper.className = 'field';
  const speedLabel = document.createElement('label');
  say(speedLabel, t('srf-manipulation.manipulator.speed'));
  const speedRange = document.createElement('input');
  speedRange.type = 'range';
  speedRange.min = '10';
  speedRange.max = '80';
  speedRange.value = '35';
  const speedValue = document.createElement('div');
  speedValue.className = 'value';
  speedValue.textContent = '0.35 rad/s';
  speedWrapper.append(speedLabel, speedRange, speedValue);
  body.append(speedWrapper);
  speedRange.addEventListener('input', () => {
    speed = Number(speedRange.value) / 100;
    speedValue.textContent = `${speed.toFixed(2)} rad/s`;
  });

  // 녹화 구역: 토크를 풀고 손으로 움직인 팔을 0.1 s 마다 글 상자에 한 줄씩 (도 단위) — 복사해서 자세 · 행동으로 쓴다
  //   바로 · 5 초 뒤 · 10 초 뒤 (손을 팔에 가져갈 시간). 녹화 중 · 카운트다운 중 다시 누르면 멈춘다
  const recordSection = document.createElement('div');
  recordSection.style.cssText = 'margin-top:8px;padding-top:6px;border-top:1px solid #3a4250';
  const recordTitle = document.createElement('div');
  recordTitle.className = 'muted';
  recordTitle.style.cssText = 'font-size:11px;margin-bottom:4px';
  say(recordTitle, t('srf-manipulation.manipulator.record_the_arm'));
  const recordRow = buttonRow(recordSection);
  recordSection.prepend(recordTitle);
  const recordBox = document.createElement('textarea');
  recordBox.rows = 10;
  recordBox.spellcheck = false;
  recordBox.style.cssText = 'width:100%;box-sizing:border-box;font:11px monospace;white-space:pre;display:none';
  recordSection.append(recordBox);
  body.append(recordSection);
  let recording = null;  // {start, last, lines}
  let countdown = null;  // {timer, left}
  const fmt = (v) => `${(v * DEG).toFixed(1)}`.padStart(6, ' ');
  const recordState = document.createElement('span');
  recordState.className = 'muted';
  recordState.style.cssText = 'font-size:11px;align-self:center';
  const startRecording = () => {
    countdown = null;
    recording = { start: Date.now(), last: 0, lines: [] };
    recordBox.value = `# arm ${new Date().toISOString()}: time (s) · joint1~4 (degrees) · gripper (mm)\n`;
    recordBox.style.display = '';
    say(recordState, t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', 0)}`));
    host.beep(2000, 150);  // 로봇이 삑 — 손으로 움직이기 시작하라는 신호
  };
  const stopRecording = () => {
    if (countdown) clearInterval(countdown.timer);
    if (recording) recordBox.value += `# end: ${recording.lines.length} lines (${((Date.now() - recording.start) / 1000).toFixed(1)} s)\n`;
    say(recordState, recording ? t('srf-manipulation.manipulator.stopped_lines', recording.lines.length) : t('srf-manipulation.manipulator.cancelled'));
    if (recording) { host.beep(1500, 100); setTimeout(() => host.beep(1500, 100), 250); }  // 멈춤은 삑삑 (두 번)
    countdown = null;
    recording = null;
  };
  const arm = (seconds) => {
    if (recording || countdown) return stopRecording();
    if (!seconds) return startRecording();
    countdown = { left: seconds, timer: setInterval(() => {
      if (--countdown.left > 0) { say(recordState, t('srf-manipulation.manipulator.recording_in_s', countdown.left)); host.beep(1000, 80); return; }  // 1 초마다 띵 (낮고 짧게)
      clearInterval(countdown.timer);
      startRecording();
    }, 1000) };
    say(recordState, t('srf-manipulation.manipulator.recording_in_s', seconds));
    host.beep(1000, 80);
  };
  button(recordRow, t((tr) => `● ${tr('srf-manipulation.manipulator.record_now')}`), () => arm(0), 'primary');
  button(recordRow, t('srf-manipulation.manipulator.in_s', 5), () => arm(5));
  button(recordRow, t('srf-manipulation.manipulator.in_s', 10), () => arm(10));
  button(recordRow, t((tr) => `■ ${tr('srf-manipulation.common.stop')}`), () => stopRecording(), 'danger');
  button(recordRow, t('srf-manipulation.manipulator.copy'), () => { recordBox.select(); navigator.clipboard?.writeText(recordBox.value).catch(() => document.execCommand('copy')); });
  button(recordRow, t('srf-manipulation.manipulator.clear'), () => { if (!recording) { recordBox.value = ''; recordBox.style.display = 'none'; recordState.textContent = ''; } });
  recordRow.append(recordState);

  // 모터 상태 (arm_status err= · temp=, joint1~4 · gripper 순서): Dynamixel 하드웨어 에러 비트 → 이름. 관절 줄에 빨갛게
  const faults = ['', '', '', '', ''];
  const FAULT_BITS = [[1, t('srf-manipulation.manipulator.voltage')], [4, t('srf-manipulation.manipulator.too_hot')], [8, t('srf-manipulation.manipulator.encoder')], [16, t('srf-manipulation.manipulator.electric_shock')], [32, t('srf-manipulation.manipulator.overload')]];
  const temps = [NaN, NaN, NaN, NaN, NaN];  // 모터 온도 (°C, arm_status temp=) — 관절 줄에 늘 보인다
  const faultText = (tr, index) => (Number.isFinite(temps[index]) ? ` · ${temps[index]}°C` : '') + (faults[index] ? ` · ⚠ ${tr(faults[index])}` : '');
  function applyJointStates(message) {
    if (!message || !Array.isArray(message.names) || !Array.isArray(message.positions)) return;
    const values = new Map();
    const loads = new Map();  // 관절 부하: 모터 전류 (A, joint_states effort — opencr_control)
    for (let index = 0; index < message.names.length && index < message.positions.length; ++index) {
      values.set(message.names[index], message.positions[index]);
      if (Array.isArray(message.efforts) && Number.isFinite(message.efforts[index])) loads.set(message.names[index], message.efforts[index]);
    }
    const loadText = (tr, name) => (loads.has(name) ? ` · ${Math.abs(loads.get(name)).toFixed(2)} A` : '') + faultText(tr, NAMES.indexOf(name));
    const loadColor = (name) => (faults[NAMES.indexOf(name)] || Math.abs(loads.get(name) || 0) >= 1.0 ? '#ff6b6b' : Math.abs(loads.get(name) || 0) >= 0.5 ? '#ffb84d' : '');
    for (let index = 0; index < 4; ++index) if (Number.isFinite(values.get(NAMES[index]))) measured[index] = values.get(NAMES[index]);
    if (recording && Date.now() - recording.last >= 100) {
      recording.last = Date.now();
      const grip = values.get(NAMES[4]);
      const line = `${((recording.last - recording.start) / 1000).toFixed(1).padStart(5, ' ')}s  j1 ${fmt(measured[0])}  j2 ${fmt(measured[1])}  j3 ${fmt(measured[2])}  j4 ${fmt(measured[3])}  grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'}mm`;
      recording.lines.push(line);
      recordBox.value += line + '\n';
      recordBox.scrollTop = recordBox.scrollHeight;
      say(recordState, t((tr) => `● ${tr('srf-manipulation.manipulator.recording_lines', recording.lines.length)}`));
    }
    if (moving || Date.now() < servoUntil) return;
    for (let index = 0; index < 4; ++index) {
      const value = values.get(NAMES[index]);
      if (Number.isFinite(value)) {
        output[index] = value;
        target[index] = value;
        updating = true;
        sliders[index].value = (value * DEG).toFixed(1);  // 0.1° 단위 (숫자 입력 다이얼로그가 이 값을 보여 준다)
        say(labels[index], t((tr) => `${(value * DEG).toFixed(1)}°${loadText(tr, NAMES[index])}`));
        labels[index].style.color = loadColor(NAMES[index]);
        updating = false;
      }
    }
    const grip = values.get(NAMES[4]);
    if (Number.isFinite(grip)) {
      output[4] = grip;
      target[4] = grip;
      updating = true;
      gripper.value = String(Math.round(grip * 1000));
      say(gripperValue, t((tr) => `${(grip * 1000).toFixed(1)} mm${loadText(tr, NAMES[4])}`));
      gripperValue.style.color = loadColor(NAMES[4]);
      updating = false;
    }
    if (document.activeElement !== nowText) {
      nowText.value = `deg ${measured.map((v) => (v * DEG).toFixed(1)).join(', ')} | rad [${measured.map((v) => v.toFixed(4)).join(', ')}] | grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'} mm`;
    }
    const angle = (value) => `${Math.round(value * DEG)}`.padStart(4, ' ');
    const gripText = `${(output[4] * 1000).toFixed(1)}`.padStart(5, ' ');
    setLevel(status, t((tr) => `${moveError && `${tr(moveError)}  |  `}j1 ${angle(output[0])}°  j2 ${angle(output[1])}°  ` +
                     `j3 ${angle(output[2])}°  j4 ${angle(output[3])}°  grip ${gripText} mm`), moveError ? 'bad' : '');
  }

  onMoveGroup(host, (found) => {
    robot = found;
    poseButtons(actions, robot.poses, options, preset, stopArm);
    sliders.forEach((range, index) => {  // 로봇이 정한 관절 한계
      if (!Number.isFinite(robot.lower?.[index]) || !Number.isFinite(robot.upper?.[index])) return;
      updating = true;
      range.min = (robot.lower[index] * DEG).toFixed(1);
      range.max = (robot.upper[index] * DEG).toFixed(1);
      updating = false;
    });
  });
  host.onTopic('joint_states', applyJointStates);
  const showEStop = (on) => {
    if (on === eStop) return;
    eStop = on;
    renderTorque();
    renderJointTorque();
  };
  host.onTopic('hardware/e_stop', (message) => {  // 0.5 초마다 온다. 말이 없으면 (다른 로봇을 본다) 푼다: 막는 것은 로봇이 한다
    clearTimeout(eStopTimer);
    eStopTimer = setTimeout(() => showEStop(false), 2000);
    showEStop(Boolean(message.data));
  }, { kind: 15, qos: 'latched' });
  host.onTopic('arm_status', (message) => {
    const text = String(message?.data || '');
    const error = /err=([^;]+)/.exec(text);
    const temp = /temp=([^;]+)/.exec(text);
    const errs = error ? error[1].split(',') : [], now = temp ? temp[1].split(',').map(Number) : [];
    for (let index = 0; index < 5; ++index) {
      temps[index] = now[index];
      const bits = Number(errs[index]);  // x = 모른다 (막 켰다)
      const names = Number.isFinite(bits) ? FAULT_BITS.filter(([bit]) => bits & bit).map(([, name]) => name) : [];
      if (temps[index] >= 70) names.push(`${temps[index]}°C`);  // XM430 한계 80°C
      faults[index] = names.length ? t((tr) => names.map((name) => tr(name)).join(' · ')) : '';
    }
    if (error && !/^[0x](,[0x])*$/.test(error[1])) {
      setLevel(status, `ARM ERR ${error[1]}  |  ${text}`, 'bad');
    }
  });

  setInterval(() => {
    if (Date.now() < servoUntil) {
      // 닿으면 그만 보낸다 — arm_servo 가 서고 MoveIt 에 넘긴다
      if (measured.every((value, index) => Math.abs(value - target[index]) < 0.01)) servoUntil = 0;
      else host.sendJointState('arm_servo/joint_target', NAMES.slice(0, 4), target.slice(0, 4));
    }
    if (!moving) return;
    let moved = false;
    for (let index = 0; index < 5; ++index) {
      const delta = target[index] - output[index];
      const step = (index === 4 ? 0.04 : speed) * 0.05;
      if (Math.abs(delta) > step) {
        output[index] += Math.sign(delta) * step;
        moved = true;
      } else if (Math.abs(delta) > 1e-6) {
        output[index] = target[index];
        moved = true;
      }
    }
    if (!moved) {
      moving = false;
      return;
    }
    host.sendJointState(options.command_topic || 'arm_joint_command', NAMES, output);
  }, 50);
}
