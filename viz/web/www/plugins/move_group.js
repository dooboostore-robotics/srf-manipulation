// ★ 로봇의 MoveIt 이 가진 것을 한 번 읽는다 (moveit.js · manipulator.js 가 같이 쓴다): 자세 이름 · 관절 한계 · 손 조작 컨트롤러 · 플래너 목록
//   이름은 화면에 적어 두지 않는다. moveit_state 가 오면 묻고, 답이 없으면 (계획 노드가 아직 없다) 3 초마다 다시, ★ 이 바뀌면 새로
import { tr } from '../i18n.js';
const RETRY_MS = 3000;

export function onMoveGroup(host, callback) {
  let loaded;
  let retryAt = 0;
  host.onTopic('moveit_state', async () => {
    const origin = host.reference();
    if (origin === loaded || Date.now() < retryAt) return;
    retryAt = Date.now() + RETRY_MS;
    try {
      const [planner, executor, query] = await Promise.all([
        host.getParameters('moveit_planner', ['pose_names', 'lower_limits', 'upper_limits', 'read_esdf_world']),
        host.getParameters('moveit_executor', ['controller_manager.trajectory_controller', 'controller_manager.manual_controller']),
        host.rpc('moveit/query_planner_interface'),
      ]);
      if (origin !== host.reference() || !query.planner_interfaces.length) return;
      loaded = origin;
      callback({
        poses: planner.values.pose_names || [],
        lower: planner.values.lower_limits,
        upper: planner.values.upper_limits,
        readsWorld: planner.values.read_esdf_world === true,
        trajectoryController: executor.values['controller_manager.trajectory_controller'],
        manualController: executor.values['controller_manager.manual_controller'],  // 비었으면 컨트롤러를 바꾸지 않는 로봇 (mux 가 고른다)
        planners: query.planner_interfaces,  // moveit_msgs/PlannerInterfaceDescription: name · pipeline_id · planner_ids
      });
    } catch (error) {
      console.debug('move_group', error.message);
    }
  });
}

// 받아들여진 goal 이 끝날 때까지 기다린다 → 안 된 까닭 ('' = 잘 됐다)
export async function goalError(host, goalId) {
  for (;;) {
    await new Promise((resolve) => setTimeout(resolve, 300));
    const { done, error } = await host.rpc('moveit/get_result', { goal_id: goalId });
    if (done) return error;
  }
}

// 자세 단추를 로봇의 목록대로 (before 앞에). titles: App 이 준 이름 {'pose.<이름>': 보일 글}
export function poseButtons(row, names, titles, run, before = null) {
  for (const old of row.querySelectorAll('[data-pose]')) old.remove();
  names.forEach((name, index) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.dataset.pose = name;
    button.textContent = tr(titles['pose.' + name] || name.toUpperCase());
    button.title = tr('srf-manipulation.move_group.pose_moveit', name);
    if (index === 0) button.className = 'primary';
    button.addEventListener('click', () => run(name));
    row.insertBefore(button, before);
  });
}

// 고르기 칸: '' = 로봇의 기본. 고른 것은 주소에 남고, 이 로봇에 없는 이름이면 기본으로 보이되 주소는 그대로 둔다
export function keptSelect(host, key) {
  const select = document.createElement('select');
  select.className = 'value-button';
  const fill = (names, standard = '') => {
    const option = (value, text) => { const o = document.createElement('option'); o.value = value; o.textContent = text; return o; };
    select.replaceChildren(option('', standard ? tr('srf-manipulation.move_group.default', standard) : tr('srf-manipulation.common.default')), ...names.map((name) => option(name, name.replace(/^.*\//, ''))));
    const kept = host.router.getSearchParams().get(key) || '';
    select.value = names.includes(kept) ? kept : '';
  };
  fill([]);
  select.addEventListener('change', () => host.router.replaceUpsertSearchParam({ [key]: select.value ? [select.value] : [] }));
  return { select, fill };
}
