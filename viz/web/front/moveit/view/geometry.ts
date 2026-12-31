import type { Matrix } from 'srf-viz/pose';
import type { Projected, Scene3d } from 'srf-viz/scene3d';

export type Point = { x: number; y: number; z: number };
export type Orientation = Point & { w: number };

/** no point of the list is behind the camera */
export const all = <T>(list: (T | null)[]): list is T[] => list.every(Boolean);

/** where a point of base_link is on the canvas, null = behind the camera */
export const projector = (scene: Scene3d) => (point: Point): Projected | null => scene.project([point.x, point.y, point.z].map((value) => Number(value) || 0));

/** joint1 회전축의 base_link 좌표에서 본 방향. workspace 평면과 target yaw를 IK와 같은 기준으로 맞춘다. URDF 는 화면이 열린 뒤에 온다: 쓸 때마다 읽는다 */
export function armYaw(host: { urdfArmOrigin(): Point }, x: number, y: number) {
  const origin = host.urdfArmOrigin();
  return Math.atan2(y - origin.y, x - origin.x);
}

export const poseOf = ({ x, y, z }: Point, r: Matrix): Matrix => [[...r[0], x], [...r[1], y], [...r[2], z], [0, 0, 0, 1]];

export function quatToMatrix(quaternion: Orientation | null) {
  if (!quaternion || ![quaternion.x, quaternion.y, quaternion.z, quaternion.w].every(Number.isFinite)) {
    return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  }
  const length = Math.hypot(quaternion.x, quaternion.y, quaternion.z, quaternion.w) || 1;
  const x = quaternion.x / length;
  const y = quaternion.y / length;
  const z = quaternion.z / length;
  const w = quaternion.w / length;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}
