export interface Joint {
  /** rad, the gripper m */
  value: number;
  amps?: number;
  celsius?: number;
  /** what the motor reports, '' = nothing */
  fault: SrfViz.Said;
}

export const DEG = 180 / Math.PI;
export const NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'];
export const RESET_TARGETS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper'];
export const GRIPPER = 4;
