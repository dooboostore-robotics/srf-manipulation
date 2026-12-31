import type { ArmHost, Reply } from '../move_group.ts';

export type ManipulatorHost = {
  subscribe(name: 'joint_states', callback: (message: SrfViz.Messages[7]) => void): () => void;
  subscribe(name: 'arm_status', callback: (message: SrfViz.Messages[2]) => void): () => void;
  subscribe(name: 'hardware/e_stop_level', callback: (message: SrfViz.Messages[2]) => void, options: SrfViz.TopicOptions): () => void;
  callService(name: 'arm/set_torque_joints', request: { mask: string }, options: { app: string }): Promise<Reply>;
  callService(name: 'controller/switch', request: { start: string[]; stop: (string | undefined)[]; strictness: number }, options: { app: string }): Promise<{ ok: boolean; message?: string }>;
  stopArm(): Promise<Reply>;
  resetArm(target: string): Promise<Reply>;
  publishJointState(topic: string, names: string[], positions: number[]): boolean;
  beep(frequency: number, ms: number): Promise<unknown>;
} & ArmHost;

/** host.plugin('manipulator').api */
export interface ManipulatorApi {
  /** how often "Stop arm", the E-STOP or torque off was: a goal that has not been sent by then is dropped */
  readonly stops: number;
}
