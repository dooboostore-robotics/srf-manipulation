import type { ArmHost, Reply } from '../move_group.ts';

export type ManipulatorHost = {
  onTopic(name: 'joint_states', callback: (message: SrfViz.Messages[7]) => void): () => void;
  onTopic(name: 'arm_status', callback: (message: SrfViz.Messages[2]) => void): () => void;
  onTopic(name: 'hardware/e_stop_level', callback: (message: SrfViz.Messages[2]) => void, options: SrfViz.TopicOptions): () => void;
  rpc(method: 'arm/set_torque_joints', params: { mask: string }, timeoutMs: undefined, app: string): Promise<Reply>;
  rpc(method: 'controller/switch', params: { start: string[]; stop: (string | undefined)[]; strictness: number }, timeoutMs: undefined, app: string): Promise<{ ok: boolean; message?: string }>;
  stopArm(): Promise<Reply>;
  resetArm(target: string): Promise<Reply>;
  sendJointState(topic: string, names: string[], positions: number[]): boolean;
  beep(frequency: number, ms: number): Promise<unknown>;
} & ArmHost;

/** host.plugin('manipulator').api */
export interface ManipulatorApi {
  /** how often "Stop arm", the E-STOP or torque off was: a goal that has not been sent by then is dropped */
  readonly stops: number;
}
