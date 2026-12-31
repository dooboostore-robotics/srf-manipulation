import type { ArmHost } from '../move_group.ts';
import type { Point } from './view/geometry.ts';

type Links = Parameters<SrfViz.Host['urdfVisuals']>[0];
export type Plugins = { available?: { type: string; description?: string }[]; current?: string };

export type MoveItHost = {
  subscribe(name: 'moveit_status' | 'moveit_state' | 'moveit/controller_list', callback: (message: SrfViz.Messages[2]) => void): () => void;
  latest(name: 'moveit_state'): SrfViz.Messages[2] | undefined;
  latest(name: 'moveit_path' | 'moveit_arm'): SrfViz.Messages[9] | undefined;
  latest(name: 'moveit_target_pose'): SrfViz.Messages[12] | undefined;
  callService(name: 'moveit/list_plugins'): Promise<Plugins>;
  callService(name: 'moveit/set_plugin', request: { plugin: string }): Promise<{ ok: boolean; error?: string }>;
  callService(name: 'moveit/look_around', request: { on: boolean }): Promise<{ success: boolean; message?: string }>;
  callService(name: 'moveit/scrub', request: { index: number }): Promise<{ ok: boolean }>;
  urdfArmOrigin(): Point;
  /** where the tip gets with this pitch */
  urdfWorkspace(pitch: number, q1: number, steps: number): number[][];
  /** the links as in moveit_arm, only those that are elsewhere now */
  urdfPosedLinks(path: SrfViz.Messages[9]): Links;
  draw: { layers3d(context: CanvasRenderingContext2D, keys: string[], view: { camera: object; width: number; height: number }, frame: string): void };
} & ArmHost;
