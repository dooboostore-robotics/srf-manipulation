import type { ManipulatorHost } from './manipulator/ManipulatorHost.ts';
import { ManipulatorPlugin } from './manipulator/ManipulatorPlugin.ts';
import type { Options } from './move_group.ts';
import type { MoveItHost } from './moveit/MoveItHost.ts';
import { MoveItPlugin } from './moveit/MoveItPlugin.ts';

// entry.options: what the App gives them (ManipulatorWebOptions)
type Entry = { options?: Options };

export default {
  moveit: (host: MoveItHost, entry?: Entry) => new MoveItPlugin(host, entry?.options),
  manipulator: (host: ManipulatorHost, entry?: Entry) => new ManipulatorPlugin(host, entry?.options),
};
