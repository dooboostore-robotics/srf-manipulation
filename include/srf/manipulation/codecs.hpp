#pragma once

namespace srf::manipulation {

// Registers the wire codec of move_group's move_action with the engine's peer network. Without it MoveGroup goals
// stay local to one process.
// Idempotent and thread-safe. MoveGroup and the srf-manipulation viewer plugin call it themselves; call it too from
// code that only sends move_action goals to another process (e.g. a web gateway or a remote viewer panel).
void register_codecs();

}  // namespace srf::manipulation
