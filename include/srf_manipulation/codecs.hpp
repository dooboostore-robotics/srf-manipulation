#pragma once

namespace srf_manipulation {

// Registers the wire codecs of move_group's move_action , the arm/reset service (ArmReset) and query_planner_interface (QueryPlannerInterfaces) with the engine's peer
// network. Without it MoveGroupNode goals and arm/reset calls stay local to one process.
// Idempotent and thread-safe. MoveGroupNode and the srf-manipulation viewer plugin call it themselves; call it too from
// code that serves arm/reset or only sends move_action goals / arm/reset calls to another process (e.g. a web gateway or a remote viewer panel).
void register_codecs();

}  // namespace srf_manipulation
