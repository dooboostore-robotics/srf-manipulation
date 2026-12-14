#include <memory>

#include "srf_manipulation/controllers/controller_manager.hpp"
#include "srf_manipulation/controllers/simple_controller_manager.hpp"

namespace srf_manipulation {

ControllerManagerRegistry builtin_controller_managers() {
  ControllerManagerRegistry registry;
  registry.add("srf_moveit/SimpleControllerManager",
               [] { return std::make_unique<SimpleControllerManager>(); });
  return registry;
}

}  // namespace srf_manipulation
