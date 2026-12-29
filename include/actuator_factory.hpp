#pragma once

#include "interface/actuator.hpp"
#include "mujoco/mujoco.h"
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

namespace pnp::actuator {

class ActuatorFactory {
public:
  ActuatorFactory() = default;
  ~ActuatorFactory();

  std::shared_ptr<Actuator> create_actuator(ActuatorType type,
                                            const std::string &ee_site,
                                            mjModel *model, mjData *data);

private:
  struct Entry {
    std::shared_ptr<Actuator> actuator;
    std::string ee_site;
    mjModel *model;
    mjData *data;
  };

  void clear();

  std::unordered_map<ActuatorType, Entry> _instances;
  std::optional<ActuatorType> _current_type;
};

} // namespace pnp::actuator
