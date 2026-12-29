#include "actuator_factory.hpp"
#include "ik_actuator.hpp"
#include "osc_actuator.hpp"
#include <stdexcept>
#include <utility>

namespace pnp::actuator {

ActuatorFactory::~ActuatorFactory() { clear(); }

std::shared_ptr<Actuator>
ActuatorFactory::create_actuator(ActuatorType type, const std::string &ee_site,
                                 mjModel *model, mjData *data) {
  auto it = _instances.find(type);

  if (it != _instances.end()) {
    if (it->second.ee_site != ee_site || it->second.model != model ||
        it->second.data != data) {
      throw std::invalid_argument("ActuatorFactory: type already cached for a "
                                  "different site/model/data");
    }
    if (_current_type == type) {
      return it->second.actuator;
    }
  } else {
    std::shared_ptr<Actuator> actuator;
    switch (type) {
    case ActuatorType::ACTUATOR_IK:
      actuator = std::make_shared<IkActuator>(ee_site, model, data);
      break;
    case ActuatorType::ACTUATOR_OSC:
      actuator = std::make_shared<OscActuator>(ee_site, model, data);
      break;
    default:
      throw std::invalid_argument("ActuatorFactory: unknown ActuatorType");
    }
    it = _instances
             .emplace(type, Entry{std::move(actuator), ee_site, model, data})
             .first;
  }

  if (_current_type) {
    auto prev = _instances.find(*_current_type);
    if (prev != _instances.end()) {
      prev->second.actuator->on_deactivate();
    }
  }
  it->second.actuator->on_activate();
  _current_type = type;
  return it->second.actuator;
}

void ActuatorFactory::clear() {
  if (_current_type) {
    auto it = _instances.find(*_current_type);
    if (it != _instances.end()) {
      it->second.actuator->on_deactivate();
    }
  }
  _instances.clear();
  _current_type.reset();
}

} // namespace pnp::actuator
