#pragma once

#include "interface/actuator.hpp"
#include "mujoco/mujoco.h"
#include "osc_controller.hpp"
#include <memory>
#include <span>
#include <vector>
namespace pnp::actuator {

class OscActuator : public Actuator {

public:
  OscActuator(const std::string &ee_site, mjModel *model, mjData *data);
  ~OscActuator() override;

  bool update(std::span<const double, 3> position,
              std::span<const double, 3> rotation) override;

  virtual void on_activate() override;
  virtual void on_deactivate() override;

  void set_torque_mode(bool enable);

private:
  struct ActuatorBackup {
    mjtBias biastype;
    double gainprm[10];
    double biasprm[10];
    double ctrlrange[2];
  };

  bool step(std::span<const double, 3> position,
            std::span<const double, 3> rotation);

  void apply_torques();


  std::unique_ptr<control::OscController> _controller;
  std::vector<double> _tau_cmd;
  std::vector<double> _torque_limits;
  std::vector<ActuatorBackup> _actuator_backups;
  bool _torque_mode = false;
};

} // namespace pnp::actuator
