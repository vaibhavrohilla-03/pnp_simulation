#pragma once

#include "ik_solver.hpp"
#include "interface/actuator.hpp"
#include "mujoco/mujoco.h"
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace pnp::actuator {

class IkActuator : public Actuator {

public:
  IkActuator(const std::string &ee_site, mjModel *model, mjData *data);

  bool update(std::span<const double, 3> target_pos,
              std::span<const double, 3> target_rot) override;

  void set_max_iterations(int n);
  void set_step_size(double step);

private:
  std::unique_ptr<ik::Ik_solver> _solver;
  double _last_solve_time = -1.0;
  bool _last_solved = false;
  std::vector<double> _solution;
  std::vector<double> _initial_pos;
  double _step_size = 1.0;
  void set_arm_control();
};
} // namespace pnp::actuator
