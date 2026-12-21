#pragma once

#include "ik_solver.hpp"
#include "interface/actuator.hpp"
#include "mujoco/mujoco.h"
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace pnp::actuator {

class Ik_actuator : public Actuator {

public:
  Ik_actuator(const std::string &ee_site, mjModel *model, mjData *data);

  bool update(std::span<const double, 3> target_pos,
              std::span<const double, 3> target_rot) override;

  void step() override;

private:
  std::unique_ptr<ik::Ik_solver> _solver;
  std::vector<int> _actuator_indices;
  std::vector<double> _solution;
  std::vector<double> _initial_pos;
  void set_arm_control();
  void set_max_iterations(int n);
};
} // namespace pnp::actuator
