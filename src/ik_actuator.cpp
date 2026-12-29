#include "ik_actuator.hpp"
#include "ik_solver.hpp"
#include <memory>

namespace pnp::actuator {
IkActuator::IkActuator(const std::string &ee_site, mjModel *model, mjData *data)
    : Actuator(ee_site, model, data) {

  _solver = std::make_unique<ik::Ik_solver>(_ee_site_id, _qpos_indices,
                                            _dof_indices, model, data);
  _solution.resize(_num_joints);
  _initial_pos.resize(_num_joints);
}

bool IkActuator::update(std::span<const double, 3> position,
                        std::span<const double, 3> rotation) {

  for (int i = 0; i < _num_joints; ++i) {
    _initial_pos[i] = _data->qpos[_qpos_indices[i]];
  }
  bool solved = _solver->operator()(position, rotation, _initial_pos, _solution,
                                    _num_joints, _step_size);
  if (solved) {
    set_arm_control();
  }
  mj_step(_model, _data);
  return solved;
}

void IkActuator::set_max_iterations(int n) { _solver->set_max_iterations(n); }

void IkActuator::set_step_size(double step) { _step_size = step; }

void IkActuator::set_arm_control() {

  for (int i = 0; i < _num_joints; ++i) {
    _data->ctrl[_actuator_indices[i]] = _solution[i];
  }
}

} // namespace pnp::actuator
