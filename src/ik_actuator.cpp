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

  if (_data->time - _last_solve_time >= 1.0 / 6.0 - 1e-6 ||
      _data->time < _last_solve_time) {

    for (int i = 0; i < _num_joints; ++i) {
      _initial_pos[i] = _data->qpos[_qpos_indices[i]];
    }
    _last_solved = _solver->operator()(position, rotation, _initial_pos,
                                       _solution, _num_joints, _step_size);
    if (_last_solved) {
      set_arm_control();
    }
    _last_solve_time = _data->time;
  }

  mj_step(_model, _data);
  return _last_solved;
}

void IkActuator::set_max_iterations(int n) { _solver->set_max_iterations(n); }

void IkActuator::set_step_size(double step) { _step_size = step; }

void IkActuator::set_arm_control() {

  for (int i = 0; i < _num_joints; ++i) {
    _data->ctrl[_actuator_indices[i]] = _solution[i];
  }
}

} // namespace pnp::actuator
