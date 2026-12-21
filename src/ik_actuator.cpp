#include "ik_actuator.hpp"
#include "ik_solver.hpp"
#include <memory>

namespace pnp::actuator {
Ik_actuator::Ik_actuator(const std::string &ee_site, mjModel *model,
                         mjData *data)
    : Actuator(ee_site, model, data) {

  _solver = std::make_unique<ik::Ik_solver>(ee_site, model, data);
  _solution.resize(_num_joints);
  _initial_pos.resize(_num_joints);

  _actuator_indices.reserve(_num_joints);

  for (int dof : _dof_indices) {

    int jnt_id = _model->dof_jntid[dof];
    int matched_act_id = -1;
    for (int a = 0; a < _model->nu; ++a) {

      if (_model->actuator_trntype[a] == mjTRN_JOINT &&
          _model->actuator_trnid[2 * a] == jnt_id) {
        matched_act_id = a;
        break;
      }
    }
    _actuator_indices.push_back(matched_act_id);
  }
}

bool Ik_actuator::update(std::span<const double, 3> position,
                         std::span<const double, 3> rotation) {

  for (int i = 0; i < _num_joints; ++i) {
    _initial_pos[i] = _data->qpos[_qpos_indices[i]];
  }
  bool solved = _solver->operator()(position, rotation, _initial_pos, _solution,
                                    _num_joints, 1.0);
  if (solved) {
    step();
  }
  return solved;
}

void Ik_actuator::set_max_iterations(int n) { _solver->set_max_iterations(n); }

void Ik_actuator::set_arm_control() {

  for (int i = 0; i < _num_joints; ++i) {
    int act_id = _actuator_indices[i];
    if (act_id >= 0 && act_id < _model->nu) {
      _data->ctrl[act_id] = _solution[i];
    }
  }
}

void  Ik_actuator::step() {

  set_arm_control();
  mj_step(_model, _data);
}

} // namespace pnp::actuator
