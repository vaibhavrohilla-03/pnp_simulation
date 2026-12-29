#include "osc_actuator.hpp"
#include "interface/actuator.hpp"

namespace pnp::actuator {

OscActuator::OscActuator(const std::string &ee_site, mjModel *model,
                         mjData *data)
    : Actuator(ee_site, model, data), _tau_cmd(_num_joints, 0.0) {

  _torque_limits.resize(_num_joints);
  _actuator_backups.resize(_num_joints);
  for (int i = 0; i < _num_joints; ++i) {
    int act_id = _actuator_indices[i];
    ActuatorBackup backup{};
    backup.biastype = static_cast<mjtBias>(_model->actuator_biastype[act_id]);
    for (int k = 0; k < 10; ++k) {
      backup.gainprm[k] = _model->actuator_gainprm[act_id * 10 + k];
      backup.biasprm[k] = _model->actuator_biasprm[act_id * 10 + k];
    }
    backup.ctrlrange[0] = _model->actuator_ctrlrange[act_id * 2 + 0];
    backup.ctrlrange[1] = _model->actuator_ctrlrange[act_id * 2 + 1];
    double limit = _model->actuator_forcerange[act_id * 2 + 1];
    // Fallback to UR5e physical specifications if forcerange is unconstrained
    // in XML
    if (limit <= 0.0) {
      limit = (i < 3) ? 150.0 : 28.0;
    }
    _torque_limits[i] = limit;
    _actuator_backups[i] = backup;
  }
  _controller = std::make_unique<control::OscController>(
      _ee_site_id, _dof_indices, _torque_limits, _model, _data);
}

OscActuator::~OscActuator() {
  if (_torque_mode) {
    set_torque_mode(false);
  }
}

bool OscActuator::update(std::span<const double, 3> position,
                         std::span<const double, 3> rotation) {
  return step(position, rotation);
}

bool OscActuator::step(std::span<const double, 3> position,
                       std::span<const double, 3> rotation) {

  mj_step1(_model, _data);

  bool reached = (*_controller)(position, rotation, _tau_cmd);
  apply_torques();
  mj_step2(_model, _data);
  return reached;
}

void OscActuator::apply_torques() {
  for (int i = 0; i < _num_joints; ++i) {
    _data->ctrl[_actuator_indices[i]] = _tau_cmd[i];
  }
}

void OscActuator::set_torque_mode(bool enable) {
  if (enable == _torque_mode)
    return;

  for (int i = 0; i < _num_joints; ++i) {
    int act_id = _actuator_indices[i];

    if (enable) {
      double limit = _torque_limits[i];
      _model->actuator_biastype[act_id] = mjBIAS_NONE;
      for (int k = 0; k < 10; ++k) {
        _model->actuator_gainprm[act_id * 10 + k] = (k == 0) ? 1.0 : 0.0;
        _model->actuator_biasprm[act_id * 10 + k] = 0.0;
      }
      _model->actuator_ctrlrange[act_id * 2 + 0] = -limit;
      _model->actuator_ctrlrange[act_id * 2 + 1] = limit;
    } else {
      const auto &backup = _actuator_backups[i];
      _model->actuator_biastype[act_id] = backup.biastype;
      for (int k = 0; k < 10; ++k) {
        _model->actuator_gainprm[act_id * 10 + k] = backup.gainprm[k];
        _model->actuator_biasprm[act_id * 10 + k] = backup.biasprm[k];
      }
      _model->actuator_ctrlrange[act_id * 2 + 0] = backup.ctrlrange[0];
      _model->actuator_ctrlrange[act_id * 2 + 1] = backup.ctrlrange[1];
    }
  }
  _torque_mode = enable;
}

void OscActuator::on_activate() { set_torque_mode(true); }

void OscActuator::on_deactivate() { set_torque_mode(false); }

} // namespace pnp::actuator
