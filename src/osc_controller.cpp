#include "osc_controller.hpp"
#include "Utils.hpp"

namespace pnp::control {

OscController::OscController(int ee_site_id, std::span<const int> dof_indices,
                             std::span<const double> torque_limits,
                             mjModel *model, const mjData *data)
    : _ee_site_id(ee_site_id), _num_joints(dof_indices.size()),
      _dof_indices(dof_indices.begin(), dof_indices.end()),
      _torque_limits(torque_limits.size()), _model(model), _data(data) {

  for (size_t i = 0; i < _num_joints; ++i) {
    _torque_limits(i) = torque_limits[i];
  }

  Kp_pos = 100.0;
  Kd_pos = 20.0;
  Kp_rot = 50.0;
  Kd_rot = 10.0;
  Kp_null = 10.0;
  Kd_null = 2.0;
}

bool OscController::update(const Eigen::Vector3d &target_pos,
                           const Eigen::Matrix3d &target_rot,
                           Eigen::VectorXd &tau_out) {

  constexpr double eps_omega = 1e-3;
  constexpr double eps_v = 1e-4;

  int nv = _model->nv;
  Eigen::Vector3d current_pos(_data->site_xpos[_ee_site_id * 3],
                              _data->site_xpos[_ee_site_id * 3 + 1],
                              _data->site_xpos[_ee_site_id * 3 + 2]);

  Eigen::Matrix3d current_rot =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
          &_data->site_xmat[_ee_site_id * 9]);

  Eigen::Vector3d pos_error = target_pos - current_pos;
  Eigen::Matrix3d rot_error_mat = target_rot * current_rot.transpose();

  Eigen::Vector3d rot_error =
      0.5 * Eigen::Vector3d(rot_error_mat(2, 1) - rot_error_mat(1, 2),
                            rot_error_mat(0, 2) - rot_error_mat(2, 0),
                            rot_error_mat(1, 0) - rot_error_mat(0, 1));

  Eigen::Vector<double, 6> pose_error;
  pose_error.head(3) = pos_error;
  pose_error.tail(3) = rot_error;

  std::vector<mjtNum> jacp(3 * nv);
  std::vector<mjtNum> jacr(3 * nv);
  mj_jacSite(_model, _data, jacp.data(), jacr.data(), _ee_site_id);

  Eigen::Map<Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>> Jp(
      jacp.data(), 3, nv);
  Eigen::Map<Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>> Jr(
      jacr.data(), 3, nv);
  Eigen::Matrix<double, 6, 6> J;

  for (size_t i = 0; i < _num_joints; ++i) {
    int dof = _dof_indices[i];
    J.col(i).head<3>() = Jp.col(dof);
    J.col(i).tail<3>() = Jr.col(dof);
  }

  Eigen::VectorXd qdot(_num_joints);

  for (size_t i = 0; i < _num_joints; ++i) {
    int dof_idx = _dof_indices[i];
    qdot(i) = _data->qvel[dof_idx];
  }

  Eigen::Vector<double, 6> v_current = J * qdot;
  Eigen::Vector<double, 6> v_target = Eigen::Vector<double, 6>::Zero();
  Eigen::Vector<double, 6> vel_error = v_target - v_current;

  Eigen::Vector<double, 6> Kp;
  Kp << Kp_pos, Kp_pos, Kp_pos, Kp_rot, Kp_rot, Kp_rot;
  Eigen::Vector<double, 6> Kd;
  Kd << Kd_pos, Kd_pos, Kd_pos, Kd_rot, Kd_rot, Kd_rot;
  Eigen::Vector<double, 6> u_task =
      Kp.cwiseProduct(pose_error) + Kd.cwiseProduct(vel_error);

  std::vector<mjtNum> M_dense(nv * nv);
  mj_fullM(_model, _data, M_dense.data());
  Eigen::Map<
      Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>
      M_full(M_dense.data(), nv, nv);
  Eigen::Matrix<double, 6, 6> M;
  for (size_t r = 0; r < _num_joints; ++r) {
    for (size_t c = 0; c < _num_joints; ++c) {
      M(r, c) = M_full(_dof_indices[r], _dof_indices[c]);
    }
  }

  auto ldlt = M.ldlt();
  Eigen::Matrix<double, 6, 6> M_inv =
      ldlt.solve(Eigen::Matrix<double, 6, 6>::Identity());
  // Eigen::Matrix<double, 6, 6> M_inv = M.inverse();

  // Lambda = (J * M^-1 * J^T)^-1 with regularization for numerical stability
  Eigen::Matrix<double, 6, 6> Lambda_inv = J * M_inv * J.transpose();
  Eigen::Matrix<double, 6, 6> Mx =
      (Lambda_inv + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity()).inverse();

  Eigen::VectorXd tau_task = J.transpose() * (Mx * u_task);

  Eigen::Matrix<double, 6, 6> Jbar = M_inv * J.transpose() * Mx;
  Eigen::Matrix<double, 6, 6> null_filter =
      Eigen::Matrix<double, 6, 6>::Identity() -
      (J.transpose() * Jbar.transpose());
  Eigen::VectorXd tau_null_desired = -Kd_null * (M * qdot);
  Eigen::VectorXd tau_null = null_filter * tau_null_desired;

  Eigen::VectorXd tau_bias(_num_joints);
  for (size_t i = 0; i < _num_joints; ++i) {
    tau_bias(i) = _data->qfrc_bias[_dof_indices[i]];
  }

  tau_out = tau_task + tau_null + tau_bias;
  for (size_t i = 0; i < _num_joints; ++i) {
    tau_out(i) = std::clamp(tau_out(i), -_torque_limits(i), _torque_limits(i));
  }
  return pos_error.norm() < eps_v && rot_error.norm() < eps_omega;
}

bool OscController::operator()(std::span<const double, 3> target_ee_pos,
                               std::span<const double, 3> target_ee_rotation,
                               std::span<double> tau_out) {

  Eigen::Vector3d pos(target_ee_pos[0], target_ee_pos[1], target_ee_pos[2]);
  Eigen::Matrix3d rotation = Utils::euler_to_rotation(
      target_ee_rotation[0], target_ee_rotation[1], target_ee_rotation[2]);

  assert(tau_out.size() == static_cast<std::size_t>(_num_joints));
  Eigen::VectorXd tau(_num_joints);
  bool reached = update(pos, rotation, tau);

  Eigen::Map<Eigen::VectorXd>(tau_out.data(), _num_joints) = tau;
  return reached;
}

} // namespace pnp::control
