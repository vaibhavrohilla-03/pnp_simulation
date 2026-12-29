#pragma once

#include "Utils.hpp"
#include "mujoco/mujoco.h"
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace pnp::actuator {

enum class ActuatorType {

  ACTUATOR_IK = 0,
  ACTUATOR_OSC = 1

};

class Actuator {

public:
  inline Actuator(const std::string &ee_site, mjModel *model, mjData *data)
      : _ee_site(ee_site), _ee_site_id(-1), _num_joints(0), _model(model),
        _data(data) {

    _ee_site_id = mj_name2id(_model, mjOBJ_SITE, _ee_site.c_str());
    if (_ee_site_id == -1) {
      throw std::invalid_argument("Actuator: unknown site '" + _ee_site + "'");
    }

    auto chain =
        Utils::get_kinematic_chain(_model, _model->site_bodyid[_ee_site_id]);
    _kinematic_tree = chain.bodies;
    _qpos_indices = chain.qpos_indices;
    _dof_indices = chain.dof_indices;
    _num_joints = _qpos_indices.size();

    _actuator_indices.reserve(_num_joints);
    for (int dof : _dof_indices) {
      int jnt_id = _model->dof_jntid[dof];
      int matched = -1;
      for (int a = 0; a < _model->nu; ++a) {
        if (_model->actuator_trntype[a] == mjTRN_JOINT &&
            _model->actuator_trnid[2 * a] == jnt_id) {
          matched = a;
          break;
        }
      }
      if (matched == -1) {
        const char *name = mj_id2name(_model, mjOBJ_JOINT, jnt_id);
        throw std::invalid_argument(
            "Actuator: no actuator for joint '" +
            (name ? std::string(name) : std::to_string(jnt_id)) + "'");
      }
      _actuator_indices.push_back(matched);
    }
  }

  Actuator(const Actuator &) = delete;
  Actuator &operator=(const Actuator &) = delete;

  virtual ~Actuator() = default;

  virtual bool update(std::span<const double, 3> target_pos,
                      std::span<const double, 3> target_rot) = 0;

  inline virtual void on_activate() {}
  inline virtual void on_deactivate() {}

protected:
  std::string _ee_site;
  int _ee_site_id;
  int _num_joints;

  std::vector<int> _kinematic_tree;
  std::vector<int> _qpos_indices;
  std::vector<int> _dof_indices;
  std::vector<int> _actuator_indices;
  mjModel *_model;
  mjData *_data;
};
} // namespace pnp::actuator
