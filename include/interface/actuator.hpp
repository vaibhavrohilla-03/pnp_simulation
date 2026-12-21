#pragma once

#include "Utils.hpp"
#include "mujoco/mujoco.h"
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace pnp::actuator {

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
  }

  Actuator(const Actuator &) = delete;
  Actuator &operator=(const Actuator &) = delete;

  virtual ~Actuator() = default;
  virtual bool update(std::span<const double, 3> target_pos,
                      std::span<const double, 3> target_rot) = 0;
  virtual void step() = 0;

protected:
  std::string _ee_site;
  int _ee_site_id;
  int _num_joints;
  std::vector<int> _kinematic_tree;
  std::vector<int> _qpos_indices;
  std::vector<int> _dof_indices;

  mjModel *_model;
  mjData *_data;
};
} // namespace pnp::actuator
