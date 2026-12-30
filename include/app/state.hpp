#pragma once

#include <functional>

namespace pnp::app {

using ResetAppstate = std::function<void()>;
using OnModeChange = std::function<void()>;

struct SimState {
  float target_x = 0.0f, target_y = 0.0f, target_z = 0.0f;
  float r_target_x = 0.0f, r_target_y = 0.0f, r_target_z = 0.0f;

  bool use_osc_controller = true;
  bool use_ik = false;
  bool use_trajectory = false;

  double traj_start_time = -1.0;
};

struct StateCallbacks {

  ResetAppstate reset_appstate;
  OnModeChange on_mode_change;
};

} // namespace pnp::app
