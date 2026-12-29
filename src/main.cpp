#include <array>
#include <iostream>
#include <memory>
#include <span>
#include <vector>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "mujoco/mujoco.h"

#include "Trajectory.hpp"
#include "actuator_factory.hpp"
#include "app/helpers.hpp"
#include "app/state.hpp"
#include "app/viewer.hpp"
#include "ik_actuator.hpp"
#include "mujoco_raii.hpp"

using pnp::actuator::ActuatorFactory;
using pnp::actuator::ActuatorType;
using pnp::actuator::IkActuator;
using pnp::app::SimState;
using pnp::app::Viewer;
using pnp::traj::Trajectory3D;

void simulate_loop(mujoco_raii::ModelPtr &model, mujoco_raii::DataPtr &data,
                   Viewer &viewer) {

  ActuatorFactory actuator_factory;
  auto ik_actuator =
      std::dynamic_pointer_cast<IkActuator>(actuator_factory.create_actuator(
          ActuatorType::ACTUATOR_IK, "gripper_pinch", model.get(), data.get()));
  ik_actuator->set_max_iterations(50);

  std::array<double, 3> pos;
  pnp::app::get_cube_position(model.get(), data.get(), "my_cube", pos);

  SimState state;
  state.target_x = pos[0];
  state.target_y = pos[1];
  state.target_z = pos[2] - 0.2f;
  state.r_target_x = 3.14159f;
  state.r_target_y = 0.0f;
  state.r_target_z = -1.57079f;
  state.use_osc_controller = true;
  state.use_trajectory = false;

  state.reset_appstate = [&model, &data, &state, &pos]() {
    state.target_x = pos[0];
    state.target_y = pos[1];
    state.target_z = pos[2] - 0.2f;
    state.r_target_x = 3.14159f;
    state.r_target_y = 0.0f;
    state.r_target_z = -1.57079f;
    state.use_osc_controller = true;
    state.use_trajectory = false;
    mj_resetDataKeyframe(model.get(), data.get(), 0);
    mj_forward(model.get(), data.get());
  };

  auto osc_active = [&state]() {
    return state.use_trajectory || (state.use_osc_controller && !state.use_ik);
  };

  std::vector<double> timestamps;
  std::vector<double> waypoints;
  pnp::app::build_circle_trajectory(timestamps, waypoints);

  Trajectory3D traj;
  if (timestamps.size() < 1 || waypoints.size() != timestamps.size() * 3) {
    std::fprintf(stderr, "null_traj\n");
    return;
  } else {
    traj(timestamps, waypoints);
  }

  while (!viewer.should_close()) {

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    double target_pos[3] = {state.target_x, state.target_y, state.target_z};
    double target_rot[3] = {state.r_target_x, state.r_target_y,
                            state.r_target_z};

    // If trajectory mode is active, override target_pos from spline
    if (state.use_trajectory) {
      if (state.traj_start_time < 0.0) {
        state.traj_start_time = data->time; // record when we started
      }
      double elapsed = data->time - state.traj_start_time;
      if (!traj.is_finished(elapsed)) {
        double traj_pos[3];
        traj.evaluate_position(elapsed, traj_pos);
        target_pos[0] = traj_pos[0];
        target_pos[1] = traj_pos[1];
        target_pos[2] = traj_pos[2];
      } else {
        state.traj_start_time = data->time;
      }
    }
    const bool use_osc = osc_active();
    bool solved = false;
    mjtNum simstart = data->time;

    auto active_actuator = actuator_factory.create_actuator(
        use_osc ? ActuatorType::ACTUATOR_OSC : ActuatorType::ACTUATOR_IK,
        "gripper_pinch", model.get(), data.get());

    while (data->time - simstart < 1.0 / 60.0) {
      solved = active_actuator->update(target_pos, target_rot);
    }
    pnp::app::ui::draw_panel(state, solved, data->time, traj.end_time(),
                             traj.start_time(), state.reset_appstate);
    viewer.updateframe();
  }
}

void simulate(std::string &file) {

  mujoco_raii::ModelPtr model;
  mujoco_raii::DataPtr data;
  Viewer viewer;

  // mjfLogHandler lg_handler = mju_setLogHandler(error_handler);

  char error[1000];
  model.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
  if (!model) {
    std::cerr << "model not found: " << file;
  }
  data.reset(mj_makeData(model.get()));

  mj_resetDataKeyframe(model.get(), data.get(), 0);
  mj_forward(model.get(), data.get());
  viewer.setup(model, data);
  simulate_loop(model, data, viewer);
  // mju_setLogHandler(lg_handler);

  viewer.clean();
  data.reset();
  model.reset();
}

int main() {
  std::string file =
      std::string(MODEL_DIR) + "/universal_robots_ur5e/scene.xml";
  simulate(file);
  return 0;
}
