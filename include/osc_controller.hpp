#pragma once
#include "mujoco/mujoco.h"
#include <Eigen/Eigen>
#include <span>
#include <vector>

namespace pnp::control {

class OscController {

    public:
        OscController(int ee_site_id, std::span<const int> dof_indices,
                      std::span<const double> torque_limits, mjModel* model,
                      const mjData* data);
        double Kp_pos, Kd_pos;
        double Kp_rot, Kd_rot;
        double Kp_null, Kd_null;

        bool operator()(std::span<const double, 3> target_ee_pos, 
                    std::span<const double, 3> target_ee_rotation, 
                    std::span<double> tau_out);

    private:
        bool update(const Eigen::Vector3d& target_pos, 
                    const Eigen::Matrix3d& target_rot, 
                    Eigen::VectorXd& tau_out);

        int _ee_site_id;

        size_t _num_joints;
        
        std::vector<int> _dof_indices;
        
        Eigen::VectorXd _torque_limits;

        mjModel* _model;
        const mjData* _data;
    
};

}
