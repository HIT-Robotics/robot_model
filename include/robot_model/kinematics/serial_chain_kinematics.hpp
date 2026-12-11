#ifndef ROBOT_MODEL_KINEMATICS_SERIAL_CHAIN_KINEMATICS_HPP
#define ROBOT_MODEL_KINEMATICS_SERIAL_CHAIN_KINEMATICS_HPP

#include <pinocchio/fwd.hpp>
#include "robot_model/model/robot_model.hpp"
#include <Eigen/Dense>
#include <string>
#include <tuple>

namespace robot_model {

// calculate kinematic properties of a body in the tree structure
// returns {pose, velocity, acceleration}
std::tuple<Eigen::VectorXd, Eigen::VectorXd, Eigen::VectorXd> forwardKinematics(
    RobotModel& model, 
    const std::string& link, 
    const Eigen::VectorXd* q = nullptr, 
    const Eigen::VectorXd* qp = nullptr, 
    const Eigen::VectorXd* qpp = nullptr);

// solve inverse kinematics for a serial chain to a target 6D pose [x, y, z, roll, pitch, yaw]
// returns {q_solution, joint_mask, success}
std::tuple<Eigen::VectorXd, Eigen::VectorXi, bool> inverseKinematics(
    RobotModel& model,
    const std::string& link,
    const Eigen::VectorXd& target_pose,
    const Eigen::VectorXd* q0 = nullptr,
    double tol = 1e-6,
    int max_iterations = 100,
    double damping = 1e-6);

[[deprecated("Use forwardKinematics() instead")]]
std::tuple<Eigen::VectorXd, Eigen::VectorXd, Eigen::VectorXd> calcBodyKinematics(
    RobotModel& model, 
    const std::string& link, 
    const Eigen::VectorXd* q = nullptr, 
    const Eigen::VectorXd* qp = nullptr, 
    const Eigen::VectorXd* qpp = nullptr);

} // namespace robot_model

#endif // ROBOT_MODEL_KINEMATICS_SERIAL_CHAIN_KINEMATICS_HPP
