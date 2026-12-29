#ifndef ROBOT_MODEL_KINEMATICS_LEVENBERG_MARQUARDT_HPP
#define ROBOT_MODEL_KINEMATICS_LEVENBERG_MARQUARDT_HPP

#include <pinocchio/fwd.hpp>
#include "robot_model/model/robot_model.hpp"
#include <Eigen/Core>
#include <utility>
#include <variant>

namespace robot_model {

    // enumeration to describe the desired robot configuration regarding the passive angles of a delta robot. Upper meas that the endeffector lies above the first passive joints. Default value is LOWER
enum class RobotConfiguration {
    UPPER,
    LOWER
};

// Using Levenberg-Marquardt Algorithm to solve the kinematics based on the constraints
[[deprecated("Use solveConstraints() instead")]]
std::pair<Eigen::VectorXd, bool> levenbergMarquardt(
    RobotModel& robot_model, 
    std::variant<Eigen::VectorXi, CoordinateType> mask_independent, 
    const Eigen::VectorXd* q0 = nullptr, 
    double tol = 1e-6, 
    int max_iterations = 50, 
    int max_step_line_search = 10);

// Solve loop-closure constraints using the generic solveLM solver (without line search)
std::pair<Eigen::VectorXd, bool> solveConstraints(
    RobotModel& robot_model,
    std::variant<Eigen::VectorXi, CoordinateType> mask_independent,
    const Eigen::VectorXd* q0 = nullptr,
    double tol = 1e-6,
    int max_iterations = 50,
    double damping = 1e-6);

// Calculate a valid motion state from a seed configuration
std::pair<Eigen::VectorXd, bool> calcValidMotionState(
    RobotModel& model,
    const Eigen::VectorXd& q0,
    double tol = 1e-10,
    int num_iterations = 100,
    double damping = 1e-6);

// calculate a valid motion state based on the Levenberg Marquardt algorithm
[[deprecated("Use calcValidMotionState(model, q0, ...) or solveConstraints() instead")]]
std::pair<Eigen::VectorXd, bool> calcValidMotionState(
    RobotModel& model,
    RobotConfiguration configuration = RobotConfiguration::LOWER,
    double tol = 1e-10,
    int num_iterations = 100,
    int max_step_line_search = 10);

} // namespace robot_model

#endif // ROBOT_MODEL_KINEMATICS_LEVENBERG_MARQUARDT_HPP
