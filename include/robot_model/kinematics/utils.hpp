#ifndef ROBOT_MODEL_KINEMATICS_UTILS_HPP
#define ROBOT_MODEL_KINEMATICS_UTILS_HPP

#include <pinocchio/fwd.hpp>
#include "robot_model/model/robot_model.hpp"
#include <Eigen/Dense>
#include <functional>

namespace robot_model {

// Evaluates the m-dimensional task correction/residual vector for the current model state.
using ResidualFn = std::function<Eigen::VectorXd(RobotModel& model)>;

// Evaluates the (m x nv) task Jacobian for the current model state.
using JacobianFn = std::function<Eigen::MatrixXd(RobotModel& model)>;

// Generic damped least-squares (Levenberg-Marquardt) solver over a masked subset of joints.
// Evaluates `jacobian` only when ||eval(model)|| > tol.
bool solveLM(
    RobotModel& model,
    const Eigen::VectorXi& mask,
    Eigen::VectorXd& q,
    const ResidualFn& eval,
    const JacobianFn& jacobian,
    double tol = 1e-6,
    int max_iterations = 100,
    double initial_damping = 1e-6,
    double min_damping = 1e-9,
    double max_damping = 1e3);

} // namespace robot_model

#endif // ROBOT_MODEL_KINEMATICS_UTILS_HPP
