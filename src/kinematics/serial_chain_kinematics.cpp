#include "robot_model/kinematics/serial_chain_kinematics.hpp"
#include "robot_model/kinematics/utils.hpp"
#include <iostream>
#include <stdexcept>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/math/rpy.hpp>
#include <pinocchio/spatial/explog.hpp>

namespace robot_model {

// calc the kinematics of a specified link from base
// using pinocchio's forward kinematics algorithms to calculate the
// pose, velocity and acceleration of a body frame
std::tuple<Eigen::VectorXd, Eigen::VectorXd, Eigen::VectorXd> forwardKinematics(
    RobotModel& model, 
    const std::string& link_name, 
    const Eigen::VectorXd* q, 
    const Eigen::VectorXd* qp, 
    const Eigen::VectorXd* qpp)
{
    auto frame_id = model.getModel().getFrameId(link_name);
    
    if (q) {
        model.updateData(*q, qp, qpp);
    }

    const auto& position = model.getData().oMf[frame_id];
    Eigen::Vector3d translation = position.translation();
    Eigen::Vector3d rpy = pinocchio::rpy::matrixToRpy(position.rotation());

    Eigen::VectorXd pose(6);
    pose << translation, rpy;

    auto speed = pinocchio::getFrameVelocity(model.getModel(), model.getData(), frame_id, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);
    Eigen::VectorXd speed_vec(6);
    speed_vec << speed.linear(), speed.angular();

    auto acceleration = pinocchio::getFrameClassicalAcceleration(model.getModel(), model.getData(), frame_id, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);
    Eigen::VectorXd acceleration_vec(6);
    acceleration_vec << acceleration.linear(), acceleration.angular();

    return {pose, speed_vec, acceleration_vec};
}

std::tuple<Eigen::VectorXd, Eigen::VectorXd, Eigen::VectorXd> calcBodyKinematics(
    RobotModel& model, 
    const std::string& link_name, 
    const Eigen::VectorXd* q, 
    const Eigen::VectorXd* qp, 
    const Eigen::VectorXd* qpp)
{

    std::cerr << "[DEPRECATED] robot_model::calcBodyKinematics() is deprecated; use forwardKinematics() instead." << std::endl;
    return forwardKinematics(model, link_name, q, qp, qpp);
}

std::tuple<Eigen::VectorXd, Eigen::VectorXi, bool> inverseKinematics(
    RobotModel& model,
    const std::string& link,
    const Eigen::VectorXd& target_pose,
    const Eigen::VectorXd* q0,
    double tol,
    int max_iterations,
    double damping)
{
    if (target_pose.size() != 6) {
        throw std::invalid_argument("target_pose must be a 6D vector [x, y, z, roll, pitch, yaw]");
    }

    const auto& pin_model = model.getModel();
    if (!pin_model.existFrame(link)) {
        throw std::invalid_argument("Frame '" + link + "' does not exist in model");
    }
    const auto frame_id = pin_model.getFrameId(link);

    // Build mask for all joints along the serial chain from root to link.
    const Eigen::VectorXi mask = model.getJoints().getChainMask(pin_model, link);

    const pinocchio::SE3 target_se3(
        pinocchio::rpy::rpyToMatrix(target_pose.tail<3>()),
        target_pose.head<3>());

    Eigen::VectorXd q = q0 ? model.normalizeRotationalJoints(*q0) : model.q_motion();
    const bool success = solveLM(
        model, mask, q,
        [frame_id, &target_se3](RobotModel& m) -> Eigen::VectorXd {
            const pinocchio::SE3& T_cur = m.getData().oMf[frame_id];
            return pinocchio::log6(T_cur.actInv(target_se3)).toVector();
        },
        [frame_id](RobotModel& m) -> Eigen::MatrixXd {
            Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, m.getModel().nv);
            pinocchio::computeFrameJacobian(
                m.getModel(), m.getData(), m.q_state(), frame_id, pinocchio::LOCAL, J);
            return J;
        },
        tol, max_iterations, damping);
    return {q, mask, success};
}

} // namespace robot_model
