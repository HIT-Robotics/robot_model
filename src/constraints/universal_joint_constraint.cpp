#include "robot_model/constraints/universal_joint_constraint.hpp"
#include <pinocchio/algorithm/frames.hpp>
#include <stdexcept>

namespace robot_model {

UniversalJointConstraint::UniversalJointConstraint(const urdf::ConstraintSharedPtr& urdf_data)
    : FixedConstraint(urdf_data)
{}

pinocchio::Model& UniversalJointConstraint::initialize(pinocchio::Model& model) {
    FixedConstraint::initialize(model);

    parent_axis_ = Eigen::Vector3d(
        urdf_data_->parent_axis.x, urdf_data_->parent_axis.y, urdf_data_->parent_axis.z);
    child_axis_ = Eigen::Vector3d(
        urdf_data_->child_axis.x, urdf_data_->child_axis.y, urdf_data_->child_axis.z);

    if (parent_axis_.norm() < 1e-12) {
        throw std::invalid_argument(
            "Universal constraint '" + urdf_data_->name + "' has zero-length parent_axis");
    }
    if (child_axis_.norm() < 1e-12) {
        throw std::invalid_argument(
            "Universal constraint '" + urdf_data_->name + "' has zero-length child_axis");
    }

    parent_axis_.normalize();
    child_axis_.normalize();
    return model;
}

Eigen::VectorXd UniversalJointConstraint::h(const pinocchio::Model& /*model*/,
                                            pinocchio::Data& data,
                                            const Eigen::VectorXd& /*q*/) const {
    const Eigen::Vector3d p_p = data.oMf[parent_id_].translation();
    const Eigen::Vector3d p_c = data.oMf[child_id_].translation();

    const Eigen::Vector3d u = data.oMf[parent_id_].rotation() * parent_axis_;
    const Eigen::Vector3d v = data.oMf[child_id_].rotation() * child_axis_;

    Eigen::VectorXd res(4);
    res.head<3>() = p_p - p_c;
    res(3) = u.dot(v);
    return res;
}

Eigen::MatrixXd UniversalJointConstraint::j(const pinocchio::Model& model,
                                            pinocchio::Data& data) const {
    pinocchio::Data::Matrix6x Jp = pinocchio::Data::Matrix6x::Zero(6, model.nv);
    pinocchio::Data::Matrix6x Jc = pinocchio::Data::Matrix6x::Zero(6, model.nv);

    pinocchio::getFrameJacobian(model, data, parent_id_,
                                pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jp);
    pinocchio::getFrameJacobian(model, data, child_id_,
                                pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jc);

    const Eigen::Vector3d u = data.oMf[parent_id_].rotation() * parent_axis_;
    const Eigen::Vector3d v = data.oMf[child_id_].rotation() * child_axis_;
    const Eigen::Vector3d n = u.cross(v);

    Eigen::MatrixXd res(4, model.nv);
    res.topRows<3>() = Jp.topRows<3>() - Jc.topRows<3>();
    res.row(3) = n.transpose() * (Jp.bottomRows<3>() - Jc.bottomRows<3>());
    return res;
}

Eigen::MatrixXd UniversalJointConstraint::jp(const pinocchio::Model& model,
                                             pinocchio::Data& data) const {
    pinocchio::Data::Matrix6x Jp     = pinocchio::Data::Matrix6x::Zero(6, model.nv);
    pinocchio::Data::Matrix6x Jc     = pinocchio::Data::Matrix6x::Zero(6, model.nv);
    pinocchio::Data::Matrix6x Jp_dot = pinocchio::Data::Matrix6x::Zero(6, model.nv);
    pinocchio::Data::Matrix6x Jc_dot = pinocchio::Data::Matrix6x::Zero(6, model.nv);

    pinocchio::getFrameJacobian(model, data, parent_id_,
                                pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jp);
    pinocchio::getFrameJacobian(model, data, child_id_,
                                pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jc);
    pinocchio::getFrameJacobianTimeVariation(model, data, parent_id_,
                                             pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jp_dot);
    pinocchio::getFrameJacobianTimeVariation(model, data, child_id_,
                                             pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jc_dot);

    const Eigen::Vector3d u = data.oMf[parent_id_].rotation() * parent_axis_;
    const Eigen::Vector3d v = data.oMf[child_id_].rotation() * child_axis_;

    const pinocchio::Motion v_p = pinocchio::getFrameVelocity(
        model, data, parent_id_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);
    const pinocchio::Motion v_c = pinocchio::getFrameVelocity(
        model, data, child_id_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);

    const Eigen::Vector3d u_dot = v_p.angular().cross(u);
    const Eigen::Vector3d v_dot = v_c.angular().cross(v);

    const Eigen::Vector3d n = u.cross(v);
    const Eigen::Vector3d n_dot = u_dot.cross(v) + u.cross(v_dot);

    Eigen::MatrixXd res(4, model.nv);
    res.topRows<3>() = Jp_dot.topRows<3>() - Jc_dot.topRows<3>();
    res.row(3) = n_dot.transpose() * (Jp.bottomRows<3>() - Jc.bottomRows<3>())
               + n.transpose() * (Jp_dot.bottomRows<3>() - Jc_dot.bottomRows<3>());
    return res;
}

} // namespace robot_model
