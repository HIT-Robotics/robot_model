#ifndef ROBOT_MODEL_CONSTRAINTS_UNIVERSAL_JOINT_CONSTRAINT_HPP
#define ROBOT_MODEL_CONSTRAINTS_UNIVERSAL_JOINT_CONSTRAINT_HPP

#include <pinocchio/fwd.hpp>
#include "robot_model/constraints/fixed_constraint.hpp"

namespace robot_model {

/// Universal (Cardan / Hooke) joint constraint.
///
/// Constrains 4 DOFs:
/// - 3 translation DOFs: p_p - p_c = 0
/// - 1 rotational DOF (orthogonality): (R_p * a_p)^T (R_c * a_c) = 0
///   keeping the parent and child joint axes perpendicular.
class UniversalJointConstraint : public FixedConstraint {
public:
    UniversalJointConstraint() = default;
    explicit UniversalJointConstraint(const urdf::ConstraintSharedPtr& urdf_data);

    pinocchio::Model& initialize(pinocchio::Model& model) override;
    int dim() const override { return 4; }

    Eigen::VectorXd h(const pinocchio::Model& model,
                      pinocchio::Data& data,
                      const Eigen::VectorXd& q) const override;

    Eigen::MatrixXd j(const pinocchio::Model& model,
                      pinocchio::Data& data) const override;

    Eigen::MatrixXd jp(const pinocchio::Model& model,
                       pinocchio::Data& data) const override;

protected:
    Eigen::Vector3d parent_axis_{1.0, 0.0, 0.0};
    Eigen::Vector3d child_axis_{0.0, 1.0, 0.0};
};

} // namespace robot_model

#endif // ROBOT_MODEL_CONSTRAINTS_UNIVERSAL_JOINT_CONSTRAINT_HPP
