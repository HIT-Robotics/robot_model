#include "robot_model/kinematics/utils.hpp"
#include <algorithm>

namespace robot_model {

bool solveLM(
    RobotModel& model,
    const Eigen::VectorXi& mask,
    Eigen::VectorXd& q,
    const ResidualFn& eval,
    const JacobianFn& jacobian,
    double tol,
    int max_iterations,
    double initial_damping,
    double min_damping,
    double max_damping)
{
    const int nv = model.getModel().nv;
    const double tol_sq = tol * tol;
    double lambda = initial_damping;

    model.updateData(q);
    Eigen::VectorXd err = eval(model);
    double err_sq = err.squaredNorm();

    for (int iter = 0; iter < max_iterations; ++iter) {
        if (err_sq <= tol_sq) {
            return true;
        }

        Eigen::MatrixXd J = jacobian(model);
        for (int col = 0; col < nv; ++col) {
            if (!mask(col)) {
                J.col(col).setZero();
            }
        }

        Eigen::MatrixXd JJt = J * J.transpose();
        JJt.diagonal().array() += lambda;
        const Eigen::VectorXd dq = J.transpose() * JJt.ldlt().solve(err);
        if (!dq.allFinite()) {
            lambda = std::min(lambda * 10.0, max_damping);
            continue;
        }

        const Eigen::VectorXd q_next = model.normalizeRotationalJoints(q + dq);
        model.updateData(q_next);
        const Eigen::VectorXd err_next = eval(model);
        const double err_next_sq = err_next.squaredNorm();

        if (err_next_sq < err_sq) {
            q = q_next;
            err = err_next;
            err_sq = err_next_sq;
            lambda = std::max(lambda / 10.0, min_damping);
        } else {
            model.updateData(q);
            lambda = std::min(lambda * 10.0, max_damping);
        }
    }

    return err_sq <= tol_sq;
}

} // namespace robot_model
