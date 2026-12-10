#include "computed_torque_controller/computed_torque_controller.hpp"

#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

namespace computed_torque_controller {

bool ComputedTorqueController::planCartesianS(const Vector7& initial_q) {
  constexpr double kPositionTolerance = 1e-6;  // m
  constexpr double kOrientationTolerance = 1e-5;  // rad
  constexpr double kDampingSquared = 1e-6;
  constexpr double kMaxIkIncrement = 0.04;  // rad
  constexpr int kMaxIkIterations = 30;
  const Vector7 lower = q_lower_.array() + joint_limit_margin_;
  const Vector7 upper = q_upper_.array() - joint_limit_margin_;
  const auto within_limits = [&](const Vector7& q) {
    return q.allFinite() && (q.array() >= lower.array()).all() && (q.array() <= upper.array()).all();
  };
  if (!within_limits(initial_q)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Cartesian S start is outside the joint-limit margin");
    return false;
  }
  const auto forward_kinematics = [&](const Vector7& q) {
    for (std::size_t joint = 0; joint < kDof; ++joint) {
      model_q_[model_.joints[model_joint_ids_[joint]].idx_q()] = q[joint];
    }
    pinocchio::framesForwardKinematics(model_, *model_data_, model_q_);
    return model_data_->oMf[tcp_frame_id_];
  };

  const auto initial_pose = forward_kinematics(initial_q);
  cartesian_s_origin_ = initial_pose.translation();
  JointPathSpline::Knots knots;
  knots[0] = initial_q;
  Vector7 candidate = initial_q;
  using TaskVector = Eigen::Matrix<double, 6, 1>;
  using TaskMatrix = Eigen::Matrix<double, 6, 6>;
  using Jacobian = Eigen::Matrix<double, 6, 7>;
  // The model is validated as a seven-DoF fixed-base chain at configure time.
  Eigen::Matrix<double, 6, Eigen::Dynamic> model_jacobian(6, model_.nv);
  for (std::size_t knot = 1; knot <= JointPathSpline::kSegments; ++knot) {
    const double phase = static_cast<double>(knot) / JointPathSpline::kSegments;
    const Eigen::Vector3d desired = cartesian_s_origin_ +
        cartesianSOffset(phase, cartesian_s_length_, cartesian_s_amplitude_);
    bool converged = false;
    for (int iteration = 0; iteration < kMaxIkIterations; ++iteration) {
      const auto pose = forward_kinematics(candidate);
      TaskVector error;
      error.head<3>() = desired - pose.translation();
      error.tail<3>() = pinocchio::log3(initial_pose.rotation() * pose.rotation().transpose());
      if (error.head<3>().norm() <= kPositionTolerance &&
          error.tail<3>().norm() <= kOrientationTolerance) {
        converged = true;
        break;
      }

      model_jacobian.setZero();
      pinocchio::computeFrameJacobian(model_, *model_data_, model_q_, tcp_frame_id_,
                                     pinocchio::LOCAL_WORLD_ALIGNED, model_jacobian);
      Jacobian jacobian;
      for (std::size_t joint = 0; joint < kDof; ++joint) {
        jacobian.col(joint) = model_jacobian.col(model_.joints[model_joint_ids_[joint]].idx_v());
      }
      TaskMatrix normal = jacobian * jacobian.transpose();
      normal.diagonal().array() += kDampingSquared;
      Vector7 increment = jacobian.transpose() * normal.ldlt().solve(error);
      const double max_increment = increment.cwiseAbs().maxCoeff();
      if (max_increment > kMaxIkIncrement) {
        increment *= kMaxIkIncrement / max_increment;
      }
      candidate += increment;
      if (!within_limits(candidate)) {
        break;
      }
    }
    if (!converged || (candidate - knots[knot - 1]).cwiseAbs().maxCoeff() > kMaxIkIncrement) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cartesian S IK failed or changed branch at knot %zu", knot);
      return false;
    }
    knots[knot] = candidate;
  }

  cartesian_s_spline_.fit(knots);
  Vector7 velocity_limits;
  for (std::size_t joint = 0; joint < kDof; ++joint) {
    velocity_limits[joint] = model_.velocityLimit[model_.joints[model_joint_ids_[joint]].idx_v()];
  }
  const double velocity_scale = 3.0 * JointPathSpline::kSegments *
      peakNormalizedSpeed(trajectory_profile_) / trajectory_duration_;
  for (std::size_t segment = 0; segment < JointPathSpline::kSegments; ++segment) {
    const auto points = cartesian_s_spline_.controlPoints(segment);
    for (const auto& q : points) {
      if (!within_limits(q)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Cartesian S spline exceeds a joint position limit");
        return false;
      }
    }
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
      if (!((velocity_scale * (points[i + 1] - points[i]).cwiseAbs()).array() <=
            velocity_limits.array()).all()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Cartesian S spline exceeds a joint velocity limit");
        return false;
      }
    }
    // Check the fitted curve between IK knots as well as at the knots.
    for (double fraction : {0.25, 0.5, 0.75}) {
      const double phase = (static_cast<double>(segment) + fraction) / JointPathSpline::kSegments;
      const auto pose = forward_kinematics(cartesian_s_spline_.sample(phase).position);
      const Eigen::Vector3d desired = cartesian_s_origin_ +
          cartesianSOffset(phase, cartesian_s_length_, cartesian_s_amplitude_);
      if ((pose.translation() - desired).norm() > 5e-5 ||
          pinocchio::log3(initial_pose.rotation() * pose.rotation().transpose()).norm() > 1e-4) {
        RCLCPP_ERROR(get_node()->get_logger(), "Cartesian S spline deviates from requested TCP pose");
        return false;
      }
    }
  }
  return true;
}

}  // namespace computed_torque_controller
