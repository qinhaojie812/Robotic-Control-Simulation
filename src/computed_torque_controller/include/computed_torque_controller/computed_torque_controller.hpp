#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <controller_interface/controller_interface.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <rclcpp/publisher.hpp>
#include <realtime_tools/realtime_publisher.hpp>

#include "computed_torque_controller/cartesian_s_trajectory.hpp"
#include "computed_torque_controller/msg/computed_torque_debug.hpp"
#include "computed_torque_controller/quintic_trajectory.hpp"

namespace computed_torque_controller {

class ComputedTorqueController : public controller_interface::ControllerInterface {
 public:
  static constexpr std::size_t kDof = 7;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                            const rclcpp::Duration& period) override;

 private:
  using Vector7 = Eigen::Matrix<double, 7, 1>;
  using Matrix7 = Eigen::Matrix<double, 7, 7>;
  using Debug = computed_torque_controller::msg::ComputedTorqueDebug;

  enum class Mode : uint8_t { kPd = 0, kPdGravity = 1, kInverseDynamicsFf = 2, kCtc = 3 };
  enum class TrajectoryShape { kJointOffset, kCartesianS };

  bool readParameters();
  bool loadPinocchioModel();
  bool bindInterfaces();
  bool planCartesianS(const Vector7& initial_q);
  void restartTrajectory(const rclcpp::Time& time, const Vector7& q);
  double sampleTrajectory(double elapsed, Vector7& q_d, Vector7& dq_d, Vector7& ddq_d) const;
  Eigen::Vector3d tcpPosition(const Vector7& q);
  void publishDebug(const rclcpp::Time& time, double elapsed, double period_sec,
                    double computation_sec, const Vector7& q, const Vector7& dq,
                    const Vector7& ddq_estimated, const Vector7& q_d, const Vector7& dq_d,
                    const Vector7& ddq_d, const Vector7& q_error, const Vector7& dq_error,
                    const Vector7& acceleration_command, const Vector7& tau_inertia,
                    const Vector7& tau_feedback, const Vector7& tau_coriolis,
                    const Vector7& tau_gravity, const Vector7& tau_friction,
                    const Vector7& tau_requested, const Vector7& tau_limited,
                    const Vector7& tau_command, const Vector7& tau_applied,
                    const Vector7& tau_measured, const Eigen::Vector3d& tcp_actual,
                    const Eigen::Vector3d& tcp_desired, bool saturated, bool rate_limited,
                    bool restarted);

  std::array<std::string, kDof> joint_names_{};
  std::array<std::size_t, kDof> command_indices_{};
  std::array<std::size_t, kDof> position_indices_{};
  std::array<std::size_t, kDof> velocity_indices_{};
  std::array<std::size_t, kDof> effort_indices_{};
  std::array<std::size_t, 6> wrench_indices_{};
  std::array<pinocchio::JointIndex, kDof> model_joint_ids_{};

  std::string robot_type_{"fr3"};
  std::string arm_prefix_;
  std::string tcp_frame_{"fr3_link8"};
  std::string mode_name_{"ctc"};
  std::string trajectory_profile_name_{"septic"};
  std::string trajectory_shape_name_{"joint_offset"};
  std::string debug_topic_{"~/debug"};
  Mode mode_{Mode::kCtc};
  TrajectoryProfile trajectory_profile_{TrajectoryProfile::kSeptic};
  TrajectoryShape trajectory_shape_{TrajectoryShape::kJointOffset};
  bool hardware_adds_gravity_{true};
  bool use_friction_{false};
  bool use_external_wrench_{true};
  bool repeat_trajectory_{false};

  Vector7 trajectory_offset_{Vector7::Zero()};
  Vector7 q_lower_{Vector7::Zero()};
  Vector7 q_upper_{Vector7::Zero()};
  Vector7 effort_limits_{Vector7::Zero()};
  Vector7 effort_rate_limits_{Vector7::Zero()};
  double effort_command_rate_limit_{0.0};
  Vector7 torque_kp_{Vector7::Zero()};
  Vector7 torque_kd_{Vector7::Zero()};
  Vector7 ctc_kp_{Vector7::Zero()};
  Vector7 ctc_kd_{Vector7::Zero()};
  Vector7 viscous_friction_{Vector7::Zero()};
  Vector7 coulomb_friction_{Vector7::Zero()};
  double friction_velocity_scale_{0.02};
  double trajectory_duration_{6.0};
  double trajectory_hold_time_{2.0};
  double cartesian_s_length_{0.06};
  double cartesian_s_amplitude_{0.02};
  double joint_limit_margin_{0.05};
  double debug_publish_rate_{100.0};
  double acceleration_filter_cutoff_{30.0};
  double reset_position_jump_threshold_{0.35};

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> model_data_;
  pinocchio::FrameIndex tcp_frame_id_{0};
  Eigen::VectorXd model_q_;
  Eigen::VectorXd model_dq_;

  Vector7 trajectory_start_{Vector7::Zero()};
  Vector7 trajectory_goal_{Vector7::Zero()};
  JointPathSpline cartesian_s_spline_;
  Eigen::Vector3d cartesian_s_origin_{Eigen::Vector3d::Zero()};
  bool cartesian_s_plan_active_{false};
  Vector7 previous_q_{Vector7::Zero()};
  Vector7 previous_dq_{Vector7::Zero()};
  Vector7 filtered_ddq_{Vector7::Zero()};
  Vector7 previous_tau_total_{Vector7::Zero()};
  Vector7 previous_tau_command_{Vector7::Zero()};
  rclcpp::Time trajectory_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  bool have_previous_sample_{false};
  bool awaiting_first_update_{true};
  double debug_period_{0.01};
  double debug_elapsed_{0.0};

  rclcpp::Publisher<Debug>::SharedPtr debug_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Debug>> realtime_debug_publisher_;
};

}  // namespace computed_torque_controller
