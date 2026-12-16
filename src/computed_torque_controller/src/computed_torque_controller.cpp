#include "computed_torque_controller/computed_torque_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tinyxml2.h>

namespace computed_torque_controller {
namespace {

template <typename Derived>
bool allFinite(const Eigen::MatrixBase<Derived>& value) {
  return value.array().isFinite().all();
}

template <std::size_t N>
std::array<double, N> toArray(const Eigen::Matrix<double, static_cast<int>(N), 1>& value) {
  std::array<double, N> result{};
  Eigen::Map<Eigen::Matrix<double, static_cast<int>(N), 1>>(result.data()) = value;
  return result;
}

}  // namespace

controller_interface::CallbackReturn ComputedTorqueController::on_init() {
  try {
    auto_declare("robot_type", robot_type_);
    auto_declare("arm_prefix", arm_prefix_);
    auto_declare("tcp_frame", tcp_frame_);
    auto_declare("control_mode", mode_name_);
    auto_declare("debug_topic", debug_topic_);
    auto_declare("hardware_adds_gravity", hardware_adds_gravity_);
    auto_declare("use_friction", use_friction_);
    auto_declare("use_external_wrench", use_external_wrench_);
    auto_declare("repeat_trajectory", repeat_trajectory_);
    auto_declare("trajectory_profile", trajectory_profile_name_);
    auto_declare("trajectory_shape", trajectory_shape_name_);
    auto_declare("trajectory_duration", trajectory_duration_);
    auto_declare("trajectory_hold_time", trajectory_hold_time_);
    auto_declare("cartesian_s_length", cartesian_s_length_);
    auto_declare("cartesian_s_amplitude", cartesian_s_amplitude_);
    auto_declare("joint_limit_margin", joint_limit_margin_);
    auto_declare("debug_publish_rate", debug_publish_rate_);
    auto_declare("acceleration_filter_cutoff", acceleration_filter_cutoff_);
    auto_declare("reset_position_jump_threshold", reset_position_jump_threshold_);
    auto_declare("friction_velocity_scale", friction_velocity_scale_);
    auto_declare<std::vector<double>>("trajectory_offset", {});
    auto_declare<std::vector<double>>("position_lower_limits", {});
    auto_declare<std::vector<double>>("position_upper_limits", {});
    auto_declare<std::vector<double>>("effort_limits", {});
    auto_declare<std::vector<double>>("effort_rate_limits", {});
    auto_declare("effort_command_rate_limit", effort_command_rate_limit_);
    auto_declare<std::vector<double>>("torque_kp", {});
    auto_declare<std::vector<double>>("torque_kd", {});
    auto_declare<std::vector<double>>("ctc_kp", {});
    auto_declare<std::vector<double>>("ctc_kd", {});
    auto_declare<std::vector<double>>("viscous_friction", {});
    auto_declare<std::vector<double>>("coulomb_friction", {});
  } catch (const std::exception& exception) {
    fprintf(stderr, "ComputedTorqueController initialization failed: %s\n", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
ComputedTorqueController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& joint_name : joint_names_) {
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

controller_interface::InterfaceConfiguration ComputedTorqueController::state_interface_configuration()
    const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& joint_name : joint_names_) {
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  if (use_external_wrench_) {
    const std::string sensor_name = arm_prefix_ + robot_type_ + "_tcp";
    for (const char* interface_name : {"force.x", "force.y", "force.z", "torque.x",
                                        "torque.y", "torque.z"}) {
      config.names.push_back(sensor_name + "/" + interface_name);
    }
  }
  return config;
}

bool ComputedTorqueController::readParameters() {
  const auto node = get_node();
  node->get_parameter("robot_type", robot_type_);
  node->get_parameter("arm_prefix", arm_prefix_);
  node->get_parameter("tcp_frame", tcp_frame_);
  node->get_parameter("control_mode", mode_name_);
  node->get_parameter("debug_topic", debug_topic_);
  node->get_parameter("hardware_adds_gravity", hardware_adds_gravity_);
  node->get_parameter("use_friction", use_friction_);
  node->get_parameter("use_external_wrench", use_external_wrench_);
  node->get_parameter("repeat_trajectory", repeat_trajectory_);
  node->get_parameter("trajectory_profile", trajectory_profile_name_);
  node->get_parameter("trajectory_shape", trajectory_shape_name_);
  node->get_parameter("trajectory_duration", trajectory_duration_);
  node->get_parameter("trajectory_hold_time", trajectory_hold_time_);
  node->get_parameter("cartesian_s_length", cartesian_s_length_);
  node->get_parameter("cartesian_s_amplitude", cartesian_s_amplitude_);
  node->get_parameter("joint_limit_margin", joint_limit_margin_);
  node->get_parameter("debug_publish_rate", debug_publish_rate_);
  node->get_parameter("acceleration_filter_cutoff", acceleration_filter_cutoff_);
  node->get_parameter("reset_position_jump_threshold", reset_position_jump_threshold_);
  node->get_parameter("friction_velocity_scale", friction_velocity_scale_);

  if (!arm_prefix_.empty() && arm_prefix_.back() != '_') {
    arm_prefix_ += "_";
  }
  for (std::size_t index = 0; index < kDof; ++index) {
    joint_names_[index] = arm_prefix_ + robot_type_ + "_joint" + std::to_string(index + 1);
  }

  auto read_vector = [&](const std::string& name, Vector7& target) -> bool {
    std::vector<double> values;
    if (!node->get_parameter(name, values) || values.size() != kDof) {
      RCLCPP_ERROR(node->get_logger(), "Parameter '%s' must contain exactly 7 values", name.c_str());
      return false;
    }
    target = Eigen::Map<const Vector7>(values.data());
    return allFinite(target);
  };

  bool valid = true;
  valid &= read_vector("trajectory_offset", trajectory_offset_);
  valid &= read_vector("position_lower_limits", q_lower_);
  valid &= read_vector("position_upper_limits", q_upper_);
  valid &= read_vector("effort_limits", effort_limits_);
  valid &= read_vector("effort_rate_limits", effort_rate_limits_);
  node->get_parameter("effort_command_rate_limit", effort_command_rate_limit_);
  valid &= std::isfinite(effort_command_rate_limit_) && effort_command_rate_limit_ >= 0.0;
  valid &= read_vector("torque_kp", torque_kp_);
  valid &= read_vector("torque_kd", torque_kd_);
  valid &= read_vector("ctc_kp", ctc_kp_);
  valid &= read_vector("ctc_kd", ctc_kd_);
  valid &= read_vector("viscous_friction", viscous_friction_);
  valid &= read_vector("coulomb_friction", coulomb_friction_);

  if (mode_name_ == "pd") {
    mode_ = Mode::kPd;
  } else if (mode_name_ == "pd_g") {
    mode_ = Mode::kPdGravity;
  } else if (mode_name_ == "inverse_dynamics_ff") {
    mode_ = Mode::kInverseDynamicsFf;
  } else if (mode_name_ == "ctc") {
    mode_ = Mode::kCtc;
  } else {
    RCLCPP_ERROR(node->get_logger(),
                 "Unknown control_mode '%s'; choose pd, pd_g, inverse_dynamics_ff, or ctc",
                 mode_name_.c_str());
    valid = false;
  }

  if (trajectory_profile_name_ == "septic") {
    trajectory_profile_ = TrajectoryProfile::kSeptic;
  } else if (trajectory_profile_name_ == "quintic") {
    trajectory_profile_ = TrajectoryProfile::kQuintic;
  } else {
    RCLCPP_ERROR(node->get_logger(), "Unknown trajectory_profile '%s'; choose septic or quintic",
                 trajectory_profile_name_.c_str());
    valid = false;
  }

  if (trajectory_shape_name_ == "cartesian_s") {
    trajectory_shape_ = TrajectoryShape::kCartesianS;
    valid &= std::isfinite(cartesian_s_length_) && cartesian_s_length_ > 0.0;
    valid &= std::isfinite(cartesian_s_amplitude_) && cartesian_s_amplitude_ >= 0.0;
  } else if (trajectory_shape_name_ == "joint_offset") {
    trajectory_shape_ = TrajectoryShape::kJointOffset;
  } else {
    RCLCPP_ERROR(node->get_logger(), "Unknown trajectory_shape '%s'; choose cartesian_s or joint_offset",
                 trajectory_shape_name_.c_str());
    valid = false;
  }

  valid &= std::isfinite(trajectory_duration_) && trajectory_duration_ > 0.0;
  valid &= std::isfinite(trajectory_hold_time_) && trajectory_hold_time_ >= 0.0;
  valid &= debug_publish_rate_ > 0.0 && acceleration_filter_cutoff_ > 0.0;
  valid &= friction_velocity_scale_ > 0.0 && joint_limit_margin_ >= 0.0;
  valid &= (q_lower_.array() + 2.0 * joint_limit_margin_ < q_upper_.array()).all();
  valid &= reset_position_jump_threshold_ > 0.0;
  valid &= (ctc_kp_.array() >= 0.0).all() && (ctc_kd_.array() >= 0.0).all();
  valid &= (torque_kp_.array() >= 0.0).all() && (torque_kd_.array() >= 0.0).all();
  valid &= (viscous_friction_.array() >= 0.0).all() && (coulomb_friction_.array() >= 0.0).all();
  valid &= (effort_limits_.array() > 0.0).all();
  valid &= (effort_rate_limits_.array() > 0.0).all();
  if (!valid) {
    RCLCPP_ERROR(node->get_logger(), "Invalid computed-torque controller parameters");
  }
  debug_period_ = 1.0 / std::max(debug_publish_rate_, 1.0);
  return valid;
}

bool ComputedTorqueController::loadPinocchioModel() {
  const auto node = get_node();
  const auto& description = get_robot_description();
  tinyxml2::XMLDocument xml;
  if (xml.Parse(description.c_str()) != tinyxml2::XML_SUCCESS || !xml.RootElement()) {
    RCLCPP_ERROR(node->get_logger(), "Controller manager did not provide a valid robot description");
    return false;
  }
  const auto* control = xml.RootElement()->FirstChildElement("ros2_control");
  const auto* hardware = control ? control->FirstChildElement("hardware") : nullptr;
  const auto* plugin = hardware ? hardware->FirstChildElement("plugin") : nullptr;
  const std::string backend = plugin && plugin->GetText() ? plugin->GetText() : "";
  const bool franka_gazebo = backend == "franka_gazebo_hardware/FrankaGazeboHardwareInterface";
  if ((!franka_gazebo && backend != "gz_ros2_control/GazeboSimSystem") ||
      control->NextSiblingElement("ros2_control") || hardware_adds_gravity_ != franka_gazebo ||
      (use_external_wrench_ && !franka_gazebo)) {
    RCLCPP_ERROR(node->get_logger(), "Expected a single Gazebo hardware backend with matching gravity/wrench parameters");
    return false;
  }

  try {
    model_ = pinocchio::Model{};
    pinocchio::urdf::buildModelFromXML(description, model_);
    model_data_ = std::make_unique<pinocchio::Data>(model_);
  } catch (const std::exception& exception) {
    RCLCPP_ERROR(node->get_logger(), "Pinocchio failed to parse robot_description: %s",
                 exception.what());
    return false;
  }
  if (model_.nq != static_cast<int>(kDof) || model_.nv != static_cast<int>(kDof)) {
    RCLCPP_ERROR(node->get_logger(), "Expected a fixed-base model with exactly seven movable joints");
    return false;
  }

  for (std::size_t index = 0; index < kDof; ++index) {
    const auto joint_id = model_.getJointId(joint_names_[index]);
    if (joint_id == 0 || joint_id >= static_cast<pinocchio::JointIndex>(model_.njoints) ||
        model_.joints[joint_id].nq() != 1 ||
        model_.joints[joint_id].nv() != 1) {
      RCLCPP_ERROR(node->get_logger(), "Joint '%s' is not a one-DoF Pinocchio joint",
                   joint_names_[index].c_str());
      return false;
    }
    model_joint_ids_[index] = joint_id;
    const auto q_index = model_.joints[joint_id].idx_q();
    const auto v_index = model_.joints[joint_id].idx_v();
    q_lower_[index] = std::max(q_lower_[index], model_.lowerPositionLimit[q_index]);
    q_upper_[index] = std::min(q_upper_[index], model_.upperPositionLimit[q_index]);
    effort_limits_[index] = std::min(effort_limits_[index], model_.effortLimit[v_index]);
    const double peak_speed = peakNormalizedSpeed(trajectory_profile_) *
                              std::abs(trajectory_offset_[index]) / trajectory_duration_;
    if (!(effort_limits_[index] > 0.0) ||
        !(q_upper_[index] - q_lower_[index] > 2.0 * joint_limit_margin_) ||
        (trajectory_shape_ == TrajectoryShape::kJointOffset &&
         !(peak_speed <= model_.velocityLimit[v_index]))) {
      RCLCPP_ERROR(node->get_logger(), "Invalid effort limit, position margin or trajectory speed for '%s'", joint_names_[index].c_str());
      return false;
    }
  }
  tcp_frame_id_ = model_.getFrameId(tcp_frame_);
  if (tcp_frame_id_ >= static_cast<pinocchio::FrameIndex>(model_.nframes)) {
    RCLCPP_ERROR(node->get_logger(), "TCP frame '%s' is absent from robot_description",
                 tcp_frame_.c_str());
    return false;
  }
  model_q_ = pinocchio::neutral(model_);
  model_dq_ = Eigen::VectorXd::Zero(model_.nv);
  return true;
}

controller_interface::CallbackReturn ComputedTorqueController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!readParameters() || !loadPinocchioModel()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  debug_publisher_ = get_node()->create_publisher<Debug>(debug_topic_, rclcpp::SensorDataQoS());
  realtime_debug_publisher_ =
      std::make_unique<realtime_tools::RealtimePublisher<Debug>>(debug_publisher_);
  realtime_debug_publisher_->msg_.header.frame_id = "world";
  realtime_debug_publisher_->msg_.joint_names = joint_names_;
  realtime_debug_publisher_->msg_.control_mode = static_cast<uint8_t>(mode_);
  realtime_debug_publisher_->msg_.actual_acceleration_is_estimated = true;
  realtime_debug_publisher_->msg_.torque_feedback_available = true;
  realtime_debug_publisher_->msg_.external_wrench_available = use_external_wrench_;
  realtime_debug_publisher_->msg_.external_wrench_is_estimated = use_external_wrench_;
  realtime_debug_publisher_->msg_.hardware_adds_gravity = hardware_adds_gravity_;
  RCLCPP_INFO(get_node()->get_logger(),
              "Configured %s mode with %s shape, %s time profile and %.3f s duration; lower-layer gravity compensation is %s",
              mode_name_.c_str(), trajectory_shape_name_.c_str(), trajectory_profile_name_.c_str(),
              trajectory_duration_,
              hardware_adds_gravity_ ? "enabled" : "disabled");
  return controller_interface::CallbackReturn::SUCCESS;
}

bool ComputedTorqueController::bindInterfaces() {
  auto find_command = [&](const std::string& full_name, std::size_t& result) {
    for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
      if (command_interfaces_[i].get_name() == full_name) {
        result = i;
        return true;
      }
    }
    return false;
  };
  auto find_state = [&](const std::string& full_name, std::size_t& result) {
    for (std::size_t i = 0; i < state_interfaces_.size(); ++i) {
      if (state_interfaces_[i].get_name() == full_name) {
        result = i;
        return true;
      }
    }
    return false;
  };

  for (std::size_t index = 0; index < kDof; ++index) {
    if (!find_command(joint_names_[index] + "/effort", command_indices_[index]) ||
        !find_state(joint_names_[index] + "/position", position_indices_[index]) ||
        !find_state(joint_names_[index] + "/velocity", velocity_indices_[index]) ||
        !find_state(joint_names_[index] + "/effort", effort_indices_[index])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Required interfaces for '%s' were not assigned",
                   joint_names_[index].c_str());
      return false;
    }
  }
  if (use_external_wrench_) {
    const std::string sensor_name = arm_prefix_ + robot_type_ + "_tcp";
    const std::array<std::string, 6> names{"force.x", "force.y", "force.z", "torque.x",
                                           "torque.y", "torque.z"};
    for (std::size_t index = 0; index < names.size(); ++index) {
      if (!find_state(sensor_name + "/" + names[index], wrench_indices_[index])) {
        RCLCPP_ERROR(get_node()->get_logger(), "Required wrench interface '%s/%s' is missing",
                     sensor_name.c_str(), names[index].c_str());
        return false;
      }
    }
  }
  return true;
}

void ComputedTorqueController::restartTrajectory(const rclcpp::Time& time, const Vector7& q) {
  trajectory_start_ = q;
  trajectory_goal_ = trajectory_start_ + trajectory_offset_;
  const Vector7 safe_lower = q_lower_.array() + joint_limit_margin_;
  const Vector7 safe_upper = q_upper_.array() - joint_limit_margin_;
  trajectory_goal_ = trajectory_goal_.cwiseMax(safe_lower).cwiseMin(safe_upper);
  trajectory_start_time_ = time;
  last_update_time_ = time;
  previous_q_ = q;
  previous_dq_.setZero();
  filtered_ddq_.setZero();
  have_previous_sample_ = false;
  debug_elapsed_ = debug_period_;
}

controller_interface::CallbackReturn ComputedTorqueController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!bindInterfaces()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  Vector7 initial_q;
  for (std::size_t index = 0; index < kDof; ++index) {
    const auto value = state_interfaces_[position_indices_[index]].get_optional();
    if (!value || !std::isfinite(*value)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Non-finite initial joint state");
      return controller_interface::CallbackReturn::ERROR;
    }
    initial_q[index] = *value;
    if (!command_interfaces_[command_indices_[index]].set_value(0.0)) {
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  cartesian_s_plan_active_ = false;
  if (trajectory_shape_ == TrajectoryShape::kCartesianS) {
    if (!planCartesianS(initial_q)) {
      return controller_interface::CallbackReturn::ERROR;
    }
    cartesian_s_plan_active_ = true;
  }
  awaiting_first_update_ = true;
  RCLCPP_INFO(get_node()->get_logger(), "Activated simulation trajectory at the measured state");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ComputedTorqueController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  bool written = true;
  for (const auto index : command_indices_) {
    written &= command_interfaces_[index].set_value(0.0);
  }
  have_previous_sample_ = false;
  awaiting_first_update_ = true;
  return written ? controller_interface::CallbackReturn::SUCCESS :
                   controller_interface::CallbackReturn::ERROR;
}

double ComputedTorqueController::sampleTrajectory(double elapsed, Vector7& q_d, Vector7& dq_d,
                                                   Vector7& ddq_d) const {
  double sample_time = std::max(0.0, elapsed);
  const double cycle = 2.0 * trajectory_duration_ + 2.0 * trajectory_hold_time_;
  if (repeat_trajectory_ && cycle > 0.0) {
    sample_time = std::fmod(sample_time, cycle);
  }
  bool reverse = false;
  if (repeat_trajectory_ && sample_time > trajectory_duration_ + trajectory_hold_time_) {
    sample_time -= trajectory_duration_ + trajectory_hold_time_;
    reverse = true;
  }
  const double polynomial_time = std::min(sample_time, trajectory_duration_);
  if (trajectory_shape_ == TrajectoryShape::kCartesianS) {
    if (!cartesian_s_plan_active_) {
      q_d = trajectory_start_;
      dq_d.setZero();
      ddq_d.setZero();
      return 0.0;
    }
    const auto phase = samplePolynomial(trajectory_profile_, reverse ? 1.0 : 0.0,
                                        reverse ? 0.0 : 1.0, polynomial_time,
                                        trajectory_duration_);
    const auto reference = cartesian_s_spline_.sample(phase.position);
    q_d = reference.position;
    dq_d = reference.phase_derivative * phase.velocity;
    ddq_d = reference.phase_second_derivative * (phase.velocity * phase.velocity) +
            reference.phase_derivative * phase.acceleration;
    return phase.position;
  }
  for (std::size_t index = 0; index < kDof; ++index) {
    const double start = reverse ? trajectory_goal_[index] : trajectory_start_[index];
    const double goal = reverse ? trajectory_start_[index] : trajectory_goal_[index];
    const auto state =
        samplePolynomial(trajectory_profile_, start, goal, polynomial_time, trajectory_duration_);
    q_d[index] = state.position;
    dq_d[index] = state.velocity;
    ddq_d[index] = state.acceleration;
  }
  return 0.0;
}

Eigen::Vector3d ComputedTorqueController::tcpPosition(const Vector7& q) {
  for (std::size_t index = 0; index < kDof; ++index) {
    const auto joint_id = model_joint_ids_[index];
    model_q_[model_.joints[joint_id].idx_q()] = q[index];
  }
  pinocchio::framesForwardKinematics(model_, *model_data_, model_q_);
  return model_data_->oMf[tcp_frame_id_].translation();
}

controller_interface::return_type ComputedTorqueController::update(const rclcpp::Time& time,
                                                                    const rclcpp::Duration& period) {
  const auto computation_start = std::chrono::steady_clock::now();
  const double dt = period.seconds();
  Vector7 q;
  Vector7 dq;
  Vector7 tau_measured;
  for (std::size_t index = 0; index < kDof; ++index) {
    const auto q_value = state_interfaces_[position_indices_[index]].get_optional();
    const auto dq_value = state_interfaces_[velocity_indices_[index]].get_optional();
    const auto tau_value = state_interfaces_[effort_indices_[index]].get_optional();
    if (!q_value || !dq_value) {
      return controller_interface::return_type::ERROR;
    }
    q[index] = *q_value;
    dq[index] = *dq_value;
    tau_measured[index] = tau_value.value_or(std::numeric_limits<double>::quiet_NaN());
  }
  if (!allFinite(q) || !allFinite(dq)) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "Non-finite state; refusing to write effort commands");
    return controller_interface::return_type::ERROR;
  }

  bool restarted = false;
  const bool time_reset = !awaiting_first_update_ &&
                          (time < last_update_time_ || (time - last_update_time_).seconds() > 0.1);
  const bool position_jump = have_previous_sample_ &&
                             (q - previous_q_).cwiseAbs().maxCoeff() >
                                 reset_position_jump_threshold_;
  if (!awaiting_first_update_ && !time_reset && !position_jump &&
      (time == last_update_time_ || !(dt > 0.0))) {
    return controller_interface::return_type::OK;
  }
  const bool initialize = awaiting_first_update_ || time_reset || position_jump;
  if (initialize) {
    if (cartesian_s_plan_active_ &&
        (!awaiting_first_update_ ||
         (q - cartesian_s_spline_.start()).cwiseAbs().maxCoeff() > 0.002)) {
      cartesian_s_plan_active_ = false;
      RCLCPP_WARN(get_node()->get_logger(),
                  "Cartesian S plan no longer matches the measured state; holding until reactivation");
    }
    restartTrajectory(time, q);
    restarted = !awaiting_first_update_;
    awaiting_first_update_ = false;
  }
  last_update_time_ = time;

  Vector7 ddq_estimated = Vector7::Zero();
  if (have_previous_sample_ && dt > 0.0) {
    const Vector7 raw_ddq = (dq - previous_dq_) / dt;
    const double time_constant = 1.0 / (2.0 * M_PI * acceleration_filter_cutoff_);
    const double alpha = dt / (dt + time_constant);
    filtered_ddq_ += alpha * (raw_ddq - filtered_ddq_);
    ddq_estimated = filtered_ddq_;
  }
  previous_q_ = q;
  previous_dq_ = dq;
  have_previous_sample_ = true;

  const double elapsed = std::max(0.0, (time - trajectory_start_time_).seconds());
  Vector7 q_d;
  Vector7 dq_d;
  Vector7 ddq_d;
  const double phase = sampleTrajectory(elapsed, q_d, dq_d, ddq_d);
  const Vector7 q_error = q_d - q;
  const Vector7 dq_error = dq_d - dq;

  model_dq_.setZero();
  for (std::size_t index = 0; index < kDof; ++index) {
    const auto joint_id = model_joint_ids_[index];
    model_q_[model_.joints[joint_id].idx_q()] = q[index];
    model_dq_[model_.joints[joint_id].idx_v()] = dq[index];
  }
  pinocchio::crba(model_, *model_data_, model_q_);
  model_data_->M.triangularView<Eigen::StrictlyLower>() =
      model_data_->M.transpose().triangularView<Eigen::StrictlyLower>();
  const auto& nonlinear = pinocchio::nonLinearEffects(model_, *model_data_, model_q_, model_dq_);
  const auto& gravity_full =
      pinocchio::computeGeneralizedGravity(model_, *model_data_, model_q_);

  Matrix7 mass;
  Vector7 tau_gravity;
  Vector7 tau_coriolis;
  for (std::size_t row = 0; row < kDof; ++row) {
    const auto row_joint = model_joint_ids_[row];
    const auto row_index = model_.joints[row_joint].idx_v();
    tau_gravity[row] = gravity_full[row_index];
    tau_coriolis[row] = nonlinear[row_index] - gravity_full[row_index];
    for (std::size_t column = 0; column < kDof; ++column) {
      const auto column_joint = model_joint_ids_[column];
      mass(row, column) = model_data_->M(row_index, model_.joints[column_joint].idx_v());
    }
  }

  Vector7 tau_friction = Vector7::Zero();
  if (use_friction_) {
    tau_friction = viscous_friction_.cwiseProduct(dq) +
                   coulomb_friction_.cwiseProduct((dq.array() / friction_velocity_scale_).tanh().matrix());
  }

  Vector7 acceleration_command = Vector7::Constant(std::numeric_limits<double>::quiet_NaN());
  Vector7 tau_inertia = Vector7::Zero();
  Vector7 tau_feedback = Vector7::Zero();
  Vector7 tau_coriolis_used = Vector7::Zero();
  Vector7 tau_gravity_used = Vector7::Zero();
  Vector7 tau_friction_used = Vector7::Zero();
  if (mode_ == Mode::kPd || mode_ == Mode::kPdGravity ||
      mode_ == Mode::kInverseDynamicsFf) {
    tau_feedback = torque_kp_.cwiseProduct(q_error) + torque_kd_.cwiseProduct(dq_error);
  }
  if (mode_ == Mode::kPdGravity) {
    tau_gravity_used = tau_gravity;
  } else if (mode_ == Mode::kInverseDynamicsFf) {
    tau_inertia = mass * ddq_d;
    tau_coriolis_used = tau_coriolis;
    tau_gravity_used = tau_gravity;
    tau_friction_used = tau_friction;
  } else if (mode_ == Mode::kCtc) {
    const Vector7 feedback_acceleration =
        ctc_kp_.cwiseProduct(q_error) + ctc_kd_.cwiseProduct(dq_error);
    acceleration_command = ddq_d + feedback_acceleration;
    tau_inertia = mass * ddq_d;
    tau_feedback = mass * feedback_acceleration;
    tau_coriolis_used = tau_coriolis;
    tau_gravity_used = tau_gravity;
    tau_friction_used = tau_friction;
  }
  const Vector7 tau_requested = tau_inertia + tau_feedback + tau_coriolis_used +
                                tau_gravity_used + tau_friction_used;

  Vector7 tau_limited = tau_requested;
  if (!allFinite(tau_requested) || !allFinite(tau_gravity)) {
    return controller_interface::return_type::ERROR;
  }
  bool saturated = false;
  bool rate_limited = false;
  for (std::size_t index = 0; index < kDof; ++index) {
    const double saturated_value =
        std::clamp(tau_limited[index], -effort_limits_[index], effort_limits_[index]);
    saturated = saturated || std::abs(saturated_value - tau_limited[index]) > 1e-12;
    tau_limited[index] = saturated_value;
    const double initial_torque = hardware_adds_gravity_ ?
        std::clamp(tau_gravity[index], -effort_limits_[index], effort_limits_[index]) : 0.0;
    const double previous = initialize ? initial_torque : previous_tau_total_[index];
    tau_limited[index] = clampRate(tau_limited[index], previous,
                                    effort_rate_limits_[index], initialize ? 0.0 : dt, rate_limited);
  }
  Vector7 tau_command = tau_limited;
  if (hardware_adds_gravity_) {
    tau_command -= tau_gravity;
  }
  if (mode_ == Mode::kCtc && effort_command_rate_limit_ > 0.0 && !initialize) {
    for (std::size_t index = 0; index < kDof; ++index) {
      const double gravity = hardware_adds_gravity_ ? tau_gravity[index] : 0.0;
      const double total_delta = effort_rate_limits_[index] * std::max(dt, 0.0);
      const double lower = std::max(-effort_limits_[index], previous_tau_total_[index] - total_delta);
      const double upper = std::min(effort_limits_[index], previous_tau_total_[index] + total_delta);
      tau_command[index] = clampCommandRate(tau_command[index], previous_tau_command_[index],
          effort_command_rate_limit_, dt, lower - gravity, upper - gravity, rate_limited);
      tau_limited[index] = std::clamp(tau_command[index] + gravity, lower, upper);
    }
  }
  const Vector7 tau_applied = tau_limited;
  if (!allFinite(tau_command)) {
    return controller_interface::return_type::ERROR;
  }
  for (std::size_t index = 0; index < kDof; ++index) {
    if (!command_interfaces_[command_indices_[index]].set_value(tau_command[index])) {
      return controller_interface::return_type::ERROR;
    }
  }
  previous_tau_total_ = tau_limited;
  previous_tau_command_ = tau_command;

  debug_elapsed_ += initialize ? 0.0 : std::max(dt, 0.0);
  if (debug_elapsed_ + 1e-10 >= debug_period_) {
    debug_elapsed_ = std::max(0.0, debug_elapsed_ - debug_period_);
    const Eigen::Vector3d tcp_actual = tcpPosition(q);
    Eigen::Vector3d tcp_desired;
    if (cartesian_s_plan_active_) {
      tcp_desired = cartesian_s_origin_ +
          cartesianSOffset(phase, cartesian_s_length_, cartesian_s_amplitude_);
    } else {
      tcp_desired = tcpPosition(q_d);
    }
    const double computation_sec =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - computation_start).count();
    publishDebug(time, elapsed, dt, computation_sec, q, dq, ddq_estimated, q_d, dq_d, ddq_d,
                 q_error, dq_error, acceleration_command, tau_inertia, tau_feedback,
                 tau_coriolis_used, tau_gravity_used, tau_friction_used, tau_requested,
                 tau_limited, tau_command, tau_applied, tau_measured, tcp_actual, tcp_desired,
                 saturated, rate_limited, restarted);
  }
  return controller_interface::return_type::OK;
}

void ComputedTorqueController::publishDebug(
    const rclcpp::Time& time, double elapsed, double period_sec, double computation_sec,
    const Vector7& q, const Vector7& dq, const Vector7& ddq_estimated, const Vector7& q_d,
    const Vector7& dq_d, const Vector7& ddq_d, const Vector7& q_error,
    const Vector7& dq_error, const Vector7& acceleration_command, const Vector7& tau_inertia,
    const Vector7& tau_feedback, const Vector7& tau_coriolis, const Vector7& tau_gravity,
    const Vector7& tau_friction, const Vector7& tau_requested, const Vector7& tau_limited,
    const Vector7& tau_command, const Vector7& tau_applied, const Vector7& tau_measured,
    const Eigen::Vector3d& tcp_actual, const Eigen::Vector3d& tcp_desired, bool saturated,
    bool rate_limited, bool restarted) {
  if (!realtime_debug_publisher_ || !realtime_debug_publisher_->trylock()) {
    return;
  }
  auto& msg = realtime_debug_publisher_->msg_;
  msg.header.stamp = time;
  msg.trajectory_time = elapsed;
  msg.q_actual = toArray<kDof>(q);
  msg.dq_actual = toArray<kDof>(dq);
  msg.ddq_actual_estimated = toArray<kDof>(ddq_estimated);
  msg.q_desired = toArray<kDof>(q_d);
  msg.dq_desired = toArray<kDof>(dq_d);
  msg.ddq_desired = toArray<kDof>(ddq_d);
  msg.q_error = toArray<kDof>(q_error);
  msg.dq_error = toArray<kDof>(dq_error);
  msg.acceleration_command = toArray<kDof>(acceleration_command);
  msg.tau_inertia_feedforward = toArray<kDof>(tau_inertia);
  msg.tau_feedback = toArray<kDof>(tau_feedback);
  msg.tau_coriolis = toArray<kDof>(tau_coriolis);
  msg.tau_gravity = toArray<kDof>(tau_gravity);
  msg.tau_friction = toArray<kDof>(tau_friction);
  msg.tau_total_requested = toArray<kDof>(tau_requested);
  msg.tau_total_limited = toArray<kDof>(tau_limited);
  msg.tau_effort_command = toArray<kDof>(tau_command);
  msg.tau_total_applied_estimated = toArray<kDof>(tau_applied);
  msg.tau_measured = toArray<kDof>(tau_measured);
  msg.torque_feedback_available = allFinite(tau_measured);
  std::array<double, 6> wrench{};
  wrench.fill(std::numeric_limits<double>::quiet_NaN());
  if (use_external_wrench_) {
    for (std::size_t index = 0; index < wrench.size(); ++index) {
      const auto value = state_interfaces_[wrench_indices_[index]].get_optional();
      wrench[index] = value.value_or(std::numeric_limits<double>::quiet_NaN());
    }
  }
  msg.external_wrench_available =
      std::all_of(wrench.begin(), wrench.end(), [](double x) { return std::isfinite(x); });
  msg.external_wrench.force.x = wrench[0];
  msg.external_wrench.force.y = wrench[1];
  msg.external_wrench.force.z = wrench[2];
  msg.external_wrench.torque.x = wrench[3];
  msg.external_wrench.torque.y = wrench[4];
  msg.external_wrench.torque.z = wrench[5];
  msg.tcp_position_actual.x = tcp_actual.x();
  msg.tcp_position_actual.y = tcp_actual.y();
  msg.tcp_position_actual.z = tcp_actual.z();
  msg.tcp_position_desired.x = tcp_desired.x();
  msg.tcp_position_desired.y = tcp_desired.y();
  msg.tcp_position_desired.z = tcp_desired.z();
  msg.tcp_position_error.x = tcp_desired.x() - tcp_actual.x();
  msg.tcp_position_error.y = tcp_desired.y() - tcp_actual.y();
  msg.tcp_position_error.z = tcp_desired.z() - tcp_actual.z();
  msg.control_period_sec = period_sec;
  msg.computation_time_sec = computation_sec;
  msg.torque_saturated = saturated;
  msg.torque_rate_limited = rate_limited;
  msg.trajectory_was_restarted = restarted;
  realtime_debug_publisher_->unlockAndPublish();
}

}  // namespace computed_torque_controller

PLUGINLIB_EXPORT_CLASS(computed_torque_controller::ComputedTorqueController,
                       controller_interface::ControllerInterface)
