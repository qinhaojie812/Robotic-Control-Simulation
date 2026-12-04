# All samples use simulation time from the controller update callback.
std_msgs/Header header

uint8 MODE_PD=0
uint8 MODE_PD_G=1
uint8 MODE_INVERSE_DYNAMICS_FF=2
uint8 MODE_CTC=3
uint8 control_mode
float64 trajectory_time

string[7] joint_names
float64[7] q_actual
float64[7] dq_actual
float64[7] ddq_actual_estimated
bool actual_acceleration_is_estimated
float64[7] q_desired
float64[7] dq_desired
float64[7] ddq_desired
float64[7] q_error
float64[7] dq_error
# Virtual acceleration input in CTC mode. NaN in torque-domain modes.
float64[7] acceleration_command

# Terms in the requested total link-side torque equation [Nm].
float64[7] tau_inertia_feedforward
float64[7] tau_feedback
float64[7] tau_coriolis
float64[7] tau_gravity
float64[7] tau_friction
float64[7] tau_total_requested
float64[7] tau_total_limited

# Command written to ros2_control and estimated total after the lower layer adds gravity.
float64[7] tau_effort_command
float64[7] tau_total_applied_estimated

# Effort state interfaces from Gazebo. This is feedback, not a fabricated command echo.
float64[7] tau_measured
bool torque_feedback_available

# Gazebo's Franka hardware provides a model-residual wrench estimate, not a force sensor.
geometry_msgs/Wrench external_wrench
bool external_wrench_available
bool external_wrench_is_estimated

geometry_msgs/Point tcp_position_actual
geometry_msgs/Point tcp_position_desired
geometry_msgs/Vector3 tcp_position_error

float64 control_period_sec
float64 computation_time_sec
bool torque_saturated
bool torque_rate_limited
bool hardware_adds_gravity
bool trajectory_was_restarted
