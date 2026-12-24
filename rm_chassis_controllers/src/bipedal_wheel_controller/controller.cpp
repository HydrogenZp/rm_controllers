//
// Created by guanlin on 25-8-28.
//

#include "bipedal_wheel_controller/controller.h"
#include <urdf/model.h>

#include <algorithm>
#include <angles/angles.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <pluginlib/class_list_macros.hpp>

namespace rm_chassis_controllers
{
bool BipedalController::init(hardware_interface::RobotHW *robot_hw, ros::NodeHandle &root_nh,
                             ros::NodeHandle &controller_nh)
{
  // Stay seated until manual supplies an explicit chassis mode.
  cmd_struct_.cmd_chassis_.mode = rm_msgs::ChassisCmd::FALLEN;
  cmd_rt_buffer_.initRT(cmd_struct_);
  if (!ChassisBase::init(robot_hw, root_nh, controller_nh))
    return false;

  imu_handle_ = robot_hw->get<hardware_interface::ImuSensorInterface>()->getHandle("base_imu");
  const std::pair<const char *, hardware_interface::JointHandle *> table[] = {
      {"left_hip_joint", &left_hip_joint_handle_},     {"left_knee_joint", &left_knee_joint_handle_},
      {"right_hip_joint", &right_hip_joint_handle_},   {"right_knee_joint", &right_knee_joint_handle_},
      {"left_wheel_joint", &left_wheel_joint_handle_}, {"right_wheel_joint", &right_wheel_joint_handle_}};
  auto *joint_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
  for (const auto &t : table)
  {
    *t.second = joint_interface->getHandle(t.first);
    joint_handles_.push_back(t.second);
  }

  if (!setupParams(controller_nh))
  {
    ROS_ERROR("[balance] Failed to setup parameters");
    return false;
  }

  mode_manager_ = std::make_shared<ModeManager>(this, controller_nh);

  auto legCmdCallback = [this](const rm_msgs::LegCmd::ConstPtr &msg) {
    LegSetpoint command;
    command.length = msg->leg_length;
    command.jump = msg->jump;
    command.received = ros::Time::now();
    leg_setpoint_buffer_.writeFromNonRT(command);
  };
  auto recoveryLegSpdTurnbackCb = [this](const std_msgs::Bool::ConstPtr &msg) { setRecoveryLegSpdTurnback(msg->data); };
  leg_cmd_sub_ = controller_nh.subscribe<rm_msgs::LegCmd>("/leg_cmd", 5, legCmdCallback);
  recovery_leg_spd_turnback_sub_ =
      controller_nh.subscribe<std_msgs::Bool>("/recovery_leg_spd_turnback", 1, recoveryLegSpdTurnbackCb);
  unstick_pub_ = controller_nh.advertise<std_msgs::Bool>("unstick", 1);
  upstair_status_pub_ = controller_nh.advertise<rm_msgs::LeggedUpstairStatus>("upstair_status", 1);

  legged_chassis_mode_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(controller_nh, "legged_chassis_mode", 1));
  legged_chassis_status_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisStatus>(controller_nh, "legged_chassis_status", 1));
  legged_chassis_status_pub_->msg_.linear_acc_base.resize(3);
  lqr_status_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::LeggedLQRStatus>(controller_nh, "lqr_status", 1));
  auto &status = lqr_status_pub_->msg_;
  status.left_leg_error.resize(6);
  status.right_leg_error.resize(6);
  status.left_leg_ref.resize(6);
  status.right_leg_ref.resize(6);
  status.left_leg_u.resize(2);
  status.right_leg_u.resize(2);
  status.F_leg.resize(2);
  status.unstick.resize(2);
  down_5cm_stair_srv_ =
      controller_nh.advertiseService("/down_5cm_stair", &BipedalController::down5cmStairSrvCallback, this);

  configureLqrInterface(controller_nh);
  return true;
}

bool BipedalController::down5cmStairSrvCallback(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res)
{
  (void)req;
  if (jump_active_.load(std::memory_order_acquire))
  {
    res.success = false;
    res.message = "Down-stair request consumed while a jump owns Normal";
    return true;
  }
  triggerDown5cmStairAction();
  res.message = "Original down-5cm-stair posture thresholds armed";
  res.success = true;
  return true;
}

void BipedalController::moveJoint(const ros::Time &time, const ros::Duration &period)
{
  // Preserve yaw-command continuity when ChassisBase reseeds the ramp on a mode change.
  const double yaw_target = vel_cmd_.z;
  ramp_w_->clear(last_yaw_command_);
  ramp_w_->input(yaw_target);
  vel_cmd_.z = ramp_w_->output();
  last_yaw_command_ = vel_cmd_.z;

  const auto &gain = *gain_update_buffer_.readFromRT();
  lqr_config_.coeffs = gain.coeffs;
  lqr_config_.q = gain.q;
  lqr_config_.r = gain.r;
  ++status_cycle_seq_;
  const bool status_due = time.toSec() - last_status_time_ >= .01 || time.toSec() < last_status_time_;
  if (status_due)
    last_status_time_ = time.toSec();
  const auto leg_setpoint = *leg_setpoint_buffer_.readFromRT();
  if (leg_setpoint.received != last_leg_setpoint_)
  {
    legCmd_ = leg_setpoint.length;
    jumpCmd_ = leg_setpoint.jump;
    last_leg_setpoint_ = leg_setpoint.received;
  }
  refreshContactState(time, period);
  mode_manager_->route();
  publishMode(); // Report the mode selected for this cycle, before execute() can request the next one.
  if (balance_mode_ != NORMAL)
  {
    jump_active_.store(false, std::memory_order_release);
    normal_feedback_.active = false;
    normal_feedback_.reference_valid = false;
    integrateVelocity(); // Mechanical modes use the current kinematic speed.
  }
  const Joint6 commands = mode_manager_->getModeImpl()->execute(time, period);
  if (state_ == rm_msgs::ChassisCmd::FALLEN)
  {
    setJointCommands(joint_handles_, Joint6::Zero());
    if (status_due)
      publishCompatibilityStatus(time);
    return;
  }
  setJointCommands(joint_handles_, commands);
  if (status_due)
    publishCompatibilityStatus(time);
  pubState();
}

void BipedalController::updateEstimation()
{
  const auto *orientation = imu_handle_.getOrientation();
  const auto *gyro = imu_handle_.getAngularVelocity();
  const auto *specific_force = imu_handle_.getLinearAcceleration();
  const tf2::Quaternion world_imu(orientation[0], orientation[1], orientation[2], orientation[3]);
  const tf2::Quaternion world_base_q = world_imu * rotation_base_imu_.inverse();
  const tf2::Matrix3x3 base_imu_basis(rotation_base_imu_);
  const tf2::Vector3 angular = base_imu_basis * tf2::Vector3(gyro[0], gyro[1], gyro[2]);
  const tf2::Vector3 acceleration =
      base_imu_basis * tf2::Vector3(specific_force[0], specific_force[1], specific_force[2]);
  auto &state = chassis_state_;
  quatToRPY(tf2::toMsg(world_base_q), state.roll, state.pitch, state.yaw);
  const tf2::Matrix3x3 rotation(world_base_q);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      rotation_world_base_(row, col) = rotation[row][col];
  const Eigen::Vector3d gravity_body = rotation_world_base_.row(2).transpose();
  state.recovery_pitch = std::atan2(-gravity_body.x(), gravity_body.z());
  // Side inclination from gravity stays zero for a sagittal flip beyond 90 degrees.
  state.recovery_roll = std::atan2(gravity_body.y(), std::hypot(gravity_body.x(), gravity_body.z()));
  state.upright_z = rotation_world_base_(2, 2);
  state.angular_vel.x = angular.x();
  state.angular_vel.y = angular.y();
  state.angular_vel.z = angular.z();
  state.linear_acc.x = acceleration.x();
  state.linear_acc.y = acceleration.y();
  state.linear_acc.z = acceleration.z();
  overturn_ = (std::abs(state.pitch) > .65 || std::abs(state.roll) > .8) && state.upright_z < 0.;

  for (int side = 0; side < 2; ++side)
  {
    const double hip = joint_handles_[2 * side]->getPosition() + M_PI;
    const double knee = joint_handles_[2 * side + 1]->getPosition();
    auto &vmc = *leg_state_[side].vmc;
    vmc.calc_jacobian(hip, knee);
    vmc.leg_pos(hip, knee);
    vmc.leg_spd(joint_handles_[2 * side]->getVelocity(), joint_handles_[2 * side + 1]->getVelocity());
  }
}

void BipedalController::updateChassisState()
{
  auto &chassis = chassis_state_;
  const double pitch_rate = chassis.angular_vel.y * std::cos(chassis.roll) -
                            chassis.angular_vel.z * std::sin(chassis.roll);
  Eigen::Vector2d carrier_rates;
  for (int side = 0; side < 2; ++side)
    readVirtualLeg(side, pitch_rate, carrier_rates[side]);
  observe(pitch_rate, carrier_rates);
  for (int side = 0; side < 2; ++side)
  {
    leg_state_[side].posture.theta = chassis.x[THETA_L + 2 * side];
    leg_state_[side].posture.rate = chassis.x[DTHETA_L + 2 * side];
  }
}

void BipedalController::publishMode()
{
  if (legged_chassis_mode_pub_->trylock())
  {
    legged_chassis_mode_pub_->msg_.mode = balance_mode_;
    legged_chassis_mode_pub_->msg_.mode_name = mode_manager_->getModeImpl()->name();
    legged_chassis_mode_pub_->unlockAndPublish();
  }
}

void BipedalController::publishCompatibilityStatus(const ros::Time &time)
{
  const auto &x = chassis_state_.x;
  if (legged_chassis_status_pub_->trylock())
  {
    auto &m = legged_chassis_status_pub_->msg_;
    m.header.stamp = time;
    m.cycle_seq = status_cycle_seq_;
    m.roll = chassis_state_.roll;
    m.pitch = -x[BODY_PITCH];
    m.d_pitch = -x[BODY_RATE];
    m.yaw = x[YAW];
    m.d_yaw = x[YAW_RATE];
    m.x = x[S];
    m.x_dot = x[V];
    m.left_leg_length = chassis_state_.length[0];
    m.right_leg_length = chassis_state_.length[1];
    m.left_leg_theta = x[THETA_L];
    m.left_leg_theta_dot = x[DTHETA_L];
    m.right_leg_theta = x[THETA_R];
    m.right_leg_theta_dot = x[DTHETA_R];
    m.linear_acc_base[0] = chassis_state_.linear_acc.x;
    m.linear_acc_base[1] = chassis_state_.linear_acc.y;
    m.linear_acc_base[2] = chassis_state_.linear_acc.z;
    legged_chassis_status_pub_->unlockAndPublish();
  }
  if (lqr_status_pub_->trylock())
  {
    // Read-only original six-field display projection; not six-state feedback or K6.
    // [theta, dtheta, s, v, negative ROS pitch, negative ROS pitch rate].
    auto &m = lqr_status_pub_->msg_;
    const auto &f = normal_feedback_;
    m.header.stamp = time;
    m.cycle_seq = status_cycle_seq_;
    m.normal_active = f.active;
    m.reference_valid = f.reference_valid;
    m.yaw_ref = f.reference_valid ? f.reference[YAW] : x[YAW];
    m.yaw_rate_ref = f.reference_valid ? f.reference[YAW_RATE] : x[YAW_RATE];
    for (int side = 0; side < 2; ++side)
    {
      const int index[] = {THETA_L + 2 * side, DTHETA_L + 2 * side, S, V, BODY_PITCH, BODY_RATE};
      auto &reference = side == 0 ? m.left_leg_ref : m.right_leg_ref;
      auto &error = side == 0 ? m.left_leg_error : m.right_leg_error;
      auto &input = side == 0 ? m.left_leg_u : m.right_leg_u;
      for (int i = 0; i < 6; ++i)
      {
        const double sign = i < 4 ? 1. : -1.;
        reference[i] = sign * (f.reference_valid ? f.reference[index[i]] : x[index[i]]);
        error[i] = sign * x[index[i]] - reference[i];
      }
      input[0] = f.active ? f.output[side] : 0.;
      input[1] = f.active ? f.output[2 + side] : 0.;
      m.F_leg[side] = f.active ? f.axial_force[side] : 0.;
      // The original three interfaces do not provide per-wheel contact truth.
      m.unstick[side] = false;
    }
    lqr_status_pub_->unlockAndPublish();
  }
}

void BipedalController::pubState()
{
  std_msgs::Bool msg;
  msg.data = mode_manager_->getModeImpl()->getUnstick();
  unstick_pub_.publish(msg);
}

void BipedalController::starting(const ros::Time &time)
{
  (void)time;
  const auto buffered = *leg_setpoint_buffer_.readFromRT();
  jumpCmd_ = buffered.jump;
  last_leg_setpoint_ = buffered.received;
  legCmd_ = buffered.length;
  jump_active_.store(false, std::memory_order_release);
  normal_feedback_ = NormalFeedback{};
  velocity_kf_.reset();
  contact_estimator_.reset();
  chassis_state_.contact = ContactEstimate{};
  for (auto &leg : leg_state_)
    leg.vmc->resetSpeedFilter();
  balance_mode_ = SIT_DOWN;
  state_ = rm_msgs::ChassisCmd::FALLEN;
  complete_stand_ = overturn_ = false;
  setStateChange(false);
  mode_manager_->reset();
  mode_manager_->switchMode(SIT_DOWN);
  vel_cmd_ = geometry_msgs::Vector3{};
  ramp_x_->clear(0.);
  ramp_y_->clear(0.);
  ramp_w_->clear(0.);
  last_yaw_command_ = 0.;
  ROS_INFO("[lqr10] Started");
}

void BipedalController::stopping(const ros::Time &time)
{
  if (mode_manager_) mode_manager_->reset();
  jump_active_.store(false, std::memory_order_release);
  velocity_kf_.reset();
  contact_estimator_.reset();
  chassis_state_.contact = ContactEstimate{};
  normal_feedback_ = NormalFeedback{};
  balance_mode_ = BalanceMode::SIT_DOWN;
  setStateChange(false);
  setJointCommands(joint_handles_, Joint6::Zero());

  ROS_INFO("[balance] Controller Stop");
}

bool BipedalController::setupParams(ros::NodeHandle &controller_nh)
{
  controller_nh.param("recovery_leg_speed", action_params_.recovery_leg_speed, action_params_.recovery_leg_speed);
  const std::pair<const char *, double *> action_parameters[] = {
      {"down5cmStairPitchThreshold", &action_params_.down5cmStairPitchThreshold},
      {"down5cmStairThetaThreshold", &action_params_.down5cmStairThetaThreshold}};
  for (const auto &p : action_parameters)
    if (!controller_nh.getParam(p.first, *p.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", p.first, controller_nh.getNamespace().c_str());
      return false;
    }
  model_params_ = std::make_shared<ModelParams>();
  leg_threshold_params_ = std::make_shared<LegStateThresholdParams>();
  chassis_geometry_params_ = std::make_shared<ChassisGeometryParams>();

  if (!setupModelParams(controller_nh) || !setupThresholdParams(controller_nh) ||
      !setupChassisGeometryParams(controller_nh) || !setupVelocityEstimator(controller_nh) ||
      !setupContactEstimator(controller_nh) || (controller_nh.param("jump_enabled", true) && !setupJumpParams(controller_nh)))
    return false;
  return setupLQR(controller_nh);
}

bool BipedalController::setupJumpParams(ros::NodeHandle& controller_nh)
{
  XmlRpc::XmlRpcValue jump_map;
  if (!controller_nh.getParam("jump", jump_map) || jump_map.getType() != XmlRpc::XmlRpcValue::TypeStruct)
  {
    ROS_ERROR("Jump parameter struct 'jump' is missing or invalid (namespace: %s)",
              controller_nh.getNamespace().c_str());
    return false;
  }

  JumpParams params;
  ros::NodeHandle nh(controller_nh, "jump");
  const auto& fields = JumpParams::fields();
  for (const auto& field : fields)
  {
    if (!nh.getParam(field.name, params.*(field.member)))
    {
      ROS_ERROR("Jump parameter '%s' is missing or not numeric (namespace: %s)", field.name,
                nh.getNamespace().c_str());
      return false;
    }
  }
  for (const auto& entry : jump_map)
  {
    const bool known = std::any_of(fields.begin(), fields.end(),
                                   [&entry](const JumpParams::FieldSpec& field) { return entry.first == field.name; });
    if (!known)
    {
      ROS_ERROR("Unknown jump parameter '%s' (namespace: %s)", entry.first.c_str(), nh.getNamespace().c_str());
      return false;
    }
  }
  if (!params.valid())
  {
    ROS_ERROR("Invalid jump parameters (namespace: %s)", nh.getNamespace().c_str());
    return false;
  }
  jump_params_ = params;
  return true;
}

bool BipedalController::setupModelParams(ros::NodeHandle &controller_nh)
{
  const std::pair<const char *, double *> tbl[] = {{"M", &model_params_->M},
                                                   {"gravity_force", &model_params_->f_gravity}};

  for (const auto &e : tbl)
    if (!controller_nh.getParam(e.first, *e.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", e.first, controller_nh.getNamespace().c_str());
      return false;
    }

  if (controller_nh.hasParam("spring_force_coefficients"))
  {
    std::vector<double> coefficients;
    if (!controller_nh.getParam("spring_force_coefficients", coefficients) ||
        coefficients.size() != spring_force_coefficients_.size())
    {
      ROS_ERROR("Expected four spring_force_coefficients in descending order");
      return false;
    }
    std::copy(coefficients.begin(), coefficients.end(), spring_force_coefficients_.begin());
  }

  double l1, l2;
  if (!controller_nh.getParam("l1", l1) || !controller_nh.getParam("l2", l2))
  {
    ROS_ERROR("Param %s or %s not given (namespace: %s)", "l1", "l2", controller_nh.getNamespace().c_str());
    return false;
  }
  leg_state_[LEFT].vmc = std::make_shared<VMC>(l1, l2);
  leg_state_[RIGHT].vmc = std::make_shared<VMC>(l1, l2);

  if (!controller_nh.getParam("default_leg_length", default_leg_length_))
  {
    ROS_ERROR("Param %s not given (namespace: %s)", "default_leg_length", controller_nh.getNamespace().c_str());
    return false;
  }

  return true;
}

bool BipedalController::setupChassisGeometryParams(ros::NodeHandle &controller_nh)
{
  if (!controller_nh.getParam("wheel_track", chassis_geometry_params_->wheel_track))
  {
    ROS_ERROR("Param wheel_track not given (namespace: %s)", controller_nh.getNamespace().c_str());
    return false;
  }

  return true;
}

// [will unused]
bool BipedalController::setupThresholdParams(ros::NodeHandle &controller_nh)
{
  const std::pair<const char *, double *> tbl[] = {
      {"under_lower_threshold", &leg_threshold_params_->under_lower},
      {"under_upper_threshold", &leg_threshold_params_->under_upper},
      {"front_lower_threshold", &leg_threshold_params_->front_lower},
      {"front_upper_threshold", &leg_threshold_params_->front_upper},
      {"behind_lower_threshold", &leg_threshold_params_->behind_lower},
      {"behind_upper_threshold", &leg_threshold_params_->behind_upper},
      {"upstair_exit_theta_threshold", &leg_threshold_params_->upstair_exit_theta_threshold},
      {"upstair_exit_length_threshold", &leg_threshold_params_->upstair_exit_length_threshold},
      {"upstair_des_theta", &leg_threshold_params_->upstair_des_theta},
      {"upstair_des_length", &leg_threshold_params_->upstair_des_length},
      {"arrive_time_threshold", &leg_threshold_params_->arrive_time_threshold}};
  for (const auto &e : tbl)
    if (!controller_nh.getParam(e.first, *e.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", e.first, controller_nh.getNamespace().c_str());
      return false;
    }
  return true;
}

geometry_msgs::Twist BipedalController::odometry()
{
  geometry_msgs::Twist twist;
  if (mode_manager_->getModeImpl() != nullptr)
  {
    twist.linear.x = chassis_state_.x_vel;
    twist.angular.z = chassis_state_.angular_vel.z;
  }
  else
  {
    twist.linear.x = 0;
    twist.angular.z = 0;
  }
  return twist;
}

void BipedalController::pubLegLenStatus(const bool &upstair_flag)
{
  rm_msgs::LeggedUpstairStatus msg;
  msg.upstair_flag = upstair_flag;
  upstair_status_pub_.publish(msg);
}

double BipedalController::f_spring_force(double L0)
{
  const auto &c = spring_force_coefficients_;
  return ((c[0] * L0 + c[1]) * L0 + c[2]) * L0 + c[3];
}

void BipedalController::readVirtualLeg(int side, double pitch_rate, double &carrier_rate)
{
  auto &chassis = chassis_state_;
  auto &vmc = *leg_state_[side].vmc;
  const double hip = joint_handles_[2 * side]->getPosition();
  const double hip_rate = joint_handles_[2 * side]->getVelocity();
  const double knee_rate = joint_handles_[2 * side + 1]->getVelocity();
  const auto &pos = vmc.getPos();
  const auto &jacobian = vmc.jacobian();
  const Eigen::Vector2d velocity = jacobian * Eigen::Vector2d(hip_rate, knee_rate);
  chassis.length[side] = pos.L0;
  chassis.dlength[side] = velocity[0];
  chassis.x[THETA_L + 2 * side] = pos.theta + chassis.pitch;
  chassis.x[DTHETA_L + 2 * side] = velocity[1] + pitch_rate;
  const double s = std::sin(pos.theta), c = std::cos(pos.theta), phi = hip + M_PI;
  const Eigen::Vector2d point(-pos.L0 * s, pos.L0 * c);
  const Eigen::Vector2d point_rate(-velocity[0] * s - pos.L0 * c * velocity[1],
                                   velocity[0] * c - pos.L0 * s * velocity[1]);
  const Eigen::Vector2d b(vmc.getL1() * std::cos(phi), vmc.getL1() * std::sin(phi));
  const Eigen::Vector2d b_rate(-b[1] * hip_rate, b[0] * hip_rate);
  const Eigen::Vector2d calf = point - b, calf_rate = point_rate - b_rate;
  const double calf_norm_sq = calf.squaredNorm();
  carrier_rate = (calf[0] * calf_rate[1] - calf[1] * calf_rate[0]) / calf_norm_sq;
}

void BipedalController::observe(double pitch_rate, const Eigen::Vector2d &carrier_rates)
{
  auto &out = chassis_state_;
  const Eigen::Vector2d wheel_rates(joint_handles_[4]->getVelocity(), joint_handles_[5]->getVelocity());
  const Eigen::Vector3d rpy(out.roll, out.pitch, out.yaw);
  const Eigen::Vector3d omega_base(out.angular_vel.x, out.angular_vel.y, out.angular_vel.z);
  const double radius = lqr_config_.wheel_radius;
  const double lateral_rate = omega_base[1] * std::sin(rpy[0]) + omega_base[2] * std::cos(rpy[0]);
  const double yaw_rate = lateral_rate / std::cos(rpy[1]);
  out.roll_rate = omega_base[0] + std::tan(rpy[1]) * lateral_rate;
  double v = 0.;
  for (int side = 0; side < 2; ++side)
    v += radius * (wheel_rates[side] + carrier_rates[side] + pitch_rate) / 2.;
  out.x[V] = v;
  // Keep the ten-state heading continuous across the IMU's +/-pi wrap.
  out.x[YAW] += std::remainder(rpy[2] - out.x[YAW], 2 * M_PI);
  out.x[YAW_RATE] = yaw_rate;
  out.x[BODY_PITCH] = rpy[1];
  out.x[BODY_RATE] = pitch_rate;
  out.roll = rpy[0];
}
// One update before every Normal ground/jump/exit decision; integration is separate.
void BipedalController::updateNormalVelocity(double time, bool allow_wheel_velocity)
{
  auto &chassis = chassis_state_;
  VelocityKalmanFilter::Input input;
  input.rotation_world_base = rotation_world_base_;
  input.yaw = chassis.yaw;
  input.yaw_rate = chassis.x[YAW_RATE];
  input.specific_force_base << chassis.linear_acc.x, chassis.linear_acc.y, chassis.linear_acc.z;
  input.angular_velocity_base << chassis.angular_vel.x, chassis.angular_vel.y, chassis.angular_vel.z;
  input.imu_position_base = imu_position_base_;
  // VMC endpoint approximation of the physical wheel midpoint. Keep this
  // geometry boundary outside the KF; it does not change VMC's force mapping.
  input.wheel_midpoint_base = hip_midpoint_base_;
  input.wheel_midpoint_rate_base.setZero();
  for (int side = 0; side < 2; ++side)
  {
    const double length = chassis.length[side], length_rate = chassis.dlength[side];
    const double angle = leg_state_[side].vmc->getPos().theta;
    const double angle_rate = chassis.x[DTHETA_L + 2 * side] - chassis.x[BODY_RATE];
    const double sine = std::sin(angle), cosine = std::cos(angle);
    input.wheel_midpoint_base += .5 * Eigen::Vector3d(-length * sine, 0., -length * cosine);
    input.wheel_midpoint_rate_base += .5 * Eigen::Vector3d(
        -length_rate * sine - length * cosine * angle_rate, 0.,
        -length_rate * cosine + length * sine * angle_rate);
  }
  input.kinematic_velocity = chassis.x[V];
  input.dt = chassis.dt;
  input.use_velocity = allow_wheel_velocity && std::isfinite(chassis.contact.sample_time) &&
                       time >= chassis.contact.sample_time &&
                       time - chassis.contact.sample_time <= JumpParams::kContactMaxAge;
  for (const auto& leg : chassis.contact.legs)
    input.use_velocity = input.use_velocity && leg.valid && leg.state == ContactState::CONTACT && !leg.airborne_candidate;
  input.use_acceleration = input.specific_force_base.allFinite();
  VelocityKalmanFilter::Output output;
  velocity_kf_.update(input, output);
  chassis.x[V] = output.velocity;
  chassis.velocity_valid = output.valid;
}

void BipedalController::integrateVelocity()
{
  if (state_ != RAW && std::abs(chassis_state_.x[V]) <= 0.5 && std::abs(vel_cmd_.x) <= 0.01)
    chassis_state_.x[S] += chassis_state_.x[V] * chassis_state_.dt;
  else
    chassis_state_.x[S] = 0.;
  chassis_state_.x_vel = chassis_state_.x[V];
}

namespace
{
template <int Rows>
bool getVectorParam(const ros::NodeHandle &nh, const std::string &name, Eigen::Matrix<double, Rows, 1> &out)
{
  std::vector<double> values;
  if (!nh.getParam(name, values))
  {
    ROS_ERROR("Param %s not given or not numeric (namespace: %s)", name.c_str(), nh.getNamespace().c_str());
    return false;
  }
  if (values.size() != Rows)
  {
    ROS_ERROR("Param %s must contain %d values (namespace: %s)", name.c_str(), Rows, nh.getNamespace().c_str());
    return false;
  }
  for (int i = 0; i < Rows; ++i)
    out[i] = values[i];
  return true;
}
} // namespace

bool BipedalController::setupContactEstimator(ros::NodeHandle& controller_nh)
{
  contact_estimator_enabled_ = false;
  // Unconfigured robot variants expose UNKNOWN; this observer has no output authority.
  if (!controller_nh.hasParam("contact_estimator"))
    return true;
  ContactEstimator::Params params;
  ros::NodeHandle nh(controller_nh, "contact_estimator");
  const std::pair<const char*, double*> required_fields[] = {
    { "filter_tau", &params.filter_tau }, { "airborne_force", &params.airborne_force },
    { "contact_force", &params.contact_force }, { "airborne_dwell", &params.airborne_dwell },
    { "contact_dwell", &params.contact_dwell }, { "effort_delay", &contact_effort_delay_ },
    { "acceleration_delay", &contact_acceleration_delay_ }
  };
  for (const auto& field : required_fields)
    if (!nh.getParam(field.first, *field.second))
    {
      ROS_ERROR("Contact estimator parameter %s is missing", field.first);
      return false;
    }
  const std::pair<const char*, double*> optional_guards[] = {
    { "length_min", &params.length_min }, { "length_max", &params.length_max },
    { "min_jacobian_rcond", &params.min_jacobian_rcond }, { "warmup_time", &params.warmup_time },
    { "max_sample_gap", &params.max_sample_gap }, { "alignment_tolerance", &params.alignment_tolerance }
  };
  for (const auto& guard : optional_guards)
    nh.param(guard.first, *guard.second, *guard.second);
  if (!getVectorParam(nh, "effective_inertia_mass", params.effective_inertia_mass) ||
      !getVectorParam(nh, "link_gravity_mass", params.link_gravity_mass) || !std::isfinite(contact_effort_delay_) ||
      !std::isfinite(contact_acceleration_delay_) || contact_effort_delay_ < 0. || contact_acceleration_delay_ < 0.)
    return false;
  params.length_scale = leg_state_[LEFT].vmc->getL1() + leg_state_[LEFT].vmc->getL2();
  params.imu_position_base = imu_position_base_;
  for (int side = 0; side < 2; ++side)
  {
    params.virtual_hip_base[side] = hip_midpoint_base_;
    params.virtual_hip_base[side].y() += (side == LEFT ? .5 : -.5) * chassis_geometry_params_->wheel_track;
  }
  contact_estimator_enabled_ = contact_estimator_.configure(params);
  if (!contact_estimator_enabled_)
    ROS_ERROR("Contact estimator parameters are invalid");
  return contact_estimator_enabled_;
}

void BipedalController::updateContactEstimation(const ros::Time& time)
{
  if (!contact_estimator_enabled_)
    return;
  ContactEstimator::Input input;
  input.time = time.toSec();
  input.effort_time = input.time - contact_effort_delay_;
  input.acceleration_time = input.time - contact_acceleration_delay_;
  input.rotation_world_base = rotation_world_base_;
  const auto& state = chassis_state_;
  input.angular_velocity_base << state.angular_vel.x, state.angular_vel.y, state.angular_vel.z;
  input.specific_force_base << state.linear_acc.x, state.linear_acc.y, state.linear_acc.z;
  for (int side = 0; side < 2; ++side)
  {
    auto& sample = input.legs[side];
    const auto& vmc = *leg_state_[side].vmc;
    sample.length = state.length[side];
    sample.angle = vmc.getPos().theta;
    sample.jacobian = vmc.jacobian();
    sample.length_rate = state.dlength[side];
    sample.angle_rate = state.x[DTHETA_L + 2 * side] - state.x[BODY_RATE];
    sample.effort << joint_handles_[2 * side]->getEffort(), joint_handles_[2 * side + 1]->getEffort();
    sample.spring_force = f_spring_force(sample.length);
    sample.valid = std::isfinite(sample.length) && std::isfinite(sample.angle) && std::isfinite(sample.length_rate) &&
                   std::isfinite(sample.angle_rate) && sample.jacobian.allFinite() && sample.effort.allFinite();
  }
  chassis_state_.contact = contact_estimator_.update(input);
}

bool BipedalController::setupVelocityEstimator(ros::NodeHandle &controller_nh)
{
  VelocityKalmanFilter::Params params;
  const std::pair<const char *, double *> parameters[] = {
      {"velocity_estimator/velocity_process_density", &params.velocity_process_density},
      {"velocity_estimator/jerk_density", &params.jerk_density},
      {"velocity_estimator/velocity_stddev", &params.velocity_stddev},
      {"velocity_estimator/acceleration_stddev", &params.acceleration_stddev},
      {"velocity_estimator/velocity_filter_tau", &params.velocity_filter_tau},
      {"velocity_estimator/acceleration_filter_tau", &params.acceleration_filter_tau},
      {"velocity_estimator/max_prediction_time", &params.max_prediction_time}};
  for (const auto &parameter : parameters)
    controller_nh.getParam(parameter.first, *parameter.second);
  velocity_kf_.configure(params);
  // Resolve rigid installation once; RobotStateController has not filled its TF buffer at init.
  urdf::Model robot;
  if (!robot.initParam("robot_description"))
  {
    ROS_ERROR("Failed to read robot_description for the IMU installation");
    return false;
  }
  auto link = robot.getLink(imu_handle_.getFrameId());
  if (!link)
  {
    ROS_ERROR("IMU frame %s is missing from robot_description", imu_handle_.getFrameId().c_str());
    return false;
  }
  tf2::Transform base_imu;
  base_imu.setIdentity();
  while (link->name != "base_link")
  {
    const auto &joint = link->parent_joint;
    if (!joint || joint->type != urdf::Joint::FIXED)
    {
      ROS_ERROR("IMU frame %s must have a fixed URDF chain to base_link (stopped at %s)",
                imu_handle_.getFrameId().c_str(), link->name.c_str());
      return false;
    }
    const auto &pose = joint->parent_to_joint_origin_transform;
    const auto &q = pose.rotation;
    const auto &p = pose.position;
    base_imu = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(p.x, p.y, p.z)) * base_imu;
    link = link->getParent();
  }
  rotation_base_imu_ = base_imu.getRotation();
  const auto &imu_position = base_imu.getOrigin();
  imu_position_base_ << imu_position.x(), imu_position.y(), imu_position.z();

  hip_midpoint_base_.setZero();
  for (const char *name : {"left_hip_joint", "right_hip_joint"})
  {
    const auto joint = robot.getJoint(name);
    if (!joint)
    {
      ROS_ERROR("Joint %s is missing from robot_description", name);
      return false;
    }
    const auto &position = joint->parent_to_joint_origin_transform.position;
    hip_midpoint_base_ += .5 * Eigen::Vector3d(position.x, position.y, position.z);
  }
  return true;
}

bool BipedalController::loadLqrParams(ros::NodeHandle &controller_nh, Config &config)
{
  auto &model = config.model;
  PhysicalLeg common_leg;
  const std::pair<const char *, double *> parameters[] = {
      {"lqr_model/gravity", &model.g},
      {"lqr_model/yaw_inertia", &model.Izz},
      {"lqr_model/body/mass", &model.mb},
      {"lqr_model/body/pitch_inertia", &model.Ib},
      {"lqr_model/body/com_distance", &model.lc},
      {"lqr_model/body/com_angle", &model.phi_c},
      {"lqr_model/wheel/mass", &model.mw},
      {"lqr_model/wheel/spin_inertia", &model.Iw},
      {"lqr_model/leg/mass", &common_leg.mass}};
  for (const auto &entry : parameters)
    if (!controller_nh.getParam(entry.first, *entry.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", entry.first, controller_nh.getNamespace().c_str());
      return false;
    }

  const std::pair<const char *, Curve6 *> curves[] = {
      {"lqr_model/leg/angle_offset_coefficients", &common_leg.offset},
      {"lqr_model/leg/lb_coefficients", &common_leg.lb},
      {"lqr_model/leg/lw_coefficients", &common_leg.lw},
      {"lqr_model/leg/inertia_coefficients", &common_leg.inertia}};
  for (const auto &entry : curves)
    if (!getVectorParam(controller_nh, entry.first, *entry.second))
      return false;

  Eigen::Vector2d length_domain;
  if (!getVectorParam(controller_nh, "q", config.q) || !getVectorParam(controller_nh, "r", config.r) ||
      !getVectorParam(controller_nh, "lqr10/length_domain", length_domain))
    return false;
  config.domain.row(0) = length_domain.transpose();
  config.domain.row(1) = length_domain.transpose();
  model.Rw = wheel_radius_;
  model.Rl = 0.5 * chassis_geometry_params_->wheel_track;
  model.geometry_domain = length_domain;
  model.legs[0] = common_leg;
  model.legs[1] = common_leg;
  config.uff = staticFeedforward(model);
  config.wheel_radius = wheel_radius_;
  return true;
}

bool BipedalController::setupLQR(ros::NodeHandle &controller_nh)
{
  Config config;
  if (!loadLqrParams(controller_nh, config))
    return false;
  if (!config.q.allFinite() || !config.r.allFinite())
    return false;
  if ((config.q.array() < 0.).any() || (config.r.array() <= 0.).any())
  {
    ROS_ERROR("Failed to compute K of LQR: Q must be positive semidefinite and R positive definite.");
    return false;
  }

  design_config_ = config;
  DesignReport report;
  const auto generated = polyfit(config.q, config.r, report);
  config.coeffs = generated.coeffs;
  lqr_config_ = config;
  gain_update_buffer_.initRT(generated);
  ROS_INFO("[lqr10] generated from controller source: %u CARE, %u validation points, fit=%g trim=%g pole=%g",
           report.nodes, report.validation_points, report.fit_error, report.equilibrium_error, report.max_real);
  return true;
}

GainUpdate BipedalController::polyfit(const State10 &q, const Input4 &r,
                                     DesignReport &report) const
{
  return designTable(design_config_, q, r, report);
}
void BipedalController::configureLqrInterface(ros::NodeHandle &nh)
{
  LQRWeightConfig weights;
  weights.Q_s = lqr_config_.q[0];
  weights.Q_v = lqr_config_.q[1];
  weights.Q_yaw = lqr_config_.q[2];
  weights.Q_yaw_rate = lqr_config_.q[3];
  weights.Q_theta_L = lqr_config_.q[4];
  weights.Q_dtheta_L = lqr_config_.q[5];
  weights.Q_theta_R = lqr_config_.q[6];
  weights.Q_dtheta_R = lqr_config_.q[7];
  weights.Q_phi = lqr_config_.q[8];
  weights.Q_phi_dot = lqr_config_.q[9];
  weights.R_T_L = lqr_config_.r[0];
  weights.R_T_R = lqr_config_.r[1];
  weights.R_Tp_L = lqr_config_.r[2];
  weights.R_Tp_R = lqr_config_.r[3];
  lqr_server_ = std::make_unique<dynamic_reconfigure::Server<LQRWeightConfig>>(nh);
  lqr_server_->updateConfig(weights);
  lqr_server_->setCallback(boost::bind(&BipedalController::reconfigCB, this, _1, _2));
}
void BipedalController::reconfigCB(LQRWeightConfig &request, uint32_t /*level*/)
{
  if (first_reconfigure_)
  {
    first_reconfigure_ = false;
    return;
  }
  State10 q;
  Input4 r;
  q << request.Q_s, request.Q_v, request.Q_yaw, request.Q_yaw_rate, request.Q_theta_L, request.Q_dtheta_L,
      request.Q_theta_R, request.Q_dtheta_R, request.Q_phi, request.Q_phi_dot;
  r << request.R_T_L, request.R_T_R, request.R_Tp_L, request.R_Tp_R;
  DesignReport report;
  gain_update_buffer_.writeFromNonRT(polyfit(q, r, report));
  ROS_INFO("[lqr10] Q/R generated: CARE=%g pole=%g", report.care_residual, report.max_real);
}

} // namespace rm_chassis_controllers
PLUGINLIB_EXPORT_CLASS(rm_chassis_controllers::BipedalController, controller_interface::ControllerBase)
