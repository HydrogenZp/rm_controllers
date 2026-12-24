#include "rm_chassis_controllers/serial_leg_rl/controller.h"

#include "policy.h"

#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/String.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace rm_chassis_controllers
{
namespace
{
constexpr const char* kExpectedJointOrder =
    "left_hip_joint,left_knee_joint,right_hip_joint,right_knee_joint,left_wheel_joint,right_wheel_joint";
constexpr double kDefaultMaxJumpClearance = 0.55;
constexpr double kMaxWheelSpeedRadPerSec = 150.0;
constexpr double kMinJumpLength = 0.120;
constexpr double kMaxJumpLength = 0.330;
constexpr double kFixedJumpLength = 0.259;

template <typename Range>
bool allFinite(const Range& values)
{
  return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

double clampSymmetric(double value, double maximum)
{
  return std::max(-maximum, std::min(maximum, value));
}
}  // namespace

SerialLegRlController::~SerialLegRlController()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  wake_.notify_one();
  if (worker_.joinable())
    worker_.join();
}

bool SerialLegRlController::init(hardware_interface::RobotHW* hw, ros::NodeHandle& root, ros::NodeHandle& nh)
{
  if (!BipedalController::init(hw, root, nh))
    return false;
  try
  {
    std::string path;
    if (!nh.getParam("policy_path", path) || path.empty())
      throw std::runtime_error("policy_path is required");
    nh.param("inference_timeout", inference_timeout_, 0.040);
    if (!std::isfinite(inference_timeout_) || inference_timeout_ <= 0.0)
      throw std::runtime_error("inference_timeout must be positive");

    policy_.reset(new OnnxPolicy(path));
    configurePolicy(nh);
    configureJumpPolicy(nh);
    rearm_required_ = true;

    std::string imu;
    nh.param<std::string>("imu", imu, "base_imu");
    imu_ = hw->get<hardware_interface::ImuSensorInterface>()->getHandle(imu);
    leg_sub_ = root.subscribe<rm_msgs::LegCmd>("leg_cmd", 1, [this](const rm_msgs::LegCmd::ConstPtr& msg) {
      jump_pressed_.store(msg->jump);
      if (std::isfinite(msg->leg_length))
        leg_length_.writeFromNonRT(msg->leg_length);
    });
    modes_.reset(new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(nh, "legged_chassis_mode", 4));
    faults_ = nh.advertise<std_msgs::String>("policy_fault", 1, true);
    worker_ = std::thread(&SerialLegRlController::inferenceLoop, this);
  }
  catch (const std::exception& e)
  {
    ROS_ERROR_STREAM("SerialLegRlController: " << e.what());
    return false;
  }
  return true;
}

void SerialLegRlController::stopping(const ros::Time& time)
{
  BipedalController::stopping(time);
  zero();
  resetMotion();
  rearm_required_ = true;
}

void SerialLegRlController::update(const ros::Time& time, const ros::Duration& period)
{
  if (faulted_)
  {
    zero();
    return;
  }
  try
  {
    ChassisBase::update(time, period);
  }
  catch (const std::exception& error)
  {
    zero();
    faulted_ = true;
    ROS_ERROR_STREAM("SerialLegRlController exception: " << error.what());
    std_msgs::String msg;
    msg.data = error.what();
    faults_.publish(msg);
    publishMode(PROTECT, "FAULT");
    // Return to RobotHW so its write phase commits the six zero commands.
  }
}

geometry_msgs::Twist SerialLegRlController::odometry()
{
  geometry_msgs::Twist result;
  result.linear.x = forward_speed_;
  result.angular.z = gyro_[2];
  return result;
}

void SerialLegRlController::moveJoint(const ros::Time& time, const ros::Duration& period)
{
  const auto& command = *cmd_rt_buffer_.readFromRT();
  const auto fresh = [&](const ros::Time& stamp) {
    return !stamp.isZero() && stamp <= time && (time - stamp).toSec() <= timeout_;
  };
  if (!fresh(command.cmd_chassis_.stamp) || !fresh(command.stamp_))
    rearm_required_ = true;
  else if (state_ == rm_msgs::ChassisCmd::FALLEN)
    rearm_required_ = false;

  if (rearm_required_ || (state_ != rm_msgs::ChassisCmd::RAW && state_ != rm_msgs::ChassisCmd::RECOVERY))
  {
    resetMotion();
    rise_ready_since_ = ros::Time();
    setMode(SIT_DOWN);
    setStateChange(false);
    setCompleteStand(false);
    zero();
    publishMode(SIT_DOWN, "SIT_DOWN");
    return;
  }

  // StandUp finishes the swing. Normal then balances the chassis on both wheels.
  if (!policy_active_ || state_ == rm_msgs::ChassisCmd::RECOVERY)
  {
    resetMotion();
    BipedalController::moveJoint(time, period);
    const auto& chassis = getChassisState();
    const bool supported = std::all_of(chassis.contact.legs.begin(), chassis.contact.legs.end(),
                                       [](const LegContactEstimate& leg) {
                                         return leg.valid && leg.state == ContactState::CONTACT;
                                       });
    const double requested_length = std::max(min_length_, std::min(max_length_, *leg_length_.readFromRT()));
    const bool ready = getBalanceMode() == NORMAL && getCompleteStand() && supported &&
                       chassis.upright_z > std::cos(0.21) &&
                       (chassis.length.array() - requested_length).abs().maxCoeff() < 0.01 &&
                       chassis.dlength.cwiseAbs().maxCoeff() < 0.05 &&
                       std::hypot(chassis.angular_vel.x, chassis.angular_vel.y) < 0.70 &&
                       std::abs(chassis.x_vel) < 0.20;
    if (!ready)
      rise_ready_since_ = ros::Time();
    else if (rise_ready_since_.isZero())
      rise_ready_since_ = time;
    if (rise_ready_since_.isZero() || (time - rise_ready_since_).toSec() < 0.06)
      return;
    ROS_INFO("Stand complete: pitch=%.3f rad, lengths=(%.3f, %.3f) m, speed=%.3f m/s", chassis.pitch,
             chassis.length[LEFT], chassis.length[RIGHT], chassis.x_vel);
    commanded_length_ = chassis.length.mean();
    rise_ready_since_ = ros::Time();
  }

  const double dt = period.toSec();
  if (!std::isfinite(dt) || dt <= 0.0)
    throw std::runtime_error("Invalid control period");
  readState();
  if (!policy_active_)
  {
    std::copy_n(position_.begin(), target_.size(), target_.begin());
    next_inference_ = handoff_ = time;
    policy_active_ = true;
    waiting_for_first_action_ = true;
  }
  if (gravity_[2] > -0.42 || time < handoff_)
    throw std::runtime_error("Invalid tilt or time during RL control");

  if (jump_policy_ && !waiting_for_first_action_)
    updateJumpSwitch(time, period);

  updatePolicy(time);
  if (waiting_for_first_action_)
  {
    BipedalController::moveJoint(time, period);
    if (getBalanceMode() != NORMAL)
      resetMotion();
    return;
  }

  std::array<double, 6> desired{};
  for (std::size_t i = 0; i < 4; ++i)
  {
    const double target = reference_[i] + leg_scale_ * clampSymmetric(action_[i], 1.0);
    const double rate = action_jump_ ? jump_rate_ : target_rate_;
    target_[i] += rate > 0.0 ? clampSymmetric(target - target_[i], rate * dt) : target - target_[i];
    desired[i] = (action_jump_ ? jump_kp_ : kp_) * (target_[i] - position_[i]) -
                 (action_jump_ ? jump_kd_ : kd_) * velocity_[i];
  }
  for (std::size_t i = 4; i < 6; ++i)
    desired[i] = kv_ * (clampSymmetric(wheel_scale_ * action_[i], kMaxWheelSpeedRadPerSec) - velocity_[i]);

  if (!allFinite(desired))
    throw std::runtime_error("Invalid PD input or output");
  for (std::size_t i = 0; i < motors_.size(); ++i)
  {
    double bound = i < 4 ? leg_limit_ : wheel_limit_;
    if (action_jump_)
      bound = i < 4 ? jumpTorqueLimit(velocity_[i], desired[i], jump_leg_limit_, jump_free_speed_, jump_power_) :
                      jump_wheel_limit_;
    motors_[i].setCommand(smooth_torque_ ? bound * std::tanh(desired[i] / bound) : clampSymmetric(desired[i], bound));
  }
  publishMode(NORMAL, jump_.active ? "RL_JUMP" : "NORMAL");
}

void SerialLegRlController::configurePolicy(const ros::NodeHandle& nh)
{
  std::vector<std::string> joints;
  std::string robot;
  if (!nh.getParam("policy_joints", joints) || joints.size() != 6 ||
      std::set<std::string>(joints.begin(), joints.end()).size() != 6 || !nh.getParam("robot_type", robot) ||
      policy_->field("robot_type") != robot || policy_->field("joint_order") != kExpectedJointOrder)
    throw std::runtime_error("Check robot type and the six left-first policy joints");

  for (const auto& name : joints)
    motors_.push_back(effort_joint_interface_->getHandle(name));

  const auto positive = [&nh](const char* key) {
    double value = 0.0;
    if (!nh.getParam(key, value) || !std::isfinite(value) || value <= 0.0)
      throw std::runtime_error(std::string("Invalid controller parameter ") + key);
    return value;
  };
  leg_limit_ = std::min(positive("leg_limit"), policy_->number("leg_limit"));
  wheel_limit_ = std::min(positive("wheel_limit"), policy_->number("wheel_limit"));
  max_forward_ = positive("max_forward");
  max_yaw_ = positive("max_yaw");
  min_length_ = positive("min_length");
  max_length_ = positive("max_length");
  timeout_ = positive("timeout");
  wheel_radius_ = positive("wheel_radius");
  reference_[0] = reference_[2] = policy_->number("hip_reference");
  reference_[1] = reference_[3] = policy_->number("knee_reference");
  leg_scale_ = policy_->number("leg_scale");
  wheel_scale_ = policy_->number("wheel_scale");
  kp_ = policy_->number("kp");
  kd_ = policy_->number("kd");
  kv_ = policy_->number("kv");
  target_rate_ = policy_->number("target_rate");
  const auto positions = policy_->field("position_input");
  const auto curve = policy_->field("torque_curve");
  absolute_positions_ = positions == "absolute";
  smooth_torque_ = curve == "tanh";
  if ((!absolute_positions_ && positions != "relative") || (!smooth_torque_ && curve != "clip") ||
      std::min({ leg_limit_, wheel_limit_, leg_scale_, wheel_scale_, kp_, kd_, kv_ }) <= 0.0 || target_rate_ < 0.0 ||
      min_length_ >= max_length_)
    throw std::runtime_error("Invalid policy control parameters");
}

void SerialLegRlController::configureJumpPolicy(const ros::NodeHandle& nh)
{
  std::string jump_path;
  if (!nh.getParam("jump_policy_path", jump_path) || jump_path.empty())
    return;

  jump_policy_.reset(new OnnxPolicy(jump_path, true));
  for (const char* field : { "robot_type", "joint_order", "position_input", "torque_curve" })
    if (jump_policy_->field(field) != policy_->field(field))
      throw std::runtime_error("Jump policy incompatible with driving policy");
  for (const char* field : { "hip_reference", "knee_reference", "leg_scale", "wheel_scale", "kv" })
    if (jump_policy_->number(field) != policy_->number(field))
      throw std::runtime_error("Jump and driving action scales differ");

  jump_kp_ = jump_policy_->number("kp");
  jump_kd_ = jump_policy_->number("kd");
  jump_rate_ = jump_policy_->number("target_rate");
  jump_power_ = jump_policy_->number("leg_power_w");
  jump_free_speed_ = jump_policy_->number("leg_free_speed");
  jump_height_ = jump_policy_->number("wheel_clearance_m");
  variable_start_ = jump_policy_->hasField("jump_start_min");
  if (variable_start_)
  {
    jump_min_ = jump_policy_->number("jump_start_min");
    jump_max_ = jump_policy_->number("jump_start_max");
    if (jump_min_ < kMinJumpLength || jump_max_ > kMaxJumpLength || jump_min_ > jump_max_)
      throw std::runtime_error("Invalid jump starting length range");
  }
  if (jump_policy_->hasField("jump_prepare_length"))
  {
    prepare_length_ = jump_policy_->number("jump_prepare_length");
    if (!variable_start_ || prepare_length_ < kMinJumpLength || prepare_length_ > jump_min_)
      throw std::runtime_error("Invalid jump preparation length");
  }
  jump_leg_limit_ = std::min(leg_limit_, jump_policy_->number("leg_limit"));
  jump_wheel_limit_ = std::min(wheel_limit_, jump_policy_->number("wheel_limit"));
  double max_jump_clearance = kDefaultMaxJumpClearance;
  nh.param("max_jump_clearance", max_jump_clearance, kDefaultMaxJumpClearance);
  if (!std::isfinite(max_jump_clearance) || max_jump_clearance <= 0.0 || absolute_positions_ || smooth_torque_ ||
      jump_kp_ <= 0.0 || jump_kd_ <= 0.0 || jump_rate_ < 0.0 || jump_power_ < 0.0 || jump_free_speed_ < 0.0 ||
      jump_height_ <= 0.0 || jump_height_ > max_jump_clearance || jump_leg_limit_ <= 0.0 || jump_wheel_limit_ <= 0.0)
    throw std::runtime_error("Invalid jump actuator or clearance limits");
}

void SerialLegRlController::updateJumpSwitch(const ros::Time& time, const ros::Duration& period)
{
  refreshContactState(time, period);
  const auto& chassis = getChassisState();
  const auto both = [&](ContactState state) {
    return std::all_of(chassis.contact.legs.begin(), chassis.contact.legs.end(),
                       [state](const LegContactEstimate& leg) { return leg.valid && leg.state == state; });
  };

  const bool stable = -gravity_[2] > std::cos(0.15) && std::hypot(gyro_[0], gyro_[1]) < 0.6 &&
                      std::abs(forward_speed_) < 0.15 && std::abs(gyro_[2]) < 0.3 &&
                      chassis.dlength.cwiseAbs().maxCoeff() < 0.12 &&
                      (chassis.length.array() - commanded_length_).abs().maxCoeff() < 0.025;
  const bool ready = (time - handoff_).toSec() >= 1.0 && std::abs(vel_cmd_.x) < 0.05 && std::abs(vel_cmd_.z) < 0.1 &&
                     (variable_start_ ? commanded_length_ >= jump_min_ - 1e-6 && commanded_length_ <= jump_max_ + 1e-6 :
                                        std::abs(commanded_length_ - kFixedJumpLength) < 0.01);
  const bool auto_prepare = prepare_length_ > 0.0;
  const bool can_prepare = (time - handoff_).toSec() >= 1.0 && commanded_length_ >= jump_min_ - 1e-6 &&
                           commanded_length_ <= jump_max_ + 1e-6;
  const bool prepared = std::abs(commanded_length_ - prepare_length_) < 1e-6 &&
                        (chassis.length.array() - prepare_length_).abs().maxCoeff() < 0.025;
  const bool changed =
      jump_.update(time.toSec(), jump_pressed_.load(), both(ContactState::CONTACT), both(ContactState::AIRBORNE),
                   stable && (jump_.active || (auto_prepare ? prepared : ready)), auto_prepare, can_prepare);
  if (!changed)
    return;

  std::lock_guard<std::mutex> lock(mutex_);
  ++generation_;
  request_pending_ = awaiting_ = result_ready_ = false;
  next_inference_ = time;
  ROS_INFO("Jump policy active=%d length=%.3f", jump_.active, chassis.length.mean());
  if (!jump_.active && !jump_.flew)
    ROS_WARN("Jump ended without confirmed flight");
}

void SerialLegRlController::zero()
{
  for (auto& motor : motors_)
    motor.setCommand(0.0);
}

void SerialLegRlController::resetMotion()
{
  if (!policy_active_)
    return;
  std::lock_guard<std::mutex> lock(mutex_);
  ++generation_;
  request_pending_ = false;
  result_ready_ = false;
  awaiting_ = false;
  jump_ = JumpSwitch{};
  action_jump_ = false;
  action_.fill(0.0f);
  policy_active_ = false;
}

void SerialLegRlController::readState()
{
  for (std::size_t i = 0; i < motors_.size(); ++i)
  {
    position_[i] = motors_[i].getPosition();
    velocity_[i] = motors_[i].getVelocity();
  }
  // StandUp can rotate a leg by a full turn. Keep observations and PD errors
  // on the same angular branch as the policy's joint references.
  for (std::size_t i = 0; i < reference_.size(); ++i)
    position_[i] = reference_[i] + std::remainder(position_[i] - reference_[i], 2.0 * M_PI);

  const auto* q = imu_.getOrientation();
  tf2::Quaternion rotation(q[0], q[1], q[2], q[3]);
  if (!allFinite(position_) || !allFinite(velocity_) || !std::isfinite(rotation.length2()) ||
      std::abs(rotation.length2() - 1.0) > 0.05)
    throw std::runtime_error("Invalid motor or IMU state");
  rotation.normalize();
  const auto down = tf2::quatRotate(rotation.inverse(), tf2::Vector3(0, 0, -1));
  gravity_ = { { down.x(), down.y(), down.z() } };
  std::copy_n(imu_.getAngularVelocity(), 3, gyro_.begin());
  if (!allFinite(gyro_))
    throw std::runtime_error("Invalid IMU angular velocity");
  forward_speed_ = wheel_radius_ * (0.5 * (velocity_[4] + velocity_[5]) + gyro_[1]);
}

void SerialLegRlController::updatePolicy(const ros::Time& time)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (awaiting_ && result_ready_)
  {
    awaiting_ = false;
    result_ready_ = false;
    if (!result_error_.empty())
      throw std::runtime_error(result_error_);
    if (std::chrono::duration<double>(completed_at_ - submitted_at_).count() > inference_timeout_)
      throw std::runtime_error("Policy inference timed out");
    action_ = result_;
    action_jump_ = request_jump_;
    if (waiting_for_first_action_)
    {
      waiting_for_first_action_ = false;
      ROS_INFO("SerialLegRlController handed stand-up over to policy");
    }
  }
  if (awaiting_ && std::chrono::duration<double>(Clock::now() - submitted_at_).count() > inference_timeout_)
    throw std::runtime_error("Policy inference timed out");
  if (awaiting_ || time < next_inference_)
    return;

  Observation frame{};
  const auto& velocity = vel_cmd_;
  const bool settling = jump_.preparing || (time - handoff_).toSec() < 1.0;
  frame[0] = settling ? 0.0f : clampSymmetric(velocity.x, max_forward_);
  frame[2] = settling ? 0.0f : clampSymmetric(velocity.z, max_yaw_);
  const double requested_length = std::max(min_length_, std::min(max_length_, *leg_length_.readFromRT()));
  // Limit length commands to 4 mm per 100 Hz inference step.
  if (!jump_.active)
  {
    const double goal = jump_.preparing ? prepare_length_ : requested_length;
    commanded_length_ += clampSymmetric(goal - commanded_length_, 0.004);
  }
  frame[3] = 5.0 * commanded_length_;
  for (std::size_t i = 0; i < 3; ++i)
  {
    frame[4 + i] = 0.5 * gyro_[i];
    frame[7 + i] = gravity_[i];
  }
  for (std::size_t i = 0; i < 4; ++i)
    frame[10 + i] = position_[i] - (absolute_positions_ ? 0.0 : reference_[i]);
  for (std::size_t i = 0; i < 6; ++i)
  {
    frame[16 + i] = 0.1 * velocity_[i];
    frame[22 + i] = action_[i];
  }
  request_jump_ = jump_.active;
  if (request_jump_)
  {
    frame[0] = 0.0f;
    frame[2] = 0.0f;
    if (!variable_start_)
      frame[3] = 5.0f * static_cast<float>(kFixedJumpLength);
    frame[32] = 1.0f;
    frame[33] = jump_height_;
    frame[34] = std::min(1.59, time.toSec() - jump_.start);
  }
  else
  {
    frame[28] = 1.0f;
  }
  if (!allFinite(frame))
    throw std::runtime_error("Non-finite policy observation");

  input_ = frame;
  submitted_at_ = Clock::now();
  awaiting_ = request_pending_ = true;
  next_inference_ = time + ros::Duration(0.01);
  wake_.notify_one();
}

void SerialLegRlController::inferenceLoop()
{
  while (true)
  {
    Observation input{};
    unsigned generation = 0;
    bool jump = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] { return quit_ || request_pending_; });
      if (quit_)
        return;
      input = input_;
      generation = generation_;
      jump = request_jump_;
      request_pending_ = false;
    }
    Action result{};
    std::string error;
    try
    {
      result = (jump ? jump_policy_ : policy_)->run(input);
    }
    catch (const std::exception& e)
    {
      error = e.what();
    }
    const auto completed = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (generation == generation_)
    {
      result_ = result;
      result_error_ = std::move(error);
      completed_at_ = completed;
      result_ready_ = true;
    }
  }
}

void SerialLegRlController::publishMode(uint8_t mode, const char* name)
{
  if (modes_->trylock())
  {
    modes_->msg_.mode = mode;
    modes_->msg_.mode_name = name;
    modes_->unlockAndPublish();
  }
}
}  // namespace rm_chassis_controllers

PLUGINLIB_EXPORT_CLASS(rm_chassis_controllers::SerialLegRlController, controller_interface::ControllerBase)
