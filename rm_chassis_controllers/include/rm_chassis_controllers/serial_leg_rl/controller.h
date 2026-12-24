#pragma once

#include "rm_chassis_controllers/bipedal_wheel_controller/controller.h"
#include "rm_chassis_controllers/serial_leg_rl/jump_switch.h"

#include <hardware_interface/imu_sensor_interface.h>
#include <rm_msgs/LegCmd.h>
#include <rm_msgs/LeggedChassisMode.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rm_chassis_controllers
{
class OnnxPolicy;

class SerialLegRlController : public BipedalController
{
public:
  ~SerialLegRlController() override;

  bool init(hardware_interface::RobotHW* hw, ros::NodeHandle& root, ros::NodeHandle& nh) override;
  void stopping(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;

protected:
  void powerLimit() override
  {
  }
  geometry_msgs::Twist odometry() override;
  void moveJoint(const ros::Time& time, const ros::Duration& period) override;

private:
  using Clock = std::chrono::steady_clock;
  using Action = std::array<float, 6>;
  using Observation = std::array<float, 35>;

  void configurePolicy(const ros::NodeHandle& nh);
  void configureJumpPolicy(const ros::NodeHandle& nh);
  void zero();
  void resetMotion();
  void readState();
  void updateJumpSwitch(const ros::Time& time, const ros::Duration& period);
  void updatePolicy(const ros::Time& time);
  void inferenceLoop();
  void publishMode(uint8_t mode, const char* name);

  bool rearm_required_{ true };
  bool absolute_positions_{};
  bool smooth_torque_{};
  std::array<double, 4> reference_{};
  double leg_scale_{ 1.2 }, wheel_scale_{ 10.0 }, kp_{ 60.0 }, kd_{ 2.0 }, kv_{ 0.2 }, target_rate_{ 4.0 };
  double leg_limit_{ 40.0 }, wheel_limit_{ 5.0 }, max_forward_{ 3.0 }, max_yaw_{ 2.0 * M_PI };
  double min_length_{ 0.15 }, max_length_{ 0.33 };
  bool policy_active_{}, waiting_for_first_action_{};
  double commanded_length_{};
  std::array<double, 6> position_{}, velocity_{};
  std::array<double, 4> target_{};
  std::array<double, 3> gyro_{}, gravity_{};
  double forward_speed_{}, inference_timeout_{};
  ros::Time rise_ready_since_, handoff_, next_inference_;
  bool faulted_{};
  std::vector<hardware_interface::JointHandle> motors_;
  hardware_interface::ImuSensorHandle imu_;
  ros::Subscriber leg_sub_;
  ros::Publisher faults_;
  realtime_tools::RealtimeBuffer<double> leg_length_{ 0.259 };
  std::unique_ptr<realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>> modes_;
  std::unique_ptr<OnnxPolicy> policy_, jump_policy_;
  std::atomic<bool> jump_pressed_{ false };
  JumpSwitch jump_;
  bool request_jump_{}, action_jump_{};
  bool variable_start_{};
  double jump_min_{}, jump_max_{}, prepare_length_{};
  double jump_kp_{}, jump_kd_{}, jump_rate_{}, jump_free_speed_{}, jump_power_{}, jump_height_{};
  double jump_leg_limit_{}, jump_wheel_limit_{};
  Action action_{}, result_{};
  Observation input_{};
  std::string result_error_;
  Clock::time_point submitted_at_, completed_at_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::thread worker_;
  unsigned generation_{};
  bool quit_{}, request_pending_{}, result_ready_{}, awaiting_{};
};
}  // namespace rm_chassis_controllers
