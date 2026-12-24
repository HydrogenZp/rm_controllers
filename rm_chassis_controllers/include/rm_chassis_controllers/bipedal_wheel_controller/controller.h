//
// Created by guanlin on 25-8-28.
//

#pragma once

#include <rm_msgs/LegCmd.h>
#include <rm_msgs/LeggedChassisMode.h>
#include <rm_msgs/LeggedChassisStatus.h>
#include <rm_msgs/LeggedLQRStatus.h>
#include <rm_msgs/LeggedUpstairStatus.h>
#include <control_toolbox/pid.h>
#include <controller_interface/multi_interface_controller.h>
#include <geometry_msgs/Vector3.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>
#include <tf2/LinearMath/Quaternion.h>
#include <atomic>
#include <dynamic_reconfigure/server.h>
#include <rm_chassis_controllers/LQRWeightConfig.h>
#include "bipedal_wheel_controller/dynamics/model10.h"
#include "bipedal_wheel_controller/estimation/velocity_kf.h"
#include "rm_chassis_controllers/chassis_base.h"

#include "bipedal_wheel_controller/helper_functions.h"
#include "bipedal_wheel_controller/definitions.h"
#include "bipedal_wheel_controller/controller_mode/jump.h"
#include "bipedal_wheel_controller/controller_mode/mode_manager.h"
#include "bipedal_wheel_controller/vmc/VMC.h"

namespace rm_chassis_controllers
{
using Eigen::Matrix;

class BipedalController : public ChassisBase<rm_control::RobotStateInterface, hardware_interface::ImuSensorInterface,
                                             hardware_interface::EffortJointInterface>
{
public:
  BipedalController() = default;
  const Config &getLqrConfig() const { return lqr_config_; }
  const ControlParams &getActionParams() const { return action_params_; }
  const JumpParams& getJumpParams() const { return jump_params_; }
  int getBalanceMode() const { return balance_mode_; }
  bool init(hardware_interface::RobotHW *robot_hw, ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) override;
  void moveJoint(const ros::Time &time, const ros::Duration &period) override;
  void starting(const ros::Time &time) override;
  void stopping(const ros::Time &time) override;
  bool getOverturn() const { return overturn_; }
  bool getStateChange() const { return balance_state_changed_; }
  bool getCompleteStand() const { return complete_stand_; }
  const std::shared_ptr<ModelParams>& getModelParams() const { return model_params_; }
  const std::shared_ptr<LegStateThresholdParams>& getLegThresholdParams() const { return leg_threshold_params_; }
  const std::shared_ptr<ChassisGeometryParams>& getChassisGeometryParams() const { return chassis_geometry_params_; }
  int getBaseState() const { return state_; }
  geometry_msgs::Vector3 getVelCmd() const { return vel_cmd_; }
  const ChassisState& getChassisState() const { return chassis_state_; }
  const LegState& getLegState(Side side) const { return leg_state_[side]; }
  inline void setStateChange(bool state) { balance_state_changed_ = state; }
  inline void setCompleteStand(bool state) { complete_stand_ = state; }
  void setMode(int mode) { balance_mode_ = mode; }
  inline void clearRecoveryFlag() { overturn_ = false; }
  double getJointVelocity(int index) const { return joint_handles_[index]->getVelocity(); }
  double getWheelVelocity(Side side) const { return joint_handles_[4 + side]->getVelocity(); }
  double f_spring_force(double L0);
  void pubLegLenStatus(const bool& upstair_flag);
  void setRecoveryLegSpdTurnback(bool recovery_leg_spd_turnback) { recovery_leg_spd_turnback_ = recovery_leg_spd_turnback; }
  bool getRecoveryLegSpdTurnback() const { return recovery_leg_spd_turnback_.load(std::memory_order_acquire); }
protected:
  void refreshContactState(const ros::Time& time, const ros::Duration& period)
  {
    updateEstimation();
    chassis_state_.dt = period.toSec();
    updateChassisState();
    updateContactEstimation(time);
  }
  void readVirtualLeg(int side, double pitch_rate, double &carrier_rate);
  void observe(double pitch_rate, const Eigen::Vector2d &carrier_rates);
  Config lqr_config_;
  NormalFeedback normal_feedback_;

private:
  friend class Normal;
  friend class BipedalObservationTest; // Offline regression of the real observation/mode functions.
  void updateEstimation();
  void updateChassisState();
  void pubState();
  void publishMode();
  void publishCompatibilityStatus(const ros::Time &time);
  ControlParams action_params_;
  JumpParams jump_params_;
  VelocityKalmanFilter velocity_kf_;
  ContactEstimator contact_estimator_;
  bool contact_estimator_enabled_{ false };
  double contact_effort_delay_{ 0. }, contact_acceleration_delay_{ 0. };
  tf2::Quaternion rotation_base_imu_; // Fixed URDF installation, loaded before control starts.
  Eigen::Matrix3d rotation_world_base_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d imu_position_base_{Eigen::Vector3d::Zero()}, hip_midpoint_base_{Eigen::Vector3d::Zero()};
  bool setupVelocityEstimator(ros::NodeHandle &controller_nh);
  bool setupContactEstimator(ros::NodeHandle &controller_nh);
  void updateContactEstimation(const ros::Time& time);
  void updateNormalVelocity(double time, bool allow_wheel_velocity = true);
  void integrateVelocity();
  std::atomic_bool jump_active_{false};
  bool setupJumpParams(ros::NodeHandle& controller_nh);

  bool setupParams(ros::NodeHandle &controller_nh);
  bool loadLqrParams(ros::NodeHandle &controller_nh, Config &config);
  bool setupLQR(ros::NodeHandle &controller_nh);
  GainUpdate polyfit(const State10 &q, const Input4 &r, DesignReport &report) const;
  void reconfigCB(LQRWeightConfig &config, uint32_t level);
  void configureLqrInterface(ros::NodeHandle &controller_nh);
  Config design_config_; // Immutable non-RT model/domain after init.
  realtime_tools::RealtimeBuffer<GainUpdate> gain_update_buffer_;
  bool first_reconfigure_{true};
  std::unique_ptr<dynamic_reconfigure::Server<LQRWeightConfig>> lqr_server_;
  bool setupModelParams(ros::NodeHandle &controller_nh);
  bool setupThresholdParams(ros::NodeHandle &controller_nh);
  bool setupChassisGeometryParams(ros::NodeHandle &controller_nh);
  void triggerDown5cmStairAction() { down_5cm_stair_flag_.store(true, std::memory_order_release); }
  bool down5cmStairSrvCallback(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res);
  geometry_msgs::Twist odometry() override;

  std::shared_ptr<ModelParams> model_params_;
  std::array<double, 4> spring_force_coefficients_{{2094.45, -3091.28, 1408.375, -80.91}};
  std::shared_ptr<ChassisGeometryParams> chassis_geometry_params_;
  std::shared_ptr<LegStateThresholdParams> leg_threshold_params_;

  int balance_mode_ = BalanceMode::SIT_DOWN;
  bool balance_state_changed_ = false;
  std::shared_ptr<ModeManager> mode_manager_;

  ChassisState chassis_state_;
  LegState leg_state_[2];
  double default_leg_length_{0.12};
  std::atomic_bool down_5cm_stair_flag_{false};
  // stand up
  bool complete_stand_ = false, overturn_ = false;
  // recovery
  std::atomic<bool> recovery_leg_spd_turnback_{false};

  // handles
  hardware_interface::ImuSensorHandle imu_handle_;
  hardware_interface::JointHandle left_wheel_joint_handle_, right_wheel_joint_handle_;
  hardware_interface::JointHandle left_hip_joint_handle_, left_knee_joint_handle_, right_hip_joint_handle_,
      right_knee_joint_handle_;
  std::vector<hardware_interface::JointHandle *> joint_handles_;

  // Leg Cmd
  struct LegSetpoint
  {
    double length{.2};
    bool jump{false};
    ros::Time received;
  };
  realtime_tools::RealtimeBuffer<LegSetpoint> leg_setpoint_buffer_;
  ros::Time last_leg_setpoint_;
  double legCmd_{0.2};
  bool jumpCmd_{false};

  // ROS Interface
  ros::Subscriber leg_cmd_sub_, recovery_leg_spd_turnback_sub_;
  ros::Publisher unstick_pub_, upstair_status_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>> legged_chassis_mode_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisStatus>> legged_chassis_status_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::LeggedLQRStatus>> lqr_status_pub_;
  double last_yaw_command_{0.};
  double last_status_time_{-1.};
  uint64_t status_cycle_seq_{0}; // Per controller instance; deliberately retained across stop/start.
  ros::ServiceServer down_5cm_stair_srv_;
};
} // namespace rm_chassis_controllers
