#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include "bipedal_wheel_controller/controller.h"

namespace rm_chassis_controllers
{
namespace
{
LegSpd unfilteredLegSpeed(VMC& vmc, double hip_rate, double knee_rate)
{
  double force_column[2], torque_column[2];
  vmc.leg_conv(1., 0., force_column);
  vmc.leg_conv(0., 1., torque_column);
  return {force_column[0] * hip_rate + force_column[1] * knee_rate,
          torque_column[0] * hip_rate + torque_column[1] * knee_rate};
}

JumpParams makeTestJumpParams()
{
  JumpParams params;
  params.cooldown = 2.0;
  params.preload_length = 0.12;
  params.thrust_force = 350.0;
  params.thrust_length = 0.25;
  params.drive_force_ramp = 0.015;
  params.drive_kp = 28.0;
  params.drive_kd = 3.5;
  params.drive_momentum_gain = 12.;
  params.drive_pitch_target = 0.08;
  params.drive_rate_target = 0.35;
  params.theta_eq_launch_max = 0.11;
  params.preload_max_time = 0.040;
  params.preload_speed = 0.22;
  params.preload_tracking_kp = 0.;
  params.preload_angle_deadband = 0.015;
  params.launch_theta_bias = 0.05;
  params.launch_coast_offset = 0.035;
  params.launch_sweep_gain = 0.22;
  params.launch_velocity_gain = 0.23;
  params.launch_pitch_gain = 4.0;
  params.cone_exit_angle = 0.27;
  params.release_time = 0.025;
  params.min_air_time = 0.06;
  params.tuck_length = 0.12;
  params.air_tuck_time = 0.13;
  params.air_extend = 0.25;
  params.air_extend_start = 0.135;
  params.air_extend_time = 0.17;
  params.air_kp = 850.0;
  params.air_kd = 42.0;
  params.air_theta = 0.10;
  params.air_theta_vel_gain = 0.03;
  params.air_theta_time = 0.18;
  params.air_theta_kp = 6.0;
  params.air_theta_kd = 0.8;
  params.air_body_kd = 1.8;
  params.air_wheel_kp = 0.12;
  params.landing_hold = 0.05;
  params.landing_v_hold = 0.08;
  params.landing_v_blend = 0.25;
  params.landing_kp_init = 1050.0;
  params.landing_kd = 190.0;
  params.landing_shrink_time = 0.55;
  params.landing_pitch_kp = 28.0;
  params.landing_pitch_kd = 4.0;
  return params;
}

void setFullJumpParams(ros::NodeHandle& nh)
{
  const JumpParams defaults = makeTestJumpParams();
  ros::NodeHandle jump(nh, "jump");
  for (const auto& field : JumpParams::fields())
    jump.setParam(field.name, defaults.*(field.member));
}
}  // namespace

TEST(VmcSpeedFilterTest, EachInstanceSeedsFromItsOwnFirstSample)
{
  VMC left(.21, .248), right(.21, .248);
  left.calc_jacobian(2.7, M_PI - 2.7);
  right.calc_jacobian(2.5, M_PI - 2.5);
  const auto left_raw = unfilteredLegSpeed(left, 1.2, -.4);
  const auto right_raw = unfilteredLegSpeed(right, -.8, .7);
  left.leg_spd(1.2, -.4);
  right.leg_spd(-.8, .7);
  EXPECT_NEAR(left.getSpd().dL0, left_raw.dL0, 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, left_raw.dTheta, 1e-12);
  EXPECT_NEAR(right.getSpd().dL0, right_raw.dL0, 1e-12);
  EXPECT_NEAR(right.getSpd().dTheta, right_raw.dTheta, 1e-12);
}

TEST(VmcSpeedFilterTest, InterleavedCallsPreserveEachLegFilterHistory)
{
  VMC left(.21, .248), right(.21, .248);
  left.calc_jacobian(2.7, M_PI - 2.7);
  right.calc_jacobian(2.5, M_PI - 2.5);
  LegSpd left_expected = unfilteredLegSpeed(left, 1.2, -.4);
  LegSpd right_expected = unfilteredLegSpeed(right, -.8, .7);
  left.leg_spd(1.2, -.4);
  right.leg_spd(-.8, .7);
  const double samples[][4] = {{-.3, .5, 1., -.2}, {.9, .1, -.5, -.7}};
  for (const auto& sample : samples)
  {
    const auto left_raw = unfilteredLegSpeed(left, sample[0], sample[1]);
    const auto right_raw = unfilteredLegSpeed(right, sample[2], sample[3]);
    left_expected = {.4 * left_raw.dL0 + .6 * left_expected.dL0,
                     .4 * left_raw.dTheta + .6 * left_expected.dTheta};
    right_expected = {.4 * right_raw.dL0 + .6 * right_expected.dL0,
                      .4 * right_raw.dTheta + .6 * right_expected.dTheta};
    left.leg_spd(sample[0], sample[1]);
    right.leg_spd(sample[2], sample[3]);
    EXPECT_NEAR(left.getSpd().dL0, left_expected.dL0, 1e-12);
    EXPECT_NEAR(left.getSpd().dTheta, left_expected.dTheta, 1e-12);
    EXPECT_NEAR(right.getSpd().dL0, right_expected.dL0, 1e-12);
    EXPECT_NEAR(right.getSpd().dTheta, right_expected.dTheta, 1e-12);
  }
}

// Exercise production methods with in-memory handles and a private rostest master.
// No RobotHW, simulation, or bus is involved. Status tests use only private ROS topics.
class BipedalObservationTest : public ::testing::Test
{
protected:
  BipedalController controller_;
  double positions_[6]{}, velocities_[6]{}, efforts_[6]{}, commands_[6]{};
  double orientation_[4]{0., 0., 0., 1.}, gyro_[3]{}, acceleration_[3]{0., 0., 9.81};
  tf2_ros::Buffer transforms_;
  std::vector<hardware_interface::JointHandle> handles_;
  control_toolbox::Pid roll_{1500., 0., 35., 30., -30.};
  control_toolbox::Pid leg_l_{1000., 100., 60., 10., -10.}, leg_r_{1000., 100., 60., 10., -10.};
  control_toolbox::Pid theta_l_, theta_r_;
  std::unique_ptr<Normal> normal_;

  void SetUp() override
  {
    ros::Time::init();
    for (int i = 0; i < 6; ++i)
      handles_.emplace_back(hardware_interface::JointStateHandle(std::to_string(i), &positions_[i],
                                                               &velocities_[i], &efforts_[i]), &commands_[i]);
    for (auto &handle : handles_)
      controller_.joint_handles_.push_back(&handle);
    controller_.left_hip_joint_handle_ = handles_[0];
    controller_.left_knee_joint_handle_ = handles_[1];
    controller_.right_hip_joint_handle_ = handles_[2];
    controller_.right_knee_joint_handle_ = handles_[3];
    controller_.left_wheel_joint_handle_ = handles_[4];
    controller_.right_wheel_joint_handle_ = handles_[5];
    controller_.imu_handle_ = hardware_interface::ImuSensorHandle(
        "test_imu", "test_imu_frame", orientation_, nullptr, gyro_, nullptr, acceleration_, nullptr);
    controller_.robot_state_handle_ = rm_control::RobotStateHandle("test_state", &transforms_);
    positions_[0] = positions_[2] = 2.7 - M_PI;
    positions_[1] = positions_[3] = M_PI - 2.7;
    for (int side = 0; side < 2; ++side)
    {
      auto &vmc = controller_.leg_state_[side].vmc;
      vmc = std::make_shared<VMC>(.21, .248);
      vmc->calc_jacobian(2.7, M_PI - 2.7);
      vmc->leg_pos(2.7, M_PI - 2.7);
    }
    auto &config = controller_.lqr_config_;
    config.wheel_radius = .08;
    config.model.Rw = config.wheel_radius;
    config.domain << .06, .40, .06, .40;
    // Simple valid trim and constant gains, only for exercising the real Normal path.
    config.model.geometry_domain << .06, .40;
    config.model.mb = 10.;
    config.model.Ib = .38;
    config.model.mw = .8;
    config.model.g = 9.8;
    for (auto &leg : config.model.legs)
    {
      leg.mass = 1.;
      leg.lb[0] = .1;
      leg.lw[0] = .2;
      leg.inertia[0] = .01;
    }
    config.coeffs(0, 4 * V) = config.coeffs(0, 1 + 4 * V) = 1.;
    controller_.model_params_ = std::make_shared<ModelParams>();
    controller_.model_params_->M = 12.;
    controller_.model_params_->f_gravity = 110.;
    controller_.chassis_geometry_params_ = std::make_shared<ChassisGeometryParams>();
    controller_.chassis_geometry_params_->wheel_track = .446;
    controller_.legCmd_ = .15;
    controller_.balance_mode_ = NORMAL;
    controller_.complete_stand_ = true;
    controller_.jump_params_ = makeTestJumpParams();
    ASSERT_TRUE(configureInstallation());
    stageGain(config.coeffs, config.q, config.r);
    normal_.reset(new Normal(&controller_, {&leg_l_, &leg_r_}, &roll_));
    state().linear_acc.z = 9.81;
    prepareCycle();
  }

  ChassisState &state() { return controller_.chassis_state_; }
  NormalFeedback &feedback() { return controller_.normal_feedback_; }
  Config &config() { return controller_.lqr_config_; }
  JumpParams& jumpParams() { return controller_.jump_params_; }
  bool configureJump(ros::NodeHandle& nh)
  {
    return controller_.setupJumpParams(nh);
  }
  bool configureContactObservation()
  {
    ros::NodeHandle nh("~contact_installation");
    ros::NodeHandle contact(nh, "contact_estimator");
    contact.setParam("effective_inertia_mass", std::vector<double>{1., 1.});
    contact.setParam("link_gravity_mass", std::vector<double>{0., 0.});
    const std::pair<const char*, double> params[] = {
      {"length_min", .09}, {"length_max", .35}, {"min_jacobian_rcond", .001},
      {"filter_tau", .004}, {"warmup_time", .012}, {"max_sample_gap", .005},
      {"alignment_tolerance", 25e-6}, {"airborne_force", 15.}, {"contact_force", 30.},
      {"airborne_dwell", .01}, {"contact_dwell", .01}, {"effort_delay", .001}, {"acceleration_delay", .001}
    };
    for (const auto& parameter : params)
      contact.setParam(parameter.first, parameter.second);
    return controller_.setupContactEstimator(nh);
  }
  void contactObservation(double time)
  {
    controller_.updateEstimation();
    controller_.updateChassisState();
    controller_.updateContactEstimation(ros::Time(time));
  }
  void observeJumpPitch(double time, double pitch)
  {
    observation_time_ = time;
    state().dt = .001;
    orientation_[1] = std::sin(.5 * pitch);
    orientation_[3] = std::cos(.5 * pitch);
    controller_.updateEstimation();
    controller_.updateChassisState();  // readVirtualLeg adds body pitch to both measured mechanical angles.
  }
  bool configureInstallation(const std::string& imu_chain = R"(
      <link name="test_imu_frame"/>
      <joint name="imu_joint" type="fixed">
        <parent link="base_link"/><child link="test_imu_frame"/>
      </joint>)")
  {
    const std::string description = R"(<robot name="observation_test">
      <link name="base_link"/><link name="left_hip"/><link name="right_hip"/>
      <joint name="left_hip_joint" type="fixed">
        <parent link="base_link"/><child link="left_hip"/>
      </joint>
      <joint name="right_hip_joint" type="fixed">
        <parent link="base_link"/><child link="right_hip"/>
      </joint>)" + imu_chain + "</robot>";
    ros::param::set("robot_description", description);
    ros::NodeHandle nh("~installation");
    return controller_.setupVelocityEstimator(nh);
  }
  void estimate() { controller_.updateEstimation(); }
  Eigen::Vector3d imuPosition() const { return controller_.imu_position_base_; }
  void legCommand(double length) { controller_.legCmd_ = length; }
  double observation_time_{0.};
  void observe(double time, double dt = .001)
  {
    observation_time_ = time;
    seedContact(time);
    state().dt = dt;
    for (int side = 0; side < 2; ++side)
      state().length[side] = controller_.leg_state_[side].vmc->getPos().L0;
    const double pitch_rate = state().angular_vel.y * std::cos(state().roll) -
                              state().angular_vel.z * std::sin(state().roll);
    controller_.observe(pitch_rate, Eigen::Vector2d::Zero());
  }
  void seedContact(double time)
  {
    state().contact.sample_time = time - .001;
    for (auto& leg : state().contact.legs)
    {
      leg.valid = true;
      leg.state = ContactState::CONTACT;
      leg.contact_candidate = true;
      leg.airborne_candidate = false;
    }
  }
  void baseMode(int mode) { controller_.state_ = mode; }
  void velocityCommand(double velocity) { controller_.vel_cmd_.x = velocity; }
  void integrate() { controller_.integrateVelocity(); }
  void ground(bool allow_wheel_velocity = true)
  {
    controller_.updateNormalVelocity(observation_time_, allow_wheel_velocity);
    controller_.integrateVelocity();
  }
  void stageGain(const Eigen::Matrix<double, 10, 40> &coeffs, const State10 &q, const Input4 &r)
  {
    GainUpdate update;
    update.coeffs = coeffs;
    update.q = q;
    update.r = r;
    controller_.gain_update_buffer_.writeFromNonRT(update);
  }
  void applyCommands(const Joint6& commands) { setJointCommands(controller_.joint_handles_, commands); }
  void execute() { applyCommands(normal_->execute(ros::Time(observation_time_), ros::Duration(state().dt))); }
  void reenter() { controller_.setStateChange(false); }
  void jump(bool active = true) { controller_.jumpCmd_ = active; }
  bool jumpCmd() const { return controller_.jumpCmd_; }
  void jumpLengths(double left, double right)
  {
    const double lengths[] = {left, right};
    for (int side = 0; side < 2; ++side)
    {
      auto& vmc = *controller_.getLegState(static_cast<Side>(side)).vmc;
      // Symmetric zero-angle posture of the fixture's five-bar linkage (l5 = 0).
      const double a = vmc.getL1(), b = vmc.getL2(), length = lengths[side];
      const double hip = M_PI - std::asin((length * length + a * a - b * b) / (2. * a * length));
      positions_[2 * side] = hip - M_PI;
      positions_[2 * side + 1] = M_PI - hip;
      vmc.calc_jacobian(hip, M_PI - hip);
      vmc.leg_pos(hip, M_PI - hip);
      vmc.leg_spd(0., 0.);
      ASSERT_NEAR(vmc.getPos().L0, length, 1e-12);
    }
  }
  void overturn() { controller_.overturn_ = true; }
  void prepareCycle()
  {
    ros::NodeHandle nh("~cycle");
    controller_.mode_manager_ = std::make_shared<ModeManager>(&controller_, nh);
    controller_.ramp_x_ = std::make_unique<RampFilter<double>>(1., .001);
    controller_.ramp_y_ = std::make_unique<RampFilter<double>>(1., .001);
    controller_.ramp_w_ = std::make_unique<RampFilter<double>>(1., .001);
    controller_.legged_chassis_mode_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(nh, "mode", 1));
    controller_.unstick_pub_ = nh.advertise<std_msgs::Bool>("unstick", 1);
    controller_.state_ = rm_msgs::ChassisCmd::FOLLOW;
  }
  void cycle()
  {
    seedContact(10.);
    controller_.last_status_time_ = 10.; // Compatibility publishers are prepared only by status tests.
    controller_.moveJoint(ros::Time(10.), ros::Duration(.001));
  }
  void restart()
  {
    prepareCycle();
    controller_.starting(ros::Time(20.));
    EXPECT_EQ(controller_.state_, rm_msgs::ChassisCmd::FALLEN);
  }
  void cycleWithPreStartCommand()
  {
    restart();
    ros::NodeHandle nh("~startup");
    controller_.legged_chassis_mode_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(nh, "mode", 1));
    controller_.unstick_pub_ = nh.advertise<std_msgs::Bool>("unstick", 1);
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "test_imu_frame";
    transform.transform.rotation.w = 1.;
    ASSERT_TRUE(transforms_.setTransform(transform, "test", true));
    // ChassisBase has selected RAW from the existing command buffer.
    controller_.cmd_struct_.stamp_ = ros::Time(19.);
    controller_.cmd_struct_.cmd_chassis_.stamp = ros::Time(19.);
    controller_.cmd_struct_.cmd_chassis_.mode = rm_msgs::ChassisCmd::RAW;
    controller_.cmd_rt_buffer_.initRT(controller_.cmd_struct_);
    controller_.state_ = rm_msgs::ChassisCmd::RAW;
    controller_.last_status_time_ = 20.001;
    controller_.moveJoint(ros::Time(20.001), ros::Duration(.001));
  }
  double rollDerivative()
  {
    double p, i, d;
    roll_.getCurrentPIDErrors(&p, &i, &d);
    return d;
  }

  uint64_t cycleSeq() const { return controller_.status_cycle_seq_; }
  void statusSnapshot(const ros::Time &time, rm_msgs::LeggedChassisStatus &chassis, rm_msgs::LeggedLQRStatus &lqr)
  {
    ros::NodeHandle nh("~status");
    // Only the publisher storage is prepared here; all field projection uses production code.
    controller_.legged_chassis_status_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisStatus>(nh, "chassis", 1));
    controller_.lqr_status_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedLQRStatus>(nh, "lqr", 1));
    controller_.legged_chassis_status_pub_->msg_.linear_acc_base.resize(3);
    auto &m = controller_.lqr_status_pub_->msg_;
    m.left_leg_ref.resize(6);
    m.right_leg_ref.resize(6);
    m.left_leg_error.resize(6);
    m.right_leg_error.resize(6);
    m.left_leg_u.resize(2);
    m.right_leg_u.resize(2);
    m.F_leg.resize(2);
    m.unstick.resize(2);
    bool got_chassis = false, got_lqr = false;
    auto chassis_sub = nh.subscribe<rm_msgs::LeggedChassisStatus>("chassis", 1,
        [&](const rm_msgs::LeggedChassisStatus::ConstPtr &msg) { chassis = *msg; got_chassis = true; });
    auto lqr_sub = nh.subscribe<rm_msgs::LeggedLQRStatus>("lqr", 1,
        [&](const rm_msgs::LeggedLQRStatus::ConstPtr &msg) { lqr = *msg; got_lqr = true; });
    const auto deadline = ros::WallTime::now() + ros::WallDuration(2.);
    while ((!got_chassis || !got_lqr) && ros::WallTime::now() < deadline)
    {
      controller_.publishCompatibilityStatus(time);
      ros::spinOnce();
      ros::WallDuration(.001).sleep();
    }
    ASSERT_TRUE(got_chassis);
    ASSERT_TRUE(got_lqr);
  }
};

TEST_F(BipedalObservationTest, StopStartReseedsBothVmcSpeedFiltersFromNewMeasurements)
{
  auto& left = *controller_.getLegState(LEFT).vmc;
  auto& right = *controller_.getLegState(RIGHT).vmc;
  velocities_[0] = 1.2;
  velocities_[1] = -.4;
  velocities_[2] = -.8;
  velocities_[3] = .7;
  estimate();
  controller_.stopping(ros::Time(10.));
  controller_.starting(ros::Time(20.));
  positions_[0] = 2.5 - M_PI;
  positions_[1] = M_PI - 2.5;
  velocities_[0] = -.3;
  velocities_[1] = .5;
  velocities_[2] = 1.;
  velocities_[3] = -.2;
  estimate();
  const auto left_raw = unfilteredLegSpeed(left, velocities_[0], velocities_[1]);
  const auto right_raw = unfilteredLegSpeed(right, velocities_[2], velocities_[3]);
  EXPECT_NEAR(left.getSpd().dL0, left_raw.dL0, 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, left_raw.dTheta, 1e-12);
  EXPECT_NEAR(right.getSpd().dL0, right_raw.dL0, 1e-12);
  EXPECT_NEAR(right.getSpd().dTheta, right_raw.dTheta, 1e-12);
}

TEST_F(BipedalObservationTest, FixedImuChainMatchesTfAndKeepsFreshMeasurementsWithoutTf)
{
  ASSERT_TRUE(configureInstallation(R"(
      <link name="imu_mount"/><link name="test_imu_frame"/>
      <joint name="mount_joint" type="fixed">
        <parent link="base_link"/><child link="imu_mount"/>
        <origin xyz=".1 .02 -.08" rpy=".2 -.1 .3"/>
      </joint>
      <joint name="imu_joint" type="fixed">
        <parent link="imu_mount"/><child link="test_imu_frame"/>
        <origin xyz=".03 -.04 .01" rpy="-.15 .25 .1"/>
      </joint>)"));
  auto rotation = [](double roll, double pitch, double yaw) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  };
  const Eigen::Matrix3d first = rotation(.2, -.1, .3), second = rotation(-.15, .25, .1);
  for (int side = 0; side < 2; ++side)
  {
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = side == 0 ? "base_link" : "imu_mount";
    transform.child_frame_id = side == 0 ? "imu_mount" : "test_imu_frame";
    const Eigen::Quaterniond q(side == 0 ? first : second);
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();
    transform.transform.translation.x = side == 0 ? .1 : .03;
    transform.transform.translation.y = side == 0 ? .02 : -.04;
    transform.transform.translation.z = side == 0 ? -.08 : .01;
    ASSERT_TRUE(transforms_.setTransform(transform, "test", true));
  }
  const auto old_mounting = transforms_.lookupTransform("base_link", "test_imu_frame", ros::Time(0));
  const auto& q = old_mounting.transform.rotation;
  const Eigen::Matrix3d base_imu = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
  const auto& p = old_mounting.transform.translation;
  EXPECT_TRUE(imuPosition().isApprox(Eigen::Vector3d(p.x, p.y, p.z), 1e-12));
  transforms_.clear();
  const Eigen::Vector3d angular(.3, -.2, .4), specific_force(.2, -.4, 9.7);
  const Eigen::Vector3d gyro_imu = base_imu.transpose() * angular;
  const Eigen::Vector3d force_imu = base_imu.transpose() * specific_force;
  for (int i = 0; i < 3; ++i)
  {
    gyro_[i] = gyro_imu[i];
    acceleration_[i] = force_imu[i];
  }
  for (double yaw : {.6, -.4})
  {
    const Eigen::Matrix3d world_base = rotation(.27, -.31, yaw);
    const Eigen::Quaterniond measured(world_base * base_imu);
    orientation_[0] = measured.x();
    orientation_[1] = measured.y();
    orientation_[2] = measured.z();
    orientation_[3] = measured.w();
    estimate();
    EXPECT_NEAR(state().roll, .27, 1e-12);
    EXPECT_NEAR(state().pitch, -.31, 1e-12);
    EXPECT_NEAR(state().yaw, yaw, 1e-12);
    EXPECT_NEAR(state().angular_vel.x, angular.x(), 1e-12);
    EXPECT_NEAR(state().angular_vel.y, angular.y(), 1e-12);
    EXPECT_NEAR(state().angular_vel.z, angular.z(), 1e-12);
    EXPECT_NEAR(state().linear_acc.x, specific_force.x(), 1e-12);
    EXPECT_NEAR(state().linear_acc.y, specific_force.y(), 1e-12);
    EXPECT_NEAR(state().linear_acc.z, specific_force.z(), 1e-12);
    const Eigen::Vector3d gravity = world_base.transpose() * Eigen::Vector3d::UnitZ();
    EXPECT_NEAR(state().upright_z, world_base(2, 2), 1e-12);
    EXPECT_NEAR(state().recovery_pitch, std::atan2(-gravity.x(), gravity.z()), 1e-12);
    EXPECT_NEAR(state().recovery_roll, std::atan2(gravity.y(), std::hypot(gravity.x(), gravity.z())), 1e-12);
  }
}

TEST_F(BipedalObservationTest, InvalidImuInstallationIsRejectedDuringInitialization)
{
  EXPECT_FALSE(configureInstallation("<link"));
  EXPECT_FALSE(configureInstallation("")); // A valid URDF without the IMU frame.
  EXPECT_FALSE(configureInstallation(R"(
      <link name="test_imu_frame"/>
      <joint name="imu_joint" type="floating">
        <parent link="base_link"/><child link="test_imu_frame"/>
      </joint>)"));
  EXPECT_FALSE(configureInstallation(R"(
      <link name="world"/><link name="test_imu_frame"/>
      <joint name="base_root" type="fixed">
        <parent link="world"/><child link="base_link"/>
      </joint>
      <joint name="imu_joint" type="fixed">
        <parent link="world"/><child link="test_imu_frame"/>
      </joint>)"));
}

TEST_F(BipedalObservationTest, NominalPiPitchImuInstallationPreservesBaseAxesAndGravity)
{
  ASSERT_TRUE(configureInstallation(R"(
      <link name="test_imu_frame"/>
      <joint name="imu_joint" type="fixed">
        <parent link="base_link"/><child link="test_imu_frame"/>
        <origin xyz=".15962 0 -.099125" rpy="0 3.141592653589793 0"/>
      </joint>)"));
  orientation_[1] = 1.;
  orientation_[3] = 0.;
  gyro_[0] = -.3;
  gyro_[1] = .2;
  gyro_[2] = -.4;
  acceleration_[2] = -9.81;
  estimate();
  EXPECT_TRUE(imuPosition().isApprox(Eigen::Vector3d(.15962, 0., -.099125), 1e-12));
  EXPECT_NEAR(state().roll, 0., 1e-12);
  EXPECT_NEAR(state().pitch, 0., 1e-12);
  EXPECT_NEAR(state().yaw, 0., 1e-12);
  EXPECT_NEAR(state().angular_vel.x, .3, 1e-12);
  EXPECT_NEAR(state().angular_vel.y, .2, 1e-12);
  EXPECT_NEAR(state().angular_vel.z, .4, 1e-12);
  EXPECT_NEAR(state().linear_acc.z, 9.81, 1e-12);
  EXPECT_NEAR(state().upright_z, 1., 1e-12);
}

TEST_F(BipedalObservationTest, StatusReconstructsFullStateReferenceAndErrorWithPitchSigns)
{
  static_assert(ros::message_traits::HasHeader<rm_msgs::LeggedChassisStatus>::value, "ROS tools need a leading header");
  static_assert(ros::message_traits::HasHeader<rm_msgs::LeggedLQRStatus>::value, "ROS tools need a leading header");
  cycle(); // Count a real moveJoint call using in-memory IMU/TF handles.
  state().x << 1.2, -.3, 7.4, -.8, .11, -.12, .13, -.14, .15, -.16;
  state().length << .18, .23;
  state().roll = -.07;
  state().linear_acc.x = 1.;
  state().linear_acc.y = -2.;
  state().linear_acc.z = 9.7;
  feedback().reference << .9, -.2, 7.1, -.6, .01, -.02, .03, -.04, .05, -.06;
  feedback().reference_valid = feedback().active = true;
  rm_msgs::LeggedChassisStatus c;
  rm_msgs::LeggedLQRStatus f;
  const ros::Time time(1790754500, 123456789);
  statusSnapshot(time, c, f);
  ASSERT_EQ(c.cycle_seq, cycleSeq());
  ASSERT_EQ(c.cycle_seq, f.cycle_seq);
  EXPECT_EQ(c.header.stamp, time);
  EXPECT_EQ(f.header.stamp, time); // Preserve integer nanoseconds, not a double round-trip.
  EXPECT_TRUE(f.reference_valid);
  EXPECT_TRUE(f.normal_active);
  State10 x, ref, error;
  x << c.x, c.x_dot, c.yaw, c.d_yaw, c.left_leg_theta, c.left_leg_theta_dot,
       c.right_leg_theta, c.right_leg_theta_dot, -c.pitch, -c.d_pitch;
  ref << f.left_leg_ref[2], f.left_leg_ref[3], f.yaw_ref, f.yaw_rate_ref,
         f.left_leg_ref[0], f.left_leg_ref[1], f.right_leg_ref[0], f.right_leg_ref[1],
         -f.left_leg_ref[4], -f.left_leg_ref[5];
  error << f.left_leg_error[2], f.left_leg_error[3], c.yaw - f.yaw_ref, c.d_yaw - f.yaw_rate_ref,
           f.left_leg_error[0], f.left_leg_error[1], f.right_leg_error[0], f.right_leg_error[1],
           -f.left_leg_error[4], -f.left_leg_error[5];
  EXPECT_TRUE(x.isApprox(state().x, 1e-14));
  EXPECT_TRUE(ref.isApprox(feedback().reference, 1e-14));
  EXPECT_TRUE(error.isApprox(state().x - feedback().reference, 1e-14));
  EXPECT_DOUBLE_EQ(c.roll, state().roll);
  EXPECT_DOUBLE_EQ(c.left_leg_length, .18);
  EXPECT_DOUBLE_EQ(c.right_leg_length, .23);
  ASSERT_EQ(c.linear_acc_base.size(), 3u);
  EXPECT_DOUBLE_EQ(c.linear_acc_base[2], 9.7);
}

TEST_F(BipedalObservationTest, StatusDistinguishesFallbackReferenceFromInactiveOutput)
{
  state().x.setConstant(.2);
  state().x[YAW] = 7.4;
  state().x[YAW_RATE] = -.8;
  feedback().reference.setConstant(99.); // Old reference must not leak through the invalid flag.
  feedback().output.setConstant(42.);
  feedback().axial_force.setConstant(123.);
  rm_msgs::LeggedChassisStatus c;
  rm_msgs::LeggedLQRStatus f;
  statusSnapshot(ros::Time(10.), c, f);
  EXPECT_FALSE(f.reference_valid);
  EXPECT_FALSE(f.normal_active);
  EXPECT_DOUBLE_EQ(f.yaw_ref, c.yaw);
  EXPECT_DOUBLE_EQ(f.yaw_rate_ref, c.d_yaw);
  for (double e : f.left_leg_error) EXPECT_DOUBLE_EQ(e, 0.);
  for (double u : f.left_leg_u) EXPECT_DOUBLE_EQ(u, 0.);
  for (double force : f.F_leg) EXPECT_DOUBLE_EQ(force, 0.);
  feedback().reference_valid = true; // A retained reference alone does not imply active U/F.
  statusSnapshot(ros::Time(11.), c, f);
  EXPECT_TRUE(f.reference_valid);
  EXPECT_FALSE(f.normal_active);
  EXPECT_DOUBLE_EQ(f.yaw_ref, 99.);
  EXPECT_DOUBLE_EQ(f.yaw_rate_ref, 99.);
  for (double u : f.left_leg_u) EXPECT_DOUBLE_EQ(u, 0.);
}

TEST_F(BipedalObservationTest, StatusCycleCountsCallsAndSurvivesStopStart)
{
  EXPECT_EQ(cycleSeq(), 0u);
  cycle();
  cycle(); // Same ROS time and no published status, still a new control cycle.
  EXPECT_EQ(cycleSeq(), 2u);
  controller_.stopping(ros::Time(11.));
  restart();
  EXPECT_EQ(cycleSeq(), 2u);
  cycle(); // ROS label 10 is now older than starting's label 20.
  EXPECT_EQ(cycleSeq(), 3u);
}

TEST_F(BipedalObservationTest, JitterKeepsNormalReferencePidAndIntegration)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  feedback().reference[YAW] = .7;
  double t = 10.;
  for (double interval : {.001, .001023, .000977, .001023, .000977})
  {
    t += interval;
    observe(t); // Nominal host step stays 1 ms.
    const double previous_s = state().x[S];
    double p, old_i, d, new_i;
    leg_l_.getCurrentPIDErrors(&p, &old_i, &d);
    execute();
    leg_l_.getCurrentPIDErrors(&p, &new_i, &d);
    EXPECT_LT(new_i, old_i); // No spurious Normal reentry/PID reset.
    EXPECT_GT(state().x[S], previous_s);
    EXPECT_DOUBLE_EQ(feedback().reference[YAW], .7);
    EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
    EXPECT_TRUE(feedback().active);
    EXPECT_NE(commands_[4], 0.);
  }
}

TEST_F(BipedalObservationTest, NormalAccumulatesSlowDriftWithZeroPositionReference)
{
  velocities_[4] = velocities_[5] = 2.;
  state().x[S] = 1.;
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  EXPECT_DOUBLE_EQ(state().x[S], 0.); // First Normal feedback clears the integral.
  observe(10.001023);
  execute();
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  EXPECT_DOUBLE_EQ(feedback().reference[S], 0.);
  velocityCommand(.2);
  observe(10.002);
  execute();
  EXPECT_DOUBLE_EQ(state().x[S], 0.);
  EXPECT_DOUBLE_EQ(feedback().reference[S], 0.);
  velocityCommand(0.);
  observe(10.003);
  execute();
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  EXPECT_DOUBLE_EQ(feedback().reference[S], 0.);
}

TEST_F(BipedalObservationTest, PositionIntegralUsesOriginalSpeedCommandAndRawConditions)
{
  struct Sample
  {
    int mode;
    double speed, command, position;
  };
  const Sample samples[] = {
      {rm_msgs::ChassisCmd::FOLLOW, .5, .01, 1.0005},
      {rm_msgs::ChassisCmd::FOLLOW, -.5, -.01, .9995},
      {rm_msgs::ChassisCmd::FOLLOW, .5001, 0., 0.},
      {rm_msgs::ChassisCmd::FOLLOW, -.5001, 0., 0.},
      {rm_msgs::ChassisCmd::FOLLOW, .2, .0101, 0.},
      {rm_msgs::ChassisCmd::FOLLOW, -.2, -.0101, 0.},
      {rm_msgs::ChassisCmd::RAW, .2, 0., 0.}};
  for (const auto& sample : samples)
  {
    baseMode(sample.mode);
    velocityCommand(sample.command);
    state().x[S] = 1.;
    state().x[V] = sample.speed;
    state().dt = .001;
    integrate();
    EXPECT_NEAR(state().x[S], sample.position, 1e-12);
    EXPECT_DOUBLE_EQ(state().x[V], sample.speed);
    EXPECT_DOUBLE_EQ(state().x_vel, sample.speed);
  }
}

TEST_F(BipedalObservationTest, SuppliedStepControlsIntegralNotRosLabels)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  double expected = .00016, t = 10.;
  EXPECT_NEAR(state().x[S], expected, 1e-12); // The first sample contributes its supplied dt.
  for (double dt : {.001, .001023, .000977})
  {
    t += .001; // A host may instead supply actual positive intervals.
    observe(t, dt);
    integrate();
    expected += .16 * dt;
    EXPECT_NEAR(state().x[S], expected, 1e-12);
  }
}

TEST_F(BipedalObservationTest, JitterDoesNotReseedVelocityFilter)
{
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  observe(10.001023);
  ground();
  EXPECT_GT(state().x[V], 0.);
  EXPECT_LT(state().x[V], .8); // Reseeding would return the raw .8 m/s.
}

TEST_F(BipedalObservationTest, RepeatedAndBackwardLabelsDoNotInterruptIntegration)
{
  velocities_[4] = velocities_[5] = 2.;
  state().yaw = 3.13;
  observe(10.);
  execute();
  feedback().reference[YAW] = .7;
  for (double t : {10., 9.})
  {
    const double previous_s = state().x[S];
    state().yaw = -3.13;
    observe(t);
    execute();
    EXPECT_NEAR(state().x[S], previous_s + state().x[V] * .001, 1e-12);
    EXPECT_NEAR(state().x[YAW], 2 * M_PI - 3.13, 1e-12);
    EXPECT_DOUBLE_EQ(feedback().reference[YAW], .7);
    EXPECT_TRUE(feedback().active);
    EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
  }
}

TEST_F(BipedalObservationTest, RepeatedAndBackwardLabelsDoNotReseedVelocityFilter)
{
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  for (double t : {10., 9.})
  {
    observe(t);
    ground();
    EXPECT_GT(state().x[V], 0.);
    EXPECT_LT(state().x[V], .8); // A reseed would immediately use the raw speed.
  }
}

TEST_F(BipedalObservationTest, ForwardRosJumpIsNotIntegratedAsElapsedTime)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  observe(1000.);
  integrate();
  EXPECT_NEAR(state().x[S], .00032, 1e-12);
}

TEST_F(BipedalObservationTest, CachedImuInstallationStillIntegratesTheCurrentCycle)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  cycle(); // Enter Normal through the real mode manager before accumulating S.
  observe(10.001);
  integrate();
  const double saved_s = state().x[S];
  cycle(); // Estimation and Normal continue with the installation cached at init.
  EXPECT_NEAR(state().x[S], saved_s + .00016, 1e-12);
  observe(30.);
  integrate();
  EXPECT_NEAR(state().x[S], saved_s + .00032, 1e-12);
}

TEST_F(BipedalObservationTest, CachedImuInstallationDoesNotReseedVelocityFilter)
{
  cycle(); // Complete Normal entry before testing uninterrupted in-mode history.
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  observe(10.001);
  ground();
  cycle();
  observe(30.);
  ground();
  EXPECT_GT(state().x[V], 0.);
  EXPECT_LT(state().x[V], .8);
}

TEST_F(BipedalObservationTest, PostureRoutingRetainsSitDownPriorityAndShortLegProtection)
{
  const struct Sample
  {
    double length, left_angle, right_angle, pitch, roll;
    int mode;
  } samples[] = {{.15, 1.01, 0., 0., 0., SIT_DOWN}, {.15, 0., -1.01, 0., 0., SIT_DOWN},
                 {.15, 0., 0., .5, 0., PROTECT}, {.15, 0., 0., .7, 0., SIT_DOWN},
                 {.15, 0., 0., 0., .5, PROTECT}, {.15, 0., 0., 0., .9, SIT_DOWN},
                 {.24, 0., 0., .5, .5, NORMAL}};
  for (const auto& sample : samples)
  {
    controller_.setMode(NORMAL);
    controller_.setCompleteStand(true);
    controller_.setStateChange(false);
    legCommand(sample.length);
    observe(10.);
    state().x[THETA_L] = sample.left_angle;
    state().x[THETA_R] = sample.right_angle;
    state().x[BODY_PITCH] = sample.pitch;
    state().roll = sample.roll;
    execute();
    EXPECT_EQ(controller_.getBalanceMode(), sample.mode);
  }
}

TEST_F(BipedalObservationTest, NormalPostureExitsClearPositionIntegral)
{
  velocities_[4] = velocities_[5] = 2.;
  for (const auto& exit : {std::make_pair(.9, SIT_DOWN), std::make_pair(.5, PROTECT)})
  {
    state().roll = exit.first;
    state().x[S] = .1;
    observe(10.);
    execute();
    EXPECT_EQ(controller_.getBalanceMode(), exit.second);
    EXPECT_DOUBLE_EQ(state().x[S], 0.);
    EXPECT_NEAR(state().x_vel, .16, 1e-12);
  }
}

TEST_F(BipedalObservationTest, JumpUsesOneVelocityUpdateAndPositionIntegralMatchesMotionState)
{
  // Stationary PRELOAD integrates S normally.
  jumpLengths(.12, .12);
  velocities_[4] = velocities_[5] = 1.;
  observe(10.); execute();
  jump(); observe(10.001); execute();
  ASSERT_TRUE(normal_->jumpDecision().active());
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(state().x[S], .00008, 1e-12);
  EXPECT_TRUE(feedback().active);
  EXPECT_TRUE(controller_.getCompleteStand());

  // Moving PRELOAD keeps S at 0. A new command must not overwrite the running wheel trajectory.
  velocityCommand(1.5);
  velocities_[4] = velocities_[5] = 18.75; // 1.5 m/s at Rw = 0.08
  observe(10.002); execute();
  EXPECT_DOUBLE_EQ(state().x[S], 0.);
  EXPECT_DOUBLE_EQ(feedback().reference[V], normal_->jumpDecision().v_ref);
  EXPECT_NE(feedback().reference[V], 1.5);
}

TEST_F(BipedalObservationTest, PreloadTracksTheMovingReferenceWithOneScheduledLqr)
{
  jumpParams().theta_eq_launch_max = .16;
  jumpParams().launch_theta_bias = -.05;
  // The fixture's wheel rows have unit gain on V. Include both angle and rate to expose a stale reference.
  config().coeffs(0, 4 * THETA_L) = config().coeffs(0, 1 + 4 * THETA_R) = 2.;
  config().coeffs(0, 4 * DTHETA_L) = config().coeffs(0, 1 + 4 * DTHETA_R) = .1;
  config().coeffs(0, 2 + 4 * THETA_L) = config().coeffs(0, 3 + 4 * THETA_R) = 3.;
  jumpLengths(.12, .12);
  observe(10.);
  execute();
  velocityCommand(.25);
  jump();
  observe(10.001);
  execute();
  const auto& decision = normal_->jumpDecision();
  ASSERT_EQ(decision.phase, JumpPhase::PRELOAD);
  const auto& ref = feedback().reference;
  EXPECT_LT(ref[THETA_L], 0.);
  EXPECT_LT(ref[DTHETA_L], 0.);
  EXPECT_DOUBLE_EQ(ref[THETA_L], ref[THETA_R]);
  EXPECT_DOUBLE_EQ(ref[DTHETA_L], ref[DTHETA_R]);
  EXPECT_DOUBLE_EQ(ref[DTHETA_L], decision.theta_rate_ref);
  EXPECT_DOUBLE_EQ(ref[V], decision.v_ref);
  EXPECT_DOUBLE_EQ(ref[BODY_PITCH], 0.);
  EXPECT_DOUBLE_EQ(ref[BODY_RATE], 0.);
  EXPECT_GT(decision.wheel_feedforward, 0.);
  const double wheel = ref[V] + 2. * ref[THETA_L] + .1 * ref[DTHETA_L] + decision.wheel_feedforward;
  for (int side = 0; side < 2; ++side)
  {
    EXPECT_NEAR(feedback().output[side], wheel, 1.e-10);
    EXPECT_NEAR(feedback().output[side + 2], 3. * ref[THETA_L], 1.e-10);
  }
}

TEST_F(BipedalObservationTest, AlignedRequestReachesDriveInOneNormalCycle)
{
  jumpParams().launch_theta_bias = 0.;
  jumpLengths(.125, .125);
  observe(10.);
  execute();
  jump();
  observe(10.001);
  execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::DRIVE);
  EXPECT_DOUBLE_EQ(normal_->jumpDecision().length_ref.mean(), jumpParams().thrust_length);
  EXPECT_DOUBLE_EQ(feedback().reference[DTHETA_L], 0.);
  EXPECT_DOUBLE_EQ(feedback().reference[DTHETA_R], 0.);
  EXPECT_TRUE(feedback().active);
}

TEST_F(BipedalObservationTest, PreloadTrackingUsesEachCurrentLegErrorWithinThePidForceLimit)
{
  jumpParams().preload_max_time = .1;
  jumpParams().preload_speed = .20;
  jumpParams().preload_tracking_kp = 20000.;
  leg_l_.setGains(0., 0., 0., 10., -10.);
  leg_r_.setGains(0., 0., 0., 10., -10.);
  jumpLengths(.16, .16);
  observe(10.);
  execute();
  jump();
  for (int i = 1; i <= 50; ++i)
  {
    if (i == 50)
      jumpLengths(.13, .16);
    observe(10. + i * .001);
    execute();
  }
  const auto& decision = normal_->jumpDecision();
  ASSERT_EQ(decision.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(decision.preload_kp, 10000., 1e-8);
  const double gravity = controller_.getModelParams()->f_gravity;
  const double support = gravity * (1. - 3. / config().model.g);
  // The left leg is ahead of its reference and reaches the PID force limit. The right leg lags.
  EXPECT_NEAR(feedback().axial_force[LEFT] + controller_.f_spring_force(.13), support + 150., 1e-8);
  EXPECT_NEAR(feedback().axial_force[RIGHT] + controller_.f_spring_force(.16), support - 68.75, 1e-8);
}

TEST_F(BipedalObservationTest, PreloadUsesConfiguredTargetAndExistingNormalLegPids)
{
  ros::NodeHandle nh("~preload_configuration");
  setFullJumpParams(nh);
  nh.setParam("jump/preload_length", .16);
  nh.setParam("jump/preload_max_time", .10);
  nh.setParam("jump/preload_speed", .15);
  nh.setParam("jump/tuck_length", .12);
  nh.setParam("jump/drive_force_ramp", .02);
  nh.setParam("jump/release_time", .03);
  nh.setParam("jump/min_air_time", .07);
  nh.setParam("jump/air_tuck_time", .14);
  nh.setParam("jump/air_theta_time", .16);
  nh.setParam("jump/air_theta_vel_gain", .04);
  nh.setParam("jump/air_wheel_kp", .15);
  nh.setParam("jump/landing_hold", .04);
  ASSERT_TRUE(configureJump(nh));
  EXPECT_DOUBLE_EQ(jumpParams().preload_length, .16);
  EXPECT_DOUBLE_EQ(jumpParams().preload_speed, .15);
  EXPECT_DOUBLE_EQ(jumpParams().tuck_length, .12);
  EXPECT_DOUBLE_EQ(jumpParams().drive_force_ramp, .02);
  EXPECT_DOUBLE_EQ(jumpParams().release_time, .03);
  EXPECT_DOUBLE_EQ(jumpParams().min_air_time, .07);
  EXPECT_DOUBLE_EQ(jumpParams().air_tuck_time, .14);
  EXPECT_DOUBLE_EQ(jumpParams().air_theta_time, .16);
  EXPECT_DOUBLE_EQ(jumpParams().air_theta_vel_gain, .04);
  EXPECT_DOUBLE_EQ(jumpParams().air_wheel_kp, .15);
  EXPECT_DOUBLE_EQ(jumpParams().landing_hold, .04);

  ros::NodeHandle left(nh, "pid_left_leg"), right(nh, "pid_right_leg");
  left.setParam("p", 300.);
  left.setParam("i", 40.);
  left.setParam("d", 5.);
  right.setParam("p", 600.);
  right.setParam("i", 90.);
  right.setParam("d", 12.);
  for (auto* leg_nh : { &left, &right })
  {
    leg_nh->setParam("i_clamp_max", 10.);
    leg_nh->setParam("i_clamp_min", -10.);
    leg_nh->setParam("antiwindup", true);
  }
  ASSERT_TRUE(leg_l_.init(left));
  ASSERT_TRUE(leg_r_.init(right));
  jumpLengths(.17, .18);
  observe(10.);
  execute();

  // PRELOAD must retain each Normal PID's integral and use that side's configured P/I/D.
  leg_l_.reset(0., .02);
  leg_r_.reset(0., .03);
  state().dlength << .02, -.03;
  jump();
  observe(10.001);
  execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
  const double gravity = controller_.getModelParams()->f_gravity;
  // Left travel is limited by the 0.16 m target. Right travel is limited by the configured mean speed.
  const double shape = .5 * .01 * .01 * (3. - .01 * .01);
  const double rate = .01 * (3. - 2. * .01 * .01) / .10;
  const double accel = 3. * (1. - 2. * .01 * .01) / (.10 * .10);
  const double mass = (gravity + .5 * (40. * .02 + 90. * .03)) / config().model.g;
  const double left_pid = -.01 * shape * 300. + 40. * (.02 - .01 * shape * .001) + 5. * (-.01 * rate - .02);
  const double right_pid = -.015 * shape * 600. + 90. * (.03 - .015 * shape * .001) + 12. * (-.015 * rate + .03);
  EXPECT_NEAR(feedback().axial_force[0] + controller_.f_spring_force(.17), gravity + left_pid - mass * .01 * accel,
              1e-8);
  EXPECT_NEAR(feedback().axial_force[1] + controller_.f_spring_force(.18), gravity + right_pid - mass * .015 * accel,
              1e-8);

  // A changed posture must update Decision before the same-cycle PID evaluation.
  state().pitch = .25;
  observe(10.002);
  execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
  EXPECT_GT(normal_->jumpDecision().length_ref.minCoeff(), .165);
  for (int side = 0; side < 2; ++side)
  {
    double p_error, i_error, d_error;
    (side == LEFT ? leg_l_ : leg_r_).getCurrentPIDErrors(&p_error, &i_error, &d_error);
    EXPECT_NEAR(p_error, normal_->jumpDecision().length_ref[side] - state().length[side], 1e-12);
  }

  // A rising clearance floor removes the downward feedforward. Zeroing the same PID gains leaves gravity.
  state().pitch = .35;
  leg_l_.setGains(0., 0., 0., 10., -10.);
  leg_r_.setGains(0., 0., 0., 10., -10.);
  observe(10.003);
  execute();
  EXPECT_NEAR(feedback().axial_force[0] + controller_.f_spring_force(.17), gravity, 1e-8);
  EXPECT_NEAR(feedback().axial_force[1] + controller_.f_spring_force(.18), gravity, 1e-8);
}

TEST_F(BipedalObservationTest, SetupJumpParamsFailsFastOnMissingOrUnknownKey)
{
  ros::NodeHandle missing_block("~jump_missing_block");
  EXPECT_FALSE(configureJump(missing_block));

  ros::NodeHandle missing_key("~jump_missing_key");
  setFullJumpParams(missing_key);
  missing_key.deleteParam("jump/air_extend_start");
  const double previous_extend_start = jumpParams().air_extend_start;
  EXPECT_FALSE(configureJump(missing_key));
  EXPECT_DOUBLE_EQ(jumpParams().air_extend_start, previous_extend_start);

  ros::NodeHandle obsolete_enabled("~jump_obsolete_enabled");
  setFullJumpParams(obsolete_enabled);
  obsolete_enabled.setParam("jump/enabled", true);
  EXPECT_FALSE(configureJump(obsolete_enabled));

  ros::NodeHandle misspelled_key("~jump_misspelled_key");
  setFullJumpParams(misspelled_key);
  misspelled_key.setParam("jump/air_extend_strt", 0.27);
  EXPECT_FALSE(configureJump(misspelled_key));

  ros::NodeHandle obsolete_wait("~jump_obsolete_wait");
  setFullJumpParams(obsolete_wait);
  obsolete_wait.setParam("jump/preload_tilt_wait_max", 1.2);
  EXPECT_FALSE(configureJump(obsolete_wait));
  obsolete_wait.deleteParam("jump/preload_tilt_wait_max");
  obsolete_wait.setParam("jump/preload_max_time", .101);
  EXPECT_FALSE(configureJump(obsolete_wait));
  EXPECT_DOUBLE_EQ(jumpParams().preload_max_time, .04);

  ros::NodeHandle invalid_drive("~jump_invalid_drive");
  setFullJumpParams(invalid_drive);
  invalid_drive.deleteParam("jump/drive_momentum_gain");
  EXPECT_FALSE(configureJump(invalid_drive));
  invalid_drive.setParam("jump/drive_momentum_gain", -1.);
  EXPECT_FALSE(configureJump(invalid_drive));
  invalid_drive.setParam("jump/drive_momentum_gain", 10.);
  invalid_drive.setParam("jump/preload_speed", 0.);
  EXPECT_FALSE(configureJump(invalid_drive));
  EXPECT_DOUBLE_EQ(jumpParams().drive_momentum_gain, 12.);

  ros::NodeHandle complete_ok("~jump_complete_ok");
  setFullJumpParams(complete_ok);
  complete_ok.deleteParam("jump/landing_pitch_kp");
  EXPECT_FALSE(configureJump(complete_ok));
  complete_ok.setParam("jump/landing_pitch_kp", 32.);
  complete_ok.deleteParam("jump/preload_tracking_kp");
  EXPECT_FALSE(configureJump(complete_ok));
  complete_ok.setParam("jump/preload_tracking_kp", -1.);
  EXPECT_FALSE(configureJump(complete_ok));
  complete_ok.setParam("jump/preload_tracking_kp", 2500.);
  complete_ok.deleteParam("jump/launch_sweep_gain");
  EXPECT_FALSE(configureJump(complete_ok));
  complete_ok.setParam("jump/launch_sweep_gain", -0.05);
  EXPECT_FALSE(configureJump(complete_ok));
  complete_ok.setParam("jump/launch_sweep_gain", 0.25);
  complete_ok.setParam("jump/air_extend_start", 0.27);
  EXPECT_TRUE(configureJump(complete_ok));
  EXPECT_DOUBLE_EQ(jumpParams().preload_tracking_kp, 2500.);
  EXPECT_DOUBLE_EQ(jumpParams().landing_pitch_kp, 32.);
  EXPECT_DOUBLE_EQ(jumpParams().launch_sweep_gain, 0.25);
  EXPECT_DOUBLE_EQ(jumpParams().air_extend_start, 0.27);
}

TEST_F(BipedalObservationTest, PreloadPostureRoutingUsesCurrentReferenceOnEntry)
{
  legCommand(.30);
  jumpLengths(.30, .30);
  state().pitch = .45;
  observe(10.);
  execute();
  ASSERT_EQ(controller_.getBalanceMode(), NORMAL);

  // The current PRELOAD target is at most 0.20 m, so short-leg protection applies immediately.
  jump();
  observe(10.001);
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), PROTECT);
  EXPECT_FALSE(normal_->jumpDecision().active());
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 0.);
}

TEST_F(BipedalObservationTest, RecoveryInterruptsJumpAndHeldLevelDoesNotReplayOnReentry)
{
  jumpLengths(.12, .12); observe(10.); execute();
  jump(); observe(10.001); execute(); ASSERT_TRUE(normal_->jumpDecision().active());
  overturn(); observe(10.002); execute();
  EXPECT_EQ(controller_.getBalanceMode(), RECOVER);
  EXPECT_TRUE(jumpCmd()); // Raw input level is not rewritten by the FSM.
  EXPECT_FALSE(controller_.getStateChange());
  for (double command : commands_) EXPECT_DOUBLE_EQ(command, 0.);
  controller_.clearRecoveryFlag(); controller_.setMode(NORMAL);
  observe(10.003); execute();
  EXPECT_FALSE(normal_->jumpDecision().active());
  EXPECT_TRUE(feedback().active);
}

TEST_F(BipedalObservationTest, AirborneZerosWheelsIgnoresSpinningWheelsAndExitsOnBadLength)
{
  jumpLengths(.12, .12); observe(10.); execute();
  jump();
  for (int k = 1; k <= 45; ++k) { observe(10. + k * .001); execute(); }
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::DRIVE);

  // Trigger DRIVE -> AIRBORNE (unconfirmed unload) while spinning wheels fast.
  jumpLengths(.26, .26);
  observe(10.046); execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);
  EXPECT_FALSE(normal_->jumpDecision().was_air);

  velocities_[4] = velocities_[5] = 100.;
  for (int k = 47; k <= 72; ++k)
  {
    observe(10. + k * .001);
    for (auto& leg : state().contact.legs)
    { leg.state = ContactState::AIRBORNE; leg.airborne_candidate = true; leg.contact_candidate = false; }
    execute();
  }
  EXPECT_LT(std::abs(state().x[V]), .1);
  EXPECT_DOUBLE_EQ(state().x[S], 0.);
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);
  EXPECT_TRUE(normal_->jumpDecision().was_air);
  // Airborne wheel matching gently brakes spinning wheels back toward liftoff speed (~0) within +/-1.0 Nm.
  EXPECT_NEAR(commands_[4], -1.0, 1e-9);
  EXPECT_NEAR(commands_[5], -1.0, 1e-9);

  // Unconfirmed candidate cannot prematurely trigger LANDING.
  observe(10.073);
  for (auto& leg : state().contact.legs)
  { leg.state = ContactState::AIRBORNE; leg.airborne_candidate = false; leg.contact_candidate = true; }
  execute();
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);
  EXPECT_TRUE(controller_.getCompleteStand());
}

TEST_F(BipedalObservationTest, DriveRespectsJointBudgetAndPhysicalSpeedDeratingCap)
{
  jumpLengths(.12, .12); observe(10.); execute(); jump();
  for (int k = 1; k <= 45; ++k) { observe(10. + k * .001); execute(); }
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::DRIVE);
  for (int joint = 0; joint < 4; ++joint)
    EXPECT_LE(std::abs(commands_[joint]), JumpParams::kMotorTorqueMax + 1e-9);

  // At high leg speed (kMotorDerateSpeedEnd), physical cap drops to kMotorTorqueHighSpeed even under extreme K10 swing demand.
  config().coeffs(2, 4 * BODY_PITCH) = -2000.;
  config().coeffs(3, 4 * BODY_PITCH) = -2000.;
  state().pitch = .1;
  velocities_[0] = velocities_[1] = velocities_[2] = velocities_[3] = JumpParams::kMotorDerateSpeedEnd;
  observe(10.046); execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::DRIVE);
  for (int joint = 0; joint < 4; ++joint)
    EXPECT_LE(std::abs(commands_[joint]), JumpParams::kMotorTorqueHighSpeed + 1e-9);
}

TEST_F(BipedalObservationTest, AirborneWorldSwingCompensatesBodyPitchWithoutRollKick)
{
  jumpLengths(.12, .12); observe(10.); execute(); jump();
  for (int k = 1; k <= 45; ++k) { observe(10. + k * .001); execute(); }
  jumpLengths(.26, .26);
  observe(10.046); execute();
  for (int k = 47; k <= 72; ++k)
  {
    observe(10. + k * .001);
    for (auto& leg : state().contact.legs)
    { leg.state = ContactState::AIRBORNE; leg.airborne_candidate = true; leg.contact_candidate = false; }
    execute();
  }
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);
  ASSERT_TRUE(normal_->jumpDecision().was_air);
  EXPECT_DOUBLE_EQ(commands_[4], 0.);
  EXPECT_DOUBLE_EQ(commands_[5], 0.);

  // Apply nonzero roll in flight: AIRBORNE must apply zero roll correction (symmetric F on both legs).
  state().roll = 0.08;
  observe(10.073);
  for (auto& leg : state().contact.legs)
  { leg.state = ContactState::AIRBORNE; leg.airborne_candidate = true; leg.contact_candidate = false; }
  execute();
  EXPECT_NEAR(feedback().axial_force[0], feedback().axial_force[1], 1e-9);
}

TEST_F(BipedalObservationTest, PreloadCancelsOnLostSupportAtDeadline)
{
  jumpParams().preload_max_time = 0.05;
  jumpLengths(.18, .18);  // The axial stroke alone uses the full 50 ms budget.
  observe(10.); execute(); jump();
  for (int k = 1; k <= 50; ++k) { observe(10. + k * .001); execute(); }
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
  observe(10.051);
  state().contact.legs[LEFT].state = ContactState::AIRBORNE;
  execute();
  observe(10.052); execute();
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::LANDING);
  EXPECT_FALSE(normal_->jumpDecision().was_air);
}

TEST_F(BipedalObservationTest, ConfirmedFlightReportsTheControlledWorldTargetDuringExtension)
{
  jumpParams().air_theta = -.035;
  jumpParams().air_theta_vel_gain = 0.;
  jumpParams().air_theta_time = .05;
  jumpLengths(.12, .12);
  observe(10.);
  execute();
  jump();
  for (int k = 1; k <= 45; ++k)
  {
    observe(10. + .001 * k);
    execute();
  }
  jumpLengths(.26, .26);
  observe(10.046);
  execute();
  for (int k = 47; k <= 290; ++k)
  {
    const double pitch = k < 230 ? .08 : .22;
    observeJumpPitch(10. + .001 * k, pitch);
    seedContact(observation_time_);
    for (auto& leg : state().contact.legs)
    {
      leg.state = ContactState::AIRBORNE;
      leg.airborne_candidate = true;
      leg.contact_candidate = false;
    }
    execute();
    if (k == 220 || k == 290)
    {
      ASSERT_TRUE(normal_->jumpDecision().was_air);
      ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);
      EXPECT_NEAR(state().x[THETA_L], pitch, 1.e-12);
      EXPECT_NEAR(state().x[THETA_R], pitch, 1.e-12);
      EXPECT_NEAR(feedback().reference[THETA_L], -.035, 1.e-12);
      EXPECT_NEAR(feedback().reference[THETA_R], -.035, 1.e-12);
      const double torque = jumpParams().air_theta_kp * (-.035 - pitch);
      EXPECT_NEAR(feedback().output[2], torque, 1.e-9);
      EXPECT_NEAR(feedback().output[3], torque, 1.e-9);
    }
  }
}

TEST_F(BipedalObservationTest, TapJumpRequestCompletesTakeoffWithoutCanceling)
{
  jumpLengths(.12, .12); observe(10.); execute();
  jump(); observe(10.001); execute();
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
  jump(false); // User releases B key immediately.
  for (int k = 2; k <= 45; ++k) { observe(10. + k * .001); execute(); }
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::DRIVE);
}

TEST_F(BipedalObservationTest, StabilizeToIdleResetsRollAndSeedsIntegralBumplessly)
{
  jumpLengths(.12, .12); observe(10.); execute(); jump();
  for (int k = 1; k <= 45; ++k) { observe(10. + k * .001); execute(); }
  jumpLengths(.26, .26);
  observe(10.046); execute();
  for (int k = 47; k <= 132; ++k)
  {
    observe(10. + k * .001);
    for (auto& leg : state().contact.legs)
    { leg.state = ContactState::AIRBORNE; leg.airborne_candidate = true; leg.contact_candidate = false; }
    execute();
  }
  ASSERT_EQ(normal_->jumpDecision().phase, JumpPhase::AIRBORNE);

  // Confirmed landing, then settle in LANDING for 600 ms until IDLE.
  jumpLengths(.15, .15);
  state().roll = 0.0;
  for (int k = 133; k <= 760; ++k)
  {
    observe(10. + k * .001);
    execute();
    if (!normal_->jumpDecision().active())
      break;
  }
  ASSERT_FALSE(normal_->jumpDecision().active());
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::IDLE);
  EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
  double p_err = 0., i_err = 0., d_err = 0.;
  leg_l_.getCurrentPIDErrors(&p_err, &i_err, &d_err);
  EXPECT_GT(i_err, 0.);
}

TEST_F(BipedalObservationTest, SuppliedZeroAndNegativeStepAreNotRejected)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  observe(10.001, 0.);
  integrate();
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  observe(10.002, -.001);
  integrate();
  EXPECT_NEAR(state().x[S], 0., 1e-12);
}

TEST_F(BipedalObservationTest, GenuinePostureAndOverturnStillRouteToActions)
{
  state().pitch = 1.3;
  observe(10.); // Euler observation has no 1.2 rad admission threshold.
  EXPECT_DOUBLE_EQ(state().x[BODY_PITCH], 1.3);
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), SIT_DOWN); // Original Normal posture action.
  overturn();
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), RECOVER);
}

TEST_F(BipedalObservationTest, EquivalentLegEvaluationExtrapolatesWithoutDomainRejection)
{
  config().domain << .1, .2, .1, .2;
  config().model.geometry_domain << .1, .2;
  config().coeffs(1, 4 * V) = 2.;
  Gain10 gain;
  Input4 uff;
  State10 equilibrium;
  const Eigen::Vector2d inside(.15, .17), outside(.21, .24);
  evaluate(config(), inside, gain, uff, &equilibrium);
  EXPECT_NEAR((equilibrium - staticEquilibrium(config().model, inside, uff)).norm(), 0., 1e-12);
  EXPECT_NO_THROW(evaluate(config(), outside, gain, uff, &equilibrium));
  EXPECT_NEAR(gain(0, V), 3.4, 1e-12); // 1 + 2*x, with normalized x = 1.2 (unclamped).
  EXPECT_TRUE(equilibrium.allFinite());
  EXPECT_NEAR((equilibrium - staticEquilibrium(config().model, outside, uff)).norm(), 0., 1e-12);
  legCommand(.45); // Both the commanded length and measured VMC length exceed this domain.
  observe(10.);
  EXPECT_GT(state().length.minCoeff(), .2);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
}

TEST_F(BipedalObservationTest, RuntimeEquilibriumDoesNotClampInvalidTriangle)
{
  Gain10 gain;
  Input4 uff;
  State10 equilibrium;
  // The fixture's lb + lw = .3 m is shorter than the supplied .4 m chord.
  EXPECT_NO_THROW(evaluate(config(), Eigen::Vector2d(.4, .4), gain, uff, &equilibrium));
  EXPECT_TRUE(std::isnan(equilibrium[THETA_L]));
  EXPECT_TRUE(std::isnan(equilibrium[THETA_R]));
  // Non-RT model construction still rejects a trim that cannot be represented as real angles.
  EXPECT_THROW(staticEquilibrium(config().model, Eigen::Vector2d(.4, .4), uff), std::invalid_argument);
}

TEST_F(BipedalObservationTest, GainChangesAreConsumedByTheNextCycleWithoutRestart)
{
  restart();
  const auto changed_coeffs = (2. * config().coeffs).eval();
  const State10 changed_q = State10::Constant(3.);
  const Input4 changed_r = Input4::Constant(2.);
  stageGain(changed_coeffs, changed_q, changed_r);
  cycle(); // The cached installation needs no TF lookup to consume the next gain.
  EXPECT_TRUE(config().coeffs.isApprox(changed_coeffs));
  EXPECT_TRUE(config().q.isApprox(changed_q));
  EXPECT_TRUE(config().r.isApprox(changed_r));
  const auto next_coeffs = (3. * changed_coeffs).eval();
  stageGain(next_coeffs, changed_q, changed_r);
  cycle();
  EXPECT_TRUE(config().coeffs.isApprox(next_coeffs));
}

TEST(BipedalDesignTest, CareAcceptsZeroStateWeightWithAnObservablePositiveSemidefiniteQ)
{
  LinearModel model;
  for (int i = 0; i < 10; ++i)
    model.A(i, i) = -1. - .1 * i;
  model.A(0, 9) = .25; // The unweighted state remains observable through a weighted state.
  model.B.topRows<4>().setIdentity();
  State10 q = State10::Ones();
  q[9] = 0.;
  const Input4 r = Input4::Ones();
  DesignReport report;
  Gain10 gain;
  ASSERT_NO_THROW(gain = solveCare(model, q, r, report));
  EXPECT_TRUE(gain.allFinite());
  EXPECT_GT(gain.norm(), 0.);
  EXPECT_LT(report.max_real, 0.);
  q[9] = -1.;
  EXPECT_THROW(solveCare(model, q, r, report), std::invalid_argument);
  q[9] = 0.;
  Input4 invalid_r = r;
  invalid_r[0] = 0.;
  EXPECT_THROW(solveCare(model, q, invalid_r, report), std::invalid_argument);
}

TEST(BipedalDesignTest, StableUnweightedSystemHasZeroCostAndZeroGain)
{
  LinearModel model;
  for (int i = 0; i < 10; ++i)
    model.A(i, i) = -1. - .1 * i;
  model.B.topRows<4>().setIdentity();
  DesignReport report;
  Gain10 gain;
  // A is already stable and Q=0: the exact optimum is P=0, K=0.
  ASSERT_NO_THROW(gain = solveCare(model, State10::Zero(), Input4::Ones(), report));
  EXPECT_LT(gain.norm(), 1e-12);
  EXPECT_LT(report.care_residual, 1e-12);
  EXPECT_NEAR(report.max_real, -1., 1e-12);
}

TEST(BipedalDesignTest, StableUnweightedSlowModeDoesNotNeedAnExtraPoleMargin)
{
  LinearModel model;
  model.A = -Eigen::Matrix<double, 10, 10>::Identity();
  model.A(9, 9) = -1e-9;
  model.B.topRows<4>().setIdentity();
  State10 q = State10::Ones();
  q[9] = 0.;
  DesignReport report;
  Gain10 gain;
  ASSERT_NO_THROW(gain = solveCare(model, q, Input4::Ones(), report));
  Gain10 expected = Gain10::Zero();
  expected.leftCols<4>() = (std::sqrt(2.) - 1.) * Eigen::Matrix4d::Identity();
  EXPECT_LT((gain - expected).norm(), 1e-12);
  EXPECT_NEAR(report.max_real, -1e-9, 1e-15);
}

TEST(BipedalDesignTest, UncontrollableUnstableModeStillHasNoStabilizingSolution)
{
  LinearModel model;
  model.A = -Eigen::Matrix<double, 10, 10>::Identity();
  model.A(9, 9) = 1.;
  model.B.topRows<4>().setIdentity();
  DesignReport report;
  EXPECT_THROW(solveCare(model, State10::Ones(), Input4::Ones(), report), std::runtime_error);
}

TEST_F(BipedalObservationTest, NormalDoesNotRejectNonfiniteFeedbackOutput)
{
  config().coeffs(0, 4 * V) = std::numeric_limits<double>::quiet_NaN();
  observe(10.);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_TRUE(std::isnan(feedback().output[0]));
  EXPECT_TRUE(std::isnan(commands_[4]));
}

TEST_F(BipedalObservationTest, RollReentryHasProportionalForceWithoutFictitiousDerivative)
{
  state().roll = .06838551517;
  for (int entry = 0; entry < 3; ++entry)
  {
    reenter();
    observe(10. + .001 * entry);
    execute();
    ASSERT_TRUE(feedback().active);
    EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
    EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
  }
}

TEST_F(BipedalObservationTest, RealRollMotionKeepsDampingOnGroundAndJumpEntry)
{
  state().roll = .06838551517;
  state().angular_vel.x = .2;
  observe(10.);
  execute();
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755 - 7., 1e-9);
  EXPECT_NEAR(rollDerivative(), -.2, 1e-12);
  reenter();
  jump();
  observe(10.001);
  execute();
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755 - 7., 1e-9);
  EXPECT_NEAR(rollDerivative(), -.2, 1e-12);
}

TEST_F(BipedalObservationTest, ProtectToNormalResetsLegIntegralWithoutRollKick)
{
  state().roll = .06838551517;
  observe(10.);
  execute();
  control_toolbox::Pid wheel_l, wheel_r, theta_diff, yaw;
  Protect protect(&controller_, {&leg_l_, &leg_r_}, {&theta_l_, &theta_r_}, {&wheel_l, &wheel_r}, &theta_diff, &yaw);
  controller_.setMode(PROTECT);
  reenter();
  observe(10.001);
  applyCommands(protect.execute(ros::Time(10.001), ros::Duration(.001)));
  ASSERT_EQ(controller_.getBalanceMode(), NORMAL);
  ASSERT_FALSE(controller_.getStateChange());
  // Deliberately leave a prior mechanical-task integral; Normal must reset it.
  leg_l_.computeCommand(-.1, 0., ros::Duration(.2));
  observe(10.002);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
  EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
  double p, i, d;
  leg_l_.getCurrentPIDErrors(&p, &i, &d);
  EXPECT_NEAR(i, p * .001, 1e-12); // Only this Normal cycle's integral remains.
  EXPECT_DOUBLE_EQ(d, 0.); // Measured length derivative still in use.
  EXPECT_NEAR(feedback().axial_force[0] - feedback().axial_force[1], 2. * roll_.getCurrentCmd(), 1e-9);
  controller_.stopping(ros::Time(10.003));
  EXPECT_FALSE(feedback().active);
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 0.);
}

TEST_F(BipedalObservationTest, StartupDoesNotRequireNewCommandTimestamps)
{
  velocities_[4] = velocities_[5] = 2.;
  cycleWithPreStartCommand();
  EXPECT_DOUBLE_EQ(state().x[S], 0.);
  EXPECT_EQ(controller_.getBaseState(), rm_msgs::ChassisCmd::RAW);
  EXPECT_EQ(controller_.getBalanceMode(), STAND_UP);
}

TEST_F(BipedalObservationTest, StopStartPreservesObservationPositionAndHeading)
{
  state().roll = .06838551517;
  observe(10.);
  execute();
  feedback().reference[YAW] = .7;
  state().x[S] = 1.;
  state().x[YAW] = 2 * M_PI + .3;
  state().yaw = .3;
  controller_.stopping(ros::Time(10.001));
  restart();
  EXPECT_FALSE(feedback().reference_valid);
  EXPECT_DOUBLE_EQ(state().x[S], 1.);
  EXPECT_DOUBLE_EQ(state().x[YAW], 2 * M_PI + .3);
  EXPECT_EQ(controller_.getBalanceMode(), SIT_DOWN);
  EXPECT_FALSE(controller_.getCompleteStand());
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 0.);
  // Exercise the later Normal entry separately; this is not a stand-up simulation.
  controller_.setMode(NORMAL);
  observe(20.001);
  execute();
  EXPECT_TRUE(feedback().reference_valid);
  EXPECT_DOUBLE_EQ(state().x[S], 0.);
  EXPECT_DOUBLE_EQ(feedback().reference[S], 0.);
  EXPECT_DOUBLE_EQ(feedback().reference[YAW], state().x[YAW]);
  EXPECT_NEAR(state().x[YAW], 2 * M_PI + .3, 1e-12);
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
  EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
}

TEST_F(BipedalObservationTest, ContactObservationUsesFeedbackWithoutChangingCommandsOrMode)
{
  ASSERT_TRUE(configureContactObservation());
  for (int side = 0; side < 2; ++side)
  {
    auto& vmc = *controller_.getLegState(static_cast<Side>(side)).vmc;
    double tau[2];
    vmc.leg_conv(100. - controller_.f_spring_force(vmc.getPos().L0), 0., tau);
    efforts_[2 * side] = tau[0];
    efforts_[2 * side + 1] = tau[1];
  }
  for (int i = 0; i < 6; ++i)
    commands_[i] = i + 1.;
  jump();
  for (int k = 0; k < 40; ++k)
    contactObservation(1. + k * .001);
  for (const auto& side : state().contact.legs)
  {
    EXPECT_TRUE(side.valid);
    EXPECT_EQ(side.state, ContactState::CONTACT);
    EXPECT_NEAR(side.force, 109.81, 1e-9);
  }
  EXPECT_NEAR(state().contact.sample_time, 1.038, 1e-12);
  EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
  EXPECT_TRUE(controller_.getCompleteStand());
  EXPECT_TRUE(jumpCmd());
  for (int i = 0; i < 6; ++i)
    EXPECT_DOUBLE_EQ(commands_[i], i + 1.);
}

TEST_F(BipedalObservationTest, ContactObservationStopStartDiscardsHistory)
{
  ASSERT_TRUE(configureContactObservation());
  for (int k = 0; k < 40; ++k)
    contactObservation(1. + k * .001);
  ASSERT_TRUE(state().contact.legs[0].valid);
  controller_.stopping(ros::Time(2.));
  EXPECT_FALSE(state().contact.legs[0].valid);
  EXPECT_EQ(state().contact.legs[0].state, ContactState::UNKNOWN);
  restart();
  contactObservation(20.001);
  contactObservation(20.002);
  EXPECT_FALSE(state().contact.legs[0].valid);
  EXPECT_TRUE(std::isnan(state().contact.sample_time));
}

TEST_F(BipedalObservationTest, EulerRollRateMatchesRotatedBodyGyro)
{
  state().roll = .25;
  state().pitch = .3;
  state().yaw = -.6;
  const Eigen::Vector3d omega(.2, .3, -.4);
  state().angular_vel.x = omega.x();
  state().angular_vel.y = omega.y();
  state().angular_vel.z = omega.z();
  observe(10.);
  const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(state().yaw, Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(state().pitch, Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(state().roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const double dt = 1e-7;
  const Eigen::Matrix3d next = rotation * Eigen::AngleAxisd(omega.norm() * dt, omega.normalized()).toRotationMatrix();
  const double numerical = (std::atan2(next(2, 1), next(2, 2)) - state().roll) / dt;
  EXPECT_NEAR(state().roll_rate, numerical, 1e-7);
  EXPECT_GT(std::abs(state().roll_rate - omega.x()), .05);
}

TEST_F(BipedalObservationTest, AirborneGateSuppressesWheelVelocityBeforeContactDrops)
{
  // Initialize KF on the ground at v = 0.
  velocities_[4] = velocities_[5] = 0.;
  for (int k = 0; k < 5; ++k)
  {
    observe(10. + k * .001);
    ground();
  }
  ASSERT_TRUE(state().velocity_valid);
  ASSERT_NEAR(state().x[V], 0., 1e-6);

  // Inject a -2.0 m/s kinematic velocity spike while contact still reports CONTACT.
  // Gating allow_wheel_velocity = false (used during AIRBORNE) prevents corrupting state().x[V].
  velocities_[4] = velocities_[5] = -25.;  // -2.0 m/s at Rw = 0.08
  for (int k = 5; k < 25; ++k)
  {
    observe(10. + k * .001);
    ground(false);
  }
  EXPECT_TRUE(state().velocity_valid);
  EXPECT_LT(std::abs(state().x[V]), .05);
}

TEST_F(BipedalObservationTest, JumpStartupAndReentryConsumeExistingHighLevel)
{
  jumpLengths(.12, .12);
  jump(true);
  for (int k = 0; k < 6; ++k)
  {
    observe(10. + k * .001);
    execute();
    EXPECT_FALSE(normal_->jumpDecision().active());
  }

  jump(false);
  observe(10.006);
  execute();
  jump(true);
  observe(10.007);
  execute();
  ASSERT_TRUE(normal_->jumpDecision().active());
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);

  reenter();
  observe(10.008);
  execute();
  EXPECT_FALSE(normal_->jumpDecision().active());
  observe(10.009);
  execute();
  EXPECT_FALSE(normal_->jumpDecision().active());
}

TEST_F(BipedalObservationTest, JumpRejectionConsumesEdgeUntilNextRisingEdge)
{
  jumpLengths(.12, .12);
  observe(10.);
  execute();

  // Hold pitch at 0.25 rad so Normal::execute does not auto-restore complete_stand_ while staying in NORMAL.
  controller_.setCompleteStand(false);
  state().pitch = .25;
  jump(true);
  observe(10.001);
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
  EXPECT_FALSE(normal_->jumpDecision().active());

  state().pitch = 0.;
  for (int k = 2; k <= 21; ++k)
  {
    observe(10. + k * .001);
    execute();
    EXPECT_FALSE(normal_->jumpDecision().active());
  }
  EXPECT_TRUE(controller_.getCompleteStand());

  jump(false);
  observe(10.022);
  execute();
  jump(true);
  observe(10.023);
  execute();
  EXPECT_TRUE(normal_->jumpDecision().active());
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
}

TEST_F(BipedalObservationTest, JumpCooldownRejectsEarlyReentryAndAllowsFreshEdgeAfterCooldown)
{
  jumpLengths(.15, .15);
  double t = 10.;
  observe(t);
  execute();

  t += .001;
  jump(true);
  observe(t);
  execute();
  ASSERT_TRUE(normal_->jumpDecision().active());
  jump(false);
  // At the handover deadline the legs have no thrust stroke left. End this request through LAND_ABORT.
  jumpLengths(.26, .26);

  for (int k = 0; k < 400; ++k)
  {
    t += .001;
    observe(t);
    execute();
    if (!normal_->jumpDecision().active())
      break;
  }
  ASSERT_FALSE(normal_->jumpDecision().active());
  ASSERT_TRUE(normal_->jumpDecision().returned_idle);
  const double idle_time = t;
  jumpLengths(.15, .15);

  // Fresh rising edge during cooldown must be rejected and consumed.
  t = idle_time + 0.5 * jumpParams().cooldown;
  jump(true);
  observe(t);
  execute();
  EXPECT_FALSE(normal_->jumpDecision().active());

  // Advancing past cooldown with jump still held high must not replay.
  t = idle_time + jumpParams().cooldown + 0.1;
  observe(t);
  execute();
  EXPECT_FALSE(normal_->jumpDecision().active());

  // Fresh rising edge after cooldown launches cleanly.
  t += .001;
  jump(false);
  observe(t);
  execute();
  t += .001;
  jump(true);
  observe(t);
  execute();
  EXPECT_TRUE(normal_->jumpDecision().active());
  EXPECT_EQ(normal_->jumpDecision().phase, JumpPhase::PRELOAD);
}
} // namespace rm_chassis_controllers

int main(int argc, char **argv)
{
  ros::init(argc, argv, "bipedal_observation_test");
  ros::NodeHandle keep_alive;
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
