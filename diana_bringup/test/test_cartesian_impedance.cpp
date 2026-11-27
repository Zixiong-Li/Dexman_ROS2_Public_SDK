#include "pinocchio/fwd.hpp"

#include <array>
#include <string>

#include <gtest/gtest.h>

#include "diana_bringup/cartesian_impedance_controller.hpp"

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/model.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/spatial/explog.hpp"

namespace
{

constexpr char kUrdf[] =
  R"xml(
<robot name="cartesian_impedance_test">
  <link name="base_link"/>
  <link name="link1"><inertial><origin xyz="0 0 0.05"/><mass value="0.4"/>
    <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <link name="link2"><inertial><origin xyz="0.12 0 0"/><mass value="1.5"/>
    <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="link3"><inertial><origin xyz="0.08 0 0"/><mass value="0.8"/>
    <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <link name="link4"><inertial><origin xyz="0.06 0 0"/><mass value="0.6"/>
    <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <link name="link5"><inertial><origin xyz="0.04 0 0"/><mass value="0.4"/>
    <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/></inertial></link>
  <link name="link6"><inertial><origin xyz="0.03 0 0"/><mass value="0.3"/>
    <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/></inertial></link>
  <link name="link7"><inertial><origin xyz="0 0 0.02"/><mass value="0.2"/>
    <inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.004"/></inertial></link>
  <link name="tool0"/>
  <joint name="joint1" type="revolute">
    <origin xyz="0 0 0.10" rpy="0 0 0"/><parent link="base_link"/><child link="link1"/>
    <axis xyz="0 0 1"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint2" type="revolute">
    <origin xyz="0 0 0.20" rpy="0 0 0"/><parent link="link1"/><child link="link2"/>
    <axis xyz="0 1 0"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint3" type="revolute">
    <origin xyz="0.20 0 0" rpy="0 0 0"/><parent link="link2"/><child link="link3"/>
    <axis xyz="0 1 0"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint4" type="revolute">
    <origin xyz="0.18 0 0" rpy="0 0 0"/><parent link="link3"/><child link="link4"/>
    <axis xyz="0 1 0"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint5" type="revolute">
    <origin xyz="0.12 0 0" rpy="0 0 0"/><parent link="link4"/><child link="link5"/>
    <axis xyz="0 0 1"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint6" type="revolute">
    <origin xyz="0.10 0 0" rpy="0 0 0"/><parent link="link5"/><child link="link6"/>
    <axis xyz="0 1 0"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="joint7" type="revolute">
    <origin xyz="0.08 0 0" rpy="0 0 0"/><parent link="link6"/><child link="link7"/>
    <axis xyz="0 0 1"/><limit effort="30" velocity="3" lower="-3" upper="3"/>
  </joint>
  <joint name="tool0_fixed" type="fixed">
    <origin xyz="0 0 0.05" rpy="0 0 0"/><parent link="link7"/><child link="tool0"/>
  </joint>
</robot>
)xml";

constexpr std::array<double, 7> kJoints{{0.2, 0.5, -0.4, 0.7, -0.3, 0.6, 0.1}};

diana_bringup::CartesianImpedanceConfig testConfig()
{
  diana_bringup::CartesianImpedanceConfig config;
  config.urdf_xml = kUrdf;
  config.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"};
  config.stiffness = {80.0, 80.0, 80.0, 4.0, 4.0, 4.0};
  config.damping = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  config.nullspace_damping = {};
  config.nullspace_stiffness = {};
  config.max_force = {1000.0, 1000.0, 1000.0};
  config.max_moment = {100.0, 100.0, 100.0};
  config.max_linear_error = 0.05;
  config.max_angular_error = 0.5;
  return config;
}

struct ArmModel
{
  pinocchio::Model model;
  pinocchio::Data data;
  std::array<int, 7> q_index{};
  std::array<int, 7> v_index{};
  pinocchio::FrameIndex tool{0};

  explicit ArmModel(const std::string & urdf)
  : data(pinocchio::Model{})
  {
    pinocchio::urdf::buildModelFromXML(urdf, model);
    data = pinocchio::Data(model);
    tool = model.getFrameId("tool0");
    for (int i = 0; i < 7; ++i) {
      const auto id = model.getJointId("joint" + std::to_string(i + 1));
      q_index[static_cast<size_t>(i)] = static_cast<int>(model.idx_qs[id]);
      v_index[static_cast<size_t>(i)] = static_cast<int>(model.idx_vs[id]);
    }
  }

  Eigen::VectorXd configuration(const std::array<double, 7> & joints) const
  {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(model.nq);
    for (int i = 0; i < 7; ++i) {
      q[q_index[static_cast<size_t>(i)]] = joints[static_cast<size_t>(i)];
    }
    return q;
  }

  pinocchio::SE3 toolPose(const std::array<double, 7> & joints)
  {
    const Eigen::VectorXd q = configuration(joints);
    const Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    pinocchio::forwardKinematics(model, data, q, v);
    pinocchio::computeJointJacobians(model, data);
    pinocchio::updateFramePlacements(model, data);
    return data.oMf[tool];
  }

  Eigen::Matrix<double, 6, 7> toolJacobian(const std::array<double, 7> & joints)
  {
    toolPose(joints);
    pinocchio::Data::Matrix6x full(6, model.nv);
    full.setZero();
    pinocchio::getFrameJacobian(model, data, tool, pinocchio::LOCAL, full);
    Eigen::Matrix<double, 6, 7> jacobian;
    for (int i = 0; i < 7; ++i) {
      jacobian.col(i) = full.col(v_index[static_cast<size_t>(i)]);
    }
    return jacobian;
  }
};

diana_bringup::RobotSnapshot snapshotAt(const std::array<double, 7> & joints)
{
  diana_bringup::RobotSnapshot snap;
  snap.valid = true;
  snap.stamp_ns = 1;
  snap.position = joints;
  return snap;
}

std::array<double, 6> poseOf(const pinocchio::SE3 & pose)
{
  const Eigen::Vector3d rotation = pinocchio::log3(pose.rotation());
  return {
    pose.translation().x(), pose.translation().y(), pose.translation().z(),
    rotation.x(), rotation.y(), rotation.z()};
}

double torqueNorm(const diana_bringup::CartesianImpedanceOutput & out)
{
  double sum = 0.0;
  for (double value : out.torque) {
    sum += value * value;
  }
  return std::sqrt(sum);
}

}  // namespace

TEST(CartesianImpedance, ZeroErrorHasNoGravityTorque)
{
  ArmModel arm(kUrdf);
  const Eigen::VectorXd q = arm.configuration(kJoints);
  pinocchio::computeGeneralizedGravity(arm.model, arm.data, q);
  ASSERT_GT(arm.data.g.norm(), 1.0e-3);

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(testConfig(), error)) << error;
  controller.requestHold();
  diana_bringup::CartesianImpedanceOutput out;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;
  EXPECT_LT(torqueNorm(out), 1.0e-6);
  for (double component : out.error) {
    EXPECT_NEAR(component, 0.0, 1.0e-9);
  }
  for (double component : out.wrench) {
    EXPECT_NEAR(component, 0.0, 1.0e-9);
  }
}

TEST(CartesianImpedance, ToolXErrorProducesOnlyFxAndPullsBack)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const pinocchio::SE3 target = current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.01, 0.0, 0.0));
  const auto pose = poseOf(target);

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(testConfig(), error)) << error;
  ASSERT_TRUE(controller.setTargetPose(pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput out;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;

  EXPECT_NEAR(out.wrench[0], 80.0 * 0.01, 1.0e-8);
  for (int i = 1; i < 6; ++i) {
    EXPECT_NEAR(out.wrench[static_cast<size_t>(i)], 0.0, 1.0e-8) << i;
  }

  const Eigen::Matrix<double, 6, 7> jacobian = arm.toolJacobian(kJoints);
  Eigen::Matrix<double, 6, 1> wrench;
  Eigen::Matrix<double, 7, 1> torque;
  for (int i = 0; i < 6; ++i) {
    wrench[i] = out.wrench[static_cast<size_t>(i)];
  }
  for (int i = 0; i < 7; ++i) {
    torque[i] = out.torque[static_cast<size_t>(i)];
  }
  const Eigen::Matrix<double, 7, 1> expected = jacobian.transpose() * wrench;
  for (int i = 0; i < 7; ++i) {
    EXPECT_NEAR(torque[i], expected[i], 1.0e-6) << i;
  }
  const double tool_x_acceleration = (jacobian * torque)[0];
  EXPECT_GT(tool_x_acceleration, 0.0);
}

TEST(CartesianImpedance, DisabledYAxisProducesNoForce)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const pinocchio::SE3 target = current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.01, 0.0));

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  auto config = testConfig();
  config.stiffness = {80.0, 0.0, 80.0, 4.0, 4.0, 4.0};
  ASSERT_TRUE(controller.load(config, error)) << error;
  const auto pose = poseOf(target);
  ASSERT_TRUE(controller.setTargetPose(pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput out;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;
  EXPECT_NEAR(out.error[1], 0.01, 1.0e-8);
  EXPECT_NEAR(out.wrench[0], 0.0, 1.0e-8);
  EXPECT_NEAR(out.wrench[1], 0.0, 1.0e-8);
  EXPECT_NEAR(out.wrench[2], 0.0, 1.0e-8);
}

TEST(CartesianImpedance, ToolZRotationProducesOnlyMz)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const pinocchio::SE3 target = current * pinocchio::SE3(
    pinocchio::exp3(Eigen::Vector3d(0.0, 0.0, 0.01)), Eigen::Vector3d::Zero());

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(testConfig(), error)) << error;
  const auto pose = poseOf(target);
  ASSERT_TRUE(controller.setTargetPose(pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput out;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;

  EXPECT_NEAR(out.error[5], 0.01, 1.0e-8);
  EXPECT_NEAR(out.wrench[5], 4.0 * 0.01, 1.0e-8);
  for (int i = 0; i < 5; ++i) {
    EXPECT_NEAR(out.wrench[static_cast<size_t>(i)], 0.0, 1.0e-8) << i;
  }

  const Eigen::Matrix<double, 6, 7> jacobian = arm.toolJacobian(kJoints);
  Eigen::Matrix<double, 7, 1> torque;
  for (int i = 0; i < 7; ++i) {
    torque[i] = out.torque[static_cast<size_t>(i)];
  }
  EXPECT_GT((jacobian * torque)[5], 0.0);
}

TEST(CartesianImpedance, GainUpdateAppliesOnNextCompute)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const pinocchio::SE3 target = current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.01, 0.0, 0.0));
  const auto pose = poseOf(target);

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(testConfig(), error)) << error;
  ASSERT_TRUE(controller.setTargetPose(pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput first;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), first, error)) << error;

  ASSERT_TRUE(controller.setGains(
      {160.0, 80.0, 80.0, 4.0, 4.0, 4.0}, first.damping, error)) << error;
  diana_bringup::CartesianImpedanceOutput second;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), second, error)) << error;
  EXPECT_NEAR(second.wrench[0], first.wrench[0] * 2.0, 1.0e-8);
  EXPECT_NEAR(second.stiffness[0], 160.0, 0.0);
}

TEST(CartesianImpedance, ClampsErrorForceAndJointTorque)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const auto far_pose = poseOf(current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0)));

  diana_bringup::CartesianImpedanceController error_clamp;
  std::string error;
  auto error_config = testConfig();
  error_config.max_linear_error = 0.03;
  error_config.max_force = {1000.0, 1000.0, 1000.0};
  error_config.stiffness = {100.0, 100.0, 100.0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(error_clamp.load(error_config, error)) << error;
  ASSERT_TRUE(error_clamp.setTargetPose(far_pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput error_out;
  ASSERT_TRUE(error_clamp.compute(snapshotAt(kJoints), error_out, error)) << error;
  EXPECT_NEAR(error_out.error[0], 1.0, 1.0e-8);
  EXPECT_NEAR(error_out.wrench[0], 100.0 * 0.03, 1.0e-8);

  const auto near_pose = poseOf(current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.02, 0.0, 0.0)));
  diana_bringup::CartesianImpedanceController force_clamp;
  auto force_config = testConfig();
  force_config.max_linear_error = 0.05;
  force_config.max_force = {1.0, 1.0, 1.0};
  force_config.stiffness = {1000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(force_clamp.load(force_config, error)) << error;
  ASSERT_TRUE(force_clamp.setTargetPose(near_pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput force_out;
  ASSERT_TRUE(force_clamp.compute(snapshotAt(kJoints), force_out, error)) << error;
  EXPECT_NEAR(force_out.wrench[0], 1.0, 1.0e-8);

  diana_bringup::CartesianImpedanceController torque_clamp;
  auto torque_config = testConfig();
  torque_config.max_linear_error = 0.05;
  torque_config.max_force = {1.0e6, 1.0e6, 1.0e6};
  torque_config.stiffness = {1.0e6, 0.0, 0.0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(torque_clamp.load(torque_config, error)) << error;
  ASSERT_TRUE(torque_clamp.setTargetPose(near_pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput torque_out;
  ASSERT_TRUE(torque_clamp.compute(snapshotAt(kJoints), torque_out, error)) << error;
  double peak = 0.0;
  for (double value : torque_out.torque) {
    peak = std::max(peak, std::abs(value));
    EXPECT_LE(std::abs(value), 30.0 + 1.0e-9);
  }
  EXPECT_NEAR(peak, 30.0, 1.0e-6);
}

TEST(CartesianImpedance, DefaultGainsClearFrictionFloor)
{
  ArmModel arm(kUrdf);
  const pinocchio::SE3 current = arm.toolPose(kJoints);
  const pinocchio::SE3 near_target = current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.02, 0.0, 0.0));

  diana_bringup::CartesianImpedanceConfig config;
  config.urdf_xml = kUrdf;
  config.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"};

  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(config, error)) << error;
  const auto near_pose = poseOf(near_target);
  ASSERT_TRUE(controller.setTargetPose(near_pose.data(), error)) << error;
  diana_bringup::CartesianImpedanceOutput out;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;

  const double expected = diana_bringup::kCartesianStiffness[0] * 0.02;
  EXPECT_NEAR(out.wrench[0], expected, 1.0e-6);
  EXPECT_GT(out.wrench[0], 10.0);

  const auto far_pose = poseOf(current * pinocchio::SE3(
    Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.20, 0.0, 0.0)));
  ASSERT_TRUE(controller.setTargetPose(far_pose.data(), error)) << error;
  ASSERT_TRUE(controller.compute(snapshotAt(kJoints), out, error)) << error;
  EXPECT_NEAR(out.error[0], 0.20, 1.0e-6);
  EXPECT_NEAR(out.wrench[0], diana_bringup::kCartesianMaxForce[0], 1.0e-6);
}

TEST(CartesianImpedance, RejectsNegativeGains)
{
  diana_bringup::CartesianImpedanceController controller;
  std::string error;
  ASSERT_TRUE(controller.load(testConfig(), error)) << error;
  const std::array<double, 6> damping{};
  EXPECT_FALSE(controller.setGains({-1.0, 0.0, 0.0, 0.0, 0.0, 0.0}, damping, error));
  EXPECT_FALSE(error.empty());
}
