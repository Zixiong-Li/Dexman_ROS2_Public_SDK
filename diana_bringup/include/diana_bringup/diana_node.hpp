#pragma once

#include <array>
#include <chrono>
#include <diana_msgs/msg/torque_command.hpp>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "diana_bringup/admittance_controller.hpp"
#include "diana_bringup/cartesian_impedance_controller.hpp"
#include "diana_bringup/diana_sdk.hpp"
#include "diana_bringup/dynamics_capture_runner.hpp"
#include "diana_bringup/dynamics_recorder.hpp"
#include "diana_msgs/action/run_identification_trajectory.hpp"
#include "diana_msgs/msg/cartesian_impedance_state.hpp"
#include "diana_msgs/msg/servo_j.hpp"
#include "diana_msgs/msg/servo_l.hpp"
#include "diana_msgs/srv/get_robot_snapshot.hpp"
#include "diana_msgs/srv/forward_kinematics.hpp"
#include "diana_msgs/srv/get_cart_impeda.hpp"
#include "diana_msgs/srv/get_cart_impedance_coordinate_type.hpp"
#include "diana_msgs/srv/get_joint_impeda.hpp"
#include "diana_msgs/srv/get_joint_locked_in_cart_impedance_mode.hpp"
#include "diana_msgs/srv/inverse_ext.hpp"
#include "diana_msgs/srv/inverse_kinematics.hpp"
#include "diana_msgs/srv/is_collision.hpp"
#include "diana_msgs/srv/move_j.hpp"
#include "diana_msgs/srv/move_j_to_pose.hpp"
#include "diana_msgs/srv/move_joint.hpp"
#include "diana_msgs/srv/move_l.hpp"
#include "diana_msgs/srv/move_l_to_pose_ex.hpp"
#include "diana_msgs/srv/move_l_to_target.hpp"
#include "diana_msgs/srv/move_tcp.hpp"
#include "diana_msgs/srv/get_arm_type.hpp"
#include "diana_msgs/srv/get_avoid_singular.hpp"
#include "diana_msgs/srv/get_pause_position.hpp"
#include "diana_msgs/srv/get_safety_speed_limit.hpp"
#include "diana_msgs/srv/get_tcp_quaternion.hpp"
#include "diana_msgs/srv/pause_move_joints.hpp"
#include "diana_msgs/srv/pause_move_pose.hpp"
#include "diana_msgs/srv/set_arm_type.hpp"
#include "diana_msgs/srv/set_safety_speed_limit.hpp"
#include "diana_msgs/srv/tcp_name.hpp"
#include "diana_msgs/srv/tcp_pose_by_name.hpp"
#include "diana_msgs/srv/rotation_tcp.hpp"
#include "diana_msgs/srv/set_cart_collision.hpp"
#include "diana_msgs/srv/set_cart_impeda.hpp"
#include "diana_msgs/srv/set_cart_impedance_coordinate_type.hpp"
#include "diana_msgs/srv/set_collision_level.hpp"
#include "diana_msgs/srv/set_control_mode.hpp"
#include "diana_msgs/srv/set_joint_collision.hpp"
#include "diana_msgs/srv/set_joint_impeda.hpp"
#include "diana_msgs/srv/set_joint_locked_in_cart_impedance_mode.hpp"
#include "diana_msgs/srv/set_resultant_collision.hpp"
#include "diana_msgs/srv/enter_force_mode.hpp"
#include "diana_msgs/srv/leave_force_mode.hpp"
#include "diana_msgs/srv/update_force.hpp"
#include "diana_msgs/srv/wait_move.hpp"
#include "diana_msgs/srv/send_torque_rt.hpp"
#include "diana_msgs/srv/set_cartesian_impedance.hpp"

namespace diana_bringup
{

class DianaNode : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFjt = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
  using RunIdentificationTrajectory = diana_msgs::action::RunIdentificationTrajectory;
  using GoalHandleIdentification =
    rclcpp_action::ServerGoalHandle<RunIdentificationTrajectory>;

  explicit DianaNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DianaNode() override;

private:
  void declareParameters();
  bool connectIfRequested();
  int pushPeriodMs() const;
  void enqueueJointStates(const RobotSnapshot & snap);
  void publishLoop();

  void onServoJ(const diana_msgs::msg::ServoJ::SharedPtr msg);
  void onServoL(const diana_msgs::msg::ServoL::SharedPtr msg);

  void onReleaseBrake(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onHoldBrake(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onCleanError(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onResume(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onStop(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onWaitMove(
    const diana_msgs::srv::WaitMove::Request::SharedPtr request,
    diana_msgs::srv::WaitMove::Response::SharedPtr response);
  void onSetControlMode(
    const diana_msgs::srv::SetControlMode::Request::SharedPtr request,
    diana_msgs::srv::SetControlMode::Response::SharedPtr response);
  void onMoveJ(
    const diana_msgs::srv::MoveJ::Request::SharedPtr request,
    diana_msgs::srv::MoveJ::Response::SharedPtr response);
  void onMoveL(
    const diana_msgs::srv::MoveL::Request::SharedPtr request,
    diana_msgs::srv::MoveL::Response::SharedPtr response);
  void onMoveJToPose(
    const diana_msgs::srv::MoveJToPose::Request::SharedPtr request,
    diana_msgs::srv::MoveJToPose::Response::SharedPtr response);
  void onMoveLToTarget(
    const diana_msgs::srv::MoveLToTarget::Request::SharedPtr request,
    diana_msgs::srv::MoveLToTarget::Response::SharedPtr response);
  void onMoveLToPoseEx(
    const diana_msgs::srv::MoveLToPoseEx::Request::SharedPtr request,
    diana_msgs::srv::MoveLToPoseEx::Response::SharedPtr response);
  void onPowerOn(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onPowerOnConfirmation(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onPowerOff(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onSetAvoidSingular(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  void onGetAvoidSingular(
    const diana_msgs::srv::GetAvoidSingular::Request::SharedPtr request,
    diana_msgs::srv::GetAvoidSingular::Response::SharedPtr response);
  void onSetSafetySpeedLimit(
    const diana_msgs::srv::SetSafetySpeedLimit::Request::SharedPtr request,
    diana_msgs::srv::SetSafetySpeedLimit::Response::SharedPtr response);
  void onGetSafetySpeedLimit(
    const diana_msgs::srv::GetSafetySpeedLimit::Request::SharedPtr request,
    diana_msgs::srv::GetSafetySpeedLimit::Response::SharedPtr response);
  void onGetTcpQuaternion(
    const diana_msgs::srv::GetTcpQuaternion::Request::SharedPtr request,
    diana_msgs::srv::GetTcpQuaternion::Response::SharedPtr response);
  void onAddTcpPose(
    const diana_msgs::srv::TcpPoseByName::Request::SharedPtr request,
    diana_msgs::srv::TcpPoseByName::Response::SharedPtr response);
  void onSetTcpPoseByName(
    const diana_msgs::srv::TcpPoseByName::Request::SharedPtr request,
    diana_msgs::srv::TcpPoseByName::Response::SharedPtr response);
  void onDeleteTcpPoseByName(
    const diana_msgs::srv::TcpName::Request::SharedPtr request,
    diana_msgs::srv::TcpName::Response::SharedPtr response);
  void onSwitchTcpPoseByName(
    const diana_msgs::srv::TcpName::Request::SharedPtr request,
    diana_msgs::srv::TcpName::Response::SharedPtr response);
  void onSetArmType(
    const diana_msgs::srv::SetArmType::Request::SharedPtr request,
    diana_msgs::srv::SetArmType::Response::SharedPtr response);
  void onGetArmType(
    const diana_msgs::srv::GetArmType::Request::SharedPtr request,
    diana_msgs::srv::GetArmType::Response::SharedPtr response);
  void onPauseTask(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onGetPausePosition(
    const diana_msgs::srv::GetPausePosition::Request::SharedPtr request,
    diana_msgs::srv::GetPausePosition::Response::SharedPtr response);
  void onMoveJToTargetWhenPause(
    const diana_msgs::srv::PauseMoveJoints::Request::SharedPtr request,
    diana_msgs::srv::PauseMoveJoints::Response::SharedPtr response);
  void onMoveJToPoseWhenPause(
    const diana_msgs::srv::PauseMovePose::Request::SharedPtr request,
    diana_msgs::srv::PauseMovePose::Response::SharedPtr response);
  void onMoveLToTargetWhenPause(
    const diana_msgs::srv::PauseMoveJoints::Request::SharedPtr request,
    diana_msgs::srv::PauseMoveJoints::Response::SharedPtr response);
  void onMoveLToPoseWhenPause(
    const diana_msgs::srv::PauseMovePose::Request::SharedPtr request,
    diana_msgs::srv::PauseMovePose::Response::SharedPtr response);
  void onMoveTcp(
    const diana_msgs::srv::MoveTcp::Request::SharedPtr request,
    diana_msgs::srv::MoveTcp::Response::SharedPtr response);
  void onRotationTcp(
    const diana_msgs::srv::RotationTcp::Request::SharedPtr request,
    diana_msgs::srv::RotationTcp::Response::SharedPtr response);
  void onMoveJoint(
    const diana_msgs::srv::MoveJoint::Request::SharedPtr request,
    diana_msgs::srv::MoveJoint::Response::SharedPtr response);

  void onIsCollision(
    const diana_msgs::srv::IsCollision::Request::SharedPtr request,
    diana_msgs::srv::IsCollision::Response::SharedPtr response);
  void onEnableCollisionDetection(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  void onSetJointCollision(
    const diana_msgs::srv::SetJointCollision::Request::SharedPtr request,
    diana_msgs::srv::SetJointCollision::Response::SharedPtr response);
  void onSetCartCollision(
    const diana_msgs::srv::SetCartCollision::Request::SharedPtr request,
    diana_msgs::srv::SetCartCollision::Response::SharedPtr response);
  void onSetResultantCollision(
    const diana_msgs::srv::SetResultantCollision::Request::SharedPtr request,
    diana_msgs::srv::SetResultantCollision::Response::SharedPtr response);
  void onSetCollisionLevel(
    const diana_msgs::srv::SetCollisionLevel::Request::SharedPtr request,
    diana_msgs::srv::SetCollisionLevel::Response::SharedPtr response);

  void onSetJointImpeda(
    const diana_msgs::srv::SetJointImpeda::Request::SharedPtr request,
    diana_msgs::srv::SetJointImpeda::Response::SharedPtr response);
  void onGetJointImpeda(
    const diana_msgs::srv::GetJointImpeda::Request::SharedPtr request,
    diana_msgs::srv::GetJointImpeda::Response::SharedPtr response);
  void onSetCartImpeda(
    const diana_msgs::srv::SetCartImpeda::Request::SharedPtr request,
    diana_msgs::srv::SetCartImpeda::Response::SharedPtr response);
  void onGetCartImpeda(
    const diana_msgs::srv::GetCartImpeda::Request::SharedPtr request,
    diana_msgs::srv::GetCartImpeda::Response::SharedPtr response);
  void onSetCartImpedanceCoordinateType(
    const diana_msgs::srv::SetCartImpedanceCoordinateType::Request::SharedPtr request,
    diana_msgs::srv::SetCartImpedanceCoordinateType::Response::SharedPtr response);
  void onGetCartImpedanceCoordinateType(
    const diana_msgs::srv::GetCartImpedanceCoordinateType::Request::SharedPtr request,
    diana_msgs::srv::GetCartImpedanceCoordinateType::Response::SharedPtr response);
  void onSetJointLockedInCartImpedanceMode(
    const diana_msgs::srv::SetJointLockedInCartImpedanceMode::Request::SharedPtr request,
    diana_msgs::srv::SetJointLockedInCartImpedanceMode::Response::SharedPtr response);
  void onGetJointLockedInCartImpedanceMode(
    const diana_msgs::srv::GetJointLockedInCartImpedanceMode::Request::SharedPtr request,
    diana_msgs::srv::GetJointLockedInCartImpedanceMode::Response::SharedPtr response);

  void onEnterForceMode(
    const diana_msgs::srv::EnterForceMode::Request::SharedPtr request,
    diana_msgs::srv::EnterForceMode::Response::SharedPtr response);
  void onLeaveForceMode(
    const diana_msgs::srv::LeaveForceMode::Request::SharedPtr request,
    diana_msgs::srv::LeaveForceMode::Response::SharedPtr response);
  void onUpdateForce(
    const diana_msgs::srv::UpdateForce::Request::SharedPtr request,
    diana_msgs::srv::UpdateForce::Response::SharedPtr response);
  void onEnableTorqueReceiver(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  void onSendTorqueRt(
    const diana_msgs::srv::SendTorqueRt::Request::SharedPtr request,
    diana_msgs::srv::SendTorqueRt::Response::SharedPtr response);

  void onForward(
    const diana_msgs::srv::ForwardKinematics::Request::SharedPtr request,
    diana_msgs::srv::ForwardKinematics::Response::SharedPtr response);
  void onInverse(
    const diana_msgs::srv::InverseKinematics::Request::SharedPtr request,
    diana_msgs::srv::InverseKinematics::Response::SharedPtr response);
  void onInverseExt(
    const diana_msgs::srv::InverseExt::Request::SharedPtr request,
    diana_msgs::srv::InverseExt::Response::SharedPtr response);

  rclcpp_action::GoalResponse handleFjtGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handleFjtCancel(const std::shared_ptr<GoalHandleFjt> goal_handle);
  void handleFjtAccepted(const std::shared_ptr<GoalHandleFjt> goal_handle);
  void executeFjt(const std::shared_ptr<GoalHandleFjt> goal_handle);

  void onGetRobotSnapshot(
    const diana_msgs::srv::GetRobotSnapshot::Request::SharedPtr request,
    diana_msgs::srv::GetRobotSnapshot::Response::SharedPtr response);
  rclcpp_action::GoalResponse handleIdentificationGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const RunIdentificationTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handleIdentificationCancel(
    const std::shared_ptr<GoalHandleIdentification> goal_handle);
  void handleIdentificationAccepted(
    const std::shared_ptr<GoalHandleIdentification> goal_handle);
  void executeIdentification(
    const std::shared_ptr<GoalHandleIdentification> goal_handle);

  bool fillJoints(const std::vector<double> & src, std::array<double, kJointCount> & dst, std::string & error) const;
  bool fillPose(const double * src, std::array<double, kPoseSize> & dst, std::string & error) const;
  ApiResult finishPlannedMove(const ApiResult & command_result, bool wait, double timeout);
  bool mapTrajectoryPoint(
    const std::vector<std::string> & names, const std::vector<double> & positions,
    const std::array<double, kJointCount> & fallback, std::array<double, kJointCount> & out,
    std::string & error) const;
  double pickServoParam(double msg_value, double default_value) const;
  void fillTrigger(const ApiResult & result, std_srvs::srv::Trigger::Response & response) const;
  bool beginMotion(std::string & error, bool control_bridge = false);
  void endMotion();
  bool fillFixedArray(
    const std::vector<double> & src, double * dst, size_t expected, const char * name,
    std::string & error) const;
  bool startAdmittance(std::string & error);
  void stopAdmittance();
  bool startCartesianImpedance(std::string & error);
  void stopCartesianImpedance();
  void onCartesianImpedanceFault(const std::string & message);
  void onStartCartesianImpedance(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onStopCartesianImpedance(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);
  void onSetCartesianImpedance(
    const diana_msgs::srv::SetCartesianImpedance::Request::SharedPtr request,
    diana_msgs::srv::SetCartesianImpedance::Response::SharedPtr response);
  void onCartesianImpedanceTarget(const diana_msgs::msg::ServoL::SharedPtr msg);
  void stopForceAndTorque();
  void onAdmittanceFault(const std::string & message);
  bool rejectTorqueLoopOwner(std::string & error) const;

  bool ros2_control_mode_{false};
  bool bridge_enabled_{false};
  bool bridge_seen_command_{false};
  std::mutex bridge_mutex_;
  std::chrono::steady_clock::time_point bridge_last_command_{};
  rclcpp::Subscription<diana_msgs::msg::TorqueCommand>::SharedPtr bridge_torque_sub_;
  rclcpp::TimerBase::SharedPtr bridge_watchdog_;
  DianaSdk sdk_;
  std::string robot_ip_;
  std::vector<std::string> joint_names_;
  double servo_time_{0.01};
  double servo_lookahead_{0.1};
  double servo_gain_{300.0};
  double servo_scale_{1.0};
  double servo_min_interval_{0.005};
  double goal_tolerance_{0.01};
  bool servo_reliable_{false};
  bool admittance_enable_{false};
  AdmittanceConfig admittance_config_{};
  AdmittanceController admittance_;
  bool cartesian_enable_{false};
  CartesianImpedanceConfig cartesian_config_{};
  CartesianImpedanceController cartesian_;
  DynamicsRecorder dynamics_recorder_;
  std::unique_ptr<DynamicsCaptureRunner> dynamics_capture_runner_;
  DynamicsCaptureConfig identification_config_{};
  std::string robot_id_;
  std::atomic<bool> cancel_identification_{false};
  std::mutex identification_thread_mutex_;
  std::thread identification_thread_;

  rclcpp::Time last_servo_j_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_servo_l_time_{0, 0, RCL_ROS_TIME};
  std::atomic<bool> motion_busy_{false};
  std::atomic<bool> cancel_trajectory_{false};
  std::atomic<bool> force_mode_active_{false};
  std::mutex force_mode_mutex_;
  std::atomic<bool> torque_receiver_user_{false};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<diana_msgs::msg::CartesianImpedanceState>::SharedPtr cartesian_state_pub_;
  rclcpp::Subscription<diana_msgs::msg::ServoJ>::SharedPtr servo_j_sub_;
  rclcpp::Subscription<diana_msgs::msg::ServoL>::SharedPtr servo_l_sub_;
  rclcpp::Subscription<diana_msgs::msg::ServoL>::SharedPtr cartesian_target_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_cartesian_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_cartesian_srv_;
  rclcpp::Service<diana_msgs::srv::SetCartesianImpedance>::SharedPtr set_cartesian_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_brake_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_brake_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clean_error_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<diana_msgs::srv::SetControlMode>::SharedPtr set_control_mode_srv_;
  rclcpp::Service<diana_msgs::srv::MoveJ>::SharedPtr move_j_srv_;
  rclcpp::Service<diana_msgs::srv::MoveL>::SharedPtr move_l_srv_;
  rclcpp::Service<diana_msgs::srv::MoveJToPose>::SharedPtr move_j_to_pose_srv_;
  rclcpp::Service<diana_msgs::srv::MoveLToTarget>::SharedPtr move_l_to_target_srv_;
  rclcpp::Service<diana_msgs::srv::MoveJ>::SharedPtr move_j_to_target_srv_;
  rclcpp::Service<diana_msgs::srv::MoveL>::SharedPtr move_l_to_pose_srv_;
  rclcpp::Service<diana_msgs::srv::MoveTcp>::SharedPtr move_tcp_srv_;
  rclcpp::Service<diana_msgs::srv::RotationTcp>::SharedPtr rotation_tcp_srv_;
  rclcpp::Service<diana_msgs::srv::MoveJoint>::SharedPtr move_joint_srv_;
  rclcpp::Service<diana_msgs::srv::MoveLToPoseEx>::SharedPtr move_l_to_pose_ex_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr power_on_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr power_on_confirmation_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr power_off_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_avoid_singular_srv_;
  rclcpp::Service<diana_msgs::srv::GetAvoidSingular>::SharedPtr get_avoid_singular_srv_;
  rclcpp::Service<diana_msgs::srv::SetSafetySpeedLimit>::SharedPtr set_safety_speed_limit_srv_;
  rclcpp::Service<diana_msgs::srv::GetSafetySpeedLimit>::SharedPtr get_safety_speed_limit_srv_;
  rclcpp::Service<diana_msgs::srv::GetTcpQuaternion>::SharedPtr get_tcp_quaternion_srv_;
  rclcpp::Service<diana_msgs::srv::TcpPoseByName>::SharedPtr add_tcp_pose_srv_;
  rclcpp::Service<diana_msgs::srv::TcpPoseByName>::SharedPtr set_tcp_pose_by_name_srv_;
  rclcpp::Service<diana_msgs::srv::TcpName>::SharedPtr delete_tcp_pose_by_name_srv_;
  rclcpp::Service<diana_msgs::srv::TcpName>::SharedPtr switch_tcp_pose_by_name_srv_;
  rclcpp::Service<diana_msgs::srv::SetArmType>::SharedPtr set_arm_type_srv_;
  rclcpp::Service<diana_msgs::srv::GetArmType>::SharedPtr get_arm_type_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_task_srv_;
  rclcpp::Service<diana_msgs::srv::GetPausePosition>::SharedPtr get_pause_position_srv_;
  rclcpp::Service<diana_msgs::srv::PauseMoveJoints>::SharedPtr move_j_to_target_when_pause_srv_;
  rclcpp::Service<diana_msgs::srv::PauseMovePose>::SharedPtr move_j_to_pose_when_pause_srv_;
  rclcpp::Service<diana_msgs::srv::PauseMoveJoints>::SharedPtr move_l_to_target_when_pause_srv_;
  rclcpp::Service<diana_msgs::srv::PauseMovePose>::SharedPtr move_l_to_pose_when_pause_srv_;
  rclcpp::Service<diana_msgs::srv::IsCollision>::SharedPtr is_collision_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_collision_detection_srv_;
  rclcpp::Service<diana_msgs::srv::SetJointCollision>::SharedPtr set_joint_collision_srv_;
  rclcpp::Service<diana_msgs::srv::SetCartCollision>::SharedPtr set_cart_collision_srv_;
  rclcpp::Service<diana_msgs::srv::SetResultantCollision>::SharedPtr set_resultant_collision_srv_;
  rclcpp::Service<diana_msgs::srv::SetCollisionLevel>::SharedPtr set_collision_level_srv_;
  rclcpp::Service<diana_msgs::srv::SetJointImpeda>::SharedPtr set_joint_impeda_srv_;
  rclcpp::Service<diana_msgs::srv::GetJointImpeda>::SharedPtr get_joint_impeda_srv_;
  rclcpp::Service<diana_msgs::srv::SetCartImpeda>::SharedPtr set_cart_impeda_srv_;
  rclcpp::Service<diana_msgs::srv::GetCartImpeda>::SharedPtr get_cart_impeda_srv_;
  rclcpp::Service<diana_msgs::srv::SetCartImpedanceCoordinateType>::SharedPtr set_cart_impedance_coordinate_type_srv_;
  rclcpp::Service<diana_msgs::srv::GetCartImpedanceCoordinateType>::SharedPtr get_cart_impedance_coordinate_type_srv_;
  rclcpp::Service<diana_msgs::srv::SetJointLockedInCartImpedanceMode>::SharedPtr set_joint_locked_in_cart_impedance_mode_srv_;
  rclcpp::Service<diana_msgs::srv::GetJointLockedInCartImpedanceMode>::SharedPtr get_joint_locked_in_cart_impedance_mode_srv_;
  rclcpp::Service<diana_msgs::srv::EnterForceMode>::SharedPtr enter_force_mode_srv_;
  rclcpp::Service<diana_msgs::srv::LeaveForceMode>::SharedPtr leave_force_mode_srv_;
  rclcpp::Service<diana_msgs::srv::UpdateForce>::SharedPtr update_force_srv_;
  rclcpp::Service<diana_msgs::srv::WaitMove>::SharedPtr wait_move_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_torque_receiver_srv_;
  rclcpp::Service<diana_msgs::srv::SendTorqueRt>::SharedPtr send_torque_rt_srv_;
  rclcpp::Service<diana_msgs::srv::ForwardKinematics>::SharedPtr forward_srv_;
  rclcpp::Service<diana_msgs::srv::InverseKinematics>::SharedPtr inverse_srv_;
  rclcpp::Service<diana_msgs::srv::InverseExt>::SharedPtr inverse_ext_srv_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr fjt_server_;
  rclcpp::Service<diana_msgs::srv::GetRobotSnapshot>::SharedPtr get_robot_snapshot_srv_;
  rclcpp_action::Server<RunIdentificationTrajectory>::SharedPtr identification_server_;
  std::mutex publish_mutex_;
  std::condition_variable publish_cv_;
  std::thread publish_thread_;
  RobotSnapshot pending_{};
  bool pending_ready_{false};
  bool shutting_down_{false};
};

}  // namespace diana_bringup
