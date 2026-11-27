cmake_minimum_required(VERSION 3.20)
project(diana_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TorqueCommand.msg"
  "msg/ServoJ.msg"
  "msg/ServoL.msg"
  "msg/CartesianImpedanceState.msg"
  "srv/GetRobotSnapshot.srv"
  "action/RunIdentificationTrajectory.action"
  "srv/MoveJ.srv"
  "srv/MoveL.srv"
  "srv/MoveJToPose.srv"
  "srv/MoveLToTarget.srv"
  "srv/MoveLToPoseEx.srv"
  "srv/SetSafetySpeedLimit.srv"
  "srv/GetSafetySpeedLimit.srv"
  "srv/GetAvoidSingular.srv"
  "srv/GetTcpQuaternion.srv"
  "srv/TcpPoseByName.srv"
  "srv/TcpName.srv"
  "srv/SetArmType.srv"
  "srv/GetArmType.srv"
  "srv/PauseMoveJoints.srv"
  "srv/PauseMovePose.srv"
  "srv/GetPausePosition.srv"
  "srv/MoveTcp.srv"
  "srv/RotationTcp.srv"
  "srv/MoveJoint.srv"
  "srv/SetControlMode.srv"
  "srv/IsCollision.srv"
  "srv/SetJointCollision.srv"
  "srv/SetCartCollision.srv"
  "srv/SetResultantCollision.srv"
  "srv/SetCollisionLevel.srv"
  "srv/SetJointImpeda.srv"
  "srv/GetJointImpeda.srv"
  "srv/SetCartImpeda.srv"
  "srv/GetCartImpeda.srv"
  "srv/SetCartImpedanceCoordinateType.srv"
  "srv/GetCartImpedanceCoordinateType.srv"
  "srv/SetJointLockedInCartImpedanceMode.srv"
  "srv/GetJointLockedInCartImpedanceMode.srv"
  "srv/ForwardKinematics.srv"
  "srv/InverseKinematics.srv"
  "srv/InverseExt.srv"
  "srv/EnterForceMode.srv"
  "srv/LeaveForceMode.srv"
  "srv/UpdateForce.srv"
  "srv/SendTorqueRt.srv"
  "srv/SetCartesianImpedance.srv"
  "srv/WaitMove.srv"
  DEPENDENCIES std_msgs trajectory_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
