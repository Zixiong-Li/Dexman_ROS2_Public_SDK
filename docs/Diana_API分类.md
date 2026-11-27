# 思灵机器人 Diana API 分类

基于《思灵机器人工业版API手册(Python版) V2.16.0》整理。当前 vendored SDK 为 `industry-v3.4.0.260605`，对照手册是同目录的 V3.4.0 PDF。新增函数见文末，下面的旧分类表没有重写。

---

## 1. 状态回报API

用于获取机器人状态信息、关节数据、TCP数据等。

### 连接与状态监控
| 函数 | 说明 |
|------|------|
| `initSrv()` | 初始化API，设置状态反馈回调 |
| `destroySrv()` | 销毁服务，释放资源 |
| `setPushPeriod()` | 设置数据推送周期 |
| `getRobotState()` | 获取机器人状态 |
| `getLastError()` | 获取最后错误 |
| `formatError()` | 格式化错误信息 |
| `getLibraryVersion()` | 获取库版本 |
| `getLinkState()` | 获取链接状态 |
| `getJointCount()` | 获取关节数量 |

### 关节状态
| 函数 | 说明 |
|------|------|
| `getJointPos()` | 获取关节角度 |
| `getJointAngularVel()` | 获取关节角速度 |
| `getJointCurrent()` | 获取关节电流 |
| `getJointTorque()` | 获取关节扭矩 |
| `getJointForce()` | 获取关节力 |
| `getOriginalJointTorque()` | 获取原始关节扭矩 |
| `getJointLinkPos()` | 获取关节链接位置 |

### TCP状态
| 函数 | 说明 |
|------|------|
| `getTcpPos()` | 获取TCP位姿 |
| `getTcpExternalForce()` | 获取TCP外部力 |
| `getTcpForce()` | 获取TCP六维力 |
| `getTcpForceInToolCoordinate()` | 获取工具坐标系下的TCP力 |

### 碰撞与任务状态
| 函数 | 说明 |
|------|------|
| `isCollision()` | 检查是否发生碰撞 |
| `isTaskRunning()` | 检查任务是否运行中 |
| `isAnyTaskRunning()` | 检查是否有任何任务运行中 |

---

## 2. 伺服API

无需机械臂规划运动，直接控制关节或笛卡尔空间的速度/位置。

### 关节伺服控制
| 函数 | 说明 |
|------|------|
| `servoJ()` | 关节伺服控制 |
| `servoJ_ex()` | 关节伺服控制（扩展版，支持可靠模式） |

### 笛卡尔伺服控制
| 函数 | 说明 |
|------|------|
| `servoL()` | 笛卡尔伺服控制 |
| `servoL_ex()` | 笛卡尔伺服控制（扩展版，支持可靠模式） |

### 速度控制
| 函数 | 说明 |
|------|------|
| `speedJ()` | 关节速度控制 |
| `speedJ_ex()` | 关节速度控制（扩展版） |
| `speedL()` | 笛卡尔速度控制 |
| `speedL_ex()` | 笛卡尔速度控制（扩展版） |
| `speedLOnTcp()` | TCP上的笛卡尔速度控制 |

---

## 3. 计算API

用于运动学计算、坐标变换等数学运算。

### 运动学计算
| 函数 | 说明 |
|------|------|
| `forward()` | 正向运动学计算（关节角 -> 位姿） |
| `inverse()` | 逆向运动学计算（位姿 -> 关节角） |
| `inverse_ext()` | 扩展逆向运动学计算 |
| `inverseClosedFull()` | 完整闭环逆向运动学计算 |
| `getInverseClosedResultSize()` | 获取闭环逆向运动学结果大小 |
| `getInverseClosedJoints()` | 获取闭环逆向运动学关节 |
| `destoryInverseClosedItems()` | 销毁闭环逆向运动学项目 |

### 雅可比矩阵计算
| 函数 | 说明 |
|------|------|
| `getJacobiMatrix()` | 获取雅可比矩阵 |
| `calculateJacobi()` | 计算雅可比矩阵 |
| `calculateJacobiTF()` | 计算工具坐标系下的雅可比矩阵 |

### 坐标变换
| 函数 | 说明 |
|------|------|
| `rpy2Axis()` | RPY到轴角转换 |
| `axis2RPY()` | 轴角到RPY转换 |
| `homogeneous2Pose()` | 齐次矩阵到位姿转换 |
| `pose2Homogeneous()` | 位姿到齐次矩阵转换 |
| `poseTransform()` | 位姿变换 |

### DH参数计算
| 函数 | 说明 |
|------|------|
| `initDHCali()` | 初始化DH标定 |
| `getDHCaliResult()` | 获取DH标定结果 |
| `getDH()` | 获取DH参数 |
| `setDH()` | 设置DH参数 |
| `resetDH()` | 重置DH参数 |
| `setWrd2BasRT()` | 设置世界坐标系到基坐标系的变换 |
| `setFla2TcpRT()` | 设置法兰坐标系到TCP坐标系的变换 |

---

## 4. 运动API

需要机械臂自身进行运动规划的API。

### 基础运动
| 函数 | 说明 |
|------|------|
| `moveJ()` | 关节运动（自动规划） |
| `moveL()` | 笛卡尔运动（自动规划） |
| `moveJToTarget()` | 关节运动到目标关节角 |
| `moveJToPose()` | 关节运动到位姿 |
| `moveLToTarget()` | 笛卡尔运动到目标关节角 |
| `moveLToPose()` | 笛卡尔运动到位姿 |
| `moveTCP()` | TCP平移运动 |
| `rotationTCP()` | TCP旋转运动 |
| `moveJoint()` | 关节手动控制 |
| `moveTcp_ex()` | 扩展TCP运动 |

### 运动控制
| 函数 | 说明 |
|------|------|
| `wait_move()` | 等待运动完成 |
| `stop()` | 停止运动 |

### 路径规划
| 函数 | 说明 |
|------|------|
| `createPath()` | 创建路径 |
| `addMoveL()` | 添加笛卡尔路径段 |
| `addMoveJ()` | 添加关节路径段 |
| `runPath()` | 运行路径 |
| `destroyPath()` | 销毁路径 |

### 复杂路径
| 函数 | 说明 |
|------|------|
| `createComplexPath()` | 创建复杂路径 |
| `addMoveLSegmentByTarget()` | 按目标添加笛卡尔路径段 |
| `addMoveLSegmentByPose()` | 按位姿添加笛卡尔路径段 |
| `addMoveJSegmentByTarget()` | 按目标添加关节路径段 |
| `addMoveJSegmentByPose()` | 按位姿添加关节路径段 |
| `addMoveCSegmentByTarget()` | 按目标添加圆弧路径段 |
| `addMoveCSegmentByPose()` | 按位姿添加圆弧路径段 |
| `runComplexPath()` | 运行复杂路径 |
| `destroyComplexPath()` | 销毁复杂路径 |

### 手动控制
| 函数 | 说明 |
|------|------|
| `zeroSpaceManualMove()` | 零空间手动移动 |
| `freeDriving()` | 自由驾驶模式 |
| `zeroSpaceFreeDriving()` | 零空间自由驾驶 |

---

## 5. 状态切换API

用于切换力控、解锁、抱闸等状态控制。

### 抱闸与控制模式
| 函数 | 说明 |
|------|------|
| `releaseBrake()` | 释放抱闸 |
| `holdBrake()` | 保持抱闸 |
| `changeControlMode()` | 切换控制模式 |

### 力控模式
| 函数 | 说明 |
|------|------|
| `enterForceMode()` | 进入力控模式 |
| `leaveForceMode()` | 离开力控模式 |
| `enterForceMode_ex()` | 扩展进入力控模式 |
| `updateForce()` | 更新力 |

### 碰撞检测
| 函数 | 说明 |
|------|------|
| `enableCollisionDetection()` | 使能碰撞检测 |
| `setJointCollision()` | 设置关节碰撞参数 |
| `setCartCollision()` | 设置笛卡尔碰撞参数 |
| `setResultantCollision()` | 设置合成碰撞参数 |
| `setCollisionLevel()` | 设置碰撞检测级别 |

### 阻抗控制
| 函数 | 说明 |
|------|------|
| `setJointImpeda()` | 设置关节阻抗 |
| `getJointImpeda()` | 获取关节阻抗 |
| `setCartImpeda()` | 设置笛卡尔阻抗 |
| `getCartImpeda()` | 获取笛卡尔阻抗 |
| `setCartImpedanceCoordinateType()` | 设置笛卡尔阻抗坐标类型 |
| `getCartImpedanceCoordinateType()` | 获取笛卡尔阻抗坐标类型 |
| `setJointLockedInCartImpedanceMode()` | 设置关节锁定状态 |
| `getJointLockedInCartImpedanceMode()` | 获取关节锁定状态 |

### 救援模式
| 函数 | 说明 |
|------|------|
| `enterRescueMode()` | 进入救援模式 |
| `leaveRescueMode()` | 离开救援模式 |
| `switchRescueMode()` | 切换救援模式 |

### 错误处理与恢复
| 函数 | 说明 |
|------|------|
| `cleanErrorInfo()` | 清除错误信息 |
| `resume()` | 恢复运行 |

### 程序控制
| 函数 | 说明 |
|------|------|
| `runProgram()` | 运行程序 |
| `stopProgram()` | 停止程序 |
| `pauseProgram()` | 暂停程序 |
| `resumeProgram()` | 恢复程序 |
| `stopAllProgram()` | 停止所有程序 |

### 参数设置
| 函数 | 说明 |
|------|------|
| `setVariableValue()` | 设置变量值 |
| `getVariableValue()` | 获取变量值 |
| `setJointsPositionRange()` | 设置关节位置范围 |
| `setMaxJointsVel()` | 设置最大关节速度 |
| `setMaxJointsAcc()` | 设置最大关节加速度 |
| `setMaxCartTranslationVel()` | 设置最大笛卡尔平移速度 |
| `setMaxCartRotationVel()` | 设置最大笛卡尔旋转速度 |
| `setMaxCartTranslationAcc()` | 设置最大笛卡尔平移加速度 |
| `setMaxCartRotationAcc()` | 设置最大笛卡尔旋转加速度 |
| `setJointsSoftLimitRange()` | 设置关节软限制范围 |
| `setFunctionOptI4()` | 设置功能选项 |
| `setThresholdTorque()` | 设置阈值扭矩 |
| `getThresholdTorque()` | 获取阈值扭矩 |
| `setHeartbeatParam()` | 设置心跳参数 |
| `getHeartbeatParam()` | 获取心跳参数 |

### TCP设置
| 函数 | 说明 |
|------|------|
| `setDefaultActiveTcp()` | 设置默认活动TCP |
| `setDefaultActiveTcpPose()` | 设置默认活动TCP位姿 |
| `setActiveTcpPayload()` | 设置活动TCP负载 |
| `setDefaultToolTcpCoordinate()` | 设置默认工具TCP坐标 |
| `setDefaultWorkPieceTcpCoordinate()` | 设置默认工件坐标 |

### 路径点管理
| 函数 | 说明 |
|------|------|
| `setWayPoint()` | 设置路径点 |
| `addWayPoint()` | 添加路径点 |
| `deleteWayPoint()` | 删除路径点 |
| `getWayPoint()` | 获取路径点 |

### 重力补偿
| 函数 | 说明 |
|------|------|
| `getGravInfo()` | 获取重力信息 |
| `setGravInfo()` | 设置重力信息 |
| `getGravAxis()` | 获取重力轴 |
| `setGravAxis()` | 设置重力轴 |

### 速度设置
| 函数 | 说明 |
|------|------|
| `setVelocityPercentValue()` | 设置速度百分比值 |

### 扭矩接收
| 函数 | 说明 |
|------|------|
| `enableTorqueReceiver()` | 使能扭矩接收器 |
| `sendTorque_rt()` | 发送扭矩（实时） |

### 外部附加力
| 函数 | 说明 |
|------|------|
| `setExternalAppendTorCutoffFreq()` | 设置外部附加力截止频率 |

---

## 6. 其他API

包括IO控制、末端串口、数据存储等。

### IO控制
| 函数 | 说明 |
|------|------|
| `readDI()` | 读取数字输入 |
| `readDO()` | 读取数字输出 |
| `readAI()` | 读取模拟输入 |
| `readAO()` | 读取模拟输出 |
| `writeDO()` | 写入数字输出 |
| `writeAO()` | 写入模拟输出 |

### 总线通信
| 函数 | 说明 |
|------|------|
| `readBusCurrent()` | 读取总线电流 |
| `readBusVoltage()` | 读取总线电压 |

### 数据存储
| 函数 | 说明 |
|------|------|
| `dumpToUDisk()` | 转储到U盘 |
| `saveEnvironment()` | 保存环境 |

### 错误处理
| 函数 | 说明 |
|------|------|
| `requireHandlingError()` | 请求处理错误 |

### 自定义状态
| 函数 | 说明 |
|------|------|
| `customRobotState()` | 自定义机器人状态 |
| `getCustomRobotState()` | 获取自定义机器人状态 |

### TCP坐标查询
| 函数 | 说明 |
|------|------|
| `getTcpPosByTcpName()` | 根据TCP名称获取TCP位姿 |
| `getTcpPoseByWorkPieceName()` | 根据工件名称获取TCP位姿 |
| `getPayLoadByTcpName()` | 根据TCP名称获取负载 |
| `getDefaultTcpCoordinate()` | 获取默认TCP坐标 |
| `getDefaultWorkPieceCoordinate()` | 获取默认工件坐标 |
| `getActiveTcpPayload()` | 获取活动TCP负载 |
| `getDefaultActiveTcp()` | 获取默认活动TCP |
| `getDefaultActiveTcpPose()` | 获取默认活动TCP位姿 |

### AI模式
| 函数 | 说明 |
|------|------|
| `setAIMode()` | 设置AI模式 |

---

## 附录：快速查找

### 按功能查找

| 功能 | 推荐API |
|------|---------|
| 获取当前位置 | `getJointPos()` 或 `getTcpPos()` |
| 关节空间运动 | `moveJ()` |
| 笛卡尔空间运动 | `moveL()` |
| 伺服控制 | `servoJ()` / `servoL()` |
| 速度控制 | `speedJ()` / `speedL()` |
| 正向运动学 | `forward()` |
| 逆向运动学 | `inverse()` |
| 进入力控 | `enterForceMode()` |
| 释放抱闸 | `releaseBrake()` |
| 读取IO | `readDI()` / `readDO()` |

---

## 7. V3.4.0 新增

相对 V2.16.0 头文件新出现的声明。带 ROS 的项已接到 `diana_bringup`。`avoid_singular` 加在 `moveLToPose`、`moveLToTarget`、`moveLToPose_ex` 上，ROS 缺省为 `false`。

| 函数 | 说明 | ROS |
|------|------|-----|
| `powerOn` / `powerOnConfirmation` / `powerOff` | 功能安全控制箱上电请求、30 s 内确认、下电 | 是 |
| `setJointImpeda` / `getJointImpeda` / `setCartImpeda` / `getCartImpeda` | 阻尼比由单个值改为逐轴数组（关节 7、笛卡尔 6） | 是，空 `damping_ratios` 时仍按单个值广播 |
| `setAvoidSingular` / `getAvoidSingular` | 手动页奇异点避让开关 | 是 |
| `setSafetySpeedLimit` / `getSafetySpeedLimit` | 关节 7 维、笛卡尔 6 维安全速度 | 是 |
| `moveLToPose_ex` | 带关节锁定约束的直线运动 | 是 |
| `getTcp_with_Quaternions` | 四元数 TCP，长度 7，分量顺序手册未写 | 是 |
| `addTcpPose` / `setTcpPoseByTcpName` / `deleteTcpPoseByTcpName` / `switchTcpPoseByTcpName` | 按名称管理工具坐标系 | 是 |
| `setArmTypeWithIpAddr` / `getArmTypeByIpAddr` | `unknown` / `left` / `right` | 是 |
| `pauseTask` / `getPausePosition` | 暂停当前任务，读取暂停关节角 | 是 |
| `moveJToTargetWhenPause` / `moveJToPoseWhenPause` / `moveLToTargetWhenPause` / `moveLToPoseWhenPause` | 暂停期间运动。手册标为弧焊专用 | 是 |
| `initSrvV3` | 带用户指针的连接回调 | 否 |
| `addWayPointByPose` / `addWayPointByJoints` / `setWayPointByPose` / `setWayPointByJoints` | 路点库 | 否 |
| `modifyInterferenceZone` 及干涉区 IO / 开关 | 干涉区 | 否 |
| `delProcessNum` / `getProcessNumSetting` / `setProcessNumSetting` / `weave_start` / `weave_end` / `getArcRestartParameter` / `setArcRestartParameter` / `multipleArcing` | 弧焊摆动 | 否 |
| `getVelocityPercentValue` / `getInterpolaterCycleInterval` | 速度百分比、插补周期 | 否 |
| `setPowerState` / `getPowerState` / `getSCUServerState` | 头文件标明不对客户开放 | 否 |
