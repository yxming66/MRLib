#pragma once
#include <array>
#include <cstdint>
#include "app/app_messages.hpp"

#if defined(MRLIB_APP_CHASSIS_TASK)
#include "component/pid.h"
#include "device/motor/packages/controller/motor_controller_config.hpp"
#include "robotics/chassis/chassis_kinematics.hpp"
#endif
#if defined(MRLIB_APP_IMU_TASK)
#include "module/attitude/attitude.hpp"
#endif
#if defined(MRLIB_APP_GIMBAL_TASK)
#include "component/pid.h"
#endif

// 手工维护的机器人参数。单位使用 SI；真实项目必须按机构和电机逐项核对。
namespace app::params {
// 多个模块共用的电机反馈新鲜度窗口。
inline constexpr uint32_t kMotorFeedbackTimeoutMs = 20;  // 电机反馈超时时间（ms）

#if defined(MRLIB_APP_CHASSIS_TASK)
namespace chassis {
inline constexpr uint32_t kChassisPeriodMs = 1;  // 底盘控制周期（ms）
inline constexpr uint32_t kChassisStackBytes = 4096;  // 底盘任务栈容量（字节）
inline constexpr uint32_t kFeedbackTimeoutMs = kMotorFeedbackTimeoutMs;  // 电机反馈超时时间（ms）
inline constexpr uint32_t kRemoteTimeoutMs = 100;  // 遥控输入超时时间（ms）
inline constexpr uint32_t kNucTimeoutMs = 100;  // 上位机指令有效期（ms）
inline constexpr float kRemoteDeadzone = 0.05f;  // 摇杆归一化死区，绝对值不超过此值视为回中
inline constexpr float kRemoteMaxVxMps = 1.5f;  // 满杆时 X 方向速度（m/s）
inline constexpr float kRemoteMaxVyMps = 1.5f;  // 满杆时 Y 方向速度（m/s）
inline constexpr float kRemoteMaxWzRadS = 4.0f;  // 满杆时偏航角速度（rad/s）
inline constexpr float kMaxChassisVxMps = 2.0f;  // 底盘 X 方向速度上限（m/s）
inline constexpr float kMaxChassisVyMps = 2.0f;  // 底盘 Y 方向速度上限（m/s）
inline constexpr float kMaxChassisWzRadS = 6.0f;  // 底盘偏航角速度上限（rad/s）
inline constexpr RemoteSwitch kRemoteArmPosition = RemoteSwitch::kUp;  // 遥控布防档位
inline constexpr RemoteSwitch kRemoteEnablePositionA = RemoteSwitch::kMiddle;  // 允许使能的第一档位
inline constexpr RemoteSwitch kRemoteEnablePositionB = RemoteSwitch::kDown;  // 允许使能的第二档位

// 麦轮参数示例：轮序为右前、左前、左后、右后；距离使用整车几何中心距。
inline constexpr std::array<uint16_t, 4> kWheelFeedbackIds{0x201, 0x202, 0x203, 0x204};  // 各轮反馈帧的 CAN 标识符
inline constexpr float kWheelDiameterM = 0.18f;  // 车轮直径（m）
inline constexpr float kWheelRadiusM = kWheelDiameterM / 2.0f;  // 车轮半径，用于轮速与线速度换算（m）
inline constexpr float kFrontRearDistanceM = 0.60f;  // 前后轮中心距（m）
inline constexpr float kLeftRightDistanceM = 0.50f;  // 左右轮中心距（m）
inline constexpr mr::robotics::chassis::ChassisKinematicsConfig kKinematics{  // 底盘运动学模型与几何参数
    mr::robotics::chassis::ChassisModel::kMecanum,  // 选用麦克纳姆轮布局
    {kFrontRearDistanceM / 2.0f, kLeftRightDistanceM / 2.0f}};  // 半轴距、半轮距（m）
// M3508 内置减速比由 motor traits 处理；这里只填额外传动比。
inline constexpr float kExternalRatio = 1.0f;  // 电机输出轴转角与负载转角之比
inline constexpr std::array<bool, 4> kWheelReverse{false, false, false, false};  // 各轮是否反转，与反馈编号顺序一致
inline constexpr bool kWheelDirectionsConfirmed = false;  // 记录各轮正方向是否已实车确认
inline constexpr float kMaxWheelSpeedMps = 20.0f;  // 轮缘线速度上限（m/s）
inline constexpr float kWheelVelocityKp = 5.0f;  // 轮速环比例增益
inline constexpr float kWheelVelocityKi = 0.0f;  // 轮速环积分增益
inline constexpr float kWheelVelocityKd = 0.0f;  // 轮速环微分增益
inline constexpr float kWheelTorqueLimitNm = 6.0f;  // 单轮力矩限幅（N·m）
inline constexpr KPID_Params_t kWheelVelocityPid{  // 车轮速度环参数
    1.0f, kWheelVelocityKp, kWheelVelocityKi, kWheelVelocityKd,  // 总增益、比例、积分、微分
    0.0f, kWheelTorqueLimitNm, 0.0f, 0.0f};  // 积分状态限幅、输出限幅、微分滤波频率（Hz）、误差周期
inline constexpr mr::motor::MotorControllerConfig kWheelControllerConfig{  // 车轮控制器配置
    &kWheelVelocityPid, nullptr,  // 速度环参数、位置环参数（空表示不用）
    1000.0f / static_cast<float>(kChassisPeriodMs), 0.0f, 0.0f};  // 采样频率、反馈和输出滤波截止频率（Hz）

// CmdCenter 示例用这些字段展示“台阶机构”和履带的另一组输入映射。
// 纯麦轮底盘可以删掉；实际机构需在自己的 assembly/task 中实现。
inline constexpr float kStairTargetRateMaxRadS = 8.0f;  // 登阶机构目标角变化率上限（rad/s）
inline constexpr float kTrackMaxSpeedRadS = 15.0f;  // 履带角速度上限（rad/s）
static_assert(kWheelRadiusM > 0 && kFrontRearDistanceM > 0 && kLeftRightDistanceM > 0);
static_assert(kChassisPeriodMs > 0 && kFeedbackTimeoutMs > 0 && kChassisStackBytes % 8u == 0);
}  // namespace chassis

// 工程车履带与升降机构参数模板。只有板上确实装配这些机构时才保留并接入 app。
namespace chassis_aux {
inline constexpr uint32_t kTrackFeedbackTimeoutMs = 100;  // 履带电机反馈超时（ms）
inline constexpr uint32_t kDmFeedbackTimeoutMs = 100;  // 达妙电机反馈超时（ms）
inline constexpr uint32_t kCommandTimeoutMs = 100;  // 控制命令有效期（ms）
inline constexpr uint32_t kRemoteTimeoutMs = 100;  // 遥控输入超时时间（ms）
inline constexpr uint32_t kNucTimeoutMs = 100;  // 上位机指令有效期（ms）
inline constexpr std::array<uint16_t, 2> kTrackMotorIds{0x205, 0x206};  // 履带电机编号
inline constexpr std::array<bool, 2> kTrackMotorReverse{true, false};  // 各履带电机是否反转
inline constexpr uint16_t kMechanismTestMotorId = 0x207;  // 机构测试电机的 CAN 标识符
inline constexpr float kTrackVelocityMaxRadS = 15.0f;  // 履带角速度上限（rad/s）
inline constexpr float kTrackVelocityKp = 0.2f;  // 履带速度环比例增益
inline constexpr float kTrackVelocityKi = 0.0f;  // 履带速度环积分增益
inline constexpr float kTrackVelocityKd = 0.01f;  // 履带速度环微分增益
inline constexpr float kTrackTorqueLimitNm = 6.0f;  // 履带力矩上限（N·m）
inline constexpr float kStairTargetRateMaxRadS = 8.0f;  // 登阶机构目标角变化率上限（rad/s）
inline constexpr float kStairFrontPivotMinRad = 0.0f;  // 前摆臂角度下限（rad）
inline constexpr float kStairFrontPivotMaxRad = 6.20447111f;  // 前摆臂角度上限（rad）
inline constexpr float kStairRearSupportMinRad = 0.0f;  // 后支撑角度下限（rad）
inline constexpr float kStairRearSupportMaxRad = 5.87581253f;  // 后支撑角度上限（rad）
inline constexpr float kStairStartupTargetRad = 0.0f;  // 登阶机构启动目标角（rad）
inline constexpr float kStairPositionMaxSpeedRadS = 8.0f;  // 登阶机构位置控制速度上限（rad/s）
inline constexpr bool kStairFrontPivotReverse = true;  // 前摆臂电机是否反转
inline constexpr std::array<uint16_t, 2> kStairDmCanIds{0x03, 0x04};  // 登阶电机 CAN 标识符
inline constexpr std::array<uint16_t, 2> kStairDmMasterIds{0x13, 0x14};  // 登阶电机反馈主机标识符
inline constexpr KPID_Params_t kTrackVelocityPid{  // 履带速度环参数
    1.0f, kTrackVelocityKp, kTrackVelocityKi, kTrackVelocityKd,  // 总增益、比例、积分、微分
    0.0f, kTrackTorqueLimitNm, 0.0f, 0.0f};  // 积分状态限幅、输出限幅、微分滤波频率（Hz）、误差周期
inline constexpr mr::motor::MotorControllerConfig kTrackControllerConfig{  // 履带控制器配置
    &kTrackVelocityPid, nullptr,  // 速度环参数、位置环参数（空表示不用）
    1000.0f / static_cast<float>(chassis::kChassisPeriodMs), 0.0f, 0.0f};  // 采样频率、反馈和输出滤波截止频率（Hz）
inline constexpr KPID_Params_t kMechanismTestVelocityPid{  // 测试电机速度环参数
    1.0f, chassis::kWheelVelocityKp, chassis::kWheelVelocityKi,  // 总增益、比例、积分
    chassis::kWheelVelocityKd, 0.0f, chassis::kWheelTorqueLimitNm, 0.0f, 0.0f};  // 微分、积分限幅、输出限幅、微分滤波频率、误差周期
inline constexpr mr::motor::MotorControllerConfig kMechanismTestControllerConfig{  // 测试电机控制器配置
    &kMechanismTestVelocityPid, nullptr,  // 速度环参数、位置环参数（空表示不用）
    1000.0f / static_cast<float>(chassis::kChassisPeriodMs), 0.0f, 0.0f};  // 采样频率、反馈和输出滤波截止频率（Hz）
}  // namespace chassis_aux
#endif

#if defined(MRLIB_APP_REMOTE_TASK)
namespace remote {
inline constexpr uint32_t kStackBytes = 2048;  // 遥控任务栈容量（字节）
inline constexpr uint32_t kDmaTimeoutMs = 20;  // 遥控串口 DMA 接收超时（ms）
inline constexpr uint32_t kOfflineRetryTicks = 1;  // 遥控离线后重试间隔（系统节拍）
static_assert(kStackBytes > 0 && kStackBytes % 8u == 0);
}  // namespace remote
#endif

#if defined(MRLIB_APP_IMU_TASK)
namespace imu {
inline constexpr auto kAlgorithm = mr::module::attitude::Algorithm::kQuaternionEkf;  // 姿态解算算法选择
// BMI088 传感器坐标系下静止标定得到的陀螺仪零偏，单位 rad/s。
inline constexpr MrVector3 kSavedGyroBiasRadS{0.0f, 0.0f, 0.0f};  // 传感器 XYZ 三轴的陀螺仪零偏（rad/s）
inline constexpr uint32_t kCalibrationSamples = 1500;  // 陀螺仪静止标定所需样本数
inline constexpr uint32_t kCalibrationTimeoutMs = 15000;  // 静止标定最长等待时间（ms）
inline constexpr float kStationaryGyroMaxRadS = 0.08f;  // 标定时允许的最大角速度（rad/s）
inline constexpr float kStationaryAccelToleranceMps2 = 1.5f;  // 静止时加速度模长与重力的允许偏差（m/s²）
inline constexpr float kGravityMps2 = 9.80665f;  // 重力加速度大小（m/s²）
inline constexpr uint32_t kReadWaitTicks = 10;  // 等待惯性传感器数据的时限（系统节拍）
inline constexpr uint32_t kStackBytes = 6144;  // 惯性测量任务栈容量（字节）
// 传感器坐标到机器人/云台坐标的旋转矩阵；按实际安装方向修改。
inline constexpr std::array<std::array<float, 3>, 3> kRotateImu{{  // 传感器坐标到机体坐标的旋转矩阵
    std::array<float, 3>{{0.0f, -1.0f, 0.0f}},  // 机体 X 轴在传感器 XYZ 上的投影系数
    std::array<float, 3>{{-1.0f, 0.0f, 0.0f}},  // 机体 Y 轴在传感器 XYZ 上的投影系数
    std::array<float, 3>{{0.0f, 0.0f, -1.0f}}}};  // 机体 Z 轴在传感器 XYZ 上的投影系数
static_assert(kCalibrationSamples > 0 && kStackBytes % 8u == 0);
}  // namespace imu
#endif

#if defined(MRLIB_APP_GIMBAL_TASK)
namespace gimbal {
  // 两轴云台可选遥控与本地 IMU 模式的公共参数。
  inline constexpr uint32_t kStackBytes = 4096;  // 云台任务栈容量（字节）
  inline constexpr uint32_t kFeedbackTimeoutMs = 100;  // 电机反馈超时时间（ms）
  inline constexpr uint32_t kStartupFeedbackTimeoutMs = 1000;  // 启动时等待电机反馈的时限（ms）
  inline constexpr uint32_t kEnableRetryMs = 20;  // 电机使能失败后的重试间隔（ms）
  inline constexpr uint32_t kRemoteTimeoutMs = 100;  // 遥控输入超时时间（ms）
  inline constexpr float kRemoteDeadzone = 0.05f;  // 摇杆归一化死区，绝对值不超过此值视为回中
  inline constexpr RemoteSwitch kEncoderModeSwitch = RemoteSwitch::kMiddle;  // 编码器模式拨杆档位
  inline constexpr RemoteSwitch kImuModeSwitch = RemoteSwitch::kDown;  // 惯性反馈模式拨杆档位
  inline constexpr RemoteSwitch kMotorEnableSwitch = RemoteSwitch::kMiddle;  // 电机使能拨杆档位
  inline constexpr float kYawRateRadS = 2.0f;  // 偏航目标角速度（rad/s）
  inline constexpr float kManualPitchRateRadS = 1.0f;  // 手动俯仰目标角速度（rad/s）
  inline constexpr float kImuYawOuterGain = 1.0f;  // 惯性反馈偏航外环增益
  inline constexpr float kImuPitchOuterGain = 1.0f;  // 惯性反馈俯仰外环增益
// 当前 gimbal_task.cpp 实现的是两轴 yaw-pitch DM 云台。
inline constexpr uint32_t kPeriodUs = 2000;  // 云台控制周期（μs）
inline constexpr uint32_t kCommandTimeoutMs = 100;  // 控制命令有效期（ms）
inline constexpr uint32_t kImuTimeoutMs = 20;  // 姿态有效期（ms）
inline constexpr float kYawZeroRad = 0.0f;  // 偏航零位偏移（rad）
inline constexpr float kPitchRateRadS = 0.8f;  // 俯仰目标角速度（rad/s）
inline constexpr float kPitchMinRad = -0.4f;  // 俯仰下限（rad）
inline constexpr float kPitchMaxRad = 0.4f;  // 俯仰上限（rad）
inline constexpr bool kAllowProbe = false;  // 确认 ID、量程和机械安全后再启用空闲探测。
struct Axis { uint16_t master_id, can_id; bool reverse; float ratio, kp, kd; };  // 主机编号、电机编号、方向、减速比、位置增益、阻尼
inline constexpr Axis kYaw{0x11, 1, false, 1.0f, 4.0f, 0.2f};  // 偏航轴电机配置
inline constexpr Axis kPitch{0x12, 2, false, 1.0f, 4.0f, 0.2f};  // 俯仰轴电机配置

// 可选 Yaw-Pitch-Pitch 配置：由对应的三轴 assembly/task 使用，不属于上面的双轴任务。
namespace yaw_pitch_pitch {
inline constexpr uint32_t kPeriodMs = 2;  // 三轴云台控制周期（ms）
inline constexpr uint32_t kStackBytes = 4096;  // 三轴云台任务栈容量（字节）
inline constexpr uint32_t kFeedbackTimeoutMs = 200;  // 电机反馈超时时间（ms）
inline constexpr uint32_t kCommandTimeoutMs = 200;  // 控制命令有效期（ms）
inline constexpr uint32_t kEnableRetryMs = 20;  // 电机使能失败后的重试间隔（ms）
inline constexpr uint32_t kRemoteTimeoutMs = 200;  // 遥控输入超时时间（ms）
inline constexpr uint32_t kImuFeedbackTimeoutMs = 100;  // 姿态反馈有效期（ms）
inline constexpr float kRemoteDeadzone = 0.08f;  // 摇杆归一化死区，绝对值不超过此值视为回中
inline constexpr float kWheelPostureThreshold = 0.6f;  // 拨轮切换高低姿态的归一化阈值
inline constexpr std::array<float, 3> kManualTargetRateRadS{{9.0f, 3.5f, 4.0f}};  // 偏航、一级俯仰、二级俯仰的手动目标角速度（rad/s）
inline constexpr float kWorldYawCorrectionGain = 5.0f;  // 世界系偏航误差修正增益
inline constexpr float kWorldPitchCorrectionGain = 5.0f;  // 世界系俯仰误差修正增益
struct MotorAddress { uint16_t can_id; uint16_t master_id; bool reverse; float external_ratio; };  // 电机编号、反馈主机编号、是否反转、外部减速比
inline constexpr std::array<MotorAddress, 3> kMotors{{  // 三轴电机地址及传动配置
    {0x03, 0x13, false, 1.0f}, {0x02, 0x12, true, 1.0f}, {0x01, 0x11, true, 1.0f}}};  // 依次为偏航、一级俯仰、二级俯仰
struct Gains { float kp; float kd; };  // 位置比例增益、速度阻尼
struct Limits { float min_rad; float max_rad; bool cyclic; };  // 角度下限、上限（rad）、是否环绕
inline constexpr std::array<Gains, 3> kMitGains{{{80.0f, 3.0f}, {60.0f, 2.0f}, {40.0f, 1.2f}}};  // 偏航、一级俯仰、二级俯仰的 MIT 增益
inline constexpr std::array<Limits, 3> kLimits{{  // 三轴角度范围与环绕设置
    {-3.14159265f, 3.14159265f, true}, {-0.02f, 1.5707963f, false},  // 偏航、一级俯仰限位
    {-0.05f, 1.5707963f, false}}};  // 二级俯仰限位
inline constexpr float kMitPositionRangeRad = 12.56637f;  // MIT 位置编码的单侧量程（rad）
inline constexpr float kMitVelocityRangeRadS = 30.0f;  // MIT 速度编码的单侧量程（rad/s）
inline constexpr float kMitTorqueRangeNm = 10.0f;  // MIT 力矩编码的单侧量程（N·m）
inline constexpr bool kUseNucTrajectory = true;  // false 时仅用 NUC 目标角作为 MIT 位置目标。
inline constexpr float kLowFirePitch1Rad = 0.35f;  // 低位姿态的一级俯仰目标角（rad）
inline constexpr float kHighFirePitch1Rad = 1.05f;  // 高位姿态的一级俯仰目标角（rad）
inline constexpr float kTransitionJointSpeedRadS = 4.0f;  // 切换姿态时关节目标角速度（rad/s）
inline constexpr float kPositionToleranceRad = 0.2f;  // 姿态到位的角度容差（rad）
inline constexpr float kSettleTimeS = 0.1f;  // 到位后确认姿态稳定的时间（s）
}  // namespace yaw_pitch_pitch

// 可选编码器辅助电机配置：供工程车云台上的三台 M2006 速度/位置闭环使用。
namespace encoder_aux {
inline constexpr std::array<uint16_t, 3> kFeedbackIds{{0x201, 0x202, 0x203}};  // 各电机 CAN 反馈标识符
inline constexpr std::array<bool, 3> kReverse{{false, false, false}};  // 各电机是否反转
inline constexpr std::array<float, 3> kExternalRatio{{1.0f, 1.0f, 1.0f}};  // 各电机外部减速比
inline constexpr float kVelocityMaxRadS = 12.0f;  // 电机角速度上限（rad/s）
inline constexpr float kJoystickDeadzone = 0.05f;  // 归一化摇杆死区
inline constexpr float kSampleHz = 500.0f;  // 控制器采样频率（Hz）
inline constexpr std::array<KPID_Params_t, 3> kVelocityPid{{  // 速度环参数：总增益、P、I、D、积分限幅、输出限幅、微分截止频率、误差周期
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f},  // 第1台电机的速度环参数
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f},  // 第2台电机的速度环参数
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f}}};  // 第3台电机的速度环参数
inline constexpr std::array<KPID_Params_t, 3> kPositionPid{{  // 位置环参数：总增益、P、I、D、积分限幅、输出限幅、微分截止频率、误差周期
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f},  // 第1台电机的位置环参数
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f},  // 第2台电机的位置环参数
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f}}};  // 第3台电机的位置环参数
}  // namespace encoder_aux
}  // namespace gimbal
#endif

#if defined(MRLIB_APP_SHOOT_TASK)
namespace shoot {
inline constexpr uint32_t kPeriodMs = 1;  // 发射机构控制周期（ms）
inline constexpr uint32_t kStackBytes = 4096;  // 发射任务栈容量（字节）
inline constexpr uint32_t kFeedbackTimeoutMs = 20;  // 电机反馈超时时间（ms）
inline constexpr uint32_t kCommandTimeoutMs = 100;  // 控制命令有效期（ms）
inline constexpr uint32_t kHeatDataTimeoutMs = 500;  // 热量数据有效期（ms）
inline constexpr uint16_t kFrictionLeftCanId = 0x201;  // 左摩擦轮电机标识符
inline constexpr uint16_t kFrictionRightCanId = 0x202;  // 右摩擦轮电机标识符
inline constexpr uint16_t kTriggerCanId = 0x203;  // 拨弹电机标识符
inline constexpr bool kFrictionLeftReverse = true;  // 左摩擦轮是否反转
inline constexpr bool kFrictionRightReverse = false;  // 右摩擦轮是否反转
inline constexpr bool kTriggerReverse = false;  // 拨弹电机是否反转
inline constexpr std::array<float, 2> kFrictionTargetRpm{{4000.0f, 4000.0f}};  // 各摩擦轮目标转速（转/分）
inline constexpr float kFrictionInputCutoffHz = 30.0f;  // 摩擦轮输入滤波截止频率（Hz）
inline constexpr float kFrictionOutputCutoffHz = 30.0f;  // 摩擦轮输出滤波截止频率（Hz）
inline constexpr float kFrictionPidP = 0.00252848f;  // 摩擦轮速度环比例增益
inline constexpr float kFrictionPidI = 0.00025685f;  // 摩擦轮速度环积分增益
inline constexpr float kFrictionPidIntegralLimitNm = 1.2f;  // 摩擦轮积分力矩限幅（N·m）
inline constexpr float kFrictionPidOutputLimitNm = 5.4f;  // 摩擦轮输出力矩限幅（N·m）
inline constexpr uint32_t kTriggerTeethPerRevolution = 5;  // 拨弹轮每转齿数，用于换算单发步进角
inline constexpr float kTriggerMaxVelocityRadS = 10.0f;  // 拨弹轮角速度上限（rad/s）
inline constexpr float kTriggerPositionCutoffHz = 30.0f;  // 拨弹位置滤波截止频率（Hz）
inline constexpr float kTriggerVelocityCutoffHz = 30.0f;  // 拨弹速度滤波截止频率（Hz）
inline constexpr float kTriggerOutputCutoffHz = 30.0f;  // 拨弹输出滤波截止频率（Hz）
inline constexpr float kTriggerPositionPidP = 15.0f;  // 拨弹位置环比例增益
inline constexpr float kTriggerVelocityPidP = 0.16f;  // 拨弹速度环比例增益
inline constexpr float kTriggerVelocityPidI = 0.05f;  // 拨弹速度环积分增益
inline constexpr float kTriggerVelocityPidIntegralLimitNm = 0.3f;  // 拨弹速度环积分力矩限幅（N·m）
inline constexpr float kShotFrequencyHz = 15.0f;  // 连续发射目标频率（Hz）
inline constexpr uint32_t kBurstShots = 3;  // 每次点射的发数
inline constexpr float kFrictionReadyRatio = 0.95f;  // 摩擦轮就绪所需的目标转速比例
inline constexpr float kShotDetectVelocityDropRpm = 100.86f;  // 识别发射时的摩擦轮转速跌落阈值（转/分）
inline constexpr float kShotDetectSuspectedTimeS = 0.0005f;  // 疑似发射的判定时间（s）
inline constexpr bool kHeatControlEnabled = false;  // 是否启用热量控制
inline constexpr float kHeatMaximumFrequencyHz = 3.0f;  // 热量控制的最高发射频率（Hz）
inline constexpr float kHeatWarnThreshold = 0.70f;  // 热量余量预警比例
inline constexpr float kHeatSaturationThreshold = 0.40f;  // 热量余量进入限频区的比例
inline constexpr float kHeatStopThreshold = 0.08f;  // 热量余量触发停发的比例
inline constexpr float kHeatReserveShots = 0.0f;  // 预留热量折算的发数
static_assert(kPeriodMs > 0 && kStackBytes % 8u == 0);
}  // namespace shoot
#endif

}  // namespace app::params
