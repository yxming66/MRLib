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
inline constexpr uint32_t kMotorFeedbackTimeoutMs = 20;

#if defined(MRLIB_APP_CHASSIS_TASK)
namespace chassis {
inline constexpr uint32_t kChassisPeriodMs = 1;
inline constexpr uint32_t kChassisStackBytes = 4096;
inline constexpr uint32_t kFeedbackTimeoutMs = kMotorFeedbackTimeoutMs;
inline constexpr uint32_t kRemoteTimeoutMs = 100;
inline constexpr uint32_t kNucTimeoutMs = 100;
inline constexpr float kRemoteDeadzone = 0.05f;
inline constexpr float kRemoteMaxVxMps = 1.5f;
inline constexpr float kRemoteMaxVyMps = 1.5f;
inline constexpr float kRemoteMaxWzRadS = 4.0f;
inline constexpr float kMaxChassisVxMps = 2.0f;
inline constexpr float kMaxChassisVyMps = 2.0f;
inline constexpr float kMaxChassisWzRadS = 6.0f;
inline constexpr RemoteSwitch kRemoteArmPosition = RemoteSwitch::kUp;
inline constexpr RemoteSwitch kRemoteEnablePositionA = RemoteSwitch::kMiddle;
inline constexpr RemoteSwitch kRemoteEnablePositionB = RemoteSwitch::kDown;

// 麦轮参数示例：轮序为右前、左前、左后、右后；距离使用整车几何中心距。
inline constexpr std::array<uint16_t, 4> kWheelFeedbackIds{0x201, 0x202, 0x203, 0x204};
inline constexpr float kWheelDiameterM = 0.18f;
inline constexpr float kWheelRadiusM = kWheelDiameterM / 2.0f;
inline constexpr float kFrontRearDistanceM = 0.60f;
inline constexpr float kLeftRightDistanceM = 0.50f;
inline constexpr mr::robotics::chassis::ChassisKinematicsConfig kKinematics{
    mr::robotics::chassis::ChassisModel::kMecanum,
    {kFrontRearDistanceM / 2.0f, kLeftRightDistanceM / 2.0f}};
// M3508 内置减速比由 motor traits 处理；这里只填额外传动比。
inline constexpr float kExternalRatio = 1.0f;
inline constexpr std::array<bool, 4> kWheelReverse{false, false, false, false};
inline constexpr bool kWheelDirectionsConfirmed = false;
inline constexpr float kMaxWheelSpeedMps = 20.0f;
inline constexpr float kWheelVelocityKp = 5.0f;
inline constexpr float kWheelVelocityKi = 0.0f;
inline constexpr float kWheelVelocityKd = 0.0f;
inline constexpr float kWheelTorqueLimitNm = 6.0f;
inline constexpr KPID_Params_t kWheelVelocityPid{
    1.0f, kWheelVelocityKp, kWheelVelocityKi, kWheelVelocityKd,
    0.0f, kWheelTorqueLimitNm, 0.0f, 0.0f};
inline constexpr mr::motor::MotorControllerConfig kWheelControllerConfig{
    &kWheelVelocityPid, nullptr,
    1000.0f / static_cast<float>(kChassisPeriodMs), 0.0f, 0.0f};

// CmdCenter 示例用这些字段展示“台阶机构”和履带的另一组输入映射。
// 纯麦轮底盘可以删掉；实际机构需在自己的 assembly/task 中实现。
inline constexpr float kStairTargetRateMaxRadS = 8.0f;
inline constexpr float kTrackMaxSpeedRadS = 15.0f;
static_assert(kWheelRadiusM > 0 && kFrontRearDistanceM > 0 && kLeftRightDistanceM > 0);
static_assert(kChassisPeriodMs > 0 && kFeedbackTimeoutMs > 0 && kChassisStackBytes % 8u == 0);
}  // namespace chassis

// 工程车履带与升降机构参数模板。只有板上确实装配这些机构时才保留并接入 app。
namespace chassis_aux {
inline constexpr uint32_t kTrackFeedbackTimeoutMs = 100;
inline constexpr uint32_t kDmFeedbackTimeoutMs = 100;
inline constexpr uint32_t kCommandTimeoutMs = 100;
inline constexpr uint32_t kRemoteTimeoutMs = 100;
inline constexpr uint32_t kNucTimeoutMs = 100;
inline constexpr std::array<uint16_t, 2> kTrackMotorIds{0x205, 0x206};
inline constexpr std::array<bool, 2> kTrackMotorReverse{true, false};
inline constexpr uint16_t kMechanismTestMotorId = 0x207;
inline constexpr float kTrackVelocityMaxRadS = 15.0f;
inline constexpr float kTrackVelocityKp = 0.2f;
inline constexpr float kTrackVelocityKi = 0.0f;
inline constexpr float kTrackVelocityKd = 0.01f;
inline constexpr float kTrackTorqueLimitNm = 6.0f;
inline constexpr float kStairTargetRateMaxRadS = 8.0f;
inline constexpr float kStairFrontPivotMinRad = 0.0f;
inline constexpr float kStairFrontPivotMaxRad = 6.20447111f;
inline constexpr float kStairRearSupportMinRad = 0.0f;
inline constexpr float kStairRearSupportMaxRad = 5.87581253f;
inline constexpr float kStairStartupTargetRad = 0.0f;
inline constexpr float kStairPositionMaxSpeedRadS = 8.0f;
inline constexpr bool kStairFrontPivotReverse = true;
inline constexpr std::array<uint16_t, 2> kStairDmCanIds{0x03, 0x04};
inline constexpr std::array<uint16_t, 2> kStairDmMasterIds{0x13, 0x14};
inline constexpr KPID_Params_t kTrackVelocityPid{
    1.0f, kTrackVelocityKp, kTrackVelocityKi, kTrackVelocityKd,
    0.0f, kTrackTorqueLimitNm, 0.0f, 0.0f};
inline constexpr mr::motor::MotorControllerConfig kTrackControllerConfig{
    &kTrackVelocityPid, nullptr,
    1000.0f / static_cast<float>(chassis::kChassisPeriodMs), 0.0f, 0.0f};
inline constexpr KPID_Params_t kMechanismTestVelocityPid{
    1.0f, chassis::kWheelVelocityKp, chassis::kWheelVelocityKi,
    chassis::kWheelVelocityKd, 0.0f, chassis::kWheelTorqueLimitNm, 0.0f, 0.0f};
inline constexpr mr::motor::MotorControllerConfig kMechanismTestControllerConfig{
    &kMechanismTestVelocityPid, nullptr,
    1000.0f / static_cast<float>(chassis::kChassisPeriodMs), 0.0f, 0.0f};
}  // namespace chassis_aux
#endif

#if defined(MRLIB_APP_REMOTE_TASK)
namespace remote {
inline constexpr uint32_t kStackBytes = 2048;
inline constexpr uint32_t kDmaTimeoutMs = 20;
inline constexpr uint32_t kOfflineRetryTicks = 1;  // 示例 RTOS tick 为 1 ms。
static_assert(kStackBytes > 0 && kStackBytes % 8u == 0);
}  // namespace remote
#endif

#if defined(MRLIB_APP_IMU_TASK)
namespace imu {
inline constexpr auto kAlgorithm = mr::module::attitude::Algorithm::kQuaternionEkf;
// BMI088 传感器坐标系下静止标定得到的陀螺仪零偏，单位 rad/s。
inline constexpr MrVector3 kSavedGyroBiasRadS{0.0f, 0.0f, 0.0f};
inline constexpr uint32_t kCalibrationSamples = 1500;
inline constexpr uint32_t kCalibrationTimeoutMs = 15000;
inline constexpr float kStationaryGyroMaxRadS = 0.08f;
inline constexpr float kStationaryAccelToleranceMps2 = 1.5f;
inline constexpr float kGravityMps2 = 9.80665f;
inline constexpr uint32_t kReadWaitTicks = 10;  // 示例 RTOS tick 为 1 ms。
inline constexpr uint32_t kStackBytes = 6144;
// 传感器坐标到机器人/云台坐标的旋转矩阵；按实际安装方向修改。
inline constexpr std::array<std::array<float, 3>, 3> kRotateImu{{
    std::array<float, 3>{{0.0f, -1.0f, 0.0f}},
    std::array<float, 3>{{-1.0f, 0.0f, 0.0f}},
    std::array<float, 3>{{0.0f, 0.0f, -1.0f}}}};
static_assert(kCalibrationSamples > 0 && kStackBytes % 8u == 0);
}  // namespace imu
#endif

#if defined(MRLIB_APP_GIMBAL_TASK)
namespace gimbal {
  // 两轴云台可选遥控与本地 IMU 模式的公共参数。
  inline constexpr uint32_t kStackBytes = 4096;
  inline constexpr uint32_t kFeedbackTimeoutMs = 100;
  inline constexpr uint32_t kStartupFeedbackTimeoutMs = 1000;
  inline constexpr uint32_t kEnableRetryMs = 20;
  inline constexpr uint32_t kRemoteTimeoutMs = 100;
  inline constexpr float kRemoteDeadzone = 0.05f;
  inline constexpr RemoteSwitch kEncoderModeSwitch = RemoteSwitch::kMiddle;
  inline constexpr RemoteSwitch kImuModeSwitch = RemoteSwitch::kDown;
  inline constexpr RemoteSwitch kMotorEnableSwitch = RemoteSwitch::kMiddle;
  inline constexpr float kYawRateRadS = 2.0f;
  inline constexpr float kManualPitchRateRadS = 1.0f;
  inline constexpr float kImuYawOuterGain = 1.0f;
  inline constexpr float kImuPitchOuterGain = 1.0f;
// 当前 gimbal_task.cpp 实现的是两轴 yaw-pitch DM 云台。
inline constexpr uint32_t kPeriodUs = 2000;
inline constexpr uint32_t kCommandTimeoutMs = 100;
inline constexpr uint32_t kImuTimeoutMs = 20;
inline constexpr float kYawZeroRad = 0.0f;
inline constexpr float kPitchRateRadS = 0.8f;
inline constexpr float kPitchMinRad = -0.4f;
inline constexpr float kPitchMaxRad = 0.4f;
inline constexpr bool kAllowProbe = false;  // 确认 ID、量程和机械安全后再启用空闲探测。
struct Axis { uint16_t master_id, can_id; bool reverse; float ratio, kp, kd; };
inline constexpr Axis kYaw{0x11, 1, false, 1.0f, 4.0f, 0.2f};
inline constexpr Axis kPitch{0x12, 2, false, 1.0f, 4.0f, 0.2f};

// 可选 Yaw-Pitch-Pitch 配置：由对应的三轴 assembly/task 使用，不属于上面的双轴任务。
namespace yaw_pitch_pitch {
inline constexpr uint32_t kPeriodMs = 2;
inline constexpr uint32_t kStackBytes = 4096;
inline constexpr uint32_t kFeedbackTimeoutMs = 200;
inline constexpr uint32_t kCommandTimeoutMs = 200;
inline constexpr uint32_t kEnableRetryMs = 20;
inline constexpr uint32_t kRemoteTimeoutMs = 200;
inline constexpr uint32_t kImuFeedbackTimeoutMs = 100;
inline constexpr float kRemoteDeadzone = 0.08f;
inline constexpr float kWheelPostureThreshold = 0.6f;
inline constexpr std::array<float, 3> kManualTargetRateRadS{{9.0f, 3.5f, 4.0f}};
inline constexpr float kWorldYawCorrectionGain = 5.0f;
inline constexpr float kWorldPitchCorrectionGain = 5.0f;
struct MotorAddress { uint16_t can_id; uint16_t master_id; bool reverse; float external_ratio; };
inline constexpr std::array<MotorAddress, 3> kMotors{{
    {0x03, 0x13, false, 1.0f}, {0x02, 0x12, true, 1.0f}, {0x01, 0x11, true, 1.0f}}};
struct Gains { float kp; float kd; };
struct Limits { float min_rad; float max_rad; bool cyclic; };
inline constexpr std::array<Gains, 3> kMitGains{{{80.0f, 3.0f}, {60.0f, 2.0f}, {40.0f, 1.2f}}};
inline constexpr std::array<Limits, 3> kLimits{{
    {-3.14159265f, 3.14159265f, true}, {-0.02f, 1.5707963f, false},
    {-0.05f, 1.5707963f, false}}};
inline constexpr float kMitPositionRangeRad = 12.56637f;
inline constexpr float kMitVelocityRangeRadS = 30.0f;
inline constexpr float kMitTorqueRangeNm = 10.0f;
inline constexpr bool kUseNucTrajectory = true;  // false 时仅用 NUC 目标角作为 MIT 位置目标。
inline constexpr float kLowFirePitch1Rad = 0.35f;
inline constexpr float kHighFirePitch1Rad = 1.05f;
inline constexpr float kTransitionJointSpeedRadS = 4.0f;
inline constexpr float kPositionToleranceRad = 0.2f;
inline constexpr float kSettleTimeS = 0.1f;
}  // namespace yaw_pitch_pitch

// 可选编码器辅助电机配置：供工程车云台上的三台 M2006 速度/位置闭环使用。
namespace encoder_aux {
inline constexpr std::array<uint16_t, 3> kFeedbackIds{{0x201, 0x202, 0x203}};
inline constexpr std::array<bool, 3> kReverse{{false, false, false}};
inline constexpr std::array<float, 3> kExternalRatio{{1.0f, 1.0f, 1.0f}};
inline constexpr float kVelocityMaxRadS = 12.0f;
inline constexpr float kJoystickDeadzone = 0.05f;
inline constexpr float kSampleHz = 500.0f;
inline constexpr std::array<KPID_Params_t, 3> kVelocityPid{{
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f},
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f},
    {0.3f, 1.25f, 0.02f, 0.008f, 0.35f, 1.8f, 100.0f, 0.0f}}};
inline constexpr std::array<KPID_Params_t, 3> kPositionPid{{
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f},
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f},
    {1.0f, 60.0f, 0.0f, 0.0f, 0.0f, 30.0f, 80.0f, 0.0f}}};
}  // namespace encoder_aux
}  // namespace gimbal
#endif

#if defined(MRLIB_APP_SHOOT_TASK)
namespace shoot {
inline constexpr uint32_t kPeriodMs = 1;
inline constexpr uint32_t kStackBytes = 4096;
inline constexpr uint32_t kFeedbackTimeoutMs = 20;
inline constexpr uint32_t kCommandTimeoutMs = 100;
inline constexpr uint32_t kHeatDataTimeoutMs = 500;
inline constexpr uint16_t kFrictionLeftCanId = 0x201;
inline constexpr uint16_t kFrictionRightCanId = 0x202;
inline constexpr uint16_t kTriggerCanId = 0x203;
inline constexpr bool kFrictionLeftReverse = true;
inline constexpr bool kFrictionRightReverse = false;
inline constexpr bool kTriggerReverse = false;
inline constexpr std::array<float, 2> kFrictionTargetRpm{{4000.0f, 4000.0f}};
inline constexpr float kFrictionInputCutoffHz = 30.0f;
inline constexpr float kFrictionOutputCutoffHz = 30.0f;
inline constexpr float kFrictionPidP = 0.00252848f;
inline constexpr float kFrictionPidI = 0.00025685f;
inline constexpr float kFrictionPidIntegralLimitNm = 1.2f;
inline constexpr float kFrictionPidOutputLimitNm = 5.4f;
inline constexpr uint32_t kTriggerTeethPerRevolution = 5;
inline constexpr float kTriggerMaxVelocityRadS = 10.0f;
inline constexpr float kTriggerPositionCutoffHz = 30.0f;
inline constexpr float kTriggerVelocityCutoffHz = 30.0f;
inline constexpr float kTriggerOutputCutoffHz = 30.0f;
inline constexpr float kTriggerPositionPidP = 15.0f;
inline constexpr float kTriggerVelocityPidP = 0.16f;
inline constexpr float kTriggerVelocityPidI = 0.05f;
inline constexpr float kTriggerVelocityPidIntegralLimitNm = 0.3f;
inline constexpr float kShotFrequencyHz = 15.0f;
inline constexpr uint32_t kBurstShots = 3;
inline constexpr float kFrictionReadyRatio = 0.95f;
inline constexpr float kShotDetectVelocityDropRpm = 100.86f;
inline constexpr float kShotDetectSuspectedTimeS = 0.0005f;
inline constexpr bool kHeatControlEnabled = false;
inline constexpr float kHeatMaximumFrequencyHz = 3.0f;
inline constexpr float kHeatWarnThreshold = 0.70f;
inline constexpr float kHeatSaturationThreshold = 0.40f;
inline constexpr float kHeatStopThreshold = 0.08f;
inline constexpr float kHeatReserveShots = 0.0f;
static_assert(kPeriodMs > 0 && kStackBytes % 8u == 0);
}  // namespace shoot
#endif

}  // namespace app::params
