#pragma once
#include <array>
#include <cstdint>
#include "app/app_messages.hpp"
#include "robotics/chassis/chassis_kinematics.hpp"
#if defined(MRLIB_APP_IMU_TASK)
#include "module/attitude/attitude.hpp"
#endif

// 本工程手写参数，不由生成器管理。长度统一使用米。
namespace app::params {
inline constexpr uint32_t kChassisPeriodMs = 1;
inline constexpr uint32_t kMotorFeedbackTimeoutMs = 20;
inline constexpr uint32_t kChassisStackBytes = 4096;

// 命令中心示例参数；拨杆映射策略在 SelectChassisMode 回调中。
inline constexpr uint32_t kRemoteTimeoutMs = 100;
inline constexpr uint32_t kNucTimeoutMs = 100;
inline constexpr float kRemoteDeadzone = 0.05f;
inline constexpr float kRemoteMaxVxMps = 1.5f;
inline constexpr float kRemoteMaxVyMps = 1.5f;
inline constexpr float kRemoteMaxWzRadS = 4.0f;
inline constexpr float kMaxChassisVxMps = 2.0f;
inline constexpr float kMaxChassisVyMps = 2.0f;
inline constexpr float kMaxChassisWzRadS = 6.0f;
// 展示同一输入在不同手动模式下映射到不同字段；模板未装配台阶机构。
inline constexpr float kStairTargetRateMaxRadS = 8.0f;
inline constexpr float kTrackMaxSpeedRadS = 15.0f;
inline constexpr RemoteSwitch kRemoteArmPosition = RemoteSwitch::kUp;
inline constexpr RemoteSwitch kRemoteEnablePositionA = RemoteSwitch::kMiddle;
inline constexpr RemoteSwitch kRemoteEnablePositionB = RemoteSwitch::kDown;

// 固定顺序：右前、左前、左后、右后。
inline constexpr std::array<uint16_t, 4> kWheelFeedbackIds{0x201, 0x202, 0x203, 0x204};
inline constexpr float kWheelDiameterM = 0.18f;
inline constexpr float kWheelRadiusM = kWheelDiameterM / 2.0f;
inline constexpr float kFrontRearDistanceM = 0.60f;
inline constexpr float kLeftRightDistanceM = 0.50f;
// 库接口使用半轮距，勿直接传入上面的完整中心距。
inline constexpr mr::robotics::chassis::ChassisKinematicsConfig kKinematics{
    mr::robotics::chassis::ChassisModel::kMecanum,
    {kFrontRearDistanceM / 2.0f, kLeftRightDistanceM / 2.0f}};

// M3508 自带的 3591/187 减速比在库的 traits 中，不在这里重复乘入。
inline constexpr float kExternalRatio = 1.0f;
// 安装方向尚未校验；当前保留各电机原始正方向，仅观察单轮反馈。
// 麦轮模型本身已有左右轮符号约定，不能简单把右侧全部设为反转。
inline constexpr std::array<bool, 4> kWheelReverse{false, false, false, false};
inline constexpr bool kWheelDirectionsConfirmed = false;

static_assert(kWheelRadiusM > 0 && kFrontRearDistanceM > 0 && kLeftRightDistanceM > 0);
static_assert(kChassisPeriodMs > 0 && kMotorFeedbackTimeoutMs > 0);
// CMake 在板级目标统一定义功能宏，独立复制 app 时可在包含本文件前定义。
#if defined(MRLIB_APP_REMOTE_TASK)
namespace remote {
inline constexpr uint32_t kStackBytes = 2048;
inline constexpr uint32_t kDmaTimeoutMs = 20;
inline constexpr uint32_t kOfflineRetryTicks = 1;  // 示例工程 RTOS tick 为 1 ms。
static_assert(kStackBytes > 0 && kStackBytes % 8u == 0);
}  // namespace remote
#endif

#if defined(MRLIB_APP_IMU_TASK)
namespace imu {
inline constexpr auto kAlgorithm = mr::module::attitude::Algorithm::kQuaternionEkf;
// BMI088 sensor-frame bias, measured while stationary.
inline constexpr MrVector3 kSavedGyroBiasRadS{0.0f, 0.0f, 0.0f};
inline constexpr uint32_t kCalibrationSamples = 1500;
inline constexpr uint32_t kCalibrationTimeoutMs = 15000;
inline constexpr float kStationaryGyroMaxRadS = 0.08f;
inline constexpr float kStationaryAccelToleranceMps2 = 1.5f;
inline constexpr float kGravityMps2 = 9.80665f;
inline constexpr uint32_t kReadWaitTicks = 10;  // 本示例 RTOS tick 为 1 ms。
inline constexpr uint32_t kStackBytes = 6144;  // QEKF 临时矩阵及中断上下文留量。
// Sensor coordinates to the robot/gimbal frame; update for the physical mounting.
inline constexpr std::array<std::array<float, 3>, 3> kRotateImu{{
    std::array<float, 3>{{0.0f, -1.0f, 0.0f}},
    std::array<float, 3>{{-1.0f, 0.0f, 0.0f}},
    std::array<float, 3>{{0.0f, 0.0f, -1.0f}}}};
static_assert(kCalibrationSamples > 0 && kStackBytes % 8u == 0);
}  // namespace imu
#endif

#if defined(MRLIB_APP_GIMBAL_TASK)
namespace gimbal {
inline constexpr uint32_t kPeriodUs = 2000;
inline constexpr uint32_t kCommandTimeoutMs = 100, kImuTimeoutMs = 20;
inline constexpr float kYawZeroRad = 0, kPitchRateRadS = 0.8f;
inline constexpr float kPitchMinRad = -0.4f, kPitchMaxRad = 0.4f;
inline constexpr bool kAllowProbe = false;  // 确认接线、ID 和 MIT 量程后再启用空闲探测。
struct Axis { uint16_t master_id, can_id; bool reverse; float ratio, kp, kd; };
inline constexpr Axis kYaw{0x11, 1, false, 1.0f, 4.0f, 0.2f};
inline constexpr Axis kPitch{0x12, 2, false, 1.0f, 4.0f, 0.2f};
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
