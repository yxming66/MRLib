#include "module/gimbal/gimbal.hpp"
#include "robotics/core/rotation.hpp"
#include "module/chassis/chassis.hpp"
#include "component/communication/mrlink/mrlink.h"
#include "module/attitude/attitude.hpp"
#include "component/system_analysis/excitation.hpp"
#include "component/system_analysis/step_response.hpp"
#include "component/monitor/channel.hpp"
#include "component/parameter/transaction.hpp"
#include <cmath>

// Minimal desktop consumer, not a firmware entry point or a simulated robot.
// Exercises public algorithms and a compiled C/C++ dependency without HAL.
namespace {
mr::module::gimbal::YawPitchGimbal gimbal;
mr::module::chassis::Chassis chassis;
MrLink_t link;
uint8_t rx[128], tx[128];
}
int main() {
  if (gimbal.Enable() != mr::module::gimbal::Status::kInvalidState) return 1;
  (void)chassis;
  // Kinematics is selected by configuration; no specialised module is needed.
  mr::robotics::chassis::ChassisKinematics kinematics;
  mr::robotics::chassis::ChassisKinematicsConfig geometry;
  geometry.model = mr::robotics::chassis::ChassisModel::kMecanum;
  geometry.geometry = {0.4f, 0.4f};
  mr::robotics::chassis::WheelSpeeds wheels{};
  mr::robotics::chassis::PlanarVelocity velocity{};
  if (!kinematics.Configure(geometry) ||
      !kinematics.InverseKinematics({1.0f, 0.0f, 0.0f}, wheels) ||
      !kinematics.ForwardKinematics(wheels, velocity) ||
      std::fabs(velocity.vx_mps - 1.0f) > 1e-5f ||
      std::fabs(velocity.vy_mps) > 1e-5f || std::fabs(velocity.wz_rad_s) > 1e-5f) return 2;
  // RotationFromRpy is compiled in robotics_core, propagated by robotics_arm.
  const float rpy[] = {0.0f, 0.0f, 1.57079632679f};
  const auto rotation = mr::robotics::core::RotationFromRpy(mr::robotics::core::Vec3{rpy});
  if (std::fabs(rotation(0, 0)) > 1e-5f || std::fabs(rotation(1, 0) - 1.0f) > 1e-5f) return 3;
  namespace attitude = mr::module::attitude;
  attitude::Estimator estimator;
  attitude::Config imu;
  imu.algorithm = attitude::Algorithm::kMadgwick;
  if (estimator.Configure(imu) != attitude::Status::kOk) return 5;

  // 模拟一个 1 kHz 的一阶系统。每点参与分析，监控任务只读取最新结果。
  namespace analysis = mr::component::analysis;
  namespace parameter = mr::component::parameter;
  parameter::Transaction<float> gain;
  if (!gain.Init(0.25f, [](const float&, const float& next) {
        return parameter::Range<float>{0.01f, 1}.Contains(next)
            ? parameter::Result::Applied : parameter::Result::Invalid;
      }, 100)) return 6;
  analysis::Excitation signal;
  analysis::StepResponse response;
  mr::component::monitor::Channel<analysis::StepMetrics, 4> telemetry;
  if (!signal.Start({analysis::Waveform::Step, 0, 1, 1000, 100}) ||
      !response.Start(0, 1, 1000)) return 7;
  float target = 0, measured = 0;
  for (uint32_t ms = 0; signal.Next(target); ++ms) {
    measured += gain.active() * (target - measured);
    if (!response.Add(measured)) return 8;
    if (ms % 25 == 24 && !telemetry.Publish(ms, response.metrics())) return 9;
  }
  decltype(telemetry)::Record last;
  if (!telemetry.ReadLatest(last) || !last.value.settled || last.value.samples != 100) return 10;
  const MrLink_Config_t config{MRLINK_MAX_PAYLOAD_DEFAULT, true, 0, 0};
  return MrLink_Init(&link, &config, rx, sizeof(rx), tx, sizeof(tx)) == MRLINK_OK ? 0 : 4;
}
