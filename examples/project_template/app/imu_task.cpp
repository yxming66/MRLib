#ifndef MRLIB_APP_IMU_TASK
#define MRLIB_APP_IMU_TASK 1
#endif
#include "app/imu_task.hpp"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include "app/robot_config.hpp"
#include "board/bindings.hpp"
#include "bsp/time.h"
#include "component/attitude/gyro_bias.hpp"
#include "device/bmi088.h"

// C 符号用于 GDB/Live Watch。应用任务应通过 ReadLatestImu() 读取同步快照。
extern "C" {
app::imu::ImuReading g_imu_latest{};
// 启动一次校准。
volatile uint32_t g_imu_calibration_request = 0;
}

namespace app::imu {
namespace {
using mr::component::attitude::GyroBiasCalibration;
namespace attitude = mr::module::attitude;

MrVector3 ToGimbalFrame(const MrVector3& imu_vector) {
  const auto& r = params::imu::kRotateImu;
  return {r[0][0] * imu_vector.x + r[0][1] * imu_vector.y + r[0][2] * imu_vector.z,
          r[1][0] * imu_vector.x + r[1][1] * imu_vector.y + r[1][2] * imu_vector.z,
          r[2][0] * imu_vector.x + r[2][1] * imu_vector.y + r[2][2] * imu_vector.z};
}

// 始终读取未经偏置补偿的角速度，只在应用发布数据时减一次偏置。
constexpr BMI088_Cali_t kNoDriverBias{};

float SquaredNorm(const MrVector3& v) { return v.x * v.x + v.y * v.y + v.z * v.z; }

bool LooksStationary(const MrVector3& accel, const MrVector3& raw_gyro) {
  constexpr float low = app::params::imu::kGravityMps2 - app::params::imu::kStationaryAccelToleranceMps2;
  constexpr float high = app::params::imu::kGravityMps2 + app::params::imu::kStationaryAccelToleranceMps2;
  constexpr float gyro_limit = app::params::imu::kStationaryGyroMaxRadS;
  const float a2 = SquaredNorm(accel);
  return a2 >= low * low && a2 <= high * high && SquaredNorm(raw_gyro) <= gyro_limit * gyro_limit;
}

void StoreReading(const ImuReading& reading) {
  taskENTER_CRITICAL();
  g_imu_latest = reading;
  taskEXIT_CRITICAL();
}

// 1. 传感器初始化：数据就绪和 DMA 回调通知执行 Init 的这个任务。
void TaskImu(void*) {
  BMI088_t sensor{};
  const BMI088_Config_t hardware{
      BSP_SPI_FindEndpoint(board::bindings::kImuSpi),
      BSP_GPIO_FindEndpoint(board::bindings::kAccelCs),
      BSP_GPIO_FindEndpoint(board::bindings::kGyroCs),
      BSP_GPIO_FindEndpoint(board::bindings::kAccelInt),
      BSP_GPIO_FindEndpoint(board::bindings::kGyroInt)};
  ImuReading reading{};
  reading.gyro_bias_rad_s = app::params::imu::kSavedGyroBiasRadS;
  reading.init_result = BMI088_Init(&sensor, &kNoDriverBias, &hardware);
  StoreReading(reading);
  if (reading.init_result != DEVICE_OK) {
    osThreadExit();
    return;
  }

  // 2. 姿态解算：首帧用传感器标称频率，之后用帧间实测时间差。
  // attitude::Estimator estimator;
  // attitude::Config ahrs_config{};
  // ahrs_config.algorithm = attitude::Algorithm::kMadgwick;
  // ahrs_config.sample_freq_hz = BMI088_GetUpdateFreq(&sensor);
  // // 零偏由应用扣除；保留估计器自身的零偏为 0。
  // if (estimator.Configure(ahrs_config) != attitude::Status::kOk) {
  //   StoreReading(reading);
  //   osThreadExit();
  //   return;
  // }
  // reading.estimator_configured = true;
  // StoreReading(reading);
attitude::Estimator estimator;
attitude::Config estimator_config{};
estimator_config.algorithm = attitude::Algorithm::kQuaternionEkf;
estimator_config.sample_freq_hz = BMI088_GetUpdateFreq(&sensor);

if (estimator.Configure(estimator_config) != attitude::Status::kOk) {
  StoreReading(reading);
  osThreadExit();
  return;
}
reading.estimator_configured = true;
StoreReading(reading);
  // 3. 校准：只累加连续静止的有效帧，完成后才替换正在使用的偏置。
  GyroBiasCalibration calibration;
  uint32_t calibration_started_ms = 0;
  uint32_t handled_request = 0;
  const auto start_calibration = [&] {
    static_assert(app::params::imu::kCalibrationSamples > 0);
    (void)calibration.Start(app::params::imu::kCalibrationSamples);
    calibration_started_ms = BSP_TIME_Get_ms();
    reading.calibration_samples = 0;
    reading.calibration_status = CalibrationStatus::kCollecting;
  };

  // 4. 完整帧：读两路 SPI DMA，计算姿态，再发布同一份快照。
  for (;;) {
    const uint32_t request = g_imu_calibration_request;
    if (request != handled_request) {
      handled_request = request;
      start_calibration();
    }
    const bool good_frame = BMI088_ReadFrameNonBlocking(app::params::imu::kReadWaitTicks) &&
        BMI088_ParseAccl(&sensor) == DEVICE_OK && BMI088_ParseGyro(&sensor) == DEVICE_OK;
    if (reading.calibration_status == CalibrationStatus::kCollecting &&
        uint32_t(BSP_TIME_Get_ms() - calibration_started_ms) >= app::params::imu::kCalibrationTimeoutMs) {
      calibration.Cancel();
      reading.calibration_samples = 0;
      reading.calibration_status = CalibrationStatus::kTimedOut;
    }
    if (!good_frame) {
      reading.temperature_valid = false;
      calibration.BreakWindow();
      reading.calibration_samples = calibration.count();
      reading.sample.valid = false;
      reading.attitude.valid = false;
      ++reading.failed_frames;
      StoreReading(reading);
      (void)osDelay(1u);
      continue;
    }

    auto& sample = reading.sample;
    sample.timestamp_us = BSP_TIME_Get_us();
    sample.acceleration_mps2 = {sensor.accl.x * app::params::imu::kGravityMps2,
                                sensor.accl.y * app::params::imu::kGravityMps2,
                                sensor.accl.z * app::params::imu::kGravityMps2};
    reading.raw_gyro_rad_s = {sensor.gyro.x, sensor.gyro.y, sensor.gyro.z};
    if (reading.calibration_status == CalibrationStatus::kCollecting) {
      const auto& raw = reading.raw_gyro_rad_s;
      if (calibration.Add({raw.x, raw.y, raw.z}, LooksStationary(sample.acceleration_mps2, raw))) {
        const auto& bias = calibration.bias();
        reading.gyro_bias_rad_s = {bias[0], bias[1], bias[2]};
        reading.calibration_status = CalibrationStatus::kComplete;
      }
      reading.calibration_samples = calibration.count();
    }

    const auto& raw = reading.raw_gyro_rad_s;
    const auto& bias = reading.gyro_bias_rad_s;
    sample.angular_velocity_rad_s = {raw.x - bias.x, raw.y - bias.y, raw.z - bias.z};
    reading.temperature_c = sensor.temp;
    // 拒绝近零的加速度包：SPI 全 0/全 1 也可能被解析成室温。
    constexpr float min_accel_mps2 = 0.5f;
    const bool plausible_temperature_frame =
        SquaredNorm(sample.acceleration_mps2) >= min_accel_mps2 * min_accel_mps2;
    reading.temperature_valid = plausible_temperature_frame &&
        reading.temperature_c >= -40.0f && reading.temperature_c <= 85.0f;
    ++sample.sequence;
    sample.valid = true;
    // 校准完成后直接用新偏置继续积分，保持姿态参考连续。
    auto estimator_sample = sample;
    estimator_sample.acceleration_mps2 = ToGimbalFrame(sample.acceleration_mps2);
    estimator_sample.angular_velocity_rad_s = ToGimbalFrame(sample.angular_velocity_rad_s);
    const auto attitude_status = estimator.Step(estimator_sample, BSP_TIME_Get_us(), false);
    reading.attitude = estimator.feedback();
    reading.attitude.valid = attitude_status == attitude::Status::kOk;
    StoreReading(reading);
  }
}

bool CreateTaskImpl() {
  constexpr auto stack_bytes = app::params::imu::kStackBytes;
  static_assert(stack_bytes % sizeof(StackType_t) == 0);
  static StaticTask_t control;
  alignas(8) static StackType_t stack[stack_bytes / sizeof(StackType_t)];
  static osThreadId_t thread = nullptr;
  // Cube 在 osKernelInitialize 之后、osKernelStart 之前调用。
  if (thread || osKernelGetState() != osKernelReady) return false;
  osThreadAttr_t attributes{};
  attributes.name = "Task_Imu";
  attributes.priority = osPriorityNormal;
  attributes.cb_mem = &control;
  attributes.cb_size = sizeof(control);
  attributes.stack_mem = stack;
  attributes.stack_size = sizeof(stack);
  thread = osThreadNew(TaskImu, nullptr, &attributes);
  return thread != nullptr;
}
}  // namespace

bool CreateTask() { return CreateTaskImpl(); }

bool ReadLatestImu(ImuReading& reading) {
  taskENTER_CRITICAL();
  reading = g_imu_latest;
  taskEXIT_CRITICAL();
  return reading.sample.valid;
}
}  // namespace app::imu

extern "C" int Imu_CreateTask(void) { return app::imu::CreateTask(); }
