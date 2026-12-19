#include "board/task_stack.h"
#ifndef MRLIB_APP_SHOOT_TASK
#define MRLIB_APP_SHOOT_TASK 1
#endif
#include "app/shoot.hpp"

#include <cmath>

#include "app/robot_config.hpp"
#include "board/bindings.hpp"
#include "bsp/adapters/can_port.hpp"
#include "bsp/can.h"
#include "bsp/time.h"
#include "device/motor/bus/rm_command_bus.hpp"
#include "device/motor/core/motor_aliases.hpp"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include "task/periodic_task.hpp"

namespace app::shoot {
namespace {
using mr::module::shoot::Command;
using mr::module::shoot::Config;
using mr::module::shoot::Devices;
using mr::module::shoot::HeatData;
using mr::module::shoot::Mode;
using mr::module::shoot::MotorDeviceAdapter;
using mr::module::shoot::Shoot;
using mr::module::shoot::Status;
using mr::motor::CanPort;
using mr::motor::MotorInstanceConfig;
using mr::motor::MotorKind;
using mr::motor::RmCommandBus;
using mr::motor::RmM2006Motor;
using mr::motor::RmM3508Motor;

MotorInstanceConfig<MotorKind::RM> MotorConfig(CanPort& port, RmCommandBus& bus,
                                                uint16_t id, bool reverse) {
  MotorInstanceConfig<MotorKind::RM> config{};
  config.port = &port;
  config.commands = &bus;
  config.id = id;
  config.reverse = reverse;
  config.feedback_timeout_ms = params::shoot::kFeedbackTimeoutMs;
  return config;
}

MrPidConfig Pid(float p, float i, float output_limit = 0.0f,
                float integral_limit = 0.0f) {
  MrPidConfig config = MrPid_DefaultConfig();
  config.gains = {1.0f, p, i, 0.0f};
  config.output_limit = output_limit;
  config.integral_output_limit = integral_limit;
  config.control_freq_hz = 1000.0f / static_cast<float>(params::shoot::kPeriodMs);
  config.derivative_mode = MR_PID_D_NONE;
  return config;
}

Config MakeConfig() {
  Config config{};
  config.friction_count = 2;
  config.friction_target_rpm[0] = params::shoot::kFrictionTargetRpm[0];
  config.friction_target_rpm[1] = params::shoot::kFrictionTargetRpm[1];
  config.friction_input_cutoff_hz = params::shoot::kFrictionInputCutoffHz;
  config.friction_output_cutoff_hz = params::shoot::kFrictionOutputCutoffHz;
  config.friction_pid = Pid(params::shoot::kFrictionPidP,
      params::shoot::kFrictionPidI, params::shoot::kFrictionPidOutputLimitNm,
      params::shoot::kFrictionPidIntegralLimitNm);

  config.trigger_teeth_per_revolution = params::shoot::kTriggerTeethPerRevolution;
  config.trigger_max_velocity_rad_s = params::shoot::kTriggerMaxVelocityRadS;
  config.trigger_position_cutoff_hz = params::shoot::kTriggerPositionCutoffHz;
  config.trigger_velocity_cutoff_hz = params::shoot::kTriggerVelocityCutoffHz;
  config.trigger_output_cutoff_hz = params::shoot::kTriggerOutputCutoffHz;
  config.trigger_position_pid = Pid(params::shoot::kTriggerPositionPidP, 0.0f,
      params::shoot::kTriggerMaxVelocityRadS);
  config.trigger_velocity_pid = Pid(params::shoot::kTriggerVelocityPidP,
      params::shoot::kTriggerVelocityPidI, 0.0f,
      params::shoot::kTriggerVelocityPidIntegralLimitNm);

  config.shot_frequency_hz = params::shoot::kShotFrequencyHz;
  config.burst_shots = params::shoot::kBurstShots;
  config.friction_ready_ratio = params::shoot::kFrictionReadyRatio;
  config.shot_detect_velocity_drop_rpm = params::shoot::kShotDetectVelocityDropRpm;
  config.shot_detect_suspected_time_s = params::shoot::kShotDetectSuspectedTimeS;
  config.heat.enabled = params::shoot::kHeatControlEnabled;
  config.heat.maximum_frequency_hz = params::shoot::kHeatMaximumFrequencyHz;
  config.heat.warn_threshold = params::shoot::kHeatWarnThreshold;
  config.heat.saturation_threshold = params::shoot::kHeatSaturationThreshold;
  config.heat.stop_threshold = params::shoot::kHeatStopThreshold;
  config.heat.reserve_shots = params::shoot::kHeatReserveShots;
  config.feedback_timeout_ms = params::shoot::kFeedbackTimeoutMs;
  return config;
}

struct Mailbox {
  Command command{};
  uint32_t command_ms = 0;
  bool command_received = false;
  HeatData heat{};
  uint32_t heat_ms = 0;
  bool heat_received = false;
};
Mailbox mailbox;

class ShootApplication final {
 public:
  bool Init() {
    if (init_attempted_) return init_ok_;
    init_attempted_ = true;
    if (BSP_CAN_FindEndpoint(board::bindings::kShootCan) == BSP_CAN_ERR) {
      PublishFailure(Status::kDeviceError);
      return false;
    }
    const Devices devices{{&left_adapter_, &right_adapter_}, &trigger_adapter_};
    const Status result = shoot_.Register(MakeConfig(), devices);
    if (result != Status::kOk) {
      PublishFailure(result);
      return false;
    }
    init_ok_ = true;
    return true;
  }

  bool Step(float dt_s) {
    const uint32_t now = BSP_TIME_Get_ms();
    Mailbox input{};
    taskENTER_CRITICAL();
    input = mailbox;
    taskEXIT_CRITICAL();

    const bool command_fresh = input.command_received &&
        uint32_t(now - input.command_ms) <= params::shoot::kCommandTimeoutMs;
    Command command = command_fresh ? input.command : Command{};
    if (!command.ready) command = {};

    HeatData heat{};
    if (input.heat_received && uint32_t(now - input.heat_ms) <=
        params::shoot::kHeatDataTimeoutMs) heat = input.heat;
    (void)shoot_.SetHeatData(heat);

    // Enable 内部已经读过一轮反馈。正常等待首帧时保持任务和总线周期运行。
    const bool authorized = command.ready && command.mode != Mode::kSafe;
    const bool active_cycle = authorized || enabled_;
    if (active_cycle) bus_.BeginCycle();
    Status status;
    if (!authorized) {
      status = enabled_ ? shoot_.Disable() : shoot_.PollFeedback(now);
      enabled_ = false;
    } else {
      status = enabled_ ? shoot_.UpdateFeedback(now) : shoot_.Enable(now);
      if (status == Status::kOk) {
        enabled_ = true;
        status = shoot_.Update(dt_s, now, command);
      }
    }
    const int8_t flush = active_cycle ? bus_.Flush() : DEVICE_OK;

    const auto& feedback = shoot_.feedback();
    const auto& module_debug = shoot_.debug();
    taskENTER_CRITICAL();
    g_shoot_debug.status = status;
    g_shoot_debug.health = feedback.health;
    g_shoot_debug.flush_attempted = active_cycle;
    g_shoot_debug.flush_result = flush;
    ++g_shoot_debug.heartbeat;
    g_shoot_debug.mode = command.mode;
    g_shoot_debug.ready = command.ready;
    g_shoot_debug.fire = command.fire;
    for (size_t i = 0; i < g_shoot_debug.friction_target_rpm.size(); ++i) {
      g_shoot_debug.friction_target_rpm[i] = command.ready && command.mode != Mode::kSafe
          ? params::shoot::kFrictionTargetRpm[i] : 0.0f;
      g_shoot_debug.friction_feedback_rpm[i] = feedback.friction[i].velocity_rpm;
    }
    g_shoot_debug.trigger_target_position_rad = module_debug.trigger_target_position_rad;
    g_shoot_debug.trigger_feedback_position_rad = feedback.trigger.position_rad;
    taskEXIT_CRITICAL();
    return flush == DEVICE_OK && (status == Status::kOk || status == Status::kStaleFeedback);
  }

  void OnTaskFault() {
    int8_t stop_result = DEVICE_ERR;
    if (init_ok_) {
      // 上个周期可能已封帧。先清零全部槽位，再允许 Relax 暂存，最后统一发送。
      bus_.BeginCycle();
      (void)shoot_.Disable();
      stop_result = bus_.Flush();
      enabled_ = false;
    }
    taskENTER_CRITICAL();
    g_shoot_debug.fault = true;
    g_shoot_debug.stop_attempted = init_ok_;
    g_shoot_debug.stop_flush_result = stop_result;
    g_shoot_debug.ready = g_shoot_debug.fire = false;
    taskEXIT_CRITICAL();
  }

 private:
  void PublishFailure(Status status) {
    taskENTER_CRITICAL();
    g_shoot_debug.status = status;
    g_shoot_debug.health = shoot_.feedback().health;
    taskEXIT_CRITICAL();
  }

  mr::board::BspCanPort port_{BSP_CAN_FindEndpoint(board::bindings::kShootCan),
                              BSP_TIME_Get_ms};
  RmCommandBus bus_{port_};
  RmM3508Motor left_{MotorConfig(port_, bus_, params::shoot::kFrictionLeftCanId,
                                params::shoot::kFrictionLeftReverse)};
  RmM3508Motor right_{MotorConfig(port_, bus_, params::shoot::kFrictionRightCanId,
                                  params::shoot::kFrictionRightReverse)};
  RmM2006Motor trigger_{MotorConfig(port_, bus_, params::shoot::kTriggerCanId,
                                    params::shoot::kTriggerReverse)};
  MotorDeviceAdapter<RmM3508Motor> left_adapter_{left_};
  MotorDeviceAdapter<RmM3508Motor> right_adapter_{right_};
  MotorDeviceAdapter<RmM2006Motor> trigger_adapter_{trigger_};
  Shoot shoot_{};
  bool init_attempted_ = false;
  bool init_ok_ = false;
  bool enabled_ = false;
};

}  // namespace

DebugVariables g_shoot_debug{};

bool SubmitCommand(const Command& command) {
  if (__get_IPSR() != 0 || osKernelGetState() != osKernelRunning ||
      static_cast<uint8_t>(command.mode) > static_cast<uint8_t>(Mode::kContinuous))
    return false;
  taskENTER_CRITICAL();
  mailbox.command = command;
  mailbox.command_ms = BSP_TIME_Get_ms();
  mailbox.command_received = true;
  taskEXIT_CRITICAL();
  return true;
}

bool SubmitHeatData(const HeatData& data) {
  if (__get_IPSR() != 0 || osKernelGetState() != osKernelRunning ||
      !std::isfinite(data.maximum) || !std::isfinite(data.cooling_per_second) ||
      !std::isfinite(data.per_shot) || !std::isfinite(data.current) ||
      data.maximum < 0 || data.cooling_per_second < 0 || data.per_shot < 0 ||
      data.current < 0)
    return false;
  taskENTER_CRITICAL();
  mailbox.heat = data;
  mailbox.heat_ms = BSP_TIME_Get_ms();
  mailbox.heat_received = true;
  taskEXIT_CRITICAL();
  return true;
}

DebugVariables ReadSnapshot() {
  taskENTER_CRITICAL();
  const DebugVariables snapshot = g_shoot_debug;
  taskEXIT_CRITICAL();
  return snapshot;
}

bool CreateShootTask() {
  static ShootApplication application;
  static mr::task::PeriodicTask task;
  static StaticTask_t control;
  static BOARD_TASK_STACK StackType_t stack[params::shoot::kStackBytes / sizeof(StackType_t)];
  static_assert(params::shoot::kPeriodMs > 0 && params::shoot::kPeriodMs <= UINT32_MAX / 1000u);
  static_assert(params::shoot::kStackBytes % 8u == 0);
  const mr::task::PeriodicTaskConfig config{
      "Task_Shoot", params::shoot::kPeriodMs * 1000u,
      params::shoot::kStackBytes, osPriorityNormal, false};
  const mr::task::TaskHooks hooks{
      &application,
      [](void* context) { return static_cast<ShootApplication*>(context)->Init(); },
      [](void* context, float dt_s) {
        return static_cast<ShootApplication*>(context)->Step(dt_s);
      },
      [](void* context, mr::task::TaskFault) {
        static_cast<ShootApplication*>(context)->OnTaskFault();
      }};
  osThreadAttr_t storage{};
  storage.cb_mem = &control;
  storage.cb_size = sizeof(control);
  storage.stack_mem = stack;
  storage.stack_size = sizeof(stack);
  return task.Create(config, hooks, storage);
}

}  // namespace app::shoot

extern "C" int Shoot_CreateTask(void) { return app::shoot::CreateShootTask(); }
