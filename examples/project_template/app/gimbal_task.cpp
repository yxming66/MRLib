#include "app/gimbal_task.hpp"

#include "component/math/scalar.hpp"

namespace app {
namespace {
bool IsConfigValid(const GimbalTaskIo& io, const GimbalTaskConfig& config) {
  return io.now_ms && io.read_command && io.read_imu_yaw &&
      config.period_us > 0 && config.command_timeout_ms > 0 && config.imu_timeout_ms > 0 &&
      mr::component::math::is_finite_scalar(config.yaw_zero_offset_rad) &&
      mr::component::math::is_finite_scalar(config.pitch_rate_rad_s) &&
      config.pitch_rate_rad_s > 0.0f;
}

bool Fresh(uint32_t now_ms, uint32_t timestamp_ms, uint32_t timeout_ms) {
  return uint32_t(now_ms - timestamp_ms) <= timeout_ms;
}
}  // namespace

bool GimbalTask::Start(mr::module::gimbal::YawPitchGimbal& gimbal,
                       const GimbalTaskIo& io,
                       const GimbalTaskConfig& config) {
  if (started_ || osKernelGetState() != osKernelRunning || !IsConfigValid(io, config))
    return false;
  gimbal_ = &gimbal;
  io_ = io;
  config_ = config;
  const mr::task::PeriodicTaskConfig task_config{
      "Task_Gimbal", config_.period_us, kStackBytes, osPriorityAboveNormal};
  const mr::task::TaskHooks hooks{
      this,
      [](void* p) { return static_cast<GimbalTask*>(p)->Init(); },
      [](void* p, float dt_s) { return static_cast<GimbalTask*>(p)->Step(dt_s); },
      [](void* p, mr::task::TaskFault why) { static_cast<GimbalTask*>(p)->Fault(why); }};
  osThreadAttr_t storage{};
  storage.cb_mem = &control_;
  storage.cb_size = sizeof(control_);
  storage.stack_mem = stack_;
  storage.stack_size = sizeof(stack_);
  started_ = periodic_.Create(task_config, hooks, storage);
  return started_;
}

bool GimbalTask::Init() {
  if (gimbal_->Register(config_.module) != mr::module::gimbal::Status::kOk) return false;
  status_.mode = GimbalTaskMode::kWaitingInput;
  return Publish();
}

bool GimbalTask::Step(float dt_s) {
  using mr::module::gimbal::Lifecycle;
  using mr::module::gimbal::Status;
  ++status_.heartbeat;
  status_.valid = false;
  const bool have_command = io_.read_command(io_.context, &command_);
  const bool have_imu = io_.read_imu_yaw(io_.context, &imu_);
  const uint32_t now = io_.now_ms(io_.context);
  const bool fresh = have_command && command_.valid &&
      Fresh(now, command_.timestamp_ms, config_.command_timeout_ms) &&
      mr::component::math::is_finite_scalar(command_.target_world_yaw_rad) &&
      mr::component::math::is_finite_scalar(command_.target_pitch_rad);
  const bool pose = have_imu && imu_.valid && Fresh(now, imu_.timestamp_ms, config_.imu_timeout_ms) &&
      mr::component::math::is_finite_scalar(imu_.base_world_yaw_rad);
  if (!fresh || !pose) status_.release_required = true;
  if (fresh && !command_.enabled) status_.release_required = false;
  if (!fresh || !pose || !command_.enabled || status_.release_required) {
    if (gimbal_->lifecycle() == Lifecycle::kEnabled && gimbal_->Disable() != Status::kOk) return false;
    (void)gimbal_->PollFeedback(config_.allow_idle_probe);
    status_.mode = GimbalTaskMode::kWaitingInput;
    return Publish();
  }
  if (gimbal_->lifecycle() == Lifecycle::kReady) {
    if (gimbal_->PollFeedback(true) != Status::kOk) {
      status_.mode = GimbalTaskMode::kWaitingFeedback;
      return Publish();
    }
    if (gimbal_->Enable() != Status::kOk) return false;
    pitch_target_rad_ = gimbal_->feedback().angles[1];
  }
  const float yaw_target = mr::component::math::wrap_to_pi(
      command_.target_world_yaw_rad - imu_.base_world_yaw_rad - config_.yaw_zero_offset_rad);
  pitch_target_rad_ = mr::component::math::move_towards(
      pitch_target_rad_, command_.target_pitch_rad, config_.pitch_rate_rad_s * dt_s);
  const mr::module::gimbal::YawPitchGimbal::Target target{yaw_target, pitch_target_rad_};

  if (gimbal_->SetTarget(target) != Status::kOk) return false;
  const auto result = gimbal_->Update(dt_s);
  if (result == Status::kInvalidFeedback) {
    status_.release_required = true;
    status_.mode = GimbalTaskMode::kWaitingFeedback;
    return Publish(true);
  }
  if (result != Status::kOk) return false;
  status_.valid = gimbal_->feedback().health.submitted_mask == 3;
  status_.mode = status_.valid ? GimbalTaskMode::kTracking : GimbalTaskMode::kWaitingEnable;
  if (!status_.valid) pitch_target_rad_ = gimbal_->feedback().angles[1];
  status_.imu_base_yaw_rad = imu_.base_world_yaw_rad;
  return Publish();
}

void GimbalTask::Fault(mr::task::TaskFault why) {
  status_.mode = GimbalTaskMode::kFault;
  status_.fault = why;
  status_.valid = false;
  status_.release_required = true;
  (void)Publish(true);
}

bool GimbalTask::Publish(bool stop) {
  bool stopped = true;
  if (gimbal_) {
    // Disable 会清空反馈，故障快照应保留触发停机的测量和失能失败的轴。
    status_.health = gimbal_->feedback().health;
    status_.encoder_angles = gimbal_->feedback().angles;
    if (stop && gimbal_->lifecycle() != mr::module::gimbal::Lifecycle::kUninitialized) {
      const auto result = gimbal_->Disable();
      status_.health.enabled_mask = 0;
      status_.health.fault_mask |= gimbal_->feedback().health.fault_mask;
      stopped = result == mr::module::gimbal::Status::kOk;
    }
  }
  return (!io_.publish_status || io_.publish_status(io_.context, &status_)) && stopped;
}

}  // namespace app
