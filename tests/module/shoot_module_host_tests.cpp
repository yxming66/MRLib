#include <cassert>
#include <cmath>
#include <cstdio>

#include "module/shoot/shoot.hpp"
#include "device/motor/core/motor_aliases.hpp"

namespace {
using namespace mr::module::shoot;

class FakeMotor final : public MotorDevice {
 public:
  int8_t Register() override { ++register_count; return register_result; }
  int8_t Enable() override { ++enable_count; return enable_result; }
  int8_t Update() override { return update_result; }
  mr::motor::MotorState State() const override { return state; }
  int8_t SetTorque(float value) override { torque_command = value; return set_result; }
  int8_t CommitCommand() override { ++commit_count; return commit_result; }
  void ClearPendingCommand() override { ++clear_count; }
  int8_t Relax() override { ++relax_count; return DEVICE_OK; }
  float PeakTorqueNm() const override { return peak_torque; }
  float MaxVelocityRadS() const override { return max_velocity; }
  float CurrentA() const override { return current_a; }
  float VelocityRpm() const override { return velocity_rpm; }

  void SetOnline(uint32_t timestamp) {
    state.online = true;
    state.feedback_valid = true;
    state.position_valid = true;
    state.last_feedback_tick = timestamp;
  }

  mr::motor::MotorState state{};
  int8_t enable_result = DEVICE_OK;
  int8_t register_result = DEVICE_OK, update_result = DEVICE_OK;
  int8_t set_result = DEVICE_OK, commit_result = DEVICE_OK;
  float peak_torque = 6.0f, max_velocity = 50.0f, current_a = 0.0f;
  float velocity_rpm = 0.0f;
  float torque_command = 0.0f;
  unsigned register_count = 0, enable_count = 0, commit_count = 0;
  unsigned clear_count = 0, relax_count = 0;
};

MrPidConfig Pid(float p, float output_limit = 0.0f) {
  MrPidConfig config = MrPid_DefaultConfig();
  config.gains = {1.0f, p, 0.0f, 0.0f};
  config.output_limit = output_limit;
  config.control_freq_hz = 1000.0f;
  return config;
}

Config MakeConfig() {
  Config c{};
  c.friction_count = 2;
  c.friction_target_rpm = {100.0f, 100.0f};
  c.friction_pid = Pid(0.1f);
  c.trigger_teeth_per_revolution = 8;
  c.trigger_max_velocity_rad_s = 10.0f;
  c.trigger_position_pid = Pid(1.0f);
  c.trigger_velocity_pid = Pid(0.1f);
  c.shot_frequency_hz = 3.0f;
  c.burst_shots = 3;
  c.feedback_timeout_ms = 20;
  return c;
}

Devices MakeDevices(FakeMotor& left, FakeMotor& right, FakeMotor& trigger) {
  Devices d{};
  d.friction[0] = &left;
  d.friction[1] = &right;
  d.trigger = &trigger;
  return d;
}

void Feed(Shoot& shoot, FakeMotor& a, FakeMotor& b, FakeMotor& t, uint32_t now) {
  a.SetOnline(now);
  b.SetOnline(now);
  t.SetOnline(now);
  assert(shoot.UpdateFeedback(now) == Status::kOk);
}

void TestRegistrationAndSafeOutput() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(a.register_count == 1 && b.register_count == 1 && t.register_count == 1);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 100);
  t.state.position_rad = 0.7f;
  Feed(shoot, a, b, t, 102);
  assert(shoot.Update(0.002f, 102, {Mode::kContinuous, true, false}) == Status::kOk);
  t.state.position_rad = 0.4f;
  a.velocity_rpm = 300.0f;
  b.velocity_rpm = 250.0f;
  Feed(shoot, a, b, t, 104);
  assert(shoot.Update(0.002f, 104, {Mode::kSafe, false, false}) == Status::kOk);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - 0.4f) < 1.0e-5f);
  assert(a.torque_command < 0.0f && b.torque_command < 0.0f);
  assert(std::fabs(t.torque_command) < 1.0e-5f);
  t.state.position_rad = 0.3f;
  a.velocity_rpm = 200.0f;
  b.velocity_rpm = 200.0f;
  Feed(shoot, a, b, t, 106);
  assert(shoot.Update(0.002f, 106, {Mode::kSafe, false, false}) == Status::kOk);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - 0.4f) < 1.0e-5f);
  assert(a.torque_command < 0.0f && b.torque_command < 0.0f);
  assert(t.torque_command > 0.0f);
}

void TestIndependentFrictionRpmTargets() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.friction_target_rpm = {100.0f, 200.0f};
  config.friction_pid = Pid(0.01f);
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 100);
  assert(shoot.Update(0.002f, 102, {Mode::kContinuous, true, false}) == Status::kOk);
  assert(std::fabs(a.torque_command - 1.0f) < 1.0e-4f);
  assert(std::fabs(b.torque_command - 2.0f) < 1.0e-4f);
}

void TestInvalidMotorLimitsRejected() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  auto devices = MakeDevices(a, b, t);
  a.peak_torque = NAN;
  assert(shoot.Register(config, devices) == Status::kInvalidArgument);

  FakeMotor c, d, trigger;
  Shoot second;
  devices = MakeDevices(c, d, trigger);
  trigger.max_velocity = INFINITY;
  assert(second.Register(config, devices) == Status::kInvalidArgument);
}

void TestFeedStepAndHeatFallback() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.heat.enabled = true;
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 100);
  assert(shoot.SetHeatData({false, 100, 10, 10, 100}) == Status::kOk);
  assert(shoot.Update(0.002f, 102, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().actual_frequency_hz == 3.0f);
  assert(shoot.debug().running_state == RunningState::kFiring);
  assert(shoot.debug().shots_remaining == UINT16_MAX);
  for (uint32_t ms = 104; ms <= 440; ms += 2) {
    Feed(shoot, a, b, t, ms);
    assert(shoot.Update(0.002f, ms, {Mode::kContinuous, true, true}) == Status::kOk);
  }
  assert(std::fabs(shoot.debug().trigger_target_position_rad - 6.28318530718f / 8.0f) < 1e-5f);
  assert(shoot.debug().shots_remaining == UINT16_MAX);

  assert(shoot.SetHeatData({true, 100, 0, 10, 100}) == Status::kOk);
  Feed(shoot, a, b, t, 442);
  assert(shoot.Update(0.002f, 442, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().actual_frequency_hz == 0.0f);
}

void TestStaleFeedbackAndDeviceFailure() {
  FakeMotor a, b, t;
  Shoot shoot;
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(MakeConfig(), MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 100);
  assert(shoot.Update(0.002f, 121, {Mode::kSingle, true, false}) == Status::kStaleFeedback);
  Feed(shoot, a, b, t, 122);
  b.commit_result = DEVICE_ERR;
  assert(shoot.Update(0.002f, 122, {Mode::kSingle, true, false}) == Status::kDeviceError);
  assert(shoot.debug().running_state == RunningState::kIdle);
  assert(a.clear_count > 0 && t.clear_count > 0);
}

void TestFeedbackDuringPreemption() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.feedback_clock_ms = [] { return 104U; };
  a.SetOnline(100); b.SetOnline(102); t.SetOnline(104);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk && shoot.enabled());
  assert(shoot.Update(0.001f, 104, {Mode::kContinuous, true, false}) == Status::kOk);
  assert(shoot.feedback().health.submitted_mask == 7);
  t.SetOnline(83);
  assert(shoot.UpdateFeedback(100) == Status::kStaleFeedback);
  assert(shoot.feedback().health.valid_mask == 3 && !shoot.feedback().health.submitted_mask);
  assert(shoot.Disable() == Status::kOk && !shoot.enabled());
  t.SetOnline(104);
  assert(shoot.Enable(104) == Status::kOk);
}

void TestFeedbackIsolationAndRearm() {
  FakeMotor a, b, t;
  Shoot shoot;
  b.SetOnline(1); t.SetOnline(1);
  assert(shoot.Register(MakeConfig(), MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(1) == Status::kStaleFeedback);
  assert(shoot.feedback().health.valid_mask == 6 && shoot.feedback().health.fault_mask == 1);
  assert(a.enable_count == 0 && t.enable_count == 0);
  a.SetOnline(2);
  b.enable_result = DEVICE_ERR;
  assert(shoot.Enable(2) == Status::kDeviceError && shoot.faulted());
  assert(a.relax_count == 1 && !shoot.feedback().health.enabled_mask);
  assert(shoot.Disable() == Status::kOk);
  b.enable_result = DEVICE_OK;
  assert(shoot.Enable(3) == Status::kOk);
  assert(shoot.Update(0.002f, 3, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().running_state == RunningState::kReady);
  assert(shoot.feedback().health.submitted_mask == 7);
  a.state.temperature_limit_latched = true;
  assert(shoot.UpdateFeedback(4) == Status::kStaleFeedback);
  assert(!shoot.feedback().health.submitted_mask && shoot.feedback().trigger.online);
  assert(shoot.debug().running_state == RunningState::kIdle);
}

void TestPartialFeedbackKeepsTriggerHoldTarget() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.continue_on_motor_failure = true;
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  t.state.position_rad = 0.25f;
  Feed(shoot, a, b, t, 102);
  assert(shoot.Update(0.002f, 102, {Mode::kContinuous, true, false}) == Status::kOk);

  a.state.online = false;
  a.state.feedback_valid = false;
  a.state.position_valid = false;
  b.SetOnline(104);
  t.state.position_rad = 0.30f;
  t.SetOnline(104);
  assert(shoot.UpdateFeedback(104) == Status::kOk);
  assert(shoot.Update(0.002f, 104, {Mode::kContinuous, true, false}) == Status::kOk);
  const float held_target = shoot.debug().trigger_target_position_rad;

  b.SetOnline(106);
  t.state.position_rad = 0.40f;
  t.SetOnline(106);
  assert(shoot.UpdateFeedback(106) == Status::kOk);
  assert(shoot.Update(0.002f, 106, {Mode::kContinuous, true, false}) == Status::kOk);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - held_target) < 1.0e-5f);
}
void TestSingleShot() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.shot_frequency_hz = 1.0f;
  config.heat.enabled = false;
  config.trigger_teeth_per_revolution = 10;
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 102);
  assert(shoot.Update(0.002f, 102, {Mode::kSingle, true, false}) == Status::kOk);
  Feed(shoot, a, b, t, 104);
  assert(shoot.Update(0.002f, 104, {Mode::kSingle, true, true}) == Status::kOk);
  assert(shoot.debug().shots_remaining == 0);
  assert(shoot.debug().running_state == RunningState::kReady);
  const float one_shot_target = 6.28318530718f / 10.0f;
  assert(std::fabs(shoot.debug().trigger_target_position_rad - one_shot_target) < 1.0e-5f);
  for (uint32_t now = 106; now < 200; now += 2) {
    Feed(shoot, a, b, t, now);
    assert(shoot.Update(0.002f, now, {Mode::kSingle, true, true}) == Status::kOk);
    assert(std::fabs(shoot.debug().trigger_target_position_rad - one_shot_target) < 1.0e-5f);
  }
  t.state.position_rad = one_shot_target;
  Feed(shoot, a, b, t, 200);
  assert(shoot.Update(0.002f, 200, {Mode::kSingle, true, false}) == Status::kOk);
  Feed(shoot, a, b, t, 202);
  assert(shoot.Update(0.002f, 202, {Mode::kSingle, true, true}) == Status::kOk);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - 2 * one_shot_target) < 1.0e-5f);
}
void TestBurstRisingEdgeWithoutHeatRateLimit() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.heat.enabled = false;
  config.shot_frequency_hz = 1.0f;
  config.burst_shots = 3;
  config.trigger_teeth_per_revolution = 8;
  uint32_t now = 100;
  a.SetOnline(now); b.SetOnline(now); t.SetOnline(now);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(now) == Status::kOk);
  auto tick = [&](bool fire) {
    ++now;
    t.state.position_rad = shoot.debug().trigger_target_position_rad;
    Feed(shoot, a, b, t, now);
    assert(shoot.Update(0.001f, now, {Mode::kBurst, true, fire}) == Status::kOk);
  };
  tick(false);
  tick(true);  // Rising edge starts burst immediately despite configured 1 Hz cadence.
  const float step = 6.28318530718f / 8.0f;
  assert(shoot.debug().shots_remaining == 2);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - step) < 1.0e-5f);
  tick(true);
  tick(true);
  assert(shoot.debug().shots_remaining == 0);
  assert(shoot.debug().running_state == RunningState::kReady);
  const float completed = shoot.debug().trigger_target_position_rad;
  for (int i = 0; i < 20; ++i) tick(true);
  assert(shoot.debug().trigger_target_position_rad == completed);
  assert(shoot.debug().shots_remaining == 0);
  tick(false);
  tick(true);  // A new rising edge starts the next burst immediately.
  assert(shoot.debug().shots_remaining == 2);
  assert(std::fabs(shoot.debug().trigger_target_position_rad - completed - step) < 1.0e-5f);
}
void TestJamRecovery() {
  FakeMotor a, b, t;
  Shoot shoot;
  auto config = MakeConfig();
  config.trigger_teeth_per_revolution = 10;
  config.jam_detection_enabled = true;
  config.jam_current_threshold_a = 2.0f;
  config.jam_suspected_time_s = 0.004f;
  config.jam_recovery_time_s = 0.006f;
  config.jam_recovery_current_a = 0.1f;
  config.shot_frequency_hz = 1.0f;
  a.SetOnline(100); b.SetOnline(100); t.SetOnline(100);
  assert(shoot.Register(config, MakeDevices(a, b, t)) == Status::kOk);
  assert(shoot.Enable(100) == Status::kOk);
  Feed(shoot, a, b, t, 102);
  assert(shoot.Update(0.002f, 102, {Mode::kContinuous, true, false}) == Status::kOk);
  Feed(shoot, a, b, t, 104);
  t.current_a = 3.0f;
  assert(shoot.Update(0.002f, 104, {Mode::kContinuous, true, true}) == Status::kOk);
  Feed(shoot, a, b, t, 106);
  assert(shoot.Update(0.002f, 106, {Mode::kContinuous, true, true}) == Status::kOk);
  Feed(shoot, a, b, t, 108);
  assert(shoot.Update(0.002f, 108, {Mode::kContinuous, true, true}) == Status::kOk);
  Feed(shoot, a, b, t, 110);
  assert(shoot.Update(0.002f, 110, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().jam_state == JamState::kRecovering);
  const float reverse_target = shoot.debug().trigger_target_position_rad;
  assert(reverse_target < 0.0f);
  Feed(shoot, a, b, t, 112);
  assert(shoot.Update(0.002f, 112, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().trigger_target_position_rad == reverse_target);
  t.current_a = 0.0f;
  Feed(shoot, a, b, t, 120);
  assert(shoot.Update(0.008f, 120, {Mode::kContinuous, true, true}) == Status::kOk);
  assert(shoot.debug().jam_state == JamState::kNormal);
}

void TestBrakeAndRearm(bool stay_ready) {
  FakeMotor a, b, t;
  Shoot shoot;
  auto c = MakeConfig();
  c.require_friction_speed = c.continue_on_motor_failure = true;
  c.trigger_position_cutoff_hz = c.trigger_velocity_cutoff_hz = c.trigger_output_cutoff_hz = 30;
  c.trigger_velocity_pid.gains.i = 0.05f;
  c.shot_frequency_hz = 7;
  c.trigger_teeth_per_revolution = 5;
  uint32_t now = 1;
  a.SetOnline(now); b.SetOnline(now); t.SetOnline(now);
  assert(shoot.Register(c, MakeDevices(a,b,t)) == Status::kOk);
  assert(shoot.Enable(now) == Status::kOk);
  auto tick = [&](bool ready, bool fire) {
    ++now;
    Feed(shoot, a, b, t, now);
    assert(shoot.Update(0.001f, now, {Mode::kContinuous, ready, fire}) == Status::kOk);
  };
  tick(true,false);
  a.velocity_rpm = 100;
  b.velocity_rpm = -100;
  for (int i = 0; i < 160; ++i) tick(true,true);
  assert(!shoot.debug().friction_at_speed && shoot.debug().trigger_target_position_rad == 0);
  tick(true,false);
  b.velocity_rpm = 100;
  tick(true,false);
  assert(shoot.debug().trigger_target_position_rad == 0);
  b.velocity_rpm = 94;
  tick(true,true);
  assert(shoot.debug().trigger_target_position_rad == 0);
  b.velocity_rpm = 95;
  for (int i = 0; i < 20; ++i) tick(true,true);
  assert(shoot.debug().trigger_target_position_rad > 1 && t.torque_command > 0);
  t.state.velocity_rad_s = 6;
  for (int i = 0; i < 10; ++i) {
    t.state.position_rad += 0.006f;
    tick(stay_ready,false);
    assert(shoot.debug().trigger_braking && t.torque_command < 0);
    assert(shoot.debug().trigger_position_output_rad_s == 0);
    assert(shoot.debug().trigger_target_position_rad == t.state.position_rad);
  }
  t.state.velocity_rad_s = 0;
  for (int i = 0; i < 12; ++i) tick(stay_ready,false);
  assert(!shoot.debug().trigger_braking && fabsf(t.torque_command) < 1e-4f);
  t.state.position_rad += 0.1f;
  for (int i = 0; i < 20; ++i) tick(stay_ready,false);
  assert(t.torque_command < 0);
  t.update_result = DEVICE_ERR;
  tick(true,true);
  assert(shoot.feedback().health.submitted_mask == 3);
  t.update_result = DEVICE_OK;
  t.state.position_rad = 12;
  for (int i = 0; i < 180; ++i) tick(true,true);
  assert(shoot.debug().trigger_target_position_rad == 12 && fabsf(t.torque_command) < 0.001f);
  tick(true,false);
  tick(true,true);
  assert(shoot.debug().trigger_target_position_rad > 13);
}

void TestMotorAdapterUsesConfiguredOutputAxis() {
  mr::motor::MotorInstanceConfig<mr::motor::MotorKind::RM> config{};
  mr::motor::RmM3508Motor motor(config, {2.0f});
  MotorDeviceAdapter<mr::motor::RmM3508Motor> adapter(motor);
  assert(std::fabs(adapter.PeakTorqueNm() - 12.0f) < 1.0e-5f);
  assert(std::fabs(adapter.MaxVelocityRadS() - 49.11f / 2.0f) < 1.0e-5f);
}
}  // namespace

int main() {
  TestRegistrationAndSafeOutput();
  TestIndependentFrictionRpmTargets();
  TestInvalidMotorLimitsRejected();
  TestFeedStepAndHeatFallback();
  TestStaleFeedbackAndDeviceFailure();
  TestFeedbackDuringPreemption();
  TestFeedbackIsolationAndRearm();
  TestPartialFeedbackKeepsTriggerHoldTarget();
  TestSingleShot();
  TestBurstRisingEdgeWithoutHeatRateLimit();
  TestJamRecovery();
  TestBrakeAndRearm(true);
  TestBrakeAndRearm(false);
  TestMotorAdapterUsesConfiguredOutputAxis();
  std::puts("Shoot module host tests passed");
  return 0;
}
