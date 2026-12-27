#include <array>
#include <cmath>
#include <cstdio>
#include <limits>

#include "module/chassis/chassis.hpp"
#include "module/chassis/wheel_strategies.hpp"
#include "device/motor/core/motor_interface.hpp"

namespace {

using mr::module::chassis::Chassis;
using mr::module::chassis::ChassisConfig;
using mr::module::chassis::ChassisState;
using mr::module::chassis::ChassisStatus;
using mr::robotics::chassis::ChassisModel;
using mr::robotics::chassis::PlanarVelocity;
using mr::motor::IMotor;
using mr::motor::MotorState;
using mr::module::chassis::ChassisWheelFeedback;

class FakeMotor final : public IMotor {
 public:
  int8_t Register() override { registered = true; return register_ok ? 0 : -1; }
  int8_t Enable() override { enabled = enable_ok; return enable_ok ? 0 : -1; }
  int8_t Update() override { return feedback_ok ? 0 : -1; }
  int8_t Relax() override { enabled = false; torque_command_nm = 0.0f; return 0; }
  int8_t SetZero() override { return 0; }
  int8_t CommitCommand() override { ++commit_count; return commit_ok ? 0 : -1; }
  bool HasPendingCommand() const override { return pending; }
  void ClearPendingCommand() override { pending = false; }
  int8_t SetMIT(float, float, float, float, float) override { return -1; }
  int8_t SetTorque(float torque_nm) override {
    torque_command_nm = torque_nm;
    pending = set_command_ok;
    return set_command_ok ? 0 : -1;
  }
  int8_t SetVelocity(float) override { return -1; }
  int8_t SetPosition(float, float) override { return -1; }
  MotorState GetState() const override { return state; }

  MotorState state{};
  float torque_command_nm = 0.0f;
  unsigned commit_count = 0U;
  bool register_ok = true;
  bool enable_ok = true;
  bool feedback_ok = true;
  bool set_command_ok = true;
  bool commit_ok = true;
  bool registered = false;
  bool enabled = false;
  bool pending = false;
  FakeMotor() { state.online = state.feedback_valid = state.position_valid = true; }
};
int failures = 0;

void Expect(bool condition, const char* message) {
  if (!condition) {
    std::printf("FAIL: %s\n", message);
    ++failures;
  }
}

ChassisConfig MakeConfig(ChassisModel model) {
  ChassisConfig config{};
  config.kinematics.model = model;
  config.kinematics.geometry.wheelbase_m = 0.25f;
  config.kinematics.geometry.trackwidth_m = 0.20f;
  config.max_body_velocity = {2.0f, 2.0f, 5.0f};
  config.max_wheel_speed_mps = 4.0f;
  config.wheel_radius_m.fill(0.05f);
  config.wheel_velocity_pid.gains = {1.0f, 20.0f, 0.0f, 0.0f};
  config.wheel_velocity_pid.output_limit =
      mr::comp::cntlr::SymmetricLimit::Abs(8.0f);
  config.wheel_velocity_pid.control_freq_hz = 500.0f;
  return config;
}

void TestMecanumModuleFlow() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
  }

  Chassis chassis;
  Expect(chassis.Register(MakeConfig(ChassisModel::kMecanum), devices) ==
             ChassisStatus::kOk,
         "mecanum chassis registration should succeed");
  Expect(chassis.state() == ChassisState::kRegistered,
         "registered chassis should report the registered state");
  storage[0].state.velocity_rad_s = 2.0f;
  Expect(chassis.UpdateFeedback(0U) == ChassisStatus::kOk,
         "registered chassis should collect feedback before enabling motors");
  Expect(std::fabs(chassis.feedback().wheels[0].linear_velocity_mps - 0.1f) < 1e-6f,
         "chassis should convert motor output speed using its configured wheel radius");
  Expect(chassis.Enable() == ChassisStatus::kOk,
         "all bound motors should enable after feedback collection");
  Expect(chassis.SetCommand({1.0f, 0.2f, 0.5f}) == ChassisStatus::kOk,
         "finite body velocity should be accepted");
  Expect(chassis.Step(0.002f) == ChassisStatus::kOk,
         "control step should compute wheel references and torque");
  Expect(chassis.output().valid, "successful control step should expose output");
  Expect(chassis.CommitOutput() == ChassisStatus::kOk,
         "wheel commands should commit");
  Expect(chassis.CommitOutput() == ChassisStatus::kInvalidState,
         "an output should not be committed twice");
  for (const auto& wheel : storage) {
    Expect(wheel.commit_count == 1U,
           "each wheel should receive one committed command");
    Expect(std::fabs(wheel.torque_command_nm) <= 8.0f,
           "wheel output torque should respect the configured PID limit");
  }
}

void TestModelSelectionAndValidation() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
  }

  Chassis chassis;
  Expect(chassis.Register(
             MakeConfig(ChassisModel::kFrontOmniRearMecanum), devices) ==
             ChassisStatus::kOk,
         "front omni rear mecanum should register through the same module");
  Expect(chassis.model() == ChassisModel::kFrontOmniRearMecanum,
         "module should expose its selected robotics model");
  Expect(chassis.Enable() == ChassisStatus::kOk,
         "selected model should use the common enable API");
  Expect(chassis.Step(0.002f) == ChassisStatus::kNoFreshFeedback,
         "control step should require new wheel feedback");
  Expect(chassis.UpdateFeedback() == ChassisStatus::kOk,
         "selected model should use the common feedback API");
  Expect(chassis.SetCommand({0.4f, 0.3f, 0.2f}) == ChassisStatus::kOk,
         "selected model should use the common command API");
  Expect(chassis.Step(0.002f) == ChassisStatus::kOk,
         "selected model should use the common control API");

  Expect(chassis.SetCommand(
             {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}) ==
             ChassisStatus::kInvalidArgument,
         "non-finite command should be rejected and fault the module");
  Expect(chassis.state() == ChassisState::kFault,
         "invalid command should leave the module faulted");
  for (const auto& wheel : storage) {
    Expect(wheel.torque_command_nm == 0.0f,
           "fault handling should relax all registered wheel devices");
  }
}

void TestInvalidPidRejectedBeforeDeviceRegistration() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t i = 0; i < devices.size(); ++i) devices[i] = &storage[i];
  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kMecanum);
  config.wheel_velocity_pid.derivative_cutoff_hz = 250.0f;
  Expect(chassis.Register(config, devices) == ChassisStatus::kInvalidConfiguration,
         "invalid derivative filter must fail before device registration");
  Expect(chassis.state() == ChassisState::kUnregistered,
         "invalid PID must leave chassis unregistered");
  for (const auto& wheel : storage)
    Expect(!wheel.registered, "invalid PID must not touch wheel registration");
  Expect(chassis.Register(MakeConfig(ChassisModel::kMecanum), devices) == ChassisStatus::kOk,
         "valid configuration must be accepted after an invalid PID attempt");
}

void TestStrictOmniStartupAndRecovery() {
  FakeMotor wheels[4];
  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kOmni);
  config.feedback_clock_ms = [] { return 103U; };
  for (auto& wheel : wheels) {
    wheel.feedback_ok = false;
    wheel.state.last_feedback_tick = 102U;
  }
  Expect(chassis.Register(config, {&wheels[0], &wheels[1], &wheels[2], &wheels[3]}) ==
             ChassisStatus::kOk, "register strict omni chassis");
  for (unsigned count : {0U, 2U, 4U}) {
    for (unsigned i = 0; i < count; ++i) wheels[i].feedback_ok = true;
    Expect(chassis.UpdateFeedback(100U) == (count == 4 ? ChassisStatus::kOk :
                                                       ChassisStatus::kInvalidFeedback),
           "new frames during preemption should be usable on arrival");
    Expect(chassis.state() == ChassisState::kRegistered &&
               chassis.feedback().health.valid_mask == (1U << count) - 1U,
           "partial first frames must not lock out later polls");
  }
  const auto run = [&] {
    Expect(chassis.Enable() == ChassisStatus::kOk &&
               chassis.SetCommand({1.0f, 0, 0}) == ChassisStatus::kOk &&
               chassis.Step(0.002f) == ChassisStatus::kOk &&
               chassis.CommitOutput() == ChassisStatus::kOk &&
               chassis.feedback().health.submitted_mask == 15U,
           "all four wheels should accept output together");
  };
  run();
  wheels[2].state.last_feedback_tick = 82U;
  Expect(chassis.UpdateFeedback(100U) == ChassisStatus::kInvalidFeedback &&
             chassis.state() == ChassisState::kFault &&
             chassis.feedback().health.valid_mask == 11U,
         "one expired sample should stop a running chassis");
  for (const auto& wheel : wheels)
    Expect(!wheel.enabled && wheel.torque_command_nm == 0.0f, "stop the entire group");
  Expect(chassis.Relax() == ChassisStatus::kOk &&
             chassis.UpdateFeedback(101U) == ChassisStatus::kInvalidFeedback &&
             chassis.state() == ChassisState::kRegistered, "wait for the missing wheel");
  wheels[2].state.last_feedback_tick = 103U;
  Expect(chassis.UpdateFeedback(103U) == ChassisStatus::kOk, "poll recovers without reboot");
  run();
}

void TestFeedbackTimestampFreshness() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
    storage[index].state.last_feedback_tick = 100U;
    storage[index].state.feedback_sequence = 1U;
  }

  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kMecanum);
  config.feedback_timeout_ms = 20U;
  Expect(chassis.Register(config, devices) == ChassisStatus::kOk,
         "valid feedback timeout should be accepted");
  Expect(chassis.Enable() == ChassisStatus::kOk,
         "chassis should enable before timestamp validation");
  Expect(chassis.UpdateFeedback(120U) == ChassisStatus::kOk,
         "feedback at the exact timeout boundary should be accepted");
  Expect(chassis.feedback().valid,
         "accepted timestamped feedback should be exposed as valid");

  Expect(chassis.UpdateFeedback(121U) == ChassisStatus::kInvalidFeedback,
         "feedback older than the configured timeout should be rejected");
  Expect(chassis.state() == ChassisState::kFault,
         "stale feedback should fault and relax the chassis");
  Expect(chassis.feedback().health.fault_mask == 15 && chassis.feedback().health.enabled_mask == 0,
         "the fault snapshot should identify every stale wheel after cleanup");
  for (const auto& wheel : storage) {
    Expect(!wheel.enabled,
           "stale feedback fault handling should relax every wheel");
  }
}

void TestFeedbackTimestampWraparound() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
    storage[index].state.last_feedback_tick = UINT32_MAX - 5U;
    storage[index].state.feedback_sequence = 1U;
  }

  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kMecanum);
  config.feedback_timeout_ms = 20U;
  Expect(chassis.Register(config, devices) == ChassisStatus::kOk,
         "wraparound test configuration should register");
  Expect(chassis.Enable() == ChassisStatus::kOk,
         "wraparound test chassis should enable");
  Expect(chassis.UpdateFeedback(10U) == ChassisStatus::kOk,
         "unsigned elapsed-time comparison should handle clock wraparound");
}

void TestContinueWhenOneChassisWheelFeedbackIsLost() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index)
    devices[index] = &storage[index];

  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kMecanum);
  config.continue_on_wheel_feedback_loss = true;
  Expect(chassis.Register(config, devices) == ChassisStatus::kOk,
         "partial-feedback configuration should register");
  Expect(chassis.Enable() == ChassisStatus::kOk,
         "partial-feedback chassis should enable");
  Expect(chassis.UpdateFeedback() == ChassisStatus::kOk,
         "initial wheel samples should be accepted");
  Expect(chassis.SetCommand({0.5f, 0.2f, 0.1f}) == ChassisStatus::kOk,
         "initial chassis command should be accepted");
  Expect(chassis.Step(0.002f) == ChassisStatus::kOk &&
             chassis.CommitOutput() == ChassisStatus::kOk,
         "initial wheel output should commit");

  storage[1].feedback_ok = false;
  Expect(chassis.UpdateFeedback() == ChassisStatus::kOk,
         "one missing wheel sample should not fault configured partial mode");
  Expect(!chassis.feedback().valid && chassis.feedback().substituted_mask == 2 &&
             chassis.feedback().health.valid_mask == 13 && chassis.feedback().health.fault_mask == 2,
         "a substituted speed must not look like a measured body velocity");
  Expect(!chassis.feedback().wheels[1].online,
         "the missing wheel should remain visible as offline");
  Expect(chassis.SetCommand({0.5f, 0.2f, 0.1f}) == ChassisStatus::kOk &&
             chassis.Step(0.002f) == ChassisStatus::kOk,
         "chassis control should continue using the last valid wheel speed");
  Expect(chassis.output().valid,
         "partial feedback should still produce wheel commands");
  Expect(chassis.CommitOutput() == ChassisStatus::kOk,
         "partial-feedback wheel commands should commit");
  Expect(chassis.state() == ChassisState::kEnabled,
         "one missing wheel sample should leave the chassis enabled");
}

void TestFaultRecoveryBoundaries() {
  std::array<FakeMotor, Chassis::kWheelCount> wheels{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t i = 0; i < devices.size(); ++i) devices[i] = &wheels[i];
  auto config = MakeConfig(ChassisModel::kMecanum);
  Chassis chassis;
  wheels[2].register_ok = false;
  Expect(chassis.Register(config, devices) == ChassisStatus::kDeviceError &&
             chassis.Relax() == ChassisStatus::kDeviceError &&
             chassis.Enable() == ChassisStatus::kInvalidState,
         "relax must not turn failed strict registration into a partial enable");
  wheels[2].register_ok = true;
  Expect(chassis.Register(config, devices) == ChassisStatus::kOk &&
             chassis.Enable() == ChassisStatus::kOk && chassis.UpdateFeedback(0) == ChassisStatus::kOk,
         "full registration after correcting a binding should succeed");
  wheels[0].feedback_ok = false;
  wheels[3].state.position_rad = 1.25f;
  Expect(chassis.UpdateFeedback(1) == ChassisStatus::kInvalidFeedback &&
             !chassis.feedback().valid && chassis.feedback().health.valid_mask == 14 &&
             chassis.feedback().wheels[3].position_rad == 1.25f,
         "strict feedback failure should retain the other measured wheels with their mask");
  config.continue_on_wheel_feedback_loss = true;
  Expect(chassis.Register(config, devices) == ChassisStatus::kOk &&
             chassis.Enable() == ChassisStatus::kOk, "degraded setup");
  wheels[2].commit_ok = false;
  Expect(chassis.Relax() == ChassisStatus::kDeviceError &&
             chassis.feedback().health.fault_mask == 4 && chassis.state() == ChassisState::kFault,
         "degraded operation must not mask a failed stop");
}

void TestInvalidFeedbackTimeoutRejected() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
  }

  Chassis chassis;
  auto config = MakeConfig(ChassisModel::kMecanum);
  config.feedback_timeout_ms = 0U;
  Expect(chassis.Register(config, devices) ==
             ChassisStatus::kInvalidConfiguration,
         "zero feedback timeout should be rejected");
  for (const auto& wheel : storage) {
    Expect(!wheel.registered,
           "invalid feedback timeout must fail before device registration");
  }
}

void TestEnableFailureRelaxesRegisteredDevices() {
  std::array<FakeMotor, Chassis::kWheelCount> storage{};
  std::array<IMotor*, Chassis::kWheelCount> devices{};
  for (std::size_t index = 0; index < devices.size(); ++index) {
    devices[index] = &storage[index];
  }
  storage[2].enable_ok = false;

  Chassis chassis;
  Expect(chassis.Register(MakeConfig(ChassisModel::kMecanum), devices) ==
             ChassisStatus::kOk,
         "wheel devices should register before enable failure test");
  Expect(chassis.Enable() == ChassisStatus::kDeviceError,
         "partial wheel enable failure should be reported");
  Expect(chassis.state() == ChassisState::kFault,
         "partial enable failure should fault the module");
  for (const auto& wheel : storage) {
    Expect(!wheel.enabled,
           "partial enable failure should relax every registered wheel");
  }
}

void TestWheelSpeedPlanner() {
  mr::module::chassis::WheelSpeedPlanner<4> planner;
  planner.Configure(2.0f);
  std::array<float, 4> target{{1.0f, -1.0f, 0.0f, 0.0f}};
  std::array<float, 4> planned{};
  Expect(planner.Apply(target, 0.1f, planned),
         "wheel speed planner should accept finite targets");
  Expect(std::fabs(planned[0] - 0.2f) < 1.0e-6f &&
             std::fabs(planned[1] + 0.2f) < 1.0e-6f,
         "wheel speed planner should limit both acceleration directions");
  Expect(planner.Apply(target, 0.1f, planned),
         "wheel speed planner should advance a valid reference");
  Expect(std::fabs(planned[0] - 0.4f) < 1.0e-6f,
         "wheel speed planner should retain state between cycles");
  planner.Reset();
  Expect(planner.Apply(target, 0.1f, planned) &&
             std::fabs(planned[0] - 0.2f) < 1.0e-6f,
         "reset should clear the previous wheel reference");
  Expect(!planner.Apply(target, 0.0f, planned),
         "wheel speed planner should reject a non-positive period");
}

void TestWheelPositionHoldStrategy() {
  mr::module::chassis::WheelPositionHoldConfig config{};
  config.enabled = true;
  config.enter_speed_mps = 0.5f;
  config.enter_still_time_s = 0.01f;
  config.max_position_step_rad = 0.5f;
  config.position_pid.gains = {1.0f, 2.0f, 0.0f, 0.0f};
  config.position_pid.output_limit = mr::comp::cntlr::SymmetricLimit::Abs(3.0f);
  config.position_pid.control_freq_hz = 500.0f;

  mr::module::chassis::WheelPositionHold<4> hold;
  Expect(hold.Configure(config),
         "valid position hold configuration should be accepted");
  std::array<ChassisWheelFeedback, 4> feedback{};
  for (auto& wheel : feedback) {
    wheel.online = true;
    wheel.position_rad = 1.0f;
  }
  std::array<float, 4> torque{};
  Expect(!hold.Update(feedback, true, 0.005f, torque),
         "position hold should wait for its still-time threshold");
  Expect(hold.Update(feedback, true, 0.005f, torque) && hold.active(),
         "position hold should activate after a stable zero command");
  feedback[0].position_rad = 1.2f;
  Expect(hold.Update(feedback, true, 0.002f, torque),
         "active position hold should produce a torque command");
  Expect(torque[0] < 0.0f,
         "position hold should oppose a positive wheel displacement");
  Expect(!hold.Update(feedback, false, 0.002f, torque) && !hold.active(),
         "a non-zero command should leave position hold mode");
}

}  // namespace

int main() {
  TestMecanumModuleFlow();
  TestModelSelectionAndValidation();
  TestEnableFailureRelaxesRegisteredDevices();
  TestInvalidPidRejectedBeforeDeviceRegistration();
  TestStrictOmniStartupAndRecovery();
  TestFeedbackTimestampFreshness();
  TestFeedbackTimestampWraparound();
  TestContinueWhenOneChassisWheelFeedbackIsLost();
  TestInvalidFeedbackTimeoutRejected();
  TestFaultRecoveryBoundaries();
  TestWheelSpeedPlanner();
  TestWheelPositionHoldStrategy();
  if (failures != 0) {
    std::printf("%d chassis module host test(s) failed\n", failures);
    return 1;
  }
  std::printf("chassis module host tests passed\n");
  return 0;
}
