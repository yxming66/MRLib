#include <cassert>
#include "app/gimbal_task.hpp"
#include "device/motor/core/motor_aliases.hpp"

// 仅接管 CMSIS 创建。由测试推进真实 Task、AxisGroup、DM 协议和假 CAN 时钟。
osKernelState_t osKernelGetState() { return osKernelRunning; }
uint32_t osKernelGetTickFreq() { return 1000; }
uint32_t osKernelGetTickCount() { return 0; }
osThreadId_t osThreadNew(osThreadFunc_t, void* context, const osThreadAttr_t*) { return context; }
osStatus_t osDelay(uint32_t) { return osError; }
osStatus_t osDelayUntil(uint32_t) { return osError; }
void osThreadExit() { assert(false); }

namespace {
using namespace mr::motor;
using namespace app;
struct Port final : CanPort {
  uint32_t now = 0, enable = 0, stop = 0, probe = 0, act = 0;
  bool online = false, confirmed = false;
  uint32_t NowMs() const override { return now; }
  int8_t RegisterLatest(uint32_t) override { return DEVICE_OK; }
  int8_t RegisterQueue(uint32_t, uint8_t) override { return DEVICE_ERR; }
  int8_t RegisterIdParser(CanIdParser) override { return DEVICE_ERR; }
  int8_t ReadNext(uint32_t, CanFrame&) override { return DEVICE_ERR; }
  int8_t ReadLatest(uint32_t id, CanFrame& frame) override {
    if (!online) return kCanNoFrame;
    frame = {id, CanFrame::Format::Standard, 8, {0,128,0,128,8,0,30,30}, now, now};
    if (confirmed) frame.data[0] = 0x10;
    return DEVICE_OK;
  }
  int8_t Send(const CanFrame& frame) override {
    if (frame.data[0] == 255 && frame.data[7] == 0xfc) ++enable;
    else if (frame.data[0] == 255 && frame.data[7] == 0xfd) ++stop;
    else if ((frame.data[3] & 15) || frame.data[4] || frame.data[5]) ++act;
    else ++probe;
    return DEVICE_OK;
  }
} port;
GimbalCommand command{};
GimbalImuYaw pose{};
}  // namespace

int main() {
  DmJ4310V1_2Motor yaw({&port, 17, 1}), pitch({&port, 18, 2});
  mr::module::gimbal::YawPitchGimbal gimbal;
  GimbalTask task;
  GimbalTaskConfig cfg;
  cfg.module.axes = {&yaw, &pitch};
  cfg.module.gains = {{{5, 1}, {5, 1}}};
  GimbalTaskIo io;
  io.now_ms = [](void*) { return port.now; };
  io.read_command = [](void*, GimbalCommand* out) { *out = command; return true; };
  io.read_imu_yaw = [](void*, GimbalImuYaw* out) { *out = pose; return true; };
  assert(task.Start(gimbal, io, cfg) && task.Init());
  auto tick = [](GimbalTask& t) { port.now += 2; assert(t.Step(0.002f)); };
  tick(task);
  assert(task.status().heartbeat == 1 && !port.enable && !port.probe);
  pose.valid = command.valid = true;
  tick(task);
  command.enabled = true;
  tick(task);
  assert(task.status().mode == GimbalTaskMode::kWaitingFeedback && port.probe == 2);
  port.online = true;
  tick(task);
  assert(port.enable == 2 && !port.act && task.status().mode == GimbalTaskMode::kWaitingEnable);
  port.confirmed = true;
  tick(task);
  assert(task.status().valid && port.act == 2);
  port.now = 24;
  tick(task);
  assert(!task.status().valid && port.stop == 2 && task.status().release_required);
  pose.timestamp_ms = port.now;
  tick(task);
  assert(port.act == 2 && port.enable == 2);
  command.enabled = false;
  tick(task);
  command.enabled = true;
  tick(task);
  assert(task.status().valid && port.act == 4);
  port.online = false;
  port.now += 22;
  pose.timestamp_ms = port.now;
  tick(task);
  assert(task.status().release_required && !task.status().valid && task.status().health.fault_mask == 3);
  assert(port.stop == 4);  // 掉线故障和返回 Ready 只能发送一组失能帧。
  port.online = true;
  command.enabled = false;
  tick(task);
  command.enabled = true;
  tick(task);
  assert(task.status().valid);
  task.Fault(mr::task::TaskFault::kDeadlineMissed);
  assert(task.status().mode == GimbalTaskMode::kFault && !task.status().valid);
  assert(task.status().fault == mr::task::TaskFault::kDeadlineMissed);
  assert(task.status().health.valid_mask == 3 && !task.status().health.enabled_mask);
  assert(task.status().release_required && port.stop == 6);
}
