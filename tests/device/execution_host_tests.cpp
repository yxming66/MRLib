#include <cassert>
#include <cmath>
#include "device/wheel/wheel.hpp"
#include "device/motor/core/motor_state.hpp"

namespace {
bool Near(float a, float b) { return std::fabs(a-b)<1e-4f; }
struct Drive {
  mr::motor::MotorState state{};
  float torque=0; bool pending=false; int updates=0;
  int8_t Register(){return 0;} int8_t Enable(){return 0;} int8_t Relax(){return 0;}
  int8_t Update(){++updates; return 0;}
  auto GetState() const { return state; }
  int8_t SetTorque(float value){torque=value; pending=true; return 0;}
  int8_t CommitCommand(){pending=false; return 0;}
  bool HasPendingCommand() const{return pending;}
  void ClearPendingCommand(){pending=false;}
};
void TestWheel() {
  Drive drive;
  drive.state.online=drive.state.feedback_valid=drive.state.position_valid=true;
  drive.state.position_rad=2; drive.state.velocity_rad_s=10; drive.state.torque_nm=3;
  drive.state.feedback_sequence=5; drive.state.last_feedback_tick=20;
  mr::wheel::MotorWheel<Drive> wheel(drive,0.1f);
  mr::wheel::WheelFeedback state;
  assert(wheel.Register()==0 && wheel.UpdateFeedback(state)==0);
  assert(Near(state.linear_velocity_mps,1) && state.sequence==5 && state.timestamp_ms==20);
  assert(wheel.SetTorque(4)==0 && Near(drive.torque,4));
  assert(wheel.UpdateCommand()==0 && drive.updates==1);
  drive.state.feedback_valid=false;
  assert(wheel.UpdateFeedback(state)!=0 && !state.online && !drive.pending);
  mr::wheel::MotorWheel<Drive> invalid(drive,0);
  assert(invalid.Register()!=0);
}
}
int main(){TestWheel();}
