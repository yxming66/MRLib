# Chassis module

`Chassis` directly binds caller-owned `mr::motor::IMotor` instances. Wheel geometry, per-wheel radius, inverse/forward kinematics, wheel speed control and torque output all live in this module; there is no separate wheel device wrapper.

Configure `ChassisConfig::kinematics`, `wheel_radius_m`, speed limits and wheel velocity PID, then call `Register(config, motors)` in kinematic wheel order. Motor objects retain motor-specific configuration, including any motor-side gearbox ratio. The chassis reads motor output-shaft position, speed and torque from `MotorState`, converts angular speed to wheel-edge linear speed using its configured radius, and runs chassis kinematics in m/s and rad/s.

The periodic flow is `UpdateFeedback(now_ms) -> SetCommand(body_velocity) -> Step(dt_s) -> CommitOutput()`. `CommitOutput()` stages torque commands on each motor; the shared motor command bus performs the actual CAN transmission.
