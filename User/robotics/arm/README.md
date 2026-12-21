# robotics/arm

`User/robotics/arm` is the hardware-independent, fixed-size arm algorithm
library. It is intentionally small enough to read from top to bottom and does
not include device, module, BSP, HAL, CAN, or RTOS headers.

## Public Entry

Include `robotics/arm/arm.hpp` for the complete public API. The library is
organized as:

- `core/`: arm types, commands, and status values.
- `model/`: fixed-size joint and arm geometry, limits, and inertial data.
- `kinematics/`: forward kinematics, geometric Jacobian, pose error, and one
  closed-form spherical-wrist IK solver with bounded numerical DLS as fallback.
- `planning/`: synchronized joint trapezoid planning, Cartesian cubic-blend
  planning, and bounded C-space RRT-Connect with caller-supplied collision checking.
- `safety/`: explicit joint and command checks and position clamping.
- `dynamics/`: static gravity compensation and recursive Newton-Euler inverse
  dynamics for motion feedforward.
- `control/`: the high-level `ArmController<DoF>` and Cartesian compliance primitives
  (admittance and impedance).
- `tests/`: host-only regression tests with no firmware dependencies.

The normal control flow is:

```cpp
ArmModel<3> model = MakeModel();
ArmController<3> controller(model, config);
controller.Reset(feedback);
const ArmOutput<3> output = controller.Update(feedback, command, dt_s);
```

`ArmController` owns fixed-size planner state and returns joint-space output.
It never knows how many motors implement a joint. Motor direction, gear ratio,
zero calibration, and multi-motor coupling belong to the motor layer or the
module output adapter.

## Pose Goals in the Current Tool Frame

`core/pose_goal.hpp` defines `PoseGoalFrame` and `PoseGoal`. A goal can be
expressed either in the arm base frame (`kBaseAbsolute`) or relative to the
measured current tool frame (`kCurrentToolRelative`). Call
`ResolvePoseGoalToBase(goal, current_tool_pose, &base_goal)` once when the goal
is accepted. The resolved result is a fixed base-frame transform, so it can be
used for either:

- IK followed by a rest-to-rest joint plan (`JointMoveTask` / quintic planner),
  or
- a Cartesian plan (`CartesianMoveTask` / `CartesianPlanner`).

Do not re-resolve the same relative goal every control cycle against a moving
current pose: that turns it into a continuously moving target and defeats
rest-to-rest planning.

## High-Level Motion Modes

`control/arm_goal_controller.hpp` provides `ArmGoalController<DoF>`. The task
layer only selects a mode and submits the current target; the library owns the
mode state and the corresponding planning path:

| Mode | Submission | Planning/execution |
| --- | --- | --- |
| `kJointFollow` | `SubmitJointFollowTarget(target, velocity)` | `TrackMovingJointTarget` streaming |
| `kJointTarget` | `SubmitJointTarget(target)` | quintic joint planner, rest endpoint |
| `kJointPose` | `SubmitJointPoseTarget(pose, feedback)` or `SubmitJointPoseGoal(goal, feedback)` | resolve once, IK, quintic joint planner |
| `kCartesianPose` | `SubmitCartesianPoseTarget(pose)` or `SubmitCartesianPoseGoal(goal, current_tool_pose)` | resolve once, `CartesianPlanner` |

`kHold`, `kDisabled`, and `kCartesianJog` (manual streaming Cartesian target)
are also provided for application/test modes. `ArmGoalController` exposes
`goal_status()`, `pose_target()`, `ik_joint_target()`, and `ik_result_valid()`
for telemetry. It never talks to motors; applications send the returned
`ArmOutput<DoF>::joint_command` to their motor layer.

When `ArmControllerConfig::enable_position_only_fallback` is explicitly enabled
(default: false), a requested full-pose Cartesian IK solve that ends with
`kNoConvergence` or `kSingularity` is retried once with orientation rows
disabled. This policy lives in `ArmController`, not in the numerical IK
solver. The returned `ArmOutput::position_only_fallback` flag identifies the
degraded cycle. `primary_ik_status` preserves the initial solve status; successful
fallback still reports kOk with position_only_fallback=true. Applications that
require orientation should leave fallback disabled.

The IK result also reports `minimum_singular_value`. Below
`singularity_sigma_safe`, damping is increased continuously up to
`maximum_damping` and `near_singularity` is set. This limits the large
`j4`/`j6` counter-rotation typical of a wrist singularity, but cannot restore
an orientation degree of freedom that is physically lost. A Cartesian planner
should slow down or reroute before the stop threshold; the controller can use
the existing position-only fallback when full-pose convergence is unreliable.

Dynamic feedforward is also a single call:

```cpp
const auto compensation = dynamics::ComputeDynamicCompensation(
    model, feedback.position, feedback.velocity, command.acceleration);
```

It returns the combined gravity, inertia, Coriolis, and centrifugal effort.
Each link model stores mass, center of mass, and a symmetric positive
semidefinite inertia tensor expressed at the center of mass in the link frame.
An all-zero inertia tensor remains valid for point-mass models.

Static Cartesian goals use `CartesianPlanner` followed by IK.
`SolveInverseKinematics()` first tries the closed form for full-pose requests
on compatible six-revolute chains. It derives the wrist center and tool offset
from FK, solves the perpendicular shoulder and parallel or antiparallel elbow
axes, then solves the three intersecting wrist axes. It chooses the candidate
closest to the seed that passes joint limits and FK checks. At wrist alignment
it can split the combined outer wrist angle to stay near the seed.
`InverseKinematicsResult::method` reports the solver used. Unsupported geometry,
an unsuccessful closed-form solve, and position-only requests use numerical IK.
For Cartesian commands with both position and orientation, set
`ArmCommand::position_only = false`.

Continuously changing Cartesian targets, such as a remote-control joystick,
set `ArmCommand::streaming_cartesian`. IK generates a joint target; each joint
tracks it with bounded velocity and per-step velocity change (acceleration).
Output acceleration is the actual change of the generated velocity divided by dt.
Reset uses feedback velocity as the initial reference. The IK maximum joint step
also limits per-cycle travel. Reversing an infeasible target may require overshoot;
a position-limit conflict returns failure instead of silently clamping this path.

`ControlMode::kFollowJointInput` takes mapped slave joint coordinates in
`ArmCommand::joint_target`. Entering the mode holds the local arm while it
waits for a fresh sample (`joint_follow_sample_valid`) and a separate takeover
request (`joint_follow_takeover`). Both flags must be true in the same update,
and the mapped target must be finite and within the joint limits. On acceptance,
the controller latches that target even if the request flag clears on the next
cycle. It holds while the local arm slows below `joint_follow_stop_speed`
(default 0.01 in each joint's speed units). It then aligns from its measured pose
with a quintic trajectory whose endpoint speeds and accelerations are zero.
All axes share a duration calculated from the model's velocity and acceleration limits.

After emitting the alignment endpoint, the controller continues from that
reference and tracks the latest valid `joint_target` with the online joint
tracker. An invalid sample leaves the last accepted target in place.
`joint_follow_phase` reports waiting for sample, takeover or stop, then aligning
or tracking. `reached` describes the tracking reference reaching the accepted
target. Gravity effort is computed from the local measured posture in every phase.

The application owns master joint calibration, mapping, stationary sample
detection, command arbitration and sample freshness. It should send a takeover
request with a fresh sample and switch to its hold policy on link loss. To use gravity
compensation in `kHold` as well, enable `ArmControllerConfig::enable_gravity_compensation`.

Failure/hold/disable are explicit safety transitions and may request immediate
zero velocity. The normal streaming acceleration contract does not promise a
physical emergency braking profile. Non-streaming joint/Cartesian replans remain
rest-to-rest plans: request a mode/goal change from a stopped state or implement
application braking first. Cartesian interpolation limits Cartesian motion; it
does not independently guarantee joint-space derivatives after IK.

All Cartesian targets, FK poses, pose errors, tool-origin geometric velocities,
Jacobian rows, and gravity are expressed in the model world frame. BaseTransform
is T_world_base and ToolTransform is T_last_tool. Joint coordinates are rad for
revolute joints and m for prismatic joints. IK task_weights scale world position
rows (m) and orientation rows (rad) before least squares; choose weights and the
mixed joint max_joint_step according to the robot's units, not as dimensionless
interchangeable physical limits. The model is borrowed and must outlive the
controller without mutation; snapshots, IK scratch data and planners use fixed
storage. Configure and update run in one execution context.

## Collision-Aware Planning

`planning::RrtConnectPlanner<DoF, MaxNodes>` searches bounded joint configuration
space with deterministic seeded, bidirectional RRT-Connect. It checks sampled
nodes and interpolated edges. The application supplies a collision callback that
returns true on collision; that callback owns robot link geometry, obstacle
geometry and any sensor-derived map. The library does not infer obstacles or
parse a scene map. Position limits must be configured for every joint. `MaxNodes`
is a compile-time storage bound (default 32); larger searches need explicitly
larger storage and stack/RAM review. A successful path is geometric joint-space
data; time parameterize it with `JointPlanner` before commanding actuators. RRT
output is not inherently smooth or dynamically safe.

## Cartesian Compliance

`control::CartesianAdmittance` converts a measured external world-frame wrench
`[Fx,Fy,Fz,Tx,Ty,Tz]` into bounded Cartesian displacement and velocity using
diagonal virtual mass, damping and stiffness. The caller adds that displacement
to a desired tool pose and uses IK or another Cartesian controller.
`ComputeCartesianImpedance` combines world-frame pose and twist errors with
diagonal stiffness/damping and feed-forward wrench, then maps the resulting
wrench to joint effort with `J^T`. These primitives require calibrated force or
torque feedback, compatible linear/angular units and application-level actuator,
workspace and contact limits. They do not by themselves guarantee safe physical
interaction.

## Host Test

From the repository root:

```powershell
./User/robotics/arm/tests/run_host_tests.ps1
```

The test covers model validation, FK, Jacobian, pose error, analytic and numerical IK,
joint and Cartesian planning, safety, static and dynamic compensation, control,
and continuously changing Cartesian targets.

## Firmware Boundary

The app directly calls `robotics/arm` and controls its motor objects. The app owns
model dimensions, joint objects, command mappings and scheduling. No project
hardware is instantiated by the algorithm library. The algorithm
library does not parse URDF/DH at runtime or contain analytic solver registries.

## Task-Based Arm Commands

`ArmTaskCommand<DoF>` stores one objective at a time in an `ArmTask` variant:
`DisabledTask`, `HoldTask`, `JointMoveTask`, `CartesianMoveTask`, or
`JointFollowTask`. This keeps each target and its options together and lets the
compiler reject combinations such as a Cartesian target with joint-follow flags.
The controller overload converts the selected task to the existing centralized
execution path, so safety checks, IK, planning, and output handling remain shared.
The original `ArmCommand` overload remains available while applications migrate.

Disabled takes effect immediately. Hold captures the measured joint position on
entry. Joint and fixed Cartesian goals use the existing rest-to-rest planners;
streaming Cartesian and joint-follow use their bounded tracking paths. A mode
change therefore starts from the current measured state, but switching away from
a moving trajectory can change the commanded velocity abruptly. Applications
that require velocity-continuous handoffs should request the transition after
stopping, or use a dedicated braking phase before switching tasks.
