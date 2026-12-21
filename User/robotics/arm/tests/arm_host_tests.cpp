#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "robotics/arm/arm.hpp"

namespace {

using mr::component::math::Scalar;
using mr::component::math::matrix::identity;
using mr::robotics::arm::ArmModel;
using mr::robotics::arm::JointModel;
using mr::robotics::arm::JointType;
using mr::robotics::arm::JointVector;
using mr::robotics::arm::IsJointVectorFinite;
using mr::robotics::arm::Transform;
using mr::robotics::arm::kinematics::ComputeJacobian;
using mr::robotics::arm::kinematics::ComputeKinematicFrames;
using mr::robotics::arm::kinematics::ComputePoseError;
using mr::robotics::arm::kinematics::ForwardKinematics;
using mr::robotics::arm::kinematics::InverseKinematicsRequest;
using mr::robotics::arm::kinematics::MakePositionOnlyInverseKinematicsOptions;
using mr::robotics::arm::kinematics::SolveInverseKinematics;
using mr::robotics::arm::planning::CartesianPlanRequest;
using mr::robotics::arm::planning::CartesianPlanner;
using mr::robotics::arm::planning::JointPlanRequest;
using mr::robotics::arm::planning::JointPlanner;
using mr::robotics::arm::safety::ClampJointPosition;
using mr::robotics::arm::safety::IsCommandFinite;
using mr::robotics::arm::safety::IsJointCommandWithinLimits;
using mr::robotics::arm::safety::IsJointPositionSafe;
using mr::robotics::arm::dynamics::ComputeDynamicCompensation;
using mr::robotics::arm::dynamics::ComputeGravityCompensation;
using mr::robotics::arm::control::ArmController;
using mr::robotics::arm::control::ArmControllerConfig;

int failures = 0;

bool CspaceObstacle(const JointVector<2>& q, void*) {
  return q[0][0] > -0.2f && q[0][0] < 0.2f && q[1][0] > -0.55f && q[1][0] < 0.55f;
}


void Expect(bool condition, const char* message) {
  if (!condition) {
    std::printf("FAIL: %s\n", message);
    ++failures;
  }
}

bool Near(Scalar lhs, Scalar rhs, Scalar tolerance = 1.0e-4f) {
  return std::fabs(lhs - rhs) <= tolerance;
}

void TestSphericalWristIk() {
  using namespace mr::robotics::arm;
  using namespace mr::robotics::arm::kinematics;
  using namespace mr::robotics::core;

  JointModel joints[6];
  joints[1].axis_in_joint_frame(1, 0) = 1.0f;
  joints[1].axis_in_joint_frame(2, 0) = 0.0f;
  joints[2].axis_in_joint_frame = -joints[1].axis_in_joint_frame;
  joints[2].parent_to_joint(0, 3) = 0.35f;
  joints[3].parent_to_joint(0, 3) = 0.25f;
  joints[4].axis_in_joint_frame = joints[1].axis_in_joint_frame;
  // The outer wrist axes align at a nonzero middle angle.
  joints[5].parent_to_joint = MakeTransform(RotationFromAxisAngle(joints[4].axis_in_joint_frame, 0.14f), {});
  for (auto& joint : joints) {
    joint.limits.position_enabled = true;
    joint.limits.position_min = -3.14f;
    joint.limits.position_max = 3.14f;
    joint.limits.max_velocity = 3.0f;
    joint.limits.max_acceleration = 2.0f;
  }
  joints[2].limits.position_min = 0.0f;
  const Vec3 tool_xyz = [] {
    Vec3 v{};
    v(1, 0) = -0.0235f;
    v(2, 0) = 0.10f;
    return v;
  }();
  const auto tool = MakeTransform(RotationFromAxisAngle(joints[4].axis_in_joint_frame, 0.3f), tool_xyz);
  const auto base = MakeTransform(RotationFromAxisAngle(joints[3].axis_in_joint_frame, -0.2f), tool_xyz);
  const ArmModel<6> model(joints, base, tool, {});
  JointVector<6> target{};
  target(0, 0) = 0.3f;
  target(1, 0) = -0.4f;
  target(2, 0) = 0.9f;
  target(3, 0) = 0.7f;
  target(4, 0) = 0.5f;
  target(5, 0) = -0.6f;

  InverseKinematicsOptions options;
  options.max_iterations = 1;
  options.position_tolerance = 1.0e-5f;
  options.orientation_tolerance = 1.0e-5f;
  InverseKinematicsRequest<6> solve;
  solve.target_pose = ForwardKinematics(model, target);
  const auto result = SolveInverseKinematics(model, solve, options);
  Expect(IsOk(result.status) && result.method == InverseKinematicsMethod::kSphericalWrist &&
             result.iterations == 0 && IsJointPositionSafe(model, result.position),
         "spherical wrist should solve the full tool pose with a distant seed and honor joint limits");

  target(4, 0) = -0.14f;
  solve.target_pose = ForwardKinematics(model, target);
  solve.initial_position = target;
  solve.initial_position(3, 0) += 0.1f;
  const auto singular = SolveInverseKinematics(model, solve, options);
  Expect(IsOk(singular.status) && singular.method == InverseKinematicsMethod::kSphericalWrist &&
             singular.near_singularity && (singular.position - solve.initial_position).norm() < 0.08f,
         "spherical wrist should take the closest split of J4 and J6 at wrist alignment");

  joints[5].parent_to_joint(0, 3) = 0.025f;
  const ArmModel<6> offset_wrist(joints, base, tool, {});
  solve.target_pose = ForwardKinematics(offset_wrist, target);
  solve.initial_position = target;
  const auto numerical = SolveInverseKinematics(offset_wrist, solve, options);
  Expect(IsOk(numerical.status) && numerical.method == InverseKinematicsMethod::kNumerical,
         "a nonintersecting wrist should use numerical IK");

  solve.target_pose = ForwardKinematics(model, target);
  const auto position_only = SolveInverseKinematics(model, solve,
      MakePositionOnlyInverseKinematicsOptions(options));
  Expect(IsOk(position_only.status) && position_only.method == InverseKinematicsMethod::kNumerical,
         "position-only requests should keep orientation unconstrained");
}

}  // namespace

void TestVectorProjectionUtilities() {
  using mr::component::math::vector3f::angle_about_axis;
  using mr::component::math::fit_periodic_angle;
  using mr::component::math::vector3f::perpendicular_component;
  using mr::component::math::vector3f::project_onto;
  mr::robotics::core::Vec3 vector;
  vector[0][0] = 1.0f;
  vector[1][0] = 2.0f;
  vector[2][0] = 3.0f;
  mr::robotics::core::Vec3 axis;
  axis[1][0] = 2.0f;  // 使用非单位轴，验证工具函数会正确归一化投影比例。
  const auto parallel = project_onto(vector, axis);
  const auto perpendicular = perpendicular_component(vector, axis);
  Expect(Near(parallel[0][0], 0.0f) && Near(parallel[1][0], 2.0f) &&
             Near(parallel[2][0], 0.0f),
         "vector projection works with a non-unit axis");
  Expect(Near(perpendicular[0][0], 1.0f) && Near(perpendicular[1][0], 0.0f) &&
             Near(perpendicular[2][0], 3.0f),
         "perpendicular vector component removes the axis projection");
  mr::robotics::core::Vec3 x_axis;
  x_axis[0][0] = 3.0f;  // angle_about_axis 也应支持非单位转轴。
  mr::robotics::core::Vec3 from;
  from[1][0] = 1.0f;
  mr::robotics::core::Vec3 to;
  to[2][0] = 1.0f;
  Expect(Near(angle_about_axis(x_axis, from, to), mr::component::math::kHalfPi),
         "signed angle about a non-unit axis follows the right-hand convention");

  Scalar fitted = 0.0f;
  Expect(fit_periodic_angle(0.1f, 6.3f, -0.2f, 6.4f, true, fitted) &&
             Near(fitted, 0.1f + mr::component::math::kTwoPi),
         "periodic angle fitting chooses the nearest equivalent inside limits");
  Expect(!fit_periodic_angle(0.1f, 0.1f, 1.0f, 2.0f, true, fitted),
         "periodic angle fitting rejects a range with no equivalent angle");

}
void TestPoseGoalFrameResolution() {
  using namespace mr::robotics::core;
  using namespace mr::robotics::arm;
  constexpr float kHalfPi = 1.57079632679f;
  Vec3 current_rpy{};
  current_rpy[2][0] = kHalfPi;
  Vec3 current_xyz{};
  current_xyz[0][0] = 1.0f;
  current_xyz[1][0] = 2.0f;
  const Transform current = MakeTransform(RotationFromRpy(current_rpy), current_xyz);

  PoseGoal relative{};
  relative.frame = PoseGoalFrame::kCurrentToolRelative;
  relative.xyz_m = {1.0f, 0.0f, 0.0f};
  Transform resolved{};
  Expect(ResolvePoseGoalToBase(relative, current, &resolved),
         "current-tool-relative pose resolves to a base-frame pose");
  const Vec3 position = TranslationOf(resolved);
  Expect(Near(position[0][0], 1.0f) && Near(position[1][0], 3.0f) && Near(position[2][0], 0.0f),
         "relative translation follows the current tool axes");
  Expect(std::fabs(RotationOf(resolved)(1, 0) - 1.0f) < 1.0e-4f,
         "zero relative rotation preserves current tool orientation");
  Expect(!ResolvePoseGoalToBase(relative, Transform{}, &resolved),
         "relative pose rejects an invalid current tool transform");

  PoseGoal absolute{};
  absolute.xyz_m = {0.25f, -0.10f, 0.40f};
  Expect(ResolvePoseGoalToBase(absolute, Transform{}, &resolved),
         "base-absolute pose does not require a current tool transform");
  const Vec3 absolute_position = TranslationOf(resolved);
  Expect(Near(absolute_position[0][0], 0.25f) && Near(absolute_position[1][0], -0.10f) &&
             Near(absolute_position[2][0], 0.40f),
         "base-absolute pose keeps its requested translation");
}
int main() {
  TestPoseGoalFrameResolution();
  TestVectorProjectionUtilities();
  TestSphericalWristIk();
  JointModel joints[2];
  for (int index = 0; index < 2; ++index) {
    joints[index].type = JointType::kRevolute;
    joints[index].parent_to_joint = identity<4>();
    joints[index].parent_to_joint[0][3] = 1.0f;
    joints[index].limits.position_enabled = true;
    joints[index].limits.position_min = -3.14f;
    joints[index].limits.position_max = 3.14f;
    joints[index].limits.max_velocity = 2.0f;
    joints[index].limits.max_acceleration = 4.0f;
  }

  mr::robotics::core::Vec3 gravity =
      mr::component::math::matrix::zeros<3, 1>();
  gravity[2][0] = -9.81f;
  ArmModel<2> model(joints, identity<4>(), identity<4>(), gravity);
  Expect(model.Validate(), "planar model should be valid");

  // Cartesian compliance blocks: bounded force-to-motion admittance and
  // Cartesian impedance mapped through J^T to joint effort.
  mr::robotics::arm::control::CartesianAdmittance admittance;
  mr::robotics::arm::control::CartesianAdmittanceConfig admittance_config;
  for (int axis = 0; axis < 6; ++axis) {
    admittance_config.virtual_mass[axis][0] = 1.0f;
    admittance_config.damping[axis][0] = 0.0f;
    admittance_config.stiffness[axis][0] = 0.0f;
    admittance_config.max_velocity[axis][0] = 10.0f;
    admittance_config.max_displacement[axis][0] = 10.0f;
  }
  Expect(admittance.Configure(admittance_config), "configure Cartesian admittance");
  mr::robotics::arm::Twist6 wrench = mr::component::math::matrix::zeros<6, 1>();
  wrench[0][0] = 1.0f;
  auto compliant = admittance.Update(wrench, 0.1f);
  Expect(compliant.status == mr::robotics::arm::Status::kOk &&
             Near(compliant.velocity[0][0], 0.1f) &&
             Near(compliant.displacement[0][0], 0.01f),
         "admittance integrates external force into bounded displacement");
  wrench[0][0] = std::numeric_limits<float>::quiet_NaN();
  Expect(admittance.Update(wrench, 0.1f).status == mr::robotics::arm::Status::kInvalidInput,
         "admittance rejects non-finite force");

  mr::robotics::arm::control::CartesianImpedanceConfig impedance_config;
  impedance_config.stiffness[1][0] = 10.0f;
  auto impedance_target = mr::robotics::core::MakeTransform(
      mr::robotics::core::RotationFromRpy(mr::component::math::matrix::zeros<3, 1>()),
      mr::robotics::core::Vec3{});
  impedance_target[1][3] = 0.1f;
  const mr::robotics::arm::Twist6 zero_twist = mr::component::math::matrix::zeros<6, 1>();
  const auto impedance = mr::robotics::arm::control::ComputeCartesianImpedance(
      model, JointVector<2>{}, impedance_target, zero_twist, zero_twist,
      impedance_config);
  Expect(impedance.status == mr::robotics::arm::Status::kOk &&
             Near(impedance.effort[0][0], 1.0f, 1.0e-3f) &&
             Near(impedance.effort[1][0], 0.0f, 1.0e-3f),
         "Cartesian impedance maps tool wrench to joints with Jacobian transpose");

  mr::robotics::arm::planning::RrtConnectPlanner<2, 256> rrt;
  mr::robotics::arm::planning::RrtConnectConfig<2, 256> rrt_config;
  rrt_config.max_iterations = 3000;
  rrt_config.max_joint_step = 0.2f;
  rrt_config.edge_check_resolution = 0.025f;
  rrt_config.goal_bias = 0.2f;
  rrt_config.random_seed = 123u;
  JointVector<2> rrt_start{}, rrt_goal{};
  rrt_start[0][0] = -1.0f;
  rrt_goal[0][0] = 1.0f;
  const auto rrt_result = rrt.Plan(model, rrt_start, rrt_goal, CspaceObstacle, nullptr,
                                   rrt_config);
  Expect(rrt_result.status == mr::robotics::arm::Status::kOk &&
             rrt_result.path_size >= 2 &&
             Near(rrt_result.path[0][0][0], rrt_start[0][0]) &&
             Near(rrt_result.path[rrt_result.path_size - 1][0][0], rrt_goal[0][0]),
         "RRT-Connect returns start-to-goal path around a C-space obstacle");
  bool path_collision_free = rrt_result.status == mr::robotics::arm::Status::kOk;
  for (int i = 0; i < rrt_result.path_size; ++i) {
    if (CspaceObstacle(rrt_result.path[i], nullptr)) path_collision_free = false;
    if (i > 0) {
      const float dx = rrt_result.path[i][0][0] - rrt_result.path[i - 1][0][0];
      const float dy = rrt_result.path[i][1][0] - rrt_result.path[i - 1][1][0];
      const int steps = std::max(1, static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy)) / 0.025f)));
      for (int step = 1; step <= steps; ++step) {
        const float alpha = static_cast<float>(step) / steps;
        JointVector<2> q = rrt_result.path[i - 1] +
                           (rrt_result.path[i] - rrt_result.path[i - 1]) * alpha;
        if (CspaceObstacle(q, nullptr)) path_collision_free = false;
      }
    }
  }
  Expect(path_collision_free, "RRT-Connect checks every interpolated edge for collision");

  // Public RPY vectors use the conventional [roll, pitch, yaw] layout while
  // composing Rz(yaw) * Ry(pitch) * Rx(roll).
  mr::robotics::core::Vec3 input_rpy =
      mr::component::math::matrix::zeros<3, 1>();
  input_rpy[0][0] = 0.20f;
  input_rpy[1][0] = -0.30f;
  input_rpy[2][0] = 0.40f;
  const auto rpy_rotation =
      mr::robotics::core::RotationFromRpy(input_rpy);
  const auto recovered_rpy =
      mr::robotics::core::RpyFromRotation(rpy_rotation);
  Expect(Near(recovered_rpy[0][0], input_rpy[0][0]) &&
             Near(recovered_rpy[1][0], input_rpy[1][0]) &&
             Near(recovered_rpy[2][0], input_rpy[2][0]),
         "RPY round trip uses roll pitch yaw vector order");

  JointModel invalid_type_joint = joints[0];
  invalid_type_joint.type = static_cast<JointType>(99U);
  Expect(!mr::robotics::arm::ValidateJointModel(invalid_type_joint),
         "unknown joint type should invalidate the model");

  JointModel asymmetric_inertia_joint = joints[0];
  asymmetric_inertia_joint.inertial.inertia_at_center_of_mass[0][1] = 0.1f;
  Expect(!mr::robotics::arm::ValidateJointModel(asymmetric_inertia_joint),
         "asymmetric inertia tensor should invalidate the model");

  JointModel indefinite_inertia_joint = joints[0];
  indefinite_inertia_joint.inertial.inertia_at_center_of_mass[0][0] = 1.0f;
  indefinite_inertia_joint.inertial.inertia_at_center_of_mass[1][1] = 1.0f;
  indefinite_inertia_joint.inertial.inertia_at_center_of_mass[0][1] = 2.0f;
  indefinite_inertia_joint.inertial.inertia_at_center_of_mass[1][0] = 2.0f;
  Expect(!mr::robotics::arm::ValidateJointModel(indefinite_inertia_joint),
         "indefinite inertia tensor should invalidate the model");

  JointVector<2> position =
      mr::component::math::matrix::zeros<2, 1>();
  const auto pose = ForwardKinematics(model, position);
  Expect(Near(pose[0][3], 2.0f), "zero pose x position");
  Expect(Near(pose[1][3], 0.0f), "zero pose y position");

  position[0][0] = 0.5f;
  const auto rotated_pose = ForwardKinematics(model, position);
  Expect(Near(rotated_pose[0][3], 1.87758f, 2.0e-4f),
         "rotated pose x position");
  Expect(Near(rotated_pose[1][3], 0.47943f, 2.0e-4f),
         "rotated pose y position");

  const auto jacobian = ComputeJacobian(model, position);
  Expect(Near(jacobian(0, 0), -0.47943f, 2.0e-4f),
         "jacobian linear x");
  Expect(Near(jacobian(1, 0), 0.87758f, 2.0e-4f),
         "jacobian linear y");
  Expect(Near(jacobian(5, 0), 1.0f), "jacobian angular z");

  // Compare the translational Jacobian against a central finite difference.
  // This catches frame, axis, and cross-product sign errors in one small test.
  constexpr Scalar kFiniteDifferenceStep = 1.0e-4f;
  for (int column = 0; column < 2; ++column) {
    JointVector<2> plus = position;
    JointVector<2> minus = position;
    plus[column][0] += kFiniteDifferenceStep;
    minus[column][0] -= kFiniteDifferenceStep;
    const Transform plus_pose = ForwardKinematics(model, plus);
    const Transform minus_pose = ForwardKinematics(model, minus);
    for (int row = 0; row < 3; ++row) {
      const Scalar numerical_derivative =
          (plus_pose(row, 3) - minus_pose(row, 3)) /
          (2.0f * kFiniteDifferenceStep);
      Expect(Near(numerical_derivative, jacobian(row, column), 2.0e-3f),
             "jacobian translational finite difference");
    }
  }

  mr::robotics::arm::kinematics::KinematicFrames<2> frames;
  Expect(ComputeKinematicFrames(model, position, &frames) && frames.valid,
         "kinematic frames should be valid");
  JointVector<2> invalid_position = position;
  invalid_position[0][0] = std::numeric_limits<Scalar>::quiet_NaN();
  Expect(!ComputeKinematicFrames(model, invalid_position, &frames) &&
             !frames.valid,
         "failed frame computation should clear valid flag");

  const auto error = ComputePoseError(rotated_pose, pose);
  Expect(error.valid, "pose error should be valid");
  Expect(error.position_norm > 0.1f, "pose error should detect translation");
  Expect(error.orientation_norm > 0.1f, "pose error should detect rotation");

  JointVector<2> target_position =
      mr::component::math::matrix::zeros<2, 1>();
  target_position[0][0] = 0.45f;
  target_position[1][0] = -0.30f;
  const auto target_pose = ForwardKinematics(model, target_position);

  InverseKinematicsRequest<2> request;
  request.target_pose = target_pose;
  request.initial_position =
      mr::component::math::matrix::zeros<2, 1>();
  auto ik_options = MakePositionOnlyInverseKinematicsOptions();
  ik_options.max_iterations = 64;
  ik_options.position_tolerance = 1.0e-4f;
  ik_options.max_joint_step = 0.20f;
  const auto ik_result = SolveInverseKinematics(model, request, ik_options);
  Expect(ik_result.status == mr::robotics::arm::Status::kOk,
         "position-only inverse kinematics should converge");
  const auto solved_pose = ForwardKinematics(model, ik_result.position);
  Expect(Near(solved_pose[0][3], target_pose[0][3], 2.0e-3f),
         "inverse kinematics solved x position");
  Expect(Near(solved_pose[1][3], target_pose[1][3], 2.0e-3f),
         "inverse kinematics solved y position");

  auto invalid_ik_options = ik_options;
  invalid_ik_options.max_joint_step = 0.0f;
  const auto invalid_ik_result =
      SolveInverseKinematics(model, request, invalid_ik_options);
  Expect(invalid_ik_result.status == mr::robotics::arm::Status::kInvalidInput,
         "inverse kinematics rejects zero joint step");

  invalid_ik_options = ik_options;
  invalid_ik_options.task_weights[0][0] = -1.0f;
  const auto negative_weight_result =
      SolveInverseKinematics(model, request, invalid_ik_options);
  Expect(negative_weight_result.status ==
             mr::robotics::arm::Status::kInvalidInput,
         "inverse kinematics rejects negative task weight");

  InverseKinematicsRequest<2> unreachable_request = request;
  unreachable_request.target_pose = identity<4>();
  unreachable_request.target_pose[0][3] = 10.0f;
  const auto unreachable_result =
      SolveInverseKinematics(model, unreachable_request, ik_options);
  Expect(unreachable_result.status == mr::robotics::arm::Status::kNoConvergence,
         "unreachable target should report no convergence");

  InverseKinematicsRequest<2> invalid_start_request = request;
  invalid_start_request.initial_position[0][0] = 4.0f;
  const auto invalid_start_result =
      SolveInverseKinematics(model, invalid_start_request, ik_options);
  Expect(invalid_start_result.status ==
             mr::robotics::arm::Status::kLimitViolation,
         "out-of-limit initial position should be rejected");

  InverseKinematicsRequest<2> nonfinite_start_request = request;
  nonfinite_start_request.initial_position[0][0] =
      std::numeric_limits<Scalar>::quiet_NaN();
  const auto nonfinite_start_result =
      SolveInverseKinematics(model, nonfinite_start_request, ik_options);
  Expect(nonfinite_start_result.status ==
             mr::robotics::arm::Status::kInvalidInput &&
             IsJointVectorFinite(nonfinite_start_result.position),
         "inverse kinematics failure keeps a finite result position");

  JointPlanRequest<2> joint_plan_request;
  joint_plan_request.start = mr::component::math::matrix::zeros<2, 1>();
  joint_plan_request.goal = mr::component::math::matrix::zeros<2, 1>();
  joint_plan_request.goal[0][0] = 1.0f;
  joint_plan_request.goal[1][0] = -0.25f;
  joint_plan_request.max_velocity[0][0] = 1.0f;
  joint_plan_request.max_velocity[1][0] = 0.5f;
  joint_plan_request.max_acceleration[0][0] = 2.0f;
  joint_plan_request.max_acceleration[1][0] = 1.0f;
  JointPlanner<2> joint_planner;
  Expect(joint_planner.Configure(joint_plan_request),
         "joint planner should accept a valid request");
  const auto joint_start_sample = joint_planner.Sample(0.0f);
  Expect(joint_start_sample.valid && !joint_start_sample.finished,
         "joint planner start sample");
  Expect(Near(joint_start_sample.position[0][0], 0.0f),
         "joint planner starts at first joint");
  Expect(Near(joint_start_sample.position[1][0], 0.0f),
         "joint planner starts at second joint");
  for (int sample_index = 0; sample_index <= 20; ++sample_index) {
    const Scalar elapsed =
        joint_planner.Duration() * static_cast<Scalar>(sample_index) / 20.0f;
    const auto sample = joint_planner.Sample(elapsed);
    Expect(sample.valid, "joint planner samples are valid");
    Expect(std::fabs(sample.velocity[0][0]) <=
               joint_plan_request.max_velocity[0][0] + 1.0e-4f,
           "joint planner velocity limit axis one");
    Expect(std::fabs(sample.velocity[1][0]) <=
               joint_plan_request.max_velocity[1][0] + 1.0e-4f,
           "joint planner velocity limit axis two");
    Expect(std::fabs(sample.acceleration[0][0]) <=
               joint_plan_request.max_acceleration[0][0] + 1.0e-4f,
           "joint planner acceleration limit axis one");
    Expect(std::fabs(sample.acceleration[1][0]) <=
               joint_plan_request.max_acceleration[1][0] + 1.0e-4f,
           "joint planner acceleration limit axis two");
  }
  const auto joint_end_sample =
      joint_planner.Sample(joint_planner.Duration() + 0.1f);
  Expect(joint_end_sample.finished, "joint planner end sample");
  Expect(Near(joint_end_sample.position[0][0], 1.0f),
         "joint planner reaches first goal");
  Expect(Near(joint_end_sample.position[1][0], -0.25f),
         "joint planner reaches second goal");

  JointPlanRequest<2> invalid_joint_plan = joint_plan_request;
  invalid_joint_plan.max_velocity[1][0] = 0.0f;
  JointPlanner<2> invalid_joint_planner;
  Expect(!invalid_joint_planner.Configure(invalid_joint_plan),
         "joint planner rejects zero velocity limit");
  Expect(!invalid_joint_planner.Sample(0.1f).valid,
         "invalid joint planner stays invalid");

  CartesianPlanRequest cartesian_request;
  cartesian_request.start = identity<4>();
  mr::robotics::core::Vec3 translation_vector =
      mr::component::math::matrix::zeros<3, 1>();
  translation_vector[0][0] = 0.30f;
  const auto translation =
      mr::robotics::core::TransformFromTranslation(translation_vector);
  mr::robotics::core::Vec3 rotation_axis =
      mr::component::math::matrix::zeros<3, 1>();
  rotation_axis[2][0] = 1.0f;
  const auto rotation = mr::robotics::core::TransformFromAxisAngle(
      rotation_axis, 0.4f);
  cartesian_request.goal = translation * rotation;
  CartesianPlanner cartesian_planner;
  Expect(cartesian_planner.Configure(cartesian_request),
         "Cartesian planner should accept a valid request");
  const auto cartesian_start = cartesian_planner.Sample(0.0f);
  Expect(cartesian_start.valid && !cartesian_start.finished,
         "Cartesian planner start sample");
  Expect(Near(cartesian_start.pose[0][3], cartesian_request.start[0][3]),
         "Cartesian planner starts at requested pose");
  const auto cartesian_mid =
      cartesian_planner.Sample(0.5f * cartesian_planner.Duration());
  Expect(cartesian_mid.valid, "Cartesian planner midpoint sample");
  const auto cartesian_end =
      cartesian_planner.Sample(cartesian_planner.Duration() + 0.1f);
  Expect(cartesian_end.finished, "Cartesian planner end sample");
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      Expect(Near(cartesian_end.pose(row, col),
                  cartesian_request.goal(row, col), 2.0e-4f),
             "Cartesian planner reaches goal pose");
    }
  }

  CartesianPlanRequest invalid_cartesian_request = cartesian_request;
  invalid_cartesian_request.max_linear_velocity_m_s = -1.0f;
  CartesianPlanner invalid_cartesian_planner;
  Expect(!invalid_cartesian_planner.Configure(invalid_cartesian_request),
         "Cartesian planner rejects invalid velocity");

  CartesianPlanRequest zero_distance_cartesian = cartesian_request;
  zero_distance_cartesian.goal = zero_distance_cartesian.start;
  zero_distance_cartesian.max_linear_velocity_m_s = 0.0f;
  Expect(!invalid_cartesian_planner.Configure(zero_distance_cartesian),
         "Cartesian planner validates limits for zero distance");

  JointVector<2> safe_position =
      mr::component::math::matrix::zeros<2, 1>();
  safe_position[0][0] = 4.0f;
  Expect(!IsJointPositionSafe(model, safe_position),
         "unsafe joint position should be rejected");
  const JointVector<2> clamped_position = ClampJointPosition(model, safe_position);
  Expect(Near(clamped_position[0][0], 3.14f),
         "joint position clamp should use model limit");

  mr::robotics::arm::JointCommand<2> joint_command;
  joint_command.valid = true;
  joint_command.mode = mr::robotics::arm::JointCommandMode::kPositionVelocity;
  joint_command.position =
      mr::component::math::matrix::zeros<2, 1>();
  joint_command.velocity =
      mr::component::math::matrix::zeros<2, 1>();
  joint_command.acceleration =
      mr::component::math::matrix::zeros<2, 1>();
  joint_command.effort_feedforward =
      mr::component::math::matrix::zeros<2, 1>();
  Expect(IsCommandFinite(joint_command), "finite joint command");
  Expect(IsJointCommandWithinLimits(model, joint_command),
         "joint command should satisfy model limits");
  joint_command.velocity[0][0] = 3.0f;
  Expect(!IsJointCommandWithinLimits(model, joint_command),
         "joint command velocity limit");
  joint_command.position[0][0] =
      std::numeric_limits<Scalar>::quiet_NaN();
  Expect(!IsCommandFinite(joint_command), "nonfinite joint command");

  JointModel gravity_joint;
  gravity_joint.limits.position_enabled = true;
  gravity_joint.limits.position_min = -3.14f;
  gravity_joint.limits.position_max = 3.14f;
  gravity_joint.limits.max_velocity = 2.0f;
  gravity_joint.limits.max_acceleration = 4.0f;
  gravity_joint.inertial.mass_kg = 1.0f;
  gravity_joint.inertial.center_of_mass[0][0] = 0.5f;
  gravity_joint.inertial.inertia_at_center_of_mass[2][2] = 0.1f;
  mr::robotics::core::Vec3 planar_gravity =
      mr::component::math::matrix::zeros<3, 1>();
  planar_gravity[1][0] = -9.81f;
  JointModel gravity_joints[1] = {gravity_joint};
  ArmModel<1> gravity_model(gravity_joints, identity<4>(), identity<4>(),
                            planar_gravity);
  JointVector<1> gravity_position =
      mr::component::math::matrix::zeros<1, 1>();
  const auto gravity_result =
      ComputeGravityCompensation(gravity_model, gravity_position);
  Expect(gravity_result.status == mr::robotics::arm::Status::kOk,
         "gravity compensation should accept planar model");
  Expect(Near(gravity_result.effort[0][0], 4.905f, 2.0e-3f),
         "gravity compensation should oppose downward torque");
  gravity_position[0][0] = 0.5f * mr::component::math::kPi;
  Transform measured_pose{};
  const auto vertical_gravity_result =
      ComputeGravityCompensation(gravity_model, gravity_position, &measured_pose);
  const auto expected_pose = ForwardKinematics(gravity_model, gravity_position);
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c)
      Expect(Near(measured_pose(r,c), expected_pose(r,c), 1.0e-5f), "gravity frame matches FK");
  Expect(Near(vertical_gravity_result.effort[0][0], 0.0f, 2.0e-3f),
         "gravity compensation at vertical pose");

  gravity_position[0][0] = 0.0f;
  JointVector<1> gravity_velocity =
      mr::component::math::matrix::zeros<1, 1>();
  JointVector<1> gravity_acceleration =
      mr::component::math::matrix::zeros<1, 1>();
  const auto stationary_dynamic_result = ComputeDynamicCompensation(
      gravity_model, gravity_position, gravity_velocity,
      gravity_acceleration);
  Expect(stationary_dynamic_result.status ==
             mr::robotics::arm::Status::kOk &&
             Near(stationary_dynamic_result.effort[0][0],
                  gravity_result.effort[0][0], 2.0e-3f),
         "stationary inverse dynamics should equal gravity compensation");

  gravity_velocity[0][0] = 2.0f;
  gravity_acceleration[0][0] = 3.0f;
  const auto accelerating_dynamic_result = ComputeDynamicCompensation(
      gravity_model, gravity_position, gravity_velocity,
      gravity_acceleration);
  Expect(accelerating_dynamic_result.status ==
             mr::robotics::arm::Status::kOk,
         "dynamic compensation should accept finite motion");
  Expect(Near(accelerating_dynamic_result.effort[0][0], 5.955f, 2.0e-3f),
         "dynamic compensation should include rotational inertia");

  JointModel prismatic_joint;
  prismatic_joint.type = JointType::kPrismatic;
  prismatic_joint.axis_in_joint_frame[0][0] = 1.0f;
  prismatic_joint.axis_in_joint_frame[2][0] = 0.0f;
  prismatic_joint.limits.position_enabled = true;
  prismatic_joint.limits.position_min = -1.0f;
  prismatic_joint.limits.position_max = 1.0f;
  prismatic_joint.limits.max_velocity = 5.0f;
  prismatic_joint.limits.max_acceleration = 10.0f;
  prismatic_joint.inertial.mass_kg = 2.0f;
  JointModel prismatic_joints[1] = {prismatic_joint};
  const mr::robotics::core::Vec3 zero_gravity =
      mr::component::math::matrix::zeros<3, 1>();
  ArmModel<1> prismatic_model(prismatic_joints, identity<4>(), identity<4>(),
                              zero_gravity);
  JointVector<1> prismatic_position =
      mr::component::math::matrix::zeros<1, 1>();
  JointVector<1> prismatic_velocity =
      mr::component::math::matrix::zeros<1, 1>();
  JointVector<1> prismatic_acceleration =
      mr::component::math::matrix::zeros<1, 1>();
  prismatic_acceleration[0][0] = 3.0f;
  const auto prismatic_dynamic_result = ComputeDynamicCompensation(
      prismatic_model, prismatic_position, prismatic_velocity,
      prismatic_acceleration);
  Expect(prismatic_dynamic_result.status ==
             mr::robotics::arm::Status::kOk &&
             Near(prismatic_dynamic_result.effort[0][0], 6.0f),
         "prismatic dynamic compensation should include mass times acceleration");

  JointModel dynamic_joints[2];
  for (int index = 0; index < 2; ++index) {
    dynamic_joints[index].limits.position_enabled = true;
    dynamic_joints[index].limits.position_min = -3.14f;
    dynamic_joints[index].limits.position_max = 3.14f;
    dynamic_joints[index].limits.max_velocity = 5.0f;
    dynamic_joints[index].limits.max_acceleration = 10.0f;
  }
  dynamic_joints[0].inertial.mass_kg = 2.0f;
  dynamic_joints[0].inertial.center_of_mass[0][0] = 0.4f;
  dynamic_joints[0].inertial.inertia_at_center_of_mass[2][2] = 0.05f;
  dynamic_joints[1].parent_to_joint[0][3] = 1.0f;
  dynamic_joints[1].inertial.mass_kg = 1.5f;
  dynamic_joints[1].inertial.center_of_mass[0][0] = 0.3f;
  dynamic_joints[1].inertial.inertia_at_center_of_mass[2][2] = 0.02f;
  ArmModel<2> dynamic_model(dynamic_joints, identity<4>(), identity<4>(),
                            zero_gravity);
  JointVector<2> dynamic_position =
      mr::component::math::matrix::zeros<2, 1>();
  JointVector<2> dynamic_velocity =
      mr::component::math::matrix::zeros<2, 1>();
  JointVector<2> dynamic_acceleration =
      mr::component::math::matrix::zeros<2, 1>();
  dynamic_position[0][0] = 0.2f;
  dynamic_position[1][0] = 0.6f;
  dynamic_velocity[0][0] = 0.7f;
  dynamic_velocity[1][0] = -0.4f;
  dynamic_acceleration[0][0] = 1.2f;
  dynamic_acceleration[1][0] = -0.8f;
  const auto two_link_dynamic_result = ComputeDynamicCompensation(
      dynamic_model, dynamic_position, dynamic_velocity,
      dynamic_acceleration);
  Expect(two_link_dynamic_result.status == mr::robotics::arm::Status::kOk,
         "two-link inverse dynamics should accept valid motion");
  Expect(Near(two_link_dynamic_result.effort[0][0], 3.00188f, 2.0e-3f) &&
             Near(two_link_dynamic_result.effort[1][0], 0.63218f, 2.0e-3f),
         "two-link inverse dynamics should match analytical equations");

  JointModel controller_joints[2];
  for (int index = 0; index < 2; ++index) {
    controller_joints[index].type = JointType::kRevolute;
    controller_joints[index].parent_to_joint = identity<4>();
    controller_joints[index].limits.position_enabled = true;
    controller_joints[index].limits.position_min = -3.14f;
    controller_joints[index].limits.position_max = 3.14f;
    controller_joints[index].limits.max_velocity = 2.0f;
    controller_joints[index].limits.max_acceleration = 4.0f;
  }
  controller_joints[1].parent_to_joint[0][3] = 1.0f;
  Transform controller_tool = identity<4>();
  controller_tool[0][3] = 1.0f;
  ArmModel<2> controller_model(controller_joints, identity<4>(),
                                controller_tool, gravity);

  mr::robotics::arm::JointState<2> feedback;
  feedback.valid = true;
  feedback.position =
      mr::component::math::matrix::zeros<2, 1>();
  feedback.velocity =
      mr::component::math::matrix::zeros<2, 1>();
  feedback.effort =
      mr::component::math::matrix::zeros<2, 1>();
  ArmControllerConfig<2> controller_config;
  controller_config.enable_gravity_compensation = false;
  controller_config.inverse_kinematics =
      mr::robotics::arm::kinematics::MakePositionOnlyInverseKinematicsOptions();
  controller_config.inverse_kinematics.max_iterations = 48;
  controller_config.inverse_kinematics.position_tolerance = 2.0e-3f;
  ArmController<2> controller(controller_model, controller_config);
  Expect(controller.IsConfigured(), "arm controller should be configured");
  controller.Reset(feedback);

  mr::robotics::arm::ArmCommand<2> disabled_command;
  disabled_command.mode = mr::robotics::arm::ControlMode::kDisabled;
  const auto disabled_output = controller.Update(feedback, disabled_command,
                                                  0.01f);
  Expect(disabled_output.status == mr::robotics::arm::Status::kOk,
         "disabled controller update");
  Expect(disabled_output.joint_command.mode ==
             mr::robotics::arm::JointCommandMode::kDisabled,
         "disabled controller command mode");

  mr::robotics::arm::ArmCommand<2> hold_command;
  hold_command.mode = mr::robotics::arm::ControlMode::kHold;
  const auto hold_output = controller.Update(feedback, hold_command, 0.01f);
  Expect(hold_output.status == mr::robotics::arm::Status::kOk,
         "hold controller update");
  Expect(Near(hold_output.joint_command.position[0][0], 0.0f) &&
             Near(hold_output.joint_command.position[1][0], 0.0f),
         "hold controller keeps feedback position");

  mr::robotics::arm::ArmTaskCommand<2> task_hold;
  task_hold.task = mr::robotics::arm::HoldTask<2>{};
  const auto task_hold_output = controller.Update(feedback, task_hold, 0.01f);
  Expect(task_hold_output.status == mr::robotics::arm::Status::kOk,
         "task-based hold controller update");
  mr::robotics::arm::ArmCommand<2> move_joint_command;
  move_joint_command.mode = mr::robotics::arm::ControlMode::kMoveJoint;
  move_joint_command.joint_target =
      mr::component::math::matrix::zeros<2, 1>();
  move_joint_command.joint_target[0][0] = 0.35f;
  move_joint_command.joint_target[1][0] = -0.20f;
  bool joint_reached = false;
  mr::robotics::arm::ArmOutput<2> joint_output;
  for (int iteration = 0; iteration < 120; ++iteration) {
    joint_output = controller.Update(feedback, move_joint_command, 0.01f);
    Expect(joint_output.status == mr::robotics::arm::Status::kOk,
           "move joint controller update");
    if (!joint_output.joint_command.valid) {
      break;
    }
    feedback.position = joint_output.joint_command.position;
    joint_reached = joint_output.reached;
    if (joint_reached) {
      break;
    }
  }
  Expect(joint_reached, "move joint controller reaches target");
  Expect(Near(feedback.position[0][0], 0.35f, 2.0e-3f) &&
             Near(feedback.position[1][0], -0.20f, 2.0e-3f),
         "move joint controller final position");

  mr::robotics::arm::ArmCommand<2> rejected_joint_command =
      move_joint_command;
  rejected_joint_command.joint_target[0][0] = 4.0f;
  const auto rejected_joint_output =
      controller.Update(feedback, rejected_joint_command, 0.01f);
  Expect(rejected_joint_output.status ==
             mr::robotics::arm::Status::kLimitViolation,
         "out-of-limit move joint target is rejected");
  Expect(Near(rejected_joint_output.joint_command.position[0][0],
              feedback.position[0][0], 2.0e-3f),
         "failed move joint holds last safe position");

  mr::robotics::arm::JointVector<2> cartesian_target_position =
      mr::component::math::matrix::zeros<2, 1>();
  cartesian_target_position[0][0] = 0.15f;
  cartesian_target_position[1][0] = -0.10f;
  const Transform cartesian_target_pose =
      ForwardKinematics(controller_model, cartesian_target_position);
  mr::robotics::arm::ArmCommand<2> move_cartesian_command;
  move_cartesian_command.mode =
      mr::robotics::arm::ControlMode::kMoveCartesian;
  move_cartesian_command.pose_target = cartesian_target_pose;
  move_cartesian_command.position_only = true;
  bool cartesian_reached = false;
  mr::robotics::arm::ArmOutput<2> cartesian_output;
  for (int iteration = 0; iteration < 400; ++iteration) {
    cartesian_output =
        controller.Update(feedback, move_cartesian_command, 0.01f);
    if (cartesian_output.status != mr::robotics::arm::Status::kOk) {
      break;
    }
    feedback.position = cartesian_output.joint_command.position;
    cartesian_reached = cartesian_output.reached;
    if (cartesian_reached) {
      break;
    }
  }
  Expect(cartesian_reached, "move Cartesian controller reaches target");
  const Transform cartesian_feedback_pose =
      ForwardKinematics(controller_model, feedback.position);
  Expect(Near(cartesian_feedback_pose[0][3], cartesian_target_pose[0][3],
              5.0e-3f) &&
             Near(cartesian_feedback_pose[1][3], cartesian_target_pose[1][3],
                  5.0e-3f),
         "move Cartesian controller final pose");

  // Streaming Cartesian commands must keep moving while their target changes
  // every cycle; they must not restart a time-based plan at t=0 forever.
  controller.Reset(feedback);
  mr::robotics::arm::ArmCommand<2> streaming_command;
  streaming_command.mode = mr::robotics::arm::ControlMode::kMoveCartesian;
  streaming_command.position_only = true;
  streaming_command.streaming_cartesian = true;
  JointVector<2> streaming_target = feedback.position;
  Scalar first_position = feedback.position[0][0];
  for (int iteration = 0; iteration < 80; ++iteration) {
    streaming_target[0][0] += 0.0025f;
    streaming_command.pose_target =
        ForwardKinematics(controller_model, streaming_target);
    const auto streaming_output =
        controller.Update(feedback, streaming_command, 0.01f);
    Expect(streaming_output.status == mr::robotics::arm::Status::kOk,
           "streaming Cartesian controller update");
    Expect(std::fabs(streaming_output.joint_command.velocity[0][0]) <=
               controller_joints[0].limits.max_velocity + 1.0e-4f,
           "streaming Cartesian joint velocity limit");
    feedback.position = streaming_output.joint_command.position;
  }
  Expect(feedback.position[0][0] > first_position + 0.05f,
         "streaming Cartesian target should advance the joint");

  mr::robotics::arm::ArmCommand<2> unreachable_cartesian_command =
      move_cartesian_command;
  unreachable_cartesian_command.pose_target = identity<4>();
  unreachable_cartesian_command.pose_target[0][3] = 10.0f;
  bool unreachable_failure_seen = false;
  mr::robotics::arm::ArmOutput<2> unreachable_cartesian_output;
  JointVector<2> safe_before_unreachable = feedback.position;
  for (int iteration = 0; iteration < 160; ++iteration) {
    safe_before_unreachable = feedback.position;
    unreachable_cartesian_output =
        controller.Update(feedback, unreachable_cartesian_command, 0.01f);
    if (unreachable_cartesian_output.status !=
        mr::robotics::arm::Status::kOk) {
      unreachable_failure_seen = true;
      break;
    }
    feedback.position = unreachable_cartesian_output.joint_command.position;
  }
  Expect(unreachable_failure_seen,
         "unreachable Cartesian target reports IK failure");
  Expect(Near(unreachable_cartesian_output.joint_command.position[0][0],
              safe_before_unreachable[0][0], 2.0e-3f) &&
             Near(unreachable_cartesian_output.joint_command.position[1][0],
                  safe_before_unreachable[1][0], 2.0e-3f),
         "failed Cartesian move holds last safe position");

  // Mapped input is an online target: new samples do not restart a move.
  using mr::robotics::arm::ControlMode;
  using mr::robotics::arm::Status;
  mr::robotics::arm::control::ArmControllerConfig<1> follow_config;
  mr::robotics::arm::control::ArmController<1> follower(gravity_model, follow_config);
  mr::robotics::arm::JointState<1> local_feedback;
  local_feedback.position[0][0] = 0.4f;
  local_feedback.valid = true;
  auto follow_gravity = ComputeGravityCompensation(gravity_model, local_feedback.position);
  mr::robotics::arm::ArmCommand<1> follow_command;
  follow_command.mode = ControlMode::kFollowJointInput;
  follow_command.effort_feedforward[0][0] = 20.0f;
  using mr::robotics::arm::JointFollowPhase;
  const float follow_dt = 0.01f;
  follow_command.joint_follow_takeover = true;
  follow_command.joint_target[0][0] = std::numeric_limits<Scalar>::quiet_NaN();
  auto alignment = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(alignment.status == Status::kOk &&
             alignment.joint_follow_phase == JointFollowPhase::kWaitingForSample,
         "takeover without a valid sample keeps waiting");
  follow_command.joint_follow_takeover = false;
  follow_command.joint_follow_sample_valid = true;
  follow_command.joint_target[0][0] = 0.7f;
  alignment = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(alignment.joint_follow_phase == JointFollowPhase::kWaitingForTakeover &&
             alignment.joint_command.position[0][0] == 0.4f,
         "valid sample without takeover holds the local arm");
  follow_command.joint_follow_takeover = true;
  follow_command.joint_target[0][0] = 4.0f;
  alignment = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(alignment.status == Status::kOk &&
             alignment.joint_follow_phase == JointFollowPhase::kWaitingForSample,
         "out of range sample cannot start takeover");
  follow_command.joint_target[0][0] = 0.8f;
  local_feedback.velocity[0][0] = 0.05f;
  alignment = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(alignment.joint_follow_phase == JointFollowPhase::kWaitingForStop &&
             alignment.joint_command.position[0][0] == 0.4f,
         "alignment waits for the slave to stop");
  local_feedback.velocity[0][0] = 0.0f;
  follow_command.joint_follow_takeover = false;
  follow_command.joint_target[0][0] = 1.4f;
  alignment = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(alignment.joint_follow_phase == JointFollowPhase::kAligning &&
             alignment.joint_command.position[0][0] == 0.4f &&
             alignment.joint_command.velocity[0][0] == 0.0f &&
             alignment.joint_command.acceleration[0][0] == 0.0f,
         "quintic alignment starts at rest at the measured posture");
  for (int step = 0; step < 250 &&
       alignment.joint_follow_phase == JointFollowPhase::kAligning; ++step) {
    alignment = follower.Update(local_feedback, follow_command, follow_dt);
    Expect(alignment.status == Status::kOk &&
               IsJointCommandWithinLimits(gravity_model, alignment.joint_command),
           "quintic alignment respects model limits");
    Expect(Near(alignment.joint_command.effort_feedforward[0][0],
                follow_gravity.effort[0][0], 1.0e-5f),
           "quintic alignment uses measured gravity compensation");
  }
  Expect(alignment.joint_follow_phase == JointFollowPhase::kTracking &&
             alignment.joint_command.position[0][0] == 0.8f &&
             alignment.joint_command.velocity[0][0] == 0.0f &&
             alignment.joint_command.acceleration[0][0] == 0.0f,
         "alignment reaches the latched target before tracking the next sample");

  float previous_velocity = 0.0f;
  for (int step = 0; step < 80; ++step) {
    follow_command.joint_target[0][0] = step < 30 ? 1.4f + step * 0.004f : -0.8f;
    const auto output = follower.Update(local_feedback, follow_command, follow_dt);
    const auto& joint = output.joint_command;
    Expect(output.status == Status::kOk && joint.valid, "mapped joint input accepted");
    Expect(IsJointCommandWithinLimits(gravity_model, joint), "mapped tracking respects limits");
    Expect(Near(joint.effort_feedforward[0][0], follow_gravity.effort[0][0], 1.0e-5f),
           "mapped tracking uses measured gravity even with global gravity off");
    const float velocity = joint.velocity[0][0];
    Expect(std::fabs(velocity - previous_velocity) <= 0.04001f,
           "mapped tracking bounds acceleration through reversal");
    if (step == 0) {
      Expect(joint.position[0][0] > 0.8f && joint.position[0][0] < 0.801f,
             "mapped tracking continues from the alignment endpoint");
    } else if (step == 29) {
      Expect(joint.position[0][0] > 0.95f, "changing mapped targets still advance the plan");
    } else if (step == 79) {
      Expect(velocity < 0.0f, "mapped tracking reverses without a velocity jump");
    }
    previous_velocity = velocity;
  }
  follow_command.joint_target[0][0] = 4.0f;
  const auto invalid_sample = follower.Update(local_feedback, follow_command, follow_dt);
  Expect(invalid_sample.status == Status::kOk &&
             invalid_sample.joint_follow_phase == JointFollowPhase::kTracking &&
             invalid_sample.joint_command.velocity[0][0] < 0.0f,
         "tracking ignores an out of range update and keeps the last accepted target");
  mr::robotics::arm::ArmCommand<1> follow_hold_command;
  follow_hold_command.mode = ControlMode::kHold;
  follower.Update(local_feedback, follow_hold_command, follow_dt);
  follow_command.joint_target[0][0] = 1.0f;
  Expect(follower.Update(local_feedback, follow_command, follow_dt).joint_follow_phase ==
             JointFollowPhase::kWaitingForTakeover,
         "reentering follow mode requires a new takeover request");

  // 不同行程的关节同步起停，改目标时从当前规划状态衔接。
  mr::robotics::arm::planning::QuinticJointPlanner<2> quintic;
  mr::robotics::arm::planning::JointPlanSample<2> start;
  mr::robotics::arm::JointVector<2> goal{};
  goal[0][0] = 0.8f;
  goal[1][0] = -0.2f;
  constexpr float quintic_dt = 0.002f;
  Expect(quintic.TryConfigure(controller_model, start.position, goal, quintic_dt), "shared quintic configures");
  const auto initial = quintic.Advance(0.0f);
  for (int i = 0; i < 2; ++i)
    Expect(initial.valid && initial.velocity[i][0] == 0 && initial.acceleration[i][0] == 0,
           "position-only plan starts at rest");
  auto running = quintic.Advance(0.2f);
  Expect(running.valid && !running.finished && running.velocity[0][0] > 0.0f &&
             Near(running.position[0][0] / goal[0][0], running.position[1][0] / goal[1][0], 1.0e-5f),
         "unequal joint travels share progress before retarget");
  goal[0][0] = -0.4f;
  goal[1][0] = 0.3f;
  Expect(quintic.TryConfigure(controller_model, running, goal, quintic_dt),
         "moving axes can replan through a reversal");
  auto next = quintic.Advance(0.0f);
  for (int axis = 0; axis < 2; ++axis) {
    Expect(Near(next.position[axis][0], running.position[axis][0], 1.0e-6f) &&
               Near(next.velocity[axis][0], running.velocity[axis][0], 1.0e-5f) &&
               Near(next.acceleration[axis][0], running.acceleration[axis][0], 1.0e-5f),
           "reversal preserves position, velocity and acceleration at the splice");
  }
  int replan_ticks = 0;
  while (replan_ticks < 2500 && !next.finished) {
    ++replan_ticks;
    next = quintic.Advance(quintic_dt);
    for (int i = 0; i < 2; ++i)
      Expect(next.valid && (next.finished || next.velocity[i][0] != 0 || next.acceleration[i][0] != 0),
             "neither reversing axis settles before the shared endpoint");
    Expect(IsJointPositionSafe(controller_model, next.position) &&
               mr::robotics::arm::safety::IsJointVelocitySafe(controller_model, next.velocity) &&
               mr::robotics::arm::safety::IsJointAccelerationSafe(controller_model, next.acceleration),
           "synchronized quintic respects all limits");
  }
  Expect(next.finished && Near(next.time_from_start_s, replan_ticks * quintic_dt, 1.0e-6f),
         "replanning ends on a control tick");
  Expect(next.finished && Near(next.position[0][0], goal[0][0], 1.0e-6f) &&
             Near(next.position[1][0], goal[1][0], 1.0e-6f) &&
             next.velocity[0][0] == 0.0f && next.velocity[1][0] == 0.0f,
         "both axes end stopped at the new target on the same tick");

  Expect(next.acceleration[0][0] == 0 && next.acceleration[1][0] == 0,
         "replanned axes finish at zero acceleration");
  Expect(quintic.TryConfigure(controller_model, goal, start.position, quintic_dt),
         "rest-to-rest return configures");
  auto stopped = quintic.Advance(0.0f);
  int rest_ticks = 0;
  while (!stopped.finished && rest_ticks < 2500) {
    ++rest_ticks;
    stopped = quintic.Advance(quintic_dt);
    Expect(stopped.valid && (stopped.finished ||
               (stopped.velocity[0][0] > 0 && stopped.velocity[1][0] < 0)),
           "both moving axes start on the first tick and move until the last tick");
  }
  Expect(Near(stopped.time_from_start_s, rest_ticks * quintic_dt, 1.0e-6f),
         "rest-to-rest motion ends on a control tick");
  for (int i = 0; i < 2; ++i)
    Expect(stopped.valid && stopped.finished && stopped.position[i][0] == start.position[i][0] &&
               stopped.velocity[i][0] == 0 && stopped.acceleration[i][0] == 0,
           "position-only plan ends at rest");

  ArmController<2> synchronized_follower(controller_model, controller_config);
  mr::robotics::arm::JointState<2> moving_feedback;
  moving_feedback.valid = true;
  moving_feedback.velocity[0][0] = 0.08f;
  mr::robotics::arm::ArmTaskCommand<2> jog_command;
  mr::robotics::arm::JointFollowTask<2> jog;
  jog.sample_valid = jog.takeover = jog.synchronized = true;
  for (int step = 0; step < 600; ++step) {
    if (step % 15 == 0) {
      jog.target[0][0] = 0.01f + step * quintic_dt * 0.3f;
      jog.target[1][0] = -0.5f * jog.target[0][0];
    }
    jog_command.task = jog;
    const auto output = synchronized_follower.Update(moving_feedback, jog_command, quintic_dt);
    Expect(output.status == Status::kOk && IsJointCommandWithinLimits(controller_model, output.joint_command),
           "synchronized jog produces valid commands across repeated replans");
    if (step == 0) {
      Expect(output.joint_follow_phase != JointFollowPhase::kWaitingForStop &&
                 output.joint_command.velocity[0][0] > 0.05f,
             "synchronized entry splices into valid measured motion");
    }
    moving_feedback.position = output.joint_command.position;
    moving_feedback.velocity = output.joint_command.velocity;
  }
  Expect(jog.target[0][0] - moving_feedback.position[0][0] < 0.10f &&
             moving_feedback.velocity[0][0] > 0.15f,
         "running target updates advance without repeated stops");

  // Jog with velocity feedforward, then release to an exact shared endpoint.
  ArmController<2> streaming_follower(controller_model, controller_config);
  mr::robotics::arm::JointState<2> streaming_feedback;
  streaming_feedback.valid = true;
  jog.streaming = true;
  jog.velocity[0][0] = 0.5f;
  jog.velocity[1][0] = -0.25f;
  for (int step = 0; step < 500; ++step) {
    if (step % 15 == 0) {
      jog.target[0][0] = step * quintic_dt * jog.velocity[0][0];
      jog.target[1][0] = step * quintic_dt * jog.velocity[1][0];
    }
    jog_command.task = jog;
    const auto output = streaming_follower.Update(streaming_feedback, jog_command, quintic_dt);
    Expect(output.status == Status::kOk && IsJointCommandWithinLimits(controller_model, output.joint_command),
           "online jog stays within the configured limits");
    streaming_feedback.position = output.joint_command.position;
    streaming_feedback.velocity = output.joint_command.velocity;
  }
  Expect(std::fabs(jog.target[0][0] - streaming_feedback.position[0][0]) < 0.02f &&
             streaming_feedback.velocity[0][0] > 0.35f,
         "velocity feedforward follows a moving joint endpoint without stopping");
  jog.streaming = false;
  // The latest IK at release is between the last jog sample and its preview.
  jog.target[0][0] = 0.50f;
  jog.target[1][0] = -0.25f;
  jog_command.task = jog;
  bool streaming_stop_reached = false;
  for (int step = 0; step < 1000; ++step) {
    const auto output = streaming_follower.Update(streaming_feedback, jog_command, quintic_dt);
    const auto& joint = output.joint_command;
    Expect(output.status == Status::kOk && IsJointCommandWithinLimits(controller_model, joint),
           "release obeys all joint limits");
    for (int axis = 0; axis < 2; ++axis) {
      Expect(std::fabs(joint.velocity[axis][0] - streaming_feedback.velocity[axis][0]) < 0.00802f,
             "switch from online jog to shared stop preserves velocity continuity");
    }
    streaming_feedback.position = joint.position;
    streaming_feedback.velocity = joint.velocity;
    if (output.reached) {
      streaming_stop_reached = Near(joint.position[0][0], 0.5f, 1.0e-6f) &&
          Near(joint.position[1][0], -0.25f, 1.0e-6f) &&
          joint.velocity[0][0] == 0.0f && joint.velocity[1][0] == 0.0f;
      break;
    }
  }
  Expect(streaming_stop_reached, "release reaches the exact endpoint stopped on both joints");

  auto boundary = mr::robotics::arm::planning::JointPlanSample<2>{};
  boundary.position[0][0] = 2.9f;
  boundary.position[1][0] = -2.9f;
  jog.target[0][0] = 3.14f;
  jog.target[1][0] = -3.14f;
  for (int step = 0; step < 1000; ++step) {
    boundary = mr::robotics::arm::planning::TrackMovingJointTarget(
        controller_model, boundary, jog.target, jog.velocity, quintic_dt);
    if (!boundary.valid || !IsJointPositionSafe(controller_model, boundary.position)) break;
  }
  Expect(boundary.valid && IsJointPositionSafe(controller_model, boundary.position) &&
             Near(boundary.position[0][0], 3.14f, 0.002f) &&
             Near(boundary.position[1][0], -3.14f, 0.002f) &&
             std::fabs(boundary.velocity[0][0]) < 0.01f && std::fabs(boundary.velocity[1][0]) < 0.01f,
         "moving targets brake before opposite joint limits even with outward feedforward");

  // The path in XYZ stays on the line, including during joint acceleration limiting.
  auto line_config = controller_config;
  line_config.max_linear_velocity_m_s = 0.3f;
  line_config.max_linear_acceleration_m_s2 = 10.0f;
  ArmController<2> line_controller(controller_model, line_config);
  mr::robotics::arm::JointState<2> line_feedback;
  line_feedback.valid = true;
  line_feedback.position[0][0] = 0.3f;
  line_feedback.position[1][0] = 0.8f;
  const auto line_start = mr::robotics::core::TranslationOf(
      ForwardKinematics(controller_model, line_feedback.position));
  streaming_command.preserve_cartesian_line = true;
  streaming_command.pose_target = mr::robotics::core::TransformFromTranslation(line_start);
  streaming_command.pose_target[0][3] -= 0.18f;
  streaming_command.pose_target[1][3] += 0.10f;
  bool line_reached = false;
  for (int step = 0; step < 2000; ++step) {
    const auto output = line_controller.Update(line_feedback, streaming_command, 0.002f);
    const auto& joint = output.joint_command;
    Expect(output.status == Status::kOk && IsJointCommandWithinLimits(controller_model, joint),
           "reachable Cartesian line advances without hitting a joint-limit hold");
    if (!joint.valid) break;
    const auto point = mr::robotics::core::TranslationOf(ForwardKinematics(controller_model, joint.position));
    const auto delta = point - line_start;
    Expect(std::fabs(0.10f * delta[0][0] + 0.18f * delta[1][0]) < 2.0e-6f,
           "commanded end-effector position stays on the Cartesian line");
    line_feedback.position = joint.position;
    line_feedback.velocity = joint.velocity;
    if (output.reached) { line_reached = true; break; }
  }
  Expect(line_reached, "Cartesian line reaches the target");

  // High-level goal controller: the four motion modes live in the library.
  {
    using mr::robotics::arm::kinematics::InverseKinematicsOptions;
    using mr::robotics::arm::control::ArmGoalController;
    using mr::robotics::arm::control::ArmGoalMode;
    using mr::robotics::arm::control::ArmGoalStatus;
    ArmControllerConfig<2> goal_config = controller_config;
    goal_config.inverse_kinematics = InverseKinematicsOptions{};
    goal_config.inverse_kinematics.position_tolerance = 2.0e-3f;
    goal_config.inverse_kinematics.orientation_tolerance = 2.0e-3f;
    goal_config.inverse_kinematics.max_iterations = 48;
    {
      // 末端位于第二轴轴心，转动第二轴只改变姿态，位置跟踪器无法完成此目标。
      ArmModel<2> wrist(controller_joints, identity<4>(), identity<4>(), gravity);
      ArmGoalController<2> rotate(wrist, goal_config);
      mr::robotics::arm::JointState<2> state{};
      state.valid = true;
      rotate.Reset(state);
      auto q = state.position;
      q[1][0] = 0.1f;
      const auto pose = ForwardKinematics(wrist, q);
      for (int i = 0; i < 200; ++i) {
        Expect(rotate.SubmitCartesianJogTarget(pose, false), "accept orientation jog");
        const auto out = rotate.Update(state, 0.004f);
        Expect(IsOk(out.status) && out.joint_command.valid, "orientation jog output");
        state.position = out.joint_command.position;
        state.velocity = out.joint_command.velocity;
      }
      Expect(std::fabs(state.position[1][0] - 0.1f) < 0.005f &&
             std::fabs(state.position[0][0]) < 0.005f, "rotate wrist at fixed XYZ");
    }
    ArmGoalController<2> goals(controller_model, goal_config);
    mr::robotics::arm::JointState<2> goal_feedback;
    goal_feedback.valid = true;
    goal_feedback.position[0][0] = 0.2f;
    goal_feedback.position[1][0] = 0.4f;
    goals.Reset(goal_feedback);

    mr::robotics::arm::JointVector<2> joint_goal{};
    joint_goal[0][0] = 0.7f;
    joint_goal[1][0] = -0.1f;
    Expect(goals.SubmitJointTarget(joint_goal),
           "goal controller accepts a fixed joint target");
    Expect(goals.mode() == ArmGoalMode::kJointTarget,
           "joint target selects the joint-target mode");
    mr::robotics::arm::ArmOutput<2> goal_output;
    bool joint_reached = false;
    for (int step = 0; step < 2000; ++step) {
      goal_output = goals.Update(goal_feedback, 0.002f);
      Expect(goal_output.status == Status::kOk &&
                 IsJointCommandWithinLimits(controller_model, goal_output.joint_command),
             "joint target goal respects joint limits");
      goal_feedback.position = goal_output.joint_command.position;
      goal_feedback.velocity = goal_output.joint_command.velocity;
      if (goal_output.reached) {
        joint_reached = true;
        break;
      }
    }
    Expect(joint_reached && goal_output.joint_command.velocity[0][0] == 0.0f &&
               goal_output.joint_command.velocity[1][0] == 0.0f &&
               goals.goal_status() == ArmGoalStatus::kHolding,
           "joint target goal reaches the endpoint at rest");

    const auto target_pose =
        mr::robotics::arm::kinematics::ForwardKinematics(controller_model,
                                                         goal_feedback.position);
    Expect(goals.SubmitJointPoseTarget(target_pose, goal_feedback),
           "joint-space pose target resolves through IK");
    Expect(goals.mode() == ArmGoalMode::kJointPose &&
               goals.pose_target_valid() && goals.ik_result_valid(),
           "joint-space pose target stores the resolved pose and IK result");
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.status == Status::kOk && goal_output.reached &&
               goals.goal_status() == ArmGoalStatus::kHolding,
           "joint-space pose target reuses the quintic endpoint path");

    mr::robotics::arm::PoseGoal relative{};
    relative.frame = mr::robotics::arm::PoseGoalFrame::kCurrentToolRelative;
    Expect(goals.SubmitJointPoseGoal(relative, goal_feedback),
           "zero current-tool-relative pose resolves and solves IK");
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.status == Status::kOk && goal_output.reached,
           "current-tool-relative pose goal still uses fixed-target planning");

    Expect(goals.SubmitCartesianPoseTarget(target_pose),
           "Cartesian pose target is accepted");
    Expect(goals.mode() == ArmGoalMode::kCartesianPose,
           "Cartesian pose target selects the Cartesian-planner mode");
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.status == Status::kOk && goal_output.reached &&
               goals.goal_status() == ArmGoalStatus::kHolding,
           "Cartesian pose target finishes through CartesianPlanner");

    mr::robotics::arm::JointVector<2> follow_target{};
    follow_target[0][0] = 0.5f;
    follow_target[1][0] = 0.1f;
    mr::robotics::arm::JointVector<2> follow_velocity{};
    follow_velocity[0][0] = 0.2f;
    follow_velocity[1][0] = -0.1f;
    Expect(goals.SubmitJointFollowTarget(follow_target, follow_velocity),
           "custom-controller joint sample is accepted");
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.status == Status::kOk &&
               goals.mode() == ArmGoalMode::kJointFollow &&
               goals.goal_status() == ArmGoalStatus::kMoving,
           "custom-controller mode tracks a moving joint target");

    goals.SetMode(ArmGoalMode::kHold);
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.status == Status::kOk &&
               goals.goal_status() == ArmGoalStatus::kHolding,
           "hold mode keeps the measured posture");
    goals.SetMode(ArmGoalMode::kDisabled);
    goal_output = goals.Update(goal_feedback, 0.002f);
    Expect(goal_output.joint_command.mode ==
               mr::robotics::arm::JointCommandMode::kDisabled &&
               goals.goal_status() == ArmGoalStatus::kDisabled,
           "disabled mode emits a disabled joint command");
  }

  if (failures != 0) {
    std::printf("arm host tests failed: %d\n", failures);
    return 1;
  }
  std::printf("arm host tests passed\n");
  return 0;
}
