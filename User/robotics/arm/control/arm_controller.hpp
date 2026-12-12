#pragma once

// The only high-level runtime controller in the standalone arm library.
// It owns fixed-size planner state, but never knows about motors or buses.

#include <algorithm>
#include <limits>

#include "../core/command.hpp"
#include "../core/types.hpp"
#include "../dynamics/gravity_compensation.hpp"
#include "../kinematics/forward_kinematics.hpp"
#include "../kinematics/inverse_kinematics.hpp"
#include "../model/arm_model.hpp"
#include "../planning/cartesian_planner.hpp"
#include "../planning/joint_planner.hpp"
#include "../planning/quintic_joint_planner.hpp"
#include "../safety/joint_safety.hpp"
#include "component/math/matrix.hpp"
#include "component/math/scalar.hpp"
#include "component/trajectory/online_trapezoid.hpp"
#include "component/trajectory/quintic_blend.hpp"

namespace mr::robotics::arm::control {

template <int DoF>
struct ArmControllerConfig {
  kinematics::InverseKinematicsOptions inverse_kinematics;
  Scalar default_dt_s;
  Scalar max_linear_velocity_m_s;
  Scalar max_angular_velocity_rad_s;
  Scalar max_linear_acceleration_m_s2;
  Scalar max_angular_acceleration_rad_s2;
  bool enable_gravity_compensation;
  bool hold_on_failure;
  bool enable_position_only_fallback;
  // Measured slave speed below which the rest-to-rest alignment may begin.
  Scalar joint_follow_stop_speed = 0.01f;  // rad/s or m/s, per joint type.

  ArmControllerConfig()
      : inverse_kinematics(),
        default_dt_s(0.001f),
        max_linear_velocity_m_s(0.2f),
        max_angular_velocity_rad_s(1.0f),
        max_linear_acceleration_m_s2(0.5f),
        max_angular_acceleration_rad_s2(2.0f),
        enable_gravity_compensation(false),
        hold_on_failure(true),
        enable_position_only_fallback(false) {}
};

template <int DoF>
class ArmController {
  static_assert(DoF > 0, "ArmController requires at least one joint");

 public:
  ArmController(const ArmModel<DoF>& model, const ArmControllerConfig<DoF>& config)
      : model_(model),
        config_(config),
        joint_planner_(),
        cartesian_planner_(),
        last_safe_position_(mr::component::math::matrix::zeros<DoF, 1>()),
        hold_position_(mr::component::math::matrix::zeros<DoF, 1>()),
        active_joint_target_(mr::component::math::matrix::zeros<DoF, 1>()),
        active_cartesian_target_(mr::component::math::matrix::identity<4>()),
        active_mode_(ControlMode::kDisabled),
        plan_elapsed_s_(0.0f),
        initialized_(false),
        configured_(IsModelValid(model) && IsConfigurationValid(config)) {}

  void Reset(const JointState<DoF>& feedback) {
    InvalidatePlans();
    initialized_ = false;
    last_safe_position_ = mr::component::math::matrix::zeros<DoF, 1>();
    hold_position_ = last_safe_position_;
    last_safe_velocity_ = {};
    if (!configured_ || !IsJointStateUsable(feedback) ||
        !safety::IsJointPositionSafe(model_, feedback.position)) {
      return;
    }
    last_safe_position_ = feedback.position;
    last_safe_velocity_ = feedback.velocity;
    hold_position_ = feedback.position;
    initialized_ = true;
  }

  // Task-based API keeps each objective's fields together. The legacy command
  // path remains the single executor so planning and safety stay centralized.
  ArmOutput<DoF> Update(const JointState<DoF>& feedback,
                        const ArmTaskCommand<DoF>& task_command, Scalar dt_s) {
    ArmCommand<DoF> command;
    std::visit([&](const auto& task) {
      using Task = std::decay_t<decltype(task)>;
      if constexpr (std::is_same_v<Task, DisabledTask>) command.mode = ControlMode::kDisabled;
      else if constexpr (std::is_same_v<Task, HoldTask<DoF>>) {
        command.mode = ControlMode::kHold;
        command.effort_feedforward = task.effort_feedforward;
      } else if constexpr (std::is_same_v<Task, JointMoveTask<DoF>>) {
        command.mode = ControlMode::kMoveJoint;
        command.joint_target = task.target;
        command.effort_feedforward = task.effort_feedforward;
      } else if constexpr (std::is_same_v<Task, CartesianMoveTask<DoF>>) {
        command.mode = ControlMode::kMoveCartesian;
        command.pose_target = task.target;
        command.position_only = task.position_only;
        command.streaming_cartesian = task.streaming;
        command.preserve_cartesian_line = task.preserve_line;
        command.effort_feedforward = task.effort_feedforward;
      } else {
        command.mode = ControlMode::kFollowJointInput;
        command.joint_target = task.target;
        command.joint_follow_sample_valid = task.sample_valid;
        command.joint_follow_takeover = task.takeover;
        command.joint_follow_synchronized = task.synchronized;
        command.joint_follow_streaming = task.streaming;
        command.joint_follow_velocity = task.velocity;
      }
    }, task_command.task);
    return Update(feedback, command, dt_s);
  }
  ArmOutput<DoF> Update(const JointState<DoF>& feedback, const ArmCommand<DoF>& command,
                        Scalar dt_s) {
    ArmOutput<DoF> output;
    output.current_pose = CurrentPose(feedback);

    if (!configured_) {
      return MakeFailureOutput(Status::kInvalidModel, output.current_pose);
    }

    const Scalar effective_dt_s = ResolveDt(dt_s);
    if (!mr::component::math::is_finite_scalar(effective_dt_s) || effective_dt_s <= 0.0f ||
        !IsJointStateUsable(feedback) ||
        (command.mode != ControlMode::kFollowJointInput && !IsArmCommandFinite(command)) ||
        !IsControlModeValid(command.mode)) {
      return MakeFailureOutput(Status::kInvalidInput, output.current_pose);
    }

    if (!safety::IsJointPositionSafe(model_, feedback.position)) {
      return MakeFailureOutput(Status::kLimitViolation, output.current_pose);
    }

    if (!initialized_) {
      Reset(feedback);
      if (!initialized_) {
        return MakeFailureOutput(Status::kInvalidInput, output.current_pose);
      }
    }

    switch (command.mode) {
      case ControlMode::kDisabled:
        return UpdateDisabled(feedback, command, output.current_pose);
      case ControlMode::kHold:
        return UpdateHold(feedback, command, output.current_pose);
      case ControlMode::kMoveJoint:
        return UpdateJoint(feedback, command, effective_dt_s, output.current_pose);
      case ControlMode::kMoveCartesian:
        if (command.preserve_cartesian_line) {
          return UpdateCartesianLine(feedback, command, effective_dt_s, output.current_pose);
        }
        cartesian_line_active_ = false;
        if (command.streaming_cartesian) {
          return UpdateStreamingCartesian(command, effective_dt_s, output.current_pose);
        }
        return UpdateCartesian(command, effective_dt_s, output.current_pose);
      case ControlMode::kFollowJointInput:
        return UpdateFollowJointInput(feedback, command, effective_dt_s, output.current_pose);
      default:
        return MakeFailureOutput(Status::kInvalidInput, output.current_pose);
    }
  }

  const ArmModel<DoF>& Model() const { return model_; }
  bool IsConfigured() const { return configured_; }

 private:
  struct CartesianIk {
    kinematics::InverseKinematicsOptions options;
    kinematics::InverseKinematicsResult<DoF> result;
    Status primary_status = Status::kNotConfigured;
    bool position_only_fallback = false;

    void Report(ArmOutput<DoF>& output) const {
      output.primary_ik_status = primary_status;
      output.ik_result_valid = IsOk(result.status);
      if (output.ik_result_valid) output.ik_joint_target = result.position;
      output.near_singularity = result.near_singularity;
      output.position_only_fallback = position_only_fallback;
    }
  };

  CartesianIk SolveCartesianIk(const Transform& target, bool position_only) const {
    kinematics::InverseKinematicsRequest<DoF> request;
    request.target_pose = target;
    request.initial_position = last_safe_position_;

    CartesianIk solve{config_.inverse_kinematics, {}};
    if (position_only)
      solve.options = kinematics::MakePositionOnlyInverseKinematicsOptions(solve.options);
    solve.result = kinematics::SolveInverseKinematics(model_, request, solve.options);
    solve.primary_status = solve.result.status;

    if (position_only || !config_.enable_position_only_fallback ||
        (solve.primary_status != Status::kNoConvergence &&
         solve.primary_status != Status::kSingularity)) return solve;

    const auto fallback = kinematics::MakePositionOnlyInverseKinematicsOptions(solve.options);
    const auto result = kinematics::SolveInverseKinematics(model_, request, fallback);
    if (!IsOk(result.status)) return solve;
    solve.options = fallback;
    solve.result = result;
    solve.position_only_fallback = true;
    return solve;
  }

  ArmOutput<DoF> IkFailure(const CartesianIk& solve, const Transform& current_pose) {
    auto output = MakeFailureOutput(solve.result.status, current_pose);
    solve.Report(output);
    return output;
  }

  static bool IsConfigurationValid(const ArmControllerConfig<DoF>& config) {
    const kinematics::InverseKinematicsOptions& ik = config.inverse_kinematics;
    return mr::component::math::is_positive_scalar(config.default_dt_s) &&
           mr::component::math::is_positive_scalar(config.max_linear_velocity_m_s) &&
           mr::component::math::is_positive_scalar(config.max_angular_velocity_rad_s) &&
           mr::component::math::is_positive_scalar(config.max_linear_acceleration_m_s2) &&
           mr::component::math::is_positive_scalar(config.max_angular_acceleration_rad_s2) &&
           mr::component::math::is_positive_scalar(config.joint_follow_stop_speed) &&
           kinematics::IsInverseKinematicsOptionsValid(ik);
  }

  static bool IsControlModeValid(ControlMode mode) {
    switch (mode) {
      case ControlMode::kDisabled:
      case ControlMode::kHold:
      case ControlMode::kMoveJoint:
      case ControlMode::kMoveCartesian:
      case ControlMode::kFollowJointInput:
        return true;
      default:
        return false;
    }
  }

  static bool JointVectorsEqual(const JointVector<DoF>& lhs, const JointVector<DoF>& rhs) {
    for (int index = 0; index < DoF; ++index) {
      if (lhs[index][0] != rhs[index][0]) {
        return false;
      }
    }
    return true;
  }

  static bool TransformsEqual(const Transform& lhs, const Transform& rhs) {
    for (int row = 0; row < 4; ++row) {
      for (int col = 0; col < 4; ++col) {
        if (lhs(row, col) != rhs(row, col)) {
          return false;
        }
      }
    }
    return true;
  }

  Transform CurrentPose(const JointState<DoF>& feedback) const {
    if (!IsJointStateFinite(feedback) || !IsModelValid(model_)) {
      return mr::component::math::matrix::identity<4>();
    }
    return kinematics::ForwardKinematics(model_, feedback.position);
  }

  Scalar ResolveDt(Scalar dt_s) const {
    if (dt_s == 0.0f) {
      return config_.default_dt_s;
    }
    return dt_s;
  }

  void InvalidatePlans() {
    joint_plan_active_ = false;
    cartesian_plan_active_ = false;
    cartesian_line_active_ = false;
    active_mode_ = ControlMode::kDisabled;
    joint_follow_phase_ = JointFollowPhase::kInactive;
    synchronized_sample_ = {};
    synchronized_streaming_ = false;
    synchronized_retry_s_ = 0.0f;
    plan_elapsed_s_ = 0.0f;
  }

  ArmOutput<DoF> MakeFailureOutput(Status status, const Transform& current_pose) {
    InvalidatePlans();
    last_safe_velocity_ = {};
    ArmOutput<DoF> output;
    output.status = status;
    output.current_pose = current_pose;
    output.reached = false;
    if (!initialized_ || !configured_ || !config_.hold_on_failure ||
        !safety::IsJointPositionSafe(model_, last_safe_position_)) {
      output.joint_command.mode = JointCommandMode::kDisabled;
      output.joint_command.valid = false;
      return output;
    }

    output.joint_command.mode = JointCommandMode::kPositionVelocityEffort;
    output.joint_command.position = last_safe_position_;
    output.joint_command.velocity = mr::component::math::matrix::zeros<DoF, 1>();
    output.joint_command.acceleration = mr::component::math::matrix::zeros<DoF, 1>();
    output.joint_command.effort_feedforward = mr::component::math::matrix::zeros<DoF, 1>();
    output.joint_command.valid = true;
    return output;
  }

  ArmOutput<DoF> UpdateDisabled(const JointState<DoF>& feedback, const ArmCommand<DoF>& command,
                                const Transform& current_pose) {
    (void)command;
    InvalidatePlans();
    hold_position_ = feedback.position;
    last_safe_position_ = feedback.position;
    last_safe_velocity_ = feedback.velocity;
    ArmOutput<DoF> output;
    output.status = Status::kOk;
    output.current_pose = current_pose;
    output.joint_command.position = feedback.position;
    output.joint_command.mode = JointCommandMode::kDisabled;
    output.joint_command.valid = true;
    output.reached = false;
    return output;
  }

  ArmOutput<DoF> UpdateHold(const JointState<DoF>& feedback, const ArmCommand<DoF>& command,
                            const Transform& current_pose) {
    if (active_mode_ != ControlMode::kHold) {
      InvalidatePlans();
      active_mode_ = ControlMode::kHold;
      hold_position_ = feedback.position;
      last_safe_position_ = feedback.position;
    }
    JointCommand<DoF> joint_command = MakePositionCommand(
        hold_position_, mr::component::math::matrix::zeros<DoF, 1>(),
        mr::component::math::matrix::zeros<DoF, 1>(), command.effort_feedforward, true);
    return CompletePositionCommand(joint_command, current_pose, true);
  }

  ArmOutput<DoF> UpdateJoint(const JointState<DoF>& feedback, const ArmCommand<DoF>& command,
                             Scalar dt_s, const Transform& current_pose) {
    if (!safety::IsJointPositionSafe(model_, command.joint_target)) {
      return MakeFailureOutput(Status::kLimitViolation, current_pose);
    }

    const bool new_plan = active_mode_ != ControlMode::kMoveJoint || !joint_plan_active_ ||
                          !JointVectorsEqual(active_joint_target_, command.joint_target);
    if (new_plan) {
      planning::JointPlanRequest<DoF> request;
      request.start = feedback.position;
      request.goal = command.joint_target;
      for (int index = 0; index < DoF; ++index) {
        request.max_velocity[index][0] = model_.Joint(index).limits.max_velocity;
        request.max_acceleration[index][0] = model_.Joint(index).limits.max_acceleration;
      }
      if (!joint_planner_.Configure(request)) {
        return MakeFailureOutput(Status::kNumericalFailure, current_pose);
      }
      active_joint_target_ = command.joint_target;
      active_mode_ = ControlMode::kMoveJoint;
      joint_plan_active_ = true;
      cartesian_plan_active_ = false;
      plan_elapsed_s_ = 0.0f;
    }

    const planning::JointPlanSample<DoF> sample = joint_planner_.Sample(plan_elapsed_s_);
    if (!sample.valid) {
      return MakeFailureOutput(Status::kNumericalFailure, current_pose);
    }

    JointCommand<DoF> joint_command = MakePositionCommand(
        sample.position, sample.velocity, sample.acceleration, command.effort_feedforward, true);
    return CompletePositionCommand(joint_command, current_pose, sample.finished, dt_s);
  }

  ArmOutput<DoF> UpdateCartesian(const ArmCommand<DoF>& command, Scalar dt_s,
                                 const Transform& current_pose) {
    if (!IsTransformValid(command.pose_target)) {
      return MakeFailureOutput(Status::kInvalidInput, current_pose);
    }

    const bool new_plan = active_mode_ != ControlMode::kMoveCartesian || !cartesian_plan_active_ ||
                          !TransformsEqual(active_cartesian_target_, command.pose_target);
    if (new_plan) {
      planning::CartesianPlanRequest request;
      request.start = current_pose;
      request.goal = command.pose_target;
      request.max_linear_velocity_m_s = config_.max_linear_velocity_m_s;
      request.max_angular_velocity_rad_s = config_.max_angular_velocity_rad_s;
      request.max_linear_acceleration_m_s2 = config_.max_linear_acceleration_m_s2;
      request.max_angular_acceleration_rad_s2 = config_.max_angular_acceleration_rad_s2;
      if (!cartesian_planner_.Configure(request)) {
        return MakeFailureOutput(Status::kNumericalFailure, current_pose);
      }
      active_cartesian_target_ = command.pose_target;
      active_mode_ = ControlMode::kMoveCartesian;
      joint_plan_active_ = false;
      cartesian_plan_active_ = true;
      plan_elapsed_s_ = 0.0f;
    }

    const planning::CartesianPlanSample sample = cartesian_planner_.Sample(plan_elapsed_s_);
    if (!sample.valid) {
      return MakeFailureOutput(Status::kNumericalFailure, current_pose);
    }

    const auto ik = SolveCartesianIk(sample.pose, command.position_only);
    if (!IsOk(ik.result.status)) return IkFailure(ik, current_pose);

    auto joint_command = MakePositionCommand(ik.result.position, {}, {},
                                             command.effort_feedforward, false);
    auto output = CompletePositionCommand(joint_command, current_pose, sample.finished, dt_s);
    ik.Report(output);
    return output;
  }

  // Parameterize an XYZ segment before IK. Never filter the solved axes separately.
  ArmOutput<DoF> UpdateCartesianLine(const JointState<DoF>& feedback,
      const ArmCommand<DoF>& command, Scalar dt_s, const Transform& current_pose) {
    using namespace mr::robotics::core;
    if (!command.position_only || !IsTransformValid(command.pose_target))
      return MakeFailureOutput(Status::kInvalidInput, current_pose);
    if (!cartesian_line_active_ || active_mode_ != ControlMode::kMoveCartesian) {
      InvalidatePlans();
      active_mode_ = ControlMode::kMoveCartesian;
      cartesian_line_active_ = true;
      cartesian_line_position_ = TranslationOf(current_pose);
      cartesian_line_speed_ = 0.0f;
      last_safe_position_ = feedback.position;
      last_safe_velocity_ = {};
    }

    const Vec3 remaining = TranslationOf(command.pose_target) - cartesian_line_position_;
    const Scalar distance = remaining.norm();
    Scalar path_acceleration = config_.max_linear_acceleration_m_s2;
    if (cartesian_line_speed_ > 0.0f) {
      for (int i = 0; i < DoF; ++i) {
        const Scalar speed = std::fabs(last_safe_velocity_[i][0]);
        if (speed > 1.0e-6f) {
          // Convert each joint acceleration budget to available path acceleration.
          const Scalar axis_budget = 0.6f * model_.Joint(i).limits.max_acceleration;
          path_acceleration = std::fmin(path_acceleration, axis_budget * cartesian_line_speed_ / speed);
        }
      }
    }
    const Scalar dv = path_acceleration * dt_s;
    const Scalar brake = std::sqrt(2.0f * path_acceleration * distance + dv * dv) - dv;
    const Scalar speed = std::fmin(config_.max_linear_velocity_m_s,
                                  std::fmin(cartesian_line_speed_ + dv, brake));
    const Scalar step = std::fmin(distance, speed * dt_s);
    if (distance <= 1.0e-6f) {
      cartesian_line_speed_ = 0.0f;
      return CompletePositionCommand(MakePositionCommand(last_safe_position_, {}, {},
          command.effort_feedforward, true), current_pose, true);
    }

    auto options = kinematics::MakePositionOnlyInverseKinematicsOptions(config_.inverse_kinematics);
    // Normal pose tolerance is larger than a 2 ms jog step.
    options.position_tolerance = std::fmin(options.position_tolerance, 1.1e-6f);
    options.max_iterations = std::min(options.max_iterations, 12);
    const auto solve_step = [&](Scalar fraction, const JointVector<DoF>& seed) {
      kinematics::InverseKinematicsRequest<DoF> request;
      request.target_pose = TransformFromTranslation(cartesian_line_position_ + remaining * fraction);
      request.initial_position = seed;
      CartesianIk ik{options, kinematics::SolveInverseKinematics(model_, request, options)};
      ik.primary_status = ik.result.status;
      return ik;
    };

    Scalar fraction = step / distance;
    auto ik = solve_step(fraction, last_safe_position_);
    if (!IsOk(ik.result.status)) {
      fraction *= 0.25f;
      ik = solve_step(fraction, last_safe_position_);
      if (!IsOk(ik.result.status)) return HoldCartesianLine(ik, current_pose, ik.result.status);
    }
    const auto probe = ik.result.position - last_safe_position_;
    Scalar lower = 0.0f, upper = 1.0f;
    for (int i = 0; i < DoF; ++i) {
      const auto& limit = model_.Joint(i).limits;
      const Scalar previous = last_safe_velocity_[i][0];
      const Scalar max_dv = 0.9f * limit.max_acceleration * dt_s;
      const Scalar increment = probe[i][0] / dt_s;
      const Scalar low = std::fmax(-limit.max_velocity, previous - max_dv);
      const Scalar high = std::fmin(limit.max_velocity, previous + max_dv);
      if (increment == 0.0f) {
        if (low > 0.0f || high < 0.0f) upper = -1.0f;
        continue;
      }
      lower = std::fmax(lower, std::fmin(low / increment, high / increment));
      upper = std::fmin(upper, std::fmax(low / increment, high / increment));
    }
    if (upper < lower) return HoldCartesianLine(ik, current_pose, Status::kLimitViolation);
    if (upper < 1.0f) {
      fraction *= upper;
      ik = solve_step(fraction, last_safe_position_ + probe * upper);
      if (!IsOk(ik.result.status)) return HoldCartesianLine(ik, current_pose, ik.result.status);
    }

    const auto velocity = (ik.result.position - last_safe_position_) * (1.0f / dt_s);
    const auto acceleration = (velocity - last_safe_velocity_) * (1.0f / dt_s);
    auto joint = MakePositionCommand(ik.result.position, velocity, acceleration,
                                     command.effort_feedforward, true);
    if (!safety::IsJointCommandWithinLimits(model_, joint))
      return HoldCartesianLine(ik, current_pose, Status::kLimitViolation);

    auto output = CompletePositionCommand(joint, current_pose, false);
    if (IsOk(output.status)) {
      cartesian_line_position_ = cartesian_line_position_ + remaining * fraction;
      cartesian_line_speed_ = distance * fraction / dt_s;
    }
    ik.Report(output);
    return output;
  }

  ArmOutput<DoF> HoldCartesianLine(const CartesianIk& ik, const Transform& current_pose, Status status) {
    // An incompatible step cannot be fixed by moving individual joints off the line.
    auto output = MakeFailureOutput(status, current_pose);
    if (output.joint_command.valid) {
      active_mode_ = ControlMode::kMoveCartesian;
      cartesian_line_active_ = true;
      cartesian_line_speed_ = 0.0f;
    }
    ik.Report(output);
    return output;
  }


  ArmOutput<DoF> UpdateStreamingCartesian(const ArmCommand<DoF>& command, Scalar dt_s,
                                          const Transform& current_pose) {
    // A remote target is intentionally different from a fixed pose goal: it
    // changes every cycle, so restarting Cartesian time interpolation would
    // keep sampling the beginning of a new plan. Solve the current bounded
    // target directly and limit the resulting joint step instead.
    InvalidatePlans();
    active_mode_ = ControlMode::kMoveCartesian;
    active_cartesian_target_ = command.pose_target;

    if (!IsTransformValid(command.pose_target)) {
      return MakeFailureOutput(Status::kInvalidInput, current_pose);
    }

    const auto ik = SolveCartesianIk(command.pose_target, command.position_only);
    if (!IsOk(ik.result.status)) return IkFailure(ik, current_pose);

    auto output = TrackJointTarget(ik.result.position, command.effort_feedforward, dt_s,
                                   ik.options.max_joint_step / dt_s, current_pose);
    ik.Report(output);
    return output;
  }

  ArmOutput<DoF> UpdateFollowJointInput(const JointState<DoF>& feedback,
                                        const ArmCommand<DoF>& command, Scalar dt_s,
                                        const Transform& current_pose) {
    if (active_mode_ != ControlMode::kFollowJointInput ||
        follow_synchronized_ != command.joint_follow_synchronized) {
      InvalidatePlans();
      active_mode_ = ControlMode::kFollowJointInput;
      follow_synchronized_ = command.joint_follow_synchronized;
      joint_follow_phase_ = JointFollowPhase::kWaitingForSample;
      hold_position_ = feedback.position;
    }

    const bool sample_valid = command.joint_follow_sample_valid &&
                              safety::IsJointPositionSafe(model_, command.joint_target);
    if (follow_synchronized_) {
      return UpdateSynchronizedJointFollow(feedback, command, sample_valid, dt_s, current_pose);
    }
    if (joint_follow_phase_ == JointFollowPhase::kWaitingForSample ||
        joint_follow_phase_ == JointFollowPhase::kWaitingForTakeover) {
      if (!sample_valid) {
        joint_follow_phase_ = JointFollowPhase::kWaitingForSample;
      } else if (!command.joint_follow_takeover) {
        joint_follow_phase_ = JointFollowPhase::kWaitingForTakeover;
      } else {
        active_joint_target_ = command.joint_target;
        joint_follow_phase_ = JointFollowPhase::kWaitingForStop;
      }
    }

    if (joint_follow_phase_ == JointFollowPhase::kWaitingForStop && IsFeedbackStopped(feedback)) {
      if (!BeginJointFollowAlignment(feedback.position)) {
        return MakeFailureOutput(Status::kNumericalFailure, current_pose);
      }
    }

    if (joint_follow_phase_ == JointFollowPhase::kAligning) {
      return UpdateJointFollowAlignment(feedback, dt_s, current_pose);
    }

    if (joint_follow_phase_ != JointFollowPhase::kTracking) {
      auto hold = MakePositionCommand(hold_position_, {}, {}, {}, true);
      auto output = CompletePositionCommand(hold, current_pose, false, 0.0f, &feedback.position);
      output.joint_follow_phase = joint_follow_phase_;
      return output;
    }

    if (sample_valid) active_joint_target_ = command.joint_target;
    auto output = TrackJointTarget(active_joint_target_, {}, dt_s,
                                   std::numeric_limits<Scalar>::infinity(), current_pose,
                                   &feedback.position);
    output.joint_follow_phase = joint_follow_phase_;
    return output;
  }

  ArmOutput<DoF> UpdateSynchronizedJointFollow(const JointState<DoF>& feedback,
      const ArmCommand<DoF>& command, bool sample_valid, Scalar dt_s,
      const Transform& current_pose) {
    if (command.joint_follow_takeover && command.joint_follow_streaming && sample_valid &&
        IsJointVectorFinite(command.joint_follow_velocity)) {
      auto start = synchronized_sample_;
      if (!start.valid) {
        start.position = feedback.position;
        start.velocity = feedback.velocity;
      }
      const auto next = planning::TrackMovingJointTarget(
          model_, start, command.joint_target, command.joint_follow_velocity, dt_s);
      if (next.valid) {
        synchronized_streaming_ = true;
        synchronized_retry_s_ = 0.0f;
        active_joint_target_ = command.joint_target;
        return SendSynchronizedSample(next, feedback, current_pose, false);
      }
    }
    const bool active = synchronized_sample_.valid;
    const auto& goal = sample_valid ? command.joint_target : active_joint_target_;
    const bool changed = sample_valid && !JointVectorsEqual(active_joint_target_, command.joint_target);
    synchronized_retry_s_ = std::fmax(0.0f, synchronized_retry_s_ - dt_s);
    if ((sample_valid || synchronized_streaming_) && command.joint_follow_takeover &&
        (!active || changed || synchronized_streaming_) &&
        synchronized_retry_s_ == 0.0f) {
      auto start = synchronized_sample_;
      if (!active) {
        start.position = feedback.position;
        start.velocity = feedback.velocity;
      }
      if (synchronized_planner_.TryConfigure(model_, start, goal, dt_s)) {
        active_joint_target_ = goal;
        synchronized_sample_.valid = true;
        synchronized_streaming_ = false;
      } else {
        synchronized_retry_s_ = 0.010f;
      }
    }
    if (!synchronized_sample_.valid) {
      joint_follow_phase_ = !sample_valid ? JointFollowPhase::kWaitingForSample :
          (command.joint_follow_takeover ? JointFollowPhase::kWaitingForStop :
                                          JointFollowPhase::kWaitingForTakeover);
      auto hold = MakePositionCommand(hold_position_, {}, {}, {}, true);
      auto output = CompletePositionCommand(hold, current_pose, false, 0.0f, &feedback.position);
      output.joint_follow_phase = joint_follow_phase_;
      return output;
    }

    if (synchronized_streaming_) {
      // Keep braking under the same limits until a shared stop curve is feasible.
      const auto next = planning::TrackMovingJointTarget(model_, synchronized_sample_, goal, {}, dt_s);
      if (!next.valid) return MakeFailureOutput(Status::kLimitViolation, current_pose);
      return SendSynchronizedSample(next, feedback, current_pose, false);
    }
    const auto sample = synchronized_planner_.Advance(dt_s);
    return SendSynchronizedSample(sample, feedback, current_pose, sample.finished && sample_valid &&
                                  JointVectorsEqual(active_joint_target_, command.joint_target));
  }

  ArmOutput<DoF> SendSynchronizedSample(const planning::JointPlanSample<DoF>& sample,
      const JointState<DoF>& feedback, const Transform& current_pose, bool reached) {
    synchronized_sample_ = sample;
    auto position = MakePositionCommand(sample.position, sample.velocity, sample.acceleration, {}, true);
    auto output = CompletePositionCommand(position, current_pose, reached, 0.0f, &feedback.position);
    if (IsOk(output.status)) {
      joint_follow_phase_ = reached ? JointFollowPhase::kTracking : JointFollowPhase::kAligning;
    }
    output.joint_follow_phase = joint_follow_phase_;
    return output;
  }

  bool IsFeedbackStopped(const JointState<DoF>& feedback) const {
    for (int index = 0; index < DoF; ++index) {
      const Scalar stop_speed = std::fmin(config_.joint_follow_stop_speed,
                                         model_.Joint(index).limits.max_velocity);
      if (std::fabs(feedback.velocity(index, 0)) > stop_speed) return false;
    }
    return true;
  }

  bool BeginJointFollowAlignment(const JointVector<DoF>& start) {
    double duration = 0.0;
    for (int index = 0; index < DoF; ++index) {
      const auto& limits = model_.Joint(index).limits;
      const double travel = static_cast<double>(active_joint_target_(index, 0)) - start(index, 0);
      const double axis_duration = mr::comp::traj::quintic_blend_duration_from_limits(
          travel, limits.max_velocity, limits.max_acceleration);
      if (axis_duration < 0.0) return false;
      duration = std::fmax(duration, axis_duration);
    }
    hold_position_ = start;
    follow_alignment_duration_s_ = duration;
    follow_alignment_elapsed_s_ = 0.0;
    joint_follow_phase_ = JointFollowPhase::kAligning;
    return true;
  }

  ArmOutput<DoF> UpdateJointFollowAlignment(const JointState<DoF>& feedback, Scalar dt_s,
                                            const Transform& current_pose) {
    JointVector<DoF> position = active_joint_target_;
    JointVector<DoF> velocity{};
    JointVector<DoF> acceleration{};
    const auto sample = mr::comp::traj::sample_quintic_blend(
        follow_alignment_elapsed_s_, follow_alignment_duration_s_);
    if (!sample.valid) return MakeFailureOutput(Status::kNumericalFailure, current_pose);
    if (!sample.finished) {
      for (int index = 0; index < DoF; ++index) {
        const double start = hold_position_(index, 0);
        const double travel = static_cast<double>(active_joint_target_(index, 0)) - start;
        position(index, 0) = static_cast<Scalar>(start + travel * sample.s);
        velocity(index, 0) = static_cast<Scalar>(travel * sample.ds);
        acceleration(index, 0) = static_cast<Scalar>(travel * sample.dds);
      }
    }

    auto command = MakePositionCommand(position, velocity, acceleration, {}, true);
    auto output = CompletePositionCommand(command, current_pose, false, 0.0f, &feedback.position);
    if (!IsOk(output.status)) return output;
    if (sample.finished) {
      joint_follow_phase_ = JointFollowPhase::kTracking;
    } else {
      follow_alignment_elapsed_s_ += dt_s;
    }
    output.joint_follow_phase = joint_follow_phase_;
    return output;
  }

  ArmOutput<DoF> TrackJointTarget(const JointVector<DoF>& target,
                                  const JointVector<DoF>& effort_feedforward, Scalar dt_s,
                                  Scalar max_tracking_velocity, const Transform& current_pose,
                                  const JointVector<DoF>* gravity_feedback = nullptr) {
    JointVector<DoF> position = last_safe_position_;
    JointVector<DoF> velocity = last_safe_velocity_;
    JointVector<DoF> acceleration;
    bool reached = true;
    for (int index = 0; index < DoF; ++index) {
      const auto& limits = model_.Joint(index).limits;
      const Scalar max_velocity = std::fmin(limits.max_velocity, max_tracking_velocity);
      const auto axis = mr::comp::traj::update_trapezoid_axis(
          last_safe_position_(index, 0), target(index, 0), &velocity(index, 0),
          max_velocity, limits.max_acceleration, dt_s, 1.0e-6f);
      if (!axis.valid) return MakeFailureOutput(Status::kLimitViolation, current_pose);
      position(index, 0) = axis.position;
      acceleration(index, 0) = static_cast<Scalar>(
          (static_cast<double>(velocity(index, 0)) - last_safe_velocity_(index, 0)) / dt_s);
      reached = reached && axis.reached;
    }

    JointCommand<DoF> joint_command =
        MakePositionCommand(position, velocity, acceleration, effort_feedforward, true);
    // Clamping a position here would break the velocity/acceleration contract.
    if (!safety::IsJointCommandWithinLimits(model_, joint_command))
      return MakeFailureOutput(Status::kLimitViolation, current_pose);
    return CompletePositionCommand(joint_command, current_pose, reached, 0.0f, gravity_feedback);
  }

  ArmOutput<DoF> CompletePositionCommand(JointCommand<DoF> command,
                                         const Transform& current_pose, bool reached,
                                         Scalar plan_step_s = 0.0f,
                                         const JointVector<DoF>* gravity_feedback = nullptr) {
    // Joint-input following always compensates gravity at the measured posture.
    const Status status = gravity_feedback != nullptr || config_.enable_gravity_compensation
        ? AddGravityCompensation(gravity_feedback ? *gravity_feedback : command.position,
                                 &command.effort_feedforward)
        : Status::kOk;
    if (!IsOk(status)) return MakeFailureOutput(status, current_pose);

    auto output = FinishCommand(status, command, current_pose, reached);
    if (output.status == Status::kOk || output.status == Status::kLimitViolation) {
      last_safe_position_ = output.joint_command.position;
      last_safe_velocity_ = output.joint_command.velocity;
      if (!reached) plan_elapsed_s_ += plan_step_s;
    }
    return output;
  }

  JointCommand<DoF> MakePositionCommand(const JointVector<DoF>& position,
                                        const JointVector<DoF>& velocity,
                                        const JointVector<DoF>& acceleration,
                                        const JointVector<DoF>& effort_feedforward,
                                        bool include_velocity) const {
    JointCommand<DoF> command;
    command.position = position;
    command.velocity = velocity;
    command.acceleration = acceleration;
    command.effort_feedforward = effort_feedforward;
    command.mode =
        include_velocity ? JointCommandMode::kPositionVelocityEffort : JointCommandMode::kPosition;
    command.valid = true;
    return command;
  }

  Status AddGravityCompensation(const JointVector<DoF>& position,
                                JointVector<DoF>* effort_feedforward) const {
    if (effort_feedforward == nullptr || !IsJointVectorFinite(*effort_feedforward)) {
      return Status::kInvalidInput;
    }
    const dynamics::GravityResult<DoF> gravity =
        dynamics::ComputeGravityCompensation(model_, position);
    if (!IsOk(gravity.status)) {
      return gravity.status;
    }
    *effort_feedforward += gravity.effort;
    return IsJointVectorFinite(*effort_feedforward) ? Status::kOk : Status::kNumericalFailure;
  }

  ArmOutput<DoF> FinishCommand(Status status, JointCommand<DoF> command,
                               const Transform& current_pose, bool reached) {
    ArmOutput<DoF> output;
    output.status = status;
    output.current_pose = current_pose;
    output.reached = reached;
    if (!safety::IsJointCommandWithinLimits(model_, command)) {
      const JointVector<DoF> clamped_position =
          safety::ClampJointPosition(model_, command.position);
      command.position = clamped_position;
      if (!safety::IsJointPositionSafe(model_, command.position) ||
          !safety::IsJointVelocitySafe(model_, command.velocity) ||
          !safety::IsJointAccelerationSafe(model_, command.acceleration) ||
          !safety::IsCommandFinite(command)) {
        return MakeFailureOutput(Status::kLimitViolation, current_pose);
      }
      status = Status::kLimitViolation;
      output.status = status;
    }
    output.joint_command = command;
    return output;
  }

  const ArmModel<DoF>& model_;
  ArmControllerConfig<DoF> config_;
  planning::JointPlanner<DoF> joint_planner_;
  planning::CartesianPlanner cartesian_planner_;
  JointVector<DoF> last_safe_position_;
  JointVector<DoF> last_safe_velocity_{};
  JointVector<DoF> hold_position_;
  JointVector<DoF> active_joint_target_;
  Transform active_cartesian_target_;
  ControlMode active_mode_;
  Scalar plan_elapsed_s_;
  double follow_alignment_elapsed_s_ = 0.0;
  double follow_alignment_duration_s_ = 0.0;
  planning::QuinticJointPlanner<DoF> synchronized_planner_;
  planning::JointPlanSample<DoF> synchronized_sample_;
  Scalar synchronized_retry_s_ = 0.0f;
  bool synchronized_streaming_ = false;
  bool follow_synchronized_ = false;
  JointFollowPhase joint_follow_phase_ = JointFollowPhase::kInactive;
  bool initialized_;
  bool configured_;
  bool joint_plan_active_ = false;
  bool cartesian_plan_active_ = false;
  bool cartesian_line_active_ = false;
  Vec3 cartesian_line_position_{};
  Scalar cartesian_line_speed_ = 0.0f;
};

}  // namespace mr::robotics::arm::control
