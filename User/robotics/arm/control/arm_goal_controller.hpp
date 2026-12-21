#pragma once

// High-level arm goal/mode interface. This is the library layer that owns:
//   - the four motion modes (custom joint follow, joint target, joint-space
//     pose target, Cartesian pose target),
//   - one-shot resolution of base/tool-relative PoseGoal values,
//   - IK for joint-space pose goals,
//   - conversion of the selected mode into an ArmTaskCommand.
// The application layer only supplies measured feedback, selects a mode and
// sends the resulting JointCommand to its motors.

#include <cstdint>

#include "../core/command.hpp"
#include "../core/pose_goal.hpp"
#include "../core/status.hpp"
#include "../core/types.hpp"
#include "../kinematics/forward_kinematics.hpp"
#include "../kinematics/inverse_kinematics.hpp"
#include "../model/arm_model.hpp"
#include "../safety/joint_safety.hpp"
#include "arm_controller.hpp"

namespace mr::robotics::arm::control {

enum class ArmGoalMode : uint8_t {
  kDisabled = 0,
  kHold,          // Hold the current posture / apply only gravity feedforward.
  kJointFollow,   // Custom controller: streaming joint target (TrackMovingJointTarget).
  kJointTarget,   // Fixed joint target: quintic joint planning.
  kJointPose,     // Fixed pose target: resolve once, IK, then quintic joint planning.
  kCartesianPose, // Fixed pose target: resolve once, then CartesianPlanner.
  kCartesianJog,  // Streaming Cartesian target for manual jogging.
};

enum class ArmGoalStatus : uint8_t {
  kDisabled = 0,
  kIdle,
  kUnavailable,
  kBusy,
  kInvalidGoal,
  kNoSolution,
  kPlannerError,
  kMoving,
  kHolding,
};

template <int DoF>
class ArmGoalController {
 public:
  ArmGoalController(const ArmModel<DoF>& model, const ArmControllerConfig<DoF>& config)
      : model_(model), config_(config), controller_(model, config) {}

  void Reset(const JointState<DoF>& feedback) {
    controller_.Reset(feedback);
    ClearGoalState();
    mode_ = ArmGoalMode::kDisabled;
    goal_status_ = ArmGoalStatus::kDisabled;
  }

  // Switching mode invalidates the previous target. Calling it with the current
  // mode is a no-op so task layers can apply a selected mode every cycle.
  void SetMode(ArmGoalMode mode) {
    if (mode == mode_) return;
    SelectMode(mode);
    goal_status_ = (mode == ArmGoalMode::kDisabled) ? ArmGoalStatus::kDisabled
                                                     : ArmGoalStatus::kIdle;
  }

  ArmGoalMode mode() const { return mode_; }
  ArmGoalStatus goal_status() const { return goal_status_; }
  const ArmModel<DoF>& Model() const { return model_; }

  const Transform& pose_target() const { return pose_target_; }
  bool pose_target_valid() const { return pose_target_valid_; }
  const JointVector<DoF>& ik_joint_target() const { return ik_joint_target_; }
  bool ik_result_valid() const { return ik_valid_; }

  // Fixed joint target. The controller plans it with the quintic joint planner
  // from the measured state to a rest endpoint.
  bool SubmitJointTarget(const JointVector<DoF>& target) {
    if (!IsJointVectorFinite(target) ||
        !safety::IsJointPositionSafe(model_, target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    SelectMode(ArmGoalMode::kJointTarget);
    active_joint_target_ = target;
    active_joint_valid_ = true;
    ik_joint_target_ = target;
    ik_valid_ = true;
    pose_target_valid_ = false;
    goal_status_ = ArmGoalStatus::kIdle;
    return true;
  }

  // Joint-space pose target, already expressed in the base frame. The pose is
  // solved once here and becomes a fixed joint target for the quintic planner.
  bool SubmitJointPoseTarget(const Transform& base_target,
                             const JointState<DoF>& feedback) {
    if (!IsJointStateUsable(feedback) ||
        !safety::IsJointPositionSafe(model_, feedback.position) ||
        !IsTransformValid(base_target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    kinematics::InverseKinematicsRequest<DoF> request;
    request.target_pose = base_target;
    request.initial_position = feedback.position;
    const auto result =
        kinematics::SolveInverseKinematics(model_, request, config_.inverse_kinematics);
    if (!IsOk(result.status) ||
        !safety::IsJointPositionSafe(model_, result.position)) {
      goal_status_ = ArmGoalStatus::kNoSolution;
      return false;
    }
    SelectMode(ArmGoalMode::kJointPose);
    active_joint_target_ = result.position;
    active_joint_valid_ = true;
    ik_joint_target_ = result.position;
    ik_valid_ = true;
    pose_target_ = base_target;
    pose_target_valid_ = true;
    goal_status_ = ArmGoalStatus::kIdle;
    return true;
  }

  // Convenience overload accepting a base-absolute or current-tool-relative
  // PoseGoal. The goal is resolved once against the measured tool pose.
  bool SubmitJointPoseGoal(const PoseGoal& goal, const JointState<DoF>& feedback) {
    if (!IsJointStateUsable(feedback) ||
        !safety::IsJointPositionSafe(model_, feedback.position)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    const Transform current_pose =
        kinematics::ForwardKinematics(model_, feedback.position);
    Transform target{};
    if (!ResolvePoseGoalToBase(goal, current_pose, &target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    return SubmitJointPoseTarget(target, feedback);
  }

  // Fixed Cartesian pose target, already expressed in the base frame. The
  // CartesianPlanner samples the trajectory; IK is handled by ArmController.
  bool SubmitCartesianPoseTarget(const Transform& base_target) {
    if (!IsTransformValid(base_target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    SelectMode(ArmGoalMode::kCartesianPose);
    active_cartesian_target_ = base_target;
    active_cartesian_valid_ = true;
    pose_target_ = base_target;
    pose_target_valid_ = true;
    ik_valid_ = false;
    goal_status_ = ArmGoalStatus::kIdle;
    return true;
  }

  bool SubmitCartesianPoseGoal(const PoseGoal& goal,
                               const Transform& current_tool_pose) {
    Transform target{};
    if (!ResolvePoseGoalToBase(goal, current_tool_pose, &target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    return SubmitCartesianPoseTarget(target);
  }

  // 平移沿直线跟踪；旋转保留完整位姿，逐拍逆解并限制关节速度与加速度。
  bool SubmitCartesianJogTarget(const Transform& base_target, bool position_only = true) {
    if (!IsTransformValid(base_target)) {
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    SelectMode(ArmGoalMode::kCartesianJog);
    jog_position_only_ = position_only;
    cartesian_jog_target_ = base_target;
    cartesian_jog_valid_ = true;
    pose_target_ = base_target;
    pose_target_valid_ = true;
    goal_status_ = ArmGoalStatus::kIdle;
    return true;
  }

  // Custom-controller mode. Submit a fresh joint sample every cycle; the
  // controller tracks it with TrackMovingJointTarget. The sample feeds the
  // optional joint velocity feedforward.
  bool SubmitJointFollowTarget(const JointVector<DoF>& target,
                               const JointVector<DoF>& velocity =
                                   mr::component::math::matrix::zeros<DoF, 1>()) {
    if (!IsJointVectorFinite(target) || !IsJointVectorFinite(velocity) ||
        !safety::IsJointPositionSafe(model_, target)) {
      joint_follow_sample_valid_ = false;
      goal_status_ = ArmGoalStatus::kInvalidGoal;
      return false;
    }
    SelectMode(ArmGoalMode::kJointFollow);
    joint_follow_target_ = target;
    joint_follow_velocity_ = velocity;
    joint_follow_sample_valid_ = true;
    ik_joint_target_ = target;
    ik_valid_ = true;
    pose_target_valid_ = false;
    goal_status_ = ArmGoalStatus::kIdle;
    return true;
  }

  void InvalidateJointFollowSample() {
    joint_follow_sample_valid_ = false;
  }

  ArmOutput<DoF> Update(const JointState<DoF>& feedback, Scalar dt_s) {
    ArmOutput<DoF> output;
    switch (mode_) {
      case ArmGoalMode::kDisabled:
        output = UpdateWithTask(feedback, DisabledTask{}, dt_s);
        goal_status_ = ArmGoalStatus::kDisabled;
        return output;

      case ArmGoalMode::kHold: {
        output = UpdateWithTask(feedback, HoldTask<DoF>{}, dt_s);
        UpdateReachedStatus(output, ArmGoalStatus::kHolding);
        return output;
      }

      case ArmGoalMode::kJointTarget:
        if (!active_joint_valid_) {
          output = UpdateWithTask(feedback, HoldTask<DoF>{}, dt_s);
          if (goal_status_ != ArmGoalStatus::kInvalidGoal)
            goal_status_ = ArmGoalStatus::kIdle;
          return output;
        }
        return UpdateJointTarget(feedback, dt_s);

      case ArmGoalMode::kJointPose:
        if (!active_joint_valid_) {
          output = UpdateWithTask(feedback, HoldTask<DoF>{}, dt_s);
          if (goal_status_ != ArmGoalStatus::kInvalidGoal &&
              goal_status_ != ArmGoalStatus::kNoSolution)
            goal_status_ = ArmGoalStatus::kIdle;
          return output;
        }
        return UpdateJointTarget(feedback, dt_s);

      case ArmGoalMode::kCartesianPose:
        if (!active_cartesian_valid_) {
          output = UpdateWithTask(feedback, HoldTask<DoF>{}, dt_s);
          if (goal_status_ != ArmGoalStatus::kInvalidGoal)
            goal_status_ = ArmGoalStatus::kIdle;
          return output;
        }
        return UpdateCartesianTarget(feedback, dt_s, active_cartesian_target_,
                                     false, false);

      case ArmGoalMode::kCartesianJog:
        if (!cartesian_jog_valid_) {
          output = UpdateWithTask(feedback, HoldTask<DoF>{}, dt_s);
          if (goal_status_ != ArmGoalStatus::kInvalidGoal)
            goal_status_ = ArmGoalStatus::kIdle;
          return output;
        }
        return UpdateCartesianTarget(feedback, dt_s, cartesian_jog_target_,
                                     jog_position_only_, jog_position_only_);

      case ArmGoalMode::kJointFollow: {
        JointFollowTask<DoF> task;
        task.target = joint_follow_target_;
        task.sample_valid = joint_follow_sample_valid_;
        task.takeover = true;
        task.synchronized = true;
        task.streaming = true;
        task.velocity = joint_follow_velocity_;
        output = UpdateWithTask(feedback, task, dt_s);
        ik_valid_ = joint_follow_sample_valid_;
        if (joint_follow_sample_valid_) ik_joint_target_ = joint_follow_target_;
        pose_target_valid_ = false;
        if (!IsOk(output.status)) {
          goal_status_ = ArmGoalStatus::kPlannerError;
        } else if (output.joint_follow_phase == JointFollowPhase::kWaitingForStop) {
          goal_status_ = ArmGoalStatus::kBusy;
        } else if (output.joint_follow_phase == JointFollowPhase::kWaitingForSample ||
                   output.joint_follow_phase == JointFollowPhase::kWaitingForTakeover) {
          goal_status_ = ArmGoalStatus::kIdle;
        } else {
          goal_status_ = output.reached ? ArmGoalStatus::kHolding
                                        : ArmGoalStatus::kMoving;
        }
        return output;
      }
    }
    output = UpdateWithTask(feedback, DisabledTask{}, dt_s);
    goal_status_ = ArmGoalStatus::kDisabled;
    return output;
  }

 private:
  template <typename Task>
  ArmOutput<DoF> UpdateWithTask(const JointState<DoF>& feedback,
                                const Task& task, Scalar dt_s) {
    ArmTaskCommand<DoF> command;
    command.task = task;
    return controller_.Update(feedback, command, dt_s);
  }

  void SelectMode(ArmGoalMode mode) {
    if (mode == mode_) return;
    mode_ = mode;
    ClearGoalState();
  }

  void ClearGoalState() {
    active_joint_valid_ = false;
    active_cartesian_valid_ = false;
    cartesian_jog_valid_ = false;
    joint_follow_sample_valid_ = false;
    pose_target_valid_ = false;
    ik_valid_ = false;
  }

  void UpdateReachedStatus(const ArmOutput<DoF>& output,
                           ArmGoalStatus reached_status) {
    if (!IsOk(output.status)) {
      goal_status_ = ArmGoalStatus::kPlannerError;
      return;
    }
    goal_status_ = output.reached ? reached_status : ArmGoalStatus::kMoving;
  }

  ArmOutput<DoF> UpdateJointTarget(const JointState<DoF>& feedback, Scalar dt_s) {
    JointMoveTask<DoF> task;
    task.target = active_joint_target_;
    const auto output = UpdateWithTask(feedback, task, dt_s);
    ik_joint_target_ = active_joint_target_;
    ik_valid_ = true;
    UpdateReachedStatus(output, ArmGoalStatus::kHolding);
    return output;
  }

  ArmOutput<DoF> UpdateCartesianTarget(const JointState<DoF>& feedback,
                                       Scalar dt_s,
                                       const Transform& target,
                                       bool position_only,
                                       bool preserve_line) {
    CartesianMoveTask<DoF> task;
    task.target = target;
    task.position_only = position_only;
    task.preserve_line = preserve_line;
    task.streaming = mode_ == ArmGoalMode::kCartesianJog;
    const auto output = UpdateWithTask(feedback, task, dt_s);
    ik_valid_ = output.ik_result_valid;
    if (ik_valid_) ik_joint_target_ = output.ik_joint_target;
    if (!IsOk(output.status)) {
      goal_status_ = ArmGoalStatus::kPlannerError;
    } else if (!ik_valid_) {
      goal_status_ = ArmGoalStatus::kNoSolution;
    } else {
      goal_status_ = output.reached ? ArmGoalStatus::kHolding
                                    : ArmGoalStatus::kMoving;
    }
    return output;
  }

  const ArmModel<DoF>& model_;
  ArmControllerConfig<DoF> config_;
  ArmController<DoF> controller_;
  ArmGoalMode mode_ = ArmGoalMode::kDisabled;
  ArmGoalStatus goal_status_ = ArmGoalStatus::kDisabled;
  JointVector<DoF> active_joint_target_{};
  bool active_joint_valid_ = false;
  Transform active_cartesian_target_{};
  bool active_cartesian_valid_ = false;
  Transform cartesian_jog_target_{};
  bool cartesian_jog_valid_ = false;
  bool jog_position_only_ = true;
  Transform pose_target_{};
  bool pose_target_valid_ = false;
  JointVector<DoF> joint_follow_target_{};
  JointVector<DoF> joint_follow_velocity_{};
  bool joint_follow_sample_valid_ = false;
  JointVector<DoF> ik_joint_target_{};
  bool ik_valid_ = false;
};

}  // namespace mr::robotics::arm::control
