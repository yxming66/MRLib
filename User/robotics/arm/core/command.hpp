#pragma once

#include <type_traits>
#include <variant>

#include "status.hpp"
#include "types.hpp"

namespace mr::robotics::arm {

enum class ControlMode : uint8_t {
  kDisabled = 0,
  kHold,
  kMoveJoint,
  kMoveCartesian,
  kFollowJointInput,
};

enum class JointFollowPhase : uint8_t {
  kInactive,
  kWaitingForStop,
  kAligning,
  kTracking,
  kWaitingForSample,
  kWaitingForTakeover,
};

template <int DoF>
struct ArmCommand {
  ControlMode mode;
  // Desired joint coordinates: rad for revolute joints, m for prismatic joints.
  JointVector<DoF> joint_target;
  Transform pose_target;  // T_world_tool: tool pose expressed in the model world frame.
  JointVector<DoF> effort_feedforward;  // Ignored in kFollowJointInput.
  bool position_only;
  // A streaming Cartesian target is updated every control cycle. It uses a
  // bounded IK target with per-joint velocity/acceleration-limited tracking.
  bool streaming_cartesian;
  bool preserve_cartesian_line = false;
  bool joint_follow_sample_valid = false;  // App supplies a fresh, mapped sample in joint_target.
  bool joint_follow_takeover = false;      // App requests takeover once the master is stationary.

  bool joint_follow_synchronized = false;  // Replan held joint endpoints with a shared quintic.

  bool joint_follow_streaming = false;
  JointVector<DoF> joint_follow_velocity{};

  ArmCommand()
      : mode(ControlMode::kDisabled),
        joint_target(mr::component::math::matrix::zeros<DoF, 1>()),
        pose_target(mr::component::math::matrix::identity<4>()),
        effort_feedforward(mr::component::math::matrix::zeros<DoF, 1>()),
        position_only(true),
        streaming_cartesian(false) {}
};

// Mutually exclusive high-level arm objectives.
struct DisabledTask {};
template <int DoF> struct HoldTask { JointVector<DoF> effort_feedforward{}; };
template <int DoF> struct JointMoveTask { JointVector<DoF> target{}; JointVector<DoF> effort_feedforward{}; };
template <int DoF> struct CartesianMoveTask { Transform target = mr::component::math::matrix::identity<4>(); JointVector<DoF> effort_feedforward{}; bool position_only = true; bool streaming = false; bool preserve_line = false; };
template <int DoF> struct JointFollowTask { JointVector<DoF> target{}; bool sample_valid = false; bool takeover = false; bool synchronized = false; bool streaming = false; JointVector<DoF> velocity{}; };
template <int DoF> using ArmTask = std::variant<DisabledTask, HoldTask<DoF>, JointMoveTask<DoF>, CartesianMoveTask<DoF>, JointFollowTask<DoF>>;
template <int DoF> struct ArmTaskCommand { ArmTask<DoF> task{}; };
template <int DoF>
struct ArmOutput {
  Status status;
  JointCommand<DoF> joint_command;
  Transform current_pose;
  bool reached;
  bool position_only_fallback;
  Status primary_ik_status;  // Initial solve status, before an explicitly enabled fallback.
  bool near_singularity;
  JointFollowPhase joint_follow_phase = JointFollowPhase::kInactive;
  JointVector<DoF> ik_joint_target{};  // Solved Cartesian target before joint tracking.
  bool ik_result_valid = false;

  ArmOutput()
      : status(Status::kNotConfigured),
        joint_command(),
        current_pose(mr::component::math::matrix::identity<4>()),
        reached(false),
        position_only_fallback(false),
        primary_ik_status(Status::kNotConfigured),
        near_singularity(false) {}
};

template <int DoF>
inline bool IsArmCommandFinite(const ArmCommand<DoF>& command) {
  return IsJointVectorFinite(command.joint_target) &&
         mr::component::math::matrix::is_finite(command.pose_target) &&
         IsJointVectorFinite(command.effort_feedforward);
}

}  // namespace mr::robotics::arm
