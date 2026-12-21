#ifndef MR_ROBOTICS_ARM_CORE_POSE_GOAL_HPP
#define MR_ROBOTICS_ARM_CORE_POSE_GOAL_HPP

#include <array>
#include <cmath>
#include <cstdint>

#include "robotics/core/transform.hpp"

namespace mr::robotics::arm {

// Selects the reference frame used to interpret a submitted pose goal.
enum class PoseGoalFrame : uint8_t { kBaseAbsolute, kCurrentToolRelative };

// A translation and RPY orientation, interpreted in frame. Relative goals are
// resolved against one measured tool pose when accepted, then become fixed goals.
struct PoseGoal {
  std::array<float, 3> xyz_m{};
  std::array<float, 3> rpy_rad{};
  PoseGoalFrame frame = PoseGoalFrame::kBaseAbsolute;
};

// Converts a goal into a fixed pose in the arm base frame. For a relative goal,
// xyz and RPY describe a transform from the current tool frame to the target.
// current_tool_pose is ignored for base-absolute goals. Resolve this once when
// the goal is accepted, then plan the resulting fixed pose as a normal goal.
[[nodiscard]] inline bool ResolvePoseGoalToBase(const PoseGoal& goal,
                                                const core::Transform& current_tool_pose,
                                                core::Transform* base_goal) {
  if (base_goal == nullptr) return false;
  core::Vec3 translation{};
  core::Vec3 rpy{};
  for (int axis = 0; axis < 3; ++axis) {
    const auto index = static_cast<std::size_t>(axis);
    if (!std::isfinite(goal.xyz_m[index]) || !std::isfinite(goal.rpy_rad[index])) return false;
    translation[axis][0] = goal.xyz_m[index];
    rpy[axis][0] = goal.rpy_rad[index];
  }

  core::Rotation rotation{};
  if (!core::TryRotationFromRpy(rpy, &rotation)) return false;
  const core::Transform requested = core::MakeTransform(rotation, translation);
  if (goal.frame == PoseGoalFrame::kBaseAbsolute) {
    if (!core::IsTransformValid(requested)) return false;
    *base_goal = requested;
    return true;
  }
  if (goal.frame != PoseGoalFrame::kCurrentToolRelative ||
      !core::IsTransformValid(current_tool_pose)) return false;

  const core::Transform resolved = current_tool_pose * requested;
  if (!core::IsTransformValid(resolved)) return false;
  *base_goal = resolved;
  return true;
}

}  // namespace mr::robotics::arm

#endif
