#pragma once

// Bounded bidirectional RRT-Connect in joint configuration space.
// The caller supplies collision checking for the robot and its environment.
#include <array>
#include <cmath>
#include <cstdint>

#include "../core/status.hpp"
#include "../core/types.hpp"
#include "../safety/joint_safety.hpp"

namespace mr::robotics::arm::planning {

template <int DoF, int MaxNodes = 32>
struct RrtConnectResult {
  static_assert(DoF > 0 && MaxNodes >= 2, "RRT-Connect requires positive DoF and capacity");
  std::array<JointVector<DoF>, 2 * MaxNodes> path{};
  int path_size = 0;
  int iterations = 0;
  Status status = Status::kInvalidInput;
};

template <int DoF, int MaxNodes = 32>
struct RrtConnectConfig {
  int max_iterations = 1000;
  Scalar max_joint_step = 0.15f;
  Scalar edge_check_resolution = 0.025f;
  Scalar goal_bias = 0.1f;
  uint32_t random_seed = 1u;
};

template <int DoF, int MaxNodes = 32>
class RrtConnectPlanner {
 public:
  using CollisionCheck = bool (*)(const JointVector<DoF>&, void* context);

  RrtConnectResult<DoF, MaxNodes> Plan(
      const ArmModel<DoF>& model, const JointVector<DoF>& start,
      const JointVector<DoF>& goal, CollisionCheck collision_check, void* context,
      const RrtConnectConfig<DoF, MaxNodes>& config = {}) const {
    RrtConnectResult<DoF, MaxNodes> result;
    if (!IsModelValid(model) || !IsJointVectorFinite(start) || !IsJointVectorFinite(goal) ||
        collision_check == nullptr || config.max_iterations <= 0 ||
        !mr::component::math::is_positive_scalar(config.max_joint_step) ||
        !mr::component::math::is_positive_scalar(config.edge_check_resolution) ||
        !mr::component::math::is_finite_scalar(config.goal_bias) || config.goal_bias < 0.0f ||
        config.goal_bias > 1.0f || !safety::IsJointPositionSafe(model, start) ||
        !safety::IsJointPositionSafe(model, goal)) {
      result.status = Status::kInvalidInput;
      return result;
    }
    for (int i = 0; i < DoF; ++i) {
      if (!model.Joint(i).limits.position_enabled) {
        result.status = Status::kUnsupported;
        return result;
      }
    }
    if (collision_check(start, context) || collision_check(goal, context)) {
      result.status = Status::kCollisionDetected;
      return result;
    }
    if (Near(start, goal, 1.0e-6f)) {
      result.path[0] = start;
      result.path_size = 1;
      result.status = Status::kOk;
      return result;
    }
    if (EdgeFree(model, start, goal, config.edge_check_resolution, collision_check, context)) {
      result.path[0] = start;
      result.path[1] = goal;
      result.path_size = 2;
      result.status = Status::kOk;
      return result;
    }

    Tree start_tree{};
    Tree goal_tree{};
    start_tree.nodes[0] = {start, -1};
    goal_tree.nodes[0] = {goal, -1};
    start_tree.size = goal_tree.size = 1;
    Tree* first = &start_tree;
    Tree* second = &goal_tree;
    uint32_t random = config.random_seed ? config.random_seed : 1u;
    bool first_is_start = true;

    for (int iteration = 0; iteration < config.max_iterations; ++iteration) {
      result.iterations = iteration + 1;
      JointVector<DoF> sample{};
      if (NextUnit(random) < config.goal_bias) {
        sample = second->nodes[0].position;
      } else {
        for (int j = 0; j < DoF; ++j) {
          const auto& limits = model.Joint(j).limits;
          sample[j][0] = limits.position_min +
                         NextUnit(random) * (limits.position_max - limits.position_min);
        }
      }
      const int near_first = Nearest(*first, sample);
      JointVector<DoF> candidate{};
      if (Steer(first->nodes[near_first].position, sample, config.max_joint_step, &candidate) &&
          first->size < MaxNodes &&
          EdgeFree(model, first->nodes[near_first].position, candidate,
                   config.edge_check_resolution, collision_check, context)) {
        const int added = Add(*first, candidate, near_first);
        int connect = Nearest(*second, candidate);
        bool connected = false;
        while (second->size < MaxNodes) {
          JointVector<DoF> next{};
          if (!Steer(second->nodes[connect].position, candidate, config.max_joint_step, &next) ||
              !EdgeFree(model, second->nodes[connect].position, next,
                        config.edge_check_resolution, collision_check, context)) break;
          connect = Add(*second, next, connect);
          if (Near(next, candidate, 1.0e-6f)) {
            connected = true;
            break;
          }
        }
        if (connected) {
          BuildPath(*first, added, *second, connect, first_is_start, &result);
          result.status = Status::kOk;
          return result;
        }
      }
      Tree* temporary = first; first = second; second = temporary;
      first_is_start = !first_is_start;
    }
    result.status = Status::kNoConvergence;
    return result;
  }

 private:
  struct Node { JointVector<DoF> position{}; int parent = -1; };
  struct Tree { std::array<Node, MaxNodes> nodes{}; int size = 0; };

  static Scalar DistanceInf(const JointVector<DoF>& a, const JointVector<DoF>& b) {
    Scalar distance = 0.0f;
    for (int i = 0; i < DoF; ++i) {
      const Scalar delta = std::fabs(a[i][0] - b[i][0]);
      if (delta > distance) distance = delta;
    }
    return distance;
  }
  static bool Near(const JointVector<DoF>& a, const JointVector<DoF>& b, Scalar tolerance) {
    return DistanceInf(a, b) <= tolerance;
  }
  static bool Steer(const JointVector<DoF>& from, const JointVector<DoF>& to,
                    Scalar step, JointVector<DoF>* output) {
    if (output == nullptr) return false;
    const Scalar distance = DistanceInf(from, to);
    const Scalar scale = distance > step ? step / distance : 1.0f;
    *output = from + (to - from) * scale;
    return IsJointVectorFinite(*output);
  }
  static int Nearest(const Tree& tree, const JointVector<DoF>& query) {
    int best = 0;
    Scalar best_distance = DistanceInf(tree.nodes[0].position, query);
    for (int i = 1; i < tree.size; ++i) {
      const Scalar distance = DistanceInf(tree.nodes[i].position, query);
      if (distance < best_distance) { best = i; best_distance = distance; }
    }
    return best;
  }
  static int Add(Tree& tree, const JointVector<DoF>& position, int parent) {
    const int index = tree.size++;
    tree.nodes[index] = {position, parent};
    return index;
  }
  static bool EdgeFree(const ArmModel<DoF>& model, const JointVector<DoF>& from,
                       const JointVector<DoF>& to, Scalar resolution,
                       CollisionCheck check, void* context) {
    const Scalar distance = DistanceInf(from, to);
    const int segments = static_cast<int>(std::ceil(distance / resolution));
    for (int step = 1; step <= segments; ++step) {
      const Scalar alpha = static_cast<Scalar>(step) / segments;
      const JointVector<DoF> q = from + (to - from) * alpha;
      if (!safety::IsJointPositionSafe(model, q) || check(q, context)) return false;
    }
    return true;
  }
  static Scalar NextUnit(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<Scalar>(state >> 8) * (1.0f / 16777216.0f);
  }
  static void BuildPath(const Tree& a, int a_index, const Tree& b, int b_index,
                        bool a_is_start, RrtConnectResult<DoF, MaxNodes>* result) {
    std::array<int, MaxNodes> indices{};
    int count = 0;
    for (int node = a_index; node >= 0 && count < MaxNodes; node = a.nodes[node].parent)
      indices[count++] = node;
    for (int i = count - 1; i >= 0; --i)
      result->path[result->path_size++] = a.nodes[indices[i]].position;
    count = 0;
    for (int node = b_index; node >= 0 && count < MaxNodes; node = b.nodes[node].parent)
      indices[count++] = node;
    if (a_is_start) {
      for (int i = 0; i < count; ++i)
        result->path[result->path_size++] = b.nodes[indices[i]].position;
    } else {
      result->path_size = 0;
      for (int i = count - 1; i >= 0; --i)
        result->path[result->path_size++] = b.nodes[indices[i]].position;
      count = 0;
      for (int node = a_index; node >= 0 && count < MaxNodes; node = a.nodes[node].parent)
        indices[count++] = node;
      for (int i = 0; i < count; ++i)
        result->path[result->path_size++] = a.nodes[indices[i]].position;
    }
  }
};

}  // namespace mr::robotics::arm::planning
