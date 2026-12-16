#ifndef MR_ROBOTICS_CORE_TRANSFORM_HPP
#define MR_ROBOTICS_CORE_TRANSFORM_HPP

// 齐次变换与 Twist 类型。
// 使用方式：Transform T = matrix::identity<4>();
// 先用 rotation/translation 组件构造 T，再通过 T * point 或 T * pose 使用。

#include "rotation.hpp"

namespace mr::robotics::core {

using mr::component::math::Matrix;

using Transform = Matrix<4, 4>;
// Geometric velocity [linear velocity of the chosen origin; angular velocity].
// Both vectors must be expressed in the same explicitly documented frame.
using Twist6 = Matrix<6, 1>;
// Position [x,y,z] + rotation vector [rx,ry,rz]; not an SE(3) logarithm or velocity.
using PoseCoordinates6 = Matrix<6, 1>;
// 检查齐次变换是否有限、旋转部分有效且末行符合 [0,0,0,1]。
bool IsTransformValid(const Transform& transform, float tolerance = 1.0e-4f);
// 校验旋转和平移后构造齐次变换；失败时清空输出并返回 false。
[[nodiscard]] bool TryMakeTransform(const Rotation&, const Vec3&, Transform*);
// 校验并求齐次变换的逆；失败返回 false。
[[nodiscard]] bool TryInverseTransform(const Transform&, Transform*);
// 校验变换并提取 6 维位姿坐标；失败返回 false。
[[nodiscard]] bool TryPoseCoordinatesFromTransform(const Transform&, PoseCoordinates6*);
// 校验 6 维位姿坐标并构造齐次变换；失败返回 false。
[[nodiscard]] bool TryTransformFromPoseCoordinates(const PoseCoordinates6&, Transform*);

// 由 3×3 旋转矩阵和平移向量构造 4×4 齐次变换。
Transform MakeTransform(const Rotation& rotation, const Vec3& translation);
// 构造仅包含平移、没有旋转的齐次变换。
Transform TransformFromTranslation(const Vec3& translation);
// 构造绕给定轴旋转指定弧度的齐次变换，平移为零。
Transform TransformFromAxisAngle(const Vec3& axis, float angle);

// 从齐次变换左上角提取 3×3 旋转矩阵。
Rotation RotationOf(const Transform& transform);
// 从齐次变换最后一列提取三维平移向量。
Vec3 TranslationOf(const Transform& transform);
// 计算刚体变换的逆；输入无效时返回 NaN 矩阵。
Transform InverseTransform(const Transform& transform);

// 将变换转换为 [x,y,z,旋转向量x,y,z]，旋转向量不是 SE(3) 对数。
PoseCoordinates6 PoseCoordinatesFromTransform(const Transform& transform);
// 由 [x,y,z,旋转向量x,y,z] 重建齐次变换。
Transform TransformFromPoseCoordinates(const PoseCoordinates6& coordinates);

[[deprecated("Use PoseCoordinatesFromTransform; this is not SE(3) log")]]
// 兼容旧接口：提取位姿坐标；结果不是刚体 Twist 或 SE(3) 对数。
inline PoseCoordinates6 TwistFromTransform(const Transform& transform) {
  return PoseCoordinatesFromTransform(transform);
}
[[deprecated("Use TransformFromPoseCoordinates; this is not SE(3) exp")]]
// 兼容旧接口：由位姿坐标构造变换；输入不是刚体 Twist。
inline Transform TransformFromTwist(const PoseCoordinates6& coordinates) {
  return TransformFromPoseCoordinates(coordinates);
}

}  // namespace mr::robotics::core

#endif
