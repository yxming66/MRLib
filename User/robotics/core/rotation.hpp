#ifndef MR_ROBOTICS_CORE_ROTATION_HPP
#define MR_ROBOTICS_CORE_ROTATION_HPP

// 旋转、三维向量和姿态基础类型。
// 使用方式：用 matrix::identity<3>() 或本文件提供的旋转函数构造矩阵，
// 再将结果传给 Transform、正运动学或雅可比计算接口。

#include "component/math/matrix.hpp"

namespace mr::robotics::core {

using mr::component::math::Matrix;
namespace matrix = ::mr::component::math::matrix;

using Vec3 = Matrix<3, 1>;
using Vec4 = Matrix<4, 1>;
using Rotation = Matrix<3, 3>;

// RPY vector order is [roll, pitch, yaw]. The composed rotation is the common
// fixed-axis ZYX convention: R = Rz(yaw) * Ry(pitch) * Rx(roll).
// Quaternion vector order is [w, x, y, z]. All angles are in radians.
// Checked boundary APIs: failure returns false and clears output; nullptr is rejected.
// IsRotationValid checks R^T R = I and det(R) = +1. No implicit projection/repair.
// 检查旋转矩阵是否正交且行列式为 +1。
bool IsRotationValid(const Rotation& rotation, float tolerance = 1.0e-4f);
// 将 [roll,pitch,yaw] 欧拉角转换为旋转矩阵（ZYX 顺序），失败返回 false。
[[nodiscard]] bool TryRotationFromRpy(const Vec3& rpy, Rotation* output);
// 从旋转矩阵提取 [roll,pitch,yaw] 欧拉角，失败返回 false。
[[nodiscard]] bool TryRpyFromRotation(const Rotation& rotation, Vec3* output);
// 按轴角表示构造旋转矩阵，轴需非零，角度单位为弧度。
[[nodiscard]] bool TryRotationFromAxisAngle(const Vec3& axis, float angle, Rotation* output);
// 将旋转矩阵转换为 [轴x,轴y,轴z,角度]，角度单位为弧度。
[[nodiscard]] bool TryAxisAngleFromRotation(const Rotation& rotation, Vec4* output);
// 将 [w,x,y,z] 四元数转换为旋转矩阵。
[[nodiscard]] bool TryRotationFromQuaternion(const Vec4& quaternion, Rotation* output);
// 将旋转矩阵转换为 [w,x,y,z] 单位四元数。
[[nodiscard]] bool TryQuaternionFromRotation(const Rotation& rotation, Vec4* output);

// Value conveniences propagate invalid inputs as NaN. Use Try APIs at input boundaries.
// 欧拉角到旋转矩阵的便捷接口；非法输入会产生 NaN 矩阵。
Rotation RotationFromRpy(const Vec3& rpy);
// 旋转矩阵到欧拉角的便捷接口；非法输入会产生 NaN 向量。
Vec3 RpyFromRotation(const Rotation& rotation);
// 轴角到旋转矩阵的便捷接口。
Rotation RotationFromAxisAngle(const Vec3& axis, float angle);
// 旋转矩阵到轴角的便捷接口，结果顺序为 [轴,角度]。
Vec4 AxisAngleFromRotation(const Rotation& rotation);
// 四元数到旋转矩阵的便捷接口，四元数顺序为 [w,x,y,z]。
Rotation RotationFromQuaternion(const Vec4& quaternion);
// 旋转矩阵到单位四元数的便捷接口，结果顺序为 [w,x,y,z]。
Vec4 QuaternionFromRotation(const Rotation& rotation);

}  // namespace mr::robotics::core
#endif
