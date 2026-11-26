#ifndef LIVOX_ROS_DRIVER2_ALIGNMENT_MATH_HPP_
#define LIVOX_ROS_DRIVER2_ALIGNMENT_MATH_HPP_

#include <Eigen/Eigen>
#include <Eigen/Geometry>

// 驱动层重力对齐的纯数学部分：把"传感器系"旋到"水平系"。
//
// 约定：
//   * IMU 静止时加速度计输出比力 acc，方向指向天顶（即 acc/g ≈ 重力反方向）；
//   * 重力在传感器系的方向 g_sensor = -acc.normalized()；
//   * 目标重力在世界/水平系为 (0, 0, -1)；
//   * T = FromTwoVectors(g_sensor, (0,0,-1)) 即"传感器系 -> 水平系"，对任意安装角
//     （含复合倾斜与倒装 >90°）都精确。重力观测不到偏航，T 不含 yaw。
//
// 对齐节点用同一个 T 旋转 IMU 的 omega/acc 与激光点云，保证两者始终同帧。
namespace sunray_alignment {

// 由静止段平均加速度估计安装倾角旋转 T。输入退化时返回单位阵。
inline Eigen::Quaterniond EstimateTilt(const Eigen::Vector3d& mean_acc) {
    if (!mean_acc.allFinite() || mean_acc.norm() < 1e-6) {
        return Eigen::Quaterniond::Identity();
    }
    const Eigen::Vector3d gravity_sensor = -mean_acc.normalized();
    const Eigen::Vector3d gravity_world(0.0, 0.0, -1.0);
    Eigen::Quaterniond tilt = Eigen::Quaterniond::FromTwoVectors(gravity_sensor, gravity_world);
    tilt.normalize();
    return tilt;
}

}  // namespace sunray_alignment

#endif  // LIVOX_ROS_DRIVER2_ALIGNMENT_MATH_HPP_
