#ifndef EKF_ODOMETRY_SO3_MATH_H
#define EKF_ODOMETRY_SO3_MATH_H

// 极简 SO3 运算工具：替代本包原先把整个 Sophus 作为依赖的用法。
//
// 本包实际只用到 Sophus 的四项能力，映射关系：
//   Sophus::SO3                  -> Eigen::Quaterniond（legacy Sophus 内部就是它）
//   Sophus::SO3::hat(v)          -> so3_math::hat(v)
//   Sophus::SO3::exp(w)          -> so3_math::exp(w)
//   (a.inverse() * b).log()      -> so3_math::log(a.conjugate() * b)
//   SO3::operator*               -> (a * b).normalized()（Sophus 内部也会 normalize）
//   SO3::inverse()               -> q.conjugate()
//   SO3::matrix()                -> q.toRotationMatrix()
//
// 数值等价性：hat/exp/log 的公式与 legacy Sophus（strasdat/Sophus @ a621ff2，
// 即替换前仓库内 sophus/so3.cpp:127-212）逐行一致——包括小角度 Taylor 展开和
// atan-based log，因此替换前后输出一致。

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace so3_math {

// 与 Sophus 的 SMALL_EPS 保持同值（sophus/so3.h）。
constexpr double kSmallEps = 1e-10;

// so(3) 生成元 / 反对称矩阵，对应 Sophus::SO3::hat()。
inline Eigen::Matrix3d hat(const Eigen::Vector3d& v) {
    Eigen::Matrix3d Omega;
    Omega << 0.0, -v(2), v(1),
             v(2), 0.0, -v(0),
             -v(1), v(0), 0.0;
    return Omega;
}

// 指数映射 so(3) -> SO3，返回单位四元数，对应 Sophus::SO3::exp()。
inline Eigen::Quaterniond exp(const Eigen::Vector3d& omega) {
    const double theta = omega.norm();
    const double half_theta = 0.5 * theta;

    double imag_factor;
    const double real_factor = std::cos(half_theta);
    if (theta < kSmallEps) {
        // 小角度用 Taylor 展开，避免 sin(theta/2)/(theta/2) 的 0/0。
        const double theta_sq = theta * theta;
        const double theta_po4 = theta_sq * theta_sq;
        imag_factor = 0.5 - 0.0208333 * theta_sq + 0.000260417 * theta_po4;
    } else {
        imag_factor = std::sin(half_theta) / theta;
    }

    return Eigen::Quaterniond(real_factor,
                              imag_factor * omega.x(),
                              imag_factor * omega.y(),
                              imag_factor * omega.z())
        .normalized();
}

// 对数映射 SO3 -> so(3)，对应 Sophus::SO3::log()/logAndTheta()。
inline Eigen::Vector3d log(const Eigen::Quaterniond& q_in) {
    const Eigen::Quaterniond q = q_in.normalized();
    const double n = q.vec().norm();
    const double w = q.w();

    double two_atan_nbyw_by_n;
    if (n < kSmallEps) {
        // 旋转角接近 0。
        two_atan_nbyw_by_n = 2.0 / w - 2.0 * (n * n) / (w * w * w);
    } else {
        // 旋转角接近 π 时 w -> 0，取 atan(n/w) 的极限，无需特判。
        two_atan_nbyw_by_n = 2.0 * std::atan(n / w) / n;
    }
    return two_atan_nbyw_by_n * q.vec();
}

}  // namespace so3_math

#endif  // EKF_ODOMETRY_SO3_MATH_H
