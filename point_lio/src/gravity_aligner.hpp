#ifndef LIVOX_ROS_DRIVER2_GRAVITY_ALIGNER_HPP_
#define LIVOX_ROS_DRIVER2_GRAVITY_ALIGNER_HPP_

#include <cstddef>

#include <Eigen/Eigen>
#include <Eigen/Geometry>

#include "alignment_math.hpp"

namespace sunray_alignment {

// 重力对齐状态机：累积静止段加速度，窗口满且非退化时定稿一次安装倾角 T。
// 纯状态机、不依赖 ROS，便于单测；ROS 侧的收发与缓冲由对齐节点负责。
class GravityAligner {
  public:
    explicit GravityAligner(std::size_t init_samples = 200);

    // 送入一帧加速度。返回 true 当且仅当"本帧使 T 定稿"。
    // 窗口内出现零加速度（自由落体/零偏）会丢弃窗口重新采样。
    bool addAcceleration(const Eigen::Vector3d& acc);
    bool ready() const { return ready_; }
    const Eigen::Quaterniond& tilt() const { return tilt_; }
    std::size_t sampleCount() const { return sample_count_; }
    double tiltAngleDegrees() const;

    // 用 T 把传感器系向量旋到水平系。
    Eigen::Vector3d rotateToLevel(const Eigen::Vector3d& v) const { return tilt_ * v; }

    void reset();

  private:
    std::size_t init_samples_;
    std::size_t sample_count_{0};
    Eigen::Vector3d acc_sum_{Eigen::Vector3d::Zero()};
    bool ready_{false};
    Eigen::Quaterniond tilt_{Eigen::Quaterniond::Identity()};
};

}  // namespace sunray_alignment

#endif  // LIVOX_ROS_DRIVER2_GRAVITY_ALIGNER_HPP_
