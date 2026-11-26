#include "gravity_aligner.hpp"

#include <cmath>

namespace sunray_alignment {

GravityAligner::GravityAligner(std::size_t init_samples)
    : init_samples_(init_samples == 0 ? 1 : init_samples) {}

bool GravityAligner::addAcceleration(const Eigen::Vector3d& acc) {
    if (ready_ || !acc.allFinite()) {
        return false;
    }

    acc_sum_ += acc;
    ++sample_count_;
    if (sample_count_ < init_samples_) {
        return false;
    }

    const Eigen::Vector3d mean = acc_sum_ / static_cast<double>(sample_count_);
    if (mean.norm() < 1e-6) {
        // 退化窗口（零加速度）：丢弃并重新采样。
        reset();
        return false;
    }

    tilt_ = EstimateTilt(mean);
    ready_ = true;
    return true;
}

double GravityAligner::tiltAngleDegrees() const {
    return Eigen::AngleAxisd(tilt_.normalized()).angle() * 180.0 / M_PI;
}

void GravityAligner::reset() {
    sample_count_ = 0;
    acc_sum_.setZero();
    ready_ = false;
    tilt_ = Eigen::Quaterniond::Identity();
}

}  // namespace sunray_alignment
