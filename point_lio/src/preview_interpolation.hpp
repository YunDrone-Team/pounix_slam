#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <vector>

namespace sunray_preview {
struct Pose {
    double time;
    Eigen::Quaterniond rotation;
    Eigen::Vector3d position;
};
// Bounded bracketing only: never extrapolate a scan using its final pose.
inline bool transform(const std::vector<Pose>& poses, double time,
                      const Eigen::Vector3d& point, Eigen::Vector3d& world) {
    if (poses.size() < 2 || !std::isfinite(time) || !point.allFinite() ||
        time < poses.front().time || time > poses.back().time) return false;
    auto hi = std::lower_bound(poses.begin(), poses.end(), time,
                              [](const Pose& p, double t) { return p.time < t; });
    if (hi == poses.begin()) { world = hi->rotation * point + hi->position; return world.allFinite(); }
    const auto& a = *(hi - 1);
    const auto& b = *hi;
    if (b.time <= a.time || b.time - a.time > .100001) return false;
    double f = (time - a.time) / (b.time - a.time);
    world = a.rotation.slerp(f, b.rotation) * point + a.position * (1-f) + b.position * f;
    return world.allFinite();
}
}
