#pragma once

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <type_traits>

inline auto &steady_clock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
inline std::uint64_t stamp_ns(const builtin_interfaces::msg::Time &t) {
    return static_cast<std::uint64_t>(std::max(0, t.sec)) * 1000000000ULL + t.nanosec;
}
inline double stamp_seconds(const builtin_interfaces::msg::Time &t) {
    return static_cast<double>(t.sec) + t.nanosec * 1e-9;
}
inline bool stamp_zero(const builtin_interfaces::msg::Time &t) {
    return t.sec == 0 && t.nanosec == 0;
}
inline builtin_interfaces::msg::Time message_stamp(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0 || seconds >= std::numeric_limits<std::int32_t>::max())
        throw std::invalid_argument("invalid odometry timestamp");
    return rclcpp::Time(static_cast<std::int64_t>(std::llround(seconds * 1e9)));
}

template<class T> struct ParamType { using type = T; };

template<class T>
void param(rclcpp::Node &node, std::string name, T &out, const typename ParamType<T>::type &fallback) {
    std::replace(name.begin(), name.end(), '/', '.');
    using RosType = std::conditional_t<std::is_same_v<T, float>, double, T>;
    out = static_cast<T>(node.has_parameter(name) ? node.get_parameter(name).get_value<RosType>()
                         : node.declare_parameter<RosType>(name, static_cast<RosType>(fallback)));
}
