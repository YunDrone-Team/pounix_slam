#pragma once
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <nav_msgs/msg/odometry.hpp>
#include "ros2_support.hpp"
#include <string>
#include <thread>

#include "ekf_filter.h"

class LocalizationTrace {
public:
    LocalizationTrace(rclcpp::Node& nh, const std::string& topic,
                      const std::string& performance_topic, const std::string& source);
    ~LocalizationTrace();

    enum class Step { Predict, Update };

    bool enabled() const noexcept;
    std::uint64_t startTiming() const noexcept;
    void recordTiming(Step step, std::uint64_t started_ns) noexcept;
    void recordOdometry(const nav_msgs::msg::Odometry& message) noexcept;
    void recordImu(std::uint64_t stamp_ns, double dt, const ImuData& raw,
                   const ImuData& used, bool predicted) noexcept;
    void recordCorrection(std::uint64_t odom_stamp_ns, std::uint64_t imu_stamp_ns,
                          std::uint64_t state_stamp_ns, bool applied,
                          const EkfState& before, const EkfState& after) noexcept;

private:
    struct Record {
        // Largest record: kind, steady time, three ROS stamps, decision, two 19-float states.
        std::array<std::uint8_t, 186> bytes{};
        std::uint64_t steady_ns = 0;
        std::size_t size = 0;

        Record() = default;
        explicit Record(std::uint8_t kind) noexcept;

        void push_back(std::uint8_t value) noexcept { bytes[size++] = value; }
    };

    struct TimingSample {
        std::uint64_t started_ns;
        std::uint64_t finished_ns;
        Step step;
    };

    void enqueue(const Record& record) noexcept;
    void writeLoop() noexcept;
    void publishBatch();
    void pollPerformance();
    void publishPerformance(std::uint64_t window_end_ns);

    // ROS callbacks and EKF steps run on one thread. Only the worker advances read_index_.
    std::array<Record, 512> queue_{};
    std::atomic<std::size_t> read_index_{0};
    std::atomic<std::size_t> write_index_{0};
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<bool> active_{false};
    std::atomic<bool> subscribed_{false};

    // Independent single-producer queue so timing samples cannot displace binary records.
    static constexpr std::size_t timing_queue_size_ = 1024;
    std::array<TimingSample, timing_queue_size_> timing_queue_{};
    std::atomic<std::size_t> timing_read_{0};
    std::atomic<std::size_t> timing_write_{0};
    std::atomic<std::uint64_t> timing_dropped_{0};
    std::atomic<bool> performance_subscribed_{false};
    std::uint64_t performance_start_ns_ = 0;
    std::uint64_t performance_subscription_start_ns_ = 0;
    std::uint64_t previous_predict_ns_ = 0;

    std::uint8_t source_id_ = 0;
    std::uint64_t stream_id_ = 0;
    std::uint64_t batch_seq_ = 0;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr performance_publisher_;
    std::thread worker_;
};
