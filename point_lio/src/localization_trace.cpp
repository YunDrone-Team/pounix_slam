#include "localization_trace.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <iomanip>
#include <locale>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <type_traits>

namespace {

std::uint64_t steadyNanoseconds() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

template <typename Output, typename UInt>
void putUnsigned(Output& output, UInt value) {
    static_assert(std::is_unsigned<UInt>::value, "integer field must be unsigned");
    for (std::size_t i = 0; i < sizeof(value); ++i) {
        output.push_back(static_cast<std::uint8_t>(value & 0xff));
        value >>= 8;
    }
}

template <typename UInt, typename Output, typename Float>
void putFloat(Output& output, Float value) {
    static_assert(sizeof(UInt) == sizeof(Float), "unexpected floating-point field size");
    UInt bits;
    std::memcpy(&bits, &value, sizeof(bits));
    putUnsigned(output, bits);
}

template <typename Output>
void putVector(Output& output, const Eigen::Vector3d& vector) {
    for (Eigen::Index i = 0; i < vector.size(); ++i) {
        putFloat<std::uint32_t>(output, static_cast<float>(vector(i)));
    }
}

template <typename Output>
void putState(Output& output, const EkfState& state) {
    putVector(output, state.pos);
    putVector(output, state.vel);
    for (Eigen::Index i = 0; i < state.rot.coeffs().size(); ++i) {
        putFloat<std::uint32_t>(output, static_cast<float>(state.rot.coeffs()(i)));
    }
    putVector(output, state.bg);
    putVector(output, state.ba);
    putVector(output, state.grav);
}

template <std::size_t N>
void writeTimingStats(std::ostream& output, const char* name,
                      std::array<std::uint64_t, N>& values, std::size_t count) {
    output << ",\"" << name << "\":{\"samples\":" << count;
    if (!count) {
        output << ",\"p95_us\":null,\"max_us\":null}";
        return;
    }
    const auto end = values.begin() + count;
    const auto percentile = values.begin() + ((95 * count + 99) / 100 - 1);
    std::nth_element(values.begin(), percentile, end);
    output << ",\"p95_us\":" << *percentile / 1000.0
           << ",\"max_us\":" << *std::max_element(values.begin(), end) / 1000.0 << '}';
}

}  // namespace

LocalizationTrace::LocalizationTrace(rclcpp::Node& nh, const std::string& topic,
                                     const std::string& performance_topic,
                                     const std::string& source) {
    if (source == "fastlio") {
        source_id_ = 2;
    } else if (source == "pointlio") {
        source_id_ = 3;
    }
    if (source_id_ == 0) {
        return;
    }
    if (!topic.empty()) {
        try {
            publisher_ = nh.create_publisher<std_msgs::msg::UInt8MultiArray>(topic, 8);
            stream_id_ = steadyNanoseconds();
        } catch (const std::exception& error) {
            RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Localization trace unavailable: %s", error.what());
        }
    }
    if (!performance_topic.empty()) {
        try {
            performance_publisher_ = nh.create_publisher<std_msgs::msg::String>(performance_topic, 4);
        } catch (const std::exception& error) {
            RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "EKF performance topic unavailable: %s", error.what());
        }
    }
    if (!publisher_ && !performance_publisher_) {
        return;
    }
    try {
        active_.store(true, std::memory_order_release);
        worker_ = std::thread(&LocalizationTrace::writeLoop, this);
    } catch (const std::exception& error) {
        active_.store(false, std::memory_order_release);
        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Localization trace unavailable: %s", error.what());
    }
}

LocalizationTrace::~LocalizationTrace() {
    active_.store(false, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
}

bool LocalizationTrace::enabled() const noexcept {
    return active_.load(std::memory_order_acquire) && subscribed_.load(std::memory_order_relaxed);
}

std::uint64_t LocalizationTrace::startTiming() const noexcept {
    if (!performance_subscribed_.load(std::memory_order_relaxed)) {
        return 0;
    }
    return steadyNanoseconds();
}

void LocalizationTrace::recordTiming(Step step, std::uint64_t started_ns) noexcept {
    if (!started_ns) {
        return;
    }
    const auto finished_ns = steadyNanoseconds();
    const auto write = timing_write_.load(std::memory_order_relaxed);
    const auto next = (write + 1) % timing_queue_.size();
    if (next == timing_read_.load(std::memory_order_acquire)) {
        timing_dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    timing_queue_[write] = {started_ns, finished_ns, step};
    timing_write_.store(next, std::memory_order_release);
}

LocalizationTrace::Record::Record(std::uint8_t kind) noexcept
    : steady_ns(steadyNanoseconds()) {
    push_back(kind);
    putUnsigned(*this, steady_ns);
}

void LocalizationTrace::recordOdometry(const nav_msgs::msg::Odometry& message) noexcept {
    if (!enabled()) {
        return;
    }
    Record record(1);
    putUnsigned(record, stamp_ns(message.header.stamp));
    putUnsigned(record, std::uint32_t{0});
    const auto& pose = message.pose.pose;
    for (double value : {pose.position.x, pose.position.y, pose.position.z,
                         pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}) {
        putFloat<std::uint32_t>(record, static_cast<float>(value));
    }
    enqueue(record);
}

void LocalizationTrace::recordImu(std::uint64_t stamp_ns, double dt, const ImuData& raw,
                                  const ImuData& used, bool predicted) noexcept {
    if (!enabled()) {
        return;
    }
    Record record(2);
    putUnsigned(record, stamp_ns);
    putFloat<std::uint64_t>(record, dt);
    putVector(record, raw.cur_imu_acc);
    putVector(record, raw.cur_imu_gyr);
    putVector(record, used.cur_imu_acc);
    putVector(record, used.cur_imu_gyr);
    record.push_back(predicted ? 1 : 0);
    enqueue(record);
}

void LocalizationTrace::recordCorrection(std::uint64_t odom_stamp_ns, std::uint64_t imu_stamp_ns,
                                         std::uint64_t state_stamp_ns, bool applied,
                                         const EkfState& before, const EkfState& after) noexcept {
    if (!enabled()) {
        return;
    }
    Record record(3);
    putUnsigned(record, odom_stamp_ns);
    putUnsigned(record, imu_stamp_ns);
    putUnsigned(record, state_stamp_ns);
    record.push_back(applied ? 1 : 0);
    putState(record, before);
    putState(record, after);
    enqueue(record);
}

void LocalizationTrace::enqueue(const Record& record) noexcept {
    const auto write = write_index_.load(std::memory_order_relaxed);
    const auto next = (write + 1) % queue_.size();
    if (next == read_index_.load(std::memory_order_acquire)) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    queue_[write] = record;
    write_index_.store(next, std::memory_order_release);
}

void LocalizationTrace::writeLoop() noexcept {
    try {
        auto next_publish = std::chrono::steady_clock::now();
        while (active_.load(std::memory_order_acquire)) {
            next_publish += std::chrono::milliseconds(50);
            std::this_thread::sleep_until(next_publish);
            const bool subscribed = publisher_ && publisher_->get_subscription_count() > 0;
            const bool previously_subscribed = subscribed_.exchange(subscribed, std::memory_order_relaxed);
            if (previously_subscribed && !subscribed) {
                // A receiver which reconnects to this stream must see the recording gap.
                ++batch_seq_;
            }
            publishBatch();
            pollPerformance();
            next_publish = std::max(next_publish, std::chrono::steady_clock::now());
        }
    } catch (const std::exception& error) {
        active_.store(false, std::memory_order_release);
        performance_subscribed_.store(false, std::memory_order_relaxed);
        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Localization trace stopped: %s", error.what());
    } catch (...) {
        active_.store(false, std::memory_order_release);
        performance_subscribed_.store(false, std::memory_order_relaxed);
        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Localization trace stopped due to an unknown error");
    }
}

void LocalizationTrace::publishBatch() {
    const auto first = read_index_.load(std::memory_order_relaxed);
    const auto available = write_index_.load(std::memory_order_acquire);
    if (first == available) {
        return;
    }

    constexpr std::uint32_t max_payload_size = 64 * 1024;
    std::uint16_t count = 0;
    std::uint32_t payload_size = 0;
    std::uint64_t last_steady_ns = 0;
    auto end = first;
    while (end != available && payload_size + queue_[end].size <= max_payload_size) {
        ++count;
        payload_size += queue_[end].size;
        last_steady_ns = queue_[end].steady_ns;
        end = (end + 1) % queue_.size();
    }

    std_msgs::msg::UInt8MultiArray message;
    auto& data = message.data;
    data.reserve(52 + payload_size);
    data.insert(data.end(), {'S', 'L', 'T', 'R', 1, source_id_});
    putUnsigned(data, count);
    putUnsigned(data, payload_size);
    putUnsigned(data, stream_id_);
    putUnsigned(data, ++batch_seq_);
    putUnsigned(data, dropped_.load(std::memory_order_relaxed));
    putUnsigned(data, queue_[first].steady_ns);
    putUnsigned(data, last_steady_ns);
    for (auto i = first; i != end; i = (i + 1) % queue_.size()) {
        const auto& record = queue_[i];
        data.insert(data.end(), record.bytes.begin(), record.bytes.begin() + record.size);
    }
    read_index_.store(end, std::memory_order_release);
    publisher_->publish(message);
}

void LocalizationTrace::pollPerformance() {
    if (!performance_publisher_) {
        return;
    }
    try {
        if (performance_publisher_->get_subscription_count() == 0) {
            performance_subscribed_.store(false, std::memory_order_relaxed);
            timing_read_.store(timing_write_.load(std::memory_order_acquire), std::memory_order_release);
            timing_dropped_.store(0, std::memory_order_relaxed);
            performance_start_ns_ = 0;
            previous_predict_ns_ = 0;
            return;
        }

        const auto now_ns = steadyNanoseconds();
        if (!performance_start_ns_) {
            performance_start_ns_ = now_ns;
            performance_subscription_start_ns_ = now_ns;
            performance_subscribed_.store(true, std::memory_order_relaxed);
        } else if (now_ns - performance_start_ns_ >= 1000000000ULL) {
            publishPerformance(now_ns);
        }
    } catch (const std::exception& error) {
        performance_subscribed_.store(false, std::memory_order_relaxed);
        performance_publisher_.reset();
        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "EKF performance sampling stopped: %s", error.what());
    }
}

void LocalizationTrace::publishPerformance(std::uint64_t window_end_ns) {
    std::array<std::uint64_t, timing_queue_size_> predict;
    std::array<std::uint64_t, timing_queue_size_> update;
    std::array<std::uint64_t, timing_queue_size_> intervals;
    std::size_t predict_count = 0;
    std::size_t update_count = 0;
    std::size_t interval_count = 0;

    const auto end = timing_write_.load(std::memory_order_acquire);
    auto index = timing_read_.load(std::memory_order_relaxed);
    for (; index != end; index = (index + 1) % timing_queue_.size()) {
        const auto& sample = timing_queue_[index];
        if (sample.finished_ns > window_end_ns) {
            break;
        }
        if (sample.started_ns < performance_subscription_start_ns_) {
            continue;
        }
        const auto duration_ns = sample.finished_ns - sample.started_ns;
        if (sample.step == Step::Update) {
            update[update_count++] = duration_ns;
        } else {
            predict[predict_count++] = duration_ns;
            if (previous_predict_ns_ != 0) {
                intervals[interval_count++] = sample.started_ns - previous_predict_ns_;
            }
            previous_predict_ns_ = sample.started_ns;
        }
    }
    timing_read_.store(index, std::memory_order_release);

    const auto dropped = timing_dropped_.exchange(0, std::memory_order_relaxed);
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::fixed << std::setprecision(3)
         << "{\"schema_version\":1,\"source_id\":" << static_cast<unsigned>(source_id_)
         << ",\"window_start_steady_ns\":" << performance_start_ns_
         << ",\"window_end_steady_ns\":" << window_end_ns
         << ",\"dropped_samples\":" << dropped;
    writeTimingStats(json, "predict", predict, predict_count);
    writeTimingStats(json, "update", update, update_count);
    writeTimingStats(json, "predict_interval", intervals, interval_count);
    json << '}';

    performance_start_ns_ = window_end_ns;
    std_msgs::msg::String message;
    message.data = json.str();
    performance_publisher_->publish(message);
}
