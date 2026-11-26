// 重力对齐节点：订阅原始 IMU/点云，启动后估计一次安装倾角 T，发布对齐后的
// IMU/点云与 T 观测话题。它是"驱动层重力对齐"的唯一实现者：下游 SLAM/EKF 直接
// 消费对齐流，世界系因此天然重力对齐，无需再做 tilt 纠正。
#include "ros2_support.hpp"

#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

#include "gravity_aligner.hpp"

namespace {

// 与旧 transform_pointcloud 保持一致的过滤口径：剔除过近点与无效 tag/NaN。
constexpr double kMinPointDistanceSquared = 0.09;
constexpr const char* kDefaultAlignedFrameId = "livox_frame_level";

using livox_ros_driver2::msg::CustomMsg;

class SunrayAlignmentNode : public rclcpp::Node {
  public:
    SunrayAlignmentNode() : Node("sunray_alignment") {
        int init_samples = 200;
        param<std::string>(*this, "imu_topic", imu_topic_, "livox/imu");
        param<std::string>(*this, "lidar_topic", lidar_topic_, "livox/lidar");
        param<std::string>(*this, "imu_aligned_topic", imu_aligned_topic_, "livox/imu_aligned");
        param<std::string>(*this,
            "lidar_aligned_topic", lidar_aligned_topic_, "livox/lidar_aligned");
        param<std::string>(*this, "alignment_topic", alignment_topic_, "livox/alignment");
        param<std::string>(*this,
            "aligned_frame_id", aligned_frame_id_, kDefaultAlignedFrameId);
        param<int>(*this, "imu_init_samples", init_samples, 200);
        param<int>(*this, "max_buffered_imu_frames", max_buffered_imu_frames_, 400);
        param<int>(*this, "max_buffered_lidar_frames", max_buffered_lidar_frames_, 30);

        aligner_ = sunray_alignment::GravityAligner(static_cast<std::size_t>(init_samples > 0 ? init_samples : 1));

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS().keep_last(100), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg){imuCallback(msg);});
        lidar_sub_ = create_subscription<CustomMsg>(lidar_topic_, rclcpp::SensorDataQoS().keep_last(5), [this](CustomMsg::ConstSharedPtr msg){lidarCallback(msg);});
        imu_aligned_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_aligned_topic_, 50);
        lidar_aligned_pub_ =
            create_publisher<livox_ros_driver2::msg::CustomMsg>(lidar_aligned_topic_, 10);
        // T 定稿后不再变化，latched 便于晚启动的工具/节点读取。
        alignment_pub_ =
            create_publisher<geometry_msgs::msg::QuaternionStamped>(alignment_topic_, rclcpp::QoS(1).transient_local());

        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "sunray_alignment: raw imu=%s, raw lidar=%s", imu_topic_.c_str(), lidar_topic_.c_str());
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "sunray_alignment: aligned imu=%s, aligned lidar=%s, alignment=%s, frame=%s",
                 imu_aligned_topic_.c_str(),
                 lidar_aligned_topic_.c_str(),
                 alignment_topic_.c_str(),
                 aligned_frame_id_.c_str());
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "sunray_alignment: waiting for %d IMU samples to estimate mount tilt",
                 init_samples);
    }

  private:
    static double rotationAngleDegrees(const Eigen::Quaterniond& q) {
        return Eigen::AngleAxisd(q.normalized()).angle() * 180.0 / M_PI;
    }

    void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        if (imu_input_frame_id_.empty() && !msg->header.frame_id.empty()) {
            imu_input_frame_id_ = msg->header.frame_id;
        }

        if (aligner_.ready()) {
            publishAlignedImu(*msg);
            return;
        }

        // 标定窗口内缓存原始 IMU，定稿后按 T 回放，既不丢帧也不会先发未对齐流。
        pending_imu_.push_back(msg);
        while (pending_imu_.size() > static_cast<std::size_t>(max_buffered_imu_frames_)) {
            pending_imu_.pop_front();
        }

        const Eigen::Vector3d acc(msg->linear_acceleration.x,
                                  msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        if (aligner_.addAcceleration(acc)) {
            logFinalizedTilt();
            publishAlignment(now());
            flushBuffers();
        }
    }

    void lidarCallback(const CustomMsg::ConstSharedPtr& msg) {
        if (!aligner_.ready()) {
            pending_lidar_.push_back(msg);
            while (pending_lidar_.size() > static_cast<std::size_t>(max_buffered_lidar_frames_)) {
                pending_lidar_.pop_front();
            }
            return;
        }
        publishAlignedLidar(*msg);
    }

    void logFinalizedTilt() {
        const Eigen::Vector3d euler = aligner_.tilt().toRotationMatrix().eulerAngles(2, 1, 0);
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "=== sunray_alignment: gravity alignment finalized ===");
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "Collected %zu IMU samples", aligner_.sampleCount());
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "Mount tilt: roll %.2f deg, pitch %.2f deg (yaw unobservable, kept)",
                 euler(2) * 180.0 / M_PI,
                 euler(1) * 180.0 / M_PI);
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "Aligned frame '%s' <= raw frame '%s'; equivalent tilt %.2f deg",
                 aligned_frame_id_.c_str(),
                 imu_input_frame_id_.empty() ? imu_topic_.c_str() : imu_input_frame_id_.c_str(),
                 rotationAngleDegrees(aligner_.tilt()));
    }

    void flushBuffers() {
        const std::size_t imu_frames = pending_imu_.size();
        const std::size_t lidar_frames = pending_lidar_.size();
        for (const auto& imu : pending_imu_) {
            publishAlignedImu(*imu);
        }
        pending_imu_.clear();
        for (const auto& cloud : pending_lidar_) {
            publishAlignedLidar(*cloud);
        }
        pending_lidar_.clear();
        RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "Flushed %zu buffered IMU frames and %zu lidar frames through T",
                 imu_frames,
                 lidar_frames);
    }

    void publishAlignment(const builtin_interfaces::msg::Time& stamp) {
        geometry_msgs::msg::QuaternionStamped msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = imu_input_frame_id_.empty() ? imu_topic_ : imu_input_frame_id_;
        msg.quaternion.w = aligner_.tilt().w();
        msg.quaternion.x = aligner_.tilt().x();
        msg.quaternion.y = aligner_.tilt().y();
        msg.quaternion.z = aligner_.tilt().z();
        alignment_pub_->publish(msg);
    }

    // 对齐后 IMU：omega 与 acc 是同一刚体上的向量，用同一个 T 旋到水平系。
    void publishAlignedImu(const sensor_msgs::msg::Imu& input) {
        const Eigen::Vector3d gyro = aligner_.rotateToLevel(
            Eigen::Vector3d(input.angular_velocity.x, input.angular_velocity.y, input.angular_velocity.z));
        const Eigen::Vector3d acc = aligner_.rotateToLevel(
            Eigen::Vector3d(input.linear_acceleration.x, input.linear_acceleration.y,
                            input.linear_acceleration.z));

        sensor_msgs::msg::Imu aligned = input;
        aligned.angular_velocity.x = gyro.x();
        aligned.angular_velocity.y = gyro.y();
        aligned.angular_velocity.z = gyro.z();
        aligned.linear_acceleration.x = acc.x();
        aligned.linear_acceleration.y = acc.y();
        aligned.linear_acceleration.z = acc.z();
        // 对齐后的 IMU 系在标定完成瞬间即为水平系，故姿态标称单位阵；它不是动态姿态估计，
        // 动态姿态仍由 SLAM/EKF 提供。
        aligned.orientation.w = 1.0;
        aligned.orientation.x = 0.0;
        aligned.orientation.y = 0.0;
        aligned.orientation.z = 0.0;
        aligned.orientation_covariance[0] = 0.0;
        aligned.header.frame_id = aligned_frame_id_;
        imu_aligned_pub_->publish(aligned);
    }

    // 对齐后点云：逐点用 T 旋到水平系；offset_time/tag/line/reflectivity 全保留，
    // 保证 SLAM(lidar_type=1, CustomMsg) 仍能按逐点时间做去畸变。
    void publishAlignedLidar(const CustomMsg& msg) {
        CustomMsg aligned = msg;
        aligned.points.clear();
        aligned.points.reserve(msg.points.size());

        for (const auto& point : msg.points) {
            if ((point.tag & 0x30) != 0x10 && (point.tag & 0x30) != 0x00) {
                continue;
            }
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                continue;
            }
            const double distance_squared =
                point.x * point.x + point.y * point.y + point.z * point.z;
            if (distance_squared < kMinPointDistanceSquared) {
                continue;
            }

            const Eigen::Vector3d rotated = aligner_.rotateToLevel(
                Eigen::Vector3d(point.x, point.y, point.z));
            livox_ros_driver2::msg::CustomPoint aligned_point = point;
            aligned_point.x = static_cast<float>(rotated.x());
            aligned_point.y = static_cast<float>(rotated.y());
            aligned_point.z = static_cast<float>(rotated.z());
            aligned.points.push_back(aligned_point);
        }
        aligned.point_num = static_cast<uint32_t>(aligned.points.size());
        aligned.header.frame_id = aligned_frame_id_;
        lidar_aligned_pub_->publish(aligned);
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<CustomMsg>::SharedPtr lidar_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_aligned_pub_;
    rclcpp::Publisher<CustomMsg>::SharedPtr lidar_aligned_pub_;
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr alignment_pub_;

    std::string imu_topic_;
    std::string lidar_topic_;
    std::string imu_aligned_topic_;
    std::string lidar_aligned_topic_;
    std::string alignment_topic_;
    std::string aligned_frame_id_;
    std::string imu_input_frame_id_;
    int max_buffered_imu_frames_{400};
    int max_buffered_lidar_frames_{30};

    sunray_alignment::GravityAligner aligner_;
    std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> pending_imu_;
    std::deque<livox_ros_driver2::msg::CustomMsg::ConstSharedPtr> pending_lidar_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SunrayAlignmentNode>());
    rclcpp::shutdown();
    return 0;
}
