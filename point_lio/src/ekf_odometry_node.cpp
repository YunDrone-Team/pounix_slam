// 统一高频里程计后端：把 10Hz 的 SLAM 里程计（Fast-LIO / Point-LIO 的 /Odometry）
// 用 200Hz IMU 预测并低频校正，输出高频里程计供 localization_fusion / 控制 / 规划消费。
//
// 重力对齐契约：Livox 驱动 sunray_alignment_node 已在上游完成重力对齐（订阅 *_aligned），
// 因此本节点默认不再自行估计/施加安装倾角（input_already_gravity_aligned=true），
// 避免在已对齐的输入上做二次旋转。置 false 可回退到"从原始 IMU 估计安装倾角并旋转输出"的
// 旧行为，仅供未对齐输入或对照测试使用。
#include "ros2_support.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <deque>
#include <chrono>
#include <csignal>
#include <condition_variable>
#include <cmath>
#include <memory>
#include <string>
#include "imu_process.h"
#include "ekf_filter.h"
#include "localization_trace.h"

template <typename Data>
struct StampedInput {
    double timestamp;
    Data data;
    std::uint64_t stamp_ns;
    std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();
};

std::deque<StampedInput<ImuData>> imu_buffer;
std::deque<StampedInput<Eigen::Matrix4d>> odom_buffer;

// 订阅到的输入里程计 frame_id（Fast-LIO / Point-LIO 的 /Odometry 均为 camera_init）。
// 对齐模式下 camera_init 即重力对齐帧；tilt 话题与 camera_init->output_frame_id 静态 TF
// 用它标注父帧，尚未收到时按 camera_init 处理。
std::string input_odom_frame_id = "camera_init";

bool ros_exit_flag = false;

void SigHandle(int sig) {

    ros_exit_flag = true;
    RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Catch sig %d", sig);
}

void ImuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {

    double time = stamp_seconds(msg->header.stamp);
    ImuData imu_data;
    imu_data.timeStamp = time;
    imu_data.cur_imu_gyr = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    imu_data.cur_imu_acc = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    if (!std::isfinite(time) || time <= 0 || !imu_data.cur_imu_gyr.allFinite() || !imu_data.cur_imu_acc.allFinite()) return;
    if (imu_buffer.size() >= 400) imu_buffer.pop_front();
    imu_buffer.push_back({time, imu_data, stamp_ns(msg->header.stamp)});
}

void OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg, LocalizationTrace& trace, bool validate_pose = false) {

    double time = stamp_seconds(msg->header.stamp);
    // 记录输入里程计的 frame_id：tilt 话题与 camera_init->output_frame_id 静态 TF 用它作父帧。
    if (!msg->header.frame_id.empty()) {
        input_odom_frame_id = msg->header.frame_id;
    }
    Eigen::Matrix4d odom = Eigen::Matrix4d::Identity();
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (validate_pose) {
        const double norm = q.norm();
        if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.01 || stamp_zero(msg->header.stamp)) {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("sunray_point_lio"), steady_clock(), 1000, "Discarding invalid SLAM orientation or timestamp");
            return;
        }
        q.normalize();
    }
    odom.block<3, 3>(0, 0) = q.toRotationMatrix();
    odom.block<3, 1>(0, 3) = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    if (!odom.allFinite() || time <= 0) return;
    if (odom_buffer.size() >= 64) odom_buffer.pop_front();
    odom_buffer.push_back({time, odom, stamp_ns(msg->header.stamp)});
    trace.recordOdometry(*msg);
}

// Optional camera-posterior input for OpenVINS. Preserve its IMU-clock stamp;
// like the existing odometry input, only pose is observed (not twist/covariance).
void PoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr& msg, LocalizationTrace& trace) {
    nav_msgs::msg::Odometry::SharedPtr odom(new nav_msgs::msg::Odometry);
    odom->header = msg->header;
    odom->pose = msg->pose;
    OdomCallback(odom, trace);
}

nav_msgs::msg::Odometry BuildOdometryMsg(const EkfState& state,
                                    const Eigen::Quaterniond& tilt_rotation,
                                    const Eigen::Vector3d& gyro_body,
                                    const std::string& output_frame_id) {

    nav_msgs::msg::Odometry odom_msg;

    odom_msg.header.stamp = message_stamp(state.timestamp);
    // 输出帧由参数 output_frame_id 指定，默认 "world"：它是 tilt_rotation 旋过的重力对齐帧，
    // 并非输入 /Odometry 的 camera_init 帧（语义见开机日志 Frame semantics）。
    odom_msg.header.frame_id = output_frame_id;
    odom_msg.child_frame_id = "body";

    const Eigen::Vector3d corrected_pos = tilt_rotation * state.pos;
    const Eigen::Vector3d corrected_vel = tilt_rotation * state.vel;
    // 与 corrected_attitude 同一相似变换：把传感器机体系角速度转到发布机体系。
    const Eigen::Vector3d corrected_omega_body = tilt_rotation * (gyro_body - state.bg);
    Eigen::Quaterniond corrected_attitude =
        tilt_rotation * state.rot * tilt_rotation.inverse();
    corrected_attitude.normalize();

    // Set position
    odom_msg.pose.pose.position.x = corrected_pos.x();
    odom_msg.pose.pose.position.y = corrected_pos.y();
    odom_msg.pose.pose.position.z = corrected_pos.z();

    // Set orientation
    odom_msg.pose.pose.orientation.w = corrected_attitude.w();
    odom_msg.pose.pose.orientation.x = corrected_attitude.x();
    odom_msg.pose.pose.orientation.y = corrected_attitude.y();
    odom_msg.pose.pose.orientation.z = corrected_attitude.z();

    // Set velocity
    odom_msg.twist.twist.linear.x = corrected_vel.x();
    odom_msg.twist.twist.linear.y = corrected_vel.y();
    odom_msg.twist.twist.linear.z = corrected_vel.z();
    odom_msg.twist.twist.angular.x = corrected_omega_body.x();
    odom_msg.twist.twist.angular.y = corrected_omega_body.y();
    odom_msg.twist.twist.angular.z = corrected_omega_body.z();

    return odom_msg;
}

void PublishOdometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &odom_pub,
                     const EkfState& state,
                     const Eigen::Quaterniond& tilt_rotation,
                     const Eigen::Vector3d& gyro_body,
                     const std::string& output_frame_id) {

    odom_pub->publish(BuildOdometryMsg(state, tilt_rotation, gyro_body, output_frame_id));
}

int main(int argc, char** argv) {

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("ekf_odometry_node");
    auto &nh = *node;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    std::string imu_topic, odom_topic, output_topic, pose_topic;
    std::string output_frame_id;
    bool publish_tilt_topic = true;
    bool publish_frame_tf = true;
    bool input_already_gravity_aligned = true;
    double residual_tilt_warn_deg = 5.0;
    std::string source_name = "slam";
    double odom_pos_noise_x = 0.0005;
    double odom_pos_noise_y = 0.0005;
    double odom_pos_noise_z = 0.0005;
    double odom_rot_noise_roll = 0.0005;
    double odom_rot_noise_pitch = 0.0005;
    double odom_rot_noise_yaw = 0.0005;
    double gyr_cov_x = 0.1;
    double gyr_cov_y = 0.1;
    double gyr_cov_z = 0.1;
    double acc_cov_x = 0.15;
    double acc_cov_y = 0.15;
    double acc_cov_z = 0.15;
    double bias_gyr_cov_x = 0.0001;
    double bias_gyr_cov_y = 0.0001;
    double bias_gyr_cov_z = 0.0001;
    double bias_acc_cov_x = 0.0005;
    double bias_acc_cov_y = 0.0005;
    double bias_acc_cov_z = 0.0005;

    param<std::string>(nh, "imu_topic", imu_topic, "/livox/imu");
    param<std::string>(nh, "odom_topic", odom_topic, "/Odometry");
    param<std::string>(nh, "pose_topic", pose_topic, "");
    // 输出话题可通过参数覆盖，便于同一 EKF 节点服务不同定位源
    // （Fast-LIO 默认 /sunray/ekf_odometry，Point-LIO 用 /sunray/pointlio_ekf_odometry）。
    param<std::string>(nh, "output_topic", output_topic, "/sunray/ekf_odometry");
    // output_frame_id：本节点输出位姿所在帧，默认沿用历史名称 "world" 以兼容下游
    // （localization_fusion 的重力对齐帧）。统一后端对齐模式下它与输入 /Odometry 的
    // camera_init 数值等价（仅由一条近似单位静态 TF 相连）；旧模式（input_already_gravity_aligned
    // =false）下它才是 camera_init 经安装倾角旋转后的帧。
    param<std::string>(nh, "output_frame_id", output_frame_id, "world");
    // input_already_gravity_aligned：上游已完成重力对齐（订阅 *_aligned）。true 时本节点不再
    // 估计/施加安装倾角（tilt_rotation 取单位阵），只做 IMU 高频预测 + SLAM 低频校正；
    // false 时回退旧行为（从 IMU 估计倾角并旋转输出），仅用于未对齐输入或对照测试。
    param<bool>(nh, "input_already_gravity_aligned", input_already_gravity_aligned, true);
    // residual_tilt_warn_deg：对齐模式下从 IMU 估出的残余倾角超过该阈值（度）时告警，
    // 用于发现"上游对齐未生效 / 话题接错"（例如误喂原始流）。
    param<double>(nh, "residual_tilt_warn_deg", residual_tilt_warn_deg, 5.0);
    // source_name：日志标识（fastlio / pointlio / ...），仅用于可读性。
    param<std::string>(nh, "source_name", source_name, "slam");
    // publish_tilt_topic：是否在 <output_topic>/tilt 上 latched 发布 tilt_rotation 四元数。
    param<bool>(nh, "publish_tilt_topic", publish_tilt_topic, true);
    // publish_frame_tf：是否发布 camera_init -> output_frame_id 静态 TF（旋转 = tilt_rotation 的逆，平移 = 0）。
    param<bool>(nh, "publish_frame_tf", publish_frame_tf, true);
    param<double>(nh, "odom_pos_noise_x", odom_pos_noise_x, 0.0005);
    param<double>(nh, "odom_pos_noise_y", odom_pos_noise_y, 0.0005);
    param<double>(nh, "odom_pos_noise_z", odom_pos_noise_z, 0.0005);
    param<double>(nh, "odom_rot_noise_roll", odom_rot_noise_roll, 0.0005);
    param<double>(nh, "odom_rot_noise_pitch", odom_rot_noise_pitch, 0.0005);
    param<double>(nh, "odom_rot_noise_yaw", odom_rot_noise_yaw, 0.0005);
    param<double>(nh, "gyr_cov_x", gyr_cov_x, 0.1);
    param<double>(nh, "gyr_cov_y", gyr_cov_y, 0.1);
    param<double>(nh, "gyr_cov_z", gyr_cov_z, 0.1);
    param<double>(nh, "acc_cov_x", acc_cov_x, 0.15);
    param<double>(nh, "acc_cov_y", acc_cov_y, 0.15);
    param<double>(nh, "acc_cov_z", acc_cov_z, 0.15);
    param<double>(nh, "bias_gyr_cov_x", bias_gyr_cov_x, 0.0001);
    param<double>(nh, "bias_gyr_cov_y", bias_gyr_cov_y, 0.0001);
    param<double>(nh, "bias_gyr_cov_z", bias_gyr_cov_z, 0.0001);
    param<double>(nh, "bias_acc_cov_x", bias_acc_cov_x, 0.0005);
    param<double>(nh, "bias_acc_cov_y", bias_acc_cov_y, 0.0005);
    param<double>(nh, "bias_acc_cov_z", bias_acc_cov_z, 0.0005);

    std::string trace_topic, performance_topic;
    bool trace_enabled = true;
    param<std::string>(nh, "trace_topic", trace_topic, "");
    param<std::string>(nh, "performance_topic", performance_topic, "");
    param<bool>(nh, "localization_trace_enabled", trace_enabled, true);
    LocalizationTrace trace(nh, trace_enabled ? trace_topic : "", performance_topic, source_name);

    double max_prediction_age_s = 0.0;
    param(nh, "max_prediction_age_s", max_prediction_age_s, 0.0);
    if (!std::isfinite(max_prediction_age_s) || max_prediction_age_s < 0.0) {
        RCLCPP_ERROR(rclcpp::get_logger("sunray_point_lio"), "max_prediction_age_s must be finite and nonnegative");
        return 1;
    }
    const bool guard_predictions = max_prediction_age_s > 0.0;

    // Setup subscriber
    auto imu_sub = nh.create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(100), ImuCallback);
    rclcpp::SubscriptionBase::SharedPtr odom_sub;
    if (pose_topic.empty()) {
        odom_sub = nh.create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10, [&trace, guard_predictions](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { OdomCallback(msg, trace, guard_predictions); });
    } else {
        odom_sub = nh.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            pose_topic, 10, [&trace](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr& msg) {
                PoseCallback(msg, trace);
            });
        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry] Experimental pose-only input: %s; upstream twist/covariance are not fused", pose_topic.c_str());
        odom_topic = pose_topic; // startup diagnostics report the actual input
    }

    // Setup publisher
    auto ekf_odom_pub = nh.create_publisher<nav_msgs::msg::Odometry>(output_topic, rclcpp::SensorDataQoS());
    // tilt 观测话题：latched（第 3 个参数 true）只发布一次，晚订阅的排查工具也能拿到
    // 实际施加的旋转；统一后端对齐模式下恒为单位四元数。语义 = camera_init -> output_frame_id。
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr tilt_pub;
    if (publish_tilt_topic) {
        tilt_pub = nh.create_publisher<geometry_msgs::msg::QuaternionStamped>(output_topic + "/tilt", rclcpp::QoS(1).transient_local());
    }
    // 静态 TF 广播器：对象必须存活到节点退出（析构即反注册 /tf_static），故声明在 main 作用域；
    // 关闭 publish_frame_tf 时不创建，避免空占 /tf_static。
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster;
    if (publish_frame_tf) {
        static_tf_broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node);
    }

    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Unified high-rate backend starting...", source_name.c_str());
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Subscribing to IMU topic: %s", source_name.c_str(), imu_topic.c_str());
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Subscribing to Odometry topic: %s", source_name.c_str(), odom_topic.c_str());
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Publishing to: %s (frame_id: %s)",
             source_name.c_str(), output_topic.c_str(), output_frame_id.c_str());
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] input_already_gravity_aligned=%s, residual_tilt_warn_deg=%.2f",
             source_name.c_str(),
             input_already_gravity_aligned ? "true" : "false",
             residual_tilt_warn_deg);
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Tilt topic: %s, frame TF: %s",
             source_name.c_str(),
             publish_tilt_topic ? "enabled" : "disabled",
             publish_frame_tf ? "enabled" : "disabled");
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "SLAM odom observation noise pos: %.6f %.6f %.6f, rot: %.6f %.6f %.6f",
             odom_pos_noise_x,
             odom_pos_noise_y,
             odom_pos_noise_z,
             odom_rot_noise_roll,
             odom_rot_noise_pitch,
             odom_rot_noise_yaw);
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "EKF process noise gyr: %.6f %.6f %.6f, acc: %.6f %.6f %.6f",
             gyr_cov_x,
             gyr_cov_y,
             gyr_cov_z,
             acc_cov_x,
             acc_cov_y,
             acc_cov_z);
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "EKF bias process noise gyr: %.6f %.6f %.6f, acc: %.6f %.6f %.6f",
             bias_gyr_cov_x,
             bias_gyr_cov_y,
             bias_gyr_cov_z,
             bias_acc_cov_x,
             bias_acc_cov_y,
             bias_acc_cov_z);


    rclcpp::WallRate rate(300);
    const double max_odom_delay = 0.15;

    // 初始化IMU重力，陀螺仪偏置
    std::shared_ptr<ImuProcess> imu_process = std::make_shared<ImuProcess>();

    bool imu_init_flag = false;

    while (rclcpp::ok()) {

        if (ros_exit_flag || imu_init_flag)
            break;

        executor.spin_some();

        while (!imu_buffer.empty()) {

            auto cur_imu = imu_buffer.front();
            imu_buffer.pop_front();

            if (imu_process->ImuInit(cur_imu.data)) {

                imu_init_flag = true;
                RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "Imu Initialized!");
                break;
            }
        }

        rate.sleep();
    }

    // 初始化EKF滤波器
    std::shared_ptr<EkfFilter> ekf_filter = std::make_shared<EkfFilter>();

    ekf_filter->SetInitGyrBias(imu_process->GetInitGyrBias());
    ekf_filter->SetInitGravity(imu_process->GetInitGravity());

    // 统一后端契约：输入对齐流时 tilt_rotation 取单位阵；否则回退旧行为。
    // 先无条件估计一次"残余倾角"：既给旧行为用，也用于对齐模式的健康检查。
    const Eigen::Quaterniond estimated_tilt = imu_process->GetTiltRotation();
    const double estimated_tilt_deg =
        Eigen::AngleAxisd(estimated_tilt).angle() * 180.0 / M_PI;

    Eigen::Quaterniond tilt_rotation = estimated_tilt;
    if (input_already_gravity_aligned) {
        // 输入已是重力对齐系（world 天然水平）：不再二次旋转，否则会在对齐流上又叠一次
        // 安装倾角，制造新的坐标系混用（这正是接入前 |Δ|≈θ·|p| 的根因）。
        tilt_rotation = Eigen::Quaterniond::Identity();

        if (imu_topic.find("_aligned") == std::string::npos) {
            RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] input_already_gravity_aligned=true 但 imu_topic='%s' "
                     "不含 '_aligned'，请确认订阅了驱动重力对齐流。",
                     source_name.c_str(), imu_topic.c_str());
        }
        if (estimated_tilt_deg > residual_tilt_warn_deg) {
            RCLCPP_ERROR(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] 对齐模式下 IMU 残余倾角 %.2f deg > 阈值 %.2f deg："
                      "上游重力对齐可能未生效（驱动未启动或误喂原始 IMU）。",
                      source_name.c_str(), estimated_tilt_deg, residual_tilt_warn_deg);
        }
    }

    // tilt_rotation 决定本节点输出的坐标含义，必须显式打印。
    const Eigen::AngleAxisd applied_tilt_angle_axis(tilt_rotation);
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Input already gravity aligned: %s; estimated residual tilt %.4f deg; "
             "applied tilt %.4f deg (%s)",
             source_name.c_str(),
             input_already_gravity_aligned ? "true" : "false",
             estimated_tilt_deg,
             applied_tilt_angle_axis.angle() * 180.0 / M_PI,
             input_already_gravity_aligned ? "forced identity" : "estimated & applied");
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Applied rotation (camera_init -> %s): angle %.4f deg, axis (%.6f, %.6f, %.6f)",
             source_name.c_str(),
             output_frame_id.c_str(),
             applied_tilt_angle_axis.angle() * 180.0 / M_PI,
             applied_tilt_angle_axis.axis().x(),
             applied_tilt_angle_axis.axis().y(),
             applied_tilt_angle_axis.axis().z());
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Applied rotation quaternion (w, x, y, z): (%.6f, %.6f, %.6f, %.6f)",
             source_name.c_str(),
             tilt_rotation.w(),
             tilt_rotation.x(),
             tilt_rotation.y(),
             tilt_rotation.z());
    // 语义说明：统一后端下 output_frame_id（默认 world）与输入帧（camera_init）在重力对齐契约
    // 生效时数值等价，仅靠一条（近似）单位静态 TF 相连。消费者仍应按帧名取值，不要交叉混用。
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[ekf_odometry:%s] Frame semantics: publishes pose in '%s' from odom topic '%s' "
             "(input frame '%s'). With input_already_gravity_aligned=true the two frames coincide "
             "(identity camera_init -> %s); consumers should still use frame names, not mix values.",
             source_name.c_str(),
             output_frame_id.c_str(),
             odom_topic.c_str(),
             input_odom_frame_id.c_str(),
             output_frame_id.c_str());

    // tilt 观测话题：latched 发布一次即可（tilt_rotation 在 IMU 初始化完成时已确定）。
    // 对齐模式下这里恒为单位四元数（只是保持话题契约，便于下游排查）；旧模式下为估计出的
    // 安装倾角。header.frame_id 取输入 odom 的 frame_id；四元数语义 = camera_init ->
    // output_frame_id 的旋转，与 BuildOdometryMsg 中实际施加的 tilt_rotation 一致。
    if (publish_tilt_topic) {
        geometry_msgs::msg::QuaternionStamped tilt_msg;
        tilt_msg.header.stamp = node->now();
        tilt_msg.header.frame_id = input_odom_frame_id;
        tilt_msg.quaternion.w = tilt_rotation.w();
        tilt_msg.quaternion.x = tilt_rotation.x();
        tilt_msg.quaternion.y = tilt_rotation.y();
        tilt_msg.quaternion.z = tilt_rotation.z();
        tilt_pub->publish(tilt_msg);
    }

    // 静态 TF camera_init -> output_frame_id：平移 = 0。对齐模式下这是单位变换，保留它是为了
    // 维持 TF 树连通（camera_init --(本 TF)--> world --fusion--> sunray_global -> sunray_local ->
    // base_link），避免 RViz 等对 camera_init 的查询断链。父帧取输入 odom 的 frame_id
    // （Fast-LIO / Point-LIO 均为 camera_init）。
    // 注意 TF 约定：frame_id=父帧、child_frame_id=子帧，rotation 是"子帧在父帧中的姿态"，
    // 即把子帧坐标映到父帧坐标的旋转（p_parent = R * p_child）；而 tilt_rotation 满足
    // p_output = tilt_rotation * p_camera_init，故此处取 tilt_rotation 的逆：
    // 它与上面 tilt 话题的四元数互为逆，数值不要直接混用。
    // child 帧固定取 output_frame_id（默认 "world"，正是 localization_fusion 的重力对齐帧）；
    // 不要写成 <agent>/sunray_local：fusion 已经发布
    // world --identity--> <agent>/sunray_global --identity--> <agent>/sunray_local，
    // 再给 sunray_local 一个不同父帧会形成多父帧冲突。
    if (static_tf_broadcaster) {
        const Eigen::Quaterniond camera_init_to_output = tilt_rotation.inverse();
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = node->now();
        tf_msg.header.frame_id = input_odom_frame_id;
        tf_msg.child_frame_id = output_frame_id;
        tf_msg.transform.translation.x = 0.0;
        tf_msg.transform.translation.y = 0.0;
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation.w = camera_init_to_output.w();
        tf_msg.transform.rotation.x = camera_init_to_output.x();
        tf_msg.transform.rotation.y = camera_init_to_output.y();
        tf_msg.transform.rotation.z = camera_init_to_output.z();
        static_tf_broadcaster->sendTransform(tf_msg);
    }

    ekf_filter->SetProcessNoise(Eigen::Vector3d(gyr_cov_x,
                                                gyr_cov_y,
                                                gyr_cov_z),
                                Eigen::Vector3d(acc_cov_x,
                                                acc_cov_y,
                                                acc_cov_z),
                                Eigen::Vector3d(bias_gyr_cov_x,
                                                bias_gyr_cov_y,
                                                bias_gyr_cov_z),
                                Eigen::Vector3d(bias_acc_cov_x,
                                                bias_acc_cov_y,
                                                bias_acc_cov_z));
    ekf_filter->SetObservationNoise(Eigen::Vector3d(odom_pos_noise_x,
                                                    odom_pos_noise_y,
                                                    odom_pos_noise_z),
                                    Eigen::Vector3d(odom_rot_noise_roll,
                                                    odom_rot_noise_pitch,
                                                    odom_rot_noise_yaw));

    const EkfFilter initialized_filter = *ekf_filter;
    double correction_stamp = 0.0;
    using Clock = std::chrono::steady_clock;
    Clock::time_point correction_received;
    const auto expired = [&](double imu_stamp) {
        return guard_predictions && (imu_stamp - correction_stamp > max_prediction_age_s ||
            std::chrono::duration<double>(Clock::now() - correction_received).count() > max_prediction_age_s);
    };
    bool ekf_init_flag = false;
    while (rclcpp::ok()) {

        if (ros_exit_flag || ekf_init_flag)
            break;

        executor.spin_some();

        while (!imu_buffer.empty() && !odom_buffer.empty()) {

            auto cur_imu = imu_buffer.front();
            auto cur_odom = odom_buffer.front();

            double dt = cur_imu.timestamp - cur_odom.timestamp;

            if (dt < 0) {

                imu_buffer.pop_front();

            } else {

                if (dt > 0.1 || (guard_predictions && (!cur_odom.data.allFinite() || cur_odom.timestamp <= 0))) {

                    odom_buffer.pop_front();

                } else {

                    correction_stamp = cur_odom.timestamp;
                    correction_received = cur_odom.received;
                    ekf_filter->SetInitPose(cur_odom.data);  //设置初始值

                    odom_buffer.pop_front();

                    // IMU预积分的第一帧
                    ImuData imu_data;
                    double dt = 0;
                    imu_process->ProcessIMU(cur_imu.data, imu_data, dt);
                    imu_buffer.pop_front();

                    ekf_init_flag = true;
                    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "EKF Initialized!");
                    break;
                }
            }
        }

        rate.sleep();
    }

    std::uint64_t state_stamp_ns = 0;
    while (rclcpp::ok()) {

        if (ros_exit_flag)
            break;

        executor.spin_some();

        // EKF预测-更新循环：IMU驱动发布，odom只在时间到达时校正
        if (!imu_buffer.empty()) {

            auto cur_imu = imu_buffer.front();

            bool reseeded = false;
            while (!odom_buffer.empty() && odom_buffer.front().timestamp <= cur_imu.timestamp) {

                double odom_delay = cur_imu.timestamp - odom_buffer.front().timestamp;

                const auto& correction = odom_buffer.front();
                const bool unusable = guard_predictions && (correction.timestamp <= correction_stamp ||
                    !correction.data.allFinite() || std::chrono::duration<double>(
                        Clock::now() - correction.received).count() > max_prediction_age_s);
                if (unusable || odom_delay > max_odom_delay) {

                    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("sunray_point_lio"), steady_clock(), 1000, "Drop stale odom, delay: %.3f s", odom_delay);
                    if (trace.enabled()) {
                        const auto state = ekf_filter->GetEkfState();
                        trace.recordCorrection(odom_buffer.front().stamp_ns, cur_imu.stamp_ns,
                                               state_stamp_ns, false, state, state);
                    }
                    odom_buffer.pop_front();
                    continue;
                }

                // 无条件校正：本节点不判断 SLAM 位姿是否可信（无门控/无降级）。
                // 有效性/离群判断由系统级安全检查机制负责。
                const bool trace_correction = trace.enabled();
                const auto before = trace_correction ? ekf_filter->GetEkfState() : EkfState{};
                const auto update_started_ns = trace.startTiming();
                if (expired(cur_imu.timestamp)) {
                    // Reuse initial noise, covariance and IMU calibration. Discard the stale trajectory.
                    *ekf_filter = initialized_filter;
                    ekf_filter->SetInitPose(correction.data);
                    reseeded = true;
                    RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "Fresh SLAM correction received; reinitializing EKF pose");
                } else {
                    ekf_filter->Update(correction.data);
                }
                correction_stamp = correction.timestamp;
                correction_received = correction.received;
                trace.recordTiming(LocalizationTrace::Step::Update, update_started_ns);
                if (trace_correction) {
                    trace.recordCorrection(odom_buffer.front().stamp_ns, cur_imu.stamp_ns,
                                           state_stamp_ns, true, before, ekf_filter->GetEkfState());
                }
                odom_buffer.pop_front();
            }

            ImuData imu_data;
            double dt = 0.0;
            imu_process->ProcessIMU(cur_imu.data, imu_data, dt);
            imu_buffer.pop_front();

            if (expired(cur_imu.timestamp) || reseeded) {
                // Consume IMU bookkeeping during a gap, without integrating or publishing it.
                trace.recordImu(cur_imu.stamp_ns, dt, cur_imu.data, imu_data, false);
                continue;
            }
            const bool predicted = dt > 0.0 && std::isfinite(dt);
            if (predicted) {

                const auto predict_started_ns = trace.startTiming();
                ekf_filter->Predict(imu_data, dt);
                trace.recordTiming(LocalizationTrace::Step::Predict, predict_started_ns);
                state_stamp_ns = cur_imu.stamp_ns;
                PublishOdometry(ekf_odom_pub,
                                ekf_filter->GetEkfState(),
                                tilt_rotation,
                                imu_data.cur_imu_gyr,
                                output_frame_id);

            } else {

                RCLCPP_WARN_THROTTLE(rclcpp::get_logger("sunray_point_lio"), steady_clock(), 1000, "Skip IMU frame with invalid dt: %.9f", dt);
            }
            trace.recordImu(cur_imu.stamp_ns, dt, cur_imu.data, imu_data, predicted);
        }

        rate.sleep();
    }

    return 0;
}
