// #ifndef PARAM_H
// #define PARAM_H
#pragma once
#include "ros2_support.hpp"
#include <Eigen/Eigen>
#include <Eigen/Core>
#include <cstring>
#include "preprocess.h"
#include "IMU_Processing.h"
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mutex>
#include <omp.h>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <ivox/ivox3d.h>

#include <condition_variable>
#include <sensor_msgs/msg/imu.hpp>
#include <pcl/common/transforms.h>
#include <geometry_msgs/msg/vector3.hpp>

// #define IVOX_NODE_TYPE_PHC

#ifdef IVOX_NODE_TYPE_PHC
    using IVoxType = faster_lio::IVox<3, faster_lio::IVoxNodeType::PHC, PointType>;
#else
    using IVoxType = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, PointType>;
#endif

extern bool is_first_frame;
extern double lidar_end_time, first_lidar_time, time_con;
extern double last_timestamp_lidar, last_timestamp_imu;
// Sunray(#121): 时间戳回退超过该阈值(秒)时重置时间基准并重建 LIO，而非永久丢弃。
extern double time_rewind_reset_threshold;
// Sunray(#76): 里程计延迟/积压治理参数。
extern int    max_lidar_buffer;   // >0 时限制待处理雷达帧数，界定里程计延迟上界
extern double path_pub_freq;      // /path 发布频率(Hz)，<=0 表示每帧发布
extern int    path_max_poses;     // /path 保留的最大位姿数，<=0 表示不限
// Sunray(#41): 在线动态点抑制（入图前时序持久性检查）参数。
extern bool   dynamic_removal_enable;
extern int    dynamic_removal_min_hits;
extern double dynamic_removal_voxel_size;
extern int    dynamic_removal_ttl_frames;
extern int pcd_index;
extern IVoxType::Options ivox_options_;
extern int ivox_nearby_type;
extern state_input state_in;
extern state_output state_out;
extern std::string lid_topic, imu_topic;
extern bool prop_at_freq_of_imu, check_satu, con_frame, cut_frame;
extern bool use_imu_as_input, space_down_sample;
extern bool extrinsic_est_en, publish_odometry_without_downsample;
extern int  init_map_size, con_frame_num;
extern double match_s, satu_acc, satu_gyro, cut_frame_time_interval;
extern float  plane_thr;
extern double filter_size_surf_min, filter_size_map_min, fov_deg;
// extern double cube_len;
extern float  DET_RANGE;
extern bool   imu_en;
extern double imu_time_inte;
extern double laser_point_cov, acc_norm;
extern double acc_cov_input, gyr_cov_input, vel_cov;
extern double gyr_cov_output, acc_cov_output, b_gyr_cov, b_acc_cov;
extern double imu_meas_acc_cov, imu_meas_omg_cov;
extern int    lidar_type, pcd_save_interval;
extern std::vector<double> gravity_init, gravity;
extern bool   runtime_pos_log, pcd_save_en, path_en;
extern bool   scan_pub_en, scan_body_pub_en;
// Sunray 扩展：里程计输出话题、高频输出限频、TF 广播开关。
extern std::string odom_pub_topic;
// Sunray 扩展：安装倾角旋转 R_body<-imu 的 latched 发布话题，供外部速度观测器恢复 IMU 姿态。
extern std::string body_align_topic;
extern double publish_odom_max_freq;
extern bool   publish_tf_en;
// Sunray 扩展：发布的位姿是否按机体系输出（消除静态安装倾角）。
extern bool   publish_pose_in_body_frame;
extern shared_ptr<Preprocess> p_pre;
extern shared_ptr<ImuProcess> p_imu;
extern bool is_first_frame;

extern std::vector<double> extrinT;
extern std::vector<double> extrinR;
extern double time_diff_lidar_to_imu;
extern double lidar_time_inte, first_imu_time;
extern int cut_frame_num, orig_odom_freq;
extern double online_refine_time; //unit: s
extern bool cut_frame_init;
extern double time_update_last, time_current, time_predict_last_const, t_last;

extern MeasureGroup Measures;

extern ofstream fout_out, fout_imu_pbp;
void readParameters(rclcpp::Node &n);
void open_file();
Eigen::Matrix<double, 3, 1> SO3ToEuler(const SO3 &orient);
void reset_cov(Eigen::Matrix<double, 24, 24> & P_init);
void reset_cov_output(Eigen::Matrix<double, 30, 30> & P_init_output);
