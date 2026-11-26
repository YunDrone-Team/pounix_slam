#include "imu_process.h"

#include <cmath>

Eigen::Quaterniond ImuProcess::GetTiltRotation() const {

    // 用"实测重力方向 -> 世界重力方向"的最小旋转估计安装倾角（与 livox_ros_driver2 的
    // sunray_alignment 同一公式）。注意：统一后端默认 input_already_gravity_aligned=true，
    // 输入已是驱动对齐流，本函数只用于诊断残余倾角；只有在显式关闭该开关（原始未对齐输入）
    // 时其结果才会被施加到输出上。
    if (mean_imu_acc_.norm() < 1e-6) {
        return Eigen::Quaterniond::Identity();
    }

    const Eigen::Vector3d gravity_sensor = -mean_imu_acc_.normalized();
    const Eigen::Vector3d gravity_world(0.0, 0.0, -1.0);

    Eigen::Quaterniond rotation =
        Eigen::Quaterniond::FromTwoVectors(gravity_sensor, gravity_world);
    rotation.normalize();
    return rotation;
}

void ImuProcess::ProcessIMU(const ImuData& input_imu_data, ImuData& output_imu_data, double& dt) {

    static bool first_frame_flag = true;

    Eigen::Vector3d cur_imu_gyr = input_imu_data.cur_imu_gyr;
    Eigen::Vector3d cur_imu_acc = input_imu_data.cur_imu_acc;
    double cur_imu_timeStamp = input_imu_data.timeStamp;

    if (first_frame_flag) {

        last_imu_gyr_ = cur_imu_gyr;
        last_imu_acc_ = cur_imu_acc;
        last_imu_timeStamp_ = cur_imu_timeStamp;
        first_frame_flag = false;
        return;
    }

    dt = cur_imu_timeStamp - last_imu_timeStamp_;

    // 中值积分
    output_imu_data.timeStamp = cur_imu_timeStamp;
    output_imu_data.cur_imu_gyr = 0.5 * (cur_imu_gyr + last_imu_gyr_);
    output_imu_data.cur_imu_acc = 0.5 * (cur_imu_acc + last_imu_acc_);
    output_imu_data.cur_imu_acc = output_imu_data.cur_imu_acc * G_m_s2 / mean_imu_acc_.norm();  //通过重力数值对加速度进行调整

    last_imu_gyr_ = cur_imu_gyr;
    last_imu_acc_ = cur_imu_acc;
    last_imu_timeStamp_ = cur_imu_timeStamp;
}

bool ImuProcess::ImuInit(const ImuData& input_imu_data) {

    static int iter_num = 0;

    Eigen::Vector3d cur_imu_gyr = input_imu_data.cur_imu_gyr;
    Eigen::Vector3d cur_imu_acc = input_imu_data.cur_imu_acc;
    double cur_imu_timeStamp = input_imu_data.timeStamp;

    ++iter_num;

    mean_imu_acc_ += (cur_imu_acc - mean_imu_acc_) / iter_num;
    mean_imu_gyr_ += (cur_imu_gyr - mean_imu_gyr_) / iter_num;

    // 与transform节点一致，累计200帧数据后完成IMU初始化
    if (iter_num > 199) {

        gravity_ = -mean_imu_acc_ / mean_imu_acc_.norm() * G_m_s2;
        return true;

    } else {

        return false;
    }
}
