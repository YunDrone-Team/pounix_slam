#ifndef EKF_FILTER_H
#define EKF_FILTER_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include "ekf/so3_math.h"
#include "imu_process.h"

//状态量
struct EkfState {

    double timestamp = 0.0;

    Eigen::Vector3d pos = Eigen::Vector3d(0, 0, 0);
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d vel = Eigen::Vector3d(0, 0, 0);
    Eigen::Vector3d bg = Eigen::Vector3d(0, 0, 0);
    Eigen::Vector3d ba = Eigen::Vector3d(0, 0, 0);
    Eigen::Vector3d grav = Eigen::Vector3d(0, 0, 0);
};

class EkfFilter {

  public:
    EkfFilter();

    ~EkfFilter(){};

    EkfState GetEkfState() {
        return x_;
    }

    // 用 SLAM 里程计位姿做一次校正。无条件执行：本滤波器不做任何"是否可信"的门控，
    // 异常/安全检查由系统级机制负责（见文件末尾设计约定）。
    void Update(const Eigen::Matrix4d& reg_pose);

    void SetObservationNoise(const Eigen::Vector3d& pos_noise,
                             const Eigen::Vector3d& rot_noise);

    void SetProcessNoise(const Eigen::Vector3d& gyr_cov,
                         const Eigen::Vector3d& acc_cov,
                         const Eigen::Vector3d& bias_gyr_cov,
                         const Eigen::Vector3d& bias_acc_cov);

    void SetInitGyrBias(const Eigen::Vector3d& init_gyr_bias) {
        x_.bg = init_gyr_bias;
    }

    void SetInitGravity(const Eigen::Vector3d& init_gravity) {
        x_.grav = init_gravity;
    }

    void SetInitPose(const Eigen::Matrix4d& reg_pose) {
        x_.pos = reg_pose.block<3, 1>(0, 3);
        x_.rot = Eigen::Quaterniond(reg_pose.block<3, 3>(0, 0));
    }

    void Predict(const ImuData& imu_data, double dt);

  private:
    EkfState x_;

    //协方差矩阵
    Eigen::Matrix<double, 18, 18> P_ = Eigen::Matrix<double, 18, 18>::Zero();

    //状态转移噪声协方差矩阵
    Eigen::Matrix<double, 12, 12> Q_ = Eigen::Matrix<double, 12, 12>::Zero();

    //观测噪声
    Eigen::Matrix<double, 6, 6> R_ = Eigen::Matrix<double, 6, 6>::Identity() * 0.0005;

    Eigen::Matrix<double, 18, 12> Df_Dw(const EkfState& x_in, const ImuData& imu_data);

    Eigen::Matrix<double, 18, 18> Df_Dx(const EkfState& x_in, const ImuData& imu_data);

    EkfState BoxPlus(const EkfState& x_in, const Eigen::Matrix<double, 18, 1>& f_);

    Eigen::Matrix<double, 18, 1> Get_F(const EkfState& x_in, const ImuData& imu_data);
};

// 设计约定（勿回退）：EkfFilter 只做 IMU 预测 + SLAM 位姿校正，不承担"数据是否可信"的判断。
// 历史上这里有一个 innovation Mahalanobis hard gate：超阈值就拒绝校正、但节点仍以 200Hz
// 发布纯惯导推算，下游只按"消息是否新鲜"判断有效性，于是产生"新鲜但已失效"的里程计并在
// 控制回路上无界漂移。该门控已移除：输入一律参与校正，输出始终为融合结果；离群/失效判断
// 交由系统级安全检查机制。

#endif
