#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
// #include <so3_math.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include "li_initialization.h"
#include "preview_interpolation.hpp"
#include <malloc.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <memory>
#include <atomic>
#include <unordered_map>
// #include <cv_bridge/cv_bridge.h>
// #include "matplotlibcpp.h"
// #include <ros/console.h>

using namespace std;

#define PUBFRAME_PERIOD     (20)

const float MOV_THRESHOLD = 1.5f;

string root_dir = ROOT_DIR;

// —— Sunray 修复 (Point-LIO issue #112/#83/#18) ——
// 上游把点云保存到 ROOT_DIR/PCD/ 下，却从不创建该目录；目录不存在时
// pcl::PCDWriter::writeBinary() 会失败但不中断程序，表现为“跑完了却没有地图文件”。
// 这里幂等地逐级创建目录，并统一检查写入结果。
static bool ensure_dir_exists(const std::string &dir)
{
    struct stat st;
    if (stat(dir.c_str(), &st) == 0)
    {
        return S_ISDIR(st.st_mode);
    }
    std::string path;
    for (size_t i = 0; i < dir.size(); ++i)
    {
        path.push_back(dir[i]);
        if (dir[i] == '/' || i + 1 == dir.size())
        {
            if (path != "/" && stat(path.c_str(), &st) != 0)
            {
                ::mkdir(path.c_str(), 0755);
            }
        }
    }
    return stat(dir.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

static bool save_pcd_file(const std::string &file_path, const PointCloudXYZI::Ptr &cloud)
{
    const std::string pcd_dir = std::string(ROOT_DIR) + "PCD";
    if (!ensure_dir_exists(pcd_dir))
    {
        RCLCPP_ERROR(rclcpp::get_logger("sunray_point_lio"), "[point_lio] cannot create PCD directory: %s", pcd_dir.c_str());
        return false;
    }
    pcl::PCDWriter pcd_writer;
    if (pcd_writer.writeBinary(file_path, *cloud) < 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("sunray_point_lio"), "[point_lio] failed to write PCD: %s", file_path.c_str());
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("sunray_point_lio"), "[point_lio] current scan saved to %s (%zu points)", file_path.c_str(),
             static_cast<size_t>(cloud->size()));
    return true;
}

int time_log_counter = 0; //, publish_count = 0;

bool init_map = false, flg_first_scan = true;

// Time Log Variables
double match_time = 0, solve_time = 0, propag_time = 0, update_time = 0;

bool  flg_reset = false, flg_exit = false;

//surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
std::deque<PointCloudXYZI::Ptr> depth_feats_world;
pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

V3D euler_cur;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

// Sunray：安装倾角旋转 R_body<-imu 的 latched 发布器。
// 外部速度观测器需要知道 IMU 系到机体系的固定安装旋转，才能把原始 IMU
// 加速度准确旋转到世界系；该话题只在初始化完成后发布一次（reset 后会重发）。
rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr pubBodyAlign;
std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

// 上一次真正发布里程计的时间戳（秒），用于高频模式限频与时间戳单调性保护。
static double last_odom_pub_time = -1.0;
// /path 上一次发布时间（秒），用于限频，避免长航时每帧序列化全部历史位姿。
static double last_path_pub_time = -1.0;

// Sunray：主循环"输入健康"状态机。sync_packages() 拿不到一组合法数据对时无法判断
// 是上游断了还是自身门控挂住——现场只能看到"没有输出"。这里在主循环侧记录
// 连续饥饿时长，并打印缓冲占用与两路最新时间戳，供分层排查（详见报告）。
// 仅在饥饿路径上取时间，正常路径只写一个 bool，热路径零额外开销。
static bool   g_sync_healthy = false;     // false 表示当前处于饥饿状态
static bool   g_ever_synced = false;      // 是否曾经成功处理过一组数据
static double g_starve_since_wall = 0.0;  // 进入饥饿状态的墙钟时刻(秒)
static double g_starve_warn_wall = 0.0;   // 上一次饥饿告警的墙钟时刻(秒)
// 首次同步前放宽阈值：驱动 + sunray_alignment 启动/标定本身需要数秒，属正常。
constexpr double kStarveWarnDelayBoot = 8.0;
constexpr double kStarveWarnDelayRun  = 3.0;
constexpr double kStarveWarnPeriod    = 5.0; // 告警节流周期(秒)

// Sunray：初始化时测得的安装倾角旋转 R_init = R_{body<-sensor}（把传感器系旋转到机体系，
// 消除相对重力的静态倾斜）。Set_init 算出的 rot_init 在"飞机水平静置"前提下等于它；
// 位姿按机体系发布时右乘它的转置。未经初始化前无效。
static M3D  body_align_R = Eye3d;
static bool body_align_valid = false;

// 发布 R_body<-imu，供 hybrid_odometry_node 等外部消费者恢复 IMU 姿态。
static void publishBodyAlign()
{
    if (!pubBodyAlign || !body_align_valid)
    {
        return;
    }

    Eigen::Quaterniond q(body_align_R);
    q.normalize();

    geometry_msgs::msg::Quaternion msg;
    msg.w = q.w();
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    pubBodyAlign->publish(msg);
}

void SigHandle(int sig)
{
    flg_exit = true;
    RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)
{
    V3D rot_ang;
    if (!use_imu_as_input)
    {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    }
    else
    {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }

    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    if (use_imu_as_input)
    {
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2)); // Pos
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2)); // Vel
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));    // Bias_g
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));    // Bias_a
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2)); // Bias_a
    }
    else
    {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2)); // Pos
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2)); // Vel
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));    // Bias_g
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));    // Bias_a
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2)); // Bias_a
    }
    fprintf(fp, "\r\n");
    fflush(fp);
}

void pointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu;
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
        }
        else
        {
            p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
        }
    }
    else
    {
        p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
    }
    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

// —— Sunray 增强 (Point-LIO issue #41)：在线动态点抑制 ——
// 动态物体（行人、车辆）只在少数连续帧出现；静态结构会被反复观测。因此对每个
// 候选入图点做体素级“观测帧数”统计，只有被观测 >= min_hits 帧的体素才允许入图。
// 动态点在 iVox 中根本不会留下痕迹——无需给 iVox 增加删除接口（DEFAULT 节点无 Erase）。
// 计数表按 TTL 周期清理，内存有界。min_hits<=1 时退化为上游行为。
struct PersistCell {
    uint16_t hits = 0;
    uint32_t last_frame = 0;
};
static std::unordered_map<uint64_t, PersistCell> g_persist_cells;
static uint32_t g_persist_frame = 0;
static constexpr uint32_t kPersistMaxGap = 3;  // 允许的观测中断帧数，超过则重新计数

static inline uint64_t persist_voxel_key(const PointType &p, float inv_voxel) {
    const int64_t qx = static_cast<int64_t>(std::floor(p.x * inv_voxel)) + (1 << 20);
    const int64_t qy = static_cast<int64_t>(std::floor(p.y * inv_voxel)) + (1 << 20);
    const int64_t qz = static_cast<int64_t>(std::floor(p.z * inv_voxel)) + (1 << 20);
    return (static_cast<uint64_t>(qx & 0x1FFFFF) << 42) |
           (static_cast<uint64_t>(qy & 0x1FFFFF) << 21) |
            static_cast<uint64_t>(qz & 0x1FFFFF);
}

// 同一帧内同一体素只计一次；返回 true 表示已足够“稳定”，允许入图。
static bool persist_allow(const PointType &p, float inv_voxel, int min_hits) {
    const uint64_t key = persist_voxel_key(p, inv_voxel);
    auto it = g_persist_cells.find(key);
    if (it == g_persist_cells.end()) {
        PersistCell cell;
        cell.hits = 1;
        cell.last_frame = g_persist_frame;
        g_persist_cells.emplace(key, cell);
        return min_hits <= 1;
    }
    PersistCell &cell = it->second;
    if (cell.last_frame != g_persist_frame) {
        // 只累计“近连续”观测：中断超过 kPersistMaxGap 帧则重新计数，
        // 避免动态物在同一体素反复出现时把命中数累积到阈值而误入图。
        const uint32_t gap = g_persist_frame - cell.last_frame;
        if (gap <= kPersistMaxGap) {
            if (cell.hits < 0xFFFF) ++cell.hits;
        } else {
            cell.hits = 1;
        }
        cell.last_frame = g_persist_frame;
    }
    return cell.hits >= static_cast<uint16_t>(min_hits);
}

static void persist_prune(int ttl_frames) {
    if (ttl_frames <= 0) return;
    const uint32_t cutoff = (g_persist_frame > static_cast<uint32_t>(ttl_frames))
                                ? (g_persist_frame - static_cast<uint32_t>(ttl_frames))
                                : 0;
    for (auto it = g_persist_cells.begin(); it != g_persist_cells.end();) {
        if (it->second.last_frame < cutoff) it = g_persist_cells.erase(it);
        else ++it;
    }
}

void MapIncremental() {
    PointVector points_to_add;
    int cur_pts = feats_down_world->size();
    points_to_add.reserve(cur_pts);

    // Sunray(#41): 动态点抑制开关与体素尺寸（<=0 时与地图降采样对齐）。
    const bool dyn_on = dynamic_removal_enable;
    double dyn_voxel = dynamic_removal_voxel_size;
    if (dyn_voxel <= 0.0) dyn_voxel = (filter_size_map_min > 1e-6 ? filter_size_map_min : 0.5);
    const float dyn_inv = static_cast<float>(1.0 / dyn_voxel);
    if (dyn_on) ++g_persist_frame;
    auto try_add = [&](const PointType &p) {
        if (!dyn_on || persist_allow(p, dyn_inv, dynamic_removal_min_hits)) {
            points_to_add.emplace_back(p);
        }
    };

    for (size_t i = 0; i < cur_pts; ++i) {
        /* decide if need add to map */
        PointType &point_world = feats_down_world->points[i];
        if (!Nearest_Points[i].empty()) {
            const PointVector &points_near = Nearest_Points[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;
            bool need_add = true;
            for (int readd_i = 0; readd_i < points_near.size(); readd_i++) {
                Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
                if (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {
                    need_add = false;
                    break;
                }
            }
            if (need_add) {
                try_add(point_world);
            }
        } else {
            try_add(point_world);
        }
    }
    if (dyn_on && (g_persist_frame % 50 == 0)) persist_prune(dynamic_removal_ttl_frames);

    ivox_->AddPoints(points_to_add);
}

void publish_init_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes)
{
    int size_init_map = init_feats_world->size();

    sensor_msgs::msg::PointCloud2 laserCloudmsg;

    pcl::toROSMsg(*init_feats_world, laserCloudmsg);

    laserCloudmsg.header.stamp = message_stamp(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudFullRes->publish(laserCloudmsg);
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
// Visualization never changes estimator points, voxel sizes or map updates.
static std::vector<sunray_preview::Pose> preview_poses;
static bool preview_active = false;
static size_t preview_point_limit = 12000;
static void capture_preview_pose(double stamp)
{
    if (!preview_active || !std::isfinite(stamp) || preview_poses.size() >= 12002) return;
    if (!preview_poses.empty() && stamp <= preview_poses.back().time) return;
    const M3D rotation = use_imu_as_input ? kf_input.x_.rot : kf_output.x_.rot;
    const V3D position = use_imu_as_input ? kf_input.x_.pos : kf_output.x_.pos;
    const M3D extrinsic_r = extrinsic_est_en
        ? (use_imu_as_input ? kf_input.x_.offset_R_L_I : kf_output.x_.offset_R_L_I) : Lidar_R_wrt_IMU;
    const V3D extrinsic_t = extrinsic_est_en
        ? (use_imu_as_input ? kf_input.x_.offset_T_L_I : kf_output.x_.offset_T_L_I) : Lidar_T_wrt_IMU;
    preview_poses.push_back({stamp, Eigen::Quaterniond(rotation * extrinsic_r).normalized(),
                             rotation * extrinsic_t + position});
}
static void publish_preview(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher)
{
    if (!preview_active || preview_poses.size() < 2 || !feats_undistort) return;
    const size_t max_points = preview_point_limit;
    constexpr size_t point_step = 3 * sizeof(float);
    const size_t count = feats_undistort->size();
    if (count == 0) return;
    const size_t stride = (count + max_points - 1) / max_points;
    const size_t phase = static_cast<size_t>(std::llround(lidar_end_time * 1000)) % stride;

    sensor_msgs::msg::PointCloud2 message;
    // Store XYZ directly; avoid constructing and copying a PCL cloud on the estimator thread.
    message.data.resize(((count + stride - 1) / stride) * point_step);
    message.point_step = point_step;
    message.height = 1;
    message.is_bigendian = false;
    message.is_dense = true;
    message.fields.resize(3);
    for (size_t axis = 0; axis < 3; ++axis) {
        auto& field = message.fields[axis];
        field.name.assign(1, "xyz"[axis]);
        field.offset = axis * sizeof(float);
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
    }
    size_t bytes = 0;
    for (size_t i = phase; i < count; i += stride) {
        const auto& p = feats_undistort->points[i];
        Eigen::Vector3d world;
        if (!sunray_preview::transform(preview_poses, Measures.lidar_beg_time + p.curvature / 1000.0,
                                       Eigen::Vector3d(p.x, p.y, p.z), world)) continue;
        const float xyz[3] = {static_cast<float>(world.x()), static_cast<float>(world.y()),
                              static_cast<float>(world.z())};
        std::memcpy(message.data.data() + bytes, xyz, point_step);
        bytes += point_step;
    }
    if (!bytes) return;
    message.width = bytes / point_step;
    message.row_step = bytes;
    message.data.resize(bytes);
    message.header.frame_id = "camera_init";
    message.header.stamp = message_stamp(lidar_end_time);
    publisher->publish(message);
}

void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes)
{
    if (scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(feats_down_body);
        int size = laserCloudFullRes->points.size();

        PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity; // feats_down_world->points[i].y; //
        }
        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);

        laserCloudmsg.header.stamp = message_stamp(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFullRes->publish(laserCloudmsg);
        // publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_down_world->points.size();
        PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }

        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        // Sunray 修复 (issue #112)：
        // interval > 0 时按帧数分段保存；interval <= 0（yaml 默认 -1）不在此处写文件，
        // 而是把所有帧累积到 pcl_wait_save，退出时统一写成一个 scans.pcd。
        // 上游 commit 97b0042 误删了 "pcd_save_interval > 0" 这个 guard，导致默认
        // -1 时 scan_wait_num >= -1 恒为真，变成每帧写一个 scans_N.pcd，
        // 与 yaml 中文档语义（-1: 所有帧保存到一个 pcd）相矛盾。
        if (pcd_save_interval > 0 && pcl_wait_save->size() > 0 && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            save_pcd_file(all_points_dir, pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        pointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = message_stamp(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    // publish_count -= PUBFRAME_PERIOD;
}

template<typename T>
void set_posestamp(T & out)
{
    const M3D rot_state = use_imu_as_input ? kf_input.x_.rot : kf_output.x_.rot;
    const V3D pos_state = use_imu_as_input ? kf_input.x_.pos : kf_output.x_.pos;

    // Sunray：按机体系发布位姿。右乘安装倾角的逆，把静态倾斜(roll/pitch)从输出中
    // 消除，使飞机水平静置时姿态输出≈0。世界系与地图仍保持重力对齐(Z 竖直)。
    // 等价于 ekf_odometry 里的 corrected_attitude = tilt_rotation * R * tilt_rotation^-1。
    // 注意：绕重力轴的偏航安装角无法从重力观测，不会被消除。
    //
    // 【当前契约下是 no-op】输入已由驱动 sunray_alignment_node 对齐，Set_init() 得
    // rot_init = I ⇒ body_align_R = I ⇒ 此处 rot_out == rot_state。保留它是"误接原始流
    // 时的兜底"：一旦 common/*_topic 接回未对齐的原始流，它才真正消除安装倾角。改动本段
    // 前请先读 docs/content/localization/point_lio.md 的"倾斜安装与姿态输出约定/接口不变量"。
    const M3D rot_out = (publish_pose_in_body_frame && body_align_valid)
                            ? M3D(rot_state * body_align_R.transpose())
                            : M3D(rot_state);

    out.position.x = pos_state(0);
    out.position.y = pos_state(1);
    out.position.z = pos_state(2);
    Eigen::Quaterniond q(rot_out);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
}

// force = true 时跳过限频检查（仍保证时间戳严格递增），用于帧末补齐输出。
bool publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pubOdomAftMapped, bool force = false)
{
    const bool high_rate = publish_odometry_without_downsample;
    const double stamp = high_rate ? time_current : lidar_end_time;

    // 时间戳必须严格递增：否则下游 TF/定位融合会丢弃或反复告警。
    if (last_odom_pub_time > 0.0 && stamp <= last_odom_pub_time)
    {
        return false;
    }

    // Point-LIO 逐点更新可达 4k~8kHz；按 publish_odom_max_freq 限频后
    // 默认输出 200Hz，避免灌爆定位融合与 TF。<=0 表示保留上游不限频行为。
    if (high_rate && !force && publish_odom_max_freq > 0.0)
    {
        if (last_odom_pub_time > 0.0 &&
            stamp - last_odom_pub_time < 1.0 / publish_odom_max_freq)
        {
            return false;
        }
    }

    last_odom_pub_time = stamp;
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = message_stamp(stamp);
    set_posestamp(odomAftMapped.pose.pose);

    // Sunray：补齐 nav_msgs::msg::Odometry.twist。
    // 下游 localization_fusion -> sunray_uav_control 的约定是：
    //   twist.linear  = local/world 系速度（控制器再用 yaw 转到机体系）
    //   twist.angular = 机体系角速度（PX4 body rate 语义）
    // 因此线速度直接使用滤波器世界系 vel，不做 body 转换；角速度按发布的
    // body 姿态做安装倾角修正。
    const V3D vel_state = use_imu_as_input ? kf_input.x_.vel : kf_output.x_.vel;
    const V3D omg_sensor = use_imu_as_input
                               ? V3D(angvel_avr - kf_input.x_.bg)
                               : V3D(kf_output.x_.omg);

    odomAftMapped.twist.twist.linear.x = vel_state(0);
    odomAftMapped.twist.twist.linear.y = vel_state(1);
    odomAftMapped.twist.twist.linear.z = vel_state(2);

    V3D omg_pub = omg_sensor;
    if (publish_pose_in_body_frame && body_align_valid)
    {
        // body_align_R 把传感器机体系向量旋转到发布的机体系（消除静态安装倾角）。
        // 当前契约下 body_align_R = I（输入已对齐），故为 no-op；语义见 set_posestamp()。
        omg_pub = body_align_R * omg_sensor;
    }
    odomAftMapped.twist.twist.angular.x = omg_pub(0);
    odomAftMapped.twist.twist.angular.y = omg_pub(1);
    odomAftMapped.twist.twist.angular.z = omg_pub(2);

    pubOdomAftMapped->publish(odomAftMapped);

    if (!publish_tf_en)
    {
        return true;
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odomAftMapped.header;
    transform.child_frame_id = odomAftMapped.child_frame_id;
    transform.transform.translation.x = odomAftMapped.pose.pose.position.x;
    transform.transform.translation.y = odomAftMapped.pose.pose.position.y;
    transform.transform.translation.z = odomAftMapped.pose.pose.position.z;
    transform.transform.rotation = odomAftMapped.pose.pose.orientation;
    tf_broadcaster->sendTransform(transform);
    return true;
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & pubPath)
{
    set_posestamp(msg_body_pose.pose);
    // msg_body_pose.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    msg_body_pose.header.stamp = message_stamp(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    path.poses.emplace_back(msg_body_pose);

    // Sunray(#76): /path 是可视化话题，上游每帧都发布全部历史位姿，长航时
    // O(N) 序列化会成为实时性瓶颈（维护者也指出过 path 累积过多的问题）。这里：
    //   * path_max_poses > 0：只保留最近 N 个位姿，限制内存与单次序列化规模；
    //   * path_pub_freq > 0：限频发布（默认 1 Hz），其余帧仅累积。
    if (path_max_poses > 0 &&
        (int)path.poses.size() > path_max_poses + 1000) // 分块裁剪，避免每帧 O(N) 搬移
    {
        path.poses.erase(path.poses.begin(),
                         path.poses.begin() + (path.poses.size() - (size_t)path_max_poses));
    }

    const double stamp = stamp_seconds(msg_body_pose.header.stamp);
    if (path_pub_freq > 0.0 && last_path_pub_time > 0.0 &&
        stamp - last_path_pub_time < 1.0 / path_pub_freq)
    {
        return;
    }
    last_path_pub_time = stamp;
    pubPath->publish(path);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("pointlio_mapping");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    readParameters(*node);
    if (publish_tf_en) tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(node);
    cout<<"lidar_type: "<<lidar_type<<endl;
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    path.header.stamp    = message_stamp(lidar_end_time);
    path.header.frame_id ="camera_init";

    /*** variables definition for counting ***/
    int frame_num = 0;
    double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_propag = 0;

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);

    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
        else
        {
            kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
    }

    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    Eigen::Matrix<double, 24, 24> P_init; // = MD(18, 18)::Identity() * 0.1;
    reset_cov(P_init);
    kf_input.change_P(P_init);
    Eigen::Matrix<double, 30, 30> P_init_output; // = MD(24, 24)::Identity() * 0.01;
    reset_cov_output(P_init_output);
    kf_output.change_P(P_init_output);
    Eigen::Matrix<double, 24, 24> Q_input = process_noise_cov_input();
    Eigen::Matrix<double, 30, 30> Q_output = process_noise_cov_output();
    /*** debug record ***/
    FILE *fp = nullptr;
    if (runtime_pos_log && ensure_dir_exists(root_dir + "/Log")) {
        fp = fopen((root_dir + "/Log/pos_log.txt").c_str(), "w");
        if (fp) open_file();
    }
    runtime_pos_log = fp != nullptr;

    /*** ROS subscribe initialization ***/
    rclcpp::SubscriptionBase::SharedPtr sub_pcl;
    if (p_pre->lidar_type == AVIA) {
        sub_pcl = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            lid_topic, rclcpp::SensorDataQoS().keep_last(5), livox_pcl_cbk);
    } else {
        sub_pcl = node->create_subscription<sensor_msgs::msg::PointCloud2>(
            lid_topic, rclcpp::SensorDataQoS().keep_last(5), standard_pcl_cbk);
    }
    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(400), imu_cbk);
    const bool preview_enabled = node->declare_parameter<bool>("preview_dense_enabled", true);
    // Optional board-specific ceiling for preview DDS traffic, never for estimator input.
    if (const char* env = std::getenv("SUNRAY_PREVIEW_MAX_POINTS")) {
        char* end = nullptr;
        const long value = std::strtol(env, &end, 10);
        if (end != env && *end == '\0' && value >= 2048 && value <= 12000)
            preview_point_limit = static_cast<size_t>(value);
        else
            RCLCPP_WARN(node->get_logger(), "Ignoring invalid SUNRAY_PREVIEW_MAX_POINTS");
    }
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubPreview;
    if (preview_enabled) {
        pubPreview = node->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_preview", rclcpp::SensorDataQoS().keep_last(1));
    }
    auto pubLaserCloudFullRes = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_1", 5);
    auto pubLaserCloudFullRes_body = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body_1", 5);
    auto pubLaserCloudMap = node->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 1);
    auto pubOdomAftMapped = node->create_publisher<nav_msgs::msg::Odometry>(odom_pub_topic, 20);
    pubBodyAlign = node->create_publisher<geometry_msgs::msg::Quaternion>(body_align_topic, rclcpp::QoS(1).transient_local());
    auto pubPath = node->create_publisher<nav_msgs::msg::Path>("/path", 1);
    rclcpp::WallRate loop_rate(500);
    bool status = rclcpp::ok();
    while (status)
    {
        if (flg_exit) break;
        // Run input callbacks and mapping on the same thread. The upstream
        // rewind flags and input deques must never race with filter resets.
        executor.spin_some(std::chrono::milliseconds(4));
        // 有界延迟保护：处理速度跟不上输入时 lidar_buffer 会无界增长，里程计
        // 延迟随之累积（issue #76 的“延迟半分钟”）。丢弃最旧的若干帧，使延迟
        // 上界约为 max_lidar_buffer 个帧周期；IMU 仍完整参与积分，连续性不受影响。
        if (max_lidar_buffer > 0 && !lidar_pushed &&
            (int)lidar_buffer.size() > max_lidar_buffer)
        {
            const int drop = (int)lidar_buffer.size() - max_lidar_buffer;
            for (int i = 0; i < drop && !lidar_buffer.empty(); ++i)
            {
                lidar_buffer.pop_front();
                if (!time_buffer.empty()) time_buffer.pop_front();
            }
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("sunray_point_lio"), steady_clock(), 1000, "[point_lio] processing behind, dropped %d stale lidar frame(s)", drop);
        }
        if(sync_packages(Measures))
        {
            g_sync_healthy = true;
            g_ever_synced = true;
            if (flg_reset)
            {
                RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "reset when rosbag play back");
                p_imu->Reset();
                feats_undistort.reset(new PointCloudXYZI());
                if (use_imu_as_input)
                {
                    // state_in = kf_input.get_x();
                    state_in = state_input();
                    kf_input.change_P(P_init);
                }
                else
                {
                    // state_out = kf_output.get_x();
                    state_out = state_output();
                    kf_output.change_P(P_init_output);
                }
                flg_first_scan = true;
                is_first_frame = true;
                flg_reset = false;
                init_map = false;

                // Sunray 修复（"起飞后停止输出"）：#121 的回退恢复只重置了输入流基准与
                // 滤波器状态，但里程计与 /path 的"上次发布时刻"仍停在旧时间轴上。上游时钟
                // 大幅回跳（设备/驱动重启、NTP 校时）后，新时间戳会长时间小于旧基线：
                // publish_odometry / publish_path 里的时间戳单调保护会把两路一直挡掉：
                // 里程计与 /path 静默（时长为回跳量，可能是分钟/小时级），而
                // /cloud_registered 照常发布 —— 表现为"节点活着但定位没了"。
                // 这里随"时间基准已重建"的事件一起把发布基线归零，让新时间轴立即生效；
                // 正常启动路径不受影响（初始即为 -1.0）。
                last_odom_pub_time = -1.0;
                last_path_pub_time = -1.0;

                {
                    ivox_.reset(new IVoxType(ivox_options_));
                }
            }

            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                flg_first_scan = false;
                if (first_imu_time < 1)
                {
                    first_imu_time = stamp_seconds(imu_next.header.stamp);
                    printf("first imu time: %f\n", first_imu_time);
                }
                time_current = 0.0;
                if(imu_en)
                {
                    // imu_next = *(imu_deque.front());
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc *= -1;

                    {
                        while (Measures.lidar_beg_time > stamp_seconds(imu_next.header.stamp)) // if it is needed for the new map?
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty())
                            {
                                break;
                            }
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            // imu_deque.pop();
                        }
                    }
                }
                else
                {
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity); // _init);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc *= -1;
                    p_imu->imu_need_init_ = false;
                    // p_imu->after_imu_init_ = true;
                }
                G_m_s2 = std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start;
            match_time = 0;
            solve_time = 0;
            propag_time = 0;
            update_time = 0;
            t0 = omp_get_wtime();

            /*** downsample the feature points in a scan ***/
            t1 = omp_get_wtime();
            p_imu->Process(Measures, feats_undistort);
            if(space_down_sample)
            {
                downSizeFilterSurf.setInputCloud(feats_undistort);
                downSizeFilterSurf.filter(*feats_down_body);
                sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
            }
            else
            {
                feats_down_body = Measures.lidar;
                sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
            }
            {
                time_seq = time_compressing<int>(feats_down_body);
                feats_down_size = feats_down_body->points.size();
            }

            if (!p_imu->after_imu_init_) // !p_imu->UseLIInit &&
            {
                if (!p_imu->imu_need_init_)
                {
                    V3D tmp_gravity;
                    if (imu_en)
                    {tmp_gravity = - p_imu->mean_acc / p_imu->mean_acc.norm() * G_m_s2;}
                    else
                    {tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    p_imu->after_imu_init_ = true;
                    }
                    // V3D tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    M3D rot_init;
                    p_imu->Set_init(tmp_gravity, rot_init);
                    kf_input.x_.rot = rot_init;
                    kf_output.x_.rot = rot_init;
                    // Sunray：记录安装倾角，供位姿按机体系发布时消除静态倾斜。
                    body_align_R = rot_init;
                    body_align_valid = true;
                    publishBodyAlign();
                    if (publish_pose_in_body_frame)
                    {
                        cout << "[point_lio] pose published in body frame; mount tilt "
                             << (SO3ToEuler(rot_init).transpose() * 180.0 / M_PI)
                             << " deg (roll pitch yaw, sensor->body)" << endl;
                    }
                    // kf_input.x_.rot; //.normalize();
                    // kf_output.x_.rot; //.normalize();
                    kf_output.x_.acc = - rot_init.transpose() * kf_output.x_.gravity;
                }
                else{
                continue;}
            }
            /*** initialize the map ***/
            if(!init_map)
            {
                feats_down_world->resize(feats_undistort->size());
                for(int i = 0; i < feats_undistort->size(); i++)
                {
                    {
                        pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i]));
                    }
                }
                for (size_t i = 0; i < feats_down_world->size(); i++)
                {
                    init_feats_world->points.emplace_back(feats_down_world->points[i]);
                }
                if(init_feats_world->size() < init_map_size)
                {init_map = false;}
                else
                {
                    ivox_->AddPoints(init_feats_world->points);
                    publish_init_map(pubLaserCloudMap); //(pubLaserCloudFullRes);

                    init_feats_world.reset(new PointCloudXYZI());
                    init_map = true;
                }
                continue;
            }

            preview_active = pubPreview && pubPreview->get_subscription_count() > 0;
            preview_poses.clear();
            if (preview_active) {
                preview_poses.reserve(12002);
                capture_preview_pose(time_predict_last_const);
            }
            /*** ICP and Kalman filter update ***/
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            Nearest_Points.resize(feats_down_size);

            t2 = omp_get_wtime();

            /*** iterated state estimation ***/
            crossmat_list.reserve(feats_down_size);
            pbody_list.reserve(feats_down_size);
            // pbody_ext_list.reserve(feats_down_size);

            for (size_t i = 0; i < feats_down_body->size(); i++)
            {
                V3D point_this(feats_down_body->points[i].x,
                            feats_down_body->points[i].y,
                            feats_down_body->points[i].z);
                pbody_list[i]=point_this;
                if (!extrinsic_est_en)
                // {
                //     if (!use_imu_as_input)
                //     {
                //         point_this = kf_output.x_.offset_R_L_I * point_this + kf_output.x_.offset_T_L_I;
                //     }
                //     else
                //     {
                //         point_this = kf_input.x_.offset_R_L_I * point_this + kf_input.x_.offset_T_L_I;
                //     }
                // }
                // else
                {
                    point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
                    M3D point_crossmat;
                    point_crossmat << SKEW_SYM_MATRX(point_this);
                    crossmat_list[i]=point_crossmat;
                }
            }
            if (!use_imu_as_input)
            {
                bool imu_upda_cov = false;
                effct_feat_num = 0;
                /**** point by point update ****/
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < time_seq.size(); k++)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];

                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;

                    if (is_first_frame)
                    {
                        if(imu_en)
                        {
                            while (time_current > stamp_seconds(imu_next.header.stamp))
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                        }
                        is_first_frame = false;
                        imu_upda_cov = true;
                        time_update_last = time_current;
                        time_predict_last_const = time_current;
                    }
                    if(imu_en && !imu_deque.empty())
                    {
                        bool last_imu = stamp_seconds(imu_next.header.stamp) == stamp_seconds(imu_deque.front()->header.stamp);
                        while (stamp_seconds(imu_next.header.stamp) < time_predict_last_const && !imu_deque.empty())
                        {
                            if (!last_imu)
                            {
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                                break;
                            }
                            else
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                        }
                        bool imu_comes = time_current > stamp_seconds(imu_next.header.stamp);
                        while (imu_comes)
                        {
                            imu_upda_cov = true;
                            angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                            acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;

                            /*** covariance update ***/
                            double dt = stamp_seconds(imu_next.header.stamp) - time_predict_last_const;
                            kf_output.predict(dt, Q_output, input_in, true, false);
                            time_predict_last_const = stamp_seconds(imu_next.header.stamp); // big problem

                            {
                                double dt_cov = stamp_seconds(imu_next.header.stamp) - time_update_last;

                                if (dt_cov > 0.0)
                                {
                                    time_update_last = stamp_seconds(imu_next.header.stamp);
                                    double propag_imu_start = omp_get_wtime();

                                    kf_output.predict(dt_cov, Q_output, input_in, false, true);

                                    propag_time += omp_get_wtime() - propag_imu_start;
                                    double solve_imu_start = omp_get_wtime();
                                    kf_output.update_iterated_dyn_share_IMU();
                                    solve_time += omp_get_wtime() - solve_imu_start;
                                }
                            }
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            imu_comes = time_current > stamp_seconds(imu_next.header.stamp);
                        }
                    }
                    if (flg_reset)
                    {
                        break;
                    }

                    double dt = time_current - time_predict_last_const;
                    double propag_state_start = omp_get_wtime();
                    if(!prop_at_freq_of_imu)
                    {
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_output.predict(dt_cov, Q_output, input_in, false, true);
                            time_update_last = time_current;
                        }
                    }
                    kf_output.predict(dt, Q_output, input_in, true, false);
                    propag_time += omp_get_wtime() - propag_state_start;
                    time_predict_last_const = time_current;
                    double t_update_start = omp_get_wtime();

                    if (feats_down_size < 1)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "No point, skip this scan!\n");
                        idx += time_seq[k];
                        continue;
                    }
                    if (!kf_output.update_iterated_dyn_share_modified())
                    {
                        idx = idx+time_seq[k];
                        continue;
                    }
                    solve_start = omp_get_wtime();

                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(pubOdomAftMapped);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_output.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                            <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    capture_preview_pose(time_current);
                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j);
                    }

                    solve_time += omp_get_wtime() - solve_start;

                    update_time += omp_get_wtime() - t_update_start;
                    idx += time_seq[k];
                    // cout << "pbp output effect feat num:" << effct_feat_num << endl;
                }
                }
                else
                {
                    if (!imu_deque.empty())
                    {
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());

                    while (stamp_seconds(imu_next.header.stamp) > time_current && ((stamp_seconds(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte )))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    while (stamp_seconds(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        // meas.imu.emplace_back(imu_deque.front()); should add to initialization
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }
                                break;
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;

                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;

                            imu_upda_cov = true;
                            time_update_last = time_current;
                            time_predict_last_const = time_current;

                                is_first_frame = false;
                        }
                        time_current = stamp_seconds(imu_next.header.stamp);

                        if (!is_first_frame)
                        {
                        double dt = time_current - time_predict_last_const;
                        {
                            double dt_cov = time_current - time_update_last;
                            if (dt_cov > 0.0)
                            {
                                kf_output.predict(dt_cov, Q_output, input_in, false, true);
                                time_update_last = time_current;
                            }
                            kf_output.predict(dt, Q_output, input_in, true, false);
                        }

                        time_predict_last_const = time_current;

                        angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;
                        // acc_avr_norm = acc_avr * G_m_s2 / acc_norm;
                        kf_output.update_iterated_dyn_share_IMU();
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                    }
                    else
                    {
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                    }
                    }
                    }
                }
            }
            else
            {
                bool imu_prop_cov = false;
                effct_feat_num = 0;
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < time_seq.size(); k++)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];
                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;
                    if (is_first_frame)
                    {
                        while (time_current > stamp_seconds(imu_next.header.stamp))
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                        }
                        imu_prop_cov = true;

                        is_first_frame = false;
                        t_last = time_current;
                        time_update_last = time_current;
                        {
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            input_in.acc<<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        }
                    }

                    while (time_current > stamp_seconds(imu_next.header.stamp)) // && !imu_deque.empty())
                    {
                        imu_deque.pop_front();

                        input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                        input_in.acc <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                        input_in.acc    = input_in.acc * G_m_s2 / acc_norm;
                        double dt = stamp_seconds(imu_last.header.stamp) - t_last;

                        double dt_cov = stamp_seconds(imu_last.header.stamp) - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_input.predict(dt_cov, Q_input, input_in, false, true);
                            time_update_last = stamp_seconds(imu_last.header.stamp); //time_current;
                        }
                        kf_input.predict(dt, Q_input, input_in, true, false);
                        t_last = stamp_seconds(imu_last.header.stamp);
                        imu_prop_cov = true;

                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        // imu_upda_cov = true;
                    }
                    if (flg_reset)
                    {
                        break;
                    }
                    double dt = time_current - t_last;
                    t_last = time_current;
                    double propag_start = omp_get_wtime();

                    if(!prop_at_freq_of_imu)
                    {
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_input.predict(dt_cov, Q_input, input_in, false, true);
                            time_update_last = time_current;
                        }
                    }
                    kf_input.predict(dt, Q_input, input_in, true, false);

                    propag_time += omp_get_wtime() - propag_start;

                    double t_update_start = omp_get_wtime();

                    if (feats_down_size < 1)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "No point, skip this scan!\n");

                        idx += time_seq[k];
                        continue;
                    }
                    if (!kf_input.update_iterated_dyn_share_modified())
                    {
                        idx = idx+time_seq[k];
                        continue;
                    }

                    solve_start = omp_get_wtime();

                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(pubOdomAftMapped);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_input.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                            <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    capture_preview_pose(time_current);
                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j);
                    }
                    solve_time += omp_get_wtime() - solve_start;

                    update_time += omp_get_wtime() - t_update_start;
                    idx = idx + time_seq[k];
                }
                }
                else
                {
                    if (!imu_deque.empty())
                    {
                    imu_last = imu_next;
                    imu_next = *(imu_deque.front());
                    while (stamp_seconds(imu_next.header.stamp) > time_current && ((stamp_seconds(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    while (stamp_seconds(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }

                                break;
                            }
                            imu_prop_cov = true;

                            t_last = time_current;
                            time_update_last = time_current;
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            input_in.acc   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;

                                is_first_frame = false;

                        }
                        time_current = stamp_seconds(imu_next.header.stamp);

                        if (!is_first_frame)
                        {
                        double dt = time_current - t_last;

                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            // kf_input.predict(dt_cov, Q_input, input_in, false, true);
                            time_update_last = stamp_seconds(imu_next.header.stamp); //time_current;
                        }
                        // kf_input.predict(dt, Q_input, input_in, true, false);

                        t_last = stamp_seconds(imu_next.header.stamp);

                        input_in.gyro<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        input_in.acc<<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;
                        input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        }
                        else
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                        }
                    }
                    }
                }
            }
            // M3D rot_cur_lidar;
            // {
            //     rot_cur_lidar = state.rot_end;
            // }
            // euler_cur = RotMtoEuler(rot_cur_lidar);
            // geoQuat = tf::createQuaternionMsgFromRollPitchYaw
            //                     (euler_cur(0), euler_cur(1), euler_cur(2));
            /******* Publish odometry downsample *******/
            if (!publish_odometry_without_downsample)
            {
                publish_odometry(pubOdomAftMapped);
            }
            else
            {
                // 高频模式：帧末补齐最终状态；若该时间戳刚发布过会被自动跳过。
                publish_odometry(pubOdomAftMapped, true);
            }

            /*** add the feature points to map ***/
            t3 = omp_get_wtime();

            if(feats_down_size > 4)
            {
                MapIncremental();
            }

            t5 = omp_get_wtime();
            /******* Publish points *******/
            publish_preview(pubPreview);
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFullRes);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFullRes_body);

            /*** Debug variables Logging ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                {aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + update_time/frame_num;}
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + solve_time/frame_num;
                aver_time_propag = aver_time_propag * (frame_num - 1)/frame_num + propag_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = aver_time_consu;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu, aver_time_icp, aver_time_propag);
                if (!publish_odometry_without_downsample)
                {
                    if (!use_imu_as_input)
                    {
                        euler_cur = SO3ToEuler(kf_output.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                        <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                    else
                    {
                        euler_cur = SO3ToEuler(kf_input.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                        <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                }
                dump_lio_state_to_log(fp);
            }
        }
        else
        {
            // Sunray：上游健康监控。sync_packages() 拿不到一组合法数据对时，
            // 明确区分"两路都断"、"某一路上游断"、"两路都在但 IMU 落后于雷达帧"，
            // 让现场不必靠猜。健康路径不取时间（只写 bool），此处才读墙钟。
            const double wall = rclcpp::Clock(RCL_STEADY_TIME).now().seconds();
            if (g_sync_healthy || g_starve_since_wall <= 0.0)
            {
                g_sync_healthy = false;
                g_starve_since_wall = wall;
            }
            const double starved = wall - g_starve_since_wall;
            const double warn_delay = g_ever_synced ? kStarveWarnDelayRun : kStarveWarnDelayBoot;
            if (starved > warn_delay &&
                (g_starve_warn_wall <= 0.0 || wall - g_starve_warn_wall > kStarveWarnPeriod))
            {
                g_starve_warn_wall = wall;
                const char* cause = "unknown";
                if (lidar_buffer.empty() && imu_deque.empty())      cause = "both input streams idle";
                else if (lidar_buffer.empty())                       cause = "no lidar frame";
                else if (imu_deque.empty())                          cause = "no imu sample";
                else if (last_timestamp_imu < lidar_end_time)
                    cause = (last_timestamp_lidar - last_timestamp_imu > 1.0)
                                ? "imu stream stalled"
                                : "imu behind lidar frame";
                RCLCPP_WARN(rclcpp::get_logger("sunray_point_lio"), "[point_lio] no data processed for %.1fs (%s): lidar_buf=%zu imu_deque=%zu "
                         "last_lidar=%.3f last_imu=%.3f lidar_end=%.3f | lidar_topic=%s imu_topic=%s",
                         starved, cause, lidar_buffer.size(), imu_deque.size(),
                         last_timestamp_lidar, last_timestamp_imu, lidar_end_time,
                         lid_topic.c_str(), imu_topic.c_str());
            }
        }
        status = rclcpp::ok();
        loop_rate.sleep();
    }
    //--------------------------save map-----------------------------------
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        save_pcd_file(all_points_dir, pcl_wait_save);
    }
    if (fp) fclose(fp);
    fout_out.close();
    fout_imu_pbp.close();
    return 0;
}
