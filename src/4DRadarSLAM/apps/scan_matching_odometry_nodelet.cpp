// SPDX-License-Identifier: BSD-2-Clause

#include <ctime>
#include <chrono>
#include <mutex>
#include <atomic>
#include <memory>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <cmath>
#include <unordered_map>
#include <malloc.h>  // mallopt / malloc_trim
#include <boost/format.hpp>
#include <boost/thread.hpp>
#include <boost/filesystem.hpp>
#include <boost/algorithm/string.hpp>

#include <ros/ros.h>
#include <ros/time.h>
#include <ros/duration.h>

#include <tf_conversions/tf_eigen.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <pcl_ros/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/octree/octree_search.h>
#include <pcl/features/normal_3d_omp.h>

#include <Eigen/Dense>

#include <radar_graph_slam/ros_utils.hpp>
#include <radar_graph_slam/registrations.hpp>
#include <radar_graph_slam/edge_covariance.hpp>
#include <radar_graph_slam/sync_drop_counter.hpp>
#include <radar_graph_slam/ScanMatchingStatus.h>
#include <radar_graph_slam/keyframe.hpp>
#include <radar_graph_slam/keyframe_updater.hpp>
#include <radar_graph_slam/graph_slam.hpp>
#include <radar_graph_slam/information_matrix_calculator.hpp>
#include <fast_gicp/gicp/fast_apdgicp.hpp>

#include "utility_radar.h"
#include "rio_utils/timing_log.h"

using namespace std;

namespace radar_graph_slam {

class ScanMatchingOdometryNodelet : public nodelet::Nodelet, public ParamServer {
public:
  typedef pcl::PointXYZI PointT;
  typedef message_filters::sync_policies::ApproximateTime<geometry_msgs::TwistWithCovarianceStamped, sensor_msgs::PointCloud2> ApproxSyncPolicy;
  // typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, geometry_msgs::TransformStamped> ApproxSyncPolicy2;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ScanMatchingOdometryNodelet() : imuPointerFront(0), imuPointerLast(-1) {}
  virtual ~ScanMatchingOdometryNodelet() {}

  virtual void onInit() {
    NODELET_DEBUG("initializing scan_matching_odometry_nodelet...");
    nh = getNodeHandle();
    mt_nh = getMTNodeHandle();
    private_nh = getPrivateNodeHandle();

    // Limit glibc per-thread arenas and enable mmap for large allocs so freed
    // memory is returned to the OS.  The APDGICP OpenMP inner loop does ~81k
    // heap allocs/sec; limiting arenas to 4 prevents unbounded per-thread RSS.
    mallopt(M_ARENA_MAX, 4);
    mallopt(M_MMAP_THRESHOLD, 128 * 1024);
    mallopt(M_TRIM_THRESHOLD, 256 * 1024);

    initialize_params(); // this

    if(private_nh.param<bool>("enable_imu_frontend", false)) {
      msf_pose_sub = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>("/msf_core/pose", 1, boost::bind(&ScanMatchingOdometryNodelet::msf_pose_callback, this, _1, false));
      msf_pose_after_update_sub = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>("/msf_core/pose_after_update", 1, boost::bind(&ScanMatchingOdometryNodelet::msf_pose_callback, this, _1, true));
    }
    //******** Subscribers **********
    // No input is dropped while registration runs behind the clouds:
    // unbounded subscriber queues, kInputSyncQueue in the synchronizer, and
    // any message dropped anyway is reported as an error (SyncDropCounter;
    // registered before the synchronizer so that it sees each message first).
    ego_vel_sub.reset(new message_filters::Subscriber<geometry_msgs::TwistWithCovarianceStamped>(mt_nh, "/eagle_data/twist", 0));
    points_sub.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(mt_nh, "/filtered_points", 0));
    ego_vel_sub->registerCallback(boost::bind(&ScanMatchingOdometryNodelet::ego_vel_arrived, this, _1));
    points_sub->registerCallback(boost::bind(&ScanMatchingOdometryNodelet::points_arrived, this, _1));
    sync.reset(new message_filters::Synchronizer<ApproxSyncPolicy>(ApproxSyncPolicy(kInputSyncQueue), *ego_vel_sub, *points_sub));
    sync->registerCallback(boost::bind(&ScanMatchingOdometryNodelet::pointcloud_callback, this, _1, _2));
    imu_sub = nh.subscribe("/imu", 1024, &ScanMatchingOdometryNodelet::imu_callback, this);
    command_sub = nh.subscribe("/command", 10, &ScanMatchingOdometryNodelet::command_callback, this);
    if (enable_xrio_thresholding_) {
      xrio_odom_sub_ = nh.subscribe(xrio_odom_topic_, 200,
                                    &ScanMatchingOdometryNodelet::xrio_odom_callback, this);
    }

    //******** Publishers **********
    read_until_pub = nh.advertise<std_msgs::Header>("/scan_matching_odometry/read_until", 32);
    // Odometry of Radar scan-matching_
    odom_pub = nh.advertise<nav_msgs::Odometry>(odomTopic, 32);
    // Transformation of Radar scan-matching_
    trans_pub = nh.advertise<geometry_msgs::TransformStamped>("/scan_matching_odometry/transform", 32);
    status_pub = private_nh.advertise<ScanMatchingStatus>("/scan_matching_odometry/status", 8);
    aligned_points_pub = nh.advertise<sensor_msgs::PointCloud2>("/aligned_points", 32);
    submap_pub = nh.advertise<sensor_msgs::PointCloud2>("/radar_graph_slam/submap", 2);
    // In self-trigger mode, the front-end is the single keyframe authority.
    // Publish triggers so the back-end (graph_slam) creates matching keyframes.
    keyframe_trigger_pub = nh.advertise<std_msgs::Header>("/keyframe_trigger", 32);

    // When the back-end creates a vertex from any source (including xrio),
    // it publishes the scan-match pose that was current at that moment.  We
    // reset our keyframe_updater's reference to that pose so the next trigger
    // is measured from the same vertex, preventing double-vertices.
    vertex_accepted_sub_ = nh.subscribe("/radar_graph_slam/vertex_accepted", 32,
                                        &ScanMatchingOdometryNodelet::vertexAcceptedCallback, this);
  }

private:
  /**
   * @brief initialize parameters
   */
  void initialize_params() {
    auto& pnh = private_nh;
    points_topic = pnh.param<std::string>("points_topic", "/radar_enhanced_pcl");
    use_ego_vel = pnh.param<bool>("use_ego_vel", false);
    publish_tf_ = pnh.param<bool>("publish_tf", true);

    // The minimum tranlational distance and rotation angle between keyframes_.
    // If this value is zero, frames are always compared with the previous frame
    keyframe_delta_trans = pnh.param<double>("keyframe_delta_trans", 0.25);
    keyframe_delta_angle = pnh.param<double>("keyframe_delta_angle", 0.15);
    keyframe_delta_time = pnh.param<double>("keyframe_delta_time", 1.0);

    // Registration validation by thresholding
    enable_transform_thresholding = pnh.param<bool>("enable_transform_thresholding", false);
    enable_imu_thresholding = pnh.param<bool>("enable_imu_thresholding", false);
    max_acceptable_trans = pnh.param<double>("max_acceptable_trans", 1.0);
    max_acceptable_angle = pnh.param<double>("max_acceptable_angle", 1.0);
    max_diff_trans = pnh.param<double>("max_diff_trans", 1.0);
    max_diff_angle = pnh.param<double>("max_diff_angle", 1.0);
    max_egovel_cum = pnh.param<double>("max_egovel_cum", 1.0);

    // x_rio odometry cross-check thresholding
    enable_xrio_thresholding_ = pnh.param<bool>("enable_xrio_thresholding", false);
    xrio_odom_topic_          = pnh.param<std::string>("xrio_odom_topic", "/rio/odom");
    max_xrio_diff_trans_      = pnh.param<double>("max_xrio_diff_trans", 1.0);
    max_xrio_diff_angle_      = pnh.param<double>("max_xrio_diff_angle", 0.5);
    if (enable_xrio_thresholding_) {
      std::cout << "enable_xrio_thresholding = true  (topic=" << xrio_odom_topic_
                << ", max_trans=" << max_xrio_diff_trans_
                << " m, max_angle=" << max_xrio_diff_angle_ << " rad)" << std::endl;
    }

    map_cloud_resolution = pnh.param<double>("map_cloud_resolution", 0.05);
    keyframe_updater.reset(new KeyframeUpdater(pnh));

    enable_scan_to_map = pnh.param<bool>("enable_scan_to_map", false);
    max_submap_frames = pnh.param<int>("max_submap_frames", 5);
    min_scan_to_map_keyframes = pnh.param<int>("min_scan_to_map_keyframes", max_submap_frames);

    use_traj_cov = pnh.param<bool>("use_traj_cov", true);
    std::cout << "use_traj_cov = " << (use_traj_cov ? "true" : "false") << std::endl;

    // Scale factor applied to ICP fitness score before using it as a step variance.
    // Smaller values → smaller per-step variance → larger SM information in the pose graph.
    // Default 1.0 preserves legacy behaviour; 0.1 is recommended to make SM edges
    // competitive with the x_rio EKF edges on typical radar scenes.
    sm_fitness_cov_scale_ = pnh.param<double>("sm_fitness_cov_scale", 1.0);
    std::cout << "sm_fitness_cov_scale = " << sm_fitness_cov_scale_ << std::endl;

    // Localizability Hessian of each registration. enable_localizability_info also
    // stores the window-averaged Hessian on each keyframe (loop-closure gate).
    enable_localizability_info_ = pnh.param<bool>("enable_localizability_info", false);
    localizability_noise_sigma_  = pnh.param<double>("localizability_noise_sigma", 0.1);
    localizability_reg_          = pnh.param<double>("localizability_reg", 1e-3);
    localizability_strength_     = pnh.param<double>("localizability_strength", 1.0);
    std::cout << "localizability: reg=" << localizability_reg_
              << " strength=" << localizability_strength_ << std::endl;
    localizability_k_neighbors_  = pnh.param<int>("localizability_k_neighbors", 20);
    std::cout << "enable_localizability_info = " << (enable_localizability_info_ ? "true" : "false") << std::endl;
    // Registration covariance: iso | diag | full | full_M (edge_covariance.hpp).
    // The default keeps the earlier behaviour: diag when the Hessian is enabled.
    {
      const std::string mode = pnh.param<std::string>("localizability_mode",
                                                      enable_localizability_info_ ? "diag" : "iso");
      if (!edge_cov::parse_localizability_mode(mode, &localizability_mode_)) {
        NODELET_ERROR_STREAM("unknown localizability_mode '" << mode << "', using diag");
        localizability_mode_ = edge_cov::LocalizabilityMode::Diag;
      }
      std::cout << "localizability_mode = " << mode << std::endl;
    }

    // Optional per-registration log (CSV, one row per scan-to-target registration).
    // Empty path = off. Columns: stamp, target (keyframe) stamp, source cloud size,
    // M (points with a valid normal in Lambda_scan), fitness, converged flag, flag for
    // registrations replaced by the x_rio cross-check, Lambda_scan (6x6 row-major, ROS
    // layout [trans; rot], unnormalised, in the target frame), the raw registration
    // R_j = T_{K j} (top 3x4 rows, row-major), and the eigenvalues of Lambda_scan / M
    // (ascending; 0 when M < 6).
    const std::string reg_log_path = pnh.param<std::string>("sm_registration_log", "");
    if (!reg_log_path.empty()) {
      reg_log_.open(reg_log_path, std::ios::out | std::ios::trunc);
      if (!reg_log_) {
        NODELET_ERROR_STREAM("cannot open sm_registration_log " << reg_log_path);
      } else {
        reg_log_ << "stamp,target_stamp,n_src,M,fitness,converged,xrio_replaced";
        for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) reg_log_ << ",H" << r << c;
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) reg_log_ << ",R" << r << c;
        for (int k = 0; k < 6; ++k) reg_log_ << ",lam" << k;
        reg_log_ << "\n" << std::setprecision(17);
        std::cout << "sm_registration_log = " << reg_log_path << std::endl;
      }
    }

    // Cache for self-trigger keyframe publishing
    publish_self_triggers_ = !pnh.param<bool>("use_external_trigger", true);

    enable_imu_fusion = private_nh.param<bool>("enable_imu_fusion", false);
    imu_debug_out = private_nh.param<bool>("imu_debug_out", false);
    cout << "enable_imu_fusion = " << enable_imu_fusion << endl;
    imu_fusion_ratio = private_nh.param<double>("imu_fusion_ratio", 0.1);

    // graph_slam.reset(new GraphSLAM(pnh.param<std::string>("g2o_solver_type", "lm_var")));

    // select a downsample method (VOXELGRID, APPROX_VOXELGRID, NONE)
    std::string downsample_method = pnh.param<std::string>("downsample_method", "VOXELGRID");
    double downsample_resolution = pnh.param<double>("downsample_resolution", 0.1);
    if(downsample_method == "VOXELGRID") {
      std::cout << "downsample: VOXELGRID " << downsample_resolution << std::endl;
      auto voxelgrid = new pcl::VoxelGrid<PointT>();
      voxelgrid->setLeafSize(downsample_resolution, downsample_resolution, downsample_resolution);
      downsample_filter.reset(voxelgrid);
    } else if(downsample_method == "APPROX_VOXELGRID") {
      std::cout << "downsample: APPROX_VOXELGRID " << downsample_resolution << std::endl;
      pcl::ApproximateVoxelGrid<PointT>::Ptr approx_voxelgrid(new pcl::ApproximateVoxelGrid<PointT>());
      approx_voxelgrid->setLeafSize(downsample_resolution, downsample_resolution, downsample_resolution);
      downsample_filter = approx_voxelgrid;
    } else {
      if(downsample_method != "NONE") {
        std::cerr << "warning: unknown downsampling type (" << downsample_method << ")" << std::endl;
        std::cerr << "       : use passthrough filter" << std::endl;
      }
      std::cout << "downsample: NONE" << std::endl;
      pcl::PassThrough<PointT>::Ptr passthrough(new pcl::PassThrough<PointT>());
      downsample_filter = passthrough;
    }
    registration_s2s = select_registration_method(pnh);
    registration_s2m = select_registration_method(pnh);

    if (clamp_traj_cov_) {
      if (auto* s2s = dynamic_cast<fast_gicp::FastAPDGICP<PointT, PointT>*>(registration_s2s.get()))
        s2s->setClampTrajCov(true, traj_cov_clamp_factor_);
      if (auto* s2m = dynamic_cast<fast_gicp::FastAPDGICP<PointT, PointT>*>(registration_s2m.get()))
        s2m->setClampTrajCov(true, traj_cov_clamp_factor_);
    }
  }

  void imu_callback(const sensor_msgs::ImuConstPtr& imu_msg) {
    
    Eigen::Quaterniond imu_quat_from(imu_msg->orientation.w, imu_msg->orientation.x, imu_msg->orientation.y, imu_msg->orientation.z);
    Eigen::Quaterniond imu_quat_deskew = imu_quat_from * extQRPY;
    imu_quat_deskew.normalize();

    double roll, pitch, yaw;
    // tf::quaternionMsgToTF(imu_odom_msg->orientation, orientation);
    tf::Quaternion orientation = tf::Quaternion(imu_quat_deskew.x(),imu_quat_deskew.y(),imu_quat_deskew.z(),imu_quat_deskew.w());
    tf::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
    imuPointerLast = (imuPointerLast + 1) % imuQueLength;
    imuTime[imuPointerLast] = imu_msg->header.stamp.toSec();
    imuRoll[imuPointerLast] = roll;
    imuPitch[imuPointerLast] = pitch;
    // cout << "get imu rp: " << roll << " " << pitch << endl;

    sensor_msgs::ImuPtr imu(new sensor_msgs::Imu);
    imu->header = imu_msg->header;
    imu->angular_velocity = imu_msg->angular_velocity; imu->linear_acceleration = imu_msg->linear_acceleration;
    imu->angular_velocity_covariance = imu_msg->angular_velocity_covariance;
    imu->linear_acceleration_covariance, imu_msg->linear_acceleration_covariance;
    imu->orientation_covariance = imu_msg->orientation_covariance;
    imu->orientation.w=imu_quat_deskew.w(); imu->orientation.x = imu_quat_deskew.x(); imu->orientation.y = imu_quat_deskew.y(); imu->orientation.z = imu_quat_deskew.z();
    {
      std::lock_guard<std::mutex> lock(imu_queue_mutex);
      imu_queue.push_back(imu);
    }

    static int cnt = 0;
    if(cnt == 0) {
      geometry_msgs::Quaternion imuQuat = tf::createQuaternionMsgFromRollPitchYaw(roll, pitch, 0);
      global_orient_matrix = Eigen::Quaterniond(imuQuat.w, imuQuat.x, imuQuat.y, imuQuat.z).toRotationMatrix();
      ROS_INFO_STREAM("Initial IMU euler angles (RPY): "
            << RAD2DEG(roll) << ", " << RAD2DEG(pitch) << ", " << RAD2DEG(yaw));
      cnt = 1;
    }
    
  }

  bool flush_imu_queue() {
    std::lock_guard<std::mutex> lock(imu_queue_mutex);
    if(keyframes.empty() || imu_queue.empty()) {
      return false;
    }
    bool updated = false;
    auto imu_cursor = imu_queue.begin();

    for(size_t i=0; i < keyframes.size(); i++) {
      auto keyframe = keyframes.at(i);
      if(keyframe->stamp < (*imu_cursor)->header.stamp) {
        continue;
      }
      if(keyframe->stamp > imu_queue.back()->header.stamp) {
        break;
      }
      // find the imu data which is closest to the keyframe_
      auto closest_imu = imu_cursor;
      for(auto imu = imu_cursor; imu != imu_queue.end(); imu++) {
        auto dt = ((*closest_imu)->header.stamp - keyframe->stamp).toSec();
        auto dt2 = ((*imu)->header.stamp - keyframe->stamp).toSec();
        if(std::abs(dt) < std::abs(dt2)) {
          break;
        }
        closest_imu = imu;
      }
      // if the time residual between the imu and keyframe_ is too large, skip it
      imu_cursor = closest_imu;
      if(0.2 < std::abs(((*closest_imu)->header.stamp - keyframe->stamp).toSec())) {
        continue;
      }
      sensor_msgs::Imu imu_;
      imu_.header = (*closest_imu)->header; imu_.orientation = (*closest_imu)->orientation;
      imu_.angular_velocity = (*closest_imu)->angular_velocity; imu_.linear_acceleration = (*closest_imu)->linear_acceleration;
      imu_.angular_velocity_covariance = (*closest_imu)->angular_velocity_covariance;
      imu_.linear_acceleration_covariance = (*closest_imu)->linear_acceleration_covariance;
      imu_.orientation_covariance = (*closest_imu)->orientation_covariance;
      keyframe->imu = imu_;
      updated = true;
    }
    auto remove_loc = std::upper_bound(imu_queue.begin(), imu_queue.end(), keyframes.back()->stamp, [=](const ros::Time& stamp, const sensor_msgs::ImuConstPtr& imupoint) { return stamp < imupoint->header.stamp; });
    imu_queue.erase(imu_queue.begin(), remove_loc);
    return updated;
  }

  std::pair<bool, sensor_msgs::Imu> get_closest_imu(ros::Time frame_stamp) {
    sensor_msgs::Imu imu_;
    std::pair<bool, sensor_msgs::Imu> false_result {false, imu_};
    if(keyframes.empty() || imu_queue.empty())
      return false_result;
    bool updated = false;
    auto imu_cursor = imu_queue.begin();
    
    // find the imu data which is closest to the keyframe_
    auto closest_imu = imu_cursor;
    for(auto imu = imu_cursor; imu != imu_queue.end(); imu++) {
      auto dt = ((*closest_imu)->header.stamp - frame_stamp).toSec();
      auto dt2 = ((*imu)->header.stamp - frame_stamp).toSec();
      if(std::abs(dt) < std::abs(dt2)) {
        break;
      }
      closest_imu = imu;
    }
    // if the time residual between the imu and keyframe_ is too large, skip it
    imu_cursor = closest_imu;
    if(0.2 < std::abs(((*closest_imu)->header.stamp - frame_stamp).toSec()))
      return false_result;

    imu_.header = (*closest_imu)->header; imu_.orientation = (*closest_imu)->orientation;
    imu_.angular_velocity = (*closest_imu)->angular_velocity; imu_.linear_acceleration = (*closest_imu)->linear_acceleration;
    imu_.angular_velocity_covariance = (*closest_imu)->angular_velocity_covariance; 
    imu_.linear_acceleration_covariance = (*closest_imu)->linear_acceleration_covariance;
    imu_.orientation_covariance = (*closest_imu)->orientation_covariance;

    updated = true;
    // cout << (*closest_imu)->orientation <<endl;
    std::pair<bool, sensor_msgs::Imu> result {updated, imu_};
    return result;
  }

  // -----------------------------------------------------------------------
  // x_rio odometry cross-check helpers
  // -----------------------------------------------------------------------

  void xrio_odom_callback(const nav_msgs::Odometry::ConstPtr& odom_msg) {
    std::lock_guard<std::mutex> lock(xrio_odom_queue_mutex_);
    xrio_odom_queue_.push_back(odom_msg);
    // At least 200 messages (~10–20 s at 10–20 Hz), and every message from one
    // second before the last registered cloud on: when registration runs behind
    // the clouds, the next cloud still finds its x_rio pose.
    edge_cov::evict_older_than(xrio_odom_queue_, 200, xrio_keep_from_,
                               [](const nav_msgs::Odometry::ConstPtr& m) { return m->header.stamp.toSec(); });
  }

  // Returns the queue entry whose timestamp is closest to frame_stamp,
  // provided it is within 0.3 s.  Returns {false, {}} if no match.
  std::pair<bool, nav_msgs::Odometry> get_closest_xrio_odom(const ros::Time& frame_stamp) {
    std::lock_guard<std::mutex> lock(xrio_odom_queue_mutex_);
    if (xrio_odom_queue_.empty()) return {false, {}};

    auto closest = xrio_odom_queue_.begin();
    for (auto it = xrio_odom_queue_.begin(); it != xrio_odom_queue_.end(); ++it) {
      double dt_best = std::abs(((*closest)->header.stamp - frame_stamp).toSec());
      double dt_cur  = std::abs(((*it)->header.stamp    - frame_stamp).toSec());
      if (dt_cur < dt_best) closest = it;
    }
    // Clouds are registered in stamp order: later lookups are newer than this one.
    xrio_keep_from_ = frame_stamp.toSec() - 1.0;
    if (std::abs(((*closest)->header.stamp - frame_stamp).toSec()) > 0.3)
      return {false, {}};
    return {true, **closest};
  }

  // Converts a nav_msgs::Odometry pose to a 4×4 homogeneous transform.
  static Eigen::Matrix4d odom_msg_to_matrix4d(const nav_msgs::Odometry& odom) {
    const auto& p = odom.pose.pose.position;
    const auto& q = odom.pose.pose.orientation;
    Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
    quat.normalize();
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = quat.toRotationMatrix();
    T.block<3, 1>(0, 3) = Eigen::Vector3d(p.x, p.y, p.z);
    return T;
  }

  void transformUpdate(Eigen::Matrix4d& odom_to_update) // IMU
  {
		if (imuPointerLast >= 0) 
    {
      // cout << "    ";
      float imuRollLast = 0, imuPitchLast = 0;
      while (imuPointerFront != imuPointerLast) {
        if (timeLaserOdometry + scanPeriod < imuTime[imuPointerFront]) {
          break;
        }
        imuPointerFront = (imuPointerFront + 1) % imuQueLength;
      }
      cout << "    ";
      if (timeLaserOdometry + scanPeriod > imuTime[imuPointerFront]) {
        imuRollLast = imuRoll[imuPointerFront];
        imuPitchLast = imuPitch[imuPointerFront];
        cout << "    ";
      }
      else {
        cout << "    ";
        int imuPointerBack = (imuPointerFront + imuQueLength - 1) % imuQueLength;
        float ratioFront = (timeLaserOdometry + scanPeriod - imuTime[imuPointerBack])
                          / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
        float ratioBack = (imuTime[imuPointerFront] - timeLaserOdometry - scanPeriod) 
                        / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);

        imuRollLast = imuRoll[imuPointerFront] * ratioFront + imuRoll[imuPointerBack] * ratioBack;
        imuPitchLast = imuPitch[imuPointerFront] * ratioFront + imuPitch[imuPointerBack] * ratioBack;
      }
      
      Eigen::Matrix3d matr = odom_to_update.block<3, 3>(0, 0);
      // Eigen::Vector3d xyz = odom_to_update.block<3, 1>(0, 3);
      Eigen::Vector3d ypr_odom = R2ypr(matr.block<3,3>(0,0));
      geometry_msgs::Quaternion imuQuat = tf::createQuaternionMsgFromRollPitchYaw(imuRollLast, imuPitchLast, ypr_odom(0));
      Eigen::Matrix3d imu_rot = Eigen::Matrix3d(Eigen::Quaterniond(imuQuat.w, imuQuat.x, imuQuat.y, imuQuat.z));
      Eigen::Vector3d ypr_imu = R2ypr(imu_rot);
      // IMU orientation transformed from world coordinate to map coordinate
      Eigen::Matrix3d imu_rot_transed = global_orient_matrix.inverse() * imu_rot;
      Eigen::Vector3d ypr_imu_trans = R2ypr(imu_rot_transed);
      double& yaw_ = ypr_odom(0);
      double pitch_fused = (1 - imu_fusion_ratio) * ypr_odom(1) + imu_fusion_ratio * ypr_imu_trans(1);
      double roll_fused = (1 - imu_fusion_ratio) * ypr_odom(2) + imu_fusion_ratio * ypr_imu_trans(2);
      geometry_msgs::Quaternion rosQuat = tf::createQuaternionMsgFromRollPitchYaw(roll_fused, pitch_fused, yaw_);
      Eigen::Quaterniond quat_updated = Eigen::Quaterniond(rosQuat.w, rosQuat.x, rosQuat.y, rosQuat.z);
      odom_to_update.block<3, 3>(0, 0) = quat_updated.toRotationMatrix();

      if (imu_debug_out)
        cout << "IMU rp: " << RAD2DEG(ypr_imu(2)) << " " << RAD2DEG(ypr_imu(1))
            << ". IMU transed rp: " << RAD2DEG(ypr_imu_trans(2)) << " " << RAD2DEG(ypr_imu_trans(1))
            // << ". Odom rp: " << RAD2DEG(ypr_odom(2)) << " " << RAD2DEG(ypr_odom(1))
            // << ". Updated rp: " << RAD2DEG(roll_fused) << " " << RAD2DEG(pitch_fused)
            // << ". Roll Pitch increment: " << RAD2DEG(roll_fused - ypr_odom(2)) << " " << RAD2DEG(pitch_fused - ypr_odom(1)) 
            << endl;
		}
  }

  /**
   * @brief Extract per-point trajectory covariances from PointCloud2 message
   * @param cloud_msg  raw PointCloud2 with optional cov_xx..cov_zz fields
   * @return vector of 3x3 covariance matrices, empty if fields not present
   */
  std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>>
  extractTrajCovariances(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
    std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>> covs;

    // Find covariance field offsets
    int off_cxx = -1, off_cxy = -1, off_cxz = -1;
    int off_cyy = -1, off_cyz = -1, off_czz = -1;
    for (const auto& field : cloud_msg->fields) {
      if (field.name == "cov_xx") off_cxx = field.offset;
      else if (field.name == "cov_xy") off_cxy = field.offset;
      else if (field.name == "cov_xz") off_cxz = field.offset;
      else if (field.name == "cov_yy") off_cyy = field.offset;
      else if (field.name == "cov_yz") off_cyz = field.offset;
      else if (field.name == "cov_zz") off_czz = field.offset;
    }

    // If any covariance field is missing, return empty vector
    if (off_cxx < 0 || off_cxy < 0 || off_cxz < 0 ||
        off_cyy < 0 || off_cyz < 0 || off_czz < 0) {
      return covs;
    }

    size_t num_points = cloud_msg->width * cloud_msg->height;
    covs.resize(num_points);
    bool has_valid_cov = false;

    for (size_t i = 0; i < num_points; ++i) {
      const uint8_t* ptr = &cloud_msg->data[i * cloud_msg->point_step];
      float cxx, cxy, cxz, cyy, cyz, czz;
      memcpy(&cxx, ptr + off_cxx, sizeof(float));
      memcpy(&cxy, ptr + off_cxy, sizeof(float));
      memcpy(&cxz, ptr + off_cxz, sizeof(float));
      memcpy(&cyy, ptr + off_cyy, sizeof(float));
      memcpy(&cyz, ptr + off_cyz, sizeof(float));
      memcpy(&czz, ptr + off_czz, sizeof(float));

      Eigen::Matrix3d cov;
      cov << cxx, cxy, cxz,
             cxy, cyy, cyz,
             cxz, cyz, czz;
      covs[i] = cov;

      if (std::isfinite(cxx) && std::isfinite(cyy) && std::isfinite(czz)) {
        has_valid_cov = true;
      }
    }

    // If covariance fields exist but contain no valid data (e.g., all NaN),
    // return empty so APDGICP falls back to its standard radar covariance model.
    if (!has_valid_cov) {
      covs.clear();
    }

    return covs;
  }

   /**
   * @brief callback for point clouds
   * @param cloud_msg  point cloud msg
   */
  void ego_vel_arrived(const geometry_msgs::TwistWithCovarianceStampedConstPtr& msg) { ego_vel_drops_.arrived(msg->header.stamp); }
  void points_arrived(const sensor_msgs::PointCloud2ConstPtr& msg) { points_drops_.arrived(msg->header.stamp); }

  void pointcloud_callback(const geometry_msgs::TwistWithCovarianceStampedConstPtr& twistMsg, const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
    if(!ros::ok()) {
      return;
    }
    rio::TimingLog::Scope timed(timing_, "cloud", cloud_msg->header.stamp.toSec(),
                                static_cast<long>(cloud_msg->width * cloud_msg->height));
    {
      const size_t n_vel = ego_vel_drops_.used(twistMsg->header.stamp);
      const size_t n_pts = points_drops_.used(cloud_msg->header.stamp);
      if (n_vel || n_pts)
        ROS_ERROR("[scan matching] inputs dropped before the cloud at %.6f: %zu clouds, %zu ego velocities "
                  "(%zu / %zu in total)", cloud_msg->header.stamp.toSec(), n_pts, n_vel,
                  points_drops_.total(), ego_vel_drops_.total());
    }
    timeLaserOdometry = cloud_msg->header.stamp.toSec();
    double this_cloud_time = cloud_msg->header.stamp.toSec();
    static double last_cloud_time = this_cloud_time;

    double dt = this_cloud_time - last_cloud_time;
    double egovel_cum_x = twistMsg->twist.twist.linear.x * dt;
    double egovel_cum_y = twistMsg->twist.twist.linear.y * dt;
    double egovel_cum_z = twistMsg->twist.twist.linear.z * dt;
    // If too large, set 0
    if (pow(egovel_cum_x,2)+pow(egovel_cum_y,2)+pow(egovel_cum_z,2) > pow(max_egovel_cum, 2));
    else egovel_cum.block<3, 1>(0, 3) = Eigen::Vector3d(egovel_cum_x, egovel_cum_y, egovel_cum_z);
    
    last_cloud_time = this_cloud_time;

    // Extract per-point trajectory covariances from raw PointCloud2 (before conversion drops fields)
    current_traj_covs_ = use_traj_cov ? extractTrajCovariances(cloud_msg)
                                       : std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>>();
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*cloud_msg, *cloud);

    // Matching
    current_ego_vel_ = twistMsg->twist;
    Eigen::Matrix4d pose = matching(cloud_msg->header.stamp, cloud);
    geometry_msgs::TwistWithCovariance twist = twistMsg->twist;
    // publish map to odom frame
    publish_odometry(cloud_msg->header.stamp, mapFrame, odometryFrame, pose, twist);

    // In offline estimation, point clouds will be supplied until the published time
    std_msgs::HeaderPtr read_until(new std_msgs::Header());
    read_until->frame_id = points_topic;
    read_until->stamp = cloud_msg->header.stamp + ros::Duration(1, 0);
    read_until_pub.publish(read_until);

    read_until->frame_id = "/filtered_points";
    read_until_pub.publish(read_until);
  }


  void msf_pose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& pose_msg, bool after_update) {
    if(after_update) {
      msf_pose_after_update = pose_msg;
    } else {
      msf_pose = pose_msg;
    }
  }

  /**
   * @brief downsample a point cloud
   * @param cloud  input cloud
   * @return downsampled point cloud
   */
  pcl::PointCloud<PointT>::ConstPtr downsample(const pcl::PointCloud<PointT>::ConstPtr& cloud) const {
    if(!downsample_filter) {
      return cloud;
    }

    pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
    downsample_filter->setInputCloud(cloud);
    downsample_filter->filter(*filtered);

    return filtered;
  }

  /**
   * @brief estimate the relative pose between an input cloud and a keyframe_ cloud
   * @param stamp  the timestamp of the input cloud
   * @param cloud  the input cloud
   * @return the relative pose between the input cloud and the keyframe_ cloud
   */
  Eigen::Matrix4d matching(const ros::Time& stamp, const pcl::PointCloud<PointT>::ConstPtr& cloud) {
    const auto set_apdgicp_covariances = [&](const pcl::Registration<PointT, PointT>::Ptr& reg, bool set_source) {
      if(!use_traj_cov || current_traj_covs_.empty()) {
        // Keep APDGICP default behavior when trajectory covariances are disabled
        // or unavailable (matches historical no-cov pipeline behavior).
        return;
      }
      auto* apdgicp = dynamic_cast<fast_gicp::FastAPDGICP<PointT, PointT>*>(reg.get());
      if(!apdgicp) {
        return;
      }
      if(set_source) {
        apdgicp->setSourceTrajCovariances(current_traj_covs_);
      } else {
        apdgicp->setTargetTrajCovariances(current_traj_covs_);
      }
    };

    if(!keyframe_cloud_s2s) {
      prev_time = ros::Time();
      prev_trans_s2s.setIdentity();
      keyframe_pose_s2s.setIdentity();
      keyframe_stamp = stamp;
      keyframe_cloud_s2s = cloud;//downsample(cloud);
      registration_s2s->setInputTarget(keyframe_cloud_s2s); // Scan-to-scan
      // Apply (or clear) trajectory covariances on APDGICP target
      set_apdgicp_covariances(registration_s2s, false);
      if (enable_scan_to_map){
        prev_trans_s2m.setIdentity();
        keyframe_pose_s2m.setIdentity();
        keyframe_cloud_s2m = cloud;
        registration_s2m->setInputTarget(keyframe_cloud_s2m);
        // Apply (or clear) trajectory covariances on APDGICP target
        set_apdgicp_covariances(registration_s2m, false);
      }
      return Eigen::Matrix4d::Identity();
    }
    // auto filtered = downsample(cloud);
    auto filtered = cloud;
    // Set Source Cloud
    registration_s2s->setInputSource(filtered);
    // Apply (or clear) trajectory covariances on APDGICP source
    set_apdgicp_covariances(registration_s2s, true);
    if (enable_scan_to_map) {
      registration_s2m->setInputSource(filtered);
      // Apply (or clear) trajectory covariances on APDGICP source
      set_apdgicp_covariances(registration_s2m, true);
    }

    std::string msf_source;
    Eigen::Isometry3d msf_delta = Eigen::Isometry3d::Identity();
    
    pcl::PointCloud<PointT>::Ptr aligned(new pcl::PointCloud<PointT>());
    Eigen::Matrix4d odom_s2s_now;
    Eigen::Matrix4d odom_s2m_now;

    // **********  Matching  **********
    Eigen::Matrix4d guess;
    if (use_ego_vel)
      guess = prev_trans_s2s * egovel_cum * msf_delta.matrix();
    else
      guess = prev_trans_s2s * msf_delta.matrix();

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    registration_s2s->align(*aligned, guess.cast<float>());
    last_fitness_score_ = registration_s2s->getFitnessScore();
    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
    timing_.record("align", t1, stamp.toSec(), static_cast<long>(cloud->size()));

    // --- Per-scan localizability Hessian (Idea 2a) ---
    // Compute Λ_scan = Σ L_iᵀ L_i from this scan's aligned cloud.
    // Must precede the fitness accumulation so the per-scan localizability
    // can weight this scan's registration covariance Sigma_step before it
    // enters the registration-chain covariance.
    Eigen::Matrix<double,6,6> Lambda_scan = Eigen::Matrix<double,6,6>::Zero();
    int lambda_pts_this_scan = 0;
    const bool need_lambda = enable_localizability_info_ || reg_log_.is_open() ||
                             localizability_mode_ != edge_cov::LocalizabilityMode::Iso;
    if (need_lambda && aligned && !aligned->empty()) {
      // Downsample aligned to a coarse voxel grid for fast normal estimation.
      pcl::VoxelGrid<PointT> grid;
      grid.setLeafSize(1.0f, 1.0f, 1.0f);
      grid.setInputCloud(aligned);
      pcl::PointCloud<PointT>::Ptr ds(new pcl::PointCloud<PointT>());
      grid.filter(*ds);
      if (ds->size() >= 6) {
        pcl::NormalEstimationOMP<PointT, pcl::Normal> ne;
        ne.setKSearch(localizability_k_neighbors_);
        ne.setInputCloud(ds);
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
        ne.compute(*normals);
        for (size_t i = 0; i < ds->size(); ++i) {
          const auto& n = normals->at(i);
          if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) || !std::isfinite(n.normal_z))
            continue;
          if (n.normal_x*n.normal_x + n.normal_y*n.normal_y + n.normal_z*n.normal_z < 1e-6)
            continue;
          const Eigen::Vector3d n_vec(n.normal_x, n.normal_y, n.normal_z);
          const Eigen::Vector3d p(ds->at(i).x, ds->at(i).y, ds->at(i).z);
          edge_cov::add_localizability_point(Lambda_scan, p, n_vec);
          ++lambda_pts_this_scan;
        }
        // Accumulate for the localizability gate (across all inter-keyframe scans)
        accum_lambda_ += Lambda_scan;
        lambda_valid_count_ += lambda_pts_this_scan;
      }
    }
    // This registration's covariance, Lie layout [phi(0:2), rho(3:5)] (attitude
    // first), per localizability_mode (edge_covariance.hpp), then added to the
    // registration-chain covariance. Lambda_scan stays in ROS layout [t; r]; the
    // helper permutes it. localizability_noise_sigma has no effect (diag divides
    // any common factor back out).
    Eigen::Matrix<double,6,1> lambda_scan = Eigen::Matrix<double,6,1>::Zero();
    {
      const Eigen::Matrix4d odom_current = keyframe_pose_s2s * registration_s2s->getFinalTransformation().cast<double>();
      const edge_cov::SmRegistrationCovariance rc = edge_cov::sm_registration_covariance(
          localizability_mode_, Lambda_scan, lambda_pts_this_scan, last_fitness_score_,
          sm_fitness_cov_scale_, localizability_reg_, localizability_strength_);
      const Eigen::Matrix<double,6,6>& Sigma_step = rc.Sigma;
      lambda_scan = rc.lambda;
      ++n_registrations_;
      if (rc.fitness_guarded) ++n_fitness_guarded_;
      if (!rc.weighted && localizability_mode_ != edge_cov::LocalizabilityMode::Iso) ++n_iso_fallback_;
      if (rc.singular_guarded) ++n_singular_guarded_;
      ROS_INFO_STREAM_THROTTLE(10.0, "[localizability] lambda(H/M) " << rc.lambda(0) << ".." << rc.lambda(5)
        << "  registrations " << n_registrations_ << ", fitness guard bound " << n_fitness_guarded_
        << ", M<6 fallback " << n_iso_fallback_ << ", singular H/M " << n_singular_guarded_);
      // Every scan is registered against the current target K (the last SM
      // keyframe), so Sigma_step is a left perturbation of R_j = T_{K j} in F_K
      // (Lambda_scan is built from the aligned cloud, which lives in F_K).
      // Between two graph vertices the odometry is the chain of registrations
      // at which the target switched plus the current one; SmChainCovariance
      // returns its covariance as a left perturbation at the last vertex, the
      // frame of the SM edge error (edge_covariance.hpp). R_j is the
      // raw registration; the x_rio thresholding below may replace the pose,
      // which only perturbs the lever arms of later Adjoints.
      const Eigen::Matrix4d R_j = registration_s2s->getFinalTransformation().cast<double>();
      accum_sm_cov_lie_ = sm_chain_cov_.add_scan(stamp.toSec(), R_j, Sigma_step);
      last_odom_now_ = odom_current;
    }
    // normals, Hessian and registration covariance of this scan (count: points in the Hessian)
    timing_.record("localizability", t2, stamp.toSec(), lambda_pts_this_scan);
    const Eigen::Matrix4d R_raw = registration_s2s->getFinalTransformation().cast<double>();
    const auto log_registration = [&](bool converged, bool xrio_replaced) {
      if (!reg_log_.is_open()) return;
      reg_log_ << stamp.toSec() << ',' << keyframe_stamp.toSec() << ',' << cloud->size() << ','
               << lambda_pts_this_scan << ',' << last_fitness_score_ << ','
               << int(converged) << ',' << int(xrio_replaced);
      for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) reg_log_ << ',' << Lambda_scan(r, c);
      for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) reg_log_ << ',' << R_raw(r, c);
      for (int k = 0; k < 6; ++k) reg_log_ << ',' << lambda_scan(k);
      reg_log_ << '\n';
      reg_log_.flush();
    };
    double time_used = chrono::duration_cast<chrono::duration<double>>(t2 - t1).count();
    s2s_matching_time.push_back(time_used);
    if (s2s_matching_time.size() > 1000)
      s2s_matching_time.erase(s2s_matching_time.begin());

    publish_scan_matching_status(stamp, cloud->header.frame_id, aligned, msf_source, msf_delta);

    // If not converged, use last transformation
    if(!registration_s2s->hasConverged()) {
      NODELET_INFO_STREAM("scan matching_ has not converged!!");
      NODELET_INFO_STREAM("ignore this frame(" << stamp << ")");
      log_registration(false, false);
      if (enable_scan_to_map) return keyframe_pose_s2m * prev_trans_s2m;
      else return keyframe_pose_s2s * prev_trans_s2s;
    }
    Eigen::Matrix4d trans_s2s = registration_s2s->getFinalTransformation().cast<double>();
    odom_s2s_now = keyframe_pose_s2s * trans_s2s;

    Eigen::Matrix4d trans_s2m;
    // Only activate scan-to-map once enough keyframes have accumulated so the
    // submap has real geometric structure. Before that, fall back to S2S.
    bool s2m_active = enable_scan_to_map &&
                      (int)keyframes.size() >= min_scan_to_map_keyframes;
    if (s2m_active) {
      if ((int)keyframes.size() == min_scan_to_map_keyframes) {
        NODELET_INFO_STREAM("[scan_to_map] Activating scan-to-map: "
                            << keyframes.size() << " keyframes collected.");
      }
      registration_s2m->align(*aligned, guess.cast<float>());
      if(!registration_s2m->hasConverged()) {
        NODELET_INFO_STREAM("scan matching_ has not converged!!");
        NODELET_INFO_STREAM("ignore this frame(" << stamp << ")");
        return keyframe_pose_s2m * prev_trans_s2m;
      }
      trans_s2m = registration_s2m->getFinalTransformation().cast<double>();
      odom_s2m_now = keyframe_pose_s2m * trans_s2m;
    } else if (enable_scan_to_map) {
      // Not enough keyframes yet — mirror S2S result into S2M state so that
      // when S2M activates the pose continuity is preserved.
      trans_s2m = trans_s2s;
      odom_s2m_now = odom_s2s_now;
    }

    // Save prev_trans before any thresholding can corrupt them.
    // The x_rio cross-check uses these to compute the true SM step delta
    // and to apply the x_rio fallback from the last clean position.
    const Eigen::Matrix4d prev_trans_s2s_clean = prev_trans_s2s;
    const Eigen::Matrix4d prev_trans_s2m_clean = prev_trans_s2m;

    // Add abnormal judgment, that is, if the difference between the two frames matching point cloud 
    // transition matrix is too large, it will be discarded
    bool thresholded = false;
    if(enable_transform_thresholding) {
      Eigen::Matrix4d radar_delta;
      if(enable_scan_to_map) radar_delta = prev_trans_s2m.inverse() * trans_s2m;
      else radar_delta = prev_trans_s2s.inverse() * trans_s2s;
      double dx_rd = radar_delta.block<3, 1>(0, 3).norm();
      // double da_rd = std::acos(Eigen::Quaterniond(radar_delta.block<3, 3>(0, 0)).w())*180/M_PI;
      Eigen::AngleAxisd rotation_vector;
      rotation_vector.fromRotationMatrix(radar_delta.block<3, 3>(0, 0));
      double da_rd = rotation_vector.angle();
      Eigen::Matrix3d rot_rd = radar_delta.block<3, 3>(0, 0).cast<double>();
      bool too_large_trans = dx_rd > max_acceptable_trans || da_rd > max_acceptable_angle;
      double da, dx, delta_rot_imu = 0;
      Eigen::Matrix3d matrix_rot; Eigen::Vector3d delta_trans_egovel;

      if (enable_imu_thresholding) {
        // Use IMU orientation to determine whether the matching result is good or not
        sensor_msgs::Imu frame_imu;
        Eigen::Matrix3d rot_imu = Eigen::Matrix3d::Identity();
        auto result = get_closest_imu(stamp);
        if (result.first) {
          frame_imu = result.second;
          Eigen::Quaterniond imu_quat(frame_imu.orientation.w, frame_imu.orientation.x, frame_imu.orientation.y, frame_imu.orientation.z);
          Eigen::Quaterniond prev_imu_quat(last_frame_imu.orientation.w, last_frame_imu.orientation.x, last_frame_imu.orientation.y, last_frame_imu.orientation.z);
          rot_imu = (prev_imu_quat.inverse() * imu_quat).toRotationMatrix();
          Eigen::Vector3d eulerAngle_imu = rot_imu.eulerAngles(0,1,2); // roll pitch yaw
          Eigen::Vector3d eulerAngle_rd = last_radar_delta.block<3,3>(0,0).eulerAngles(0,1,2);
          Eigen::AngleAxisd rollAngle(Eigen::AngleAxisd(restrict_rad(eulerAngle_imu(0)),Eigen::Vector3d::UnitX()));
          Eigen::AngleAxisd pitchAngle(Eigen::AngleAxisd(restrict_rad(eulerAngle_imu(1)),Eigen::Vector3d::UnitY()));
          Eigen::AngleAxisd yawAngle(Eigen::AngleAxisd(restrict_rad(eulerAngle_rd(2)),Eigen::Vector3d::UnitZ()));
          matrix_rot = yawAngle * pitchAngle * rollAngle;
          da = fabs(std::acos(Eigen::Quaterniond(rot_rd.inverse() * rot_imu).w()))*180/M_PI;
          delta_rot_imu = fabs(std::acos(Eigen::Quaterniond(rot_imu).w()))*180/M_PI;
          last_frame_imu = frame_imu;
        }
        delta_trans_egovel = egovel_cum.block<3,1>(0,3).cast<double>();
        Eigen::Vector3d delta_trans_radar = radar_delta.block<3,1>(0,3).cast<double>();
        dx = (delta_trans_egovel - delta_trans_radar).norm();

        if (dx > max_diff_trans || da > max_diff_angle || too_large_trans) {
          Eigen::Matrix4d mat_est(Eigen::Matrix4d::Identity());
          mat_est.block<3, 3>(0, 0) = matrix_rot;
          mat_est.block<3, 1>(0, 3) = delta_trans_egovel;
          if (too_large_trans) cout << "Too large transform! " << dx_rd << "[m] " << da_rd << "[deg] ";
          cout << "Difference of Odom and IMU/EgoVel too large " << dx << "[m] " << da << "[deg] (" << stamp << ")" << endl;
          prev_trans_s2s = prev_trans_s2s * mat_est;
          thresholded = true;
          if (s2m_active){
            prev_trans_s2m = prev_trans_s2m * mat_est;
            odom_s2m_now = keyframe_pose_s2m * prev_trans_s2m;
          }
          else odom_s2s_now = keyframe_pose_s2s * prev_trans_s2s;
        }
      }
      else {
        if (too_large_trans) {
          cout << "Too large transform!!  " << dx_rd << "[m] " << da_rd << "[degree]"<<
            " Ignore this frame (" << stamp << ")" << endl;
          prev_trans_s2s = trans_s2s;
          thresholded = true;
          if (s2m_active){
            prev_trans_s2m = trans_s2m;
            odom_s2m_now = keyframe_pose_s2m * prev_trans_s2m * radar_delta;
          }
          else odom_s2s_now = keyframe_pose_s2s * prev_trans_s2s * radar_delta;
        }
      }
      last_radar_delta = radar_delta;
      
      if(0){
        cout << "radar trans:" << dx_rd << " m rot:" << da_rd << " degree. EgoVel " << delta_trans_egovel.norm() << " m. "
        << "IMU rot " << delta_rot_imu << " degree." << endl;
        cout << "dx " << dx << " m. da " << da << " degree." << endl;
      }
    }
    prev_time = stamp;

    // -----------------------------------------------------------------------
    // x_rio odometry cross-check
    // Reject the scan-matching result if it disagrees with the x_rio EKF delta
    // by more than max_xrio_diff_trans_ [m] or max_xrio_diff_angle_ [rad].
    // When rejected, the x_rio relative delta is substituted so motion continues.
    //
    // No !thresholded guard: this check overrides even the transform-thresholding
    // fallback, which itself does not properly prevent the jump from propagating.
    // prev_trans_s2s_clean ensures sm_delta is computed from the last clean
    // position regardless of what the prior thresholding block may have modified.
    // -----------------------------------------------------------------------
    bool xrio_replaced = false;
    if (enable_xrio_thresholding_) {
      auto cur_result = get_closest_xrio_odom(stamp);
      if (cur_result.first) {
        Eigen::Matrix4d T_cur = odom_msg_to_matrix4d(cur_result.second);
        if (prev_xrio_odom_) {
          Eigen::Matrix4d T_prev    = odom_msg_to_matrix4d(*prev_xrio_odom_);
          Eigen::Matrix4d xrio_delta = T_prev.inverse() * T_cur;  // expected motion

          // SM step delta computed from the clean (pre-thresholding) prev_trans.
          Eigen::Matrix4d sm_delta;
          if (enable_scan_to_map) sm_delta = prev_trans_s2m_clean.inverse() * trans_s2m;
          else                    sm_delta = prev_trans_s2s_clean.inverse() * trans_s2s;

          // Error: how much does SM disagree with x_rio?
          Eigen::Matrix4d err = xrio_delta.inverse() * sm_delta;
          double err_trans = err.block<3, 1>(0, 3).norm();
          Eigen::AngleAxisd err_rot_aa;
          err_rot_aa.fromRotationMatrix(err.block<3, 3>(0, 0));
          double err_angle = err_rot_aa.angle();

          if (err_trans > max_xrio_diff_trans_ || err_angle > max_xrio_diff_angle_) {
            ROS_WARN("[SM x_rio] Rejected: SM delta disagreed with x_rio by %.3f m / %.3f rad "
                     "(thresh: %.2f m / %.2f rad) — substituting x_rio delta.",
                     err_trans, err_angle, max_xrio_diff_trans_, max_xrio_diff_angle_);
            // Apply x_rio delta from the last clean position (prev_trans_s2s_clean),
            // not from whatever the prior thresholding may have left in prev_trans_s2s.
            prev_trans_s2s = prev_trans_s2s_clean * xrio_delta;
            odom_s2s_now   = keyframe_pose_s2s * prev_trans_s2s;
            thresholded = true;
            xrio_replaced = true;
            if (s2m_active) {
              prev_trans_s2m = prev_trans_s2m_clean * xrio_delta;
              odom_s2m_now   = keyframe_pose_s2m * prev_trans_s2m;
            }
          }
        }
        prev_xrio_odom_ = cur_result.second;
      }
    }

    log_registration(true, xrio_replaced);

    if (!thresholded) {
      prev_trans_s2s = trans_s2s;
      prev_trans_s2m = trans_s2m;
    }
    
    //********** Decided whether to accept the frame as a key frame or not **********
    if(keyframe_updater->decide(Eigen::Isometry3d(odom_s2s_now), stamp)) {
      // In self-trigger mode, notify the back-end that we accepted a keyframe
      if (publish_self_triggers_) {
        std_msgs::Header trigger_msg;
        trigger_msg.stamp = stamp;
        keyframe_trigger_pub.publish(trigger_msg);
      }
      // Loose Coupling the IMU roll & pitch
      if (enable_imu_fusion){
        if(enable_scan_to_map) transformUpdate(odom_s2m_now);
        else transformUpdate(odom_s2s_now);
      }

      keyframe_cloud_s2s = filtered;
      registration_s2s->setInputTarget(keyframe_cloud_s2s);
      // Apply (or clear) trajectory covariances on APDGICP target
      set_apdgicp_covariances(registration_s2s, false);
      keyframe_pose_s2s = odom_s2s_now;
      keyframe_stamp = stamp;
      prev_time = stamp;
      prev_trans_s2s.setIdentity();

      double accum_d = keyframe_updater->get_accum_distance();
      KeyFrame::Ptr keyframe(new KeyFrame(keyframe_index, stamp, Eigen::Isometry3d(odom_s2s_now.cast<double>()), accum_d, cloud));
      keyframe_index ++;
      keyframe->ego_vel = current_ego_vel_;

      // Store accumulated scan-matching relative covariance for this keyframe.
      // Localizability weighting is already in each Sigma_step, so the Lie→ROS
      // reorder is the only step needed here.
      {
        Eigen::Matrix<double,6,6> cov_ros;
        {
          cov_ros = Eigen::Matrix<double,6,6>::Zero();
          cov_ros.block<3,3>(0,0) = accum_sm_cov_lie_.block<3,3>(3,3);  // trans-trans
          cov_ros.block<3,3>(0,3) = accum_sm_cov_lie_.block<3,3>(3,0);  // trans-rot
          cov_ros.block<3,3>(3,0) = accum_sm_cov_lie_.block<3,3>(0,3);  // rot-trans
          cov_ros.block<3,3>(3,3) = accum_sm_cov_lie_.block<3,3>(0,0);  // rot-rot
        }
        // Store the window-averaged Hessian for the localizability gate (Idea 2b)
        if (enable_localizability_info_ && lambda_valid_count_ > 0) {
          const double count = static_cast<double>(lambda_valid_count_);
          keyframe->localizability_lambda = accum_lambda_ / count;
        }
        keyframe->odom_scan2scan_cov = cov_ros;
        // Save a copy so publish_odometry() can broadcast it on /odom at this
        // exact timestamp before clearing.  The graph-slam back-end reads the
        // covariance from the /odom message — without this it would see the
        // post-reset zero covariance and fall back to hardcoded 1e4/1e6 values.
        pending_sm_cov_ros_ = cov_ros;
      }
      // This scan becomes the registration target. The covariance reference
      // stays at the last graph vertex (vertexAcceptedCallback), not here.
      sm_chain_cov_.switch_target_to_last_scan();
      accum_sm_cov_lie_.setZero();
      accum_lambda_.setZero();
      lambda_valid_count_ = 0;

      keyframes.push_back(keyframe);

      // Prune keyframes older than the submap window: only the last
      // max_submap_frames entries are used for scan-to-map, and imu association
      // only looks forward from the oldest retained keyframe.
      // Keep a small margin (×2) so flush_imu_queue() retains its back() reference.
      const int max_retained = std::max(max_submap_frames * 2, min_scan_to_map_keyframes);
      if (static_cast<int>(keyframes.size()) > max_retained + 1)
        keyframes.erase(keyframes.begin(),
                        keyframes.begin() + static_cast<int>(keyframes.size()) - (max_retained + 1));

      // record keyframe's imu
      flush_imu_queue();

      if (enable_scan_to_map){
        pcl::PointCloud<PointT>::Ptr submap_cloud(new pcl::PointCloud<PointT>());
        pcl::PointCloud<PointT>::ConstPtr submap_cloud_downsampled;
        for(size_t i=std::max(0, (int)keyframes.size()-max_submap_frames); i < keyframes.size()-1; i++){
          Eigen::Matrix4d rel_pose = keyframes.at(i)->odom_scan2scan.matrix().inverse() * keyframes.back()->odom_scan2scan.matrix();
          pcl::PointCloud<PointT>::Ptr cloud_transformed(new pcl::PointCloud<PointT>());
          pcl::transformPointCloud(*keyframes.at(i)->cloud, *cloud_transformed, rel_pose);
          *submap_cloud += *cloud_transformed;
        }
        submap_cloud_downsampled = downsample(submap_cloud);
        keyframe_cloud_s2m = submap_cloud_downsampled;
        registration_s2m->setInputTarget(keyframe_cloud_s2m);
        // Apply (or clear) trajectory covariances on APDGICP target
        set_apdgicp_covariances(registration_s2m, false);
        
        keyframes.back()->odom_scan2map = Eigen::Isometry3d(odom_s2m_now);
        keyframe_pose_s2m = odom_s2m_now;
        prev_trans_s2m.setIdentity();
      }
    }
    
    if (aligned_points_pub.getNumSubscribers() > 0)
    {
      pcl::transformPointCloud (*cloud, *aligned, odom_s2s_now);
      aligned->header.frame_id = odometryFrame;
      aligned_points_pub.publish(*aligned);
    }

    if (s2m_active)
      return odom_s2m_now;
    else
      return odom_s2s_now;
  }


  /**
   * @brief publish odometry
   * @param stamp  timestamp
   * @param pose   odometry pose to be published
   */
  void publish_odometry(const ros::Time& stamp, const std::string& father_frame_id, const std::string& child_frame_id, const Eigen::Matrix4d& pose_in, const geometry_msgs::TwistWithCovariance twist_in) {
    // publish transform stamped for IMU integration
    geometry_msgs::TransformStamped odom_trans = matrix2transform(stamp, pose_in, father_frame_id, child_frame_id); //"map" 
    trans_pub.publish(odom_trans);

    // broadcast the transform over TF
    if(publish_tf_) {
      map2odom_broadcaster.sendTransform(odom_trans);
    }

    // publish the transform
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = father_frame_id;   // frame: /odom
    odom.child_frame_id = child_frame_id;

    odom.pose.pose.position.x = pose_in(0, 3);
    odom.pose.pose.position.y = pose_in(1, 3);
    odom.pose.pose.position.z = pose_in(2, 3);
    odom.pose.pose.orientation = odom_trans.transform.rotation;
    odom.twist = twist_in;

    // Fill pose covariance from the registration-chain covariance (relative to the
    // last accepted vertex, left perturbation there).  Convert from internal Lie
    // layout [phi(0:2), rho(3:5)] to ROS layout [trans(0:2), rot(3:5)].
    // At keyframe acceptance frames, accum_sm_cov_lie_ has already been reset to zero
    // inside matching(); the pre-reset value is preserved in pending_sm_cov_ros_ so
    // the graph-slam back-end receives the correct relative covariance from /odom.
    // (x_rio does NOT read /odom — it reads raw radar scans from /radar0/scan.)
    {
      odom.pose.covariance.fill(0.0);
      Eigen::Matrix<double,6,6> cov_ros;
      if (pending_sm_cov_ros_) {
        // Keyframe frame: publish the pre-reset accumulated covariance

        cov_ros = *pending_sm_cov_ros_;
        pending_sm_cov_ros_ = boost::none;  // consume it
      } else {
        // Between keyframes: convert growing accum_sm_cov_lie_ to ROS layout.
        cov_ros = Eigen::Matrix<double,6,6>::Zero();
        cov_ros.block<3,3>(0,0) = accum_sm_cov_lie_.block<3,3>(3,3);  // trans-trans
        cov_ros.block<3,3>(0,3) = accum_sm_cov_lie_.block<3,3>(3,0);  // trans-rot
        cov_ros.block<3,3>(3,0) = accum_sm_cov_lie_.block<3,3>(0,3);  // rot-trans
        cov_ros.block<3,3>(3,3) = accum_sm_cov_lie_.block<3,3>(0,0);  // rot-rot
      }
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
          odom.pose.covariance[r * 6 + c] = cov_ros(r, c);
    }

    odom_pub.publish(odom);
  }

  /**
   * @brief publish scan matching_ status
   */
  void publish_scan_matching_status(const ros::Time& stamp, const std::string& frame_id, pcl::PointCloud<pcl::PointXYZI>::ConstPtr aligned, const std::string& msf_source, const Eigen::Isometry3d& msf_delta) {
    if(!status_pub.getNumSubscribers()) {
      return;
    }

    ScanMatchingStatus status;
    status.header.frame_id = frame_id;
    status.header.stamp = stamp;
    status.has_converged = registration_s2s->hasConverged();
    status.matching_error = registration_s2s->getFitnessScore();

    const double max_correspondence_dist = 0.5;

    int num_inliers = 0;
    std::vector<int> k_indices;
    std::vector<float> k_sq_dists;
    for(int i=0; i<aligned->size(); i++) {
      const auto& pt = aligned->at(i);
      registration_s2s->getSearchMethodTarget()->nearestKSearch(pt, 1, k_indices, k_sq_dists);
      if(k_sq_dists[0] < max_correspondence_dist * max_correspondence_dist) {
        num_inliers++;
      }
    }
    status.inlier_fraction = static_cast<float>(num_inliers) / aligned->size();

    status.relative_pose = isometry2pose(Eigen::Isometry3d(registration_s2s->getFinalTransformation().cast<double>()));

    if(!msf_source.empty()) {
      status.prediction_labels.resize(1);
      status.prediction_labels[0].data = msf_source;

      status.prediction_errors.resize(1);
      Eigen::Isometry3d error = Eigen::Isometry3d(registration_s2s->getFinalTransformation().cast<double>()).inverse() * msf_delta;
      status.prediction_errors[0] = isometry2pose(error.cast<double>());
    }

    status_pub.publish(status);
  }

  void command_callback(const std_msgs::String& str_msg) {
    if (str_msg.data == "time") {
      timing_.flush();
      std::sort(s2s_matching_time.begin(), s2s_matching_time.end());
      double median = s2s_matching_time.at(size_t(s2s_matching_time.size() / 2));
      cout << "Scan Matching time cost (median): " << median << endl;
    }
  }

private:
  // ROS topics
  ros::NodeHandle nh;
  ros::NodeHandle mt_nh;
  ros::NodeHandle private_nh;

  // ros::Subscriber points_sub;
  ros::Subscriber msf_pose_sub;
  ros::Subscriber msf_pose_after_update_sub;
  ros::Subscriber imu_sub;

  std::mutex imu_queue_mutex;
  std::deque<sensor_msgs::ImuConstPtr> imu_queue;
  sensor_msgs::Imu last_frame_imu;

  bool enable_imu_fusion;
  bool imu_debug_out;
  Eigen::Matrix3d global_orient_matrix;  // The rotation matrix with initial IMU roll & pitch measurement (yaw = 0)
    double timeLaserOdometry = 0;
    int imuPointerFront;
    int imuPointerLast;
    double imuTime[imuQueLength];
    float imuRoll[imuQueLength];
    float imuPitch[imuQueLength];
    double imu_fusion_ratio;

  std::unique_ptr<message_filters::Subscriber<geometry_msgs::TwistWithCovarianceStamped>> ego_vel_sub;
  std::unique_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> points_sub;
  std::unique_ptr<message_filters::Synchronizer<ApproxSyncPolicy>> sync;
  SyncDropCounter ego_vel_drops_, points_drops_;

  // Submap
  ros::Publisher submap_pub;
  std::unique_ptr<KeyframeUpdater> keyframe_updater;
  std::vector<KeyFrame::Ptr> keyframes;
  size_t keyframe_index = 0;
  double map_cloud_resolution;
  int  max_submap_frames;
  int  min_scan_to_map_keyframes;  // defer S2M until this many keyframes are collected
  bool enable_scan_to_map;

  // std::unique_ptr<GraphSLAM> graph_slam;
  // std::unique_ptr<InformationMatrixCalculator> inf_calclator;
  
  void vertexAcceptedCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    // The back-end accepted a vertex at this scan-match pose (which may have
    // been triggered by xrio rather than scan-matching).  Reset our own
    // keyframe_updater so the next /keyframe_trigger is measured from this
    // vertex, not from where scan-matching last decided to fire.
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() << msg->pose.pose.position.x,
                          msg->pose.pose.position.y,
                          msg->pose.pose.position.z;
    Eigen::Quaterniond q(msg->pose.pose.orientation.w,
                         msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y,
                         msg->pose.pose.orientation.z);
    pose.linear() = q.normalized().toRotationMatrix();
    keyframe_updater->resetKeypose(pose);
    // Reset accumulated SM covariance so the next inter-keyframe window starts fresh.
    if (!sm_chain_cov_.vertex_accepted(msg->header.stamp.toSec())) {
      ROS_WARN_THROTTLE(5.0, "[sm_cov] vertex %.3f not in the registration history; "
                             "covariance re-referenced at the current target", msg->header.stamp.toSec());
    }
    accum_sm_cov_lie_.setZero();
    accum_lambda_.setZero();
    lambda_valid_count_ = 0;
  }

  ros::Publisher odom_pub;
  ros::Publisher trans_pub;
  // ros::Publisher keyframe_trans_pub;
  ros::Publisher aligned_points_pub;
  ros::Publisher status_pub;
  ros::Publisher read_until_pub;
  ros::Publisher keyframe_trigger_pub;  // Self-trigger: front-end publishes triggers for back-end
  ros::Subscriber vertex_accepted_sub_; // Back-end notifies us of every accepted vertex
  tf::TransformListener tf_listener;
  tf::TransformBroadcaster map2odom_broadcaster; // map => odom_frame
  bool publish_tf_;  // if false, skip TF broadcasts (avoids conflicts when running alongside another SLAM)
  bool publish_self_triggers_;  // true when front-end is keyframe authority (self-trigger mode)

  std::string points_topic;


  // keyframe_ parameters
  double keyframe_delta_trans;  // minimum distance between keyframes_
  double keyframe_delta_angle;  //
  double keyframe_delta_time;   //

  // registration validation by thresholding
  bool enable_transform_thresholding;  //
  bool enable_imu_thresholding;
  double max_acceptable_trans;  //
  double max_acceptable_angle;
  double max_diff_trans;
  double max_diff_angle;
  double max_egovel_cum;
  Eigen::Matrix4d last_radar_delta = Eigen::Matrix4d::Identity();

  // x_rio odometry cross-check thresholding
  bool        enable_xrio_thresholding_  = false;
  std::string xrio_odom_topic_;
  double      max_xrio_diff_trans_       = 1.0;
  double      max_xrio_diff_angle_       = 0.5;
  std::deque<nav_msgs::Odometry::ConstPtr> xrio_odom_queue_;
  std::mutex  xrio_odom_queue_mutex_;
  // xrio_odom_queue_ keeps every message from this stamp on (plus the last one
  // before it); +inf before the first cloud: count bound only.  Guarded by
  // xrio_odom_queue_mutex_.
  double xrio_keep_from_ = std::numeric_limits<double>::infinity();
  ros::Subscriber xrio_odom_sub_;
  boost::optional<nav_msgs::Odometry> prev_xrio_odom_;

  // odometry calculation
  geometry_msgs::PoseWithCovarianceStampedConstPtr msf_pose;
  geometry_msgs::PoseWithCovarianceStampedConstPtr msf_pose_after_update;

  Eigen::Matrix4d egovel_cum = Eigen::Matrix4d::Identity();
  bool use_ego_vel;

  ros::Time prev_time;
  Eigen::Matrix4d prev_trans_s2s;                  // previous relative transform from keyframe_
  Eigen::Matrix4d keyframe_pose_s2s;               // keyframe_ pose
  Eigen::Matrix4d prev_trans_s2m;
  Eigen::Matrix4d keyframe_pose_s2m;               // keyframe_ pose
  ros::Time keyframe_stamp;                    // keyframe_ time
  pcl::PointCloud<PointT>::ConstPtr keyframe_cloud_s2s;  // keyframe_ point cloud
  pcl::PointCloud<PointT>::ConstPtr keyframe_cloud_s2m;  // keyframe_ point cloud

  // Registration
  pcl::Filter<PointT>::Ptr downsample_filter;
  pcl::Registration<PointT, PointT>::Ptr registration_s2s;    // Scan-to-Scan Registration
  pcl::Registration<PointT, PointT>::Ptr registration_s2m;    // Scan-to-Submap Registration

  bool use_traj_cov;         // toggle trajectory covariance weighting in APDGICP
  bool clamp_traj_cov_ = false;
  double traj_cov_clamp_factor_ = 10.0;
  // Per-point trajectory covariance from accumulated point cloud
  std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>> current_traj_covs_;

  // Time evaluation
  std::vector<double> s2s_matching_time;
  ros::Subscriber command_sub;
  // Wall-clock time per cloud (whole callback), per registration and per localizability step (all of them, unlike s2s_matching_time)
  rio::TimingLog timing_{"scan_matching"};

  // Fitness-score of the most recent ICP alignment
  double last_fitness_score_ = 0.5;
  // Scale factor applied to fitness score before converting to step variance.
  // Tunable via ROS param "sm_fitness_cov_scale" (default 1.0, recommend 0.1).
  double sm_fitness_cov_scale_ = 1.0;

  // Covariance of the current scan relative to the last accepted graph vertex
  // (Lie layout [phi, rho], left perturbation at that vertex), from sm_chain_cov_.
  // Stored on each keyframe as odom_scan2scan_cov (ROS layout [trans, rot]) and
  // published on /odom for the graph's SM edge.
  Eigen::Matrix<double,6,6> accum_sm_cov_lie_ = Eigen::Matrix<double,6,6>::Zero();
  radar_graph_slam::edge_cov::SmChainCovariance sm_chain_cov_;
  Eigen::Matrix4d last_odom_now_ = Eigen::Matrix4d::Identity();  // last computed odom_s2s_now

  // When a keyframe is accepted inside matching(), accum_sm_cov_lie_ is reset to zero
  // BEFORE publish_odometry() runs.  The graph-slam back-end reads the accumulated
  // relative covariance from the /odom message, so we preserve the pre-reset value
  // here and publish it exactly once on the odometry message for that keyframe.
  boost::optional<Eigen::Matrix<double,6,6>> pending_sm_cov_ros_;

  // --- Localizability-based SM covariance (Idea 2a) ---
  // When true, graph edge covariance stored on KeyFrame is derived from the
  // accumulated localizability Hessian Λ instead of the scalar fitness-score path.
  bool enable_localizability_info_ = false;
  // Per-point noise level σ_n [m] that scales Λ⁻¹ to physical units.
  double localizability_noise_sigma_ = 0.1;  // retained for launch-file compatibility; has no effect
  double localizability_reg_ = 1e-3;
  double localizability_strength_ = 1.0;
  // Accumulated Λ = Σ L_iᵀ L_i since last keyframe, [trans(0:2), rot(3:5)].
  Eigen::Matrix<double,6,6> accum_lambda_ = Eigen::Matrix<double,6,6>::Zero();
  // Count of valid normals that contributed to accum_lambda_ (for normalisation).
  size_t lambda_valid_count_ = 0;
  // k-NN for PCL NormalEstimationOMP used in the localizability path.
  int localizability_k_neighbors_ = 20;
  edge_cov::LocalizabilityMode localizability_mode_ = edge_cov::LocalizabilityMode::Diag;
  // Counters reported in the throttled [localizability] line.
  long n_registrations_ = 0, n_fitness_guarded_ = 0, n_iso_fallback_ = 0, n_singular_guarded_ = 0;

  // Per-registration CSV log (param sm_registration_log; closed = off).
  std::ofstream reg_log_;

  // Latest ego-velocity (set from twistMsg before matching(), read by matching() for keyframe storage)
  geometry_msgs::TwistWithCovariance current_ego_vel_;
};

}  // namespace radar_graph_slam

PLUGINLIB_EXPORT_CLASS(radar_graph_slam::ScanMatchingOdometryNodelet, nodelet::Nodelet)
