// SPDX-License-Identifier: BSD-2-Clause

#ifndef KEYFRAME_HPP
#define KEYFRAME_HPP

#include <ros/ros.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <boost/optional.hpp>

#include <geometry_msgs/Transform.h>
#include <geometry_msgs/TwistWithCovariance.h>
#include <sensor_msgs/Imu.h>

#include <g2o/edge_se3_priorz.hpp>

namespace g2o {
class VertexSE3;
class HyperGraph;
class SparseOptimizer;
}  // namespace g2o

namespace radar_graph_slam {

/**
 * @brief KeyFrame (pose node)
 */
struct KeyFrame {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using PointT = pcl::PointXYZI;
  using Ptr = std::shared_ptr<KeyFrame>;

  KeyFrame(const size_t index, const ros::Time& stamp, const Eigen::Isometry3d& odom_scan2scan, double accum_distance, const pcl::PointCloud<PointT>::ConstPtr& cloud);
  KeyFrame(const std::string& directory, g2o::HyperGraph* graph);
  virtual ~KeyFrame();

  void save(const std::string& directory);
  bool load(const std::string& directory, g2o::HyperGraph* graph);

  long id() const;
  Eigen::Isometry3d estimate() const;

public:
  size_t index;
  ros::Time stamp;                                // timestamp
  Eigen::Isometry3d odom_scan2scan;               // odometry (estimated by scan_matching_odometry)
  Eigen::Isometry3d odom_scan2map;
  double accum_distance;                          // accumulated distance from the first node (by scan_matching_odometry)
  pcl::PointCloud<PointT>::ConstPtr cloud;        // point cloud
  boost::optional<Eigen::Vector4d> floor_coeffs;  // detected floor's coefficients
  boost::optional<Eigen::Vector3d> utm_coord;     // UTM coord obtained by GPS
  boost::optional<Eigen::Vector1d> altitude;      // Altitude (Filtered) obtained by Barometer

  boost::optional<Eigen::Vector3d> acceleration;    //
  boost::optional<Eigen::Quaterniond> orientation;  //

  geometry_msgs::Transform trans_integrated; // relative transform obtained by imu preintegration

  boost::optional<sensor_msgs::Imu> imu; // the IMU message close to keyframe_

  // Doppler ego-velocity at keyframe time (from radar scan-matching twist)
  boost::optional<geometry_msgs::TwistWithCovariance> ego_vel;

  // x_rio odometry pose at keyframe time (world frame), used to build
  // inter-keyframe relative SE3 edges without buffering raw 200 Hz IMU.
  boost::optional<Eigen::Isometry3d> xrio_pose;

  // EKF covariance (6x6, [trans, rot]) from the x_rio odometry message at
  // keyframe time.  Used instead of the fixed stddev when available.
  boost::optional<Eigen::Matrix<double,6,6>> xrio_cov;

  // Scan-matching (ICP/NDT) pose covariance (6x6, [trans, rot]) derived from
  // the fitness score published in the scan-matching odometry message.
  boost::optional<Eigen::Matrix<double,6,6>> odom_scan2scan_cov;

  // Scan-matching odometry messages received since the previous keyframe, this
  // one included (graph_edge_log only).
  int n_odom_msgs = 0;

  // Localizability Hessian Λ = Σ L_iᵀ L_i accumulated between consecutive
  // keyframes via the source-covariance path (enable_localizability_info=true).
  // [trans(0:2), rot(3:5)] matching ROS pose.covariance layout.
  boost::optional<Eigen::Matrix<double,6,6>> localizability_lambda;

  // Per-point 3×3 position covariance matrices extracted from the accumulated
  // PointCloud2 message (fields: cov_xx, cov_xy, …).  Same length as cloud.
  // Saved to Scans_Cov/ alongside the PCD for offline map creation.
  boost::optional<std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>>> traj_covariances;

  g2o::VertexSE3* node;  // node instance
};

/**
 * @brief KeyFramesnapshot for map cloud generation
 */
struct KeyFrameSnapshot {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using PointT = KeyFrame::PointT;
  using Ptr = std::shared_ptr<KeyFrameSnapshot>;

  KeyFrameSnapshot(const KeyFrame::Ptr& key);
  KeyFrameSnapshot(const KeyFrame::Ptr& key, const pcl::PointCloud<PointT>::ConstPtr& raw);
  KeyFrameSnapshot(const Eigen::Isometry3d& pose, const pcl::PointCloud<PointT>::ConstPtr& cloud);

  ~KeyFrameSnapshot();

public:
  Eigen::Isometry3d pose;                       // pose estimated by graph optimization
  pcl::PointCloud<PointT>::ConstPtr cloud;      // accumulated point cloud (used for scan matching)
  pcl::PointCloud<PointT>::ConstPtr raw_cloud;  // raw (single-frame) cloud; non-null when use_raw_cloud_for_map=true
};

}  // namespace radar_graph_slam

#endif  // KEYFRAME_HPP
