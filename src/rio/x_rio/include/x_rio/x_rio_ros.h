// This file is part of RIO - Radar Inertial Odometry and Radar ego velocity estimation.
// Copyright (C) 2022  Christopher Doer <christopher.doer@kit.edu>

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
//(at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <atomic>
#include <queue>
#include <mutex>
#include <random>

#include <ros/ros.h>
#include <dynamic_reconfigure/server.h>
#include <sensor_msgs/Imu.h>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/Header.h>

#include <pcl/point_types.h>
#include <pcl/pcl_macros.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_cloud.h>

#include <rio_utils/data_types.h>
#include <rio_utils/simple_profiler.h>
#include <rio_utils/timing_log.h>
#include <radar_ego_velocity_estimator/radar_point_cloud.h>

#include <radar_ego_velocity_estimator/radar_ego_velocity_estimator.h>

#include <x_rio/baro_altimeter.h>
#include <x_rio/x_rio_filter.h>
#include <x_rio/XRioConfig.h>
#include <x_rio/yaw_aiding_manhattan_world.h>
#include <x_rio/imu_vibration_filter.h>

namespace rio
{
/**
 * @brief The XRioRos class is the ros interface of the XRIO class providing an online processing (ros mode) and
 * postprocessing (rosbag mode)
 */
class XRioRos
{
public:
  /**
   * @brief EkfRioRos constructor
   * @param nh   node handle
   */
  XRioRos(ros::NodeHandle& nh);

  /**
   * @brief Run in ros mode (sensor data is received via the subscribers)
   */
  void run();

  /**
   * @brief Run in rosbag mode (sensor data is read from a rosbag) executing the filter a maximum speed
   * @param rosbag_path    absolute path to the rosbag
   * @param bag_start      skip the first bag_start seconds of the rosbag (-1: start at 0s)
   * @param bag_duration   process only until bag_start + bag_duration (-1: full bag)
   * @param sleep_ms       sleep for sleep_ms milliseconds after each radar scan to limit the execution speed of the
   * filter
   */
  void
  runFromRosbag(const std::string& rosbag_path, const Real bag_start, const Real bag_duration, const Real sleep_ms);

private:
  /**
   * @brief Interal update function
   */
  void iterate();

  /**
   * @brief Sensor data queue iterator functions
   */
  void iterateImu();
  void iterateBaro();
  void iterateRadarTrigger();
  void iterateRadarScan();
  void iterateRadarSim();

  /**
   * @brief Tries to initializes the filter with the provided imu mueasurement
   * @returns true init successfull
   */
  bool init(const ImuDataStamped& imu_data);

  /**
   * @brief Tries to initializes the barometer with the provided mueasurement
   * @returns true init successfull
   */
  bool initBaro();

  /**
   * @brief Reconfigure callback, enables online reconfigure using rqt_reconfigure
   */
  void reconfigureCallback(x_rio::XRioConfig& config, uint32_t level);

  /**
   * @brief IMU callback, called by ros::spin_once (ros mode) or by the rosbag loop (rosbag mode)
   */
  void callbackIMU(const sensor_msgs::ImuConstPtr& imu_msg);

  /**
   * @brief Baro callback, called by ros::spin_once (ros mode) or by the rosbag loop (rosbag mode)
   */
  void callbackBaroAltimter(const sensor_msgs::FluidPressureConstPtr& baro_msg);

  /**
   * @brief Radar scan callback, called by ros::spin_once (ros mode) or by the rosbag loop (rosbag mode)
   * @note: the pcl is expected to feature for each point: x, y, z, snr_db, noise_db, v_doppler_mps see
   * radar_ego_velocity_estimator.cpp
   */
  void callbackRadarScan(const uint id, const sensor_msgs::PointCloud2ConstPtr& radar_msg);

  /**
   * @brief Radar trigger callback (indicates the begin of a radar scan measurement), called by ros::spin_once (ros
   * mode) or by the rosbag loop (rosbag mode)
   */
  void callbackRadarTrigger(const uint id, const std_msgs::HeaderConstPtr& trigger_msg);

  /**
   * @brief Does all ros publishing
   */
  void publish();

  /**
   * @brief Prints evaluation stats assuming the start and end pose are equal, only on rosbag mode
   */
  void printStats();

  const std::string kStreamingPrefix = "[EkfRioRos]: ";

  dynamic_reconfigure::Server<x_rio::XRioConfig> reconfigure_server_;

  ros::NodeHandle nh_;

  ros::Subscriber sub_imu_;
  ros::Subscriber sub_baro_;
  std::vector<ros::Subscriber> subs_radar_scan_;
  std::vector<ros::Subscriber> subs_radar_trigger_;

  ros::Publisher pub_cov_;
  ros::Publisher pub_nom_;
  ros::Publisher pub_odometry_;
  ros::Publisher pub_odometry_drift_;
  ros::Publisher pub_pose_path_;
  ros::Publisher pub_pose_;
  ros::Publisher pub_twist_;
  ros::Publisher pub_imu_xrio_;  ///< bias-corrected IMU with EKF covariance
  ros::Publisher pub_combined_radar_scan_;
  std::vector<ros::Publisher> pubs_radar_scan_inlier_;
  ros::Publisher pub_radar_yaw_inlier_;

  ros::Publisher pub_ground_truth_pose_;
  ros::Publisher pub_ground_truth_twist_;
  ros::Publisher pub_ground_truth_twist_body_;

  tf2_ros::TransformBroadcaster tf_broadcaster_;

  XRioFilter x_rio_filter_;
  x_rio::XRioConfig config_;

  YawAidingManhattanWorld yaw_aiding_manhattan_world_;

  std::mutex mutex_;

  std::atomic_bool initialized_;
  std::vector<ImuDataStamped> imu_init_;

  ImuDataStamped last_imu_;
  ImuDataStamped imu_data_;

  std::vector<ImuDataStamped> radar_w_queue_;

  std::queue<ImuDataStamped> queue_imu_;
  std::queue<sensor_msgs::FluidPressure> queue_baro_;
  std::queue<std::pair<uint, sensor_msgs::PointCloud2>> queue_radar_;
  std::queue<std::pair<uint, std_msgs::Header>> queue_radar_trigger_;
  std::queue<std::pair<uint, geometry_msgs::TwistStamped>> queue_v_r_sim_;

  SimpleProfiler profiler_;
  TimingLog timing_{"x_rio"};  // per IMU sample and per radar scan, wall clock

  BaroAltimeter baro_altimeter_;
  bool baro_initialized_ = false;
  std::vector<Real> baro_init_vec_;
  Real baro_h_0_ = 0.0;

  reve::RadarEgoVelocityEstimator radar_ego_velocity_;
  std::vector<std::pair<std::shared_ptr<Isometry>, pcl::PointCloud<reve::RadarPointCloudType>>> radar_inlier_pcls_;
  RadarExtrinsicsVec radar_extrinsics_0_;

  ros::Time last_timestamp_pub_      = ros::Time(0.0);
  ros::Time last_timestamp_pose_pub_ = ros::Time(0.0);
  ros::Time filter_start_stamp_;
  ros::WallTime filter_start_wall_time_;

  ros::Time last_radar_update_stamp_ = ros::Time(0.0);  // time of last accepted radar KF update

  std::string body_frame_id_ = "";
  std::vector<std::string> radar_frame_ids_;

  nav_msgs::Path pose_path_;

  ImuVibrationFilter imu_vibration_filter_;

  // Nonholonomic-constraint (NHC) vehicle-model config — SOFT "no sideways/
  // vertical translation" prior on the live base state. Pure linear-velocity
  // constraint (rotation stays free). The sigma is deliberately loose: it
  // suppresses gross physically-impossible sideways excursions while still
  // letting the radar correct genuine long-term lateral drift.
  bool   nhc_enabled_          = true;
  double nhc_sigma_lateral_    = 0.2;  ///< [m/s] allowed body lateral velocity (soft)
  double nhc_sigma_vertical_   = 0.2;  ///< [m/s] allowed body vertical velocity (soft)
  int    nhc_rate_divider_     = 5;    ///< apply every Nth IMU sample (5 => 20 Hz)
  int    nhc_imu_counter_      = 0;

  // SUV (Ackermann / car-like) extra constraint: cannot rotate on itself, so its
  // yaw rate is ~0 at standstill. When true, a soft zero-yaw-rate update (ZARU)
  // is applied below zaru_max_speed. False = "Rover" (skid-steer/tracked) which
  // may pivot in place, so no rotation constraint.
  bool   nhc_suv_no_inplace_rotation_ = false;
  double zaru_sigma_yaw_rate_         = 0.02;  ///< [rad/s] allowed yaw rate at standstill
  double zaru_max_speed_              = 0.3;   ///< [m/s] apply ZARU only below this speed

  // Standstill heading-hold (yaw ZUPT): instead of ZARU (which corrects the gyro
  // bias and can run away on this single-radar setup), latch the yaw when the
  // vehicle stops and softly constrain the ATTITUDE yaw to that latched value
  // while stopped. Acts on attitude, leaves the (frozen) bias alone. Selected by
  // nhc_suv_no_inplace_rotation_ (same "cannot pivot in place" semantics).
  bool   yaw_hold_enabled_   = true;  ///< use heading-hold instead of ZARU for SUV
  double yaw_hold_sigma_deg_ = 0.5;   ///< [deg] allowed yaw deviation while stopped

  // ---- Online yaw-bias estimation from scan-match yaw (paper feature) --------
  // Subscribes to the back-end scan-matching odometry, derives the yaw RATE from
  // consecutive messages, and feeds it to updateSmYawRate so the (unfrozen)
  // gyro-z bias tracks an external reference instead of being hand-tuned. Toggle
  // off = no change. Requires sigma_b_w_deg / noise_psd_b_w_deg > 0 to have any
  // effect (else the bias cannot move). Applied only while moving.
  ros::Subscriber sub_sm_odom_;
  bool   sm_yaw_aiding_enabled_       = false;  ///< master toggle
  double sm_yaw_aiding_sigma_deg_     = 1.0;    ///< [deg/s] scan-match yaw-rate meas std-dev
  double sm_yaw_aiding_min_speed_     = 1.0;    ///< [m/s] only aid above this speed (SM yaw meaningless when ~still)
  double sm_yaw_aiding_max_dt_        = 0.5;    ///< [s] reject a rate if the SM gap exceeds this
  double sm_yaw_aiding_max_rate_diff_deg_ = 20.0; ///< [deg/s] reject if |gyro - SM| exceeds this (degenerate SM)
  bool   sm_yaw_have_prev_   = false;  ///< have a previous SM odom to difference against
  unsigned long sm_yaw_aiding_applied_  = 0;  ///< diagnostic: accepted aiding updates
  unsigned long sm_yaw_aiding_rejected_ = 0;  ///< diagnostic: gated-out aiding updates
  double sm_prev_yaw_        = 0.0;    ///< previous SM odom yaw [rad]
  ros::Time sm_prev_stamp_;            ///< previous SM odom stamp
  double sm_yaw_rate_        = 0.0;    ///< latest derived SM yaw rate [rad/s]
  bool   sm_yaw_rate_fresh_  = false;  ///< a new SM yaw rate is available to apply
  void callbackSmOdom(const nav_msgs::OdometryConstPtr& msg);

  // noise generator for sim mode
  std::default_random_engine noise_gen_;
  std::normal_distribution<double> noise_acc_;
  std::normal_distribution<double> noise_gyro_;
  std::normal_distribution<double> noise_v_r_x_;
  std::normal_distribution<double> noise_v_r_y_;
  std::normal_distribution<double> noise_v_r_z_;
  Vector3 sim_acc_offset_ = Vector3(0, 0, 0);
};
}  // namespace rio
