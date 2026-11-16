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

#include <math.h>
#include <algorithm>

#include <geometry_msgs/TransformStamped.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <nav_msgs/Odometry.h>

#include <pcl_conversions/pcl_conversions.h>

#include <rio_utils/ros_helper.h>
#include <rio_utils/math_helper.h>
#include <radar_ego_velocity_estimator/radar_point_cloud.h>

#include <x_rio/XRioState.h>
#include <x_rio/XRioCovariance.h>
#include <x_rio/msg_conversion.h>
#include <x_rio/x_rio_ros.h>

using namespace rio;

namespace {
constexpr int kImuSubscriberQueueSize = 4000;
constexpr int kRadarSubscriberQueueSize = 100;
constexpr size_t kMaxRadarScanQueueSize = 500;
constexpr size_t kMaxRadarTriggerQueueSize = 500;
constexpr size_t kRadarQueueResyncThreshold = 200;
constexpr size_t kRadarQueueResyncKeep = 40;
constexpr size_t kMaxSensorInterleavedUpdatesPerIter = 16;
}

XRioRos::XRioRos(ros::NodeHandle& nh) : nh_{nh}, initialized_{false}, yaw_aiding_manhattan_world_(nh)
{
  reconfigure_server_.setCallback(boost::bind(&XRioRos::reconfigureCallback, this, _1, _2));

  // subscribers
  sub_imu_  = nh.subscribe<sensor_msgs::Imu>(
      config_.topic_imu, kImuSubscriberQueueSize, boost::bind(&XRioRos::callbackIMU, this, _1));
  sub_baro_ = nh.subscribe<sensor_msgs::FluidPressure>(
      config_.topic_baro_altimeter, 2, boost::bind(&XRioRos::callbackBaroAltimter, this, _1));

  // publishers
  pub_cov_                 = nh.advertise<x_rio::XRioCovariance>("covariance", 5);
  pub_nom_                 = nh.advertise<x_rio::XRioState>("state", 5);
  pub_odometry_            = nh.advertise<nav_msgs::Odometry>("odom", 1);
  // Same poses as "odom", but pose.covariance carries the process-noise
  // covariance of the interval since the previous message rather than the
  // absolute filter covariance. The radar accumulator compounds these
  // increments to obtain the relative covariance over an accumulation window.
  pub_odometry_drift_      = nh.advertise<nav_msgs::Odometry>("odom_drift", 1);
  pub_pose_path_           = nh.advertise<nav_msgs::Path>("pose_path", 1);
  pub_pose_                = nh.advertise<geometry_msgs::PoseStamped>("pose", 1);
  pub_twist_               = nh.advertise<geometry_msgs::TwistStamped>("twist", 1);
  pub_imu_xrio_            = nh.advertise<sensor_msgs::Imu>("imu_xrio", 10);
  pub_combined_radar_scan_ = nh.advertise<sensor_msgs::PointCloud2>("combined_radar_scan", 10);
  pub_radar_yaw_inlier_    = nh.advertise<sensor_msgs::PointCloud2>("yaw_inlier", 10);

  if (config_.republish_ground_truth)
  {
    pub_ground_truth_pose_  = nh.advertise<geometry_msgs::PoseStamped>(config_.topic_ground_truth_pose, 1000);
    pub_ground_truth_twist_ = nh.advertise<geometry_msgs::TwistStamped>(config_.topic_ground_truth_twist, 1000);
    pub_ground_truth_twist_body_ =
        nh.advertise<geometry_msgs::TwistStamped>(config_.topic_ground_truth_twist_body, 1000);
  }

  int n_radar = 0;

  if (getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, "n_radar", n_radar))
  {
    for (uint k = 0; k < n_radar; ++k)
    {
      const std::string prefix = "radar_" + std::to_string(k) + "/";
      Vector3 l_b_r;
      Quaternion q_b_r;

      bool success = true;
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "l_b_r_x", l_b_r.x());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "l_b_r_y", l_b_r.y());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "l_b_r_z", l_b_r.z());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "q_b_r_w", q_b_r.w());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "q_b_r_x", q_b_r.x());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "q_b_r_y", q_b_r.y());
      success &= getRosParameter(nh, kStreamingPrefix, RosParameterType::Required, prefix + "q_b_r_z", q_b_r.z());

      std::string topic_radar_scan = "";
      success &= getRosParameter(
          nh, kStreamingPrefix, RosParameterType::Required, prefix + "topic_radar_scan", topic_radar_scan);

      std::string topic_radar_trigger = "";
      success &= getRosParameter(
          nh, kStreamingPrefix, RosParameterType::Required, prefix + "topic_radar_trigger", topic_radar_trigger);

      if (success)
      {
        radar_frame_ids_.resize(n_radar);
        radar_inlier_pcls_.resize(n_radar);

        Isometry T_b_r;
        T_b_r.translation() = l_b_r;
        T_b_r.linear()      = Matrix3(q_b_r);
        radar_extrinsics_0_.emplace_back(T_b_r);

        subs_radar_scan_.emplace_back(nh.subscribe<sensor_msgs::PointCloud2>(
            topic_radar_scan, kRadarSubscriberQueueSize, [k, this](const sensor_msgs::PointCloud2ConstPtr& pcl2_msg) {
              this->callbackRadarScan(k, pcl2_msg);
            }));

        subs_radar_trigger_.emplace_back(nh.subscribe<std_msgs::Header>(
            topic_radar_trigger, kRadarSubscriberQueueSize, [k, this](const std_msgs::HeaderConstPtr& trigger_msg) {
              this->callbackRadarTrigger(k, trigger_msg);
            }));

        pubs_radar_scan_inlier_.emplace_back(
            nh.advertise<sensor_msgs::PointCloud2>("radar_" + std::to_string(k) + "_inlier", 10));
      }
    }
  }

  // in sim mode setup noise generators
  if (config_.sim_mode)
  {
    ROS_WARN_STREAM(kStreamingPrefix << "Running in simulation mode!");
    if (config_.generate_imu_noise)
      ROS_WARN_STREAM(kStreamingPrefix << "Generating IMU noise!");

    if (config_.generate_radar_noise)
      ROS_WARN_STREAM(kStreamingPrefix << "Generating v_r noise!");

    noise_gen_   = std::default_random_engine(ros::WallTime::now().nsec);
    noise_acc_   = std::normal_distribution<double>(0, config_.sim_sigma_acc);
    noise_gyro_  = std::normal_distribution<double>(0, config_.sim_sigma_gyro);
    noise_v_r_x_ = std::normal_distribution<double>(0, config_.sim_sigma_v_r_x);
    noise_v_r_y_ = std::normal_distribution<double>(0, config_.sim_sigma_v_r_y);
    noise_v_r_z_ = std::normal_distribution<double>(0, config_.sim_sigma_v_r_z);

    std::normal_distribution<double> noise_bias_acc_ = std::normal_distribution<double>(0, config_.sigma_b_a);
  }

  // Configure IMU low-pass filter (accelerometer + optional gyro) from ROS params.
  ImuVibrationFilter::Config vf_cfg;
  nh.param("imu_filter/enabled",     vf_cfg.enabled,     vf_cfg.enabled);
  nh.param("imu_filter/filter_gyro", vf_cfg.filter_gyro, vf_cfg.filter_gyro);
  nh.param("imu_filter/imu_rate_hz", vf_cfg.imu_rate_hz, vf_cfg.imu_rate_hz);
  nh.param("imu_filter/cutoff_hz",   vf_cfg.cutoff_hz,   vf_cfg.cutoff_hz);
  imu_vibration_filter_.configure(vf_cfg);
  ROS_INFO_STREAM(kStreamingPrefix << "IMU low-pass filter: enabled=" << vf_cfg.enabled
                                   << " filter_gyro=" << vf_cfg.filter_gyro
                                   << " cutoff=" << vf_cfg.cutoff_hz << "Hz");

  // Nonholonomic-constraint (NHC) vehicle-model config.
  nh.param("nhc/enabled",        nhc_enabled_,        nhc_enabled_);
  nh.param("nhc/sigma_lateral",  nhc_sigma_lateral_,  nhc_sigma_lateral_);
  nh.param("nhc/sigma_vertical", nhc_sigma_vertical_, nhc_sigma_vertical_);
  nh.param("nhc/rate_divider",   nhc_rate_divider_,   nhc_rate_divider_);
  if (nhc_rate_divider_ < 1)
    nhc_rate_divider_ = 1;

  // SUV vs Rover: a vehicle that cannot rotate on itself (Ackermann / car-like,
  // "SUV") gets an extra zero-yaw-rate constraint at standstill; a vehicle that
  // can pivot in place (skid-steer / tracked, "Rover") does not.
  nh.param("nhc/suv_no_inplace_rotation", nhc_suv_no_inplace_rotation_, nhc_suv_no_inplace_rotation_);
  nh.param("nhc/zaru_sigma_yaw_rate",     zaru_sigma_yaw_rate_,         zaru_sigma_yaw_rate_);
  nh.param("nhc/zaru_max_speed",          zaru_max_speed_,              zaru_max_speed_);
  // Heading-hold (yaw ZUPT) as the standstill constraint for SUV vehicles
  // instead of bias-correcting ZARU. See iterateImu / XRioFilter::updateYawHold.
  nh.param("nhc/yaw_hold_enabled",   yaw_hold_enabled_,   yaw_hold_enabled_);
  nh.param("nhc/yaw_hold_sigma_deg", yaw_hold_sigma_deg_, yaw_hold_sigma_deg_);

  // Online yaw-bias estimation from scan-match yaw (toggle, default off).
  std::string sm_yaw_topic = "/odom";
  nh.param("sm_yaw_aiding/enabled",           sm_yaw_aiding_enabled_,           sm_yaw_aiding_enabled_);
  nh.param("sm_yaw_aiding/topic",             sm_yaw_topic,                     sm_yaw_topic);
  nh.param("sm_yaw_aiding/sigma_deg",         sm_yaw_aiding_sigma_deg_,         sm_yaw_aiding_sigma_deg_);
  nh.param("sm_yaw_aiding/min_speed",         sm_yaw_aiding_min_speed_,         sm_yaw_aiding_min_speed_);
  nh.param("sm_yaw_aiding/max_dt",            sm_yaw_aiding_max_dt_,            sm_yaw_aiding_max_dt_);
  nh.param("sm_yaw_aiding/max_rate_diff_deg", sm_yaw_aiding_max_rate_diff_deg_, sm_yaw_aiding_max_rate_diff_deg_);
  if (sm_yaw_aiding_enabled_)
  {
    sub_sm_odom_ = nh.subscribe(sm_yaw_topic, 50, &XRioRos::callbackSmOdom, this);
    ROS_INFO_STREAM(kStreamingPrefix << "Scan-match yaw-bias aiding ENABLED (topic=" << sm_yaw_topic
                                     << ", sigma=" << sm_yaw_aiding_sigma_deg_ << "deg/s, min_speed="
                                     << sm_yaw_aiding_min_speed_ << "m/s). NOTE: needs sigma_b_w_deg/"
                                     << "noise_psd_b_w_deg > 0 to move the bias.");
  }

  // Carry the IMU-bias covariance across drift-covariance resets, so that the
  // published /odom_drift increment includes bias-driven attitude growth rather
  // than angle random walk alone. See XRioFilter::resetDriftCovariance.
  bool drift_cov_carry_bias = true;
  nh.param("drift_cov_carry_bias", drift_cov_carry_bias, drift_cov_carry_bias);
  x_rio_filter_.setDriftCovCarryBias(drift_cov_carry_bias);

  // Gyro noise density [deg/sqrt(s)] per body axis (x, y, z) for the published
  // /odom_drift covariance only; unset keeps noise_psd_w_deg. See
  // XRioFilter::setDriftGyroNoisePsd.
  std::vector<double> drift_psd_w_deg;
  nh.param("drift_noise_psd_w_deg", drift_psd_w_deg, drift_psd_w_deg);
  if (drift_psd_w_deg.size() == 3)
  {
    x_rio_filter_.setDriftGyroNoisePsd(Vector3(angles::from_degrees(drift_psd_w_deg[0]),
                                               angles::from_degrees(drift_psd_w_deg[1]),
                                               angles::from_degrees(drift_psd_w_deg[2])));
    ROS_INFO_STREAM(kStreamingPrefix << "Increment covariance gyro noise density [deg/sqrt(s)]: "
                                     << drift_psd_w_deg[0] << " " << drift_psd_w_deg[1] << " "
                                     << drift_psd_w_deg[2]);
  }
  else if (!drift_psd_w_deg.empty())
    ROS_WARN_STREAM(kStreamingPrefix << "drift_noise_psd_w_deg needs 3 values; ignored.");

  // Filter-consistency logging, off by default (one line per radar update).
  bool log_nis = false;
  nh.param("log_nis", log_nis, log_nis);
  x_rio_filter_.setLogNis(log_nis);

  // Diagnostic toggle: let the divergence-recovery correct attitude (legacy
  // behaviour) instead of velocity-only. Default false (velocity-only). Set true
  // to restore the old attitude-correcting recovery for datasets where the radar
  // carries usable yaw info (e.g. fast continuous driving).
  bool recovery_correct_attitude = false;
  nh.param("recovery_correct_attitude", recovery_correct_attitude, recovery_correct_attitude);
  x_rio_filter_.setRecoveryCorrectAttitude(recovery_correct_attitude);
  ROS_INFO_STREAM(kStreamingPrefix << "Divergence recovery mode: "
                                   << (recovery_correct_attitude ? "attitude+velocity (legacy)" : "velocity-only"));

  // Whether the radar ego-velocity update may correct yaw. Default true (legacy).
  // Set false to let yaw ride on the gyro only (best when the gyro bias is well
  // calibrated; a single forward radar cannot observe yaw and otherwise corrupts
  // it). See XRioFilter::updateRadarEgoVelocity / setRadarCorrectYaw.
  bool radar_correct_yaw = true;
  nh.param("radar_correct_yaw", radar_correct_yaw, radar_correct_yaw);
  x_rio_filter_.setRadarCorrectYaw(radar_correct_yaw);
  ROS_INFO_STREAM(kStreamingPrefix << "Radar yaw correction: "
                                   << (radar_correct_yaw ? "ENABLED" : "DISABLED (yaw from gyro only)"));

  ROS_INFO_STREAM(kStreamingPrefix << "NHC vehicle model: enabled=" << nhc_enabled_
                                   << " sigma_lateral=" << nhc_sigma_lateral_ << "m/s"
                                   << " sigma_vertical=" << nhc_sigma_vertical_ << "m/s"
                                   << " rate=" << (100.0 / nhc_rate_divider_) << "Hz"
                                   << " | SUV no-inplace-rotation=" << nhc_suv_no_inplace_rotation_
                                   << " (zaru_sigma=" << zaru_sigma_yaw_rate_ << "rad/s below "
                                   << zaru_max_speed_ << "m/s)");

  ros::Duration(0.5).sleep();
}

bool XRioRos::init(const ImuDataStamped& imu_data)
{
  imu_init_.emplace_back(imu_data);

  const auto T_init_so_far = (imu_init_.back().time_stamp - imu_init_.front().time_stamp).toSec();
  if (T_init_so_far > config_.T_init)
  {
    initialized_            = x_rio_filter_.init(imu_init_, radar_extrinsics_0_);
    filter_start_stamp_     = x_rio_filter_.getTimestamp();
    filter_start_wall_time_ = ros::WallTime::now();
    initBaro();
  }
  else
  {
    const uint mod = 1.0 / imu_data.dt + 1;
    if (imu_init_.size() % mod == 0)
      ROS_INFO("%s Init progress: %0.2f / %0.2f seconds", kStreamingPrefix.c_str(), T_init_so_far, config_.T_init);
  }
  return initialized_;
}

bool XRioRos::initBaro()
{
  baro_h_0_ = std::accumulate(baro_init_vec_.begin(), baro_init_vec_.end(), 0.0) / baro_init_vec_.size();
  ROS_INFO_STREAM(kStreamingPrefix << "Initialized baro h_0: " << baro_h_0_);
  baro_initialized_ = true;

  return true;
}

void XRioRos::run()
{
  ROS_INFO_STREAM(kStreamingPrefix << "Navigation filter started!");

  ros::WallRate r(1000);
  last_timestamp_pub_ = ros::TIME_MIN;
  while (ros::ok())
  {
    iterate();
    ros::spinOnce();
    r.sleep();
  }
}

void XRioRos::runFromRosbag(const std::string& rosbag_path,
                              const Real bag_start,
                              const Real bag_duration,
                              const Real sleep_ms)
{
  rosbag::Bag source_bag;
  source_bag.open(rosbag_path, rosbag::bagmode::Read);
  std::vector<std::string> topics;
  topics.push_back(config_.topic_imu);
  topics.push_back(config_.topic_baro_altimeter);
  topics.push_back(config_.topic_radar_scan);
  topics.push_back(config_.topic_radar_trigger);

  if (config_.republish_ground_truth)
  {
    topics.push_back(config_.topic_ground_truth_pose);
    topics.push_back(config_.topic_ground_truth_twist);
    topics.push_back(config_.topic_ground_truth_twist_body);
  }

  std::unordered_map<std::string, uint> radar_topic_to_id;
  for (uint id = 0; id < subs_radar_scan_.size(); ++id)
  {
    topics.emplace_back(subs_radar_scan_.at(id).getTopic());
    radar_topic_to_id[subs_radar_scan_.at(id).getTopic()] = id;

    topics.emplace_back(subs_radar_trigger_.at(id).getTopic());
    radar_topic_to_id[subs_radar_trigger_.at(id).getTopic()] = id;
  }

  if (config_.sim_mode)
  {
    topics.push_back(config_.topic_v_r_0);

    if (subs_radar_scan_.size() > 1)
      topics.push_back(config_.topic_v_r_1);
    if (subs_radar_scan_.size() > 2)
      topics.push_back(config_.topic_v_r_2);
  }

  rosbag::View view(source_bag, rosbag::TopicQuery(topics));

  auto first_timestamp = ros::TIME_MIN;

  for (const rosbag::MessageInstance& m : view)
  {
    if (first_timestamp == ros::TIME_MIN)
      first_timestamp = m.getTime();

    if ((m.getTime() - first_timestamp).toSec() < bag_start)
      continue;

    if ((m.getTime() - first_timestamp).toSec() > bag_start + bag_duration)
      break;

    const auto topic = m.getTopic();
    if (topic == config_.topic_imu)
    {
      const auto imu_msg_bag = m.instantiate<sensor_msgs::Imu>();
      if (imu_msg_bag != NULL)
      {
        callbackIMU(imu_msg_bag);
      }
    }
    else if (topic == config_.topic_baro_altimeter)
    {
      const auto baro_msg = m.instantiate<sensor_msgs::FluidPressure>();
      if (baro_msg != NULL)
        callbackBaroAltimter(baro_msg);
    }
    if (topic == config_.topic_ground_truth_pose)
    {
      const auto msg = m.instantiate<geometry_msgs::PoseStamped>();
      if (msg)
        pub_ground_truth_pose_.publish(msg);
    }
    else if (topic == config_.topic_ground_truth_twist)
    {
      const auto msg = m.instantiate<geometry_msgs::TwistStamped>();
      if (msg)
        pub_ground_truth_twist_.publish(msg);
    }
    else if (topic == config_.topic_ground_truth_twist_body)
    {
      const auto msg = m.instantiate<geometry_msgs::TwistStamped>();
      if (msg)
        pub_ground_truth_twist_body_.publish(msg);
    }
    else if (topic == config_.topic_v_r_0)
    {
      const auto msg = m.instantiate<geometry_msgs::TwistStamped>();
      if (msg)
        queue_v_r_sim_.push({0, *msg});
    }
    else if (topic == config_.topic_v_r_1)
    {
      const auto msg = m.instantiate<geometry_msgs::TwistStamped>();
      if (msg)
        queue_v_r_sim_.push({1, *msg});
    }
    else if (topic == config_.topic_v_r_2)
    {
      const auto msg = m.instantiate<geometry_msgs::TwistStamped>();
      if (msg)
        queue_v_r_sim_.push({2, *msg});
    }
    else
    {
      // should be trigger or scan
      const auto radar_scan = m.instantiate<sensor_msgs::PointCloud2>();
      if (radar_scan)
      {
        // check id
        const auto iter_id = radar_topic_to_id.find(topic);

        if (iter_id != radar_topic_to_id.end())
        {
          callbackRadarScan(iter_id->second, radar_scan);
          if (sleep_ms > 0)
            ros::Duration(sleep_ms / 1.0e3).sleep();
        }
      }
      else
      {
        const auto iter_id = radar_topic_to_id.find(topic);

        if (iter_id != radar_topic_to_id.end())
        {
          const auto radar_trigger = m.instantiate<std_msgs::Header>();
          if (radar_trigger)
            callbackRadarTrigger(iter_id->second, radar_trigger);
        }
      }
    }

    iterate();
    ros::spinOnce();
  }

  publish();
  printStats();
}

void XRioRos::iterate()
{
  mutex_.lock();
  iterateBaro();

  // Interleave sensor updates to avoid drifting trigger/scan timestamps too far behind IMU propagation.
  size_t updates = 0;
  while (updates < kMaxSensorInterleavedUpdatesPerIter)
  {
    bool progressed = false;

    if (!queue_imu_.empty())
    {
      const auto t0 = TimingLog::now();
      const double stamp = queue_imu_.front().time_stamp.toSec();
      iterateImu();
      timing_.record("imu", t0, stamp);
      progressed = true;
    }

    if (!queue_radar_trigger_.empty())
    {
      iterateRadarTrigger();
      progressed = true;
    }

    if (!queue_radar_.empty())
    {
      const auto t0 = TimingLog::now();
      const double stamp = queue_radar_.front().second.header.stamp.toSec();
      const long radar_id = queue_radar_.front().first;
      const size_t queued = queue_radar_.size();
      iterateRadarScan();
      // a scan ahead of the filter stays queued and is retried; time only the call that consumes it
      if (queue_radar_.size() < queued)
        timing_.record("radar", t0, stamp, radar_id);
      progressed = true;
    }

    if (!progressed)
      break;

    ++updates;
  }

  iterateRadarSim();
  mutex_.unlock();
}

void XRioRos::callbackSmOdom(const nav_msgs::OdometryConstPtr& msg)
{
  // Derive the scan-match yaw RATE from consecutive SM odometry poses. Runs in
  // the same (single) spin thread as the main loop, so it just stashes the rate
  // for iterateImu to consume under the filter's normal flow.
  const auto& q = msg->pose.pose.orientation;
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  if (sm_yaw_have_prev_)
  {
    const double dt = (msg->header.stamp - sm_prev_stamp_).toSec();
    if (dt > 1e-3 && dt <= sm_yaw_aiding_max_dt_)
    {
      sm_yaw_rate_       = math_helper::wrapToCentered(yaw - sm_prev_yaw_, M_PI) / dt;
      sm_yaw_rate_fresh_ = true;
    }
  }
  sm_prev_yaw_      = yaw;
  sm_prev_stamp_    = msg->header.stamp;
  sm_yaw_have_prev_ = true;
}

void XRioRos::iterateImu()
{
  if (queue_imu_.size() > 0)
  {
    imu_data_ = queue_imu_.front();
    queue_imu_.pop();

    if (body_frame_id_.empty())
      body_frame_id_ = imu_data_.frame_id;

    if (!initialized_)
    {
      init(imu_data_);
    }
    else
    {
      profiler_.start("processIMU");
      if (!x_rio_filter_.propagate(imu_data_))
      {
        ROS_ERROR_STREAM(kStreamingPrefix << "Error during propagation!");
      }
      profiler_.stop("processIMU");

      // Vehicle-model soft constraints, applied at a downsampled rate so they
      // act as soft priors rather than over-counted pseudo-measurements.
      if (++nhc_imu_counter_ >= nhc_rate_divider_)
      {
        nhc_imu_counter_ = 0;

        // NHC: softly pull body lateral/vertical velocity toward zero (a ground
        // vehicle cannot translate sideways/vertically). SOFT — the sigma allows
        // a little real lateral motion so the radar can still correct long-term
        // lateral drift; it only suppresses the gross physically-impossible
        // sideways excursions. Rotation is left free (pure linear constraint).
        if (nhc_enabled_)
          x_rio_filter_.updateNHC(nhc_sigma_lateral_, nhc_sigma_vertical_);

        // SUV (Ackermann / car-like): a vehicle that cannot rotate on itself
        // does not change heading while stopped. Two ways to enforce this:
        //   * heading-hold (yaw_hold_enabled_): latch the yaw at the stop and
        //     softly pin the ATTITUDE yaw to it. Leaves the gyro bias frozen, so
        //     it cannot run away (preferred for a single forward radar where the
        //     bias is not safely observable).
        //   * ZARU (legacy): softly constrain the corrected yaw RATE to zero,
        //     which corrects the gyro bias. Can destabilise the bias here.
        // Disabled entirely for "Rover" vehicles that can pivot in place.
        if (nhc_suv_no_inplace_rotation_)
        {
          const bool stopped = x_rio_filter_.getNavigationSolution().v_n_b.norm() < zaru_max_speed_;
          if (yaw_hold_enabled_)
          {
            if (stopped)
              x_rio_filter_.updateYawHold(angles::from_degrees(yaw_hold_sigma_deg_));
            else
              x_rio_filter_.releaseYawHold();
          }
          else if (stopped)
          {
            x_rio_filter_.updateZARU(imu_data_.w_b_ib, zaru_sigma_yaw_rate_);
          }
        }

        // Online yaw-bias aiding from scan matching (paper feature). Applied
        // while MOVING (SM yaw is meaningless at a standstill) with a fresh SM
        // yaw rate, gated against degenerate scan matches. Needs the gyro-z bias
        // unfrozen (sigma_b_w_deg / noise_psd_b_w_deg > 0) to have any effect.
        if (sm_yaw_aiding_enabled_ && sm_yaw_rate_fresh_)
        {
          sm_yaw_rate_fresh_ = false;
          const double speed     = x_rio_filter_.getNavigationSolution().v_n_b.norm();
          const double gyro_rate = imu_data_.w_b_ib.z() - x_rio_filter_.getBias().gyro.z();
          const double diff_deg  = angles::to_degrees(std::fabs(gyro_rate - sm_yaw_rate_));
          if (speed >= sm_yaw_aiding_min_speed_ && diff_deg <= sm_yaw_aiding_max_rate_diff_deg_)
          {
            x_rio_filter_.updateSmYawRate(imu_data_.w_b_ib, sm_yaw_rate_,
                                          angles::from_degrees(sm_yaw_aiding_sigma_deg_));
            ++sm_yaw_aiding_applied_;
          }
          else
            ++sm_yaw_aiding_rejected_;
          ROS_INFO_STREAM_THROTTLE(20.0, kStreamingPrefix << "sm_yaw_aiding: applied="
                                   << sm_yaw_aiding_applied_ << " rejected=" << sm_yaw_aiding_rejected_
                                   << " b_gz=" << angles::to_degrees(x_rio_filter_.getBias().gyro.z())
                                   << "deg/s sigma_b_gz="
                                   << angles::to_degrees(std::sqrt(std::max(
                                        0.0, x_rio_filter_.getCovarianceMatrix()(
                                               x_rio_filter_.getErrorIdx().bias_gyro + 2,
                                               x_rio_filter_.getErrorIdx().bias_gyro + 2))))
                                   << "deg/s");
        }
      }

      // Surface radar-update starvation: the filter is propagating on IMU alone
      // (no accepted radar ego-velocity update for a while), so position/velocity
      // are drifting uncorrected. This happens when the IMU/filter clock and the
      // radar trigger/scan timestamps fall out of alignment and no clone is
      // created, even though radar data is still arriving.
      if (config_.radar_update && last_radar_update_stamp_ > ros::Time(0.0))
      {
        const Real radar_gap = (imu_data_.time_stamp - last_radar_update_stamp_).toSec();
        if (radar_gap > 1.0)
          ROS_WARN_STREAM_THROTTLE(1.0,
                                   kStreamingPrefix << "No accepted radar velocity update for " << radar_gap
                                                    << "s; propagating on IMU only (drift accumulating).");
      }

      if (1.0 / (imu_data_.time_stamp - last_timestamp_pub_).toSec() < config_.publisher_rate)
      {
        profiler_.start("publishSpinOnce");
        publish();
        last_timestamp_pub_ = imu_data_.time_stamp;
        profiler_.stop("publishSpinOnce");
      }
    }

    // collect angluar rate measurements during the radar scan
    if (!radar_w_queue_.empty() && (radar_w_queue_.back().time_stamp - radar_w_queue_.front().time_stamp).toSec() <
                                       config_.radar_frame_ms / 1.0e3)
      radar_w_queue_.emplace_back(imu_data_);
  }
}
void XRioRos::iterateBaro()
{
  if (!queue_baro_.empty())
  {
    auto baro_temp_msg = queue_baro_.front();
    if (!baro_initialized_)
    {
      baro_init_vec_.emplace_back(baro_altimeter_.calculate_rel_neg_height(baro_temp_msg, baro_h_0_));
      queue_baro_.pop();
    }
    else if (x_rio_filter_.getTimestamp() >= baro_temp_msg.header.stamp)
    {
      queue_baro_.pop();
      if (config_.altimeter_update)
      {
        if (initialized_)
        {
          profiler_.start("baro_altimeter_update");
          const auto h_rel = baro_altimeter_.calculate_rel_neg_height(baro_temp_msg, baro_h_0_);
          x_rio_filter_.updateAltimeter(h_rel, config_.sigma_altimeter);
          profiler_.stop("baro_altimeter_update");
        }
      }
    }
  }
}
void XRioRos::iterateRadarTrigger()
{
  if (!queue_radar_trigger_.empty())
  {
    if (!initialized_ || !config_.radar_update)
    {
      queue_radar_trigger_.pop();
    }
    else
    {
      const auto trigger = queue_radar_trigger_.front();

      const auto radar_trigger_msg            = trigger.second;
      const auto time_diff_filter             = x_rio_filter_.getTimestamp().toSec() - radar_trigger_msg.stamp.toSec();
      const auto radar_trigger_to_clone_delay = 0.5 * config_.radar_frame_ms / 1.0e3;
      const auto max_trigger_lag              = std::max(imu_data_.dt, 4.0 / config_.radar_rate);

      if (std::fabs(time_diff_filter) <= imu_data_.dt / 2)
      {
        ROS_DEBUG_STREAM(kStreamingPrefix << "Received radar trigger with time stamp: " << radar_trigger_msg.stamp
                                          << " start to collect angular velocity measurement.");
        radar_w_queue_.clear();
        radar_w_queue_.emplace_back(imu_data_);

        // catch corner case
        if (radar_trigger_to_clone_delay < imu_data_.dt)
        {
          ROS_DEBUG_STREAM(kStreamingPrefix << "Adding radar clone with trigger time stamp: " << radar_trigger_msg.stamp
                                            << " at filter time " << x_rio_filter_.getTimestamp());
          x_rio_filter_.addRadarStateClone(trigger.first, radar_trigger_msg.stamp);
          queue_radar_trigger_.pop();
        }
      }
      else if (std::fabs(time_diff_filter - radar_trigger_to_clone_delay) < imu_data_.dt)
      {
        // compensate for the radar frame time ("exposure time" of the radar scan) --> center clone on radar scan
        if (radar_w_queue_.empty())
          radar_w_queue_.emplace_back(imu_data_);

        ROS_DEBUG_STREAM(kStreamingPrefix << "Adding radar clone with trigger time stamp: " << radar_trigger_msg.stamp
                                          << " at filter time " << x_rio_filter_.getTimestamp());
        x_rio_filter_.addRadarStateClone(trigger.first, radar_trigger_msg.stamp);
        queue_radar_trigger_.pop();
      }
      else if (time_diff_filter - radar_trigger_to_clone_delay > max_trigger_lag)
      {
        ROS_ERROR_STREAM(kStreamingPrefix << "Radar trigger too old, " << time_diff_filter * 1.0e3
                                          << "ms older than current filter state (limit "
                                          << max_trigger_lag * 1.0e3 << "ms), reject trigger!");
        queue_radar_trigger_.pop();
      }
      else if (time_diff_filter - radar_trigger_to_clone_delay > imu_data_.dt)
      {
        // If we missed the exact alignment window but the trigger is still recent, use it now.
        radar_w_queue_.clear();
        radar_w_queue_.emplace_back(imu_data_);

        ROS_WARN_STREAM_THROTTLE(1.0, kStreamingPrefix << "Late radar trigger alignment ("
                                                        << (time_diff_filter - radar_trigger_to_clone_delay) * 1.0e3
                                                        << "ms), adding clone with delayed timing.");
        x_rio_filter_.addRadarStateClone(trigger.first, radar_trigger_msg.stamp);
        queue_radar_trigger_.pop();
      }
    }
  }
}
void XRioRos::iterateRadarScan()
{
  if (!queue_radar_.empty())
  {
    if (!initialized_ || !config_.radar_update)
    {
      queue_radar_.pop();
    }
    else
    {
      if (queue_radar_.size() > radar_frame_ids_.size())
        ROS_WARN_STREAM_THROTTLE(1.0, kStreamingPrefix << "Radar scan queue backlog: " << queue_radar_.size()
                                                        << " (num radars " << radar_frame_ids_.size() << ").");

      const auto radar_data     = queue_radar_.front();
      const auto radar_data_msg = radar_data.second;
      const auto max_scan_lag   = 4.0 / config_.radar_rate;

      if (radar_frame_ids_.at(radar_data.first).empty())
        radar_frame_ids_.at(radar_data.first) = radar_data_msg.header.frame_id;

      if (x_rio_filter_.getTimestamp().toSec() + config_.radar_frame_ms / 1.0e3 >= radar_data_msg.header.stamp.toSec())
      {
        if (x_rio_filter_.getTimestamp().toSec() - radar_data_msg.header.stamp.toSec() > max_scan_lag)
        {
          ROS_ERROR_STREAM(kStreamingPrefix << "Did not receive a trigger for the radar data. Rejecting!");
          queue_radar_.pop();
        }
        else
        {
          FullRadarCloneState radar_clone_state;
          uint clone_state_id;
          if (x_rio_filter_.getFullRadarState(radar_data.first, radar_clone_state, clone_state_id))
          {
            const auto time_diff_clone =
                radar_data_msg.header.stamp.toSec() - radar_clone_state.trigger_time_stamp.toSec();

            if (time_diff_clone < -20.0e-3)
              queue_radar_.pop();
            else if (time_diff_clone > -20.0e-3 && time_diff_clone < max_scan_lag)
            {
              queue_radar_.pop();

              Vector3 w_mean(0, 0, 0);
              if (radar_w_queue_.empty())
              {
                w_mean = imu_data_.w_b_ib;
                ROS_WARN_STREAM_THROTTLE(
                    1.0, kStreamingPrefix
                             << "No IMU samples collected for radar frame; falling back to current gyro sample.");
              }
              else
              {
                for (const auto& imu : radar_w_queue_) w_mean += imu.w_b_ib;
                w_mean /= radar_w_queue_.size();
              }

              Matrix3 P_r;
              Vector3 v_r;
              profiler_.start("estimate_radar_velocity");

              const Matrix3 C_stab_r = radar_clone_state.nav_sol.getC_n_b() * radar_clone_state.T_b_r.linear();

              pcl::PointCloud<reve::RadarPointCloudType> inlier_radar_scan;
              if (radar_ego_velocity_.estimate(radar_data_msg, v_r, P_r, inlier_radar_scan, C_stab_r))
              {
                profiler_.stop("estimate_radar_velocity");
                profiler_.start("radar_velocity_kf_update");

                if (config_.use_diagonal_noise)
                {
                  P_r = Vector3(P_r(0, 0), P_r(1, 1), P_r(2, 2)).asDiagonal();
                }

                // adaptive threshold --> very low on ZUPTs
                const Real outlier_percentil_radar =
                    (v_r.norm() > 0.05) ? config_.outlier_percentil_radar : config_.outlier_percentil_radar / 100.0;

                bool valid = false;
                if (config_.use_w)
                  valid =
                      x_rio_filter_.updateRadarEgoVelocity(radar_data.first, v_r, P_r, w_mean, outlier_percentil_radar);
                else
                  valid = x_rio_filter_.updateRadarEgoVelocity(
                      radar_data.first, v_r, P_r, Vector3(0, 0, 0), outlier_percentil_radar);
                profiler_.stop("radar_velocity_kf_update");

                if (valid)
                  last_radar_update_stamp_ = x_rio_filter_.getTimestamp();

                sensor_msgs::PointCloud2 inlier_radar_scan_msg;
                pclToPcl2msg(inlier_radar_scan, inlier_radar_scan_msg);
                inlier_radar_scan_msg.header = radar_data_msg.header;

                pubs_radar_scan_inlier_.at(radar_data.first).publish(inlier_radar_scan_msg);

                auto T_n_r = std::shared_ptr<Isometry>(
                    new Isometry(radar_clone_state.nav_sol.getPose() * radar_clone_state.T_b_r));

                radar_inlier_pcls_.at(radar_data.first) = {T_n_r, inlier_radar_scan};

                if (config_.radar_yaw_update)
                {
                  Real yaw_m;
                  sensor_msgs::PointCloud2 yaw_inlier_pcl_msg;
                  bool yaw_estimation_successful = yaw_aiding_manhattan_world_.update(
                      inlier_radar_scan_msg, radar_clone_state, yaw_m, yaw_inlier_pcl_msg);
                  if (yaw_estimation_successful)
                  {
                    bool yaw_inlier = x_rio_filter_.updateYaw(radar_data.first,
                                                              yaw_m,
                                                              angles::from_degrees(config_.sigma_radar_yaw_deg),
                                                              config_.outlier_percentil_radar_yaw);

                    if (yaw_inlier)
                    {
                      pub_radar_yaw_inlier_.publish(yaw_inlier_pcl_msg);
                    }
                  }
                }
              }

              x_rio_filter_.removeClone(clone_state_id);

              // publish combined radar scan --> if id == id_max
              if (radar_data.first == radar_inlier_pcls_.size() - 1)
              {
                pcl::PointCloud<reve::RadarPointCloudType> combined_cloud;
                for (uint k = 0; k < radar_inlier_pcls_.size(); ++k)
                {
                  auto& inlier_cloud = radar_inlier_pcls_.at(k).second;
                  if (inlier_cloud.size() > 0)
                  {
                    std::shared_ptr<RadarClone> radar_clone;

                    const Isometry T_n_r = *radar_inlier_pcls_.at(k).first;
                    const Isometry T_b_r = x_rio_filter_.getNavigationSolution().getPose().inverse() * T_n_r;
                    for (const auto& p : inlier_cloud)
                    {
                      const Vector3 p_r(p.x, p.y, p.z);
                      const Vector3 p_b_now = T_b_r * p_r;

                      reve::RadarPointCloudType p_body = p;
                      p_body.x                         = p_b_now.x();
                      p_body.y                         = p_b_now.y();
                      p_body.z                         = p_b_now.z();
                      combined_cloud.push_back(p_body);
                    }
                  }
                  inlier_cloud.clear();
                }
                sensor_msgs::PointCloud2 combined_cloud_msg;
                pclToPcl2msg(combined_cloud, combined_cloud_msg);
                combined_cloud_msg.header.stamp    = x_rio_filter_.getTimestamp();
                combined_cloud_msg.header.frame_id = body_frame_id_;
                pub_combined_radar_scan_.publish(combined_cloud_msg);
              }
            }
            else
            {
              ROS_DEBUG_STREAM(kStreamingPrefix << "Did not process radar data due to time diff: " << time_diff_clone);
            }
          }
        }
      }
    }
  }
}

void XRioRos::iterateRadarSim()
{
  if (!queue_v_r_sim_.empty())
  {
    if (!initialized_ || !config_.radar_update)
    {
      queue_v_r_sim_.pop();
    }
    else
    {
      const auto v_r_sim     = queue_v_r_sim_.front();
      const auto v_r_sim_mgs = v_r_sim.second;

      if (radar_frame_ids_.at(v_r_sim.first).empty())
        radar_frame_ids_.at(v_r_sim.first) = v_r_sim_mgs.header.frame_id;

      if (x_rio_filter_.getTimestamp().toSec() + config_.radar_frame_ms / 1.0e3 >= v_r_sim_mgs.header.stamp.toSec())
      {
        if (x_rio_filter_.getTimestamp().toSec() - v_r_sim_mgs.header.stamp.toSec() > 1.0 / config_.radar_rate)
        {
          ROS_ERROR_STREAM(kStreamingPrefix << "Did not received a trigger for the radar data. Rejecting!");
          queue_v_r_sim_.pop();
        }
        else
        {
          FullRadarCloneState radar_clone_state;
          uint clone_state_id;
          if (x_rio_filter_.getFullRadarState(v_r_sim.first, radar_clone_state, clone_state_id))
          {
            const auto time_diff_clone =
                v_r_sim_mgs.header.stamp.toSec() - radar_clone_state.trigger_time_stamp.toSec();

            if (time_diff_clone < -20.0e-3)
              queue_v_r_sim_.pop();
            else if (time_diff_clone > -20.0e-3 && time_diff_clone < 1.0 / config_.radar_rate)
            {
              queue_v_r_sim_.pop();

              Vector3 w_mean(0, 0, 0);
              if (radar_w_queue_.empty())
              {
                w_mean = imu_data_.w_b_ib;
                ROS_WARN_STREAM_THROTTLE(
                    1.0, kStreamingPrefix
                             << "No IMU samples collected for simulated radar frame; using current gyro sample.");
              }
              else
              {
                for (const auto& imu : radar_w_queue_) w_mean += imu.w_b_ib;
                w_mean /= radar_w_queue_.size();
              }

              Vector3 v_r(v_r_sim_mgs.twist.linear.x, v_r_sim_mgs.twist.linear.y, v_r_sim_mgs.twist.linear.z);
              if (config_.generate_radar_noise)
                v_r += Vector3(noise_v_r_x_(noise_gen_), noise_v_r_y_(noise_gen_), noise_v_r_z_(noise_gen_));

              const Vector3 sigma_r = Vector3(config_.sim_sigma_v_r_x + config_.sigma_offset_radar_x,
                                              config_.sim_sigma_v_r_y + config_.sigma_offset_radar_y,
                                              config_.sim_sigma_v_r_z + config_.sigma_offset_radar_z)
                                          .array()
                                          .square();
              const Matrix3 P_r = sigma_r.asDiagonal();

              profiler_.start("radar_velocity_kf_update");

              bool valid = false;
              if (config_.use_w)
                valid = x_rio_filter_.updateRadarEgoVelocity(
                    v_r_sim.first, v_r, P_r, w_mean, config_.outlier_percentil_radar);
              else
                valid = x_rio_filter_.updateRadarEgoVelocity(
                    v_r_sim.first, v_r, P_r, Vector3(0, 0, 0), config_.outlier_percentil_radar);
              x_rio_filter_.removeClone(clone_state_id);
              profiler_.stop("radar_velocity_kf_update");
            }
          }
        }
      }
    }
  }
}

void XRioRos::reconfigureCallback(x_rio::XRioConfig& config, uint32_t level)
{
  x_rio_filter_.configure(config);
  radar_ego_velocity_.configure(config);
  yaw_aiding_manhattan_world_.configure(config);
  config_ = config;
}

void XRioRos::callbackIMU(const sensor_msgs::ImuConstPtr& imu_msg)
{
  mutex_.lock();
  Real dt = 2.4e-3;
  if (std::fabs(last_imu_.dt) > 1.0e-6)
    dt = (imu_msg->header.stamp - last_imu_.time_stamp).toSec();

  if (dt < 0)
  {
    ROS_ERROR_STREAM(kStreamingPrefix << "Got negative imu dt, skip measurement!");
  }
  else
  {
    if (dt > 50.0e-3)
    {
      ROS_ERROR_STREAM(kStreamingPrefix << "Too large IMU dt: " << dt << " limit to 50ms!");
      dt = 50.0e-3;

      // IMU timestamp jumps make queued radar measurements stale relative to filter time.
      const size_t dropped_scans = queue_radar_.size();
      const size_t dropped_triggers = queue_radar_trigger_.size();
      while (!queue_radar_.empty()) queue_radar_.pop();
      while (!queue_radar_trigger_.empty()) queue_radar_trigger_.pop();
      radar_w_queue_.clear();

      if (dropped_scans > 0 || dropped_triggers > 0)
      {
        ROS_WARN_STREAM(kStreamingPrefix << "Cleared stale radar backlog after IMU dt jump: "
                                         << dropped_scans << " scans, " << dropped_triggers << " triggers.");
      }
    }

    // Keep IMU propagation alive even across occasional timestamp jumps by clamping dt.
    last_imu_ = ImuDataStamped(imu_msg, dt);

    if (config_.sim_mode && config_.generate_imu_noise)
    {
      last_imu_.a_b_ib +=
          Vector3(noise_acc_(noise_gen_), noise_acc_(noise_gen_), noise_acc_(noise_gen_)) + sim_acc_offset_;
      last_imu_.w_b_ib += Vector3(noise_gyro_(noise_gen_), noise_gyro_(noise_gen_), noise_gyro_(noise_gen_));
    }

    last_imu_ = imu_vibration_filter_.process(last_imu_);
    queue_imu_.push(last_imu_);
  }
  mutex_.unlock();
}

void XRioRos::callbackBaroAltimter(const sensor_msgs::FluidPressureConstPtr& baro_msg)
{
  mutex_.lock();
  queue_baro_.push(*baro_msg);
  mutex_.unlock();
}

void XRioRos::callbackRadarScan(const uint id, const sensor_msgs::PointCloud2ConstPtr& radar_msg)
{
  mutex_.lock();
  queue_radar_.push({id, *radar_msg});

  size_t dropped_resync_scans = 0;
  size_t dropped_resync_triggers = 0;
  if (queue_radar_.size() > kRadarQueueResyncThreshold)
  {
    while (queue_radar_.size() > kRadarQueueResyncKeep)
    {
      queue_radar_.pop();
      ++dropped_resync_scans;
    }
    while (queue_radar_trigger_.size() > kRadarQueueResyncKeep)
    {
      queue_radar_trigger_.pop();
      ++dropped_resync_triggers;
    }
    ROS_WARN_STREAM_THROTTLE(1.0,
                             kStreamingPrefix << "Resynced radar backlog after overload: dropped "
                                              << dropped_resync_scans << " scans and " << dropped_resync_triggers
                                              << " triggers (keep " << kRadarQueueResyncKeep << ").");
  }

  size_t dropped = 0;
  while (queue_radar_.size() > kMaxRadarScanQueueSize)
  {
    queue_radar_.pop();
    ++dropped;
  }
  if (dropped > 0)
  {
    ROS_WARN_STREAM_THROTTLE(1.0, kStreamingPrefix << "Dropped " << dropped
                                                    << " stale radar scans due to backlog (queue cap "
                                                    << kMaxRadarScanQueueSize << ").");
  }
  mutex_.unlock();
}

void XRioRos::callbackRadarTrigger(const uint id, const std_msgs::HeaderConstPtr& trigger_msg)
{
  mutex_.lock();
  queue_radar_trigger_.push({id, *trigger_msg});

  size_t dropped_resync_scans = 0;
  size_t dropped_resync_triggers = 0;
  if (queue_radar_trigger_.size() > kRadarQueueResyncThreshold)
  {
    while (queue_radar_trigger_.size() > kRadarQueueResyncKeep)
    {
      queue_radar_trigger_.pop();
      ++dropped_resync_triggers;
    }
    while (queue_radar_.size() > kRadarQueueResyncKeep)
    {
      queue_radar_.pop();
      ++dropped_resync_scans;
    }
    ROS_WARN_STREAM_THROTTLE(1.0,
                             kStreamingPrefix << "Resynced trigger backlog after overload: dropped "
                                              << dropped_resync_triggers << " triggers and "
                                              << dropped_resync_scans << " scans (keep "
                                              << kRadarQueueResyncKeep << ").");
  }

  size_t dropped = 0;
  while (queue_radar_trigger_.size() > kMaxRadarTriggerQueueSize)
  {
    queue_radar_trigger_.pop();
    ++dropped;
  }
  if (dropped > 0)
  {
    ROS_WARN_STREAM_THROTTLE(1.0, kStreamingPrefix << "Dropped " << dropped
                                                    << " stale radar triggers due to backlog (queue cap "
                                                    << kMaxRadarTriggerQueueSize << ").");
  }
  mutex_.unlock();
}

void XRioRos::publish()
{
  const NavigationSolution nav_sol = x_rio_filter_.getNavigationSolution();
  const Isometry pose_ros          = nav_sol.getPoseRos();
  const Matrix covariance          = x_rio_filter_.getCovarianceMatrix();
  const auto state_idx             = x_rio_filter_.getErrorIdx();

  // pose
  geometry_msgs::PoseStamped pose_stamped;
  pose_stamped.header.stamp    = x_rio_filter_.getTimestamp();
  pose_stamped.header.frame_id = config_.frame_id;
  pose_stamped.pose            = tf2::toMsg(pose_ros);
  pub_pose_.publish(pose_stamped);

  // twist
  geometry_msgs::TwistStamped twist_stamped;
  twist_stamped.header = pose_stamped.header;
  tf2::toMsg(nav_sol.getVelocityRos(), twist_stamped.twist.linear);
  tf2::toMsg(pose_ros.linear() * (imu_data_.w_b_ib - x_rio_filter_.getBias().gyro), twist_stamped.twist.angular);
  pub_twist_.publish(twist_stamped);

  // odom
  nav_msgs::Odometry odom;
  odom.header                 = pose_stamped.header;
  odom.child_frame_id         = body_frame_id_;
  odom.pose.pose              = pose_stamped.pose;
  // Fill full 6x6 pose covariance: [position(0-2), attitude(6-8)] -> [row 0-2, row 3-5]
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      // position-position block (top-left 3x3)
      odom.pose.covariance[i * 6 + j]             = covariance(state_idx.position + i, state_idx.position + j);
      // attitude-attitude block (bottom-right 3x3)
      odom.pose.covariance[(i + 3) * 6 + (j + 3)] = covariance(state_idx.attitude + i, state_idx.attitude + j);
      // position-attitude cross-covariance (top-right 3x3)
      odom.pose.covariance[i * 6 + (j + 3)]       = covariance(state_idx.position + i, state_idx.attitude + j);
      // attitude-position cross-covariance (bottom-left 3x3)
      odom.pose.covariance[(i + 3) * 6 + j]       = covariance(state_idx.attitude + i, state_idx.position + j);
    }
  }
  odom.twist.twist            = twist_stamped.twist;
  // Fill full 3x3 velocity covariance in the twist covariance (top-left block)
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      odom.twist.covariance[i * 6 + j] = covariance(state_idx.velocity + i, state_idx.velocity + j);
    }
  }
  pub_odometry_.publish(odom);

  // Drift odometry: identical pose, process-noise-only covariance.
  {
    const Matrix drift = x_rio_filter_.getDriftCovariance();
    nav_msgs::Odometry odom_drift = odom;
    odom_drift.pose.covariance.fill(0.0);
    if (drift.rows() > static_cast<int>(state_idx.attitude) + 2) {
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          odom_drift.pose.covariance[i * 6 + j] = drift(state_idx.position + i, state_idx.position + j);
          odom_drift.pose.covariance[(i + 3) * 6 + (j + 3)] = drift(state_idx.attitude + i, state_idx.attitude + j);
          odom_drift.pose.covariance[i * 6 + (j + 3)] = drift(state_idx.position + i, state_idx.attitude + j);
          odom_drift.pose.covariance[(i + 3) * 6 + j] = drift(state_idx.attitude + i, state_idx.position + j);
        }
      }
    }
    pub_odometry_drift_.publish(odom_drift);
    // The published value describes the interval that just ended.
    x_rio_filter_.resetDriftCovariance();
  }

  // pose path (capped to a sliding window to prevent unbounded message growth)
  pose_path_.poses.emplace_back(pose_stamped);
  constexpr std::size_t kMaxPathPoses = 5000;
  if (pose_path_.poses.size() > kMaxPathPoses)
    pose_path_.poses.erase(pose_path_.poses.begin(),
                           pose_path_.poses.begin() +
                           static_cast<std::ptrdiff_t>(pose_path_.poses.size() - kMaxPathPoses));
  if ((x_rio_filter_.getTimestamp() - last_timestamp_pose_pub_).toSec() > 1.0 / config_.pose_path_publisher_rate)
  {
    pose_path_.header = pose_stamped.header;
    pub_pose_path_.publish(pose_path_);
    last_timestamp_pose_pub_ = x_rio_filter_.getTimestamp();
  }

  // covariance
  pub_cov_.publish(msg_conversion::toCovMsg(x_rio_filter_, config_.frame_id));

  // filter state
  pub_nom_.publish(msg_conversion::toStateMsg(x_rio_filter_, config_.frame_id));

  // tf global -> body
  geometry_msgs::TransformStamped T_global_body;
  T_global_body                = tf2::eigenToTransform(pose_ros);
  T_global_body.header         = pose_stamped.header;
  T_global_body.child_frame_id = body_frame_id_;
  tf_broadcaster_.sendTransform(T_global_body);

  // tf body -> radar
  for (uint k = 0; k < radar_frame_ids_.size(); ++k)
  {
    if (radar_frame_ids_.at(k).size() > 0)
    {
      geometry_msgs::TransformStamped T_body_radar;
      T_body_radar                 = tf2::eigenToTransform(x_rio_filter_.getTbr(k));
      T_body_radar.header.stamp    = x_rio_filter_.getTimestamp();
      T_body_radar.header.frame_id = body_frame_id_;
      T_body_radar.child_frame_id  = radar_frame_ids_.at(k);
      tf_broadcaster_.sendTransform(T_body_radar);
    }
  }

  // Bias-corrected IMU message with EKF-estimated covariance
  // The bias is subtracted from both accelerometer and gyroscope raw measurements.
  // The covariance fields reflect the EKF's uncertainty on the bias estimates,
  // which propagates directly to the corrected measurement uncertainty.
  sensor_msgs::Imu imu_xrio_msg;
  imu_xrio_msg.header.stamp    = imu_data_.time_stamp;
  imu_xrio_msg.header.frame_id = imu_data_.frame_id;
  const Vector3 a_corr = imu_data_.a_b_ib - x_rio_filter_.getBias().acc;
  const Vector3 w_corr = imu_data_.w_b_ib - x_rio_filter_.getBias().gyro;
  tf2::toMsg(a_corr, imu_xrio_msg.linear_acceleration);
  tf2::toMsg(w_corr, imu_xrio_msg.angular_velocity);
  imu_xrio_msg.orientation = pose_stamped.pose.orientation;
  for (int ii = 0; ii < 3; ++ii)
  {
    for (int jj = 0; jj < 3; ++jj)
    {
      imu_xrio_msg.angular_velocity_covariance[ii * 3 + jj]    = covariance(state_idx.bias_gyro + ii, state_idx.bias_gyro + jj);
      imu_xrio_msg.linear_acceleration_covariance[ii * 3 + jj] = covariance(state_idx.bias_acc  + ii, state_idx.bias_acc  + jj);
      imu_xrio_msg.orientation_covariance[ii * 3 + jj]         = covariance(state_idx.attitude  + ii, state_idx.attitude  + jj);
    }
  }
  pub_imu_xrio_.publish(imu_xrio_msg);
}
void XRioRos::printStats()
{
  const auto dataset_length  = (x_rio_filter_.getTimestamp() - filter_start_stamp_).toSec();
  const auto processing_time = (ros::WallTime::now() - filter_start_wall_time_).toSec();
  ROS_INFO_STREAM(kStreamingPrefix << "Analysis");

  std::cout << "Detailed runtimes:\n" << profiler_.toString() << std::endl;

  std::cout << "Runtime" << std::endl;
  printf("  Took %0.2fs to process %0.2fs --> %0.2f x realtime\n",
         processing_time,
         dataset_length,
         dataset_length / processing_time);

  printf("  Pure processing took %0.2fs --> %0.2f x realtime\n",
         profiler_.getTotalRuntime(),
         dataset_length / profiler_.getTotalRuntime());

  Real trajectory_length = 0.0;
  const uint step        = 50;
  for (uint k = 0; k < pose_path_.poses.size() - 2 * step - 1; k += step)
  {
    const auto p_0 = pose_path_.poses.at(k).pose.position;
    const auto p_1 = pose_path_.poses.at(k + step).pose.position;
    trajectory_length += Vector3(p_0.x - p_1.x, p_0.y - p_1.y, p_0.z - p_1.z).norm();
  }

  const auto idx = x_rio_filter_.getErrorIdx();
  const Matrix C = x_rio_filter_.getCovarianceMatrix();

  const Vector3 p_final   = x_rio_filter_.getNavigationSolution().getPosition_n_b();
  const Vector3 att_final = x_rio_filter_.getNavigationSolution().getEuler_n_b().to_degrees();

  const Vector3 p_0(pose_path_.poses.front().pose.position.x,
                    pose_path_.poses.front().pose.position.y,
                    pose_path_.poses.front().pose.position.z);

  const Quaternion q_0(pose_path_.poses.front().pose.orientation.w,
                       pose_path_.poses.front().pose.orientation.x,
                       pose_path_.poses.front().pose.orientation.y,
                       pose_path_.poses.front().pose.orientation.z);

  const Quaternion q_final_err = q_0.inverse() * x_rio_filter_.getNavigationSolution().getQuaternion_n_b();
  NavigationSolution q_err_tmp;
  q_err_tmp.setQuaternion(q_final_err);

  const Vector3 p_error = p_final - p_0;

  // clang-format off
  std::cout << "Evaluation (assuming the start and end pose are equal:" << std::endl;
  printf("  Trajectory length: %0.2fm\n", trajectory_length);
  printf("  Final pose: %0.2f m, %0.2f m, %0.2f m, %0.2f deg, %0.2f deg, %0.2f deg\n",
           p_final.x(), p_final.y(), p_final.z(),att_final.x(), att_final.y(), att_final.z());

  printf("  Final 3-Sigma Position: %0.2fm, %0.2fm, %0.2fm\n",
           3 * std::sqrt(C(idx.position, idx.position)),
           3 * std::sqrt(C(idx.position + 1, idx.position + 1)),
           3 * std::sqrt(C(idx.position + 2, idx.position + 2)));

  printf("  Position Error 3D: %0.2f m, %0.2f m, %0.2f m -> %0.2f m -> %0.2f percent\n",
           p_error.x(), p_error.y(), p_error.z(), p_error.norm(), p_error.norm() / trajectory_length * 100.0);

  printf("  Position Error 2D: %0.2f m, %0.2f m -> %0.2f m -> %0.2f percent\n",
           p_error.x(), p_error.y(), p_error.head(2).norm(), p_error.head(2).norm() / trajectory_length * 100.0);

  printf("  Final 3-Sigma Yaw: %0.2fdeg\n",
         3 * angles::to_degrees(std::sqrt(C(idx.attitude + 2, idx.attitude + 2))));

  printf("  Attitude Error: %0.2fdeg\n\n", config_.yaw_0_deg - att_final.z());
  // clang-format on
}
