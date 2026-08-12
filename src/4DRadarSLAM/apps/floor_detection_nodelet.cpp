// SPDX-License-Identifier: BSD-2-Clause
// a simple nodelet for floor detection
// Source: https://github.com/Wayne-DWA/RIV-SLAM/blob/main/radar_graph_slam/apps/floor_detection_nodelet.cpp
// Modified: floor-filtered output preserves ALL original PointCloud2 fields
// (including PointXYZICov covariances and doppler) by applying the RANSAC-derived
// plane mask to the raw sensor_msgs::PointCloud2 via pcl::PCLPointCloud2 extraction,
// rather than converting through pcl::PointXYZI which drops custom fields.

#include <memory>
#include <iostream>
#include <numeric>

#include <boost/optional.hpp>

#include <ros/ros.h>
#include <ros/time.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <std_msgs/Time.h>
#include <sensor_msgs/PointCloud2.h>
#include <radar_graph_slam/FloorCoeffs.h>

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <pcl/common/transforms.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/filters/impl/plane_clipper3D.hpp>
#include <pcl/filters/extract_indices.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_plane.h>
#include <visualization_msgs/Marker.h>

namespace radar_graph_slam {

class FloorDetectionNodelet : public nodelet::Nodelet {
public:
  // PointXYZI is used ONLY for internal RANSAC floor detection.
  // All output clouds are published via the field-preserving pcl::PCLPointCloud2
  // path so that downstream nodelets (scan_matching_odometry) receive the full
  // PointXYZICov cloud (including doppler and per-point covariances).
  typedef pcl::PointXYZI PointT;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  FloorDetectionNodelet() {}
  virtual ~FloorDetectionNodelet() {}

  virtual void onInit() {
    NODELET_DEBUG("initializing floor_detection_nodelet...");
    nh = getNodeHandle();
    private_nh = getPrivateNodeHandle();

    initialize_params();

    points_sub = nh.subscribe("/filtered_points", 256,
                              &FloorDetectionNodelet::cloud_callback, this);
    floor_pub =
        nh.advertise<radar_graph_slam::FloorCoeffs>("/floor_detection/floor_coeffs", 32);
    read_until_pub = nh.advertise<std_msgs::Header>("/floor_detection/read_until", 32);
    floor_filtered_pub =
        nh.advertise<sensor_msgs::PointCloud2>("/floor_detection/floor_filtered_points", 32);
    floor_points_pub =
        nh.advertise<sensor_msgs::PointCloud2>("/floor_detection/floor_points", 32);
    // Field-preserved output: same PointCloud2 fields as /filtered_points, floor removed
    filtered_under_ground_points_pub =
        nh.advertise<sensor_msgs::PointCloud2>("/underfloor_filtered_points", 32);
    pub_ground_marker =
        nh.advertise<visualization_msgs::Marker>("/ground_marker", 1);
  }

private:
  void initialize_params() {
    tilt_deg           = private_nh.param<double>("tilt_deg", 0.0);
    sensor_height      = private_nh.param<double>("sensor_height", 2.0);
    height_clip_range  = private_nh.param<double>("height_clip_range", 1.0);
    floor_pts_thresh   = private_nh.param<int>("floor_pts_thresh", 50);
    floor_normal_thresh= private_nh.param<double>("floor_normal_thresh", 10.0);
    use_normal_filtering = private_nh.param<bool>("use_normal_filtering", true);
    normal_filter_thresh = private_nh.param<double>("normal_filter_thresh", 20.0);
    floor_tolerance    = private_nh.param<double>("floor_tolerance", 0.1);
    points_topic       = private_nh.param<std::string>("points_topic", "/velodyne_points");

    ground_initialized = false;
    prev_coeffs.coeffs.resize(4);
    prev_coeffs.coeffs[0] = 0.0f;
    prev_coeffs.coeffs[1] = 0.0f;
    prev_coeffs.coeffs[2] = 1.0f;   // default: horizontal floor (normal = +Z)
    prev_coeffs.coeffs[3] = -(sensor_height - height_clip_range);
  }

  /**
   * @brief callback for point clouds
   * @param cloud_msg  raw PointCloud2 (may contain custom fields e.g. PointXYZICov)
   */
  void cloud_callback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
    // ── 1. Convert to PointXYZI for RANSAC floor detection ────────────────
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*cloud_msg, *cloud);

    if (cloud->empty()) {
      // Pass through unchanged so downstream stays in sync
      filtered_under_ground_points_pub.publish(*cloud_msg);
      return;
    }

    // ── 2. Detect floor plane (RANSAC on PointXYZI copy) ────────
    boost::optional<Eigen::Vector4f> floor = detect(cloud);

    radar_graph_slam::FloorCoeffs coeffs;
    coeffs.header = cloud_msg->header;
    if (floor) {
      coeffs.coeffs.resize(4);
      for (int i = 0; i < 4; i++) coeffs.coeffs[i] = (*floor)[i];
      prev_coeffs = coeffs;
      floor_pub.publish(coeffs);
      ground_initialized = true;
    } else {
      if (ground_initialized) {
        floor_pub.publish(prev_coeffs);
        ROS_DEBUG_STREAM("No floor detected, using previous floor coefficients");
      } else {
        // No floor detected yet: pass cloud through unchanged to avoid starving
        // the scan_matching_odometry nodelet of points on startup.
        floor_pub.publish(prev_coeffs);
        ROS_DEBUG_STREAM_THROTTLE(2.0, "No floor detected yet, passing cloud through");
        filtered_under_ground_points_pub.publish(*cloud_msg);
        publish_read_until(cloud_msg);
        return;
      }
    }

    // ── 3. Apply floor plane mask to ORIGINAL cloud (preserving all fields) ─
    //
    // Use pcl::PointXYZ (parsed from original) only for geometric plane-clip to
    // obtain the keep-indices, then apply those indices to the raw PCLPointCloud2
    // so ALL original fields (doppler, cov_xx/yy/zz, …) are retained.
    //
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *cloud_xyz);

    Eigen::Vector4f plane(prev_coeffs.coeffs[0], prev_coeffs.coeffs[1],
                          prev_coeffs.coeffs[2],
                          prev_coeffs.coeffs[3] + static_cast<float>(floor_tolerance));

    pcl::PointIndices::Ptr keep_indices = plane_clip_indices(cloud_xyz, plane,
                                                             /*negative=*/false);

    // Safety: if floor removal would leave too few points, pass cloud through
    if (keep_indices->indices.empty() ||
        static_cast<int>(keep_indices->indices.size()) < floor_pts_thresh) {
      ROS_WARN_THROTTLE(5.0,
        "[FloorDetection] Floor removal left too few points (%zu / min %d), "
        "passing cloud through unchanged.",
        keep_indices->indices.size(), floor_pts_thresh);
      filtered_under_ground_points_pub.publish(*cloud_msg);
      publish_read_until(cloud_msg);
      return;
    }

    // Extract from original PCLPointCloud2 (all fields preserved)
    pcl::PCLPointCloud2::Ptr original_pc2(new pcl::PCLPointCloud2);
    pcl_conversions::toPCL(*cloud_msg, *original_pc2);

    pcl::PCLPointCloud2::Ptr filtered_pc2(new pcl::PCLPointCloud2);
    pcl::ExtractIndices<pcl::PCLPointCloud2> extractor;
    extractor.setInputCloud(original_pc2);
    extractor.setIndices(keep_indices);
    extractor.setNegative(false);
    extractor.filter(*filtered_pc2);

    sensor_msgs::PointCloud2 output_msg;
    pcl_conversions::fromPCL(*filtered_pc2, output_msg);
    output_msg.header = cloud_msg->header;  // ensure stamp / frame_id are preserved
    filtered_under_ground_points_pub.publish(output_msg);

    // ── 4. Publish read_until for offline bag playback ────────────────────
    publish_read_until(cloud_msg);
  }

  void publish_read_until(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
    std_msgs::HeaderPtr read_until(new std_msgs::Header());
    read_until->frame_id = points_topic;
    read_until->stamp = cloud_msg->header.stamp + ros::Duration(1, 0);
    read_until_pub.publish(read_until);
    read_until->frame_id = "/filtered_points";
    read_until_pub.publish(read_until);
  }

  /**
   * @brief detect the floor plane from a PointXYZI cloud via RANSAC
   */
  boost::optional<Eigen::Vector4f> detect(const pcl::PointCloud<PointT>::Ptr& cloud) const {
    Eigen::Matrix4f tilt_matrix = Eigen::Matrix4f::Identity();
    tilt_matrix.topLeftCorner(3, 3) =
        Eigen::AngleAxisf(tilt_deg * M_PI / 180.0f, Eigen::Vector3f::UnitY())
            .toRotationMatrix();

    pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>);
    pcl::transformPointCloud(*cloud, *filtered, tilt_matrix);
    filtered = plane_clip(filtered,
                          Eigen::Vector4f(0.0f, 0.0f, 1.0f,
                                          static_cast<float>(sensor_height + height_clip_range)),
                          false);
    filtered = plane_clip(filtered,
                          Eigen::Vector4f(0.0f, 0.0f, 1.0f,
                                          static_cast<float>(sensor_height - height_clip_range)),
                          true);

    if (use_normal_filtering) {
      filtered = normal_filtering(filtered);
    }
    pcl::transformPointCloud(*filtered, *filtered,
                             static_cast<Eigen::Matrix4f>(tilt_matrix.inverse()));

    if (floor_filtered_pub.getNumSubscribers()) {
      filtered->header = cloud->header;
      floor_filtered_pub.publish(*filtered);
    }

    if (static_cast<int>(filtered->size()) < floor_pts_thresh) {
      return boost::none;
    }

    pcl::SampleConsensusModelPlane<PointT>::Ptr model_p(
        new pcl::SampleConsensusModelPlane<PointT>(filtered));
    pcl::RandomSampleConsensus<PointT> ransac(model_p);
    ransac.setDistanceThreshold(0.06);
    ransac.computeModel();

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    ransac.getInliers(inliers->indices);

    if (static_cast<int>(inliers->indices.size()) < floor_pts_thresh) {
      return boost::none;
    }

    Eigen::Vector4f reference = tilt_matrix.inverse() * Eigen::Vector4f::UnitZ();
    Eigen::VectorXf coeffs;
    ransac.getModelCoefficients(coeffs);

    double dot = coeffs.head<3>().dot(reference.head<3>());
    if (std::abs(dot) < std::cos(floor_normal_thresh * M_PI / 180.0)) {
      ROS_ERROR_STREAM("Detected floor is not horizontal: "
                       << std::acos(dot) * 180.0 / M_PI << " deg");
      return boost::none;
    }
    if (coeffs.head<3>().dot(Eigen::Vector3f::UnitZ()) < 0.0f) {
      coeffs *= -1.0f;
    }

    // Publish inlier cloud for visualisation
    pcl::PointCloud<PointT>::Ptr inlier_cloud(new pcl::PointCloud<PointT>);
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(filtered);
    extract.setIndices(inliers);
    extract.filter(*inlier_cloud);
    inlier_cloud->header = cloud->header;
    floor_points_pub.publish(*inlier_cloud);

    // Ground plane marker
    if (pub_ground_marker.getNumSubscribers()) {
      sensor_msgs::PointCloud2 _cloud_msg;
      pcl::toROSMsg(*cloud, _cloud_msg);
      visualization_msgs::Marker ground_marker;
      ground_marker.header = _cloud_msg.header;
      ground_marker.ns = "ground_plane";
      ground_marker.id = 0;
      ground_marker.type = visualization_msgs::Marker::CUBE;
      ground_marker.action = visualization_msgs::Marker::ADD;
      ground_marker.pose.position.x = 6;
      ground_marker.pose.position.y = 0;
      ground_marker.pose.position.z = -coeffs[3];
      ground_marker.pose.orientation.x = coeffs[0];
      ground_marker.pose.orientation.y = coeffs[1];
      ground_marker.pose.orientation.z = coeffs[2];
      ground_marker.pose.orientation.w = 0.0;
      ground_marker.scale.x = 10;
      ground_marker.scale.y = 5;
      ground_marker.scale.z = 0.1;
      ground_marker.color.a = 0.5;
      ground_marker.color.r = 0.0;
      ground_marker.color.g = 1.0;
      ground_marker.color.b = 0.0;
      pub_ground_marker.publish(ground_marker);
    }

    return Eigen::Vector4f(coeffs);
  }

  /**
   * @brief clip a PointXYZI cloud, returning a new filtered cloud
   */
  pcl::PointCloud<PointT>::Ptr plane_clip(const pcl::PointCloud<PointT>::Ptr& src_cloud,
                                          const Eigen::Vector4f& plane,
                                          bool negative) const {
    pcl::PlaneClipper3D<PointT> clipper(plane);
    pcl::PointIndices::Ptr indices(new pcl::PointIndices);
    clipper.clipPointCloud3D(*src_cloud, indices->indices);

    pcl::PointCloud<PointT>::Ptr dst_cloud(new pcl::PointCloud<PointT>);
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(src_cloud);
    extract.setIndices(indices);
    extract.setNegative(negative);
    extract.filter(*dst_cloud);
    return dst_cloud;
  }

  /**
   * @brief Return indices of points kept after plane clipping (PointXYZ version).
   *        Used to apply the floor mask back onto the original full-field cloud.
   * @param src_cloud  XYZ-only view of the cloud (for geometric clipping only)
   * @param plane      plane equation [nx, ny, nz, d]
   * @param negative   if false, return points on the positive side (above floor)
   */
  pcl::PointIndices::Ptr plane_clip_indices(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr& src_cloud,
      const Eigen::Vector4f& plane, bool negative) const {
    pcl::PlaneClipper3D<pcl::PointXYZ> clipper(plane);
    pcl::PointIndices::Ptr clip_indices(new pcl::PointIndices);
    clipper.clipPointCloud3D(*src_cloud, clip_indices->indices);

    if (!negative) {
      return clip_indices;  // positive side = above floor = points to keep
    }

    // Build complement: indices NOT returned by the clipper
    std::set<int> clip_set(clip_indices->indices.begin(), clip_indices->indices.end());
    pcl::PointIndices::Ptr complement(new pcl::PointIndices);
    complement->indices.reserve(src_cloud->size() - clip_set.size());
    for (int i = 0; i < static_cast<int>(src_cloud->size()); ++i) {
      if (clip_set.find(i) == clip_set.end()) {
        complement->indices.push_back(i);
      }
    }
    return complement;
  }

  /**
   * @brief filter points with non-vertical normals (used before RANSAC)
   */
  pcl::PointCloud<PointT>::Ptr normal_filtering(
      const pcl::PointCloud<PointT>::Ptr& cloud) const {
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    ne.setSearchMethod(tree);
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    ne.setKSearch(10);
    ne.setViewPoint(0.0f, 0.0f, sensor_height);
    ne.compute(*normals);

    pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>);
    filtered->reserve(cloud->size());
    for (int i = 0; i < static_cast<int>(cloud->size()); i++) {
      float dot = normals->at(i)
                      .getNormalVector3fMap()
                      .normalized()
                      .dot(Eigen::Vector3f::UnitZ());
      if (std::abs(dot) > std::cos(normal_filter_thresh * M_PI / 180.0)) {
        filtered->push_back(cloud->at(i));
      }
    }
    filtered->width = filtered->size();
    filtered->height = 1;
    filtered->is_dense = false;
    return filtered;
  }

private:
  ros::NodeHandle nh;
  ros::NodeHandle private_nh;

  ros::Subscriber points_sub;
  ros::Publisher floor_pub;
  ros::Publisher floor_points_pub;
  ros::Publisher filtered_under_ground_points_pub;
  ros::Publisher floor_filtered_pub;
  ros::Publisher read_until_pub;
  ros::Publisher pub_ground_marker;

  std::string points_topic;

  double tilt_deg;
  double sensor_height;
  double height_clip_range;
  int floor_pts_thresh;
  double floor_normal_thresh;
  bool use_normal_filtering;
  double normal_filter_thresh;
  double floor_tolerance;

  bool ground_initialized;
  radar_graph_slam::FloorCoeffs prev_coeffs;
};

}  // namespace radar_graph_slam

PLUGINLIB_EXPORT_CLASS(radar_graph_slam::FloorDetectionNodelet, nodelet::Nodelet)
