// SPDX-License-Identifier: BSD-2-Clause

#include <cstdio>
#include <ctime>
#include <mutex>
#include <atomic>
#include <memory>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <limits>
#include <string>
#include <tuple>
#include <unordered_map>
#include <malloc.h>   // mallopt / malloc_trim

// Weak reference to tcmalloc's page-heap release function.
// When libtcmalloc_minimal is LD_PRELOADED this symbol is resolved at runtime
// and actually returns free pages to the OS.  Without tcmalloc the weak
// symbol is null → we fall back to malloc_trim(0) on the glibc heap.
extern "C" void MallocExtension_ReleaseFreeMemory(void) __attribute__((weak));
#include <boost/format.hpp>
#include <boost/thread.hpp>
#include <boost/filesystem.hpp>
#include <boost/algorithm/string.hpp>
#include <Eigen/Dense>
#include <pcl/io/pcd_io.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/registration/icp.h>
#include <pcl/octree/octree_search.h>

#include <ros/ros.h>
#include <geodesy/utm.h>
#include <geodesy/wgs84.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf_conversions/tf_eigen.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>

#include <std_msgs/Time.h>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <nmea_msgs/Sentence.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/PointCloud2.h>
#include <geographic_msgs/GeoPointStamped.h>
#include <visualization_msgs/MarkerArray.h>

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <radar_graph_slam/SaveMap.h>
#include <radar_graph_slam/DumpGraph.h>
#include <radar_graph_slam/ros_utils.hpp>
#include <radar_graph_slam/ros_time_hash.hpp>
#include <radar_graph_slam/FloorCoeffs.h>
#include <radar_graph_slam/graph_slam.hpp>
#include <radar_graph_slam/edge_covariance.hpp>
#include <radar_graph_slam/sync_drop_counter.hpp>
#include <radar_graph_slam/gtsam_graph_slam.hpp>
#include <radar_graph_slam/keyframe.hpp>
#include <radar_graph_slam/keyframe_updater.hpp>
#include <radar_graph_slam/loop_detector.hpp>
#include <radar_graph_slam/information_matrix_calculator.hpp>
#include <radar_graph_slam/map_cloud_generator.hpp>
#include <radar_graph_slam/nmea_sentence_parser.hpp>
#include "radar_graph_slam/polynomial_interpolation.hpp"
#include <radar_graph_slam/registrations.hpp>

#include "scan_context/Scancontext.h"

#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/edge_se3_plane.hpp>
#include <g2o/edge_se3_priorxy.hpp>
#include <g2o/edge_se3_priorxyz.hpp>
#include <g2o/edge_se3_priorz.hpp>
#include <g2o/edge_se3_priorvec.hpp>
#include <g2o/edge_se3_priorquat.hpp>

#include <barometer_bmp388/Barometer.h>

#include "utility_radar.h"
#include "rio_utils/timing_log.h"

using namespace std;

// ---- SCD export helpers (mirroring SC-LIO-SAM utility.h) ----
static void saveSCD(const std::string& fileName, const Eigen::MatrixXd& matrix, const std::string& delimiter = " ")
{
    int precision = 3;
    const Eigen::IOFormat fmt(precision, Eigen::DontAlignCols, delimiter, "\n");
    std::ofstream file(fileName);
    if (file.is_open()) {
        file << matrix.format(fmt);
        file.close();
    }
}

static std::string padZeros(int val, int num_digits = 6) {
    std::ostringstream out;
    out << std::internal << std::setfill('0') << std::setw(num_digits) << val;
    return out.str();
}

namespace radar_graph_slam {

class RadarGraphSlamNodelet : public nodelet::Nodelet, public ParamServer {
public:
  typedef pcl::PointXYZI PointT;
  typedef PointXYZIRPYT  PointTypePose;
  typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, sensor_msgs::PointCloud2> ApproxSyncPolicy;

  RadarGraphSlamNodelet() {}
  virtual ~RadarGraphSlamNodelet() {
    pgSaveStream.flush();
    pgSaveStream.close();
    pgTimeSaveStream.flush();
    pgTimeSaveStream.close();
  }

  virtual void onInit() {
    nh = getNodeHandle();
    mt_nh = getMTNodeHandle();
    private_nh = getPrivateNodeHandle();

    // init parameters
    map_cloud_resolution = private_nh.param<double>("map_cloud_resolution", 0.05);
    publish_tf_ = private_nh.param<bool>("publish_tf", true);
    trans_odom2map.setIdentity();
    trans_aftmapped.setIdentity();
    trans_aftmapped_incremental.setIdentity();
    initial_pose.setIdentity();
    snapshot_odom.setIdentity();
    snapshot_estimate.setIdentity();
    snapshot_valid = false;

    max_keyframes_per_update = private_nh.param<int>("max_keyframes_per_update", 10);

    anchor_node = nullptr;
    anchor_edge = nullptr;
    floor_plane_node = nullptr;

    // ---- GTSAM vs g2o backend toggle ----
    use_gtsam_ = private_nh.param<bool>("use_gtsam", false);
    if (use_gtsam_) {
      NODELET_INFO("Using GTSAM IncrementalFixedLagSmoother backend");
      gtsam_graph_.reset(new GtsamGraphSLAM());
      gtsam_graph_->smoother_lag = private_nh.param<double>("gtsam_smoother_lag", 200.0);
      gtsam_graph_->fix_first_node = private_nh.param<bool>("fix_first_node", false);
      gtsam_graph_->first_node_stddev_trans = private_nh.param<double>("gtsam_first_node_stddev_trans", 1.0);
      gtsam_graph_->first_node_stddev_rot   = private_nh.param<double>("gtsam_first_node_stddev_rot", 1.0);
      gtsam_graph_->isam2_relinearize_skip = private_nh.param<int>("gtsam_relinearize_skip", 1);
      gtsam_graph_->isam2_relinearize_threshold = private_nh.param<double>("gtsam_relinearize_threshold", 0.01);
      NODELET_INFO("GTSAM smoother_lag=%.1f s  fix_first=%d  prior_stddev=(%.2f m, %.2f rad)",
                   gtsam_graph_->smoother_lag,
                   static_cast<int>(gtsam_graph_->fix_first_node),
                   gtsam_graph_->first_node_stddev_trans,
                   gtsam_graph_->first_node_stddev_rot);
      // Keep a minimal g2o graph_slam alive for the loop_detector::detect() interface
      // (the graph_slam reference is never actually used when pose_lookup is set).
      graph_slam.reset(new GraphSLAM("lm_var"));
    } else {
      graph_slam.reset(new GraphSLAM(private_nh.param<std::string>("g2o_solver_type", "lm_var")));
      graph_slam->use_sliding_window_ = private_nh.param<bool>("use_sliding_window", false);
      graph_slam->set_window_size(private_nh.param<int>("sliding_window_size", 100));
      graph_slam->sliding_window_include_loop_edges_ =
          private_nh.param<bool>("sliding_window_include_loop_edges", true);
      full_solve_iterations_ = private_nh.param<int>("g2o_solver_num_iterations_full", 256);
      // Periodic full-graph resolve: in addition to the loop-closure trigger,
      // re-optimise the WHOLE graph every full_solve_interval_ seconds so slow
      // drift accumulated by the windowed solver is corrected globally.
      // 0 (or negative) disables it -> full solves happen only on loop closure.
      full_solve_interval_ = private_nh.param<double>("full_solve_interval", 0.0);
      full_solve_keyframe_interval_ =
          private_nh.param<int>("full_solve_keyframe_interval", 0);
      // Iteration budget for the PERIODIC full-graph resolve, kept small and
      // SEPARATE from the loop-closure budget above. The periodic resolve runs
      // on an already-near-converged graph (the windowed solver keeps it good),
      // so it only needs a few LM iterations to refresh global drift — whereas a
      // loop closure must propagate a large correction and keeps the full 256.
      // This is the fix for the "optimiser lags a few seconds then snaps" stall:
      // a full 256-iteration solve of the whole (unbounded) graph blocks the
      // optimisation timer for seconds; a ~30-iteration refresh does not.
      full_solve_iterations_periodic_ =
          private_nh.param<int>("g2o_solver_num_iterations_full_periodic", 30);
      if (graph_slam->use_sliding_window_) {
        NODELET_INFO("Sliding window ENABLED  size=%d  full_solve_iters=%d (periodic=%d)  periodic_full_solve=%.1fs",
                     graph_slam->window_size_, full_solve_iterations_,
                     full_solve_iterations_periodic_, full_solve_interval_);
      }
    }
    // ---- Odometry edges and the x_rio pose of the vertex trigger ----
    // The x_rio pose is read whenever the x_rio edge or the vertex trigger uses
    // it, so that switching either odometry edge off leaves the vertices as
    // they are.
    enable_sm_edge_   = private_nh.param<bool>("enable_sm_edge", true);
    enable_xrio_edge_ = private_nh.param<bool>("enable_xrio_edge", false);
    xrio_vertex_trigger_ = private_nh.param<bool>("xrio_vertex_trigger", true) ||
                           private_nh.param<bool>("xrio_only_vertex_trigger", false);
    use_xrio_pose_ = enable_xrio_edge_ || xrio_vertex_trigger_;
    if (!enable_sm_edge_ && !enable_xrio_edge_)
      NODELET_WARN("enable_sm_edge and enable_xrio_edge are both false: no odometry edge between keyframes");

    keyframe_updater.reset(new KeyframeUpdater(private_nh));
    loop_detector.reset(new LoopDetector(private_nh));
    if (use_gtsam_) {
      // Connect pose lookup so loop_detector works without g2o nodes.
      loop_detector->set_pose_lookup(
          [this](int idx) { return gtsam_graph_->get_pose(idx); });
    }
    map_cloud_generator.reset(new MapCloudGenerator());
    inf_calclator.reset(new InformationMatrixCalculator(private_nh));
    nmea_parser.reset(new NmeaSentenceParser());

    gps_edge_intervals = private_nh.param<int>("gps_edge_intervals", 10);
    gps_time_offset = private_nh.param<double>("gps_time_offset", 0.0);
    gps_edge_stddev_xy = private_nh.param<double>("gps_edge_stddev_xy", 10000.0);
    gps_edge_stddev_z = private_nh.param<double>("gps_edge_stddev_z", 10.0);
    max_gps_edge_stddev_xy = private_nh.param<double>("max_gps_edge_stddev_xy", 1.0);
    max_gps_edge_stddev_z = private_nh.param<double>("max_gps_edge_stddev_z", 2.0);

    // Preintegration Parameters
    enable_preintegration = private_nh.param<bool>("enable_preintegration", false);
    use_egovel_preinteg_trans = private_nh.param<bool>("use_egovel_preinteg_trans", false);
    preinteg_trans_stddev = private_nh.param<double>("preinteg_trans_stddev", 1.0);
    preinteg_orient_stddev = private_nh.param<double>("preinteg_orient_stddev", 2.0);

    enable_barometer = private_nh.param<bool>("enable_barometer", false);
    barometer_edge_type = private_nh.param<int>("barometer_edge_type", 2);
    barometer_edge_stddev = private_nh.param<double>("barometer_edge_stddev", 0.5);

    points_topic = private_nh.param<std::string>("points_topic", "/radar_enhanced_pcl");

    show_sphere = private_nh.param<bool>("show_sphere", false);

    dataset_name = private_nh.param<std::string>("dataset_name", "");

    registration = select_registration_method(private_nh);

    // subscribers
    // The clouds wait here for their scan-matching odometry, which runs behind
    // them when registration is slow: no input is dropped (unbounded
    // subscriber queues, kInputSyncQueue in the synchronizer), and any message
    // dropped anyway is reported as an error (SyncDropCounter; registered
    // before the synchronizer so that it sees each message first).
    odom_sub.reset(new message_filters::Subscriber<nav_msgs::Odometry>(mt_nh, odomTopic, 0));
    cloud_sub.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(mt_nh, "/filtered_points", 0));
    odom_sub->registerCallback(boost::bind(&RadarGraphSlamNodelet::odom_arrived, this, _1));
    cloud_sub->registerCallback(boost::bind(&RadarGraphSlamNodelet::cloud_arrived, this, _1));
    sync.reset(new message_filters::Synchronizer<ApproxSyncPolicy>(ApproxSyncPolicy(kInputSyncQueue), *odom_sub, *cloud_sub));
    sync->registerCallback(boost::bind(&RadarGraphSlamNodelet::cloud_callback, this, _1, _2));
    
    if(private_nh.param<bool>("enable_gps", true)) {
      gps_sub = mt_nh.subscribe("/gps/geopoint", 1024, &RadarGraphSlamNodelet::gps_callback, this);
      nmea_sub = mt_nh.subscribe("/gpsimu_driver/nmea_sentence", 1024, &RadarGraphSlamNodelet::nmea_callback, this);
      navsat_sub = mt_nh.subscribe(gpsTopic, 1024, &RadarGraphSlamNodelet::navsat_callback, this);
    }
    if(private_nh.param<bool>("enable_barometer", false)) {
      barometer_sub = mt_nh.subscribe("/barometer/filtered", 16, &RadarGraphSlamNodelet::barometer_callback, this);
    }
    // Subscribe to the configured IMU topic (e.g. /rio/imu_xrio) for both
    // heading initialisation and raw IMU preintegration.
    imu_sub = nh.subscribe(imuTopic, 1024, &RadarGraphSlamNodelet::imu_callback, this);

    // x_rio odometry edges: subscribe to the x_rio pose output and add a
    // relative SE3 edge between consecutive scan-matching keyframe nodes.
    // This is much more memory-efficient than raw IMU preintegration because
    // the odometry topic fires at ~10-20 Hz instead of 200 Hz, and the queue
    // is bounded.  The relative transform captures both translation and
    // rotation (Doppler-corrected velocity + IMU-integrated orientation).
    // (enable_xrio_edge_ and use_xrio_pose_ were read above.)
    xrio_edge_trans_stddev_ = private_nh.param<double>("xrio_edge_trans_stddev", 0.5);
    xrio_edge_rot_stddev_   = private_nh.param<double>("xrio_edge_rot_stddev",   0.1);
    // Translational random walk of the x_rio edge covariance [m/sqrt(s)],
    // horizontal and vertical in the navigation frame, calibrated per platform
    // against ground truth (0 = off, see edge_cov::accumulate_xrio_drift_cov).
    xrio_edge_horizontal_density_ = private_nh.param<double>("xrio_edge_horizontal_density", 0.0);
    xrio_edge_vertical_density_   = private_nh.param<double>("xrio_edge_vertical_density",   0.0);

    // Upper bounds on the scan-matching edge standard deviations, so that a
    // failed registration (fitness score at its maximum) does not leave a free
    // edge.  No lower bounds: the edge keeps the covariance the front end sends.
    // Odometry-edge bounds are DECOUPLED from the loop-closure
    // InformationMatrixCalculator bounds (max_stddev_x/q), whose values they
    // take by default.
    sm_edge_cov_clamp_     = private_nh.param<bool>("sm_edge_cov_clamp", true);
    sm_edge_max_stddev_x_  = private_nh.param<double>("sm_edge_max_stddev_x", private_nh.param<double>("max_stddev_x", 5.0));
    sm_edge_max_stddev_q_  = private_nh.param<double>("sm_edge_max_stddev_q", private_nh.param<double>("max_stddev_q", 0.2));
    // Vertical (Z) translation has its own bound (poor radar elevation);
    // defaults to the X/Y bound when not set.
    sm_edge_max_stddev_z_  = private_nh.param<double>("sm_edge_max_stddev_z", sm_edge_max_stddev_x_);
    // The full localizability modes produce correlated covariances, so their
    // edges keep the full 6x6 matrix; iso / diag keep the earlier diagonal edges.
    {
      edge_cov::LocalizabilityMode mode = edge_cov::LocalizabilityMode::Diag;
      const std::string mode_name = private_nh.param<std::string>("localizability_mode", "diag");
      if (!edge_cov::parse_localizability_mode(mode_name, &mode))
        NODELET_ERROR_STREAM("unknown localizability_mode '" << mode_name << "'");
      sm_edge_diagonal_only_ = private_nh.param<bool>("sm_edge_diagonal_only", !edge_cov::is_full_mode(mode));
      std::cout << "localizability_mode = " << mode_name << ", sm_edge_diagonal_only = "
                << (sm_edge_diagonal_only_ ? "true" : "false") << std::endl;
    }

    // Fusion of the SM and x_rio edges of one keyframe interval, whose errors
    // are correlated: independent (default) | ci | ci_half, see
    // edge_cov::OdomEdgeFusion.
    {
      const std::string fusion = private_nh.param<std::string>("odometry_edge_fusion", "independent");
      if (!edge_cov::parse_odom_edge_fusion(fusion, &odom_edge_fusion_))
        NODELET_ERROR_STREAM("unknown odometry_edge_fusion '" << fusion << "'");
      std::cout << "odometry_edge_fusion = " << fusion << std::endl;
    }

    // Additional loop-only scaling to keep loop closure constraints softer
    // than odometry constraints when needed.
    loop_closure_info_scale_ = private_nh.param<double>("loop_closure_info_scale", 0.1);
    if (loop_closure_info_scale_ < 0.0) {
      NODELET_WARN("loop_closure_info_scale is negative (%.3f). Clamping to 0.0", loop_closure_info_scale_);
      loop_closure_info_scale_ = 0.0;
    }

    if (use_xrio_pose_) {
      const std::string xrio_topic =
          private_nh.param<std::string>("xrio_odom_topic", "/rio/odom");
      xrio_odom_sub_ = mt_nh.subscribe(
          xrio_topic, 500, &RadarGraphSlamNodelet::xrio_odom_callback, this);
    }
    if (enable_xrio_edge_) {
      const std::string xrio_topic =
          private_nh.param<std::string>("xrio_odom_topic", "/rio/odom");
      // The x_rio edge covariance is compounded from the process-noise
      // increments x_rio publishes next to its odometry (<topic>_drift), see
      // edge_cov::accumulate_xrio_drift_cov.
      const std::string drift_topic = xrio_topic + "_drift";
      xrio_drift_sub_ = mt_nh.subscribe(
          drift_topic, 500, &RadarGraphSlamNodelet::xrio_drift_callback, this);
      NODELET_INFO("x_rio edge covariance from %s", drift_topic.c_str());
      NODELET_INFO("x_rio odometry edges ENABLED  topic=%s  trans_σ=%.3f  rot_σ=%.3f",
                   xrio_topic.c_str(), xrio_edge_trans_stddev_, xrio_edge_rot_stddev_);
      NODELET_INFO("x_rio edge translational random walk: horizontal %.4f, vertical %.4f m/sqrt(s)",
                   xrio_edge_horizontal_density_, xrio_edge_vertical_density_);
    }

    // Raw cloud for map: subscribe to single-frame clouds from the accumulator
    // when use_raw_cloud_for_map is enabled.  These clouds are buffered by
    // timestamp and used in KeyFrameSnapshot instead of the 2-second accumulated
    // cloud so the global map is built from instantaneous radar scans.
    use_raw_cloud_for_map_ = private_nh.param<bool>("use_raw_cloud_for_map", false);
    if (use_raw_cloud_for_map_) {
      const std::string raw_topic =
          private_nh.param<std::string>("raw_cloud_topic", "/radar/accumulated_raw");
      raw_cloud_sub_ = mt_nh.subscribe(
          raw_topic, 64, &RadarGraphSlamNodelet::raw_cloud_callback, this);
      NODELET_INFO("use_raw_cloud_for_map=true  topic=%s", raw_topic.c_str());
    }

    command_sub = nh.subscribe("/command", 10, &RadarGraphSlamNodelet::command_callback, this);

    // Optional per-edge log (CSV, one row per edge added to the graph; empty path
    // = off).  Columns: type (sm, sm_fallback, xrio, xrio_fixed, loop, anchor,
    // planar_z), vertex indices v0/v1 and their stamps as passed to the graph
    // (anchor: v0 = -1; planar_z: v0 = v1), added (0 when the edge is exported
    // but not added), measurement T_{v0 v1} (t, q xyzw), the covariance as built
    // C (6x6 row-major, Lie layout [phi; rho], in the edge's error frame; sm:
    // before the upper bounds, xrio: after the PSD clamp, others: inverse of the
    // information; planar_z: only the z entry), the information I passed to
    // the graph (6x6 row-major, ROS layout [t; r], before the g2o rotational
    // rescale), the six upper-bound flags of the sm edge, the odometry-edge
    // fusion weight, the scan-matching messages received in the interval, the
    // /rio/odom_drift samples in the interval, robust kernel and size.
    const std::string edge_log_path = private_nh.param<std::string>("graph_edge_log", "");
    if (!edge_log_path.empty()) {
      edge_log_.open(edge_log_path, std::ios::out | std::ios::trunc);
      if (!edge_log_) {
        NODELET_ERROR_STREAM("cannot open graph_edge_log " << edge_log_path);
      } else {
        edge_log_ << "type,v0,v1,stamp0,stamp1,added,tx,ty,tz,qx,qy,qz,qw";
        for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) edge_log_ << ",C" << r << c;
        for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) edge_log_ << ",I" << r << c;
        for (int k = 0; k < 6; ++k) edge_log_ << ",bound" << k;
        edge_log_ << ",weight,n_odom_msgs,n_drift,kernel,kernel_size\n"
                  << std::setprecision(std::numeric_limits<double>::max_digits10);
        NODELET_INFO_STREAM("graph_edge_log = " << edge_log_path);
      }
    }

    //***** publishers ******
    markers_pub = mt_nh.advertise<visualization_msgs::MarkerArray>("/radar_graph_slam/markers", 16);
    // Transform RadarOdom_to_base
    odom2base_pub = mt_nh.advertise<geometry_msgs::TransformStamped>("/radar_graph_slam/odom2base", 16);
    aftmapped_odom_pub = mt_nh.advertise<nav_msgs::Odometry>("/radar_graph_slam/aftmapped_odom", 16);
    aftmapped_odom_incremenral_pub = mt_nh.advertise<nav_msgs::Odometry>("/radar_graph_slam/aftmapped_odom_incremental", 16);
    // Feedback to scan_matching_odometry_nodelet: when we create a vertex from
    // any source (scan-match OR xrio), notify the front-end so it resets its
    // own keyframe distance counter to this vertex position.  Without this,
    // the two independent keyframe_updater instances drift out of phase and
    // produce ~2x the intended number of vertices.
    vertex_accepted_pub_ = mt_nh.advertise<nav_msgs::Odometry>("/radar_graph_slam/vertex_accepted", 32);
    map_points_pub = mt_nh.advertise<sensor_msgs::PointCloud2>("/radar_graph_slam/map_points", 1, true);
    read_until_pub = mt_nh.advertise<std_msgs::Header>("/radar_graph_slam/read_until", 32);
    odom_frame2frame_pub = mt_nh.advertise<nav_msgs::Odometry>("/radar_graph_slam/odom_frame2frame", 16);
    // Latched: publishes ALL keyframe poses at their CURRENT g2o-optimized estimates.
    // Unlike aftmapped_odom (single point), this path is retroactively corrected after
    // every loop closure.  The final published message is the fully optimized trajectory.
    optimized_path_pub = mt_nh.advertise<nav_msgs::Path>("/radar_graph_slam/optimized_path", 1, /*latch=*/true);

    dump_service_server = mt_nh.advertiseService("/radar_graph_slam/dump", &RadarGraphSlamNodelet::dump_service, this);
    save_map_service_server = mt_nh.advertiseService("/radar_graph_slam/save_map", &RadarGraphSlamNodelet::save_map_service, this);

    graph_updated = false;
    double graph_update_interval = private_nh.param<double>("graph_update_interval", 1.0);
    optimization_timer = mt_nh.createTimer(ros::Duration(graph_update_interval), &RadarGraphSlamNodelet::optimization_timer_callback, this);

    // Map cloud generation is skipped entirely when enable_map_generation=false.
    // Useful for long runs where repeated full-map builds become a bottleneck,
    // or for batch evaluation runs where the RViz map display is not needed.
    // Cloud retention and loop closures are unaffected by this toggle.
    if (private_nh.param<bool>("enable_map_generation", true)) {
      double map_cloud_update_interval = private_nh.param<double>("map_cloud_update_interval", 10.0);
      map_publish_timer = mt_nh.createTimer(ros::Duration(map_cloud_update_interval), &RadarGraphSlamNodelet::map_points_publish_timer_callback, this);
    }

    // Instruct glibc to return freed heap pages to the OS more aggressively.
    // Default M_TRIM_THRESHOLD is 128 KB; setting it to 256 KB causes
    // malloc_trim() to be called more often, keeping RSS closer to live usage.
    // This combats glibc arena fragmentation from the APDGICP OpenMP inner loop.
    mallopt(M_TRIM_THRESHOLD, 256 * 1024);   // trim at 256 KB instead of 128 KB
    mallopt(M_MMAP_THRESHOLD, 128 * 1024);   // use mmap for allocs > 128 KB (returned to OS on free)
    mallopt(M_ARENA_MAX, 4);                 // limit number of glibc arenas to avoid per-thread leak
  
    if (dataset_name == "loop3")
    utm_to_world << 
     -0.057621,       0.996222,      -0.064972, -128453.624105,
     -0.998281,      -0.058194,      -0.006954,  361869.958099,
     -0.010708,       0.064459,       0.997863,   -5882.237973,
      0.000000,       0.000000,       0.000000,       1.000000;
    else if (dataset_name == "loop2")
    utm_to_world <<
     -0.085585,       0.995774,      -0.033303, -117561.214476,
     -0.996323,      -0.085401,       0.006904,  364927.287181,
      0.004031,       0.033772,       0.999421,   -6478.377842,
      0.000000,       0.000000,       0.000000,       1.000000;

    NODELET_INFO("Pose graph export directory: %s", savePCDDirectory.c_str());

    // Safety guard: refuse to proceed if the directory looks invalid.
    // A malformed path (empty, whitespace, missing leading slash) would cause
    // the rm -r commands below to delete unintended files — including the
    // dataset itself if the path contains spaces (shell word-splitting).
    if (savePCDDirectory.empty() ||
        savePCDDirectory[0] != '/' ||
        savePCDDirectory.find(' ') != std::string::npos ||
        savePCDDirectory.size() < 4) {
      NODELET_ERROR("savePCDDirectory is invalid or unsafe: '%s'. "
                    "Pose graph / SCD / Scan export DISABLED.",
                    savePCDDirectory.c_str());
      return;
    }

    // Create directory and open export streams
    int unused_dir = system((std::string("mkdir -p ") + savePCDDirectory).c_str());

    // ScanContext descriptor export directory (mirrors SC-LIO-SAM's SCDs/ folder)
    saveSCDDirectory = savePCDDirectory + "SCDs/";
    unused_dir = system((std::string("exec rm -r ") + saveSCDDirectory).c_str());
    unused_dir = system((std::string("mkdir -p ") + saveSCDDirectory).c_str());
    NODELET_INFO("SCD export directory: %s", saveSCDDirectory.c_str());

    // Per-keyframe point cloud export directory (mirrors SC-LIO-SAM's Scans/ folder)
    saveNodePCDDirectory = savePCDDirectory + "Scans/";
    unused_dir = system((std::string("exec rm -r ") + saveNodePCDDirectory).c_str());
    unused_dir = system((std::string("mkdir -p ") + saveNodePCDDirectory).c_str());
    NODELET_INFO("Per-keyframe PCD directory: %s", saveNodePCDDirectory.c_str());

    std::string g2o_path = savePCDDirectory + "singlesession_posegraph.g2o";
    std::string times_path = savePCDDirectory + "times.txt";

    pgSaveStream.open(g2o_path, std::fstream::out);
    if (!pgSaveStream.is_open()) {
      NODELET_ERROR("Failed to open g2o file for writing: %s", g2o_path.c_str());
    } else {
      NODELET_INFO("Opened g2o file for writing: %s", g2o_path.c_str());
    }
    pgSaveStream.precision(std::numeric_limits<double>::max_digits10);

    pgTimeSaveStream.open(times_path, std::fstream::out);
    if (!pgTimeSaveStream.is_open()) {
      NODELET_ERROR("Failed to open times file for writing: %s", times_path.c_str());
    } else {
      NODELET_INFO("Opened times file for writing: %s", times_path.c_str());
    }
    pgTimeSaveStream.precision(std::numeric_limits<double>::max_digits10);
  }


private:
  /**
   * @brief received point clouds are pushed to #keyframe_queue
   * @param odom_msg
   * @param cloud_msg
   */
  void odom_arrived(const nav_msgs::OdometryConstPtr& msg) { odom_drops_.arrived(msg->header.stamp); }
  void cloud_arrived(const sensor_msgs::PointCloud2::ConstPtr& msg) { cloud_drops_.arrived(msg->header.stamp); }

  void cloud_callback(const nav_msgs::OdometryConstPtr& odom_msg, const sensor_msgs::PointCloud2::ConstPtr& cloud_msg) {
    const ros::Time& stamp = cloud_msg->header.stamp;
    {
      const size_t n_odom = odom_drops_.used(odom_msg->header.stamp);
      const size_t n_cloud = cloud_drops_.used(stamp);
      if (n_odom || n_cloud)
        NODELET_ERROR("inputs dropped before the cloud at %.6f: %zu clouds, %zu odometry messages "
                      "(%zu / %zu in total)", stamp.toSec(), n_cloud, n_odom, cloud_drops_.total(),
                      odom_drops_.total());
    }
    Eigen::Isometry3d odom_now = odom2isometry(odom_msg);
    Eigen::Matrix4d matrix_map2base = Eigen::Matrix4d::Identity();
    // Read the latest keyframe snapshot (updated by optimization_timer_callback).
    // Uses snapshot_mutex instead of main_thread_mutex so that cloud_callback
    // never blocks on the long-running graph optimization — preventing thread
    // starvation in the nodelet manager that would stall the entire radar pipeline.
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex);
      if(snapshot_valid)
      {
        Eigen::Isometry3d lastkeyframe_odom_incre = snapshot_odom.inverse() * odom_now;
        matrix_map2base = (snapshot_estimate * lastkeyframe_odom_incre).matrix();
      }
    }
    geometry_msgs::TransformStamped map2base_trans = matrix2transform(cloud_msg->header.stamp, matrix_map2base, mapFrame, baselinkFrame);
    if (pow(map2base_trans.transform.rotation.w,2)+pow(map2base_trans.transform.rotation.x,2)+
      pow(map2base_trans.transform.rotation.y,2)+pow(map2base_trans.transform.rotation.z,2) < pow(0.9,2)) 
      {map2base_trans.transform.rotation.w=1; map2base_trans.transform.rotation.x=0; map2base_trans.transform.rotation.y=0; map2base_trans.transform.rotation.z=0;}
    if(publish_tf_) {
      map2base_broadcaster.sendTransform(map2base_trans);
    }
   
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*cloud_msg, *cloud);
    if(baselinkFrame.empty()) {
      baselinkFrame = cloud_msg->header.frame_id;
    }

    // ── Extract per-point trajectory covariances from raw PointCloud2 ──
    // The OnlineRadarAccumulatorNodelet embeds 3×3 position covariance per
    // point as custom fields (cov_xx … cov_zz).  We must read them here,
    // before pcl::fromROSMsg drops them (PointXYZI only holds x/y/z/I).
    boost::optional<std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>>> traj_covs;
    {
      int off_cxx = -1, off_cxy = -1, off_cxz = -1;
      int off_cyy = -1, off_cyz = -1, off_czz = -1;
      for (const auto& field : cloud_msg->fields) {
        if (field.name == "cov_xx")      off_cxx = field.offset;
        else if (field.name == "cov_xy") off_cxy = field.offset;
        else if (field.name == "cov_xz") off_cxz = field.offset;
        else if (field.name == "cov_yy") off_cyy = field.offset;
        else if (field.name == "cov_yz") off_cyz = field.offset;
        else if (field.name == "cov_zz") off_czz = field.offset;
      }

      // Diagnostic: report whether cov fields exist and what their values look like
      static bool cov_diag_done = false;
      if (!cov_diag_done) {
        cov_diag_done = true;
        if (off_cxx < 0 || off_cyy < 0 || off_czz < 0) {
          NODELET_WARN("Per-point covariance fields (cov_xx/cov_yy/cov_zz) "
                       "NOT found in /filtered_points PointCloud2.  "
                       "No .cov files will be saved.  "
                       "Available fields (%zu):",
                       cloud_msg->fields.size());
          for (const auto& f : cloud_msg->fields)
            NODELET_WARN("  field: %s  offset=%u  datatype=%u",
                         f.name.c_str(), f.offset, f.datatype);
        } else {
          size_t N = cloud_msg->width * cloud_msg->height;
          double max_cxx = 0.0, max_cyy = 0.0, max_czz = 0.0;
          size_t n_nonzero = 0, n_check = std::min(N, size_t(100));
          for (size_t i = 0; i < n_check; ++i) {
            const uint8_t* ptr = &cloud_msg->data[i * cloud_msg->point_step];
            float cxx, cyy, czz;
            memcpy(&cxx, ptr + off_cxx, sizeof(float));
            memcpy(&cyy, ptr + off_cyy, sizeof(float));
            memcpy(&czz, ptr + off_czz, sizeof(float));
            if (std::isfinite(cxx) && cxx > 0.0) { max_cxx = std::max(max_cxx, (double)cxx); n_nonzero++; }
            if (std::isfinite(cyy) && cyy > 0.0) { max_cyy = std::max(max_cyy, (double)cyy); n_nonzero++; }
            if (std::isfinite(czz) && czz > 0.0) { max_czz = std::max(max_czz, (double)czz); n_nonzero++; }
          }
          if (n_nonzero == 0) {
            NODELET_WARN("Per-point covariance fields ARE present in "
                         "/filtered_points but ALL sampled values are "
                         "zero or NaN.  Check upstream: "
                         "OnlineRadarAccumulatorNodelet include_covariance "
                         "and PreprocessingNodelet cov_aware_downsample.");
          } else {
            NODELET_INFO("Per-point covariance OK: max diag (first ~100 pts) "
                         "cxx=%.4f  cyy=%.4f  czz=%.4f  n_nonzero=%zu/%zu",
                         max_cxx, max_cyy, max_czz, n_nonzero, n_check*3);
          }
        }
      }

      if (off_cxx >= 0 && off_cxy >= 0 && off_cxz >= 0 &&
          off_cyy >= 0 && off_cyz >= 0 && off_czz >= 0) {
        size_t N = cloud_msg->width * cloud_msg->height;
        std::vector<Eigen::Matrix3d, Eigen::aligned_allocator<Eigen::Matrix3d>> covs(N);
        bool any_valid = false;
        for (size_t i = 0; i < N; ++i) {
          const uint8_t* ptr = &cloud_msg->data[i * cloud_msg->point_step];
          float cxx, cxy, cxz, cyy, cyz, czz;
          memcpy(&cxx, ptr + off_cxx, sizeof(float));
          memcpy(&cxy, ptr + off_cxy, sizeof(float));
          memcpy(&cxz, ptr + off_cxz, sizeof(float));
          memcpy(&cyy, ptr + off_cyy, sizeof(float));
          memcpy(&cyz, ptr + off_cyz, sizeof(float));
          memcpy(&czz, ptr + off_czz, sizeof(float));
          covs[i] << cxx, cxy, cxz,
                     cxy, cyy, cyz,
                     cxz, cyz, czz;
          if (std::isfinite(cxx) && std::isfinite(cyy) && std::isfinite(czz))
            any_valid = true;
        }
        if (any_valid) traj_covs = std::move(covs);
      }
    }
    
    // Push ego velocity to queue
    geometry_msgs::TwistStamped::Ptr twist_(new geometry_msgs::TwistStamped);
    twist_->header.stamp = cloud_msg->header.stamp;
    twist_->twist.linear = odom_msg->twist.twist.linear;
    {
      std::lock_guard<std::mutex> lock(keyframe_queue_mutex);
      twist_queue.push_back(twist_);
      // Cap to avoid unbounded growth — twist_queue is never consumed so
      // trim aggressively.  The Doppler edges use keyframe->ego_vel, not this queue.
      if (twist_queue.size() > 1000)
        twist_queue.erase(twist_queue.begin(), twist_queue.begin() + static_cast<int>(twist_queue.size()) - 1000);
    }

    //********** Decided whether to accept the frame as a key frame or not **********
    // Pre-fetch the interpolated x_rio pose so it can be passed to decide() as a
    // secondary trigger.  The result is cached to avoid a second interpolation
    // when building the keyframe below.
    boost::optional<Eigen::Isometry3d> xrio_pose_for_trigger;
    std::pair<boost::optional<Eigen::Isometry3d>,
              boost::optional<Eigen::Matrix<double,6,6>>> cached_xrio_result;
    if (use_xrio_pose_) {
      cached_xrio_result = interpolate_xrio_pose_and_cov(stamp.toSec());
      if (xrio_vertex_trigger_)
        xrio_pose_for_trigger = cached_xrio_result.first;
    }

    ++n_odom_msgs_since_keyframe_;
    if(!keyframe_updater->decide(odom_now, stamp, xrio_pose_for_trigger)) {
      std::lock_guard<std::mutex> lock(keyframe_queue_mutex);
      if(keyframe_queue.empty()) {
        std_msgs::Header read_until;
        read_until.stamp = stamp + ros::Duration(10, 0);
        read_until.frame_id = points_topic;
        read_until_pub.publish(read_until);
        read_until.frame_id = "/filtered_points";
        read_until_pub.publish(read_until);
      }
      return;
    }
    // Get time of this key frame for Intergeration, to integerate between two key frames
    thisKeyframeTime = cloud_msg->header.stamp.toSec();
    
    double accum_d = keyframe_updater->get_accum_distance();
    // Construct keyframe
    KeyFrame::Ptr keyframe(new KeyFrame(keyframe_index, stamp, odom_now, accum_d, cloud));
    keyframe->traj_covariances = traj_covs;  // per-point accumulation cov
    keyframe->n_odom_msgs = n_odom_msgs_since_keyframe_;
    n_odom_msgs_since_keyframe_ = 0;
    keyframe_index ++;

    // Store scan-matching covariance from the odometry message so that
    // flush_keyframe_queue() can use it to build a data-driven information
    // matrix instead of a fixed one.
    {
      Eigen::Matrix<double,6,6> cov = Eigen::Matrix<double,6,6>::Zero();
      const auto& c = odom_msg->pose.covariance;  // row-major 6x6
      for (int r = 0; r < 6; ++r)
        for (int col = 0; col < 6; ++col)
          cov(r, col) = c[r * 6 + col];
      // Only store if the diagonal is non-zero (i.e. the nodelet filled it in)
      if (cov.diagonal().maxCoeff() > 0.0)
        keyframe->odom_scan2scan_cov = cov;
    }

    // Store the interpolated x_rio pose and covariance at this keyframe's
    // timestamp so that flush_keyframe_queue() can compute a relative SE3 edge
    // between consecutive keyframe nodes without ever buffering 200 Hz IMU.
    // Re-use the cached result fetched earlier (before decide()) to avoid
    // a duplicate interpolation.
    if (use_xrio_pose_) {
      keyframe->xrio_pose = cached_xrio_result.first;
      keyframe->xrio_cov  = cached_xrio_result.second;
      if (!keyframe->xrio_pose)
        NODELET_WARN_THROTTLE(5.0, "x_rio: no pose available at keyframe time %.3f", stamp.toSec());
    }

    if (enable_preintegration){
      // Intergerate translation of ego velocity, add rotation
      geometry_msgs::Transform transf_integ = preIntegrationTransform();
      static uint32_t sequ = 0;
      nav_msgs::Odometry odom_frame2frame;
      odom_frame2frame.pose.pose.orientation = transf_integ.rotation;
      odom_frame2frame.pose.pose.position.x = transf_integ.translation.x;
      odom_frame2frame.pose.pose.position.y = transf_integ.translation.y;
      odom_frame2frame.pose.pose.position.z = transf_integ.translation.z;
      odom_frame2frame.header.frame_id = mapFrame;
      odom_frame2frame.header.stamp = cloud_msg->header.stamp;
      odom_frame2frame.header.seq = sequ; sequ ++;
      odom_frame2frame_pub.publish(odom_frame2frame);
      keyframe->trans_integrated = transf_integ;
    }

    // Until the graph has taken its first keyframe, the x_rio buffers keep
    // everything from the first keyframe on (see flush_keyframe_queue()).
    {
      std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
      if (std::isinf(xrio_keep_from_)) xrio_keep_from_ = stamp.toSec() - kXrioKeepMargin;
    }

    std::lock_guard<std::mutex> lock(keyframe_queue_mutex);
    keyframe_queue.push_back(keyframe);

    // Notify scan_matching_odometry_nodelet that a vertex was accepted here.
    // It will reset its keyframe_updater reference to the current scan-match
    // pose, ensuring the next scan-match trigger is measured from this vertex.
    {
      nav_msgs::Odometry ack;
      ack.header.stamp = stamp;
      ack.header.frame_id = mapFrame;
      // Carry the scan-match pose in the odometry so the front-end can reset
      // its prev_keypose to exactly the pose we used for this vertex.
      const Eigen::Matrix4d& m = odom_now.matrix();
      ack.pose.pose.position.x = m(0,3);
      ack.pose.pose.position.y = m(1,3);
      ack.pose.pose.position.z = m(2,3);
      Eigen::Quaterniond q(odom_now.linear());
      ack.pose.pose.orientation.w = q.w();
      ack.pose.pose.orientation.x = q.x();
      ack.pose.pose.orientation.y = q.y();
      ack.pose.pose.orientation.z = q.z();
      vertex_accepted_pub_.publish(ack);
    }

    // NOTE: SC descriptor creation (makeAndSaveScancontextAndKeys) moved to
    // flush_keyframe_queue() to eliminate the data race between this callback
    // (push_back on polarcontexts_ vector) and detect() in optimization_timer
    // (reading polarcontexts_).  Vector reallocation during push_back would
    // invalidate references held by detect(), causing SIGSEGV.

    lastKeyframeTime = thisKeyframeTime;
  }


  void imu_callback(const sensor_msgs::ImuConstPtr& imu_odom_msg) {
    // Transform to Radar's Frame
    geometry_msgs::QuaternionStamped::Ptr imu_quat(new geometry_msgs::QuaternionStamped);
    imu_quat->quaternion = imu_odom_msg->orientation;
    Eigen::Quaterniond imu_quat_from(imu_quat->quaternion.w, imu_quat->quaternion.x, imu_quat->quaternion.y, imu_quat->quaternion.z);
    Eigen::Quaterniond imu_quat_deskew = imu_quat_from * extQRPY;
    imu_quat_deskew.normalize();

    static int cnt = 0;
    if(cnt == 0) {
      double roll, pitch, yaw;
      tf::Quaternion orientation = tf::Quaternion(imu_quat_deskew.x(),imu_quat_deskew.y(),imu_quat_deskew.z(),imu_quat_deskew.w());
      tf::quaternionMsgToTF(imu_odom_msg->orientation, orientation);
      tf::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
      // Eigen::Matrix3d imu_mat_deskew = imu_quat_deskew.toRotationMatrix();
      // Eigen::Vector3d eulerAngle = imu_mat_deskew.eulerAngles(0,1,2); // roll pitch yaw
      Eigen::AngleAxisd rollAngle(AngleAxisd(roll,Vector3d::UnitX()));
      Eigen::AngleAxisd pitchAngle(AngleAxisd(pitch,Vector3d::UnitY()));
      Eigen::AngleAxisd yawAngle(AngleAxisd(0.0,Vector3d::UnitZ()));
      Eigen::Matrix3d imu_mat_final; imu_mat_final = yawAngle * pitchAngle * rollAngle;

      Eigen::Isometry3d isom_initial_pose;
      isom_initial_pose.setIdentity();
      isom_initial_pose.rotate(imu_mat_final); // Set rotation
      initial_pose = isom_initial_pose.matrix();
      ROS_INFO("Initial Position Matrix = ");
      std::cout << 
        initial_pose(0,0) << ", " << initial_pose(0,1) << ", " << initial_pose(0,2) << ", " << initial_pose(0,3) << ", " << std::endl <<
        initial_pose(1,0) << ", " << initial_pose(1,1) << ", " << initial_pose(1,2) << ", " << initial_pose(1,3) << ", " << std::endl <<
        initial_pose(2,0) << ", " << initial_pose(2,1) << ", " << initial_pose(2,2) << ", " << initial_pose(2,3) << ", " << std::endl <<
        initial_pose(3,0) << ", " << initial_pose(3,1) << ", " << initial_pose(3,2) << ", " << initial_pose(3,3) << ", " << std::endl << std::endl;
      cnt = 1;
    }

    // Push raw IMU into preintegration queue only when preintegration is
    // actually enabled.  When disabled the queue is never drained, so
    // unconditional pushing at 200 Hz causes an unbounded memory leak.
    if (enable_preintegration) {
      std::lock_guard<std::mutex> lock(preinteg_imu_mutex_);
      preinteg_imu_queue_.push_back(imu_odom_msg);
      // Safety cap in case keyframes stop arriving.
      while (preinteg_imu_queue_.size() > 5000)
        preinteg_imu_queue_.pop_front();
    }
  }

  /**
   * @brief Compute the relative IMU transform between the previous keyframe
   *        (lastKeyframeTime) and the current one (thisKeyframeTime) from raw
   *        sensor_msgs/Imu orientations.  Translation is set to zero – the
   *        radar odometry edge already captures translation well; this factor
   *        primarily constrains rotation via the IMU's AHRS orientation.
   */
  geometry_msgs::Transform preIntegrationTransform() {
    geometry_msgs::Transform trans_;
    // Identity rotation, zero translation as default
    trans_.rotation.w = 1.0;
    trans_.rotation.x = trans_.rotation.y = trans_.rotation.z = 0.0;
    trans_.translation.x = trans_.translation.y = trans_.translation.z = 0.0;

    std::lock_guard<std::mutex> lock(preinteg_imu_mutex_);

    if (preinteg_imu_queue_.empty()) {
      ROS_WARN_THROTTLE(5.0, "preIntegrationTransform: IMU queue empty");
      return trans_;
    }

    // Discard IMU messages older than the previous keyframe, but keep
    // the most recent one before lastKeyframeTime as the interval start.
    sensor_msgs::ImuConstPtr imu_before_last = nullptr;
    while (preinteg_imu_queue_.size() > 1 &&
           preinteg_imu_queue_.at(1)->header.stamp.toSec() <= lastKeyframeTime) {
      imu_before_last = preinteg_imu_queue_.front();
      preinteg_imu_queue_.pop_front();
    }
    if (!imu_before_last && !preinteg_imu_queue_.empty())
      imu_before_last = preinteg_imu_queue_.front();

    // Find the IMU message closest to (but not after) thisKeyframeTime.
    sensor_msgs::ImuConstPtr imu_start = preinteg_imu_queue_.front();
    sensor_msgs::ImuConstPtr imu_end   = imu_start;
    for (const auto& msg : preinteg_imu_queue_) {
      if (msg->header.stamp.toSec() <= thisKeyframeTime)
        imu_end = msg;
      else
        break;
    }

    double dt = imu_end->header.stamp.toSec() - imu_start->header.stamp.toSec();
    if (std::abs(dt) < 1e-6) {
      // Start and end are the same message; nothing to integrate.
      return trans_;
    }

    // --- Relative rotation from IMU orientations --------------------------
    // Apply the sensor extrinsic (IMU → radar frame) to both quaternions.
    Eigen::Quaterniond q_start(
        imu_start->orientation.w, imu_start->orientation.x,
        imu_start->orientation.y, imu_start->orientation.z);
    q_start = q_start * extQRPY;
    q_start.normalize();

    Eigen::Quaterniond q_end(
        imu_end->orientation.w, imu_end->orientation.x,
        imu_end->orientation.y, imu_end->orientation.z);
    q_end = q_end * extQRPY;
    q_end.normalize();

    Eigen::Quaterniond q_relative = q_start.inverse() * q_end;
    q_relative.normalize();

    trans_.rotation.w = q_relative.w();
    trans_.rotation.x = q_relative.x();
    trans_.rotation.y = q_relative.y();
    trans_.rotation.z = q_relative.z();

    // Translation left at zero – the radar odometry SE3 edge already
    // captures translation.  The preintegration edge constrains rotation
    // (especially roll/pitch via gravity) where radar scan matching is weak.

    return trans_;
  }


  // -----------------------------------------------------------------------
  // Raw cloud buffer helpers (use_raw_cloud_for_map)
  // -----------------------------------------------------------------------

  /** @brief Buffer incoming raw (single-frame) point clouds by timestamp. */
  void raw_cloud_callback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*msg, *cloud);
    const double t = msg->header.stamp.toSec();
    std::lock_guard<std::mutex> lock(raw_cloud_buffer_mutex_);
    raw_cloud_buffer_.emplace_back(t, cloud);
    // Keep at most ~10 s of history
    while (!raw_cloud_buffer_.empty() &&
           raw_cloud_buffer_.front().first < t - 10.0)
      raw_cloud_buffer_.pop_front();
  }

  /** @brief Return the buffered raw cloud closest in time to @p stamp,
   *         or nullptr if none is available within 1 second. */
  pcl::PointCloud<PointT>::ConstPtr find_raw_cloud(const ros::Time& stamp) {
    std::lock_guard<std::mutex> lock(raw_cloud_buffer_mutex_);
    if (raw_cloud_buffer_.empty()) return nullptr;
    const double t = stamp.toSec();
    auto best = raw_cloud_buffer_.begin();
    double best_dt = std::abs(best->first - t);
    for (auto it = std::next(raw_cloud_buffer_.begin()); it != raw_cloud_buffer_.end(); ++it) {
      const double dt = std::abs(it->first - t);
      if (dt < best_dt) { best_dt = dt; best = it; }
    }
    return best_dt <= 1.0 ? best->second : nullptr;
  }

  // -----------------------------------------------------------------------
  // x_rio odometry edge helpers
  // -----------------------------------------------------------------------

  /** @brief Buffer x_rio drift increments (process noise per interval). */
  void xrio_drift_callback(const nav_msgs::OdometryConstPtr& msg) {
    edge_cov::XrioDriftSample s;
    s.t = msg->header.stamp.toSec();
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    s.T = Eigen::Matrix4d::Identity();
    s.T.block<3,3>(0,0) = q.normalized().toRotationMatrix();
    s.T.block<3,1>(0,3) << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    for (int r = 0; r < 6; ++r)
      for (int c = 0; c < 6; ++c) s.P_ros(r, c) = msg->pose.covariance[r * 6 + c];
    std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
    xrio_drift_queue_.push_back(s);
    // At least 2000 samples, and every sample an x_rio edge not yet built
    // still needs (edge_cov::evict_older_than).
    edge_cov::evict_older_than(xrio_drift_queue_, 2000, xrio_keep_from_,
                               [](const edge_cov::XrioDriftSample& d) { return d.t; });
  }

  /** @brief x_rio velocity covariance (nav frame) of the message nearest to @p t. */
  Eigen::Matrix3d xrio_velocity_cov_at(double t) {
    std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
    Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
    double best = 1e9;
    for (const auto& m : xrio_odom_queue_) {
      const double d = std::abs(m->header.stamp.toSec() - t);
      if (d < best) {
        best = d;
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c) S(r, c) = m->twist.covariance[r * 6 + c];
      }
    }
    return best < 0.5 ? S : Eigen::Matrix3d::Zero();
  }

  /** @brief Buffer incoming x_rio odometry poses (bounded queue). */
  void xrio_odom_callback(const nav_msgs::OdometryConstPtr& msg) {
    std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
    xrio_odom_queue_.push_back(msg);
    // At least 600 messages (~30 s at 20 Hz), and every message the velocity
    // covariance of an x_rio edge not yet built may still need.
    edge_cov::evict_older_than(xrio_odom_queue_, 600, xrio_keep_from_,
                               [](const nav_msgs::OdometryConstPtr& m) { return m->header.stamp.toSec(); });
  }

  /**
   * @brief Interpolate the x_rio pose at timestamp @p t (seconds).
   *        Uses SLERP between the two messages that bracket @p t.
   *        Returns boost::none if the queue does not bracket @p t.
   */
  /**
   * @brief Interpolate the x_rio pose AND its 6x6 pose covariance at time @p t.
   *        Returns {boost::none, boost::none} if the queue does not bracket @p t.
   *        Covariance is linearly interpolated (component-wise); the nearest
   *        available covariance is used when exact interpolation isn't possible.
   */
  std::pair<boost::optional<Eigen::Isometry3d>,
            boost::optional<Eigen::Matrix<double,6,6>>>
  interpolate_xrio_pose_and_cov(double t) {
    std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
    if (xrio_odom_queue_.empty()) return {boost::none, boost::none};

    auto msg_to_iso = [](const nav_msgs::OdometryConstPtr& m) {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.translation() << m->pose.pose.position.x,
                         m->pose.pose.position.y,
                         m->pose.pose.position.z;
      Eigen::Quaterniond q(m->pose.pose.orientation.w,
                           m->pose.pose.orientation.x,
                           m->pose.pose.orientation.y,
                           m->pose.pose.orientation.z);
      q.normalize();
      T.linear() = q.toRotationMatrix();
      return T;
    };

    auto msg_to_cov = [](const nav_msgs::OdometryConstPtr& m)
        -> boost::optional<Eigen::Matrix<double,6,6>> {
      Eigen::Matrix<double,6,6> cov = Eigen::Matrix<double,6,6>::Zero();
      const auto& c = m->pose.covariance;
      for (int r = 0; r < 6; ++r)
        for (int col = 0; col < 6; ++col)
          cov(r, col) = c[r * 6 + col];
      if (cov.diagonal().maxCoeff() <= 0.0) return boost::none;
      return cov;
    };

    nav_msgs::OdometryConstPtr before = nullptr, after = nullptr;
    for (const auto& msg : xrio_odom_queue_) {
      if (msg->header.stamp.toSec() <= t)
        before = msg;
      else {
        after = msg;
        break;
      }
    }
    if (!before) return {boost::none, boost::none};  // t before all buffered poses
    if (!after)  return {msg_to_iso(before), msg_to_cov(before)};

    const double t0    = before->header.stamp.toSec();
    const double t1    = after->header.stamp.toSec();
    const double alpha = (t1 > t0) ? (t - t0) / (t1 - t0) : 0.0;

    const Eigen::Isometry3d T0 = msg_to_iso(before);
    const Eigen::Isometry3d T1 = msg_to_iso(after);

    Eigen::Isometry3d T_interp = Eigen::Isometry3d::Identity();
    T_interp.translation() =
        T0.translation() + alpha * (T1.translation() - T0.translation());
    Eigen::Quaterniond q0(T0.linear()), q1(T1.linear());
    T_interp.linear() = q0.slerp(alpha, q1).toRotationMatrix();

    // Interpolate covariance: use the bracketing message with higher weight
    boost::optional<Eigen::Matrix<double,6,6>> cov_interp = boost::none;
    auto cov0 = msg_to_cov(before);
    auto cov1 = msg_to_cov(after);
    if (cov0 && cov1)
      cov_interp = (1.0 - alpha) * (*cov0) + alpha * (*cov1);
    else if (cov0)
      cov_interp = cov0;
    else if (cov1)
      cov_interp = cov1;

    return {T_interp, cov_interp};
  }

  // -----------------------------------------------------------------------

  void barometer_callback(const barometer_bmp388::BarometerPtr& baro_msg) {
    if(!enable_barometer) {
      return;
    }
    std::lock_guard<std::mutex> lock(barometer_queue_mutex);
    barometer_queue.push_back(baro_msg);
  }

  bool flush_barometer_queue() {
    std::lock_guard<std::mutex> lock(barometer_queue_mutex);
    if(keyframes.empty() || barometer_queue.empty()) {
      return false;
    }
    bool updated = false;
    auto barometer_cursor = barometer_queue.begin();

    for(size_t i=0; i < keyframes.size(); i++) {
      auto keyframe = keyframes.at(i);
      if(keyframe->stamp > barometer_queue.back()->header.stamp) {
        break;
      }
      if(keyframe->stamp < (*barometer_cursor)->header.stamp || keyframe->altitude) {
        continue;
      }
      // find the barometer data which is closest to the keyframe_
      auto closest_barometer = barometer_cursor;
      for(auto baro = barometer_cursor; baro != barometer_queue.end(); baro++) {
        auto dt = ((*closest_barometer)->header.stamp - keyframe->stamp).toSec();
        auto dt2 = ((*baro)->header.stamp - keyframe->stamp).toSec();
        if(std::abs(dt) < std::abs(dt2)) {
          break;
        }
        closest_barometer = baro;
      }
      // if the time residual between the barometer and keyframe_ is too large, skip it
      barometer_cursor = closest_barometer;
      if(0.2 < std::abs(((*closest_barometer)->header.stamp - keyframe->stamp).toSec())) {
        continue;
      }

      Eigen::Vector4d aftmapped_pos(keyframe->odom_scan2scan.translation().x(), keyframe->odom_scan2scan.translation().y(), (*closest_barometer)->altitude, 1.0);
      aftmapped_pos = initial_pose * aftmapped_pos;
      // std::cout << "baro position: " << aftmapped_pos(0) << ", " << aftmapped_pos(1) << ", " << aftmapped_pos(2) << std::endl;
      
      nav_msgs::Odometry initial_odom; // Initial posture
      initial_odom = matrix2odom(keyframe->stamp, initial_pose, mapFrame, baselinkFrame);

      Eigen::Vector1d z(aftmapped_pos(2));
      // the first barometer data position will be the origin of the map
      if(!zero_alt) {
        zero_alt = z;
      }
      z -= (*zero_alt);
      keyframe->altitude = z;

      if (enable_barometer){ 
        //********** G2O Edge *********** 
        if (barometer_edge_type == 1){
          g2o::OptimizableGraph::Edge* edge;
          Eigen::Vector1d information_matrix = Eigen::Vector1d::Identity() / barometer_edge_stddev;
          edge = graph_slam->add_se3_prior_z_edge(keyframe->node, z, information_matrix);
          graph_slam->add_robust_kernel(edge, private_nh.param<std::string>("barometer_edge_robust_kernel", "NONE"), private_nh.param<double>("barometer_edge_robust_kernel_size", 1.0));
        }
        else if (barometer_edge_type == 2 && i != 0 && keyframes.at(i-1)->altitude.is_initialized()){
          g2o::OptimizableGraph::Edge* edge;
          Eigen::Vector1d information_matrix = Eigen::Vector1d::Identity() / barometer_edge_stddev;
          Eigen::Vector1d relative_z(keyframe->altitude.value() - keyframes.at(i-1)->altitude.value());
          edge = graph_slam->add_se3_z_edge(keyframe->node, keyframes.at(i-1)->node, relative_z, information_matrix);
          graph_slam->add_robust_kernel(edge, private_nh.param<std::string>("barometer_edge_robust_kernel", "NONE"), private_nh.param<double>("barometer_edge_robust_kernel_size", 1.0));
        }
      }
      updated = true;
    }
    auto remove_loc = std::upper_bound(barometer_queue.begin(), barometer_queue.end(), keyframes.back()->stamp, [=](const ros::Time& stamp, const barometer_bmp388::BarometerConstPtr& baropoint) { return stamp < baropoint->header.stamp; });
    barometer_queue.erase(barometer_queue.begin(), remove_loc);
    return updated;
  }

  /**
   * @brief this method adds all the keyframes_ in #keyframe_queue to the pose graph (odometry edges)
   * @return if true, at least one keyframe_ was added to the pose graph
   */
  bool flush_keyframe_queue() {
    std::lock_guard<std::mutex> lock(keyframe_queue_mutex);

    if(keyframe_queue.empty()) {
      return false;
    }

    trans_odom2map_mutex.lock();
    Eigen::Isometry3d odom2map(trans_odom2map.cast<double>());
    trans_odom2map_mutex.unlock();

    int num_processed = 0;
    // ********** Select number of keyframess to be optimized **********
    for(int i = 0; i < std::min<int>(keyframe_queue.size(), max_keyframes_per_update); i++) {
      num_processed = i;

      const auto& keyframe = keyframe_queue[i];
      // new_keyframess will be tested later for loop closure
      new_keyframes.push_back(keyframe);

      // Build scan context descriptor for this keyframe.
      // Done here (in the optimization thread) rather than in cloud_callback
      // to avoid a data race: cloud_callback's push_back on polarcontexts_
      // could reallocate the vector while detect() holds references into it.
      // const_cast is safe: makeAndSaveScancontextAndKeys only reads the cloud.
      loop_detector->scManager->makeAndSaveScancontextAndKeys(
          const_cast<pcl::PointCloud<PointT>&>(*keyframe->cloud));

      // Save scan context descriptor to disk (mirrors SC-LIO-SAM's SCD export)
      {
        const auto& curr_scd = loop_detector->scManager->getConstRefRecentSCD();
        std::string scd_idx = padZeros(loop_detector->scManager->polarcontexts_.size() - 1);
        saveSCD(saveSCDDirectory + scd_idx + ".scd", curr_scd);
      }

      // Save per-keyframe point cloud to disk (body frame, mirrors SC-LIO-SAM)
      {
        std::string pcd_idx = padZeros(loop_detector->scManager->polarcontexts_.size() - 1);
        pcl::io::savePCDFileBinary(saveNodePCDDirectory + pcd_idx + ".pcd", *keyframe->cloud);

        // Save per-point accumulation covariance alongside the PCD.
        // Format: N×6 float32 (cxx, cxy, cxz, cyy, cyz, czz) — upper triangle
        // of the symmetric 3×3 position covariance per point, in the same order
        // as the PCD points.  Load in Python with:
        //   cov = np.fromfile("000000.cov", dtype=np.float32).reshape(-1, 6)
        if (keyframe->traj_covariances) {
          const auto& covs = *keyframe->traj_covariances;
          std::string cov_path = saveNodePCDDirectory + pcd_idx + ".cov";
          std::ofstream cov_file(cov_path, std::ios::binary);
          if (cov_file.is_open()) {
            for (const auto& C : covs) {
              float buf[6] = {static_cast<float>(C(0,0)), static_cast<float>(C(0,1)),
                              static_cast<float>(C(0,2)), static_cast<float>(C(1,1)),
                              static_cast<float>(C(1,2)), static_cast<float>(C(2,2))};
              cov_file.write(reinterpret_cast<const char*>(buf), sizeof(buf));
            }
            cov_file.close();
          }
          // Free the per-point covariance vector IMMEDIATELY after writing to disk.
          // This dominates memory: each 3×3 Eigen::Matrix3d = 72 bytes per point;
          // for a 50K-point cloud that is ~3.6 MB per keyframe.  The .cov file
          // preserves the data offline; keeping it in RAM serves no further purpose.
          keyframe->traj_covariances = boost::none;
        }
      }

      // add pose node
      Eigen::Isometry3d odom = odom2map * keyframe->odom_scan2scan;
      // ********** Vertex of keyframess is contructed here ***********
      if (use_gtsam_) {
        const int vid = gtsam_graph_->add_se3_node(odom, keyframe->stamp.toSec());
        (void)vid;  // vid == keyframe->index by construction
        keyframe->node = nullptr;  // not used in GTSAM mode
      } else {
        keyframe->node = graph_slam->add_se3_node(odom);
      }
      keyframe_hash[keyframe->stamp] = keyframe;
      writeVertex(keyframe->index, odom);
      pgTimeSaveStream << keyframe->stamp.toSec() << std::endl;

      // Soft planar prior: gently pull every keyframe's absolute Z toward the
      // map ground plane (z = 0, the fixed first node).  4D radar has poor
      // elevation observability and drifts hundreds of metres in Z over a long
      // run; this unary prior bounds that drift WITHOUT forcing strict
      // planarity — with a stddev of a few metres the trajectory is free to
      // follow real slopes, while loop closures remain able to reshape Z.
      // Disabled in GTSAM mode (no unary-Z edge there); replaces the barometer
      // for platforms without one.
      if (!use_gtsam_ && private_nh.param<bool>("enable_planar_prior", false)) {
        const double planar_z_stddev =
            private_nh.param<double>("planar_prior_z_stddev", 2.0);
        Eigen::Vector1d z_target(0.0);  // map ground plane through the start
        Eigen::Vector1d planar_info(1.0 / (planar_z_stddev * planar_z_stddev));
        auto* z_edge = graph_slam->add_se3_prior_z_edge(keyframe->node, z_target, planar_info);
        graph_slam->add_robust_kernel(
            z_edge,
            private_nh.param<std::string>("planar_prior_robust_kernel", "Huber"),
            private_nh.param<double>("planar_prior_robust_kernel_size", 1.0));
        if (edge_log_.is_open()) {
          Eigen::Isometry3d T_z = Eigen::Isometry3d::Identity();
          T_z.translation().z() = z_target(0);
          edge_cov::Mat6 C_z = edge_cov::Mat6::Zero(), I_z = edge_cov::Mat6::Zero();
          C_z(5, 5) = planar_z_stddev * planar_z_stddev;
          I_z(2, 2) = planar_info(0);
          log_graph_edge("planar_z", keyframe->index, keyframe->index, keyframe->stamp.toSec(), keyframe->stamp.toSec(),
                         true, T_z, C_z, I_z, Eigen::Matrix<bool,6,1>::Constant(false), 1.0, 0, 0,
                         private_nh.param<std::string>("planar_prior_robust_kernel", "Huber"),
                         private_nh.param<double>("planar_prior_robust_kernel_size", 1.0));
        }
      }

      // fix the first node
      if(keyframes.empty() && new_keyframes.size() == 1) {
        if (!use_gtsam_ && private_nh.param<bool>("fix_first_node", false)) {
          Eigen::MatrixXd inf = Eigen::MatrixXd::Identity(6, 6);
          std::stringstream sst(private_nh.param<std::string>("fix_first_node_stddev", "1 1 1 1 1 1"));
          for(int i = 0; i < 6; i++) {
            double stddev = 1.0;
            sst >> stddev;
            inf(i, i) = 1.0 / stddev;
          }
          anchor_node = graph_slam->add_se3_node(Eigen::Isometry3d::Identity());
          anchor_node->setFixed(true);
          anchor_edge = graph_slam->add_se3_edge(anchor_node, keyframe->node, Eigen::Isometry3d::Identity(), inf);
          if (edge_log_.is_open())
            log_graph_edge("anchor", -1, keyframe->index, keyframe->stamp.toSec(), keyframe->stamp.toSec(), true,
                           Eigen::Isometry3d::Identity(), edge_cov::swap_blocks(edge_cov::Mat6(inf).inverse()), inf,
                           Eigen::Matrix<bool,6,1>::Constant(false), 1.0, 0, 0, "NONE", 0.0);
        }
      }
      
      if(i == 0 && keyframes.empty()) {
        continue;
      }

      /***** Scan-to-Scan Add edge to between consecutive keyframes *****/
      const auto& prev_keyframe = i == 0 ? keyframes.back() : keyframe_queue[i - 1];
      // relative pose between odom of previous frame and this frame R2=R12*R1 => R12 = inv(R2) * R1
      Eigen::Isometry3d relative_pose = keyframe->odom_scan2scan.inverse() * prev_keyframe->odom_scan2scan;
      // Build information matrix from scan-matching pose covariance if available,
      // otherwise fall back to the original constant noise model.
      // g2o EdgeSE3 order: [translation(0:2), rotation(3:5)]
      // ROS pose covariance order: [pos(0:2), att(3:5)] -> same mapping
      Eigen::MatrixXd information = Eigen::MatrixXd::Zero(6, 6);
      bool cov_used = false;
      {
        // Use the fitness-score-based covariance stored from the scan-matching
        // odometry message (set in cloud_callback).  The covariance is in ROS
        // convention [trans(0:2), rot(3:5)] which matches g2o EdgeSE3 layout.
        // Fall back to fixed values when not available.
        if (keyframe->odom_scan2scan_cov) {
          // odom_scan2scan_cov is the covariance of this scan relative to the
          // previous accepted vertex, a left perturbation there (registration
          // chain, scan_matching_odometry_nodelet / edge_covariance.hpp), i.e. in
          // the frame of this edge's error (vertices: current, previous).
          // It already IS the relative covariance for this edge — no averaging needed.
          Eigen::Matrix<double,6,6> rel_cov = *keyframe->odom_scan2scan_cov;

          // Upper bounds only (no floors), full or diagonal per
          // sm_edge_diagonal_only (edge_covariance.hpp).
          Eigen::Matrix<bool,6,1> bound;
          information = edge_cov::sm_edge_information(
              rel_cov, sm_edge_cov_clamp_,
              {sm_edge_max_stddev_x_, sm_edge_max_stddev_z_, sm_edge_max_stddev_q_},
              sm_edge_diagonal_only_, &bound);
          for (int ii = 0; ii < 6; ++ii) n_sm_edge_bound_[ii] += bound(ii);
          cov_used = true;
        }
        ++n_sm_edges_;
        if (!cov_used) {
          // No front-end covariance (first scans only): the weakest edge the
          // upper bounds allow.
          ++n_sm_edges_fallback_;
          const double info_x = 1.0 / (sm_edge_max_stddev_x_ * sm_edge_max_stddev_x_);
          const double info_z = 1.0 / (sm_edge_max_stddev_z_ * sm_edge_max_stddev_z_);
          const double info_q = 1.0 / (sm_edge_max_stddev_q_ * sm_edge_max_stddev_q_);
          information(0,0) = information(1,1) = info_x;  // horizontal translation
          information(2,2) = info_z;                     // vertical translation
          information(3,3) = information(4,4) = information(5,5) = info_q;  // rotation
        }
        ROS_INFO_STREAM_THROTTLE(30.0, "[sm_edge] edges " << n_sm_edges_ << ", no covariance "
          << n_sm_edges_fallback_ << ", at upper bound [x y z rx ry rz] " << n_sm_edge_bound_[0] << ' '
          << n_sm_edge_bound_[1] << ' ' << n_sm_edge_bound_[2] << ' ' << n_sm_edge_bound_[3] << ' '
          << n_sm_edge_bound_[4] << ' ' << n_sm_edge_bound_[5]);
      }

      // x_rio odometry edge information: relative SE3 between consecutive
      // keyframe nodes derived from the x_rio EKF pose, capturing both
      // Doppler-corrected translation and IMU-integrated rotation.  Computed
      // before the SM edge is added because the two may be fused
      // (odometry_edge_fusion); the edge itself is added below.  The buffers
      // keep every sample from the previous keyframe on however far the graph
      // runs behind (xrio_keep_from_), so the covariance does not depend on
      // when this flush runs.
      const bool add_xrio_edge = enable_xrio_edge_ && keyframe->xrio_pose && prev_keyframe->xrio_pose;
      Eigen::Isometry3d T_rel = Eigen::Isometry3d::Identity();
      Eigen::MatrixXd info_xrio = Eigen::MatrixXd::Identity(6, 6);
      bool xrio_cov_used = false;
      edge_cov::Mat6 xrio_cov_lie_logged = edge_cov::Mat6::Zero();  // graph_edge_log only
      int xrio_n_drift_logged = 0;
      if (add_xrio_edge) {
        T_rel = (*prev_keyframe->xrio_pose).inverse() * (*keyframe->xrio_pose);

        // Build information matrix from the x_rio EKF covariance when
        // available; otherwise fall back to the fixed launch-file stddevs.
        if (keyframe->xrio_cov && prev_keyframe->xrio_cov) {
          // Relative covariance of T_{K n} as a right perturbation at the current
          // vertex (the edge's error frame): the /rio/odom_drift increments
          // compounded with Ad(T_step^-1), plus the anchor velocity error
          // integrated over the interval and the translational random walk
          // (edge_cov::accumulate_xrio_drift_cov).
          const double t0 = prev_keyframe->stamp.toSec();
          const double t1 = keyframe->stamp.toSec();
          const Eigen::Matrix3d Sv = xrio_velocity_cov_at(t0);
          Eigen::Matrix<double,6,6> rel_cov_lie;
          int n_drift = 0;
          {
            std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
            rel_cov_lie = edge_cov::accumulate_xrio_drift_cov(xrio_drift_queue_, t0, t1, Sv, &n_drift,
                                                              xrio_edge_horizontal_density_,
                                                              xrio_edge_vertical_density_);
          }

          // Final PSD clamp guards numerical drift.
          {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eig(rel_cov_lie);
            Eigen::Matrix<double,6,6> D = eig.eigenvalues().cwiseMax(1e-10).asDiagonal();
            rel_cov_lie = eig.eigenvectors() * D * eig.eigenvectors().transpose();
          }
          xrio_cov_lie_logged = rel_cov_lie;
          xrio_n_drift_logged = n_drift;

          // Convert from Lie layout [phi(0:2), rho(3:5)] to ROS/g2o EdgeSE3 layout
          // [trans(0:2), rot(3:5)] for the information matrix inversion.
          Eigen::Matrix<double,6,6> rel_cov_ros = Eigen::Matrix<double,6,6>::Zero();
          rel_cov_ros.block<3,3>(0,0) = rel_cov_lie.block<3,3>(3,3);  // trans-trans
          rel_cov_ros.block<3,3>(0,3) = rel_cov_lie.block<3,3>(3,0);  // trans-rot
          rel_cov_ros.block<3,3>(3,0) = rel_cov_lie.block<3,3>(0,3);  // rot-trans
          rel_cov_ros.block<3,3>(3,3) = rel_cov_lie.block<3,3>(0,0);  // rot-rot

          if (n_drift > 0) {
            info_xrio = rel_cov_ros.inverse().eval();
            xrio_cov_used = true;
          } else {
            NODELET_WARN_THROTTLE(5.0, "x_rio edge: no /rio/odom_drift samples in [%.3f, %.3f]; "
                                       "using the fixed stddevs", t0, t1);
          }
        }
        if (!xrio_cov_used) {
          // Fallback to fixed launch-file stddevs
          info_xrio = Eigen::MatrixXd::Identity(6, 6);
          info_xrio.block<3,3>(0,0) *=
              1.0 / (xrio_edge_trans_stddev_ * xrio_edge_trans_stddev_);
          info_xrio.block<3,3>(3,3) *=
              1.0 / (xrio_edge_rot_stddev_ * xrio_edge_rot_stddev_);
        }
      }

      // Fusion of the two odometry edges (edge_cov::OdomEdgeFusion): their
      // information is scaled by (w_sm, w_xrio); only when both carry their own
      // covariance.  An edge whose weight is 0 is exported but not added.
      double w_sm = 1.0, w_xrio = 1.0;
      if (odom_edge_fusion_ != edge_cov::OdomEdgeFusion::Independent && enable_sm_edge_ && cov_used && xrio_cov_used) {
        std::tie(w_sm, w_xrio) = edge_cov::odom_edge_weights(
            odom_edge_fusion_, edge_cov::Mat6(information), edge_cov::Mat6(info_xrio),
            relative_pose.inverse().matrix());
        information *= w_sm;
        info_xrio *= w_xrio;
        ++n_odom_edges_fused_;
        sum_w_sm_ += w_sm;
        ROS_INFO_STREAM_THROTTLE(30.0, "[odometry_edge_fusion] intervals fused " << n_odom_edges_fused_
          << ", mean SM weight " << sum_w_sm_ / n_odom_edges_fused_);
      }

      // enable_sm_edge false (an x_rio-only back end): the edge is neither added
      // nor exported; the keyframes are the same.
      if (enable_sm_edge_ && w_sm > 0.0) {
        if (use_gtsam_) {
          // GTSAM BetweenFactor<Pose3>(k1,k2,measurement): measurement = k1⁻¹·k2
          // Must match g2o edge direction: new→old with rel = new⁻¹·old
          gtsam_graph_->add_se3_edge(keyframe->index, prev_keyframe->index, relative_pose, information);
        } else {
          auto edge = graph_slam->add_se3_edge(keyframe->node, prev_keyframe->node, relative_pose, information);
          graph_slam->add_robust_kernel(edge, private_nh.param<std::string>("odometry_edge_robust_kernel", "NONE"),
                                        private_nh.param<double>("odometry_edge_robust_kernel_size", 1.0) * std::sqrt(w_sm));
        }
      }
      if (enable_sm_edge_)
        writeEdge({prev_keyframe->index, keyframe->index}, relative_pose.inverse(), information);
      if (edge_log_.is_open()) {
        // The covariance before the upper bounds and the bound flags, recomputed
        // with the same inputs as above.
        Eigen::Matrix<bool,6,1> bound = Eigen::Matrix<bool,6,1>::Constant(false);
        edge_cov::Mat6 C_sm;
        if (cov_used) {
          edge_cov::sm_edge_information(*keyframe->odom_scan2scan_cov, sm_edge_cov_clamp_,
                                        {sm_edge_max_stddev_x_, sm_edge_max_stddev_z_, sm_edge_max_stddev_q_},
                                        sm_edge_diagonal_only_, &bound);
          C_sm = edge_cov::swap_blocks(*keyframe->odom_scan2scan_cov);
        } else {
          C_sm = edge_cov::swap_blocks(edge_cov::Mat6(information).inverse());
        }
        log_graph_edge(cov_used ? "sm" : "sm_fallback", keyframe->index, prev_keyframe->index,
                       keyframe->stamp.toSec(), prev_keyframe->stamp.toSec(), enable_sm_edge_ && w_sm > 0.0,
                       relative_pose, C_sm, information, bound, w_sm, keyframe->n_odom_msgs, 0,
                       private_nh.param<std::string>("odometry_edge_robust_kernel", "NONE"),
                       private_nh.param<double>("odometry_edge_robust_kernel_size", 1.0) * std::sqrt(w_sm));
      }


      if (enable_preintegration){
        // Add Preintegration edge
        geometry_msgs::Transform relative_trans = keyframe->trans_integrated;
        g2o::SE3Quat relative_se3quat ( Eigen::Quaterniond(relative_trans.rotation.w, relative_trans.rotation.x, relative_trans.rotation.y, relative_trans.rotation.z), 
                                        Eigen::Vector3d(relative_trans.translation.x, relative_trans.translation.y, relative_trans.translation.z));
        Eigen::Isometry3d relative_isometry = transform2isometry(relative_trans);
        Eigen::MatrixXd information_integ = Eigen::MatrixXd::Identity(6, 6);
        information_integ <<  1.0 / preinteg_trans_stddev, 0, 0, 0, 0, 0,
                              0, 1.0 / preinteg_trans_stddev, 0, 0, 0, 0,
                              0, 0, 1.0 / preinteg_trans_stddev, 0, 0, 0,
                              0, 0, 0, 1.0 / preinteg_orient_stddev, 0, 0,
                              0, 0, 0, 0, 1.0 / preinteg_orient_stddev, 0,
                              0, 0, 0, 0, 0, 1.0 / preinteg_orient_stddev;
        if (use_gtsam_) {
          gtsam_graph_->add_se3_edge(prev_keyframe->index, keyframe->index, relative_isometry, information_integ);
        } else {
          auto edge_integ = graph_slam->add_se3_edge(prev_keyframe->node, keyframe->node, relative_isometry, information_integ);
          graph_slam->add_robust_kernel(edge_integ, private_nh.param<std::string>("integ_edge_robust_kernel", "NONE"), private_nh.param<double>("integ_edge_robust_kernel_size", 1.0));
        }
      }

      // x_rio odometry edge (information computed above, before the SM edge).
      if (add_xrio_edge) {
        if (w_xrio > 0.0) {
          if (use_gtsam_) {
            gtsam_graph_->add_se3_edge(prev_keyframe->index, keyframe->index, T_rel, info_xrio);
          } else {
            auto edge_xrio = graph_slam->add_se3_edge(
                prev_keyframe->node, keyframe->node, T_rel, info_xrio);
            graph_slam->add_robust_kernel(
                edge_xrio,
                private_nh.param<std::string>("xrio_edge_robust_kernel", "Huber"),
                private_nh.param<double>("xrio_edge_robust_kernel_size", 1.0) * std::sqrt(w_xrio));
          }
        }
        // Write xrio edge to g2o file so it appears in the exported pose graph
        writeEdge({prev_keyframe->index, keyframe->index}, T_rel, info_xrio);
        if (edge_log_.is_open())
          log_graph_edge(xrio_cov_used ? "xrio" : "xrio_fixed", prev_keyframe->index, keyframe->index,
                         prev_keyframe->stamp.toSec(), keyframe->stamp.toSec(), w_xrio > 0.0, T_rel,
                         xrio_cov_used ? xrio_cov_lie_logged
                                       : edge_cov::swap_blocks(edge_cov::Mat6(info_xrio).inverse()),
                         info_xrio, Eigen::Matrix<bool,6,1>::Constant(false), w_xrio, keyframe->n_odom_msgs,
                         xrio_n_drift_logged, private_nh.param<std::string>("xrio_edge_robust_kernel", "Huber"),
                         private_nh.param<double>("xrio_edge_robust_kernel_size", 1.0) * std::sqrt(w_xrio));
      }

      // Doppler velocity edge: soft translation constraint from radar ego-velocity
      // Constrains only the translational component of the relative pose.
      if (keyframe->ego_vel.has_value() && prev_keyframe->ego_vel.has_value()) {
        const double dt = (keyframe->stamp - prev_keyframe->stamp).toSec();
        if (dt > 0.01 && dt < 2.0) {
          // Expected displacement: v_prev * dt (body-frame)
          const auto& v = prev_keyframe->ego_vel->twist.linear;
          Eigen::Vector3d vel_body(v.x, v.y, v.z);
          Eigen::Isometry3d T_doppler = Eigen::Isometry3d::Identity();
          T_doppler.translation() = vel_body * dt;

          // Build 6x6 information from velocity covariance (indices 0,7,14 = diag for vx,vy,vz)
          const auto& vcov = prev_keyframe->ego_vel->covariance;
          Eigen::Matrix3d Sigma_v;
          Sigma_v << vcov[0], vcov[1],  vcov[2],
                     vcov[6], vcov[7],  vcov[8],
                     vcov[12],vcov[13], vcov[14];
          // Sigma_position = Sigma_v * dt^2  ->  Omega_position = Sigma_v^{-1} / dt^2
          const double det_v = Sigma_v.determinant();
          if (det_v > 1e-30) {
            Eigen::Matrix3d Omega_v = Sigma_v.inverse() / (dt * dt);
            Eigen::MatrixXd info_doppler = Eigen::MatrixXd::Zero(6, 6);
            info_doppler.block<3,3>(0,0) = Omega_v;  // translational block only
            if (use_gtsam_) {
              gtsam_graph_->add_se3_edge(prev_keyframe->index, keyframe->index, T_doppler, info_doppler);
            } else {
              auto edge_doppler = graph_slam->add_se3_edge(prev_keyframe->node, keyframe->node, T_doppler, info_doppler);
              graph_slam->add_robust_kernel(edge_doppler, "Huber", 1.0);
            }
          }
        }
      }    }

    std_msgs::Header read_until;
    read_until.stamp = keyframe_queue[num_processed]->stamp + ros::Duration(10, 0);
    read_until.frame_id = points_topic;
    read_until_pub.publish(read_until);
    read_until.frame_id = "/filtered_points";
    read_until_pub.publish(read_until);

    // The last keyframe taken is the previous keyframe of the next x_rio
    // edge: the x_rio buffers keep everything from it on.
    {
      std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
      xrio_keep_from_ = keyframe_queue[num_processed]->stamp.toSec() - kXrioKeepMargin;
    }

    keyframe_queue.erase(keyframe_queue.begin(), keyframe_queue.begin() + num_processed + 1);
    return true;
  }


  /**
   * @brief Back-end Optimization. This methods adds all the data in the queues to the pose graph, and then optimizes the pose graph
   * @param event
   */
  void optimization_timer_callback(const ros::TimerEvent& event) {
    std::lock_guard<std::mutex> lock(main_thread_mutex);
    // whole update cycle, counted only when it has work (count: keyframes added)
    rio::TimingLog::Scope timed_cycle(timing_, "cycle", ros::Time::now().toSec());
    const auto t_flush = rio::TimingLog::now();

    // add keyframes_ and floor coeffs in the queues to the pose graph
    bool keyframe_updated = flush_keyframe_queue();
    if (keyframe_updated && !new_keyframes.empty()) {
      timing_.record("flush", t_flush, new_keyframes.back()->stamp.toSec(), static_cast<long>(new_keyframes.size()));
      timed_cycle.setCount(static_cast<long>(new_keyframes.size()));
    }

    if(!keyframe_updated) {
      std_msgs::Header read_until;
      read_until.stamp = ros::Time::now() + ros::Duration(30, 0);
      read_until.frame_id = points_topic;
      read_until_pub.publish(read_until);
      read_until.frame_id = "/filtered_points";
      read_until_pub.publish(read_until);
    }

    if (use_gtsam_) {
      // GTSAM mode: GPS and barometer edges not supported; skip flushing.
      if(!keyframe_updated) {
        timed_cycle.cancel();
        return;
      }
    } else {
      if(!keyframe_updated & !flush_gps_queue() & !flush_barometer_queue()) {
        timed_cycle.cancel();
        return;
      }
    }
    
    // loop detection
    // NOTE: detect() searches candidates only among `keyframes`, not among the
    // other members of the new_keyframes batch, and gates them on the LIVE
    // optimised estimates. Both make the result depend on how the timer batched
    // keyframes. Set max_keyframes_per_update:=1 (with reg_num_threads:=1 and a
    // frozen front end) when a reproducible run is required.
    if(private_nh.param<bool>("enable_loop_closure", false)){
      const auto t_detect = rio::TimingLog::now();
      const long n_new = static_cast<long>(new_keyframes.size());
      std::vector<Loop::Ptr> loops = loop_detector->detect(keyframes, new_keyframes, *graph_slam);
      timing_.record("loop_detect", t_detect, ros::Time::now().toSec(), n_new);
    }

    // Copy "new_keyframes_" to vector  "keyframes_", "new_keyframes_" was used for loop detaction
    std::copy(new_keyframes.begin(), new_keyframes.end(), std::back_inserter(keyframes));
    new_keyframes.clear();

    // Release cloud data from keyframes that are too old to be loop-closure
    // candidates.  The g2o graph vertex (keyframe->node) is retained so the
    // optimizer can still update their poses; only the raw PCL cloud (which
    // dominates memory) is freed.  We keep clouds for the most recent
    // max_loop_closure_candidates keyframes so that loop-closure ICP still has
    // target data if enable_loop_closure is ever turned on.
    // NOTE: keep ALL clouds so loop closures can be found on any vertex.
    // {
    //   const int max_loop_closure_candidates =
    //       private_nh.param<int>("max_cloud_retention_keyframes", 200);
    //   const int n = static_cast<int>(keyframes.size());
    //   if (n > max_loop_closure_candidates) {
    //     for (int ki = 0; ki < n - max_loop_closure_candidates; ++ki) {
    //       if (keyframes[ki]->cloud) {
    //         keyframes[ki]->cloud.reset();  // free the ConstPtr → PCL cloud freed
    //       }
    //       if (keyframes[ki]->traj_covariances) {
    //         keyframes[ki]->traj_covariances = boost::none;
    //       }
    //     }
    //   }
    // }

    if(private_nh.param<bool>("enable_loop_closure", false))
      addLoopFactor();

    // move the first node / position to the current estimate of the first node pose
    // so the first node moves freely while trying to stay around the origin.
    // Disabled when sliding window is active — the window anchor replaces this.
    // Also disabled in GTSAM mode (PriorFactor handles anchoring).
    if(!use_gtsam_ && anchor_node && private_nh.param<bool>("fix_first_node_adaptive", true)
       && !graph_slam->use_sliding_window_) {
      Eigen::Isometry3d anchor_target = static_cast<g2o::VertexSE3*>(anchor_edge->vertices()[1])->estimate();
      anchor_node->setEstimate(anchor_target);
    }

    // optimize the pose graph
    int num_iterations = private_nh.param<int>("g2o_solver_num_iterations", 1024);
    clock_t start_ms = clock();

    if (use_gtsam_) {
      // GTSAM incremental optimisation (sliding window via marginalisation).
      // Each vertex was stamped with its own keyframe time in add_se3_node();
      // the smoother uses those individual stamps for correct ordering.
      gtsam_graph_->optimize();
    } else {
      // ---- Full-graph solve triggers ----
      // (a) loop closure spanning outside the active window, or
      // (b) periodic resolve — either every full_solve_keyframe_interval_
      //     optimisation cycles (DETERMINISTIC, preferred) or every
      //     full_solve_interval_ seconds (legacy, clock-driven).
      //
      // The clock-driven variant makes runs non-reproducible: the sim clock
      // advances with playback while keyframe processing speed depends on CPU
      // load, so the full solve lands at a different point in the keyframe
      // sequence each run (observed identical loop counts but ATE 1.19 vs 1.46).
      // The count-driven variant fires at the same place in the sequence every
      // time. Set full_solve_keyframe_interval > 0 to use it (it takes priority).
      //
      // Only meaningful with the sliding window on; when it is off,
      // sliding_window_optimize() already solves the full graph each cycle.
      ros::Time now = ros::Time::now();
      if (last_full_solve_time_.isZero()) last_full_solve_time_ = now;
      ++cycles_since_full_solve_;

      bool periodic_full_due = false;
      if (graph_slam->use_sliding_window_) {
        if (full_solve_keyframe_interval_ > 0) {
          periodic_full_due = cycles_since_full_solve_ >= full_solve_keyframe_interval_;
        } else if (full_solve_interval_ > 0.0) {
          periodic_full_due = (now - last_full_solve_time_).toSec() >= full_solve_interval_;
        }
      }

      if (loop_closure_needs_full_solve_ || periodic_full_due) {
        // A loop closure must propagate a large correction (full budget); a
        // periodic resolve only refreshes drift on a near-converged graph (small
        // budget) and must NOT stall the timer for seconds.
        const bool is_loop = loop_closure_needs_full_solve_;
        const int iters = is_loop ? full_solve_iterations_ : full_solve_iterations_periodic_;
        NODELET_INFO("Full-graph solve (%d iters) [%s]", iters,
                     is_loop ? "loop closure" : "periodic");
        const auto t_full = rio::TimingLog::now();
        graph_slam->optimize_full_graph(iters);
        timing_.record(is_loop ? "full_solve_loop" : "full_solve_periodic", t_full, now.toSec(), iters);
        loop_closure_needs_full_solve_ = false;
        last_full_solve_time_ = now;
        cycles_since_full_solve_ = 0;
      }

      // ---- Main optimisation (sliding window or full graph) ----
      const auto t_window = rio::TimingLog::now();
      graph_slam->sliding_window_optimize(num_iterations);
      timing_.record("window_solve", t_window, now.toSec(), num_iterations);
    }

    clock_t end_ms = clock();
    double time_used = double(end_ms - start_ms) / CLOCKS_PER_SEC;
    opt_time.push_back(time_used);
    if (opt_time.size() > 1000)
      opt_time.erase(opt_time.begin(), opt_time.begin() + static_cast<int>(opt_time.size()) - 1000);

    // ── Memory diagnostic: log RSS, heap, and data-structure sizes every ~10 s ──
    {
      static int diag_counter = 0;
      if (++diag_counter >= 20) {  // 20 × 0.5s graph_update_interval = 10 s
        diag_counter = 0;

        // Read /proc/self/status for VmRSS, VmData, VmStk
        long rss_kb = 0, data_kb = 0, stk_kb = 0;
        {
          std::ifstream status("/proc/self/status");
          std::string line;
          while (std::getline(status, line)) {
            if (line.compare(0, 6, "VmRSS:") == 0)
              sscanf(line.c_str(), "VmRSS: %ld", &rss_kb);
            else if (line.compare(0, 7, "VmData:") == 0)
              sscanf(line.c_str(), "VmData: %ld", &data_kb);
            else if (line.compare(0, 6, "VmStk:") == 0)
              sscanf(line.c_str(), "VmStk: %ld", &stk_kb);
          }
        }
        const double rss_mb  = static_cast<double>(rss_kb)  / 1024.0;
        const double data_mb = static_cast<double>(data_kb) / 1024.0;
        const double stk_mb  = static_cast<double>(stk_kb)  / 1024.0;

        // Sum approximate bytes in keyframe clouds that are still alive
        size_t cloud_alive = 0, cloud_total_pts = 0;
        for (const auto& kf : keyframes) {
          if (kf->cloud) {
            ++cloud_alive;
            cloud_total_pts += kf->cloud->size();
          }
        }
        // pcl::PointXYZI has two EIGEN_ALIGN16 unions (x/y/z/pad + intensity/pad) = 32 bytes
        const double cloud_mb = static_cast<double>(cloud_total_pts) * 32.0 / (1024.0 * 1024.0);

        // ScanContext descriptor memory (rings × sectors × sizeof(double))
        const size_t sc_count = loop_detector->scManager->polarcontexts_.size();
        const double sc_mb = static_cast<double>(sc_count) * 20.0 * 60.0 * 8.0 / (1024.0 * 1024.0);

        // xrio odom queue
        size_t xrio_qsize = 0;
        {
          std::lock_guard<std::mutex> lock(xrio_odom_mutex_);
          xrio_qsize = xrio_odom_queue_.size();
        }
        // GTSAM vertex count
        const int gv = gtsam_graph_ ? gtsam_graph_->num_vertices() : 0;

        // Unaccounted = total data segment minus everything we can name
        const double accounted_mb = cloud_mb + sc_mb + static_cast<double>(xrio_qsize) * 0.001;
        const double unaccounted_mb = data_mb - accounted_mb;

        NODELET_INFO("[MEM] RSS=%.0f MB  data=%.0f MB  stk=%.1f MB  "
                     "keyframes=%zu  clouds=%zu(~%.0f MB)  SC=%zu(~%.1f MB)  "
                     "xrio_q=%zu  gtsam_v=%d  unaccounted=%.0f MB  opt=%.3f s",
                     rss_mb, data_mb, stk_mb,
                     keyframes.size(), cloud_alive, cloud_mb, sc_count, sc_mb,
                     xrio_qsize, gv, unaccounted_mb, time_used);
      }
    }

    //********** publish tf **********
    const auto& keyframe = keyframes.back();
    // RadarOdom_to_base = map_to_base * map_to_RadarOdom^(-1)
    Eigen::Isometry3d map2base_est = use_gtsam_
        ? gtsam_graph_->get_pose(keyframe->index)
        : keyframe->node->estimate();
    Eigen::Isometry3d trans = map2base_est * keyframe->odom_scan2scan.inverse();
    Eigen::Isometry3d map2base_trans = map2base_est;
    trans_odom2map_mutex.lock();
    trans_odom2map = trans.matrix();
    // map2base_incremental = map2base_last^(-1) * map2base_this 
    trans_aftmapped_incremental = trans_aftmapped.inverse() * map2base_trans;
    trans_aftmapped = map2base_trans;
    trans_odom2map_mutex.unlock();

    // Update the lightweight snapshot so cloud_callback can read the latest
    // keyframe odom + optimized estimate WITHOUT locking main_thread_mutex.
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex);
      snapshot_odom = keyframe->odom_scan2scan;
      snapshot_estimate = map2base_est;
      snapshot_valid = true;
    }

    std::vector<KeyFrameSnapshot::Ptr> snapshot(keyframes.size());
    if (use_gtsam_) {
      std::transform(keyframes.begin(), keyframes.end(), snapshot.begin(),
          [this](const KeyFrame::Ptr& k) {
            pcl::PointCloud<PointT>::ConstPtr raw =
                use_raw_cloud_for_map_ ? find_raw_cloud(k->stamp) : nullptr;
            const Eigen::Isometry3d pose = gtsam_graph_->get_pose(k->index);
            if (raw) {
              return std::make_shared<KeyFrameSnapshot>(pose, raw);
            } else {
              return std::make_shared<KeyFrameSnapshot>(pose, k->cloud);
            }
          });
    } else {
      std::transform(keyframes.begin(), keyframes.end(), snapshot.begin(),
          [this](const KeyFrame::Ptr& k) {
            pcl::PointCloud<PointT>::ConstPtr raw =
                use_raw_cloud_for_map_ ? find_raw_cloud(k->stamp) : nullptr;
            return std::make_shared<KeyFrameSnapshot>(k, raw);
          });
    }

    keyframes_snapshot_mutex.lock();
    keyframes_snapshot.swap(snapshot);
    keyframes_snapshot_mutex.unlock();
    graph_updated = true;

    // Periodically return freed heap pages to the OS.
    // malloc_trim(0) is a no-op when libtcmalloc_minimal is LD_PRELOADED
    // (it does not export that symbol, so glibc's version runs on an
    // essentially empty brk heap).  We therefore prefer tcmalloc's own
    // MallocExtension_ReleaseFreeMemory(), which actually walks the page heap
    // and returns free spans via madvise/munmap.  The weak-symbol declaration
    // at the top of this file makes it a zero-cost no-op if tcmalloc is absent.
    static int trim_counter = 0;
    if (++trim_counter >= 10) {   // every ~5 s at graph_update_interval=0.5s
      if (MallocExtension_ReleaseFreeMemory != nullptr)
        MallocExtension_ReleaseFreeMemory();
      else
        malloc_trim(0);
      trim_counter = 0;
    }

    // Publish After-Mapped Odometry
    nav_msgs::Odometry aft = isometry2odom(keyframe->stamp, trans_aftmapped, mapFrame, odometryFrame);
    aftmapped_odom_pub.publish(aft);

    // Publish After-Mapped Odometry Incrementation
    nav_msgs::Odometry aft_incre = isometry2odom(keyframe->stamp, trans_aftmapped_incremental, mapFrame, odometryFrame);
    aftmapped_odom_incremenral_pub.publish(aft_incre);

    // Publish /odom to /base_link
    if(odom2base_pub.getNumSubscribers()) {  // Returns the number of subscribers that are currently connected to this Publisher
      geometry_msgs::TransformStamped ts = matrix2transform(keyframe->stamp, trans.matrix(), mapFrame, odometryFrame);
      odom2base_pub.publish(ts);
    }

    if(markers_pub.getNumSubscribers()) {
      auto markers = create_marker_array(ros::Time::now());
      markers_pub.publish(markers);
    }

    // Publish the fully optimized trajectory: all keyframe poses at their current
    // g2o estimates.  This is retroactively corrected after every loop closure,
    // so the final published message is the true globally optimized trajectory.
    if(optimized_path_pub.getNumSubscribers() || optimized_path_pub.isLatched()) {
      nav_msgs::Path opt_path;
      opt_path.header.stamp = keyframe->stamp;
      opt_path.header.frame_id = mapFrame;
      opt_path.poses.reserve(keyframes.size());
      for(const auto& kf : keyframes) {
        const Eigen::Isometry3d est = use_gtsam_
            ? gtsam_graph_->get_pose(kf->index)
            : kf->node->estimate();
        const Eigen::Vector3d    t   = est.translation();
        const Eigen::Quaterniond q(est.rotation());
        geometry_msgs::PoseStamped ps;
        ps.header.stamp    = kf->stamp;
        ps.header.frame_id = mapFrame;
        ps.pose.position.x = t.x();
        ps.pose.position.y = t.y();
        ps.pose.position.z = t.z();
        ps.pose.orientation.x = q.x();
        ps.pose.orientation.y = q.y();
        ps.pose.orientation.z = q.z();
        ps.pose.orientation.w = q.w();
        opt_path.poses.push_back(ps);
      }
      optimized_path_pub.publish(opt_path);
    }
  }

  // Helper: get the current optimised pose of a keyframe regardless of backend.
  Eigen::Isometry3d getKeyframePose(const KeyFrame::Ptr& kf) const {
    if (use_gtsam_) return gtsam_graph_->get_pose(kf->index);
    return kf->node->estimate();
  }

  void addLoopFactor()
  {
    if (loop_detector->loopIndexQueue.empty())
      return;

    // Determine if any loop closure spans outside the active window.
    // When sliding window is active, a loop closure that connects to a vertex
    // older than window_start requires a full-graph solve to propagate the
    // correction into the window.  (g2o only; GTSAM handles marginalisation.)
    loop_closure_needs_full_solve_ = false;
    if (!use_gtsam_ && graph_slam->use_sliding_window_) {
      int total = static_cast<int>(graph_slam->all_se3_vertices_.size());
      int window_start = std::max(0, total - graph_slam->window_size_);
      for (size_t i = 0; i < loop_detector->loopIndexQueue.size(); ++i) {
        int idxFrom = loop_detector->loopIndexQueue[i].first;
        int idxTo   = loop_detector->loopIndexQueue[i].second;
        if (idxFrom < window_start || idxTo < window_start) {
          loop_closure_needs_full_solve_ = true;
          break;
        }
      }
    }

    for (int i = 0; i < (int)loop_detector->loopIndexQueue.size(); ++i){
      int indexFrom = loop_detector->loopIndexQueue[i].first;
      int indexTo = loop_detector->loopIndexQueue[i].second;
      Eigen::Isometry3d poseBetween = loop_detector->loopPoseQueue[i];
      // ICP fitness-score-based information matrix from loop detector.
      // Uses the same InformationMatrixCalculator (min_stddev_x/q etc.) as
      // configured for scan-matching, so good loop closures get strong info
      // and poor ones are automatically down-weighted.
      Eigen::MatrixXd information_matrix = loop_detector->loopInfoQueue[i] * loop_closure_info_scale_;
      if (use_gtsam_) {
        gtsam_graph_->add_se3_edge(indexFrom, indexTo, poseBetween, information_matrix);
      } else {
        auto edge = graph_slam->add_se3_edge(keyframes[indexFrom]->node, keyframes[indexTo]->node, poseBetween, information_matrix);
        graph_slam->add_robust_kernel(edge, private_nh.param<std::string>("loop_closure_edge_robust_kernel", "NONE"), private_nh.param<double>("loop_closure_edge_robust_kernel_size", 1.0));
      }
      writeEdge({indexFrom, indexTo}, poseBetween, information_matrix);
      if (edge_log_.is_open())
        log_graph_edge("loop", indexFrom, indexTo, keyframes[indexFrom]->stamp.toSec(),
                       keyframes[indexTo]->stamp.toSec(), true, poseBetween,
                       edge_cov::swap_blocks(edge_cov::Mat6(information_matrix).inverse()), information_matrix,
                       Eigen::Matrix<bool,6,1>::Constant(false), 1.0, 0, 0,
                       private_nh.param<std::string>("loop_closure_edge_robust_kernel", "NONE"),
                       private_nh.param<double>("loop_closure_edge_robust_kernel_size", 1.0));
    }
    loop_detector->loopIndexQueue.clear();
    loop_detector->loopPoseQueue.clear();
    loop_detector->loopInfoQueue.clear();
  }

  void writeVertex(const int node_idx, const Eigen::Isometry3d& pose) {
    if (!pgSaveStream.is_open()) {
      NODELET_ERROR_ONCE("pgSaveStream is not open – vertices will not be saved!");
      return;
    }
    Eigen::Vector3d t = pose.translation();
    Eigen::Quaterniond q(pose.rotation());
    q.normalize();
    pgSaveStream << "VERTEX_SE3:QUAT " << node_idx << " "
      << t.x() << " " << t.y() << " " << t.z() << " "
      << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }

  void writeEdge(const std::pair<int, int> node_idx_pair, const Eigen::Isometry3d& relPose, const Eigen::MatrixXd& information) {
    if (!pgSaveStream.is_open()) {
      NODELET_ERROR_ONCE("pgSaveStream is not open – edges will not be saved!");
      return;
    }
    Eigen::Vector3d t = relPose.translation();
    Eigen::Quaterniond q(relPose.rotation());
    q.normalize();
    pgSaveStream << "EDGE_SE3:QUAT " << node_idx_pair.first << " " << node_idx_pair.second << " "
      << t.x() << " " << t.y() << " " << t.z() << " "
      << q.x() << " " << q.y() << " " << q.z() << " " << q.w();
    // Append the 6 diagonal elements of the information matrix
    for (int i = 0; i < 6; ++i) {
      pgSaveStream << " " << information(i, i);
    }
    pgSaveStream << std::endl;
  }

  // One row of graph_edge_log (columns in onInit).
  void log_graph_edge(const char* type, int v0, int v1, double stamp0, double stamp1, bool added,
                      const Eigen::Isometry3d& T, const edge_cov::Mat6& C_lie, const Eigen::MatrixXd& info_ros,
                      const Eigen::Matrix<bool,6,1>& bound, double weight, int n_odom_msgs, int n_drift,
                      const std::string& kernel, double kernel_size) {
    const Eigen::Vector3d t = T.translation();
    const Eigen::Quaterniond q(T.rotation());
    edge_log_ << type << ',' << v0 << ',' << v1 << ',' << stamp0 << ',' << stamp1 << ',' << int(added) << ','
              << t.x() << ',' << t.y() << ',' << t.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) edge_log_ << ',' << C_lie(r, c);
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) edge_log_ << ',' << info_ros(r, c);
    for (int k = 0; k < 6; ++k) edge_log_ << ',' << int(bound(k));
    edge_log_ << ',' << weight << ',' << n_odom_msgs << ',' << n_drift << ',' << kernel << ',' << kernel_size << '\n';
    edge_log_.flush();
  }

  /**
   * @brief generate map point cloud and publish it
   * @param event
   */
  void map_points_publish_timer_callback(const ros::TimerEvent& event) {
    if(!map_points_pub.getNumSubscribers() || !graph_updated) {
      return;
    }
    std::vector<KeyFrameSnapshot::Ptr> snapshot;
    keyframes_snapshot_mutex.lock();
    snapshot = keyframes_snapshot;
    keyframes_snapshot_mutex.unlock();

    auto cloud = map_cloud_generator->generate(snapshot, map_cloud_resolution);
    if(!cloud) {
      return;
    }
    cloud->header.frame_id = mapFrame;
    cloud->header.stamp = snapshot.back()->cloud->header.stamp;

    sensor_msgs::PointCloud2Ptr cloud_msg(new sensor_msgs::PointCloud2());
    pcl::toROSMsg(*cloud, *cloud_msg);

    map_points_pub.publish(cloud_msg);
  }

  /**
   * @brief create visualization marker
   * @param stamp
   * @return
   */
  visualization_msgs::MarkerArray create_marker_array(const ros::Time& stamp) const {
    visualization_msgs::MarkerArray markers;
    if (show_sphere)
      markers.markers.resize(5);
    else
      markers.markers.resize(4);

    // loop edges
    visualization_msgs::Marker& loop_marker = markers.markers[0];
    loop_marker.header.frame_id = mapFrame;
    loop_marker.header.stamp = stamp;
    loop_marker.action = visualization_msgs::Marker::ADD;
    loop_marker.type = visualization_msgs::Marker::LINE_LIST;
    loop_marker.ns = "loop_edges";
    loop_marker.id = 1;
    loop_marker.pose.orientation.w = 1;
    loop_marker.scale.x = 0.1; loop_marker.scale.y = 0.1; loop_marker.scale.z = 0.1;
    loop_marker.color.r = 0.9; loop_marker.color.g = 0.9; loop_marker.color.b = 0;
    loop_marker.color.a = 1;
    for (auto it = loop_detector->loopIndexContainer.begin(); it != loop_detector->loopIndexContainer.end(); ++it)
    {
      int key_cur = it->first;
      int key_pre = it->second;
      geometry_msgs::Point p;
      Eigen::Vector3d pos = getKeyframePose(keyframes[key_cur]).translation();
      p.x = pos.x();
      p.y = pos.y();
      p.z = pos.z();
      loop_marker.points.push_back(p);
      pos = getKeyframePose(keyframes[key_pre]).translation();
      p.x = pos.x();
      p.y = pos.y();
      p.z = pos.z();
      loop_marker.points.push_back(p);
    }

    // node markers
    visualization_msgs::Marker& traj_marker = markers.markers[1];
    traj_marker.header.frame_id = mapFrame;
    traj_marker.header.stamp = stamp;
    traj_marker.ns = "nodes";
    traj_marker.id = 0;
    traj_marker.type = visualization_msgs::Marker::SPHERE_LIST;

    traj_marker.pose.orientation.w = 1.0;
    traj_marker.scale.x = traj_marker.scale.y = traj_marker.scale.z = 0.3;

    visualization_msgs::Marker& imu_marker = markers.markers[2];
    imu_marker.header = traj_marker.header;
    imu_marker.ns = "imu";
    imu_marker.id = 1;
    imu_marker.type = visualization_msgs::Marker::SPHERE_LIST;

    imu_marker.pose.orientation.w = 1.0;
    imu_marker.scale.x = imu_marker.scale.y = imu_marker.scale.z = 0.75;

    traj_marker.points.resize(keyframes.size());
    traj_marker.colors.resize(keyframes.size());
    for(size_t i = 0; i < keyframes.size(); i++) {
      Eigen::Vector3d pos = getKeyframePose(keyframes[i]).translation();
      traj_marker.points[i].x = pos.x();
      traj_marker.points[i].y = pos.y();
      traj_marker.points[i].z = pos.z();

      double p = static_cast<double>(i) / keyframes.size();
      traj_marker.colors[i].r = 0.0;//1.0 - p;
      traj_marker.colors[i].g = 1.0;//p;
      traj_marker.colors[i].b = 0.0;
      traj_marker.colors[i].a = 1.0;

      if(keyframes[i]->acceleration) {
        Eigen::Vector3d pos = getKeyframePose(keyframes[i]).translation();
        geometry_msgs::Point point;
        point.x = pos.x();
        point.y = pos.y();
        point.z = pos.z();

        std_msgs::ColorRGBA color;
        color.r = 0.0;
        color.g = 0.0;
        color.b = 1.0;
        color.a = 0.1;

        imu_marker.points.push_back(point);
        imu_marker.colors.push_back(color);
      }
    }

    // edge markers
    visualization_msgs::Marker& edge_marker = markers.markers[3];
    edge_marker.header.frame_id = mapFrame;
    edge_marker.header.stamp = stamp;
    edge_marker.ns = "edges";
    edge_marker.id = 2;
    edge_marker.type = visualization_msgs::Marker::LINE_LIST;

    edge_marker.pose.orientation.w = 1.0;
    edge_marker.scale.x = 0.05;

    edge_marker.points.resize(graph_slam->graph->edges().size() * 2);
    edge_marker.colors.resize(graph_slam->graph->edges().size() * 2);

    auto edge_itr = graph_slam->graph->edges().begin();
    for(int i = 0; edge_itr != graph_slam->graph->edges().end(); edge_itr++, i++) {
      g2o::HyperGraph::Edge* edge = *edge_itr;
      g2o::EdgeSE3* edge_se3 = dynamic_cast<g2o::EdgeSE3*>(edge);
      if(edge_se3) {
        g2o::VertexSE3* v1 = dynamic_cast<g2o::VertexSE3*>(edge_se3->vertices()[0]);
        g2o::VertexSE3* v2 = dynamic_cast<g2o::VertexSE3*>(edge_se3->vertices()[1]);
        
        Eigen::Vector3d pt1 = v1->estimate().translation();
        Eigen::Vector3d pt2 = v2->estimate().translation();

        edge_marker.points[i * 2].x = pt1.x();
        edge_marker.points[i * 2].y = pt1.y();
        edge_marker.points[i * 2].z = pt1.z();
        edge_marker.points[i * 2 + 1].x = pt2.x();
        edge_marker.points[i * 2 + 1].y = pt2.y();
        edge_marker.points[i * 2 + 1].z = pt2.z();

        double p1 = static_cast<double>(v1->id()) / graph_slam->graph->vertices().size();
        double p2 = static_cast<double>(v2->id()) / graph_slam->graph->vertices().size();
        edge_marker.colors[i * 2].r = 0.0;//1.0 - p1;
        edge_marker.colors[i * 2].g = 1.0;//p1;
        edge_marker.colors[i * 2].a = 1.0;
        edge_marker.colors[i * 2 + 1].r = 0.0;//1.0 - p2;
        edge_marker.colors[i * 2 + 1].g = 1.0;//p2;
        edge_marker.colors[i * 2 + 1].a = 1.0;

        if(std::abs(v1->id() - v2->id()) > 2) {
          // edge_marker.points[i * 2].z += 0.5;
          // edge_marker.points[i * 2 + 1].z += 0.5;
          edge_marker.colors[i * 2].r = 0.9;
          edge_marker.colors[i * 2].g = 0.9;
          edge_marker.colors[i * 2].b = 0.0;
          edge_marker.colors[i * 2 + 1].r = 0.9;
          edge_marker.colors[i * 2 + 1].g = 0.9;
          edge_marker.colors[i * 2 + 1].b = 0.0;
          edge_marker.colors[i * 2].a = 0.0;
          edge_marker.colors[i * 2 + 1].a += 0.0;
        }
        continue;
      }

      g2o::EdgeSE3Plane* edge_plane = dynamic_cast<g2o::EdgeSE3Plane*>(edge);
      if(edge_plane) {
        g2o::VertexSE3* v1 = dynamic_cast<g2o::VertexSE3*>(edge_plane->vertices()[0]);
        Eigen::Vector3d pt1 = v1->estimate().translation();
        Eigen::Vector3d pt2(pt1.x(), pt1.y(), 0.0);

        edge_marker.points[i * 2].x = pt1.x();
        edge_marker.points[i * 2].y = pt1.y();
        edge_marker.points[i * 2].z = pt1.z();
        edge_marker.points[i * 2 + 1].x = pt2.x();
        edge_marker.points[i * 2 + 1].y = pt2.y();
        edge_marker.points[i * 2 + 1].z = pt2.z();

        edge_marker.colors[i * 2].b = 1.0;
        edge_marker.colors[i * 2].a = 1.0;
        edge_marker.colors[i * 2 + 1].b = 1.0;
        edge_marker.colors[i * 2 + 1].a = 1.0;

        continue;
      }

      g2o::EdgeSE3PriorXY* edge_priori_xy = dynamic_cast<g2o::EdgeSE3PriorXY*>(edge);
      if(edge_priori_xy) {
        g2o::VertexSE3* v1 = dynamic_cast<g2o::VertexSE3*>(edge_priori_xy->vertices()[0]);
        Eigen::Vector3d pt1 = v1->estimate().translation();
        Eigen::Vector3d pt2 = Eigen::Vector3d::Zero();
        pt2.head<2>() = edge_priori_xy->measurement();

        edge_marker.points[i * 2].x = pt1.x();
        edge_marker.points[i * 2].y = pt1.y();
        edge_marker.points[i * 2].z = pt1.z() + 0.5;
        edge_marker.points[i * 2 + 1].x = pt2.x();
        edge_marker.points[i * 2 + 1].y = pt2.y();
        edge_marker.points[i * 2 + 1].z = pt2.z() + 0.5;

        edge_marker.colors[i * 2].r = 1.0;
        edge_marker.colors[i * 2].a = 1.0;
        edge_marker.colors[i * 2 + 1].r = 1.0;
        edge_marker.colors[i * 2 + 1].a = 1.0;

        continue;
      }

      g2o::EdgeSE3PriorXYZ* edge_priori_xyz = dynamic_cast<g2o::EdgeSE3PriorXYZ*>(edge);
      if(edge_priori_xyz) {
        g2o::VertexSE3* v1 = dynamic_cast<g2o::VertexSE3*>(edge_priori_xyz->vertices()[0]);
        Eigen::Vector3d pt1 = v1->estimate().translation();
        Eigen::Vector3d pt2 = edge_priori_xyz->measurement();

        edge_marker.points[i * 2].x = pt1.x();
        edge_marker.points[i * 2].y = pt1.y();
        edge_marker.points[i * 2].z = pt1.z() + 0.5;
        edge_marker.points[i * 2 + 1].x = pt2.x();
        edge_marker.points[i * 2 + 1].y = pt2.y();
        edge_marker.points[i * 2 + 1].z = pt2.z();

        edge_marker.colors[i * 2].r = 1.0;
        edge_marker.colors[i * 2].a = 1.0;
        edge_marker.colors[i * 2 + 1].r = 1.0;
        edge_marker.colors[i * 2 + 1].a = 1.0;

        continue;
      }
    }

    if (show_sphere)
    {
      // sphere
      visualization_msgs::Marker& sphere_marker = markers.markers[4];
      sphere_marker.header.frame_id = mapFrame;
      sphere_marker.header.stamp = stamp;
      sphere_marker.ns = "loop_close_radius";
      sphere_marker.id = 3;
      sphere_marker.type = visualization_msgs::Marker::SPHERE;

      if(!keyframes.empty()) {
        Eigen::Vector3d pos = getKeyframePose(keyframes.back()).translation();
        sphere_marker.pose.position.x = pos.x();
        sphere_marker.pose.position.y = pos.y();
        sphere_marker.pose.position.z = pos.z();
      }
      sphere_marker.pose.orientation.w = 1.0;
      // Show the adaptive loop-candidate search radius at the current keyframe:
      //   rad_xy = loop_candidate_radius_base + odom_drift_xy * accum_distance * drift_scale_xy
      // where accum_distance is the distance travelled since the last loop edge.
      double accum_since_last_loop = keyframes.back()->accum_distance - loop_detector->get_last_loop_edge_accum_distance();
      double rad_xy = loop_detector->compute_loop_candidate_radius(accum_since_last_loop);
      sphere_marker.scale.x = sphere_marker.scale.y = sphere_marker.scale.z = rad_xy * 2.0;

      sphere_marker.color.r = 1.0;
      sphere_marker.color.a = 0.3;
    }

    return markers;
  }

  /**
   * @brief dump all data to the current directory
   * @param req
   * @param res
   * @return
   */
  bool dump_service(radar_graph_slam::DumpGraphRequest& req, radar_graph_slam::DumpGraphResponse& res) {
    std::lock_guard<std::mutex> lock(main_thread_mutex);

    std::string directory = req.destination;

    if(directory.empty()) {
      std::array<char, 64> buffer;
      buffer.fill(0);
      time_t rawtime;
      time(&rawtime);
      const auto timeinfo = localtime(&rawtime);
      strftime(buffer.data(), sizeof(buffer), "%d-%m-%Y %H:%M:%S", timeinfo);
    }

    if(!boost::filesystem::is_directory(directory)) {
      boost::filesystem::create_directory(directory);
    }

    std::cout << "all data dumped to:" << directory << std::endl;

    graph_slam->save(directory + "/graph.g2o");
    for(size_t i = 0; i < keyframes.size(); i++) {
      std::stringstream sst;
      sst << boost::format("%s/%06d") % directory % i;

      keyframes[i]->save(sst.str());
    }

    if(zero_utm) {
      std::ofstream zero_utm_ofs(directory + "/zero_utm");
      zero_utm_ofs << boost::format("%.6f %.6f %.6f") % zero_utm->x() % zero_utm->y() % zero_utm->z() << std::endl;
    }

    std::ofstream ofs(directory + "/special_nodes.csv");
    ofs << "anchor_node " << (anchor_node == nullptr ? -1 : anchor_node->id()) << std::endl;
    ofs << "anchor_edge " << (anchor_edge == nullptr ? -1 : anchor_edge->id()) << std::endl;
    ofs << "floor_node " << (floor_plane_node == nullptr ? -1 : floor_plane_node->id()) << std::endl;

    res.success = true;
    return true;
  }

  /**
   * @brief save map data as pcd
   * @param req
   * @param res
   * @return
   */
  bool save_map_service(radar_graph_slam::SaveMapRequest& req, radar_graph_slam::SaveMapResponse& res) {
    std::vector<KeyFrameSnapshot::Ptr> snapshot;

    keyframes_snapshot_mutex.lock();
    snapshot = keyframes_snapshot;
    keyframes_snapshot_mutex.unlock();

    auto cloud = map_cloud_generator->generate(snapshot, req.resolution);
    if(!cloud) {
      res.success = false;
      return true;
    }

    if(zero_utm && req.utm) {
      for(auto& pt : cloud->points) {
        pt.getVector3fMap() += (*zero_utm).cast<float>();
      }
    }

    cloud->header.frame_id = mapFrame;
    cloud->header.stamp = snapshot.back()->cloud->header.stamp;

    if(zero_utm) {
      std::ofstream ofs(req.destination + ".utm");
      ofs << boost::format("%.6f %.6f %.6f") % zero_utm->x() % zero_utm->y() % zero_utm->z() << std::endl;
    }

    int ret = pcl::io::savePCDFileBinary(req.destination, *cloud);
    res.success = ret == 0;

    return true;
  }

  void nmea_callback(const nmea_msgs::SentenceConstPtr& nmea_msg) {
    GPRMC grmc = nmea_parser->parse(nmea_msg->sentence);
    if(grmc.status != 'A')
      return;
    geographic_msgs::GeoPointStampedPtr gps_msg(new geographic_msgs::GeoPointStamped());
    gps_msg->header = nmea_msg->header;
    gps_msg->position.latitude = grmc.latitude;
    gps_msg->position.longitude = grmc.longitude;
    gps_msg->position.altitude = NAN;
    gps_callback(gps_msg);
  }

  void navsat_callback(const sensor_msgs::NavSatFixConstPtr& navsat_msg) {
    sensor_msgs::NavSatFix gps_msg;
    gps_msg.header = navsat_msg->header;
    gps_msg.latitude = navsat_msg->latitude;
    gps_msg.longitude = navsat_msg->longitude;
    gps_msg.altitude = navsat_msg->altitude;
    gps_msg.position_covariance = navsat_msg->position_covariance;
    gps_msg.position_covariance_type = navsat_msg->position_covariance_type;
    gps_msg.status = navsat_msg->status;
    gps_navsat_queue.push_back(gps_msg);
  }

  /**
   * @brief received gps data is added to #gps_queue_
   * @param gps_msg
   */
  void gps_callback(const geographic_msgs::GeoPointStampedPtr& gps_msg) {
    std::lock_guard<std::mutex> lock(gps_queue_mutex);
    gps_msg->header.stamp += ros::Duration(gps_time_offset);
    gps_geopoint_queue.push_back(gps_msg);
  }

  /**
   * @brief
   * @return
   */
  bool flush_gps_queue() {
    std::lock_guard<std::mutex> lock(gps_queue_mutex);

    if(keyframes.empty() || gps_navsat_queue.empty()) {
      return false;
    }
    
    bool updated = false;
    auto gps_cursor = gps_navsat_queue.begin();

    for(auto& keyframe : keyframes) {
      if (keyframe->index - last_gps_edge_index < gps_edge_intervals) continue;
      if (keyframe->stamp > gps_navsat_queue.back().header.stamp) {
        break;
      }
      if (keyframe->stamp < (*gps_cursor).header.stamp || keyframe->utm_coord) {
        continue;
      }
      // find the gps data which is closest to the keyframe_
      auto closest_gps = gps_cursor;
      for(auto gps = gps_cursor; gps != gps_navsat_queue.end(); gps++) {
        auto dt = ((*closest_gps).header.stamp - keyframe->stamp).toSec();
        auto dt2 = ((*gps).header.stamp - keyframe->stamp).toSec();
        if(std::abs(dt) < std::abs(dt2)) {
          break;
        }
        closest_gps = gps;
      }
      // if the time residual between the gps and keyframe_ is too large, skip it
      gps_cursor = closest_gps;
      if(0.2 < std::abs(((*closest_gps).header.stamp - keyframe->stamp).toSec())) {
        continue;
      }

      // convert (latitude, longitude, altitude) -> (easting, northing, altitude) in UTM coordinate
      geographic_msgs::GeoPoint gps_geopoint;
      gps_geopoint.altitude = (*closest_gps).altitude;
      gps_geopoint.latitude = (*closest_gps).latitude;
      gps_geopoint.longitude = (*closest_gps).longitude;
      geodesy::UTMPoint utm;
      geodesy::fromMsg(gps_geopoint, utm); 
      Eigen::Vector3d xyz(utm.easting, utm.northing, utm.altitude);
      double cov_x = (*closest_gps).position_covariance.at(0);
      double cov_y = (*closest_gps).position_covariance.at(4);
      double cov_z = (*closest_gps).position_covariance.at(8);
      if (cov_x > max_gps_edge_stddev_xy || cov_y > max_gps_edge_stddev_xy || cov_z > max_gps_edge_stddev_z)
        continue;

      // the first gps data position will be the origin of the map
      // if(!zero_utm) {
      //   zero_utm = xyz;
      // }
      // xyz -= (*zero_utm);
      keyframe->utm_coord = xyz;
      Eigen::Vector3d world_coordinate = (utm_to_world * Eigen::Vector4d(utm.easting, utm.northing, utm.altitude, 1)).head(3);
      Eigen::Vector3d trans_err = keyframe->node->estimate().translation() - world_coordinate;
      if (trans_err.norm() < 5.0) continue;
      //********** G2O Edge ***********
      g2o::OptimizableGraph::Edge* edge;
      if(std::isnan(world_coordinate.z())) {
        Eigen::Matrix2d information_matrix = Eigen::Matrix2d::Identity() / cov_x;
        edge = graph_slam->add_se3_prior_xy_edge(keyframe->node, world_coordinate.head<2>(), information_matrix);
      } else {
        Eigen::Matrix3d information_matrix = Eigen::Matrix3d::Identity();
        information_matrix(0, 0) /= cov_x;
        information_matrix(1, 1) /= cov_y;
        information_matrix(2, 2) /= cov_z;
        edge = graph_slam->add_se3_prior_xyz_edge(keyframe->node, world_coordinate, information_matrix);
      }
      graph_slam->add_robust_kernel(edge, private_nh.param<std::string>("gps_edge_robust_kernel", "NONE"), private_nh.param<double>("gps_edge_robust_kernel_size", 1.0));

      last_gps_edge_index = keyframe->index;
      updated = true;
    }
    
    auto remove_loc = std::upper_bound(gps_navsat_queue.begin(), gps_navsat_queue.end(), keyframes.back()->stamp, [=](const ros::Time& stamp, const sensor_msgs::NavSatFix& geopoint) { return stamp < geopoint.header.stamp; });
    gps_navsat_queue.erase(gps_navsat_queue.begin(), remove_loc);
    
    return updated;
  }
  
  void command_callback(const std_msgs::String& str_msg) {
    if (str_msg.data == "output_aftmapped") {
      ofstream fout;
      fout.open("/home/zhuge/stamped_pose_graph_estimate.txt", ios::out);
      fout << "# timestamp tx ty tz qx qy qz qw" << endl;
      fout.setf(ios::fixed, ios::floatfield);  // fixed mode，float
      fout.precision(8);  // Set precision 8
      for(size_t i = 0; i < keyframes.size(); i++) {
        Eigen::Vector3d pos_ = getKeyframePose(keyframes[i]).translation();
        Eigen::Matrix3d rot_ = getKeyframePose(keyframes[i]).rotation();
        Eigen::Quaterniond quat_(rot_);
        double timestamp = keyframes[i]->stamp.toSec();
        double tx = pos_(0), ty = pos_(1), tz = pos_(2);
        double qx = quat_.x(), qy = quat_.y(), qz = quat_.z(), qw = quat_.w();

        fout << timestamp << " "
          << tx << " " << ty << " " << tz << " "
          << qx << " " << qy << " " << qz << " " << qw << endl;
      }
      fout.close();
      ROS_INFO("Optimized edges have been output!");
    }
    else if (str_msg.data == "time") {
      timing_.flush();
      loop_detector->timing.flush();
      if (loop_detector->pf_time.size() > 0) {
        std::sort(loop_detector->pf_time.begin(), loop_detector->pf_time.end());
        double median = loop_detector->pf_time.at(floor((double)loop_detector->pf_time.size() / 2));
        cout << "Pre-filtering Matching time cost (median): " << median << endl;
      }
      if (loop_detector->sc_time.size() > 0) {
        std::sort(loop_detector->sc_time.begin(), loop_detector->sc_time.end());
        double median = loop_detector->sc_time.at(floor((double)loop_detector->sc_time.size() / 2));
        cout << "Scan Context time cost (median): " << median << endl;
      }
      if (loop_detector->oc_time.size() > 0) {
        std::sort(loop_detector->oc_time.begin(), loop_detector->oc_time.end());
        double median = loop_detector->oc_time.at(floor((double)loop_detector->oc_time.size() / 2));
        cout << "Odometry Check time cost (median): " << median << endl;
      }
      if (opt_time.size() > 0) {
        std::sort(opt_time.begin(), opt_time.end());
        double median = opt_time.at(floor((double)opt_time.size() / 2));
        cout << "Optimization time cost (median): " << median << endl;
      }
    }
  }


private:
  // ROS
  ros::NodeHandle nh;
  ros::NodeHandle mt_nh;
  ros::NodeHandle private_nh;
  ros::Timer optimization_timer;
  ros::Timer map_publish_timer;

  std::unique_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub;
  std::unique_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub;
  SyncDropCounter odom_drops_, cloud_drops_;
  std::unique_ptr<message_filters::Synchronizer<ApproxSyncPolicy>> sync;

  ros::Subscriber barometer_sub;
  ros::Subscriber gps_sub;
  ros::Subscriber nmea_sub;
  ros::Subscriber navsat_sub;

  ros::Subscriber imu_odom_sub;
  ros::Subscriber imu_sub;
  ros::Subscriber command_sub;

  ros::Publisher imu_odom_pub;
  ros::Publisher markers_pub;

  std::mutex trans_odom2map_mutex;
  Eigen::Matrix4d trans_odom2map; // keyframe->node->estimate() * keyframe->odom.inverse();
  Eigen::Isometry3d trans_aftmapped;  // Odometry from /map to /base_link
  Eigen::Isometry3d trans_aftmapped_incremental;
  ros::Publisher odom2base_pub;
  ros::Publisher aftmapped_odom_pub;
  ros::Publisher aftmapped_odom_incremenral_pub;
  ros::Publisher optimized_path_pub;  // latched; full trajectory at current g2o estimates
  ros::Publisher vertex_accepted_pub_;
  ros::Publisher odom_frame2frame_pub;

  std::string points_topic;
  ros::Publisher read_until_pub;
  ros::Publisher map_points_pub;

  tf::TransformListener tf_listener;
  tf::TransformBroadcaster map2base_broadcaster; // odom_frame => base_frame
  bool publish_tf_;  // if false, skip TF broadcasts (avoids conflicts when running alongside another SLAM)

  ros::ServiceServer dump_service_server;
  ros::ServiceServer save_map_service_server; 

  // keyframe queue
  std::mutex keyframe_queue_mutex;
  std::deque<KeyFrame::Ptr> keyframe_queue;
  std::deque<geometry_msgs::TwistStampedConstPtr> twist_queue;
  double thisKeyframeTime;
  double lastKeyframeTime;
  size_t keyframe_index = 0;

  // x_rio odometry edge
  bool enable_xrio_edge_ = false;
  bool enable_sm_edge_ = true;         // scan-matching edge between consecutive keyframes
  bool xrio_vertex_trigger_ = true;    // x_rio may create vertices (secondary trigger)
  bool use_xrio_pose_ = false;         // x_rio pose read per frame (x_rio edge or trigger)
  double xrio_edge_trans_stddev_ = 0.5;
  double xrio_edge_rot_stddev_   = 0.1;
  double xrio_edge_horizontal_density_ = 0.0;  // [m/sqrt(s)]
  double xrio_edge_vertical_density_   = 0.0;  // [m/sqrt(s)]
  // Scan-matching edge covariance clamp (legacy InformationMatrixCalculator-style bounds)
  bool sm_edge_cov_clamp_ = true;
  bool sm_edge_diagonal_only_ = true;
  double sm_edge_max_stddev_x_ = 5.0;
  double sm_edge_max_stddev_z_ = 5.0;   // separate vertical bound (poor radar elevation)
  double sm_edge_max_stddev_q_ = 0.2;
  // SM edge counters reported in the throttled [sm_edge] line: edges, edges
  // without a front-end covariance, and per-DoF upper-bound hits [t; r].
  long n_sm_edges_ = 0, n_sm_edges_fallback_ = 0;
  long n_sm_edge_bound_[6] = {0, 0, 0, 0, 0, 0};
  edge_cov::OdomEdgeFusion odom_edge_fusion_ = edge_cov::OdomEdgeFusion::Independent;
  long n_odom_edges_fused_ = 0;
  double sum_w_sm_ = 0.0;
  double loop_closure_info_scale_ = 0.1;
  ros::Subscriber xrio_odom_sub_;
  std::mutex xrio_odom_mutex_;
  std::deque<nav_msgs::OdometryConstPtr> xrio_odom_queue_;
  std::deque<edge_cov::XrioDriftSample> xrio_drift_queue_;  // guarded by xrio_odom_mutex_
  // The x_rio buffers keep every sample from this stamp on (plus the last one
  // before it): the stamp of the previous keyframe of the next x_rio edge the
  // graph will build, minus kXrioKeepMargin (the velocity covariance takes the
  // nearest /rio/odom message within 0.5 s).  +inf before the first keyframe:
  // count bound only.  Guarded by xrio_odom_mutex_.
  static constexpr double kXrioKeepMargin = 1.0;
  double xrio_keep_from_ = std::numeric_limits<double>::infinity();
  ros::Subscriber xrio_drift_sub_;

  // Raw cloud buffer for use_raw_cloud_for_map mode
  bool use_raw_cloud_for_map_ = false;
  ros::Subscriber raw_cloud_sub_;
  std::mutex raw_cloud_buffer_mutex_;
  std::deque<std::pair<double, pcl::PointCloud<PointT>::Ptr>> raw_cloud_buffer_;

  // IMU / Ego Velocity Integration
  bool enable_preintegration;
  double preinteg_orient_stddev;
  double preinteg_trans_stddev;
  bool enable_imu_orientation;
  bool use_egovel_preinteg_trans;
  Eigen::Matrix4d initial_pose;

  // Raw IMU queue for internal preintegration (rotation from AHRS orientation)
  std::mutex preinteg_imu_mutex_;
  std::deque<sensor_msgs::ImuConstPtr> preinteg_imu_queue_;

  // barometer queue
  bool enable_barometer;
  int barometer_edge_type;
  double barometer_edge_stddev;
  boost::optional<Eigen::Vector1d> zero_alt;
  std::mutex barometer_queue_mutex;
  std::deque<barometer_bmp388::BarometerConstPtr> barometer_queue;

  // gps queue
  int gps_edge_intervals;
  int last_gps_edge_index;
  double gps_time_offset;
  double gps_edge_stddev_xy;
  double gps_edge_stddev_z;
  double max_gps_edge_stddev_xy;
  double max_gps_edge_stddev_z;
  boost::optional<Eigen::Vector3d> zero_utm;
  std::mutex gps_queue_mutex;
  std::deque<geographic_msgs::GeoPointStampedConstPtr> gps_geopoint_queue;
  std::deque<sensor_msgs::NavSatFix>           gps_navsat_queue;
  Eigen::Matrix4d utm_to_world;
  std::string dataset_name;

  // Marker coefficients
  bool show_sphere;

  // for map cloud generation
  std::atomic_bool graph_updated;
  double map_cloud_resolution;
  std::mutex keyframes_snapshot_mutex;
  std::vector<KeyFrameSnapshot::Ptr> keyframes_snapshot;
  std::unique_ptr<MapCloudGenerator> map_cloud_generator;

  // Lightweight snapshot of the latest keyframe data for cloud_callback.
  // Updated by optimization_timer_callback after each optimization cycle.
  // This avoids cloud_callback needing to lock main_thread_mutex, which would
  // starve the nodelet manager's thread pool while optimization is running.
  std::mutex snapshot_mutex;
  Eigen::Isometry3d snapshot_odom;
  Eigen::Isometry3d snapshot_estimate;
  bool snapshot_valid = false;

  // graph slam
  // all the below members must be accessed after locking main_thread_mutex
  std::mutex main_thread_mutex;

  int max_keyframes_per_update;
  int full_solve_iterations_ = 256;  // iterations for full-graph solve after loop closures
  int full_solve_iterations_periodic_ = 30;  // iterations for the PERIODIC full-graph resolve (small, no stall)
  bool loop_closure_needs_full_solve_ = false;  // set by addLoopFactor()
  double full_solve_interval_ = 0.0;     // s between periodic full-graph resolves (0 = off)
  ros::Time last_full_solve_time_;       // last full-graph solve (loop or periodic)
  // Deterministic alternative to full_solve_interval_: fire the periodic full
  // solve every N optimisation cycles instead of every N seconds, so it lands at
  // the same point in the keyframe sequence regardless of CPU load. Takes
  // priority over full_solve_interval_ when > 0.
  int full_solve_keyframe_interval_ = 0;
  int cycles_since_full_solve_ = 0;
  //  Used for Loop Closure detection source, 
  //  pushed form keyframe_queue at "flush_keyframe_queue()", 
  //  inserted to "keyframes_" before optimization
  std::deque<KeyFrame::Ptr> new_keyframes;
  //  Previous keyframes_
  std::vector<KeyFrame::Ptr> keyframes;
  std::unordered_map<ros::Time, KeyFrame::Ptr, RosTimeHash> keyframe_hash;
  g2o::VertexSE3* anchor_node;
  g2o::EdgeSE3* anchor_edge;
  g2o::VertexPlane* floor_plane_node;

  bool use_gtsam_ = false;                         // master toggle: GTSAM vs g2o
  std::unique_ptr<GtsamGraphSLAM> gtsam_graph_;    // GTSAM solver (when use_gtsam_)
  std::unique_ptr<GraphSLAM> graph_slam;           // g2o solver (when !use_gtsam_)
  std::unique_ptr<LoopDetector> loop_detector;
  std::unique_ptr<KeyframeUpdater> keyframe_updater;
  std::unique_ptr<NmeaSentenceParser> nmea_parser;
  std::unique_ptr<InformationMatrixCalculator> inf_calclator;

  // Registration Method
  pcl::Registration<PointT, PointT>::Ptr registration;
  pcl::KdTreeFLANN<PointT>::Ptr kdtreeHistoryKeyPoses;

  std::vector<double> opt_time;
  // Wall-clock time per graph update cycle and its steps (keyframe flush, loop search, full and window solves)
  rio::TimingLog timing_{"graph"};

  // Per-edge log (graph_edge_log) and the scan-matching messages counted for it
  std::ofstream edge_log_;
  int n_odom_msgs_since_keyframe_ = 0;

  // g2o pose graph export
  std::fstream pgSaveStream;
  std::fstream pgTimeSaveStream;
  std::string saveSCDDirectory;      // ScanContext descriptor export directory
  std::string saveNodePCDDirectory;  // Per-keyframe PCD + .cov export directory (Scans/)
};

}  // namespace radar_graph_slam

PLUGINLIB_EXPORT_CLASS(radar_graph_slam::RadarGraphSlamNodelet, nodelet::Nodelet)
