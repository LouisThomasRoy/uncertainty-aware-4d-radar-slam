// SPDX-License-Identifier: BSD-2-Clause

#ifndef LOOP_DETECTOR_HPP
#define LOOP_DETECTOR_HPP

#include <math.h>

#include <boost/format.hpp>

#include <radar_graph_slam/keyframe.hpp>
#include <radar_graph_slam/registrations.hpp>
#include <radar_graph_slam/graph_slam.hpp>
#include <radar_graph_slam/information_matrix_calculator.hpp>
#include <scan_context/Scancontext.h>
#include <rio_utils/timing_log.h>

#include <g2o/types/slam3d/vertex_se3.h>

#include <image_transport/image_transport.h>
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>

using namespace std;

namespace radar_graph_slam {

struct Loop {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using Ptr = std::shared_ptr<Loop>;

  Loop(const KeyFrame::Ptr& key1, const KeyFrame::Ptr& key2, const Eigen::Matrix4f& relpose) : key1(key1), key2(key2), relative_pose(relpose) {}

public:
  KeyFrame::Ptr key1;
  KeyFrame::Ptr key2;
  Eigen::Matrix4f relative_pose;
};

/**
 * @brief this class finds loops by scam matching and adds them to the pose graph
 */
class LoopDetector {
public:
  typedef pcl::PointXYZI PointT;

  /**
   * @brief constructor
   * @param pnh
   */
  LoopDetector() {}
  LoopDetector(ros::NodeHandle& pnh);
  ~LoopDetector();

  std::vector<Loop::Ptr> detect(const std::vector<KeyFrame::Ptr>& keyframes, const std::deque<KeyFrame::Ptr>& new_keyframes, radar_graph_slam::GraphSLAM& graph_slam);

  /**
   * @brief Set an external pose-lookup function for keyframes.
   *        When set, detect() uses this instead of keyframe->node->estimate().
   *        This allows the detector to work with non-g2o solvers (e.g. GTSAM).
   *        Signature: int (keyframe_index) → Eigen::Isometry3d (current pose).
   */
  void set_pose_lookup(std::function<Eigen::Isometry3d(int)> fn) {
    pose_lookup_fn_ = std::move(fn);
  }

  double get_distance_thresh() const;
  double get_loop_candidate_radius_base() const;
  double get_loop_last_edge_radius_base() const;
  double get_last_loop_edge_accum_distance() const;

  /** Compute the adaptive XY loop-candidate search radius for a given accumulated
   *  distance since the last loop edge.
   *    rad_xy = loop_candidate_radius_base + odom_drift_xy * accum_distance * drift_scale_xy */
  double compute_loop_candidate_radius(double accum_distance) const;

  Loop::Ptr performScanContextLoopClosure(const std::vector<KeyFrame::Ptr>& keyframes, const std::vector<KeyFrame::Ptr>& candidate_keyframes, const KeyFrame::Ptr& new_keyframe);

private:
  std::vector<KeyFrame::Ptr> find_candidates(const std::vector<KeyFrame::Ptr>& keyframes, const KeyFrame::Ptr& new_keyframe) const;
  // Current pose of a keyframe in the graph (external lookup if set, else the g2o vertex).
  Eigen::Isometry3d keyframe_estimate(const KeyFrame::Ptr& keyframe) const;
  cv::Mat getColorImage(cv::Mat &desc);
  typedef std::tuple<u_char, u_char, u_char> Color;
  std::map<uint32_t, Color> _argmax_to_rgb;
  cv::Mat makeSCImage(Eigen::MatrixXd src_mat);

  // Compute per-point normalised min eigenvalue of the localizability Hessian Λ.
  // Used by the localizability gate (Idea 2b) to reject degenerate loop candidates.
  double computeMinLocalizabilityEigenvalue(const pcl::PointCloud<PointT>::ConstPtr& cloud);

private:
  // Optional external pose lookup (used when a non-g2o solver provides poses).
  // When set, detect() calls this instead of keyframe->node->estimate().
  std::function<Eigen::Isometry3d(int)> pose_lookup_fn_;

  double distance_thresh;                 // estimated distance between keyframes consisting a loop must be less than this distance
  double accum_distance_thresh;           // Minimum distance beteen two edges of the loop
  double min_loop_interval_dist;  // Minimum distance between a new loop edge and the last one

  // Adaptive loop-candidate search ellipse:  rad_xy  = base + odom_drift_xy * accum_distance * drift_scale_xy
  // These bases replace the former hardcoded 10.0 m and 3.0 m constants.
  double loop_candidate_radius_base_;    // base XY radius for loop-candidate search (was 10.0)
  double loop_candidate_radius_base_z_;  // base Z  radius for loop-candidate search (was 10.0, z-filter commented out)
  double loop_last_edge_radius_base_;    // base XY radius for last-edge proximity ellipse (was 3.0)

  double odom_drift_xy;     // Odometry drift along X and Y axis
  double odom_drift_z;      // Odometry drift along Z axis
  double drift_scale_xy;       // Odometry drift scale
  double drift_scale_z;

  double max_baro_difference;
  double max_yaw_difference;
  bool guess_identity_;             // loop registration started from identity
  bool guess_graph_;                // ... and/or from the two keyframes' graph estimates
  
  double fitness_score_max_range;  // maximum allowable distance between corresponding points
  double fitness_score_thresh;     // threshold for scan matching

  // --- Localizability gate for loop closures (Idea 2b) ---
  // When true, candidate keyframe clouds are checked for geometric degeneracy
  // before accepting a loop closure edge.
  bool   enable_localizability_gate_ = false;
  // Per-point normalized min eigenvalue of Λ below which a loop is rejected.
  double localizability_min_eigenvalue_ = 0.01;
  // k-nearest neighbours for PCL NormalEstimationOMP.
  int    localizability_k_neighbors_ = 20;

  double last_loop_edge_accum_distance = 0.0;
  size_t last_loop_edge_index = 0;

  pcl::Registration<PointT, PointT>::Ptr registration;

public:
  // Loop closure
  std::unique_ptr<SCManager> scManager;  // loop detector
  std::unique_ptr<InformationMatrixCalculator> inf_calclator;
  int historyKeyframeSearchNum;
  float historyKeyframeFitnessScore;
  std::multimap<int, int> loopIndexContainer; // from new to old // giseop 
  std::vector<pair<int, int>> loopIndexQueue;
  std::vector<Eigen::Isometry3d> loopPoseQueue;
  std::vector<Eigen::MatrixXd> loopInfoQueue;
  std::mutex mtx;
  double odom_check_trans_thresh;
  double odom_check_rot_thresh;
  double pairwise_check_trans_thresh;
  double pairwise_check_rot_thresh;

  bool enable_pf;
  bool enable_odom_check;

  std::vector<double> pf_time;
  std::vector<double> sc_time;
  std::vector<double> oc_time;
  clock_t start_ms_pf;
  clock_t end_ms_pf;
  clock_t start_ms_sc;
  clock_t end_ms_sc;
  clock_t start_ms_oc;
  clock_t end_ms_oc;
  // Wall-clock time per new keyframe (whole search), candidate filter, Scan Context search and loop registration
  rio::TimingLog timing{"loop_closure"};
  std::unique_ptr<image_transport::ImageTransport> image_transport;
  image_transport::Publisher pub_cur_sc;
  image_transport::Publisher pub_pre_sc;
};

}  // namespace radar_graph_slam

#endif  // LOOP_DETECTOR_HPP
