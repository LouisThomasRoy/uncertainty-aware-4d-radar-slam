// SPDX-License-Identifier: BSD-2-Clause

#ifndef GTSAM_GRAPH_SLAM_HPP
#define GTSAM_GRAPH_SLAM_HPP

#include <map>
#include <memory>
#include <vector>
#include <string>

#include <Eigen/Dense>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

namespace radar_graph_slam {

/**
 * @brief GTSAM-based sliding-window pose graph solver.
 *
 * Uses gtsam::IncrementalFixedLagSmoother (iSAM2 + Schur-complement
 * marginalisation) to keep the optimisation time bounded as the graph
 * grows.  Supports only SE3 vertices, odometry edges and loop-closure
 * edges — all represented as gtsam::BetweenFactor<gtsam::Pose3> with
 * information matrices encoding edge strength.
 *
 * Public API mirrors the subset of GraphSLAM (g2o) that the nodelet
 * actually needs, so callers can branch on a `use_gtsam` flag.
 */
class GtsamGraphSLAM {
public:
  /** @brief Constructor.
   *  @param smoother_lag_sec   marginalisation lag in seconds (old states
   *                            are removed once older than t_latest - lag)
   */
  explicit GtsamGraphSLAM(double smoother_lag_sec = 200.0);

  ~GtsamGraphSLAM();

  // ---- Vertex management ----
  /** @brief Add an SE3 vertex and return its integer ID (= keyframe index).
   *  @param pose       SE3 pose of the vertex
   *  @param timestamp  timestamp [s] of this vertex (used for marginalisation
   *                    window tracking; each vertex MUST have its own stamp) */
  int add_se3_node(const Eigen::Isometry3d& pose, double timestamp);

  // ---- Edge management ----
  /** @brief Add a relative-pose edge (odometry, xrio, doppler, loop closure).
   *  @param v1_idx          source vertex ID
   *  @param v2_idx          target vertex ID
   *  @param relative_pose   v1 → v2 relative transform
   *  @param info_6x6        6×6 information matrix (ROS layout: trans first,
   *                          then rot; re-ordered internally to GTSAM layout)
   */
  void add_se3_edge(int v1_idx, int v2_idx,
                    const Eigen::Isometry3d& relative_pose,
                    const Eigen::MatrixXd& info_6x6);

  // ---- Optimisation ----
  /** @brief Run one iSAM2 update step with the accumulated factors and values.
   *  @return number of iterations executed (always 1 for iSAM2). */
  int optimize();

  // ---- Query ----
  /** @brief Return the current optimised pose of vertex @p idx. */
  Eigen::Isometry3d get_pose(int idx) const;

  /** @brief Number of vertices ever added. */
  int num_vertices() const;

  // ---- Save / Load ----
  /** @brief Save the full pose graph in g2o-compatible ASCII format. */
  void save(const std::string& filename) const;

  // ---- Parameters ----
  double smoother_lag;        // marginalisation lag [s]
  bool   fix_first_node;      // add a strong prior on vertex 0
  double first_node_stddev_trans;  // prior translation stddev [m]
  double first_node_stddev_rot;    // prior rotation stddev [rad]
  int    isam2_relinearize_skip;
  double isam2_relinearize_threshold;

private:
  // Convert an integer vertex ID to a GTSAM key.
  static gtsam::Key make_key(int idx);

  // Convert Eigen::Isometry3d ↔ gtsam::Pose3.
  static gtsam::Pose3 to_pose3(const Eigen::Isometry3d& pose);
  static Eigen::Isometry3d from_pose3(const gtsam::Pose3& pose);

  // Build a GTSAM noise model from a 6×6 information matrix.
  // The input is in ROS convention [tx,ty,tz,rx,ry,rz]; it is re-ordered
  // to GTSAM convention [rx,ry,rz,tx,ty,tz] internally.
  static gtsam::SharedNoiseModel to_noise_model(const Eigen::MatrixXd& info);

  // ---- State ----
  gtsam::IncrementalFixedLagSmoother smoother_;
  gtsam::NonlinearFactorGraph new_factors_;
  gtsam::Values             new_values_;
  gtsam::FixedLagSmoother::KeyTimestampMap timestamps_;

  // Per-vertex timestamps, keyed by GTSAM key.
  // Populated by add_se3_node(), consumed and cleared by optimize().
  // Each vertex gets its own ROS stamp so the smoother can correctly
  // order states for marginalisation even within a multi-vertex batch.
  std::map<gtsam::Key, double> pending_timestamps_;

  // Snapshot of the latest estimate for ALL vertices (active + cached).
  mutable std::vector<Eigen::Isometry3d> estimates_;

  int    next_id_ = 0;
  double latest_timestamp_ = 0.0;
  bool   first_node_added_ = false;
};

}  // namespace radar_graph_slam

#endif  // GTSAM_GRAPH_SLAM_HPP
