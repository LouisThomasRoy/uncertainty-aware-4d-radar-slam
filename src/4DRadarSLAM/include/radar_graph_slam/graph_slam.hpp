// SPDX-License-Identifier: BSD-2-Clause

#ifndef GRAPH_SLAM_HPP
#define GRAPH_SLAM_HPP

#include <deque>
#include <memory>
#include <ros/time.h>

#include <g2o/core/hyper_graph.h>
#include <g2o/core/sparse_optimizer.h>

#include <g2o/edge_se3_priorz.hpp>
#include <g2o/edge_se3_z.hpp>
#include <g2o/edge_se3_se3.hpp>
#include <g2o/edge_se3_gt_utm.hpp>
#include <g2o/edge_se3_priorxy.hpp>
#include <g2o/edge_se3_priorxyz.hpp>

namespace g2o {
class VertexSE3;
class VertexPlane;
class VertexPointXYZ;
class EdgeSE3;
class EdgeSE3Plane;
class EdgeSE3PointXYZ;
class EdgeSE3PriorXY;
class EdgeSE3PriorXYZ;
class EdgeSE3PriorVec;
class EdgeSE3PriorQuat;
class EdgePlane;
class EdgePlaneIdentity;
class EdgePlaneParallel;
class EdgePlanePerpendicular;
class EdgePlanePriorNormal;
class EdgePlanePriorDistance;
class RobustKernelFactory;
}  // namespace g2o

namespace radar_graph_slam {

class GraphSLAM {
public:
  GraphSLAM(const std::string& solver_type = "lm_var");
  virtual ~GraphSLAM();

  int num_vertices() const;
  int num_edges() const;

  void set_solver(const std::string& solver_type);

  /**
   * @brief add a SE3 node to the graph
   * @param pose
   * @return registered node
   */
  g2o::VertexSE3* add_se3_node(const Eigen::Isometry3d& pose);

  /**
   * @brief add a plane node to the graph
   * @param plane_coeffs
   * @return registered node
   */
  g2o::VertexPlane* add_plane_node(const Eigen::Vector4d& plane_coeffs);

  /**
   * @brief add a point_xyz node to the graph
   * @param xyz
   * @return registered node
   */
  g2o::VertexPointXYZ* add_point_xyz_node(const Eigen::Vector3d& xyz);

  /**
   * @brief add an edge between SE3 nodes
   * @param v1  node1
   * @param v2  node2
   * @param relative_pose  relative pose between node1 and node2
   * @param information_matrix  information matrix (it must be 6x6), layout
   *        [trans(0:2), rot(3:5)] with the rotation in RADIANS. It is rescaled to
   *        g2o's error by to_g2o_se3_information().
   * @return registered edge
   */
  g2o::EdgeSE3* add_se3_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const Eigen::Isometry3d& relative_pose, const Eigen::MatrixXd& information_matrix);

  /**
   * @brief Map a [trans; rot(rad)] information matrix to g2o's EdgeSE3 error.
   *
   * g2o::EdgeSE3 and EdgeSE3Prior use toVectorMQT: the rotational error is the
   * quaternion vector part, sin(|phi|/2) a ~= phi/2.  With e_g2o ~= S [rho; phi],
   * S = diag(1,1,1, 1/2,1/2,1/2), the matching information is
   *   Omega_g2o = S^-1 Omega S^-1   (rot-rot x4, trans-rot x2).
   * Verified on g2o 2020.5.3 with a one-edge probe graph: without
   * it the optimiser sees every rotational sigma doubled (NEES 3.75 instead of 6).
   */
  static Eigen::MatrixXd to_g2o_se3_information(const Eigen::MatrixXd& information_rad) {
    Eigen::MatrixXd info = information_rad;
    info.block(3, 0, 3, 6) *= 2.0;
    info.block(0, 3, 6, 3) *= 2.0;
    return info;
  }

  /**
   * @brief add an edge between SE3 nodes (by vertex index).
   *        Convenience overload that looks up vertices in all_se3_vertices_.
   */
  g2o::EdgeSE3* add_se3_edge(int v1_idx, int v2_idx, const Eigen::Isometry3d& relative_pose, const Eigen::MatrixXd& information_matrix);

  /**
   * @brief Return the current optimised pose of the i-th SE3 vertex.
   */
  Eigen::Isometry3d get_pose(int idx) const;

  g2o::EdgeSE3Prior* add_se3_prior_edge(g2o::VertexSE3* v_se3, const Eigen::Isometry3d& pose, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3SE3* add_se3_se3_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const g2o::SE3Quat& relative_pose, const Eigen::MatrixXd& information_matrix);
  /**
   * @brief add an edge between an SE3 node and a plane node
   * @param v_se3    SE3 node
   * @param v_plane  plane node
   * @param plane_coeffs  plane coefficients w.r.t. v_se3
   * @param information_matrix  information matrix (it must be 3x3)
   * @return registered edge
   */
  g2o::EdgeSE3Plane* add_se3_plane_edge(g2o::VertexSE3* v_se3, g2o::VertexPlane* v_plane, const Eigen::Vector4d& plane_coeffs, const Eigen::MatrixXd& information_matrix);

  /**
   * @brief add an edge between an SE3 node and a point_xyz node
   * @param v_se3        SE3 node
   * @param v_xyz        point_xyz node
   * @param xyz          xyz coordinate
   * @param information  information_matrix (it must be 3x3)
   * @return registered edge
   */
  g2o::EdgeSE3PointXYZ* add_se3_point_xyz_edge(g2o::VertexSE3* v_se3, g2o::VertexPointXYZ* v_xyz, const Eigen::Vector3d& xyz, const Eigen::MatrixXd& information_matrix);

  /**
   * @brief add a prior edge to an SE3 node
   * @param v_se3
   * @param xy
   * @param information_matrix
   * @return
   */
  g2o::EdgeSE3GtUTM* add_se3_gt_utm_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& gt_xyz, const Eigen::Vector3d& utm_xyz, const Eigen::MatrixXd& information_matrix);
  g2o::EdgePlanePriorNormal* add_plane_normal_prior_edge(g2o::VertexPlane* v, const Eigen::Vector3d& normal, const Eigen::MatrixXd& information_matrix);

  g2o::EdgePlanePriorDistance* add_plane_distance_prior_edge(g2o::VertexPlane* v, double distance, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3PriorXY* add_se3_prior_xy_edge(g2o::VertexSE3* v_se3, const Eigen::Vector2d& xy, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3PriorXYZ* add_se3_prior_xyz_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& xyz, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3PriorZ* add_se3_prior_z_edge(g2o::VertexSE3* v_se3, const Eigen::Vector1d& z, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3Z* add_se3_z_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const Eigen::Vector1d& z, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3PriorQuat* add_se3_prior_quat_edge(g2o::VertexSE3* v_se3, const Eigen::Quaterniond& quat, const Eigen::MatrixXd& information_matrix);

  g2o::EdgeSE3PriorVec* add_se3_prior_vec_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& direction, const Eigen::Vector3d& measurement, const Eigen::MatrixXd& information_matrix);

  g2o::EdgePlane* add_plane_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector4d& measurement, const Eigen::Matrix4d& information);

  g2o::EdgePlaneIdentity* add_plane_identity_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector4d& measurement, const Eigen::Matrix4d& information);

  g2o::EdgePlaneParallel* add_plane_parallel_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector3d& measurement, const Eigen::Matrix3d& information);

  g2o::EdgePlanePerpendicular* add_plane_perpendicular_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector3d& measurement, const Eigen::MatrixXd& information);

  void add_robust_kernel(g2o::HyperGraph::Edge* edge, const std::string& kernel_type, double kernel_size);

  /**
   * @brief perform graph optimization
   */
  int optimize(int num_iterations);

  // ---- Sliding window ----

  /** @brief Set the sliding window size (number of active SE3 vertices). */
  void set_window_size(int n);

  /**
   * @brief Sliding-window optimisation: rebuilds a subgraph of the most recent
   *        window_size_ vertices + a fixed anchor, optimises it, and writes
   *        corrected poses back to the full graph.  Falls back to optimize()
   *        when use_sliding_window_ is false.
   */
  int sliding_window_optimize(int num_iterations);

  /**
   * @brief Full-graph optimisation (same as optimize(), explicit name).
   *        Called synchronously after loop closures that span outside the
   *        active window.  Corrects all historical poses so the next window
   *        rebuild picks up the corrected anchor.
   */
  int optimize_full_graph(int num_iterations);

  /**
   * @brief Reconstruct active_graph_ from the most recent window_size_
   *        vertices in all_se3_vertices_ plus a fixed anchor vertex.
   *        Copies all edges whose endpoints are both present in the window.
   */
  void rebuild_active_graph();

  /**
   * @brief save the pose graph to a file
   * @param filename  output filename
   */
  void save(const std::string& filename);

  /**
   * @brief load the pose graph from file
   * @param filename  output filename
   */
  bool load(const std::string& filename);

public:
  g2o::RobustKernelFactory* robust_kernel_factory;
  std::unique_ptr<g2o::HyperGraph> graph;  // g2o full pose graph (grows forever)

  // ---- Sliding window ----
  bool use_sliding_window_ = false;          // master toggle (set via ROS param)
  int  window_size_        = 100;            // number of active SE3 vertices
  // When true, a loop-closure edge whose far endpoint lies outside the window
  // is still applied (the endpoint is pulled in as a FIXED boundary vertex),
  // so repeated windowed solves cannot relax the closure back to odometry.
  // Set false to restore the legacy behaviour (loop edge dropped from the
  // active graph) — exposed for ablation.
  bool sliding_window_include_loop_edges_ = true;

  // SE3 vertices in insertion order (pointers into `graph`).
  // The i-th element corresponds to keyframes[i]->node.
  std::deque<g2o::VertexSE3*> all_se3_vertices_;

  // Active subgraph (rebuilt each cycle), owns its own solver instance.
  std::unique_ptr<g2o::SparseOptimizer> active_graph_;

  // Current fixed anchor vertex in active_graph_ (one step older than the
  // oldest free vertex).  Its pose transmits loop-closure corrections.
  g2o::VertexSE3* anchor_vertex_ = nullptr;
  int             anchor_full_graph_id_ = -1;

private:
  std::string solver_type_str_;  // stored solver type for active_graph_ creation
};

}  // namespace radar_graph_slam

#endif  // GRAPH_SLAM_HPP
