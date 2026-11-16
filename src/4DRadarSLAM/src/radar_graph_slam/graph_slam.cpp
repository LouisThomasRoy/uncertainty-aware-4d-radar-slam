// SPDX-License-Identifier: BSD-2-Clause

#include <radar_graph_slam/graph_slam.hpp>

#include <deque>
#include <unordered_map>
#include <boost/format.hpp>
#include <g2o/stuff/macros.h>
#include <g2o/core/factory.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/linear_solver.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/core/robust_kernel_factory.h>
#include <g2o/core/optimization_algorithm.h>
#include <g2o/core/optimization_algorithm_factory.h>
#include <g2o/solvers/pcg/linear_solver_pcg.h>
#include <g2o/types/slam3d/types_slam3d.h>
#include <g2o/types/slam3d/edge_se3_pointxyz.h>
#include <g2o/types/slam3d_addons/types_slam3d_addons.h>
#include <g2o/edge_se3_plane.hpp>
#include <g2o/edge_se3_priorxy.hpp>
#include <g2o/edge_se3_priorxyz.hpp>
#include <g2o/edge_se3_priorz.hpp>
#include <g2o/edge_se3_z.hpp>
#include <g2o/edge_se3_se3.hpp>
#include <g2o/edge_se3_priorvec.hpp>
#include <g2o/edge_se3_priorquat.hpp>
#include <g2o/edge_plane_prior.hpp>
#include <g2o/edge_plane_identity.hpp>
#include <g2o/edge_plane_parallel.hpp>
#include <g2o/robust_kernel_io.hpp>
#include <g2o/edge_se3_gt_utm.hpp>

G2O_USE_OPTIMIZATION_LIBRARY(pcg)
G2O_USE_OPTIMIZATION_LIBRARY(cholmod)  // be aware of that cholmod brings GPL dependency
G2O_USE_OPTIMIZATION_LIBRARY(csparse)  // be aware of that csparse brings LGPL unless it is dynamically linked

namespace g2o {
G2O_REGISTER_TYPE(EDGE_SE3_PLANE, EdgeSE3Plane)
G2O_REGISTER_TYPE(EDGE_SE3_PRIORXY, EdgeSE3PriorXY)
G2O_REGISTER_TYPE(EDGE_SE3_PRIORXYZ, EdgeSE3PriorXYZ)
G2O_REGISTER_TYPE(EDGE_SE3_PRIORZ, EdgeSE3PriorZ)
G2O_REGISTER_TYPE(EDGE_SE3_Z, EdgeSE3Z)
G2O_REGISTER_TYPE(EDGE_SE3_SE3, EdgeSE3SE3)
G2O_REGISTER_TYPE(EDGE_SE3_PRIORVEC, EdgeSE3PriorVec)
G2O_REGISTER_TYPE(EDGE_SE3_PRIORQUAT, EdgeSE3PriorQuat)
G2O_REGISTER_TYPE(EDGE_PLANE_PRIOR_NORMAL, EdgePlanePriorNormal)
G2O_REGISTER_TYPE(EDGE_PLANE_PRIOR_DISTANCE, EdgePlanePriorDistance)
G2O_REGISTER_TYPE(EDGE_PLANE_IDENTITY, EdgePlaneIdentity)
G2O_REGISTER_TYPE(EDGE_PLANE_PARALLEL, EdgePlaneParallel)
G2O_REGISTER_TYPE(EDGE_PLANE_PAERPENDICULAR, EdgePlanePerpendicular)
G2O_REGISTER_TYPE(EDGE_SE3_GTUTM, EdgeSE3GtUTM)
}  // namespace g2o

namespace radar_graph_slam {

/**
 * @brief constructor
 */
GraphSLAM::GraphSLAM(const std::string& solver_type) {
  graph.reset(new g2o::SparseOptimizer());
  g2o::SparseOptimizer* graph = dynamic_cast<g2o::SparseOptimizer*>(this->graph.get());

  std::cout << "construct solver: " << solver_type << std::endl;
  g2o::OptimizationAlgorithmFactory* solver_factory = g2o::OptimizationAlgorithmFactory::instance();
  g2o::OptimizationAlgorithmProperty solver_property;
  g2o::OptimizationAlgorithm* solver = solver_factory->construct(solver_type, solver_property);
  graph->setAlgorithm(solver);

  if(!graph->solver()) {
    std::cerr << std::endl;
    std::cerr << "error : failed to allocate solver!!" << std::endl;
    solver_factory->listSolvers(std::cerr);
    std::cerr << "-------------" << std::endl;
    std::cin.ignore(1);
    return;
  }
  std::cout << "done" << std::endl;

  solver_type_str_ = solver_type;
  robust_kernel_factory = g2o::RobustKernelFactory::instance();
}

/**
 * @brief destructor
 */
GraphSLAM::~GraphSLAM() {
  graph.reset();
}

void GraphSLAM::set_solver(const std::string& solver_type) {
  g2o::SparseOptimizer* graph = dynamic_cast<g2o::SparseOptimizer*>(this->graph.get());

  std::cout << "construct solver: " << solver_type << std::endl;
  g2o::OptimizationAlgorithmFactory* solver_factory = g2o::OptimizationAlgorithmFactory::instance();
  g2o::OptimizationAlgorithmProperty solver_property;
  g2o::OptimizationAlgorithm* solver = solver_factory->construct(solver_type, solver_property);
  graph->setAlgorithm(solver);

  if(!graph->solver()) {
    std::cerr << std::endl;
    std::cerr << "error : failed to allocate solver!!" << std::endl;
    solver_factory->listSolvers(std::cerr);
    std::cerr << "-------------" << std::endl;
    std::cin.ignore(1);
    return;
  }
  std::cout << "done" << std::endl;
}

int GraphSLAM::num_vertices() const {
  return graph->vertices().size();
}
int GraphSLAM::num_edges() const {
  return graph->edges().size();
}

g2o::VertexSE3* GraphSLAM::add_se3_node(const Eigen::Isometry3d& pose) {
  g2o::VertexSE3* vertex(new g2o::VertexSE3());
  vertex->setId(static_cast<int>(graph->vertices().size()));
  vertex->setEstimate(pose);
  graph->addVertex(vertex);

  if (use_sliding_window_) {
    all_se3_vertices_.push_back(vertex);
  }

  return vertex;
}

g2o::VertexPlane* GraphSLAM::add_plane_node(const Eigen::Vector4d& plane_coeffs) {
  g2o::VertexPlane* vertex(new g2o::VertexPlane());
  vertex->setId(static_cast<int>(graph->vertices().size()));
  vertex->setEstimate(plane_coeffs);
  graph->addVertex(vertex);

  return vertex;
}

g2o::VertexPointXYZ* GraphSLAM::add_point_xyz_node(const Eigen::Vector3d& xyz) {
  g2o::VertexPointXYZ* vertex(new g2o::VertexPointXYZ());
  vertex->setId(static_cast<int>(graph->vertices().size()));
  vertex->setEstimate(xyz);
  graph->addVertex(vertex);

  return vertex;
}

g2o::EdgeSE3* GraphSLAM::add_se3_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const Eigen::Isometry3d& relative_pose, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3* edge(new g2o::EdgeSE3());
  edge->setMeasurement(relative_pose);
  edge->setInformation(to_g2o_se3_information(information_matrix));
  edge->vertices()[0] = v1;
  edge->vertices()[1] = v2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3* GraphSLAM::add_se3_edge(int v1_idx, int v2_idx, const Eigen::Isometry3d& relative_pose, const Eigen::MatrixXd& information_matrix) {
  if (v1_idx < 0 || v1_idx >= static_cast<int>(all_se3_vertices_.size()) ||
      v2_idx < 0 || v2_idx >= static_cast<int>(all_se3_vertices_.size())) {
    std::cerr << "[GraphSLAM] add_se3_edge: invalid vertex index ("
              << v1_idx << ", " << v2_idx << "), max="
              << all_se3_vertices_.size() << std::endl;
    return nullptr;
  }
  return add_se3_edge(all_se3_vertices_[v1_idx], all_se3_vertices_[v2_idx],
                      relative_pose, information_matrix);
}

Eigen::Isometry3d GraphSLAM::get_pose(int idx) const {
  if (idx < 0 || idx >= static_cast<int>(all_se3_vertices_.size())) {
    return Eigen::Isometry3d::Identity();
  }
  return all_se3_vertices_[idx]->estimate();
}

g2o::EdgeSE3Prior* GraphSLAM::add_se3_prior_edge(g2o::VertexSE3* v_se3, const Eigen::Isometry3d& pose, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3Prior* edge(new g2o::EdgeSE3Prior());
  edge->setMeasurement(pose);
  edge->setInformation(to_g2o_se3_information(information_matrix));
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

// Information matrix should be 6*6
g2o::EdgeSE3SE3* GraphSLAM::add_se3_se3_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const g2o::SE3Quat& relative_pose, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3SE3* edge(new g2o::EdgeSE3SE3());
  edge->setMeasurement(relative_pose);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v1;
  edge->vertices()[1] = v2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3Plane* GraphSLAM::add_se3_plane_edge(g2o::VertexSE3* v_se3, g2o::VertexPlane* v_plane, const Eigen::Vector4d& plane_coeffs, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3Plane* edge(new g2o::EdgeSE3Plane());
  edge->setMeasurement(plane_coeffs);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  edge->vertices()[1] = v_plane;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PointXYZ* GraphSLAM::add_se3_point_xyz_edge(g2o::VertexSE3* v_se3, g2o::VertexPointXYZ* v_xyz, const Eigen::Vector3d& xyz, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3PointXYZ* edge(new g2o::EdgeSE3PointXYZ());
  edge->setMeasurement(xyz);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  edge->vertices()[1] = v_xyz;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3GtUTM* GraphSLAM::add_se3_gt_utm_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& gt_xyz, const Eigen::Vector3d& utm_xyz, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3GtUTM* edge(new g2o::EdgeSE3GtUTM());
  edge->setMeasurement(gt_xyz);
  edge->setMeasurement_utm(utm_xyz);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);
  return edge;
}

g2o::EdgePlanePriorNormal* GraphSLAM::add_plane_normal_prior_edge(g2o::VertexPlane* v, const Eigen::Vector3d& normal, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgePlanePriorNormal* edge(new g2o::EdgePlanePriorNormal());
  edge->setMeasurement(normal);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgePlanePriorDistance* GraphSLAM::add_plane_distance_prior_edge(g2o::VertexPlane* v, double distance, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgePlanePriorDistance* edge(new g2o::EdgePlanePriorDistance());
  edge->setMeasurement(distance);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PriorXY* GraphSLAM::add_se3_prior_xy_edge(g2o::VertexSE3* v_se3, const Eigen::Vector2d& xy, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3PriorXY* edge(new g2o::EdgeSE3PriorXY());
  edge->setMeasurement(xy);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PriorXYZ* GraphSLAM::add_se3_prior_xyz_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& xyz, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3PriorXYZ* edge(new g2o::EdgeSE3PriorXYZ());
  edge->setMeasurement(xyz);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PriorZ* GraphSLAM::add_se3_prior_z_edge(g2o::VertexSE3* v_se3, const Eigen::Vector1d& z, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3PriorZ* edge(new g2o::EdgeSE3PriorZ());
  edge->setMeasurement(z);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3Z* GraphSLAM::add_se3_z_edge(g2o::VertexSE3* v1, g2o::VertexSE3* v2, const Eigen::Vector1d& z, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3Z* edge(new g2o::EdgeSE3Z());
  edge->setMeasurement(z);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v1;
  edge->vertices()[1] = v2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PriorVec* GraphSLAM::add_se3_prior_vec_edge(g2o::VertexSE3* v_se3, const Eigen::Vector3d& direction, const Eigen::Vector3d& measurement, const Eigen::MatrixXd& information_matrix) {
  Eigen::Matrix<double, 6, 1> m;
  m.head<3>() = direction;
  m.tail<3>() = measurement;

  g2o::EdgeSE3PriorVec* edge(new g2o::EdgeSE3PriorVec());
  edge->setMeasurement(m);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgeSE3PriorQuat* GraphSLAM::add_se3_prior_quat_edge(g2o::VertexSE3* v_se3, const Eigen::Quaterniond& quat, const Eigen::MatrixXd& information_matrix) {
  g2o::EdgeSE3PriorQuat* edge(new g2o::EdgeSE3PriorQuat());
  edge->setMeasurement(quat);
  edge->setInformation(information_matrix);
  edge->vertices()[0] = v_se3;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgePlane* GraphSLAM::add_plane_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector4d& measurement, const Eigen::Matrix4d& information) {
  g2o::EdgePlane* edge(new g2o::EdgePlane());
  edge->setMeasurement(measurement);
  edge->setInformation(information);
  edge->vertices()[0] = v_plane1;
  edge->vertices()[1] = v_plane2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgePlaneIdentity* GraphSLAM::add_plane_identity_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector4d& measurement, const Eigen::Matrix4d& information) {
  g2o::EdgePlaneIdentity* edge(new g2o::EdgePlaneIdentity());
  edge->setMeasurement(measurement);
  edge->setInformation(information);
  edge->vertices()[0] = v_plane1;
  edge->vertices()[1] = v_plane2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgePlaneParallel* GraphSLAM::add_plane_parallel_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector3d& measurement, const Eigen::Matrix3d& information) {
  g2o::EdgePlaneParallel* edge(new g2o::EdgePlaneParallel());
  edge->setMeasurement(measurement);
  edge->setInformation(information);
  edge->vertices()[0] = v_plane1;
  edge->vertices()[1] = v_plane2;
  graph->addEdge(edge);

  return edge;
}

g2o::EdgePlanePerpendicular* GraphSLAM::add_plane_perpendicular_edge(g2o::VertexPlane* v_plane1, g2o::VertexPlane* v_plane2, const Eigen::Vector3d& measurement, const Eigen::MatrixXd& information) {
  g2o::EdgePlanePerpendicular* edge(new g2o::EdgePlanePerpendicular());
  edge->setMeasurement(measurement);
  edge->setInformation(information);
  edge->vertices()[0] = v_plane1;
  edge->vertices()[1] = v_plane2;
  graph->addEdge(edge);

  return edge;
}

void GraphSLAM::add_robust_kernel(g2o::HyperGraph::Edge* edge, const std::string& kernel_type, double kernel_size) {
  if(kernel_type == "NONE") {
    return;
  }

  g2o::RobustKernel* kernel = robust_kernel_factory->construct(kernel_type);
  if(kernel == nullptr) {
    std::cerr << "warning : invalid robust kernel type: " << kernel_type << std::endl;
    return;
  }

  kernel->setDelta(kernel_size);

  g2o::OptimizableGraph::Edge* edge_ = dynamic_cast<g2o::OptimizableGraph::Edge*>(edge);
  edge_->setRobustKernel(kernel);
}

int GraphSLAM::optimize(int num_iterations) {
  g2o::SparseOptimizer* graph = dynamic_cast<g2o::SparseOptimizer*>(this->graph.get());
  if(graph->edges().size() < 10) {
    return -1;
  }

  std::cout << std::endl;
  std::cout << "--- pose graph optimization ---" << std::endl;
  std::cout << "nodes: " << graph->vertices().size() << "   edges: " << graph->edges().size() << std::endl;
  std::cout << "optimizing... " << std::flush;

  std::cout << "init" << std::endl;
  graph->initializeOptimization();
  graph->setVerbose(false);  // Open/Close debug output

  std::cout << "chi2" << std::endl;
  double chi2 = graph->chi2();

  std::cout << "optimizing!!" << std::endl;
  auto t1 = ros::WallTime::now();
  int iterations = graph->optimize(num_iterations);

  auto t2 = ros::WallTime::now();
  std::cout << "done" << std::endl;
  std::cout << "iterations: " << iterations << " / " << num_iterations << std::endl;
  std::cout << "chi2: (before)" << chi2 << " -> (after)" << graph->chi2() << std::endl;
  std::cout << "time: " << boost::format("%.3f") % (t2 - t1).toSec() << "[sec]" << std::endl;

  return iterations;
}

// ---------------------------------------------------------------------------
// Sliding window
// ---------------------------------------------------------------------------

void GraphSLAM::set_window_size(int n) {
  window_size_ = std::max(10, n);
}

int GraphSLAM::optimize_full_graph(int num_iterations) {
  return optimize(num_iterations);
}

void GraphSLAM::rebuild_active_graph() {
  // ---- 1. Determine window bounds ----
  int total = static_cast<int>(all_se3_vertices_.size());
  if (total < 2) return;

  int window_start = std::max(0, total - window_size_);
  // The anchor is the vertex immediately BEHIND the window. It only exists when
  // the window does not already start at vertex 0. Previously anchor_idx was
  // clamped to 0, so while the graph still fitted inside the window
  // (total <= window_size_) the "anchor" and window vertex 0 shared id 0: the
  // second addVertex() failed, id_map[0] was rebound to an orphan vertex that
  // was never in the graph, and every edge touching vertex 0 failed to resolve
  // (g2o "addVertex/addEdge: FATAL" spam, and a segfault once a loop edge hit
  // it). Small sequences spent most of the run in that state.
  const bool has_external_anchor = (window_start > 0);
  const int  anchor_idx = has_external_anchor ? (window_start - 1) : -1;

  // ---- 2. Create fresh active graph with same solver type ----
  active_graph_.reset(new g2o::SparseOptimizer());
  g2o::OptimizationAlgorithmFactory* solver_factory =
      g2o::OptimizationAlgorithmFactory::instance();
  g2o::OptimizationAlgorithmProperty solver_property;
  g2o::OptimizationAlgorithm* solver =
      solver_factory->construct(solver_type_str_, solver_property);
  active_graph_->setAlgorithm(solver);
  if (!active_graph_->solver()) {
    std::cerr << "[GraphSLAM] ERROR: failed to allocate solver for active graph"
              << std::endl;
    active_graph_.reset();
    return;
  }

  // ---- 3. Add anchor vertex (FIXED), only if one exists behind the window ----
  std::unordered_map<int, g2o::VertexSE3*> id_map;
  anchor_vertex_        = nullptr;
  anchor_full_graph_id_ = -1;

  if (has_external_anchor) {
    g2o::VertexSE3* full_anchor = all_se3_vertices_[anchor_idx];
    g2o::VertexSE3* a = new g2o::VertexSE3();
    a->setId(full_anchor->id());
    a->setEstimate(full_anchor->estimate());
    a->setFixed(true);
    active_graph_->addVertex(a);
    anchor_vertex_        = a;
    anchor_full_graph_id_ = full_anchor->id();
    id_map[full_anchor->id()] = a;
  }

  // ---- 4. Add window vertices (FREE) ----
  for (int i = window_start; i < total; ++i) {
    g2o::VertexSE3* fv = all_se3_vertices_[i];
    g2o::VertexSE3* v  = new g2o::VertexSE3();
    v->setId(fv->id());
    v->setEstimate(fv->estimate());
    // Without an external anchor the window starts at vertex 0, so the first
    // window vertex carries the gauge instead.
    v->setFixed(!has_external_anchor && i == window_start);
    active_graph_->addVertex(v);
    id_map[fv->id()] = v;
  }

  // ---- 5. Copy edges whose endpoints are both in the active window ----
  g2o::SparseOptimizer* fg = dynamic_cast<g2o::SparseOptimizer*>(graph.get());

  // ---- 5a. EdgeSE3 (odometry, xrio, preintegration, doppler, loop closures) ----
  // Loop-closure edges connect an in-window vertex to a vertex far in the past
  // (outside the window).  These MUST still be applied: otherwise repeated
  // windowed solves optimise the trailing chain WITHOUT the loop closure but
  // WITH the odometry edges that were stretched to close it, relaxing the chain
  // back to the odometry drift and silently UNDOING the loop closure before its
  // endpoint scrolls out of the window.  (Unary priors such as the planar Z
  // prior survive windowing because they are always in-window — which is why Z
  // closes but XY does not without this.)  For a loop closure touching the
  // window, pull its out-of-window endpoint into the active graph as a FIXED
  // vertex pinned at its current (already-optimised) estimate.
  auto ensure_boundary_vertex = [&](int id) -> g2o::VertexSE3* {
    auto it = id_map.find(id);
    if (it != id_map.end()) return it->second;
    g2o::VertexSE3* src = dynamic_cast<g2o::VertexSE3*>(fg->vertex(id));
    if (!src) return nullptr;
    g2o::VertexSE3* v = new g2o::VertexSE3();
    v->setId(id);
    v->setEstimate(src->estimate());
    v->setFixed(true);  // external boundary: hold the loop closure's far end
    active_graph_->addVertex(v);
    id_map[id] = v;
    return v;
  };

  for (auto* e : fg->edges()) {
    auto* se3e = dynamic_cast<g2o::EdgeSE3*>(e);
    if (!se3e) continue;
    int id0 = se3e->vertices()[0]->id();
    int id1 = se3e->vertices()[1]->id();
    bool in0 = id_map.count(id0) > 0;
    bool in1 = id_map.count(id1) > 0;
    if (!in0 && !in1) continue;  // edge entirely outside the window

    // Consecutive edges (|id0-id1|==1: odometry/xrio/preinteg/doppler) keep the
    // strict rule — both endpoints must already be in the window/anchor — so the
    // rear boundary does not cascade the whole chain back in.  Only loop
    // closures (non-consecutive) may pull in a fixed boundary vertex.
    bool is_loop = (id0 - id1 > 1) || (id1 - id0 > 1);
    // Ablation toggle: when the loop-edge fix is disabled, loop closures obey
    // the same strict rule as consecutive edges (dropped unless BOTH endpoints
    // already sit in the window) — i.e. the legacy behaviour.
    bool may_pull_in = is_loop && sliding_window_include_loop_edges_;
    if (!may_pull_in && !(in0 && in1)) continue;

    g2o::VertexSE3* v0 = may_pull_in ? ensure_boundary_vertex(id0) : id_map[id0];
    g2o::VertexSE3* v1 = may_pull_in ? ensure_boundary_vertex(id1) : id_map[id1];
    if (!v0 || !v1) continue;

    g2o::EdgeSE3* ne = new g2o::EdgeSE3();
    ne->setMeasurement(se3e->measurement());
    ne->setInformation(se3e->information());
    ne->vertices()[0] = v0;
    ne->vertices()[1] = v1;
    active_graph_->addEdge(ne);
  }

  // ---- 5b. EdgeSE3PriorZ (barometer type 1, unary) ----
  for (auto* e : fg->edges()) {
    auto* pe = dynamic_cast<g2o::EdgeSE3PriorZ*>(e);
    if (!pe) continue;
    int id0 = pe->vertices()[0]->id();
    if (!id_map.count(id0)) continue;
    g2o::EdgeSE3PriorZ* ne = new g2o::EdgeSE3PriorZ();
    ne->setMeasurement(pe->measurement());
    ne->setInformation(pe->information());
    ne->vertices()[0] = id_map[id0];
    active_graph_->addEdge(ne);
  }

  // ---- 5c. EdgeSE3Z (barometer type 2, binary) ----
  for (auto* e : fg->edges()) {
    auto* pe = dynamic_cast<g2o::EdgeSE3Z*>(e);
    if (!pe) continue;
    int id0 = pe->vertices()[0]->id();
    int id1 = pe->vertices()[1]->id();
    if (!id_map.count(id0) || !id_map.count(id1)) continue;
    g2o::EdgeSE3Z* ne = new g2o::EdgeSE3Z();
    ne->setMeasurement(pe->measurement());
    ne->setInformation(pe->information());
    ne->vertices()[0] = id_map[id0];
    ne->vertices()[1] = id_map[id1];
    active_graph_->addEdge(ne);
  }

  // ---- 5d. EdgeSE3PriorXY (GPS, unary) ----
  for (auto* e : fg->edges()) {
    auto* pe = dynamic_cast<g2o::EdgeSE3PriorXY*>(e);
    if (!pe) continue;
    int id0 = pe->vertices()[0]->id();
    if (!id_map.count(id0)) continue;
    g2o::EdgeSE3PriorXY* ne = new g2o::EdgeSE3PriorXY();
    ne->setMeasurement(pe->measurement());
    ne->setInformation(pe->information());
    ne->vertices()[0] = id_map[id0];
    active_graph_->addEdge(ne);
  }

  // ---- 5e. EdgeSE3PriorXYZ (GPS, unary) ----
  for (auto* e : fg->edges()) {
    auto* pe = dynamic_cast<g2o::EdgeSE3PriorXYZ*>(e);
    if (!pe) continue;
    int id0 = pe->vertices()[0]->id();
    if (!id_map.count(id0)) continue;
    g2o::EdgeSE3PriorXYZ* ne = new g2o::EdgeSE3PriorXYZ();
    ne->setMeasurement(pe->measurement());
    ne->setInformation(pe->information());
    ne->vertices()[0] = id_map[id0];
    active_graph_->addEdge(ne);
  }
}

int GraphSLAM::sliding_window_optimize(int num_iterations) {
  // Fall back to original full-graph optimisation when toggle is off
  if (!use_sliding_window_) {
    return optimize(num_iterations);
  }

  if (static_cast<int>(all_se3_vertices_.size()) < 2) return -1;

  // (a) Rebuild the active subgraph from the full graph
  rebuild_active_graph();

  if (!active_graph_ || active_graph_->edges().size() < 2) return -1;

  // (b) Optimise the active window
  std::cout << std::endl;
  std::cout << "--- sliding window optimization ---" << std::endl;
  std::cout << "nodes: " << active_graph_->vertices().size()
            << " (full: " << graph->vertices().size() << ")"
            << "   edges: " << active_graph_->edges().size()
            << " (full: " << graph->edges().size() << ")" << std::endl;
  std::cout << "optimizing... " << std::flush;

  active_graph_->initializeOptimization();
  active_graph_->setVerbose(false);

  double chi2_before = active_graph_->chi2();

  auto t1 = ros::WallTime::now();
  int iterations = active_graph_->optimize(num_iterations);
  auto t2 = ros::WallTime::now();

  std::cout << "done" << std::endl;
  std::cout << "iterations: " << iterations << " / " << num_iterations << std::endl;
  std::cout << "chi2: (before)" << chi2_before << " -> (after)" << active_graph_->chi2() << std::endl;
  std::cout << "time: " << boost::format("%.3f") % (t2 - t1).toSec() << "[sec]" << std::endl;

  // (c) Write back corrected poses: active_graph_ → full_graph_
  g2o::SparseOptimizer* fg = dynamic_cast<g2o::SparseOptimizer*>(graph.get());
  for (auto& id_v : fg->vertices()) {
    auto* fv = dynamic_cast<g2o::VertexSE3*>(id_v.second);
    if (!fv || fv->fixed()) continue;
    auto* av = dynamic_cast<g2o::VertexSE3*>(active_graph_->vertex(id_v.first));
    if (av) fv->setEstimate(av->estimate());
  }

  return iterations;
}

void GraphSLAM::save(const std::string& filename) {
  g2o::SparseOptimizer* graph = dynamic_cast<g2o::SparseOptimizer*>(this->graph.get());

  std::ofstream ofs(filename);
  graph->save(ofs);

  g2o::save_robust_kernels(filename + ".kernels", graph);
}

bool GraphSLAM::load(const std::string& filename) {
  std::cout << "loading pose graph..." << std::endl;
  g2o::SparseOptimizer* graph = dynamic_cast<g2o::SparseOptimizer*>(this->graph.get());

  std::ifstream ifs(filename);
  if(!graph->load(ifs)) {
    return false;
  }

  std::cout << "nodes  : " << graph->vertices().size() << std::endl;
  std::cout << "edges  : " << graph->edges().size() << std::endl;

  if(!g2o::load_robust_kernels(filename + ".kernels", graph)) {
    return false;
  }

  return true;
}

}  // namespace radar_graph_slam
