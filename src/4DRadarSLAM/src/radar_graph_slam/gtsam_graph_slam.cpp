// SPDX-License-Identifier: BSD-2-Clause

#include <radar_graph_slam/gtsam_graph_slam.hpp>

#include <fstream>
#include <iostream>
#include <boost/format.hpp>

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/geometry/Pose3.h>

namespace radar_graph_slam {

// ---------------------------------------------------------------------------
// Construction / destruction
// ---------------------------------------------------------------------------

GtsamGraphSLAM::GtsamGraphSLAM(double smoother_lag_sec)
    : smoother_lag(smoother_lag_sec),
      fix_first_node(true),
      first_node_stddev_trans(1.0),
      first_node_stddev_rot(1.0),
      isam2_relinearize_skip(1),
      isam2_relinearize_threshold(0.01) {
  // Build ISAM2 parameters once.  They cannot be changed after construction
  // without rebuilding the smoother (which loses all internal state).
  gtsam::ISAM2Params isam2_params;
  isam2_params.relinearizeSkip = isam2_relinearize_skip;
  isam2_params.setRelinearizeThreshold(isam2_relinearize_threshold);
  isam2_params.findUnusedFactorSlots = true;
  isam2_params.enablePartialRelinearizationCheck = true;

  smoother_ = gtsam::IncrementalFixedLagSmoother(smoother_lag, isam2_params);
}

GtsamGraphSLAM::~GtsamGraphSLAM() {}

// ---------------------------------------------------------------------------
// Key helpers
// ---------------------------------------------------------------------------

gtsam::Key GtsamGraphSLAM::make_key(int idx) {
  return gtsam::Symbol('x', idx);
}

gtsam::Pose3 GtsamGraphSLAM::to_pose3(const Eigen::Isometry3d& pose) {
  return gtsam::Pose3(pose.matrix());
}

Eigen::Isometry3d GtsamGraphSLAM::from_pose3(const gtsam::Pose3& pose) {
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.matrix() = pose.matrix();
  return iso;
}

gtsam::SharedNoiseModel GtsamGraphSLAM::to_noise_model(
    const Eigen::MatrixXd& info_ros) {
  // Input info matrix is in ROS layout:  [tx, ty, tz, rx, ry, rz]
  // GTSAM Pose3 tangent space layout is: [rx, ry, rz, tx, ty, tz]
  // Re-order the 6×6 matrix accordingly.
  Eigen::Matrix<double, 6, 6> info_gtsam;
  // Translation block: ROS(0:2,0:2) → GTSAM(3:5,3:5)
  info_gtsam.block<3, 3>(3, 3) = info_ros.block<3, 3>(0, 0);
  // Rotation block:    ROS(3:5,3:5) → GTSAM(0:2,0:2)
  info_gtsam.block<3, 3>(0, 0) = info_ros.block<3, 3>(3, 3);
  // Off-diagonal: ROS trans-rot → GTSAM rot-trans
  info_gtsam.block<3, 3>(0, 3) = info_ros.block<3, 3>(3, 0);
  info_gtsam.block<3, 3>(3, 0) = info_ros.block<3, 3>(0, 3);

  // Symmetrise to be safe.
  info_gtsam = 0.5 * (info_gtsam + info_gtsam.transpose());

  return gtsam::noiseModel::Gaussian::Information(info_gtsam);
}

// ---------------------------------------------------------------------------
// Vertex management
// ---------------------------------------------------------------------------

int GtsamGraphSLAM::add_se3_node(const Eigen::Isometry3d& pose, double timestamp) {
  const int id = next_id_++;
  const gtsam::Key key = make_key(id);
  const gtsam::Pose3 p = to_pose3(pose);

  new_values_.insert(key, p);

  // Store per-vertex timestamp for marginalisation ordering.
  pending_timestamps_[key] = timestamp;

  // Grow the estimates cache so get_pose() works immediately.
  if (static_cast<int>(estimates_.size()) <= id) {
    estimates_.resize(id + 1);
  }
  estimates_[id] = pose;

  return id;
}

// ---------------------------------------------------------------------------
// Edge management
// ---------------------------------------------------------------------------

void GtsamGraphSLAM::add_se3_edge(int v1_idx, int v2_idx,
                                  const Eigen::Isometry3d& relative_pose,
                                  const Eigen::MatrixXd& info_6x6) {
  const gtsam::Key k1 = make_key(v1_idx);
  const gtsam::Key k2 = make_key(v2_idx);
  const gtsam::Pose3 measurement = to_pose3(relative_pose);
  const auto noise = to_noise_model(info_6x6);

  new_factors_.add(gtsam::BetweenFactor<gtsam::Pose3>(k1, k2, measurement, noise));
}

// ---------------------------------------------------------------------------
// Optimisation
// ---------------------------------------------------------------------------

int GtsamGraphSLAM::optimize() {
  // Populate the timestamp map from the per-vertex stamps that were stored
  // by add_se3_node().  Each vertex gets its own ROS stamp so the smoother
  // can correctly order states for marginalisation even within a batch.
  timestamps_.clear();
  for (const auto& kv : new_values_) {
    auto it = pending_timestamps_.find(kv.key);
    if (it != pending_timestamps_.end()) {
      timestamps_[kv.key] = it->second;
      latest_timestamp_ = std::max(latest_timestamp_, it->second);
    } else {
      // Fallback: use the previous latest timestamp (should not happen).
      timestamps_[kv.key] = latest_timestamp_;
    }
  }
  pending_timestamps_.clear();

  // If requested, add a strong prior on the first node.
  if (fix_first_node && !first_node_added_ && new_values_.exists(make_key(0))) {
    // Noise: independent 3-DOF translation + 3-DOF rotation
    Eigen::Matrix<double, 6, 1> sigmas;
    sigmas << first_node_stddev_rot,  first_node_stddev_rot,  first_node_stddev_rot,
              first_node_stddev_trans, first_node_stddev_trans, first_node_stddev_trans;
    const auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);

    // Use the current estimate from new_values_ as the prior target.
    const gtsam::Pose3 prior_target = new_values_.at<gtsam::Pose3>(make_key(0));
    new_factors_.add(gtsam::PriorFactor<gtsam::Pose3>(make_key(0), prior_target, prior_noise));
    first_node_added_ = true;
  }

  // Run the incremental iSAM2 update — this performs the actual optimisation.
  // The smoother maintains internal state (Bayes tree, linearisation points)
  // across calls so each update is O(num_new_factors), not O(graph_size).
  smoother_.update(new_factors_, new_values_, timestamps_);

  // Retrieve the latest estimate for all active variables.
  const gtsam::Values result = smoother_.calculateEstimate();

  // Update the estimates cache.
  for (const auto& kv : result) {
    const gtsam::Key key = kv.key;
    const int idx = gtsam::Symbol(key).index();
    if (static_cast<int>(estimates_.size()) <= idx) {
      estimates_.resize(idx + 1);
    }
    estimates_[idx] = from_pose3(result.at<gtsam::Pose3>(key));
  }

  // Clear the accumulated buffers for the next cycle.
  new_factors_ = gtsam::NonlinearFactorGraph();
  new_values_.clear();
  // timestamps_ is cleared at the top of each optimize() call.

  return 1;  // iSAM2 always performs one incremental update per call
}

// ---------------------------------------------------------------------------
// Query
// ---------------------------------------------------------------------------

Eigen::Isometry3d GtsamGraphSLAM::get_pose(int idx) const {
  if (idx < 0 || idx >= static_cast<int>(estimates_.size())) {
    return Eigen::Isometry3d::Identity();
  }
  return estimates_[idx];
}

int GtsamGraphSLAM::num_vertices() const {
  return next_id_;
}

// ---------------------------------------------------------------------------
// Save (g2o-compatible ASCII format for interoperability with offline tools)
// ---------------------------------------------------------------------------

void GtsamGraphSLAM::save(const std::string& filename) const {
  std::ofstream ofs(filename);
  if (!ofs.is_open()) {
    std::cerr << "[GtsamGraphSLAM] ERROR: cannot open " << filename
              << " for writing." << std::endl;
    return;
  }

  ofs.precision(12);

  // Vertices
  for (int i = 0; i < static_cast<int>(estimates_.size()); ++i) {
    const Eigen::Isometry3d& pose = estimates_[i];
    const Eigen::Vector3d t = pose.translation();
    const Eigen::Quaterniond q(pose.rotation());
    ofs << "VERTEX_SE3:QUAT " << i << " "
        << t.x() << " " << t.y() << " " << t.z() << " "
        << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
  }

  // Edges — we do not store them explicitly in this minimal implementation;
  // the raw iSAM2 internal factors are not easily iterable in g2o format.
  // The .g2o file will contain vertices only, which is sufficient for many
  // offline tools (e.g. evo_traj from the keyframe stamps).
  // Full edge export can be added later if needed.

  ofs.close();
  std::cout << "[GtsamGraphSLAM] saved " << estimates_.size()
            << " vertices to " << filename << std::endl;
}

}  // namespace radar_graph_slam
