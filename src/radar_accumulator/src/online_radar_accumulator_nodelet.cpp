/**
 * online_radar_accumulator_nodelet.cpp
 *
 * Online sliding-window radar accumulator with Covariance Intersection (CI)
 * odometry fusion, as a ROS nodelet, optionally combining x_rio and
 * scan-matching odometry sources.
 *
 * Topic flow:
 *   input  /radar0, /radar1, /radar2   raw PointCloud2 (x,y,z,velocity,cross_section)
 *   input  /rio/odom                   x_rio nav_msgs/Odometry with full 6×6 pose covariance
 *   input  /odom  (optional)           scan-matching nav_msgs/Odometry (used in fused/scanmatch mode)
 *   output /radar/accumulated          PointCloud2 with cov_xx…cov_zz per-point fields
 *
 * Parameters (private):
 *   radar_topics          (vector<string>)   default ["/radar0","/radar1","/radar2"]
 *   radar_ids             (vector<int>)      radar number N of each topic, default: the
 *                                            last digits of the topic ("/radar2" -> 2)
 *   odom_topic_xrio       (string)           default "/rio/odom"
 *   odom_topic_scanmatch  (string)           default "/odom"
 *   output_topic          (string)           default "/radar/accumulated"
 *   accumulation_window   (double)           seconds, default 2.0
 *   odometry_fusion_mode  (string)           "xrio_only" | "scanmatch_only" | "fused", default "xrio_only"
 *   include_covariance    (bool)             attach per-point cov fields, default true
 *   dist_var              (double)           global fallback range variance coeff, default 0.86
 *   azimuth_var_deg       (double)           global fallback azimuth std-dev [deg], default 0.7
 *   elevation_var_deg     (double)           global fallback elevation std-dev [deg], default 1.0
 *   radar_N_dist_var      (double)           per-radar range variance coeff (N = 0,1,2)
 *   radar_N_azimuth_var_deg   (double)       per-radar azimuth std-dev [deg]
 *   radar_N_elevation_var_deg (double)       per-radar elevation std-dev [deg]
 *   min_cov_eigenvalue    (double)           floor for scan-match pose covariance eigenvalues, default 1e-4
 *   vehicle_imu_pos       (vector<double>)   IMU position in vehicle frame [x,y,z]
 *   vehicle_imu_rpy       (vector<double>)   IMU RPY in vehicle frame [r,p,y]
 *   radar_N_pos / radar_N_rpy  per-radar extrinsics (N = 0,1,2)
 *   The radar_N_* parameters and slot N of /rio/state follow the radar number,
 *   not the position in radar_topics.
 */

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

#include <x_rio/XRioState.h>
#include <rio_utils/timing_log.h>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace radar_accumulator {

// ============================================================================
// Eigen aliases
// ============================================================================
using Mat4d = Eigen::Matrix4d;
using Mat3d = Eigen::Matrix3d;
using Vec3d = Eigen::Vector3d;
using Mat6d = Eigen::Matrix<double, 6, 6>;

// ============================================================================
// SE(3) math
// ============================================================================
static Mat4d buildTransform(const Vec3d& pos, const Vec3d& rpy) {
  Mat3d Rx = Eigen::AngleAxisd(rpy(0), Vec3d::UnitX()).toRotationMatrix();
  Mat3d Ry = Eigen::AngleAxisd(rpy(1), Vec3d::UnitY()).toRotationMatrix();
  Mat3d Rz = Eigen::AngleAxisd(rpy(2), Vec3d::UnitZ()).toRotationMatrix();
  Mat4d T = Mat4d::Identity();
  T.block<3,3>(0,0) = Rz * Ry * Rx;
  T.block<3,1>(0,3) = pos;
  return T;
}

static inline Mat3d skew(const Vec3d& v) {
  Mat3d S;
  S <<  0,    -v(2),  v(1),
        v(2),  0,    -v(0),
       -v(1),  v(0),  0;
  return S;
}

static Mat6d se3Adjoint(const Mat4d& T) {
  const Mat3d C = T.block<3,3>(0,0);
  const Vec3d t = T.block<3,1>(0,3);
  Mat6d Ad = Mat6d::Zero();
  Ad.block<3,3>(0,0) = C;
  Ad.block<3,3>(3,0) = skew(t) * C;
  Ad.block<3,3>(3,3) = C;
  return Ad;
}

// ROS layout [pos(0-2), att(3-5)]  →  Lie layout [phi(att,0-2), rho(pos,3-5)]
static Mat6d leftToRightCov(const Mat6d& P_ros, const Mat4d& T) {
  Mat6d P_lie = Mat6d::Zero();
  P_lie.block<3,3>(0,0) = P_ros.block<3,3>(3,3);
  P_lie.block<3,3>(0,3) = P_ros.block<3,3>(3,0);
  P_lie.block<3,3>(3,0) = P_ros.block<3,3>(0,3);
  P_lie.block<3,3>(3,3) = P_ros.block<3,3>(0,0);
  Mat6d Ad_inv = se3Adjoint(T.inverse());
  return Ad_inv * P_lie * Ad_inv.transpose();
}

// Right-perturbation covariance of the step k -> k+1.
//
// The odometry source (/rio/odom_drift) already publishes the process-noise
// covariance of the interval that ended at sample k+1, so no differencing is
// performed here: the increment is converted from the world-frame ROS layout
// [pos, att] to the body-frame Lie layout [phi, rho] used by the adjoint
// recursion.
//
// Conversion: the filter's error state carries independent world-frame
// perturbations (dp, dtheta) of the body pose. The equivalent SE(3) LEFT
// perturbation is phi_l = dtheta, rho_l = dp - dtheta x t (the attitude
// perturbation rotates the body position about the origin, and rho_l must
// compensate). Composing with Ad(T^-1) to obtain the right perturbation, the
// [t]x lever terms cancel exactly:
//   phi_r = R^T dtheta,   rho_r = R^T (dp - dtheta x t) - R^T [-t]x dtheta
//         = R^T dp.
// So the end-to-end map is the block rotation diag(R^T, R^T). Conjugating by
// the full absolute-pose adjoint WITHOUT the rho_l compensation — the earlier
// behaviour — leaks attitude variance into translation with |t_world|^2 gain,
// which grew along the trajectory and dominated everything.
//
// Differencing absolute filter covariances — the still-earlier behaviour — is
// invalid because radar velocity updates reduce them, making the difference
// indefinite at essentially every step; the PSD clamp then inflated the result
// by one to two orders of magnitude.
static Mat6d computeIncrementalRightCov(const Mat6d& P_ros_k, const Mat6d& P_ros_kp1,
                                         const Mat4d& T_k, const Mat4d& T_kp1) {
  (void)P_ros_k;
  (void)T_k;
  Mat6d P_lie = Mat6d::Zero();
  P_lie.block<3,3>(0,0) = P_ros_kp1.block<3,3>(3,3);
  P_lie.block<3,3>(0,3) = P_ros_kp1.block<3,3>(3,0);
  P_lie.block<3,3>(3,0) = P_ros_kp1.block<3,3>(0,3);
  P_lie.block<3,3>(3,3) = P_ros_kp1.block<3,3>(0,0);
  const Mat3d Rt = T_kp1.block<3,3>(0,0).transpose();
  Mat6d B = Mat6d::Zero();
  B.block<3,3>(0,0) = Rt;
  B.block<3,3>(3,3) = Rt;
  // Congruence with a rotation preserves PSD — no clamp needed.
  return B * P_lie * B.transpose();
}

// Radar measurement covariance (APDGICP spherical model)
static Mat3d computeRadarMeasCov(const Vec3d& p, double dist_var,
                                  double az_deg, double el_deg) {
  const double dist = p.norm();
  if (dist < 1e-6) return Mat3d::Identity() * 0.01;
  const double s_r  = dist * dist_var / 400.0;
  const double s_az = dist * std::sin(az_deg * M_PI / 180.0);
  const double s_el = dist * std::sin(el_deg * M_PI / 180.0);
  const double elev = std::atan2(std::hypot(p(0), p(1)), p(2));
  const double azim = std::atan2(p(1), p(0));
  const double ce = std::cos(elev), se = std::sin(elev);
  const double ca = std::cos(azim), sa = std::sin(azim);
  Mat3d R_el; R_el << ce, 0, se, 0, 1, 0, -se, 0, ce;
  Mat3d R_az; R_az << ca, -sa, 0, sa, ca, 0, 0, 0, 1;
  // Columns of R: elevation direction, azimuth direction, line of sight.
  const Mat3d  R = R_az * R_el;
  const Vec3d  s(s_el, s_az, s_r);
  const Mat3d  A = R * s.asDiagonal();
  return A * A.transpose();
}

// Per-point position covariance (trajectory + sensor components).
//
// p_src_imu  : point coordinates in the IMU body frame at scan time
//              (used for the trajectory Jacobian)
// Sigma_xi   : 6×6 right-perturbation SE(3) covariance of the relative
//              transform from scan time to reference time (Lie layout)
// C_ref_src  : rotation matrix R_{ref←scan} (= R_rel in buildAndPublish)
// dist_var, az_deg, el_deg : per-radar noise parameters
// p_radar    : point coordinates in the radar sensor frame at scan time
//              (used so noise is modelled in the frame where the specs apply)
// C_imu_radar: rotation matrix R_{IMU←radar} from the static extrinsic
//              (= T_imu_radar.block<3,3>(0,0))
static Mat3d computePointCov(const Vec3d& p_src_imu, const Mat6d& Sigma_xi,
                               const Mat3d& C_ref_src,
                               double dist_var, double az_deg, double el_deg,
                               const Vec3d& p_radar, const Mat3d& C_imu_radar) {
  // Trajectory covariance – Jacobian uses the IMU-frame point coordinates.
  Eigen::Matrix<double,3,6> J;
  J.block<3,3>(0,0) = -skew(p_src_imu);
  J.block<3,3>(0,3) =  Mat3d::Identity();
  const Mat3d traj_cov = C_ref_src * J * Sigma_xi * J.transpose() * C_ref_src.transpose();

  // Sensor covariance – noise is modelled in the radar sensor frame using
  // p_radar, then rotated to the reference frame via the combined DCM:
  //   C_{ref←radar} = C_{ref←scan_imu} * C_{scan_imu←radar}
  const Mat3d C_combined = C_ref_src * C_imu_radar;
  const Mat3d sensor_cov = C_combined
                         * computeRadarMeasCov(p_radar, dist_var, az_deg, el_deg)
                         * C_combined.transpose();
  return traj_cov + sensor_cov;
}

// ============================================================================
// Odometry buffer
// ============================================================================
struct OdomSample {
  double time;
  Mat4d  pose;
  Mat6d  cov_ros;  // ROS layout [pos(0-2), att(3-5)]
  Mat3d  cov_vel = Mat3d::Zero();  // velocity covariance, navigation frame (twist.covariance)
};

class OdomBuffer {
public:
  void push(const nav_msgs::Odometry& msg, double min_cov_eigenvalue = 1e-9) {
    OdomSample s;
    s.time = msg.header.stamp.toSec();

    const auto& p = msg.pose.pose.position;
    const auto& q = msg.pose.pose.orientation;
    Eigen::Quaterniond eq(q.w, q.x, q.y, q.z);
    s.pose = Mat4d::Identity();
    s.pose.block<3,3>(0,0) = eq.toRotationMatrix();
    s.pose.block<3,1>(0,3) = Vec3d(p.x, p.y, p.z);

    // ROS covariance layout [x,y,z, rx,ry,rz]
    const auto& c = msg.pose.covariance;
    s.cov_ros = Mat6d::Zero();
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j)
        s.cov_ros(i,j) = c[i*6+j];

    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        s.cov_vel(i,j) = msg.twist.covariance[i*6+j];

    // Floor eigenvalues of the covariance to avoid singularities
    if (min_cov_eigenvalue > 0.0) {
      Eigen::SelfAdjointEigenSolver<Mat6d> eig(s.cov_ros);
      s.cov_ros = eig.eigenvectors()
                * eig.eigenvalues().cwiseMax(min_cov_eigenvalue).asDiagonal()
                * eig.eigenvectors().transpose();
    }

    samples_.push_back(s);
  }

  // Trim samples older than cutoff_time
  void trimBefore(double cutoff_time) {
    while (samples_.size() > 2 && samples_.front().time < cutoff_time)
      samples_.pop_front();
  }

  // Linearly interpolate pose and covariance at query time
  bool interpolate(double t, Mat4d& pose_out, Mat6d& cov_out) const {
    if (samples_.empty()) return false;
    if (t <= samples_.front().time) { pose_out = samples_.front().pose; cov_out = samples_.front().cov_ros; return true; }
    if (t >= samples_.back().time)  { pose_out = samples_.back().pose;  cov_out = samples_.back().cov_ros;  return true; }
    // Binary search for bracketing samples
    size_t lo = 0, hi = samples_.size() - 1;
    while (hi - lo > 1) {
      size_t mid = (lo + hi) / 2;
      if (samples_[mid].time <= t) lo = mid; else hi = mid;
    }
    const auto& a = samples_[lo];
    const auto& b = samples_[hi];
    double alpha = (t - a.time) / (b.time - a.time);
    // Slerp rotation, lerp translation
    Eigen::Quaterniond qa(a.pose.block<3,3>(0,0));
    Eigen::Quaterniond qb(b.pose.block<3,3>(0,0));
    Eigen::Quaterniond qr = qa.slerp(alpha, qb);
    pose_out = Mat4d::Identity();
    pose_out.block<3,3>(0,0) = qr.toRotationMatrix();
    pose_out.block<3,1>(0,3) = (1.0 - alpha) * a.pose.block<3,1>(0,3)
                              +        alpha  * b.pose.block<3,1>(0,3);
    cov_out = (1.0 - alpha) * a.cov_ros + alpha * b.cov_ros;
    return true;
  }

  // Accumulate trajectory SE(3) covariance from t_src to t_ref using the
  // recursive Adjoint formula
  std::pair<Mat4d, Mat6d> accumulateCov(double t_src, double t_ref) const {
    if (samples_.empty())
      return {Mat4d::Identity(), Mat6d::Zero()};

    // Find index range covering [t_src, t_ref]
    auto idxAt = [&](double t) -> size_t {
      if (t <= samples_.front().time) return 0;
      if (t >= samples_.back().time)  return samples_.size() - 1;
      size_t lo = 0, hi = samples_.size() - 1;
      while (hi - lo > 1) {
        size_t mid = (lo + hi) / 2;
        if (samples_[mid].time <= t) lo = mid; else hi = mid;
      }
      return lo;
    };

    size_t i0 = idxAt(t_src);
    size_t i1 = idxAt(t_ref);
    if (i1 <= i0) {
      Mat4d T_src, T_ref;  Mat6d C_src, C_ref;
      interpolate(t_src, T_src, C_src);
      interpolate(t_ref, T_ref, C_ref);
      Mat4d T_rel = T_ref.inverse() * T_src;
      return {T_rel, Mat6d::Zero()};
    }

    // Accumulate covariance step by step
    Mat6d Sigma_acc = Mat6d::Zero();
    Mat4d T_acc = Mat4d::Identity();

    for (size_t k = i0; k < i1; ++k) {
      const auto& sk   = samples_[k];
      const auto& sk1  = samples_[k + 1];
      Mat6d Sigma_incr = computeIncrementalRightCov(sk.cov_ros, sk1.cov_ros, sk.pose, sk1.pose);
      Mat4d T_step = sk.pose.inverse() * sk1.pose;  // T_{k,k+1}
      // Body-frame chaining T_{i,k+1} = T_{i,k} T_{k,k+1} composes right
      // perturbations as xi_total = Ad(T_step^-1) xi_acc + xi_incr, so the
      // accumulated covariance is conjugated by the INVERSE of the new step.
      Mat6d Ad_step = se3Adjoint(T_step.inverse());
      Sigma_acc = Sigma_incr + Ad_step * Sigma_acc * Ad_step.transpose();
      T_acc = T_acc * T_step;
    }
    return {T_acc, Sigma_acc};
  }

  bool empty() const { return samples_.empty(); }
  double frontTime() const { return samples_.empty() ? 0.0 : samples_.front().time; }
  double backTime()  const { return samples_.empty() ? 0.0 : samples_.back().time;  }

  // Read-only access to internal samples for snapshotting
  const std::deque<OdomSample>& samples() const { return samples_; }

private:
  std::deque<OdomSample> samples_;
};

// ============================================================================
// O(n) prefix covariance — avoids the O(n*k) cost of calling accumulateCov
// once per scan.
//
// prefixCov[k].first  = T_acc from sample[0] to sample[k]
//                       = samples[0].pose.inverse() * samples[k].pose
// prefixCov[k].second = accumulated trajectory covariance from sample[0] to k
//                       (right-perturbation, Lie layout)
//
// For interval [i → j] the covariance is:
//   T_{i→j} = samples[i].pose.inverse() * samples[j].pose
//   Sigma_{i→j} = Sigma_prefix[j] - Ad(T_{i→j}) * Sigma_prefix[i] * Ad(T_{i→j})^T
//   (clamped to PSD)
// ============================================================================
static void buildPrefixCov(const std::deque<OdomSample>& s,
                            std::vector<std::pair<Mat4d, Mat6d>>& prefix)
{
  const size_t n = s.size();
  prefix.resize(n, {Mat4d::Identity(), Mat6d::Zero()});
  if (n == 0) return;
  prefix[0] = {Mat4d::Identity(), Mat6d::Zero()};
  for (size_t k = 0; k + 1 < n; ++k) {
    const Mat6d Sigma_incr = computeIncrementalRightCov(
        s[k].cov_ros, s[k+1].cov_ros, s[k].pose, s[k+1].pose);
    const Mat4d T_step  = s[k].pose.inverse() * s[k+1].pose;
    const Mat6d Ad_step = se3Adjoint(T_step.inverse());
    prefix[k+1].second = Sigma_incr + Ad_step * prefix[k].second * Ad_step.transpose();
    prefix[k+1].first  = prefix[k].first * T_step;
  }
}

// Query covariance for interval [i → j] from a prebuilt prefix table.
// Returns (T_rel_i_to_j, Sigma_i_to_j) with Sigma clamped PSD.
static std::pair<Mat4d, Mat6d> intervalCovFromPrefix(
    const std::deque<OdomSample>& s,
    const std::vector<std::pair<Mat4d, Mat6d>>& prefix,
    size_t i, size_t j)
{
  if (j <= i) return {Mat4d::Identity(), Mat6d::Zero()};
  const Mat4d T_ij    = s[i].pose.inverse() * s[j].pose;
  const Mat6d Ad_ij   = se3Adjoint(T_ij.inverse());
  Mat6d Sigma_ij = prefix[j].second - Ad_ij * prefix[i].second * Ad_ij.transpose();
  // Clamp to PSD
  Eigen::SelfAdjointEigenSolver<Mat6d> eig(Sigma_ij);
  Sigma_ij = eig.eigenvectors()
           * eig.eigenvalues().cwiseMax(0.0).asDiagonal()
           * eig.eigenvectors().transpose();
  return {T_ij, Sigma_ij};
}

// Binary search: return the largest index k such that s[k].time <= t.
// Clamps to [0, s.size()-1].
static size_t lowerIdx(const std::deque<OdomSample>& s, double t)
{
  if (s.empty()) return 0;
  if (t <= s.front().time) return 0;
  if (t >= s.back().time)  return s.size() - 1;
  size_t lo = 0, hi = s.size() - 1;
  while (hi - lo > 1) {
    size_t mid = (lo + hi) / 2;
    if (s[mid].time <= t) lo = mid; else hi = mid;
  }
  return lo;
}

// ============================================================================
// Covariance Intersection on SE(3) Lie algebra
// ============================================================================
// Finds omega in [0,1] minimising det(Sigma_fused) = det((omega*OmA + (1-w)*OmB)^{-1})
static double ciOptimalOmega(const Mat6d& Omega_A, const Mat6d& Omega_B) {
  const double phi = (std::sqrt(5.0) - 1.0) / 2.0;
  double a = 0.0, b = 1.0;
  auto cost = [&](double w) -> double {
    return (w * Omega_A + (1.0 - w) * Omega_B).inverse().determinant();
  };
  double c = b - phi * (b - a);
  double d = a + phi * (b - a);
  for (int iter = 0; iter < 60; ++iter) {
    if (std::abs(b - a) < 1e-7) break;
    if (cost(c) < cost(d)) b = d; else a = c;
    c = b - phi * (b - a);
    d = a + phi * (b - a);
  }
  return (a + b) * 0.5;
}

// Fuse two absolute SE(3) pose estimates with right-perturbation covariances
// using Covariance Intersection.  T_B's covariance is expressed relative to T_A.
// Returns {T_fused, Sigma_fused (right-perturbation, Lie layout)}
static std::pair<Mat4d, Mat6d> ciPoseFuse(const Mat4d& T_A, const Mat6d& Sigma_A_lie,
                                           const Mat4d& T_B, const Mat6d& Sigma_B_lie) {
  // Express Sigma_B in the frame of T_A (T_A is the reference)
  const Mat4d T_A_inv_T_B = T_A.inverse() * T_B;
  const Mat6d Ad_inv = se3Adjoint(T_A_inv_T_B.inverse());
  const Mat6d Sigma_B_rel = Ad_inv * Sigma_B_lie * Ad_inv.transpose();

  // Avoid numerical issues: ensure PSD
  auto clampPSD = [](const Mat6d& M) -> Mat6d {
    Eigen::SelfAdjointEigenSolver<Mat6d> eig(M);
    return eig.eigenvectors()
           * eig.eigenvalues().cwiseMax(1e-12).asDiagonal()
           * eig.eigenvectors().transpose();
  };
  const Mat6d SA_clean = clampPSD(Sigma_A_lie);
  const Mat6d SB_clean = clampPSD(Sigma_B_rel);
  const Mat6d Omega_A  = SA_clean.inverse();
  const Mat6d Omega_B  = SB_clean.inverse();

  const double omega = ciOptimalOmega(Omega_A, Omega_B);
  const Mat6d Omega_fused = omega * Omega_A + (1.0 - omega) * Omega_B;
  const Mat6d Sigma_fused = Omega_fused.inverse();

  // xi_A = 0 (T_A is the reference), so only the T_B term contributes
  // xi_B = Log(T_A^{-1} * T_B)  — approximated by translational + rotational components
  const Mat3d R_rel = T_A_inv_T_B.block<3,3>(0,0);
  const Vec3d t_rel = T_A_inv_T_B.block<3,1>(0,3);
  // Lie algebra vector (first-order approximation for small perturbations)
  Eigen::AngleAxisd aa(R_rel);
  Eigen::Matrix<double,6,1> xi_B;
  xi_B.head<3>() = aa.axis() * aa.angle();  // phi (rotation)
  xi_B.tail<3>() = t_rel;                   // rho (translation)

  const Eigen::Matrix<double,6,1> xi_fused =
      Sigma_fused * ((1.0 - omega) * Omega_B * xi_B);

  // Reconstruct T_fused = T_A * Exp(xi_fused)
  const Vec3d phi = xi_fused.head<3>();
  const Vec3d rho = xi_fused.tail<3>();
  const double ang = phi.norm();
  Mat4d T_fused = Mat4d::Identity();
  if (ang > 1e-10) {
    T_fused.block<3,3>(0,0) = Eigen::AngleAxisd(ang, phi / ang).toRotationMatrix();
  }
  T_fused.block<3,1>(0,3) = rho;
  T_fused = T_A * T_fused;

  return {T_fused, Sigma_fused};
}

// ============================================================================
// Radar point buffer
// ============================================================================
struct RawScan {
  double      time;
  std::string topic;
  // Heap data is owned via shared_ptr so copying RawScan (for snapshots) is
  // O(1) — no 1200-byte memcpy per scan — keeping brk churn minimal.
  std::shared_ptr<std::vector<double>> pts;  // [x,y,z,velocity,intensity], stride 5
  int         n_pts;

  RawScan() : time(0.0), n_pts(0), pts(std::make_shared<std::vector<double>>()) {}
};

// ============================================================================
// OnlineRadarAccumulatorNodelet
// ============================================================================
class OnlineRadarAccumulatorNodelet : public nodelet::Nodelet {
public:
  virtual void onInit() {
    nh_  = getNodeHandle();
    pnh_ = getPrivateNodeHandle();

    // Parameters
    accumulation_window_  = pnh_.param<double>("accumulation_window",  2.0);
    include_covariance_   = pnh_.param<bool>  ("include_covariance",   true);
    dist_var_             = pnh_.param<double>("dist_var",             0.86);
    azimuth_var_deg_      = pnh_.param<double>("azimuth_var_deg",      0.7);
    elevation_var_deg_    = pnh_.param<double>("elevation_var_deg",    1.0);
    // Floor applied to each odometry covariance pushed into the buffers.
    // The xrio buffer receives per-interval process-noise INCREMENTS
    // (/rio/odom_drift) whose true eigenvalues are ~1e-8..5e-7; the old
    // default of 1e-4 — sized for absolute pose covariances — sat 2-4 orders
    // of magnitude above every real increment and replaced the EKF process
    // noise entirely. 1e-12 only guards the matrix inversions in the
    // scanmatch/fused CI paths.
    min_cov_eigenvalue_   = pnh_.param<double>("min_cov_eigenvalue",   1e-12);
    // Diagnostic multiplier on the trajectory covariance (variance units), used
    // to establish how sensitive registration is to its magnitude. 1.0 = the
    // propagated value; the physical claim is only ever made at 1.0.
    traj_cov_scale_       = pnh_.param<double>("traj_cov_scale",       1.0);
    // Two terms the odometry increments miss, calibrated per platform against
    // ground truth (0 = off): a vertical position random walk [m/sqrt(s)] and
    // a carried yaw-rate error [deg/s]. traj_cov_scale multiplies them too.
    traj_cov_vertical_density_ = pnh_.param<double>("traj_cov_vertical_density", 0.0);
    traj_cov_yaw_rate_sigma_   = pnh_.param<double>("traj_cov_yaw_rate_sigma_deg", 0.0) * M_PI / 180.0;
    std::string output_topic = pnh_.param<std::string>("output_topic", "/radar/accumulated");
    fusion_mode_          = pnh_.param<std::string>("odometry_fusion_mode", "xrio_only");
    std::string odom_xrio       = pnh_.param<std::string>("odom_topic_xrio",      "/rio/odom");
    std::string odom_scanmatch  = pnh_.param<std::string>("odom_topic_scanmatch", "/odom");

    NODELET_INFO("[OnlineAccumulator] window=%.1fs mode=%s",
                 accumulation_window_, fusion_mode_.c_str());

    // Use x_rio estimated extrinsics when available
    use_estimated_extrinsics_ = pnh_.param<bool>("use_estimated_extrinsics", false);

    // Load radar extrinsics T^{vehicle}_{radar_N}
    pnh_.param("radar_topics", radar_topics_,
               std::vector<std::string>{"/radar0", "/radar1", "/radar2"});

    // Vehicle-to-IMU transform
    std::vector<double> imu_pos_v, imu_rpy_v;
    pnh_.param("vehicle_imu_pos", imu_pos_v, std::vector<double>{0.0, -0.13, 0.7125});
    pnh_.param("vehicle_imu_rpy", imu_rpy_v, std::vector<double>{0.0,  0.0,  0.0});
    Vec3d imu_pos(imu_pos_v[0], imu_pos_v[1], imu_pos_v[2]);
    Vec3d imu_rpy(imu_rpy_v[0], imu_rpy_v[1], imu_rpy_v[2]);
    Mat4d T_v_imu = buildTransform(imu_pos, imu_rpy);
    Mat4d T_imu_v = T_v_imu.inverse();

    // Radar number N of each topic. It selects the radar_N_* parameters and
    // slot N of x_rio's /rio/state, so a subset of radar_topics keeps each
    // radar's own calibration (x_rio keeps one slot per radar). Taken from
    // radar_ids when given, else from the last digits of the topic
    // ("/radar2" -> 2), else from the position in radar_topics.
    std::vector<int> radar_ids;
    pnh_.param("radar_ids", radar_ids, std::vector<int>{});
    if (!radar_ids.empty() && radar_ids.size() != radar_topics_.size()) {
      NODELET_FATAL("[OnlineAccumulator] radar_ids has %zu entries, radar_topics %zu",
                    radar_ids.size(), radar_topics_.size());
      ros::shutdown();
      return;
    }

    for (size_t i = 0; i < radar_topics_.size(); ++i) {
      const std::string& topic = radar_topics_[i];
      int id = static_cast<int>(i);
      if (!radar_ids.empty()) {
        id = radar_ids[i];
      } else {
        const size_t last = topic.find_last_of("0123456789");
        if (last != std::string::npos) {
          const size_t first = topic.find_last_not_of("0123456789", last) + 1;
          id = std::stoi(topic.substr(first, last - first + 1));
        } else {
          NODELET_WARN("[OnlineAccumulator]  %s has no radar number, using its position %d",
                       topic.c_str(), id);
        }
      }
      for (const auto& kv : radar_id_) {
        if (kv.second == id) {
          NODELET_FATAL("[OnlineAccumulator] %s and %s are both radar %d",
                        kv.first.c_str(), topic.c_str(), id);
          ros::shutdown();
          return;
        }
      }
      radar_id_[topic] = id;
      std::string key = "radar_" + std::to_string(id);

      std::vector<double> rpos_v, rrpy_v;
      pnh_.param(key + "_pos", rpos_v, std::vector<double>{0.0, 0.0, 0.0});
      pnh_.param(key + "_rpy", rrpy_v, std::vector<double>{0.0, 0.0, 0.0});
      Vec3d rpos(rpos_v[0], rpos_v[1], rpos_v[2]);
      Vec3d rrpy(rrpy_v[0], rrpy_v[1], rrpy_v[2]);

      // T^{IMU}_{radar} = T^{IMU}_{vehicle} * T^{vehicle}_{radar}
      Mat4d T_v_r  = buildTransform(rpos, rrpy);
      T_imu_radar_[topic] = T_imu_v * T_v_r;

      // Per-radar sensor noise parameters (fall back to global values if absent)
      radar_dist_var_[topic]          = pnh_.param<double>(key + "_dist_var",          dist_var_);
      radar_azimuth_var_deg_[topic]   = pnh_.param<double>(key + "_azimuth_var_deg",   azimuth_var_deg_);
      radar_elevation_var_deg_[topic] = pnh_.param<double>(key + "_elevation_var_deg", elevation_var_deg_);

      NODELET_INFO("[OnlineAccumulator]  %s  dist_var=%.3f  az_deg=%.2f  el_deg=%.2f",
                   topic.c_str(),
                   radar_dist_var_[topic],
                   radar_azimuth_var_deg_[topic],
                   radar_elevation_var_deg_[topic]);

      field_offsets_[topic] = {-1, -1, -1, -1, -1};

      subs_.push_back(nh_.subscribe<sensor_msgs::PointCloud2>(
          topic, 64,
          boost::bind(&OnlineRadarAccumulatorNodelet::radarCb, this, _1, topic)));

      NODELET_INFO("[OnlineAccumulator]  radar topic %s loaded as %s: pos=[%.5f %.5f %.5f] rpy=[%.6f %.6f %.6f]",
                   topic.c_str(), key.c_str(), rpos(0), rpos(1), rpos(2),
                   rrpy(0), rrpy(1), rrpy(2));
    }

    // Odometry subscribers
    if (fusion_mode_ == "scanmatch_only") {
      sub_odom_A_ = nh_.subscribe(odom_scanmatch, 256,
          &OnlineRadarAccumulatorNodelet::odomBCb, this);
    } else if (fusion_mode_ == "fused") {
      sub_odom_A_ = nh_.subscribe(odom_xrio, 256,
          &OnlineRadarAccumulatorNodelet::odomACb, this);
      sub_odom_B_ = nh_.subscribe(odom_scanmatch, 256,
          &OnlineRadarAccumulatorNodelet::odomBCb, this);
    } else {
      // xrio_only (default)
      sub_odom_A_ = nh_.subscribe(odom_xrio, 256,
          &OnlineRadarAccumulatorNodelet::odomACb, this);
    }

    if (use_estimated_extrinsics_) {
      sub_xrio_state_ = nh_.subscribe("/rio/state", 10,
          &OnlineRadarAccumulatorNodelet::xrioStateCb, this);
      NODELET_INFO("[OnlineAccumulator] using estimated extrinsics from /rio/state");
    }

    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic, 10);

    // Optional secondary publisher for raw (single-frame) clouds used by
    // RadarGraphSlamNodelet when use_raw_cloud_for_map=true.
    raw_output_topic_ = pnh_.param<std::string>("raw_output_topic", "");
    raw_window_s_     = pnh_.param<double>("raw_window", 0.1);
    if (!raw_output_topic_.empty()) {
      raw_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(raw_output_topic_, 10);
      NODELET_INFO("[OnlineAccumulator] raw output topic=%s window=%.2fs",
                   raw_output_topic_.c_str(), raw_window_s_);
    }
  }

private:
  // ---------------------------------------------------------------------------
  // Dynamic extrinsics from x_rio /rio/state
  void xrioStateCb(const x_rio::XRioStateConstPtr& msg) {
    std::lock_guard<std::mutex> lock(extrinsics_mutex_);
    for (const auto& kv : radar_id_) {
      const std::string& topic = kv.first;
      const size_t i = static_cast<size_t>(kv.second);
      if (kv.second < 0 || i >= msg->l_b_r.size() || i >= msg->eul_b_r_deg.size()) {
        NODELET_WARN_ONCE("[OnlineAccumulator] /rio/state has no slot for %s (radar %d): "
                          "static extrinsic kept", topic.c_str(), kv.second);
        continue;
      }
      estimated_l_b_r_[topic] = Vec3d(msg->l_b_r[i].x, msg->l_b_r[i].y, msg->l_b_r[i].z);
      estimated_eul_b_r_deg_[topic] = Vec3d(msg->eul_b_r_deg[i].x,
                                              msg->eul_b_r_deg[i].y,
                                              msg->eul_b_r_deg[i].z);
    }
  }

  // Returns T^{IMU}_{radar} — either the latest x_rio estimate (if enabled and
  // available) or the static launch-file fallback.
  Mat4d getDynamicT_imu_radar(const std::string& topic) const {
    if (!use_estimated_extrinsics_) return T_imu_radar_.at(topic);
    std::lock_guard<std::mutex> lock(extrinsics_mutex_);
    auto lit = estimated_l_b_r_.find(topic);
    auto eit = estimated_eul_b_r_deg_.find(topic);
    if (lit == estimated_l_b_r_.end() || eit == estimated_eul_b_r_deg_.end())
      return T_imu_radar_.at(topic);  // not yet received — fall back to static
    const Vec3d pos = lit->second;
    const Vec3d rpy_rad(eit->second(0) * M_PI / 180.0,
                         eit->second(1) * M_PI / 180.0,
                         eit->second(2) * M_PI / 180.0);
    return buildTransform(pos, rpy_rad);
    // NOTE: no T_imu_v multiplication needed — x_rio's body frame IS the IMU
    // frame, and the launch file sets vehicle_imu_pos/rpy to identity.
  }

  // ---------------------------------------------------------------------------
  void odomACb(const nav_msgs::OdometryConstPtr& msg) {
    std::unique_lock<std::mutex> lk(mtx_);
    buf_A_.push(*msg, min_cov_eigenvalue_);
    buf_A_.trimBefore(msg->header.stamp.toSec() - accumulation_window_ - 1.0);
    // maybePublishUnlocked will release lk before heavy computation
    maybePublishUnlocked(msg->header.stamp.toSec(), lk);
  }

  void odomBCb(const nav_msgs::OdometryConstPtr& msg) {
    std::unique_lock<std::mutex> lk(mtx_);
    buf_B_.push(*msg, min_cov_eigenvalue_);
    buf_B_.trimBefore(msg->header.stamp.toSec() - accumulation_window_ - 1.0);
    if (fusion_mode_ == "scanmatch_only" || fusion_mode_ == "fused")
      maybePublishUnlocked(msg->header.stamp.toSec(), lk);
  }

  void radarCb(const sensor_msgs::PointCloud2ConstPtr& msg,
               const std::string& topic) {
    std::unique_lock<std::mutex> lk(mtx_);
    rio::TimingLog::Scope timed(timing_, "radar_in", msg->header.stamp.toSec(),
                                static_cast<long>(msg->width * msg->height));

    // Locate field offsets on first message for this topic
    auto& offs = field_offsets_[topic];
    if (offs[0] < 0) {
      for (const auto& f : msg->fields) {
        if      (f.name == "x")             offs[0] = f.offset;
        else if (f.name == "y")             offs[1] = f.offset;
        else if (f.name == "z")             offs[2] = f.offset;
        else if (f.name == "velocity")      offs[3] = f.offset;
        else if (f.name == "cross_section") offs[4] = f.offset;
      }
    }
    if (offs[0] < 0) return;

    RawScan scan;
    scan.time  = msg->header.stamp.toSec();
    scan.topic = topic;
    const int n = static_cast<int>(msg->width * msg->height);
    const uint32_t ps = msg->point_step;
    scan.pts->reserve(static_cast<size_t>(n) * 5);
    for (int i = 0; i < n; ++i) {
      const uint8_t* src = &msg->data[static_cast<size_t>(i) * ps];
      float x, y, z, vel = 0.f, inten = 0.f;
      std::memcpy(&x,     src + offs[0], sizeof(float));
      std::memcpy(&y,     src + offs[1], sizeof(float));
      std::memcpy(&z,     src + offs[2], sizeof(float));
      if (offs[3] >= 0) std::memcpy(&vel,   src + offs[3], sizeof(float));
      if (offs[4] >= 0) std::memcpy(&inten, src + offs[4], sizeof(float));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

      // Transform point to IMU frame using (possibly dynamic) extrinsic T^{IMU}_{radar}
      const Mat4d T = getDynamicT_imu_radar(topic);
      const Mat3d  R = T.block<3,3>(0,0);
      const Vec3d  t = T.block<3,1>(0,3);
      const Vec3d p_imu = R * Vec3d(x, y, z) + t;
      scan.pts->push_back(p_imu(0));
      scan.pts->push_back(p_imu(1));
      scan.pts->push_back(p_imu(2));
      scan.pts->push_back(static_cast<double>(vel));
      scan.pts->push_back(static_cast<double>(inten));
    }
    scan.n_pts = static_cast<int>(scan.pts->size() / 5);

    radar_buffer_.push_back(std::move(scan));

    // Trim buffer
    const double oldest = scan.time - accumulation_window_ - 0.5;
    while (radar_buffer_.size() > 1 && radar_buffer_.front().time < oldest)
      radar_buffer_.pop_front();
  }

  // ---------------------------------------------------------------------------
  // Called under mtx_.
  // Checks rate/readiness, snapshots shared data, releases the lock, then
  // does all heavy computation without holding the mutex.
  // The unique_lock is passed in so we can unlock it here.
  void maybePublishUnlocked(double t_ref, std::unique_lock<std::mutex>& lk) {
    const bool accum_wanted = pub_.getNumSubscribers() > 0;
    const bool raw_wanted   = !raw_output_topic_.empty() && raw_pub_.getNumSubscribers() > 0;
    if (!accum_wanted && !raw_wanted) return;
    if (t_ref - last_pub_time_ < 1.0 / 15.0) return;

    const OdomBuffer& primary = (fusion_mode_ == "scanmatch_only") ? buf_B_ : buf_A_;
    if (primary.empty()) return;
    if (primary.backTime()  < t_ref - 0.1)                        return;
    if (primary.frontTime() > t_ref - accumulation_window_ * 0.5) return;

    // Snapshot all shared data while still holding the lock
    std::deque<RawScan>    radar_snap  = radar_buffer_;
    std::deque<OdomSample> snap_A      = buf_A_.samples();
    std::deque<OdomSample> snap_B      = buf_B_.samples();
    last_pub_time_ = t_ref;

    // Release the mutex BEFORE all heavy computation so radar/odom callbacks
    // are never blocked by the point cloud assembly.
    lk.unlock();

    const auto t0 = rio::TimingLog::now();
    buildAndPublish(t_ref, radar_snap, snap_A, snap_B);
    timing_.record("accumulate", t0, t_ref, static_cast<long>(radar_snap.size()));
  }

  // ---------------------------------------------------------------------------
  // Heavy computation — called WITHOUT the mutex held.
  // Uses O(n) prefix covariance instead of the previous O(n*k) per-scan walk.
  void buildAndPublish(double t_ref,
                       const std::deque<RawScan>&    radar_snap,
                       const std::deque<OdomSample>& snap_A,
                       const std::deque<OdomSample>& snap_B)
  {
    // Choose active odom snapshot
    const std::deque<OdomSample>& odom_snap =
        (fusion_mode_ == "scanmatch_only") ? snap_B : snap_A;
    if (odom_snap.empty()) return;

    // --- Reference pose at t_ref (interpolate from snapshot) ---
    // Re-use OdomBuffer interpolation by building a temporary buffer-like object.
    // We'll do the interpolation inline since we have direct access to the deque.
    auto interpolateSnap = [](const std::deque<OdomSample>& s, double t,
                               Mat4d& T_out, Mat6d& C_out) -> bool {
      if (s.empty()) return false;
      if (t <= s.front().time) { T_out = s.front().pose; C_out = s.front().cov_ros; return true; }
      if (t >= s.back().time)  { T_out = s.back().pose;  C_out = s.back().cov_ros;  return true; }
      size_t lo = 0, hi = s.size() - 1;
      while (hi - lo > 1) { size_t mid=(lo+hi)/2; if(s[mid].time<=t) lo=mid; else hi=mid; }
      const auto& a = s[lo]; const auto& b = s[hi];
      double alpha = (t - a.time) / (b.time - a.time);
      Eigen::Quaterniond qa(a.pose.block<3,3>(0,0)), qb(b.pose.block<3,3>(0,0));
      T_out = Mat4d::Identity();
      T_out.block<3,3>(0,0) = qa.slerp(alpha, qb).toRotationMatrix();
      T_out.block<3,1>(0,3) = (1.0-alpha)*a.pose.block<3,1>(0,3) + alpha*b.pose.block<3,1>(0,3);
      C_out = (1.0-alpha)*a.cov_ros + alpha*b.cov_ros;
      return true;
    };

    Mat4d T_ref; Mat6d C_ref_unused;
    if (!interpolateSnap(odom_snap, t_ref, T_ref, C_ref_unused)) return;

    // --- Build O(n) prefix covariance table (computed ONCE for all scans) ---
    // Reuse member buffer to avoid per-call allocation
    std::vector<std::pair<Mat4d,Mat6d>>& prefix = prefix_scratch_;
    prefix.clear();
    if (include_covariance_) buildPrefixCov(odom_snap, prefix);

    // --- Collect all valid radar points in window [t_ref - window, t_ref] ---
    const double t_start = t_ref - accumulation_window_;

    std::vector<double>& flat_pts  = flat_pts_scratch_;
    std::vector<double>& flat_covs = flat_covs_scratch_;
    flat_pts.clear();
    flat_covs.clear();
    // Reserve to expected max (capacity retained across calls — no re-alloc):
    if (flat_pts.capacity()  < 8000 * 5) flat_pts.reserve(8000 * 5);
    if (flat_covs.capacity() < 8000 * 6) flat_covs.reserve(8000 * 6);

    for (const auto& scan : radar_snap) {
      if (scan.time < t_start || scan.time > t_ref) continue;

      // Relative transform: IMU-at-scan → IMU-at-ref
      Mat4d T_scan; Mat6d C_scan_unused;
      if (!interpolateSnap(odom_snap, scan.time, T_scan, C_scan_unused)) continue;
      const Mat4d T_rel = T_ref.inverse() * T_scan;
      const Mat3d R_rel = T_rel.block<3,3>(0,0);
      const Vec3d t_rel = T_rel.block<3,1>(0,3);

      // O(1) covariance lookup using the prefix table
      Mat6d Sigma_xi = Mat6d::Zero();
      if (include_covariance_ && !prefix.empty()) {
        const size_t i_scan = lowerIdx(odom_snap, scan.time);
        const size_t i_ref  = lowerIdx(odom_snap, t_ref);
        auto tc = intervalCovFromPrefix(odom_snap, prefix, i_scan, i_ref);
        // Anchor term: the increments are re-anchored with zero velocity error,
        // but the velocity error at the scan integrates into the relative
        // position, rho += C_ref^T dv dt (right perturbation at the ref end).
        const double dt = t_ref - scan.time;
        const Mat3d C_ref = T_ref.block<3,3>(0,0);
        tc.second.block<3,3>(3,3) += dt * dt * C_ref.transpose() * odom_snap[i_scan].cov_vel * C_ref;
        // Vertical position random walk: the filter's measurement updates also
        // move its vertical position, which the process-noise increments do not
        // contain. Variance q^2 dt along the navigation-frame vertical, expressed
        // in the ref frame like the anchor term.
        if (traj_cov_vertical_density_ > 0.0) {
          const Vec3d u = C_ref.row(2).transpose();
          tc.second.block<3,3>(3,3) += traj_cov_vertical_density_ * traj_cov_vertical_density_ * dt * u * u.transpose();
        }
        // tc.second is the right-perturbation covariance of T_{scan<-ref}
        // (the chain the prefix recursion builds, anchored at the ref end).
        // The point equation uses J(r_src) with the right perturbation of
        // T_rel = T_{ref<-scan} = tc.first^-1, anchored at the scan end.
        // For X = T^-1, a right perturbation maps as xi_X = -Ad(T) xi_T, so
        // Sigma_needed = Ad(T) Sigma Ad(T)^T with T = tc.first (Monte-Carlo
        // verified).
        const Mat6d Ad_T = se3Adjoint(tc.first);
        Sigma_xi = Ad_T * tc.second * Ad_T.transpose();
        // Yaw-rate error carried over the interval (gyro-z bias error): fully
        // correlated, so its rotation grows as dt, not sqrt(dt) as the
        // independent increments do. Added about body z at the scan end, after
        // the map, so it adds no lever-arm term to the translation.
        Sigma_xi(2,2) += traj_cov_yaw_rate_sigma_ * traj_cov_yaw_rate_sigma_ * dt * dt;
        Sigma_xi *= traj_cov_scale_;
      }

      // Per-radar noise parameters and extrinsic rotation (looked up once per scan)
      const double dv  = radar_dist_var_.count(scan.topic)          ? radar_dist_var_.at(scan.topic)          : dist_var_;
      const double av  = radar_azimuth_var_deg_.count(scan.topic)   ? radar_azimuth_var_deg_.at(scan.topic)   : azimuth_var_deg_;
      const double ev  = radar_elevation_var_deg_.count(scan.topic) ? radar_elevation_var_deg_.at(scan.topic) : elevation_var_deg_;
      // R_{IMU←radar}: used to rotate measurement noise from radar frame to IMU frame
      Mat3d R_imu_radar = Mat3d::Identity();
      Vec3d t_imu_radar = Vec3d::Zero();
      {
        const Mat4d T_ir = getDynamicT_imu_radar(scan.topic);
        R_imu_radar = T_ir.block<3,3>(0,0);
        t_imu_radar = T_ir.block<3,1>(0,3);
      }

      for (int i = 0; i < scan.n_pts; ++i) {
        const double* p = &(*scan.pts)[static_cast<size_t>(i) * 5];
        const Vec3d p_src(p[0], p[1], p[2]);  // point in IMU frame at scan time
        const Vec3d p_ref = R_rel * p_src + t_rel;

        flat_pts.push_back(p_ref(0));
        flat_pts.push_back(p_ref(1));
        flat_pts.push_back(p_ref(2));
        flat_pts.push_back(p[3]);
        flat_pts.push_back(p[4]);

        if (include_covariance_) {
          // Back-project to radar sensor frame so noise is modelled at source
          const Vec3d p_radar = R_imu_radar.transpose() * (p_src - t_imu_radar);
          const Mat3d cov = computePointCov(p_src, Sigma_xi, R_rel,
                                             dv, av, ev,
                                             p_radar, R_imu_radar);
          flat_covs.push_back(cov(0,0));
          flat_covs.push_back(cov(0,1));
          flat_covs.push_back(cov(0,2));
          flat_covs.push_back(cov(1,1));
          flat_covs.push_back(cov(1,2));
          flat_covs.push_back(cov(2,2));
        }
      }
    }

    const int n_pts = static_cast<int>(flat_pts.size() / 5);
    if (n_pts == 0) return;

    // Build output PointCloud2
    const uint32_t n_fields = include_covariance_ ? 11u : 5u;
    const uint32_t pstep    = n_fields * 4u;  // float32 per field
    sensor_msgs::PointCloud2 out;
    out.header.stamp.fromSec(t_ref);
    out.header.frame_id = "imu";  // imu is connected: radar_map→odom→imu
    out.height       = 1;
    out.width        = static_cast<uint32_t>(n_pts);
    out.is_dense     = false;
    out.is_bigendian = false;
    out.point_step   = pstep;
    out.row_step     = pstep * static_cast<uint32_t>(n_pts);

    auto addF = [&](const std::string& name, uint32_t off) {
      sensor_msgs::PointField pf;
      pf.name = name; pf.offset = off;
      pf.datatype = sensor_msgs::PointField::FLOAT32; pf.count = 1;
      out.fields.push_back(pf);
    };
    addF("x",         0);  addF("y",      4);  addF("z",      8);
    addF("velocity", 12);  addF("intensity", 16);
    if (include_covariance_) {
      addF("cov_xx", 20); addF("cov_xy", 24); addF("cov_xz", 28);
      addF("cov_yy", 32); addF("cov_yz", 36); addF("cov_zz", 40);
    }

    out.data.resize(static_cast<size_t>(n_pts) * pstep, 0u);
    for (int i = 0; i < n_pts; ++i) {
      uint8_t* dst = &out.data[static_cast<size_t>(i) * pstep];
      const double* sp = &flat_pts[static_cast<size_t>(i) * 5];
      auto writeF = [&](int byte_off, float v) {
        std::memcpy(dst + byte_off, &v, sizeof(float));
      };
      writeF( 0, static_cast<float>(sp[0]));
      writeF( 4, static_cast<float>(sp[1]));
      writeF( 8, static_cast<float>(sp[2]));
      writeF(12, static_cast<float>(sp[3]));
      writeF(16, static_cast<float>(sp[4]));
      if (include_covariance_) {
        const double* sc = &flat_covs[static_cast<size_t>(i) * 6];
        writeF(20, static_cast<float>(sc[0]));
        writeF(24, static_cast<float>(sc[1]));
        writeF(28, static_cast<float>(sc[2]));
        writeF(32, static_cast<float>(sc[3]));
        writeF(36, static_cast<float>(sc[4]));
        writeF(40, static_cast<float>(sc[5]));
      }
    }
    pub_.publish(out);

    // Secondary raw publish: only the most recent scans within raw_window_s_
    if (!raw_output_topic_.empty() && raw_pub_.getNumSubscribers() > 0) {
      buildAndPublishRaw(t_ref, radar_snap, odom_snap);
    }
  }

  // Publishes a PointCloud2 containing only the scans from the latest
  // raw_window_s_ seconds (single trigger interval), motion-compensated to
  // t_ref.  No per-point covariance is computed since this cloud is used
  // purely for map visualization.
  void buildAndPublishRaw(double t_ref,
                          const std::deque<RawScan>&    radar_snap,
                          const std::deque<OdomSample>& odom_snap)
  {
    if (odom_snap.empty()) return;

    auto interpolateSnap = [](const std::deque<OdomSample>& s, double t,
                               Mat4d& T_out) -> bool {
      if (s.empty()) return false;
      if (t <= s.front().time) { T_out = s.front().pose; return true; }
      if (t >= s.back().time)  { T_out = s.back().pose;  return true; }
      size_t lo = 0, hi = s.size() - 1;
      while (hi - lo > 1) { size_t mid=(lo+hi)/2; if(s[mid].time<=t) lo=mid; else hi=mid; }
      const auto& a = s[lo]; const auto& b = s[hi];
      double alpha = (t - a.time) / (b.time - a.time);
      Eigen::Quaterniond qa(a.pose.block<3,3>(0,0)), qb(b.pose.block<3,3>(0,0));
      T_out = Mat4d::Identity();
      T_out.block<3,3>(0,0) = qa.slerp(alpha, qb).toRotationMatrix();
      T_out.block<3,1>(0,3) = (1.0-alpha)*a.pose.block<3,1>(0,3) + alpha*b.pose.block<3,1>(0,3);
      return true;
    };

    Mat4d T_ref;
    if (!interpolateSnap(odom_snap, t_ref, T_ref)) return;

    const double t_start = t_ref - raw_window_s_;
    std::vector<float> pts;  // x,y,z,intensity interleaved
    pts.reserve(512 * 4);

    for (const auto& scan : radar_snap) {
      if (scan.time < t_start || scan.time > t_ref) continue;
      Mat4d T_scan;
      if (!interpolateSnap(odom_snap, scan.time, T_scan)) continue;
      const Mat4d T_rel = T_ref.inverse() * T_scan;
      const Mat3d R_rel = T_rel.block<3,3>(0,0);
      const Vec3d t_rel = T_rel.block<3,1>(0,3);
      for (int i = 0; i < scan.n_pts; ++i) {
        const double* p = &(*scan.pts)[static_cast<size_t>(i) * 5];
        const Vec3d p_ref = R_rel * Vec3d(p[0], p[1], p[2]) + t_rel;
        pts.push_back(static_cast<float>(p_ref(0)));
        pts.push_back(static_cast<float>(p_ref(1)));
        pts.push_back(static_cast<float>(p_ref(2)));
        pts.push_back(static_cast<float>(p[4]));  // intensity
      }
    }

    const int n_pts = static_cast<int>(pts.size() / 4);
    if (n_pts == 0) return;

    constexpr uint32_t pstep = 4u * 4u;  // 4 float32 fields
    sensor_msgs::PointCloud2 raw_out;
    raw_out.header.stamp.fromSec(t_ref);
    raw_out.header.frame_id = "imu";
    raw_out.height       = 1;
    raw_out.width        = static_cast<uint32_t>(n_pts);
    raw_out.is_dense     = false;
    raw_out.is_bigendian = false;
    raw_out.point_step   = pstep;
    raw_out.row_step     = pstep * static_cast<uint32_t>(n_pts);
    auto addF = [&](const std::string& name, uint32_t off) {
      sensor_msgs::PointField pf;
      pf.name = name; pf.offset = off;
      pf.datatype = sensor_msgs::PointField::FLOAT32; pf.count = 1;
      raw_out.fields.push_back(pf);
    };
    addF("x", 0); addF("y", 4); addF("z", 8); addF("intensity", 12);
    raw_out.data.resize(static_cast<size_t>(n_pts) * pstep, 0u);
    std::memcpy(raw_out.data.data(), pts.data(),
                static_cast<size_t>(n_pts) * pstep);
    raw_pub_.publish(raw_out);
  }

  // (getOdomAt is no longer needed — pose interpolation is done inline in
  //  buildAndPublish using snapshotted deques.  Kept as dead code guard.)

  // ---------------------------------------------------------------------------
  ros::NodeHandle nh_, pnh_;
  std::mutex mtx_;

  std::vector<ros::Subscriber>                       subs_;
  ros::Subscriber                                    sub_odom_A_, sub_odom_B_;
  ros::Publisher                                     pub_;
  ros::Publisher                                     raw_pub_;
  std::string                                        raw_output_topic_;
  double                                             raw_window_s_ = 0.1;

  OdomBuffer buf_A_;   // Source A: x_rio or scan-matching (scanmatch_only mode)
  OdomBuffer buf_B_;   // Source B: scan-matching (fused mode only)

  std::deque<RawScan>                                radar_buffer_;
  std::map<std::string, Mat4d>                       T_imu_radar_;
  std::map<std::string, std::array<int,5>>           field_offsets_;

  // Dynamic extrinsics from x_rio /rio/state
  bool                                               use_estimated_extrinsics_ = false;
  std::vector<std::string>                           radar_topics_;
  std::map<std::string, int>                         radar_id_;              // topic -> radar number N
  ros::Subscriber                                    sub_xrio_state_;
  mutable std::mutex                                 extrinsics_mutex_;
  std::map<std::string, Vec3d>                       estimated_l_b_r_;       // keyed by topic
  std::map<std::string, Vec3d>                       estimated_eul_b_r_deg_; // keyed by topic, in degrees

  double      accumulation_window_;
  bool        include_covariance_;
  // Global fallback noise parameters (used when no per-radar override is set)
  double      dist_var_, azimuth_var_deg_, elevation_var_deg_;
  // Per-radar sensor noise parameters (keyed by topic, e.g. "/radar0")
  std::map<std::string, double>                      radar_dist_var_;
  std::map<std::string, double>                      radar_azimuth_var_deg_;
  std::map<std::string, double>                      radar_elevation_var_deg_;
  double      min_cov_eigenvalue_;
  double      traj_cov_scale_;
  double      traj_cov_vertical_density_ = 0.0;  // [m/sqrt(s)]
  double      traj_cov_yaw_rate_sigma_   = 0.0;  // [rad/s]
  std::string fusion_mode_;
  double      last_pub_time_ = -1e9;

  // Per-call scratch buffers — allocated once and reused to avoid per-publish
  // heap churn (which inflates RSS via glibc brk fragmentation).
  std::vector<double>                    flat_pts_scratch_;
  std::vector<double>                    flat_covs_scratch_;
  std::vector<std::pair<Mat4d, Mat6d>>   prefix_scratch_;

  // Wall-clock time per input scan and per accumulated cloud (count: scans in the snapshot)
  rio::TimingLog timing_{"accumulator"};
};

}  // namespace radar_accumulator

PLUGINLIB_EXPORT_CLASS(radar_accumulator::OnlineRadarAccumulatorNodelet,
                       nodelet::Nodelet)
