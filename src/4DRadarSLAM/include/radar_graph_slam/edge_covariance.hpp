// SPDX-License-Identifier: BSD-2-Clause
//
// Covariances of the two odometry edges, kept free of ROS so that unit tests
// exercise exactly this code.
//
// Conventions (paper notation): Lie layout xi = [phi; rho], rotation first,
// radians.  Ad(T) = [[C, 0], [t^ C, C]] in that layout.
//
// Edge error frames (verified on g2o 2020.5.3 and GTSAM BetweenFactor): both
// put the error to the right of the measurement Z, i.e. in the frame of the
// SECOND vertex of the edge.
//   x_rio edge  (prev -> cur, Z = T_{K n}): error in F_n  -> right perturbation of T_{K n}
//   SM edge     (cur -> prev, Z = T_{n K}): error in F_K  -> left  perturbation of T_{K n}
#pragma once

#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace radar_graph_slam {
namespace edge_cov {

using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

inline Mat3 hat(const Eigen::Vector3d& v) {
  Mat3 m;
  m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
  return m;
}

inline Mat6 adjoint(const Mat4& T) {
  const Mat3 C = T.block<3, 3>(0, 0);
  Mat6 A = Mat6::Zero();
  A.block<3, 3>(0, 0) = C;
  A.block<3, 3>(3, 0) = hat(T.block<3, 1>(0, 3)) * C;
  A.block<3, 3>(3, 3) = C;
  return A;
}

inline Mat4 inverse(const Mat4& T) {
  Mat4 Ti = Mat4::Identity();
  Ti.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  Ti.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return Ti;
}

// ROS pose covariance [p; theta] <-> Lie [phi; rho]: swap the two 3x3 blocks.
inline Mat6 swap_blocks(const Mat6& P) {
  Mat6 Q;
  Q.block<3, 3>(0, 0) = P.block<3, 3>(3, 3);
  Q.block<3, 3>(0, 3) = P.block<3, 3>(3, 0);
  Q.block<3, 3>(3, 0) = P.block<3, 3>(0, 3);
  Q.block<3, 3>(3, 3) = P.block<3, 3>(0, 0);
  return Q;
}

inline Mat6 symmetrize(const Mat6& S) { return 0.5 * (S + S.transpose()); }

// ---------------------------------------------------------------------------
// x_rio (Doppler-inertial) edge
// ---------------------------------------------------------------------------
// One /rio/odom_drift message: pose at the end of its interval and the process
// noise accumulated over that interval, ROS layout [p; theta], both errors in
// the navigation frame (x_rio error state).
struct XrioDriftSample {
  double t;
  Mat4 T;       // T_{w b} at t
  Mat6 P_ros;   // drift covariance of the interval ending at t
};

/**
 * Relative covariance of T_{b(t0) b(t1)} as a RIGHT perturbation at F_{b(t1)}
 * (the error frame of the x_rio edge), Lie layout.
 *
 *  Sigma_incr,k = B_k swap(P_drift,k) B_k^T,  B_k = blockdiag(C_k^T, C_k^T)
 *      (nav-frame (dp, dtheta) -> body right perturbation; exact)
 *  Sigma        = Sigma_incr,k + Ad(T_step^-1) Sigma Ad(T_step^-1)^T
 *      (right-perturbation compounding, as in the accumulator)
 *  + anchor term: the drift is re-anchored with zero velocity error, but the
 *    velocity error at t0 integrates into the relative position:
 *      rho += C_n^T dv_nav (t1 - t0)  =>  Sigma_rho += dt^2 C_n^T Sigma_v C_n
 *    (fully correlated over the interval; calibrated against GT on SNAIL
 *     20240113_3 / 20240115_2, z robust sd 0.86 / 1.41, vs 16 / 26 without it).
 *  + translational random walk: the filter's measurement updates also move its
 *    position, which the process-noise increments do not contain.  Variance
 *    (t1 - t0) diag(q_h^2, q_h^2, q_v^2) in the navigation frame (horizontal,
 *    vertical), expressed at F_n like the anchor term:
 *      Sigma_rho += (t1 - t0) C_n^T diag(q_h^2, q_h^2, q_v^2) C_n
 *    In body axes a tilted vehicle sees a sin^2(tilt) share of each density on
 *    the other axes.  Both 0 = the model without it.
 *
 * @param Sigma_v_nav velocity covariance at t0 (nav frame); zero disables the term.
 * @param n_steps     out: number of drift increments used
 * @param horizontal_density, vertical_density  q_h, q_v [m/sqrt(s)]
 */
inline Mat6 accumulate_xrio_drift_cov(const std::deque<XrioDriftSample>& q, double t0, double t1,
                                      const Mat3& Sigma_v_nav, int* n_steps = nullptr,
                                      double horizontal_density = 0.0, double vertical_density = 0.0) {
  Mat6 S = Mat6::Zero();
  int n = 0;
  const XrioDriftSample* last = nullptr;
  for (size_t i = 0; i + 1 < q.size(); ++i) {
    const XrioDriftSample& a = q[i];
    const XrioDriftSample& b = q[i + 1];
    if (b.t <= t0) continue;
    if (a.t >= t1) break;
    const Mat3 Ct = b.T.block<3, 3>(0, 0).transpose();
    Mat6 B = Mat6::Zero();
    B.block<3, 3>(0, 0) = Ct;
    B.block<3, 3>(3, 3) = Ct;
    const Mat6 inc = B * swap_blocks(b.P_ros) * B.transpose();
    const Mat6 A = adjoint(inverse(inverse(a.T) * b.T));
    S = inc + A * S * A.transpose();
    last = &b;
    ++n;
  }
  if (last) {
    const Mat3 Cn = last->T.block<3, 3>(0, 0);
    const double dt = t1 - t0;
    S.block<3, 3>(3, 3) += dt * dt * Cn.transpose() * Sigma_v_nav * Cn;
    if (horizontal_density > 0.0 || vertical_density > 0.0) {
      const Eigen::Vector3d w(horizontal_density * horizontal_density, horizontal_density * horizontal_density,
                              vertical_density * vertical_density);
      S.block<3, 3>(3, 3) += dt * Cn.transpose() * w.asDiagonal() * Cn;
    }
  }
  if (n_steps) *n_steps = n;
  return symmetrize(S);
}

/**
 * Eviction for the x_rio buffers the graph reads when it builds an x_rio edge.
 * The edge is built when the graph flushes the keyframe, which can be minutes
 * after the keyframe was created, so a count bound alone drops samples the
 * edge still needs.  The oldest element is dropped only while the buffer holds
 * more than @p min_count elements AND the element after it is not newer than
 * @p keep_from: the last element at or before keep_from and everything after
 * it stay.  keep_from = +inf gives the count bound alone; whatever a count
 * bound keeps is still kept, so the result only differs where the count bound
 * would have dropped a sample newer than keep_from.
 */
template <typename Deque, typename StampFn>
inline void evict_older_than(Deque& q, size_t min_count, double keep_from, StampFn stamp) {
  while (q.size() > min_count && q.size() > 1 && stamp(q[1]) <= keep_from) q.pop_front();
}

// ---------------------------------------------------------------------------
// Scan-matching registration covariance (one registration)
// ---------------------------------------------------------------------------
// Localizability Hessian of one registration, built from the aligned cloud in
// the target frame F_K, ROS layout [t; r]:
//   H = sum_i l_i l_i^T,  l_i = [n_i; p_i x n_i]
// (point-to-plane residual n^T (p + dphi x p + drho - q), left perturbation).
//
// Modes of the registration covariance Sigma_j (Lie layout [phi; rho]):
//   iso     diag(f/d_ref^2 1_3, f 1_3), d_ref = 10 m
//   diag    iso scaled per DoF by (s_i / mean_block(s))^strength,
//           s_i = 1/(H_ii/M + reg)
//   full    kappa f (H/M)^-1 (Cholesky solve), kappa = scale.  Guard for a
//           numerically singular H/M only (lambda_min <= 6 u lambda_max, u the
//           machine epsilon; noise-free synthetic scenes): there the inverse
//           does not exist and the eigenvalues are floored instead,
//           kappa f sum_k v_k v_k^T / (lambda_k + eps), eps = 1e-6, i.e.
//           variance kappa f / eps along the null directions.
//           (lambda_k, v_k) eigenpairs of H/M.
//   full_M  as full with kappa = scale / M
// f = max(fitness, guard) [* scale for iso/diag].  M < 6: every mode is iso.
enum class LocalizabilityMode { Iso, Diag, Full, FullM };

inline bool parse_localizability_mode(const std::string& s, LocalizabilityMode* mode) {
  if (s == "iso") *mode = LocalizabilityMode::Iso;
  else if (s == "diag") *mode = LocalizabilityMode::Diag;
  else if (s == "full") *mode = LocalizabilityMode::Full;
  else if (s == "full_M") *mode = LocalizabilityMode::FullM;
  else return false;
  return true;
}

inline bool is_full_mode(LocalizabilityMode mode) {
  return mode == LocalizabilityMode::Full || mode == LocalizabilityMode::FullM;
}

// Guard against a zero fitness score only (it is 0 without residuals); real
// scores on the recorded sequences are >= 1e-5 m^2.
constexpr double kSmFitnessGuard = 1e-10;
// Full modes: H/M counts as singular when lambda_min <= kSmSingularTol
// lambda_max (round-off of the 6x6 eigensolver).  Only then are its
// eigenvalues floored at kSmFullEps (1/lambda would be infinite); otherwise
// neither constant enters.  Not tuning parameters.
constexpr double kSmSingularTol = 6.0 * std::numeric_limits<double>::epsilon();
constexpr double kSmFullEps = 1e-6;
constexpr double kSmDref = 10.0;  // iso / diag rotational reference distance [m]

inline void add_localizability_point(Mat6& H_ros, const Eigen::Vector3d& p, const Eigen::Vector3d& n) {
  Eigen::Matrix<double, 6, 1> l;
  l << n, p.cross(n);
  H_ros += l * l.transpose();
}

struct SmRegistrationCovariance {
  Mat6 Sigma = Mat6::Zero();                                       // Lie [phi; rho], left in F_K
  Eigen::Matrix<double, 6, 1> lambda = Eigen::Matrix<double, 6, 1>::Zero();  // eig(H/M) ascending, 0 if M < 6
  bool weighted = false;         // false: iso (mode iso, or M < 6)
  bool fitness_guarded = false;  // fitness < guard
  bool singular_guarded = false; // full modes: H/M singular, eigenvalues floored
};

/**
 * @param H_ros   localizability Hessian, ROS layout [t; r], not divided by M
 * @param M       number of points in H
 * @param scale   sm_fitness_cov_scale
 * @param reg, strength  localizability_reg / localizability_strength (diag only)
 */
inline SmRegistrationCovariance sm_registration_covariance(LocalizabilityMode mode, const Mat6& H_ros, int M,
                                                           double fitness, double scale, double reg,
                                                           double strength, double fitness_guard = kSmFitnessGuard) {
  SmRegistrationCovariance out;
  out.fitness_guarded = !(fitness >= fitness_guard);
  const double fit = out.fitness_guarded ? fitness_guard : fitness;
  const double f = fit * scale;
  for (int i = 0; i < 3; ++i) out.Sigma(i, i) = f / (kSmDref * kSmDref);
  for (int i = 3; i < 6; ++i) out.Sigma(i, i) = f;
  if (M < 6) return out;

  // Lie layout [phi; rho]; the eigenvalues do not depend on the layout.
  const Mat6 Hn = symmetrize(swap_blocks(H_ros)) / static_cast<double>(M);
  const Eigen::SelfAdjointEigenSolver<Mat6> es(Hn);
  out.lambda = es.eigenvalues().cwiseMax(0.0);
  if (mode == LocalizabilityMode::Iso) return out;
  out.weighted = true;

  if (mode == LocalizabilityMode::Diag) {
    Eigen::Matrix<double, 6, 1> s;
    for (int i = 0; i < 6; ++i) s(i) = 1.0 / (Hn(i, i) + reg);
    const double mean_phi = s.head<3>().mean();
    const double mean_rho = s.tail<3>().mean();
    for (int i = 0; i < 3; ++i) out.Sigma(i, i) *= std::pow(s(i) / mean_phi, strength);
    for (int i = 3; i < 6; ++i) out.Sigma(i, i) *= std::pow(s(i) / mean_rho, strength);
    return out;
  }

  const double kappa = mode == LocalizabilityMode::FullM ? scale / M : scale;
  const Eigen::LLT<Mat6> llt(Hn);
  out.singular_guarded = !(out.lambda(0) > kSmSingularTol * out.lambda(5)) || llt.info() != Eigen::Success;
  if (!out.singular_guarded) {
    out.Sigma = symmetrize(kappa * fit * llt.solve(Mat6::Identity()));
    return out;
  }
  const Mat6& V = es.eigenvectors();
  Eigen::Matrix<double, 6, 1> inv;
  for (int k = 0; k < 6; ++k) inv(k) = 1.0 / (out.lambda(k) + kSmFullEps);
  out.Sigma = symmetrize(kappa * fit * V * inv.asDiagonal() * V.transpose());
  return out;
}

// ---------------------------------------------------------------------------
// Scan-matching edge information (graph side)
// ---------------------------------------------------------------------------
struct SmEdgeMaxStddev { double x, z, q; };  // horizontal, vertical [m], rotation [rad]

/**
 * Information of a scan-matching edge from its covariance (ROS layout [t; r]).
 * Upper bounds only: a DoF whose variance exceeds its bound is shrunk by
 * scaling its row and column (D Sigma D), which keeps the correlations and
 * positive definiteness.  No lower bound; for the inversion only, eigenvalues
 * below 1e-14 of the largest are lifted to it (relative, so unit-free).
 *
 * @param clamp_max       apply the upper bounds
 * @param diagonal_only   drop the off-diagonal terms (legacy iso / diag behaviour)
 * @param bound           out (optional): DoFs at their upper bound
 */
inline Mat6 sm_edge_information(const Mat6& cov_ros, bool clamp_max, const SmEdgeMaxStddev& max_sd,
                                 bool diagonal_only, Eigen::Matrix<bool, 6, 1>* bound = nullptr) {
  Mat6 S = symmetrize(cov_ros);
  Eigen::Matrix<bool, 6, 1> b = Eigen::Matrix<bool, 6, 1>::Constant(false);
  if (clamp_max) {
    const double max_var[6] = {max_sd.x * max_sd.x, max_sd.x * max_sd.x, max_sd.z * max_sd.z,
                               max_sd.q * max_sd.q, max_sd.q * max_sd.q, max_sd.q * max_sd.q};
    Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Ones();
    for (int i = 0; i < 6; ++i)
      if (S(i, i) > max_var[i]) { d(i) = std::sqrt(max_var[i] / S(i, i)); b(i) = true; }
    S = d.asDiagonal() * S * d.asDiagonal();
  }
  if (bound) *bound = b;
  if (diagonal_only) S = Mat6(S.diagonal().asDiagonal());
  const Eigen::SelfAdjointEigenSolver<Mat6> es(S);
  const double lift = std::max(1e-14 * es.eigenvalues()(5), std::numeric_limits<double>::min());
  const Eigen::Matrix<double, 6, 1> lam = es.eigenvalues().cwiseMax(lift);
  return symmetrize(es.eigenvectors() * lam.cwiseInverse().asDiagonal() * es.eigenvectors().transpose());
}

// ---------------------------------------------------------------------------
// Fusion of the two odometry edges of one keyframe interval
// ---------------------------------------------------------------------------
/**
 * The SM and x_rio edges of one interval V -> n measure the same relative
 * pose, and their errors are correlated: the x_rio odometry builds the
 * accumulated clouds that registration aligns and also forms the x_rio edge.
 * The graph adds the two edges as independent.  Covariance intersection (CI)
 * is consistent for any unknown correlation:
 *   Omega_CI = w Omega_sm + (1 - w) Omega_xrio   (both at the same frame).
 * Scaling the SM edge's information by w and the x_rio edge's by 1 - w gives
 * the CI fusion of the pair to first order: each edge error is a linear map of
 * the vertex perturbation, and a scalar weight commutes with it.  A Huber
 * kernel keeps the exact weighted cost when its width is scaled by
 * sqrt(weight): c rho_delta(e) = rho_{delta sqrt(c)}(c e).
 *
 *  Independent  w_sm = w_xrio = 1 (the graph without fusion)
 *  Ci           w = argmin det(Omega_CI^-1), w_sm = w, w_xrio = 1 - w
 *  CiHalf       w = 1/2: both covariances doubled; the fused estimate of the
 *               pair is the independent one, its covariance is doubled
 *
 * det(Omega_CI) changes only by constant factors under the common frame
 * (det Ad = 1), the block order and g2o's half-angle rescaling, so w can be
 * computed from the information matrices as they are handed to the graph once
 * both are expressed at F_n.
 */
enum class OdomEdgeFusion { Independent, Ci, CiHalf };

inline bool parse_odom_edge_fusion(const std::string& s, OdomEdgeFusion* mode) {
  if (s == "independent") *mode = OdomEdgeFusion::Independent;
  else if (s == "ci") *mode = OdomEdgeFusion::Ci;
  else if (s == "ci_half") *mode = OdomEdgeFusion::CiHalf;
  else return false;
  return true;
}

/**
 * w in [0, 1] maximising log det(w A + (1 - w) B), A and B symmetric positive
 * definite in one frame.  With lambda_i the eigenvalues of B^-1 A,
 * f(w) = sum log(1 + w (lambda_i - 1)) + const is concave:
 * w = 0 if f'(0) = sum(lambda_i - 1) <= 0, w = 1 if f'(1) = sum(1 - 1/lambda_i) >= 0,
 * otherwise the root of f'(w) = sum (lambda_i - 1) / (1 + w (lambda_i - 1)).
 */
inline double ci_weight(const Mat6& A, const Mat6& B) {
  const Eigen::LLT<Mat6> llt(symmetrize(B));
  if (llt.info() != Eigen::Success) return 0.5;
  const Mat6 Li = llt.matrixL().solve(Mat6::Identity());
  const Eigen::SelfAdjointEigenSolver<Mat6> es(symmetrize(Li * A * Li.transpose()), Eigen::EigenvaluesOnly);
  const Eigen::Matrix<double, 6, 1> lam = es.eigenvalues().cwiseMax(std::numeric_limits<double>::min());
  const Eigen::Matrix<double, 6, 1> d = lam.array() - 1.0;
  if (d.sum() <= 0.0) return 0.0;
  if ((1.0 - lam.array().inverse()).sum() >= 0.0) return 1.0;
  double lo = 0.0, hi = 1.0;
  for (int it = 0; it < 64 && hi - lo > 1e-12; ++it) {
    const double m = 0.5 * (lo + hi);
    const double g = (d.array() / (1.0 + m * d.array())).sum();
    (g > 0.0 ? lo : hi) = m;
  }
  return 0.5 * (lo + hi);
}

/**
 * Information weights (w_sm, w_xrio) of the two odometry edges of one interval.
 * @param info_sm_ros    SM edge information, ROS layout [t; r], error at F_V
 * @param info_xrio_ros  x_rio edge information, ROS layout [t; r], error at F_n
 * @param T_Vn           relative pose of the interval (the SM measurement)
 * The SM information is mapped to F_n (right perturbation of T_Vn):
 * Omega_sm^n = Ad(T_Vn)^T Omega_sm Ad(T_Vn), Lie layout.
 */
inline std::pair<double, double> odom_edge_weights(OdomEdgeFusion mode, const Mat6& info_sm_ros,
                                                   const Mat6& info_xrio_ros, const Mat4& T_Vn) {
  if (mode == OdomEdgeFusion::Independent) return {1.0, 1.0};
  if (mode == OdomEdgeFusion::CiHalf) return {0.5, 0.5};
  const Mat6 A = adjoint(T_Vn);
  const double w = ci_weight(A.transpose() * swap_blocks(info_sm_ros) * A, swap_blocks(info_xrio_ros));
  return {w, 1.0 - w};
}

// ---------------------------------------------------------------------------
// Scan-matching edge
// ---------------------------------------------------------------------------
/**
 * Covariance of the scan-matching odometry relative to the last graph vertex.
 *
 * The front end registers every scan j against the current TARGET cloud K (the
 * last scan-matching keyframe): R_j = T_{K j}.  The published odometry is the
 * chain T_{w j} = T_{w K} R_j, and the target only changes at keyframes.  So
 * between two graph vertices the odometry is a product of the registrations at
 * which the target switched, plus the current one.  The intermediate
 * registrations are discarded, not compounded.
 *
 * Each registration's covariance Sigma_j is a LEFT perturbation in F_K
 * (R_j = Exp(eta_j) R_bar_j): the localizability Hessian is assembled from the
 * aligned cloud, which lives in the target frame.  All covariances here are
 * left perturbations at the reference vertex V, the frame of the SM edge error.
 *
 *   scan j:            Sigma_{V j} = Sigma_{V K} + Ad(T_{V K}) Sigma_j Ad(T_{V K})^T
 *   target switch at j: (T_{V K}, Sigma_{V K}) <- (T_{V j}, Sigma_{V j})
 *   vertex at scan s:  new reference.  T_{s j} = R_s^-1 R_j for later scans on
 *                      the same target, so Sigma_{s K} = Ad(R_s^-1) Sigma_s Ad(R_s^-1)^T,
 *                      then the target switches after s are re-compounded.
 *                      If s itself became a target: T = I, Sigma = 0.
 * Registrations against one target are treated as independent (conservative
 * if their errors are positively correlated through the shared target cloud).
 */
class SmChainCovariance {
 public:
  explicit SmChainCovariance(size_t history = 400) : history_(history) { reset(); }

  void reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    scans_.clear();
    targets_.clear();
    targets_.push_back({next_target_id_++, -1.0, -1, Mat4::Identity(), Mat6::Zero()});
    T_VK_ = Mat4::Identity();
    S_VK_ = Mat6::Zero();
  }

  /** Register scan j: R_j = T_{K j}, Sigma_j left in F_K. Returns Sigma_{V j}. */
  Mat6 add_scan(double stamp, const Mat4& R_j, const Mat6& Sigma_j) {
    std::lock_guard<std::mutex> lk(mtx_);
    const Mat6 A = adjoint(T_VK_);
    last_S_Vj_ = symmetrize(S_VK_ + A * Sigma_j * A.transpose());
    last_T_Vj_ = T_VK_ * R_j;
    scans_.push_back({stamp, targets_.back().id, R_j, Sigma_j});
    while (scans_.size() > history_) scans_.pop_front();
    return last_S_Vj_;
  }

  /** The last added scan became the new registration target. */
  void switch_target_to_last_scan() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (scans_.empty()) return;
    const ScanRec& s = scans_.back();
    targets_.push_back({next_target_id_++, s.stamp, s.target_id, s.R, s.Sigma});
    while (targets_.size() > history_) targets_.pop_front();
    T_VK_ = last_T_Vj_;
    S_VK_ = last_S_Vj_;
  }

  /**
   * A graph vertex was created at the scan with this stamp: make it the
   * reference.  Returns false (and falls back to a reset at the current
   * target) if the scan is no longer in the history.
   */
  bool vertex_accepted(double stamp, double tol = 1e-3) {
    std::lock_guard<std::mutex> lk(mtx_);
    // Case 1: the vertex scan itself became a target.
    size_t ti = targets_.size();
    for (size_t i = 0; i < targets_.size(); ++i)
      if (targets_[i].created_stamp >= 0 && std::abs(targets_[i].created_stamp - stamp) < tol) ti = i;
    Mat4 T = Mat4::Identity();
    Mat6 S = Mat6::Zero();
    int start_target = -1;
    if (ti < targets_.size()) {
      start_target = targets_[ti].id;
    } else {
      // Case 2: the vertex scan was registered against some target.
      const ScanRec* r = nullptr;
      for (auto it = scans_.rbegin(); it != scans_.rend(); ++it)
        if (std::abs(it->stamp - stamp) < tol) { r = &*it; break; }
      if (!r) { T_VK_ = Mat4::Identity(); S_VK_ = Mat6::Zero(); return false; }
      T = inverse(r->R);
      const Mat6 A = adjoint(T);
      S = A * r->Sigma * A.transpose();
      start_target = r->target_id;
    }
    // Re-compound the target switches made after start_target, in order.
    size_t k = 0;
    while (k < targets_.size() && targets_[k].id != start_target) ++k;
    if (k == targets_.size()) { T_VK_ = Mat4::Identity(); S_VK_ = Mat6::Zero(); return false; }
    for (size_t i = k + 1; i < targets_.size(); ++i) {
      const TargetRec& t = targets_[i];
      if (t.parent_id != targets_[i - 1].id) { T_VK_ = Mat4::Identity(); S_VK_ = Mat6::Zero(); return false; }
      const Mat6 A = adjoint(T);
      S = S + A * t.Sigma * A.transpose();
      T = T * t.R;
    }
    T_VK_ = T;
    S_VK_ = symmetrize(S);
    return true;
  }

 private:
  struct ScanRec { double stamp; int target_id; Mat4 R; Mat6 Sigma; };
  struct TargetRec { int id; double created_stamp; int parent_id; Mat4 R; Mat6 Sigma; };
  size_t history_;
  int next_target_id_ = 0;
  std::deque<ScanRec> scans_;
  std::deque<TargetRec> targets_;
  Mat4 T_VK_, last_T_Vj_ = Mat4::Identity();
  Mat6 S_VK_, last_S_Vj_ = Mat6::Zero();
  std::mutex mtx_;
};

}  // namespace edge_cov
}  // namespace radar_graph_slam
