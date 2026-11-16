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

#include <algorithm>
#include <functional>
#include <vector>

#include <boost/math/distributions/chi_squared.hpp>

#include <rio_utils/math_helper.h>
#include <rio_utils/ros_helper.h>

#include <x_rio/x_rio_filter.h>

using namespace rio;

bool XRioFilter::init(const std::vector<ImuDataStamped>& imu_init_vec, const RadarExtrinsicsVec& radar_extrinsics_0)
{
  nav_sol_.setPosition_n_b(init_struct_.p_0);
  nav_sol_.v_n_b = init_struct_.v_0;

  // Robust static calibration: per-axis MEDIAN over the init buffer instead of a
  // plain mean. The seconds after startup carry intermittent gyro transients
  // (sensor/engine settling) that bias a mean — and because the gyro bias is
  // then effectively frozen for the run, a wrong calibration is the dominant
  // heading-drift source on stop-heavy data. The median rejects those transient
  // spikes; combined with a longer T_init (more clean samples) it recovers a
  // value much closer to the true standstill bias. Used for both the acc
  // (attitude leveling) and the gyro bias.
  auto axis_median = [&imu_init_vec](const std::function<Real(const ImuDataStamped&)>& get) -> Real {
    std::vector<Real> v;
    v.reserve(imu_init_vec.size());
    for (const auto& imu_data : imu_init_vec) v.emplace_back(get(imu_data));
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  const Vector3 acc_mean(axis_median([](const ImuDataStamped& d) { return d.a_b_ib.x(); }),
                         axis_median([](const ImuDataStamped& d) { return d.a_b_ib.y(); }),
                         axis_median([](const ImuDataStamped& d) { return d.a_b_ib.z(); }));
  const Vector3 w_mean(axis_median([](const ImuDataStamped& d) { return d.w_b_ib.x(); }),
                       axis_median([](const ImuDataStamped& d) { return d.w_b_ib.y(); }),
                       axis_median([](const ImuDataStamped& d) { return d.w_b_ib.z(); }));

  EulerAngles roll_pitch = math_helper::initFromAcc(acc_mean, init_struct_.gravity);

  ROS_INFO_STREAM(kStreamingPrefix << "Initialized attitude: " << roll_pitch.to_degrees().x() << "deg, "
                                   << roll_pitch.to_degrees().y() << "deg");

  nav_sol_.setEuler_n_b(EulerAngles(roll_pitch.roll(), roll_pitch.pitch(), init_struct_.yaw_0));

  bias_.acc  = init_struct_.b_a_0;
  bias_.gyro = init_struct_.omega_calibration ? w_mean + init_struct_.b_w_0 : init_struct_.b_w_0;
  bias_.alt  = init_struct_.b_alt_0;

  ROS_INFO_STREAM(kStreamingPrefix << "Initialized w_bias: " << EulerAngles(bias_.gyro).to_degrees().transpose());

  error_idx_.state_length =
      error_idx_.base_state_length + radar_extrinsics_0.size() * error_idx_.extrinsics_state_length;
  covariance_ = Matrix::Identity(error_idx_.state_length, error_idx_.state_length);

  covariance_.block(0, 0, error_idx_.base_state_length, error_idx_.base_state_length) = init_struct_.P_kk_0;
  // Starts at zero and is re-zeroed at every publish; it only ever describes
  // the process noise of one inter-message interval.
  drift_covariance_ = Matrix::Zero(error_idx_.base_state_length, error_idx_.base_state_length);
  strapdown_                                                                          = Strapdown(init_struct_.gravity);
  time_stamp_                                                                         = imu_init_vec.back().time_stamp;

  // setup extrinsics dynamically
  radar_extrinsics_0_ = radar_extrinsics_0;
  uint state_offset   = error_idx_.base_state_length;

  for (uint k = 0; k < radar_extrinsics_0.size(); ++k)
  {
    Isometry T_b_r;

    if (estimated_extrinsics_error_att_)
      T_b_r.linear() = Matrix3::Identity();
    else
      T_b_r.linear() = radar_extrinsics_0.at(k).linear();
    T_b_r.translation() = radar_extrinsics_0.at(k).translation();

    radar_extrinsics_.emplace_back(T_b_r);

    if (estimate_extrinsics_)
    {
      error_idx_.radar_extrinsics.emplace_back(RadarExtrinsicsIdx(state_offset));
      state_offset += error_idx_.extrinsics_state_length;

      covariance_.block(error_idx_.radar_extrinsics.back().l_b_r, error_idx_.radar_extrinsics.back().l_b_r, 3, 3)
          .diagonal() = init_struct_.l_b_r_sigma_0.array().pow(2);

      covariance_.block(error_idx_.radar_extrinsics.back().eul_b_r, error_idx_.radar_extrinsics.back().eul_b_r, 3, 3)
          .diagonal() = init_struct_.eul_b_r_sigma_0.array().pow(2);
    }
  }

  return true;
}

bool XRioFilter::propagate(const ImuDataStamped& imu)
{
  time_stamp_ = imu.time_stamp;

  const Vector3 a_b_ib_corrected = imu.a_b_ib - bias_.acc;
  const Vector3 w_b_ib_corrected = imu.w_b_ib - bias_.gyro;
  nav_sol_                       = strapdown_.propagate(nav_sol_, a_b_ib_corrected, w_b_ib_corrected, imu.dt);

  const Matrix Phi = getPhi(a_b_ib_corrected, imu.dt);
  const Matrix G   = system_noise_.getG(nav_sol_.getC_n_b(), error_idx_, covariance_.rows());

  // TODO: consider more efficient implementation!!
  const Matrix Phi_16 = Phi.block(0, 0, error_idx_.base_state_length, error_idx_.base_state_length);
  const Matrix G_16   = G.block(0, 0, error_idx_.base_state_length, G.cols());

  // speeds up propagation runtime by factor 2 (instead of "standard propagation)

  // upper left
  Matrix covariance_prop = Matrix::Zero(covariance_.rows(), covariance_.cols());
  covariance_prop.block(0, 0, error_idx_.base_state_length, error_idx_.base_state_length) =
      Phi_16 * covariance_.block(0, 0, error_idx_.base_state_length, error_idx_.base_state_length) *
          Phi_16.transpose() +
      G_16 * system_noise_.getQ(imu.dt) * G_16.transpose();

  // upper right
  covariance_prop.block(0,
                        error_idx_.base_state_length,
                        error_idx_.base_state_length,
                        covariance_.cols() - error_idx_.base_state_length) =
      Phi_16 * covariance_.block(0,
                                 error_idx_.base_state_length,
                                 error_idx_.base_state_length,
                                 covariance_.cols() - error_idx_.base_state_length);

  // lower left
  covariance_prop.block(error_idx_.base_state_length,
                        0,
                        covariance_.rows() - error_idx_.base_state_length,
                        error_idx_.base_state_length) =
      covariance_.block(error_idx_.base_state_length,
                        0,
                        covariance_.rows() - error_idx_.base_state_length,
                        error_idx_.base_state_length) *
      Phi_16.transpose();

  // lower right --> no need to propagate :)
  covariance_prop.block(error_idx_.base_state_length,
                        error_idx_.base_state_length,
                        covariance_.rows() - error_idx_.base_state_length,
                        covariance_.cols() - error_idx_.base_state_length) =
      covariance_.block(error_idx_.base_state_length,
                        error_idx_.base_state_length,
                        covariance_.rows() - error_idx_.base_state_length,
                        covariance_.cols() - error_idx_.base_state_length);

  covariance_ = covariance_prop;

  // Accumulate the process noise of this interval. No measurement update ever
  // touches it, so it is PSD by construction; it is zeroed at each publish so
  // that it measures the interval, not the age of the filter.
  // The gyro block uses the increment noise density when one is set (see
  // setDriftGyroNoisePsd); the filter's own Q above is unchanged.
  if (drift_covariance_.rows() == error_idx_.base_state_length)
  {
    Matrix Q_drift = system_noise_.getQ(imu.dt);
    if (drift_gyro_psd_.squaredNorm() > 0)
    {
      Matrix3 Q_w = Matrix3::Zero();
      Q_w.diagonal() = drift_gyro_psd_.array().square().matrix() * imu.dt;
      Q_drift.block(3, 3, 3, 3) = Q_w;
    }
    drift_covariance_ = Phi_16 * drift_covariance_ * Phi_16.transpose() + G_16 * Q_drift * G_16.transpose();
  }

  // Clamp diagonal elements to prevent unbounded covariance growth during
  // prolonged IMU-only propagation, which can cause the innovation covariance
  // S = H*P*H^T + R to become ill-conditioned and reject valid radar updates.
  // Limits are set high enough to not interfere with normal operation:
  //   position: (250 m)^2, velocity: (50 m/s)^2, attitude: (180 deg)^2,
  //   bias_acc: (5 m/s^2)^2, bias_gyro: (90 deg/s)^2
  constexpr Real kMaxPositionVar  = 62500.0;   // (250 m)^2
  constexpr Real kMaxVelocityVar  = 2500.0;    // (50 m/s)^2
  constexpr Real kMaxAttitudeVar  = 9.8696;    // (pi rad)^2 = (180 deg)^2
  constexpr Real kMaxBiasAccVar   = 25.0;      // (5 m/s^2)^2
  constexpr Real kMaxBiasGyroVar  = 2.4674;    // (pi/2 rad/s)^2 = (90 deg/s)^2
  constexpr Real kMaxExtTransVar  = 1.0;       // (1 m)^2
  constexpr Real kMaxExtAttVar    = 0.7854;    // (0.886 rad)^2 ~ (50.8 deg)^2
  constexpr Real kMaxClonePosVar  = 62500.0;
  constexpr Real kMaxCloneVelVar  = 2500.0;
  constexpr Real kMaxCloneAttVar  = 9.8696;

  for (int i = 0; i < covariance_.rows(); ++i)
  {
    Real max_var = kMaxCloneAttVar;  // default for extras/clones
    if (i < error_idx_.position + 3)
      max_var = kMaxPositionVar;
    else if (i < error_idx_.velocity + 3)
      max_var = kMaxVelocityVar;
    else if (i < error_idx_.attitude + 3)
      max_var = kMaxAttitudeVar;
    else if (i < error_idx_.bias_acc + 3)
      max_var = kMaxBiasAccVar;
    else if (i < error_idx_.bias_gyro + 3)
      max_var = kMaxBiasGyroVar;

    // Extrinsics state
    bool is_extrinsics = false;
    for (const auto& ext : error_idx_.radar_extrinsics)
    {
      if (i >= ext.l_b_r && i < ext.l_b_r + 3)
      { max_var = kMaxExtTransVar; is_extrinsics = true; break; }
      if (i >= ext.eul_b_r && i < ext.eul_b_r + 3)
      { max_var = kMaxExtAttVar; is_extrinsics = true; break; }
    }
    if (is_extrinsics) { /* already set */ }

    // Radar clone state blocks (each clone has position, velocity, attitude, bias_gyro, l_b_r, eul_b_r)
    // Clone offsets start at error_idx_.base_state_length + sum(extrinsics_state_length)
    const uint clone_offset_start =
        error_idx_.base_state_length + error_idx_.radar_extrinsics.size() * error_idx_.extrinsics_state_length;
    if (i >= static_cast<int>(clone_offset_start))
    {
      const uint local_i = i - clone_offset_start;
      const uint block   = local_i / error_idx_.radar_clone_length;
      const uint offset  = local_i % error_idx_.radar_clone_length;
      if (offset < 3)
        max_var = kMaxClonePosVar;
      else if (offset < 6)
        max_var = kMaxCloneVelVar;
      else if (offset < 9)
        max_var = kMaxCloneAttVar;
      else if (offset < 12)
        max_var = kMaxBiasGyroVar;
      else if (offset < 15)
        max_var = kMaxExtTransVar;
      else
        max_var = kMaxExtAttVar;
    }

    if (covariance_(i, i) > max_var)
    {
      // Scale entire row and column to maintain correlation structure
      const Real scale = std::sqrt(max_var / covariance_(i, i));
      covariance_.row(i) *= scale;
      covariance_.col(i) *= scale;
      covariance_(i, i) = max_var;
    }
  }

  return true;
}

Matrix XRioFilter::getPhi(Vector3 a_b_ib, const Real& T) const
{
  Matrix F = Matrix::Zero(error_idx_.prob_noise_state_length, error_idx_.prob_noise_state_length);
  F.block(error_idx_.position, error_idx_.velocity, 3, 3)  = Matrix::Identity(3, 3);
  F.block(error_idx_.velocity, error_idx_.attitude, 3, 3)  = -1 * math_helper::skewVec(nav_sol_.getC_n_b() * a_b_ib);
  F.block(error_idx_.velocity, error_idx_.bias_acc, 3, 3)  = -nav_sol_.getC_n_b();
  F.block(error_idx_.attitude, error_idx_.bias_gyro, 3, 3) = -nav_sol_.getC_n_b();

  Matrix Phi = Matrix::Identity(covariance_.rows(), covariance_.cols());
  Phi.block(0, 0, F.rows(), F.cols()) += F * T;

  return Phi;
}

bool XRioFilter::kfUpdate(const Vector& r, const Matrix& H, const Matrix& R)
{
  const Matrix S = H * covariance_ * H.transpose() + R;

  // so far fastest impl (1.2x faster than S.inv())
  Matrix S_inv = Matrix::Identity(S.rows(), S.cols());
  S.llt().solveInPlace(S_inv);

  const Matrix K       = covariance_ * H.transpose() * S_inv;
  const Vector x_error = K * r;

  covariance_ = covariance_ - K * H * covariance_;
  correctNominalState(x_error);

  return true;  // TODO add check for invalid result
}

bool XRioFilter::kfUpdateClamped(const Vector& r,
                                 const Matrix& H,
                                 const Matrix& R,
                                 const Real max_vel_corr,
                                 const Real max_att_corr)
{
  const Matrix S = H * covariance_ * H.transpose() + R;

  Matrix S_inv = Matrix::Identity(S.rows(), S.cols());
  S.llt().solveInPlace(S_inv);

  const Matrix K = covariance_ * H.transpose() * S_inv;
  Vector x_error = K * r;

  // Clamp the velocity and attitude error segments so the forced recovery
  // update pulls the state back gradually instead of snapping it. Scaling each
  // 3-vector by max_norm/||seg|| preserves the correction direction.
  auto clampSegment = [&x_error](const int idx, const Real max_norm) {
    auto seg         = x_error.segment(idx, 3);
    const Real norm  = seg.norm();
    if (norm > max_norm && norm > 1e-9)
      seg *= max_norm / norm;
  };
  clampSegment(error_idx_.velocity, max_vel_corr);
  clampSegment(error_idx_.attitude, max_att_corr);

  covariance_ = covariance_ - K * H * covariance_;
  correctNominalState(x_error);

  return true;
}

bool XRioFilter::correctNominalState(const Vector x_error)
{
  // correct base state
  nav_sol_.setPosition_n_b(nav_sol_.getPosition_n_b() - x_error.segment(error_idx_.position, 3));
  nav_sol_.v_n_b -= x_error.segment(error_idx_.velocity, 3);
  nav_sol_.setQuaternion(
      math_helper::getCorrectedQuaternion(x_error.segment(error_idx_.attitude, 3), nav_sol_.getQuaternion_n_b()));

  bias_.acc -= x_error.segment(error_idx_.bias_acc, 3);
  bias_.gyro -= x_error.segment(error_idx_.bias_gyro, 3);
  bias_.alt -= x_error(error_idx_.bias_alt);

  if (estimate_extrinsics_)
  {
    assert(radar_extrinsics_.size() == error_idx_.radar_extrinsics.size());
    for (uint k = 0; k < radar_extrinsics_.size(); ++k)
    {
      Isometry& T_b_r     = radar_extrinsics_.at(k);
      T_b_r.translation() = T_b_r.translation() - x_error.segment(error_idx_.radar_extrinsics.at(k).l_b_r, 3);
      T_b_r.linear()      = math_helper::getCorrectedQuaternion(
                           x_error.segment(error_idx_.radar_extrinsics.at(k).eul_b_r, 3), Quaternion(T_b_r.linear()))
                           .normalized()
                           .toRotationMatrix();
    }
  }

  // correct clones
  for (auto& clone : clones_) clone->correct(x_error);

  return true;
}

bool XRioFilter::addRadarStateClone(const uint radar_id, const ros::Time& trigger_stamp)
{
  assert(radar_id < radar_extrinsics_.size());  // && radar_id < error_idx_.radar_extrinsics.size());

  // clone already in filter state --> remove it!
  std::vector<uint> states_to_be_removed;
  for (const auto& clone : clones_)
  {
    if (auto radar_clone = std::dynamic_pointer_cast<RadarClone>(clone))
    {
      if (radar_clone->getRadarId() == radar_id)
        states_to_be_removed.emplace_back(clone->getCloneStateId());
    }
  }

  for (const auto& state_id : states_to_be_removed) removeClone(state_id);

  if (use_reduced_radar_clone_ || !estimate_extrinsics_)
  {
    ReducedRadarCloneState radar_clone_state;
    radar_clone_state.time_stamp         = time_stamp_;
    radar_clone_state.trigger_time_stamp = trigger_stamp;
    radar_clone_state.nav_sol            = nav_sol_;
    addClone(std::shared_ptr<CloneBase>(new ReducedRadarClone(radar_id, clones_.size(), radar_clone_state)));
  }
  else
  {
    FullRadarCloneState radar_clone_state;
    radar_clone_state.time_stamp         = time_stamp_;
    radar_clone_state.trigger_time_stamp = trigger_stamp;
    radar_clone_state.nav_sol            = nav_sol_;
    radar_clone_state.offset_gyro        = bias_.gyro;
    radar_clone_state.T_b_r              = radar_extrinsics_.at(radar_id);
    addClone(std::shared_ptr<CloneBase>(new RadarClone(radar_id, clones_.size(), radar_clone_state)));
  }

  return true;
}

void XRioFilter::addClone(std::shared_ptr<CloneBase> clone)
{
  covariance_ = clone->getAugmentedCovariance(covariance_, error_idx_);
  clones_.emplace_back(clone);
}

bool XRioFilter::removeClone(const uint clone_state_id)
{
  if (clones_.size() == 0)
  {
    ROS_ERROR_STREAM(kStreamingPrefix << "No clone to be removed.");
    return false;
  }

  for (auto iter = clones_.begin(); iter != clones_.end(); ++iter)
  {
    if ((*iter)->getCloneStateId() == clone_state_id)
    {
      covariance_ = (*iter)->getPrunedCovariance(covariance_);

      // correct idx of all subsequent states if there are any
      for (auto& state : clones_)
      {
        if (state->getCloneStateId() > (*iter)->getCloneStateId())
        {
          state->updateIndices(state->getCloneStateId() - 1, (*iter)->getErrorStateLength());
        }
      }

      clones_.erase(iter);
      return true;
    }
  }
  return false;
}

bool XRioFilter::updateAltimeter(const Real neg_rel_h, const Real& sigma)
{
  Matrix H = Matrix::Zero(1, getCovarianceMatrix().cols());
  Vector r(1);
  Vector R(1);

  H(0, getErrorIdx().position + 2) = 1;
  H(0, getErrorIdx().bias_alt)     = 1;
  const Real h_filter              = getNavigationSolution().getPosition_n_b().z();
  const Real h_meas                = neg_rel_h - getBias().alt;
  r(0)                             = h_filter - h_meas;
  R(0)                             = sigma * sigma;
  kfUpdate(r, H, R);

  return true;
}

bool XRioFilter::updateRadarEgoVelocity(const uint radar_id,
                                        const Vector3& v_r,
                                        const Matrix3& P_v_r,
                                        const Vector3& w,
                                        const Real outlier_rejection_thresh)
{
  Matrix H = Matrix::Zero(3, getCovarianceMatrix().cols());
  Vector r(3);

  std::shared_ptr<RadarClone> radar_clone;
  std::shared_ptr<ReducedRadarClone> reduced_radar_clone;

  if (getRadarClone(radar_id, radar_clone))
  {
    const auto radar_clone_state = radar_clone->getRadarCloneState();

    // full clone
    const Matrix C_n_b      = radar_clone_state.nav_sol.getC_n_b();
    const Matrix C_b_r      = radar_clone_state.T_b_r.linear();
    const Vector3 l_b_br    = radar_clone_state.T_b_r.translation();
    const Vector3 v_n_b     = radar_clone_state.nav_sol.v_n_b;
    const Vector3 bias_gyro = radar_clone_state.offset_gyro;

    const Vector3 v_w = math_helper::skewVec(w - bias_gyro) * l_b_br;
    const Vector3 v_b = C_n_b.transpose() * v_n_b;

    const Matrix3 H_v     = C_b_r.transpose() * C_n_b.transpose();
    Matrix3 H_q           = C_b_r.transpose() * C_n_b.transpose() * math_helper::skewVec(v_n_b);
    const Matrix3 H_bg    = -C_b_r.transpose() * math_helper::skewVec(l_b_br);
    const Matrix3 H_l_b_r = C_b_r.transpose() * math_helper::skewVec(w);
    const Matrix3 H_q_b_r = C_b_r.transpose() * math_helper::skewVec(v_w + v_b);

    // Optionally drop the radar's yaw observability: a single forward-facing
    // Doppler radar cannot reliably observe yaw, so when the gyro yaw is trusted
    // (good bias) this coupling only injects heading error. Column 2 of H_q is
    // the sensitivity to the (nav-frame) yaw attitude error.
    if (!radar_correct_yaw_)
      H_q.col(2).setZero();

    H.block(0, radar_clone->getStateIdx().velocity(), 3, 3)  = H_v;
    H.block(0, radar_clone->getStateIdx().attitude(), 3, 3)  = H_q;
    H.block(0, radar_clone->getStateIdx().bias_gyro(), 3, 3) = H_bg;
    H.block(0, radar_clone->getStateIdx().l_b_r(), 3, 3)     = H_l_b_r;
    H.block(0, radar_clone->getStateIdx().eul_b_r(), 3, 3)   = H_q_b_r;

    const Vector3 v_r_filter = C_b_r.transpose() * (v_w + v_b);

    if (estimated_extrinsics_error_att_)
      r = v_r_filter - radar_extrinsics_0_.at(radar_id).linear() * v_r;
    else
      r = v_r_filter - v_r;
  }
  else if (getRadarClone(radar_id, reduced_radar_clone))
  {
    const auto reduced_radar_clone_state = reduced_radar_clone->getRadarCloneState();

    // reduced clone
    const Matrix C_n_b  = reduced_radar_clone_state.nav_sol.getC_n_b();
    const Vector3 v_n_b = reduced_radar_clone_state.nav_sol.v_n_b;

    const Matrix C_b_r      = getCbr(radar_id);
    const Vector3 l_b_br    = getlbr(radar_id);
    const Vector3 bias_gyro = bias_.gyro;

    const Vector3 v_w = math_helper::skewVec(w - bias_gyro) * l_b_br;
    const Vector3 v_b = C_n_b.transpose() * v_n_b;

    const Matrix3 H_v  = C_b_r.transpose() * C_n_b.transpose();
    Matrix3 H_q        = C_b_r.transpose() * C_n_b.transpose() * math_helper::skewVec(v_n_b);
    const Matrix3 H_bg = -C_b_r.transpose() * math_helper::skewVec(l_b_br);

    // See full-clone branch: optionally drop radar yaw observability.
    if (!radar_correct_yaw_)
      H_q.col(2).setZero();

    if (estimate_extrinsics_)
    {
      const Matrix3 H_l_b_r = C_b_r.transpose() * math_helper::skewVec(w);
      const Matrix3 H_q_b_r = C_b_r.transpose() * math_helper::skewVec(v_w + v_b);

      H.block(0, reduced_radar_clone->getStateIdx().velocity(), 3, 3)    = H_v;
      H.block(0, reduced_radar_clone->getStateIdx().attitude(), 3, 3)    = H_q;
      H.block(0, error_idx_.bias_gyro, 3, 3)                             = H_bg;
      H.block(0, error_idx_.radar_extrinsics.at(radar_id).l_b_r, 3, 3)   = H_l_b_r;
      H.block(0, error_idx_.radar_extrinsics.at(radar_id).eul_b_r, 3, 3) = H_q_b_r;
    }
    else
    {
      H.block(0, reduced_radar_clone->getStateIdx().velocity(), 3, 3) = H_v;
      H.block(0, reduced_radar_clone->getStateIdx().attitude(), 3, 3) = H_q;
      H.block(0, error_idx_.bias_gyro, 3, 3)                          = H_bg;
    }

    const Vector3 v_r_filter = C_b_r.transpose() * (v_w + v_b);

    if (estimated_extrinsics_error_att_)
      r = v_r_filter - radar_extrinsics_0_.at(radar_id).linear() * v_r;
    else
      r = v_r_filter - v_r;
  }
  else
  {
    ROS_ERROR_STREAM(kStreamingPrefix << "Unable to perform updateRadarEgoVelocity, no radar clone state!");

    return false;
  }

  const bool accepted = updateWithOutlierRejection(
      r, H, P_v_r, 3, outlier_rejection_thresh, "Outlier radar velocity id " + std::to_string(radar_id));

  if (accepted)
  {
    consecutive_radar_vel_rejections_ = 0;
    return true;
  }

  // Rejected by the chi-squared gate. Track how long radar ego velocity has been
  // unmatchable. A sustained run of rejections means the filter state has
  // diverged (e.g. heading drift the single radar cannot observe, or a long
  // IMU-only stretch), not that the measurement is bad — so engage a *gradual*
  // recovery to pull the velocity back and break the rejection death spiral.
  ++consecutive_radar_vel_rejections_;

  // At (near) standstill a radar-velocity rejection is EXPECTED, not a sign of
  // divergence: the ~zero-Doppler measurement disagrees with the lever-arm-
  // dominated prediction (skew(w - bias) * l_b_r) while the true ego velocity is
  // zero. Such a measurement carries no yaw information, so triggering recovery
  // here only injects spurious, run-to-run-varying yaw. Skip recovery and hold
  // the counter just below the threshold so it does not immediately fire the
  // instant the vehicle starts moving again.
  if (nav_sol_.v_n_b.norm() < kRecoveryMinSpeed)
  {
    if (consecutive_radar_vel_rejections_ > kMaxConsecutiveRadarVelRejections - 1)
      consecutive_radar_vel_rejections_ = kMaxConsecutiveRadarVelRejections - 1;
    return false;
  }

  if (consecutive_radar_vel_rejections_ >= kMaxConsecutiveRadarVelRejections)
  {
    ROS_WARN_STREAM_THROTTLE(1.0, kStreamingPrefix
                                      << "Radar velocity id " << radar_id << " rejected "
                                      << consecutive_radar_vel_rejections_ << " times in a row; engaging "
                                      << (recovery_correct_attitude_ ? "attitude+velocity" : "velocity-only")
                                      << " recovery to bound drift.");

    // Re-open velocity uncertainty so the forced update regains usable Kalman
    // gain (the covariance clamp during long IMU-only stretches can otherwise
    // shrink the gain to near zero). Raising only diagonal entries preserves PSD.
    constexpr Real kRecoveryVelVar = 4.0;  // (2 m/s)^2
    for (int i = 0; i < 3; ++i)
    {
      Real& vel_var = covariance_(error_idx_.velocity + i, error_idx_.velocity + i);
      vel_var       = std::max(vel_var, kRecoveryVelVar);
    }

    // Attitude handling depends on recovery_correct_attitude_:
    //   false (default): VELOCITY-ONLY recovery. Attitude covariance untouched
    //     and the attitude correction clamped to ZERO — a single forward Doppler
    //     radar cannot observe yaw, so letting the velocity residual move the
    //     heading injects spurious, non-deterministic yaw (bad on stop-heavy
    //     data like Street01).
    //   true (legacy / diagnostic): inflate attitude covariance and allow a
    //     clamped 0.5 deg/frame attitude correction toward radar agreement. This
    //     is the OLD behaviour; useful to test datasets where the radar DOES
    //     carry usable yaw info and the forced attitude nudge was masking drift.
    Real max_att_corr = 0.0;
    if (recovery_correct_attitude_)
    {
      constexpr Real kRecoveryAttVar = 0.0076;  // ~(5 deg)^2
      for (int i = 0; i < 3; ++i)
      {
        Real& att_var = covariance_(error_idx_.attitude + i, error_idx_.attitude + i);
        att_var       = std::max(att_var, kRecoveryAttVar);
      }
      max_att_corr = 0.5 * M_PI / 180.0;  // ~0.5 deg per update
    }

    // Bypass the outlier gate, but clamp the correction so the forced update can
    // never teleport the state.
    constexpr Real kMaxRecoveryVelCorr = 0.3;  // [m/s] per update
    kfUpdateClamped(r, H, P_v_r, kMaxRecoveryVelCorr, max_att_corr);

    // Hold the counter at the threshold rather than resetting to zero: if the
    // state is still diverged next frame, recovery runs again (another small
    // correction). The counter only returns to zero once a normal gated update
    // is accepted at the top of this function — i.e. once the state has been
    // pulled close enough that the radar agrees again.
    consecutive_radar_vel_rejections_ = kMaxConsecutiveRadarVelRejections;
    return true;
  }

  return false;
}

bool XRioFilter::updateNHC(const Real sigma_lateral, const Real sigma_vertical)
{
  // Body-frame velocity of the live base state. Internal body frame is
  // x=forward, y=lateral, z=vertical (verified empirically): softly constrain
  // y and z toward zero, leave x (forward) free.
  const Matrix3 C_n_b = nav_sol_.getC_n_b();
  const Vector3 v_n_b = nav_sol_.v_n_b;
  const Vector3 v_b   = C_n_b.transpose() * v_n_b;

  // Velocity-only Jacobian (no attitude coupling: feeding the constraint into
  // the base-state attitude error destabilised the filter previously). The
  // measurement is h(x) = [v_b.y; v_b.z] with target 0, so r = [v_b.y; v_b.z].
  const Matrix3 H_v = C_n_b.transpose();

  Matrix H = Matrix::Zero(2, covariance_.cols());
  H.block(0, error_idx_.velocity, 1, 3) = H_v.row(1);  // lateral (body y)
  H.block(1, error_idx_.velocity, 1, 3) = H_v.row(2);  // vertical (body z)

  Vector r(2);
  r(0) = v_b.y();
  r(1) = v_b.z();

  Matrix R = Matrix::Zero(2, 2);
  R(0, 0) = sigma_lateral * sigma_lateral;
  R(1, 1) = sigma_vertical * sigma_vertical;

  // Plain soft measurement update. No outlier gate (a large lateral velocity is
  // exactly what we want to pull back). The constraint strength is set entirely
  // by sigma_lateral / sigma_vertical — loosen them to allow more lateral motion.
  kfUpdate(r, H, R);
  return true;
}

bool XRioFilter::updateZARU(const Vector3& w_gyro, const Real sigma_yaw_rate)
{
  // Soft zero-yaw-rate constraint: the corrected body yaw rate
  // h(x) = (w_gyro - bias_gyro).z should be ~0 at standstill. Target 0, so
  // r = (w_gyro - bias_gyro).z. The Jacobian w.r.t. the gyro-bias error follows
  // the same convention as the radar's H_bg (which encodes
  // d(w - bias)/d(bias_gyro error) = +I), so the z-row entry is +1.
  Matrix H = Matrix::Zero(1, covariance_.cols());
  H(0, error_idx_.bias_gyro + 2) = 1.0;

  Vector r(1);
  r(0) = w_gyro.z() - bias_.gyro.z();

  Vector R(1);
  R(0) = sigma_yaw_rate * sigma_yaw_rate;

  kfUpdate(r, H, R);
  return true;
}

bool XRioFilter::updateSmYawRate(const Vector3& w_gyro, const Real sm_yaw_rate, const Real sigma_yaw_rate)
{
  // Scan-match yaw-rate aiding: like updateZARU but the target yaw rate is the
  // geometry-derived sm_yaw_rate instead of zero. h(x) = (w_gyro - bias_gyro).z,
  // measurement = sm_yaw_rate, so r = (w_gyro - bias_gyro).z - sm_yaw_rate. The
  // Jacobian selects bias_gyro.z (+1, same convention as ZARU/H_bg). With the
  // gyro-z bias unfrozen, repeated updates drive it to the value that makes the
  // corrected gyro yaw rate match scan matching -> online yaw-bias estimation.
  Matrix H                       = Matrix::Zero(1, covariance_.cols());
  H(0, error_idx_.bias_gyro + 2) = 1.0;

  Vector r(1);
  r(0) = (w_gyro.z() - bias_.gyro.z()) - sm_yaw_rate;

  Vector R(1);
  R(0) = sigma_yaw_rate * sigma_yaw_rate;

  kfUpdate(r, H, R);
  return true;
}

bool XRioFilter::updateYawHold(const Real sigma_yaw)
{
  // First call after a stop: latch the current yaw as the hold reference and
  // apply no correction (the live yaw already equals the reference).
  if (!yaw_hold_active_)
  {
    yaw_hold_ref_    = nav_sol_.getEuler_n_b().yaw();
    yaw_hold_active_ = true;
    return true;
  }

  // Soft pin of the live attitude yaw to the latched reference. H selects the
  // yaw component of the attitude error; r = (live yaw - reference), wrapped.
  // Same convention as updateYaw (radar yaw aiding). Acts on attitude only — the
  // gyro bias is not in H, so the frozen bias is left undisturbed (aside from a
  // negligible nudge through its tiny cross-covariance).
  Matrix H                       = Matrix::Zero(1, covariance_.cols());
  H(0, error_idx_.attitude + 2)  = 1.0;

  Vector r(1);
  r(0) = math_helper::wrapToCentered(nav_sol_.getEuler_n_b().yaw() - yaw_hold_ref_, M_PI);

  Vector R(1);
  R(0) = sigma_yaw * sigma_yaw;

  kfUpdate(r, H, R);
  return true;
}

bool XRioFilter::updateYaw(const uint radar_id,
                           const Real& yaw_m,
                           const Real& sigma_yaw,
                           const Real& outlier_rejection_thresh)
{
  Matrix H = Matrix::Zero(1, covariance_.cols());
  Vector r(1);
  Vector R(1);

  std::shared_ptr<RadarClone> radar_clone;
  std::shared_ptr<ReducedRadarClone> reduced_radar_clone;

  if (getRadarClone(radar_id, radar_clone))
  {
    const auto radar_clone_state                                = radar_clone->getRadarCloneState();
    H.block(0, radar_clone->getStateIdx().attitude() + 2, 1, 1) = Matrix::Ones(1, 1);
    r[0] = math_helper::wrapToCentered(radar_clone_state.nav_sol.getEuler_n_b().yaw() - yaw_m, M_PI);
  }
  else if (getRadarClone(radar_id, reduced_radar_clone))
  {
    const auto reduced_radar_clone_state                                = reduced_radar_clone->getRadarCloneState();
    H.block(0, reduced_radar_clone->getStateIdx().attitude() + 2, 1, 1) = Matrix::Ones(1, 1);
    r[0] = math_helper::wrapToCentered(reduced_radar_clone_state.nav_sol.getEuler_n_b().yaw() - yaw_m, M_PI);
  }
  else
  {
    ROS_ERROR_STREAM(kStreamingPrefix << "Unable to perform updateRadarEgoVelocity, no radar clone state!");
    return false;
  }

  R[0] = sigma_yaw * sigma_yaw;

  return updateWithOutlierRejection(
      r, H, R, 1, outlier_rejection_thresh, "Outlier radar yaw id " + std::to_string(radar_id));
}

bool XRioFilter::updateWithOutlierRejection(const Vector& r,
                                            const Matrix& H,
                                            const Matrix& R,
                                            const uint chi_squared_dof,
                                            const Real& outlier_rejection_thresh,
                                            const std::string& failure_log_msg)
{
  if (outlier_rejection_thresh > 0.00001)
  {
    const Matrix S   = H * getCovarianceMatrix() * H.transpose() + R;
    const Real gamma = r.transpose() * S.inverse() * r;
    boost::math::chi_squared chiSquaredDist(chi_squared_dof);
    const double gamma_thresh = boost::math::quantile(chiSquaredDist, 1 - outlier_rejection_thresh);

    // Consistency diagnostic. gamma is the normalised innovation squared, which
    // for a correctly specified filter follows chi-squared with chi_squared_dof
    // degrees of freedom and therefore averages chi_squared_dof. Logging it for
    // ACCEPTED updates too is the point: the rejection message alone only ever
    // reports values above the threshold, so the visible distribution is
    // truncated and cannot say whether the covariance is honest. NIS is emitted
    // as a single parseable line per update for offline analysis.
    if (log_nis_ && chi_squared_dof == 3 && S.rows() == 3)
    {
      ROS_INFO_STREAM("[NIS] gamma=" << gamma << " dof=" << chi_squared_dof
                                     << " accept=" << (gamma < gamma_thresh ? 1 : 0)
                                     << " r=" << r(0) << "," << r(1) << "," << r(2)
                                     << " s=" << std::sqrt(S(0, 0)) << "," << std::sqrt(S(1, 1))
                                     << "," << std::sqrt(S(2, 2)));
    }

    if (gamma < gamma_thresh)
    {
      kfUpdate(r, H, R);
    }
    else
    {
      ROS_WARN_STREAM(kStreamingPrefix << failure_log_msg << " — gamma=" << gamma << " threshold=" << gamma_thresh
                                       << " (innov_r=[" << r.transpose() << "])");
      return false;
    }
  }
  else
  {
    kfUpdate(r, H, R);
  }
  return true;
}
