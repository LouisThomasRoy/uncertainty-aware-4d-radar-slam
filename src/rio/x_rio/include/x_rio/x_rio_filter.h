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

#pragma once

#include <sensor_msgs/Imu.h>

#include <rio_utils/data_types.h>
#include <rio_utils/strapdown.h>

#include <x_rio/XRioConfig.h>
#include <x_rio/data_types.h>
#include <x_rio/clone_base.h>
#include <x_rio/radar_clone.h>
#include <x_rio/radar_clone_reduced.h>

namespace rio
{
/**
 * @brief The XRioFilter class provides the EKF based Radar Inertial Odometry Filter for multiple radar sensors
 * \note Uses the North East Down (NED) convention --> the z-axis point downwards
 */
class XRioFilter
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  /**
   * @brief Reconfigure callback, enables online reconfigure using rqt_reconfigure
   * @param config   must contain the members of EkfRioConfig
   */
  template <class ConfigContainingEkfRioConfig>
  bool configure(ConfigContainingEkfRioConfig& config);

  /**
   * @brief Initializes the navigation filter
   * @param imu_init_vec   vector of imu measurements used for initialization
   * @returns true if init successful
   */
  bool init(const std::vector<ImuDataStamped>& imu_init_vec, const RadarExtrinsicsVec& radar_extrinsics_0);

  /**
   * @brief Propagates the filter state using the provided IMU measurement
   * @returns true if successful
   */
  bool propagate(const ImuDataStamped& imu);

  /**
   * @brief Augments the the filter state with the states needed for the radar filter update
   * @param trigger_stamp   time stamp of the radar trigger
   * @returns true if successful
   */
  bool addRadarStateClone(const uint radar_id, const ros::Time& trigger_stamp);

  /**
   * @brief Removes the augmented clone with given id
   * @returns true if successful
   */
  bool removeClone(const uint clone_state_id);

  /**
   * @brief Implements the altimeter kalman filter update model
   * @param neg_rel_h   relative negative height [m]
   * @param sigma       sigma of this measurement
   * @returns true if successful
   */
  bool updateAltimeter(const Real neg_rel_h, const Real& sigma);

  /**
   * @brief Implements the radar ego velocity Kalman filter update model
   * @param v_r                       3D radar ego velocity
   * @param sigma_v_r                 sigma of 3D velocity
   * @param w                         angular velocity observed
   * @param outlier_rejection_thresh  threshold for Mahalanbis distance check
   * @returns true if successful
   */
  bool updateRadarEgoVelocity(const uint radar_id,
                              const Vector3& v_r,
                              const Matrix3& P_v_r,
                              const Vector3& w,
                              const Real outlier_rejection_thresh);

  bool updateYaw(const uint radar_id, const Real& yaw_m, const Real& sigma_yaw, const Real& outlier_rejection_thresh);

  /**
   * @brief Nonholonomic-constraint (NHC) measurement update for a ground vehicle.
   *
   * A wheeled/tracked vehicle cannot translate sideways or vertically in its own
   * body frame; it may still rotate freely. This applies the soft pseudo-
   * measurement "body lateral & vertical velocity = 0" to the live base state.
   * It is a pure LINEAR-velocity constraint — the gyro / attitude are never
   * touched, so the vehicle can still rotate on itself. Internal body frame is
   * x=forward, y=lateral, z=vertical (verified empirically); forward velocity is
   * left free. Provides the lateral/vertical observability the radar lacks, so
   * the EKF does not drift sideways on IMU double-integration between updates.
   *
   * @param sigma_lateral    std-dev allowed for body lateral velocity [m/s]
   *        (small = firmer constraint, looser = more lateral freedom)
   * @param sigma_vertical   same for the body vertical velocity [m/s]
   * @returns true if applied
   */
  bool updateNHC(const Real sigma_lateral, const Real sigma_vertical);

  /**
   * @brief Zero-yaw-rate update (ZARU) for a vehicle that cannot rotate on itself.
   *
   * An Ackermann / car-like vehicle ("SUV") cannot pivot in place, so its yaw
   * rate is ~0 while stopped. This softly constrains the corrected body yaw rate
   * (w_gyro - bias_gyro).z toward zero, which refines the gyro-z bias and keeps
   * the heading from drifting on gyro noise/vibration at standstill. It should
   * only be applied at low forward speed and NOT for skid-steer / tracked
   * vehicles ("Rover") that may legitimately rotate in place.
   *
   * @param w_gyro          raw body angular rate measurement [rad/s]
   * @param sigma_yaw_rate  std-dev allowed for the standstill yaw rate [rad/s]
   * @returns true if applied
   */
  bool updateZARU(const Vector3& w_gyro, const Real sigma_yaw_rate);

  /**
   * @brief Online yaw-bias aiding from an EXTERNAL yaw-rate reference (scan
   *        matching). ZARU generalized from a zero target to the scan-match yaw
   *        rate: the corrected body yaw rate (w_gyro - bias_gyro).z should equal
   *        the geometry-derived yaw rate sm_yaw_rate, so r = (w_gyro-bias).z -
   *        sm_yaw_rate and H selects bias_gyro.z (+1, same convention as ZARU).
   *        This is the one measurement a single forward Doppler radar lacks: an
   *        absolute yaw reference that makes the gyro-z bias observable WHILE
   *        MOVING, so the bias need not be hand-tuned per dataset. Requires the
   *        gyro-z bias to be UNFROZEN (sigma_b_w_deg / noise_psd_b_w_deg > 0).
   * @param w_gyro       raw body angular rate [rad/s]
   * @param sm_yaw_rate  scan-match yaw rate over the interval [rad/s]
   * @param sigma_yaw_rate std-dev of the scan-match yaw-rate measurement [rad/s]
   * @returns true if applied
   */
  bool updateSmYawRate(const Vector3& w_gyro, const Real sm_yaw_rate, const Real sigma_yaw_rate);

  /**
   * @brief Standstill heading-hold (yaw ZUPT on the ATTITUDE state).
   *
   * Unlike ZARU (which constrains the yaw RATE and corrects the gyro bias),
   * this latches the yaw on the first call after a stop and then softly pins the
   * live attitude yaw to that latched reference, directly encoding "a stopped
   * Ackermann vehicle does not change heading". It corrects the attitude, not
   * the bias, so it cannot drive the (frozen) gyro bias into a runaway. Call it
   * each downsampled IMU step while stopped; call releaseYawHold() once moving.
   *
   * @param sigma_yaw  std-dev allowed for the standstill yaw deviation [rad]
   * @returns true if applied (false only if internal state is invalid)
   */
  bool updateYawHold(const Real sigma_yaw);

  /**
   * @brief Releases the heading-hold latch so the next stop re-latches a fresh
   *        yaw reference. Call whenever the vehicle is moving.
   */
  void releaseYawHold() { yaw_hold_active_ = false; }

  /**
   * @brief Selects the divergence-recovery attitude behaviour.
   * @param v  true  = legacy: recovery may correct attitude (inflate yaw cov +
   *                   clamped 0.5 deg/frame nudge toward radar agreement).
   *           false = velocity-only recovery (default): never moves yaw.
   * Diagnostic toggle to test datasets where the radar carries usable yaw info.
   */
  void setRecoveryCorrectAttitude(bool v) { recovery_correct_attitude_ = v; }

  /**
   * @brief Enables/disables yaw correction from the radar ego-velocity update.
   * @param v  true  = radar may correct yaw (default; helps when the gyro bias
   *                   is poorly calibrated).
   *           false = radar yaw column zeroed; yaw rides on the gyro only (best
   *                   when the gyro/bias is trustworthy — a single forward radar
   *                   cannot observe yaw, so its correction is otherwise noise).
   */
  void setRadarCorrectYaw(bool v) { radar_correct_yaw_ = v; }

  /**
   * @brief Returns the current filter ros time stamp
   */
  ros::Time getTimestamp() const { return time_stamp_; }

  /**
   * @brief Returns the covariance matrix
   */
  Matrix getCovarianceMatrix() const { return covariance_; }

  /**
   * @brief Process-noise covariance accumulated since the last reset.
   *
   * This is the covariance of the pose INCREMENT over the interval, not an
   * absolute pose covariance: it is propagated with process noise only and is
   * reset at every publish, so each published value describes exactly one
   * inter-message interval. The radar accumulator compounds these increments
   * with an adjoint recursion to obtain the relative covariance over an
   * accumulation window.
   *
   * It must NOT be derived by differencing the filter covariance. That one is
   * reduced by radar velocity updates, so the difference comes out indefinite
   * at essentially every step; clamping the result to PSD then inflates it by
   * one to two orders of magnitude. Nor may it be accumulated from t_0 without
   * reset: unaided inertial position error grows as t^3, so a difference taken
   * late in a sequence would reflect the absolute age of the filter rather than
   * the length of the accumulation window.
   */
  Matrix getDriftCovariance() const { return drift_covariance_; }

  /**
   * @brief Re-anchor the increment. Called once per published message.
   *
   * The pose/velocity block is zeroed: the next interval is measured from a new
   * anchor, whose pose error is zero by definition. The IMU-bias block is NOT
   * zeroed but re-seeded from the filter covariance. Bias error is a persistent
   * property of the sensor, not per-interval white noise, and over an
   * accumulation window it is the dominant driver of attitude drift
   * (sigma_theta = sigma_b*dt, against angle random walk's sigma*sqrt(dt)).
   * Zeroing it discarded that term entirely and left only the white-noise
   * contribution, which is two to three orders of magnitude smaller.
   *
   * Note that compounding the resulting increments as independent still
   * under-counts the bias term: it is perfectly correlated across the N steps
   * of a window, so the exact total is N^2 sigma_b^2 dt^2 where independent
   * compounding gives N sigma_b^2 dt^2. Set drift_cov_carry_bias_ = false to
   * recover the previous behaviour for ablation.
   */
  void resetDriftCovariance() {
    if (drift_covariance_.rows() != static_cast<int>(error_idx_.base_state_length)) return;
    drift_covariance_.setZero();
    if (!drift_cov_carry_bias_) return;
    const uint b0 = error_idx_.bias_acc;  // bias_acc, bias_gyro, bias_alt are contiguous
    const uint n  = error_idx_.base_state_length - b0;
    if (covariance_.rows() >= static_cast<int>(error_idx_.base_state_length))
      drift_covariance_.block(b0, b0, n, n) = covariance_.block(b0, b0, n, n);
  }

  //! See resetDriftCovariance(). False reproduces the pre-2026-08 behaviour.
  void setDriftCovCarryBias(bool carry) { drift_cov_carry_bias_ = carry; }

  /**
   * @brief Gyro noise density [rad/sqrt(s)] per body axis for the increment
   * covariance only (getDriftCovariance).
   *
   * The filter's noise_psd_w is a tuning value: it also sets the attitude gains,
   * and lowering it degrades the filter. The increment covariance is used
   * downstream as the uncertainty of the relative pose, so it takes the noise
   * density of the relative attitude the filter actually achieves, calibrated
   * once per IMU against ground truth. Zero (default) keeps noise_psd_w.
   */
  void setDriftGyroNoisePsd(const Vector3& psd) { drift_gyro_psd_ = psd; }

  //! Emit one [NIS] line per 3-DoF update for filter-consistency analysis.
  void setLogNis(bool on) { log_nis_ = on; }

  /**
   * @brief Returns the error state idx struct
   */
  FilterStateIdx getErrorIdx() const { return error_idx_; }

  /**
   * @brief Returns the current navigation solution
   */
  NavigationSolution getNavigationSolution() const { return nav_sol_; }

  /**
   * @brief Returns the estimated biases (acc, gyro, altimeter)
   */
  Offsets getBias() const { return bias_; }

  /**
   * @brief Returns the estimated translation of the extrinsic radar transform
   */
  Vector3 getlbr(const uint id) const
  {
    assert(id < radar_extrinsics_.size());
    //    return radar_extrinsics_0_.at(id).translation() + radar_extrinsics_.at(id).translation();
    return radar_extrinsics_.at(id).translation();
  }

  /**
   * @brief Returns the estimated rotational part of the extrinsic radar transform
   */
  Matrix3 getCbr(const uint id) const
  {
    assert(id < radar_extrinsics_.size());
    //    return radar_extrinsics_0_.at(id).linear() * radar_extrinsics_.at(id).linear();
    return radar_extrinsics_.at(id).linear();
  }

  /**
   * @brief Returns the extrinsic radar transform as Isometry
   */
  Isometry getTbr(const uint id) const
  {
    assert(id < radar_extrinsics_.size());
    //    return radar_extrinsics_0_.at(id) * radar_extrinsics_.at(id);
    return radar_extrinsics_.at(id);
  }

  /**
   * @brief Getter for the cloned radar state
   * @returns true if radar clone state valid
   */
  template <class RadarCloneType>
  bool getRadarClone(const uint radar_id, std::shared_ptr<RadarCloneType>& radar_clone_state) const
  {
    assert(radar_id < radar_extrinsics_.size());

    if (clones_.size() > 0)
    {
      for (const auto& clone : clones_)
      {
        if (auto radar_clone_state_ = std::dynamic_pointer_cast<RadarCloneType>(clone))
        {
          if (radar_clone_state_->getRadarId() == radar_id)
          {
            radar_clone_state = radar_clone_state_;
            return true;
          }
        }
      }
    }
    return false;
  }

  bool getFullRadarState(const uint radar_id, FullRadarCloneState& radar_clone_state, uint& clone_state_id) const
  {
    assert(radar_id < radar_extrinsics_.size());

    if (clones_.size() > 0)
    {
      for (const auto& clone : clones_)
      {
        if (auto radar_clone = std::dynamic_pointer_cast<RadarClone>(clone))
        {
          if (radar_clone->getRadarId() == radar_id)
          {
            radar_clone_state = radar_clone->getRadarCloneState();
            clone_state_id    = radar_clone->getCloneStateId();
            return true;
          }
        }
        else if (auto radar_clone = std::dynamic_pointer_cast<ReducedRadarClone>(clone))
        {
          if (radar_clone->getRadarId() == radar_id)
          {
            radar_clone_state =
                FullRadarCloneState(radar_clone->getRadarCloneState(), bias_.gyro, radar_extrinsics_.at(radar_id));
            clone_state_id = radar_clone->getCloneStateId();

            return true;
          }
        }
      }
    }
    return false;
  }

protected:
  /**
   * @brief Returns the state transtition matrix Phi used for the propagation of the covariance
   * @param a_b_ib    observed acceleration
   * @param T         discretization time
   * @returns Phi
   */
  Matrix getPhi(Vector3 a_b_ib, const Real& T) const;

  /**
   * @brief Corrects the nominal filter state based on the given error state
   * @returns true if successful
   */
  bool correctNominalState(const Vector x_error);

  /**
   * @brief Kalman filter update with prior Mahalanobis outlier rejection
   * @param r                          residual
   * @param H                          Jacobian
   * @param R                          Measurement noise
   * @param chi_squared_dof            degrees of freedom for chi squred function
   * @param outlier_rejection_thresh   Mahalanobis distance threshold
   * @param failure_log_msg            console message if outlier detected
   * @returns true if successfull
   */
  bool updateWithOutlierRejection(const Vector& r,
                                  const Matrix& H,
                                  const Matrix& R,
                                  const uint chi_squared_dof,
                                  const Real& outlier_rejection_thresh,
                                  const std::string& failure_log_msg);

  /**
   * @brief Implements an Extended Kalman Filter update
   * @param r       observed residuum
   * @param H       measurement jacobian
   * @param R_diag  diagonal elements of the measurement noise matrix
   * @returns true if successful
   */
  bool kfUpdate(const Vector& r, const Matrix& H, const Matrix& R);

  /**
   * @brief EKF update that clamps the per-update velocity and attitude
   *        correction magnitude. Used by the gate-bypassing recovery so a
   *        single forced update can never teleport the state: a true divergence
   *        is pulled back over a few bounded frames, while a transient (e.g. a
   *        load-induced rejection burst with a stale clone) gets only a small
   *        nudge instead of a metre-per-second jump.
   * @param max_vel_corr  max ||velocity correction|| applied this update [m/s]
   * @param max_att_corr  max ||attitude correction|| applied this update [rad]
   */
  bool kfUpdateClamped(const Vector& r,
                       const Matrix& H,
                       const Matrix& R,
                       const Real max_vel_corr,
                       const Real max_att_corr);

  /**
   * @brief Adds a clone of type CloneBase or derived
   *
   * @param clone
   */
  void addClone(std::shared_ptr<CloneBase> clone);

  std::string kStreamingPrefix = "[EkfRioFilter]: ";

  Strapdown strapdown_;

  BaseStateInitStruct init_struct_;
  SystemNoisePsd system_noise_;

  ros::Time time_stamp_;
  NavigationSolution nav_sol_;
  Offsets bias_;
  RadarExtrinsicsVec radar_extrinsics_;
  RadarExtrinsicsVec radar_extrinsics_0_;

  FilterStateIdx error_idx_;

  Matrix covariance_;
  Matrix drift_covariance_;  //!< process noise since last reset, see getDriftCovariance()
  bool   drift_cov_carry_bias_ = true;  //!< see resetDriftCovariance()
  Vector3 drift_gyro_psd_ = Vector3::Zero();  //!< see setDriftGyroNoisePsd()
  bool   log_nis_ = false;              //!< emit [NIS] lines, see updateWithOutlierRejection()

  std::vector<std::shared_ptr<CloneBase>> clones_;

  bool estimate_extrinsics_;
  bool use_reduced_radar_clone_;
  bool estimated_extrinsics_error_att_;

  // Radar ego-velocity outlier-rejection recovery.
  // Counts consecutive radar velocity updates that were rejected by the
  // chi-squared gate.  After too many in a row, the navigation state (not the
  // measurement) has clearly diverged, so a gradual recovery is engaged to
  // break the rejection death spiral that otherwise produces unbounded drift.
  // Recovery applies a modest covariance bump and one update *per rejected
  // frame* (not a single large forced update), pulling the state back over a
  // few radar frames instead of teleporting it.
  // Standstill heading-hold latch (see updateYawHold). yaw_hold_ref_ is the yaw
  // captured when the vehicle stopped; while active the live yaw is pinned to it.
  bool yaw_hold_active_ = false;
  Real yaw_hold_ref_    = 0.0;

  // When true the divergence recovery may correct attitude (legacy behaviour);
  // when false recovery is velocity-only. Set via setRecoveryCorrectAttitude().
  bool recovery_correct_attitude_ = false;

  // When false the radar ego-velocity update cannot correct yaw (its attitude-z
  // Jacobian column is zeroed). Set via setRadarCorrectYaw().
  bool radar_correct_yaw_ = true;

  int consecutive_radar_vel_rejections_ = 0;
  // ~0.6-1.2 s of starvation at a 10-20 Hz radar rate before engaging recovery.
  static constexpr int kMaxConsecutiveRadarVelRejections = 12;
  // Below this forward speed [m/s] a radar-velocity rejection is treated as an
  // expected standstill artefact (zero Doppler vs lever-arm prediction) rather
  // than divergence, so recovery is NOT engaged. Matches the ZARU standstill
  // threshold (nhc/zaru_max_speed, default 0.3 m/s).
  static constexpr Real kRecoveryMinSpeed = 0.3;
};

template <typename ConfigContainingEkfRioConfig>
bool XRioFilter::configure(ConfigContainingEkfRioConfig& config)
{
  bool success = true;

  success |= init_struct_.configure(error_idx_, config);
  success |= system_noise_.configure(config);
  estimate_extrinsics_            = config.estimate_extrinsics;
  use_reduced_radar_clone_        = config.use_reduced_radar_clone;
  estimated_extrinsics_error_att_ = config.estimated_extrinsics_error_att;
  return success;
}

}  // namespace rio
