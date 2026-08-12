// Always-on IIR low-pass filter for the IMU (accelerometer + optional gyro).
// See imu_vibration_filter.h for design notes.

#include <cmath>

#include <x_rio/imu_vibration_filter.h>

using namespace rio;

void ImuVibrationFilter::configure(const Config& cfg)
{
  cfg_ = cfg;

  // First-order IIR low-pass: y[n] = (1-alpha)*x[n] + alpha*y[n-1]
  // alpha = exp(-2*pi*fc/fs) places the -3 dB point at cutoff_hz.
  alpha_       = std::exp(-2.0 * M_PI * cfg_.cutoff_hz / cfg_.imu_rate_hz);
  iir_y_       = {};
  initialized_ = false;
}

ImuDataStamped ImuVibrationFilter::process(const ImuDataStamped& imu)
{
  if (!cfg_.enabled)
    return imu;

  // Seed the IIR state with the first sample so the output does not ramp up from
  // zero (the accelerometer carries ~1 g of DC), which would be a large startup
  // transient feeding the EKF init.
  if (!initialized_)
  {
    iir_y_[0]    = imu.a_b_ib.x();
    iir_y_[1]    = imu.a_b_ib.y();
    iir_y_[2]    = imu.a_b_ib.z();
    iir_y_[3]    = imu.w_b_ib.x();
    iir_y_[4]    = imu.w_b_ib.y();
    iir_y_[5]    = imu.w_b_ib.z();
    initialized_ = true;
    return imu;
  }

  const double b = 1.0 - alpha_;
  iir_y_[0]      = b * imu.a_b_ib.x() + alpha_ * iir_y_[0];
  iir_y_[1]      = b * imu.a_b_ib.y() + alpha_ * iir_y_[1];
  iir_y_[2]      = b * imu.a_b_ib.z() + alpha_ * iir_y_[2];
  iir_y_[3]      = b * imu.w_b_ib.x() + alpha_ * iir_y_[3];
  iir_y_[4]      = b * imu.w_b_ib.y() + alpha_ * iir_y_[4];
  iir_y_[5]      = b * imu.w_b_ib.z() + alpha_ * iir_y_[5];

  ImuDataStamped filtered = imu;
  filtered.a_b_ib         = Vector3(iir_y_[0], iir_y_[1], iir_y_[2]);
  if (cfg_.filter_gyro)
    filtered.w_b_ib = Vector3(iir_y_[3], iir_y_[4], iir_y_[5]);
  // else: gyro passes through raw (the IIR state above stays warm regardless).
  return filtered;
}
