#pragma once

#include <array>

#include <rio_utils/data_types.h>

namespace rio
{

/**
 * Always-on first-order IIR low-pass filter for the IMU.
 *
 * Ground-vehicle dynamics sit well below ~10 Hz, while IMU vibration (engine,
 * terrain, drivetrain) lives above it.  A gentle fixed low-pass removes the worst
 * of that vibration without the phase lag and mode-switch transients of FFT-gated
 * filtering.
 *
 * Both the accelerometer and (optionally) the gyro are filtered.  Filtering the
 * gyro at a HIGH cutoff (~20 Hz) "cleans" the vibration that would otherwise
 * corrupt heading integration in rough IMU sections, while leaving real vehicle
 * turns (<2 Hz) untouched.  Set filter_gyro=false to pass the gyro through raw.
 *
 *   y[n] = (1-alpha)*x[n] + alpha*y[n-1],   alpha = exp(-2*pi*fc/fs)
 *
 * Typical cutoff: 15-25 Hz at 100 Hz IMU.  Higher = lighter (less lag, less
 * vibration rejection); lower = heavier.
 */
class ImuVibrationFilter
{
public:
  struct Config
  {
    bool   enabled     = true;
    bool   filter_gyro = true;   ///< also low-pass the gyro (clean vibration)
    double imu_rate_hz = 100.0;  ///< IMU sample rate [Hz]
    double cutoff_hz   = 20.0;   ///< low-pass -3 dB cutoff [Hz]
  };

  ImuVibrationFilter() = default;

  void configure(const Config& cfg);

  /**
   * Apply the low-pass to the accelerometer (always) and the gyro (when
   * filter_gyro is set).  Returns the input untouched when the filter is
   * disabled.
   */
  ImuDataStamped process(const ImuDataStamped& imu);

private:
  Config cfg_;
  bool   initialized_ = false;
  // Per-axis IIR state: [acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z].
  std::array<double, 6> iir_y_ = {};
  double alpha_ = 0.0;  ///< IIR feedback coefficient
};

}  // namespace rio
