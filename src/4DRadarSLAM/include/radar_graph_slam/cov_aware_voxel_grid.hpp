/**
 * @file cov_aware_voxel_grid.hpp
 * @brief Information-weighted voxel downsampling (template, header-only).
 *
 * Replaces the standard PCL VoxelGrid centroid averaging — which naïvely
 * averages covariance fields, destroying their physical meaning — with a
 * Bayesian information-weighted fusion.
 *
 * For N points {(pᵢ, Σᵢ)} in a voxel with valid (finite, PD) covariances:
 *
 *   Information:   Ω = Σᵢ Σᵢ⁻¹
 *   Centroid:      p̄  = Ω⁻¹ Σᵢ Σᵢ⁻¹ pᵢ
 *   Fused cov:     Σ̄  = Ω⁻¹
 *
 * The fused covariance is always ≤ any individual input covariance (in the
 * PSD sense) — more points → more information → less uncertainty.
 *
 * Points with NaN/zero covariance fields are accumulated with standard
 * (uniform-weight) averaging, and their output covariances are NaN (so
 * downstream APDGICP falls back to its own radar noise model).
 *
 * The class is templated on the point type so that the header does not
 * require the PointXYZICov definition — only the translation unit that
 * instantiates the template needs it.  The point type must have fields:
 *   x, y, z, data[3], intensity, doppler,
 *   cov_xx, cov_xy, cov_xz, cov_yy, cov_yz, cov_zz
 */

#ifndef RADAR_GRAPH_SLAM_COV_AWARE_VOXEL_GRID_HPP
#define RADAR_GRAPH_SLAM_COV_AWARE_VOXEL_GRID_HPP

#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <pcl/filters/filter.h>
#include <pcl/point_cloud.h>

namespace radar_graph_slam {

/**
 * @class CovAwareVoxelGrid
 * @brief PCL Filter that performs information-weighted downsampling.
 *
 * Drop-in replacement for pcl::VoxelGrid<PointT>.
 * Set with:
 *   filter.setLeafSize(res, res, res);
 *   filter.setInputCloud(cloud);
 *   filter.filter(*output);
 */
template <typename PointT>
class CovAwareVoxelGrid : public pcl::Filter<PointT> {
 public:
  using PointCloud = pcl::PointCloud<PointT>;
  using pcl::Filter<PointT>::input_;

  CovAwareVoxelGrid() : res_(0.1) {}

  /** Set the voxel edge length (same in x/y/z). */
  void setLeafSize(float rx, float ry, float rz) {
    res_ = rx;
    (void)ry;
    (void)rz;
  }

 protected:
  void applyFilter(PointCloud& output) override {
    output.clear();
    if (!input_ || input_->empty()) return;

    const float inv_res = 1.0f / res_;

    // --- Accumulator per voxel ---
    struct Accum {
      // Information-weighted accumulation (for cov-valid points)
      Eigen::Matrix3d info_sum = Eigen::Matrix3d::Zero();   // Σ Σᵢ⁻¹
      Eigen::Vector3d info_pos = Eigen::Vector3d::Zero();    // Σ Σᵢ⁻¹ pᵢ
      double info_intensity    = 0.0;
      double info_doppler      = 0.0;
      int    info_count        = 0;

      // Uniform-weight accumulation (all points, for fallback)
      Eigen::Vector3d uni_pos  = Eigen::Vector3d::Zero();
      double uni_intensity     = 0.0;
      double uni_doppler       = 0.0;
      int    uni_count         = 0;
    };

    // Spatial hash: key = (ix, iy, iz)
    struct VoxKey {
      int ix, iy, iz;
      bool operator==(const VoxKey& o) const {
        return ix == o.ix && iy == o.iy && iz == o.iz;
      }
    };
    struct VoxHash {
      std::size_t operator()(const VoxKey& k) const {
        // FNV-1a-style mix
        std::size_t h = 0x9e3779b97f4a7c15ULL;
        h ^= std::hash<int>()(k.ix) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<int>()(k.iy) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<int>()(k.iz) + 0x9e3779b9 + (h << 6) + (h >> 2);
        return h;
      }
    };

    std::unordered_map<VoxKey, Accum, VoxHash> voxels;
    voxels.reserve(input_->size() / 2);  // rough pre-alloc

    const float NaN = std::numeric_limits<float>::quiet_NaN();

    // --- Pass 1: bin points ---
    for (const auto& pt : *input_) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
          !std::isfinite(pt.z))
        continue;

      VoxKey key;
      key.ix = static_cast<int>(std::floor(pt.x * inv_res));
      key.iy = static_cast<int>(std::floor(pt.y * inv_res));
      key.iz = static_cast<int>(std::floor(pt.z * inv_res));

      Accum& acc = voxels[key];

      // ALL six covariance entries must be finite and diagonals must be positive
      bool valid_cov =
          std::isfinite(pt.cov_xx) && std::isfinite(pt.cov_xy) &&
          std::isfinite(pt.cov_xz) && std::isfinite(pt.cov_yy) &&
          std::isfinite(pt.cov_yz) && std::isfinite(pt.cov_zz) &&
          (pt.cov_xx > 0) && (pt.cov_yy > 0) && (pt.cov_zz > 0);

      if (valid_cov) {
        Eigen::Matrix3d C;
        C << pt.cov_xx, pt.cov_xy, pt.cov_xz,
             pt.cov_xy, pt.cov_yy, pt.cov_yz,
             pt.cov_xz, pt.cov_yz, pt.cov_zz;

        // Regularise: clamp min eigenvalue to 1e-8 to guarantee invertibility
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(C);
        if (eig.info() != Eigen::Success) {
          // Eigendecomposition failed — treat as no-cov point
          acc.uni_pos += Eigen::Vector3d(pt.x, pt.y, pt.z);
          acc.uni_intensity += pt.intensity;
          acc.uni_doppler   += pt.doppler;
          acc.uni_count++;
          continue;
        }
        Eigen::Vector3d ev = eig.eigenvalues().cwiseMax(1e-8);
        Eigen::Matrix3d C_reg =
            eig.eigenvectors() * ev.asDiagonal() * eig.eigenvectors().transpose();
        Eigen::Matrix3d C_inv = C_reg.inverse();

        // Guard: if inversion produced NaN/Inf, fall back to uniform
        if (!C_inv.allFinite()) {
          acc.uni_pos += Eigen::Vector3d(pt.x, pt.y, pt.z);
          acc.uni_intensity += pt.intensity;
          acc.uni_doppler   += pt.doppler;
          acc.uni_count++;
          continue;
        }

        Eigen::Vector3d p(pt.x, pt.y, pt.z);
        acc.info_sum += C_inv;
        acc.info_pos += C_inv * p;
        acc.info_intensity += (C_inv.trace()) * pt.intensity;
        acc.info_doppler   += (C_inv.trace()) * pt.doppler;
        acc.info_count++;
        // Also accumulate uniform-weight for fallback
        acc.uni_pos += p;
        acc.uni_intensity += pt.intensity;
        acc.uni_doppler   += pt.doppler;
        acc.uni_count++;
      } else {
        // No valid covariance — accumulate with uniform weight
        acc.uni_pos += Eigen::Vector3d(pt.x, pt.y, pt.z);
        acc.uni_intensity += pt.intensity;
        acc.uni_doppler   += pt.doppler;
        acc.uni_count++;
      }
    }

    // --- Pass 2: emit one point per voxel ---
    output.reserve(voxels.size());

    for (const auto& kv : voxels) {
      const Accum& acc = kv.second;
      PointT out;
      out.data[3] = 1.0f;  // homogeneous coordinate (critical for PCL)

      bool used_info = false;

      if (acc.info_count > 0) {
        // Information-weighted fusion
        Eigen::Matrix3d Omega = acc.info_sum;

        // Fused covariance = Ω⁻¹
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(Omega);
        if (eig.info() == Eigen::Success) {
          Eigen::Vector3d ev = eig.eigenvalues().cwiseMax(1e-12);
          Eigen::Matrix3d Sigma_fused =
              eig.eigenvectors() * ev.cwiseInverse().asDiagonal() *
              eig.eigenvectors().transpose();

          // Information-weighted centroid
          Eigen::Vector3d centroid = Sigma_fused * acc.info_pos;

          // Accept only if both centroid and fused cov are fully finite
          if (centroid.allFinite() && Sigma_fused.allFinite()) {
            out.x = static_cast<float>(centroid.x());
            out.y = static_cast<float>(centroid.y());
            out.z = static_cast<float>(centroid.z());

            double total_trace = acc.info_sum.trace();
            out.intensity = static_cast<float>(acc.info_intensity / total_trace);
            out.doppler   = static_cast<float>(acc.info_doppler / total_trace);

            out.cov_xx = static_cast<float>(Sigma_fused(0, 0));
            out.cov_xy = static_cast<float>(Sigma_fused(0, 1));
            out.cov_xz = static_cast<float>(Sigma_fused(0, 2));
            out.cov_yy = static_cast<float>(Sigma_fused(1, 1));
            out.cov_yz = static_cast<float>(Sigma_fused(1, 2));
            out.cov_zz = static_cast<float>(Sigma_fused(2, 2));
            used_info = true;
          }
        }
      }

      if (!used_info) {
        // Fallback: uniform average of ALL points in this voxel
        // (either all lacked cov, or info-weighted fusion was numerically bad)
        double n = static_cast<double>(acc.uni_count);
        Eigen::Vector3d centroid = acc.uni_pos / n;
        out.x = static_cast<float>(centroid.x());
        out.y = static_cast<float>(centroid.y());
        out.z = static_cast<float>(centroid.z());
        out.intensity = static_cast<float>(acc.uni_intensity / n);
        out.doppler   = static_cast<float>(acc.uni_doppler / n);
        out.cov_xx = NaN;
        out.cov_xy = NaN;
        out.cov_xz = NaN;
        out.cov_yy = NaN;
        out.cov_yz = NaN;
        out.cov_zz = NaN;
      }

      // Final guard: never emit a point with non-finite position
      if (std::isfinite(out.x) && std::isfinite(out.y) &&
          std::isfinite(out.z)) {
        output.push_back(out);
      }
    }

    output.width    = static_cast<uint32_t>(output.size());
    output.height   = 1;
    output.is_dense = false;
  }

 private:
  float res_;
};

}  // namespace radar_graph_slam

#endif  // RADAR_GRAPH_SLAM_COV_AWARE_VOXEL_GRID_HPP
