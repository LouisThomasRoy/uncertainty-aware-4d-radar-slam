// SPDX-License-Identifier: BSD-2-Clause
// Explicit template instantiations for custom PCL point types
// This file ensures that all PCL template instantiations for PointXYZICov are available at link time

#include <pcl/point_cloud.h>
#include <pcl/pcl_base.h>
#include <Eigen/Core>

// Forward declare the PointXYZICov struct
struct PointXYZICov {
  float x, y, z;
  float intensity;
  float doppler;
  float cov_xx;
  float cov_xy;
  float cov_xz;
  float cov_yy;
  float cov_yz;
  float cov_zz;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

// Register the point type with PCL
POINT_CLOUD_REGISTER_POINT_STRUCT(
    PointXYZICov,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (float, doppler, doppler)
    (float, cov_xx, cov_xx)
    (float, cov_xy, cov_xy)
    (float, cov_xz, cov_xz)
    (float, cov_yy, cov_yy)
    (float, cov_yz, cov_yz)
    (float, cov_zz, cov_zz)
);

// Explicitly instantiate PCL templates
template class pcl::PointCloud<PointXYZICov>;
template class pcl::PCLBase<PointXYZICov>;
