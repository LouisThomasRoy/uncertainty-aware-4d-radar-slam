// SPDX-License-Identifier: BSD-2-Clause

#include <radar_graph_slam/map_cloud_generator.hpp>

#include <cmath>
#include <unordered_map>

namespace radar_graph_slam {

MapCloudGenerator::MapCloudGenerator() {}

MapCloudGenerator::~MapCloudGenerator() {}

pcl::PointCloud<MapCloudGenerator::PointT>::Ptr MapCloudGenerator::generate(const std::vector<KeyFrameSnapshot::Ptr>& keyframes, double resolution) const {
  if(keyframes.empty()) {
    std::cerr << "warning: keyframes empty!!" << std::endl;
    return nullptr;
  }

  // Unfiltered path: combine all clouds without downsampling.
  // Used only when resolution <= 0 (caller explicitly requests raw map).
  if (resolution <= 0.0) {
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    for(const auto& keyframe : keyframes) {
      const pcl::PointCloud<PointT>::ConstPtr& src =
          keyframe->raw_cloud ? keyframe->raw_cloud : keyframe->cloud;
      if (!src) continue;
      Eigen::Matrix4f pose = keyframe->pose.matrix().cast<float>();
      for(const auto& src_pt : src->points) {
        if (src_pt.getVector3fMap().norm() > 50.0f) continue;
        PointT dst_pt;
        dst_pt.getVector4fMap() = pose * src_pt.getVector4fMap();
        dst_pt.intensity = src_pt.intensity;
        cloud->push_back(dst_pt);
      }
    }
    cloud->width = cloud->size();
    cloud->height = 1;
    cloud->is_dense = false;
    return cloud;
  }

  // Filtered path: streaming voxel hash accumulator.
  //
  // Instead of loading all keyframe points into a single combined cloud
  // (which grows to O(N_keyframes * N_pts_per_cloud) in memory) and then
  // running a PCL octree over the whole thing (adding another 2-4x overhead),
  // we stream each keyframe cloud through a hash map keyed on voxel index.
  // Only one unique point per voxel is retained (first-wins).
  //
  // Peak memory is O(N_unique_voxels) rather than O(N_total_input_points),
  // which is typically 10-100x smaller for overlapping radar sweeps.
  struct VoxelKey {
    int x, y, z;
    bool operator==(const VoxelKey& o) const noexcept {
      return x == o.x && y == o.y && z == o.z;
    }
  };
  struct VoxelHash {
    size_t operator()(const VoxelKey& k) const noexcept {
      // Combine three ints with a prime-mixing hash (FNV-style).
      size_t h = 2166136261u;
      h = (h ^ static_cast<unsigned>(k.x)) * 16777619u;
      h = (h ^ static_cast<unsigned>(k.y)) * 16777619u;
      h = (h ^ static_cast<unsigned>(k.z)) * 16777619u;
      return h;
    }
  };

  const float inv_res = 1.0f / static_cast<float>(resolution);
  std::unordered_map<VoxelKey, PointT, VoxelHash> voxel_map;

  for(const auto& keyframe : keyframes) {
    const pcl::PointCloud<PointT>::ConstPtr& src =
        keyframe->raw_cloud ? keyframe->raw_cloud : keyframe->cloud;
    if (!src) continue;
    Eigen::Matrix4f pose = keyframe->pose.matrix().cast<float>();
    for(const auto& src_pt : src->points) {
      if (src_pt.getVector3fMap().norm() > 50.0f) continue;
      PointT dst_pt;
      dst_pt.getVector4fMap() = pose * src_pt.getVector4fMap();
      dst_pt.intensity = src_pt.intensity;
      VoxelKey key{
        static_cast<int>(std::floor(dst_pt.x * inv_res)),
        static_cast<int>(std::floor(dst_pt.y * inv_res)),
        static_cast<int>(std::floor(dst_pt.z * inv_res))
      };
      voxel_map.emplace(key, dst_pt);  // first point per voxel wins
    }
  }

  pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
  filtered->reserve(voxel_map.size());
  for (const auto& kv : voxel_map) {
    filtered->push_back(kv.second);
  }

  filtered->width = filtered->size();
  filtered->height = 1;
  filtered->is_dense = false;

  return filtered;
}

}  // namespace radar_graph_slam
