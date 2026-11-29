#include "nav3d/map/map_builder.h"

#include <utility>

#include "nav3d/map/pcd_loader.h"

namespace nav3d::map {

common::Result<VoxelMapBuildResult> MapBuilder::buildVoxelMap(const MapBuildConfig& config)
{
  const auto loaded = PcdLoader::load(config.pcd_path);
  if (!loaded.ok()) {
    return common::Result<VoxelMapBuildResult>::failure(loaded.error());
  }

  return common::Result<VoxelMapBuildResult>::success(
    buildVoxelMapFromPointCloud(loaded.value(), config));
}

VoxelMapBuildResult MapBuilder::buildVoxelMapFromPointCloud(
  const PointCloud& cloud,
  const MapBuildConfig& config)
{
  const auto filtered = PointCloudPreprocessor::filter(cloud, config.preprocessor);
  auto map = VoxelGridMap::fromPointCloud(filtered, config.preprocessor.resolution);
  // 修复：从点云构建的体素图必须设置显式边界。否则 VoxelGridMap::isInBounds 恒返回 true，
  // isFree 在无界空间里几乎恒真，JPS 的 jump() 不会因出界而终止（见 notes/阶段2_记录.md）。
  const auto bounds = map.getBounds();
  if (bounds.valid) {
    const double margin = config.preprocessor.resolution;
    map.setExplicitBounds(
      {bounds.min.x - margin, bounds.min.y - margin, bounds.min.z - margin},
      {bounds.max.x + margin, bounds.max.y + margin, bounds.max.z + margin});
  }
  const auto occupied_voxel_count = map.occupiedCells().size();

  return {
    std::move(map),
    cloud.points.size(),
    filtered.points.size(),
    occupied_voxel_count,
  };
}

}  // namespace nav3d::map
