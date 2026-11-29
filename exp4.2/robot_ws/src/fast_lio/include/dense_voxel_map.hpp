#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// Saved map only: one running centroid per world-frame voxel. Unlike the
// estimator's local ikd-Tree, this retains all visited regions and does not
// retain repeated raw frames. Used by the node's single-threaded executor.
class DenseVoxelMap
{
public:
    explicit DenseVoxelMap(double resolution) : resolution_(resolution)
    {
        if (!std::isfinite(resolution) || resolution <= 0.0)
            throw std::invalid_argument("pcd_save.resolution must be finite and positive");
    }

    template <typename PointT>
    void add(const pcl::PointCloud<PointT> &cloud,
             const Eigen::Matrix3d &world_from_lidar,
             const Eigen::Vector3d &lidar_origin)
    {
        for (const auto &point : cloud)
        {
            const Eigen::Vector3d world = world_from_lidar *
                Eigen::Vector3d(point.x, point.y, point.z) + lidar_origin;
            const Eigen::Array3d index = (world / resolution_).array().floor();
            // int32 indices suffice for +/-42,000 km at 2 cm, and also
            // bound malformed poses before a floating-to-integer conversion.
            if (!index.isFinite().all() ||
                (index < std::numeric_limits<int32_t>::min()).any() ||
                (index > std::numeric_limits<int32_t>::max()).any()) continue;
            const Key key{static_cast<int32_t>(index.x()),
                          static_cast<int32_t>(index.y()),
                          static_cast<int32_t>(index.z())};
            auto &cell = cells_[key];
            const double weight = 1.0 / static_cast<double>(++cell.count);
            cell.x += (world.x() - cell.x) * weight;
            cell.y += (world.y() - cell.y) * weight;
            cell.z += (world.z() - cell.z) * weight;
            const double intensity = std::isfinite(point.intensity) ? point.intensity : 0.0;
            cell.intensity += (intensity - cell.intensity) * weight;
        }
    }

    pcl::PointCloud<pcl::PointXYZI> snapshot() const
    {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        cloud.reserve(cells_.size());
        for (const auto &[key, cell] : cells_)
        {
            pcl::PointXYZI point;
            point.x = cell.x;
            point.y = cell.y;
            point.z = cell.z;
            point.intensity = cell.intensity;
            cloud.push_back(point);
        }
        cloud.is_dense = true;
        return cloud;
    }

    size_t size() const { return cells_.size(); }
    double resolution() const { return resolution_; }

private:
    struct Key
    {
        int32_t x, y, z;
        bool operator==(const Key &other) const
        { return x == other.x && y == other.y && z == other.z; }
    };
    struct Hash
    {
        size_t operator()(const Key &key) const
        {
            size_t hash = 0;
            for (const auto value : {key.x, key.y, key.z})
                hash ^= std::hash<int32_t>{}(value) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
            return hash;
        }
    };
    struct Cell
    {
        double x = 0, y = 0, z = 0, intensity = 0;
        uint64_t count = 0;
    };
    double resolution_;
    std::unordered_map<Key, Cell, Hash> cells_;
};
