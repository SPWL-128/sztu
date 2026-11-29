#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <limits>
#include <omp.h>
#include "IMU_Processing.hpp"
#include "preprocess.h"
#include "dense_voxel_map.hpp"

TEST(GazeboSnapshot, SavingRetainsValidRaysSkippedByTracking)
{
    Preprocess pre;
    pre.point_filter_num = 3;
    pre.blind = 0.5;
    pre.max_range = 40.0;
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud>();
    for (const float x : {1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 0.f, 1000.f,
                         std::numeric_limits<float>::quiet_NaN()})
    {
        geometry_msgs::msg::Point32 p;
        p.x = x;
        msg->points.push_back(p);
    }
    PointCloudXYZI::Ptr tracking(new PointCloudXYZI()), original_tracking(new PointCloudXYZI());
    PointCloudXYZI::Ptr dense(new PointCloudXYZI());
    pre.process(msg, original_tracking);
    pre.process(msg, tracking, dense);
    ASSERT_EQ(tracking->size(), 2u);
    ASSERT_EQ(dense->size(), 6u);
    for (size_t i = 0; i < tracking->size(); ++i)
        EXPECT_FLOAT_EQ(tracking->points[i].x, original_tracking->points[i].x);
    EXPECT_FLOAT_EQ(dense->points[1].x, 2.f);
    EXPECT_FLOAT_EQ(dense->points[5].x, 6.f);
}

TEST(DenseVoxelMap, MergesRepeatedRaysAtTwoCentimetresIncludingNegativeCoordinates)
{
    DenseVoxelMap map(0.02);
    pcl::PointCloud<pcl::PointXYZI> scan;
    for (const float x : {-0.005f, 0.005f, 0.015f, 0.025f})
    {
        pcl::PointXYZI p;
        p.x = x; p.y = 0; p.z = 0; p.intensity = 10;
        scan.push_back(p);
    }
    for (int i = 0; i < 100; ++i) map.add(scan, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
    ASSERT_EQ(map.size(), 3u);
    auto saved = map.snapshot();
    std::sort(saved.begin(), saved.end(), [](const auto &a, const auto &b) { return a.x < b.x; });
    EXPECT_NEAR(saved[0].x, -0.005, 1e-6);
    EXPECT_NEAR(saved[1].x, 0.01, 1e-6);
    EXPECT_NEAR(saved[2].x, 0.025, 1e-6);
    EXPECT_FLOAT_EQ(saved[1].intensity, 10.f);
}

TEST(DenseVoxelMap, UsesEachFramesPoseAndKeepsPreviouslyVisitedRegions)
{
    DenseVoxelMap map(0.02);
    pcl::PointCloud<pcl::PointXYZI> scan;
    pcl::PointXYZI p;
    p.x = 1.005; p.y = 0.005; p.z = 0.005; p.intensity = 0;
    scan.push_back(p);
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    map.add(scan, rotation, Eigen::Vector3d(0.1, 0, 0));
    scan.front().x -= 1;
    map.add(scan, rotation, Eigen::Vector3d(0.1, 1, 0));
    ASSERT_EQ(map.size(), 1u);  // Same world point observed from a second pose.
    map.add(scan, rotation, Eigen::Vector3d(1001.1, 1, 0));
    ASSERT_EQ(map.size(), 2u);  // Export is independent of the local mapping window.
    auto saved = map.snapshot();
    std::sort(saved.begin(), saved.end(), [](const auto &a, const auto &b) { return a.x < b.x; });
    EXPECT_NEAR(saved[0].x, 0.095, 1e-6);
    EXPECT_NEAR(saved[0].y, 1.005, 1e-6);
    EXPECT_NEAR(saved[1].x, 1001.095, 1e-4);
}

TEST(DenseVoxelMap, RejectsInvalidResolution)
{
    EXPECT_THROW(DenseVoxelMap(0.0), std::invalid_argument);
    EXPECT_THROW(DenseVoxelMap(-0.02), std::invalid_argument);
    EXPECT_THROW(DenseVoxelMap(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
}

TEST(GazeboSnapshot, RejectsInvalidAndOutOfRangeReturnsWithoutInventingPointTimes)
{
    Preprocess pre;
    pre.point_filter_num = 1;
    pre.blind = 0.5;
    pre.max_range = 40.0;
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud>();
    for (const float x : {0.0f, 0.1f, 1.0f, 39.0f, 1000.0f, std::numeric_limits<float>::quiet_NaN()})
    {
        geometry_msgs::msg::Point32 p;
        p.x = x;
        msg->points.push_back(p);
    }
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);
    ASSERT_EQ(out->size(), 2u);
    EXPECT_FLOAT_EQ(out->points[0].x, 1.0f);
    EXPECT_FLOAT_EQ(out->points[1].x, 39.0f);
    for (const auto &p : *out) EXPECT_FLOAT_EQ(p.curvature, 0.0f);
}

// The scan is instantaneous, but the robot rotates between scans. Its state
// must propagate through the IMU interval while every raw XYZ stays unchanged.
TEST(GazeboSnapshot, PropagatesBetweenFramesAndDoesNotDistortTheSnapshot)
{
    ImuProcess process;
    process.set_gravity_align(true);
    process.set_init_duration(0.0);
    process.set_acc_cov(V3D::Constant(0.1));
    process.set_gyr_cov(V3D::Constant(0.1));
    esekfom::esekf<state_ikfom, 12, input_ikfom> filter;
    double epsi[23];
    std::fill(std::begin(epsi), std::end(epsi), 0.001);
    filter.init_dyn_share(get_f, df_dx, df_dw,
        [](state_ikfom &, esekfom::dyn_share_datastruct<double> &) {}, 3, epsi);
    MeasureGroup measure;
    PointType point{};
    point.x = 3.0f;
    point.y = 1.0f;
    point.z = 0.5f;
    point.curvature = 0.0f;
    measure.lidar->push_back(point);
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    auto imu = [](double stamp, double yaw_rate) {
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(stamp * 1e9)));
        msg->linear_acceleration.z = 9.81;
        msg->angular_velocity.z = yaw_rate;
        return msg;
    };
    measure.lidar_beg_time = measure.lidar_end_time = 1.0;
    for (int i = 0; i <= 20; ++i) measure.imu.push_back(imu(0.8 + i * 0.01, 0.0));
    process.Process(measure, filter, out);
    EXPECT_TRUE(out->empty());
    measure.imu.clear();
    measure.lidar_beg_time = measure.lidar_end_time = 1.1;
    for (int i = 1; i <= 10; ++i) measure.imu.push_back(imu(1.0 + i * 0.01, 1.0));
    process.Process(measure, filter, out);
    ASSERT_EQ(out->size(), 1u);
    EXPECT_FLOAT_EQ(out->front().x, point.x);
    EXPECT_FLOAT_EQ(out->front().y, point.y);
    EXPECT_FLOAT_EQ(out->front().z, point.z);
    const auto state = filter.get_x();
    const auto rot = state.rot.toRotationMatrix();
    EXPECT_NEAR(std::atan2(rot(1, 0), rot(0, 0)), 0.095, 0.002);
    EXPECT_LT(state.pos.norm(), 1e-5);
}

TEST(GazeboSnapshot, LevelsTiltedImuWithoutChangingLidarExtrinsics)
{
    ImuProcess process;
    process.set_gravity_align(true);
    process.set_init_duration(0.0);
    process.set_acc_cov(V3D::Constant(0.1));
    process.set_gyr_cov(V3D::Constant(0.1));
    const V3D offset(0.011, 0.02329, -0.04412);
    process.set_extrinsic(offset, M3D::Identity());
    esekfom::esekf<state_ikfom, 12, input_ikfom> filter;
    MeasureGroup measure;
    measure.lidar_beg_time = measure.lidar_end_time = 2.0;
    const V3D acceleration(-std::sin(0.785) * 9.81, 0.0, std::cos(0.785) * 9.81);
    for (int i = 0; i < 20; ++i)
    {
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        msg->header.stamp = rclcpp::Time(static_cast<int64_t>(1810000000LL + i * 10000000LL));
        msg->linear_acceleration.x = acceleration.x();
        msg->linear_acceleration.z = acceleration.z();
        measure.imu.push_back(msg);
    }
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    process.Process(measure, filter, out);
    const auto state = filter.get_x();
    EXPECT_LT((state.rot * acceleration - V3D(0, 0, 9.81)).norm(), 1e-6);
    EXPECT_LT((state.offset_T_L_I - offset).norm(), 1e-10);
}
