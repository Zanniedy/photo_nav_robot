#include <cstring>
#include <limits>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "zhao_lio_pointcloud_preprocessor/optimizer.hpp"

namespace {

sensor_msgs::msg::PointCloud2 make_cloud() {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "mid70_link";
  cloud.width = 4;
  cloud.height = 1;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  sensor_msgs::msg::PointField x;
  x.name = "x";
  x.offset = 0;
  x.datatype = sensor_msgs::msg::PointField::FLOAT32;
  x.count = 1;
  sensor_msgs::msg::PointField y;
  y.name = "y";
  y.offset = 4;
  y.datatype = sensor_msgs::msg::PointField::FLOAT32;
  y.count = 1;
  sensor_msgs::msg::PointField z;
  z.name = "z";
  z.offset = 8;
  z.datatype = sensor_msgs::msg::PointField::FLOAT32;
  z.count = 1;
  sensor_msgs::msg::PointField timestamp_field;
  timestamp_field.name = "timestamp";
  timestamp_field.offset = 12;
  timestamp_field.datatype = sensor_msgs::msg::PointField::FLOAT64;
  timestamp_field.count = 1;
  cloud.fields = {x, y, z, timestamp_field};
  cloud.point_step = 20;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(cloud.row_step);
  const float points[][3] = {{1.01F, 0.01F, 0.01F}, {1.02F, 0.02F, 0.02F}, {0.01F, 0.01F, 0.01F},
                             {std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F}};
  for (std::size_t i = 0; i < 4; ++i) {
    auto* point = cloud.data.data() + i * cloud.point_step;
    std::memcpy(point, points[i], sizeof(points[i]));
    const double timestamp = 100.0 + static_cast<double>(i);
    std::memcpy(point + 12, &timestamp, sizeof(timestamp));
  }
  return cloud;
}

}  // namespace

TEST(PointCloudOptimizer, FiltersAndPreservesPointFields) {
  zhao_lio_pointcloud_preprocessor::PointCloudOptimizer optimizer({0.1, 10.0, 0.1});
  const auto output = optimizer.optimize(make_cloud());
  ASSERT_EQ(output.width, 1U);
  ASSERT_EQ(output.height, 1U);
  ASSERT_EQ(output.point_step, 20U);
  EXPECT_EQ(output.header.frame_id, "mid70_link");
  double timestamp = 0.0;
  std::memcpy(&timestamp, output.data.data() + 12, sizeof(timestamp));
  EXPECT_DOUBLE_EQ(timestamp, 100.0);
  EXPECT_TRUE(output.is_dense);
}

TEST(PointCloudOptimizer, DisablesVoxelDownsamplingWhenSizeIsNonPositive) {
  zhao_lio_pointcloud_preprocessor::PointCloudOptimizer optimizer({0.1, 10.0, 0.0});
  const auto output = optimizer.optimize(make_cloud());
  EXPECT_EQ(output.width, 2U);
}
