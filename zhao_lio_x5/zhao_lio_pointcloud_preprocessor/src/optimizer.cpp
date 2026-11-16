#include "zhao_lio_pointcloud_preprocessor/optimizer.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <sensor_msgs/msg/point_field.hpp>

namespace zhao_lio_pointcloud_preprocessor {

namespace {

constexpr std::uint8_t kFloat32 = sensor_msgs::msg::PointField::FLOAT32;
constexpr std::uint8_t kFloat64 = sensor_msgs::msg::PointField::FLOAT64;

}  // namespace

PointCloudOptimizer::PointCloudOptimizer(OptimizerConfig config) : config_(config) {
  if (config_.min_range < 0.0 || config_.max_range <= config_.min_range) {
    throw std::invalid_argument("point cloud range must satisfy 0 <= min_range < max_range");
  }
}

std::size_t PointCloudOptimizer::VoxelHash::operator()(const VoxelKey& key) const {
  const auto mix = [](std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
  };
  const std::uint64_t hx = mix(static_cast<std::uint64_t>(key.x));
  const std::uint64_t hy = mix(static_cast<std::uint64_t>(key.y));
  const std::uint64_t hz = mix(static_cast<std::uint64_t>(key.z));
  return static_cast<std::size_t>(hx ^ (hy << 1U) ^ (hz >> 1U));
}

PointCloudOptimizer::FieldInfo PointCloudOptimizer::find_field(
    const sensor_msgs::msg::PointCloud2& cloud, const std::string& name) {
  for (const auto& field : cloud.fields) {
    if (field.name == name) {
      return FieldInfo{field.offset, field.datatype, true};
    }
  }
  return {};
}

bool PointCloudOptimizer::read_scalar(const std::uint8_t* data, const FieldInfo& field, double& value) {
  if (!field.present) return false;
  if (field.datatype == kFloat32) {
    float scalar = 0.0F;
    std::memcpy(&scalar, data + field.offset, sizeof(scalar));
    value = scalar;
    return true;
  }
  if (field.datatype == kFloat64) {
    std::memcpy(&value, data + field.offset, sizeof(value));
    return true;
  }
  return false;
}

sensor_msgs::msg::PointCloud2 PointCloudOptimizer::optimize(
    const sensor_msgs::msg::PointCloud2& input) const {
  const FieldInfo x_field = find_field(input, "x");
  const FieldInfo y_field = find_field(input, "y");
  const FieldInfo z_field = find_field(input, "z");
  if (!x_field.present || !y_field.present || !z_field.present) {
    throw std::invalid_argument("PointCloud2 must contain x, y and z fields");
  }
  if (input.point_step == 0) {
    throw std::invalid_argument("PointCloud2 point_step must be non-zero");
  }

  const std::size_t point_count = static_cast<std::size_t>(input.width) * input.height;
  const std::size_t row_step = input.row_step == 0 ? input.point_step * input.width : input.row_step;
  std::vector<std::size_t> selected;
  selected.reserve(point_count);
  std::unordered_set<VoxelKey, VoxelHash> occupied;
  if (config_.voxel_size > 0.0) occupied.reserve(point_count);

  for (std::size_t index = 0; index < point_count; ++index) {
    const std::size_t row = index / input.width;
    const std::size_t column = index % input.width;
    const std::size_t offset = row * row_step + column * input.point_step;
    if (offset + input.point_step > input.data.size()) continue;
    const auto* point = input.data.data() + offset;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (!read_scalar(point, x_field, x) || !read_scalar(point, y_field, y) || !read_scalar(point, z_field, z)) {
      throw std::invalid_argument("x, y and z fields must be FLOAT32 or FLOAT64");
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    const double range_squared = x * x + y * y + z * z;
    if (!std::isfinite(range_squared) || range_squared < config_.min_range * config_.min_range ||
        range_squared > config_.max_range * config_.max_range) {
      continue;
    }

    if (config_.voxel_size > 0.0) {
      const VoxelKey key{
          static_cast<std::int64_t>(std::floor(x / config_.voxel_size)),
          static_cast<std::int64_t>(std::floor(y / config_.voxel_size)),
          static_cast<std::int64_t>(std::floor(z / config_.voxel_size))};
      if (!occupied.insert(key).second) continue;
    }
    selected.push_back(offset);
  }

  sensor_msgs::msg::PointCloud2 output = input;
  output.height = 1;
  output.width = static_cast<std::uint32_t>(selected.size());
  output.row_step = output.point_step * output.width;
  output.data.resize(output.row_step);
  for (std::size_t i = 0; i < selected.size(); ++i) {
    std::memcpy(output.data.data() + i * output.point_step, input.data.data() + selected[i], output.point_step);
  }
  output.is_dense = true;
  return output;
}

}  // namespace zhao_lio_pointcloud_preprocessor
