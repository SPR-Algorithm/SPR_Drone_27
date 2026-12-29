#include "preview.hpp"

#include <algorithm>
#include <cmath>
#include <vector>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace {
sensor_msgs::msg::PointCloud2 cloud(const std_msgs::msg::Header &header,
                                   const std::vector<Eigen::Vector3f> &points) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = header;
  msg.height = 1;
  msg.is_dense = true;
  sensor_msgs::PointCloud2Modifier fields(msg);
  fields.setPointCloud2FieldsByString(1, "xyz");
  fields.resize(points.size());
  if (!points.empty()) {
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x");
    for (const auto &p : points) {
      x[0] = p.x();
      x[1] = p.y();
      x[2] = p.z();
      ++x;
    }
  }
  return msg;
}
}  // namespace

void Preview::drawMap(const Trajectory &trajectory) {
  // Use RViz PointCloud2 boxes. Large cube-list markers caused teardown
  // errors in Humble. Only the display is cropped, never the planner input.
  std::vector<Eigen::Vector3f> occupied, blocked;
  const auto *tree = grid_->tree();
  if (tree && start_.cwiseAbs().maxCoeff() <= 3260) {
    const Vec focus = have_goal_ && (goal_ - start_).norm() <= goal_limit_m_ ?
      Vec((start_ + goal_) * 0.5) : start_;
    const int radius = std::lround(0.5 * goal_limit_m_ / grid_->getResolution());
    constexpr int margin = GridMap::kMargin;
    const auto center = tree->coordToKey(focus.x(), focus.y(), start_.z());
    const octomap::OcTreeKey low(center[0] - radius, center[1] - radius,
                                center[2] - margin);
    const octomap::OcTreeKey high(center[0] + radius, center[1] + radius,
                                 center[2] + margin);
    for (auto it = tree->begin_leafs_bbx(low, high); it != tree->end_leafs_bbx(); ++it) {
      if (tree->isNodeOccupied(*it)) {
        occupied.emplace_back(it.getX(), it.getY(), it.getZ());
      }
    }
    // Adjacent cells share 20 of 25 columns. Read each column once, including
    // the margin outside the displayed square, then spread blocked cells in XY.
    const int width = 2 * radius + 1;
    std::vector<uint8_t> mask(width * width);
    for (int i = -margin; i < width + margin; ++i) {
      for (int j = -margin; j < width + margin; ++j) {
        const octomap::OcTreeKey key(low[0] + i, low[1] + j, center[2]);
        if (grid_->column(key) == GridMap::Cell::Free) {
          continue;
        }
        for (int row = std::max(0, i - margin); row <= std::min(width - 1, i + margin); ++row) {
          auto begin = mask.begin() + row * width;
          std::fill(begin + std::max(0, j - margin), begin + std::min(width, j + margin + 1), 1);
        }
      }
    }
    for (int i = 0; i < width; ++i) {
      for (int j = 0; j < width; ++j) {
        if (mask[i * width + j]) {
          const auto p = tree->keyToCoord(octomap::OcTreeKey(low[0] + i, low[1] + j, center[2]));
          blocked.emplace_back(p.x(), p.y(), p.z());
        }
      }
    }
  }
  auto header = trajectory.header;
  if (tree && map_ns_ > 0) {
    header.stamp = rclcpp::Time(map_ns_);
  }
  occupied_->publish(cloud(header, occupied));
  blocked_->publish(cloud(header, blocked));
}

Preview::Markers Preview::draw(const Trajectory &trajectory) {
  using Marker = visualization_msgs::msg::Marker;
  using Point = geometry_msgs::msg::Point;
  Markers result;
  const auto point = [](const Vec &p) {
    Point value;
    value.x = p.x();
    value.y = p.y();
    value.z = p.z();
    return value;
  };
  auto add = [&](const char *name, int type, double size, float r, float g, float b) -> Marker & {
    auto &m = result.markers.emplace_back();
    m.header = trajectory.header;
    m.ns = name;
    m.type = type;
    m.pose.orientation.w = 1;
    m.scale.x = m.scale.y = m.scale.z = size;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0;
    return m;
  };
  add("Reset", Marker::CUBE, 1, 0, 0, 0).action = Marker::DELETEALL;
  if (!grid_->tree() || start_.cwiseAbs().maxCoeff() > 3260) {
    return result;
  }
  add("Start", Marker::SPHERE, 0.24, 0.12, 0.98, 0.65).pose.position = point(start_);
  if (!have_goal_ || (goal_ - start_).norm() > goal_limit_m_) {
    return result;
  }
  add("Goal", Marker::SPHERE, 0.24, 1.0, 0.31, 0.4).pose.position = point(goal_);
  auto &direct = add("Direct reference", Marker::LINE_LIST, 0.032, 1.0, 0.32, 0.37);
  for (int i = 0; i < 60; i += 2) {
    direct.points.push_back(point(start_ + (goal_ - start_) * (i / 60.0)));
    direct.points.push_back(point(start_ + (goal_ - start_) * ((i + 1) / 60.0)));
  }
  if (!trajectory.points.empty()) {
    auto &path = add("EGO", Marker::LINE_STRIP, 0.075, 1.0, 0.9, 0.19);
    for (const auto &sample : trajectory.points) {
      path.points.push_back(sample.position);
    }
  }
  return result;
}
