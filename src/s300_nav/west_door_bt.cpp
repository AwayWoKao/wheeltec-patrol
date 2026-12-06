#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace
{
// Crossing lane at the door plane and the open lane east of the long wall.
// The 0.70 m map opening sits between the lower door jamb (y = 2.80) and the
// wall at y = 3.50, so the lane centre is 3.125. That wall runs from x = -3.00
// to x = -0.70 and the planner footprint (0.70 m wide) is rejected as inscribed
// anywhere within 0.35 m of it, so the crossing drops to the open lane at
// y = 2.62 only after the hull has cleared the door plane at x = -3.00.
constexpr double center = 3.10;
constexpr double lane_y = 2.62;
constexpr double blend_x0 = -2.30;
constexpr double blend_x1 = -1.50;
constexpr double west_entry_x = -4.40;
constexpr double east_entry_x = -1.50;
constexpr double entry_xy_tol = 0.05, entry_yaw_tol = 0.07;
constexpr double body_half_width = 0.30;
constexpr double clearance_wait_s = 4.0;
using Pose = geometry_msgs::msg::PoseStamped;
using Grid = nav_msgs::msg::OccupancyGrid;

Pose at(double x, double y, bool eastbound)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = eastbound ? 1.0 : 0.0;
  p.pose.orientation.z = eastbound ? 0.0 : 1.0;
  return p;
}

double lane(double x)
{
  if (x <= blend_x0) {return center;}
  if (x >= blend_x1) {return lane_y;}
  const double t = (x - blend_x0) / (blend_x1 - blend_x0);
  return center + (lane_y - center) * t * t * (3.0 - 2.0 * t);
}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
}

double yaw_error(double a, double b)
{
  return std::abs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

double yaw_of(const Pose & p)
{
  return yaw(p.pose.orientation);
}

class WestDoor : public BT::StatefulActionNode
{
public:
  WestDoor(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")),
    check_(getInput<bool>("check_clearance").value())
  {
    if (check_) {
      // A dedicated observer node keeps the BT thread independent of the
      // bt_navigator executor: sharing callback groups across executors is
      // unsupported in rclcpp and silently deadlocks the tree.
      watcher_ = std::make_shared<rclcpp::Node>("s300_west_door_watch");
      global_sub_ = watcher_->create_subscription<Grid>(
        "global_costmap/costmap", rclcpp::QoS(1),
        [this](Grid::ConstSharedPtr msg) {global_ = msg;});
      executor_.add_node(watcher_);
    }
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Pose>("goal"), BT::InputPort<Pose>("entry"),
      BT::InputPort<bool>("check_clearance", false, "Check alignment and costmap"),
      BT::OutputPort<Pose>("entry_pose"), BT::OutputPort<nav_msgs::msg::Path>("door_path")};
  }

  BT::NodeStatus onStart() override
  {
    deadline_ = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<int>(clearance_wait_s * 1000));
    if (check_) {RCLCPP_INFO(node_->get_logger(), "West door clearance check started");}
    return onRunning();
  }

  void onHalted() override {}

  BT::NodeStatus onRunning() override
  {
    try {
      auto current = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero).transform;
      const auto & p = current.translation;
      if (!check_) {
        const auto goal = getInput<Pose>("goal");
        if (!goal || goal->header.frame_id != "map") {return BT::NodeStatus::FAILURE;}
        const auto & g = goal->pose.position;
        // Scope the gate to the two rooms served by this opening.
        const auto left = [](double x, double y) {return x < -3.45 && x > -9.1 && y > .45 && y < 4.45;};
        const auto right = [](double x, double y) {return x > -2.50 && x < 2.7 && y > .95 && y < 3.50;};
        const bool forward = left(p.x, p.y) && right(g.x, g.y);
        if (!forward && !(right(p.x, p.y) && left(g.x, g.y))) {return BT::NodeStatus::FAILURE;}
        setOutput("entry_pose",
          forward ? at(west_entry_x, center, true) : at(east_entry_x, lane_y, false));
        RCLCPP_INFO(node_->get_logger(), "West door fallback selected (%s)",
          forward ? "west to east" : "east to west");
        return BT::NodeStatus::SUCCESS;
      }
      const auto entry = getInput<Pose>("entry");
      if (!entry) {return BT::NodeStatus::FAILURE;}
      const bool forward = entry->pose.position.x < -3.0;
      const double dx = p.x - entry->pose.position.x;
      const double dy = p.y - entry->pose.position.y;
      const double dyaw = yaw_error(yaw(current.rotation), yaw_of(*entry));
      if (std::abs(dx) > entry_xy_tol || std::abs(dy) > entry_xy_tol || dyaw > entry_yaw_tol) {
        RCLCPP_WARN(node_->get_logger(),
          "West door entry alignment outside limits (dx %.3f dy %.3f dyaw %.3f)", dx, dy, dyaw);
        return BT::NodeStatus::FAILURE;
      }
      executor_.spin_some();
      const double far_x = forward ? east_entry_x : west_entry_x;
      if (!corridor_clear(p.x, far_x)) {
        if (std::chrono::steady_clock::now() < deadline_) {return BT::NodeStatus::RUNNING;}
        RCLCPP_WARN(node_->get_logger(), "West door blocked or costmap unavailable");
        return BT::NodeStatus::FAILURE;
      }
      nav_msgs::msg::Path path;
      path.header.frame_id = "map";
      path.header.stamp = node_->now();
      for (int i = 0; i <= 99; ++i) {
        const double t = i / 99.0;
        const double x = p.x + (far_x - p.x) * t;
        auto point = at(x, lane(x), forward);
        point.header = path.header;
        path.poses.push_back(point);
      }
      setOutput("door_path", path);
      RCLCPP_INFO(node_->get_logger(), "West door clear, following shaped path (%.2f m)",
        std::abs(far_x - p.x));
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "West door transform unavailable: %s", e.what());
      return BT::NodeStatus::FAILURE;
    }
  }

private:
  bool corridor_clear(double start_x, double far_x)
  {
    const auto & grid = global_;
    if (!grid || grid->header.frame_id != "map" || grid->info.resolution <= 0.0) {
      RCLCPP_WARN(node_->get_logger(), "West door map grid missing or invalid");
      return false;
    }
    const double age = (node_->now() - rclcpp::Time(grid->header.stamp)).seconds();
    if (age < -0.1 || age > 2.5) {
      RCLCPP_WARN(node_->get_logger(), "West door map grid age %.3f s", age);
      return false;
    }
    const auto & origin = grid->info.origin.position;
    const auto d = grid->info.resolution;
    const int width = static_cast<int>(grid->info.width);
    const int height = static_cast<int>(grid->info.height);
    const int n = static_cast<int>(std::ceil(std::abs(far_x - start_x) / d));
    for (int i = 0; i <= n; ++i) {
      const double x = start_x + (far_x - start_x) * i / n;
      const double y0 = lane(x);
      for (int j = -6; j <= 6; ++j) {
        const double y = y0 + j * body_half_width / 6.0;
        const int col = static_cast<int>(std::floor((x - origin.x) / d));
        const int row = static_cast<int>(std::floor((y - origin.y) / d));
        if (col < 0 || row < 0 || col >= width || row >= height) {return false;}
        const auto cost = grid->data[row * width + col];
        if (cost < 0 || cost >= 100) {
          RCLCPP_WARN(node_->get_logger(), "West door map cost %d at (%.3f, %.3f)",
            static_cast<int>(cost), x, y);
          return false;
        }
      }
    }
    return true;
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Node::SharedPtr watcher_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Grid>::SharedPtr global_sub_;
  Grid::ConstSharedPtr global_;
  bool check_;
  std::chrono::steady_clock::time_point deadline_{};
};
}
BT_REGISTER_NODES(factory) {factory.registerNodeType<WestDoor>("S300WestDoor");}
