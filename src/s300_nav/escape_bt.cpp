#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"

namespace
{
using namespace std::chrono_literals;
using BackUp = nav2_msgs::action::BackUp;
using DriveOnHeading = nav2_msgs::action::DriveOnHeading;
using Spin = nav2_msgs::action::Spin;
using FollowPath = nav2_msgs::action::FollowPath;
using ClearCostmap = nav2_msgs::srv::ClearEntireCostmap;
using Grid = nav_msgs::msg::OccupancyGrid;

// Escape sequence for a robot wedged against an obstacle.
//   1. clear the global costmap (drop stale marks from the stuck pose)
//   2. blind-back in small steps; the instant /stall_event fires the backup is
//      cancelled and nothing else moves backwards
//   3. if anything was hit, nudge forward a few cm to release the contact
//   4. spin only when the lethal cells around the hull allow it (otherwise the
//      spin would drive the tail into the obstacle that was just hit)
//   5. hand control back; the pipeline replans at 1 Hz with what the lidar now
//      sees
// Threading: the stalled_ flag is only written from callbacks pumped by
// executor_ inside run_action(), i.e. always from the BT tick thread, so no
// lock is needed there.  Goal handles can also be touched from onHalted() on
// another thread, hence the mutex + halt flag.
class Escape : public BT::StatefulActionNode
{
public:
  Escape(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {
    static std::atomic<int> seq{0};
    node_ = std::make_shared<rclcpp::Node>("s300_escape_bt_" + std::to_string(seq++));
    executor_.add_node(node_);
    stall_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "stall_event", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data) {stalled_.store(true);}
      });
    costmap_sub_ = node_->create_subscription<Grid>(
      "global_costmap/costmap", rclcpp::QoS(1),
      [this](Grid::ConstSharedPtr msg) {grid_ = msg;});
    back_up_cli_ = rclcpp_action::create_client<BackUp>(node_, "backup");
    forward_cli_ = rclcpp_action::create_client<DriveOnHeading>(node_, "drive_on_heading");
    spin_cli_ = rclcpp_action::create_client<Spin>(node_, "spin");
    follow_cli_ = rclcpp_action::create_client<FollowPath>(node_, "follow_path");
    clear_cli_ = node_->create_client<ClearCostmap>(
      "global_costmap/clear_entirely_global_costmap");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("backup_dist", 0.40, "Total blind-back distance (m)"),
      BT::InputPort<double>("backup_speed", 0.12, "Backup speed (m/s)"),
      BT::InputPort<double>("step", 0.06, "First backup step (m)"),
      BT::InputPort<double>("step_growth", 0.04, "Extra step per repeat (m)"),
      BT::InputPort<double>("max_step", 0.14, "Step ceiling (m)"),
      BT::InputPort<double>("forward_dist", 0.08, "Recovery forward nudge (m)"),
      BT::InputPort<double>("forward_speed", 0.08, "Forward nudge speed (m/s)"),
      BT::InputPort<double>("spin_angle", 1.57, "Post-escape spin (rad)"),
      BT::InputPort<double>("spin_clearance", 0.50, "Free radius needed to spin (m)"),
      BT::InputPort<double>("staging_dist", 1.20, "Preferred retreat distance (m)"),
      BT::InputPort<double>("staging_max_cost", 200.0, "Max footprint cost at staging pose"),
      BT::InputPort<double>("staging_speed", 0.15, "Retreat speed (m/s)"),
      BT::InputPort<double>("timeout", 60.0, "Whole escape timeout (s)")};
  }

  BT::NodeStatus onStart() override
  {
    backup_dist_ = getInput<double>("backup_dist").value();
    backup_speed_ = getInput<double>("backup_speed").value();
    base_step_ = getInput<double>("step").value();
    step_growth_ = getInput<double>("step_growth").value();
    max_step_ = getInput<double>("max_step").value();
    forward_dist_ = getInput<double>("forward_dist").value();
    forward_speed_ = getInput<double>("forward_speed").value();
    spin_angle_ = getInput<double>("spin_angle").value();
    spin_clearance_ = getInput<double>("spin_clearance").value();
    timeout_ = getInput<double>("timeout").value();
    deadline_ = node_->now() + rclcpp::Duration::from_seconds(timeout_);
    step_ = std::min(max_step_, base_step_ + step_growth_ * attempt_);
    ++attempt_;
    phase_ = Phase::Init;
    contacted_.store(false);
    halt_.store(false);
    backed_ = 0.0;
    RCLCPP_INFO(node_->get_logger(),
      "escape #%d: backup %.2f m at %.2f m/s, step %.2f, forward %.2f",
      attempt_, backup_dist_, backup_speed_, step_, forward_dist_);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    halt_.store(true);
    std::lock_guard<std::mutex> lock(mutex_);
    if (back_handle_ && back_up_cli_) {back_up_cli_->async_cancel_goal(back_handle_);}
    if (fwd_handle_ && forward_cli_) {forward_cli_->async_cancel_goal(fwd_handle_);}
    if (spin_handle_ && spin_cli_) {spin_cli_->async_cancel_goal(spin_handle_);}
  }

  BT::NodeStatus onRunning() override
  {
    if (halt_.load() || node_->now() > deadline_) {
      if (!halt_.load()) {RCLCPP_WARN(node_->get_logger(), "escape timeout");}
      return BT::NodeStatus::FAILURE;
    }
    switch (phase_) {
      case Phase::Init:
        clear_global();
        phase_ = Phase::Backup;
        return BT::NodeStatus::RUNNING;
      case Phase::Backup: {
          if (backed_ >= backup_dist_ - 1e-3) {
            RCLCPP_INFO(node_->get_logger(), "escape backed %.2f m, no contact", backed_);
            phase_ = Phase::Spin;
            return BT::NodeStatus::RUNNING;
          }
          const double todo = std::min(step_, backup_dist_ - backed_);
          stalled_.store(false);
          const bool ok = do_backup(todo);
          backed_ += todo;
          if (contacted_.load()) {
            RCLCPP_INFO(node_->get_logger(),
              "escape contact after %.2f m of backing, nudging forward %.2f m",
              backed_, forward_dist_);
            phase_ = Phase::Forward;
          } else if (!ok) {
            RCLCPP_WARN(node_->get_logger(), "escape backup step not confirmed");
            phase_ = Phase::Spin;
          }
          return BT::NodeStatus::RUNNING;
        }
      case Phase::Forward:
        if (!do_forward(forward_dist_)) {
          RCLCPP_WARN(node_->get_logger(), "escape forward nudge failed");
        }
        phase_ = Phase::Spin;
        return BT::NodeStatus::RUNNING;
      case Phase::Spin: {
          if (spin_angle_ <= 0.01) {
            RCLCPP_INFO(node_->get_logger(), "escape: spin disabled");
          } else {
          const double free = lethal_distance();
          if (free < spin_clearance_) {
            RCLCPP_WARN(node_->get_logger(),
              "escape skips spin: lethal cell %.2f m away (< %.2f)", free, spin_clearance_);
          } else if (!do_spin(spin_angle_)) {
            RCLCPP_WARN(node_->get_logger(), "escape spin failed");
          }
          }
          RCLCPP_INFO(node_->get_logger(),
            "escape done: backed %.2f m, contact %s; replanning",
            backed_, contacted_.load() ? "yes" : "no");
          if (getInput<double>("staging_dist").value() > 0.01) {stage_to_open_space();}
          return BT::NodeStatus::SUCCESS;
        }
      default:
        return BT::NodeStatus::FAILURE;
    }
  }

private:
  enum class Phase {Init, Backup, Forward, Spin};

  void clear_global()
  {
    if (!clear_cli_->service_is_ready() && !clear_cli_->wait_for_service(1s)) {
      RCLCPP_WARN(node_->get_logger(), "escape: clear service unavailable");
      return;
    }
    auto req = std::make_shared<ClearCostmap::Request>();
    auto fut = clear_cli_->async_send_request(req);
    const auto until = node_->now() + rclcpp::Duration::from_seconds(1.0);
    while (fut.wait_for(0s) != std::future_status::ready && node_->now() < until) {
      executor_.spin_some(20ms);
    }
    RCLCPP_INFO(node_->get_logger(), "escape: global costmap cleared");
  }

  // Distance from the hull centre to the nearest lethal cell, capped at 1.0 m.
  double lethal_distance()
  {
    executor_.spin_some(50ms);
    if (!grid_ || grid_->info.resolution <= 0.0) {return 0.0;}
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "escape: no map pose (%s)", e.what());
      return 0.0;
    }
    const double px = tf.transform.translation.x, py = tf.transform.translation.y;
    const auto & origin = grid_->info.origin.position;
    const double d = grid_->info.resolution;
    const int width = static_cast<int>(grid_->info.width);
    const int height = static_cast<int>(grid_->info.height);
    double best = 1.0;
    const int span = static_cast<int>(std::ceil(1.0 / d));
    const int c0 = static_cast<int>(std::floor((px - origin.x) / d));
    const int r0 = static_cast<int>(std::floor((py - origin.y) / d));
    for (int dr = -span; dr <= span; ++dr) {
      for (int dc = -span; dc <= span; ++dc) {
        const int col = c0 + dc, row = r0 + dr;
        if (col < 0 || row < 0 || col >= width || row >= height) {continue;}
        if (grid_->data[row * width + col] < 100) {continue;}
        const double dist = std::hypot(dc * d, dr * d);
        best = std::min(best, dist);
      }
    }
    return best;
  }

  template<typename ActionT>
  bool run_action(
    typename rclcpp_action::Client<ActionT>::SharedPtr client,
    const typename ActionT::Goal & goal,
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr * out,
    double allowance_s)
  {
    if (!client->wait_for_action_server(2s)) {return false;}
    auto send_future = client->async_send_goal(goal);
    const auto sent = node_->now() + rclcpp::Duration::from_seconds(2.0);
    while (send_future.wait_for(0s) != std::future_status::ready && node_->now() < sent) {
      if (halt_.load()) {return false;}
      executor_.spin_some(20ms);
    }
    if (send_future.wait_for(0s) != std::future_status::ready) {return false;}
    auto handle = send_future.get();
    if (!handle) {return false;}
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *out = handle;
    }
    auto result_future = client->async_get_result(handle);
    const auto until = node_->now() + rclcpp::Duration::from_seconds(allowance_s);
    while (rclcpp::ok()) {
      executor_.spin_some(20ms);
      if (result_future.wait_for(0s) == std::future_status::ready) {return true;}
      if (halt_.load()) {
        client->async_cancel_goal(handle);
        return false;
      }
      if (stalled_.load() && node_->now() < until) {
        contacted_.store(true);
        stalled_.store(false);
        client->async_cancel_goal(handle);
        for (int i = 0; i < 25; ++i) {executor_.spin_some(20ms);}
        return true;
      }
      if (node_->now() > until) {
        client->async_cancel_goal(handle);
        for (int i = 0; i < 25; ++i) {executor_.spin_some(20ms);}
        return false;
      }
    }
    return false;
  }

  // Retreat to the nearest pose whose whole footprint is out of the inflated
  // band, so the normal pipeline can replan from open space. Uses EscapeFlow
  // (RPP) on a straight path: DWB refuses to move from a high-cost pocket.
  bool stage_to_open_space()
  {
    const double max_cost = getInput<double>("staging_max_cost").value();
    const double speed = getInput<double>("staging_speed").value();
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "staging: no map pose (%s)", e.what());
      return false;
    }
    const double x0 = tf.transform.translation.x;
    const double y0 = tf.transform.translation.y;
    const double yaw0 = std::atan2(
      2.0 * (tf.transform.rotation.w * tf.transform.rotation.z),
      1.0 - 2.0 * tf.transform.rotation.z * tf.transform.rotation.z);
    const double want = getInput<double>("staging_dist").value();
    const double dists[3] = {want, want * 0.7, want * 1.4};
    double best_cost = 1e9, bx = 0.0, by = 0.0;
    bool found = false;
    for (int k = 0; k < 3; ++k) {
      for (int i = 0; i < 12; ++i) {
        const double ang = yaw0 + i * M_PI / 6.0;
        const double cx = x0 + dists[k] * std::cos(ang);
        const double cy = y0 + dists[k] * std::sin(ang);
        const double c = footprint_cost(cx, cy, ang);
        if (c > max_cost || !line_clear(x0, y0, cx, cy)) {continue;}
        if (c < best_cost) {best_cost = c; bx = cx; by = cy; found = true;}
      }
      if (found) {break;}
    }
    if (!found) {
      RCLCPP_WARN(node_->get_logger(), "staging: no free pose within %.1f m", want * 1.4);
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "staging: retreating to (%.2f, %.2f), cost %.0f", bx, by, best_cost);
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = node_->now();
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = x0 + (bx - x0) * i / 20.0;
      p.pose.position.y = y0 + (by - y0) * i / 20.0;
      p.pose.orientation = tf.transform.rotation;
      path.poses.push_back(p);
    }
    FollowPath::Goal goal;
    goal.path = path;
    goal.controller_id = "EscapeFlow";
    goal.goal_checker_id = "general_goal_checker";
    const bool ok = run_action<FollowPath>(follow_cli_, goal, &follow_handle_, 20.0);
    RCLCPP_INFO(node_->get_logger(), "staging: %s", ok ? "done" : "failed");
    return ok;
  }

  int cost_at(double x, double y)
  {
    if (!grid_ || grid_->info.resolution <= 0.0) {return 0;}
    const auto & o = grid_->info.origin.position;
    const double d = grid_->info.resolution;
    const int col = static_cast<int>(std::floor((x - o.x) / d));
    const int row = static_cast<int>(std::floor((y - o.y) / d));
    if (col < 0 || row < 0 || col >= static_cast<int>(grid_->info.width) ||
      row >= static_cast<int>(grid_->info.height)) {return 1000;}
    return grid_->data[row * grid_->info.width + col];
  }

  double footprint_cost(double x, double y, double yaw)
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    double mx = 0.0;
    for (int i = -4; i <= 4; ++i) {
      for (int j = -3; j <= 3; ++j) {
        const double dx = i * 0.10, dy = j * 0.10;
        mx = std::max(mx, static_cast<double>(cost_at(x + c * dx - s * dy, y + s * dx + c * dy)));
      }
    }
    return mx;
  }

  bool line_clear(double x0, double y0, double x1, double y1)
  {
    const double len = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(2, static_cast<int>(len / 0.05));
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      if (cost_at(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) >= 100) {return false;}
    }
    return true;
  }

  bool do_backup(double dist)
  {
    BackUp::Goal goal;
    goal.target.x = -std::abs(dist);
    goal.speed = static_cast<float>(backup_speed_);
    goal.time_allowance = rclcpp::Duration::from_seconds(4.0);
    return run_action<BackUp>(back_up_cli_, goal, &back_handle_, 4.0);
  }

  bool do_forward(double dist)
  {
    DriveOnHeading::Goal goal;
    goal.target.x = std::abs(dist);
    goal.speed = static_cast<float>(forward_speed_);
    goal.time_allowance = rclcpp::Duration::from_seconds(4.0);
    return run_action<DriveOnHeading>(forward_cli_, goal, &fwd_handle_, 4.0);
  }

  bool do_spin(double angle)
  {
    Spin::Goal goal;
    goal.target_yaw = static_cast<float>(angle);
    goal.time_allowance = rclcpp::Duration::from_seconds(8.0);
    return run_action<Spin>(spin_cli_, goal, &spin_handle_, 8.0);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stall_sub_;
  rclcpp::Subscription<Grid>::SharedPtr costmap_sub_;
  rclcpp_action::Client<BackUp>::SharedPtr back_up_cli_;
  rclcpp_action::Client<DriveOnHeading>::SharedPtr forward_cli_;
  rclcpp_action::Client<Spin>::SharedPtr spin_cli_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_cli_;
  rclcpp_action::ClientGoalHandle<FollowPath>::SharedPtr follow_handle_;
  rclcpp::Client<ClearCostmap>::SharedPtr clear_cli_;
  rclcpp_action::ClientGoalHandle<BackUp>::SharedPtr back_handle_;
  rclcpp_action::ClientGoalHandle<DriveOnHeading>::SharedPtr fwd_handle_;
  rclcpp_action::ClientGoalHandle<Spin>::SharedPtr spin_handle_;
  Grid::ConstSharedPtr grid_;
  std::mutex mutex_;
  Phase phase_{Phase::Init};
  rclcpp::Time deadline_{0, 0, RCL_ROS_TIME};
  double backup_dist_{0.4}, backup_speed_{0.12}, base_step_{0.06}, step_growth_{0.04};
  double max_step_{0.14}, forward_dist_{0.08}, forward_speed_{0.08};
  double spin_angle_{1.57}, spin_clearance_{0.5}, timeout_{60.0};
  double step_{0.06}, backed_{0.0};
  int attempt_{0};
  std::atomic<bool> contacted_{false};
  std::atomic<bool> stalled_{false};
  std::atomic<bool> halt_{false};
};

// Turns "commanded to move but physically frozen" into a FollowPath failure so
// the escape branch runs in seconds instead of waiting for the 30 s checker.
class StallGuard : public BT::ControlNode
{
public:
  StallGuard(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config)
  {
    static std::atomic<int> seq{0};
    node_ = std::make_shared<rclcpp::Node>("s300_stall_guard_" + std::to_string(seq++));
    executor_.add_node(node_);
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::QoS(20),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        last_x_ = msg->pose.pose.position.x;
        last_y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        last_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        actual_v_ = msg->twist.twist.linear.x;
        have_odom_ = true;
      });
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(20),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {cmd_x_ = msg->linear.x;});
    monitor_sub_ = node_->create_subscription<nav2_msgs::msg::CollisionMonitorState>(
      "collision_monitor_state", rclcpp::QoS(10),
      [this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr msg) {
        monitor_stop_ = msg->action_type == 0;
      });
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("window", 1.5, "Observation window (s)"),
      BT::InputPort<double>("min_move", 0.02, "Translation below this = frozen (m)"),
      BT::InputPort<double>("min_turn", 0.03, "Yaw change below this = frozen (rad)"),
      BT::InputPort<int>("strikes", 2, "Consecutive windows before failing")};
  }

  BT::NodeStatus tick() override
  {
    if (children_nodes_.size() != 1) {
      throw BT::RuntimeError("S300StallGuard expects exactly one child");
    }
    const auto st = children_nodes_[0]->executeTick();
    if (st != BT::NodeStatus::RUNNING) {
      resetChildren();
      strikes_now_ = 0;
      return st;
    }
    if (frozen()) {
      if (++strikes_now_ >= getInput<int>("strikes").value()) {
        RCLCPP_WARN(node_->get_logger(), "stall guard tripped, aborting FollowPath");
        strikes_now_ = 0;
        haltChild(0);
        return BT::NodeStatus::FAILURE;
      }
    } else {
      strikes_now_ = 0;
    }
    return BT::NodeStatus::RUNNING;
  }

private:
  bool frozen()
  {
    executor_.spin_some(0ms);
    if (!have_odom_) {return false;}
    const double window = getInput<double>("window").value();
    if (monitor_stop_) {strikes_now_ = 0; anchor_valid_ = false; return false;}
    const auto now = node_->now();
    if (!anchor_valid_) {
      anchor_x_ = last_x_; anchor_y_ = last_y_; anchor_yaw_ = last_yaw_;
      anchor_time_ = now; anchor_valid_ = true;
      return false;
    }
    if ((now - anchor_time_).seconds() < window) {return false;}
    const double moved = std::hypot(last_x_ - anchor_x_, last_y_ - anchor_y_);
    const double turned = std::abs(std::atan2(
      std::sin(last_yaw_ - anchor_yaw_), std::cos(last_yaw_ - anchor_yaw_)));
    anchor_x_ = last_x_; anchor_y_ = last_y_; anchor_yaw_ = last_yaw_;
    anchor_time_ = now;
    const bool still = moved < getInput<double>("min_move").value() &&
      turned < getInput<double>("min_turn").value();
    RCLCPP_INFO(node_->get_logger(), "stall window: moved %.3f m turned %.3f rad -> %s",
      moved, turned, still ? "STALLED" : "moving");
    return still;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr monitor_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  double cmd_x_{0.0}, actual_v_{0.0}, peak_cmd_{0.0}, peak_v_{0.0};
  double last_x_{0}, last_y_{0}, last_yaw_{0};
  double anchor_x_{0}, anchor_y_{0}, anchor_yaw_{0};
  rclcpp::Time anchor_time_{0, 0, RCL_ROS_TIME};
  bool have_odom_{false}, anchor_valid_{false}, monitor_stop_{false};
  int strikes_now_{0};
};

}  // namespace

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<Escape>("S300Escape");
  factory.registerNodeType<StallGuard>("S300StallGuard");
}
