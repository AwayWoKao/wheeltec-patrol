// Copyright 2026 <the port's authors>
//
// The interface below reproduces CBGL's ROS 1 interface (cbgl@master,
// cbgl/src/cbgl_node/cbgl.h and cbgl.cpp) in ROS 2. The algorithm is
// Alexandros Philotheou's, MIT licensed; see LICENSES.md.
//
// What the ROS 1 node did, and what this one does:
//
//   ROS 1 (cbgl.cpp)                        ROS 2 (here)
//   ------------------------------------    ------------------------------------
//   ros::Subscriber scan_topic_             subscription on scan_topic
//   ros::Subscriber map_topic_              subscription on map_topic
//   nh_.advertiseService(node + "/" +       std_srvs/Trigger service on
//     global_localisation_service_name_,      global_localisation_service_name
//     std_srvs::Empty)                        (Trigger rather than Empty: the
//                                             caller gets a reason on failure)
//   advertise<PoseWithCovarianceStamped>    publisher on output_pose_topic
//     (output_pose_topic_)
//   advertise<Duration>(.../execution_time) publisher on ~/execution_time
//   advertise<UInt64>(.../best_particle)    publisher on ~/best_particle
//   advertise<PoseArray>(.../                publisher on
//     particlecloud_top_k_caers)              ~/particlecloud_top_k_caers
//   tf::TransformListener for base<--laser  tf2_ros lookup of base<--laser
//   tf::TransformBroadcaster for            tf2_ros broadcast of
//     fixed<--odom                             fixed<--odom
//   ros::param / getParam                   declare_parameter / get_parameter
//
// The publishers CBGL only used for debugging (particlecloud_all,
// particlecloud_all_caers, world_scan, map_scan, and the PNG dump of the map)
// are not reproduced.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
/* CBGL is ROS 1 and publishes std_msgs/Duration for its execution time. ROS 2
 * has no std_msgs/Duration message - it was removed, and builtin_interfaces is
 * the replacement - so the type is changed here. std_msgs/UInt64 does exist and
 * is kept as it was. */
#include <builtin_interfaces/msg/duration.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "cbgl_ros2/cbgl_core.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace cbgl_ros2
{

/* How many finite returns a scan must carry before it is treated as a real
 * measurement. CBGL tests only the first range (cbgl.cpp:1762-1763), which this
 * robot's lidar defeats: its blind sector starts at angle_min, so ranges[0] is
 * inf on every scan. A real frame here carries ~483 of 1000; a frame that has
 * not been measured yet carries none. Deviation D11 in PORT-NOTES.md. */
static constexpr std::size_t kMinFiniteRanges = 16;

namespace
{

/*******************************************************************************
 * @brief Appends `value` to `out` as a JSON number.
 *
 * There is no JSON writer anywhere in this tree - offline_check.cpp carries a
 * parser and nothing else - and this payload is small, so it is written by hand
 * rather than by taking on a dependency for it.
 *
 * "%.6g" is more than enough for a pose in metres, an angle in degrees and a
 * CAER, and it never quotes the value. A non-finite double would come out as
 * `inf` or `nan`, which is not JSON at all, so it is written as `null` instead;
 * the core does not produce one - its worst case is
 * std::numeric_limits<double>::max(), which is finite - and a payload that
 * parses is worth more than one that does not.
 */
void append_json_number(std::string * out, double value)
{
  if (!std::isfinite(value))
  {
    out->append("null");
    return;
  }

  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.6g", value);
  out->append(buf);
}

}  // namespace

class CbglNode : public rclcpp::Node
{
public:
  CbglNode()
  : rclcpp::Node("cbgl_node")
  {
    read_params();

    /* ---- publishers (cbgl.cpp:50-88) ---------------------------------- */

    global_pose_publisher_ =
      this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(output_pose_topic_, 1);

    execution_time_publisher_ =
      this->create_publisher<builtin_interfaces::msg::Duration>("~/execution_time", 10);

    best_particle_publisher_ =
      this->create_publisher<std_msgs::msg::UInt64>("~/best_particle", 10);

    if (publish_pose_sets_)
    {
      top_caer_hypotheses_publisher_ =
        this->create_publisher<geometry_msgs::msg::PoseArray>(
          "~/particlecloud_top_k_caers", static_cast<size_t>(std::max(1, top_k_caers_)));
    }

    /* NEW in this port: the candidate report. Created unconditionally, unlike
     * the pose sets above: "how well separated was the winner" is part of the
     * answer, not a debugging aid. See README-port.md. */
    candidates_publisher_ =
      this->create_publisher<std_msgs::msg::String>(candidates_topic_, 10);

    /* ---- subscribers (cbgl.cpp:90-98) --------------------------------- */

    /* The map is latched by map_server, so a volatile subscription would only
     * ever see a map published after this node came up. */
    map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
      {
        map_callback(std::move(map));
      });

    /* A lidar driver usually publishes best_effort; a best_effort subscriber
     * matches both a best_effort and a reliable publisher. */
    rclcpp::QoS scan_qos(rclcpp::KeepLast(static_cast<std::size_t>(std::max(1, scan_qos_depth_))));
    if (scan_qos_reliability_ == "reliable")
      scan_qos.reliable();
    else
      scan_qos.best_effort();

    scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, scan_qos,
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
      {
        scan_callback(std::move(scan));
      });

    /* ---- service (cbgl.cpp:100-104) ----------------------------------- */

    global_localisation_service_ = this->create_service<std_srvs::srv::Trigger>(
      global_localisation_service_name_,
      std::bind(&CbglNode::start_signal_service, this,
        std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS());

    /* ---- tf (cbgl.cpp:86-93) ------------------------------------------ */

    if (tf_broadcast_)
    {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    RCLCPP_INFO(this->get_logger(), "[%s] Initialised.", pkg_name_.c_str());
    RCLCPP_INFO(this->get_logger(),
      "[%s] To execute global localization issue", pkg_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "  ros2 service call %s std_srvs/srv/Trigger",
      global_localisation_service_->get_service_name());
  }

private:
  /*****************************************************************************
   * @brief Parameters, with CBGL's own names and the defaults its YAML files
   * carry. cbgl.cpp:695-1120 (CBGL::initParams).
   */
  void read_params()
  {
    pkg_name_ = this->declare_parameter<std::string>("pkg_name", "CBGL");

    /* reference frames (params_cbgl.yaml:1-6) */
    fixed_frame_id_ = this->declare_parameter<std::string>("fixed_frame_id", "map");
    base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "base_footprint");
    odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "odom");
    /* CHANGED default: false. CBGL's own default is true, but on this robot AMCL
     * is the tracker that owns map -> odom, and two publishers of that transform
     * fight. CBGL's result is handed to AMCL through output_pose_topic
     * (/initialpose) instead, which is how this node is meant to be used here. */
    tf_broadcast_ = this->declare_parameter<bool>("tf_broadcast", false);

    /* topics (params_cbgl.yaml:8-13) */
    map_topic_ = this->declare_parameter<std::string>("map_topic", "/map");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    output_pose_topic_ = this->declare_parameter<std::string>("output_pose_topic", "/initialpose");

    /* NEW in this port: where the candidate report goes. A private name by
     * default, so it follows the node into whatever namespace it is launched
     * in. NOTE that in ROS 2 `~` expands to the node's fully qualified name,
     * not to the namespace root: this node is cbgl_node in no namespace, so
     * the default resolves to /cbgl_node/candidates. Set it to an absolute
     * name (e.g. /candidates) to publish it somewhere fixed. */
    candidates_topic_ =
      this->declare_parameter<std::string>("candidates_topic", "~/candidates");

    global_localisation_service_name_ =
      this->declare_parameter<std::string>("global_localisation_service_name",
        "global_localization");

    /* pose densities (params_cbgl.yaml:18-30) */
    /* CHANGED defaults: 30 and 64, not CBGL's 15 and 32. Measured on this
     * robot's real map and a real scan (see tools/README-port.md, section 3):
     * dl 15 / da 32 gave 0.71 m position error, but a 39 degree spread in yaw
     * across three repeat calls on the same node; dl 30 / da 64 gave 0.059 m,
     * at ~3.2 s instead of ~1.1 s. Global relocalisation is a rare, deliberate
     * operation, and there the accuracy is worth the two seconds. */
    params_.dl = this->declare_parameter<int>("dl", 30);
    params_.da = this->declare_parameter<int>("da", 64);
    params_.top_k_caers = this->declare_parameter<int>("top_k_caers", 10);
    top_k_caers_ = params_.top_k_caers;
    params_.publish_pose_sets = this->declare_parameter<bool>("publish_pose_sets", true);
    publish_pose_sets_ = params_.publish_pose_sets;

    /* scanning (params_cbgl.yaml:35-46) */
    params_.map_scan_method =
      this->declare_parameter<std::string>("map_scan_method", "ray_marching");
    params_.laser_z_orientation =
      this->declare_parameter<std::string>("laser_z_orientation", "upwards");
    params_.do_undersample_scan = this->declare_parameter<bool>("do_undersample_scan", true);
    params_.undersample_rate = this->declare_parameter<int>("undersample_rate", 1);

    /* which matcher (params_cbgl.yaml:48-54). do_icp needs csm, which this port
     * drops; asking for it is refused by the core rather than silently ignored.
     * do_fsm defaults to false here, unlike CBGL: measured on the target robot
     * the FSM refinement ruins an otherwise correct sift answer (see
     * params_cbgl.yaml and log_entry_2026-10-15_backend_evaluation.md). */
    params_.do_icp = this->declare_parameter<bool>("do_icp", false);
    params_.do_fsm = this->declare_parameter<bool>("do_fsm", false);

    /* FSM (params_fsm.yaml) */
    params_.num_iterations =
      static_cast<unsigned int>(this->declare_parameter<int>("num_iterations", 3));
    params_.xy_bound = this->declare_parameter<double>("xy_bound", 1.2);
    params_.t_bound = this->declare_parameter<double>("t_bound", 0.786);
    params_.max_counter =
      static_cast<unsigned int>(this->declare_parameter<int>("max_counter", 200));
    params_.min_magnification_size =
      static_cast<unsigned int>(this->declare_parameter<int>("min_magnification_size", 0));
    params_.max_magnification_size =
      static_cast<unsigned int>(this->declare_parameter<int>("max_magnification_size", 3));
    params_.max_recoveries =
      static_cast<unsigned int>(this->declare_parameter<int>("max_recoveries", 10));

    /* covariance of the published pose (cbgl.cpp:1020-1025) */
    initial_cov_xx_ = this->declare_parameter<double>("initial_cov_xx", 0.05);
    initial_cov_yy_ = this->declare_parameter<double>("initial_cov_yy", 0.05);
    initial_cov_aa_ = this->declare_parameter<double>("initial_cov_aa", 0.06854);

    /* what this port adds (see README-port.md) */
    params_.rng_seed = static_cast<unsigned long>(
      this->declare_parameter<int>("rng_seed", 0));
    params_.require_centred_coverage =
      this->declare_parameter<bool>("require_centred_coverage", true);
    params_.fov_centre_tolerance_rad =
      this->declare_parameter<double>("fov_centre_tolerance_rad", 0.01);
    params_.panoramic_tolerance_rad =
      this->declare_parameter<double>("panoramic_tolerance_rad", 0.01);
    params_.cluster_radius_m = this->declare_parameter<double>("cluster_radius_m", 0.5);
    params_.cluster_yaw_rad = this->declare_parameter<double>("cluster_yaw_rad", 0.5235987755982988);

    scan_qos_reliability_ =
      this->declare_parameter<std::string>("scan_qos_reliability", "best_effort");
    scan_qos_depth_ = this->declare_parameter<int>("scan_qos_depth", 1);

    if (params_.dl <= 0 || params_.da <= 0 || params_.top_k_caers <= 0)
      throw std::runtime_error("dl, da and top_k_caers must all be positive");
    if (params_.undersample_rate <= 0)
      throw std::runtime_error("undersample_rate must be positive");
  }

  /*****************************************************************************
   * @brief Stores the map. cbgl.cpp:1360-1393 (CBGL::mapCallback).
   */
  void map_callback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    Grid grid;
    grid.width = msg->info.width;
    grid.height = msg->info.height;
    grid.resolution = msg->info.resolution;
    grid.origin_x = msg->info.origin.position.x;
    grid.origin_y = msg->info.origin.position.y;
    grid.cells = msg->data;

    if (!grid.valid())
    {
      RCLCPP_ERROR(this->get_logger(), "[%s] map is not a valid occupancy grid",
        pkg_name_.c_str());
      return;
    }

    map_ = grid;
    received_map_ = true;
    RCLCPP_INFO(this->get_logger(), "[%s] Map received: %ux%u at %.4f m/cell, origin (%.3f, %.3f)",
      pkg_name_.c_str(), grid.width, grid.height, grid.resolution,
      grid.origin_x, grid.origin_y);
  }

  /*****************************************************************************
   * @brief Stores the scan, after refusing one this algorithm cannot use.
   * cbgl.cpp:1758-1830 (CBGL::scanCallback).
   *
   * CBGL's own guard is a `std::isfinite(scan_msg->ranges[0])` test for a
   * premature scan. That test assumes a panoramic sensor whose first beam is
   * valid; this robot's lidar has a blind rear sector that begins exactly at
   * angle_min, so its first range is inf on every scan and CBGL's test would
   * discard every measurement. The intent - "not a real measurement yet" - is
   * kept here, but it is decided from the whole scan instead of its first
   * element. Deviation D11 in PORT-NOTES.md.
   *
   * The guard added here is the one the algorithm needs and does not state: the
   * sift rotates a panoramic map scan about the sensor heading, so a measurement
   * whose declared coverage is not centred there cannot be matched, and
   * answering anyway would be answering wrongly.
   */
  void scan_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    /* premature scan (cbgl.cpp:1762-1763), widened as described above. A real
     * frame here carries ~483 finite returns out of 1000; a frame that has not
     * been measured yet carries none. */
    if (msg->ranges.empty())
      return;
    const std::size_t finite_ranges = static_cast<std::size_t>(std::count_if(
      msg->ranges.begin(), msg->ranges.end(),
      [](double range) { return std::isfinite(range); }));
    if (finite_ranges < kMinFiniteRanges)
      return;

    Scan scan;
    scan.ranges.assign(msg->ranges.begin(), msg->ranges.end());
    scan.angle_min = msg->angle_min;
    scan.angle_increment = msg->angle_increment;
    scan.range_min = msg->range_min;
    scan.range_max = msg->range_max;
    scan.angle_max = msg->angle_max;
    scan.frame_id = msg->header.frame_id;

    const ScanCheck check = check_scan(scan, params_);
    if (!check.ok)
    {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "[%s] refusing scan: %s", pkg_name_.c_str(), check.reason.c_str());
      scan_refusal_ = check.reason;
      have_scan_ = false;
      return;
    }

    scan_ = scan;
    have_scan_ = true;
    scan_refusal_.clear();

    if (tf_broadcast_)
      update_base_to_laser(msg->header.frame_id);
  }

  /*****************************************************************************
   * @brief Finds the transform between the laser frame and the base frame.
   * cbgl.cpp:594-623 (CBGL::getBaseToLaserTf).
   *
   * CBGL looks this up once, when the first scan arrives, and aborts the scan
   * if it is not there. This does the same, but re-looks-up on every scan so
   * that a robot that republishes its URDF does not have to be restarted.
   */
  void update_base_to_laser(const std::string & frame_id)
  {
    if (frame_id.empty())
      return;

    geometry_msgs::msg::TransformStamped ts;
    try
    {
      ts = tf_buffer_->lookupTransform(base_frame_id_, frame_id, tf2::TimePointZero);
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "[%s] could not get the transform from %s to %s: %s; assuming identity",
        pkg_name_.c_str(), base_frame_id_.c_str(), frame_id.c_str(), ex.what());
      return;
    }

    tf2::Quaternion q;
    tf2::fromMsg(ts.transform.rotation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    base_to_laser_x_ = ts.transform.translation.x;
    base_to_laser_y_ = ts.transform.translation.y;
    base_to_laser_yaw_ = yaw;
  }

  /*****************************************************************************
   * @brief Runs the search on the latest scan and map, and publishes the result.
   * cbgl.cpp:2190-2252 (CBGL::startSignalService) and :1496-1651
   * (CBGL::processPoseCloud).
   */
  void start_signal_service(
    const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (running_)
    {
      res->success = false;
      res->message = "already running";
      return;
    }

    if (!received_map_)
    {
      res->success = false;
      res->message = "map not received yet";
      RCLCPP_WARN(this->get_logger(), "[%s] map not received yet, returning ...",
        pkg_name_.c_str());
      return;
    }

    if (!have_scan_)
    {
      res->success = false;
      res->message = scan_refusal_.empty() ?
        "no usable scan received yet" : ("no usable scan: " + scan_refusal_);
      RCLCPP_WARN(this->get_logger(), "[%s] %s", pkg_name_.c_str(), res->message.c_str());
      return;
    }

    running_ = true;

    Params params = params_;
    params.base_to_laser_x = base_to_laser_x_;
    params.base_to_laser_y = base_to_laser_y_;
    params.base_to_laser_yaw = base_to_laser_yaw_;

    RCLCPP_INFO(this->get_logger(),
      "[%s] Initializing with uniform distribution over map", pkg_name_.c_str());

    const Result result = global_localize(map_, scan_, params, plans_.get());

    running_ = false;

    if (!result.success)
    {
      res->success = false;
      res->message = result.message;
      RCLCPP_ERROR(this->get_logger(), "[%s] %s", pkg_name_.c_str(), result.message.c_str());
      return;
    }

    /* publish execution time (cbgl.cpp:1401-1410, :1622). The message type is
     * builtin_interfaces/Duration rather than CBGL's std_msgs/Duration, which
     * does not exist in ROS 2. The shape differs by one level: ROS 1's
     * std_msgs/Duration wraps a duration in a `data` field, while ROS 2's
     * builtin_interfaces/Duration *is* the duration, so `data.` disappears. */
    builtin_interfaces::msg::Duration duration_msg;
    const double ms = result.elapsed_ms;
    duration_msg.sec = static_cast<int32_t>(ms / 1000.0);
    duration_msg.nanosec =
      static_cast<uint32_t>((ms - 1000.0 * duration_msg.sec) * 1e6);
    execution_time_publisher_->publish(duration_msg);

    /* publish the global pose (cbgl.cpp:1624-1635) */
    geometry_msgs::msg::PoseWithCovarianceStamped global_pose_wcs;
    global_pose_wcs.header.stamp = this->now();
    global_pose_wcs.header.frame_id = fixed_frame_id_;

    global_pose_wcs.pose.pose.position.x = result.x;
    global_pose_wcs.pose.pose.position.y = result.y;
    global_pose_wcs.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, result.yaw);
    q.normalize();
    global_pose_wcs.pose.pose.orientation = tf2::toMsg(q);

    global_pose_wcs.pose.covariance[0] = initial_cov_xx_;
    global_pose_wcs.pose.covariance[7] = initial_cov_yy_;
    global_pose_wcs.pose.covariance[35] = initial_cov_aa_;

    global_pose_publisher_->publish(global_pose_wcs);

    /* broadcast the pose as a transform (cbgl.cpp:1637-1639, :143-178) */
    if (tf_broadcast_)
      broadcast_global_pose_tf(global_pose_wcs);

    /* publish the index of the best particle (cbgl.cpp:1641-1647).
     *
     * CBGL published the winning hypothesis' index within the sifted set, or
     * -1 when the scan matcher had rejected it. This port re-sorts the sifted
     * set by final CAER before reporting, so the winner is always rank 0, and
     * CBGL's -1 is published as the largest uint64. */
    std_msgs::msg::UInt64 np_msg;
    np_msg.data = result.refined ? 0u : std::numeric_limits<uint64_t>::max();
    best_particle_publisher_->publish(np_msg);

    if (publish_pose_sets_ && top_caer_hypotheses_publisher_)
    {
      geometry_msgs::msg::PoseArray pa;
      pa.header = global_pose_wcs.header;
      for (const Candidate & c : result.candidates)
      {
        geometry_msgs::msg::Pose p;
        p.position.x = c.x_refined;
        p.position.y = c.y_refined;
        p.position.z = 0.0;
        tf2::Quaternion qc;
        qc.setRPY(0.0, 0.0, c.yaw_refined);
        qc.normalize();
        p.orientation = tf2::toMsg(qc);
        pa.poses.push_back(p);
      }
      top_caer_hypotheses_publisher_->publish(pa);
    }

    /* publish the candidate report (NEW in this port; see README-port.md).
     * One message per successful search, and only then: a failure has nothing
     * to report, and the Trigger response already carries the reason. */
    std_msgs::msg::String candidates_msg;
    candidates_msg.data = candidates_json(result);
    candidates_publisher_->publish(candidates_msg);

    RCLCPP_INFO(this->get_logger(),
      "[%s] Pose found: (%.3f, %.3f, %.3f deg) caer %.3f, %zu candidates in %zu clusters, "
      "%.0f ms (%zu hypotheses from %.1f m^2 of free space)",
      pkg_name_.c_str(), result.x, result.y, result.yaw * 180.0 / M_PI, result.caer,
      result.candidates.size(), result.clusters.size(), result.elapsed_ms,
      result.num_hypotheses, result.free_area_m2);

    res->success = true;
    /* Carry the numbers in the response too: a Trigger message is all a caller
     * gets back, and the pose alone does not say how well separated it was. The
     * ranked candidates themselves go out on candidates_topic. */
    char summary[256];
    std::snprintf(summary, sizeof(summary),
      "%s (x %.3f, y %.3f, yaw %.3f deg, caer %.3f, %zu candidates in %zu clusters, %.0f ms)",
      result.message.c_str(), result.x, result.y, result.yaw * 180.0 / M_PI,
      result.caer, result.candidates.size(), result.clusters.size(), result.elapsed_ms);
    res->message = summary;
  }

  /*****************************************************************************
   * @brief The payload of the candidates topic: the winning pose, and how well
   * separated it was from everything else the search found.
   *
   * NEW in this port; nothing in CBGL publishes anything like it. A Trigger
   * response can only carry one string, and the caller that has to decide
   * whether to trust the pose needs the runner-up scores as numbers, so they
   * go out as JSON on candidates_topic after every successful search.
   *
   * The keys, in order:
   *   ok          true. This message is only ever published on success, so it
   *               is a constant; it is there so that a consumer can tell a
   *               real report from a hand-made one.
   *   x, y        metres, in fixed_frame_id.
   *   yaw         degrees, as the log line and the Trigger response use.
   *   caer        the winner's final CAER.
   *   refined     whether the winner was corrected by the scan matcher rather
   *               than left where the sift found it.
   *   elapsed_ms  whole milliseconds for the search.
   *   hypotheses  dl * free area * da, i.e. how many poses were considered.
   *   candidates  every candidate the core returns, in the core's final ranking
   *               order, `rank` being the 0-based index in that order, so rank 0
   *               is the winner. Each carries the cluster it belongs to, its
   *               final pose and its final CAER.
   *   clusters    one entry per cluster the core reports, each with the pose and
   *               CAER of its *best member*. That member is found by taking the
   *               minimum caer_final inside the cluster rather than by copying
   *               the winner: comparing the best cluster's best_caer against the
   *               next cluster's is the whole point of this topic.
   *
   * A candidate's pose is its final (refined) pose - the pose its caer was
   * measured at, and the one ~/particlecloud_top_k_caers publishes. With
   * do_fsm false, which is what this port ships, refinement is the identity, so
   * those poses are the sift's and rank 0 is exactly the published pose.
   */
  std::string candidates_json(const Result & result) const
  {
    std::string json;
    json.reserve(512 + 128 * result.candidates.size());

    json += "{\"ok\":true";

    json += ",\"x\":"; append_json_number(&json, result.x);
    json += ",\"y\":"; append_json_number(&json, result.y);
    json += ",\"yaw\":"; append_json_number(&json, result.yaw * 180.0 / M_PI);
    json += ",\"caer\":"; append_json_number(&json, result.caer);
    json += ",\"refined\":"; json += result.refined ? "true" : "false";
    json += ",\"elapsed_ms\":";
    json += std::to_string(static_cast<long long>(std::llround(result.elapsed_ms)));
    json += ",\"hypotheses\":";
    json += std::to_string(static_cast<unsigned long long>(result.num_hypotheses));

    json += ",\"candidates\":[";
    for (std::size_t i = 0; i < result.candidates.size(); i++)
    {
      const Candidate & c = result.candidates[i];
      if (i > 0)
        json += ",";
      json += "{\"rank\":"; json += std::to_string(c.rank);
      json += ",\"cluster\":"; json += std::to_string(c.cluster);
      json += ",\"x\":"; append_json_number(&json, c.x_refined);
      json += ",\"y\":"; append_json_number(&json, c.y_refined);
      json += ",\"yaw\":"; append_json_number(&json, c.yaw_refined * 180.0 / M_PI);
      json += ",\"caer\":"; append_json_number(&json, c.caer_final);
      json += "}";
    }
    json += "]";

    json += ",\"clusters\":[";
    bool first = true;
    for (const Cluster & cl : result.clusters)
    {
      /* This cluster's best member, by final CAER. */
      const Candidate * best = nullptr;
      for (const Candidate & c : result.candidates)
      {
        if (c.cluster != cl.id)
          continue;
        if (best == nullptr || c.caer_final < best->caer_final)
          best = &c;
      }

      /* cluster() only reports clusters it found members for, so this cannot
       * happen; skipping rather than dereferencing keeps it that way. */
      if (best == nullptr)
        continue;

      if (!first)
        json += ",";
      first = false;

      json += "{\"id\":"; json += std::to_string(cl.id);
      json += ",\"size\":"; json += std::to_string(cl.size);
      json += ",\"x\":"; append_json_number(&json, best->x_refined);
      json += ",\"y\":"; append_json_number(&json, best->y_refined);
      json += ",\"yaw\":"; append_json_number(&json, best->yaw_refined * 180.0 / M_PI);
      json += ",\"best_caer\":"; append_json_number(&json, best->caer_final);
      json += "}";
    }
    json += "]}";

    return json;
  }

  /*****************************************************************************
   * @brief Broadcasts the estimated pose as the fixed <-- odom transform.
   * cbgl.cpp:143-178 (CBGL::broadcast_global_pose_tf).
   *
   *   (base --> fixed) = (base --> odom) x (odom --> fixed)
   *   therefore
   *   (odom --> fixed) = (odom --> base) x (base --> fixed)
   */
  void broadcast_global_pose_tf(
    const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
  {
    tf2::Transform odom_to_base;
    try
    {
      const geometry_msgs::msg::TransformStamped ts =
        tf_buffer_->lookupTransform(base_frame_id_, odom_frame_id_, tf2::TimePointZero);
      tf2::fromMsg(ts.transform, odom_to_base);
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN(this->get_logger(),
        "[%s] could not get the transform from %s to %s: %s",
        pkg_name_.c_str(), odom_frame_id_.c_str(), base_frame_id_.c_str(), ex.what());
      return;
    }

    tf2::Transform base_to_fixed;
    tf2::fromMsg(pose.pose.pose, base_to_fixed);

    const tf2::Transform odom_to_fixed = base_to_fixed * odom_to_base;

    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp = this->now();
    ts.header.frame_id = fixed_frame_id_;
    ts.child_frame_id = odom_frame_id_;
    ts.transform = tf2::toMsg(odom_to_fixed);
    tf_broadcaster_->sendTransform(ts);
  }

  /* ---- parameters ------------------------------------------------------- */

  std::string pkg_name_;
  std::string fixed_frame_id_;
  std::string base_frame_id_;
  std::string odom_frame_id_;
  bool tf_broadcast_ = false;

  std::string map_topic_;
  std::string scan_topic_;
  std::string output_pose_topic_;
  std::string candidates_topic_;
  std::string global_localisation_service_name_;

  Params params_;
  int top_k_caers_ = 10;
  bool publish_pose_sets_ = true;

  double initial_cov_xx_ = 0.05;
  double initial_cov_yy_ = 0.05;
  double initial_cov_aa_ = 0.06854;

  std::string scan_qos_reliability_;
  int scan_qos_depth_ = 1;

  double base_to_laser_x_ = 0.0;
  double base_to_laser_y_ = 0.0;
  double base_to_laser_yaw_ = 0.0;

  /* ---- state ------------------------------------------------------------ */

  std::mutex mutex_;
  bool received_map_ = false;
  bool have_scan_ = false;
  bool running_ = false;

  Grid map_;
  Scan scan_;
  std::string scan_refusal_;

  /* cbgl.cpp caches the FFTW plans once, for the first scan's ray count; the
   * same object is reused for every later call. */
  std::unique_ptr<FftwPlans> plans_ = std::make_unique<FftwPlans>();

  /* ---- ROS entities ----------------------------------------------------- */

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr global_localisation_service_;

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    global_pose_publisher_;
  rclcpp::Publisher<builtin_interfaces::msg::Duration>::SharedPtr execution_time_publisher_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr best_particle_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr top_caer_hypotheses_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr candidates_publisher_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace cbgl_ros2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  /* One thread: a search can take tens of seconds, and CBGL's own guard
   * (cbgl.cpp:2195-2196) is there to stop a second call from starting while the
   * first runs. A single-threaded executor makes that structural. */
  auto node = std::make_shared<cbgl_ros2::CbglNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
