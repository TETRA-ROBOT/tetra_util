// 3D SLAM(Cartographer 3D, LIO-SAM)이 낸 map→odom 으로 2D 라이다 스캔을 쌓아 /map 을 낸다.
// 관제는 2D 매핑과 같은 /map 을 보여 주고 지도로 저장하며, 저장한 지도로는 예전처럼 AMCL 2D 주행을 한다.
// 계산은 LogOddsGrid·isPoseJump(순수 함수)에 있고 여기는 ROS 연결만 한다.
// SLAM 이 발산해 자세가 튀면 그 스캔은 버리고(max_pose_jump), 지도 한 변은 max_map_size 를 넘기지 않는다 (메모리 바닥 방지).
// 루프 클로저로 SLAM 이 지난 자세를 고쳐도 이미 그린 칸은 다시 그리지 않는다 (지금 구조의 한계).
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tetra_grid_mapper/log_odds_grid.hpp"
#include "tetra_grid_mapper/pose_jump.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace tetra_grid_mapper
{

class GridMapperNode : public rclcpp::Node
{
public:
  GridMapperNode()
  : Node("grid_mapper"), grid_(readGridParams())
  {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    // 로봇 자세(움직였는지, 튀었는지)는 base_frame 으로 본다. 라이다가 중심에서 떨어져 있으면 제자리 회전에도 스캔 프레임이 움직인다
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    // 루프 클로저 보정(보통 1 m 안)은 받고, 그보다 크게 한 주기에 튀면 발산으로 본다
    jump_limits_.max_jump = declare_parameter<double>("max_pose_jump", 1.0);
    jump_limits_.max_speed = declare_parameter<double>("max_pose_speed", 2.0);
    jump_limits_.max_yaw_jump = declare_parameter<double>("max_yaw_jump", 0.5);
    jump_limits_.max_yaw_rate = declare_parameter<double>("max_yaw_rate", 2.0);
    max_range_ = declare_parameter<double>("max_range", 12.0);
    // 빔이 돌아오지 않은(inf·최대 거리) 방향은 이만큼만 빈 곳으로 본다. 끝까지 비우면 유리·먼 벽 앞이 과하게 비워진다
    no_return_clear_ = declare_parameter<double>("no_return_clear", 3.0);
    // H·MH 의 /scan_merge 는 한 장에 약 6천 빔이다. 0.05 m 칸에는 두 빔에 하나면 충분하다
    beam_step_ = std::max<int64_t>(1, declare_parameter<int64_t>("beam_step", 2));
    // 서 있는 동안 같은 스캔을 계속 쌓으면 지나간 사람 자국이 굳는다. 움직였거나 이 시간이 지났을 때만 넣는다
    min_insert_period_ = declare_parameter<double>("min_insert_period", 0.2);
    idle_insert_period_ = declare_parameter<double>("idle_insert_period", 2.0);
    min_travel_ = declare_parameter<double>("min_travel", 0.05);
    min_turn_ = declare_parameter<double>("min_turn", 0.035);
    const double publish_period = declare_parameter<double>("publish_period", 1.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    // map_server·slam_toolbox 와 같이 래치한다. 늦게 붙은 관제도 마지막 지도를 받는다
    map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "map", rclcpp::QoS(1).transient_local().reliable());
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {onScan(*scan);});
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period), [this]() {publishMap();});
    RCLCPP_INFO(get_logger(), "grid mapper: %s in %s", scan_topic_.c_str(), map_frame_.c_str());
  }

private:
  GridParams readGridParams()
  {
    GridParams params;
    params.resolution = declare_parameter<double>("resolution", 0.05);
    params.max_extent = declare_parameter<double>("max_map_size", 300.0);
    return params;
  }

  bool shouldInsert(const Pose2 & robot, const rclcpp::Time & stamp)
  {
    const double x = robot.x;
    const double y = robot.y;
    const double yaw = robot.yaw;
    if (has_last_insert_) {
      const double elapsed = (stamp - last_insert_stamp_).seconds();
      if (elapsed < min_insert_period_) {return false;}
      const double travel = std::hypot(x - last_x_, y - last_y_);
      const double turn = std::abs(std::remainder(yaw - last_yaw_, 2.0 * M_PI));
      if (travel < min_travel_ && turn < min_turn_ && elapsed < idle_insert_period_) {return false;}
    }
    has_last_insert_ = true;
    last_insert_stamp_ = stamp;
    last_x_ = x;
    last_y_ = y;
    last_yaw_ = yaw;
    return true;
  }

  static double yawOf(const geometry_msgs::msg::TransformStamped & transform)
  {
    const auto & q = transform.transform.rotation;
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
    return yaw;
  }

  static Pose2 pose2Of(const geometry_msgs::msg::TransformStamped & transform)
  {
    return {transform.transform.translation.x, transform.transform.translation.y, yawOf(transform)};
  }

  // SLAM 자세가 이웃한 스캔보다 터무니없이 멀리 튀었으면 true. 기준은 매 스캔 옮긴다: 루프 클로저처럼 한 번 옮겨 간 뒤로는 받는다
  bool poseJumped(const Pose2 & robot, const rclcpp::Time & stamp)
  {
    const bool jumped = has_last_pose_ && isPoseJump(last_pose_, robot, (stamp - last_pose_stamp_).seconds(), jump_limits_);
    if (jumped) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "SLAM pose jumped from (%.2f, %.2f) to (%.2f, %.2f) in %.2f s; scan skipped",
        last_pose_.x, last_pose_.y, robot.x, robot.y, (stamp - last_pose_stamp_).seconds());
    }
    has_last_pose_ = true;
    last_pose_ = robot;
    last_pose_stamp_ = stamp;
    return jumped;
  }

  void onScan(const sensor_msgs::msg::LaserScan & scan)
  {
    geometry_msgs::msg::TransformStamped sensor;
    geometry_msgs::msg::TransformStamped base;
    try {
      // 스캔 시각의 자세를 쓴다. SLAM 이 map→odom 을 늦게 내면 잠깐 기다리고, 그래도 없으면 이 스캔은 버린다
      sensor = tf_buffer_->lookupTransform(
        map_frame_, scan.header.frame_id, scan.header.stamp, rclcpp::Duration::from_seconds(0.1));
      base = tf_buffer_->lookupTransform(map_frame_, base_frame_, scan.header.stamp);
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no %s pose for scan: %s", map_frame_.c_str(), error.what());
      return;
    }
    const Pose2 robot = pose2Of(base);
    if (poseJumped(robot, scan.header.stamp) || !shouldInsert(robot, scan.header.stamp)) {return;}
    const double ox = sensor.transform.translation.x;
    const double oy = sensor.transform.translation.y;
    const double yaw = yawOf(sensor);
    const double range_limit = std::min<double>(max_range_, scan.range_max);
    // 빔은 모두 원점에서 range_limit 안이다. 한 장 전체가 지도 한도 안에 들어갈 때만 넣는다 (반쯤 그린 스캔을 남기지 않는다)
    if (!grid_.canContain(ox - range_limit, oy - range_limit, ox + range_limit, oy + range_limit)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "scan at (%.1f, %.1f) would grow the map beyond max_map_size %.0f m; skipped",
        ox, oy, grid_.maxExtent());
      return;
    }
    for (size_t i = 0; i < scan.ranges.size(); i += static_cast<size_t>(beam_step_)) {
      const float range = scan.ranges[i];
      if (std::isnan(range) || range < scan.range_min) {continue;}
      const bool hit = std::isfinite(range) && range < range_limit;
      const double length = hit ? range : std::min(no_return_clear_, range_limit);
      const double angle = yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      grid_.insertRay(ox, oy, ox + length * std::cos(angle), oy + length * std::sin(angle), hit);
    }
    dirty_ = true;
  }

  void publishMap()
  {
    if (!dirty_ || grid_.empty()) {return;}
    dirty_ = false;
    nav_msgs::msg::OccupancyGrid map;
    map.header.frame_id = map_frame_;
    map.header.stamp = now();
    map.info.map_load_time = map.header.stamp;
    map.info.resolution = static_cast<float>(grid_.resolution());
    map.info.width = static_cast<uint32_t>(grid_.width());
    map.info.height = static_cast<uint32_t>(grid_.height());
    map.info.origin.position.x = grid_.originX();
    map.info.origin.position.y = grid_.originY();
    map.info.origin.orientation.w = 1.0;
    map.data = grid_.toOccupancy();
    map_publisher_->publish(map);
  }

  LogOddsGrid grid_;
  std::string scan_topic_;
  std::string map_frame_;
  std::string base_frame_;
  double max_range_ = 12.0;
  double no_return_clear_ = 3.0;
  int64_t beam_step_ = 2;
  double min_insert_period_ = 0.2;
  double idle_insert_period_ = 2.0;
  double min_travel_ = 0.05;
  double min_turn_ = 0.035;
  bool has_last_insert_ = false;
  rclcpp::Time last_insert_stamp_;
  double last_x_ = 0.0;
  double last_y_ = 0.0;
  double last_yaw_ = 0.0;
  PoseJumpLimits jump_limits_;
  bool has_last_pose_ = false;
  Pose2 last_pose_;
  rclcpp::Time last_pose_stamp_;
  bool dirty_ = false;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace tetra_grid_mapper

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tetra_grid_mapper::GridMapperNode>());
  rclcpp::shutdown();
  return 0;
}
