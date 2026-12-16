// 리프트 포트 다리 사이에서 옆·앞 여유가 모자라면 서서 기다렸다가 풀리면 이어서 들어가기 (TetraLiftDock, detection_source: lidar)
//
// 예전에는 스캔 한 장에서라도 외곽 가까이 점이 잡히면 바로 FailedToControl(905)로 끝냈다. M 작업대 서버는 재시도가 없어
// 로봇이 다리 사이에 선 채 그대로 있었다 (실기 M 2026-12-16: 들어가다 왼쪽에 점이 잠깐 잡혀 두 번 다 실패).
// 이제 0 속도로 서서 새 스캔을 보고, kClearScansToResume 장 연달아 깨끗하면 돌아가 도킹을 잇는다.
// pocket_blocked_timeout 안에 안 풀리면 예전처럼 실패한다(판단은 pocket_block_wait.hpp).
//
// getRefinedPose 안에서 기다린다: Jazzy 도킹 서버는 접근 중 getRefinedPose 가 false 면 바로 904 로 끝내고,
// true 를 돌려주면 graceful 제어기가 v_linear_min 으로 계속 민다. 그래서 서버 루프를 잠깐 붙잡는 수밖에 없다.
// 스캔은 노드 실행기 쪽 스레드가 받으므로(도킹 액션은 따로 도는 스레드) 기다리는 동안에도 들어온다.
// 그 사이 서버는 취소를 보지 못한다. 로봇은 서 있고, 길어야 pocket_blocked_timeout 뒤에 취소가 처리된다.
#include "tetra_docking/tetra_lift_dock.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include "opennav_docking_core/docking_exceptions.hpp"
#include "tetra_docking/pocket_block_wait.hpp"

namespace tetra_docking
{

namespace
{
// 막힌 뒤 연달아 깨끗해야 하는 새 스캔 수 (M SICK 15 Hz 면 약 0.13 s). 한 장만 깨끗한 것은 같은 점이 깜빡이는 중일 수 있다
constexpr int kClearScansToResume = 2;
constexpr auto kWaitPollPeriod = std::chrono::milliseconds(50);

// 로그에 남길, 외곽에 가장 가까이 들어온 점. 같은 자리에 자꾸 생기면 라이다 마스크 구역으로 지울 수 있게 몸체 좌표로 남긴다
Point2 closestIntrusion(const std::vector<Point2> & points, const RectFootprint & footprint)
{
  Point2 closest{NAN, NAN};
  double closest_gap = INFINITY;
  for (const auto & p : points) {
    double gap = INFINITY;
    if (p.x >= footprint.back && p.x <= footprint.front) {
      gap = std::abs(p.y) - footprint.half_width;
    } else if (p.x > footprint.front && std::abs(p.y) <= footprint.half_width) {
      gap = p.x - footprint.front;
    }
    if (gap < closest_gap) {
      closest_gap = gap;
      closest = p;
    }
  }
  return closest;
}
}  // namespace

bool TetraLiftDock::scanPointsInBase(const sensor_msgs::msg::LaserScan & scan, std::vector<Point2> & points)
{
  PocketPose scan_in_base;
  if (!lookupPose2d(base_frame_id_, scan.header.frame_id, scan_in_base)) {
    return false;
  }
  points.clear();
  points.reserve(scan.ranges.size());
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
      continue;
    }
    const double a = scan.angle_min + i * scan.angle_increment;
    const auto p = composePose(scan_in_base, PocketPose{r * std::cos(a), r * std::sin(a), 0.0});
    points.push_back({p.x, p.y});
  }
  return true;
}

SideClearance TetraLiftDock::pocketClearance(const std::vector<Point2> & points_in_base) const
{
  return footprintClearance(points_in_base, footprint_, clearance_side_reach_, min_front_clearance_ + 0.10);
}

bool TetraLiftDock::pocketClear(const SideClearance & clearance) const
{
  return clearance.left >= min_side_clearance_ && clearance.right >= min_side_clearance_ &&
         clearance.front >= min_front_clearance_;
}

void TetraLiftDock::waitForPocketClear(const std::vector<Point2> & points_in_base, SideClearance clearance)
{
  stop_pub_->publish(geometry_msgs::msg::Twist());
  const rclcpp::Time start = node_->now();
  PocketBlockWait wait;
  const auto fail = [&](const char * why) {
    stop_pub_->publish(geometry_msgs::msg::Twist());
    RCLCPP_ERROR(
      node_->get_logger(), "Pocket clearance too small: left %.3f, right %.3f, front %.3f m (%s after %.1f s)",
      clearance.left, clearance.right, clearance.front, why, (node_->now() - start).seconds());
    throw opennav_docking_core::FailedToControl("Lift port leg or obstacle too close to the robot; stopped");
  };
  if (decidePocketBlock(wait, true, 0.0, pocket_blocked_timeout_, kClearScansToResume) == PocketBlockDecision::kFail) {
    fail("not waiting");
  }
  const Point2 intrusion = closestIntrusion(points_in_base, footprint_);
  RCLCPP_WARN(
    node_->get_logger(),
    "Pocket clearance too small: left %.3f, right %.3f, front %.3f m (closest point base x %.3f, y %.3f); "
    "stopped, waiting up to %.1f s for it to clear",
    clearance.left, clearance.right, clearance.front, intrusion.x, intrusion.y, pocket_blocked_timeout_);

  rclcpp::Time seen_stamp = used_scan_stamp_;
  rclcpp::Time last_new_scan = start;
  std::vector<Point2> points;
  while (rclcpp::ok()) {
    std::this_thread::sleep_for(kWaitPollPeriod);
    stop_pub_->publish(geometry_msgs::msg::Twist());
    const rclcpp::Time now = node_->now();
    // 도킹 서버가 getRefinedPose 를 kNewSessionGap 넘게 안 부른 것으로 보여 새 도킹으로 착각하지 않게 한다 (lift_pocket.cpp)
    last_pocket_refine_ = now;
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }
    if (!scan || rclcpp::Time(scan->header.stamp) == seen_stamp) {
      // 서 있어도 다리 사이에서 스캔이 끊긴 채 다시 움직이면 안 된다 (checkPocketScanFresh 와 같은 한계)
      if ((now - last_new_scan).seconds() > pocket_scan_timeout_) {
        fail("lidar scan stopped");
      }
      if ((now - start).seconds() > pocket_blocked_timeout_) {
        fail("still blocked");
      }
      continue;
    }
    seen_stamp = rclcpp::Time(scan->header.stamp);
    used_scan_stamp_ = seen_stamp;
    last_new_scan = now;
    if (!scanPointsInBase(*scan, points)) {
      continue;
    }
    clearance = pocketClearance(points);
    switch (decidePocketBlock(wait, !pocketClear(clearance), (now - start).seconds(), pocket_blocked_timeout_, kClearScansToResume)) {
      case PocketBlockDecision::kGo:
        RCLCPP_INFO(node_->get_logger(), "Pocket clear again after %.1f s; continuing", (now - start).seconds());
        return;
      case PocketBlockDecision::kFail:
        fail("still blocked");
        break;
      case PocketBlockDecision::kWait:
        break;
    }
  }
  fail("shutting down");
}

}  // namespace tetra_docking
