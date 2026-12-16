// 리프트 포트(ㄷ 자) 안에서 로봇이 어느 단계인지 (ROS 없음, test/test_pocket_stage.cpp)
//
// 1. 마지막 밀기: 범퍼로 도착을 보는 작업대는 앞면이 안쪽 벽에 닿아 범퍼가 눌려야 도착이다. 그 직전에 다리와의 옆 여유가
//    1 cm 아래로 내려가면 예전에는 서서 기다렸고, 서 있으면 여유가 바뀌지 않아 10 초 뒤 905 로 끝났다
//    (실기 M 2026-12-16: 오른쪽 0.8 cm·앞 0 cm 에서 멈춰 범퍼가 눌리지 않았다). 도크 자세 앞 범퍼 창 안까지 들어왔으면
//    곧게 몇 cm 만 더 미는 구간이라 여유 검사로 세우지 않는다.
// 2. 포트 안에 서 있음: Jazzy UndockRobot 은 먼저 isDocked 를 보고 아니면 움직이지 않는다("Robot is not in the dock").
//    도킹이 다리 사이에서 실패했거나 도착 뒤 시간이 지나면 포트 깊이 판정은 거짓이라, 관제의 언도킹 버튼·출발 전 후진이 듣지 않았다.
//    도킹 중이 아닐 때는 기억한 포트 안에 몸이 들어가 있으면 도크에 있는 것으로 본다.
#pragma once

#include <cmath>

#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

// 로봇 앞 끝이 입구에서 축을 따라 얼마나 들어갔나 (m, 음수면 입구 앞)
inline double pocketFrontDepth(const PocketPose & robot_in_pocket, const RectFootprint & footprint)
{
  return robot_in_pocket.x + footprint.front * std::cos(robot_in_pocket.yaw);
}

// 범퍼 창 안까지 들어와 마지막으로 곧게 미는 중인가
inline bool inFinalPocketPush(const PocketPose & robot_in_pocket, double insert_depth, double bumper_window)
{
  return bumper_window > 0.0 && robot_in_pocket.x >= insert_depth - bumper_window;
}

// 기억한 포트 다리 사이에 몸이 들어가 있는가 (앞 끝이 입구를 넘었고 옆으로 포트 안, 안쪽 벽 너머는 아님)
inline bool robotInsidePocket(
  const PocketPose & robot_in_pocket, const RectFootprint & footprint, double inner_width, double leg_length)
{
  return pocketFrontDepth(robot_in_pocket, footprint) > 0.0 &&
         std::abs(robot_in_pocket.y) < inner_width / 2.0 &&
         robot_in_pocket.x < leg_length;
}

}  // namespace tetra_docking
