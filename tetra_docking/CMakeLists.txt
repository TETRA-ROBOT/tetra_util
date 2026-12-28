cmake_minimum_required(VERSION 3.8)
project(tetra_docking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(opennav_docking_core REQUIRED)
find_package(opennav_docking REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(angles REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rcl_interfaces REQUIRED)

set(dependencies
  rclcpp
  rclcpp_lifecycle
  pluginlib
  opennav_docking_core
  opennav_docking
  nav2_util
  geometry_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  apriltag_msgs
  interfaces
  angles
  nav2_costmap_2d
  ament_index_cpp
  rcl_interfaces
)

include_directories(
  include
)

add_library(tetra_docking_plugins SHARED
  src/tetra_charging_dock.cpp
  src/tetra_lift_dock.cpp
  src/tag_staging.cpp
  src/direct_staging.cpp
  src/direct_staging_plan.cpp
  src/tag_view.cpp
  src/bumper_guard.cpp
  src/approach_shaping.cpp
  src/dock_offset.cpp
  src/approach_options.cpp
  src/staging_yaw_lock.cpp
  src/tag_search.cpp
  src/tag_search_plan.cpp
  src/refined_pose.cpp
  src/tag_dock_estimate.cpp
  src/lidar_detection.cpp
  src/contact_stop.cpp
  src/lift_pocket.cpp
  src/lift_pocket_wait.cpp
  src/lift_pocket_stand.cpp
  src/pocket_detection.cpp
  src/tag_select.cpp
  src/marker_sources.cpp
  src/line_detection.cpp
  src/line_dock.cpp
  src/line_dock_tracker.cpp
  src/lift_detection.cpp
  src/lift_marker_guide.cpp
  src/lift_marker_align.cpp
  src/lift_marker_offset.cpp
  src/lift_marker_wall.cpp
  src/lift_marker_follow.cpp
  src/marker_wall.cpp
  src/bumper_contact.cpp
  src/bumper_contact_tracker.cpp
  src/contact_settle.cpp
  src/contact_settle_plan.cpp
  src/contact_reseat.cpp
  src/contact_hold.cpp
  src/backward_fix_option.cpp
  src/lost_tag_recover.cpp
  src/lift_bumper.cpp
  src/lift_pocket_align.cpp
  src/pocket_align_plan.cpp
  src/undock_distance.cpp
)

ament_target_dependencies(tetra_docking_plugins ${dependencies})

get_filename_component(
  OPENNAV_DOCKING_LIB_DIR
  "${opennav_docking_DIR}/../../../lib"
  REALPATH
)

target_link_libraries(
  tetra_docking_plugins
  "${OPENNAV_DOCKING_LIB_DIR}/libsimple_charging_dock.so"
  "${OPENNAV_DOCKING_LIB_DIR}/libsimple_non_charging_dock.so"
)

pluginlib_export_plugin_description_file(opennav_docking_core opennav_docking_plugins.xml)

install(TARGETS tetra_docking_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES opennav_docking_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 계산만 하는 소스는 플러그인 라이브러리(도킹 서버·Nav2 에 묶임) 없이 따로 컴파일해 테스트한다
  ament_add_gtest(test_tag_search_plan test/test_tag_search_plan.cpp src/tag_search_plan.cpp)
  ament_target_dependencies(test_tag_search_plan angles)
  # staging 직접 주행 (회전·직진·회전) 계산
  ament_add_gtest(test_direct_staging_plan test/test_direct_staging_plan.cpp src/direct_staging_plan.cpp)
  ament_target_dependencies(test_direct_staging_plan angles)
  ament_add_gtest(test_dock_geometry test/test_dock_geometry.cpp src/tag_view.cpp)
  ament_target_dependencies(test_dock_geometry angles tf2)
  # 라이다 도킹 마커 모드의 순수 계산 (헤더만)
  ament_add_gtest(test_lidar_marker test/test_lidar_marker.cpp)
  # 작업대 마커 마지막 구간: 가까운 마커 버리기·양옆 가운데 맞추기 (헤더만)
  ament_add_gtest(test_marker_guide test/test_marker_guide.cpp)
  # 작업대 마커 입구 앞 정렬: 서서 모은 도크 자세 평균·등록 방향으로 도크 자리 (헤더만)
  ament_add_gtest(test_marker_dock_average test/test_marker_dock_average.cpp)
  # 리프트 포트(ㄷ 자) 라이다 검출·진입 여유 판정
  ament_add_gtest(test_pocket_detection test/test_pocket_detection.cpp src/pocket_detection.cpp)
  ament_target_dependencies(test_pocket_detection angles)
  # 리프트 포트 입구 앞 정렬 (정렬 자리·허용, 직접 주행으로 축 위에 서는지)
  ament_add_gtest(test_pocket_align_plan test/test_pocket_align_plan.cpp src/pocket_align_plan.cpp src/direct_staging_plan.cpp)
  ament_target_dependencies(test_pocket_align_plan angles)
  # 도킹할 태그 고르기 (요청 번호·등록 위치에 가장 가까운 태그·최근 검출)
  ament_add_gtest(test_tag_select test/test_tag_select.cpp src/tag_select.cpp)
  # 마커 작업대 도킹의 뒤 벽 방향 (AMCL 대신 벽으로 도크 축 방향)
  ament_add_gtest(test_heading_priority test/test_heading_priority.cpp)
  ament_add_gtest(test_backward_projection test/test_backward_projection.cpp)
  # 설치된 opennav_docking 판으로 후진 도킹 보정을 정하기 (실제 노드 파라미터까지)
  ament_add_gtest(test_backward_fix_version test/test_backward_fix_version.cpp src/backward_fix_option.cpp)
  ament_target_dependencies(test_backward_fix_version rclcpp rclcpp_lifecycle ament_index_cpp rcl_interfaces)
  target_compile_definitions(test_backward_fix_version PRIVATE OPENNAV_DOCKING_VERSION="${opennav_docking_VERSION}")
  # 접점이 정한 시간 동안 이어져야 충전으로 보기 (헤더만)
  ament_add_gtest(test_contact_hold test/test_contact_hold.cpp)
  # 새 도킹에서 지난 접점 기억 지우기
  ament_add_gtest(test_contact_memory test/test_contact_memory.cpp)
  # 언도킹을 도킹 준비 지점까지 늘리기 (헤더만)
  ament_add_gtest(test_undock_extension test/test_undock_extension.cpp)
  ament_add_gtest(test_axis_follow test/test_axis_follow.cpp src/pocket_detection.cpp)
  ament_target_dependencies(test_axis_follow angles)
  ament_add_gtest(test_marker_wall test/test_marker_wall.cpp src/marker_wall.cpp src/line_dock.cpp src/pocket_detection.cpp)
  ament_target_dependencies(test_marker_wall angles)
  # 라이다 직선 도킹: 선분 찾기·선분 기준 도크 자세·후보 고르기
  ament_add_gtest(test_line_dock test/test_line_dock.cpp src/line_dock.cpp src/pocket_detection.cpp)
  ament_target_dependencies(test_line_dock angles)
  # 검출 방식 이름과 마커 종류별 프레임 (헤더만)
  ament_add_gtest(test_detection_source test/test_detection_source.cpp)
  # 범퍼 접촉 도킹 판단·범퍼 값(헤더만), 접점 뒤 범퍼 풀기 상태 기계
  ament_add_gtest(test_bumper_contact test/test_bumper_contact.cpp)
  ament_add_gtest(test_contact_settle test/test_contact_settle.cpp src/contact_settle_plan.cpp)
  # 리프트 포트 다리 사이에서 막혔을 때 기다리기·이어가기·실패 판단 (헤더만)
  ament_add_gtest(test_pocket_block_wait test/test_pocket_block_wait.cpp)
  # 포트 안 단계: 마지막 밀기·포트 안에 서 있음 (헤더만)
  ament_add_gtest(test_pocket_stage test/test_pocket_stage.cpp)
endif()

ament_export_include_directories(include)
ament_export_libraries(tetra_docking_plugins)
ament_export_dependencies(${dependencies})

ament_package()
