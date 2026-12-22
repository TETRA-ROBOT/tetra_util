# tetra_util - AI Agent Context

## 개요
자동 충전 도킹(Auto Docking) 및 로봇 운영 보조 유틸리티 스크립트를 관리하는 패키지입니다.

## 서브 패키지 맵

| 서브 패키지 | 역할 | 주요 통신 (Action/Service) |
|---|---|---|
| `tetra_docking` | OpenNav 기반 2단계 자동 충전 도킹 (AR 태그/레이저 라인 감지 -> 충전 패드 진입) | docking_server 플러그인. Action: `/dock_robot`·`/undock_robot` (`nav2_msgs/action/DockRobot`·`UndockRobot`)<br>Topic: `/docking_status` |
| `tetra_dock_markers` | ArUco(aruco_ros)·AR 태그(ar_track_alvar) 검출 결과를 AprilTag 축(x 영상 왼쪽, y 아래, z 카메라 쪽)으로 돌려 tetra_docking 이 태그처럼 쓰게 하는 중계 노드 `marker_relay`. 계산 `tetra_dock_markers/convert.py`(q·Rz(180°), 순수, `test/test_convert.py`). 브링업이 아니라 관제 API 가 `tetra_bringup/launch/dock_marker_detector.launch.py` 로 검출기와 같이 띄운다. 메시지 패키지(aruco_msgs·ar_track_alvar_msgs)는 받을 때 import 한다(package.xml 에 넣지 않음: 현장 업데이트의 rosdep 확인이 워크스페이스에 없는 키를 거부) | Sub: 검출기 출력(`source` 파라미터)<br>Pub: TF `<prefix><id>`, `/dock_markers/<marker>/detections`(apriltag_msgs/AprilTagDetectionArray, 번호만, 빈 결과도) |
| `tetra_camera_calibration` | 웹관제 관리자 화면의 카메라 캘리브레이션 계산 노드 (체커보드 → set_camera_info). 화면을 열 때만 API 가 띄운다 | 로컬 HTTP 127.0.0.1:8091, Service client: `/camera/set_camera_info` |
| `tetra_floor_markers` | 웹관제 '바닥 표식 위치 보정'의 검출 노드 `floor_marker_detector`(노드 이름 `tetra_floor_marker_detector`). 카메라 한 대에서 QR·1D 바코드(EAN/UPC)·AprilTag 36h11 을 찾아 solvePnP 로 카메라 광학 프레임 → 표식 자세(표식 축: +x 인쇄물 오른쪽, +y 위, +z 보는 쪽)를 JSON 으로 낸다. 처리한 프레임마다 검출이 없어도 낸다(API heartbeat·보정 여부). AMCL 보정은 관제 API 가 TF·등록 자세로 한다. 브링업이 아니라 API 가 기능을 켤 때 띄운다. OpenCV 4.6 바코드 검출기 점은 막대가 아니라 검출 창이라 `barcode_corners.py` 가 막대 끝을 다시 맞추고, 바코드는 yaw 180° 모호(`yaw_ambiguous`). 계산은 ROS 없이 `test/`(합성 영상). 파라미터·JSON·정밀도(합성)는 패키지 README | Sub: `image_topic`(센서 QoS), camera_info<br>Pub: `/floor_markers/detections`(std_msgs/String JSON, reliable) |
| `tetra_relocalization` | AMCL 이 위치를 잃으면 스캔을 지도에 맞춰 찾은 자세로 바로잡는다 (모델별 2D 내비게이션 런치가 `auto_relocalization_launch.py` 로 띄움). 근거·문턱값은 패키지 README | Pub: `/initialpose`, `~/scan_match_ratio`, `~/event`<br>Srv client: `/request_nomotion_update`, `/amcl/get_state` |
| `tetra_scan_mask` | 2D 라이다 마스크 노드 `scan_mask`(2026-12-15). 관리자가 관제 화면(관리자 설정 → 라이다 마스크 구역)에서 몸체 좌표(`base_link`) 다각형으로 그린 구역 안의 스캔 점을 **NaN** 으로 바꿔 다시 낸다(몸체·케이블·늘 같은 자리의 오검출). NaN 인 까닭: Nav2 obstacle layer·collision_monitor·AMCL 은 NaN 빔을 표시도 지우기(raytrace)도 하지 않는다. +inf 는 `inf_is_valid` 면 range_max 까지 지우는 빔이 되어 구역 너머 다른 센서 장애물까지 지울 수 있다. 스캔 점을 `/tf_static` 의 스캔 프레임 → base_link 로 옮겨 판정한다(기울게 단 라이다도 관제 겹쳐 보기와 같은 자리, `/tf` 는 구독하지 않음, TF 가 아직 없으면 그대로 넘김). 구역은 파라미터 `regions_json`(JSON, 비면 `regions_file` = `PERSISTENT_DIR/lidar_masks.json`, 없거나 깨졌으면 `default_regions_file`)이고 set_parameters 로 바로 바뀐다(틀린 JSON 은 이유와 함께 거부). **외톨이 점 지우기**(2026-12-16, `isolated.py`): 같은 JSON 의 `isolated_points {enabled, max_cluster_points, max_gap, max_range}`(빠지면 켬·1 개·0.1 m·3 m)로, 빔 순서대로 이웃 빔(2 빔 건너까지) 두 점이 `max_gap + 거리·k·Δθ/cos 75°` 안이면 같은 무리로 잇고 점이 `max_cluster_points` 개 이하인 무리를 `max_range` 안에서 NaN 으로 바꾼다(허공에 한두 점만 뜨는 오검출. 뒤 항은 비스듬한 먼 벽이 끊겨 보이지 않게, 360° 스캔은 처음·끝 빔을 잇는다). 구역보다 먼저 스캔 프레임에서 한다(TF 필요 없음, 관제 미리보기가 원본으로 같은 계산을 함). 그래서 구역이 없어도 기본으로 모든 모델의 마스크 노드에서 돈다. 스캔 한 장 0.4~2 ms(811 빔). **로봇 외곽 안 지우기**(2026-12-16, `footprint.py`): 브링업이 모델 내비게이션 YAML 의 local_costmap `footprint`(Nav2 문자열, base_footprint = base_link xy)를 파라미터 `footprint` 로 넘기면(시작 때만, 실행 중 못 바꿈) 그 다각형 안 점도 구역처럼 NaN 으로 바꾼다. 몸체 안에는 실제 장애물이 없다: 라이다가 제 몸·모서리를 스친 점이 costmap 에서 로봇 자리 장애물이 되고, M 작업대 도킹에서 base (0.21, 0.19) 의 점 하나가 서 있어도 계속 보여 다리 사이 여유 부족으로 실패했다. 외곽 경계에 바짝 닿은 실제 물체의 잡음 점 일부도 지워질 수 있다(그 거리는 범퍼 몫). 못 읽으면 로그만 남기고 외곽 없이 돈다. 구역·외곽이 없고 외톨이 점 지우기도 끄면 받은 메시지를 그대로 낸다. 계산 `geometry.py`·`regions.py`·`isolated.py`(ROS 없음, `test/`), 검사 규칙·계산은 관제 `lib/robot/lidar-masks/lidar-mask-regions.ts`·`isolated-points.ts` 와 같게 둔다. 브링업이 `tetra_config/tetra_bringup/launch/lidar_masks.py` 로 띄운다(모델별 연결은 tetra_config CONTEXT "라이다 마스크 구역") | Sub: `scan`(센서 QoS), `/tf_static`<br>Pub: `scan_masked`(reliable)<br>Param: `regions_json`·`regions_file`·`default_regions_file`·`base_frame` |
| `tetra_imu_gate` | 바퀴(`odom`)가 0.5 초 넘게 서 있으면 `imu/data` 의 회전 속도를 0 으로 바꿔 `imu/data_gated` 로 넘겨 EKF 방향이 자이로 영점 오차로 흐르지 않게 한다. 서 있는데 몸체가 크게 돌면(2°/s 또는 10 초에 2°) 그대로 넘기고 감지 전 회전을 따라잡게 더한다. 오도메트리가 끊기면 그대로 넘긴다. M·H·MH·S·SM 브링업이 씀 (`ekf_*.yaml` imu0). 근거는 `tetra_imu_gate/gate.py` | Sub: `odom`, `imu/data`<br>Pub: `imu/data_gated`, `~/imu_blocked`(0 으로 바꾸는 중) |
| `tetra_odom_calibration` | 웹관제 관리자 화면의 바퀴 오도메트리 보정. 천천히 직진·회전시키고 스캔 맞춤으로 실제 이동량을 재 바퀴 드라이버 `odom_linear_scale`·`odom_angular_scale` 을 제안·적용한다. 화면을 열 때만 API 가 띄운다 (README). 안전 거리는 API 가 넘기는 모델 외곽(`footprint`)에서 구하고, 주행 중 스캔이 0.3 s 넘게 끊기면 멈춘다 | 로컬 HTTP 127.0.0.1:8092, Pub: `cmd_vel_manual`, Param client: `/tetra_wheel_driver` |
| `tetra_grid_mapper` | 3D SLAM(Cartographer 3D, LIO-SAM)이 낸 map→odom 으로 2D 라이다 스캔을 쌓아 2D `/map`(래치)을 낸다 (mapping with known poses). 계산은 `src/log_odds_grid.cpp`·`src/pose_jump.cpp`(순수, `test/`). 서 있는 동안은 2 초에 한 번만 넣어 지나간 사람 자국이 굳지 않게 한다. SLAM 이 발산해 `base_frame` 자세가 이웃 스캔보다 `max_pose_jump`(1 m + 2 m/s·Δt, yaw 0.5 rad + 2 rad/s·Δt) 넘게 튀면 그 스캔을 버리고, 지도 한 변은 `max_map_size`(300 m)를 넘기지 않는다 (예전에는 멀리 튄 자세까지 지도를 늘리다 메모리가 바닥났다). 루프 클로저로 SLAM 이 지난 자세를 고쳐도 이미 그린 칸은 다시 그리지 않는다 (미해결). 관제 3D 매핑 엔진 런치가 띄운다 | Sub: `scan_topic`(H·MH `/scan_merge`), TF map→스캔 프레임<br>Pub: `/map` |
| `tetra_person_follow` | 웹관제 '사람 따라가기'의 인식 노드 `person_follower`(노드 이름 `tetra_person_follower`). 라이다 다리 검출·RealSense MobileNet-SSD(MIT, `scripts/fetch_person_model.sh` 로 받음, 없으면 라이다만)·odom 등속 칼만 추적으로 사람 한 명을 잠가 위치만 낸다. **로봇을 움직이지 않는다**: 주행은 관제 API 가 Nav2 NavigateToPose(`behavior_trees/person_follow.xml`: GoalUpdater, TruncatePath·복구 없음) + `/goal_update` 로 한다. 모드(`mode` auto 기본)는 실제로 들어오는 입력으로 fusion > camera > lidar 를 1 초마다 고르고(내리기 즉시, 올리기 3 초), 관리자가 정한 모드가 안 되면 none. 카메라 시야 안인데 사람 상자가 없는 라이다 후보는 잠그지 않는다. 브링업이 아니라 API 가 띄운다. 계산은 ROS 없이 `test/`, 자세한 것은 패키지 README·`TetraSingleManagement/docs/PERSON_FOLLOW.md` | Sub: `scan_topic`, `/camera1/color/image_raw`·`/camera1/depth/image_rect_raw`·camera_info, TF<br>Pub: `/person_follow/status`(String JSON 5 Hz), `/person_follow/target`(PoseStamped map 10 Hz)<br>Srv: `/person_follow/lock`·`/person_follow/release`(Trigger) |
| `tetra_line_follow` | 웹관제 '바닥 선 따라가기'의 인식 노드 `line_follower`(노드 이름 `tetra_line_follower`, 2026-12-15). 전방 카메라 영상에서 HSV 색 마스크로 선을 찾고 내부 파라미터·TF 로 바닥에 투영해 폭(`width_m` ± `tolerance`)이 맞는 선분만 남겨 중심선을 맞춘다. **로봇을 움직이지 않는다**: 주행은 관제 API 가 0.5 초마다 Nav2 FollowPath 로 한다. 색·폭·허용 오차·거리는 실행 중 set_parameters 로 바꾼다. 미리 보기가 60 초 없으면 스스로 끝난다. 브링업이 아니라 API 가 띄운다. 계산은 ROS 없이 `test/`, 자세한 것은 패키지 README·`TetraSingleManagement/docs/LINE_FOLLOW.md` | Sub: 컬러 영상·camera_info, TF<br>Pub: `/line_follow/status`(String JSON), `/line_follow/path`(nav_msgs/Path map), `/line_follow/debug_image` |
| `tetra_drop_detection` | 앞 깊이 점구름에서 10 cm 이상 올라가는 턱·내려가는 턱·계단·낭떠러지를 찾아 Nav2 장애물 점구름을 낸다 (2026-12-09). 검출(`step_edges.py`·`edge_memory.py`·`ground_plane.py`)은 Husky 에서 옮겨 온 **한 벌**이고 `tetra_dependency/tetra_husky` 가 import 한다(고치면 두 패키지 시험을 다 돌린다). TETRA 노드 `drop_detector`(`drop_node.py` + 순수 `pipeline.py`)는 H·MH·S 만(M 은 카메라가 10 cm 높이라 제외), 주행 런치 `drop_detection:=true`(기본 false, `tetra_navigation2/launch/drop_detection_setup.py`)일 때 뜬다. 카메라 높이·자세는 TF 에서 읽는다. 낮고 수평인 TETRA 카메라 때문에 `lower_ground_window` 0.30·`recheck_margin` 0.30 이 Husky 와 다르다. 모델별 지원·실기 확인 목록은 패키지 README. 시험 `test/`(광선 추적, ROS 없음) | Sub: `cloud`, `camera_info`, TF<br>Pub: `obstacles`(`/drop_detection/obstacles`, base_footprint)<br>Srv: `~/clear_memory`(Trigger) |
| `etc` | README 용 로봇 GIF(`img/m.gif`, `img/s.gif`). 예전 `sh/` 스크립트는 2026-08-28 에 지웠다 (333dc7c) | 이미지 |

## 도킹 시퀀스 다이어그램

```
  [ 도킹 시작 요청 (Action) ]
              │
              ▼
  [ 1단계: staging 자세로 접근 ]
     tag_staging 이 켜져 있고 태그가 보이면 검출 평균으로 구한 태그 정면 축 위 지점,
     아니면 목표 도크 자세 + staging_x_offset (src/tag_staging.cpp)
     tag_staging_direct 가 켜져 있고(2026-12-01 부터 M·MH·EDU·SM·H) 태그로 staging 을 구했으면 Nav2 를 쓰지 않는다:
     staging 을 odom(fixed_frame)에서 내고, getStagingPose 는 로봇 자세를 돌려줘 도킹 서버가 Nav2 를 건너뛰게 한 뒤,
     초기 인식 루프(doInitialPerception)가 매 주기 부르는 getRefinedPose 에서 플러그인이 제자리 회전 → 직진(0.5 m 안 바로 뒤면 후진)
     → 제자리 회전으로 몬다 (src/direct_staging.cpp, 계산은 src/direct_staging_plan.cpp). AMCL 이 틀리거나 보정돼도 태그 기준 자리에 선다.
     취소는 도킹 서버가 그 루프에서 매 주기 본다. 남은 경로는 도킹 제어기와 같은 local costmap·footprint 로 매 주기 보고 막히면 선다.
     처음부터 막혔거나 tag_staging_direct_max_distance 보다 멀거나 태그로 staging 을 못 구했으면 예전처럼 Nav2 로 간다.
     재시도(resetApproach)는 원래 Nav2 가 아니라 도킹 서버 제어기로 staging 에 돌아간다. 직접 주행을 켜면 그 staging 도 odom 이다.
     이 주행 시간도 initial_perception_timeout 에 들어가므로 tetra_config 에서 그 값을 tag_staging_direct_timeout 만큼 늘렸다
              │
              ▼
  [ 2단계: AR 마커/라인 정밀 정렬 ] (tetra_docking 플러그인)
     heading_priority_near/far 가 켜져 있으면 도크 바로 앞에서는 도크와 나란히 곧게 들어간다 (src/approach_shaping.cpp)
     bumper_topic 이 켜져 있으면 접점 없이 앞 범퍼가 bumper_grace 넘게 눌릴 때 905 로 멈춘다 (src/bumper_guard.cpp)
     접근 중(마지막 getRefinedPose 1 초 안) docking_status 가 contact_status_val 이상이 되면 바로 0 속도를 낸다 (src/contact_stop.cpp).
     도킹 서버는 접점을 보면 루프를 빠져나갈 뿐 0 을 내지 않아, 휠 드라이버 cmd_vel_timeout(0.5 s) 동안 약 2 cm 를 더 밀어 스테이션이 밀렸다
     그래도 1~2 cm 굴러 범퍼가 눌린 채 서면 contact_backoff(H·MH)가 waitForCharge 안에서 범퍼가 풀릴 때까지 물러난다 (아래 "범퍼 접촉 도킹과 접점 뒤 범퍼 풀기")
     bumper_as_contact 를 켠 도크는 접점 대신 범퍼 눌림이 도착이다 (같은 절)
     dock_offset_x/_y/_yaw (관제 관리자 설정 '도킹 영점', 도킹 직전에 API 가 넣음) 로 태그 기준 도크 자세를 로봇마다 옮긴다 (src/dock_offset.cpp)
     접근 속도는 플러그인이 아니라 docking_server 의 opennav_docking Controller(graceful)가 정한다. 관제가 도킹 목표 직전에 controller.v_linear_max /
     v_linear_min / slowdown_radius 를 관리자 설정 '도킹 속도'·'감속 시작 거리'로 넣어 도크 앞에서 남은 거리에 비례해 줄인다 (TetraSingleManagement dock-speed.ts).
     플러그인에서 도킹 중에 이 파라미터를 바꾸면 안 된다: Jazzy 도킹 서버는 도킹 내내 서버 mutex 를 잡고 파라미터 콜백도 그 mutex 를 기다려 도킹이 멈춘다 (2026-11-18 확인).
     태그를 놓친 뒤 마지막 자세로 들어가는 구간도 같은 제어기·같은 거리라 속도가 끊기지 않는다
     docked_by_depth 가 켜져 있으면 도크 축 깊이만으로 도착을 판정한다 (좌우 잔여 오차로 판정 폭을 못 맞추는 것 방지)
     undock_bumper_mask 가 켜져 있으면 언도킹 후진 중 그 범퍼 비트가 눌리면 멈춘다 (MH 뒤 범퍼 0x08)
     lock_dock_yaw_to_staging 이 켜져 있으면 접근 중에는 태그 위치만 쓰고 yaw 는 staging 때 멈춰서 평균한 값으로 고정한다 (src/staging_yaw_lock.cpp, M)
     tag_staging_frame 을 odom 으로 두면 staging 을 odom 기준으로 낸다 (map 은 AMCL 보정에 흔들려 태그 축에서 벗어났다, M)
     tag_search_angle 이 0 보다 크면 staging 에서 태그가 안 보일 때 제자리에서 천천히 좌우로 돌며 찾고, 영상 중앙에 맞춘 뒤
     멈춘 채로 확인한다 (src/tag_search.cpp, M). 지나가며 스친 검출은 확인으로 보지 않는다
   (2026-11-18 부터 M·MH·EDU·SM 모두 켬, 값은 모델 navigation_*.yaml). 접근 중 blind 거리보다 멀리서 놓치면
   lost_tag_reacquire_distance 안에서는 마지막 검출 도크 자세(odom) 쪽으로 계속 몰아 다시 찾고, lost_tag_reacquire_time 안에
   다시 안 보이면 멈춘다 (decideLostTag, src/refined_pose.cpp). lost_tag_continue(관제 관리자 설정 '마커를 놓쳐도 계속 진입', 기본 켬,
   도킹 목표 직전에 SetParameters)가 켜져 있으면 시간 제한(reacquire_time·blind_approach_timeout) 없이 이번 도킹에서 확인한 도크 자세(odom)로
   계속 들어간다 (dock_approach_timeout·범퍼 멈춤은 그대로). 그래서 새 도킹의 getStagingPose 가 마지막 검출 자세를 지운다.
   2026-12-22 (src/lost_tag_recover.cpp, 사용자: 처음에 마커를 봤으면 충전기는 그 자리다. 빛이나 마커가 화면보다 커져 안 보일 수 있다):
   계속 진입이면 놓칠 때마다 먼저 서서(0 속도, getRefinedPose 안에서 1.5 s, 한 도킹 3 번까지, blind 거리 안은 서지 않음) 태그 TF 를 다시 보고,
   보이면 검출로 이어 들어간다. 그래도 안 보이면 마지막 도크 자세 축 위 로봇 5 cm 앞을 제어 목표로 줘 약 0.04 m/s 로 천천히 들어가고,
   도크 자세 너머는 push_until_contact 가 접점까지 민다. reacquire_distance(0.8 m) 대신 2 m 안이면 들어간다 (kLostTagContinueMaxDistance).
   접점이 붙었다 끊기면(contact_reseat, 기본 켬, src/contact_reseat.cpp) waitForCharge 의 isCharging 이 도킹 방향(dock_backwards 를 따름)으로
   contact_reseat_speed(0.015 m/s)로 처음 접점 자리에서 contact_reseat_max(3 cm)까지 들어가고, 접점이 돌아오거나 도킹 방향 범퍼가 눌리면 선다.
   실기 M 2026-12-17~22: 첫 접점 5 s 뒤 "Timed out waiting for charge" 가 되풀이됐다 (접점 정지가 접점 가장자리에 세운 것으로 봄). M wait_charge_timeout 8 s.
   **두 동작 모두 실기에서 돌려 보지 않았다.**
   그래도 실패하면 docking_server max_retries(YAML 1, 관제 '도킹 재시도 횟수'가 충전 목표마다 0~5 로 넣음)로 staging 부터 다시
   push_until_contact(관제 '충전 신호가 올 때까지 밀어 넣기', 기본 켬, src/approach_options.cpp): 접근 중에는 자세가 도크 자세에 닿아도
   isDocked 를 거짓으로 둬 도킹 서버가 v_linear_min 으로 계속 민다. 접점·도크 자세를 push_until_contact_max(0.10 m) 넘게 지남·도크 축 옆 0.1 m 밖·
   범퍼 bumper_grace(905)에서 멈춘다 (실기 M 2026-12-21: docking_threshold 1 cm 안에서 멈춰 접점 없이 5 초 기다리다 실패).
   재시도 판단(isRetryingApproach)은 접근 시각만이 아니라 그 뒤 waitForCharge 의 isCharging 호출까지 이어 본다: 예전에는 접점 기다림(5 s) 뒤 재시도를
   새 도킹으로 보아 staging 직접 주행을 시작했고 도킹 서버가 곧바로 904 로 끝냈다
     (재시도 때 로봇이 staging 보다 0.15 m 안쪽으로 조금 멀리 서 있으면 Jazzy 전진 복귀가 반 바퀴를 돌아 30 초를 넘기므로
     그 자리에서 다시 접근한다: canRetryInPlace, src/tag_staging.cpp)
     재시도는 Jazzy 가 초기 인식 없이 바로 approachDock 으로 들어가 getRefinedPose 가 false 면 곧바로 904 로 끝내므로,
     재시도 때 getStagingPose 는 탐색 상태를 지우지 않고 '확인함'으로 둔다 (가운데 맞추기·확인·탐색 없이 바로 접근, 고정 yaw 도 이어 씀).
     예전에는 지워서 재시도가 시작하자마자 904 로 끝나고 실제 이유(충돌 905 등)가 가려졌다 (실기 MH 2026-12-01)
     매 주기의 순서(가운데 맞추기 → 멈춰서 확인 → 못 보면 탐색 → 정밀 접근)는 src/refined_pose.cpp refineFromTagDetection 에 있다.
     탐색도 yaw 고정도 끈 모델(EDU, MH, SM)은 확인 없이 바로 접근한다 (TagSearchState::needsConfirmation, 테스트로 고정)
     후진 도킹(M, staging_yaw_offset pi): bumper_mask 8(뒤)·undock_bumper_mask 1(앞), tag staging 의 축 판정·태그 시야 계산도 후진을 따른다
     **Jazzy 1.3.10 후진 도킹 보정**(`jazzy_backward_fix`, 기본 켬, 서버 dock_backwards 일 때만, 계산 include/tetra_docking/backward_projection.hpp·test/test_backward_projection.cpp):
     1.3.10 docking_server 는 ① 제어 목표를 방향을 먼저 뒤집은 뒤 0.25 m 투영해 도크 너머가 아니라 로봇 쪽 0.25 m 에 두고(로봇이 그 점에 닿아 직진 속도 0, 도크 0.25 m 앞에서 섬),
     ② 언도킹에서 로봇 방향(충전기를 등진 쪽)을 그대로 getStagingPose 에 넘겨 staging 이 충전기 안쪽 0.7 m 에 잡힌다(제자리에서 천천히 돌다 시간 초과). Nav2 main 은 둘 다 고쳤다.
     getRefinedPose 는 판정 기준(bumper_contact 기준·dock_pose_)을 남긴 뒤 돌려주는 자세만 도크 축으로 0.5 m 깊게 옮기고(src/bumper_contact.cpp),
     언도킹 getStagingPose 는 로봇 yaw 에 pi 를 더해 넘긴다(src/tag_staging.cpp). Gazebo M 2026-12-22: 보정 전 세 번 모두 도크 0.25 m 앞에서 멈춤 → 보정 뒤 두 번 연속 도킹 12 s·언도킹 14 s.
     **실기 M 에서는 아직 돌려 보지 않았다** (실기 M 의 도킹 영점 dock_offset_x 가 이 버그를 메우고 있었다면 영점을 다시 맞춘다). Nav2 를 main 판으로 올리면 끈다(거꾸로 작용).
     detection_source 가 lidar 면(EDU, 관제 옵션 dock_detection 을 목표 직전에 넣음) 태그 대신 스테이션의 V 자 홈 검출(lidar_detection_topic,
     tetra_config params/vdock_edu.yaml 의 line_docking_detector)을 쓴다 (src/lidar_detection.cpp). 검출 자세는 태그와 같은 자리·축이라
     external_detection_* 를 같이 쓰고, 영점·blind approach 는 태그와 같다. 태그 staging·탐색·확인은 건너뛰고 등록된 도크 자세에서 시작한다.
     마지막 구간 heading 우선은 라이다 전용 거리(lidar_heading_priority_near/far)가 있으면 그것을 쓴다: 홈이 접점 가까이까지 보여
     태그 값(0.30 m 부터 횡 오차 고정)이면 남는 횡 오차 1~2.5 cm 로 충전 단자 가장자리에 붙었다 (실기 2026-11-19).
     도크에 붙은 상태에서는 홈을 못 볼 수 있어, 언도킹 판단은 마지막 마커를 odom 에 기억한 값(undock_lidar_distance)으로 한다.
     Nav2 기본 검출 토픽(detected_dock_pose)은 쓰지 않는다: SimpleChargingDock 이 그 토픽을 받으면 태그 모드 검출을 덮어쓴다
     **검출 방식**(`detection_source`, include/tetra_docking/detection_source.hpp): tag(=apriltag) | aruco | ar_track_alvar | lidar | lidar_line.
     관제가 도킹·언도킹 목표 직전에 SetParameters 로 넣는다 (TetraSingleManagement services/dock-detection.ts). 그 인스턴스에 토픽이 없는 방식은 이유와 함께 거부한다
     (lidar → lidar_detection_topic, lidar_line → line_scan_topic, 마커 → <kind>_detection_topic). YAML 처음 값을 못 쓰면 태그로 뜬다.
     카메라 마커는 종류마다 번호 토픽과 TF 접두사가 있다 (src/marker_sources.cpp): tag `detections`·`tag36h11:`, aruco `/dock_markers/aruco/detections`·`aruco:`,
     ar_track_alvar `/dock_markers/ar_track_alvar/detections`·`alvar:` (tetra_dock_markers 중계가 AprilTag 축으로 돌려 낸다). 최근 번호도 종류마다 따로 둔다.
     그래서 태그 staging·잠금·yaw 고정·언도킹 판단이 마커 종류와 상관없이 같은 코드다. 크기는 tag 면 tag_size, 마커면 `marker_size`(m, 관제가 목표마다 넣음).
     **라이다 직선(lidar_line)** (스캔·파라미터·선분 찾기·평활은 작업대 도크와 같이 쓰는 src/line_dock_tracker.cpp LineDockTracker, 충전 쪽 감싸기 src/line_detection.cpp,
     계산 src/line_dock.cpp·test/test_line_dock.cpp): 이 방식일 때만 line_scan_topic(SensorDataQoS)을 구독하고
     getRefinedPose 안에서만 계산한다(노드를 더 띄우지 않음). 스캔을 그 시각의 기준 프레임으로 옮겨 틈(line_max_gap)으로 나누고 split-and-merge(line_split_distance) →
     전체 최소제곱 직선, 점 수·길이(line_min_length~line_max_length)·rms(line_max_rms)·거리(line_max_range)로 거른다. 도크 자세 = 선분 가운데 + 로봇 쪽 법선 × line_dock_distance
     + 선을 마주 본 쪽의 왼쪽 × line_dock_lateral, 방향 = 선을 바라보는 쪽(dock_backwards 면 + π) + line_dock_yaw. 기준(등록된 도크 자세, 이후 지난 검출)에서
     line_match_distance(0.5 m)·line_match_yaw(0.6 rad) 안의 가장 가까운 후보만 쓰고 line_filter_coef 로 평활한다. 못 찾으면 blind approach.
     거리·좌우·각도·길이와 marker_size 는 실행 중에 바꿀 수 있다(onLineParameters). 언도킹은 V 홈처럼 기억한 자리로 판단한다(isLineDockAhead, 첫 스캔을 1 s 기다림)
     관제 관리자 '라이다 도킹 설정'이 선분 찾기·dockPoseFromLine 을 TypeScript 로 똑같이 옮겨 쓴다(TetraSingleManagement tetra-single-api lib/robot/lidar-dock/). line_dock.cpp 를 고치면 그쪽도 고친다.
     어느 태그를 볼지(src/tag_dock_estimate.cpp dockTagFrame, 계산은 src/tag_select.cpp): dock id(마커 번호)가 있으면 그 태그만 본다.
     getStagingPose 는 id 를 받지 않고 검출 목표는 id 가 비어 있어, 그때는 최근 보인 태그 중 목표 도크 자세에 가장 가까운 것을 골라
     그 도킹 동안(재시도 포함) 계속 쓴다. 예전에는 staging 추정·멈춰서 확인·yaw 고정이 마지막 검출의 첫 태그를 써서 충전기 두 대가
     나란히 있거나 다른 태그가 보이면 staging 축이 다른 태그에서 나왔다. 언도킹(isTagCloseAhead)은 최근 보인 태그 중 하나라도 카메라 바로 앞이면 붙은 것으로 본다
              │
              ▼
  [ 3단계: 충전 패드 접촉 및 충전 전류 감지 ] (tetra_power_driver)
```

## 범퍼 접촉 도킹과 접점 뒤 범퍼 풀기 (2026-12-10)

**범퍼 접촉 도킹**(`bumper_as_contact`, 충전 도크 `src/bumper_contact.cpp`, 작업대 도크 `src/lift_bumper.cpp`, 공용 ROS 쪽 `src/bumper_contact_tracker.cpp`,
순수 판단 `include/tetra_docking/bumper_contact.hpp`·`test/test_bumper_contact.cpp`): 충전 신호(docking_status)가 없는 도크(작업대, 신호선이 끊긴 충전기)는
도킹 방향 범퍼(`bumper_mask`, 앞 1·M 뒤 8) 눌림을 도착으로 본다. 관제가 도킹 위치 설정 '범퍼로 도킹 확인'으로 목표 직전에 켜고 끈다(TetraSingleManagement `dock-bumper-contact.ts`).
`bumper_topic` 이 빈 인스턴스(S·SM)는 켜는 요청을 이유와 함께 거부한다.
- 켜면 자세 판정(docking_threshold·docked_by_depth·포트 깊이)을 쓰지 않는다. 기준은 getRefinedPose 가 돌려준 도크 자세(감싸서 남김, 마지막 구간 보정은 옆으로만 옮겨 깊이는 같다).
- 도크 축 깊이가 도크 자세 `bumper_contact_window`(0.15 m) 앞보다 깊고 옆으로 0.3 m 안에서 `bumper_contact_hold`(0.1 s) 넘게 눌리면 도착 + 0 속도. 충전 도크는 isCharging 도 참(신호를 기다리지 않음).
- 그보다 앞에서 눌리면 다른 것에 닿은 것: 충전 도크는 예전 bumper_guard(bumper_grace 뒤 905), 작업대 도크는 getRefinedPose 에서 바로 0 속도 + 905.
- 접근 중(기준 자세 0.25 s 안) 도크 자세를 `bumper_contact_overtravel`(0.05 m) 넘게 지나도 안 눌리면 0 속도 + 905. 도킹 서버는 목표를 0.25 m 더 안쪽에 둬 v_linear_min 으로 계속 민다.
- 접근 속도는 플러그인이 못 바꾼다(도킹 중 파라미터 mutex). 관제가 이 목표만 도크 자세에서 0.02 m/s 가 되게 제어기 값을 넣는다. 휠 드라이버 bumper_stop 은 눌린 동안 전진을 막는다.
- 도크 앞 범위에서 hold 보다 짧게 눌렸다 풀려도(0.5 s 안, 접근 중일 때만) 도착이다 (`BumperMonitor::tapped`). 휠 드라이버(bumper_stop)는 한 번 눌리면 0·후진 명령까지 전진을 막아
  튕겨 풀린 범퍼가 다시 눌리지 않는다 (실기 M 2026-12-16: 작업대 끝에서 잠깐 눌린 뒤 40 초 서 있다 시간 초과). 범위 밖의 짧은 눌림은 예전처럼 튐으로 본다.
- 언도킹: Jazzy 는 먼저 isDocked 를 본다. 범퍼가 눌려 있으면(접근 중이 아니라 지나침 검사는 없음) 도크에 있는 것으로 보고 staging 까지 후진한다.

**접점 뒤 범퍼 풀기**(`contact_backoff`, 충전 도크 `src/contact_settle.cpp`, 상태 기계 `src/contact_settle_plan.cpp`·`test/test_contact_settle.cpp`, H·MH 켬):
접점이 온 뒤 바퀴가 1~2 cm 더 굴러 범퍼가 눌린 채 서는 일(웹 범퍼 경고·LED 보라)을 없앤다.
- 어디서: Jazzy 도킹 서버는 isDocked(접점) 뒤 waitForCharge 에서 controller_frequency 로 isCharging 만 부르고 속도를 내지 않는다(성공·취소 때 0 을 낸다).
  isCharging 이 주기마다 한 걸음 몰고, 끝날 때까지 "충전 아님"을 돌려준다. 그래서 성공은 범퍼가 풀린 뒤에만 나가고 서버와 명령이 다투지 않는다.
  isDocked 로 버티는 방법은 그 사이 서버가 getRefinedPose·제어기로 계속 앞으로 밀어 쓰지 않았다.
- 순서: 0.3 s 서서 기다림 → 범퍼가 안 눌렸으면 끝(움직이지 않음) → `contact_backoff_speed`(0.02 m/s)로 범퍼 반대쪽으로 → 풀리면 0.2 s 확인 → 끝.
  접점이 0.1 s 넘게 끊기면 도크 쪽으로 되돌아가 접점이 오면 끝. 범퍼가 눌린 채 접점이 끊기면 더 움직이지 않는다(휠 드라이버가 눌린 쪽을 막아 되돌아갈 수 없다).
  상한 `contact_backoff_max`(0.03 m)·`contact_backoff_timeout`(4 s, wait_charge_timeout 8 s 안), 거리는 `contact_backoff_frame`(odom) TF 로 잰다.
- 이번 접근에서 한 번, 접근 명령으로 막 구르던 때(contact_stop 과 같은 1 s 창)에만 시작한다. 충전기에 서 있다가 받은 목표의 확인에서는 움직이지 않는다.
  서버가 0.2 s 넘게 isCharging 을 안 부르면(취소·끝) 그만둔다. 도는 동안 contact_stop 의 0 속도는 내지 않는다(settle_active_).
- EDU(범퍼·접점이 거의 같이 닿음)·M(후진 도킹, 뒤 범퍼에서 앞으로)은 실기 확인 전이라 끔.

## 작업대 도크 (TetraLiftDock: 싣기·내리기·워크스테이션)

관제가 LOAD·UNLOAD·WORKSTATION 위치로 `tetra_lift_load_dock`·`tetra_lift_unload_dock` 을 요청한다. 2026-12-08 부터 모든 모델 navigation YAML 에 있다
(예전에는 M·H 에만 있어 다른 모델은 그 위치로 도킹하면 dock plugin 을 못 찾았다).
- **검출 방식**(src/lift_detection.cpp): 충전 도크와 같은 `detection_source` 값과 같은 판단(`detection_source.hpp` `DetectionTopics`·`checkDetectionSourceValue`, 테스트 있음).
  관제가 작업대 위치마다 목표 직전에 SetParameters 로 넣는다 (그 작업대 도크 하나에만). 실행 중에 바꿀 수 있고, 토픽이 없는 방식은 이유와 함께 거부한다.
  - 마커(tag·aruco·ar_track_alvar): `<접두어><마커 번호>` TF(충전 도크와 같은 `aruco_frame_prefix`·`alvar_frame_prefix`). `tag_tf_as_detection` 이면 충전 도크처럼
    `external_detection_*` 를 적용해 도크 자세로 쓰고(H·MH·EDU·S·SM), 끄면 예전처럼 마커 자세 그대로(M). 이제 `dock_pose_` 를 채워 도착 판정이 된다(예전에는 비어 있어 판정이 안 됐다).
  - `lidar` = **ㄷ 자 포트**(아래, `pocket_scan_topic`). 충전 도크의 V 자 홈이 아니다. 그 모드일 때만 스캔을 구독한다.
  - `lidar_line`: 충전 도크와 같은 LineDockTracker. 처음 기준은 등록된 작업대 위치, 놓치면 `line_lost_timeout`(1 s) 동안 마지막 자세, 도착은 `line_docking_threshold`(0.02 m).
  - **마커 마지막 구간**(2026-12-16, `src/lift_marker_guide.cpp`, 판단 `include/tetra_docking/marker_guide.hpp`·`test/test_marker_guide.cpp`): 마커는 작업대 안쪽 끝에 있어 들어갈수록 영상보다 커져 놓치거나
    일부만 보인 채 틀어진 자세가 나온다. `marker_trust_distance`(0 = 끔) 안이면 새 검출을 버리고 이번 도킹에서 전에 믿은 도크 자세(도킹 서버 프레임)로 간다(안 보여도 같다).
    `marker_center` 면 `pocket_scan_topic` 을 마커 방식에서도 구독해, 도크 자세 앞 `marker_center_distance` 안·로봇이 `marker_center_max_yaw` 안으로 나란할 때 양옆 여유(외곽에서 `marker_center_side_reach` 안의 점)가
    같아지게 도크 자세를 옆으로 옮긴다(최대 `marker_center_max_shift`, 평활 `marker_center_filter_coef`, 못 재면 지난 값). 방향은 마커 그대로. H 는 켰다가 2026-12-22 껐다 (다리 사이 여유 판독이 튀어 도크 자세를 ±10 cm 흔들었다, 입구 앞 정렬로 대신함).
    1 초마다 INFO 로 믿은 마커의 도크 자세와, 가운데 맞추기 동안 로봇의 도크 앞 거리·옆·각·양옆 여유·옮긴 양을 남긴다("Lift dock guide:").
  - **마커 입구 앞 정렬**(2026-12-22, `marker_align`·`marker_use_registered_yaw`, `src/lift_marker_align.cpp`, 계산 `include/tetra_docking/marker_dock_average.hpp`·`test/test_marker_dock_average.cpp`):
    실기 H 작업대 4: 마커 위치는 벽 위 중심 2~4 cm 안이었지만 방향이 등록 방향(라이다로 잰 벽과 0.1° 안 직각)보다 6~9° 틀어져 도크 축이 접근 지점에서 옆 13~37 cm,
    graceful 제어기가 다리 사이로 28° 꺾어 들어가다 다리 끝에 부딪쳤다. `marker_use_registered_yaw` 면 external_detection 이동량을 마커 방향이 아니라 등록 작업대 방향(getStagingPose 가 받은 자세를 TF 로 옮김)으로 더한다
    (둘 차이가 `marker_registered_yaw_max_diff` 넘으면 마커 방향). `marker_align` 이면 초기 인식 동안 서서 새 마커 검출(TF 시각이 바뀐 것, 믿는 거리 밖)을 평균해
    입구(도크 자세 − `pocket_insert_depth`)를 정하고 lidar 포트와 같은 `alignBeforeEntry`(pocket_align_* 값)로 축 위 입구 앞에 곧게 선 뒤, 마지막 평균 도크 자세를 이번 도킹 동안 고정한다.
    서버 재시도는 정렬 없이 고정 자세를 이어 쓴다. H 켬, initial_perception_timeout 45 s.
    2026-12-22 고침 (실기 H 12:39, 정렬 3 번이 매번 축 반대쪽 2~3 cm·±1.3° 로 끝나 905, 재시도는 60 초 시간 초과):
    - 정렬 중 refineFromMarker 가 false 면 refineLiftPose 가 SimpleNonChargingDock(등록 자세, true)로 넘어가, 도킹 서버가 초기 인식을 바로 끝내고
      graceful 제어기 명령을 정렬 명령과 같은 cmd_vel 에 같이 냈다. 이제 정렬 중(`markerAligning`)에는 false 다 (마커를 볼 때까지 초기 인식에 머문다).
    - 등록 방향은 도킹 한 번 동안 처음 고정 프레임(odom)으로 옮긴 값을 쓴다 (`registered_yaw_fixed_`, 새 목표의 getStagingPose 가 지움).
      정렬 주행마다 AMCL 이 map→odom 을 고쳐 축이 돌았다.
    - 정렬이 실패해도 그때 평균을 고정하고(`lockMarkerAverage`), 재시도 getStagingPose 는 로봇이 입구 앞·등록 축 근처(옆 0.15 m·0.15 rad, 앞 끝이 입구 1.2 m 안)면
      지금 자리를 staging 으로 준다 (`retryStagingHere`, 판단 `canRetryBeforeEntry`). Jazzy resetApproach 가 조금 앞의 staging 으로 후진하려 돌다 60 초를 넘겼다.
    - H `pocket_align_accept_lateral` 0.03 (기본 0.02 는 M 여유).
    2026-12-22 12:55 다시 실패 (정렬 2 번째 주행이 23 초 동안 안 끝나 정렬 시간 초과):
    - **카메라 영점**: RealSense 컬러 영상은 로봇 가운데에서 옆으로 치우쳐 있어, 마커 도킹은 충전 도크처럼 관리자 '도킹 영점'만큼 옮겨 들어가야 한다
      (사용자가 여러 번 짚음. 이 로봇 영점 y +40 mm). 작업대 도크에는 영점이 없었다: 이제 `dock_offset_y`·`_yaw` 를 선언하고 마커 도크 자세에 더한다
      (`src/lift_marker_offset.cpp`, applyExternalDetection 안. x 는 쓰지 않음: 깊이는 범퍼·포트가 정함, 라이다 방식은 적용 안 함). 관제가 충전 도크와 같은 값을 그 작업대 도크·서버에 넣는다.
    - 정렬 주행이 `pocket_align_stall_time`(2 s) 넘게 3 mm·0.3° 도 못 나아가면 서서 다시 잰다 (`alignProgressed`). 주행 중 2 초마다 남은 거리·각·명령을,
      서서 검출을 3 초 넘게 기다리면 몇 장 받았는지를 로그로 남긴다. H 주행 허용 `pocket_align_xy_tolerance` 0.012·`_yaw_tolerance` 0.02 (기본 0.008·0.012 는 무거운 H 가
      최소 회전 0.05 rad/s 에 돌지 않아 못 맞춘 것으로 봄). **실기 확인 전.**
    2026-12-22 13:15 다시 (도킹은 됐지만 7 도 비뚤게 섬, 지도 기록 offset 7.06°): 로봇은 플러그인 축대로 곧게 들어갔다(입구 -0.18°, 범퍼 옆 -0.006 m).
    축 방향인 등록 방향을 odom 으로 옮길 때 AMCL 방향이 약 7 도 틀려 있었다 (map→odom 방향이 13:15 179.5° → 13:16 186.6° → 13:30 193.7°).
    **뒤 벽 방향 `marker_wall_yaw`**(`src/lift_marker_wall.cpp`, 계산 `include/tetra_docking/marker_wall.hpp`·`test/test_marker_wall.cpp`, H 켬):
    입구 앞 정렬에서 서 있을 때 `pocket_scan_topic` 스캔을 등록 자세 기준으로 옮겨 선분을 찾고(line_dock 의 extractLineSegments),
    등록 자세 앞 0.2~2.5 m·옆 0.6 m 안, 등록 방향에 수직에서 `marker_wall_max_diff`(0.26 rad) 안, `marker_wall_min_length`(0.4 m) 넘는 가장 긴 선분의 법선을
    이번 도킹의 방향으로 한 번 고정한다(그때까지 모은 마커 평균은 버림). 못 찾으면 예전처럼 등록 방향. 들어가는 중에는 바꾸지 않는다. 앞으로 도킹하는 로봇만.
    13:30 스캔: 뒤 벽 0.85 m·RMS 4.5 mm, 벽 법선 -2.9°·다리 안쪽 면 -3.1°·-1.9° 로 서로 1° 안 (그때 AMCL 축은 약 3° 틀림). **실기 도킹 확인 전.**
    2026-12-22 13:57 다시 실패 (ㄷ 자 왼쪽 다리를 밀며 들어감, 범퍼 안 눌림 1908, 바퀴가 헛돌아 바퀴 방향만 30° 어긋남. IMU 는 회전 시험에서 AMCL 과 1~2° 안으로 정상):
    마커 + 카메라 영점(y +40 mm)으로 구한 도크 자세가 다리 사이 가운데보다 약 9 cm 왼쪽이었다 (14:40 스캔: 등록 자세 기준 다리 안쪽 면 +0.47 / -0.555 m, 가운데 -0.04 m.
    13:16 성공은 등록 위치보다 왼쪽 4.5 cm 에 섰다). **다리 사이 가운데 `marker_pocket_center`**(`pocketCenter`, marker_wall.hpp, H 켬): 뒤 벽을 재는 같은 스캔에서
    벽 법선과 나란하고 벽 앞에 있는 선분 중 간격이 `pocket_inner_width` ± 0.08 인 왼쪽·오른쪽 짝(가운데가 등록 축 `marker_pocket_center_max_offset` 0.25 m 안)을 찾아
    가운데선을 이번 도킹 동안 고정하고(`pocket_center_locked_`, 재시도도 이어 씀), 마커 도크 자세의 좌우와 방향을 그 선에 맞춘다(`snapToPocketAxis`, 깊이는 마커).
    그래서 작업대 마커 도킹에서는 영점 y 가 좌우에 영향을 주지 않는다. 다리를 못 보면 예전처럼 마커 위치. 서 있을 때만 잰다. **실기 도킹 확인 전.**
    2026-12-22 15:3x 다시 실패 (다리는 찾음: 안쪽 면 +0.470 / -0.564, 가운데 -0.047, 정렬 0.004 m·-0.95°): 마커 방향이 벽 축보다 -22~-29° 틀려(AR 태그 자세 모호성)
    `marker_registered_yaw_max_diff` 를 넘었다고 external_detection 이동량(-0.62 m)을 마커 방향으로 더해, 도크 자세가 약 4.6 cm 얕아졌다(좌우·방향은 snapToPocketAxis 가 고쳤지만 깊이는 아님)
    → 범퍼가 눌리기 전에 '도크 자세 5 cm 지나도 안 눌림'(1908). 이제 벽·다리로 축을 잰 뒤(`wall_yaw_locked_ || pocket_center_locked_`)에는 차이와 상관없이 축 방향으로 더한다
    (applyExternalDetection `measured_axis`). 이어진 서버 재시도는 정렬 없이 staging 에서 비스듬히 들어가 왼쪽 다리에 닿았다(비상정지) → 관제가 작업대 목표의 max_retries 를 0 으로 넣는다 (dock-retry.ts).
    2026-12-22 15:49 도킹 성공(범퍼 눌림 때 축에서 0.5 cm)이지만 삐딱하게 섬: graceful 제어기가 그 옆 오차를 범퍼 바로 앞에서 몇 도 꺾음으로 바꿨다
    (충전 도크가 approach_shaping.cpp 로 막던 것과 같은 현상, 작업대 도크에는 없었다). **마커 마지막 구간 heading 우선**(`marker_heading_priority_near/far`, H 0.15/0.40,
    `src/lift_bumper.cpp` shapeMarkerFinalApproach, 순수 `include/tetra_docking/heading_priority.hpp`·`test/test_heading_priority.cpp`): 고정한 마커 도크 자세로 들어갈 때
    far 부터 목표를 로봇의 옆 위치로 옮겨 near 안에서는 도크 방향만 맞추며 곧게 들어간다. 범퍼 접촉 판단 기준은 옮기기 전 자세다. **실기 확인 전.**
    같은 도킹의 언도킹은 Jazzy 가 지금 로봇 자세 방향으로 staging 을 잡아 1.4 m 뒤에서 접근 지점 옆으로 14 cm 벗어났고, 그 옆 벽(로봇 옆면에서 26 cm)이
    collision_monitor 회전·후진 다각형(±0.70 m)에 걸려 다음 출발이 그 자리에서 움직이지 못했다 (16:34). **언도킹을 고정한 축으로**(`undockStagingOnAxis`, src/lift_pocket_align.cpp):
    이번에 마커로 고정한 도크 자세(고정 프레임) 0.3 m 안에서 언도킹하면 그 자세로 staging 을 잡아 graceful 제어기가 축 위로 물러난다. 재시작으로 기억이 없으면 예전처럼. **실기 확인 전.**
    2026-12-22 16:47 곧게 들어갔지만(축 옆 1 cm·방향 1° 안) '도크 자세를 5 cm 지나도 범퍼 안 눌림'(1908)으로 리프트를 안 올렸다. 지도 위치로는 15:49 범퍼가 눌린 자리와 같은 깊이였다:
    마커로 구한 깊이가 도킹마다 몇 cm 달라 H 작업대 `bumper_contact_overtravel` 을 0.15 로 늘렸고, 범퍼 판정 때 base 와 잰 뒤 벽 사이 거리를 남긴다(`logWallDistance`, 벽 기준 깊이로 바꿀 실측값).
    축을 따라 언도킹한 뒤(odom 으로 축 위 0.5°) 라이다로는 뒤 벽·왼쪽 다리가 11.5° 돌아 보였고 AMCL 도 같았다: odom 방향이 입구 정렬 뒤 약 10° 실제와 어긋났다(서 있을 때 자이로 영점 -0.005°/s 로 정상). 원인 미확인.
    2026-12-22 17:00 짐을 실었지만 같은 일 (bag `persistent/diagnostics/ws-dock-1657`): 들어가는 24 초 동안 바퀴 회전 속도 +0.5°/s, 스캔의 다리·뒤 벽·AMCL 은 약 +7°,
    IMU(iAHRS) 적분은 -0.5° 였다. 센서 안에서 느린 회전(약 0.3°/s)을 영점으로 흡수한다: 멈춘 뒤 -0.3°/s 가 10 초 동안 줄며 나온다 (/imu/data 원시값·장치 Euler yaw 모두).
    EKF 방향은 IMU 만 쓰므로 실제 회전을 놓쳤고, 제어기는 그 방향을 믿고 계속 돌아 7° 비뚤게 섰다 (적재 센서도 짐을 못 봤다). 언도킹도 같은 odom 축이라 비뚤었다.
    **들어가는 동안 축 따라가기**(`src/lift_marker_follow.cpp`, 계산 `include/tetra_docking/axis_follow.hpp`·`test/test_axis_follow.cpp`, marker_pocket_center 일 때):
    고정한 마커 도크 자세 기준으로 새 스캔마다 뒤 벽·다리를 재(measureWorkstation quiet) 방향·좌우·벽까지 깊이(고정 뒤 처음 잰 값 유지)의 차이를 0.3 씩 옮긴다
    (한 번에 6°·6 cm 넘게 다르면 버림). 언도킹 직전(undockStagingOnAxis)에는 서서 한 번 그대로(12°·10 cm 까지) 맞춘다. **실기 확인 전.**
- `marker_size` 도 선언만 한다(관제가 충전 도크와 같은 요청 모양으로 넣는다).
- `lift_action_mode` 음수면 도착해도 CN 을 보내지 않는다 (리프트가 적재 장치가 아닌 MH 허리·리프트 없는 EDU·S·SM, 관제가 장치를 움직인다).

## 리프트 포트(ㄷ 자) 라이다 도킹 (TetraLiftDock detection_source: lidar, H·M)

`detection_source: lidar` + `pocket_scan_topic` 이면 태그 대신 스캔으로 포트 두 다리 안쪽 면을 직선으로 맞춰 입구·축을 구하고
(`src/pocket_detection.cpp`, 순수 계산·`test/test_pocket_detection.cpp`), 입구에서 `pocket_insert_depth` 안쪽을 도크 자세로 낸다 (`src/lift_pocket.cpp`).
- 처음 사전 자세는 지도에 등록한 LOAD/UNLOAD 위치(짐 뜨는 자리), 이후는 지난 검출(odom 에 평활). 입구를 넘은 뒤 다리가 가려지면 기억한 값으로 들어간다.
- 외곽 꼭짓점이 입구를 넘을 때 다리 안쪽 면에서 `pocket_entry_margin` 안이면 0 속도 + FailedToControl.
- 스캔 점이 외곽에서 `pocket_min_side/front_clearance` 안이면 0 속도로 서서 기다리고, 새 스캔 2 장이 연달아 깨끗하면 이어서 들어간다
  (2026-12-16, `src/lift_pocket_wait.cpp`, 판단 `include/tetra_docking/pocket_block_wait.hpp`·`test/test_pocket_block_wait.cpp`).
  `pocket_blocked_timeout`(10 s, 0 이면 예전처럼 바로) 안에 안 풀리거나 기다리는 동안 스캔이 `pocket_scan_timeout` 넘게 끊기면 FailedToControl.
  예전에는 잠깐 잡힌 점 하나로 905 가 났고 M 작업대 서버는 재시도가 없어 다리 사이에 선 채 있었다. getRefinedPose 안에서 기다린다:
  Jazzy 는 접근 중 false 면 바로 904, true 면 graceful 제어기가 v_linear_min 으로 계속 민다. 그 사이 서버가 취소를 못 보므로 취소는 길어야 이 시간만큼 늦다.
  막힌 로그(WARN)에 외곽에 가장 가까운 점의 base 좌표를 남긴다(같은 자리에 자꾸 생기면 라이다 마스크 구역으로 지운다).
- 범퍼로 도착을 보는 작업대(`bumper_as_contact`)는 도크 자세 앞 `bumper_contact_window`(0.15 m) 안까지 들어오면 여유가 모자라도 서지 않고 범퍼가 눌릴 때까지 민다
  (2026-12-16, `include/tetra_docking/pocket_stage.hpp`·`test/test_pocket_stage.cpp`. 실기 M: 앞 0 cm·오른쪽 0.8 cm 에서 서서 기다리다 10 초 뒤 905, 범퍼가 안 눌림).
- 도킹 중이 아닐 때(getRefinedPose 2 s 넘게 없음) 기억한 포트 안에 몸이 들어가 있으면 isDocked 가 참이다 (`src/lift_pocket_stand.cpp`). Jazzy UndockRobot 은 isDocked 가 거짓이면
  "Robot is not in the dock" 로 움직이지 않아, 다리 사이에서 실패했거나 도착 뒤 시간이 지나면 언도킹이 듣지 않았다. 이때는 리프트 CN 을 보내지 않는다.
- **관제가 알려 준 포트 안**(2026-12-22, `<dock>.assume_docked`, `standingByRequest`): 포트 기억은 메모리라 docking_server 가 다시 뜨면(관제 재시작) 다리 사이에 선 로봇도 isDocked 가 거짓이었다
  (실기 H 작업대 4: 언도킹이 움직이지 않았고 Nav2 BackUp 은 다리를 충돌로 봤다). 관제가 등록 작업대 축 위에 선 로봇을 보면 UndockRobot 직전에 켠다. 처음 isDocked 를 물은 자리에서 0.3 m 안에 있는 동안 참이고,
  켠 뒤 5 s 안에 언도킹이 시작되지 않거나 시작하고 45 s 가 지나면 스스로 잊는다(남아 있으면 다음 DockRobot 이 '이미 도크에 있음'으로 움직이지 않고 끝난다). 관제도 언도킹 뒤 끈다. getRefinedPose(도킹)도 끈다.
- 앞 끝이 입구 0.10 m 앞까지 온 뒤(costmap 충돌 검사가 꺼지는 곳)에는 새 스캔이 `pocket_scan_timeout`(0.3 s) 넘게 없어도 0 속도 + FailedToControl (`pocketScanStale`).
  예전에는 스캔이 끊기면 여유 검사가 돌지 않고 `pocket_lost_timeout` 은 입구 앞에서만 걸려, 기억한 자세로 눈을 감고 들어갔다.
- 도착은 포트 축 깊이로 판정하고 바로 0 속도를 낸다. 그 뒤 `lift_action_mode`(H 2 = 최대) CN 명령.
- 다리 사이에서는 도킹 서버 costmap 충돌 검사가 다리를 충돌로 보므로 H `dock_collision_threshold` 를 insert_depth + footprint 앞 + 0.1 로 넓혔다 (Jazzy 는 실행 중 못 바꿈).
- 빠져나올 때는 관제가 같은 도크 종류로 UndockRobot 을 보내 staging_x_offset 만큼 곧게 후진하고, 접근 지점(지도의 흐린 동그라미)까지 남으면 관제가 BackUp 으로 마저 간다 (TetraSingleManagement `lift-port-departure.ts`·`dock-exit.ts`).
- 포트 치수(`pocket_inner_width`·`pocket_leg_length`·`pocket_insert_depth`)는 현장 실측값을 `tetra_config` navigation_h.yaml 에 넣는다.
- **입구 기준 `pocket_reference`**(2026-12-14, M): `entrance`(기본, 다리 앞 끝) | `back_wall`(안쪽 끝 벽 − `pocket_leg_length`). M 전방 SICK(+-124°)은 다리 사이로 들어가면
  다리 앞 끝이 시야 뒤로 빠져, 다리 기준이면 보이는 첫 점이 로봇과 같이 앞으로 와 입구·도크 자세가 계속 깊어졌다. 벽 기준이면 사전 프레임에서 벽을 먼저 재고(`min_wall_points`)
  다리 띠를 그 5 cm 앞에서 끊어 남은 다리를 다 쓴다(보이는 다리가 짧아 M 은 `pocket_min_leg_span` 0.15). 벽이 안 보이면 "back wall not seen".
- **입구 앞 정렬 `pocket_align`**(2026-12-15, M, `src/lift_pocket_align.cpp`, 계산 `src/pocket_align_plan.cpp`·`test/test_pocket_align_plan.cpp`): 다리 사이 여유가 양옆 4.5 cm 라
  graceful 제어기가 AMCL staging 에서 비스듬히 들어가면 입구에서 걸렸다(축에서 약 10 cm 옆). 초기 인식 동안 getRefinedPose 가 false 를 돌려주며 플러그인이 직접
  포트 축 위, 앞 끝이 입구 `pocket_align_distance` 앞인 자리로 회전 → 직진 → 회전(planDirectStagingStep, odom, local costmap 충돌 검사)하고, 멈춰서 다시 재
  축에서 `pocket_align_accept_lateral`·`_yaw` 안일 때만 도크 자세를 낸다. 3 번·`pocket_align_timeout` 넘으면 905. 서버 재시도는 초기 인식이 없어 정렬할 수 없어 M 작업대 서버는 max_retries 0.
- M 은 이 도크를 기본 docking_server(후진)가 아니라 tetra_config 의 전진 서버 `lift_docking_server` 로 쓴다 (tetra_config CONTEXT, 관제 `lift-dock-server.ts`).

## tetra_docking 소스와 테스트

- 계산만 하는 코드는 ROS 없이 테스트한다: `src/tag_search_plan.cpp`(탐색 단계·가운데 맞추기·탐색 상태),
  `include/tetra_docking/dock_geometry.hpp`(태그 → 도크 오프셋 회전), `src/tag_view.cpp`(영상 투영·표본 평균),
  `src/direct_staging_plan.cpp`(staging 직접 주행의 회전·직진·회전, 충돌 검사 표본), `src/tag_select.cpp`(도킹할 태그 고르기),
  `src/pocket_detection.cpp`(리프트 포트 검출·진입 여유·스캔 끊김), `src/line_dock.cpp`(라이다 직선 추출·직선 기준 도크 자세),
  `include/tetra_docking/detection_source.hpp`(검출 방식 이름·마커 프레임·인스턴스마다 쓸 수 있는 방식),
  `include/tetra_docking/bumper_contact.hpp`(범퍼 접촉 도착 판단·범퍼 값), `src/contact_settle_plan.cpp`(접점 뒤 범퍼 풀기 상태 기계).
  `colcon test --packages-select tetra_docking` (`test/`, ament_cmake_gtest).
- 로봇에 명령을 내거나 TF 를 읽는 쪽은 `tag_search.cpp`, `refined_pose.cpp`, `tag_dock_estimate.cpp`, `tag_staging.cpp`, `direct_staging.cpp` 다.
  새 계산을 넣을 때는 위 순수 함수 쪽에 두고 테스트를 붙인다.
- 각도 차이는 `angles::normalize_angle` 로 구한다 (파일마다 따로 만들지 않는다).
