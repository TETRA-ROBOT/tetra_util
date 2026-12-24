# tetra_person_follow — 사람 따라가기 인식 노드

웹관제 '사람 따라가기'의 인식 부분이다. 사람을 찾고 한 명을 잠가 위치를 낸다. **로봇을 직접 움직이지 않는다.**
주행은 관제 API 가 Nav2 로 한다 (`behavior_trees/person_follow.xml` + `goal_update`, 움직임 관문을 거침).
전체 설명·안전·실기 시험 절차는 `TetraSingleManagement/docs/PERSON_FOLLOW.md`.

브링업에 넣지 않는다. API 가 창을 열거나 시작할 때 `ros2 run tetra_person_follow person_follower --ros-args -p ...` 로 띄우고 끝나면 끈다.

## 모드 자동 고르기 (`mode: auto`)

지금 실제로 들어오는 입력(최근 2 초 도착 주기)으로 정한다. 1 초마다 다시 본다.

| 모드 | 필요한 것 | 위치 | 사람 확인 |
|---|---|---|---|
| fusion | 라이다 + 컬러 + 컬러 camera_info + 검출 모델 + TF | 라이다 | 카메라 상자 (시야 밖은 라이다 규칙) |
| camera | 컬러 + 깊이 + 두 camera_info + 모델 + TF | 깊이 | 카메라 상자 |
| lidar | 라이다 + TF | 라이다 | 다리 모양 |

- 살아 있음: 스캔 3 Hz·영상 2 Hz 이상이고 마지막 메시지가 1 초 안.
- 순서 fusion > camera > lidar. 라이다·카메라가 다 살아 있으면 늘 fusion 이라, camera 는 라이다가 없을 때만 뽑힌다.
- 내리기(fusion → lidar)는 바로, `degraded_from` 에 원래 모드. 올리기는 입력이 3 초 이어져야 한다.
- 관리자가 모드를 정했는데(forced) 안 되면 다른 모드로 몰래 바꾸지 않고 `none` + `forced_unavailable`.
- SM 은 깊이가 꺼져 있어도 fusion 이 된다 (거리는 라이다). M 은 RealSense 기본 꺼짐이라 보통 lidar.

## 인터페이스

| 이름 | 종류 | 내용 |
|---|---|---|
| `/person_follow/status` | std_msgs/String JSON, reliable, 5 Hz | `state`(idle·locked·lost), `mode`, `requested_mode`, `mode_reason`, `degraded_from`, `lost_reason`(not_seen·ambiguous·sensor_lost), `sensors`, `target`{id, x, y(map), distance, bearing, confidence, age_s, source}, `candidates`, `stamp` |
| `/person_follow/target` | geometry_msgs/PoseStamped (map), 10 Hz | 잠근 사람이 보일 때만. 방향 = 로봇 → 사람 |
| `/person_follow/lock` | std_srvs/Trigger | 앞쪽(±35°, 1.5 m 안) 가장 가까운 사람을 잠근다. 실패 message: no_sensor·no_person·not_confirmed·ambiguous |
| `/person_follow/release` | std_srvs/Trigger | idle 로 |

`mode_reason`: fusion_ready, no_camera, no_detector, no_camera_info, no_lidar, no_depth, no_tf, forced, forced_unavailable, no_sensor.

파라미터: `mode`, `scan_topic`(H·MH `/scan_merge`, 나머지 `/scan`), `color_topics`(쉼표 목록, 3 개까지. 비우면 `color_topic`), `color_topic`(`/camera1/color/image_raw`), `depth_topic`(`/camera1/depth/image_rect_raw`),
`*_info_topic`(비우면 같은 폴더의 camera_info), `base_frame`·`track_frame`(odom)·`global_frame`(map), `model_dir`, `camera_rate_hz`(8),
`lock_max_range`(1.5), `lock_half_angle_deg`(35), `ambiguity_margin`(0.4), `lost_timeout`(1.0), `max_range`(6).

## 계산 (ROS 없이 `test/`)

- `scan_people.py`: 점 사이 거리로 덩어리 나누기 → 다리(5~25 cm) 둘이 10~60 cm 면 사람, 25~70 cm 둥근 덩어리도 사람, 외다리는 신뢰 낮음, 곧은 덩어리(벽)는 버림.
- `camera_people.py`: MobileNet-SSD(VOC, person=15). 깊이는 컬러에 정렬돼 있지 않아(H·MH 160x120) 상자를 정규 좌표로 깊이 영상에 옮겨 상체 중앙값.
  상체 HSV 히스토그램으로 같은 사람인지 본다.
- `fusion.py`: 카메라 시야 안인데 사람 상자가 없는 라이다 후보는 잠글 수 없고 신뢰 0.2 (책상·의자 다리, 기둥).
- `feet.py`: 깊이에서 바닥 위 6~30 cm 점을 스캔처럼 만들어 발·다리 한 쌍을 찾는다. `camera_set.py`: 카메라마다 따로 처리해 합친다.
- `tracker.py`: odom 등속 칼만, gate 0.6 m(+1 m/s × 놓친 시간, 최대 1.5 m), 옷 색이 다르면 붙이지 않음, 구별 못 할 두 사람이 0.5 초 → lost(ambiguous), 1 초 못 보면 lost(not_seen).
- `mode_select.py`: 위 표.

시험: `cd tetra_person_follow && PYTHONPATH=$PWD python3 -m pytest test` (모델 시험은 `TETRA_PERSON_MODEL_DIR`·`TETRA_PERSON_TEST_IMAGE` 가 있을 때만).

## 검출 모델

`scripts/fetch_person_model.sh [폴더]` 가 chuanqi305/MobileNet-SSD(MIT, 23 MB)를 `~/.local/share/tetra/person_detector` 에 받는다 (sha256 확인).
찾는 순서: 파라미터 `model_dir` → `$TETRA_PERSON_MODEL_DIR` → `~/.local/share/tetra/person_detector` → 패키지 share `models/`.
없으면 자동 모드는 lidar 다 (`mode_reason: no_detector`). OpenCV 4.6 dnn 으로 돌아 새 pip 의존이 없다. 300x300, 2 스레드 약 30 ms (Core Ultra 9 185H).
YOLOv5/v8 은 AGPL 이라 쓰지 않았다.
