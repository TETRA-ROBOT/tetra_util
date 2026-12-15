# tetra_line_follow

웹관제 '선 따라가기'(메뉴 제어 → 선 따라가기)의 인식 노드 `line_follower`(노드 이름 `tetra_line_follower`).
앞 컬러 카메라에서 고른 색·폭의 바닥 선(테이프·페인트)을 찾아 중심선을 경로로 낸다. **로봇을 움직이지 않는다**:
주행은 관제 API 가 Nav2 FollowPath 로 한다 (`TetraSingleManagement/docs/LINE_FOLLOW.md`). 브링업에 넣지 않고 API 가 필요할 때만 띄운다.

## 계산 (ROS 없음, `test/`)

| 단계 | 파일 | 내용 |
|---|---|---|
| 색 | `color_spec.py` | HSV. 이름(black·white·yellow·red·blue·green) 또는 `#rrggbb`. 채도가 낮은 색은 밝기·채도로만 본다. `tolerance`(0~1) 를 올리면 색상 폭↑, 채도·밝기 하한↓ |
| 바닥 투영 | `floor_geometry.py` | 화소 광선 → base_footprint z=0. `max_range_m`(2.5 m) 보다 먼 행(지평선 쪽)은 보지 않는다 |
| 선 고르기 | `line_extract.py` | 덩어리마다 영상 행의 가로 구간 양 끝을 바닥으로 옮겨 중심선 y=f(x)(1·2차)와 폭(중심선에 수직, 중앙값)을 잰다 |
| 한 장 | `pipeline.py` | 320 px 로 줄여 처리 (2 m 앞 5 cm 테이프도 7 px) |

덩어리를 버리는 까닭(`lost_reason`): `width_mismatch`(|폭−width_m| > max(1.2 cm, 50 %)), `too_short`(0.25 m·5 행 미만), `crosswise`(앞 방향과 60° 넘게 비스듬함),
`too_far`(가까운 끝이 1 m 밖: 윤나는 바닥의 조명·LED 반사가 지평선 쪽에서 세로 줄로 보인다, 실기 M 영상), `no_color`(색이 맞는 화소 없음).
선이 여럿이면 따라가는 중에는 지난번 선과 옆 거리가 가까운 것, 처음에는 로봇 가운데에 가까운 것을 고른다.
`end_ahead`: 선의 먼 끝이 보이는 바닥 안에서 끝남 (위로 끝까지 이어지거나 옆으로 영상 밖에 나가면 아님).

## 토픽·파라미터

| 이름 | 내용 |
|---|---|
| Sub `image_topic` | `/camera1/color/image_raw` (모든 모델 RealSense 이름 camera1), 센서 QoS·최신 1 장 |
| Sub camera_info | `camera_info_topic`, 비우면 image_topic 옆 `camera_info` |
| TF | `base_frame`(base_footprint) ← 카메라 광학 프레임, `global_frame`(map) ← base_frame (영상 시각, 없으면 최근) |
| Pub `/line_follow/status` | String JSON: `found, lost_reason, confidence, line{lateral_offset_m, heading_error_rad, width_m, length_m, near_m, far_m, end_ahead}, candidates, settings, sensors{image{topic,alive,rate_hz}, camera_info, tf_ok}, stamp`. 처리한 영상마다, 영상이 없어도 2 Hz |
| Pub `/line_follow/path` | nav_msgs/Path (global_frame), 선을 찾은 영상마다, 가까운 끝 → 먼 끝 5 cm 간격 |
| Pub `/line_follow/debug_image` | bgr8 처리 크기, 색 맞은 화소 자홍·중심선 초록·찾는 범위 노란 줄. 구독자가 있을 때만 `debug_rate_hz`(5) |
| `color` `width_m` `tolerance` `max_range_m` | 실행 중 set_parameters 로 바꿀 수 있다 (하나라도 틀리면 모두 거절) |
| `process_rate_hz` | 10 |

## 시험

```bash
cd ros/src/tetra_util/tetra_line_follow && PYTHONPATH=$PWD python3 -m pytest test
```

합성 영상(`test/synthetic.py`)은 실기 M 앞 RealSense(바닥 위 10 cm, 수평, fx 609) 값으로 바닥 선을 그린다.
실기 M 영상 한 장(2026-12-15, 가로로 지나가는 파랑·노랑 선)에서는 어느 색으로도 선을 찾지 않았다(가로 선·반사 거름).
그 영상의 노랑 테이프는 화이트밸런스 때문에 H 35·S 53 이라 `yellow` 기본 허용(0.5)으로는 안 잡히고 1.0 이면 잡힌다.

## 한계

- 카메라가 낮고(M 10 cm) 수평이라 멀리 갈수록 한 행이 길어진다. 2.5 m 밖은 보지 않는다. 로봇 바로 앞 약 0.45 m 는 보이지 않는다.
- 렌즈 왜곡은 camera_info 계수로 편다(RealSense 컬러는 0). 겹쳐 그리기는 왜곡을 무시한다.
- 바닥 색과 비슷한 선 색(붉은 바닥의 빨강)은 채도 하한으로만 가른다.
