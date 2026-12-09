# tetra_drop_detection — 턱·계단·낭떠러지 감지 (2026-12-09)

앞을 보는 깊이 카메라 점구름에서 **10 cm 이상 올라가는 턱**과 **10 cm 이상 내려가는 턱·계단·낭떠러지**를 찾아
Nav2(local·global costmap, collision_monitor)가 장애물로 보게 하는 점구름(`/drop_detection/obstacles`)을 냅니다.

TETRA 의 2D 라이다는 바닥에서 약 0.25 m 높이를 훑어 15 cm 턱은 그 아래로 지나가고, 내려가는 턱은 "바닥이 없는 것"이라 어느 센서에도 장애물로 찍히지 않습니다.
STVL·복셀 레이어도 바닥을 높이로 걸러 내므로 빈 바닥은 볼 수 없습니다. 그래서 전용 검출기가 필요합니다.

## 한 곳의 코드 (Husky 와 같이 씀)

검출 알고리즘은 Husky(`tetra_dependency/tetra_husky`, 2026-12-09)에서 먼저 만들어 실제 창고 바닥으로 오검출을 맞춘 것을 그대로 옮겨 왔습니다.

| 모듈 | 내용 | 쓰는 곳 |
|---|---|---|
| `step_edges.py` | 올라가는 턱(이웃 10 cm 칸 높이 차) · 내려가는 턱(모서리 뒤 그림자 낙차 H·L/d + 증거 + 폭 30 cm) | TETRA `drop_detector`, Husky `front_obstacles.py` |
| `edge_memory.py` | 표시를 odom 에 기억 (2 프레임 확인, 카메라 사각지대에서는 유지) | 둘 다 |
| `ground_plane.py` | RANSAC 바닥 평면, 사원수·좌표 변환, 연결 성분, 복셀 중심 | 둘 다 (Husky `slope_math`·`ground_obstacles` 가 다시 내보냄) |
| `pipeline.py` | TETRA 한 프레임 처리: 복셀(5 cm) → 바닥 맞춤 → 검출 → 기억 → 점 4 개로 펼치기 | TETRA |
| `drop_node.py` | ROS 노드 `drop_detector` | TETRA |
| `raycast.py` | 시험용 광선 추적 점구름 | 시험·도메인 77 점검 |

Husky 는 `tetra_drop_detection` 에 exec_depend 합니다. 검출을 고치면 **두 패키지 시험을 모두** 돌립니다.

## 모델별 지원 (센서가 바닥을 보는가)

카메라 높이·자세는 TF(base_footprint ← 광학 프레임)에서 읽습니다. 아래 수치는 URDF(H 는 실기 TF 로 확인)와 D455 160x120(fy 97 px) 기준입니다.

| 모델 | 앞 3D 센서 | 카메라 (x, 높이, 아래로) | 가장 가까이 보이는 바닥 | 지원 |
|---|---|---|---|---|
| H | RealSense D455, `/camera1/depth/color/points` (브링업 기본 켬) | 0.397 m, 0.195 m, 0° | 카메라 앞 0.31 m = base 0.71 m (앞 범퍼 0.434 m 에서 0.28 m 앞) | **예** |
| MH | RealSense D455, 같은 토픽 (기본 켬) | 0.366 m, 0.203 m, 0° | base 약 0.69 m | **예** |
| M | RealSense, 같은 토픽 (2026-12-09 부터 기본 켬) | 0.175 m, 0.10 m, 0° | base 0.34 m 이지만 1 m 에서 바닥을 6.9°, 1.5 m 에서 4.3° 로 스침 | 아니오 (너무 낮음, 아래) |
| S | RealSense, 같은 토픽 (2026-12-09 부터 기본 켬), MID360 은 3D 브링업에서만 | 0.135 m, 0.234 m, 0° | base 0.51 m (1 m 에서 15.2°) | **예** (2026-12-09, 실기 미시험) |
| EDU | Kanavi R270 `/points2` (1 채널, 수평 0.27 m) + RealSense(도킹 컬러용, 점구름 꺼짐) | R270 은 바닥을 못 봄 | — | 아니오 |
| SM | Kanavi R270 (1 채널) + RealSense(깊이 꺼짐) | — | — | 아니오 |

R270 은 수직 1 채널(시야 1°)이라 바닥을 볼 수 없습니다. EDU 는 RealSense 점구름을 켜면 하드웨어로는 가능하지만 켜지 않았습니다.

**M·S 평가 (2026-12-09, 광선 추적, URDF 장착값, 처음 찍히는 거리 = 모서리의 base x)**: 아래는 0.05 m/프레임(0.75 m/s)으로 다가가며 정지 다각형 min_points 6 이 처음 넘는 거리.
깊이 잡음(0.8 %·z²) 시퀀스도 거의 같다 (괄호).

| 모델 | 15 cm 내림 턱 | 낭떠러지 1 m | 15 cm 올림 턱 | 정지 다각형 앞 끝 (0.45 m/s 이상) | 1 m/s 로 다가갈 때 범퍼 앞 여유 |
|---|---|---|---|---|---|
| H | 1.80 (1.90) | 1.70 (1.65) | 2.60 (2.95) | 1.15 | 약 0.1 m |
| S | 1.70 (1.75) | 1.40 (1.35) | 2.50 (2.60) | 0.87 | 0.87 − 0.60 − 0.1675 = 약 0.10 m |
| M | 1.55 (1.55) | 1.55 (1.55) | 2.30 (2.40) | 0.92 | 0.92 − 0.60 − 0.22 = 약 0.10 m |

1 m/s 최악 정지거리 0.60 m 는 navigation_s.yaml collision_monitor 주석의 MH 식이다 (M·S 실측 아님). desired_linear_vel 0.8 이면 여유가 약 0.3 m 다.
S 낭떠러지는 카메라가 H 보다 0.26 m 뒤에 있어 `cliff_range` 1.3 m(카메라 기준)가 base 1.43 m 까지라 한 프레임으로는 base 1.4 m 부터 찍힌다 (1.5 m 는 아래 바닥이 안 보여 못 찍음).
평지·경사 8°·15°·5 cm 턱·3 cm 문턱·잡음·좁은 깊이 구멍·거울 점·바로 앞 벽은 S 도 표시 0 이다 (`test_step_edges_tetra.py`).

**M 을 넣지 않은 이유**: 깨끗한 광선 추적 숫자는 S 와 비슷하지만 (1) 카메라가 바닥에서 0.10 m 라 1~1.5 m 바닥을 4~7° 로 스친다. 광선 추적은 깊이가 늘 나온다고 보지만
D455 는 이 각도에서 바닥 깊이가 크게 비고, 비면 30 cm 폭 구멍이 낭떠러지로 찍힐 수 있다 (H 는 8~11°). (2) 잡음을 넣은 한 프레임 시험에서 15 cm 올림 턱을 5 번 중 4 번 3 표시 미만으로 놓친다 (S·H 는 5 번 모두 6 표시)
(턱 윗면이 카메라보다 높아 앞면만 보인다. 연속 프레임 기억으로는 2.4 m 에서 찍혔다). (3) 노드의 카메라 높이 검사(`camera_height_ok`, 0.1 m 이상)를 0.5 mm 차로 넘어 TF 가 조금만 달라도 노드가 프레임을 버린다.
M URDF 의 카메라 높이(base_link 와 같은 0.1005 m)는 실측이 아닐 수 있다: 실제 M 에서 TF 를 재고 더 높으면 다시 평가한다.

정지 여유 (H, 광선 추적 한 프레임, 모서리의 base x): 낭떠러지 0.8~1.7 m, 15 cm 내림 턱 0.8~1.8 m, 15 cm 올림 턱 0.8~1.9 m(띄엄띄엄 2.6 m 까지)에서 찍힙니다.
내림은 카메라에서 `cliff_range` 1.3 m 안이거나 아래 바닥이 보여야 하는데, 카메라가 낮아 1.8 m 너머에서는 아래 바닥 줄이 모자랍니다.
H 정지 다각형 앞 끝은 1.15 m(0.45 m/s 이상)이고 1 m/s 최악 정지거리는 0.60 m 라, 1 m/s 로 낭떠러지에 다가가면 범퍼 앞 약 0.1 m 에서 섭니다 (H desired_linear_vel 0.8 이면 약 0.3 m).
RPP 충돌 검사(costmap)가 그 전에 감속·정지시키는 것은 실기에서 본다. 처음 찍히는 거리는 `test_pipeline.py` 로 고정했습니다.
표시는 odom 에 남아 모서리가 카메라 사각지대(base 약 0.7~1.0 m 안)로 들어가도 유지됩니다.

## Husky 와 다른 값 (낮고 수평인 TETRA 카메라)

| 파라미터 | TETRA | Husky | 이유 |
|---|---|---|---|
| `lower_ground_window` | 0.30 | 0.15 | 카메라가 0.2 m 로 낮아 15 cm 아래 바닥이 0.17 m 간격의 줄로만 들어와 0.15 m 안에 2 점이 모이지 않았다 (광선 추적: H 에서 1.5 m 15 cm 내림 턱을 놓침) |
| `recheck_margin` | 0.30 | 없음 (`view_test`) | 보이는 바닥 가장 앞 0.3 m 는 "다시 볼 수 없는 곳"으로 쳐 표시를 잊지 않는다: 모서리 앞 바닥이 보여야 검출되기 때문 |
| 출력 | base_footprint, 표시 하나에 점 4 개 | base_link, 점 1 개 | H·MH collision_monitor min_points 6: 폭 30 cm 턱(표시 3 개)도 세우려고 |
| 입력 | 원래 RealSense 점구름을 노드가 5 cm 복셀로 줄임 | rtabmap point_cloud_xyz 5 cm | 같은 임계값을 쓰려고 |

나머지(`max_step_height` 0.10, `max_range` 2.5, `cliff_range` 1.3, `min_edge_cells` 3, 기억 2 프레임 확인·2 s·3 m)는 Husky 와 같습니다. 노드 파라미터로 모두 바꿀 수 있습니다.

## 켜기

`tetra_navigation2/launch/navigation_launch.py` → `drop_detection_setup.py`:

- 런치 인자 `drop_detection:=true` (기본값은 환경변수 `TETRA_DROP_DETECTION`, 없으면 **false**). 허용 모델은 h·mh·s 뿐이고 다른 모델은 거부 로그만 남깁니다.
- 켜면 `drop_detector` 노드를 띄우고 `params/drop_detection/enabled.yaml` 로 collision_monitor 의 `drop_cloud` 소스를 켭니다.
- local·global costmap `obstacle_layer` 의 `drop_cloud` 는 모델 YAML 에 늘 있습니다(표시만, 지우기 없음). 노드가 없으면 조용할 뿐입니다.
- **켜면 카메라가 Nav2 정지 조건이 됩니다**: 점구름이 1 s 넘게 끊기면 collision_monitor 가 세웁니다 (일부러, 죽은 카메라를 "턱 없음"으로 보지 않게). 노드는 5 s 마다 경고를 남깁니다.
- 잘못된 표시로 멈췄으면 `ros2 service call /drop_detector/clear_memory std_srvs/srv/Trigger`.

**기본이 꺼짐인 이유**: 실제 턱·계단으로 시험하지 않았고, 실기 H 는 충전기에 붙어 있어 바닥을 거의 보지 못해(충전기가 0.2~0.4 m 앞) 실제 바닥 오검출을 확인하지 못했습니다.
TETRA 카메라는 Husky 보다 낮고 수평이라 1~1.3 m 바닥을 8~11° 로 스치므로, 광택 바닥에서 폭 30 cm 넘는 깊이 구멍이 1.3 m 안에 생기면 낭떠러지로 보고 설 수 있습니다.

## 실기에서 확인할 것

1. 실제 바닥(사무실·광택 타일·에폭시)을 1~2 분 주행하며 `/drop_detection/obstacles` 가 비어 있는지 (`ros2 topic echo --field width`). 표시가 나오면 위치를 RViz 로 본다.
2. 15 cm 계단 위·아래, 하역장 끝: 0.3·0.6·0.8 m/s 로 다가가 정지 위치(앞 범퍼와 모서리 거리). 멈춘 뒤 10 초 기다려도 표시가 남는지.
3. 경사로(입구 램프)·문턱(2~3 cm)·케이블 덮개: 서지 않아야 한다.
4. **도킹**: 충전기 앞면이 올라가는 턱으로 찍힌다 (실기 녹화 재생: base x 0.78 m 에 표시 2~4 개). 라이다가 이미 보는 자리와 같지만 켠 상태로 도킹·작업대 도킹이 끝까지 되는지 본다.
5. CPU: 노드가 프레임마다 numpy 로 처리한다 (H 녹화 재생 15 Hz 를 따라감). 실기에서 `top` 으로 본다. 켜면 H 는 RealSense 점구름을 계속 만든다.
6. **S**: 위 1~5 를 S 에서도 본다. S 는 앞으로 도킹하므로 켠 채 충전기 앞면 표시와 도킹이 끝까지 되는지, 실제 TF(camera1 높이 0.234 m)가 URDF 와 같은지.

## 시험

```bash
cd ros/src/tetra_util/tetra_drop_detection && python3 -m pytest test/      # 광선 추적 H·MH·S 장착, 잡음, 광택 구멍·거울 점, 연속 프레임 기억 (약 3.5 분)
cd ros/src/tetra_dependency/tetra_husky && python3 -m pytest test/          # Husky 장착 (같은 검출 코드)
cd ros/src/tetra_config && python3 -m pytest tetra_bringup/test/test_drop_detection.py   # Nav2 연결·런치 선택
```

도메인 77 에서 확인 (2026-12-09): 합성 H 카메라 + 단독 collision_monitor(navigation_h.yaml), 0.6 m/s 명령
— 꺼짐: 통과 / 켜짐·평지: 통과 / 켜짐·0.9 m 앞 낭떠러지: STOP / 켜짐·0.9 m 앞 15 cm 턱: STOP / 켜짐인데 노드 없음: STOP(invalid source).
실기 H 녹화(충전 중, 111 프레임)를 같은 노드로 재생: 내려가는 턱 표시 0, 충전기 앞면 표시 2~4 개.
