# snu_taxi_actuation

SNU Taxi 스택의 **공용 구동 층**입니다. 모든 local planner(`planner:=sampling | rl`)는 같은 출력
(가속도, 곡률)을 내고, 이 패키지가 그것을 하위 제어기 명령으로 바꿉니다. planner만 바꿔 끼우면
입력과 출력, 구동이 모두 같습니다.

```
               입력 (두 planner 공통)                                출력 (두 planner 공통)
/localization/<ego>/odometry           ─┐
/perception/<ego>/route/center  ─┼─> planner ─> /planning/<ego>/command ─> actuation ─> /control/<ego>/command
/perception/objects             ─┤   (sampling | rl)  PlannerCommand          (20 Hz)      ControlCommand
/route_planner/<ego>/goal_request      ─┘                    (accel, curvature,                    └─> 하위 제어기 ─> CARLA 어댑터
                                                              stop_request)
```

- `PlannerCommand` (`snu_taxi_interfaces`): `accel` [m/s²], `curvature` [1/m, 좌회전 +], `stop_request`.
- 두 planner 모두 (a, κ)를 직접 냅니다. 샘플링 planner는 이 패키지의 `tracking.track()`(pure pursuit)으로
  자기 경로에서 κ를 구합니다.

## 노드

### `actuation_node`
`/planning/<ego>/command` → `/control/<ego>/command` (20 Hz).

- **조향**: 대칭 4WS 역상 `δf = atan(κL/2)`, `δr = −δf` (L = 2.5 m, ±30°).
- **속도**: 명령 가속도를 적분한 속도 기준 `v_ref`(측정 속도 ±1 m/s 안, `v_max` 이하)를 `v_target`으로
  보내고, `accel` = 명령 가속도를 보냅니다.
  - 속도 PI는 기본으로 꺼져 있습니다(`speed_kp` = `speed_ki` = 0). 속도 피드백은 플래너 층에 있고
    (RL은 매 결정마다 속도를 관측, 샘플링 planner는 속도 P항), 두 번째 속도 루프는 평탄로에서 과제동을 냈습니다.
    launch 인자 `actuation_speed_kp`, `actuation_speed_ki`로 켭니다.
  - PI를 켜면: 적분은 차가 기준보다 0.5 m/s 넘게 느릴 때(급가속 지연)는 멈춥니다. 과속 쪽은 계속 적분합니다.
  - `v_ref`가 `v_max`에 닿으면 가속 feedforward를 끕니다.
- **경사 보상**: 하위 제어기의 페달 맵은 평지 기준이므로 `g·sin(pitch)`를 빼서 보냅니다(odometry pitch,
  ROS에서 + = 내리막). 차체 pitch라서 제동 중 앞쏠림도 내리막으로 읽힙니다(알려진 한계). 내리막 보상은 0–2 m/s에서 서서히 켭니다. 정지 상태의 브레이크는 중력과 균형을
  맞추지 않고 차를 그냥 잡아 두기 때문입니다.
- **정지**: `stop_request`, 0.5 s 넘게 명령 없음, 가속도 ≤ −5 m/s², 정지 상태에서 감속 명령이면
  `stop_request`를 보냅니다.

| 파라미터 | 기본값 | |
|---|---|---|
| `wheelbase`, `delta_max_deg` | 2.5, 30 | launch가 차량 값으로 넣음 |
| `v_max`, `a_max` | 10, 8 | launch: `v_max` = sampling은 `vehicle_v_max`(v_max:=), rl은 제한속도×1.2. `speed_cap_mps`가 있으면 그 값 + 1 |
| `speed_kp`, `speed_ki` | 0, 0 (끔) | launch: `actuation_speed_kp`, `actuation_speed_ki` |
| `grade_compensation` | true | |
| `command_timeout` | 0.5 s | |

### `tracking.track()` (라이브러리)
경로와 속도·가속도·곡률 프로파일, 차량 자세에서 (a, κ)를 구하는 pure pursuit 함수
(전방 거리 3 m + 0.6 s·v, 최대 12 m). 샘플링 planner가 κ 계산에 씁니다.

## 실행

`snu_taxi_ad_carla.launch.py`가 항상 이 노드를 띄웁니다.

```bash
ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py                     # sampling (기본)
ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py planner:=rl goal_x:=106.15 goal_y:=137.81
```

## 테스트

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test
```
