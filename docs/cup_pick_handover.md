# 컵 잡기, 컵 핸드오버(양방향), 붓기, 내려놓기

2026-11-10~11 작업 기록. 로봇에서 `1` → `6` → `7`, 그리고 셀 집기부터 `2` → `3` → `4` → `5` → `6` → `7` → `8`
→ `9` → `0` 순서로 동작을 확인했습니다. 전체 데모(`d`)에서는 `PICK_CUP` 뒤에 `HANDOVER_CUP` → `POUR_CUP` →
`HANDOVER_CUP_BACK` → `PLACE_CUP` → `RETURN_INITIAL`로 이어집니다. 이 단계들은 자동 재시도·재개가 없고, 실패하면
그 자리에서 멈춥니다(남은 동작은 메뉴로).

## 전체 흐름

```
6  /pick_cup        왼손이 컵을 옆에서 잡아 4 cm 들어 올림 (MoveIt 컵 모델을 왼손에 부착)
7  /handover_cup    왼손 → 오른손 컵 넘김, 끝나면 오른손이 컵을 든 상태로 정지
8  /pour_cup        오른손이 바구니 위에서 100°로 기울여 오른쪽으로 이동하며 130°까지 붓고 넘김 자세로 복귀
9  /handover_cup_back  오른손 → 왼손 컵 넘김, 왼손이 컵을 든 채 정지, 오른손은 초기 자세
0  /place_cup       왼손이 6번에서 집은 자리에 컵을 세우고, 열린 손을 삽입 전 자세로 뺀 채 정지
```

셀 핸드오버(`3`, `d`의 HANDOVER)는 마지막에 `giver_home`으로 오른팔을 초기 자세로 되돌립니다. 이후 바구니에 남은
셀을 확인하려면 초기 자세가 필요하고, 컵 넘김 목표도 오른팔이 초기 자세에 있다고 가정하고 풀었기 때문입니다.
Pilz PTP의 관절 직선 경로는 `basket_table`을 지나므로 메뉴 `1`과 같은 OMPL을 씁니다.

`/handover_cup`은 `handover.yaml`의 시퀀스 세 개를 `CupHandoverMotion`이 이어서 실행합니다.

| 시퀀스 | 단계 | 플래너 |
|---|---|---|
| `cup_left_to_right` | `cup_ready`(왼손은 컵을 든 채 넘김 자세로, 오른손은 잡는 위치 20 cm 뒤로 동시에) | `dual_joint` 관절 직선 한 번(플래너·경유 없음) |
| (`CUP_CONTACT_SCENE`) | 오른손 손가락·손바닥과 컵의 접촉 허용 | 장면 변경 |
| `cup_left_to_right_grasp` | `cup_insert`(오른손 직선 접근) → `receiver_close` | Pilz LIN, 그리퍼 |
| (`CUP_DETACH`, `CUP_ATTACH`) | MoveIt 컵을 왼손에서 떼어 오른손에 붙임 | 장면 변경 |
| `cup_left_to_right_release` | `giver_release`(왼손 열기) → `cup_retreat`(왼손 12 cm 후퇴) | 그리퍼, Pilz LIN |

접촉 허용을 삽입 직전에만 적용하는 이유: 허용을 시퀀스 시작 전에 걸었을 때 오른팔이 이동 중에 컵에
부딪혀도 계획이 통과했습니다.

오른손 경유 자세 없음(2026-11-23): 80 mm 바구니 때는 초기 자세 → `cup_ready` 관절 직선에서 오른손 손가락이
`basket_wall_y+`에 닿아(t 0.23) 경유 자세 `cup_ready_via`를 거쳤습니다. 낮은 v2 바구니(35 mm)에서는 양팔을
한 번에 보내는 직선이 사전 충돌 검사와 로봇 실행을 통과했고, 경유보다 자연스러워 경유를 뺐습니다.
움직이기 전 런타임이 스무딩한 경로 전체를 장면과 대조하므로, 바구니가 다시 높아져 닿으면 움직이지 않고 실패합니다.

## 데모에서 6 → 7 멈춤 없이 잇기 (2026-11-30)

`d`/`l`에서만 씁니다(`demo.blend_cup_lift_into_handover: true`, `cup_handover_continuous: true`일 때).
메뉴 6, 7 단독 실행은 그대로입니다.

```
PICK_ATTACH → PICK_HANDOVER_SCENE (오른손–컵 접촉 허용)
            → PICK_TO_HANDOVER: [PICK_LIFT 4 cm, cup_ready, 오른손 삽입]을 한 궤적으로
HANDOVER_CUP → CUP_HANDOVER_GRASP (receiver_close부터) → DETACH/ATTACH → release
```

- 리프트는 지금처럼 관절 직선 + TCP 직선 검사(`exit_along_line`: 끝에서 서지 않고 같은 방향으로 빠져나감).
  휘는 구간은 `cup_ready`뿐이며, 여기서는 `strict_objects`로 컵 검사가 엄격합니다. 이은 궤적 전체를
  움직이기 전에 `validate_smooth_path`로 검사합니다.
- 0번이 쓰는 `lifted_joints`는 계획된 리프트 끝 관절값(`planned_step_end`)입니다. 없으면 PICK_CUP 실패.
- 움직이기 전 거절: `Cup lift does not blend into the handover: ...` 로그 → `PICK_HANDOVER_REVOKE`로 접촉 허용을
  되돌림 → 기존 리프트(LIN 대체 포함) → 7번은 평소대로.
- 움직인 뒤 실패·취소: 그 자리 정지, 자동 복구 없음. 재개(`r`)할 수 없습니다(PICK_CUP을 다시 시작하지 않음).
- 헤드: `PICK_CUP/PICK_TO_HANDOVER`에서 `look_middle`.
- 확인 로그: `Cup phase PICK_HANDOVER_SCENE -> PICK_TO_HANDOVER`, `HANDOVER_CUP starts at the grasp`,
  6→7 멈춤은 `tools/measure_stops.py`.

## 오른손 → 왼손 컵 넘김 (`/handover_cup_back`)

`CupHandoverMotion`을 주는 손 `right`로 하나 더 만들어 `cup_right_to_left` 세 시퀀스를 실행합니다. 정방향 넘김의
자세·경로를 거꾸로 씁니다(새 IK 없음).

| 시퀀스 | 단계 | 정방향 대응 |
|---|---|---|
| `cup_right_to_left` | `receiver_open`(왼손 열기 확인) | 시퀀스가 비면 안 되므로 둔 단계 |
| (`CUP_CONTACT_SCENE`) | 왼손 손가락·손바닥과 컵의 접촉 허용 | 같음 |
| `cup_right_to_left_grasp` | `cup_insert`(왼손 LIN, 0.384 −0.059 0.964) → `receiver_close`(0.8) | `cup_retreat`의 반대 |
| (`CUP_DETACH`, `CUP_ATTACH`) | 컵 모델을 오른손에서 왼손으로 | 같음 |
| `cup_right_to_left_release` | `giver_release` → `cup_retreat`(오른손 LIN 20 cm 뒤) → `giver_via` → `giver_home` | `cup_insert`의 반대, 이어서 초기 자세로 |

로봇에서 `6` → `7` → `8` → `9`가 첫 시도에 통과했습니다(빈 컵).

## 내려놓기 (`/place_cup`, `PlaceCupMotion`)

`PickCupMotion`이 성공할 때 남긴 `PickRecord`(손, 삽입 전 TCP, 잡은 TCP, 들어 올린 뒤 관절값)를 거꾸로
씁니다. 새 IK가 없고, 컵을 집었던 자리에 그대로 돌려놓습니다.

| 단계 | 내용 | 무엇의 반대 |
|---|---|---|
| `PLACE_CARRY` | 기록된 들어 올린 관절값으로 PTP(0.3) | `cup_carry` |
| `PLACE_LOWER` | 잡은 TCP + `pick.place_clearance`(0.005)까지 LIN | `PICK_LIFT` |
| `PLACE_OPEN` | 그리퍼 열기(내린 뒤에만) | `PICK_CLOSE` |
| `PLACE_DETACH` | 컵 모델을 손에서 떼어 그 자리에 둠, 손가락·손바닥 접촉 허용 | `PICK_ATTACH` |
| `PLACE_RETREAT` | 기록된 삽입 전 TCP까지 LIN | `PICK_INSERT` |
| `PLACE_CLEAR` | 손가락·손바닥–컵 접촉 허용을 다시 끔 (뒤이은 왼팔 복귀가 컵을 피하도록) | — |

- 기록은 노드 메모리에만 있습니다. `full_demo`를 다시 시작하면 사라지고 `NOT_READY`로 거부합니다. 실제 잡기를
  새로 시작하면 지워지고, 미리보기는 지우지 않습니다.
- 끝나면 왼손은 열린 채 삽입 전 자세에서 멈춥니다. `1`이 초기 자세로 보내고 장면의 컵 모델을 지웁니다.
- 로봇에서 `6` → `7` → `8` → `9` → `0`이 첫 시도에 통과했습니다.

## 붓기 (`/pour_cup`, `CupPourMotion`)

시작할 때 최신 바구니 위치(`/demo/basket_pose`, 오른팔이 초기 자세일 때 `wrist_basket_init`이 갱신)와 오른손
TCP로 목표를 계산합니다(`pour_geometry.cpp`, 설정은 `config/demo.yaml`의 `pour.*`). 장면은 바꾸지 않습니다(컵은
오른손에 붙은 채). 취소하면 그 자리에 멈추고 되돌리지 않습니다.

| 단계 | 내용 | 플래너 |
|---|---|---|
| `pour_above` | 손을 컵 축 기준 −90° 돌려(앞쪽) 바구니 위로, 컵 바닥은 벽 위 3 cm | Pilz PTP(자세 목표) |
| `pour_lower` | 붓는 높이로 내림(필요할 때만, 기본 높이에서는 없음) | Pilz LIN |
| `pour_tilt` | TCP 고정, +y(오른쪽 → 왼쪽)로 130° 회전 | Pilz LIN plan-only → 원본 충돌 검사·실행 |
| `pour_hold` | 기울이기 끝점 도달·정지 확인 후 2초 대기 | 왕복 작업 내부 타이머 |
| `pour_untilt` | 이번 기울이기의 시작 관절값으로 복귀 | 저장 궤적의 정확한 시간 역전 |
| `pour_raise` | 내렸을 때만 올림 | Pilz LIN |
| `pour_return` | 시작할 때의 관절값으로 복귀 | Pilz PTP(관절) |

**sweep 모드** (`pour.sweep_enabled: true`, 2026-11-30 기본): 위 표는 `false`일 때(왕복) 동작입니다. sweep에서는
`pour_above`(세운 컵을 벽 위로) → [`pour_tilt`(높은 곳에서 85°까지 관절 직선) + `pour_lower`(립을 시작점 위로 곧장 내리며 95°로,
벽 위 `sweep_clearance` 0.025 m) + `pour_sweep_mid`(립을 시작·끝 목표의 가운데로, 110°) + `pour_sweep`(끝
TCP까지, 125°)] 한 팔 체인 → `pour_hold`(`sweep_hold` 1 s) →
[`pour_lift_mid` + `pour_lift`](끝 TCP에서 `max(sweep_lift 0.06, 필요한 raise)` 올리며 세우기) → `pour_return`.
sweep 두 구간은 Pilz LIN(위치 직선 + 자세 slerp)이고, 스무딩 후 립 점(TCP에 고정된 점)이 목표 직선에서 5 mm 넘게
벗어나거나 진행 방향 반대로 5 mm 넘게 움직이면 실행 전에 거부합니다(`Step::point_path`).
기울어진 끝에서 바로 관절 복귀하면 경로가 컵을 바구니 바닥·경사면으로 끌고 가서(2026-11-30 계획 검사) lift를 넣었고,
130°를 한 번에 세우는 LIN 목표는 로봇에서 IK 실패(-31)가 나서 두 구간으로 나눴습니다.
`config/speeds.yaml`의 `speeds.pour.sweep_tilt_lift_mid`(1.0/0.5)는 `pour_tilt`와 `pour_lift_mid`의 PTP
관절 직선 및 `pour_tilt`의 LIN 재시도에 적용합니다. `pour_lower`와 sweep 두 LIN 구간은 `speeds.pour.sweep_lin`(0.3/0.15),
`pour_lift`와 `pour_lift_mid`의 LIN 재시도는 `speeds.pour.tilt_lift_lin`(0.5/0.25)을 사용합니다.
촘촘한 LIN 기울이기는 jerk 제한 때문에 느렸습니다.
립 목표는 시작 `sweep_start_shift`(−0.03, 바구니 가운데에서 로봇 오른쪽 3 cm, 2026-12-10), 끝 `sweep_end_shift`(−0.11), 둘 다 림 안쪽 clamp.
`pour.*`를 바꾸면 `config/trajectories/pour_base.mcap`을 다시 만들어야 고정 궤적이 재생됩니다(설정이 다르면 실시간 경로). 체인이 움직이기 전 실패하면
같은 각도의 LIN 기울이기(세운 컵에서 시작점까지 LIN 하나)로, 그다음 끝 각도 115°, 100°로 재시도하고, `pour_lift_mid`(PTP)가 움직이기 전 실패하면 LIN `pour_lift_mid` + `pour_lift`로 한 번 더 시도한 뒤 실패합니다(컵은 바구니 위에 기울어진 채;
립이 낮아 제자리 세우기는 컵 바닥이 바구니 바닥에 닿으므로 fallback 없음). lift 뒤 `pour_return` 실패도 그대로 실패입니다.
체인 경로는 스무딩 후 실행 전에 충돌 검사됩니다. 로봇 실행(2026-12-01, 바구니 (0.402, −0.221) yaw 89.6°): 재시도 없이 성공,
합계 21.0 s(pour_above 2.8, 기울이기~sweep 9.9, hold 1.0, lift 1.9 + 2.6, 복귀 2.7).

**연속 복귀** (`pour.sweep_continuous_return: true`, 2026-12-02): hold 뒤 `pour_rise` + `pour_return_line`을 멈춤 없는
한 경로(실행기 mixed path)로 보냅니다. `pour_rise`는 끝 TCP에서 `sweep_rise`(0.11 m) 위, 바구니 안쪽(끝→시작)으로
`sweep_rise_inward`(0.06 m), 기울기를 `sweep_rise_untilt`(0.4)만큼 세운 자세로 가는 Pilz PTP 끝점 관절 직선
(`endpoints_only`, TCP 직선 허용 `sweep_rise_line_tolerance` 5 mm)이고, `pour_return_line`은 붓기 전 오른팔 관절로 가는
`dual_joint` 관절 직선입니다(왼팔 목표는 시작 직전 현재값, 왼팔은 움직이지 않음). 움직이기 전 실패하면
hold 없이 [`pour_lift_mid`(PTP) + `pour_lift` + `pour_return`], 그것도 움직이기 전 실패하면 LIN `pour_lift_mid` + `pour_lift` +
`pour_return`입니다. 움직인 뒤 실패는 재시도 없이 실패(컵이 기울어진 채일 수 있음). 결과 detail의 `return:`에 쓴 복귀
(continuous / PTP lift / LIN lift)를 남깁니다. 값은 `check_pour_plans` 격자로 골랐습니다(`docs/check_pour_plans.md`).

**고정 궤적 재생**은 `pour_fixed.enabled`로 켭니다(`config/demo.yaml`은 `true`). `full_demo.launch.py`와 `handover.launch.py`의
`pour_fixed_config` 기본값은 설치된 `config/pour_fixed_shake.yaml`(아래 털기 궤적)입니다. 실행 중 다음과 같이 켤 수 있습니다.

```bash
ros2 param set /handover_demo pour_fixed.speed_scale 0.5
ros2 param set /handover_demo pour_fixed.enabled true
```

메뉴 7 종료 자세에서 8번을 시작하면 저장 당시 설정, 바구니 프레임과 XY 거리(기본 30 mm), 시작 관절을 확인하고
최신 장면으로 매번 충돌을 검사합니다. 바구니의 Z와 yaw는 비교에서 제외합니다. 왼팔과 그리퍼 등 일정한 관절 열에는
최신 측정값을 사용합니다. `speed_scale`의 범위는 `(0, 1]`이며 기본값은 `1.0`입니다. 감속 시 홀드 시간도 늘어납니다.
검사를 통과하면 계획 요청 없이 저장 궤적을 한 번 실행합니다. 움직이기 전 거부는 `fixed trajectory not used` 이유와 함께
실시간 경로로 이어집니다. Execute 수락 뒤 실패하거나 취소하면 정지를 확인합니다. 이 경우 재시도와 자동 세우기는 없습니다.
`cup pour: fixed trajectory start`, `Prepare timing pour_return_line`, 상태의 `pour_hold` 등 단계 이름과 결과의
`return: fixed trajectory`로 확인합니다. 단계별 완료 로그 대신 하나의 완료 로그가 남으므로 `tools/pour_metrics.py`의
기존 구간별 집계는 재생에서 일부 구간을 표시하지 못할 수 있습니다.

**8번 감속 및 털기 궤적**이 기본입니다. 원본으로 되돌리려면 launch 명령에
`pour_fixed_config:=$(ros2 pkg prefix --share demo_1f)/config/trajectories/pour_base.mcap`을
추가합니다. 감속만 시험하려면 원본에서
`pour_fixed.speed_scale`을 `0.9`로 설정하면 됩니다.

기존 이동 구간의 속도는 90%입니다. 오른손 TCP를 원본 대비 `base_link` 기준
X −20 mm, Y +2 mm, Z +10 mm 보정합니다. `pour_lower` 끝에서 보정을 완료하고
`pour_rise` 전반까지 유지한 뒤 `pour_return_via` 끝까지 해제합니다.
+Y 쏠림을 줄이기 위해 하강 중 Y −32 mm를 추가로 적용하고, 이 추가 보정은
`pour_sweep_mid` 끝에서 약 −16 mm, `pour_sweep` 끝에서 0이 되도록 줄입니다.

125°에서 0.2초 멈춘 뒤 `pour_shake`에서 1.1초 동안 TCP를 Y +25 mm, Z +10 mm 옮기며
140°까지 기울입니다. 이 자세에서 Y −24 mm, Z +24 mm 대각선으로 올렸다가 되돌아오는
동작을 두 번 연속 수행하고, 1.1초 동안 125° 자세로 돌아옵니다.
첫 상승과 마지막 하강은 각각 0.63초, 중간 하강과 상승은 각각 0.49초입니다.
왕복은 2.24초, 기울기 전환을 포함한 털기는 4.44초, 전체는 16.28초입니다.
`pour_fixed.speed_scale`이 1.0일 때 방향 전환 시 계산상 Y와 Z 가속도 크기는
각각 약 0.60 m/s²입니다. 감속 시 가속도는 배율의 제곱에 비례해 줄어듭니다.
기존 설정 비교를 유지하므로 `pour.sweep_hold`는 바꾸지 않습니다. 실시간 계획으로 전환되면
위치 보정과 털기는 없습니다. 저장된 바구니 위치 기준으로만 계산한 후보입니다. 사용 전 컵이 부착된
장면에서 간섭을 확인하고 실제 셀 배출 효과는 별도로 확인해야 합니다.

기본 선택 파일 `config/pour_fixed_shake.yaml`의 `profile`은 `pour_fixed_shake_140.yaml`입니다.
각도별 YAML은 생성 설정이고 실제 관절 궤적은 `config/trajectories/pour_140.mcap`,
`config/trajectories/pour_180.mcap`에 한 번씩 저장합니다.
180° 궤적을 선택하려면 설치 후 launch 명령에 다음 인자를 추가합니다.

```bash
pour_fixed_config:="$(ros2 pkg prefix --share demo_1f)/config/pour_fixed_shake_180.yaml"
```

180° 버전은 125° 홀드 위치에서 1.8초 동안 TCP를 X −30 mm, Y +80 mm, Z +75 mm
옮기며 컵 입구를 아래로 돌립니다. 같은 대각선 왕복을 두 번 하고 1.8초 동안 되돌립니다.
전체는 17.68초입니다. 두 버전 모두 `end_angle_deg`는 털기 전 스윕 끝 각도인 125°입니다.

**8번 모션 수정 및 배포**

1. 소스의 `config/pour_fixed_shake_140.yaml` 또는 `pour_fixed_shake_180.yaml`을 수정합니다.
   `cycles`는 왕복 횟수, `stroke_m`은 털기 XYZ 이동량, `tip_angle_deg`는 털기 중 컵 각도입니다.
   위치는 `base_link` 기준 m, 시간은 10 ms 단위입니다. `speed`는 원본 이동 구간에 적용되며
   실행 시 전체를 감속하는 `demo.yaml`의 `pour_fixed.speed_scale`과 별개입니다.
2. ROS 2 Jazzy 환경에서 패키지 소스 루트를 기준으로 아래 명령을 실행합니다.
   생성에는 NumPy, SciPy, PyYAML, rosbag2_py와 MCAP 플러그인이 필요합니다.
   `check_pour_plans`가 저장하는 원본 `config/trajectories/pour_base.mcap`을 갱신했다면 두 버전을 모두 다시 생성합니다.

```bash
export SG2_TEST_URDF="$(ros2 pkg prefix --share demo_1f)/urdf/sg2_extended_grippers.urdf"
python3 scripts/generate_pour_shake.py --urdf "$SG2_TEST_URDF" --config config/pour_fixed_shake_140.yaml
python3 scripts/generate_pour_shake.py --urdf "$SG2_TEST_URDF" --config config/pour_fixed_shake_180.yaml
python3 test/test_pour_shake.py
```

3. 생성기는 관절 한계를 검사하고 임시 MCAP을 읽어 모든 값을 비교한 후 해당 파일을 교체합니다.
   YAML과 MCAP을 함께 버전 관리하고 패키지를 다시 빌드한 뒤 launch를 재시작합니다.
   오프라인 검사는 최신 장면의 충돌 검사와 실기 검증을 대체하지 않습니다.

원본 `pour_base.mcap`과 두 파생 MCAP에는 `/motion/trajectory` (`trajectory_msgs/msg/JointTrajectory`)와
`/motion/metadata` (`std_msgs/msg/String`, JSON) 각 한 건이 있습니다. launch는 파생 모션의 생성 설정과 원본 파일의
SHA-256 및 궤적 체크섬을 확인한 뒤 기존 C++ 검증기에 파라미터를 전달합니다.
파일 누락이나 해시 불일치 시 고정 재생은 거부되고 기존 실시간 계획으로 전환됩니다.
이 경우 털기가 빠지므로 로그의 `fixed trajectory not used`와 `return: fixed trajectory`를 확인합니다.
기존 형식의 전체 ROS 파라미터 YAML도 `pour_fixed_config`로 지정할 수 있습니다.

- 계산: 넘김 자세에서 컵 축은 TCP 4 cm 뒤, 컵 바닥은 TCP 12 cm 아래입니다. 130°에서 컵 입구가 바구니 중심에서
  오른쪽 5 cm(`shift: -0.05`), 벽 위 9 cm(`clearance: 0.09`)에 오도록 TCP를 정합니다. 바구니 (0.412, −0.247)에서
  생성 도구의 결과와 0.5 mm 안에서 같습니다(`PourGeometry` 테스트, 5 cm 높이로 비교).
- 높이 9 cm: 기울이는 동안 가장 낮은 점은 시작할 때의 컵 바닥이고, 이 높이면 그 바닥이 벽 위 3 cm 이상이라 컵이
  바구니 안으로 들어가지 않습니다. 5 cm일 때는 바구니를 돌리자(장축이 x, 안쪽 폭 y 0.21 m) `pour_lower`에서 컵이
  오른쪽 벽에 걸려 `-2`였고, 같은 위치에서 9·12 cm는 130°까지 통과했습니다(로봇 점검).
- 2026-11-27 134 mm 컵: 입구가 TCP 1 cm 위로 가까워져 9 cm에서는 컵 바닥이 벽 위 7 mm까지 내려가
  (`pour_raise` 23 mm) `clearance: 0.115`로 올렸습니다. 바닥이 벽 위 32 mm로 내려가는 동작이 없습니다(로봇 확인).
- 입구 목표는 측정한 바구니 방향 기준 안쪽 사각형(0.295 × 0.21 m)에서 3 cm 안으로 제한합니다(`inner_*`). 바구니를
  어떻게 돌려도 입구가 바구니 위에 있습니다.
- 실행기가 `pour_tilt` → `pour_hold` → `pour_untilt`를 하나의 작업으로 관리합니다. Pilz 원본 궤적의 관절 위치·시간·
  속도·가속도를 그대로 저장하며 실행 시각만 초기화합니다. 복귀는 이 원본의 정확한 시간 역전입니다.
  Ruckig·경로 단순화·TCP 형상 비교·추가 애플리케이션 속도·가속도·jerk 검사는 적용하지 않습니다.
  Pilz 계획 단계의 관절·속도·가속도 제한과 다른 모션의 `validate_smooth_path`는 유지합니다.
- 붓기 전용 충돌 검사는 원본 데이터 형식, 5차 보간 위치의 관절 범위, 양팔·부착 컵·주변 장애물을 확인합니다.
  최대 2 ms 간격을 유지하고 구간 경계 중복 샘플은 제거합니다. 정상 샘플에서는 접촉 정보를 계산하지 않으며,
  충돌한 자세에서만 접촉 링크 쌍을 다시 계산합니다.
- 원본과 복귀가 정확한 시간 역전인지 확인한 뒤, 같은 전체 장면·부착 물체·ACM·비이동 관절 상태에서 초기 검사를
  정방향 한 번으로 공유합니다. 유지 후에는 최신 전체 장면으로 복귀 충돌 검사를 다시 합니다.
  복귀에서 IK·MoveGroup·Ruckig를 호출하지 않습니다. 불완전한 미분값, effort, multi-DOF 응답은 거부합니다.
- 왕복 모드의 기울이기와 정확히 역전한 세우기에는 `speeds.pour.tilt_lift_lin`(0.50/0.25)을 적용합니다.
  2026-11-16 실물의 기울이기 3.298초(배율 0.60/0.30)를 약 0.5초 늦추기 위한 조정이며,
  변경 후 시간은 실측이 필요합니다. 접근과 마지막 관절 복귀는 각각 `speeds.pour.above`와
  `speeds.pour.return`(각 0.40/0.40)을 사용합니다. 선택적 하강·상승은
  `speeds.pour.round_trip_lower_raise`(0.08/0.02)를 적용하고 2초 동안 유지합니다.
- 메뉴 8 요청 수락부터 마지막 복귀 완료까지 15초 이내가 목표입니다. 접근·기울이기·세우기·마지막 복귀 각각 약 3초,
  유지 2초, 계획·검사·전환 약 1초가 초기 예산입니다. 15초 강제 종료나 성공 타이머는 추가하지 않습니다.
  단계별 기존 제한을 유지하며 실제 전체 시간과 실물 적합성은 사용자 로그로 확인합니다.
- `round trip:` 로그는 Pilz 편도 예정 시간, 초기·복귀 충돌 검사, 실행·정지 확인과 왕복 전체 시간을 기록합니다.
  `cup pour: total`은 요청 수락부터 접근·마지막 복귀를 포함한 전체 시간과 결과를 성공·실패·취소별 한 번 기록합니다.
- 양팔·유지 그리퍼·모델의 독립 관절 피드백을 검사합니다. 유지 그리퍼는 계획 시작 대비
  `held_gripper_start_tolerance`를 적용하며 새 위치 명령을 보내지 않습니다. 시작점 불일치는 자동 보정하지 않습니다.
- 기울이기 재시도: 실행 요청 전에 계획·왕복 검증만 실패하고 시작 상태가 유지됐을 때 115° → 100°로 다시 계획합니다
  (`fallback_angles_deg`, 90° 이상만). 취소·상태 이상·서비스 장애와 실행 요청 후 실패는 재시도하지 않고,
  후속 `pour_raise`·`pour_return`도 실행하지 않습니다. 정지가 확인되지 않으면 `STOP_UNCONFIRMED`로 차단합니다.
  결과 메시지에 실제 각도가 남습니다. 손목 관절 6 한계는 바구니 위치뿐 아니라
  `pour_above`에서 Pilz가 고른 팔 자세(IK 해)에도 달려서, 점검 도구가 130°를 통과시킨 위치에서도 로봇이 `-31`로
  실패한 적이 있습니다.
- 거부: 이번 실행에서 바구니를 한 번도 재지 못함, 오른손 TCP가 넘김 자세에서 2 cm 넘게 벗어남, 손이 수평이 아님.
- `scripts/generate_cup_pour_targets.py`는 새 설정의 도달·충돌을 미리 점검하는 도구로 남겼습니다(실행에는 쓰지 않음).
- 손 방향을 그대로(+y) 두면 바구니 위로 IK가 없습니다. −75° 이하로 돌리면 기울일 때 컵 몸통이 오른쪽 벽에 닿습니다.
- 로봇 결과(고정 목표 때): 60°에서는 내용물이 떨어지지 않았고, 130°(오른쪽 5 cm)에서 모두 바구니에 떨어졌습니다.

## 사용한 값

| 항목 | 값 | 근거 |
|---|---|---|
| 왼손 잡는 자세 | 방향 0°, 손끝 15° 아래, 컵 바닥 + 7.5 cm, 패드 중심이 컵 축을 2.5 cm 지남 | 수평(0°)이면 팔이 닿지 않음. 10~20° 기울이면 yaw −45°~+30°에서 모두 IK 가능 |
| 넘김 지점 | base_link x 0.38, y 0.0, 컵 바닥 z 0.88(2026-12-04 책상 74.5cm로 0.905) | 후보 12곳이 모두 통과해서 여유가 큰 가운데 값 |
| 왼손 넘김 자세 | 방향 −90°, 15° 기울임, 7.5 cm(2026-11-27: 메뉴 6 `grasp_height` 0.075, 자세 8 mm 낮춤) | 컵을 든 채 수직축으로만 90° 돌림(컵은 계속 세워짐) |
| 오른손 | 방향 +90°, 수평, 컵 바닥 + 12.4 cm(2026-12-04: z 1.013, 책상 74.5cm), 패드 중심이 컵 축을 1 cm 지남 | 2.5 cm는 `receiver_close`에서 충돌 판정 |
| 오른손 대기 | 잡는 위치 20 cm 뒤 | 12 cm는 경로가 컵·왼손과 충돌, 25 cm는 관절 7이 한계값, 30 cm 이상은 IK 없음 |
| 컵 | 높이 0.135, 바깥 반지름 0.0425(안 0.0375, 곧은 컵, 2026-11-30) | `approach.yaml`, `pick.yaml` |

### 컵을 바꾸면 다시 맞출 값

아래 값은 2026-11-30 컵(135 mm, 바깥 Ø85, 안 Ø75) 기준입니다. 컵 높이·지름이 바뀌면 함께 다시 정합니다.

| 값 | 위치 | 컵과의 관계 |
|---|---|---|
| `cup_height`, `inner_radius`, `wall_thickness`, `scene_radius` | `approach.yaml` | 인식 판정(±3 mm)과 MoveIt 컵 모델. 바깥 반지름 = 안 + 벽 |
| `inner_radius` 기본값, `cup_height` 기본값 | `launch/perception_test.launch.py`, `scripts/wrist_cup_init.py` | 손목 인식 노드. `cup_height`는 런치에서 넘기지 않음 |
| `offset_z` | `approach.yaml` | 메뉴 4 손 높이 = 입구 + 높이/2 + `offset_z` (지금 입구 위 약 32 mm) |
| `grasp_height`, `insert_depth` | `pick.yaml` | 메뉴 6 잡는 높이(0.075가 테이블 한계)와 깊이. 깊이를 늘리면 메뉴 7에서 오른손이 더 깊이 들어가 손가락끼리 부딪힘 |
| 메뉴 7 `left_target`·`right_target`, `cup_insert`·`cup_retreat` z | `handover.yaml` | 두 손이 컵을 잡는 높이(지금 왼손 75 mm, 오른손 약 124 mm). `scripts/shift_cup_receiver_height.py`로 다시 계산 |
| 메뉴 7 `left_target`·`cup_retreat` x, 메뉴 9 왼손 `cup_insert` x | `handover.yaml` | 컵을 오른손 중심에 맞추는 보정(지금 x 0.384, +4 mm, 2026-12-04). `scripts/shift_cup_receiver_height.py 0.004 --axis x --arm left`처럼 계산 |
| 메뉴 9 왼손 `cup_insert` y | `handover.yaml` | 메뉴 7 오른손이 컵을 −y로 끄는 만큼 깊게(지금 5 mm) |
| `lip_radius`, `grasp_height`, `clearance`, `axis_behind_tcp` | `demo.yaml` `pour` | 붓기 입구 위치와 바구니 벽 위 컵 높이(지금 바닥이 벽 위 약 32 mm) |
| `REAL_RADIUS`, `CUP_HEIGHT` | `scripts/generate_cup_pour_targets.py`, `scripts/cup_layout_check.py` | 점검·생성 도구 |

그리퍼를 끝까지 열어도 손가락 끝 간격은 92 mm(`gripper_table.yaml`)입니다. 잡는 높이의 컵 지름이 이보다 충분히 작아야 메뉴 6·7 삽입 때 스치지 않습니다(Ø90은 한쪽 약 1 mm, 지금 Ø85는 약 3.5 mm).

## 사용한 IK

**목표 관절값을 만드는 데는 MoveIt의 `/compute_ik`(KDL)를 썼습니다.**

- 솔버: `ffw_moveit_config/config/kinematics.yaml`의 `arm_l`, `arm_r` 그룹 모두
  `kdl_kinematics_plugin/KDLKinematicsPlugin`(search_resolution 0.005, timeout 0.005). 도구에서는 요청마다
  timeout 0.5 s를 지정합니다. 7축이라 같은 손 자세에 해가 여러 개이고, KDL은 수치 해법이라 **시작값(seed)에 따라
  해가 달라지고 해를 못 찾을 수도 있습니다.**
- 사용 방식: 실제 로봇의 현재 관절 상태를 seed로 쓰고, 이전 구간의 해를 다음 구간의 seed로 이어 넣습니다
  (`scripts/cup_layout_check.py`의 `check`, `line`). `avoid_collisions=false`로 IK만 풀고, 충돌은 해에 대해
  `/check_state_validity`로 따로 봅니다. 직선 구간은 2 cm·8° 간격으로 나눠 점마다 풉니다.
- 풀어서 YAML에 적은 것은 관절 목표(`cup_carry`, `cup_ready`)뿐이고, 직선 구간(`cup_insert`, `cup_retreat`)은
  TCP 자세(`base_link`)를 적었습니다. 직선 구간의 관절 해는 실행 시 Pilz LIN이 내부 IK(체인 KDL)로 풉니다.
- 쓰지 않은 것: DYNAMIXEL 집기의 해석 IK(`ffw_pick/analytic_ik.py`), DYNAMIXEL 핸드오버 목표를 만든
  `scripts/generate_sg2_targets.py`의 scipy 최소제곱 IK. 컵 핸드오버 목표는 MoveIt IK 기반이라
  **로봇 모델과 현재 장면이 있어야 만들 수 있습니다**(데모가 켜져 있어야 함).
- 오프라인 IK로 만든 목표와 실제 로봇은 다릅니다: 관절 허용 오차(`tolerance 0.0175`,
  `planning_tolerance 0.0005`) 안에서 어긋나고, 컵 위치는 실제로 잰 값(손목 depth)입니다.

## 도구

| 도구 (모두 읽기 전용, 로봇을 움직이지 않음) | 용도 |
|---|---|
| `scripts/generate_cup_handover_targets.py` | 넘김 목표 관절값·자세를 IK로 풀어 YAML 출력. `--simultaneous`는 양팔 동시(시험 실패, 아래) |
| `scripts/cup_layout_check.py` | 넘김 지점 후보의 도달·충돌 점검, 위 도구들의 공용 라이브러리 |
| `scripts/generate_cup_pour_targets.py` | 붓기 목표 점검(읽기 전용). 손 방향·붓는 방향·위치 후보별 도달·충돌 표. 출력 YAML은 실행에 쓰지 않음 |
| `scripts/ptp_path_check.py` | YAML의 관절 단계를 지금 상태에서 PTP로 갈 때 시작·경로 충돌 점검, `--via-search`로 경유 자세 탐색 |
| `scripts/basket_info.py` | 장면의 바구니·테이블 위치와 크기 출력 |
| `scripts/wrist_basket_init.py` | (노드) 오른팔이 초기 자세일 때 바구니를 재서 `/demo/basket_pose`와 장면 갱신 |

모두 `full_demo`가 켜져 있어야 합니다(`/compute_ik`, `/check_state_validity`, `/get_planning_scene`).
컨테이너 `/tmp`에 복사해서 실행하고, 같은 폴더의 `cup_layout_check.py`를 함께 복사해야 합니다.

## 알려진 문제와 제한

**IK와 목표**
- 목표 관절값은 한 지점(넘김 지점, 컵 측정 x 0.447 y 0.237)에서 풀었습니다. `cup_carry`는 현재 관절에서
  고정 목표로 가는 PTP라서, 컵을 잡은 위치가 크게 다르면 경로가 달라지고 충돌하면 계획이 실패합니다(움직이지는 않음).
  다른 위치에서 검증하지 않았습니다.
- 오른손 대기 자세의 관절 7이 한계(1.5804)에 가깝습니다(1.519). 거리 25 cm는 한계에 걸렸고 30 cm 이상은 IK가 없습니다.
- 리프트·초기 자세·넘김 지점을 바꾸면 목표를 다시 만들어야 합니다.

- 붓기는 시작할 때의 바구니 위치를 씁니다. 손 방향은 −90°로 고정이라, 바구니를 팔이 닿지 않는 곳에 두면 계획
  단계에서 실패합니다(로봇은 움직이지 않음). 바구니 yaw는 입구 목표를 안쪽에 묶는 데만 씁니다(붓는 방향은 로봇
  기준 +y).
- 바구니 (0.394, −0.180)에서는 `pour_tilt`가 `-31`로 실패했습니다. 손목 관절 6이 한계(1.57)에 걸려 107~115°에서
  멈춥니다(벽 위 높이 5·8 cm 모두). 같은 위치에서 손 방향 −105°, 오른쪽 7~9 cm면 130°까지 됩니다. 바구니를 다른
  곳으로 옮기자 성공했습니다.
- 바구니 (0.497, −0.258)에서도 `pour_tilt`가 `-31`이었지만, 같은 상태에서 점검 도구는 IK 시간 0.005 s·한계 여유 0으로
  130°까지 통과했습니다. 원인은 미확인입니다(추정: Pilz LIN이 130° 떨어진 목표 자세의 IK를 시작 자세에서 0.005 s 안에
  못 품). 후보: 데모 MoveIt의 IK 시간 늘리기, 기울이기를 나눠 실행.
- 각도 재시도(130 → 115 → 100°)는 단위 테스트만 했고 로봇에서는 아직 확인하지 않았습니다.

**충돌 모델**
- 컵 충돌 모델이 실제 컵보다 굵습니다(반지름 0.05 대 약 0.043). 손바닥이 모델에 닿는 깊이가 약 2.7 cm라서
  삽입 깊이를 2.5 cm로 두면 `receiver_close`가 충돌로 막혔습니다. 오른손 깊이는 1 cm로 줄였고, 접촉 허용에
  손바닥도 포함돼 있습니다. 허용 구간에서는 실제 접촉이 계획에서 막히지 않습니다.
- 도구 점검은 컵 접촉을 무시하는 모드(`check`)와 포함하는 모드(`state_collisions(ignore_cup=False)`)가 섞여
  있습니다. 넘김 후보 점검(`cup_layout_check.py`)은 컵 충돌을 보지 않습니다.
- 경로 점검은 일정 간격 표본이라 표본 사이의 짧은 충돌은 놓칠 수 있습니다. 실제 실행 때는 Pilz와 평활화 단계가
  다시 검사합니다.

**동작과 시간**
- 두 팔이 동시에 움직이지 않습니다. OMPL 양팔(`dual_joint`)은 경로가 무작위라 팔이 높이 올라가고 컵이 크게 기울어
  내용물이 쏟아질 정도였고, Pilz PTP를 양팔 그룹에 적용하면(`pipeline`/`planner` 지정) `MoveIt error 99999`로
  계획에 실패했습니다. 동시 이동은 실행기가 각 팔을 동시에 실행하도록 고쳐야 가능합니다.
- 왼손 `cup_carry`는 Pilz PTP라 이동 중 컵이 약간 기웁니다(한 위치에서 최대 5.9°).
- 오른손 삽입은 정해진 위치로 직선 이동합니다. 손가락 사이(최대 개폭 92 mm, 컵 지름 85 mm)에 여유가
  한쪽 약 3.5 mm입니다(Ø90 컵은 약 1 mm라 손가락 끝이 가끔 컵을 스쳤고, 메뉴 6도 같았음). 또 컵이 한쪽으로 치우치면 걸릴 수 있습니다. 센서로 보정하지 않습니다.

**장면(MoveIt 컵 모델)**
- 컵 모델은 `PICK_ATTACH`(왼손) → `CUP_ATTACH`(오른손)로 따라가지만, 중간에 실패하거나 취소하면 장면과 실제가
  어긋난 채 남을 수 있습니다. 초기 자세(`1`, `d`)가 그리퍼를 열기 전에 손에 붙은 컵 모델을 떼고 삭제하므로,
  `1`이 항상 장면을 정리합니다.
- 7 이후 오른손이 컵을 든 채 정지합니다. 이때 `1`을 누르면 그리퍼가 열려 컵이 떨어집니다.
- 컵을 잡았는지는 센서로 확인하지 않습니다(`gripper_wait_only`, `holding_state: UNVERIFIED`).

**진단**
- `trajectory_smoother.cpp`가 평활화 경로 충돌 시 접촉한 링크 쌍을 메시지에 붙입니다
  (`Smoothed path is in collision; A / B`). 계획 단계의 MoveIt 실패(`-2`, `-31`, `99999`)는 원인이 코드만으로
  구분되지 않아서, 필요하면 위 도구로 재현해야 합니다.
- 저장된 손목 컵 위치는 왼팔이 초기 자세를 떠난 뒤 120 s가 지나면 만료됩니다(`CUP_NOT_FOUND`).
- 내려놓기는 컵이 실제로 손에 있는지 보지 않습니다. `6` 뒤에 `1`로 컵을 놓았어도 기록이 남아 있으면 `0`이 빈손으로
  같은 경로를 움직입니다.
- `d`에서 셀 핸드오버 `open_approach`가 `Robot moved during planning: gripper_r_joint1`로 한 번 실패했습니다
  (집은 직후 그리퍼가 아직 움직이는 중으로 보임). 바로 `3`을 실행하면 통과했습니다. 원인은 아직 보지 않았습니다.
- `test_handover`가 Jetson에서 실행마다 다른 1~2개의 `RosFixture` 타이밍 테스트로 실패합니다(예:
  `ContinuousPlansAreReadOnlyUntilOneCombinedExecution`, `GripperWaitOnlyCanCancelBeforeAcceptance`; 그리퍼
  피드백 창 0.04 s). `test_cup`(95)과 `test_demo_task`(22)는 통과. 데모 이미지는 `BUILD_TESTING=OFF`로 캐시되어
  있어 `colcon build ... --cmake-args -DBUILD_TESTING=ON`으로 빌드해야 테스트가 생깁니다.

## 시험 절차

```bash
# 호스트: C++ 변경이 있을 때만 복사 후 빌드. 설정만 바뀌었으면 아래 두 줄과 full_demo 재시작
docker cp config/handover.yaml docker-demo_1f-1:/root/ros2_ws/src/demo_1f/config/handover.yaml
docker cp config/handover.yaml docker-demo_1f-1:/root/ros2_ws/install/demo_1f/share/demo_1f/config/handover.yaml
```
`full_demo` → 메뉴 `1`(초기 자세) → `6`(컵 잡기) → `7`(넘김) → `8`(붓기, 바구니가 장면에 있어야 함:
`2` 또는 `d`). 단독 미리보기:
`ros2 action send_goal /handover_cup demo_1f/action/ApproachCup '{arm: left, cup_id: cup, execute: false}'`
`ros2 action send_goal /pour_cup demo_1f/action/ApproachCup '{arm: right, cup_id: cup, execute: false}'`

## 다음 단계

위 "알려진 문제와 제한"을 다듬습니다.
