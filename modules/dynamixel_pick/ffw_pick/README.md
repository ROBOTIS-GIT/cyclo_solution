# ffw_pick

`ffw_grasp` 가 발행한 집기 후보로 **MoveIt 을 통해 오른팔을 움직여 집는** 패키지다.
경로는 이 패키지의 해석 IK 로 만들고, MoveIt 은 장면·충돌 검사·실행만 맡는다(MoveIt IK·Pilz LIN 은 쓰지 않음).

필요한 것: bringup(`/robot_description`, `/joint_states`), `ffw_grasp` 의 `pick_demo`(plan 서비스), move_group.
movej(같은 팔 컨트롤러에 명령을 보냄)는 켜지 않는다.

## 실행 `pick_moveit`

```bash
ros2 run ffw_pick pick_moveit --verbose                           # 계획만: RViz Planned Path, 팔 안 움직임
ros2 run ffw_pick pick_moveit --run --step --release-home          # 1 회, 동작마다 Enter (q = 멈춤)
ros2 run ffw_pick pick_moveit --run --release-home --cycles 0      # 실패하거나 Ctrl+C 까지 반복
ros2 run ffw_pick pick_moveit --gripper 0                          # 그리퍼만 (rad, 0 = 열림)
ros2 run ffw_pick pick_moveit --home                               # 10 cm 올린 뒤 HOME (구간마다 확인)
ros2 run ffw_pick pick_moveit --check-state                        # move_group 상태 = /joint_states 인지
```

- `--run`: 열기 → 접근(관절 보간 + 손가락 축 직선) → 닫기 → 들기 15 cm(`--lift`, 실제 자세에서 다시 계획) → 유지
- `--release-home`: 들어 올린 자리에서 완전히 열어 놓고, 수직 10 cm(`--home-lift`) 뒤 HOME(초기 자세 3). `--cycles N` 으로 반복.
  빈손(닫은 그리퍼가 `gripper_table.yaml` 의 `hold_below` 0.94 rad 보다 더 닫힘)이면 HOME 뒤 다시 plan, 연속 2 번이면 멈춤
- `--put-back`: 유지 뒤 제자리에 내려놓고 손가락 축으로 빠져 시작 자세로
- Ctrl+C: 지금 동작을 취소하고 그 자리에 멈춘다
- 장면: `ffw_grasp` 가 잰 바구니(바닥 + 기울어진 벽 4)·탁자 + 손끝에 손가락 연장 상자. 손가락-벽 충돌도 검사(`--allow-finger-walls` 로 허용)
- 로봇 모델은 `/robot_description` 에서 받는다(`--urdf 파일` 로 대신). 관절 속도 한계도 여기서(URDF 4.8 rad/s)

## 액션 `/dynamixel_pick/execute` (`action_server`, TaskManager 전용)

- goal: `execute`, `move_to_observe`, `hold_before_motion`(첫 동작 전 `/dynamixel_pick/release` 까지 대기, feedback `PICK_HOLD`),
  `recover`(빈손 뒤: 그 자리에서 열기 → HOME → 다시 관측 → pick), `skip_last`(마지막으로 노린 물체를 제외, 앞의 제외도 유지),
  `keep_skips`(앞의 제외를 유지; 끄면 시작할 때 지움)
- feedback: `phase`, `detail`, `end_joint_names`·`end_positions`(그 phase 가 시작하는 궤적의 마지막 점, 모르면 비어 있음).
  궤적 실행 phase(`LIFT` 등)에 채워지고, TaskManager 는 `LIFT` 의 값으로 핸드오버 첫 구간을 미리 준비한다
- result: `success`, `holding`(검증 안 함, 항상 false), `motion_started`, `stop_confirmed`, `retryable`, `error_code`, `message`

## 설정 파일

| 파일 | 내용 | 옵션 |
|---|---|---|
| `config/arm_r.yaml` | 팔 하나: MoveIt 그룹, 기준·손끝·손목 링크, 관절·그리퍼 이름, 손가락 링크, 그리퍼 액션, movej 토픽, HOME(초기 자세 3), 관절 한계 여유, 가속·손끝 속도 한계 | `--arm` |
| `config/pick.yaml` | 동작: `ns`, `above`, `lift`, `speed`, `accel`, `turn_window`, `budget`, `hold`, `home_lift` (같은 이름의 옵션이 이긴다), 재시도 횟수·대기, 빈손 연속 횟수, 상태 비교 허용치 | `--config` |
| `config/gripper_table.yaml` | 그리퍼 관절 ↔ 벌림 표, 잡음 기준 `hold_below`, 닫기 명령, 열고 닫는 시간 | `--table` |
| `ffw_grasp` `dynamixel_top_grasp.yaml` | 바구니·손가락 치수, MoveIt 장면 값(탁자, 손가락 상자 층) | `--task` |
| `ffw_grasp` `robot_calibration.yaml` | 손끝 길이(`tip_below_end_effector`) 등 이 로봇의 보정값 (task 파일 다음에 읽어 이긴다) | `--calibration` |

파일에 빠진 값이나 모르는 값이 있으면 `settings: ...` 한 줄을 내고 멈춘다. `--verbose` 는 처음에 읽은 파일과 한계를 출력한다.

## 탐색

1. 일반 후보는 초기 자세 3의 TCP 회전이 작은 순으로 시도한다. 최소 회전에서 `--turn-window`(기본 5°) 안에 있는 후보를 비교한다. 일반 후보가 모두 실패하면 예비 후보를 파지 플래너 순서대로 시도한다. 각 후보의 기본 방향과 180° 반전 방향 중 TCP 회전이 작은 쪽부터 검사한다. 이 방향이 충돌 검사와 관절 제한을 통과하면 같은 후보의 반대 방향은 생략한다. 작은 회전으로 경로를 찾지 못하면 반대 방향도 시도한다. 벽과 겹칠 것으로 예상하는 후보는 각 그룹의 뒤로 보낸다.
2. 접근 시작점(hover에서 손가락 축을 따라 2 cm 뒤), 파지점, 15 cm 들어 올리는 지점을 잇는 직선의 관절 해를 구한다. 동적 계획법에서 각 구간의 최대 관절 변화와 7축 평균 절댓값을 더해 경로를 고른다. 관절 간격 제한은 그대로 적용한다.
3. 접근 경로에서 기존 바구니 간격과 MoveIt 충돌 검사를 수행한다. 직접 경로가 모두 실패하면 기존 OMPL 대체 경로도 같은 회전 제한으로 검사한다. 후보가 없으면 기존 재선택 횟수 안에서 다음 셀을 시도한다.
4. 통과한 경로는 구간별 최대 회전량의 합, 관절별 누적 회전량의 평균과 최댓값, 팔 길이로 나눈 팔꿈치와 손목의 이동 거리 합으로 비교한다. 점수가 낮은 경로를 우선한다.
5. 최종 후보가 확정되면 해당 후보의 `grasp_candidates` 0-based 인덱스를 `{ns}/selected_option`(`std_msgs/Int32`)으로 발행해, `ffw_grasp` 의 8766 `debug_image` 가 실제 실행되는 파지 자세와 일치하도록 갱신한다.

### 2번 집기의 관절 회전 제한

`config/pick.yaml`의 두 값은 파지 계획용 초기값이며 사람과의 이격을 보장하는 안전 기능이 아니다. 실제 배치에 적용하기 전 로봇의 작업 범위와 경로를 별도로 검증한다.

- `max_excursion_deg`(120°)는 집기 시작 관절 위치에서 각 궤적 지점까지의 최대 절대 변위다. URDF 관절 한계와 이 범위의 교집합에서 IK를 구한다.
- `max_travel_deg`(180°)는 시작부터 접근과 들어 올리기까지 각 관절의 절대 변화량을 합한 값이다. 방향을 바꾼 구간도 더하며 ±180° 경계에서 회전량을 짧은 쪽으로 환산하지 않는다.
- `chosen` 로그의 `peak deg`와 `travel deg`는 J1부터 J7 순서다. 접근이 끝나면 그리퍼를 닫기 전에 실측 관절값에서 들어 올릴 경로를 검사한다(`before close lift check`). 이때 경로가 없으면 닫기 명령을 보내지 않는다.
- 파지 후에는 다시 측정한 자세에서 경로를 계산한다(`replanned lift`). 두 검사 모두 집기 시작 자세를 기준으로 변위를 제한하고 접근에서 사용한 관절별 이동량을 뺀다. 최종 궤적의 왕복 이동까지 다시 확인한다. 파지 후 새 경로가 한도를 넘으면 그리퍼가 닫힌 상태에서 들어 올리기를 중단한다.
- 검사는 명령 궤적의 표본에 적용한다. 관절 추종 오차, 보간 중 극값, 후속 핸드오버·붓기·복귀 동작은 포함하지 않는다.

## 해석 IK `analytic_ik`

어깨 축 1·2·3 이 한 점, 손목 축 5·6 이 한 점에서 만난다. 7 번 각도를 정하면 4 번은 어깨–손목 거리로, 5·6 번은 벡터 하나를 두 축으로 돌려 맞추는 식으로,
1·2·3 번은 남은 어깨 회전으로 바로 나온다(갈래 8 개). 7 번을 1° 격자로 훑고, 갈래가 없음·한계 밖·한계 안 사이로 바뀌는 곳과 이웃 해가 0.02 rad 넘게 벌어진 곳은
반씩 6 번까지 더 나눈다(0.016°). 해가 없으면 그 자세는 정말 닿지 않는다(격자 해상도 안에서). 모든 해는 FK 로 다시 확인(1e-6).

## 시험

```bash
cd ffw_pick && python3 -m unittest discover -s test -v
```

`test/arm_r.urdf` 는 ffw_sg2_follower URDF 의 base_link → end_effector_r_link 사슬(운동학만)이다.
