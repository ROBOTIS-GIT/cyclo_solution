# 책상 전환 (72.0 cm ↔ 74.5 cm)과 바구니 테이프

두 책상을 오가며 테스트할 때 `tools/set_desk.py`로 높이 값 9곳을 한 번에 바꿉니다.
바구니 바닥의 2 mm 테이프(2026-12-04, `410686d`) 반영 값 6곳도 같은 스크립트로 켜고 끕니다.
책상과 테이프는 서로 독립이라 따로 또는 같이 바꿀 수 있습니다.
값의 근거와 확인 결과는 [table_change_745_white.md](table_change_745_white.md)에 있습니다.

## 사용 순서

### 1. 호스트: 현재 설정 확인

```bash
cd ~/ai_worker_demo/cyclo_solution
python3 tools/set_desk.py --check
```

모든 줄이 같은 상태면 마지막에 `desk: 74.5 cm`, `tape: on`처럼 나옵니다. 섞여 있으면 `MIXED`와 종료 코드 2가 나옵니다.

### 2. 호스트: 전환

```bash
python3 tools/set_desk.py 72 --dry-run   # 바뀔 줄만 보기
python3 tools/set_desk.py 72             # 책상만 (74.5도 같은 방식, 테이프는 그대로)
python3 tools/set_desk.py --tape off     # 테이프만 끄기 (켜기는 --tape on)
python3 tools/set_desk.py 74.5 --tape on # 둘 다
```

- 지원하는 높이는 `72`, `74.5`입니다. 다른 책상은 `set_desk.py`의 `DESKS`에 추가합니다.
- 현재 값이 어느 책상 값도 아니면(예: 직접 고친 값) 아무것도 쓰지 않고 `ERROR`로 멈춥니다.
- 끝에 `set desk 72 in 8 files`처럼 나오면 완료입니다. 책상은 8개 파일, 테이프는 2개 파일입니다.

### 3. 호스트: 컨테이너로 복사

```bash
C=docker-demo_1f-1; S=/root/ros2_ws/src/demo_1f
for f in scripts/initial_pose_check.py scripts/wrist_table_init.py scripts/wrist_cup_init.py scripts/wrist_basket_init.py launch/perception_test.launch.py config/demo.yaml config/handover.yaml; do
  docker cp $f $C:$S/$f
done
```

컨테이너의 설치본 설정은 모두 src를 가리키는 symlink라 src만 복사하면 됩니다(2026-12-07 확인).
테이프를 바꿨으면 아래도 복사합니다.

```bash
G=modules/dynamixel_pick/ffw_grasp/config/dynamixel_top_grasp.yaml
V=modules/dynamixel_pick/ffw_vision/config/dynamixel_basket_hybrid.yaml
docker cp $G $C:$S/$G
docker cp $V $C:$S/$V
```

### 4. 컨테이너 안: full_demo 다시 켜기

이전 full_demo를 끄고 평소처럼 다시 실행합니다. 스크립트는 symlink 설치라 빌드는 필요 없습니다.

### 5. 컨테이너 안: 메뉴 1로 확인

```bash
ros2 topic echo --once --qos-durability transient_local /wrist_table_init/status --full-length
ros2 topic echo --once /wrist_cup_init/status --full-length
ros2 topic echo --once /wrist_basket_init/status --full-length
```

| 항목 | 72.0 cm | 74.5 cm |
|---|---|---|
| 리프트 | −0.1 근처 | −0.0744 |
| 책상 box top | 0.712 | 0.737 |
| 컵 입구 Z | 0.855 (= 0.720 + 0.135) | 0.880 |
| 바구니 z | 0.725 | 0.750 |

책상 앞 가장자리 x는 책상 위치에 따라 다릅니다(74.5 cm일 때 0.244).

## 바꾸는 값

| 파일 | 항목 | 72.0 | 74.5 |
|---|---|---|---|
| `config/demo.yaml` | 초기 자세 `lift_joint` | −0.100 | −0.075 |
| `scripts/initial_pose_check.py` | `INITIAL_LIFT` | −0.100 | −0.075 |
| `test/test_initial_pose_check.py` | `state()`의 `lift` | −0.100 | −0.075 |
| `scripts/wrist_table_init.py` | `table_z` | 0.720 | 0.745 |
| `launch/perception_test.launch.py` | `table_z` (컵 인식) | 0.725 | 0.750 |
| `scripts/wrist_cup_init.py` | `table_z` 기본값 | 0.725 | 0.750 |
| `scripts/wrist_basket_init.py` | `guide_target` z | 0.724 | 0.749 |
| `config/handover.yaml` | 메뉴 7 오른손 insert, 메뉴 9 오른손 retreat z (2곳) | 0.988 | 1.013 |
| `config/handover.yaml` | 메뉴 7 왼손 retreat, 메뉴 9 왼손 insert z (2곳) | 0.939235 | 0.964235 |

## 바구니 테이프 2 mm (`--tape on|off`)

바구니 바닥에 2 mm 테이프를 붙여서 바구니 높이와 셀 서 있음 판정을 2 mm 올린 값입니다. `--tape off`는 `410686d` 이전 값입니다.

| 파일 | 항목 | off | on |
|---|---|---|---|
| `ffw_grasp/config/dynamixel_top_grasp.yaml` | `standing_min_height` | 0.042 | 0.044 |
| 같은 파일 | `floor_height` | 0.005 | 0.007 |
| 같은 파일 | `basket_height` | 0.035 | 0.037 |
| 같은 파일 | `basket_wall_height` | 0.035 | 0.037 |
| 같은 파일 | `basket_slope_height` | 0.025 | 0.027 |
| `ffw_vision/config/dynamixel_basket_hybrid.yaml` | `standing_min_height` | 0.042 | 0.044 |

- 테이프를 바꾼 뒤 full_demo를 다시 켜야 반영됩니다. 이 값은 메뉴 2(DYNAMIXEL 픽)와 바구니 인식에 쓰입니다.
- 책상 값과 달리 리프트나 `base_link` 높이는 건드리지 않습니다.

## 주의

- `--check`가 `MIXED`이면 일부만 복사됐거나 직접 고친 것입니다. 스크립트를 다시 실행해 맞춥니다.
- 스크립트는 값만 바꾸고 줄 끝 주석은 `desk N cm, tools/set_desk.py`로 바꿉니다. 이전 주석은 git 기록에 있습니다.
- git에는 한 상태만 커밋합니다. 커밋 전에 `--check`로 의도한 책상과 테이프 상태인지 확인합니다. 지금 저장소는 `desk 74.5 cm`, `tape on`입니다.
- 책상 크기나 로봇 위치가 바뀌면 높이 외의 항목도 봅니다(table_change_745_white.md 3절).
