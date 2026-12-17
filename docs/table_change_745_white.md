# 책상 교체: 74.5 cm, 흰색

2026-12-04 적용, 기준 커밋 `4a66d99`. 메뉴 1~0을 로봇으로 모두 확인했습니다.

## 요약

- 책상이 줄자로 72.0 cm → **74.5 cm**(같은 방법으로 측정, Δ +0.025 m).
- 리프트를 책상과 같이 2.5 cm 올렸습니다: `lift_joint` −0.1 → **−0.075**. 팔·머리와 책상의 상대 높이가 예전과 같습니다.
- `base_link` 기준 높이는 리프트를 따라가지 않으므로 모두 +0.025 했습니다.
- 흰색 때문에 바꾼 값은 없습니다. 문제가 생기면 4절을 봅니다.

## 1. 바꾼 값

| 파일 | 항목 | 이전 | 변경 |
|---|---|---|---|
| `config/demo.yaml` | 초기 자세 `lift_joint` | -0.1 | -0.075 |
| `scripts/initial_pose_check.py` | `INITIAL_LIFT` | -0.1 | -0.075 |
| `test/test_initial_pose_check.py` | `state()`의 `lift` 기본값 | -0.1 | -0.075 |
| `scripts/wrist_table_init.py` | `table_z` (충돌 박스, 줄자 값) | 0.720 | 0.745 |
| `launch/perception_test.launch.py` | `table_z` (컵 인식, 왼손 카메라 +5 mm 포함) | 0.725 | 0.750 |
| `scripts/wrist_cup_init.py` | `table_z` 기본값 (launch 값이 우선) | 0.725 | 0.750 |
| `config/handover.yaml` | 메뉴 7 오른손 `cup_insert`, 메뉴 9 오른손 `cup_retreat` z | 0.988 | 1.013 |
| `config/handover.yaml` | 메뉴 7 왼손 `cup_retreat`, 메뉴 9 왼손 `cup_insert` z | 0.939235 | 0.964235 |
| `scripts/wrist_basket_init.py` | `guide_target` z (화면 표시) | 0.724 | 0.749 |

- `INITIAL_LIFT`가 `demo.yaml`과 1 cm 넘게 다르면 컵과 바구니를 측정하지 않으므로 둘은 항상 같이 바꿉니다.
- launch 인자 `table_z:=`는 컵 인식에만 전달됩니다. 충돌 박스는 `wrist_table_init.py`를 고쳐야 합니다.

### 바꾸지 않은 것

| 항목 | 이유 |
|---|---|
| `pick.yaml`, `dynamixel_top_grasp.yaml`, `approach.yaml` | 바구니·책상 평면·컵 입구를 매번 측정, 나머지는 측정면 기준 상대값 |
| `handover.yaml`의 관절 목표, 복귀 경유점 | 팔이 리프트와 함께 올라감 |
| `pour_base.mcap` | 팔 관절값만 저장. 바구니 XY와 `pour.*`·`speeds.*` 설정만 비교하므로 그대로 재생됨 |
| `robot_calibration.yaml` | 카메라·팔 오차라 책상 높이와 무관 |
| `wrist_table_init.py` `level_search` [0.69, 0.78] | 새 측정값 0.750·0.760이 범위 안 |
| C++ 소스 | 절대 높이 하드코딩 없음 |
| `cup_layout_check.py`의 `--transfer-bottom-z` | 오프라인 분석 도구 기본값(런타임 미사용) |

## 2. 확인 결과 (메뉴 1)

```bash
ros2 topic echo --once --qos-durability transient_local /wrist_table_init/status --full-length
ros2 topic echo --once /wrist_cup_init/status --full-length
ros2 topic echo --once /wrist_basket_init/status --full-length
```

| 항목 | 결과 |
|---|---|
| 리프트 | −0.0744 |
| 책상 | `TABLE_FIXED`, 앞 가장자리 x 0.244(이전 0.257), yaw +0.2°, box top 0.737, 손목 왼손 +5 mm · 오른손 +15 mm |
| 컵 | `VALID_INIT`, 입구 Z 0.880 (= 0.745 + 컵 높이 0.135) |
| 바구니 | 0.441, −0.229, z 0.750, yaw 90.4 |

이후 메뉴 2~0을 로봇으로 모두 확인했습니다.

## 3. 새 책상이면 같이 볼 것

- **크기:** 충돌 박스는 깊이 0.8 m, 폭 1.2 m, 두께 0.04 m로 고정입니다(`wrist_table_init.py` `table_size`, `thickness`). 앞 가장자리 x와 yaw만 측정합니다.
- **로봇 위치:** 바구니를 (0.445, −0.227) 근처에 둡니다. 웹 뷰어의 바구니 안내선이 초록이면 1 cm 이내입니다.
- 로봇을 옮겼으면 `ros2 service call /wrist_table_init/remeasure std_srvs/srv/Trigger`로 다시 잽니다.

## 4. 흰색의 영향

색을 쓰는 것은 파란 바구니 검출(`blue_basket.yaml`: H 95~125, S 120 이상, V 80 이상)입니다.
흰색은 채도가 낮아 바구니로 잡히지 않습니다. 컵과 책상은 depth로 찾습니다.

2026-11-23 덤프 4장 측정(이전 책상 H 17, S 55, V 208의 베이지색):

| 바구니 픽셀 | 하위 1% | 기준 | 여유 |
|---|---|---|---|
| S | 145~149 | 120 | 25 이상 |
| V | 94~97 | 80 | 14 이상 |

밝은 책상으로 자동 노출이 어두워지면 어두운 바구니 픽셀의 V 여유가 먼저 줄어듭니다. 무늬 없거나 광택 있는 흰 면은 depth가 빌 수 있습니다.

| 증상 | 원인 후보 | 조치 |
|---|---|---|
| `BASKET_NOT_FOUND: basket not seen` 또는 `basket rim N points` | 파란 픽셀 부족 | `basket_v_min` 80 → 60 시험 |
| `TABLE_FAILED: N points in table search band` | depth 빈 곳 | 조명 반사 줄이기, 무광 매트 깔기 |
| 바구니 상태가 갱신되지 않음 | 바구니 주변 책상 평면을 못 구함 | 위와 같음 |
| 바구니·컵 위치가 흔들림 | 흰 면의 depth 잡음 | 위와 같음 |

## 5. 되돌리기·다른 책상

1절의 값을 이전 값으로 바꾸거나, 다른 높이면 Δ = (새 줄자 값 − 0.745)만큼 리프트와 1절의 `base_link` 높이를 같이 옮깁니다.
`docker cp` 후 full_demo를 다시 켭니다. 책상과 값은 항상 짝이 맞아야 합니다.
