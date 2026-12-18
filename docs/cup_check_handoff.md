# 컵 이동 확인·복구 작업 인계 (2026-12-07, Jetson → PC)

## 목표

핸드오버 중 사람이 컵을 옮기면, 왼손이 저장된 위치(`wrist_left_init`)에 셀을 놓아 실패한다.
접근 자세(메뉴 5 / `REFINE_CUP`)에서 왼손 손목 D405 depth로 컵 입구를 확인한다.

- 기준값을 뺀 보정량 ≤ 10 mm: 그대로 놓기
- 10~30 mm: 수평 보정 후 놓기
- 못 찾음 또는 > 30 mm: 셀을 쥔 채 초기 자세 복귀 → `wrist_cup_init` 재측정 → `APPROACH_CUP`부터 다시

## 결정된 것

- 머리 ZED 폐기: YOLO가 CPU 146%, 회색 컵 미검출. depth 변화 감지는 핸드오버 중 팔이 컵을 가려 불가.
- 기존 `refine_observe`(틸트 탐색)는 재사용하지 않는다(느림).
- 접근 이동 중에는 손목에 컵이 안 보인다(하강 마지막 약 0.5 s부터 보임). 그래서 확인은 접근 자세에서 한다.
- 컵 전체 모델 맞추기는 테이블에 속아 오탐. **입구 링(위 20 mm)만 사용**한다.

## 단계

| 단계 | 내용 | 상태 |
|---|---|---|
| 1 | 인식 노드 `wrist_cup_check` (발행만) | 커밋 `9ef7c9e`, 로봇 확인 완료, **push 전** |
| 2 | `RefineCupMotion`에 `CHECK_CUP_RIM`: 그대로 / 보정 후 놓기 / 못 찾으면 `CUP_MOVED`로 멈춤(재개 가능) | 규칙 수정(가림·기준값·재확인), 로봇 확인 완료(12-07 log 9라운드 잘못된 STOP 0, 12-08 `on` 15 mm 보정) |
| 3 | 자동 복구: 셀 쥔 채 초기 자세 → 재측정 → 재접근, 재시도 제한, 운영자 대기 | 로봇 확인 완료(12-08 `on`, 88~136 mm 이동 3회 모두 복구 1회 후 놓기) |

## 1단계 구성 (`9ef7c9e`)

- `scripts/wrist_cup_geometry.py`: `depth_to_points`, `expected_cup_depth`(테이퍼 컵 Ø85/Ø75, 높이 135), `locate_rim`, `check_rim`, `rim_found`
- `scripts/wrist_cup_check.py`: TCP가 저장 입구에서 수평 10 cm, 위 20 cm 안일 때만 계산. `/perception/wrist_cup_check`(CupObservation, source `wrist_left_check`)와 `/wrist_cup_check/status`로 발행
- `test/test_wrist_cup_check.py`: 가상 장면 4개. `python3 test/test_wrist_cup_check.py`로 직접 실행(colcon test 미등록)
- 알고리즘
  - 입구 높이 −20~+10 mm 띠의 점들로, 35.5~44.5 mm 고리 중심을 투표로 찾는다(±35 mm, 2 mm 간격 후 0.5 mm).
  - 그 중심에 링을 레이캐스트해 일치/가림/멂을 센다.
  - FOUND 조건: 일치 ≥ 30, 멂 비율 ≤ 0.2

## 측정 근거

- 오프라인 bag(옮긴 컵): 1라운드 정답 (−42, 1) mm → 검색 끝에 걸림, 판정은 복구로 맞음. 2라운드 94 mm → 멂 우세로 못 찾음. 컵 치움 → 띠 점 0.
- 로봇 실측(72 cm 책상, 컵 안 옮김, 3라운드, 셀 쥔 정지 구간)
  - 기준값 약 (−5 ~ −11, −7 ~ −9) mm
  - 프레임별 흔들림 ±5 mm, 가끔 튀는 값과 NOT_FOUND 섞임
  - 셀 놓은 뒤에는 투표 600~900으로 안정
- 프레임당 10~20 ms

## 2단계 규칙 (2026-12-07 log 데이터로 수정)

1. 셀을 쥔 채 정지한 뒤 최대 10프레임 / 1.0 s를 모은다.
2. 프레임 상태(`rim_state`, detail 첫 단어)
   - FOUND: 일치 ≥ 30, 멂 비율 ≤ 0.2 (기존과 같음)
   - ABSENT: FOUND가 아니고 멂 ≥ 20(`absent_min_farther`), 멂 ≥ 일치. 테이블이 보임 = 컵 없음
   - UNCLEAR: 그 외. 쥔 셀이 입구를 가림(로봇 실측 일치 0~47, 가림 약 490, 멂 0~10)
3. 판정: FOUND ≥ 6이면 거리로 판정. 아니면 ABSENT ≥ 3(`cup_check_min_absent`)이면 STOP, 그 외는 UNCLEAR → 그대로 놓기(WARN 로그).
4. 보정량 = FOUND 중앙값 − 기준값 (+1, −5) mm. 2026-12-07 log 모드 6라운드(컵 안 옮김) 원값 x −1.6~+3.4, y −6.9~−2.7 mm(평균 약 +1, −5). 예전 (−6, −8)은 거리를 9~10.6 mm로 부풀렸다.
5. 10 / 30 mm로 나눈다. 모든 값과 켜고 끄는 스위치는 `approach.yaml`에 둔다.
6. 재확인: 첫 창이 CORRECT 또는 STOP이면 바로 움직이지 않고 같은 조건으로 한 번 더 모은다(log 모드도).
   - 두 번째가 RELEASE/UNCLEAR → 그대로 놓기(WARN)
   - 둘 다 CORRECT이고 차이 ≤ 3 mm(`cup_check_agree`) → 평균으로 보정
   - 그 외(STOP+STOP, CORRECT+STOP, 어긋난 CORRECT 둘) → STOP(`on`에서 `CUP_MOVED`)
   - 첫 창이 RELEASE/UNCLEAR면 재확인하지 않는다. 어느 창이든 프레임 0개면 `WRIST_INPUT_MISSING`.
7. `cup_observations.cpp`의 source 목록에 `wrist_left_check`를 추가한다.
8. 보정 이동은 기존 `CORRECT_TO_CUP_CENTER`를 재사용한다.
9. gtest: 그대로 / 보정 / 멈춤 / UNCLEAR / 재확인 경우들
10. 참고할 기존 패턴: 컵 픽 복구 커밋 `475c58e`(`pick_cup_motion.cpp`, `demo_recovery.hpp`)

스위치 `approach.cup_check`: `off`는 기존대로 바로 놓기, `log`는 판정만 로그에 남기고 기존대로 놓기, `on`은 판정대로 놓기 / 보정 후 놓기 / `CUP_MOVED` 멈춤 (`refine_observe: false`일 때만 쓸 수 있다).

## 3단계 자동 복구

`on` 모드에서 `REFINE_CUP`이 `CUP_MOVED`로 끝나면 운영자를 기다리지 않고 복구한다(`demo_actions.cpp`). `off`/`log`는 `CUP_MOVED`가 나오지 않으므로 바뀌지 않는다.

1. WARN `Cup recovery k/N: ...; left arm to the initial pose holding the cell`. 미리 보낸 픽은 `REFINE_CUP` 재시도처럼 취소한다.
2. `left_return`(관절 단계 `left_home_via`, `left_home`만, 그리퍼 단계 없음)으로 왼팔을 초기 자세로 보낸다. 셀은 쥔 채다. 오른팔 복귀가 아직 돌면 끝난 뒤 시작한다.
3. 도착 시각 T 이후에 찍히고 받은 새 확정 추정(`wrist_left_init` 3프레임)을 기다린다. 저장된 옛 컵은 쓰지 않는다.
   - 시간 안에 오면 INFO `Cup recovery k/N: new cup at (x, y) mm, moved d mm from the previous saved cup` 후 `APPROACH_CUP`부터 다시. 오른팔 복귀는 다시 하지 않는다.
   - `APPROACH_CUP`의 `FIND_CUP`도 T 이후 영상만 쓴다(재개해도 같다).
   - 시간 초과: `CUP_NOT_FOUND`, 재개 가능(재개하면 아래 경유 이동 후 `APPROACH_CUP`).
   - 왼팔 복귀가 움직인 뒤 실패: 다른 side 실패처럼 끝(재개 불가). 시작 전 실패: `SIDE_BEFORE_MOTION`, 재개 가능(`REFINE_CUP`부터).
   - `APPROACH_CUP` 시작 전: 왼팔을 `left_recover_via`(`left_home_via` 관절 단계 하나, 그리퍼 없음)로 먼저 보낸다. INFO `Cup recovery k/N: left arm to left_home_via before the approach` → `... left arm at left_home_via; starting APPROACH_CUP`. 재개 때는 `k/N` 대신 `resume`. 시작 전 실패: `SIDE_BEFORE_MOTION`, 재개 가능(재개하면 경유 이동부터). 움직인 뒤 실패: 재개 불가.
   - 복구 접근의 `MOVE_TO_OBSERVE`는 OMPL로 넘어가지 않는다. 고정 PTP가 움직이기 전 실패하면 `RECOVERY_APPROACH_FAILED`(재시도·재개 불가: 같은 자세에서 같은 PTP가 다시 실패하므로). 왼손은 `left_home_via`에서 셀을 쥔 채다. 일반 접근의 OMPL 대체는 그대로.
4. N회 복구 뒤 또 `CUP_MOVED`: 기존 운영자 대기(재개 가능), 메시지에 `after N recoveries`.
5. 횟수는 라운드 완료와 시작/재개에서 0으로. 복구 시간은 라운드 안에 들어간다(`REFINE_CUP`, `APPROACH_CUP` 시간에 합산, 경유 이동은 `APPROACH_CUP`). 라운드 요약의 왼팔 복귀 시간은 복구 이동으로 바뀌지 않는다. 피드백 phase는 `CUP_RECOVERY`. 취소하면 side 복귀도 멈추고 `CANCELLED`.

시작 검사: `cup_moved_recoveries > 0`이면 `left_recover_via`가 왼팔 관절 단계만 가진 유효한 시퀀스여야 한다(`handover.yaml`, 속도는 `speeds.yaml`).

### 2026-12-08 로봇 결과와 수정

- 초기 자세에서 시작한 `MOVE_TO_OBSERVE` 고정 PTP가 움직이기 전 실패(MoveIt −2) → OMPL 대체가 4.4 s 큰 경로로 움직이며 컵을 쳐 약 48 mm 밀었다(쥔 셀은 planning scene에 없음). 일반 라운드는 핸드오버 직후 자세에서 PTP 약 1 s로 성공한다.
- 2차 복구: 2.5 mm로 판정 후 놓기. 15 mm 옮긴 시험: 22.4 mm 보정 후 놓기.
- 수정: 새 컵 확인 후 왼팔을 `left_home_via`로 먼저 보낸다(정상 `left_return`이 컵 위에서 지나는 점이라 경유점 → 컵 위 PTP가 그 길을 되짚는다). 복구 접근은 OMPL 대체 금지(`RECOVERY_APPROACH_FAILED`).

수정 후 로봇 결과(2026-12-08, `on`, 핸드오버 중 컵 이동 3회):

| 이동 | 첫 판정 | 복구 | 경유 → 컵 위 | 최종 |
|---|---|---|---|---|
| 97 mm | ABSENT 9/9 → STOP, 재확인 STOP | 1/2 | 고정 PTP 1.74 s | RELEASE 0.5 mm |
| 136 mm | ABSENT 9/9 → STOP, 재확인 STOP | 1/2 | 고정 PTP 1.50 s | RELEASE 2.6 mm |
| 88 mm | ABSENT 10/10 → STOP, 재확인 STOP | 1/2 | 고정 PTP 1.50 s | RELEASE 2.2 mm |

STOP부터 놓기까지 약 10 s. 컵 충돌 없음. 아직 시험하지 않은 경우: 컵을 치움(`CUP_NOT_FOUND`), 2회 복구 후 운영자 대기, `RECOVERY_APPROACH_FAILED`.

값(`approach.yaml`, TaskManager가 읽음):

- `cup_moved_recoveries: 2` (0~5, 0 = 기존 운영자 대기)
- `cup_recover_timeout: 5.0` s (0 초과 30 이하)

확인하지 못한 위험:

- 경유점 → 컵 위 고정 PTP는 12-08에 3회(88~136 mm 이동) 성공. 컵이 더 멀리 가면 PTP 실패(`RECOVERY_APPROACH_FAILED`) 가능.
- 초기 자세에서 쥔 셀이 손목 카메라에 보일 수 있다(`wrist_cup_init` depth_min 0.15 m). 12-08 3회는 새 컵을 1~3 s 안에 맞게 찾았다.
- `left_home_via`는 빈손 기준으로 맞춘 값이고, 쥔 셀은 계획에 모델링되지 않는다.
- 첫 시험은 `on` 모드에서 컵을 일부러 옮기고, 운영자가 바로 멈출 수 있게 준비한다.

## 4단계: 접근 전 cup view, 놓기 체크 끔 (2026-12-09)

놓는 자세에서는 쥔 셀과 손가락이 손목 depth 영상의 u 39–179, v 53–226(480×270)을 가려 입구가 약 8%만 보인다.
그래서 확인을 놓기 직전이 아니라 접근 전에 한다. `approach.cup_view: "on"`, `cup_check: "off"`.

흐름: `HANDOVER` → `APPROACH_CUP`[`MOVE_TO_CUP_VIEW` 고정 PTP → `VIEW_CUP` 측정 → `MOVE_TO_OBSERVE` LIN] → `REFINE_CUP` 바로 놓기

- view 자세: 저장된 입구에서 접근 방향(yaw −45°) 뒤로 188 mm, 위로 37 mm, 손 70° 아래(`cup_view_back`, `cup_view_up`, `cup_view_pitch_deg`).
  12-09 오프라인 점검에서 컵이 10 cm 움직여도 입구가 셀 오른쪽에 다 보였다.
- 측정: 도착 후 `/wrist_cup_init/view_request`로 측정 창을 연다. 그 뒤 찍힌 `wrist_cup_init` VALID_VIEW 한 프레임(이미 3프레임 평균)을 쓴다.
  예전(12-09 첫 시험)에는 TaskManager 추적기의 3프레임 확정을 한 번 더 기다려 연속 5프레임이 필요했고, 4회 중 2회가 3 s 안에 못 찾았다.
- 새 측정은 xy만 쓴다. 입구 높이는 초기 자세 측정값을 유지한다. 5 mm 넘게 움직였으면 MoveIt 컵 모델을 옮긴 뒤 LIN.
- 실패: `cup_view_wait`(3 s) 안에 VALID 없음, 또는 `cup_view_max_shift`(0.15 m) 초과, 또는 놓는 목표가 무효면 `CUP_VIEW_FAILED`.
  TaskManager가 3단계와 같은 복구를 한다(셀 쥔 채 초기 자세 → 새 추정 → `left_home_via` → 컵 위 고정 PTP, view 없음). 복구 횟수를 다 썼거나 0이면 운영자 대기(재개 가능).
  WARN에 그동안의 `wrist_cup_init` 판정 개수가 남는다(예: `wrist_cup_init frames: RIM_UNCERTAIN 6, RIM_UNSTABLE 4`).
- view PTP가 움직이기 전에 실패하면 view 없이 저장된 컵으로 접근한다(12-09 동작 그대로, 체크 없이 놓음).
- 복구 접근(`cup_fresh_after_`)은 view를 건너뛴다.
- 12-09 첫 시험에서는 놓기 체크가 view 뒤에 잘못된 ABSENT STOP을 냈다(원인 미확인, view 측정의 입구 z가 의심됨). 지금은 체크를 끄고 z를 쓰지 않는다.

### 컵 조각 합치기 (2026-12-10)

- 12-09 저녁 로봇 시험: 옮기지 않은 컵인데 view 3회 중 2회가 `AMBIGUOUS: 2 cup-height regions`로 실패해 복구로 갔다.
- 원인(12-10 bag, view 2회 181프레임): 위에서 보면 입구 테두리를 따라 depth가 빈 그림자 띠가 생긴다. 이 띠가 컵 하나를 윗면(6.5 cm)과 바깥 옆벽(7.0 cm) 두 영역으로 나눈다.
  둘 다 컵 크기 조건을 통과해서 후보가 2개가 된다. 181프레임 중 162프레임이 이랬다.
  쥔 셀, 0.5 m depth 한계, 바구니는 원인이 아니었다. 바구니 쪽 영역은 늘 크기/높이 조건에서 빠졌다.
- 수정: `table_cup_rim(merge_split=True)`. view 프레임에서만 켠다(`wrist_cup_init`, 초기 자세 측정은 그대로).
  컵 크기 후보 여러 개를 합친 점의 xy 폭(5–95%)이 컵 지름의 1.2배(12 cm) 이하면 한 컵으로 합쳐 테두리를 맞춘다. 넘으면 AMBIGUOUS 그대로.
  옆벽은 위에서 봐도 컵 원 안에 있어서 한 컵은 약 지름 이내다. 1.6배(16 cm)면 맞닿은 두 컵도 합쳐질 수 있어서 1.2배로 했다.
  성공하면 상태에 `merged=2`가 붙는다.
- bag 재생: 181/181 RIM_FIT, 합친 폭 7.0–7.5 cm, 5 Hz 노드 기준 첫 VALID_VIEW 0.41–0.60 s.
  옮기지 않은 컵도 view 측정은 초기 자세 측정과 7–8 mm 다르다(보는 각도 차이로 보임, 어느 쪽이 맞는지는 미확인).
- 12-10 로봇: 옮기지 않은 컵 3회(7–9 mm), 옮긴 컵 시험 모두 view에서 측정, 복구 없음.
- 저장된 컵 근처만 후보로 보는 방법은 쓰지 않는다. 컵이 많이 옮겨지면 view에서 못 찾게 된다.

## 분석 도구 (`tools/cup_check/`, 오프라인 bag 분석용, ROS 컨테이너에서 실행)

- `wrist_cup_presence.py`: 레이캐스트 모델과 느린 격자 검색
- `rim_locate_check.py`: 빠른 링 탐색 검증. `wrist_cup_presence.py`와 같은 폴더에 둔다.

bag은 Jetson `~/ai_worker_demo/bags/20261207_head_cup/`(`wrist_approach_view`, `cup_moved_test`)에 있다.
결과는 `~/ai_worker_demo/results/20261207_head_cup/`에 있다.

## 작업 방식

- 사용자가 모든 명령을 실행한다. 제안은 명령으로만 한다. 로봇 동작이 바뀌는 값은 옵션을 보여 주고 선택을 받는다.
- 로봇 시험 지시에는 "full_demo 실행 중"을 명시한다. 결과를 붙여 달라고 할 때는 정확한 출력 명령을 함께 준다.
- 사용자의 터미널은 컨테이너 `docker-demo_1f-1` 안이다. 소스 반영은 호스트에서 `docker cp`로 `/root/ros2_ws/src/demo_1f/`에 복사한다(마운트가 아님). 새 실행 파일이 생기면 `colcon build --packages-select demo_1f`를 한다.
- 커밋은 PC에서 서명하고 push한다. `Co-Authored-By` 트레일러는 넣지 않는다(`Signed-off-by`만). 대화는 한국어, 코드와 주석은 영어 한 줄로 쓴다.
