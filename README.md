# demo_1f — AI Worker 양팔 데모

ROBOTIS AI Worker(SG2)가 바구니에서 다이나믹셀을 집어 컵에 담고, 그 컵을 다시 바구니에 붓는 ROS 2 Jazzy 데모입니다.
손목 카메라로 셀·컵·바구니·책상 위치를 재고, MoveIt 2로 양팔을 움직입니다.

**목차**
[데모 흐름](#데모-흐름) · [빠른 실행](#빠른-실행) · [메뉴](#메뉴) · [멈췄을 때](#멈췄을-때) · [화면으로 확인](#화면으로-확인) · [설정](#설정) · [코드 수정과 빌드](#코드-수정과-빌드) · [코드 구조](#코드-구조) · [테스트](#테스트)

## 데모 흐름

```mermaid
flowchart LR
    A[시작 자세] --> B[셀 집기<br/>오른손]
    subgraph cell [셀 담기 · 3회 반복]
        B --> C[셀 넘기기<br/>오른손 → 왼손]
        C --> D[컵으로 이동<br/>왼손]
        D --> E[셀 놓기<br/>왼손]
        E --> B
    end
    E --> F[컵 집기<br/>왼손]
    subgraph cup [컵 붓기]
        F --> G[컵 넘기기<br/>왼손 → 오른손]
        G --> H[바구니에 붓기<br/>오른손]
        H --> I[컵 돌려주기<br/>오른손 → 왼손]
        I --> J[컵 내려놓기<br/>왼손]
    end
    J --> K[시작 자세]
```

- 셀을 담는 횟수는 `config/demo.yaml`의 `cells_per_basket`으로 정합니다. 실행 중에는 [웹 관제](web_control/README.md)에서 다음 회차의 횟수를 바꿀 수 있습니다.
- 반복 모드(`l`)에서는 컵을 내려놓은 뒤 시작 자세를 거치지 않고 바로 다음 셀을 집습니다.

### 세부 동작 상태

`/demo_manager/status`의 `DemoStatus.stage`는 현재 RunDemo 단계를, `steps`는 이번 시도의 세부 동작 목록을 순서대로 전달합니다. 개별 액션은 `stage`가 비어 있어도 `steps`를 전달합니다. 작업이 끝나면 목록을 비웁니다.

- 각 항목의 `name`은 동작 식별자이고 `state`는 대기(0), 진행 중(1), 완료(2), 건너뜀(3)입니다.
- 매번 앞선 세부 동작의 상태도 함께 보냅니다. 손을 열면서 접근하면 두 항목 모두 진행 중으로 표시됩니다. 다음 셀을 미리 준비한 결과는 해당 집기 차례에 표시합니다.
- 완료는 서버가 기록한 실행 경과입니다. 실제로 물체를 잡았는지는 보장하지 않습니다. 이 정보는 표시용이며 동작 순서나 재시도 조건에 영향을 주지 않습니다.

메시지 정의를 바꾸면 Cyclo Manager의 `ros_interfaces/demo_1f/msg`도 맞추고 데모 서버와 Manager API를 함께 다시 빌드하세요.

## 빠른 실행

> [!WARNING]
> 로봇 주변을 비우고 비상정지 버튼에 손이 닿는 곳에서 실행하세요.
> 3번까지는 데모가 로봇을 움직이지 않고, 4번에서 메뉴를 고르면 움직입니다. 1번 bringup 중에는 로봇이 움직일 수 있습니다.

**1. 로봇과 손목 카메라 켜기** — `ai_worker` 컨테이너

```bash
ros2 launch ffw_bringup ffw_sg2_follower_ai.launch.py launch_cameras:=demo
```

카메라는 약 20초 뒤에 켜집니다. 아래 두 명령이 모두 `16UC1`을 출력하면 준비된 것입니다.

```bash
ros2 topic echo --once /camera_left/camera_left/depth/image_rect_raw --field encoding
ros2 topic echo --once /camera_right/camera_right/aligned_depth_to_color/image_raw --field encoding
```

**2. 데모 컨테이너 들어가기** — 로봇 호스트

```bash
cd /home/robotis/ai_worker_demo/cyclo_solution
bash docker/container.sh start
bash docker/container.sh enter
```

**3. 데모 서버 켜기** — 데모 컨테이너

```bash
ros2 launch demo_1f full_demo.launch.py
```

**4. 메뉴로 동작 실행하기** — 데모 컨테이너의 다른 터미널

```bash
ros2 run demo_1f action_runner.py
```

처음에는 `1`(시작 자세)로 확인한 뒤 `d`(전체 데모)를 실행하세요.
브라우저에서 조작하려면 [웹 관제](web_control/README.md)를 참고하세요.

<details>
<summary><b>카메라 설정이 맞지 않을 때</b></summary>

- `launch_cameras:=demo`는 이 데모용으로 `ai_worker`에 추가한 값입니다. 손목 카메라 두 대만 켜고 depth를 숫자 그대로 보냅니다.
- 이 값이 없는 `ai_worker`에서는 `launch_cameras:=false`로 켠 뒤, 다른 터미널에서 `ros2 launch ffw_vision wrist_cameras.launch.py`를 실행합니다.
- 기본값(`true`)으로 켜면 depth가 색을 입힌 영상으로 나와 인식 노드가 `DEPTH_INVALID`를 냅니다.
- bringup에 `init_position_file`은 쓰지 마세요. 헤드 각도가 관절 한계를 넘어 핸드오버가 실패합니다.

</details>

## 메뉴

글자를 입력하고 Enter를 누릅니다.

| 키 | 전체 동작 |
|:---:|---|
| `d` | 전체 데모 1회 |
| `l` | 전체 데모 반복 |
| `s` | 반복 중, 이번 회차를 마치고 시작 자세에서 정지 |
| `c` | 지금 동작 취소 |
| `r` | 멈춘 단계부터 재개 |
| `p` | 상태 확인 |
| `q` | 메뉴 종료 (서버는 계속 켜져 있음) |

| 키 | 개별 동작 | 먼저 끝나 있어야 할 동작 |
|:---:|---|:---:|
| `1` | 시작 자세 (양손을 엶) | – |
| `2` | 오른손으로 셀 집기 | – |
| `3` | 셀 넘기기, 오른손 → 왼손 | `2` |
| `4` | 왼손을 컵으로 이동 | `3` |
| `5` | 컵에 셀 놓기 | `4` |
| `6` | 왼손으로 컵 집기 | – |
| `7` | 컵 넘기기, 왼손 → 오른손 | `6` |
| `8` | 바구니에 붓기 | `7` |
| `9` | 컵 돌려주기, 오른손 → 왼손 | `8` |
| `0` | 컵 내려놓기 | `9` |

## 멈췄을 때

> [!CAUTION]
> `1`과 `d`는 **양손을 열면서** 시작합니다. 손에 컵이나 셀이 있으면 먼저 받아 주세요.

| 상황 | 할 일 |
|---|---|
| 결과에 `재개 가능: True` | 원인을 해결하고 `r` |
| 컵을 넘기기 시작한 뒤 멈춤 | 재개할 수 없습니다. `7` `8` `9` `0` 중 남은 동작을 차례로 실행 |
| `CUP_NOT_FOUND` | 컵이 왼손 카메라 시야 안에 똑바로 서 있는지 확인 |
| `DEPTH_INVALID` | bringup을 `launch_cameras:=demo`로 켰는지 확인 |
| `STOP_UNCONFIRMED` | 로봇이 멈췄는지 눈으로 확인한 뒤 데모 서버를 재시작 |

움직이기 전에 생긴 일시적인 실패는 자동으로 최대 2번 다시 시도합니다.

## 화면으로 확인

| 화면 | 주소 | 내용 |
|---|---|---|
| 컵 인식 | `http://192.168.6.2:8765` | 손목 depth, 컵 위치 |
| 셀 인식 | `http://192.168.6.2:8767` | 바구니 안의 셀 검출 결과 (사진 1장마다) |
| 함께 보기 | `http://192.168.6.2:8765/all` | 컵 위치, 셀 검출, 마지막 셀 집기 계획 (10장을 합친 셀 방향과 집기 자세) |
| 웹 관제 | [web_control/README.md](web_control/README.md) | 로봇 켜기, 데모 실행, 로그 |

<details>
<summary><b>PC에서 RViz로 보기</b></summary>

```bash
export ROS_DOMAIN_ID=30
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.6.2:7447"]'
ros2 daemon stop
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix ffw_moveit_config)/share/ffw_moveit_config/config/moveit.rviz
```

</details>

<details>
<summary><b>실행 시간 비교하기</b></summary>

`d`와 `l`의 실행 시간은 데모 컨테이너의 `/root/demo_runs/`에 CSV와 그래프로 쌓입니다.
기록을 끄려면 `full_demo.launch.py`에 `log_runs:=false`를 붙입니다.

```bash
ros2 run demo_1f summarize_runs.py
```

</details>

## 설정

| 바꾸고 싶은 것 | 파일 |
|---|---|
| 셀 담는 횟수, 재시도, 시작 자세, 붓기 각도 | `config/demo.yaml` |
| 동작 속도 | `config/speeds.yaml` |
| 컵 크기, 컵 접근과 셀 놓기 | `config/approach.yaml` |
| 컵 집기 | `config/pick.yaml` |
| 셀·컵 넘기기 자세 | `config/handover.yaml` |
| 붓기 궤적 선택 | `config/pour_fixed_shake.yaml` |
| 셀 집기 | `modules/dynamixel_pick/ffw_pick/config/pick.yaml` |
| 셀 파지 후보 | `modules/dynamixel_pick/ffw_grasp/config/dynamixel_top_grasp.yaml` |

**책상 높이나 바구니 테이프가 바뀌면** 여러 파일의 값을 함께 바꿔야 합니다. 직접 고치지 말고 **데모 컨테이너 안에서** 도구를 쓰고, 데모 서버를 다시 켜세요. 빌드는 필요 없습니다.

```bash
cd /root/ros2_ws/src/demo_1f
python3 tools/set_desk.py --check             # 현재 값 확인
python3 tools/set_desk.py 74.5 --tape on      # 72 또는 74.5 cm, 테이프 on/off
```

바꾼 값은 컨테이너를 껐다 켜도 유지됩니다. 컨테이너를 새로 만들면 기본값(72 cm, 테이프 on)으로 돌아갑니다.

**속도를 바꿀 때**
- `speeds.override`는 모든 동작에 곱해지는 배율이며 현재 1.8입니다. 더 올리려면 `speeds.hpp`의 `kMenuCapOverride`도 함께 올려야 합니다.
- `speeds.yaml`에 없는 단계 이름을 적으면 서버가 켜지지 않습니다.

**붓기 설정(`pour.*`)을 바꾸면** 저장된 붓기 궤적 `config/trajectories/pour_base.mcap`도 다시 만들어야 합니다.

## 코드 수정과 빌드

데모 컨테이너에는 소스가 **복사되어** 있습니다. 호스트에서 고친 파일은 컨테이너에 넣어야 반영됩니다. yaml과 Python 파일은 2번(빌드)을 건너뛰어도 됩니다.

**1. 바꾼 파일 복사** — 로봇 호스트

```bash
cd /home/robotis/ai_worker_demo/cyclo_solution
docker cp src/nodes/main.cpp docker-demo_1f-1:/root/ros2_ws/src/demo_1f/src/nodes/main.cpp
```

**2. 빌드** — 데모 컨테이너

```bash
cd /root/ros2_ws && source install/setup.bash
colcon build --symlink-install --packages-select demo_1f \
  --base-paths src/demo_1f src/demo_1f/modules/dynamixel_pick/ffw_* \
  --cmake-args -DBUILD_TESTING=OFF
```

**3.** 데모 서버를 다시 켭니다.

| 컨테이너 명령 | 하는 일 |
|---|---|
| `bash docker/container.sh start` | 켜기 (컨테이너가 없으면 이미지를 받아 만들고 TensorRT 엔진 생성, 약 15분. 받을 수 없으면 직접 빌드) |
| `bash docker/container.sh enter` | 들어가기 |
| `bash docker/container.sh stop` | 끄기 (안의 파일은 유지) |
| `bash docker/container.sh rebuild` | 이미지를 다시 빌드하고 컨테이너를 새로 만들기 |

> [!WARNING]
> `rebuild`는 컨테이너 안의 파일(`/root/bags`, `/root/demo_runs` 등)을 지웁니다. 먼저 백업하세요.
> 다른 컨테이너와 compose 프로젝트 이름이 같으므로 `--remove-orphans`는 쓰지 마세요.

## 코드 구조

```mermaid
flowchart LR
    cam[손목 카메라] --> cupsee[컵·바구니·책상 인식<br/>scripts/wrist_*.py]
    cam --> cellsee[셀 인식·파지 계산<br/>ffw_vision · ffw_grasp]
    menu[메뉴 · 웹 관제] --> mgr[demo_manager<br/>순서·모션·복구]
    cupsee --> mgr
    cellsee --> pick[셀 집기<br/>ffw_pick]
    mgr --> pick
    mgr --> moveit[MoveIt 2 · 컨트롤러]
    pick --> moveit
```

| 폴더 | 내용 |
|---|---|
| `src/nodes/` | 실행 시작점 `main.cpp` |
| `src/tasks/` | 데모 순서, 재시도, 복구, 취소 |
| `src/motions/` | 동작별 코드: 시작 자세, 집기, 놓기, 넘기기, 붓기 |
| `src/runtime/` | 로봇 상태, 경로 준비와 실행, 설정 읽기 |
| `src/moveit_plugins/` | MoveIt 플러그인 |
| `scripts/` | 컵·바구니·책상 인식, 메뉴, 자세 생성 |
| `modules/dynamixel_pick/` | 셀 인식([ffw_vision](modules/dynamixel_pick/ffw_vision/README.md)), 파지 계산([ffw_grasp](modules/dynamixel_pick/ffw_grasp/README.md)), 집기([ffw_pick](modules/dynamixel_pick/ffw_pick/README.md)) |
| `web_control/` | 웹 관제 |
| `tools/` | 책상 높이 전환, 기록·분석 도구 |
| `launch/` · `config/` · `docker/` · `test/` | 실행, 설정, 컨테이너, 테스트 |

**처음 읽는 순서:** `src/nodes/main.cpp` → `src/tasks/demo_flow.cpp`(다음 단계 결정) → `src/tasks/demo_runner.cpp`(단계 실행) → 관심 있는 `src/motions/`

**새 컵 동작 추가:** `CupMotion`을 구현하고 `main.cpp`의 `TaskManager` 목록에 액션 이름과 함께 등록합니다.

## 테스트

```bash
bash test/run_isolated.sh   # 로봇과 분리된 컨테이너에서 빌드·전체 테스트
bash scripts/lint.sh                           # 코드 스타일 (requirements-lint.txt 설치 필요)
```

가상 하드웨어로 순서, 취소, 경로를 확인합니다. 실제로 물체를 잡는지는 로봇에서 확인해야 합니다.
