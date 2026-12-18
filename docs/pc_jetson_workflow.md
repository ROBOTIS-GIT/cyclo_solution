# PC에서 작업하고 로봇에 반영하기

2026-12-07부터 Jetson에 인터넷이 없어서, 코드는 PC에서 고치고 로봇(Jetson → 컨테이너)으로 옮겨 실행합니다.
이 문서는 그 순서와 자주 생기는 문제를 정리합니다.

## 1. 구성

| 위치 | 경로·이름 | 역할 |
|---|---|---|
| PC | `~/ai_worker_vision/cyclo_solution` (브랜치 `demo-1f`) | 코드 수정, 커밋, GitHub push |
| Jetson 호스트 | `~/ai_worker_demo/cyclo_solution` (`robotis@192.168.6.2`) | PC 커밋을 받아 컨테이너로 복사 |
| 컨테이너 | `docker-demo_1f-1`, `/root/ros2_ws/src/demo_1f` | 빌드와 실행 (마운트가 아니라 `docker cp`로 복사) |

PC 저장소의 원격은 두 개입니다.

- `origin`: GitHub. push는 PC에서만 합니다.
- `jetson`: `ssh://robotis@192.168.6.2/home/robotis/ai_worker_demo/cyclo_solution`

Jetson의 `origin/demo-1f`는 갱신되지 않아서 뒤처져 보이지만, 그대로 둡니다.

## 2. 기본 흐름

### 2-1. PC: 수정과 커밋

```bash
cd ~/ai_worker_vision/cyclo_solution
git status --short
git add <바꾼 파일들>
git commit -s -m "<한 줄 요약>"
```

- `-s`(Signed-off-by)만 붙입니다. `Co-Authored-By` 줄은 넣지 않습니다.
- 파이썬 테스트처럼 ROS 없이 도는 것은 PC에서 먼저 돌려 봅니다(예: `python3 test/test_wrist_cup_check.py -v`).
- C++ 빌드와 gtest는 컨테이너에서만 됩니다.

### 2-2. PC → Jetson: 보내기

```bash
git push jetson demo-1f:pc/demo-1f
```

Jetson은 `demo-1f`를 체크아웃하고 있어서 같은 이름으로는 push가 거부됩니다. 그래서 `pc/demo-1f`라는 다른 이름으로 보냅니다.

### 2-3. Jetson 호스트: 합치기

```bash
cd ~/ai_worker_demo/cyclo_solution
git status --short
git merge --ff-only pc/demo-1f
git log --oneline -3
```

- `git status`가 비어 있어야 합니다. 비어 있지 않으면 4장을 먼저 봅니다.
- **merge를 빠뜨리면** 이후 `docker cp`가 옛 파일을 복사하고, 빌드도 아무것도 하지 않습니다(5장 참고).
- 끝나면 두 컴퓨터의 `git log --oneline -1` 해시가 같아야 합니다.

### 2-4. Jetson 호스트: 컨테이너로 복사

방금 merge로 바뀐 파일만 복사합니다. `ORIG_HEAD`는 merge 직전 커밋을 가리킵니다.

```bash
cd ~/ai_worker_demo/cyclo_solution
C=docker-demo_1f-1; S=/root/ros2_ws/src/demo_1f
git diff --name-only ORIG_HEAD HEAD
for f in $(git diff --name-only ORIG_HEAD HEAD); do
  if [ -f "$f" ]; then
    docker exec $C mkdir -p "$S/$(dirname "$f")"
    docker cp "$f" "$C:$S/$f"
  else
    echo "skip (deleted in git): $f"
  fi
done
```

- 첫 `git diff` 줄로 복사할 목록을 먼저 확인합니다.
- git에서 지워진 파일은 컨테이너에서 자동으로 지우지 않습니다. 필요하면 따로 지웁니다.
- `docs/`, `tools/`처럼 컨테이너에 필요 없는 파일이 같이 복사되어도 문제없습니다.

### 2-5. 컨테이너 안: 빌드

C++ 코드(`src/`, `include/`), `CMakeLists.txt`, 메시지(`msg/`, `action/`)가 바뀌었거나 **새 파일**이 생겼으면 빌드가 필요합니다.
기존 스크립트·설정·launch 파일만 바뀌었으면 보통 빌드가 필요 없습니다(설치본이 src를 가리키는 링크). 헷갈리면 그냥 빌드합니다. 바뀐 것이 없으면 금방 끝납니다.

C++가 바뀌었을 때는 **full_demo를 먼저 끄고** 빌드합니다. 실행 중인 라이브러리를 덮어쓰기 때문입니다.

```bash
cd /root/ros2_ws && colcon build --packages-select demo_1f --cmake-args -DBUILD_TESTING=ON && source install/setup.bash
ls -l --time-style=+%F_%T build/demo_1f/libdemo_motions.so install/demo_1f/lib/libdemo_motions.so
colcon test --packages-select demo_1f --ctest-args -R "<테스트 이름 일부>"
colcon test-result --verbose | tail -30
```

- C++를 바꿨다면 `ls` 결과의 시각이 **방금 시각**이어야 합니다. 옛 시각이면 새 코드가 빌드되지 않은 것입니다(5장 참고).
- 테스트가 빌드되지 않은 상태면 `colcon test`가 1초 안에 끝나고, `test-result`는 **예전 결과 파일**을 읽어 통과로 보입니다(2026-12-07 사례). `ctest --test-dir build/demo_1f -N | tail -3`의 `Total Tests`가 0이면 `--cmake-args -DBUILD_TESTING=ON`을 붙여 빌드합니다. 이 컨테이너에서는 설정에 남지 않고 다음 빌드에서 다시 OFF가 되므로(2026-12-08 확인), 테스트할 빌드에는 **매번** 붙입니다. 결과 파일 시각은 `ls -l --time-style=+%F_%T build/demo_1f/test_results/demo_1f/`로 확인합니다.
- 바뀐 코드가 다른 라이브러리(`libdemo_runtime.so`, `libdemo_tasks.so`)에 있으면 그 파일의 시각을 봅니다.

**셀 집기 패키지(`modules/dynamixel_pick/ffw_*`)** 는 demo_1f와 따로 설치되어 있고, 설치본이 src를 가리키는 링크입니다(2026-12-09 확인: `install/ffw_grasp/.../dynamixel_top_grasp.yaml -> build/ffw_grasp/...`, 파이썬은 `build/ffw_grasp/ffw_grasp/`를 읽음).

- 기존 `.py`·yaml만 고쳤으면 `docker cp` 후 full_demo만 다시 켜면 됩니다. 빌드는 필요 없습니다.
- 반영 확인은 셀 집기와 같은 파이썬으로 합니다.
  ```bash
  /opt/demo-pick-venv/bin/python3 -c "import ffw_grasp.grasp_planner as g; print(g.__file__)"
  ```
- 새 파일·entry point 추가처럼 빌드가 필요하면 `--base-paths`를 붙입니다. colcon은 demo_1f 패키지 폴더 안의 패키지를 찾지 않아서, 그냥 `--packages-select ffw_grasp`는 `ignoring unknown package`로 아무것도 하지 않습니다.
  ```bash
  cd /root/ros2_ws && colcon build --symlink-install --base-paths src/demo_1f/modules/dynamixel_pick/ffw_grasp --packages-select ffw_grasp
  ```

### 2-6. 컨테이너 안: 다시 실행하고 확인

1. full_demo를 켤 터미널에서 `source /root/ros2_ws/install/setup.bash`를 먼저 합니다.
2. full_demo를 다시 켭니다.
3. 새 파라미터를 추가했다면, 아래 명령에 값이 나오는지로 새 코드가 도는지 확인합니다.
   ```bash
   ros2 param get /handover_demo <파라미터 이름>
   ```
   `Parameter not set`이 나오면 옛 프로그램이 돌고 있는 것입니다.
4. `handover_demo`의 로그는 `/rosout`에 다 나오지 않습니다. `handover_demo.cup` 같은 하위 로거 줄은 로그 파일에서 봅니다.
   ```bash
   tail -F $(ls -t ~/.ros/log/handover_demo_node_*.log | head -1) | grep --line-buffered "<찾을 글자>"
   ```
   full_demo를 다시 켠 **뒤에** 실행해야 새 로그 파일을 따라갑니다.

### 2-7. PC: GitHub에 올리기

로봇 확인까지 끝난 커밋만 올립니다.

```bash
cd ~/ai_worker_vision/cyclo_solution
git push origin demo-1f
```

## 3. 아직 GitHub에 올리지 않은 커밋 고치기

메시지가 틀렸거나 빌드 오류를 고쳐야 할 때, origin에 push하기 전이면 커밋을 고쳐서 다시 보냅니다.

**PC**

```bash
git commit --amend -s -m "<새 메시지>"   # 파일도 고쳤으면 먼저 git add
git push -f jetson demo-1f:pc/demo-1f
```

**Jetson 호스트**

```bash
cd ~/ai_worker_demo/cyclo_solution
git status --short
git reset --keep pc/demo-1f
git log --oneline -3
```

- `-f`(강제 push)는 Jetson의 `pc/demo-1f`에만 씁니다. `origin`에는 쓰지 않습니다.
- `--keep`은 커밋하지 않은 수정이 있으면 멈추므로 안전합니다.

## 4. Jetson에서 직접 고친 경우

로봇 앞에서 급하게 Jetson 파일을 고치는 일이 생깁니다. 이 수정은 반드시 PC 커밋으로 옮겨야 합니다. 그렇지 않으면 다음 merge가 거부됩니다(`Your local changes … would be overwritten by merge`).

### 4-1. 같은 수정을 PC에서 커밋한 경우 (2026-12-07 `7c07723` 사례)

먼저 두 내용이 같은지 비교합니다.

```bash
cd ~/ai_worker_demo/cyclo_solution
git diff <파일>
git show <PC 커밋> -- <파일>
```

`index` 줄의 해시와 `+`/`-` 줄이 같으면, Jetson 수정을 치워 두고 merge합니다.

```bash
git stash
git merge --ff-only pc/demo-1f
git diff stash@{0} HEAD -- <파일>      # 아무것도 안 나와야 함
git stash drop
```

세 번째 줄에서 무언가 나오면 `stash drop`을 하지 말고 차이를 확인합니다. `git stash pop`으로 되돌릴 수 있습니다.

### 4-2. Jetson 수정을 PC로 가져오는 경우

**Jetson 호스트**

```bash
cd ~/ai_worker_demo/cyclo_solution
git diff > ~/jetson_fix.patch
```

**PC**

```bash
cd ~/ai_worker_vision/cyclo_solution
scp robotis@192.168.6.2:~/jetson_fix.patch /tmp/jetson_fix.patch
git apply --check /tmp/jetson_fix.patch && git apply /tmp/jetson_fix.patch
git add <파일> && git commit -s -m "<한 줄 요약>"
git push jetson demo-1f:pc/demo-1f
```

그다음 Jetson에서 4-1의 `stash → merge → 비교 → drop` 순서로 합칩니다.

## 5. 자주 생기는 문제

| 증상 | 원인 | 확인·조치 |
|---|---|---|
| 빌드·테스트는 통과했는데 로봇이 옛 동작 | Jetson에서 merge를 빠뜨려 옛 파일을 복사함 | Jetson `git log --oneline -3`에 새 커밋이 있는지, `build/` 라이브러리 시각이 방금인지 확인 |
| `ros2 param get`이 `Parameter not set` | full_demo를 다시 켜지 않았거나, 켠 터미널에서 `source`를 안 함 | `ps -o pid,lstart -C handover_demo_node`의 시작 시각과 빌드 시각 비교 |
| `colcon test`가 1초 안에 끝나고 테스트 수가 그대로 | 테스트가 빌드되지 않아 옛 결과 파일을 읽음 | 2-5의 `ctest -N`, `-DBUILD_TESTING=ON` |
| merge 거부 (`local changes … overwritten`) | Jetson에서 직접 고친 파일이 있음 | 4장 |
| Jetson `git log`에 `pc/demo-1f` 표시가 HEAD에 없음 | PC에서 새 커밋이 왔는데 아직 merge하지 않음 | 2-3 |
| 컵·책상 관련 인식이 갑자기 안 됨 | 다른 커밋을 기준으로 만든 파일을 복사해서 책상 값이 섞임 | Jetson 호스트에서 `python3 tools/set_desk.py --check` (컨테이너에는 `tools/`가 없음). 컨테이너 파일은 `docker exec $C cat $S/<파일> \| diff <(git show HEAD:<파일>) -`로 비교 |

## 6. 지키는 규칙

- 명령은 사용자가 직접 실행합니다. 명령을 안내할 때는 **PC / Jetson 호스트 / 컨테이너** 중 어디서 실행하는지 적습니다.
- 하위 에이전트에게 작업을 맡길 때는 worktree(`.claude/worktrees/…`)를 만들지 않고, PC 저장소 파일을 직접 고칩니다.
- 커밋은 PC에서 `-s`로만 서명합니다. GitHub push도 PC에서만 합니다.
