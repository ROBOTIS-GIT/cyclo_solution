# AI Worker SG2 웹 관제

PC 브라우저에서 **로봇 Bringup, Full Demo, 개별 동작**을 제어하고 진행 상태, 손목 카메라, 로그를 확인합니다.

## 실제 로봇 연결

**아래 명령은 모두 브라우저를 사용할 PC에서 실행합니다.** 터미널 프롬프트가 `robotis@ffw-…`라면 Jetson에 접속해 있는 상태입니다. PC에서 새 터미널을 열고 시작하세요.

기존 데모 컨테이너(`docker-demo_1f-1`)와 빌드된 ROS 워크스페이스가 필요합니다. Cyclo Manager, Zenoh 라우터, `ai_worker` 컨테이너도 실행 중이어야 합니다.

### 1. Jetson으로 웹 파일 복사

처음 설정하거나 웹 파일을 수정했을 때 실행합니다. 웹 파일만 바뀐 경우 ROS 재빌드는 필요 없습니다. `msg/DemoStatus.msg`가 바뀌었다면 `demo_1f`를 먼저 다시 빌드하세요.

```bash
cd ~/ai_worker_vision/cyclo_solution

tar --exclude='web_control/__pycache__' -cf - web_control |
  ssh robotis@192.168.6.2 \
  'docker exec -i docker-demo_1f-1 tar -xf - -C /root/ros2_ws/src/demo_1f'
```

### 2. 서버 켜고 브라우저 열기

이 명령 하나로 Jetson에서 웹 서버를 시작하고, PC의 `8001`번 포트를 그 서버에 연결합니다. SSH 비밀번호를 물으면 평소 Jetson에 접속할 때 쓰는 비밀번호를 입력합니다.

(pc)
```bash
ssh -tt -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8001:127.0.0.1:18000 \
  robotis@192.168.6.2 \
  "docker exec -it docker-demo_1f-1 bash -lc 'source /root/ros2_ws/install/setup.bash && cd /root/ros2_ws/src/demo_1f && exec python3 web_control/server.py --live --ssh-only --port 18000'"
```

터미널에 `LIVE http://127.0.0.1:18000`이 뜨면 **터미널을 켜둔 채 PC 브라우저에서 [http://127.0.0.1:8001](http://127.0.0.1:8001)** 을 엽니다. 화면 상단에 **실기 연결**이 표시됩니다. 이 방식에서는 웹 운영 토큰을 입력하지 않아도 됩니다.

### 3. 웹에서 로봇 준비와 실행

**Bringup 중 로봇이 움직일 수 있습니다.** 작업 공간이 비어 있고 물리 Remote E‑STOP에 손이 닿는지 확인한 뒤 시작하세요. 다른 터미널에서 데모나 로봇 조종을 실행 중이라면, 작업이 끝난 뒤 기존 실행을 종료하고 웹에서 시작하세요.

1. **Bringup → 시작**을 누르고 **준비 완료**를 기다립니다. 양팔·헤드·리프트 컨트롤러 4개와 양쪽 손목 카메라가 준비되면 표시됩니다. 손목 카메라는 Bringup 시작 약 20초 뒤에 켜지며 영상이 들어오기까지 조금 더 걸릴 수 있습니다.
2. **Full Demo → 켜기**를 누르고 **액션 준비 완료**를 기다립니다. 이 버튼은 데모 명령을 받을 준비를 합니다.
3. **시작 자세**로 첫 동작을 확인합니다. 이후 **전체 데모 시작** 또는 **개별 동작**에서 원하는 작업을 실행합니다.

**반복 데모** 중에는 **작업 진행**에 몇 회째인지, 시작한 뒤 지난 시간(멈췄다 재개한 시간 포함), 이번 회차의 셀 개수가 나옵니다. **다음 회차 셀**의 −/+로 개수(1~10)를 바꾸면 지금 회차는 그대로 끝나고 다음 회차부터 적용됩니다. 데모 시작 전에 바꾸면 다음 데모부터 적용됩니다. Full Demo를 껐다 켜면 `config/demo.yaml`의 값으로 돌아갑니다.

웹의 **작업 정지**는 이 화면에서 시작한 동작을 취소하고 새 동작을 잠급니다. **긴급 상황에서는 물리 Remote E‑STOP을 사용하세요.** 로봇 터미널에서는 작업 이벤트, Full Demo 출력, Bringup 로그를 볼 수 있습니다.

사용을 마치면 진행 중인 작업을 끝내거나 취소 결과를 확인한 뒤 **Full Demo → 끄기**, **Bringup → 종료** 순서로 누릅니다. 그다음 웹 서버를 띄운 PC 터미널에서 `Ctrl+C`로 종료합니다.

## 막혔을 때

| 화면이나 터미널 상태 | 확인할 것 |
| --- | --- |
| 브라우저에서 접속이 안 됨 | PC에서 2번 명령을 실행했는지, `LIVE`가 뜬 터미널이 열려 있는지, 주소가 `127.0.0.1:8001`인지 확인합니다. |
| Bringup은 켜졌는데 Full Demo 버튼이 비활성화됨 | Bringup이 **준비 완료**인지 확인합니다. 계속 **준비 중**이면 화면의 활성 컨트롤러 수와 손목 카메라 수신 상태를 보고, **로봇 터미널 → Bringup**에서 오류를 확인합니다. |
| Full Demo가 **시작 중**에서 멈춤 | **로봇 터미널 → Full Demo**에서 오류를 확인합니다. 별도 터미널에서 실행한 Full Demo가 있다면, 로봇이 안전하게 멈춘 상태에서 그 실행을 먼저 종료합니다. |
| 서버 시작 시 `Fatal Python error: Bus error` | 이전 웹 코드가 컨테이너에 남아 있을 수 있습니다. 1번부터 다시 실행해 `web_control/control.py`를 갱신합니다. |

웹의 Bringup 버튼은 Cyclo Manager에 SG2와 `launch_cameras:=demo`를 전달합니다. Jetson의 실제 Bringup 로그에서 이 인자가 전달되고 Full Demo가 액션 준비 상태에 도달하는 것을 확인했습니다. 이 카메라 설정을 지원하는 로봇 쪽 launch 파일이 필요합니다. [기존 SG2 실행 절차](../README.md)

## 로봇 없이 화면만 확인

PC에서 아래 명령을 실행하고 [http://127.0.0.1:8000](http://127.0.0.1:8000)을 엽니다. 화면 상단에 **모의 모드**가 표시됩니다. 모의 모드에서는 버튼과 로그 흐름을 확인할 수 있습니다.

```bash
cd ~/ai_worker_vision/cyclo_solution
python3 web_control/server.py
```

## 사내망 IP로 직접 접속

SSH 터널 없이 접속하려면 HTTPS 인증서와 운영 토큰을 설정합니다. 데모 컨테이너에서 `DEMO_WEB_TOKEN`에 24자 이상의 공백 없는 임의 ASCII 값을 넣고, `--live --host`에 Jetson의 내부망 IP를 지정합니다. 인증서와 키는 각각 `--tls-cert`, `--tls-key`에 전달합니다. 브라우저에서 인증서를 신뢰할 수 있어야 하며, 내부망 방화벽에서는 운영 PC만 해당 포트에 접근할 수 있도록 설정합니다.
