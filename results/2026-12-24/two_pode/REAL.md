# 두 대 장면의 실물 순서: 규칙으로 한 번, LLM으로 한 번

학원 관제 PC에서 이 장면을 영상으로 찍을 때 보는 문서다. **아직 로봇에 올리지도, 움직이지도 않았다.** 설정 파일은 가짜 ssh와 가짜 ros2로 끝까지 돌려 본 것이 전부다.

## 0. 시작하기 전에

- 배포와 주행은 사용자가 하라고 한 뒤에만 한다. 명령은 한 단계씩 치고, 결과를 본 뒤 다음으로 간다.
- **시뮬 판([README.md](README.md) 5절)에서 접촉이 0인 것을 확인하기 전에는 실물에 올리지 않는다.**
  **지금(12-25 07:25)은 올리지 않는다:** 시뮬 판정이 세 번 다 "아직 아님"이다. LLM은 6판 가운데 4판 · 3판 · 4판을 풀었다(기준 5판, 접촉은 모두 0. README 5절 · 6.4절 · 7.4절). 마지막 묶음에서 못 푼 두 판은 LLM이 B를 주차 자리로 보낸 뒤 A가 상자 사이로 되돌아가 낀 것이다. 다시 돌아 통과하고, 사용자가 올리라고 한 뒤에 이 순서를 쓴다. AI가 넘긴 뒤에는 규칙이 제자리에서 돌 자리를 검사하지 않고 로봇을 보낸다(README 5절). 이것을 어떻게 할지도 그 전에 사용자가 정한다.
- 로봇끼리, 또는 로봇이 상자 · 진열대에 닿거나 밀고 가면 바로 멈춘다. 같은 실패가 두 번이면 그만두고 기록한다. 안전 검사는 풀지 않는다.
- **이 판의 로봇은 사람 앞에서 서지 않는다**(카메라를 쓰지 않는다). 관제가 떠 있는 동안 경기장에 손이나 발을 넣지 않는다.
- **이 키트로 켠 로봇은 비상정지 버튼을 따르지 않는다.** 멈추는 방법은 1절의 셋이다.

## 1. 멈추는 방법

출발 전에 셋을 모두 준비한다.

1. **정지 창:** 창을 하나 따로 열어 아래 두 줄까지 쳐 두고, 멈출 때 셋째 줄을 친다. 두 로봇이 함께 내려간다.
   ```bash
   cd <이 저장소>/results/2026-12-24/two_pode
   source real_env.sh stop
   $K/robots.sh stop
   ```
2. **관제 창에서 Ctrl+C:** 관제가 끊기면 로봇이 스스로 선다(`HEARTBEAT_LOST`). 곧바로 1의 명령도 친다.
3. **손으로:** 위 둘은 Wi-Fi로 가므로 통신이 끊기면 닿지 않는다. **로봇을 들어 올리고 전원을 끌 사람이 경기장 옆에 선 뒤에만 시작한다.**

## 2. 학원 PC에 필요한 것(한 번만)

| 필요한 것 | 확인하거나 만드는 법 |
|---|---|
| 이 가지의 코드 | `exp/tight-spots-2026-12-23`을 **따로 된 작업 폴더**에 받는다. 다른 실물 시험에 쓰는 폴더(`integ/real-1218`)는 그대로 둔다 |
| 관제 PC 빌드 | 아래 "빌드" |
| LLM 키 | `~/.config/pode_agent/.env`에 `ANTHROPIC_API_KEY=`를 사용자가 직접 적는다. 값은 화면이나 로그에 찍지 않고, 저장소에 올리지 않는다 |
| 에이전트 가상환경 | `python3 -m venv --system-site-packages ~/.venvs/agent-recovery && ~/.venvs/agent-recovery/bin/pip install strands-agents==1.70.0 mcp==2.3.0 anthropic==2.23.0 python-dotenv==1.2.4 brotli==1.2.1` |
| 인터넷 | 관제 PC에서 Anthropic API에 닿아야 한다. 로봇에는 필요 없다. 로봇 Wi-Fi에 붙은 채로 인터넷이 되는지 먼저 본다 |
| 로봇 둘 | pode1(막히는 로봇 A), pode2(뒤 로봇 B). 두 로봇 모두 `ros2 pkg prefix nav2_smac_planner`가 나와야 한다. 없으면 `sudo apt install ros-jazzy-nav2-smac-planner`(사용자에게 먼저 묻는다) |
| 물건 | 14 × 9 cm, 높이 25 cm 상자 둘(시뮬과 같은 크기). 라이다보다 높아야 하고, 밀려도 다치지 않게 가벼운 것. 줄자, 3 mm 두께의 카드나 판 |

pode3은 쓰지 않는다. 바퀴로 잰 회전과 실제 회전이 다른 로봇이라 좁은 자리에 맞지 않는다.

**빌드(관제 PC).** 저장소 맨 위에서, ROS를 읽지 않은 새 창에서 친다.

```bash
source /opt/ros/jazzy/setup.bash
B=$HOME/ros2camp/build_two_pode
colcon --log-base $B/log build --base-paths . --build-base $B/build --install-base $B/install \
  --packages-up-to iponic_bringup fleet_manager fake_robots service_bridge fleet_gz_sim pode_vision pode_dock
```

**배포와 빌드(로봇, 사용자가 지시한 뒤).** 이 장면만 쓰는 새 폴더 `~/ifp_two`에 넣는다. 다른 실물 시험 묶음(pode1 `~/ifp_1216`, pode2 홈)과 다른 사람의 홈 폴더는 건드리지 않는다. 로봇에 도는 것이 없을 때, 저장소 맨 위에서 한 대씩 친다. pode2는 주소만 `192.168.2.201`로 바꾼다.

```bash
tools/real_pode/deploy.sh pinky@192.168.2.200:ifp_two
ssh pinky@192.168.2.200 'export HOME=$HOME/ifp_two; cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash &&
  colcon build --parallel-workers 2 --packages-skip pode_turn_band --packages-ignore pode_touch_guard &&
  MAKEFLAGS=-j1 colcon build --packages-select pode_touch_guard --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF'
```

두 대가 끝나면 `tools/real_pode/transport_cleaner/md5_check.sh HEAD pinky@192.168.2.200:ifp_two pinky@192.168.2.201:ifp_two`가 두 대 모두 "같음"이어야 한다.

`pode_touch_guard`는 AI가 시킨 움직임에만 쓰는 새 충돌 검사다. 이것이 빌드되지 않으면 LLM 판에서 로봇이 뜨지 않고, 규칙 판은 그대로 된다.

## 3. 놓는 자리

x는 서쪽 벽에서, y는 남쪽 벽에서 잰 거리다. 로봇의 자리는 바퀴 축 가운데(몸은 앞 4.0 · 뒤 7.6 · 양옆 5.6 cm)이고, 상자의 자리는 상자 가운데다.

| 놓을 것 | 가운데 (x, y) | 방향 | 맞추는 법 |
|---|---|---|---|
| pode1(A) | (113.0, 69.5) cm | 동쪽 | 왼쪽 옆면이 북쪽 진열대 앞면(y 75.4)에서 **3 mm**. 카드를 끼워 나란히 맞추고 카드를 뺀다. 몸의 앞 끝이 x 117.0 |
| pode2(B) | (60.0, 60.0) cm | 동쪽 | 몸의 앞 끝이 x 64.0 |
| 상자 1 | (101.5, 50.9) cm | 긴 변이 남북 | 서쪽 끝 x 97.0, 남쪽 끝 y 43.9. 남쪽 진열대 앞면(y 40.4)에서 3.5 cm |
| 상자 2 | (128.0, 64.9) cm | 긴 변이 남북 | 서쪽 끝 x 123.5, 북쪽 끝 y 71.9. 북쪽 진열대 앞면에서 3.5 cm |

- **로봇을 먼저 놓고 켠 뒤, 상자는 두 로봇이 `IDLE`이 된 다음에 놓는다**(시뮬과 같은 차례). 먼저 놓으면 시작할 때의 위치 확인에 상자가 섞인다.
- A의 자리와 방향이 결과를 가장 크게 바꾼다. 관제 검사는 B를 원으로 보기 때문에, **A가 1도만 비뚤거나 진열대에서 몇 mm만 더 떨어져도 "B 옆을 지나는 곧은 후진"을 거절할 수 있다**(5절).
- 바닥에 테이프로 네 자리를 표시해 두면 규칙 판과 LLM 판을 같은 자리에서 찍을 수 있다.

## 4. 한 판의 순서

규칙 판을 먼저, LLM 판을 다음에 찍는다. **두 판은 아래 표의 스위치만 다르다.** 판마다 이름을 새로 짓고, 모든 창에서 같은 줄을 읽는다.

| | 규칙 판 | LLM 판 |
|---|---|---|
| 창마다 읽는 줄 | `source real_env.sh rule 1224_rule1` | `source real_env.sh llm 1224_llm1` |
| 에이전트 복구 | 끔 | 켬 |
| AI 움직임의 새 충돌 검사(`pode_touch_guard`) | 끔 | 켬. AI가 시킨 움직임에만 쓴다 |

창 넷을 쓴다: ① 통신 서버 ② 로봇 ③ 관제 ④ 정지(1절). **넷 모두 새로 연 창이어야 한다**(다른 시험에서 쓰던 창에 남은 값이 설정 파일보다 앞선다). ② · ③은 `cd <이 저장소>/results/2026-12-24/two_pode`에서 시작한다.

1. **① 통신 서버:** `tools/real_pode/discovery_server.sh`를 저장소 맨 위에서 켜 둔다. 이미 떠 있으면 건너뛴다.
2. **④ 정지 창**을 1절대로 준비하고, 로봇을 들어 올릴 사람이 옆에 선다.
3. 로봇 둘을 3절의 자리에 놓는다. **상자는 아직 놓지 않는다.**
4. **② 로봇을 켠다.** pode1이 `IDLE`이 된 뒤 pode2가 켜진다. 바퀴는 돌지 않는다.
   ```bash
   source real_env.sh rule 1224_rule1
   SUPER=1 source $IPONIC_REPO/tools/real_pode/pc_env.sh
   $K/robots.sh start $TAG
   ```
   찍히는 `시작 자리:` 줄이 3절과 같은지 본다. LLM 판이면 pode마다 `AGENT_GUARD=1 AGENT_TOUCH=1`이 보여야 한다.
5. 상자 둘을 놓는다. 로봇을 건드렸으면 정지하고 3부터 다시 한다.
6. **② 로봇이 믿는 자리를 본다.** 3절에서 2 cm 또는 3도(0.05 rad) 넘게 다르면 정지하고 3부터 다시 한다. x · y는 m, `theta`는 rad로 나오고 동쪽이 0이다.
   ```bash
   for r in pode1 pode2; do ros2 topic echo /$r/state --field pose --once --qos-reliability best_effort; done
   ```
7. 카메라 녹화를 켠다. 위에서 보는 화면에 진열대 사이 통로 전체와 두 로봇이 들어와야 한다.
8. **③ 관제를 켠다.** 두 로봇 모두 대기 자리 밖에서 시작했으므로 `basket check ['pode1', 'pode2']`가 찍히고 아무도 움직이지 않는다. 이 줄이 안 나오거나 이름이 하나라도 빠지면 정지한다. LLM 판에서는 관제를 켠 뒤 **30초를 기다렸다가** 다음으로 간다(AI를 준비하는 시간이다. 그 전에 막히면 첫 물음의 답이 늦어 규칙이 이어받는다).
   ```bash
   source real_env.sh rule 1224_rule1
   $K/fleet.sh
   ```
9. **② pode1만 다시 투입한다. 이 명령이 출발 신호다.** pode2는 투입하지 않는다.
   ```bash
   ros2 service call /fleet/reinstate fleet_interfaces/srv/Reinstate "{robot_id: pode1, basket: EMPTY, request_id: $TAG-pode1}"
   ```
   기다리던 주문이 pode1에 가고, pode1은 앞뒤 상자 때문에 길을 찾지 못해 막힌다.
10. 지켜본다.
    - 규칙 판: 앞 시뮬 판에서는 같은 길을 다시 보내다 세 번째 실패에서 격리되고, 스스로 나오지 못했다.
    - LLM 판: 막힌 지 몇 초 뒤 AI가 도구를 고른다. 무엇을 고를지는 정해 두지 않았다. ② 창에서 고른 것을 볼 수 있다.
      ```bash
      tail -f $OUT/fleet_$TAG.jsonl | grep --line-buffered AGENT_
      ```
11. pode1이 진열대 사이를 벗어나거나(x < 57 cm 또는 x > 166 cm), 격리되거나, 3분이 지나면 끝이다. **③에서 Ctrl+C, ④에서 정지**를 친다. 벗어난 뒤의 주문은 찍을 장면이 아니므로 기다리지 않는다.
12. 다음 판은 새 이름으로 3부터 다시 한다. 상자를 치우고, 로봇을 제자리에 놓고, 켠 다음 상자를 놓는다.

남는 기록은 `~/iponic_runs/two_pode/`의 `fleet_<이름>.jsonl`(관제 사건)과 `agent_<이름>.jsonl`(AI에 보낸 상태, 고른 도구와 까닭), 로봇의 `~/ifp_two/nav2fleet_real/bags`이다. 판마다 푼 것 · 접촉 · 격리 · AI가 고른 순서를 README 3절의 뜻대로 적는다. 실물에는 참 자리 기록이 없으므로 접촉은 영상과 눈으로 센다.

## 5. 시뮬과 다른 점

| 다른 것 | 뜻 |
|---|---|
| 자리의 정확도 | 시뮬의 A는 늘 같은 자리다. 실물은 손으로 놓고, 로봇이 믿는 자리도 1 ~ 2 cm 틀릴 수 있다 |
| 관제가 믿는 A의 자리 | 시뮬은 A를 실제보다 1.4 cm 북쪽으로 믿게 했다(앞 비교의 자리를 그대로 씀). 실물은 실제 자리를 시작 자리로 준다 |
| 10 cm 후진 먼저 · 탈출 RL | 실물 키트에는 스위치가 없어 꺼져 있다. 이 장면의 A처럼 진열대에 붙은 로봇에는 시뮬에서도 둘 다 쓰지 않으므로, 막힌 자리에서의 선택지는 같다. A가 진열대에서 떨어진 뒤에는 시뮬에만 탈출 RL이 보일 수 있다 |
| 사람 앞 멈춤 | 시뮬은 "보이는 사람 없음"을 넣는다. 실물은 카메라를 켜지 않는다 |
| 도킹 | 둘 다 대역이 받는다. 장면은 도킹 전에 끝난다 |

**B가 비켜도 A의 곧은 후진이 거절될 수 있다.** 관제는 다른 로봇을 원으로 본다(중심 사이 18.5 cm 이상). B가 남쪽 진열대에 붙어 (83.9, 50.9)에 서면, 계산으로는 A가 통과하는 범위가 아래와 같다.

| A가 믿는 방향 | 통과하는 A의 y |
|---|---|
| 정확히 동쪽(0도) | 69.4 cm 이상 |
| 북쪽으로 1도 | 70.0 cm 이상 |
| 남쪽으로 1도 | 모두 거절 |

시뮬에서 A가 믿는 y는 70.9 cm라 범위 안이지만, 실물의 69.5 cm는 경계에 걸린다. 거절되면 AI는 다른 답을 고른다(모두 세 번까지). 이 여유를 넓히려면 안전 검사를 바꿔야 해서 넣지 않았고, 사용자가 정할 일로 남긴다.
