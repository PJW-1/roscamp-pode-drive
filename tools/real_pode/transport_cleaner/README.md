# 운반 2 + 청소 1(RPP) 실물 실행 안내

2026-12-03 실물 판 B(운반 pode1 · pode3, 청소 pode2, v7, 주문 4건 모두 출고)를 돌린 절차와 스크립트입니다.
기본 구성은 청소 로봇 없음 그대로입니다. 아래 설정을 주고 이 폴더의 스크립트를 돌릴 때만 운반 2 + 청소 1이 켜집니다.

| 파일 | 하는 일 |
|---|---|
| `run.conf.example` | 설정 틀. 로봇 주소(`HOSTS`), 청소 로봇(`CLEANER`), 청소 바퀴 수(`CLEAN_MAX_LAPS`), 기록 폴더(`OUT`), PC 작업 공간(`NAV2FLEET_WS_SETUP`) |
| `conf.sh` | source 전용. `CONF=<파일>` 또는 `~/.config/iponic/transport_cleaner.conf`를 읽는다. 환경에 준 값이 파일 값보다 앞선다 |
| `md5_check.sh REV HOST...` | 로봇에 깔린 9개 패키지 소스와 실행 묶음이 커밋 `REV`와 같은지 본다 |
| `robots.sh start TAG \| stop \| status` | 로봇 셋을 PC에서 ssh로 띄우고 내린다. `stop`은 비상 정지에도 쓴다 |
| `fleet.sh` | PC 관제를 띄운다(`TAG=<이름> fleet.sh`). 가짜 central · 팔, PC 도킹 대역 |
| `test_robots.sh` | `robots.sh` · `md5_check.sh` 시험(가짜 ssh, 로봇 · 네트워크 안 씀) |

## 1. 준비

1. 설정: `run.conf.example`을 `~/.config/iponic/transport_cleaner.conf`로 복사하고 로봇 주소를 채웁니다. PC에서 세 로봇에 키로 ssh가 돼야 합니다.
2. 배포: 로봇마다 `tools/real_pode/deploy.sh pinky@<주소>` 뒤 로봇에서 `cd ~/nav2fleet_ws && colcon build --parallel-workers 2`. `MovePlan` 메시지가 생겼으므로 `fleet_interfaces`와 `pode_fsm`이 다시 빌드돼야 합니다.
3. 확인: `md5_check.sh HEAD pinky@<pode1 주소> pinky@<pode2 주소> pinky@<pode3 주소>`가 세 대 모두 "같음"이어야 합니다.
4. PC: 팀 저장소를 `colcon build`한 작업 공간과 디스커버리 서버(`tools/real_pode/discovery_server.sh`, 통신 값은 `tools/real_pode/net.sh`).
5. 시작 자리(v7, 모두 북쪽): 청소 로봇은 집 **P-1**, 운반 로봇 둘은 `HOSTS`에 적은 순서대로 **P-2 · P-3**에 놓습니다. 청소 로봇이 P-1에 없으면 관제가 `CLEAN_NOT_HOME`으로 청소를 시작하지 않습니다.

## 2. 실행

```bash
cd tools/real_pode/transport_cleaner
./robots.sh start 1204_tc_1      # 한 대씩: 청소(P-1) → P-2 → P-3, 앞 로봇이 IDLE이 된 뒤 다음. 로봇마다 bag → start.sh → cpu_log
./robots.sh status               # 세 대 모두 launch · bag · cpu_log "돎"
TAG=1204_tc_1 ./fleet.sh         # 관제. 주문 4건이 20 s부터 20 s 간격으로 들어온다. Ctrl+C로 끝낸다
./robots.sh stop                 # 세 대를 동시에 내린다
./robots.sh status               # 세 대 모두 "없음"인지 확인
```

- `start`는 기본으로 한 대씩 켠다(사용자 규칙 12-06: 로봇은 한 대씩, 앞 로봇이 IDLE이 된 뒤 다음). 순서는 시작 자리 순서(청소 로봇 P-1 → `HOSTS`의 나머지 둘 P-2 · P-3)다. 앞 로봇을 켠 뒤 PC에서 `ros2 topic echo /<로봇>/state --qos-reliability best_effort --once`로 `IDLE`을 읽어야 다음 로봇을 켜므로, `SUPER=1 source tools/real_pode/pc_env.sh`를 한 터미널에서 친다(`ros2`가 없으면 아무 로봇도 켜지 않고 2로 끝난다).
  - `IDLE_TIMEOUT`(기본 90 s) 안에 IDLE이 안 되면 남은 로봇을 켜지 않고 0이 아닌 값으로 끝난다. 켠 로봇은 그대로 둔다(내리려면 `robots.sh stop`).
  - 다음 로봇을 켜기 전에 앞 로봇의 정지 기록을 ssh로 본다. 이 시작 뒤의 정지 기록이 있거나, ssh가 실패하거나, `logs`를 읽지 못하면 남은 로봇을 켜지 않는다.
  - `PARALLEL=1 ./robots.sh start TAG`는 예전처럼 세 대를 동시에, 상태 확인 없이 켠다. `stop`은 그대로 세 대를 동시에 내린다.
  - `LOC_TRUST=0 ./robots.sh start TAG`는 세 대 모두 시작 자리 확인(`loc_trust`, 12-07부터 기본 켬)을 끈다. ssh는 PC 환경 변수를 넘기지 않으므로 robots.sh가 로봇의 `start.sh` 명령 앞에 붙인다. `0` · `1` · 빈 값 말고는 아무 로봇도 켜지 않고 2로 끝난다.
  - 청소 로봇(`CLEANER`)은 Nav2 goal 길 유지(`pode_plan_keep`)를 끈 채 뜬다(12-12 사용자 결정): robots.sh가 그 로봇의 `start.sh` 명령 앞에만 `PLAN_KEEP=0`을 붙인다. 운반 로봇 둘은 그대로 켬. 시뮬에서 청소 로봇이 같은 goal을 다시 보냈을 때 56 s 전에 지킨 길이 돌아와 진열대 모서리에 닿았다(`results/2026-12-12/cartq_view/README.md`, 브랜치 `feat/rotate-safe-2026-12-10`). 청소 로봇도 켜려면 `CLEANER_PLAN_KEEP=1 ./robots.sh start TAG`(설정 파일에도 적을 수 있고 명령행 값이 앞선다). `0` · `1` · 빈 값 말고는 아무 로봇도 켜지 않고 2로 끝난다.
  - 앞 로봇을 확인한 뒤 다음 로봇의 시작이 닿기 전(ssh 한 번 사이)에 그 로봇에 정지가 먼저 닿아도, 이 시작은 정지보다 먼저 부른 것이라 출발하지 않는다(정지 기록 규칙).
  - 남은 빈틈: 정지 기록 확인이 원격에서 `CLEAR`를 찍은 뒤 ssh가 0이 아닌 값으로 끝나도 진행한다(`CLEAR`는 기록을 읽은 뒤에만 찍는다).
- 관제를 띄우기 전에 세 대가 모두 IDLE이고 위치 추정이 섰는지 봅니다(RViz: `../rviz_pc.sh`). 자리가 어긋났으면 `/<로봇>/initialpose`로 다시 맞춥니다.
- 로봇은 세 대 모두 `DOCK_STUB=1`로 뜨고, 관제는 `dock_wait_robots`에 세 대를 모두 넣습니다. 청소 로봇을 빼면 관제가 그 로봇의 보고를 버립니다(`ROBOT_NOT_REPORTING`).
- 청소 로봇은 운반 로봇과 같은 `start.sh`로 뜹니다(RPP, FollowWall 꺼짐). 다른 점은 길 유지를 끈 것(`PLAN_KEEP=0`, 위)뿐이고, 청소 여부는 관제의 `cleaners` 인자로 정해집니다.
- 관제를 내리면 로봇은 `HEARTBEAT_LOST`로 섭니다(정해진 동작).

## 3. 켜지는 것

| 항목 | 값 |
|---|---|
| 관제 실행 | `pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none robots:="<셋>" cleaners:=<청소 로봇> map_file:=v7 scenario:=real_three_orders monitor:=false dock_wait_robots:="<셋>"` |
| 관제 파라미터 | 기본 `fleet_params.yaml`에서 `clean_max_laps`만 `CLEAN_MAX_LAPS`(기본 1)로 바꾼 사본을 판마다 `OUT`에 만든다. 1이면 청소 로봇이 한 바퀴 뒤 집에 선다 |
| 비키기 | `clean_band_from_plan: true`(기본). 운반 로봇이 보고한 경로(`/{pode}/move_plan`)로 청소 로봇이 비킬 띠를 그린다 |
| 로봇 실행 | `DOCK_STUB=1 PEER_ROBOTS=<셋> ./start.sh <이름> <x> <y> 1.5708` |

## 4. 기록

- PC(`OUT`, 기본 `~/iponic_runs/transport_cleaner`): `fleet_<TAG>.jsonl`(관제 기록), `fleet_params_<TAG>.yaml`, `run_<TAG>.log`, `result_<TAG>/`.
- 로봇(`~/nav2fleet_real`): `bags/<TAG>`, `logs/cpu_<TAG>.csv`, `logs/launch_*.log`.

## 5. 알아 둘 것

- `robots.sh stop`은 로봇마다 먼저 바로 내리고, 진행 중인 시작이 끝나기를 기다린 뒤(최대 120 s) 한 번 더 내립니다. 그 사이에 기다리던 시작 가운데 `stop`보다 먼저 부른 것은 출발하지 않습니다. `stop`보다 나중에 부른 `start`는 새 시작이라 출발할 수 있습니다(아래 "새 `start`는 `stop`이 돌아온 뒤에 부릅니다").
- `robots.sh stop` 뒤에는 반드시 `robots.sh status`로 세 대가 모두 내려갔는지 확인합니다. 잠금 대기를 넘겨 `stop`이 실패하면 진행 중이던 시작이 잠시 남을 수 있습니다.
- `start`와 `stop`의 순서는 PC 시계로 그 명령을 부른 때로 정합니다. 로봇의 `logs/estop.log`에 `stop`이 부른 때가 한 줄씩 쌓이고(지우지 않음), `start`는 자기가 부른 때 이후의 정지 기록이 있으면 출발하지 않습니다. 약속은 이렇습니다. `stop`이 성공(끝 코드 0)으로 돌아오면 그 전에 부른 시작은 모두 내려가 있고 그 뒤에 다시 뜨지 않습니다. `stop`이 도는 동안에는 시작이 잠깐 스택을 띄울 수 있습니다(바퀴는 관제 goal이 있어야 움직입니다). `stop`의 ssh가 늦어 `start`의 확인을 모두 지난 뒤에 닿으면 그 `start`는 출발했다가 `stop`이 닿을 때 내려갑니다(물리적으로 막을 수 없습니다). 정지 뒤에 부른 `start`는 새 시작입니다. 같은 PC에서 부를 때만 맞습니다(PC 둘이면 시계 차이만큼 어긋날 수 있습니다). 급할 때는 로봇의 전원 스위치가 먼저입니다.
- 새 `start`는 `stop`이 돌아온 뒤에 부릅니다. `stop`이 아직 도는 중(첫 내리기 뒤 잠금을 기다리는 동안)에 부른 `start`는 `stop`의 두 번째 내리기에 내려갈 수 있고, 그 `start`가 성공을 돌려준 뒤일 수도 있습니다(정지가 이기는 쪽이라 이 동작은 그대로 둡니다).
- `stop`이 실패(0이 아닌 끝 코드)로 돌아오면(정지 기록 쓰기 실패 · 시작 잠금 시간 초과 등) 위 보장은 없습니다. 파일이 없고 기록도 못 남긴 채 `start`가 bag 단계에서 120 s 넘게 잡혀 있으면 그 `start`가 나중에 출발할 수 있습니다. 이때는 로봇을 들어 올리고 전원을 끕니다.
- 시계를 뒤로 돌려 `start`가 계속 출발하지 않으면 로봇의 `logs/estop.log`를 지웁니다. 지우기 전에 PC에서 `robots.sh` 프로세스가 하나도 없음(`pgrep -f robots.sh`)을 확인합니다. 늦게 닿을 `start`가 남아 있으면 지운 뒤 출발할 수 있습니다.
- `robots.sh start`가 실패하면 먼저 뜬 로봇과 bag이 남아 있을 수 있습니다. 바로 `robots.sh stop`으로 세 대를 내리고 `status`로 확인한 뒤 다시 시작합니다.
- `fleet.sh`가 파라미터 확인에서 멈추면 빈 `fleet_<TAG>.jsonl`이 남습니다. `TAG`를 바꿔 다시 띄웁니다.
- `cpu_log.py` 실행이나 `logs/cpu.pid` 기록이 실패해도 `start`는 성공으로 끝납니다. `status`에서 cpu_log가 "없음"이면 그 판의 CPU 기록이 없습니다.
- `stop.sh` 뒤에 `joint_state_publisher`가 남는 일이 있었습니다. 남았으면 PID를 확인해 그 PID만 끕니다.
- 같은 `TAG`의 관제 기록이 있으면 `fleet.sh`가 시작하지 않습니다. 판마다 `TAG`를 바꿉니다.
