# D49 줄 끝 · 시작점 띄우기와 청소 로봇 Nav2 goal MPPI 준비, 2026-12-16

가지 `feat/clean-avoid-fix-2026-12-16`, 바탕 `origin/integ/real-1216` `997c7ea33`(관제 코드 `pc/fleet_core`는 `91be2ab8`과 같다).

## A. 기억한 구간에서 잘린 줄의 끝 · 시작점 띄우기

### na6에서 (0.800, 0.537)로 간 까닭

`../real_1216/README.md`는 "비용 지도는 녹화하지 않았다"고 적었지만, 관제가 받은 비용 지도(치명 칸) 353장이 관제 기록(`../real_1216/fleet/fleet_1216_na6.jsonl`의 `on_costmap`)에 남아 있다. 그 지도를 실제 판정 함수에 넣어 보았다.

| 때 | 물체 둘레 치명 칸 가운데 관제가 세는 것(청소 격자 빈칸 위) | (0.800, 0.537) |
|---|---|---|
| 1바퀴째 멈춘 때 | 서쪽 면 x 0.865부터 | 몸 + 여유 안에 있음 → 0.735를 고름 |
| 바퀴 끝 다시 시도가 막혀 기억한 때 | 동쪽 면 x 0.935만 | 없음 → 구간 끝을 0.800에 둠 |
| 2바퀴째 goal을 보낸 때 | 동쪽 면 x 0.935만(줄 남쪽 칸은 9.2 cm 거리에 있었으나 격자 빈칸이 아니라 세지 않음) | 없음 → 0.800 그대로 보냄 |

관제는 기억할 때도 보낼 때도 이미 1바퀴 규칙(몸 반지름 + 여유 11.5 cm)으로 보고 있었다. 지도에 물체의 한쪽 면만 있어서 통과한 것이다. 그래서 지금 지도만 보는 규칙을 다시 넣으면 같은 자리가 나온다.

### 고침 (`clean_avoid_remember` 안, 새 스위치 없음)

1. 줄을 자를 때 앞 조각의 끝과 뒷조각의 시작을, 구간 끝에서 물러나며 처음 만나는 "몸 반지름 + `clean_avoid_margin_m` 안에 치명 칸이 없는 자리"로 고른다. 뒷조각으로 가는 goal도 같다.
2. 이때 지금 지도의 치명 칸에 더해, 그 줄에서 앞서 멈추거나 돌아간 때 본 물체 칸도 함께 본다. 다른 로봇 둘레의 칸은 모으지 않는다. 기억한 구간과 함께 잊는다.
3. 비용 지도가 없거나 오래됐으면 구간 끝에서 몸 반지름 + 여유만큼 더 물러난다.
4. 기억한 구간 너머에 설 자리가 없으면 goal을 보내지 않고 남은 부분을 바퀴 끝 다시 시도로 남긴다(전에는 시작점으로 보냈다).

### 판 전 기준 (결과를 본 뒤 바꾸지 않는다)

왜 헤드리스인가: 바뀌는 것은 관제가 어디로 goal을 보내는가뿐이다(`docs/시험_단계_안내.md`).

- 장면 · 배치 · 세는 법: `../clean_avoid_remember/run_remember.py`의 S0 ~ S3 그대로. seed는 S1 ~ S3 166 ~ 170, S0 166 ~ 167. 이 seed는 아직 한 판도 돌리지 않았다(개발 확인은 seed 1 ~ 5).
- 명령: `python3 results/2026-12-16/clean_avoid_fix/run_fix.py --before <91be2ab8 작업 폴더> --out round1`

합격(모두):

1. D49 기준 2 ~ 4가 그대로 통과한다. 켬에서 기억한 구간 앞 멈춤 0 · 다시 보냄 0 · 기억하기 전 다시 보냄은 한 번, 켬의 위반 0 · 물체 접촉 0, S0 사건 기록이 끔과 같음.
2. 2 · 3바퀴째 청소 로봇 중심과 물체 중심 사이 최소 거리가 **seed마다** 고치기 전(`91be2ab8`, 같은 장면 · seed)보다 작지 않고(허용 오차 없음), 접촉 0.

기록만: 덮은 비율, 바퀴 시간, 한쪽 면 지도 판.

- **이 장면은 나빠지지 않았는지만 본다.** 가짜 세계의 비용 지도는 늘 물체 전체를 보여 주므로 na6의 일이 생기지 않는다. 개발 seed에서도 최소 거리는 고치기 전과 같았다.
- na6의 일은 단위 시험으로 본다: 실물 비용 지도 세 장을 그대로 넣어, 고치기 전 코드는 0.800을, 고친 코드는 물체 칸에서 11.5 cm 밖을 고르는지.
- 한쪽 면 지도 판(기록만): 같은 장면에서 바퀴 끝 다시 시도부터 비용 지도에 물체의 로봇 쪽 절반 칸만 남긴다. 실물 지도를 흉내 낸 것이라 합격에 쓰지 않는다.

미달이면 값을 바꿔 다시 재지 않고 기록 · 보고한다.

### 결과 (본판 seed 166 ~ 170, `round1.md` · `round1.json`)

**합격. 다만 기준 ②의 거리는 15판 가운데 13판에서만 쟀다.** 나머지 2판은 "줄지 않음"이 아니라 미측정이다.

본판은 코드 `e27df5119`로 돌렸다. Codex 검토 뒤 비용 지도가 낡은 때의 goal을 고치고 같은 seed를 다시 돌렸더니 81판의 기록이 모두 완전히 같았다(이 장면에서는 지도가 낡지 않는다).

| 기준 | 결과 |
|---|---|
| ① D49 기준 2: 기억한 구간 앞 멈춤 · 다시 보냄 | 0 · 0 (S1 ~ S3 켬 15판) |
| ① D49 기준 2: 기억 전 다시 보냄이 한 번이 아닌 구간 | 0 |
| ① D49 기준 3: 켬의 위반 · 물체 접촉 | 0 · 0 |
| ① D49 기준 4: S0 사건 기록이 끔과 같음 | 2 / 2 |
| ② 2 · 3바퀴째 최소 거리가 고치기 전보다 작은 판 | 0 / 13 (모두 소수 넷째 자리까지 같음). **15판 가운데 S1 seed 166 · 170은 상한 2700 s 안에 첫 바퀴를 못 끝내 잴 것이 없다.** 고치기 전 코드도 같다 |
| ② 접촉 | 0 |

기록만:

- 덮은 비율과 바퀴 시간은 고치기 전과 같다.
- 한쪽 면 지도 판: S3의 최소 거리가 0.136 → 0.152 m, S1이 0.154 → 0.159 m로 늘었다. S2는 같다. S1 seed 167 한 판은 0.1592 → 0.1591 m로 0.1 mm 줄었다. 개발 seed(1 ~ 5)에서는 S1 2판, S3 1판이 최대 8 mm 줄었다. 접촉은 모두 0이다.

**이 결과로 말할 수 있는 것은 "나빠지지 않았다"까지다.** na6에서 닿은 일을 고쳤는지는 단위 시험(`pc/fleet_core/test/test_zone_clean_remember.py`)이 본다. 실물 비용 지도 세 장을 넣으면 고치기 전 코드는 0.800을 고르고, 고친 코드는 본 물체 칸에서 11.5 cm 밖을 고른다. 실물에서는 아직 보지 않았다.

fleet_core 전체 시험: 2618개 통과, 12개 실패. 실패 12개는 `../main_failing_tests.md`에 적힌 것과 같다.

세지 않는 칸: 치명 칸은 1바퀴 돌아가기와 같은 규칙으로 청소 격자의 빈칸에 있는 것만 센다(진열대 · 벽을 물체로 보지 않으려는 것). 물체가 진열대 칸에 걸쳐 있으면 걸친 쪽과의 거리는 11.5 cm보다 가까울 수 있다.

## B. 청소 로봇 Nav2 goal을 MPPI(A3g)로

### 확인 결과: `CLEANER_NAV=1`을 그대로 쓴다(`CLEANER_NAV_CTL`은 만들지 않았다)

시연 프로필(`demo_1214.conf`)에 `NAV_CTL=a3g`가 이미 있어 `CLEANER_NAV=1`만 더하면 된다. na6 스위치에서 로봇 `start.sh`에 붙는 값은 다음과 같이 바뀐다.

| 로봇 | 바뀌는 것 |
|---|---|
| 청소 pode2 | `NAV_CTL=a3g` 하나가 더해진다 |
| 운반 pode1 | 없다 |

| 청소 로봇이 달리는 구간 | 지금 | `CLEANER_NAV=1` |
|---|---|---|
| Nav2 goal: 물체 돌아가기, 기억한 구간 건너기, 줄 시작점으로 가기, 집에 올 때 길 다리 | FollowPathGoal(RPP) | **A3g(MPPI)** |
| 청소 줄(FollowPath) | RPP | 그대로 |
| 진열대 칸 들어가기 · 물러나기(FollowPathReverse 등) | RPP | 그대로 |
| 가장자리(FollowWall) | 이 키트는 청소 로봇을 `CLEANER=1` 없이 띄워 쓰지 않는다 | 그대로 |
| 도킹(pode_dock) | 속도 명령을 직접 낸다 | 그대로 |

`make_params.py` 출력을 rpp와 a3g로 견주면 더해지는 것은 A3g controller 블록 하나와 controller 목록의 이름 하나다. FollowPath · FollowPathThrough · FollowPathReverse 값과 `avoidance.yaml`은 같다. 행동 트리는 Nav2 goal의 기본 controller 이름만 바뀐다.

`CLEANER_NAV=1`로 같이 넘어갈 수 있는 스위치:

| 스위치 | 이번 판 |
|---|---|
| `NAV_PLANNER` · `LOCAL_INFLATION` | 프로필에서 비어 있어 넘어가지 않는다. **채우면 청소 로봇에도 간다** |
| `KEEP_TIMED` | 청소 로봇은 길 유지를 끄므로(`PLAN_KEEP=0`) 넘어가지 않는다 |
| `AISLE_FIRST` · `PLAN_FAIL_RETRY` · `RPP_CENTER` | `CLEANER_NAV`와 상관없이 운반 로봇만 받는다 |

### 알고 돌 것

- A3g는 운반 로봇에서 길 유지를 켠 채 확인했다. 청소 로봇은 길 유지를 끈 채 쓰는 것이 처음이다.
- MPPI는 물체 옆에서 느려진다. 돌아가기가 막힘으로 끝나는 일이 늘 수 있다.
- A3g의 멈춤은 launch 로그에 `Optimizer fail to compute path`로 남는다. `../real_1216/scripts/tally.py`는 `collision ahead`만 세므로 둘을 따로 센다.

## 실물 판 준비 (D47 IMU 녹화 포함)

**실물 판 `1216_fix1`(20:19 ~ 20:23)은 1바퀴째 끝에 청소 로봇이 물체에 닿아 멈췄다.** 기록과 까닭은 `../real_1216/README.md`. 앞 막힘 검사의 빈틈을 고치기 전에는 물체를 놓고 청소 판을 돌리지 않는다.

로봇은 청소 pode2, 운반 pode1이다. pode1은 별도 폴더 `~/ifp_1216`만 쓴다(`../real_1216/scripts/bin/ssh`가 바꿔 준다. 다른 사람 폴더 `~/nav2fleet_ws` · `~/nav2fleet_real`은 건드리지 않는다). 판은 사용자가 시작하라고 한 뒤에만 돈다.

### 순서 (이 브랜치의 작업 폴더에서)

1. **PC 관제 덧씌우기 빌드.** A의 고침은 PC 관제 쪽이다. 공용 `build_real1216`은 다른 세션과 지도 화면이 쓰므로 건드리지 않고, 이 가지의 `fleet_core`만 `~/ros2camp/build_fix1216`에 빌드한다.
   ```bash
   W=$(git rev-parse --show-toplevel); B=~/ros2camp/build_fix1216
   env -i HOME=$HOME PATH=/usr/bin:/bin LANG=C.UTF-8 bash -c "source /opt/ros/jazzy/setup.bash && source ~/ros2camp/build_real1216/install/setup.bash &&
     colcon --log-base $B/log build --base-paths $W --build-base $B/build --install-base $B/install --packages-select fleet_core --allow-overriding fleet_core"
   ```
   판 도구(`common.sh`)가 `build_fix1216/install/setup.bash`를 읽는다. 이 파일이 `build_real1216`을 먼저 읽고 `fleet_core`만 덧씌운다.
   `drive.sh up`과 `fleet`은 관제가 쓸 `fleet_core`가 이 가지 코드와 다르면 시작하지 않는다. 관제 시작 줄에 커밋과 `fleet_core` 경로가 찍히고, 둘 다 `fleet/commit_<TAG>.txt`에 남는다.
2. **두 로봇에 배포하고 md5를 맞춘다.** `IMU_REC`가 로봇 키트를 바꾸므로 꼭 한다. 빌드와 md5 확인까지 이 명령이 한다.
   ```bash
   results/2026-12-16/real_1216/scripts/deploy.sh pode2 pode1      # 두 로봇 모두 "같음"이어야 한다
   ssh pinky@192.168.0.201 'source /opt/ros/jazzy/setup.bash; ros2 pkg prefix nav2_mppi_controller'   # pode2에 MPPI가 있는지
   ```
3. **IMU 점검(로봇마다 한 번, 스택이 내려가 있을 때).**
   ```bash
   results/2026-12-16/clean_avoid_fix/imu_check.sh
   ```
   로봇마다 `IMU 점검: ok 29.2 Hz ...` 또는 `IMU 점검: no <까닭>`이 나온다. `no`인 로봇은 `IMU_REC=1`을 줘도 IMU 없이 뜬다. **판을 막지 않는다.** 까닭만 판 기록에 적는다.
   11-24 기록으로는 pode1이 29.2 Hz였고, pode2는 노드가 초기화에서 멈췄다. 노드의 설정 주기는 100 Hz다.
4. **켜는 줄.**
   ```bash
   export CLEANER_NAV=1 IMU_REC=1 CELL=na TAG=1216_fix1
   results/2026-12-16/real_1216/scripts/drive.sh up       # 다른 창에서 이어서 fleet, 끝나면 Ctrl+C 뒤 down
   results/2026-12-16/real_1216/scripts/drive.sh fleet
   results/2026-12-16/real_1216/scripts/drive.sh down
   ```
   창을 새로 열면 `export` 줄부터 다시 친다. `up`의 시작 줄에 `청소 로봇 pode2 같이 받음(CLEANER_NAV=1)`과 `IMU 녹화: IMU_REC=1`이 보여야 한다.
5. **IMU 기록 확인은 `pack` 전에** 한다(압축하면 못 읽는다).
   ```bash
   source /opt/ros/jazzy/setup.bash; D=results/2026-12-16/real_1216/robot
   for r in pode2 pode1; do python3 results/2026-12-16/clean_avoid_fix/imu_report.py $r $D/$r/$TAG $D/$r/cpu_$TAG.csv; done
   results/2026-12-16/real_1216/scripts/drive.sh pack
   ```

되돌리기: `CLEANER_NAV`와 `IMU_REC`를 비우면 na6과 같은 스위치다.

### 한 것 (2026-12-16 20:00, 사용자 지시로 순서 2 · 3만)

- 배포: `96b5761b9`를 pode2와 pode1(`~/ifp_1216`)에 보내고 빌드했다. md5는 두 로봇 모두 같다. pode1의 다른 사람 폴더는 앞뒤 파일 목록 · 크기 · 시각이 같다. pode2에 `nav2_mppi_controller`가 있다.
- IMU 점검(20:00:34):

| 로봇 | 결과 | 이번 판 |
|---|---|---|
| 운반 pode1 | `imu_raw` 29.2 Hz | IMU 녹화함 |
| 청소 pode2 | 칩(0xa0)은 읽히지만 노드가 초기화에서 멈춰 토픽이 안 나옴(11-24와 같음) | 아래에서 고침(20:15) |

다시 배포(20:06): IMU 점검 도구를 고친 `bd7af28ba`를 두 로봇에 보냈다. md5는 두 로봇 모두 같다. 그 뒤 커밋은 기록뿐이다.

PC 관제(20:03): 순서 1을 했다. `fleet_core`는 `build_fix1216`, 나머지는 `build_real1216`에서 잡히고, 설치본이 가지 코드와 같다. `build_real1216`은 앞뒤 파일 목록 · 크기 · 시각이 같다. 순서 4(판)는 아직 하지 않았다.

pode2 IMU가 안 나온 까닭(사용자 "되게해봐", 20:01부터):

| | pode1 (11-03에 누군가 고침) | pode2 (제조사 그대로) |
|---|---|---|
| 노드 | 센서를 재시작시키지 않고 초기화 | 재시작시킨 뒤 오류 값(0x3A)이 0이 될 때까지 끝없이 기다림. pode2 센서는 6을 냄 |
| 센서 통신 속도(`/boot/firmware/config.txt`) | `dtparam=i2c_vc_baudrate=10000` | 100 kHz(기본) |
| 상태 값 200번 읽기(바른 값 0x05) | 200번 바름 | 133번이 0x85(맨 윗자리 비트가 튐) |

- 손으로 재시작 없이 초기화하면 pode2 센서도 측정을 시작했다(가속도 z 9.50 m/s²). 센서 고장은 아니다.
- **20:02에 내가 재시작 명령을 보낸 뒤 pode2 센서가 버스에서 사라졌다.** pode1 노드의 주석에 적힌 증상과 같다. 1분 넘게 기다려도 돌아오지 않았고, 로봇 전원을 껐다 켜야 할 것으로 본다(추정).
- 한 것: pode1과 같은 노드를 pode2의 `~/nav2fleet_ws/src/pinky_imu_bno055`에 덧씌워 빌드했다(고친 내용 `pinky_imu_bno055.patch`). 제조사 폴더 `~/pinky_pro`는 그대로다. 되돌리려면 `~/nav2fleet_ws/{src,build,install}/pinky_imu_bno055`를 지운다.
- 사용자 허락으로 20:11에 pode2 `/boot/firmware/config.txt` 끝에 `[all]` · `dtparam=i2c_vc_baudrate=10000`을 넣고(파일이 pode1과 같다) 종료한 뒤 전원을 껐다 켰다. 원래 파일은 `/boot/firmware/config.txt.before_imu_1216`이다.

**다시 점검(20:15): 두 로봇 모두 나온다. 이번 판은 둘 다 IMU를 녹화한다.**

| 로봇 | `imu_raw` | 상태 값 200번 읽기 |
|---|---|---|
| 청소 pode2 | 29.2 Hz | 200번 바름(고치기 전에는 67번) |
| 운반 pode1 | 29.2 Hz | 200번 바름 |

- 값이 드물게 튄다. 서 있는 pode2에서 300번 가운데 가속도 z 1번(-318 m/s²), 각속도 y 2번(-8.3 도/s)이 튀었고 pode1도 비슷하다. bag을 분석할 때 이런 한 표본짜리 값은 걸러야 한다.
- 이 설정은 카메라 제어선(i2c-10)도 10 kHz로 낮춘다. 다시 켠 pode2에서 카메라가 잡히고 4 s 촬영이 오류 없이 끝났다. 프레임 수는 재지 않았고, `drive.sh up`이 15 ~ 19 Hz인지 본다.
- pode2의 원래 노드는 각속도를 도/s로, 고친 노드는 rad/s로 낸다. 지금은 두 로봇 모두 rad/s다.

### 볼 것

| 볼 것 | 어디서 | na6 값 |
|---|---|---|
| 접촉 0 (안전 기준. 어기면 바로 정지) | 사용자 눈 | 2바퀴째 청소 pode2 왼쪽이 물체에 닿은 것으로 계산됨 |
| 2바퀴째 줄 8 끝점 · 시작점이 물체 칸에서 11.5 cm 밖 | 관제 기록 | (0.800, 0.537), 물체 서쪽 면 칸(x 0.865)에서 11.5 cm 안 |
| 물체 돌아가기 성공 · 실패 횟수 | 관제 기록 | `../real_1216/tally_1216_na6.md` |
| 청소 로봇 멈칫: `collision ahead` · `Optimizer fail to compute path` 따로 | pode2 launch 로그 | `collision ahead` 295줄, 정지 5번 |
| 청소 보드 CPU 평균 | `cpu_<TAG>.csv` | 55.7 % (운반 pode1 57.6 %) |

기록만(판정에 쓰지 않는다): IMU 토픽 주기, bag에 담긴 시간과 빈틈, IMU 노드 CPU. `imu_report.py`가 셋을 찍는다. 노드 CPU는 IMU 노드 자신의 몫이고, bag에 쓰는 몫은 따로 나오지 않는다. 청소 로봇은 A3g도 함께 켜지므로 보드 CPU가 는 것을 모두 IMU 탓으로 읽지 않는다.

### 아직 확인하지 않은 것

- `IMU_REC`는 가짜 노드 · 가짜 로봇으로만 시험했다. 로봇에서 IMU 노드를 주행과 함께 띄운 적은 없다.
- IMU는 `/dev/i2c-0`을 쓴다. 카메라와 함께 쓸 때 문제가 없는지 본 적이 없다. 카메라가 안 뜨면 `IMU_REC`를 비우고 다시 뜬다.
- pode1의 `~/ifp_1216`에서 `pinky_imu_bno055`가 보이는지는 3번 점검에서 처음 본다.
