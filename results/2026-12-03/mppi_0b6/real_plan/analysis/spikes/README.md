# CPU 97 % 초 · compute_ms 50 ms 호출 맞대기 (12-03 주문 판 1 · 2 · 3, 구간 판 비교)

도구 `../../spike_align.py`, 시험 `../../test_spike_align.py`. 판마다 `<판>/summary.md`(표 전체), `spikes.csv`, `events.csv`, `mapping.json`, `xcorr_curve.csv`.
"그 밖" = 보드 CPU × 4 − 컨테이너 − pode_fsm (코어 %, 400 = 네 코어 다). cpu csv에 없는 프로세스 · 커널이 쓴 몫이다.
"goal 스레드" = 컨테이너에서 goal마다 새로 뜨는 짧은 스레드의 합(controller 계산이 여기서 돈다). 시각은 KST, bag 수신 시각(로봇 시계).

**CPU 기록 시각 맞춤.** cpu csv의 `t_s`는 cpu_log 시작부터 잰 초이고 시작 시각은 어디에도 없다. (1) 범위: bag 파일이 열린 뒤 cpu_log가 떴다(`order_g.sh` 순서) · 감시 프로세스가 처음 보인 줄과 launch 시각(상한은 감시 프로세스가 launch의 가장 이른 시각 줄보다 먼저 떴다고 본다. 같은 launch에서 pid가 이어져 그렇게 보았지만 증명은 아니다) → 폭 2.2 ~ 2.6 s. (2) 그 안에서 모든 `compute_ms` 초당 합과 goal 스레드 CPU의 상관이 가장 큰 시각(판 1 · 2 · 3: r 0.96 · 0.88 · 0.92, 구간 판 0.75). 불확실 = 상관 띠(r ≥ 최대 − 0.05, 어림 규칙이지 오차 한계의 증명은 아니다)와 범위가 겹치는 폭: 판 1 ±1.3 s, 판 2 ±1.5 s, 판 3 ±0.6 s, 구간 판 ±0.4 s. t0 − bag 시작은 1.1 ~ 1.95 s로 네 판이 비슷하다. **판 1 · 2는 1 s 칸 하나 차이를 가를 수 없다.** 도구는 맞춘 t0 하나로 CPU 줄과 ±1 s 사건을 붙인다. 그래서 `spikes.csv`에 앞 · 뒤 초 보드 %(`board_pct_nb`)를 같이 적는다.

## 50 ms 넘은 호출 (16개, 모두 가는 길 E-1 → Q2)

| 판 | 시각 | 구간 안 s | ms | 보드 % | 그 밖 | goal 스레드 % | cpu csv 상위 스레드 | ±1 s 사건 |
|---|---|---|---|---|---|---|---|---|
| 1 | 19:37:02.65 ~ 04.16 | 5.96 ~ 7.46 | 66 · 65 · 84 · 69 | 88 · 96 · 96 · 99 | 139 · 208 · 208 · 230 | 33 · 29 · 29 · 28 | pode_fsm 28, 컨테이너 20 | 그 밖 혹, 주기 놓침 경고, plan · amcl(늘 있음) |
| 2 | 19:41:37.86 ~ 39.38 | 6.04 ~ 7.55 | 81 · 52 · 71 · 85 | 86 · 86 · 95 · 99 | 133 · 133 · 219 · 251 | 33 · 33 · 29 · 24 | pode_fsm 26, 컨테이너 20 | 위와 같음 |
| 3 | 19:47:40.24 ~ 41.16 | 6.27 ~ 7.18 | 61 · 103 · 61 | 98 · 98 · 95 | 241 · 241 · 213 | 29 | 컨테이너 20, pode_fsm 13 | 그 밖 혹, bringup "Failed to read motor data"(−0.03 s), odom 수신 218 ms 끊김 |
| 3 | 19:47:56.86 ~ 58.23 | 22.88 ~ 24.26 | 53 · 184 · 101 · 179 · 61 | 93 · 93 · 98 · 93 · 93 | 177 ~ 248 | 40 · 40 · 32 · 30 · 30 | 컨테이너 28, pode_fsm 21 | 그 밖 혹, "Optimizer fail to compute path" 4줄(56.05 ~ 56.18) · 2줄(58.18 · 58.24), run 로그 "기록"(+0.95 s) |

구간 판 `1203_g`: G 구간 6개, 50 ms 넘은 호출 0. G 구간 안 보드 최대 90 %, 그 밖 최대 157.

## 찾은 것

1. [확정] 16개 모두 "그 밖"이 혹처럼 오른 줄(그 밖 213 ~ 251, 같은 구간 중앙값 136 ~ 142)의 가운데에서 1 s 안에 있다. 맞춘 시각으로는 판 1 · 2의 첫 호출 3개가 혹 바로 앞 줄(그 밖 133 ~ 139)에 든다. 이 차이는 CPU 시각 불확실(±1.3 · ±1.5 s) 안이다. 그 초에 컨테이너 %는 오르지 않고 내렸다(판 1: 145 → 128 → 119). goal 스레드도 24 ~ 40 %로 구간 평소(19 ~ 42 %)를 넘지 않았다. 1 s 칸으로 보면 늘어난 CPU는 cpu csv에 없는 프로세스 쪽이다(`<판>/summary.md` 표, `spikes.csv`의 `others_core_pct` · `goal_threads_pct`).
2. [확정] 주문 판 세 개 모두 그 혹이 관제 시작 약 16 s 뒤부터 판을 내릴 때까지 **16 ~ 17 s 간격으로** 되풀이된다. G 구간 안에서도 밖에서도 그렇다(판 3: 19:47:23 ~ 19:50:11에 11개). 혹이 G 구간 안에 통째로 든 4번(판 1 19:37:03, 판 2 19:41:38, 판 3 19:47:40 · 19:47:57)은 모두 50 ms 넘은 호출이 있었다. 오는 길에는 혹이 구간 밖에 떨어졌다: 판 2는 19:42:28.7 · 19:42:45.7(구간 19:42:32.9 ~ 41.2), 판 3은 19:48:47.6 · 19:49:04.6(구간 19:48:50.4 ~ 19:49:04.45, 끝 0.4 s만 겹친다).
3. [확정] 간격 16.7 s는 `order_g.sh`의 `health_watch`(15 s 잠, 로봇 ssh 2번: `vcgencmd`, launch 로그 grep)와 맞는다. 이 고리가 찍는 run 로그 줄 4개(판 1 19:37:20 "멈춤", 판 2 19:41:55, 판 3 19:47:58 · 19:49:05 "기록")는 모두 혹과 1 s 안이다. 관제 시작(고리 시작) + 2 × 16.7 s − 가는 길 첫 호출 = 6.7 · 6.6 · 6.4 s다. 세 판이 모두 "구간 6 ~ 7.5 s"에 넘은 까닭과 판 3의 둘째 무리(+16.7 s = 23 s)와 맞는다. 구간 판에서는 같은 ssh 확인(`health`, ssh 3번)이 구간 사이에만 돈다. run 로그 "확인" 9줄은 모두 0.4 ~ 1.5 s 앞에 혹(그 밖 221 ~ 240)이 있다. G 구간 안에는 혹이 없고 50 ms 넘은 호출도 0이다.
4. [추측] 늘어난 CPU는 감시 고리의 ssh 접속(sshd, 로그인 셸, grep)이다. 기록에 프로세스 이름이 없어서 보이지 못했다. 가를 측정: 오늘 밤 `top` 기록(C1 ~ C3)에서 혹 초의 상위 프로세스(sshd · bash)를 본다. 또는 G 구간 동안 감시 ssh를 끄거나 고리 간격을 바꿔 넘은 호출이 사라지는지, 같이 옮겨 가는지 본다.
5. [추측] 호출이 길어진 것은 계산이 늘어서가 아니라 CPU를 덜 받아서다(찾은 것 1의 goal 스레드 %에 기댄다). 1 s 칸보다 잘게 보지 못했다. 가를 측정: 호출마다 스레드 CPU 시간(`CLOCK_THREAD_CPUTIME_ID`)과 벽시계 시간을 함께 남긴다.
6. [추측] 판 3 둘째 무리(184 · 179 ms)에는 "Optimizer fail to compute path"가 붙어 있다(판 3에만 8줄, 판 1 · 2에는 0줄). 실패 뒤 다시 계산한 몫이 더해졌을 수 있다. 장애물을 둔 자리와 시각은 기록이 없다.
7. [확정] 보드 97 % 넘은 초는 대부분 기동 중이다(판 1 · 2 · 3 · 구간 판: 17 · 18 · 18 · 16초 가운데 13 · 15 · 14 · 14). G 구간 안은 1 · 1 · 3 · 0초이고, 모두 위 혹의 초다. 나머지는 판을 내리는 중(Ctrl+C 뒤, 컨테이너 0 ~ 66 %)이다.
8. [확정] 넘은 호출 ±1 s 안에 관제 명령(ORDER · ZONE · SEGMENT, MoveOrderCmd)은 0/16이다. Nav2 goal 상태 바뀜, controller 고름, bag 녹화 로그 줄도 0/16이다. AMCL 갱신 · plan 재계획 · costmap은 모든 호출의 87 ~ 100 % 곁에 있어 가르지 못한다(`summary.md` 동시 비율 표).

## 덧붙임: C1 · C2의 top으로 본 것 (12-03 밤)

찾은 것 4를 top 기록으로 봤다(`1203_c1/`, `1203_c2/`, 정리는 `../../README.md` 8절). 혹 초에 CPU를 쓰는 것은 `polkitd` · `dbus-daemon` · `systemd` · `bluetoothd` · `gnome-shell` 등이고, 혹 초 ±1 s 안에 `sshd`가 CPU를 쓴 비율은 C1 24/25, C2 26/26이다. 시각이 겹친다는 것까지가 확정이고, ssh 접속이 원인인지는 `SSH_MUX=1` 또는 `WATCH_S=7` 판으로 가린다.

## 기록되지 않은 것

- cpu csv는 `component_conta*` · `pode_fsm*`만 잡았다. sshd, rosbag2 녹화기, sllidar, bringup, plan_keep, 커널(softirq)은 "그 밖" 합으로만 보인다. si · hi · wa도 없다.
- `health_watch`의 ssh 시각은 기록하지 않았다. 위 시각은 run 로그 줄(1 s 단위)과 간격으로 셈한 것이다. 장애물 시각, behaviour tree · RotationShim 활동, planner_server · costmap 로그 줄도 없다(bag의 `plan` · costmap 토픽만 있다).

## 새 판에 돌리기

```bash
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=67
cd results/2026-12-03/mppi_0b6/real_plan
# 로봇 bag · top · PC bag 다 있을 때
python3 spike_align.py --run <판> --cpu robot/cpu_<판>.csv --launch robot/launch_<HHMMSS>.log \
  --bag robot/<판> --bag-log robot/bag_<판>.log --top robot/top_<판>.txt --pc-bag runs/pcbag_<판> \
  --fleet-out runs/fleet_<판>.out --fleet-jsonl runs/fleet_<판>.jsonl --run-log runs/run_<판>.log \
  --out analysis/spikes/<판>
# 로봇 bag 없을 때(launch 로그 + cpu csv + top + PC bag)
python3 spike_align.py --run <판> --cpu robot/cpu_<판>.csv --launch robot/launch_<HHMMSS>.log \
  --top robot/top_<판>.txt --pc-bag runs/pcbag_<판> --fleet-out runs/fleet_<판>.out \
  --fleet-jsonl runs/fleet_<판>.jsonl --run-log runs/run_<판>.log --out analysis/spikes/<판>
python3 -m pytest -q test_spike_align.py
```

- `--bag`은 `.mcap.zst`만 있어도 된다(임시 폴더에 풀고 지운다). `--top`을 주면 넘은 줄마다 top 상위 5 프로세스와 `us sy wa hi si st id`가 붙는다(`spikes.csv`의 `top5` · `top_*`).
- 로봇 bag이 없으면 호출 시각은 PC 수신 시각이다. launch 로그 사건과는 두 시계의 차와 전송 지연만큼 어긋날 수 있다. 두 bag이 다 있으면 `mapping.json`의 `clock_offset`에 그 차를 적는다. bag 녹화 시작 줄이 없어 범위가 넓어진다. 상관이 약하면(r < 0.5) top 맞춤(±1 s)을 쓰고, 그것도 안 되면 범위 가운데를 쓴다. 쓴 방법은 `summary.md`에 적힌다.
