# 월요일(12-14) 학원 실물: 청소 · FSM 절

> **기준 트리: `release/demo-1214b` 0cb3a0378(12-12 밤, 창 2).** 7a7a03f93에 창 2가 헤드리스 회귀 뒤 959a88d48(`real_pode.launch.py`가 `plan_keep`을 선언하지 않은 launch에서도 pode_fsm을 띄움, 로봇 동작은 같음)과 e21041ecb(원호 전 계획 기준 파일의 v7 home, 시험 자료만)를 합친 끝이다. 0.3절 grep 숫자(0 · 0 · 1)는 0cb3a0378에서 다시 확인했다. 첫 후보 `release/demo-1214`(09793918e)용은 같은 폴더의 `cleaner.md`다. 이 문서는 그 사본에 1214b에서 바뀐 것만 고쳤다.
> **release 코드(12-14 0시, 창 1 확인):** 학원 PC 트리 확인은 README 60행 방법(맨 위 "지금 ② 끝"의 코드 커밋이 조상이고 `results/` · `docs/` 밖 차이 없음)을 따른다. 그 코드 커밋은 창 2가 `clean_avoid`를 합치며 바뀐다(12-13 23:30에는 `7911073e2`, `clean_avoid` 없음). **`clean_avoid`는 사용자 12-13 23:45 결정으로 월요일에 켠다(6절 머리).** 창 2가 `merge/release-1214b-ca`에서 release에 합치는 중이라, 학원 PC 트리에 `clean_avoid`가 있는지는 6.1의 `clean_avoid: true` 확인 줄이 본다(없으면 `멈춤:`). 0cb3a0378 뒤에 들어간 것은 Gazebo goal controller 인자 · 실물 폭 바퀴(시뮬만) · TB 키트(`NAV_CTL=tb`로만 켜짐) · `dock_exit_replan` 켬 · `clean_avoid`(합친 뒤)다. 0.3절 트리 숫자(0 · 0 · 1)는 `7911073e2`와 `31f6cc216`에서 같았다. 로봇은 0.3절대로 ② 트리(0.1절 `REL`, `release-1214b`)에서 `md5_check.sh HEAD`로 견준다. 위 0cb3a0378은 이 문서를 처음 쓴 바탕이라는 설명일 뿐이다.
> 1214b = 개인 main 64a17e711(팀 dev 12-11 동기화 + 붙어 서기 틈 0.05) + 원호 묶음 95590d6e8 + 시연 프로필 b66bc9035 + 시연 주행 798c1e61a + Gazebo 대역 주차 1284ed4ed + H4 실행기 5a30e9c67 + 창 1 `fix/clean-tuck-clear-1212` 231a7d61a.
> **cleaner.md와 다른 곳:** 0절 7번(틈 0.05 · 통로 끝 자리 빼기 · Gazebo 5판 결과), 0절 8번(새로: 청소 로봇만 길 유지 끔), 0절 9번(새로: P-1 자리), 6.2 · 8.2절 청소 로봇 `start.sh` 명령의 `PLAN_KEEP=0`, 7절 표의 여유 숫자, 10절 3번.

- 쓴 곳: 집 PC. 로봇 · 배포 · Gazebo 없이 저장소만 읽고 썼다. 바탕은 `origin/main` a3b81e005와 원호 묶음 95590d6e8이다. 6단계 명령은 가짜 pode2 헤드리스로 꼴을 확인했다(9절).
- 번호는 README 순서표 번호 그대로다(6 청소 한 바퀴, 7 시연 한 판 중 청소, 8 남으면 하는 연습).
- 로봇: 청소 로봇은 **pode2**다. 집은 **P-1 = `0.12 0.10 1.5708`**(북쪽)이다. 7 · 8단계는 운반 pode1 · pode3(P-2 · P-3)과 같이 돈다.
- 배포는 늘 **[사용자 확인]**이다. 이 문서의 어느 명령도 사용자 말 없이 배포하지 않는다.
- 원칙(사용자 12-12 02:40): 시연 설정은 월요일 통과본으로 고정한다. 안전 검사는 느슨하게 하지 않는다. 같은 실패가 두 번 나면 그 일은 멈추고 보고한다.

## 0. 먼저 알아 둘 것 (12-12 확인)

1. **청소 로봇은 가장자리를 RPP로 돈다.** 키트 `robots.sh`는 청소 로봇을 `CLEANER=1` 없이 `start.sh`로 띄운다(키트 README 2절). 그리고 main의 `deploy.sh`는 `pode_follow_wall`을 보내지 않는다(`packages` 9개).
   - 12-09 실물 청소 판과 12-11 Gazebo N2 합격 판은 FollowWall controller로 돌았다. 월요일 판은 그것과 controller가 다르다.
2. **원호 0.12 + 틈 3 cm는 헤드리스와 Gazebo(RPP)에서 합격했다. 실물에서는 아직 돌지 않았다.**
   - 헤드리스 결과: 가장자리 4/4, 몸 중심이 벽에서 가장 가까운 거리 0.0860 m, 원호 점 20개였다. 기록은 `exp/fw-gap4-2026-12-10`의 `results/2026-12-12/fw_corner_arc_1214_headless/`에 있다.
   - Gazebo 결과(12-12 05:28, 창 2 release 회귀, `release/demo-1214` 09793918e, 칸 r7 "청소 RPP + 가장자리 1 + 원호 0.12"): **2판 모두 합격.**
     두 판 모두 `CLEAN_EDGE_DONE lap 1: 4/4 edge legs, skipped []`, `CLEAN_LAPS_END 1 laps done, stays at P-1`, `CLEAN_STUCK` 0, RTF 1.0이었다.
     한 바퀴는 166.7 · 164.3 s, 바깥 벽과 몸의 가장 작은 틈은 0.0177 · 0.0155 m, 진열대와는 0.043 · 0.038 m였다.
     기록은 집 PC WSL `~/gz_runs/r1214/a1/`(`rel_gz.log`, `cleaner/run1` · `run2`)에 있다. 그래서 6단계는 원호 0.12로 시작했었다. **사용자 12-13 23:45부터 6단계는 가장자리 바퀴를 끄고 `clean_avoid`를 켠다(6절 머리).** 가장자리 고침이 합격하면 원호 0.12로 돌아간다.
   - 바깥 벽 틈이 1.6 ~ 1.8 cm로 작다. (12-13 23:45부터 가장자리 바퀴를 끄므로 월요일 6 · 7단계에는 해당하지 않는다. 가장자리 고침이 합격해 원호 0.12로 돌아가면 이 줄을 다시 쓴다.)
3. **청소 로봇의 집 들어가기는 Dock을 쓰지 않는다.**
   - 순서는 BACK(FOLLOW_PATH로 집 입구 E-1까지) → BAY_IN(RETREAT, E-1 → P-1로 곧게 뒤로)이다(`cleaning.py` `_clean_send`).
   - `DOCK_STUB=1`과 `dock_wait_robots`는 청소 로봇의 집 들어가기에 쓰이지 않는다. 다만 키트 README 2절대로 `dock_wait_robots`에는 청소 로봇도 넣는다.
4. **청소 로봇이 P-1에 없으면(청소 격자 밖이면) 청소를 시작하지 않는다(`CLEAN_NOT_HOME`).** 다른 로봇이 P-1에 서 있으면 `CLEAN_HOME_TAKEN`이 난다. 청소 로봇은 손으로 P-1에 북쪽으로 놓는다.
5. **사람 모형 새 동작과 회전 안전 3회차는 이 트리에 없다.** 0.3절 명령으로 배포 트리와 로봇에서 확인한다.
   - 사람 모형(`exp/person-model-gz-2026-12-10`): 사용자 결정 12-12에 따라 월요일 실물에서는 끈다. 실물에는 비전 토픽이 없다.
   - 회전 안전(`feat/rotate-safe-2026-12-10`): 사용자 결정 12-12에 따라 월요일에 넣지 않는다.
6. **관제를 다시 띄우거나 `reinstate`하면 `clean_max_laps` 셈이 0부터 다시 시작한다.** 그래서 청소 로봇이 집이나 청소 격자 위에 있으면 바로 새 바퀴를 시작한다(8단계에서 쓴다).
7. **붙어 서기(청소 로봇이 운반 로봇을 비켜 진열대 쪽에 붙어 섬): `release/demo-1214b`부터 틈 0.05와 통로 끝 회전 검사가 들어간다(사용자 12-12 결정).**
   - 틈 0.05(6f96484c8까지)는 개인 main 64a17e711(12-12 19:47, H4 관문 PASS)과 1214b에 들어갔다. 통로 끝 회전 검사와 아래 8번은 1214b(7a7a03f93에서 `fix/clean-tuck-clear-1212` 231a7d61a를, 0cb3a0378에서 959a88d48을 합침)에만 있고 main에는 없다.
     09793918e(첫 release)에는 셋 다 없다.
   - 틈 `clean_tuck_clear_m` 0.03 → **0.05**(시뮬 · 실물 값 둘 다). 붙어 서는 자리는 진열대 면에서 0.05 + 몸 반폭 0.056 = 0.106 m다(남쪽 통로면 y 0.258).
     떠나며 제자리에서 돌 때 뒤 모서리는 회전 중심에서 0.0845 m까지 나가므로 계획 자리의 회전 여유는 21.5 mm다(0.03일 때 1.5 mm, 12-12 Gazebo H4 2판에서 2.0 mm 겹침).
   - **통로 끝 회전 검사:** 붙어 설 자리에서 몸을 1° 간격으로 한 바퀴 돌려 보고, 벽 · 진열대 끝과 2 cm 안에 들면 그 자리에는 붙지 않는다.
     v7에서 남쪽 통로 동쪽 끝 6자리와 동쪽 끝 세로 통로 6자리가 빠진다. 거기서는 청소 로봇이 다른 비키기(다른 자리 또는 집)로 간다.
   - 남쪽 통로에 남는 폭은 0.202 m(지날 칸 3, 계획 기준 3과 같음)다. 운반 로봇 몸(지름 0.170)보다 0.032 m 넓다.
   - 그래도 7단계에서 붙어 섰다 떠날 때 진열대 쪽 뒤 모서리를 눈으로 본다(7절 표, 사용자 12-12 11:45 지시).
   - **Gazebo 결과(v7, 운반 둘 + 청소 1, 판 전 기준 그대로):**
     - 첫 5판(12-12 12:33 ~ 13:08, 틈 0.05만, 길 유지 켬): **불합격.** 5판에 `CLEAN_LAPS_END`가 없었다. 청소 로봇이 집에서 기다리는 동안 주문이 먼저 끝나 판이 닫혔는데, 기준이 이 경우를 빠뜨렸다. 붙어 서기 항목은 4건 모두 통과했다(사용자 결정 (가)로 판정은 그대로).
     - 다시 5판(12-12 19:45 ~ 20:21, 틈 0.05 + 통로 끝 검사 + 청소 로봇 길 유지 끔, 트리 a56a91a0e): **판정 못 함.** 붙어 선 판이 2판뿐이라 유효 판이 3판보다 적었다.
       붙어 선 2건은 모두 통과했다(자리 y 0.258, 서 있는 · 떠나는 최소 틈 0.056 ~ 0.085 m). 다만 두 건 모두 운반 로봇이 그 옆 0.40 m 안으로 오지 않아, "붙어 선 청소 로봇 옆을 운반 로봇이 지나감"은 이 판에서 보지 못했다.
       5판 모두 바퀴를 끝내고(`CLEAN_LAPS_END`) P-1에 IDLE로 섰고, 청소 로봇 접촉은 0이었다(진열대 최소 0.0166 m).
     - 기록: `fix/clean-tuck-clear-1212`의 `results/2026-12-12/clean_tuck_gz/README.md`(첫 5판) · `clean_tuck_gz2/README.md`(다시 5판).
8. **청소 로봇만 Nav2 goal 길 유지(plan_keep)를 끈다(사용자 12-12 결정, 1214b부터).**
   - 까닭: 12-12 Gazebo에서 청소 로봇이 같은 목표로 Nav2 goal을 다시 받았을 때, 길 유지 노드가 56초 전에 지켜 둔 옛 길을 돌려줬다.
     그 길로 가다 진열대 모서리에 부딪혔다(`feat/rotate-safe-2026-12-10` `results/2026-12-12/cartq_view/README.md`). 운반 로봇은 그대로 켠다.
   - 키트 `robots.sh start`는 청소 로봇(`CLEANER`)의 `start.sh`에만 `PLAN_KEEP=0`을 붙인다. `CLEANER_PLAN_KEEP=1`이면 붙이지 않는다(되돌릴 때).
   - **이 문서의 손 명령(6.2 · 8.2)도 청소 로봇에 `PLAN_KEEP=0`을 준다.** 아래 명령은 이미 그렇게 고쳤다.
   - **로봇 쪽 파일이 바뀌었다:** `real_pode.launch.py`가 길 유지를 끄면 pode_fsm에 planner의 `plan`을 읽게 한다. 그래야 청소 로봇의 Nav2 구간 길(MovePlan)이 관제에 간다.
     그래서 1214b로 바꾸면 세 대 모두 배포를 다시 해야 한다(README 1.2절, [사용자 확인]). 옛 배포에서 `PLAN_KEEP=0`을 주면 길 보고가 끊긴다.
   - 확인 1(6.2 · 8.2에서 청소 로봇을 띄운 뒤):
     ```bash
     ssh $CL_H 'grep -c move_plan_source_topic ~/nav2fleet_real/real_pode.launch.py'            # 1 이상(새 배포)
     ros2 param get /$CL/pode_fsm move_plan_source_topic                                       # String value is: plan
     ros2 node list | grep -c "^/$CL/plan_keep$"                                               # 0(청소 로봇 길 유지 노드 없음)
     ```
   - 확인 2(7단계에서 `robots.sh start`로 세 대를 띄운 뒤, 운반 로봇은 그대로 켬인지): 6단계에는 운반 로봇이 꺼져 있어 이 확인을 하지 않는다.
     ```bash
     for r in pode1 pode3; do ros2 param get /$r/pode_fsm move_plan_source_topic; done          # 두 줄 모두 String value is: plan_kept
     ros2 param get /$CL/pode_fsm move_plan_source_topic                                       # String value is: plan(청소 로봇)
     ```
   - 시뮬에서는 `gz.launch.py cleaner_plan_keep:=false`다(기본 true는 지금과 같음). 창 2의 1214b Gazebo 회귀는 기본값으로 돌고, 끈 상태의 Gazebo는 위 7번의 5판이 봤다.
   - **Gazebo에서 아무도 보지 않은 조합:** 7번의 5판은 팀 dev 동기화가 없는 트리(a56a91a0e, 옛 main 바탕)에서 돌았다. 창 2 1214b 회귀는 청소 로봇 길 유지를 켠 채 돈다.
     그래서 "청소 로봇 길 유지 끔 + 팀 dev 동기화(도크 앞 자리 · 마커 P-1)"를 함께 돈 판은 없다. 6단계 첫 판에서 처음 보게 된다.
   - **옛 길 장면 다시 보기(12-12 21:08 ~ 21:32, cartq 3판, 낮과 같은 빌드에 길 유지 끔만 얹음): 판 전 기준으로 불합격, 하지만 옛 길 증상은 세 판 모두 없었다.**
     "kept the route" 0, 동쪽 진열대 모서리 접촉 0, 맴돎 0, AMCL 방향 어긋남 최대 5.2°(낮 39 ~ 78°). 떨어진 까닭은 다른 두 결함이다.
     하나는 회전 안전(기본 꺼짐, 1214b에 없음)이 남쪽 벽 위를 돌 자리로 골라 벽에 1.6 mm 닿은 것이다. 다른 하나는 바퀴 끝 재시도(1214b에 없음)로 W 0.18 m 안에 선 청소 로봇이 "W is in WORK_DOCK, not a shared zone"으로 모든 다리를 거절당해 IDLE로 선 것이다.
     뒤의 것을 일으킨 재시도는 1214b에 없지만, 다리 거절 사유를 사건으로 남기지 않는 코드(`_clean_ready`)는 1214b에도 같다. 그래서 7단계에서 청소 로봇이 사건 없이 서 있으면 그 까닭을 사건으로는 가릴 수 없다.
     W · O 같은 공용이 아닌 지점 0.18 m 안에 섰다면 이 경우일 수 있고, 그때는 기다려도 풀리지 않는다(`CLEAN_STUCK`도 나오지 않는다). 다른 로봇이 쥔 지점 때문이면 그 로봇이 떠난 뒤 풀린다.
     어떻게 할지는 7절 표에 아직 없다(사용자 결정 거리).
     기록: `exp/cartq-nokeep-1212` 196213a29 `results/2026-12-12/cartq_nokeep/README.md` 2절.
9. **1214b 지도에서 P-1은 마커로 정해져 (0.12, 0.103)이다(팀 dev 동기화, 첫 release는 (0.12, 0.10)).** 키트 `robots.sh`와 이 문서의 청소 로봇 시작 자세는 `0.12 0.10 1.5708` 그대로다. 3 mm 차이라 손으로 놓는 자리는 같다.

## 0.1 변수 (학원 PC 터미널마다)

```bash
REL=~/ros2camp/wt/release-1214b         # README 60행(②)이 만든 release 트리(빌드 · 배포한 곳). ① 트리 release-1214가 아니다
K=$REL/tools/real_pode; TC=$K/transport_cleaner
PROF=$TC/demo_1214.conf                  # 창 2 시연 프로필(7단계)
CL=pode2; CL_H=pinky@192.168.0.201       # 청소 로봇과 주소. ~/.config/iponic/transport_cleaner.conf의 CLEANER · HOSTS와 같아야 한다
P1_H=pinky@192.168.0.200; P3_H=pinky@192.168.0.202
OUT=~/iponic_runs/transport_cleaner; mkdir -p $OUT   # 키트 기록 폴더와 같은 곳
export NAV2FLEET_WS_SETUP=$REL/install/setup.bash     # pc_env.sh가 release 빌드를 읽게 한다
SUPER=1 source $K/pc_env.sh                          # ros2 명령 터미널. 관제 터미널은 SUPER 없이 source한다
```

- 디스커버리 서버는 따로 한 터미널에서 띄운다: `ss -lun | grep ':11811 ' || bash $K/discovery_server.sh`.
- 로봇 주소는 12-10 실행서 1.1절 표(pode1 .200, pode2 .201, pode3 .202)를 따랐다. 학원에서 바뀌었으면 설정 파일 값을 쓴다.

## 0.2 청소 사건 보기 (모든 단계 공통)

판이 도는 동안에는 관제 사건을 실시간으로 본다:

```bash
ros2 topic echo /central/events 2> /dev/null | grep --line-buffered -E '^(source|code|detail):' | paste - - -
```

판이 끝나면 관제 기록(`record:=`로 남긴 jsonl)에서 청소 사건 수와 판정 줄을 뽑는다. 아래 함수를 터미널마다 붙여 넣는다:

```bash
ev() {  # ev <관제 기록 jsonl>: 청소 사건 수와 판정에 쓰는 줄
  python3 - "$1" <<'PY'
import collections, json, re, sys
rows = [json.loads(line) for line in open(sys.argv[1], encoding="utf-8") if '"EventOut"' in line]
t0 = rows[0]["t"] if rows else 0.0  # 실물(벽시계) 기록의 t는 epoch라 첫 사건부터 잰 초로 찍는다
n = collections.Counter(r["code"] for r in rows)
for code in ("CLEAN_LAP_START", "CLEAN_EDGE_LEG_DONE", "CLEAN_EDGE_DONE", "CLEAN_LAP_DONE", "CLEAN_LAPS_END",
             "CLEAN_STUCK", "CLEAN_HOME", "CLEAN_LINE_SKIPPED", "CLEAN_DETOUR_FAILED", "CLEAN_YIELD",
             "CLEAN_NOT_HOME", "CLEAN_HOME_TAKEN", "BLOCKED_WAIT", "NO_START", "GOAL_NOT_SENT",
             "CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED"):
    print(f"{code:20s} {n.get(code, 0)}")
for r in rows:
    if r["code"] in ("CLEAN_EDGE_DONE", "CLEAN_LAP_DONE", "CLEAN_LAPS_END", "CLEAN_STUCK",
                     "CLEAN_NOT_HOME", "CLEAN_HOME_TAKEN", "CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND",
                     "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED") or (
            r["code"] in ("CLEAN_SENT", "CLEAN_LINE_DONE")  # 바퀴 끝 다시 시도 줄(v7 줄 0 ~ 13 뒤 14번부터)
            and int((re.match(r"line (\d+)", r["detail"]) or [0, -1])[1]) >= 14):
        print(f'{r["t"] - t0:8.1f} {r.get("robot", "")} {r["code"]}: {r["detail"]}')
PY
}
```

판정에 쓰는 사건 글의 꼴(`cleaning.py`):

| 사건 | 글 | 뜻 |
|---|---|---|
| `CLEAN_EDGE_DONE` | `lap 1: 4/4 edge legs, skipped []` | 가장자리 다리 4개를 모두 돌았다(v7 계획의 가장자리 다리는 4개) |
| `CLEAN_LAP_DONE` | `lap 1 in 116.3 s: 14/14 lines, 0 deferrals, skipped [], 0 gaps, covered 0.986 of the clean grid, at P-1, edge 4/4` | 한 바퀴 끝(헤드리스 예) |
| `CLEAN_LAPS_END` | `1 laps done, stays at P-1` | `clean_max_laps` 1을 채우고 집에 섰다 |
| `CLEAN_STUCK` | `cannot go home to P-1 for N s, stands still (K times)` | 뒤로 빠지거나 집에 가지 못해 선다 |
| `BLOCKED_WAIT` | `stands before something on the way to <목표>` | 로봇이 BLOCKED를 보고했다 |
| `CLEAN_AVOID_STOP` | `line 6: lethal ahead at (1.335, 0.635), stops at (1.126, 0.637)` | clean_avoid: 줄 앞 0.20 m 안 청소 로봇 전역 비용 지도에 치명 칸이 있어 닿기 전에 줄 goal을 거뒀다(Gazebo A3 예) |
| `CLEAN_AVOID_AROUND` | `line K: goes around to (x, y), skips (x, y)-(x, y)` | 돌아가는 다리를 보냈다. 기본 띠(0.185 m)에서는 Gazebo A3 5판에서 한 번도 나오지 않았다(모두 건너뜀) |
| `CLEAN_AVOID_GAP` | `line 6 (1.163, 0.638)-(1.663, 0.638), 0.50 m: <까닭>, retries at the end of the lap` | 줄의 남은 부분을 건너뛰고 바퀴 끝에 다시 해 본다 |
| `CLEAN_AVOID_RETRY` | `line 6 (1.163, 0.638)-(1.663, 0.638): tries again at the end of the lap` | 바퀴 끝에 건너뛴 구간을 다시 보낸다 |
| `CLEAN_SKIPPED` | `line 6 (1.163, 0.638)-(1.663, 0.638): <까닭>` | 다시 해 봐도 막혀 그 구간을 이번 바퀴에서 뺐다(물건이 그대로 있으면 정상) |

## 0.3 사람 모형 끔 · 회전 안전 3회차 없음 확인 (6단계 전에 한 번)

```bash
git -C $REL log -1 --format='%h %s'                                                # release 끝 SHA(README 0.1절 값)
git -C $REL grep -n -e person_watch -e vision_detections -e PersonParams \
    -e rotate_guard -e ROTATE_SWEPT -e clean_swept_skip_after -- pode pc bringup tools/real_pode | wc -l   # 0
ls $REL/pode/pode_fsm/pode_fsm/ | grep -c -x -e person_moves.py -e rotate_guard.py -e sweep.py         # 0
git -C $REL grep -c '^clean_edge_corner_radius_m: 0 ' -- pc/fleet_core/fleet_core/data/fleet_params.yaml  # 1(원호 키는 있고 기본 0)
for h in $P1_H $CL_H $P3_H; do
  ssh -o BatchMode=yes $h 'ls ~/nav2fleet_ws/src/pode/pode_fsm/pode_fsm/ | grep -c -x -e person_moves.py -e rotate_guard.py -e sweep.py'
done                                                                               # 세 줄 모두 0
$TC/md5_check.sh HEAD $P1_H $CL_H $P3_H                                            # 세 대 모두 "같음"(README 1.2절)
for h in $P1_H $CL_H $P3_H; do   # 로봇이 실제로 읽는 설치본(md5_check는 소스만 본다)
  ssh -o BatchMode=yes $h 'find ~/nav2fleet_ws/install/pode_fsm \( -name person_moves.py -o -name rotate_guard.py -o -name sweep.py \) | wc -l'
done                                                                               # 세 줄 모두 0
find $REL/install -path '*fleet_core*' -name '*.py' -print0 | xargs -0 grep -l -e ROTATE_SWEPT -e clean_swept_skip_after | wc -l   # 0(PC 설치본)
find $REL/install -path '*fleet_core*' -name fleet_params.yaml -print0 | xargs -0 grep -c '^clean_edge_corner_radius_m: 0 '        # 1(PC 설치본에도 원호 키)
```

- 통과: 위 숫자가 주석대로 나오고 `md5_check.sh`가 세 대 모두 "같음"이다.
  - 첫 grep 0은 배포 트리에 사람 모형(`person_watch` · `vision_detections` · `PersonParams`)과 회전 안전(`rotate_guard` · `ROTATE_SWEPT` · `clean_swept_skip_after`)의 이름이 하나도 없다는 뜻이다.
  - 로봇 쪽 0은 그 두 기능의 파일이 로봇 소스에 없다는 뜻이다. `md5_check.sh`가 "같음"이면 로봇 소스가 release 트리와 같다.
  - `md5_check.sh`는 소스만 본다. 그래서 설치본(`~/nav2fleet_ws/install`)도 따로 본다. 배포 뒤 로봇 빌드(README 1.2절 `colcon build`)를 하지 않았으면 옛 설치본이 남는다.
- 떨어지면: 그 로봇은 배포를 다시 한다(README 1.2절, [사용자 확인]). release 트리에서 이름이 나오면 그 트리로는 실물을 돌리지 않고, 창 2에 트리 확인을 부탁한다.

## 0.4 멈춤 명령 (6 · 7 · 8단계 내내, 판 전에 터미널 둘에 미리 쳐 두고 Enter만)

```bash
timeout -k 2 5 ros2 topic pub --once /$CL/cmd_vel geometry_msgs/msg/Twist "{}"              # 1 한순간 멈춤(controller가 다음 명령을 내면 다시 움직인다)
ssh $CL_H 'cd ~/nav2fleet_real && ./stop.sh; ./bag_record.sh stop'                          # 2 스택 · bag 내림: 멈춘 채로 두는 명령
timeout -k 2 5 ros2 service call /$CL/follow_path/_action/cancel_goal action_msgs/srv/CancelGoal "{}"        # 3 청소 줄 · 가장자리 · 집 길(follow_path) 취소
timeout -k 2 5 ros2 service call /$CL/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"   # 4 nav goal 취소
```

- 1번만 치고 멈췄다고 보지 않는다. 1번 바로 뒤에 2번을 친다. 3 · 4번은 스택이 아직 응답할 때만 뜻이 있다.
- 관제가 떠 있으면 새 goal을 다시 보낸다. 판을 그만둘 때는 관제 터미널 Ctrl+C도 함께 한다.

- 7단계(세 대)에서는 2번 대신 `$TC/robots.sh stop` 뒤 `$TC/robots.sh status`(세 대 모두 "없음")를 쓴다.
- 급할 때는 로봇 전원 스위치가 먼저다(키트 README 5절).

## 6. 청소 한 바퀴 (clean_avoid 켬, 가장자리 바퀴 끔) — 꼭

> **사용자 12-13 23:45:** `clean_avoid`(청소 줄 위 물건 앞에서 멈추고 줄의 남은 부분을 건너뛰어 바퀴 끝에 다시 해 봄, 기본 띠 0.185 m)는 켠다. 가장자리 바퀴는 창 1 동쪽 벽 고침이 Gazebo 판에서 합격하기 전까지 끈다. 그래서 시연 프로필은 `CLEAN_AVOID=true` · `CLEAN_EDGE_EVERY=0` · `CLEAN_CORNER_R=0`이다(`demo_1214.conf`, 창 2). 고침이 합격해 프로필이 가장자리 1 · 원호 0.12로 돌아가면 이 절의 판 값도 그 값으로 바꾼다(창 1이 고친다).
> 시연에는 청소 줄 위에 물건이 반드시 있다(사용자 12-13 18:30). 그래서 판 1(물건 없음)에 이어 판 2(줄 위 물건 하나)를 돈다. 실물에서 `clean_avoid`를 돌린 적은 아직 없다(Gazebo 판만).

청소 로봇 혼자 한 바퀴(줄 14개 → 집)를 돈다.
키트 `fleet.sh`는 로봇 셋을 요구하므로(`로봇 셋이 필요하다`) 이 단계는 `pc.launch.py`를 바로 띄운다. 인자는 키트 `fleet.sh`와 같고 로봇만 하나다.

### 6.0 판 이름 (판마다 먼저)

```bash
TAG=1214_s6_ca1   # 판 1: 물건 없음. 판 2는 TAG=1214_s6_ca2(6.5절, 줄 위 물건 하나)
```

### 6.1 준비 (PC)

```bash
if [ -z "${TAG:-}" ]; then echo "멈춤: 6.0에서 TAG를 먼저 정한다"; else
cat > $OUT/cleaner_solo_pode2.yaml <<'YAML'
# 12-14 6단계: 청소 로봇 pode2 혼자(P-1), 주문 없음. 로봇만 실물이고 central과 팔은 가짜다. 벽시계로 돈다
map: v7
seed: 65
speed_factor: 1.0
timeout_s: 1800
stock:
  arm_left: {mentos: 10, choco_bar: 10, mygummy: 10, choco_ball: 10, bungeo_cake: 10}
  arm_right: {mentos: 10, choco_bar: 10, mygummy: 10, choco_ball: 10, bungeo_cake: 10}
orders: []
robots:
  pode2: {start: P-1, speed_scale: 1.0, pose_noise_m: 0.03}
arm: {seconds_per_item: 4.0, swap_seconds: 8.0, fail_rate: 0.0}
dock: {duration_s: 3.0, error_cm: 1.0}
faults: []
expect: {all_orders_finished: true, orders_shipped: 0, orders_partial: 0, orders_held: 0}
YAML
SRC=$REL/pc/fleet_core/fleet_core/data/fleet_params.yaml
P=$OUT/fleet_params_$TAG.yaml
if [ -e "$P" ]; then echo "멈춤: $P가 이미 있다. 6.0에서 TAG를 바꾼다"
else
  sed -E -e "s/^clean_max_laps: [0-9]+( |\$)/clean_max_laps: 1\1/" \
         -e "s/^clean_edge_every: [0-9]+( |\$)/clean_edge_every: 0\1/" \
         -e "s/^clean_edge_corner_radius_m: [0-9.]+( |\$)/clean_edge_corner_radius_m: 0\1/" \
         -e "s/^clean_avoid: [a-z]+( |\$)/clean_avoid: true\1/" "$SRC" > "$P"
  grep -Eq "^clean_avoid: true( |\$)" "$P" || echo "멈춤: $P에 clean_avoid: true 줄이 없다(clean_avoid가 없는 트리)"
  python3 - "$SRC" "$P" <<'PY'
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
src, out = sys.argv[1], sys.argv[2]
base, mine = asdict(load_params(src)), asdict(load_params(out))
want = {"clean_max_laps": 1, "clean_edge_every": 0, "clean_edge_corner_radius_m": 0.0, "clean_avoid": True}
diff = {k: mine[k] for k in base if base[k] != mine[k]}
print("params", out, "| 판 값", {k: mine[k] for k in want}, "| SRC에서 바뀐 키", sorted(diff),
      "| 띠", mine["clean_avoid_detour_half_m"])
assert all(mine[k] == v for k, v in want.items()), f"멈춤: 판 값이 {want}가 아니다"
assert set(diff) <= set(want), f"멈춤: 다른 키도 바뀌었다 {sorted(set(diff) - set(want))}"
assert mine["clean_avoid_detour_half_m"] == 0.0, "멈춤: clean_avoid 띠가 기본(0 = 0.185 m)이 아니다"
PY
fi
fi   # 6.0 확인 끝
```

- 확인할 출력: `params ... | 판 값 {'clean_max_laps': 1, 'clean_edge_every': 0, 'clean_edge_corner_radius_m': 0, 'clean_avoid': True} | SRC에서 바뀐 키 [...] | 띠 0.0`. 바뀐 키는 이 넷 가운데 SRC 값과 다른 것만 나온다.
- `멈춤:` 줄이나 `AssertionError`가 나오면 관제를 띄우지 않는다. 파일을 고친 뒤 다시 하려면 6.0에서 TAG를 바꾼다.
- 비교 기준은 설치된 기본 파일이 아니라 release 소스의 `SRC`다.
- 다른 두 대(pode1 · pode3)는 스택을 내리고 P-2 · P-3에 세워 둔다. 관제의 `robots`에 없으므로 청소 로봇에게는 그냥 장애물이다.

### 6.2 청소 로봇 띄우기 (P-1에 손으로 북쪽으로 놓은 뒤)

```bash
ssh $CL_H "cd ~/nav2fleet_real && ./bag_record.sh start $CL $TAG"                  # bag 먼저(새 토픽을 잡는 데 몇 초)
ssh $CL_H "cd ~/nav2fleet_real && PLAN_KEEP=0 DOCK_STUB=1 ./start.sh $CL 0.12 0.10 1.5708"   # CLEANER=1은 주지 않는다(RPP, 0절 1번). PLAN_KEEP=0은 0절 8번
timeout -k 2 15 ros2 topic echo /$CL/state --qos-reliability best_effort --once | grep '^state:'   # state: IDLE
timeout -k 2 15 ros2 topic echo /$CL/global_costmap/costmap --once --field info | grep -E '^(resolution|width|height):'   # clean_avoid가 읽는 지도: 세 줄이 나와야 한다
```

- 통과: `state: IDLE`. RViz(`$K/rviz_pc.sh`)에서 위치 추정이 P-1에 섰다. 배터리는 50 % 이상이다(12-10 실행서 1.2절 `batt_ok`).
- 통과: 마지막 줄이 `resolution` · `width` · `height` 세 줄을 찍는다. 안 나오면 PC가 청소 로봇 전역 비용 지도를 받지 못하는 것이고, 그러면 `clean_avoid`는 피하기를 하지 않는다(`clean_avoid_map_age_s` 3 s보다 오래된 지도는 쓰지 않고 지금 흐름인 BLOCKED 기다림으로 간다). 그때는 6.5절 판 2를 하지 않고, 7단계는 줄 위 물건을 피하지 못한다고 사용자에게 알린다.
- 떨어지면: IDLE이 90 s 안에 안 되면 0.4절 2번으로 내리고 한 번 다시 띄운다. 두 번째도 안 되면 6단계를 그만두고 7단계는 청소 로봇 없이 할지 사용자에게 묻는다.

### 6.3 관제 (관제 터미널: `source $K/pc_env.sh`, SUPER 없이)

```bash
ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:=$CL cleaners:=$CL map_file:=v7 scenario:=$OUT/cleaner_solo_pode2.yaml monitor:=false \
  dock_wait_robots:=$CL params_file:=$P record:=$OUT/fleet_$TAG.jsonl result_dir:=$OUT/result_$TAG
```

- 관제가 뜨면 곧 `CLEAN_LAP_START lap 1, 14 lines (0 gaps)`가 나온다. 그 뒤 줄 14개, 집 순서로 돈다(가장자리 다리 없음). 실물은 헤드리스보다 오래 걸린다.
- `CLEAN_LAPS_END`가 나오면 관제 터미널에서 Ctrl+C로 끈다. 그 뒤 `ssh $CL_H 'cd ~/nav2fleet_real && ./stop.sh; ./bag_record.sh stop'`로 내린다.
- 닿을 것 같으면 0.4절 1번과 2번을 친다. 그 판은 닿음으로 센다.

### 6.4 판정 (판 1, 물건 없음)

```bash
ev $OUT/fleet_$TAG.jsonl
```

- **통과: 닿음 0 · `CLEAN_LAPS_END` · `CLEAN_AVOID_STOP` 0.**
  - `CLEAN_LAP_DONE`(끝에 `edge 4/4`가 없음, 가장자리 바퀴 끔이라 `CLEAN_EDGE_DONE`은 나오지 않는다)과 `CLEAN_LAPS_END 1 laps done, stays at P-1`이 나오고, 청소 로봇이 몸으로 P-1에 서 있다.
  - 닿음 0: 사람이 본 벽 · 진열대 · 다른 로봇 닿음 수다. 판마다 `$OUT/run_$TAG.log`에 한 줄 적는다.
  - 물건이 없는데 `CLEAN_AVOID_STOP`이 나오면, 비용 지도에 없는 것(벽 · 진열대 그림자, 세워 둔 pode1 · pode3 등)을 물건으로 본 것이다. 그 줄과 자리를 적는다.
- 같이 적을 것(판정 밖): `CLEAN_LAP_DONE` 줄(줄 수 · 덮은 비율 · 걸린 시간), `CLEAN_STUCK` · `BLOCKED_WAIT` · `NO_START` 수.
- **떨어지면:** `CLEAN_AVOID_STOP`이 물건 없이 나와 줄을 건너뛰었거나 그 때문에 판이 막혔으면, 7단계는 `CLEAN_AVOID=false`(끔)로 한다(`CLEAN_AVOID=false PROFILE=$PROF TAG=<TAG> $TC/fleet.sh`). 그 밖의 까닭(`CLEAN_STUCK` · 닿음)은 7절 규칙과 0.4절 멈춤 규칙대로 한다. 같은 실패가 두 번이면 청소 판은 그만둔다.

### 6.5 판 2: 청소 줄 위 물건 하나 (판 1 통과 뒤)

Gazebo A3 s2 판과 같은 자리 · 크기다: 줄 6(y 0.6375) 위 (1.413, 0.638)에 12 x 10 cm 물건(긴 변이 동서). 청소 로봇 라이다 높이에서 보이는 물건(상자 · 카트처럼 라이다보다 높은 것)을 둔다. 가운데 통로 안이고 도크 지점 · 고정 길과는 떨어져 있지만, **통로가 좁다: 물건 북쪽 면과 북쪽 진열대(y 0.754) 사이가 6.6 cm, 남쪽 면과 남쪽 진열대(y 0.404) 사이가 18.4 cm다.** 물건을 진열대 쪽으로 밀어 놓지 말고 이 간격을 줄자로 맞춘다. 보는 사람은 통로 밖(동쪽 끝이나 서쪽 끝)에서 본다.

1. 6.0에서 `TAG=1214_s6_ca2`로 정하고, 물건을 놓은 뒤 6.1 ~ 6.3을 다시 한다(파일 이름이 TAG를 따르므로 판 1과 겹치지 않는다).
2. 청소 로봇이 줄 6을 달릴 때 한 사람이 물건 옆에서 본다. 물건에 닿을 것 같으면 0.4절 1번 뒤 `robots.sh stop`이 아니라 0.4절 2번(스택 내림)을 친다. 그 판은 닿음으로 센다.
3. **바퀴 끝 다시 시도 전에 물건을 치운다**(README 5.1 "줄 시작 옆 주의", 12-14). 줄 6(Gazebo에서는 줄 7도)에 `CLEAN_AVOID_STOP`과 `CLEAN_AVOID_GAP line … retries at the end of the lap`(줄의 남은 부분을 건너뜀)이 나오고 청소 로봇이 물건이 있는 가운데 통로를 떠나면 물건을 치운다. 다시 시도(`CLEAN_AVOID_RETRY`)는 줄 14개를 모두 닦은 뒤(가장자리 바퀴를 켜면 그 뒤) 나오므로 치울 시간은 넉넉하다. 그러면 다시 시도는 빈 줄을 닦는다.
   - 까닭: Gazebo B3 s1b 3판(12-14)에서 다시 시도 다리가 멈춘 자리에서 줄 시작으로 되돌아갔다가 거의 반대로 꺾였고, 로봇이 그 모서리를 잘라 상자에 9.4 mm 닿았다(관제 멈춤은 0.65 s 늦음, `feat/clean-avoid-path-1213` README 3.3절). 줄 6 물건도 서쪽 끝에서 줄 시작까지 0.19 m라 같은 꼴이다.
   - 물건을 치우지 못한 채 그 줄에 `CLEAN_AVOID_RETRY`가 뜨고 청소 로봇이 줄 시작 쪽으로 가기 시작하면 바로 0.4절 1번 → 2번으로 세운다. 그 판은 통과로 보지 않는다.
   - 첫 바퀴의 건너뛰기 사건은 `CLEAN_AVOID_GAP`이다. `CLEAN_SKIPPED`는 다시 시도가 또 막혔을 때 나오므로, `CLEAN_SKIPPED`를 기다렸다 치우면 늦다.

판정(`ev $OUT/fleet_$TAG.jsonl`):

- **통과: 물건 · 벽 · 진열대 닿음 0, `CLEAN_AVOID_STOP line 6: ...`가 물건 앞에서 나옴, 건너뛴 줄(줄 6, Gazebo에서는 줄 7도)의 남은 부분이 `CLEAN_AVOID_GAP`으로 건너뛰어짐, 물건을 치운 뒤 `CLEAN_AVOID_RETRY` 다음에 다시 보낸 줄(`CLEAN_SENT line 14` …)이 모두 `CLEAN_LINE_DONE line 14 (…)` …로 끝나고 `CLEAN_SKIPPED`가 없음, `CLEAN_LAPS_END`, `CLEAN_STUCK` 0.**
  - 다시 보낸 구간은 새 줄 번호(14부터)로 나간다. `ev`는 이 줄들의 `CLEAN_SENT` · `CLEAN_LINE_DONE`만 찍는다(첫 바퀴 줄 0 ~ 13은 찍지 않음). Gazebo A3 s1b 1판에서는 다시 시도한 줄 4가 `CLEAN_SENT line 17` → `CLEAN_LINE_DONE line 17 (12/18)`로 끝났다.
  - Gazebo A3 s2 판은 물건을 그대로 두어, 바퀴 끝 다시 시도가 또 막혀 `CLEAN_SKIPPED`가 됐다(두 판 모두 멈춘 자리 틈 0.11 m, 닿음 없음). 다시 시도 전에 치우는 흐름(빈 줄 닦기)은 Gazebo에서 물건을 치우며 돌려 보지 않았다.
  - `CLEAN_LAP_DONE`의 `skipped [...]`는 `CLEAN_SKIPPED`가 있어도 빈칸일 수 있다(다시 시도 구간을 세는 방식). `CLEAN_SKIPPED`는 사건 줄로 따로 센다.
- 같이 적을 것: 멈춘 자리(`stops at`)와 물건 앞면 사이 거리(줄자), 건너뛴 줄과 구간, 물건을 치운 시각(마지막 `CLEAN_AVOID_GAP` 뒤 몇 초), `CLEAN_AVOID_AROUND` 수.
- **떨어지면:** `CLEAN_AVOID_STOP` 없이 물건에 다가가 닿을 뻔했으면(비용 지도에 물건이 늦게 들어옴), 7단계에서도 줄 위 물건을 피하지 못한다는 뜻이다. 사용자에게 알리고, 시연 판에서 물건을 둘지 사용자가 정한다. 닿지 않고 `BLOCKED_WAIT`로 섰다가 풀렸으면 통과로 보지 않고 적는다.

## 7. 시연 한 판 중 청소 쪽 확인할 것

시연 판 명령은 README 5절(7단계, `PROFILE=$PROF`로 `robots.sh start` → `fleet.sh`)을 따른다. 프로필의 청소 값은 가장자리 0 · 원호 0 · `clean_avoid` 켬이다(사용자 12-13 23:45, 6절 머리). 6단계에서 `clean_avoid`를 끄기로 했으면 같은 값을 명령행에 준다(`CLEAN_AVOID=false PROFILE=$PROF TAG=<TAG> $TC/fleet.sh`).

관제를 띄우기 전:

1. 청소 로봇이 P-1에 북쪽으로 서 있고 IDLE이다. P-1에 다른 로봇이 없다(`robots.sh start`가 청소 로봇 → P-2 → P-3 순서로 띄운다).
2. 0.3절 확인을 이 배포에서 이미 마쳤다.
3. `fleet.sh` 시작 줄의 params 요약에 `clean_edge_every=0` · `clean_edge_corner_radius_m=0` · `clean_avoid=true`(또는 6단계에서 고른 `clean_avoid=false`)가 있다.

판이 도는 동안(0.2절 실시간 보기):

| 볼 것 | 정상 | 이상이면 |
|---|---|---|
| `CLEAN_LAP_START` | 관제가 뜬 뒤 곧 한 번 | `CLEAN_NOT_HOME` · `CLEAN_HOME_TAKEN`이 나오면 청소 로봇 자리를 확인한다 |
| `CLEAN_YIELD` | 운반 로봇이 지나갈 때 나온다(정상 동작) | 같은 자리에서 끝없이 되풀이되면 적어 둔다 |
| `BLOCKED_WAIT` | 가끔 | 같은 목표로 이어지고 운반 로봇이 그 때문에 서 있으면 적어 둔다 |
| 붙어 섰다 떠날 때 진열대 쪽 뒤 모서리(눈으로) | `CLEAN_YIELD tucks in for <운반 로봇> at (x, y)` 뒤 청소 로봇이 진열대 면 옆에 서 있다가, 다음 줄로 갈 때 제자리에서 돈다. 뒤 모서리가 진열대에 닿지 않는다 | 0절 7번: 1214b는 여유 21.5 mm(09793918e는 1.5 mm)다. `CLEAN_YIELD tucks in`이 나오면 한 사람이 그 청소 로봇의 진열대 쪽 뒤 모서리를 본다. 닿을 것 같으면 0.4절 1번 뒤 `robots.sh stop`. 닿았으면 그 판은 닿음으로 센다 |
| `CLEAN_HOME goes home to P-1: cannot yield to <로봇>: no place out of its way` | 비킬 자리가 없으면 집에 갔다가 다시 나온다(정상 동작, Gazebo 판마다 0 ~ 3번) | 같은 판에서 다섯 번 넘게 되풀이되면 적어 둔다. 바퀴 끝(`CLEAN_LAPS_END`)이 그만큼 늦어진다 |
| `CLEAN_STUCK` | 0 | **60 s 기다린다. 그 안에 풀리지 않으면 아래 "청소 로봇 손으로 옮기기"를 한다**(사용자 12-13 18:30, 아래 "풀렸다"의 뜻). 5번 넘게 되풀이되면 `robots.sh stop`으로 멈추고 판을 그만둔다(12-10 실행서 5.3절 멈추는 규칙과 같다) |
| 청소 로봇이 도크 지점(W · O · E-x · P-x) 옆에 사건 없이 서 있음 | 비키거나 집에 가는 중이면 몇 초 안에 다시 움직인다 | **10 s 넘게 서 있으면 아래 "청소 로봇 손으로 옮기기"를 한다**(사용자 12-12 21:50, 0절 8번의 소리 없는 멈춤일 수 있음) |
| `CLEAN_AVOID_STOP` · `CLEAN_AVOID_GAP` · `CLEAN_AVOID_RETRY` · `CLEAN_SKIPPED` | 청소 줄 위 물건 앞에서 멈추고(`CLEAN_AVOID_STOP`), 줄의 남은 부분을 건너뛰고(`GAP`), 바퀴 끝에 다시 해 본 뒤(`RETRY`), 물건이 그대로면 뺀다(`SKIPPED`). 월요일에는 `GAP` 뒤 다시 시도 전에 물건을 치운다(6.5절 3번). 6.5절과 같은 순서 | `clean_avoid`는 로봇 중심에서 줄 앞 0.20 m 안(앞 범퍼에서 약 16 cm)에 물건이 들어오면 멈춘다. 그보다 가까워졌는데도 `CLEAN_AVOID_STOP` 없이 계속 다가가면 0.4절 1번 뒤 `robots.sh stop`. 물건이 없는 자리에서 `CLEAN_AVOID_STOP`이 나오면 그 줄 · 자리를 적어 둔다. `CLEAN_AVOID=false`로 돌 때는 이 사건들이 나오지 않는다 |
| 로봇끼리 · 벽 · 진열대 · 청소 줄 위 물건 닿음 | 0 | 닿을 것 같으면 0.4절 1번 뒤 `robots.sh stop`. 그 판은 닿음으로 센다 |

**청소 로봇 손으로 옮기기(사용자 12-12 21:50, 12-13 18:30 고침, 창 1 · 창 2 같은 규칙):** 언제 옮기나:

- 청소 로봇이 도크 지점(W · O · E-x · P-x) 옆에 사건 없이 10 s 넘게 서 있으면 **바로** 옮긴다.
- `CLEAN_STUCK`이 나오면 **60 s 기다린다.** 그 60 s 안에 청소 로봇이 스스로 다시 움직이고 `CLEAN_STUCK`이 아닌 새 청소 사건(`CLEAN_SENT` · `CLEAN_LINE_DONE` · `CLEAN_YIELD` · `CLEAN_HOME` 등)이 나오면 풀린 것이고 옮기지 않는다. 60 s가 지나도 그대로면 옮긴다.
  Gazebo에서는 남쪽 통로(줄 9 ~ 13, 운반 로봇 집 P-2 · P-3 옆)에서 `CLEAN_STUCK`이 가장 자주 났다. 통로를 미루는 스위치(`clean_aisle_defer`)는 Gazebo에서 불합격이라 월요일에 넣지 않는다(12-13 18:30).

옮기는 법:

1. **들기 전에 멈춘다:** 멈춤 터미널(0.4절)에서 3번 · 4번(청소 로봇 goal 취소) 뒤 1번을 친다. 한 사람은 그 터미널 앞에 남는다. 다가가는 동안 청소 로봇이 다시 움직이면 들지 말고 0.4절 2번(스택을 내려 멈춘 채로 둠)을 친 뒤 판을 0.4절 규칙대로 다룬다.
2. 한 사람이 청소 로봇을 들어, 선 자리(도크 지점 옆이면 그 도크 지점)에서 0.20 m 넘게 떨어진 가장 가까운 바닥 표시 자리에 놓는다. 놓은 사람은 바로 로봇 둘레에서 물러난다.
3. **위치를 다시 잡는다:** 놓은 바닥 표시의 지도 좌표(`fleet_map_v7.yaml`의 그 지점 x · y)와 놓은 방향을 넣어, 멈춤 터미널에서 친다(`rviz_pc.sh`의 RViz에는 초기 자세 도구가 없다). 분산은 `pode_fsm` 시작 자리 확인이 보내는 값과 같다(`loc_trust_ros.py` `REINIT_XY_VAR` 0.03² · `REINIT_YAW_VAR` 5°²).

   ```bash
   # X · Y: 바닥 표시 좌표, QZ · QW: 방향(동 0° → 0 1, 북 90° → 0.7071 0.7071, 서 180° → 1 0, 남 -90° → -0.7071 0.7071)
   X=0.38; Y=0.24; QZ=0.7071; QW=0.7071
   timeout -k 2 5 ros2 topic pub --once /$CL/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
     "{header: {frame_id: map}, pose: {pose: {position: {x: $X, y: $Y}, orientation: {z: $QZ, w: $QW}}, covariance: [0.0009,0,0,0,0,0, 0,0.0009,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0076]}}"
   ```

   0.2절 실시간 보기와 RViz의 `amcl_pose`가 놓은 자리로 옮겨 왔는지 본다.
4. 옮긴 시각 · 자리 · 직전 사건을 적어 둔다. 그 뒤 청소 로봇이 다시 움직이지 않거나 운반 로봇에 닿을 것 같으면 0.4절 1번 뒤 `robots.sh stop`.

판이 끝난 뒤:

```bash
ev $OUT/fleet_<TAG>.jsonl
```

- **청소 쪽 통과: `CLEAN_LAP_DONE`(가장자리 바퀴 끔이라 끝에 `edge 4/4`가 없음), `CLEAN_LAPS_END 1 laps done, stays at P-1`, 청소 로봇이 몸으로 P-1, 청소 줄 위 물건 포함 닿음 0.** 시연 판 전체의 통과 기준(주문 출고 수 등)은 README 5절이다.
  - 가장자리 고침이 합격해 프로필이 가장자리 1 · 원호 0.12로 돌아가면, 통과에 `CLEAN_EDGE_DONE lap 1: 4/4 edge legs, skipped []`를 더한다.
- **떨어지면:** `clean_avoid` 때문에 판이 막혔으면(물건 없는 자리에서 멈추고 건너뜀이 되풀이됨 등) `CLEAN_AVOID=false`로 다시 한 판 돈다. 그때는 청소 줄 위 물건을 지금까지의 흐름으로 다룬다: 로봇이 물건 앞에서 BLOCKED를 보고하면 `BLOCKED_WAIT` 뒤 관제가 우회(`CLEAN_DETOUR`)를 해 보고, 우회가 실패하면 `CLEAN_DETOUR_FAILED`가 난다. `CLEAN_STUCK`은 반드시 나오지는 않는다. `CLEAN_STUCK`이 나오면 위 60 s 규칙대로 옮기고, 사건 없이 물건 앞에 오래 서 있으면 그 시각 · 자리를 적고 사용자에게 알린다(손으로 옮기는 규칙은 `CLEAN_STUCK`과 도크 옆 10 s뿐이다).

## 8. 남으면: 꺼진 Pode 치우기 연습 · 관제 다시 띄우기

시연 판이 끝나 세 대가 모두 집(P-1 · P-2 · P-3)에 선 뒤, 관제를 띄운 채 한다. 움직이는 로봇 없이 하려고 청소 로봇 pode2로 연습한다.
청소 로봇은 키트에서도 주행 스위치(`NAV_CTL` 등)를 받지 않는다. 그래서 손으로 다시 띄워도 `robots.sh`가 띄운 것과 같다.

### 8.1 꺼진 Pode 치우기 (`/fleet/confirm_clear`)

```bash
ssh $CL_H 'cd ~/nav2fleet_real && ./stop.sh'                                         # 1 pode2가 꺼진 것처럼 스택을 내린다
# 2 관제 사건에 COMM_LOST가 나올 때까지 본다(0.2절). 글: "no state for N s, keeps [<쥔 구역>]..."
ros2 topic echo /fleet/zones --once --qos-durability transient_local --qos-reliability reliable \
  | grep -B1 "holder: $CL"                                                            # 3 pode2가 쥔 구역(zone_id). 없으면 빈 출력
# 4 사람이 로봇을 들어 치운다(연습에서는 P-1에 그대로 둬도 된다)
ros2 service call /fleet/confirm_clear fleet_interfaces/srv/ConfirmClear \
  "{robot_id: $CL, zone_ids: [], note: 'drill 1214'}"                                # 5 3에서 구역이 나왔으면 zone_ids에 모두 적는다
```

- 통과: 5의 응답이 `accepted=True`이고 사건에 `ZONES_CLEARED released [...]: drill 1214`가 나온다. `ZONES_STILL_HELD`가 없다.
- 거절 글별로 할 일:
  - `it may still be driving to the end of its base for N s`: N s 기다렸다가 같은 명령을 다시 친다.
  - `no zones listed while it holds [...]`: 글에 나온 구역을 `zone_ids`에 적어 다시 친다.
  - `no such zone ...`: 3의 `zone_id`를 그대로 옮겼는지 본다.
- 떨어지면: 받아들여지지 않으면 관제를 끄고(Ctrl+C) 0.4절로 세 대를 내린다. 연습은 그만두고 응답과 사건 글을 그대로 적는다.

### 8.2 다시 투입 (`/fleet/reinstate`)

```bash
ssh $CL_H "cd ~/nav2fleet_real && PLAN_KEEP=0 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $CL 0.12 0.10 1.5708"   # P-1에 북쪽으로 놓은 뒤. PLAN_KEEP=0은 0절 8번
timeout -k 2 15 ros2 topic echo /$CL/state --qos-reliability best_effort --once | grep '^state:'          # state: IDLE
ros2 service call /fleet/reinstate fleet_interfaces/srv/Reinstate "{robot_id: $CL, basket: NONE, note: 'drill 1214'}"
```

- 통과: 응답 `accepted=True`, 사건 `ROBOT_REINSTATED basket NONE, on the map at its next report: drill 1214`.
- **주의: 다시 넣으면 청소 로봇의 바퀴 셈이 0부터라 곧 새 바퀴를 시작한다(0절 6번).** 이것이 재투입 복구 확인이다. 한 바퀴를 끝까지 보거나, 그만두려면 0.4절 1번 뒤 관제를 끈다.
- `PEER_ROBOTS` 값은 키트 `robots.sh`가 붙이는 값과 같다(`PEERS=$(IFS=,; echo "${NAMES[*]}")`, 설정 파일 `HOSTS`의 세 이름을 쉼표로 이음). `HOSTS` 순서가 다르면 그 순서로 적는다.
- 떨어지면: `... is <상태>, not OUT_OF_SERVICE`면 8.1이 받아들여지지 않은 것이다. `still holds [...]`면 그 구역으로 8.1의 5를 다시 친다.

### 8.3 관제 다시 띄우기 (재시작 복구)

- 팀 PR #63 ~ #65(재시작 복구)는 이 트리에 없다. 지금 관제는 로봇 상태를 저장하지 않는다. 그래서 이 연습은 "관제를 끄고 새 TAG로 다시 띄우면 세 대가 다시 붙는가"만 본다.
- **주의: 키트 `fleet.sh`를 다시 띄우면 시나리오 `real_three_orders`의 가짜 주문 4건이 20 s부터 다시 들어온다.** 그래서 운반 로봇 둘도 다시 움직인다. 세 대로 할 때는 시연 한 판(7단계)을 한 번 더 하는 것과 같으니, 팔 · 사람 · 장애물을 그 판처럼 준비한 뒤에만 한다.
- 권하는 연습(청소 로봇만): 운반 두 대는 스택을 내리고, 6단계 관제(6.0 ~ 6.3, 새 TAG)로 청소 로봇만 다시 붙인다.
  1. 관제 터미널에서 Ctrl+C를 친다. 로봇 상태 detail에 `HEARTBEAT_LOST`가 실린다(키트 README 2절). 운반 두 대는 0.4절 2번 꼴(`ssh $P1_H ...`, `ssh $P3_H ...`)로 스택을 내린다.
  2. 6.0에서 새 TAG(예: `TAG=1214_s8_restart; R=<6단계에서 쓴 값>`)를 정하고 6.1 · 6.3을 친다(6.2는 하지 않는다. 청소 로봇 스택은 떠 있다).
- 통과: `ROBOT_NOT_REPORTING`이 없고, 청소 로봇이 `CLEAN_LAP_START lap 1`로 새 바퀴를 시작한다(0절 6번). 한 바퀴를 끝까지 보거나 0.4절로 멈춘다.
- 떨어지면: `ROBOT_NOT_REPORTING`이 나오면 청소 로봇 상태(6.2의 `state` 줄)를 본다. 붙지 않으면 0.4절로 내리고 연습을 그만둔다.

## 9. 이 문서의 명령을 어떻게 확인했나 (12-12)

- **12-13 23:5x 6절 고침(clean_avoid 켬 · 가장자리 끔):** 새 6.1 명령을 집 PC WSL에서 `release/demo-1214b`(6cfd95b08)에 창 1 clean_avoid 세 커밋(4a90b4b4e · f47c62b61 · f21c6daad)을 얹은 트리로 돌렸다. TAG 비움 → `멈춤: 6.0에서 TAG를 먼저 정한다`, `1214_s6_ca1` · `1214_s6_ca2` → `판 값 {'clean_max_laps': 1, 'clean_edge_every': 0, 'clean_edge_corner_radius_m': 0, 'clean_avoid': True} | SRC에서 바뀐 키 ['clean_avoid', 'clean_max_laps'] | 띠 0.0`, 같은 TAG 다시 → `멈춤: ...이미 있다`. SRC와 만든 파일의 차이는 `clean_max_laps` · `clean_avoid` 두 줄뿐이었다. 6.2 비용 지도 확인 줄 · 6.3 관제 · 6.5 판 2는 헤드리스로 돌리지 않았다(아래 12-12 확인은 가장자리 1 판 값이다).

- 6.1 · 6.3 명령: 가짜 pode2 헤드리스로 원호 0.12 · 0을 한 판씩 돌렸다(집 PC 칸 2, 빌드는 원호 묶음 dfccbabc1 = 95590d6e8과 제품 코드 같음). 실물과 다른 것은 두 가지다: `fake_robots:=pode2`(실물은 `none`)와 `dock_wait_robots` 없음(가짜 로봇은 자기 Dock 서버가 있다).
  - 결과(12-12 03:19 ~ 03:24, 도메인 38): 원호 0.12 판은 params 확인 출력 `{'clean_edge_every': 1, 'clean_edge_corner_radius_m': 0.12, 'clean_max_laps': 1}`, `CLEAN_EDGE_DONE lap 1: 4/4 edge legs, skipped []`, `CLEAN_LAP_DONE lap 1 in 120.7 s: 14/14 lines, 0 deferrals, skipped [], 0 gaps, covered 0.986 of the clean grid, at P-1, edge 4/4`, `CLEAN_LAPS_END 1 laps done, stays at P-1`이었다. `CLEAN_STUCK` · `BLOCKED_WAIT` · `NO_START`는 0이었다.
  - 원호 0 판은 params 확인 출력 `{'clean_edge_every': 1, 'clean_max_laps': 1}`, 가장자리 4/4, 한 바퀴 116.4 s, `CLEAN_LAPS_END`, 막힘 사건 0이었다.
  - 이 확인은 명령 꼴(시나리오 · params · 사건 세기)만 본 것이다. 가짜 로봇은 실물 RPP의 움직임과 닿음을 보여 주지 않는다.
  - 확인 판 뒤 Codex 검토(12-12 03:25)로 6.1의 params 검사를 바꿨다(비교 기준을 설치본에서 `SRC`로, 판 값과 원호 줄을 따로 확인, TAG · R 확인을 6.0으로 뺌). 바꾼 6.1 묶음은 판 없이 따로 돌려 확인했다: 원호 트리 R=0.12 · R=0은 통과 줄, 같은 TAG를 다시 치면 `멈춤: ... 이미 있다`, TAG가 없으면 `멈춤: 6.0에서 TAG와 R을 먼저 정한다`, 원호 키가 없는 트리(a3b81e005)에서 R=0.12는 `AssertionError: 멈춤: 판 값이 ...가 아니다`.
- 0.3절 grep 이름: 사람 모형 브랜치 `exp/person-model-gz-2026-12-10`와 회전 안전 브랜치 `feat/rotate-safe-2026-12-10`이 main에 더한 이름과 파일에서 골랐다. 셋 다 `origin/main`에서 0개다.
- 8절 서비스: `ConfirmClear.srv`(robot_id, zone_ids, note), `Reinstate.srv`(robot_id, basket `EMPTY`|`NONE`, note), 거절 글은 `traffic/zone/health.py`의 `confirm_clear` · `reinstate_refusal`에서 옮겼다. 실물이나 헤드리스로 이 서비스를 불러 보지는 않았다.
- 1214b 판(12-12 저녁): 이 사본에서 고친 명령(6.2 · 8.2의 `PLAN_KEEP=0`, 0절 8번 확인 명령)은 저장소와 맞춰 봤다.
  키트 `robots.sh`의 청소 로봇 명령 앞머리, `real_pode.launch.py`가 `move_plan_source_topic`을 정하는 줄, `pode_fsm`의 그 파라미터, 길 유지 노드 이름 `plan_keep`을 확인했다.
  로봇이나 헤드리스로 돌려 보지는 않았다. 6.1 · 6.3 명령은 1214b에서 다시 돌리지 않았고, 창 2의 1214b 헤드리스 회귀가 같은 프로필로 관제를 띄운다.

## 10. 확인 필요 (release 확정 뒤)

1. release 끝 SHA와 프로필 이름(`PROFILE`, `CLEAN_EDGE_EVERY`, `CLEAN_CORNER_R`)이 이 문서와 같은가.
2. ~~창 2 release 회귀의 "청소 RPP + 가장자리 1 + 원호 0.12" Gazebo 칸 결과~~ 확인함(12-12 05:28, 2/2 합격, 0절 2번). 12-13 23:45부터 6단계는 가장자리 바퀴 끔 · `clean_avoid` 켬(6절 머리).
3. release 키트 `robots.sh`가 청소 로봇에 붙이는 앞머리가 이 문서와 같은가(1214b: `PLAN_KEEP=0 DOCK_STUB=1 PEER_ROBOTS=<세 이름 쉼표>`, `CLEANER_NAV`를 주지 않으면 주행 스위치 없음). 다르면 6.2 · 8.2 명령을 그 꼴로 맞춘다.
4. 학원 PC의 release 트리 경로(②: `~/ros2camp/wt/release-1214b`)와 키트 설정 파일(`CLEANER=pode2`, `HOSTS` 주소)이 0.1절과 같은가.
