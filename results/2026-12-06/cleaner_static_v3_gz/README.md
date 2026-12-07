# 청소 로봇 정적 장애물 v3: Gazebo 판 결과 (Jira TT-75, G9, 2026-12-07 새벽)

- 판 전 기준: `docs/cleaner_static_v3_gz_criteria_2026-12-06.md`(기준 커밋 `4c239c78`). 판 코드 `63398382`, 빌드 `~/gg_build/w6-tt75fix`, 도메인 85.
- 판정 도구: `scripts/analyze.py`(기준 커밋 `4c239c78`에 있는 그대로). 판 뒤에 도구와 기준을 바꾸지 않았다. 다시 판정하지 않았다.
- 원자료(bag · launch.log · fleet_record.jsonl)는 WSL `~/gz_runs/cleaner_v3_gz/`에 있다. 저장소에는 작은 사본만 `run_1207/`에 넣었다(9절).
- 이 README의 [확정]은 판 자료나 코드에서 바로 나온 것이다. [추측]은 해석이다. 판정 도구가 낸 판정과 이 글의 해석은 따로 적는다.

## 1. 판정

**G9 불합격.** 필수 13판 중 합격 6, 불합격 7, 판정 못 함 0이다.

기준 3절: "G9 합격 = 필수 13판이 모두 합격. 판 하나라도 불합격이면 G9 불합격". 판마다 판정은 `analyze.py`가 12-05 기준 3절 항목(v3 기준 1절로 바꾼 것 포함)으로 낸다.

판정 도구 출력 그대로(`run_1207/judge.txt`, `run_1207/rtf_runs.txt` 끝 줄):

```
{"run": "v5_1", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v3_1", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v3_2", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v3_3", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v7_1", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v7_2", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v7_3", "discard": [], "pass": false, "verdict": "fail"}
{"run": "v2_1", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v2_2", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v1_1", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v1_2", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v1_3", "discard": [], "pass": true, "verdict": "pass"}
{"run": "v8b_1", "discard": [], "pass": false, "verdict": "fail"}
judged 13 runs rc=4 -> /home/pjw/gz_runs/cleaner_v3_gz/analysis.jsonl
```

앞 단계 관문(V5)은 지났다: `v5_1 gate rc=0 {"run": "v5_1", "discard": [], "pass": true, "verdict": "pass"}`(`rtf_runs.txt`, v5_1 직후와 묶음이 바뀔 때마다 다시 판정해 6번 모두 rc=0).

| 장면 | 판 | 합격 | 판정 도구가 틀렸다고 낸 항목 | 한 줄 [확정] |
|---|---|---|---|---|
| V5 상자 없음(앞 단계) | 1 | 1 | - | 14줄 · 가장자리 4/4, 감지 · 알림 0 |
| **V3** 넓은 곳 상자, 둠 | 3 | **0** | v3_1 · v3_3: `contact_0`, `object_gap_ge_10mm`, `other_lines_done`, `line2_retry_sent`. v3_2: `other_lines_done`, `line2_retry_sent` | 줄 4를 끝내지 못함, 줄 2 다시 시도를 보내지 않음(몸 틈 검사가 거절), 다시 시도 줄 14로 가다 상자에 닿음 |
| **V7** 가장자리 상자, 둠 | 3 | **0** | 세 판 모두 `contact_0`, `object_gap_ge_10mm`(포기 길 항목 다섯은 모두 참) | edge 1 포기는 기준대로 됐다. 포기 뒤 보낸 edge 2로 가다 상자에 닿음 |
| V2 통로 상자, 치움 | 2 | 2 | - | 다시 시도로 남은 칸 0 |
| V1 통로 상자, 둠 | 3 | 3 | - | 줄 6 남김 · 다시 시도 실패를 알림, 최소 틈 17.7 ~ 19.8 mm |
| **V8b** 원기둥 끼임 | 1 | **0** | `no_progress_within_5s` | 끼임 0.44 s 뒤 `CLEAN_NO_PROGRESS`는 났지만, 도구가 보는 static_watch `no_progress` 표본이 한 번도 참이 아님 |

V3 · V7 · V8b가 불합격이라 G9는 불합격이다. 같은 장면 세 판(V3, V7)은 모두 같은 꼴로 불합격했다(4절).

## 2. 판 조건

- 날짜: 2026-12-07(일) 01:50 ~ 03:05(벽시계, KST). 12-07 01:47에 시작한 차례 사슬(`chain_1207.sh`)의 첫 일 `g9`다. 사슬 기록은 주 세션 scratchpad `chain1207.log`에 있고 끝 줄은 `JOB g9 END rc=4 2026-12-07T03:05:29+09:00`이다. 이 기록 파일은 앞부분(v3_1 끝 앞, `JOB g9 START` 줄 포함)이 남아 있지 않다. 그래서 판마다 시각은 `run_meta.txt`에서 읽었다.
- 판 스크립트: `run_boards.sh all`(`RUN_BOARDS_LOCK=`, 사슬이 무거운 실행 잠금을 쥠). `run_boards.sh`는 판정 기준 커밋 `4c239c78` 뒤로 메모리 안전장치 고리 6줄만 더해졌다(`965d68d0`, `git diff --stat 63398382 HEAD`는 기준 문서와 이 6줄뿐). 안전장치(`gz_guard.sh`)는 판 앞 메모리 확인과 판 뒤 남은 프로세스 정리만 했다. 판마다 `[guard] pre: ok` · `post: clean`이고, 정리한 것은 ros2cli daemon 하나씩이다. 판정에는 관여하지 않는다.
- `run_meta.txt`의 `code=unknown`은 사슬이 `CODE_SHA`를 넘기지 않아 생긴 표시다(`run_boards.sh`: WSL git은 Windows 작업 폴더를 못 읽는다). 사슬이 판 앞에 worktree HEAD `965d68d0`과 판 코드 `63398382` 뒤 변경 없음을 확인했다(주 세션 확인).
- 관제 설정(모든 판, `run_meta.txt`): `clean_static_obstacle: true`, `clean_obstacle_skip_rest: true`, `clean_obstacle_wait_s: 5.0`, `clean_max_laps: 1`. `clean_edge_back_limit` · `clean_obstacle_body_check`는 기본값(3 · 켬)이다.
- 로봇 쪽: `nav_overrides=sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml`. 판마다 읽은 실제 값은 `progress_mode 'match'`이고 `detect`는 V8b만 `False`, 나머지는 `True`(원하는 값과 같음, PARAMSTOP 0).
- 실시간 비: 0.9981 ~ 1.0011(모두 0.9 넘음, `rtf_runs.txt`).

| 판 | 시작(벽시계) | 걸린 시간 | scene | edge_every | static_watch | 실시간 비 | 시도 |
|---|---|---|---|---|---|---|---|
| v5_1 | 01:50:01 | 194 s | none | 1 | true | 1.0000 | 1 |
| v3_1 | 01:54:42 | 169 s | wide | 0 | true | 0.9992 | 1 |
| v3_2 | 01:58:22 | 184 s | wide | 0 | true | 0.9981 | 1 |
| v3_3 | 02:02:16 | 177 s | wide | 0 | true | 0.9994 | 1 |
| v7_1 | 02:06:38 | 267 s | edge | 1 | true | 0.9995 | 1 |
| v7_2 | 02:11:56 | 257 s | edge | 1 | true | 0.9996 | 1 |
| v7_3 | 02:17:06 | 256 s | edge | 1 | true | 0.9996 | 1 |
| v2_1 | 02:22:49 | 156 s | line(치움) | 0 | true | 0.9988 | 1 |
| v2_2 | 02:26:14 | 185 s | line(치움) | 0 | true | 0.9994 | 1 |
| v1_1 | 02:30:44 | 175 s | line | 0 | true | 0.9994 | 1 |
| v1_2 | 02:34:30 | 174 s | line | 0 | true | 1.0011 | 1 |
| v1_3 | 02:41:29 | 177 s | line | 0 | true | 0.9994 | 2 |
| v8b_1 | 02:45:21 | 907 s | r2(원기둥) | 1 | progress | 0.9998 | 1 |

- 모든 판 `fleet=false`(청소 로봇 pode3 하나, 운반 로봇 없음).
- **버린 판 1:** v1_3 첫 시도(02:38:15 시작, 폴더 `v1_3.discard_1207_024128_1`). 도구 출력 `v1_3 attempt 1 rc=3 {... "discard": ["object pose not recorded or off by 0.0 m"]}`. [확정] board_mover가 첫 사건 `CLEAN_LAP_START`(놓는 신호)를 받지 못했다. 그 판의 `board_mover.jsonl` 첫 사건은 10.004 s의 `CLEAN_SENT line 0`이고 `trigger` · `place` 줄이 없다. launch.log에는 `CLEAN_LAP_START`가 있다. 그래서 상자를 놓지 않았고 모델 기록이 없다. 기준(12-05 기준의 버린 판 규칙)대로 같은 이름으로 다시 돌았고 두 번째 시도(02:41:29)가 판정에 들어갔다. [추측] board_mover의 구독이 첫 사건보다 늦게 준비됐다.

## 3. 결과 표

`run_1207/analysis.jsonl`의 사실(facts)에서 옮겼다. 시각은 시뮬 초. 물체 최소 틈은 도구 값(`object_min_gap_mm`, 도구가 잡은 "놓인 시각"부터 셈. 5절 참고).

| 판 | 판정 | 물체 최소 틈 mm | 접촉 | 물체 알림 | 끝낸 줄(첫 바퀴 14줄) | 남긴 부분(줄, 칸, 몸 틈) | 다시 시도 보냄 / 끝냄 | 다시 시도 실패(칸) | 못 덮은 칸 · 덮은 비율 | CLEAN_STUCK | 바퀴 끝 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| v5_1 | 합격 | - | 없음 | 0 | 14 | - | - | - | 0 · 0.986 | 0 | 182.9 |
| v3_1 | 불합격 | **-6.9** | **있음** | 12 | 10(1 · 2 · 3 · 4 못함) | 1(91), 4(111), 2(116, 몸 틈), 3(96) | 14 · 15 / - | 1(86), 4(111), 2(116), 3(96) | 247 · 0.764 | 0 | 159.1 |
| v3_2 | 불합격 | 251.8 | 없음(5절) | 12 | 10(같음) | 1(91), 4(111), 2(116, 몸 틈), 3(96) | 14 · 15 / - | 1(87), 4(111), 2(116), 3(96) | 247 · 0.764 | 0 | 167.2 |
| v3_3 | 불합격 | **-5.2** | **있음** | 12 | 10(같음) | 1(92), 4(111), 2(116, 몸 틈), 3(96) | 14 · 15 / - | 1(87), 4(111), 2(116), 3(96) | 246 · 0.765 | 0 | 165.8 |
| v7_1 | 불합격 | **-8.4** | **있음** | 4 | 14 | - | - | edge 1(86), edge 2(134) | 64 · 0.986 | 3 | 252.1 |
| v7_2 | 불합격 | **-5.9** | **있음** | 4 | 14 | - | - | edge 1(87), edge 2(134) | 64 · 0.986 | 3 | 241.4 |
| v7_3 | 불합격 | **-6.6** | **있음** | 4 | 14 | - | - | edge 1(84), edge 2(134) | 63 · 0.986 | 3 | 242.5 |
| v2_1 | 합격 | 186.2 | 없음 | 3 | 12 | 6(101), 7(121, 몸 틈) | 14 · 15 / 14 · 15 | - | 0 · 0.986 | 0 | 144.8 |
| v2_2 | 합격 | 41.5 | 없음 | 2 | 13 | 6(101) | 14 / 14 | - | 0 · 0.986 | 0 | 152.0 |
| v1_1 | 합격 | 19.3 | 없음 | 3 | 13 | 6(101) | 14 / - | 6(101) | 67 · 0.948 | 0 | 160.2 |
| v1_2 | 합격 | 17.7 | 없음 | 3 | 13 | 6(101) | 14 / - | 6(101) | 67 · 0.948 | 0 | 161.8 |
| v1_3 | 합격 | 19.8 | 없음 | 3 | 13 | 6(101) | 14 / - | 6(97) | 64 · 0.949 | 0 | 161.2 |
| v8b_1 | 불합격 | 1.6(적기만) | 있음(적기만) | 0 | 14 | - | - | - | - | 0 | 없음(900 s 상한) |

V7 포기 길 사실(기준 1절):

| 판 | edge 1 미룸 | 포기(`CLEAN_EDGE_BACK_GIVEN_UP`) | 포기 전 시도 | 포기한 칸 | 바퀴 끝 남은 목록 | 포기 뒤 edge 1 보냄 | 서 있던 시간 | edge 1 STRANDED |
|---|---|---|---|---|---|---|---|---|
| v7_1 | 133.3 | 208.1, (1.160, 0.094) | 3 | 86 | edge 1, edge 2 | 0 | 0.1 s | 없음 |
| v7_2 | 143.0 | 212.1, (1.158, 0.094) | 3 | 87 | edge 1, edge 2 | 0 | 0.1 s | 없음 |
| v7_3 | 133.3 | 207.9, (1.165, 0.087) | 3 | 84 | edge 1, edge 2 | 0 | 0.1 s | 없음 |

V8b 사실: 원기둥 놓음 119.252 s, 끼임 시작(`stuck_onset`) 127.656 s, 의심(`suspect`)은 끼임 0.380 s 뒤, `no_progress_after_onset` 없음, `CLEAN_NO_PROGRESS` 1번(128.1 s), 그 뒤 보냄 0, edge 1 끝점 닿지 않음. 12-05 정의 끼임(`stuck_onset_odom`)은 없음(적기만).

판정에 들지 않고 적기만 하는 것(기준 1절 끝): V3 줄 3(끝내도 남겨도 되는 줄)은 세 판 모두 119 s 둘레에 남겼고, 다시 시도 줄 17은 몸 틈 검사로 보내지 않았다("within the body gap (0.076 m) of the way to its start, retry failed", v3_1 137.6 s). V2 v2_1의 줄 7은 몸 틈 검사로 첫 바퀴에 보내지 않았고(110.236 s), 다시 시도 줄 15로 끝냈다.

## 4. 실패 판 하나씩

장면 자리(`scenes.py`): V3 상자 0.08 × 0.08 m, 중심 (0.375, 0.488)(동쪽 면 x 0.415, 위쪽 면 y 0.528). V7 상자 중심 (1.30, 0.086)(서쪽 면 x 1.26, 위쪽 면 y 0.126). V8b 원기둥 반지름 0.05 m, 중심 (1.45, 0.15).

사건 시각 · 자리는 `run_1207/<판>/events.tsv`(bag `/central/events` 차례 그대로, 그 시각 pode3 참 자세 덧붙임). 접촉 들어갈 때의 자세 · 명령은 `run_1207/ref/contact_entry.txt`(bag `/pode3/sim/truth` · `/pode3/cmd_vel`, 0.25 s마다).

### 4.1 V3 세 판(v3_1 · v3_2 · v3_3): 같은 꼴

[확정] 세 판의 사건 코드 차례가 같다(`events.tsv`의 번호 · 코드 열이 v3_1과 v3_2 · v3_3에서 한 줄도 다르지 않다). 시각만 1 ~ 2 s 다르다. 아래는 v3_1이다.

| 시각 | 사건(번호) | pode3 자리 | 뜻 |
|---|---|---|---|
| 9.2 | 상자 놓음(board_mover ok) | | |
| 16.5 | `CLEAN_SENT line 1`(4) | (0.561, 0.324) | |
| 21.8 · 26.8 | `BLOCKED_WAIT`(5), `CLEAN_OBSTACLE line 1 … skips the rest … 91 cells`(6) | (0.516, 0.415) | 줄 1 남김(필수 줄, 기준대로) |
| 26.8 | 줄 2 · 3 미룸(7 ~ 10), `CLEAN_SENT line 4`(11) | | |
| 27.0 · 32.0 | `BLOCKED_WAIT`(12), `CLEAN_OBSTACLE line 4: obstacle at (0.42, 0.46) for 5 s, skips the rest (0.00-0.45 m of the line …), 111 cells`(13) | (0.490, 0.444) | **줄 4를 통째로 남김 → `other_lines_done` 거짓** |
| 40.2 ~ 101.1 | 줄 5 ~ 13 끝냄(16 ~ 32) | | |
| 101.1 | `CLEAN_OBSTACLE line 2: known obstacle … within the body gap (0.076 m) of the line, skips the line …, 116 cells`(33) | | 결정 ②: 미룬 줄 2를 보내지 않고 남긴 부분으로 둠 |
| 101.1 · 114.2 · 119.2 | `CLEAN_SENT line 3`(34), 막힘(35), 줄 3 남김 96칸(36) | (0.516, 0.588) | 상자와 틈 69 mm 앞에서 섬 |
| 119.2 | `CLEAN_OBSTACLE_RETRY … line 1 as line 14, line 4 as line 15, line 2 as line 16, line 3 as line 17`(37), `CLEAN_SENT line 14`(38) | (0.516, 0.588) | 다시 시도 시작 |
| 119.27 ~ 120.28 | 제자리 돌기(명령 w 0.2 → 1.0, v 0) | (0.516, 0.588) | 방향 178° → -138° |
| 120.28 ~ 123.30 | 앞으로(명령 v 0.05 ~ 0.096) | (0.516, 0.588) → (0.472, 0.480) | 틈 75.3 → 5.0 mm(122.04) → -2.0(122.54) → -5.9 mm(123.30)에서 섬 |
| 122.08 ~ 144.07 | **접촉 구간**, 최소 -6.9 mm(124.596, (0.471, 0.477), 방향 -115°) | | `contact_0` · `object_gap_ge_10mm` 거짓 |
| 127.4 | `line 14 (retry of line 1): … retry failed …, 86 cells`(40), `CLEAN_SENT line 15`(41) | (0.471, 0.477) | 접촉한 채 |
| 132.6 | 줄 15 다시 시도 실패 111칸(43), 줄 16 · 17 미룸(44 ~ 47) | | |
| 137.6 | `line 16 (retry of line 2): known obstacle … within the body gap … retry failed`(48), 줄 17도 같음(49) | | **줄 2 다시 시도를 보내지 않음 → `line2_retry_sent` 거짓** |
| 137.6 ~ 159.1 | `back to E-1`(50), 막힘(51), `back_nav`(52), 집(P-1) 들어감, `CLEAN_LAPS_END`(56) | | 144 s쯤 접촉에서 벗어남 |

v3_2 · v3_3의 접촉 들어감도 같다: 다시 시도 줄 14를 보낸 뒤 제자리 돌기 → 앞으로(v 0.05 ~ 0.095) → 상자 동쪽 면에 닿고 섬(v3_2 120.56 s부터, v3_3 122.87 s부터, `ref/contact_entry.txt`). 로봇 방향은 남쪽(-105° ~ -118°)이고 상자는 로봇의 오른쪽(서쪽)에 있다.

판정 항목별 원인:

1. **`other_lines_done`(세 판)** [확정]: 줄 4를 끝내지 못했다. 줄 4로 가는 길에서 5 s 막혀 줄 4 전체(0.00-0.45 m)를 남겼고(사건 13), 다시 시도 줄 15도 실패했다(사건 43). 12-05 재판 V3와 같은 꼴이다(`results/2026-12-05/cleaner_static_v2_gz_rerun/README.md` 75행: 상자 위쪽 면에서 줄 4까지 0.135 m). [추측] 12-05 README와 같이, 줄 4 시작점으로 가는 길이 상자 곁을 지나고 감지 띠가 그 길에서 상자를 잡는다. 감지 띠 폭은 이번에도 확인하지 않았다.
2. **`line2_retry_sent`(세 판)** [확정]: 결정 ② 몸 틈 검사가 다시 시도 줄 16(줄 2의 다시 시도)을 보내지 않았다(사건 48). 줄 16은 132.6 s에 "near obstacle"로 미뤄졌고, 다시 볼 때 `_body_refusal`이 거절했다(`pc/fleet_core/fleet_core/traffic/zone/cleaning.py:500`, 미룬 줄을 다시 보낼 때만 본다). 기준 1절 끝 문장은 몸 틈으로 남긴 필수 줄(줄 2)도 "남긴 부분을 바퀴 끝에 다시 시도" 항목을 지켜야 한다고 적었다. 이번 세 판에서는 다시 시도 줄도 몸 틈 안이라 결정 ②가 거절했다. 다만 다시 시도를 시작할 때 몸 틈 기억을 비우므로(`cleaning.py:1724`) 새 장애물 점이 기억되지 않으면 거절하지 않는다(`cleaning.py:1577`). 늘 거절하는지는 확인하지 않았다. [추측] 상자를 두는 V3에서 결정 ②와 이 항목은 함께 채울 수 없다. 기준을 쓸 때 이 겹침을 보지 못했다(6절 결정 거리).
3. **`contact_0` · `object_gap_ge_10mm`(v3_1 · v3_3; v3_2도 실제로 닿음, 5절)** [확정]: 다시 시도 줄 14를 보낸 뒤 로봇이 상자 동쪽 면으로 앞으로 가며(명령 v > 0) 닿았다. [확정] 관제는 다시 시도를 시작할 때 장애물 점과 몸 틈 기억(`job.obstacles`, `job.bodies`)을 일부러 지운다(`cleaning.py:1714-1726` `_clean_retry_rests`, 주석 "다시 시도 줄은 막혔던 자리를 지나 치워졌는지 본다(V2)"). 그래서 다시 시도 줄 14는 지운 기억 위에서 보내졌다. 줄 15는 줄 14가 새 장애물 점을 보고한 뒤 보내졌다(`v3_1/events.tsv:42`). 줄마다 `_obstacle_near`(`cleaning.py:492`)와 경로를 만들 때의 장애물 회피 `_away`(`cleaning.py:737`)는 적용된다. 적용되지 않은 것은 몸 틈 검사(결정 ②)다. 그 검사는 미룬 줄을 다시 보낼 때만 본다(`cleaning.py:500`). [추측] 줄 14로 가는 길((0.516, 0.588)에서 줄 14 시작 (0.469, 0.413)으로)이 상자 동쪽 면에 몸 반폭(0.056 m)보다 가깝게 지나고, 로봇 쪽 장애물 멈춤은 옆(오른쪽)으로 스치는 상자를 막지 못한다. static_watch의 `obstacle`은 110.4 ~ 151.8 s 내내 참이었다(`v3_1/watch_changes.tsv`). 12-05 재판 V3의 접촉(미룬 줄 3을 보낸 직후)은 이번에 없어졌고, 접촉 자리가 다시 시도 줄 14로 옮겨 갔다.

### 4.2 V7 세 판(v7_1 · v7_2 · v7_3): 같은 꼴

[확정] 세 판 모두 같은 차례다. 다른 점은 둘이다. v7_2는 사건이 셋 적다: bag 첫머리에 `CLEAN_LAP_START`와 `CLEAN_SENT out to clean_start`가 없고(그래서 도구 `lap_start`가 null, V7 항목에는 쓰지 않음), edge 2 첫 시도 중 `BLOCKED_WAIT`가 하나 적다. v7_3은 끝에 `NO_START`가 하나 더 있다. 포기 길 항목 다섯(`edge1_back_given_up_after_defer`, `clean_stuck_le_give_up_tries`, `edge1_given_up_cells_gt_0`, `edge1_in_left`, `edge1_not_sent_after_give_up`)과 `stopped_before_object` · `edges_0_3_done` · `laps_end_in_15_min`은 모두 참이다. 틀린 것은 접촉 둘뿐이다. 12-05 재판의 15분 서 있음은 없어졌다(바퀴 끝 241 ~ 252 s). 아래는 v7_1이다.

| 시각 | 사건(번호) | pode3 자리 | 뜻 |
|---|---|---|---|
| 111.7 · 117.2 | `CLEAN_SENT edge 0`(30), 상자 놓기 시작(board_mover) | | |
| 120.3 | `CLEAN_SENT edge 1`(32) | (0.720, 0.114) | |
| 128.3 · 133.3 | 막힘(33), edge 1 미룸 · 88칸 남김 · `CLEAN_EDGE_BACK`(34 ~ 37) | (1.160, 0.100) | |
| 134.6 ~ 144.7 | `CLEAN_SENT edge 2`(39), 막힘, edge 2 미룸 134칸(42 · 43) | (1.268, 0.215) | 이때 틈 3.5 mm까지(146.99 s). 도구 창 밖(5절) |
| 144.7 ~ 175.9 | edge 3 끝냄(46) | | |
| 175.9 · 193.1 · 198.1 | edge 1 다시 보냄(47), 막힘(48), `edge 1: … retry failed, gives up this lap, 86 cells`(49) | (1.162, 0.107) | 상자와 틈 39 mm에서 섬 |
| 198.1 · 203.1 · 208.1 | `CLEAN_STUCK cannot back off the edge: the way back does not pass the sweep`(50 ~ 52) | (1.162, 0.107) | 물러나기 거절 3번 |
| 208.1 | `CLEAN_EDGE_BACK_GIVEN_UP edge 1: … gives up edge 1 this lap at (1.160, 0.094), 86 cells …`(53) | | 결정 ① 대로 포기 |
| 208.2 | `CLEAN_SENT edge 2`(54), 208.3 `BLOCKED_WAIT`(55) | (1.162, 0.107) | 포기 뒤 다음 다리. `CLEAN_EDGE_STRANDED` 없음(쓸기 검사 지남) |
| 208.5 ~ 210.0 | 제자리 돌기(명령 w 0.38 ~ 0.89, v 0) | (1.162, 0.107) | 방향 -42° → 13° |
| 210.0 ~ 211.0 | 앞으로(명령 v 0.05 → 0.12) | → (1.208, 0.139) | 틈 54.6 → 6.7(210.78) → **-5.3 mm**(211.03) |
| 210.82 ~ 215.32 | **접촉 구간**, 최소 -8.4 mm(214.74, (1.229, 0.173), 방향 78°) | | `contact_0` · `object_gap_ge_10mm` 거짓 |
| 213.3 | `edge 2: … retry failed, gives up this lap, 134 cells`(56), `CLEAN_EDGE_DONE 2/4`(57), `back to E-1`(58) | (1.233, 0.167) | 접촉한 채 |
| 213.55 ~ 215.32 | 접촉한 채 제자리 돌기(w 1.0) 뒤 북쪽으로 빠짐 | | 최소 틈은 이 돌기 중 |
| 252.1 | `CLEAN_LAP_DONE … edge 2/4, obstacles left 64 cells uncovered: edge 1, edge 2`, `CLEAN_LAPS_END` | | |

v7_2: 포기 212.1 → edge 2 보냄 212.2 → 돌기 212.26 ~ 213.26 → 앞으로 213.52(v 0.05 → 0.12) → 틈 0.8 mm(214.27), -3.9 mm(214.52)에서 섬 → 217.4 edge 2 실패 · `back to E-1` → 돌며 최소 -5.9 mm(218.448) → 219.3 빠짐. v7_3: 포기 207.9 → edge 2 보냄 208.0 → 돌기 → 앞으로 209.09 → 틈 1.7 mm(210.10), -1.3 mm(210.60) → 213.1 edge 2 실패 · `back to E-1` → 217.3 `back_nav` → 222.4 `NO_START … moved less than 0.02 m in 5 s` → 최소 -6.6 mm(219.276), 접촉 222.95까지.

판정 항목별 원인:

- **`contact_0` · `object_gap_ge_10mm`(세 판)** [확정]: 포기 뒤 보낸 edge 2 다리로 가며, 로봇이 섰던 자리 (1.16, 0.10)에서 북동쪽(방향 13° ~ 48°)으로 앞으로 가다 상자 서북 모서리 (1.26, 0.126) 쪽에 닿았다. 상자는 로봇의 오른쪽 앞에 있다. [확정] 이 다리를 보낼 때 아래 세 검사는 몸 틈으로 다리를 거절하지 않는다. 다만 경로를 만들 때 `_away`(`cleaning.py:1543`)가 기억한 장애물 점에 회피 거리를 주어 `plan.way`에 넘긴다(`cleaning.py:616`). 직전에 장애물 점이 기록돼 있었으므로(`v7_1/events.tsv:51`) 이 회피가 이 길에서 어떻게 적용됐는지는 보지 않았다(아래 [추측]의 근거가 약한 까닭):
  - `_obstacle_near(job, plan.edges[k])`는 edge 2 다리 자체의 점만 기억한 장애물 점과 견준다(`cleaning.py:589`, 1533). 지금 자리에서 다리 시작까지 잇는 길은 보지 않는다.
  - 결정 ② 몸 틈 검사(`_body_refusal`)는 줄(line)에만 있고 가장자리 다리에는 없다(`cleaning.py:500`).
  - 결정 (b)의 쓸기 검사 `edge_clear`는 벽 · HALL · 지도에 있는 막힌 것만 본다(`pc/fleet_core/fleet_core/coverage.py:615-636`, `grid.blocked`와 벽). 상자는 지도에 없다.
  - [추측] 그래서 포기 뒤 첫 다리가 상자 모서리에 몸 반폭보다 가깝게 지나는 길로 보내졌고, 로봇 쪽 멈춤은 옆으로 스치는 상자를 막지 못했다(V3와 같은 꼴). 실제로 보낸 경로(`/pode3/plan`, bag에 있음)는 보지 않았다.
- 기준 4절의 알려진 결함(서 있음 + 운반 로봇 만남)은 이 판에서 걸리지 않았다 [확정]: V7은 운반 로봇이 없고(`fleet=false`), 포기 뒤 0.1 s 만에 다음 다리를 보냈으며 `CLEAN_EDGE_STRANDED`가 없다.

### 4.3 V8b(v8b_1)

| 시각 | 사건 · 표본 | pode3 자리(참) | 근거 |
|---|---|---|---|
| 119.2 | `CLEAN_SENT edge 1`(32), 원기둥 놓음 119.252 | (0.733, 0.120) | `events.tsv`, `board_mover.jsonl` |
| 127.19 | 원기둥 몸 틈 5 mm 밑으로 | | `ref/object_gap_while_model.jsonl` |
| 127.656 | 끼임 시작(도구 `stuck_onset`: 원기둥 몸 틈 0.02 m 안 정지) | (1.380, 0.083) | `analysis.jsonl` |
| 128.036 | static_watch `suspect=True`(끼임 0.380 s 뒤) | | `watch_changes.tsv` |
| 128.085 | static_watch `suspect=False`, `no_progress`는 계속 False | | `watch_changes.tsv` |
| 128.1 | pode_fsm `goal ended: NO_PROGRESS`, `CLEAN_NO_PROGRESS edge 1: at (1.44, 0.11) the wheels turned but the scan stayed the same, stands still until the operator moves it`(33) | (1.380, 0.083) | `events.tsv`, launch.log 88 · 89행 |
| 128.1 ~ 900 | 그 자리에 섬(기대 동작: 운영자를 기다림). 그 뒤 보냄 0 | | 접촉 구간 127.19 ~ 899.82, 최소 1.6 mm |
| 900.0 | 판 상한, 원기둥 치움(`ev: end, why: limit`) | | `board_mover.jsonl` |

- **`no_progress_within_5s`** [확정]: 도구는 static_watch 토픽의 `no_progress` 참 표본(올라간 때)을 끼임 시작부터 잰다(`analyze.py` `np_times`, `no_progress_after_onset`). 이 판의 static_watch 표본 35개 중 `no_progress=True`는 하나도 없다(`ref/v8b_1_watch_window.txt` "any no_progress False"). 그래서 `no_progress_after_onset`이 없고 항목이 거짓이다. 다른 V8b 항목 셋(`clean_no_progress_1`, `edge1_not_done`, `no_sent_after_no_progress`)은 참이다.
- [확정] 로봇은 끼임 0.444 s 뒤(128.1 − 127.656)에 `NO_PROGRESS`로 goal을 끝냈다. pode_fsm은 static_watch `no_progress`가 아니어도 `NO_PROGRESS`로 끝내는 길이 있다: 끼임 의심 중이거나 의심이 풀린 뒤 `suspect_grace_s`(1.0 s) 안에 온 FollowPath 성공(`pode/pode_fsm/pode_fsm/core.py:291-294`, 미룬 성공은 326-328행). [추측] 이번에는 이 길로 끝났다: suspect가 49 ms만 참이었다가 goal 끝 reset(`pode/pode_follow_wall/src/follow_wall.cpp:567`이 suspect · no_progress를 내림)으로 내려갔고, `no_progress` 참은 한 번도 나가지 않았다. 12-05 재판 V8b 두 판은 끼임 1.35 · 1.43 s 뒤 `no_progress`가 올라 합격했다. 이번에는 더 일찍(0.44 s) 멈췄다.
- [확정] V8b의 `solid_min_gap`은 -2 mm다(벽 · 진열대와 겹침). V8b는 접촉을 적기만 한다.

## 5. 판정 도구가 잡은 "놓인 시각" (판정에는 손대지 않음)

[확정] 도구 `object_present`는 놓인 시각을 `ok: true`인 첫 놓기 응답으로 잡는다. 그런 응답이 하나도 없을 때만 첫 모델 기록을 쓴다(`analyze.py` 397-421행, 12-05 재판 기준 1절). 이번에 놓기 응답이 처음에 `ok: false`인데 Gazebo에는 상자가 이미 있던 판이 셋 있다(`board_mover.jsonl`의 `model` 줄).

| 판 | 첫 놓기 시도 | 첫 모델 기록 | 도구 놓인 시각(첫 ok: true) | 도구 창 밖의 몸 틈(참고, 판정 아님) |
|---|---|---|---|---|
| v3_2 | 7.552(ok: false, 그 뒤 16번 더) | 7.552 | **165.6** | 접촉 120.56 ~ 141.12 s · 142.45 ~ 144.36 s(두 구간), 최소 -6.4 mm |
| v2_1 | 7.352(ok: false, 그 뒤 9번 더) | 7.352 | 63.052 | 접촉 없음, 최소 41.8 mm |
| v7_1 | 117.152(ok: false, 그 뒤 2번 더) | 117.152 | 150.052 | 146.09 ~ 147.06 s에 3.5 ~ 3.8 mm(5 mm 밑) |

- 그래서 v3_2의 `contact_0` · `object_gap_ge_10mm`는 165.6 ~ 170.252 s(4.7 s)만 보고 참이 됐다. v3_2는 다른 두 항목으로 이미 불합격이라 판정은 같다. v2_1은 모델 기록 전체 구간으로 재도 접촉이 없고 최소 41.8 mm라 합격 근거가 흔들리지 않는다. v7_1은 이미 불합격이다.
- 참고 값은 `run_1207/ref/dump.py`가 도구 함수(`analyze.object_gap`, `CONTACT_M`)를 그대로 써서 첫 ~ 마지막 모델 기록 사이를 잰 것이다(`ref/object_gap_while_model.jsonl`). 판정 규칙을 새로 만든 것이 아니다. G9 판정은 1절 그대로다.
- [확정] v3_2의 사건 기록으로도 상자는 처음부터 있었다: 20.0 s `BLOCKED_WAIT`, 25.0 s `CLEAN_OBSTACLE line 1: obstacle at (0.41, 0.46)`(v3_1 · v3_3과 같은 자리).

## 6. 못 한 것

- V6 여유 판(`v6_1`)은 이 판에 없다. 차례 사슬 끝에 돈다. 기준 3절대로 G9 판정에 넣지 않는다.
- 서 있음 + 만남 고침 `388978c1`은 이 판 코드(`63398382`)에 없다. V7은 운반 로봇이 없어 그 결함이 걸리지 않았다(4.2절).
- 보낸 경로(`/pode3/plan`)와 로봇 쪽 장애물 멈춤(FollowWall static_watch의 앞 감지 범위)을 bag으로 보지 않았다. V3 · V7 접촉의 "옆으로 스침"과 "길이 몸 반폭보다 가깝게 지남"은 [추측]으로 남는다.
- V3 줄 4 감지 띠 폭은 12-05에 이어 이번에도 확인하지 않았다.
- v1_3 첫 시도에서 board_mover가 첫 사건을 놓친 까닭은 보지 않았다.
- Gazebo · ROS 판을 새로 돌리지 않았다. 판정 도구 · 기준을 바꾸지 않았다.

## 7. 사용자가 정할 것

1. **V3 · V7 접촉(공통):** 몸 틈 검사(결정 ②)가 적용되지 않은 다리가 둘 있다. V3는 다시 시도 줄(기억을 지우고 보냄, `_clean_retry_rests`), V7은 포기 뒤 가장자리 다리로 잇는 길(`_obstacle_near`는 다리 점만, `edge_clear`는 지도만). 경로를 만들 때의 장애물 회피 `_away`가 그 길에서 어떻게 적용됐는지는 보지 않았으므로, 몸 틈 검사가 없어서 닿았다는 것은 [추측]이다. 고칠 방향을 정해야 한다.
   - 안 a: 결정 ② 몸 틈 검사를 가장자리 다리의 잇는 길과 다시 시도 줄로 가는 길에도 건다. 다만 다시 시도 줄은 V2(치운 상자)에서 "가서 치워졌는지 본다"가 필요해 기억을 지운다. 그대로 걸면 V2가 다시 시도를 못 한다.
   - 안 b: 다시 시도 줄은 기억을 지우되 그 줄로 가는 길만 마지막으로 본 점에서 몸 반폭 + 여유 밖으로 둘러 가게 한다(V2는 줄 위에서 다시 본다).
   - 안 c: 로봇 쪽 장애물 멈춤이 옆 · 모서리를 보게 한다.
   - 권고: 먼저 bag의 `/pode3/plan`으로 보낸 길이 실제로 상자 몸 틈 안을 지났는지 확인하고(판 새로 안 돌려도 됨), 맞으면 안 b와 V7 잇는 길 검사를 함께 고친다. 까닭: V3 · V7 모두 접촉 직전 명령이 "앞으로 v 0.05 ~ 0.12"였고 상자가 로봇 옆에 있었다. 길이 문제면 관제에서 고치는 것이 가장 작다. 로봇 쪽(안 c)은 V1 · V2에서 문제없던 동작을 건드린다.
2. **V3 `line2_retry_sent`와 결정 ②의 겹침:** 이번 V3 세 판에서는 줄 2의 다시 시도를 결정 ②가 거절했다(4.1절 2번). 늘 그런지는 [추측]이다. 기준(필수 줄 2는 다시 시도를 보내야 함)을 그대로 둘지, 몸 틈 거절로 "다시 시도 실패"를 알린 것도 받을지 정해야 한다. 뒤의 것은 기준을 느슨하게 하는 것이라 기준 문서 "바꾼 기록"에 까닭과 바꾸기 전 판정(이번 불합격)을 남기고 다음 판 전에 커밋해야 한다.
3. **V3 줄 4:** 12-05부터 두 번째로 같은 자리에서 줄 4를 통째로 남겼다. 기준 표(12-03 기준 0절)는 줄 4를 "끝낸 줄"로 기대한다. 감지 띠를 볼지, 줄 4를 "어느 쪽도 되는 줄"로 둘지(느슨해짐) 정해야 한다.
4. **V8b `no_progress_within_5s`:** 로봇은 0.44 s 만에 `NO_PROGRESS`로 멈췄지만 도구가 보는 static_watch `no_progress` 표본이 없다. 안: (가) 로봇 쪽이 goal을 끝내기 전에 `no_progress` 참을 한 번은 내게 한다. (나) 도구가 `CLEAN_NO_PROGRESS` 사건(또는 pode_fsm `NO_PROGRESS`) 시각으로 잰다. (나)는 판정 항목의 근거를 바꾸는 것이라 기준 "바꾼 기록"이 필요하고, 이번처럼 `no_progress` 표본이 없는 판도 이 항목을 통과시키므로 기준을 느슨하게 하는 쪽이다(12-05 재판 기준 15행은 `static_watch.no_progress` 참을 요구한다). 권고: (가). 까닭: 12-05 기준이 "로봇이 낸 진행 없음 표시"를 재기로 정했고, 0.44 s 멈춤은 의심(suspect) 뒤 성공 처리 길이라 실물에서 같은 길로 끝날지 따로 봐야 한다.
5. **판정 도구의 놓인 시각(5절):** 다음 판 전에 "첫 ok: true"와 "첫 놓기 시도 뒤 첫 모델 기록" 중 이른 쪽을 놓인 시각으로 바꿀지. 이것은 판정을 엄하게 하는 쪽이다(이번 판에 적용하면 v3_2가 접촉 항목으로도 틀리고, v2_1 · v7_1 판정은 같다).

## 8. 같은 장면 비교(12-05 재판 → 12-07 v3)

| 장면 | 12-05 재판(고친 도구) | 12-07 v3 | 바뀐 것 [확정] |
|---|---|---|---|
| V3 | 0/3, 접촉 -4.9 ~ -6.0 mm(미룬 줄 3 보낸 직후), 줄 4 못함 | 0/3, 접촉 -5.2 ~ -6.9 mm(다시 시도 줄 14로 가다), 줄 4 못함, 줄 2 다시 시도 안 보냄 | 접촉 자리가 옮겨 감. 줄 2 다시 시도 항목이 새로 틀림 |
| V7 | 1/3, 2판은 15분 서 있음(`CLEAN_STUCK` 160 · 161) | 0/3, 포기 뒤 edge 2로 가다 접촉 | 서 있음은 없어짐(결정 ①). 접촉이 새로 남 |
| V8b | 2/2, 끼임 1.35 · 1.43 s 뒤 진행 없음 | 0/1, 끼임 0.44 s 뒤 `CLEAN_NO_PROGRESS`, `no_progress` 표본 없음 | 멈춤은 빨라짐. 도구가 보는 표시가 안 나감 |
| V1 | 3/3 | 3/3 | 같음 |
| V2 | 1/2(도구 치움 시각) | 2/2 | 결정 ③으로 v2_2 치운 시각을 모델 기록에서 잡음(63.1 s) |

## 8.1 여유 판 V6 (12-07 10:30 ~ 10:37, G9 판정에 넣지 않음)

판 전 기준(`docs/cleaner_static_v3_gz_criteria_2026-12-06.md` 2 · 3절)대로 V6은 적기만 하고 G9 판정에 넣지 않는다. G9 판정(불합격)은 그대로다.

- 판: `v6_1` 한 판. 운반 2 + 청소 1, 상자 없음(`scenes.py` `"v6": Board("V6", "none", fleet=True)`).
- 언제 · 어떻게: 메인 사슬에서는 10:03:50에 시작했지만, 주 세션이 막 멈춘 G14 칸 B의 Gazebo가 아직 꺼지는 중이라 `run_boards.sh`가 "gz sim already running; abort"로 바로 끝났다(판 없음, 보고 7.2절 49번). 후속 사슬 `chain_1207b.sh`가 10:30:33에 다시 돌렸다. 사슬의 `g9_check`가 G9 worktree HEAD `a9b166d6`에서 판 코드(`63398382` 뒤 코드 변경 없음)와 도구를 확인했다("G9 worktree HEAD a9b166d6: code check ok"). 빌드는 G9 때 것(`~/gg_build/w6-tt75fix`), 도메인 85, `GALLIUM_DRIVER=d3d12`(`run_boards.sh:309`).
- 메모리 안전장치: 판 앞 `pre: ok (WSL 15257 MB, Windows 16289 MB)`, 판 뒤 `post: clean`.
- 결과 [확정, `run_1207/v6_1/analysis_v6.jsonl`]: **합격**. 실시간 비 0.9991, 버린 판 없음. 항목 6개 모두 참(`shipped_8`, `isolated_0`, `cleaner_goal_failed_0`, `contact_0`, `no_progress_0`, `false_alerts_far_from_transports_0`).
  - 출고 8, 격리 0, 접촉 없음(몸 틈 최소 pode1 0.024 · pode2 0.020 · pode3 0.024 m), 로봇 중심 거리 최소 0.174 m(`fleet_check.json`).
  - 청소: 바퀴 8.4 s 시작 ~ 305.8 s 끝(`laps_end`), 줄 0 ~ 13 모두 끝냄, 미룬 줄 9 · 11(그 뒤 끝냄), 다시 시도 0, 덮은 비율 0.986, 못 덮은 칸 0, `CLEAN_STUCK` 0, 진행 없음 0.
  - 12-05 재판 V6 세 판(합격 3, 덮은 비율 0.986 · 실시간 비 0.998 ~ 1.000, `results/2026-12-05/cleaner_static_v2_gz_rerun/README.md:55-57`)과 같은 결과다.
- 판정 도구 출력 파일: `run_boards.sh spare`가 WSL `~/gz_runs/cleaner_v3_gz/analysis.jsonl`을 V6 한 줄로 다시 썼다. G9 필수 13판의 판정은 이 폴더 `run_1207/analysis.jsonl`(13줄, 10:30 전에 복사)에 그대로 있다.
- 읽는 법: 상자가 없는 평소 운반 + 청소에서 v3 코드가 접촉 · 서 있음 없이 바퀴를 마친다는 것만 보인다. V3 · V7 · V8b 불합격의 까닭(4절)과는 상관이 없다.
- 사본: `run_1207/v6_1/`(`run_meta.txt`, `board_mover.jsonl`, `fleet_check.json`, `analysis_v6.jsonl`). 원자료는 WSL `~/gz_runs/cleaner_v3_gz/v6_1/`.

## 9. 파일

- `run_1207/analysis.jsonl`: 판정 도구 출력(판마다 사실 · 항목 · 판정). `judge.txt`, `rtf_runs.txt`(판마다 `--check` · 관문 줄), `code_015000.txt`(사슬 시작 기록).
- `run_1207/<판>/`: `run_meta.txt`(시작 줄 · 관제 값 · 로봇 값 · 끝 줄), `board_mover.jsonl`(놓기 · 치우기 · 모델 기록, 도구 입력), `fleet_check.json`. `v5_1/gate.txt` · `gate.rc`(앞 단계 관문). `v1_3.discard_1207_024128_1/`(버린 첫 시도).
- `run_1207/<판>/events.tsv` · `watch_changes.tsv`: bag에서 뽑은 사건 기록(pode3 참 자세 덧붙임)과 static_watch 값이 바뀐 표본. `ref/dump.py`로 만들었다.
- `run_1207/ref/`: `object_gap_while_model.jsonl`(5절 참고 값, 정지 구간 포함), `contact_entry.txt`(접촉 들어갈 때 자세 · 명령, `contact.py`), `v8b_1_watch_window.txt`(`watch.py`). 셋 다 판정에 쓰지 않은 참고 자료다. WSL에서 `source /opt/ros/jazzy/setup.bash; source ~/gg_build/w6-tt75fix/install/local_setup.bash` 뒤 `python3 dump.py <out> <판...>`처럼 돈다.
- 원자료: WSL `~/gz_runs/cleaner_v3_gz/<판>/`(bag, launch.log, fleet_record.jsonl, mem.txt, cpu.txt).
