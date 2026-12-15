# 12-15 최적화 2-1 · 2-7 재기: pode3 서 있기 (판 전에 씀)

> **이 칸들은 돌리지 않는다(사용자 12-15: 다 넣고 실물 확인도 한 번에).** 빈 tf와 bond는 `results/2026-12-15/perf_step3/plan.md`에서 같이 본다. 아래는 1차 시도의 기록으로 남긴다.

> 1차 시도(14:09, `try1/`)는 칸 A에서 IDLE이 되지 않아 아무것도 재지 못했다. pode3가 P-3에 없어서 시작 자리 확인이 거절했다(`START_POSE_SUSPECT score=0.00<0.60`, 자리별 점수 P-1 0.14 · P-2 0.13 · P-3 0.05). 확인은 끄지 않았다. 로봇을 P-3에 둔 뒤 아래 조건과 판단 그대로 처음부터 다시 잰다(bag 이름만 `1215_perf2b`).

계획: `docs/perf/optimization_plan_1215.md`의 "2-1 → 바로 재기(서 있기 150 s)". 같은 자리에서 2-7(Nav2 bond)을 할 만한지도 잰다.

## 조건 (네 칸 모두 같음)
- pode3 한 대, P-3에 서 있음. 관제 · goal · 움직임 없음. 카메라 송출 · 로봇 bag 켬.
- `NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3`, 시작 자세 0.64 0.10 1.5708 (1단계와 같음).
- 패키지는 로봇에 배포된 main `d1ae9fe7` 그대로. 키트만 이 브랜치 것을 로봇 `/tmp/perf2/kit`에 두고 띄운다. 배포된 `~/nav2fleet_real`은 바꾸지 않고(bag 녹화와 기록만 거기 남는다) 끝나면 임시 폴더를 지운다.

## 칸 (이 순서로, 칸마다 스택을 새로 띄움)

| 칸 | 다른 점 |
|---|---|
| A | 없음(지금 시연 프로필) |
| B | `NO_JOINT_STATES=1`: bringup의 joint_states를 안 듣는 이름으로 |
| C | B + Nav2 bond 끔(`bond_timeout` 0, `bond_heartbeat_period` 0). 임시 키트의 nav2.launch.py 사본에서만 |
| A2 | A를 한 번 더(온도 · 시간에 따른 흔들림을 본다) |

IDLE 뒤 40 s 가라앉히고 `cpu_log.py` 150 s(ps · top 두 번). 그 뒤 PC에서 tf · bond 횟수를 10 s씩 센다.

## 보기 전에 정한 판단
- 2-1: 빈 tf가 0이 되고 tf_static 13개 · odom→base 30 Hz · IDLE이 그대로면 스위치를 남긴다. 효과는 B와 A · A2 평균의 차이로 적는다.
- 2-2(제조사 코드에서 관절 상태 빼기): 남은 몫을 1단계 py-spy로 어림해 한 코어의 3 % 이상일 때만 한다.
- 2-7(bond): C의 Nav2 컨테이너가 B보다 한 코어의 10 이상 낮으면 `NAV_LEAN` 스위치로 만든다. 아니면 2-7은 하지 않는다.
- 어느 칸이든 IDLE이 안 되거나 스택이 내려가면 그 칸은 실패로 적고, 같은 실패가 두 번이면 멈춘다.
