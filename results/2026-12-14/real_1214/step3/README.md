# 3단계: 도킹 W · O + 주차(세 대), `1214_s3`

- 판 기준: Monday README 3절(`docs/monday-readme-1214` 2c69a3e1, 판 전 커밋). 통과 = 도킹 실패 0(`GOAL_RETRY` · `GOAL_FAILED`의 `DOCK_FAILED`, `ROBOT_ISOLATED` 모두 0), 주차한 로봇이 진열대 · 벽에 닿지 않음, 모든 로봇 IDLE로 끝남.
- 코드: 로봇 C `8e95427a`(세 대 md5 같음), PC 키트 `fix/kit-two-robots-1214` `39ef22a2`, 시연 프로필 `demo_1214.conf`(A3g, NavFn, `DOCK_MODE=wait`, `CLEAN_AVOID=true`, bag costmap 켬), 관제 시나리오 `real_three_orders`(주문 4건, 가짜 팔), 청소 한 바퀴 같이.
- 시작 자리: 청소 pode2 P-1, 운반 pode1 P-2(오늘 0단계로 배포), pode3 P-3. 장애물은 2단계 자리 그대로 셋.
- 판 앞: pode1 84.7 % 71.1 °C(throttled 0x80000 = 부팅 뒤 온도 상한에 닿은 적 있음, 지금 깎임 아님), pode2 65.9 % 59.4 °C, pode3 90.4 % 60.8 °C. 세 대 IDLE(pode1 시작 자리 score 0.98 at P-2), `move_plan` 알리는 쪽 1 · 1 · 1, bag costmap 구독 4 · 4 · 4줄.

## 결과(12:58:52 관제 시작 ~ 13:05:07 관제 멈춤)

| 시각 | 로봇 | 사건 |
|---|---|---|
| 12:59:32 | pode3 | W 도킹 x −0.1, y −4.4 cm |
| 12:59:54 | pode1 | W 도킹 x 0.6, y −5.6 cm (Q1에서 W 기다린 뒤) |
| 13:00:00 | pode3 | O 도킹 x 4.8, y −0.5 cm |
| 13:00:23 | pode1 | O 도킹 x 3.2, y 1.2 cm (O_X에서 기다린 뒤) |
| 13:00:43 | pode3 | W 도킹 x −0.4, y −3.3 cm |
| 13:01:08 | pode3 | O 도킹 x 4.0, y 0.5 cm |
| 13:01:12 | pode1 | W 도킹 x −0.2, y −2.6 cm |
| 13:01:32 | pode3 | P-2에 섬(RETREAT_DONE) |
| 13:01:36 | pode1 | O 도킹 x 4.8, y 0.9 cm |
| 13:02:00 | pode1 | P-3에 섬 |

- 주문 R-001 ~ R-004 모두 SHIPPED. 도킹 8번 모두 성공, `GOAL_RETRY` · `GOAL_FAILED` · `ROBOT_ISOLATED` 0(`judge3_1214_s3.txt`). 길 비키기 `LOCAL_YIELD` 2번(둘 다 0 s), 도크 줄서기 `DOCK_QUEUED` 4번.
- 주차 중 접촉: 사용자 눈(답 기다림).
- 끝 상태: 세 대 IDLE. 다만 **청소 로봇 pode2는 집(P-1)에 돌아오지 못하고 (1.665, 0.150)에 섰다**(아래).

## 청소 로봇이 집으로 못 돌아옴(관제 결함 후보)

- 청소 13/14줄 끝냄. 장애물 앞 멈춤(`CLEAN_AVOID_STOP`) 6번, 돌아가기 3번, 줄 11은 바퀴 끝 다시 시도에서도 막혀 (1.683, 0.138)까지만 하고 건너뜀(13:01:46). 여기까지는 `CLEAN_AVOID` 설계대로.
- 13:01:58 집으로 가는 다리가 다시 장애물 (1.395, 0.145) 앞에서 멈춤 → 관제가 "출발점까지 Nav2 goal로 이어 간다"(back_nav)로 바꿈. 그 뒤 13:05:07 관제를 멈출 때까지 **아무 명령도 보내지 않았다**(약 3분).
- 원인(기록 재생으로 확인, `replay_stuck.py` → `replay_stuck_1214_s3.txt`): `cleaning.py` `_back_leg`의 back_nav 다리는 지금 자리 (1.665, 0.15)에서 출발점 (0.138, 0.288)까지 곧은 선이고, 그 선 둘레 지점에 P-2 · P-3가 들어간다. 운반 로봇이 P-2 · P-3에 주차해 있어 `_clean_conflict`가 `'P-2 is held by pode3'`로 매번 거절한다. 운반 로봇은 움직이지 않으니 끝나지 않는다. 보통 집 다리(`_home_leg`)는 남이 쥔 지점을 돌아가는 길로 다시 짜지만 back_nav 다리는 그러지 않는다.
- 경고가 없었던 까닭: `CLEAN_STUCK`은 `job.homing`(집 피난)일 때만 낸다. 바퀴를 마치고 돌아가는 길은 `homing=False`라 조용히 섰다.
- 사용자 관찰(13:0x): "건너뛰는 건 좋은데 멈춰 있는 시간이 너무 길다. 5 ~ 10 s면 충분". 실제로는 기다림 타이머가 아니라 끝없는 거절이다. 장애물 앞 멈춤 뒤 다시 보기는 이미 `clean_retry_s` 5 s다. 13:00:15 ~ 13:01:10의 약 55 s 멈춤은 장애물이 아니라 Q1 · Q2를 운반 로봇이 쥐고 있어 줄을 미룬 것(`CLEAN_LINE_WAIT` · `CLEAN_LINE_DEFERRED`)이다.
- 고칠 곳 제안(아직 안 함, 사용자 결정): back_nav 다리도 `_home_leg`처럼 남이 쥔 지점을 돌아가는 길로 다시 짜기, back_nav로 서 있어도 `CLEAN_STUCK` 내기. 오늘 기록을 그대로 시험으로 쓴다.

## 내리기

- 관제 Ctrl+C 뒤 `robots.sh stop`(13:05): 세 대 모두 `joint_state_publisher`가 20 s 넘게 남아 "내리기 실패"로 끝났고, 바로 뒤 `robots.sh status`는 세 대 모두 "launch 돎"이었다(`stop_1214_s3.log`, 키트 결함, 오늘 네 번째). 약 1분 뒤 `pode_ps`는 세 대 "스택 없음"(pode1의 남은 pid 20807은 손으로 내리려 할 때 이미 없었다), 13:10:35 다시 본 `robots.sh status`는 세 대 "launch 없음" · `pode_ps` "스택 없음"(`recheck_after_stop.log`). 다음 판 앞에도 `pode_ps`로 다시 본다.

## 파일

- `env.sh` · `start.sh` · `fleet_run.sh`(띄우기), `judge3.py`(관제 기록 집계, Codex 지적 반영: 도킹 실패를 detail로 셈), `replay_stuck.py`(재생).
- `start_1214_s3.log` · `stop_1214_s3.log` · `fleet_1214_s3.out`(관제 창) · `judge3_1214_s3.txt` · `replay_stuck_1214_s3.txt` · `codex_scripts.log`.
- 관제 기록: `../runs/fleet_1214_s3.jsonl` · `../runs/fleet_params_1214_s3.yaml` · `../runs/run_1214_s3.log`. 로봇 launch 로그 · CPU: `../robot/1214_s3/`. bag 원본은 학원 PC `$A3D/robot/1214_s3_<로봇>`에만.
