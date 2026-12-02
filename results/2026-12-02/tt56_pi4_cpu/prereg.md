# TT-56 Pi 4 pode_fsm CPU (pode2, 2026-12-02) — 측정 전에 적음

- 비교: p12 = 지금 키트(b5b952df, pode_fsm은 main c9a33ecd와 같음) 대 nop12 = main에서 P1 · P2(42099c50)만 되돌린 판
  (`exp/tt56-no-p12-2026-12-02` f5dc2d16, TT-54 is_active · 배터리 Float32는 그대로).
- 주행은 pode_fsm을 거친다(fsm_laps.py: 관제 heartbeat 5 Hz 흉내 + /pode2/move_to nav_goal → pode_fsm MOVING → Nav2 navigate_to_pose, RPP). Nav2 goal을 바로 보내면 pode_fsm이 IDLE이라 P1이 줄이는 피드백 처리가 생기지 않는다.
- 순서: p12 → nop12 → p12(시간이 되면). 모두 RPP(MPPI=0), bag 켬, 판마다 정지 60 s(STILL_S=60) 뒤 O_OUT ↔ E-3 2바퀴(LAPS=2).
- 첫 판은 P-1 북쪽에서, 다음 판은 앞 판이 끝난 E-3(0.64, 0.24, −0.690)에서 출발(첫 구간만 다름).
- 값: cpu_log 1 s 간격 pode_fsm_node 프로세스 CPU(한 코어 기준 %)의 평균과 p50, 창은
  정지 = "정지 시작" + 5 s ~ "정지 끝", 주행 = 첫 구간 시작 ~ 마지막 구간 끝(legs 시각). 보드 CPU, Nav2 컨테이너, 온도 · 쓰로틀도 적는다.
  pidstat -u 1로 녹화기(ros2 bag record) 몫. launch 로그의 "Control loop missed" 개수.
- 판정은 하지 않고 숫자를 적는다(PC −23 %를 Pi 4로 옮기지 않는다). p12 두 판의 차이를 판 사이 흔들림의 참고로 함께 적는다.
- 판 수가 판정에 모자란다는 것(조건마다 1~2판)을 결과에 적는다.
