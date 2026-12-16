# 12-14 3r단계: 세 대 다시 판(청소 집 다리 스위치 켬), `1214_s3r`

- 14:43 시작(`start_1214_s3r.log`), 관제 오버레이 `install_route`(청소 집 다리 스위치 `clean_route_legs` 켬, `cdc4fcb0`), 로봇 C `8e95427a`.
- 결과: pode3가 O를 나와 꺾을 때 서쪽 벽에 닿고 멈췄다. 청소 로봇은 줄을 도는 중이라 집 다리는 보지 못했다.
- 원인은 라이다 가림일 가능성이 크다(5단계 첫 시도와 같은 bag 모양, 이 판의 이물질은 확인하지 못함). 판 뒤에 이 폴더에서 한 길 · 도킹 치우침 분석(`wall_scan*.txt`, `amcl_vs_odom_legs.txt`, `pode3_wall_bag.txt`)은 이 원인을 보지 못했다. 근거는 `../step5/scan_block.txt` · `../step5/o_exit_compare.txt`와 위 폴더 README의 3r단계 절.
- `turn_compare.txt`: 3단계 네 번과 이 판의 O 출발 최소 x 비교(이 판 state 0.035 m, AMCL 0.011 m).
- `maps/`: 이 판에 쓴 지도(O 출발 2 cm 고침 전).
- `stop_1214_s3r.log`: rc 1. pode1 · pode2에서 `joint_state_pub`이 남고 다시 내리기도 "old pid file?"로 실패했다.
- `codex_*.log`: 판 전 기준 · 스크립트 · 벽 분석에 대한 Codex 검토 원문.
