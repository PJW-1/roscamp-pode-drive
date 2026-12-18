# 팀 dev 1차 통합 시험 실행 순서 (12-18, dev c506538e7)

순서: **비상정지 노드(팀원 PC) → 로봇 → 관제.** 비상정지 노드가 없거나 정지 중이면 `robots.sh start`가 아무 로봇도 켜지 않는다.

1. 디스커버리 서버: 이 PC의 "통합시험 1218" 탭(192.168.2.252:11811). 모든 PC가 `FLEET_DS=192.168.2.252:11811 source tools/net/net_ds.sh`를 쓴다.
2. 비상정지 노드(팀원 PC): `ros2 run estop estop_node`. 처음 켜면 정지(BOOT)로 시작하므로 해제까지 한다.
3. DB · 브리지 · 진짜 central(팀원 PC), 팔(팀원 PC).
4. `./check.sh`: 서버, 노드, central, 비상정지, 팔 상태를 읽기만 한다.
5. 카메라(로봇마다 터미널 둘): `./camera.sh rx podeN`, `./camera.sh tx podeN`
6. 로봇: `./robots.sh md5` → `./robots.sh start <TAG>` (pode2 P-1, pode1 P-2, pode3 P-3)
7. 관제: `TAG=<TAG> ./fleet.sh` (로봇과 같은 TAG. 시작 전에 모니터링 세션에 TAG를 알린다)
8. 끝: 관제 Ctrl+C → `./robots.sh stop` → `./robots.sh status` → `./camera.sh off podeN`. 모니터링 세션에 끝났다고 알리고, 복사가 끝날 때까지 로봇 기록을 지우지 않는다.

정지와 배포도 꼭 이 폴더의 `robots.sh`로 한다. 팀 키트를 바로 부르면 로봇 홈의 다른 묶음으로 간다.
로봇 폴더는 세 대 모두 `~/ifp_it1218`이다. `ESTOP_REQUIRED=1`과 서버 주소는 `bin/ssh`가 넘긴다.
