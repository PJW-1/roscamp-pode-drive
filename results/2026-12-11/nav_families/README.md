# 네 controller 계열 비교: RPP · DWB · MPPI A3g · RL (Gazebo, 0.12 m/s)

> 시연 결정에 안 쓰는 기록이다. 재는 것과 규칙은 판 전에 커밋한 `criteria.md`에 있다.

## 포트폴리오용 다섯 줄 요약

(판 뒤에 채운다)

1. 
2. 
3. 
4. 
5. 

## 조건

- 판을 돈 커밋: (판 뒤, `<OUT>/commit.txt`에서 옮겨 적음). 기준은 `feat/narrow-gap-costmap-2026-12-11` 0daa81e52 위의 `exp/nav-families-2026-12-11`.
- 시나리오 a_hall · e_corridor · d_robot · c_moving(O_IN → M_E)과 q2e3(Q2 → E-3), 시나리오마다 controller마다 6판, 속도 상한 0.12 m/s.
- controller: RPP `FollowPathGoal`, DWB `FollowPathDWB`, MPPI A3g `FollowPathMPPI_G_settle_A3_e_f_g`, RL `FollowPathRL`, RL+shim `FollowPathRLShim`
  (설정 `sim/fleet_gz_sim/nav_overrides/nav_families.yaml`).
- 판 시각 · 칸(도메인 88/89) · 다시 돈 칸: (판 뒤)

## DWB 확인(판 전)

- 헤드리스 확인(`headless_check.sh`, Gazebo 없이 controller_server 하나를 configure까지): 2026-12-11 19:26(로그 시각), 다섯 controller가 모두 만들어지고
  `inactive [2]`로 넘어갔다. DWB critic 일곱이 `Using critic ... / Critic plugin initialized`로 모두 올라왔다. A3g 사슬(RotationShim →
  TimingShim → DelayCompShim → MPPI)과 RL 정책 store_arena_4b(max linear vel 0.12)도 올라왔다. 고친 것 없음(한 번 고칠 몫은 쓰지 않았다).
- 확인하지 않은 것: activate와 실제 주행(costmap TF가 없어서). 주행은 Gazebo 판에서 처음 본다.
- DWB 예시 값 가운데 `trans_stopped_velocity` 0.25와 `xy_goal_tolerance` 0.25는 우리 최고 속도 0.12와 goal checker 0.05보다 크지만 Nav2 예시 그대로 두었다
  (goal 판정은 controller_server의 goal checker가 한다).

## 표

(판 뒤, `main/table.md` · `q2e3/table.md`의 본 표를 옮긴다. 양식은 `criteria.md` 4절)

## 한 쪽 정리: 계열별 장단점

(판 뒤. 각 줄에 [확인](표 · 로그로 본 것) / [추측](까닭을 짐작한 것)을 붙인다)

### RPP
### DWB
### MPPI A3g
### RL / RL+shim

## 파일

- `criteria.md`: 판 전 기준과 표 양식, 실행 명령, 시간 어림
- `run_families.sh`: 판 실행(시나리오마다 heavy_slot.sh 칸 하나)
- `headless_check.sh`: Gazebo 없는 controller_server configure 확인
- `main/`, `q2e3/`: (판 뒤) `report.py` 결과
