# 네 controller 계열 비교: RPP · DWB · MPPI A3g · RL (Gazebo, 0.12 m/s)

> 시연 결정에 안 쓰는 기록이다. 재는 것과 규칙은 판 전에 커밋한 `criteria.md`에 있다.

## 포트폴리오용 다섯 줄 요약

(판 뒤에 채운다)

1. 
2. 
3. 
4. 
5. 

## 판을 돌리지 않은 까닭 (12-11 20시, 창 3)

- 판 전 준비는 Codex 검토 네 번(19:3x ~ 20:00)과 고침 세 번(f3869ce56 · 47bc428ac · 1c337b0f2)을 거쳤다. 넷째 검토(`~/codex-review.md` "[2026-12-11 20:00] 네 계열 비교 셋째 고침")에서도 결함이 나왔다. 전역 규칙(같은 변경에 고침 · 검토 세 번 뒤에도 동작을 깨는 결함을 확인하면 고치기를 멈추고 사용자에게 묻는다)에 따라 고치기를 멈추고 판을 돌리지 않았다.
- 창 3이 확인한 넷째 검토 결함(동작을 깨는 것):
  - 판이 중간에 죽어 앞 세 판만 남아도 그 기록으로 controller를 영구히 빼거나 전체를 멈춘다(`run_families.sh` 조기 종료 판단).
  - 잘린 판 기록(JSON) 하나가 있으면 조기 종료 판단이 조용히 빠진다(`same_fail`의 끝 코드를 보지 않음).
  - `FAM_CONTROLLERS`의 controller가 모두 빠지면 빈 목록이 `run_bench.sh`로 가서 설정 파일의 기본 controller가 다시 돈다.
  - `flock` 명령 자체의 오류를 "다른 실행이 잡음"으로 보고 시나리오를 건너뛴다.
- 두 실행 사이의 결정 공유 경쟁 · 공유 파일 쓰기 실패 지적은 두 실행을 동시에 돌릴 때만 생긴다. 12-11 19:58에 두 번째 Gazebo 칸을 닫았으므로(좁은 틈 costmap 결과 README "두 번째 Gazebo 칸 시험"), 판을 돌린다면 실행 하나를 칸 1(`HEAVY_SLOT_ONLY=1`)에서 시나리오 다섯을 차례로 돌린다(약 112분, `criteria.md` 시간 어림).
- 사용자가 정할 것:
  1. 위 결함을 고쳐 다시 검토할지, 조기 종료 규칙을 빼고(controller마다 6판을 모두 돌림) 단순하게 돌릴지, 비교를 접을지.
  2. `criteria.md`의 "같은 실패 두 번" 규칙 해석: 도구 · 칸 프로세스 실패에만 쓰고 controller 판의 TIMEOUT · ABORTED는 재는 자료로 본다(창 3 해석). 이 해석이 맞는지.

### 사용자 결정(12-11 21:50)과 바뀐 판 전 기준

- 결정: 조기 종료 규칙을 빼고 controller마다 6판을 다 돈다. "같은 실패 두 번" 해석은 맞다(도구 · 칸 프로세스 실패에만, TIMEOUT · ABORTED는 재는 자료).
  단, 한 controller가 판 시작 뒤 10 s 안에 움직이지 않고 끝나는 판이 두 번 이어지면 설정 문제로 보고 그 controller만 멈추고 보고한다.
- 바뀐 기준은 `criteria.md` 3절 · 5절 · 6절(판 전에 커밋). "움직이지 않고 끝남" = 판 기록의 `t_end − t_start < 10` sim 초이면서 `truth` 첫 점에서 0.05 m 미만.
  판단은 시나리오가 끝난 뒤 하고(시나리오 안에서는 끊지 않음), 기록이 잘렸거나 모자라면 판단하지 않고 적는다.
- 12-11 22:00 결정(세 창 공통): 같은 실패 두 번이면 멈추되, 원인이 도구 결함으로 확정되고 고침이 판정 기준 · 제품 코드를 건드리지 않으면 고친 뒤 한 번 다시 돌 수 있다(`criteria.md` 3절, 다시 돌기는 손으로).
- 실행은 하나, 칸 1에서 시나리오 다섯을 차례로(약 112분, 최악 약 155 ~ 200분). `run_families.sh`도 이 기준대로 고쳤다(넷째 검토 결함 넷이 새 코드에 없게, `tools/test/test_run_families.py`).
- 판 전 Codex 검토 뒤 고침(12-11): 다시 부를 때 `stopped.txt`를 읽어 뺌, 이번 실행의 표지(`.started`)가 있을 때만 판단, 칸 실패는 같은 종류(단계 + 끝 코드)가 두 번일 때만 멈춤,
  `run_bench.sh` 안의 Nav2 기동 두 번 실패는 바로 멈춤, 칸 1 잠금의 경로와 실제로 잡혔는지 확인(`criteria.md` 3절).
- 판 전 검토 뒤 고침, 둘째(12-11 짧은 재검토): 같은 OUT에 실행 하나(`<OUT>/run.lock`, 차 있으면 끝 코드 3), 시나리오 잠금 · 경합 건너뜀 없앰,
  겹친 시나리오 거부, 표지에 RUN_ID · 시나리오 · 차례, 칸 1은 실행기가 직접 `flock`으로 잡음(heavy_slot.sh 안 거침), Nav2 로그 · 끊어진 `stopped.txt` 링크를 못 읽으면 멈춤.

## 조건

- 판을 돈 커밋: (판 뒤, `<OUT>/commit.txt`에서 옮겨 적음). 기준은 `feat/narrow-gap-costmap-2026-12-11` 0daa81e52 위의 `exp/nav-families-2026-12-11`.
- 시나리오 a_hall · e_corridor · d_robot · c_moving(O_IN → M_E)과 q2e3(Q2 → E-3), 시나리오마다 controller마다 6판, 속도 상한 0.12 m/s.
- controller: RPP `FollowPathGoal`, DWB `FollowPathDWB`, MPPI A3g `FollowPathMPPI_G_settle_A3_e_f_g`, RL `FollowPathRL`, RL+shim `FollowPathRLShim`
  (설정 `sim/fleet_gz_sim/nav_overrides/nav_families.yaml`).
- 판 시각 · 칸(칸 1, 도메인 88) · 다시 돈 칸 · 건너뛴 칸 · 판단 못 한 칸: (판 뒤, `<OUT>/runs.txt`에서)
- 움직이지 않고 끝난 판 두 번으로 멈춘 controller(`<OUT>/stopped.txt`): (판 뒤, 파일 내용 그대로.
  규칙은 `criteria.md` 3절에 판 전에 정함. 조기 종료 규칙은 12-11 21:50 사용자 결정으로 뺐다)

## DWB 확인(판 전)

- 헤드리스 확인(`headless_check.sh`, Gazebo 없이 controller_server 하나를 configure까지): 2026-12-11 19:26(로그 시각), 다섯 controller가 모두 만들어지고
  `inactive [2]`로 넘어갔다. DWB critic 일곱이 `Using critic ... / Critic plugin initialized`로 모두 올라왔다. A3g 사슬(RotationShim →
  TimingShim → DelayCompShim → MPPI)과 RL 정책 store_arena_4b(max linear vel 0.12)도 올라왔다. 헤드리스 확인에서는 문제가 나오지 않았다.
- 한 번 고침(판 전, 커밋 4c5e37a8b 뒤): Codex 검토가 Nav2 예시 값 `xy_goal_tolerance` 0.25 · `trans_stopped_velocity` 0.25를 짚었다.
  RotateToGoal critic은 goal에서 xy_goal_tolerance 안에 들고 속도가 trans_stopped_velocity 이하면 그 뒤로 직진 궤적을 거부하는데,
  우리 최고 속도 0.12는 늘 0.25 아래라 goal 0.25 m 앞에서 제자리 회전만 하고 goal checker 0.05 m 안에 못 들 수 있다
  [추측: Nav2 jazzy rotate_to_goal.cpp 동작을 근거로 한 판단이고, 주행으로는 확인하지 않았다. 이 PC에는 소스가 없어 Codex가 인용한 원문을 대조하지 못했다].
  두 값을 0.05(goal checker `general_goal_checker.xy_goal_tolerance`, RPP `min_approach_linear_velocity`)로 바꿨다.
  나머지 critic 값과 한계는 그대로다. 이것으로 DWB 고침 몫(한 번)을 다 썼다.
- 확인하지 않은 것: activate와 실제 주행(costmap TF가 없어서). 주행은 Gazebo 판에서 처음 본다.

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
- `run_families.sh`: 판 실행(OUT마다 실행 하나, 시나리오마다 칸 1을 스스로 잡음)
- `headless_check.sh`: Gazebo 없는 controller_server configure 확인
- `main/`(네 시나리오 합친 표), `main/<시나리오>/`(시나리오별, 주기 놓침 포함), `q2e3/`: (판 뒤) `report.py` 결과
