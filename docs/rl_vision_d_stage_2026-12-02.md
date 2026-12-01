# RL D단계 (합친 방식) 8판: 설정과 판정 기준 (2026-12-02, 학습 전에 고정)

계획: 「RL + 비전 결합 학습 계획 (2026-12-01)」 3-2(R0 · R2), 4(S+), 5(B단계 갈림길 2), 6(관측 V), 7(판정), 9(예산).
진단: `docs/rl_xcross_diag_2026-12-01.md`. 비전 형식: `docs/rl_vision_detection_format_2026-12-02.md`(이 문서가 바꾸지 않는다).
브랜치 `feat/rl-vision-obs-2026-12-02`.

## 1. 왜 합친 방식인가

사용자 결정(12-01 밤): C단계를 따로 돌리지 않고 계획 5절 B단계 갈림길 2의 합친 방식
{R0, R2} × {V 없음, V 있음} × 학습 seed {1, 2} = 8판으로 간다. 진단은 갈림길 2에 걸리지 않았지만(충돌 직전 1 s
섹터 최솟값 비율 1.000), 그 결론이 "사람이 섹터 최솟값으로는 보이지만 정지 물체와 구별되지 않는다"여서다. R1은 없다.

## 2. 8판 설정

### 2-1. 판

| 판 | 보상 | V | 학습 seed | 시작 체크포인트 (`train.py --init`) |
|---|---|---|---|---|
| `r0_s1`, `r0_s2` | R0 | 없음 | 1, 2 | `n26/t_demo_hist_sym/model_2044.pt` (demohistsym) |
| `r2_s1`, `r2_s2` | R2 | 없음 | 1, 2 | 같음 |
| `r0v_s1`, `r0v_s2` | R0 | 있음 | 1, 2 | `d12/init_demohistsym_vision_<sha12>.pt` = 고정 사본의 코드로 demohistsym에 `widen_checkpoint.py --add_vision` |
| `r2v_s1`, `r2v_s2` | R2 | 있음 | 1, 2 | 같음 |

- 모두 300번 이어 학습, 4096 env, `--init_std 0.3`, `--symmetry aug`. 순서: seed 1의 R0, R2, R0+V, R2+V, 그다음 seed 2를 같은 순서로.
- 학습 폴더 `D:/isaac/runs/store_arena/d12/t_<판>`, 평가 폴더 `d12/e_<판>_<칸>`(칸: `xcross`, `demo1`, `aisle`).
- 학습마다 첫 50번의 value loss(rsl_rl `Mean value loss`)와 성공률(`metrics.csv`)을 `t_<판>/first50.json`에 남기고
  판정 md에 1~10번 · 41~50번 평균을 적는다. 판정에는 쓰지 않는다.

### 2-2. demohistsym `run_config.json`과 달라지는 키

demohistsym(`n26/t_demo_hist_sym/run_config.json`)의 `--set` 16개, `--init_std 0.3`, `--symmetry aug`,
300번, 4096 env를 그대로 쓴다. `--init_std 0.3`은 demohistsym 실행의 값과 같게 두려는 것이다.

| 키 | demohistsym | R0 | R2 | V 있음 (R0+V, R2+V) |
|---|---|---|---|---|
| `seed` | 3 | 1 / 2 | 1 / 2 | 1 / 2 |
| `init` | `n26/init_acd3_hist3.pt` | demohistsym `model_2044.pt` | 같음 | `d12/init_demohistsym_vision_<sha12>.pt` |
| arena `mover_splus_prob` (S+ 섞기, 4절) | 0 | **0.3** | **0.3** | **0.3** |
| task `w_time` | −0.05 | −0.05 | **−0.1** | 보상에 따름 |
| task `w_arrival` | 10 | 10 | **100** | 보상에 따름 |
| task `w_collision` | −10 | −10 | **−100** | 보상에 따름 |
| arena `w_person_collision` (새 키, 0 = 끔) | (없음) 0 | 0 | **−300** | 보상에 따름 |
| arena `person_near_m` / `w_person_near` (새 키) | (없음) 0 / 0 | 0 / 0 | **0.10 / −2.0** | 보상에 따름 |
| task `vision_obs` (새 키) | (없음) 0 | 0 | 0 | **1** |

- 이 밖에 실행마다 당연히 다른 값(`argv`, `started`, `git`, 출력 폴더)과, 새 키가 기본값으로 run_config에 나타나는 것
  (`mover_splus_only` 0, 위 새 키의 기본값)만 다르다. 관측 배치(116칸)는 V 있음에서만 124칸이 된다.
- R2는 계획 3-2 표 그대로다: 사람 충돌만 −300(충돌 순간 가장 가까운 것이 mover이고 그 가운데 사람이 가장 가까움,
  시뮬 참값 클래스. `social_reward.person_hit`), 사람과 몸 간격이 0.10 m 안이면 스텝당 −2.0·max(0, 1 − 간격/0.10)
  (`social_reward.person_terms`). 사람 충돌의 보상 합은 충돌 항 −100에 사람 항 −200을 더해 −300이다.
  기본값에서는 두 항이 없고 보상이 이전과 같다(`test_social_reward.py`).
- action_rate, w_flip, near_wall은 그대로다.

### 2-3. 평가 칸 (4096 env, env마다 에피소드 하나, 평가 seed 7, `play.py`)

| 칸 | `--set` (관측 5개 `prev_action_obs=1 critic_privileged=1 speed_cap_obs=1 lidar_frames=3 lidar_stride_steps=4` 공통) |
|---|---|
| xcross | `speed_cap_range=0.12,0.12 robot_max=0 mover_kinds=person mover_splus_prob=1 mover_splus_only=1` (B단계 진단과 같은 칸) |
| demo1 | `e_demohistsym_demo1`과 같음 (`robot_max=2 robot_min=2 robot_cleaner_prob=1 … obstacle_demo_counts=1,1`) |
| aisle | `e_demohistsym_aisle`과 같음 (`robot_max=0 mover_prob=0 obstacle_demo_share=1 …`) |

- V 있음 정책은 평가에서도 `--set vision_obs=1`로 같은 잡음 모델을 켠다.
- 정확한 인자는 `docs/rl_vision_d_stage_2026-12-02/queue.sh`의 `CELL_*`이다.

### 2-4. 명령

```bash
# 고정 사본 (돌리는 중에 작업 폴더를 고쳐도 판에 영향 없음). 판 메타 d12_meta.json 에 SHA 를 적는다
bash docs/rl_vision_d_stage_2026-12-02/freeze.sh <커밋>      # -> /d/isaac/runs/store_arena/d12/src_<sha12>
bash docs/rl_vision_d_stage_2026-12-02/queue.sh /d/isaac/runs/store_arena/d12/src_<sha12>
```

판 하나의 학습 명령(사본의 `learning/store_arena`에서, Isaac venv python):

```
train.py --out d12/t_<판> --viz none --num_envs 4096 --max_iterations 300 --seed <1|2> --init <시작점> \
  --init_std 0.3 --symmetry aug <demohistsym --set 16개> --set mover_splus_prob=0.3 [R2 6개] [--set vision_obs=1]
play.py --out d12/e_<판>_<칸> --viz none --checkpoint <t_<판>의 마지막 model> --num_envs 4096 --episodes 1 --seed 7 <칸 --set> [--set vision_obs=1]
```

큐는 판마다 무거운 작업 잠금(`C:/Users/pjw/ros2camp/.heavy_run.lock`, 소유자 `rl-d12 <판> …`)을 잡고 학습과 평가 3칸을
마친 뒤 푼다. `.heavy_run.queue/`에 파일이 있거나 잠금이 잡혀 있으면 30 s마다 다시 본다. 끝나면
`d_stage_judge.py judge`가 `d12/judge/d_stage_judge.{json,md}`를 쓴다. 큐는 같은 고정 사본(`src=<SHA>` 기록)에서 끝난 작업만 건너뛴다. 판정 결과로 이 문서를 고치지 않는다.

## 3. 판정 기준 (계획 7절 그대로, 숫자 문턱은 바꾸지 않음)

구현: `learning/store_arena/d_stage_judge.py`(시험 `test_d_stage_judge.py`).

### 3-1. 비교 방법 (계획 7-1)

- `play.py`가 첫 스텝 전에 env마다 첫 에피소드의 초기 장면(경로, 출발 · 목표, 속도 상한, mover 구간 · 양보 거리 · S+ 설정,
  로봇 경로 · 시계 · 우선권, 청소 로봇, 라이다 배율) 해시를 `episodes.npz`의 `env_scene_hash`에 남긴다.
  두 평가의 env 집합과 env마다의 해시가 모두 같으면 에피소드 짝 SE, 하나라도 다르면 독립 표본 SE를 쓴다.
- 비율 지표의 짝 SE = 에피소드별 차이의 표준편차(ddof 1)/√n, 독립 SE = √(var_a/n_a + var_b/n_b).
  w 부호 바뀜(회/분 = 60 × 합 / 주행 시간 합)은 비율이라 에피소드를 다시 뽑는 부트스트랩 SE(2000번, 짝이면 같은 에피소드를
  두 판에서 함께 뽑음. `docs/rl_tracks_2026-11-26/flip_rate.py`와 같은 방식).
- Δ_k = X_k − C_k(같은 학습 seed끼리), T_k = max(2·SE_k, S), S = |C_1 − C_2|(대조 두 판의 같은 지표 · 같은 칸).

### 3-2. 보상 판정 (계획 7-2, R2(V 없음) 대 R0(V 없음))

R2가 아래를 모두 채우면 "통과"이고 고른 보상은 R2, 아니면 R0이다.

1. 두 seed 모두 x_cross 사람 충돌률의 Δ_k < −T_k.
2. 두 seed 모두 demo1 · aisle 성공률의 Δ_k > −T_k.
3. 두 seed 모두 x_cross · demo1 · aisle 시간 초과 비율의 Δ_k < +T_k.
4. 두 seed 모두 w 부호 바뀜(회/분)의 Δ_k < +T_k. 계획에 칸이 적혀 있지 않아 **세 칸 모두**에서 본다(가장 엄격한 읽기).

- x_cross 사람 충돌 = 충돌이고 충돌 순간 가장 가까운 것이 mover인 에피소드(x_cross에는 사람만 있다. B단계 진단과 같은 정의).
- 한 seed만 1번을 채우면 "통과 아님"으로 적는다. 이때에 한해 seed 3을 R0와 R2에 한 판씩 더 돌릴 수 있고, 세 seed 모두
  1~4를 채워야 통과다. 그 밖의 추가 실행은 하지 않는다. (8판 큐에는 없다. 판정 md가 해당 여부를 적는다.)
- R2를 고르면 R2와 R0을 rand · head 칸에서도 평가해 2번과 같은 기준을 본다. 실패하면 고른 것을 취소하고 그 결과를 적는다
  (8판 큐에는 없다).
- 둘 다(여기서는 R2가) 통과하지 못하면 비전 판정은 R0으로 하고, 계획 3-4절(제약 RL)을 사용자와 정한다.

### 3-3. 비전 판정 (계획 7-3)

- Δ_k = (고른 보상 + V)_k − (고른 보상)_k, S는 고른 보상의 V 없음 두 판의 차이로 다시 계산한다.
- 3-2의 1~4를 같은 방식으로 채우면 "비전이 도움이 된다". 아니면 E단계(C++ · Gazebo 연결)를 하지 않는다.
- 고르지 않은 보상의 V 효과(그 보상 + V 대 그 보상)는 참고로만 적고 판정에 쓰지 않는다.

### 3-4. 계획에서 벗어나거나 계획이 정하지 않아 정한 것 (실행 전)

| 무엇 | 정한 것 | 이유 |
|---|---|---|
| T = 0이고 Δ = 0 | 계획의 엄격한 부등호 그대로 둔다: 어느 조건도 채우지 못한다. 판정 md의 메모에 그런 줄을 따로 적는다 | 두 판이 똑같은 값(예: 두 판 모두 시간 초과 0건)이면 SE와 S가 0이라 "나빠지지 않음"(2~4)도 실패한다. 예외를 두면 기준을 느슨하게 하는 것이라 넣지 않았다. **사용자 확인 필요**(이런 줄이 나오면 사용자가 정한다) |
| 4번의 칸 | 세 칸 모두 | 계획이 칸을 정하지 않았다 |
| 사람 충돌의 정의 | 위 3-2 | B단계 진단과 같게 |
| `--init_std` | 0.3 | demohistsym 실행과 같은 값 |
| 평가 기록 | `play.py` 사용(진단 때의 `xcross_run.py` 아님) | 세 칸 모두 같은 도구, 같은 `episodes.npz` 형식. x_cross 칸 설정은 진단과 같다 |

## 4. S+ 학습 섞기

계획 4절: "경로가 틈 옆을 지나는 에피소드의 30 %에 S+를 쓴다". 진단 보고서 7절의 지적: 지금 구현은 d ~ U(0.4, 1.0)을
뽑은 뒤 `s_gap ≥ d`일 때만 켜서, 틈 앞 경로가 1 m보다 짧은 경로에서는 실제 비율이 설정보다 낮고 d가 잘렸다.

정한 것(`mover_spec.splus_mix`, 학습 섞기 경로만 바뀜. x_cross 칸은 그대로):

- **쓸 수 있는 에피소드** = 경로가 틈 옆 통로를 지나는 S+ 자리가 있고(`splus_routes`의 ok, 사람 mover 켜짐) 틈 앞 경로
  `s_gap`이 0.4 m 이상. 이 가운데 **정확히 30 %**(`u < 0.3`)를 켠다.
- d ~ U(0.4, min(1.0, s_gap)). 틈 앞 경로가 1 m 이상이면 계획의 U(0.4, 1.0) 그대로이고, 0.4~1.0 m인 경로에서만 위쪽이
  그 경로 길이로 줄어든다(그 경로에서 1 m 전에 출발시키는 것은 불가능하므로).
- `s_gap` < 0.4 m인 S+ 자리 경로는 켜지 않는다(로봇이 출발 직후 틈 옆이라 "0.4~1.0 m 남았을 때 건너기 시작"을 만들 수 없음).
- 학습 집계: `run.json`의 `splus_counts` = [S+ 자리 있는 리셋, 쓸 수 있는 리셋, 켠 리셋, 모든 리셋].
  평가 `eval.json`의 `splus_rate`(센 에피소드 가운데 S+ 비율)와 `splus_counts`.
- 8판 모두 같은 설정이다.

64 env 작은 판으로 잰 실제 비율: 5절.

## 5. 스모크와 실측 (8판 전)

고정 사본 `d12/src_ec42f7445619`(커밋 ec42f744)에서 `smoke.sh`로 돌렸다(결과 `d12/smoke_b/`, 12-01 23:43~23:5x, 무거운 작업 잠금을 잡고 풂).

- 네 설정(R0, R2, R0+V, R2+V)을 64 env · 3번 학습 + 64 env x_cross 평가: 모두 exit 0. 학습 37~40 s, 평가 54~61 s.
  첫 50번 기록(`first50.json`)과 판정 md("평가가 다 없어 판정하지 않았다")까지 끝까지 돌았다.
- V 켬/끔 초기 장면 해시: x_cross `R0 == R0+V`, `R2 == R2+V`, `R0 == R2` 모두 64 env 전부 같음. 학습 장면(로봇 · 청소 로봇 ·
  카트 · 상자 · 인계 출발 포함) 64 env 평가에서도 V 끈 판과 켠 판의 해시가 같음.
- V가 실제로 채워짐: 학습 장면 V 켠 평가의 앞 200스텝 관측에서 `vision_has` = 1인 비율 38.5 %, 칸 평균
  [0.385, 0.095, 0.199, 0.092, 0.093, 0.002, 0.368, 0.225].
- **S+ 실제 비율**(학습 장면, 64 env, env마다 에피소드 10개, 리셋 집계 `splus_counts`):
  V 끈 판 리셋 1226번 가운데 S+ 자리 있음 648(52.9 %), 쓸 수 있음 648(`s_gap` < 0.4 m인 것 없음), 켬 205 =
  쓸 수 있는 것의 **31.6 %**, 모든 리셋의 16.7 %. V 켠 판 178/569 = 31.3 %. 센 에피소드 640개 가운데 S+는 16.7 %, 16.4 %.
  학습 스모크(64 env · 3번)의 `run.json`도 13/40 ~ 13/41.
- 64 env 스모크라 V가 4096 env 학습 시간을 얼마나 늘리는지는 재지 못했다.

## 6. 비전 관측 V (계획 6-2 · 6-3 · 6-4, 형식 문서 3 · 4절)

- 블록 `vision`, 칸 `vision_has, vision_person, vision_cart, vision_robot, vision_dist, vision_sin, vision_cos, vision_age`,
  intent 뒤 · critic 특권 관측 앞(`task_spec.vision_block`, `obs_names`). 거울에서는 `vision_sin`만 부호를 바꾼다.
  공통 사례 `pode/pode_rl_controller/test/fixtures/vision/vision_cases.json` 6개를 Python이 그대로 낸다(`test_vision_block.py`).
- 잡음 모델(`learning/store_arena/vision_sim.py`, 시험 `test_vision_sim.py`):
  - 후보 물체: 사람(원기둥, person), 카트 mover(cart), 스크립트 로봇(amr_pode), 경로의 정적 상자(cart). 벽 · 진열대는 목표가 아니다.
  - 거리 = base_link 원점에서 가장 가까운 표면 점까지, 방위 = 그 점의 방향(왼쪽 +).
  - 보임 = 화각 안(env마다 ±U(29, 31)°) · 거리 0.15~1.5 m · 가림 없음(라이다 중심에서 그 점 방향의 레이가 그 점까지
    거리보다 0.05 m 넘게 짧으면 가림. 실제 Isaac 라이다 거리 사용).
  - 촬영: env마다 10~15 Hz, 제어 스텝(20 Hz)에서 위상 누적으로 찍는다. 지연: env마다 U(0.1, 0.4) s를 가장 가까운 제어
    스텝 수(2~8)로 반올림해 늦게 받는다. 받은 프레임은 env마다 U(5, 30) %로 놓친다(탐지 없음, 붙잡은 목표 유지, 나이만 늚).
  - 받은 프레임에 보이는 물체가 없으면 목표를 버린다(형식 문서의 NONE). 있으면 가장 가까운 것을 고르되, 붙잡은 목표가 그
    프레임에서 보이고 새 것이 0.07 m 넘게 가깝지 않으면 붙잡은 목표를 유지한다(거리 비교는 참값).
  - 오분류는 프레임마다: 사람 → 카트, 카트 → 사람 env마다 U(5, 15) %, 로봇 → 카트, 카트 → 로봇 5 %.
    잡음: 방위 σ 2°, 거리 σ 0.01 m. 나이 = 지금 − 촬영 시각(지연 포함). 나이 > 0.5 s면 8칸 모두 0.
  - 난수는 자기 생성기(시드 = env 시드 + 7919)만 쓴다. 전역 난수열을 건드리지 않음을 시험했고(`test_the_model_does_not_touch_the_global_random_stream`),
    V를 켠 평가와 끈 평가의 초기 장면 해시가 같은지는 스모크에서 Isaac으로 확인한다(5절).
- widen: `widen_checkpoint.py --add_vision`이 V 8칸을 actor 관측 끝 · critic 특권 관측 앞에 첫 층 가중치 0, 정규화
  평균 0 · 분산 1로 끼운다. demohistsym에 끼운 것이 V 입력과 무관하게 같은 행동을 낸다(`test_widen_checkpoint.py`).

## 7. 예산

11-27 기록: demohistsym 300번 학습 2258 s, 평가 demo1 403 s, aisle 168 s, x_cross(진단) 211 s.
판 하나 ≈ 38 + 13분 ≈ 51분, 판 사이 60 s. 8판 ≈ 7시간(V 있음은 관측 계산이 조금 늘어 더 걸릴 수 있다. 스모크로 본 것은 5절).

## 8. C++ 플러그인과 합침 (12-02 새벽, 8판 학습과 따로)

8판은 고정 사본 `ec42f744`에서 돈다. 아래 합침은 그 뒤의 커밋이라 판에 영향이 없다.

- C++ 트랙(`feat/rl-vision-cpp-2026-12-02`, `e4447311` · `1796c352` · `41065881`)을 합쳤다(`4b033bdc`). 플러그인이 정책 명세의 `vision` 블록을 받아 `vision_msgs/Detection3DArray`를 구독하고, 형식 문서 3 · 4절 규칙으로 V 8칸을 만든다. vision 블록이 없는 정책은 구독하지 않고 동작이 같다.
- 형식 문서 고침(`99a7297d`, 합침 `65068283`): 기준 좌표계는 namespace 접두어 없는 `base_footprint`, 놓침에는 `NONE`을 내지 않음, `receipt` 방식의 받은 시각은 붙잡은 `TARGET`을 받은 시각. 플러그인 `vision_frame` 기본값도 `base_footprint`로 맞췄다(`69b8d716`).
- 합침 검토(Codex)에서 나온 지적 하나를 고쳤다(`8ae57733`): 플러그인이 명세의 `vision` 항목(dim, names, kinds, dist_scale_m, max_age_s)을 읽지 않아, 학습 쪽 규칙이 바뀌어도 옛 상수로 다른 8칸을 만들 수 있었다. 이제 항목이 없거나 값이 다르면 로드를 거부한다. 거부 사례 6개를 먼저 넣어 실패를 봤다. 재검토 지적(NaN이 비교를 통과함)도 사례 둘을 먼저 넣고 고쳤다(`6747d49e`).
- 합친 트리 확인(WSL 새 빌드 `~/gg_build/verify_rlv_1202`): 빌드 7 패키지, `pode_rl_controller` 시험 182개 실패 0(정책 10개의 parity, `store_arena_vision_widened` parity 9개 포함), `tools/test/test_policy_files.py` 4 통과 · 1 건너뜀(onnx 모듈 없음, 원래부터), learning pytest 496 통과 · 11 건너뜀.
- 남은 것
  - 비전이 없는 정책만 써도 `pode_rl_controller`를 빌드하려면 `vision_msgs`가 있어야 한다. 실물 Pi에 `ros-jazzy-vision-msgs`가 있는지 확인하지 않았다. RL 실물 배포는 보류 중이라 배포를 정할 때 확인한다.
  - Isaac의 거리 · 방위 기준점은 `base_link` 원점이고, 형식 문서와 플러그인은 `base_footprint`다. [추측] 보통 `base_footprint`는 `base_link`를 바닥에 내린 것이라 xy가 같다. 핑키 URDF로 확인하지 않았다.
  - 플러그인을 실제 Nav2에서 띄워 비전 토픽을 읽는 것은 아직 보지 않았다(E단계, D단계 판정이 "도움이 된다"일 때만).
