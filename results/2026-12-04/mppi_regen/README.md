# 결과: MPPI 잡음 다시 뽑기(`regenerate_noises`) Gazebo 칸 (2026-12-04 저녁, 학원 PC)

기준: `docs/mppi_regen_criteria_2026-12-04.md`. 판을 돌리기 전에 커밋했다(`6d211334`). 본 칸 전에는 실행 고침과 Codex 지적 반영(`18c76f60`)을, 첫 칸이 도는 중에는 재검토 반영(`1f649b6b`)을 커밋했다(기준 10절). 결과를 본 뒤에는 기준 · 칸 · 판 수 · 문턱을 바꾸지 않았다.
지시: 12-04 저녁 계획 2번(계획 세션 → ros2camp-f8 전달). 맡은 세션: ros2camp-53.

## 0. 요약

### 0.1 판정: 둘 다 **통과** (기준 4절)

| 대상 (비교) | 1 띠 안 멈춤 0 | 2 띠 밖 멈춤 X ≤ Y | 3 성공 20/20 | 4 접촉 0 | 5 지나침 X − Y ≤ 2 SE | 판정 |
|---|---|---|---|---|---|---|
| `G_regen` (`G`) | 채움 (0) | 채움 (0 대 0) | 채움 | 채움 | 채움 (`oe3` 14.5 대 13.7°, 차이 0.8, 2 SE 7.3 · `e3_box` 14.1 대 17.3°, 차이 −3.2, 2 SE 7.6) | **통과** |
| `G_settle_v3_regen` (`G_settle_v3`) | 채움 (0) | 채움 (0 대 1) | 채움 | 채움 | 채움 (`oe3` 6.1 대 5.1°, 차이 1.0, 2 SE 3.3 · `e3_box` 9.4 대 8.0°, 차이 1.4, 2 SE 5.7) | **통과** |

### 0.2 이 통과를 읽는 법

- **[확정] regen 없는 쪽도 띠 안 멈춤이 0이었다.** `G` · `G_settle_v3`는 각각 40구간(두 장면 × 두 방향 × 10판)을 돌았고, 10 s 멈춤은 `G_settle_v3` 한 구간뿐이었다. 그 구간도 goal 앞 0.041 m라서 띠(0.05 ~ 0.25 m) 밖이다(3절).
- 그래서 **이 판은 "regen이 E-3 목표 앞 멈춤을 없앤다"를 보여 주지 못한다.** 같은 조건의 비교 쪽에서 멈춤이 재현되지 않았기 때문이다. 이 판이 보여 준 것은 두 가지다.
  - regen 쪽 80구간(두 controller × 40)에서 띠 안 멈춤 · 실패 · 접촉이 하나도 없었다.
  - 이 표본에서 regen 쪽이 기준 2 ~ 5번(띠 밖 멈춤은 두 장면 합으로 비교 쪽 이하, 성공 · 접촉, 지나침 평균 차이 2 SE 안)을 채웠다. "늘지 않았다"는 뜻은 아니다. 지나침 평균은 regen 쪽이 `oe3`에서 0.8° · 1.0°, `e3_box` 정착 비교에서 1.4° 컸고, `e3_box` `G` 비교에서만 3.2° 작았다. 차이는 모두 2 SE 안이다.
- 정착 v3 칸(학원 PC, controller 목록 RPP · `G` · `G_settle_v3`)에서는 같은 두 controller가 80구간에서 띠 안 멈춤 3번을 냈다(goal 앞 0.069 · 0.101 · 0.189 m, `README_v3.md` 0.3절). 이 판 A 칸은 같은 두 controller를 RPP 없이 돌렸고 띠 안 멈춤이 0이었다. 구간마다 멈춤 확률이 3/80으로 같고 구간끼리 독립이라고 놓으면, 80구간에서 0이 나올 확률은 약 5 %다. 같은 칸의 구간은 잡음 순서와 실행 이력을 공유하므로 이 가정은 맞지 않을 수 있고, 이 5 %는 대략의 크기로만 읽어야 한다. 그래서 잡음 뽑기 순서가 달라져서 멈춤이 사라졌을 수 있다(4절) [추측]. 우연일 가능성도 남는다.
- 통과는 "실물용 합격"이 아니다(기준 4절). 실물 후보로 올릴지는 사용자가 정한다(6절).

### 0.3 그 밖의 숫자 (판정 밖)

- **controller_server CPU(학원 PC):** regen 쪽이 장면 · controller마다 −0.1 ~ +0.6 %p 차이였다(`G` 9.3 → 9.2 % · 8.5 → 9.0 %, `G_settle_v3` 9.4 → 9.5 % · 8.6 → 9.2 %). 칸별 값은 A 8.4 ~ 10.3 %, B 9.1 ~ 9.5 %이고 범위가 겹친다. Pi 4 값은 재지 않았다.
- **compute p50 · p95:** 넷 모두 1.25 ~ 1.32 ms · 1.66 ~ 1.94 ms이고 50 ms를 넘은 주기는 없다.
- **잡음 엔진 [확정]:** Nav2 1.3.13 MPPI는 씨앗을 주지 않는다. 그래서 xtensor 기본 엔진(`std::mt19937`)이 고정 씨앗 5489로 시작하고, controller_server 프로세스마다 같은 수열을 뽑는다(4.1절).
- **판 번호 반복 [확정, 기록]:** [다] G_fwd 칸 둘(controller 목록 같음)에서 `G`가 두 칸 모두 to_oout 3 · 8번 판에서 섰다(4.2절). "같은 판 번호 = 같은 잡음"이라는 설명과 어긋나지 않는다 [추측].

## 1. 판 조건과 유효성

- 브랜치 `exp/mppi-regen-2026-12-04`(바탕 `origin/exp/mppi-settle-v3-2026-12-04` `48163b4e`). 플러그인 코드는 정착 v3 판정 코드와 같다. 이 브랜치가 더한 것은 설정 파일(`sim/fleet_gz_sim/nav_overrides/mppi_regen.yaml`, `tools/nav_bench/mppi_tune.py` 후보 `regen`), 문서, 스크립트, 그리고 `tools/nav_bench/run_bench.sh`의 bag 닫기 순서뿐이다.
- 빌드 `~/gg_build/regen-1204/install`(이 브랜치). 도메인 79, headless, 잠금 `~/ros2camp/.heavy_run.lock`. 칸 사이 75 s를 쉬었다.
- 칸: 연기 판 `RG_smoke_B`(18:55, B 설정 한 판) → `RG_oe3_A1 · B1 · B2 · A2`(19:00 ~ 19:28) → `RG_e3box_A1 · B1 · B2 · A2`(19:30 ~ 20:00). 칸마다 5판, controller 둘이 ABBA로 번갈아 돈다.
  - A 칸: `mppi_settle.yaml`(`G` · `G_settle_v3`, `regenerate_noises` False). B 칸: `mppi_regen.yaml`(`G_regen` · `G_settle_v3_regen`, True). 두 파일의 controller 블록은 `regenerate_noises` 한 줄만 다르다(`tools/test/test_mppi_tune.py`).
- **유효 조건(기준 5절) [확정]:** 8칸 모두 참이다(`sim/summary.md` "칸 유효 조건"). 칸마다 `params.txt`에서 controller_server가 답한 `regenerate_noises`는 A 칸 False 둘, B 칸 True 둘이었다(`sim/cells/*/params.txt`).
- **실시간 비:** 160구간 모두 0.9 이상이었다(최저 0.901, `RG_oe3_A2` `G_settle_v3` 4번 판 to_e3). 버린 판과 보충 칸은 없고, 빠진 구간도 없다.
- **progress 실패:** 8칸의 launch 로그에 "Failed to make progress" 줄이 0개다 [확정]. 그래서 progress 실패로 더해진 reset은 없다. optimizer fallback으로 더해진 reset은 로그로 세지 못하므로, A 칸 넷의 reset이 작업 끝뿐이었는지는 확정하지 못한다.
- **bag:** 8칸 모두 칸 끝에 bag 기록기가 INT 뒤 30 s 안에 닫히지 않아 kill -9로 끝났고, 실행 스크립트가 `ros2 bag reindex`로 metadata를 다시 만들었다(`<칸>/bag_reindex.txt`). 칸마다 bag의 마지막 메시지 시각(sim)이 마지막 구간 끝보다 24 ~ 35 s 뒤였다 [확정, `sim/bag_cover.txt`]. 이 확인은 bag 전체의 끝 시각만 본다. 토픽마다 끝까지 들어 있는지, 중간에 빠진 메시지가 없는지는 보지 않았다. 판정에 쓴 성공 · 접촉 · 멈춤 · 시간은 bench 구간 기록(`legs/*.json`)에서 나온다. bag은 넘김 지나침 계산과 유효 조건 도구(`g_valid.py`: odom 시각 간격, 예측 · compute_ms 토픽 수)에 쓰인다.
  - 연기 판 bag만 마지막 구간 끝보다 1.9 s 앞에서 끝났다(`SHORT`). 고치기 전 run_bench가 10 s 만에 kill -9를 보낸 판이다. 연기 판은 판정에 쓰지 않고, 유효 조건 도구(`g_valid.py`)는 그 bag으로 통과했다.
  - 기록기가 INT에 닫히지 않는 까닭은 찾지 않았다.
- **커밋 기록:** `sim/commits.txt`는 B1부터 `1f649b6b (dirty)`다. dirty는 분석 스크립트 `post_regen.sh`의 커밋 전 수정(bag 확인 줄)이고, 판을 도는 코드가 아니다. `oe3` 네 칸은 `18c76f60`의 실행 스크립트로 돌았다. 실행 중이던 bash가 옛 파일을 계속 읽었기 때문이다(기준 10절).

## 2. controller · 장면 (쓴 구간)

| 장면 | controller | 성공 | 10 s 멈춤 (띠 안 · 밖) | 접촉 | 시간 s (to_e3 · to_oout) | 지나침 ° (평균 · 가운데 · n) | compute ms (p50 · p95 · 최대) | CPU % | 재개입 s/구간 | 주기 놓침 |
|---|---|---|---|---|---|---|---|---|---|---|
| `oe3` | `G_regen` | 20/20 | 0 · 0 | 0 | 11.1 · 10.1 | 14.5 · 0.0 · 74 | 1.27 · 1.67 · 2.86 | 9.2 | 1.05 | 0 |
| `oe3` | `G` | 20/20 | 0 · 0 | 0 | 12.4 · 9.0 | 13.7 · 0.0 · 61 | 1.30 · 1.94 · 4.66 | 9.3 | 0.90 | 0 |
| `oe3` | `G_settle_v3_regen` | 20/20 | 0 · 0 | 0 | 10.2 · 8.9 | 6.1 · 4.6 · 32 | 1.25 · 1.70 · 3.32 | 9.5 | 0.02 | 0 |
| `oe3` | `G_settle_v3` | 20/20 | 0 · 0 | 0 | 11.3 · 8.9 | 5.1 · 1.6 · 35 | 1.32 · 1.85 · 4.51 | 9.4 | 0.21 | 1 |
| `e3_box` | `G_regen` | 20/20 | 0 · 0 | 0 | 14.2 · 8.6 | 14.1 · 0.0 · 67 | 1.30 · 1.72 · 2.79 | 9.0 | 1.29 | 0 |
| `e3_box` | `G` | 20/20 | 0 · 0 | 0 | 14.3 · 10.7 | 17.3 · 0.0 · 80 | 1.27 · 1.68 · 2.37 | 8.5 | 2.02 | 0 |
| `e3_box` | `G_settle_v3_regen` | 20/20 | 0 · 0 | 0 | 12.5 · 9.0 | 9.4 · 0.0 · 45 | 1.27 · 1.73 · 5.01 | 9.2 | 0.99 | 0 |
| `e3_box` | `G_settle_v3` | 20/20 | 0 · 1 | 0 | 13.6 · 9.2 | 8.0 · 0.0 · 48 | 1.26 · 1.66 · 2.75 | 8.6 | 0.94 | 0 |

- 방향별 시간 차이(X − Y, 판정 밖)는 8개 가운데 7개가 2 SE 안이다. 2 SE를 넘은 것은 `e3_box` `G_regen` − `G` to_oout 하나다(8.59 대 10.75 s, 차이 −2.16, SE 0.77). 나머지는 `sim/summary.md`에 있다.
- 정착 요약 줄에서 시간 초과는 8칸 모두 0이다.

## 3. 10 s 멈춤 하나씩

본 구간 전체(160구간)에서 1구간이다.

| 칸 · 방향 | controller · 판 | 멈춘 자리 (x, y) | goal까지 | 띠 | 찾은 창 | 창 안 명령 (10 s) | 결과 |
|---|---|---|---|---|---|---|---|
| `RG_e3box_A2` to_e3 | `G_settle_v3` 1 | (0.604, 0.221) | 0.041 m | 밖 (아래) | BLOCKED (출발 뒤 9.18 ~ 19.18 s) | 201개 = 회전 164 · MPPI 20 · 정착 17 | SUCCEEDED (19.9 s) |

- [확정] 창 시작 · 가운데 · 끝에서 로봇은 goal 앞 0.082 · 0.041 · 0.038 m에 있었고, yaw는 −0.68 · −1.07 · −0.14 rad였다. 명령 토막은 MPPI 4 → 회전 31 → 정착 8 → MPPI 14 → 회전 107 → 정착 9 → MPPI 2 → 회전 26 순서였다. |vx|는 최대 0.08 m/s, |w| 평균은 0.47 rad/s다(`sim/extra.json`).
- [확정] 이 구간은 `stall_far_s`가 0이고 BLOCKED 사건으로 잡혔다. goal 0.05 m 안이라 goal 밖 멈춤 규칙에는 걸리지 않고, xy만 보는 BLOCKED 규칙(10 s 동안 0.05 m 미만 이동)에 걸렸다.
- 창 안 명령의 82 %(164/201)가 회전 명령이다. 회전 명령은 MPPI 계산 시각과 맞지 않고 vx = 0, w ≠ 0인 명령이며(`tools/nav_bench/shim_metrics.py` `label_cmds`), RotationShim이 낸 것으로 본다. 그래서 이 멈춤은 E-3 목표 앞 멈춤 꼴(MPPI가 vx ≈ 0인 명령을 계속 내는 꼴, 정착 v3 0.3절)이 아니고, goal 가까이에서 회전 · 정착 · MPPI가 번갈아 나오며 제자리 회전이 10 s를 넘긴 꼴이다 [확정, 명령 분류 기준]. 회전이 왜 세 토막으로 끊겼는지는 보지 않았다.
- 몸과 `e3_box` 북동 기둥(`post_ne`) 사이 최소 거리는 0.062 m였다(`sim/stall/stall_table.txt`).
- regen 쪽 두 controller는 10 s 멈춤이 0이다.

## 4. 잡음 엔진과 "5번 판만 늘 선다"

### 4.1 소스 [확정]

- `nav2_mppi_controller` 1.3.13 `src/noise_generator.cpp:111-118`은 `xt::random::randn<float>(shape, 0, std)`를 엔진 인자 없이 부른다. 그러면 xtensor 0.25.0 `xrandom.hpp:252-256`의 `get_default_random_engine()`가 쓰이고, 이 함수는 함수 안 `static std::mt19937 mt;`를 돌려준다.
- 같은 1.3.13 소스(`src` · `include`)에 `xt::random::seed`나 다른 씨앗 호출은 없다(grep). 기본 생성된 `std::mt19937`은 표준 기본 씨앗 5489로 시작한다. 그래서 **controller_server 프로세스마다 같은 수열**을 뽑는다. "씨앗 없음"은 "매번 다름"이 아니라 "매번 같음"이다.
- `regenerate_noises: false`면 뽑기는 처음 설정(`initialize`)과 reset 때만 일어난다. reset은 작업이 끝날 때 모든 controller에(`controller_server.cpp:794-797`), 그리고 optimizer fallback 때(`optimizer.cpp:212`) 불린다.
- 따라서 k번째 작업에서 controller C가 쓰는 잡음은 프로세스 시작부터 정해진 뽑기 순서로 결정된다. 그 순서는 controller 목록과 순서, 그 앞의 작업 수와 reset 수가 정한다. controller 목록과 bench 순서가 같고 progress 실패 · fallback이 없으면, 칸이 달라도 같은 (판 번호, 방향, controller)는 같은 잡음을 쓴다.
- 같은 잡음이어도 궤적까지 같지는 않다. Gazebo 라이다 잡음(0.003)과 스레드 시각 차이 때문에 로봇 상태가 판마다 조금씩 다르다 [추측, 재지 않음].

### 4.2 로그 [확정, 기록]

- [다] G_fwd 칸 `FW_oe3` · `FW_e3box`(controller 목록 RPP · `G` · `G_fwd`, 순서 같음, 실패 구간 0)에서 `G`는 두 칸 모두 to_oout 3번 · 8번 판에서 섰다(goal 앞 0.084 ~ 0.100 m). `G_fwd`도 `FW_oe3` to_oout 8번에서 섰다(`origin/exp/mppi-fwd-2026-12-04` `8b02e817` `results/2026-12-04/mppi_fwd/stall/stall_table.txt`).
  - `FW_e3box`의 `G` to_oout 멈춤 두 구간이 판 번호 10개 가운데 우연히 `FW_oe3`의 두 판(3 · 8)과 겹칠 확률은 1/45(약 2 %)다. 두 칸이 독립이고, 멈춤 두 판이 가능한 45개 판 쌍에 고르게 나온다고 놓고 셈한 값이다. 판 번호마다 멈춤 가능성이 다르면 이 값은 달라진다.
  - 두 장면의 to_oout 구간은 몸이 지나는 길이 거의 같다(`e3_box`는 E-3 근처 기둥만 다름).
- 이 판의 A 칸은 멈춤이 한 구간뿐이라 판 번호 반복을 볼 수 없었다(`sim/summary.md` "A 칸 판 번호 반복": `G_settle_v3` 1번 판 to_e3 한 칸, 앞 progress 실패 0).
- 판정 밖으로 구간 시간을 짝지어 보았다(`scripts/regen_extra.py`). 같은 칸 짝에서 같은 (controller, 판, 방향) 구간의 시간 차이 평균을, 판 번호를 섞은 짝과 견주었다.

  | 짝 | 같은 판끼리 평균 \|차이\| s | 섞은 짝 평균 s | 섞은 쪽이 같거나 작을 비율 |
  |---|---|---|---|
  | `oe3` A1 · A2 | 0.798 | 1.101 | 0.045 |
  | `oe3` B1 · B2 | 1.065 | 1.397 | 0.10 |
  | `e3_box` A1 · A2 | 1.872 | 1.864 | 0.54 |
  | `e3_box` B1 · B2 | 0.778 | 0.900 | 0.25 |

  - A 짝(잡음이 같다고 본 짝)과 B 짝 사이에 뚜렷한 차이가 없다. 구간 시간은 잡음 결정성을 가르기에 너무 거친 지표일 수 있다 [추측]. 짝마다 20구간뿐이다.

### 4.3 맺음

- [확정] 소스로 보면 regen을 끈 MPPI의 잡음은 프로세스 시작부터의 뽑기 순서로 정해진다. 칸이 달라도 controller 목록 · bench 순서가 같고 앞선 reset 수(작업 끝 · progress 실패 · optimizer fallback)가 같으면, 같은 판 번호는 같은 잡음을 쓴다. 이 판에서 progress 실패는 0이었지만 fallback은 세지 못했다(1절).
- [추측] 정착 칸 셋에서 "`G` to_e3 5번 판만 늘 선다"는 현상은 이 결정성 때문일 수 있다. G_fwd 칸의 3 · 8번 반복이 같은 설명과 맞는다. 다만 같은 칸 구성을 다시 돌려서 같은 판이 다시 서는지는 아직 확인하지 않았다.
- 이 판의 A 칸에서 멈춤이 거의 없었던 것도 controller 목록이 달라져 뽑기 순서가 바뀐 결과와 어긋나지 않는다 [추측].

## 5. 자리 비움 중 정한 것

- **A · B 칸을 controller_server 프로세스로 나눔(판 전, 기준 2.1절).** 잡음 엔진이 프로세스 안에서 공유되기 때문이다. regen controller와 다른 controller를 한 프로세스에 두면, regen 스레드가 공유 엔진을 뽑아서 다른 controller의 잡음까지 바뀐다.
- **연기 판을 다시 돌지 않음(본 칸 전).** bag이 kill -9로 끝나 유효 조건이 "모름"이 되었다. reindex한 뒤 다시 보니 유효 조건이 모두 참이었다. 그래서 그 판을 그대로 연기 판으로 썼다(기준 10절).
- **run_bench.sh 고침(이 브랜치만).** 칸 끝에 bag 기록기를 먼저 INT로 닫고 30 s까지 기다리게 했다. 그래도 8칸 모두 30 s 안에 닫히지 않아서 reindex로 metadata를 만들었고, 구간 자료가 다 들어 있음을 칸마다 확인했다(1절).
- **Codex 검토 세 번(코드).** 1회차 지적 7개와 2회차 지적 3개를 고쳤고, 3회차는 결함 없음이었다. 고침은 모두 조이는 쪽이거나 실행 결함을 고친 것이다(기준 10절).
- **판정 밖 분석을 결과 뒤에 더함.** `scripts/regen_extra.py`(멈춤 창 명령 분류, 판 짝 견주기)다. 판정에는 쓰지 않았다.

## 6. 사용자가 정할 것

- regen(`G_regen` 또는 `G_settle_v3_regen`)을 실물 후보로 올릴지. 통과는 실물 합격이 아니고, Pi 4 CPU는 재지 않았다.
- E-3 멈춤이 되풀이되는 칸에서 regen만 바꾼 비교를 할지. 예를 들면 정착 칸과 같은 controller 목록(RPP 포함)과 칸 길이로 regen 끈 칸과 켠 칸을 돌린다. regen 끈 칸이 같은 판에서 다시 서면 결정성 확인과 비교 기준을 함께 얻는다. 이 비교에는 새 기준 문서가 필요하다.
- 이 브랜치(`exp/mppi-regen-2026-12-04`)의 병합 여부. main에는 병합하지 않았다.
- `tools/nav_bench/run_bench.sh`의 bag 닫기 순서 고침을 공용 도구에 올릴지. 기록기가 INT에 닫히지 않는 까닭은 아직 모른다.
- 원자료 `~/gz_runs/mppi_regen_2026-12-04`(학원 PC)를 남길지.

## 7. 파일

- `sim/summary.md` · `sim/summary.json`: 판정과 표(`scripts/regen_analyze.py`).
- `sim/legs_seen.csv`: 본 구간 전체(160구간).
- `sim/stall/stall_table.txt` · `.json`: 멈춤 자리 표(`scripts/e3_stall_table.py`, [가] 도구 그대로).
- `sim/extra.json`: 판정 밖 숫자(`scripts/regen_extra.py`).
- `sim/bag_cover.txt`: 칸마다 bag 끝과 마지막 구간 끝.
- `sim/handoff/<장면>/`: 넘김 분류 표(`handoffs_*.csv`)와 controller별 쓴 구간 창(`windows_*.csv`), 지나침 계산에 쓴 것.
- `sim/cells/<칸>/`: `cell.txt` · `runs.txt` · `params.txt` · `valid_*.json`.
- `sim/rtf_*.txt` · `sim/commits.txt`: 구간별 실시간 비, 칸 시작 커밋.
- 다시 만들기: `bash scripts/post_regen.sh` 뒤 `python3 scripts/regen_extra.py --root ~/gz_runs/mppi_regen_2026-12-04/sim --sim results/2026-12-04/mppi_regen/sim`.
