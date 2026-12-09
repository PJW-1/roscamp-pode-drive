# 비전 대역: 자세가 없어도 빈 vision/detections를 낸다 (2026-12-09)

작업 브랜치 `wip/b2-empty-1209`(`feat/vision-stand-in-detections-2026-12-07` b3c1b62c에서). 사용자 결정(12-09): "B2는 위치 정보가 없어도 빈 메시지를 계속 내게 고침".

- 왜 헤드리스인지: 보는 것은 대역 노드 하나의 발행 주기라 Nav2 · 라이다 · 몸 접촉이 결과를 바꾸지 않는다.

## 원인과 고침

- [확정] 원인: `pode/pode_avoidance/pode_avoidance/vision_stand_in.py` `publish()`가 지난 주기 뒤 새 자세(`/<로봇>/sim/truth`)가 없으면(`if not self.fresh: return`, b3c1b62c 120~121줄) 점구름도 판단 결과도 내지 않았다. 자세가 오기 전 · 끊긴 동안 `vision/detections`가 멈춘다.
- 고침(af3ee77d): 그 갈래에서 `publish_detections`가 켜져 있으면 빈 `Detection3DArray`를 낸다. `header.frame_id` = `base_footprint`(평소와 같음), `header.stamp` = 노드 시계(시뮬에서는 시뮬 시각, 평소에는 자세 시각인데 자세가 없으므로). 자세가 있을 때 판단 결과와 점구름, 자세가 없을 때 점구름을 내지 않는 것은 그대로다. `pode_avoidance/README.md` 설명도 고쳤다.
- 받는 쪽(수신 갈래 `vision_kind.py`)은 빈 목록을 받으면 막은 점과 짝지을 것이 없어 `unknown`을 붙인다. 이전처럼 아무것도 안 오면 0.5 s 뒤 `unknown`이 되던 것이 바로 `unknown`이 되는 차이다.

## 기준 커밋

- 판 기준 · 도구: b8fbd752 (`criteria.md`, `headless.py`, `run.sh`, `test_headless.py`).
- 도구 고침 7127b086(기준 숫자 · 항목은 그대로): 첫 시도에서 `ros2 run`으로 띄운 대역이 `kill -TERM`에 끝나지 않아 판마다 대역이 하나씩 늘었다(받은 메시지 160 → 314 → 475 → 624 → 754). 실행 파일을 바로 띄우고, 대역 발행자가 정확히 하나가 아니면 판을 시작하지 않게 했다. 첫 시도 5판은 무효로 보고 원자료를 `/home/ane/gz_runs/b2-empty-1209.invalid1/`에 남겼다. 남은 대역 다섯은 내가 띄운 PID로만 끝냈다.

## 명령

```
cd results/2026-12-09/vision_stand_in_empty
bash run.sh 5          # 도메인 74 localhost, install ~/gg_build/b2-empty-1209/install
python3 -m pytest -q test_headless.py
```

원자료: `/home/ane/gz_runs/b2-empty-1209/run_<i>/`(`verdict.txt`, `verdict.json`, `recs.json`, `stand_in.log`).

## 결과 (5판, 모두 PASS, 판정 PASS)

구간: 0~3 s 자세 없음, 3~8 s 자세, 8~11 s 끊음, 11~16 s 자세. 기준: 최대 간격 ≤ 0.3 s(첫 메시지부터, 끝까지 포함), ≥ 8 Hz, 자세 없는 구간 모두 빈 목록, 자세 있는 구간 `object` 비율 ≥ 0.95, header 이상 0.

| 판 | 판정 | 받은 수 | 최대 간격(s) | 빈도(Hz) | 끝 여백(s) | 자세 없는 구간 빈 메시지 | 그때 빈 아닌 것 | 자세 구간 object 비율 | header 이상 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | PASS | 160 | 0.109 | 10.0 | 0.080 | 58 | 0 | 1.0 | 0 |
| 2 | PASS | 160 | 0.124 | 10.0 | 0.065 | 58 | 0 | 1.0 | 0 |
| 3 | PASS | 160 | 0.119 | 10.0 | 0.074 | 58 | 0 | 1.0 | 0 |
| 4 | PASS | 160 | 0.113 | 9.99 | 0.075 | 58 | 0 | 1.0 | 0 |
| 5 | PASS | 160 | 0.115 | 10.0 | 0.016 | 59 | 0 | 1.0 | 0 |

- 대조(기준 밖, 한 번): 고치기 전 대역(b3c1b62c의 `vision_stand_in.py`)을 같은 `headless.py`로 돌리면 `VERDICT FAIL messages=99 max_gap_s=3.1 hz=7.66 ... empty_in_no_pose=0 ... failed=max_gap_s,hz,no_pose_empty`. 판 도구가 고치기 전 동작을 떨어뜨린다. 원자료 `/home/ane/gz_runs/b2-empty-1209.control/`.

## 시험

| 명령 | 실제 출력 끝 줄 |
|---|---|
| `python3 -m pytest -q test/test_vision_stand_in_node.py test/test_vision_cone.py` (pode/pode_avoidance) | `43 passed` (새 시험 2개는 고치기 전 `2 failed, 13 passed`) |
| `python3 -m pytest -q test/test_one_pode_wiring.py` (sim/fleet_gz_sim) | `39 passed` |
| `python3 -m pytest -q test_judge.py` (results/2026-12-07/vision_stand_in_detections) | `23 passed` |
| `python3 -m pytest -q test_headless.py` (이 폴더) | `6 passed` |

- 기존 시험 `test_an_empty_view_still_sends_an_empty_detection_list`의 "자세가 오기 전에는 판단 결과 없음" 확인은 바뀐 동작에 맞게 뺐다(사용자 결정으로 동작이 바뀜).

## 남은 것

- Gazebo 12-07 판(object · person · stop)의 간격 실패가 이 고침으로 사라지는지는 Gazebo 판을 다시 돌려야 안다. 그 간격이 자세가 아니라 실행기 지연(타이머 자체가 늦음)에서 났다면 이 고침으로는 줄지 않는다.
- 자세가 한 주기 늦게 와도 빈 목록이 나가 받는 쪽이 그 사이 `unknown`을 붙인다. 시뮬 자세는 30 Hz, 타이머는 10 Hz라 정상이면 매 주기 새 자세가 있다.

## Codex 검토에서 남은 지적 (판 도구, 이번 결과는 바뀌지 않음)

Codex(12-09 12:47, `~/codex-review.md`)가 판 도구에 넷을 짚었다. 모두 도구 쪽이고, 원자료로 이번 판정이 바뀌지 않음을 확인했다(주 세션, 12-09).

1. `run.sh`에 정리 trap이 없어 도중에 끊으면 대역이 남을 수 있다. 이번 5판은 끝까지 돌았고, 판 앞에 "대역 발행자가 정확히 하나" 검사가 있다(7127b086). 판 뒤 남은 대역 프로세스 0을 확인했다.
2. 조기 종료가 실패 항목이 아니라 실패 목록 전체를 키로 쓴다. 5판 모두 통과라 조기 종료 조건에 닿지 않았다.
3. 반올림한 값으로 판정한다. 실제 값은 최대 간격 0.109 ~ 0.124 s(기준 0.3), 빈도 9.99 ~ 10.0 Hz(기준 8), object 비율 1.0(기준 0.95)이라 경계와 멀다.
4. 자세 없는 두 구간을 합쳐 보므로 "첫 자세 전 발행"을 따로 보지 않는다. 원자료 `recs.json`에서 따로 셌다: 5판 모두 첫 메시지가 0.011 ~ 0.089 s에 왔고, 0 ~ 3 s에 빈 목록 30개(빈 아닌 것 0), 8 ~ 11 s에 30개다. 단위 시험 `test_vision_stand_in_node.py`의 새 시험도 첫 자세 전 발행을 따로 본다.

이 도구를 다시 쓰면 위 넷을 먼저 고친다.
