# 청소 로봇 규칙 줄이기: Gazebo 판 (2026-12-09)

- 기준: `docs/cleaner_simplify_criteria_2026-12-09.md` 2절(판 전 커밋, Gazebo 판 전에 N1을 조인 기록 있음).
- 판 도구: `scripts/`(사용법 · 가져온 곳 · 끝 코드는 `scripts/README.md`). 빌드: `/home/ane/ros2camp/academy_1207_pm/ws_simplify`(이 브랜치, `fleet_core`는 작업 폴더를 링크로 가리킴). 도메인 61, `gz.lock` 안에서 한 번에 하나.

## 상태 (12-09 13:35)

| 판 | 상태 | 까닭 |
|---|---|---|
| G-B 상자 5판(규칙 1) | 아직 안 돎 | 학원 Gazebo를 MPPI 판이 쓰고 있다(`gz sim` 실행 중, `gz.lock` 다른 세션이 쥠). 비면 오늘, 아니면 목요일 낮에 돈다 |
| G-N 좁은 곳 10판 + main 2판(규칙 2) | 돌리지 않음 | 더 싼 단계인 헤드리스 H-A가 불합격이다(`../cleaner_simplify/README.md`). 규칙 2를 고친 뒤 헤드리스부터 다시 돈다 |

## 돌릴 명령 (G-B)

```bash
cd /home/ane/ros2camp/wt/cleaner-simplify-1209/results/2026-12-09/cleaner_simplify_gz/scripts
DRY_RUN=1 bash run_box.sh 5   # 계획만 찍는다
bash run_box.sh 5             # 판마다 precheck · free -m · GPU · RTF 기록, 같은 항목이 두 판에서 깨지면 멈춤
```

원자료는 `/home/ane/gz_runs/simplify1209/box/`, 판정은 같은 폴더의 `judge.txt`(마지막 줄 G-B 종합).

## 판 도구에 남은 검토 지적 (세 번째 재검토 뒤, 고치지 않음)

세 번째 고침 뒤 재검토가 낸 지적이다. 위 명령대로 돌리는 흐름에서는 판정이 틀리지 않는다고 보았다. 고칠지는 사용자가 정한다.

- 끝 판정에 RTF를 못 잰 판을 직접 넣으면 실패가 아니라 무효로 빠진다. 실행 흐름에서는 `--check`가 먼저 실패로 거른다.
- 상자 자세가 틀린 판은 무효 다시 돌기가 아니라 실패로 센다(두 번이면 그 칸을 멈춘다).
- 일찍 멈춤 검사가 오류로 끝나면 남은 판을 계속 돈다(끝 판정에서 오류가 다시 드러난다).
- `narrow_judge.py`에 한 장면만 넣으면 그 장면만으로 끝 코드 0이 나온다. G-N 합격은 두 장면을 모두 보고 적는다.
- 실행 스크립트가 판 수 0을 받는다.
