# Lattice 1차 준비 다시 판: rotation_penalty 0.5 (판 전 커밋, 2026-12-09 오후)

## 바꾼 것 (사용자 결정 12-09)

- Lattice를 고를 때의 `rotation_penalty`를 Nav2 기본 5.0에서 0.5로 바꿨다(`pode_nav_params.py` `LATTICE_ROTATION_PENALTY`).
  까닭: 우리 로봇의 주행 방식은 제자리에서 돈 뒤 곧게 가는 것이다(NavFn + RotationShim). 5.0이면 Lattice가 돌지 않고 크게 원을 그리며 돈다(첫 판 진단, `README.md`).
- 계획기 기본(NavFn)은 그대로다. NavFn 갈래도 바뀌지 않는다.
- 첫 판의 기준(`criteria.md`, `b549dcf3`)은 바꾸지 않는다. 이 문서는 다시 하는 판의 기록이고, 아래에 적지 않은 것은 모두 `criteria.md`와 같다.

## 다시 하는 판

- 갈래 셋: `navfn`, `lattice_pad0`, `lattice_pad001`. 두 Lattice 갈래는 `rotation_penalty` 0.5만 첫 판과 다르다.
- 다리 · 반복 · 세는 것 · 조기 종료: `criteria.md`와 같다(25 다리 x 20회, 같은 실패 두 번이면 그 다리 멈춤).
- Pi 4 측정으로 넘길 조건: `criteria.md`와 같다. NavFn이 성공한 다리에서 실패 다리 0, PC 전체 p95 ≤ 250 ms.
- 원자료: `~/gz_runs/lattice-prep-1209-rot05/`, 저장소 사본 `raw_v2/`.
- 도구: `run.sh`(끝 코드 고침: 한 갈래라도 끝까지 못 돌면 1). 기준 숫자와 항목은 그대로다.

## 진단 (기준 밖, 판정에 쓰지 않음): 0.5로도 남는 우회

대상: 첫 판 진단에서 0.5로도 길이가 줄지 않은 `O_OUT->O_IN`, 더 길어진 `M_E->Q2`. 갈래는 Lattice pad0(0.5)으로 본다. pad 0.01에서도 남으면 같은 방법으로 본다.

1. 짧은 길이 다각형 몸에 실제로 닿는지:
   - 판을 띄운 채 `/pode1/global_costmap/costmap_raw`(0 ~ 255 원래 값)를 받는다.
   - 짧은 후보 길 둘을 Smac 충돌 규칙으로 검사한다. 하나는 NavFn 경로(점마다 경로 방향)이고, 다른 하나는 RotationShim처럼 "출발점에서 제자리 회전 → 곧게 → 도착점에서 제자리 회전"하는 길(회전은 16방향 칸마다)이다.
   - Smac 충돌 규칙은 `nav2_smac_planner` `GridCollisionChecker::inCollision`을 따른다. 중심 칸 값이 253(내접) 이상이면 충돌이고, 아니면 다각형 외곽선이 지나는 칸 중 254(점유)가 있으면 충돌이다.
   - 충돌이 있으면 그 자세와 칸을 적는다. 그러면 (1) "짧은 길은 다각형 몸으로 닿아서 피했다"이고 Lattice가 맞다.
2. 다른 벌점이나 조각 때문인지(1에서 충돌이 없을 때):
   - 판을 띄운 채 한 번에 하나씩 바꿔 두 다리를 다시 계획한다: `cost_penalty`, `non_straight_penalty` 1.0, `change_penalty` 0.
   - 길이가 NavFn 수준(차이 0.1 m 안)으로 줄어드는 값이 있으면 그 벌점이 원인이다.
   - 셋 다 아니면, 최소 회전 반지름을 줄인 조각 파일(같은 생성 도구, `turning_radius` 0.05)로 판을 다시 띄워 본다.
3. 진단은 다리마다 한 번만 계획한다(계획기는 입력이 같으면 경로가 같다). 결과는 `README.md` 진단 절에 적고, 기본값은 바꾸지 않는다.
