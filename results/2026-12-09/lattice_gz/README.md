# Lattice 2차 Gazebo (2026-12-09 저녁)

RPP + NavFn(실물 지금 설정) 대 RPP + Lattice `lattice_noae_pad0`(2차 후보 고르기에서 고른 설정)을 짧은 장면 셋에서 장면마다 5판씩 돌린다. 판 기준은 [criteria_gz.md](criteria_gz.md)이고, 판 전에 커밋했다.

## 파일

- `make_scenes.py`: `scenes/*.yaml`(nav_bench 설정 사본, 출발 · 도착은 헤드리스 25 다리 자세)을 만든다.
- `run_gz.sh OUT`: 장면 셋 x 설정 둘을 launch 여섯 번으로 돌린다. launch마다 두 잠금을 잡고 놓는다. `OUT/HOLD`가 있으면 새 launch를 시작하지 않는다.
- `gz_summary.py OUT`: 칸마다 판정 · 기록 표와 장면마다 두 설정을 나란히 둔 궤적 그림(`OUT/plots/*.png`)을 낸다.
- `test_gz_tools.py`: ROS 없이 도는 시험이다(장면, 판정 규칙, 목표 근처 기록, 그림, 가짜 bench로 사슬).

## 돌리는 법 (이 PC, 이 브랜치 빌드 뒤)

```bash
B=~/gg_build/lattice-1209   # colcon build --packages-up-to fleet_gz_sim 결과
WAIT_PIDS="<앞 차례 사슬 pid>" bash results/2026-12-09/lattice_gz/run_gz.sh ~/gz_runs/lattice_gz_2026-12-09
```

시뮬 launch는 `one_pode.launch.py`의 새 인자 `global_planner` · `global_footprint` · `global_footprint_padding` · `lattice_analytic_expansion`으로 설정을 받는다. 기본값은 nav2.launch.py와 같아서(NavFn, 사각형 몸, padding 파일 값, 해석적 확장 켬) 인자를 주지 않으면 전과 같다.

## 결과

판이 끝나면 이 절에 적는다.
