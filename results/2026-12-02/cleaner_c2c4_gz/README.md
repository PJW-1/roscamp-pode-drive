# cleaner c2c4 Gazebo 판정 배치 (12-02 준비, 12-03 집 PC에서 돌림)

결과와 판정은 `docs/report_2026-11-30_cleaner_follow_wall.md` 11.8.8에 있다. 12-03 집 PC 실행에서 생긴 파일:
- `analysis.jsonl`(판정 숫자), `table.md`(11.2 기준 표), `spin_check.txt`, `cause.jsonl`, `ref_check.jsonl`(참고 판, 장애물을 놓지 못해 장애물 틈은 쓰지 않음), 참고 판 다시 돌기(12-03 05:52) `ref_check_rerun.jsonl` · `ref_lap_rerun.txt` · `rtf_refs_rerun.txt` · `ref_stuck_check.txt`(R2에서 pode3이 끼인 것)
- `rtf_runs.txt`: 판마다 sim 시간 · 실시간 비. 다시 돈 배치(`fw_c2c4_d3d`)와 버린 첫 배치(`fw_c2c4`, d3d12 빠짐, 0.40)
- `home_pc/`: 학원 PC 경로를 이 PC로 바꾼 사본의 diff(`*_home.diff`), d3d12를 더한 diff(`*_d3d.diff`), 분석 `set -u` 옮김 diff, 배치 · 분석 로그

코드는 `/home/ane/ros2camp/wt/fw-c2c4`(feat/cleaner-follow-wall-c2c4-2026-12-02)의 최종본을 쓴다.

## 파일
- `build.sh`: 위 작업 폴더를 `~/gg_build/fw-c2c4`에 빌드(`nice -n 5`, `fleet_gz_sim`까지, learning 제외). 로그 `~/gg_build/fw-c2c4/build.log`.
- `run_all.sh [번호...]`: 인자 없으면 12판 전부. 판정 10판 `1_on 2_off 3_off 4_on 5_on 6_off 7_off 8_on 9_on 10_off`, 기준 2판 `11_ref_box 12_ref_person`(FollowWall 켬, 판정 아님). 도메인 77, headless.
  시작 때 `~/ros2camp/.heavy_run.lock`(디렉터리)을 잡고, 이미 있으면 주인(`owner`)을 보이고 1로 끝난다. `gz sim`이 돌고 있어도 풀고 1로 끝난다. 끝나면 잠금을 풀고 `~/gz_runs/fw_c2c4.done`을 남긴다.
- `ref_mover.py`: 기준 판에서 장애물을 Gazebo에 둔다. 둘 다 edge 1 CLEAN_SENT 뒤에 시작하고, 놓기 전에 모든 로봇(pode1~3) 중심이 0.35 m 밖이어야 한다. 1 s 안에 참 위치를 받지 못한 로봇이 있으면 가깝다고 보고 놓지 않는다(아니면 20 Hz로 기다리며 `wait_spawn` 기록). 기록 `<판>/ref_mover.jsonl`(place, remove, pose, hold, skipped). `--dry-run`으로 계획만 본다.
  - 11_ref_box: 상자 0.12x0.12x0.25 m를 (1.30, 0.086)에. pode3 x < 1.20이면 바로 놓고 60 s 뒤 치운다. 그 전에 x >= 1.20이면 놓지 않고 `skipped`.
  - 12_ref_person: pode3 x >= 1.00이 되면 원기둥 r 0.05 m, h 0.30 m를 (1.45, 0.29)에 두고 (1.45, 0.15)로 0.15 m/s로 걷는다. 12 s 서 있다가 돌아와 치운다. 어떤 로봇이든 중심이 0.183 m 안이면 멈춘다(`hold`).
- `analysis.sh`: 배치 뒤 분석(analyze, spin_check, cause, ref_check). 결과는 이 폴더에 쓴다.
- `ref_check.py`: 기준 판의 CLEAN 사건 순서, 몸과 장애물 최소 틈, 바깥 벽 최소 틈.
- `ref_stuck_check.py`: R2 판에서 벽과 겹친 시각 범위, 시각별 참 자세 · AMCL · odom · 명령.

## 시작 ("Gazebo 시작")
```bash
D=/home/ane/ros2camp/wt/fw-c2c4/results/2026-12-02/cleaner_c2c4_gz
bash $D/build.sh   # 다른 세션의 Gazebo가 돌 때는 빌드하지 않는다(실시간 비율)
mkdir -p ~/gz_runs && setsid bash $D/run_all.sh > ~/gz_runs/fw_c2c4_batch.log 2>&1 &
# 일부만: run_all.sh 1 2
```

## 시간과 결과 위치
12판 x 약 7분, 합쳐 약 1시간 반. 판 폴더 `~/gz_runs/fw_c2c4/<번호>_<이름>/`(bag, launch.log, fleet_record.jsonl, mem.txt, run_meta.txt).
끝났는지는 `~/gz_runs/fw_c2c4.done` 파일로 안다.

## 안전하게 멈추기
지금 도는 판만: `kill -INT -- -<launch의 pgid>`(`ps -eo pid,pgid,args | grep "ros2 launch"`로 확인). `run_all.sh` 전체: 그 쉘 pid에 `kill -INT <pid>`(INT trap이 지금 판의 launch · bag · mover 묶음을 멈추고, 잠금과 done 파일은 EXIT trap이 정리). 이름 패턴으로 죽이지 않는다.
메모리가 1500 MB 밑이면 스스로 그 판을 멈추고 `MEMSTOP` 파일을 남긴다.
