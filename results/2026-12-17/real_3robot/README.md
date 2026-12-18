# 3대 실물 판 실행 순서

기준은 [plan.md](plan.md). 명령은 이 작업 폴더에서 친다. **로봇에 명령하는 줄(A, B의 2 · 3번, C)은 사용자가 시작하라고 한 뒤에만 친다.**

```bash
cd ~/ros2camp/wt/integ-real-1217/results/2026-12-17/real_3robot/scripts
```

## A. 새 pode3 (약 10분, 대부분 스택을 띄우고 60 s 재는 시간)

로봇을 서쪽 벽에서 70 cm, 남쪽 벽에서 19 cm에 **동쪽을 보게** 놓는다. 통로를 비우고, 들어 올릴 사람이 옆에 선다. 팀원이 그 로봇을 쓰고 있으면 `check`가 멈춘다.

```bash
export TAG=1217_a1
./run.sh a check                # 다른 스택 · 라이다 · IMU I2C 속도
./run.sh a stand                # 스택과 bag, 60 s 동안 CPU · 온도
./run.sh a straight             # 검사만
./run.sh a straight --go        # 앞으로 1 m
./run.sh a spin --go            # 왼쪽 한 바퀴, 오른쪽 한 바퀴
./run.sh a stop && ./run.sh a fetch && ./run.sh a judge
./run.sh pack && ./run.sh push
```

## B. 배포

```bash
./run.sh pc-build               # PC만. 로봇 안 씀
./run.sh deploy                 # 세 대 배포 → 빌드 → md5. 새 pode3 빌드는 2단계 때 13분 걸렸다
./run.sh imu                    # IMU 점검(결과만 적음)
./run.sh person pode1           # 모형을 pode1 카메라 앞 0.5 ~ 1 m에 세우고. pode2 · pode3도 한 대씩
```

`person`은 로봇을 움직이지 않는다(카메라 영상만 켰다 끈다). 결과는 기록 폴더 `person/<로봇>.txt`에 남고, `up`이 그것을 읽어 안 보인 로봇을 비전 없이 켠다.

## C. 주문 판

물체 세 개를 plan.md의 자리에 두고(인간 모형은 판 중에 plan.md의 장면대로 두 번 세운다), 로봇은 모두 북쪽을 보게 pode2 P-1, pode1 P-2, pode3 P-3에 놓는다.

```bash
export TAG=1217_c1
./run.sh up                     # 스택 · 카메라 · 준비 확인
./run.sh view                   # 관제 RViz
./run.sh fleet                  # 로봇 출발. 다른 창에서 ./run.sh stop이 비상 정지
./run.sh down                   # 관제를 Ctrl+C로 끝낸 뒤. 기록을 PC로 옮긴다
./run.sh judge                  # 기준 표와 새로 켠 것의 기록(접촉은 사람이 적는다)
./run.sh pack && ./run.sh push
```

닿은 로봇이 있으면 그 시각 앞까지만 AMCL 오차를 잰다: `python3 judge.py <기록 폴더> $TAG --kit <저장소> --t1 pode2=20:22:52`

기록은 `~/ros2camp/wt/data-real-1217`(가지 `data/real-1217-3robot`)에 모인다.

## 준비하면서 확인한 것

**도킹 카메라 보정(확인만, 바꾸지 않음):** `pode/pode_vision/calib/pode3.npz`는 새 pode3 카메라로 잰 것이 아니다.

- `pode1.npz` · `pode2.npz` · `pode3.npz` 세 파일은 md5가 같다(`250f779b…`). 처음 만든 보정 파일 하나를 복사한 것이다.
- 이 값으로 실제 도킹을 확인한 pode3은 12-14의 옛 pode3이다. 새 pode3 카메라는 잰 기록도, 이 값으로 도킹한 기록도 없다.
- `pode_dock` 설정에는 로봇마다 다른 값이 없다. 카메라 앞뒤 거리 `camera_offset_x_m`은 세 로봇 모두 0.0이다.
- pode1 · pode2도 같은 파일로 도킹이 되었으므로 새 pode3도 될 수 있지만 확인된 것은 아니다. C의 첫 도킹 다가가기에서 새 pode3만 한쪽으로 치우치면 그 카메라로 보정을 다시 잰다.

**키트에서 바뀐 것:**

- `HOSTS`의 주소 뒤에 폴더를 붙일 수 있다(`pode3=pinky@192.168.2.11:ifp_1217`). `deploy.sh` · `md5_check.sh` · `robots.sh`(시작 · 정지 · 상태 · IMU 점검)가 그 폴더를 그 로봇의 홈으로 쓴다. 안 붙이면 전과 같다. 로봇에 그 폴더가 없으면 홈으로 가지 않고 실패한다.
- `deploy.sh`는 로봇에 `~/ifp_*` 묶음이 있는데 폴더를 안 적었으면 복사하지 않는다(홈에 깔려면 `INTO_HOME=1`).
- `start.sh`는 같은 로봇의 라이다를 다른 묶음이 쓰고 있으면 누구인지 찍고 시작하지 않는다(`lidar_free.sh`). `robots.sh start`는 세 대를 먼저 보고, 한 대라도 걸리면 아무 로봇도 켜지 않는다.
- `VISION_OFF="pode3"`처럼 적은 로봇에는 `VISION_LINK`를 붙이지 않는다. 검출 노드는 그대로 떠서 기록은 남는다.
- 관제 스위치 `CLEAN_HOLD_ETA`(clean_hold_eta)를 프로필에서 켤 수 있다.
