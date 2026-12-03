# 로봇 CPU 확인 목록 (pode2, 2026-12-04 아침, 사용자가 로봇에서 직접 실행)

- 아래 표의 명령은 모두 읽기만 한다. 로봇 설정 · 파일을 바꾸지 않는다. 다만 3 · 4절과 1 · 5절의 "띄운 뒤" 확인에는 스택이 떠 있어야 한다. 스택을 띄우는 `start.sh`는 읽기 명령이 아니다(로그 · pid 파일을 쓰고 노드를 띄운다). 판 준비로 어차피 띄울 때 함께 보거나, 따로 띄울지는 사용자가 정한다. 바꾸는 일은 `docs/cpu_trim_plan_2026-12-04.md` 6절에 계획만 있고 사용자가 정한다.
- 배경과 수치: `docs/cpu_trim_usage_2026-12-04.md`. 결과는 이 문서 끝 표에 적어 두면 판 기록에 옮긴다.
- 언제: 1 · 5절은 스택을 띄우기 전과 띄운 뒤(판이 아닐 때) 두 번, 2절은 아무 때나, 3 · 4절은 스택을 띄운 뒤 판이 아닐 때 한다. `ros2` 명령도 로봇 CPU를 쓰므로 판 도중에는 하지 않는다.
- 스택 띄우기(판이 아닐 때): `cd ~/nav2fleet_real && DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708`, 끝나면 `./stop.sh`. 로봇이 움직이지 않게 goal을 보내지 않는다.
- `ros2` 명령 앞에: `cd ~/nav2fleet_real && SUPER=1 source env.sh` (전체 그래프를 보는 터미널. PC 디스커버리 서버가 떠 있어야 한다).

## 1. `python3`와 바쁜 프로세스의 정체

| 명령 | 보는 것 | 결과로 정하는 것 |
|---|---|---|
| `ps -eo pid,ppid,etimes,pcpu,args --sort=-pcpu \| head -30` | 명령줄까지 보이는 상위 프로세스 | 12-03 top의 이름만 보이던 프로세스가 무엇인지 |
| `ps -eo pid,ppid,etimes,pcpu,args \| grep -E '[p]ython3'` | `python3` 프로세스 전부와 명령줄 | 스택 없을 때 남는 `python3`(12-03 C1 pid 1403 · 2034 같은 것)가 무엇인지. 스택을 띄운 뒤에는 `cmd_watchdog.py`가 보여야 한다(`real_pode.launch.py:144`) |
| `for p in $(pgrep -x python3); do echo "$p $(cat /proc/$p/cgroup)"; done` | `python3`가 어느 systemd 서비스 · 세션에 속하는지 | 부팅 때 뜨는 `python3`를 서비스로 끌 수 있는지, 데스크톱 세션에 딸린 것인지 |
| `systemctl status $(pgrep -x python3 \| head -1) --no-pager` | 위 프로세스의 서비스 이름 | 같다 |

- 판 도중의 `cpu_log.py`는 `order_g.sh`가 띄운다(`python3 cpu_log.py --out logs/cpu_<TAG>.csv ...`). 판 중이 아니면 보이지 않는 것이 맞다. 12-03 C1의 pid 3236 · C2의 6543이 이것이라는 것은 띄운 순서로 본 [추측]이다.

## 2. `joint_state_publisher` · `battery_publisher`를 누가 띄우나

| 명령 | 보는 것 | 결과로 정하는 것 |
|---|---|---|
| `cat "$(ros2 pkg prefix --share pinky_bringup)/launch/bringup_robot.launch.xml"` | 제조사 bringup이 들이는 launch와 노드 | `upload_robot.launch.py`를 들이는지, `battery_publisher`를 직접 띄우는지 |
| `cat "$(ros2 pkg prefix --share pinky_description)/launch/upload_robot.launch.py"` | `robot_state_publisher` · `joint_state_publisher`와 그 인자(`source_list`, `rate`) | `joint_state_publisher`를 이 파일에서 띄우는지. 계획 6절 (가) · (나) 중 무엇이 쉬운지 |
| `md5sum "$(ros2 pkg prefix --share pinky_bringup)/launch/bringup_robot.launch.xml" "$(ros2 pkg prefix --share pinky_description)/launch/upload_robot.launch.py"` | PC가 읽은 사본과 같은지 | 같으면 `docs/cpu_trim_usage_2026-12-04.md`의 사본 기준 [추측]을 [확정]으로 올린다. 사본 md5: `bringup_robot.launch.xml` `28a481f7ea2cd324b3b81d134f7ba7dd`, `upload_robot.launch.py` `a38f7f5ad1f83a4e38d7e6eab19a75e5` |
| `python3 -c "import pinky_bringup.bringup as b, pinky_bringup.battery_publisher as p; print(b.__file__, p.__file__)"` 뒤 그 두 파일 `md5sum` | 제조사 구동부 · 배터리 노드 소스 | 사본 md5: `bringup.py` `d3bc8816a6c5752a3f14f64bc3b5d3cd`, `battery_publisher.py` `e3eb4fccfc64b24b28d01e946b598e62`. 같으면 bringup이 `left_wheel_joint` 이름으로 `/joint_states`를 낸다는 것을 [확정]으로 올린다 |
| `cd ~/pinky_pro && git log -1 --format='%H %ci' 2>/dev/null; git status --short 2>/dev/null \| head` | 로봇 제조사 소스의 커밋과 손댄 파일 | 사본(`014a09f2`)과 같은 판인지 |
| (스택을 띄운 뒤) `pgrep -af 'joint_state_publisher\|battery_publisher\|robot_state_publisher'` | 세 노드의 명령줄과 `--ros-args` 인자 | 실제로 받은 이름공간 · 인자 |

## 3. `/joint_states`를 누가 내고 누가 받나 (스택을 띄운 뒤)

| 명령 | 보는 것 | 결과로 정하는 것 |
|---|---|---|
| `ros2 topic info -v /pode2/joint_states --no-daemon` | 낸 쪽(예상: `pinky_bringup`, `joint_state_publisher`)과 받는 쪽(예상: `robot_state_publisher`, `joint_state_publisher`) | 받는 쪽에 그 둘 밖의 노드가 있으면 `joint_state_publisher`를 끄기 전에 그 노드가 무엇인지 본다 |
| `ros2 topic echo /pode2/joint_states --once --no-daemon` 을 몇 번 | 메시지의 `name` 목록 | `left_wheel_joint`(bringup)와 `l_wheel_joint`(JSP)가 섞여 오는지. URDF 이름과 맞는 쪽은 JSP뿐인지 |
| `ros2 topic info -v /pode2/robot_description --no-daemon` | URDF를 받는 노드 | 제조사 도구가 URDF를 쓰는지 |
| `ros2 node list --no-daemon` | 떠 있는 노드 전체 | 우리 launch 밖의 노드(제조사 서비스 등)가 같은 이름공간에 있는지 |

- 판단: 받는 쪽이 `robot_state_publisher`와 `joint_state_publisher` 자신뿐이면, `joint_state_publisher`를 꺼도 잃는 것은 바퀴 · 캐스터 링크 TF뿐이다(`docs/cpu_trim_usage_2026-12-04.md` 2.3 · 2.4절).

## 4. TF 메시지 구성 (스택을 띄운 뒤, 선택)

| 명령 | 보는 것 | 결과로 정하는 것 |
|---|---|---|
| `timeout 5 ros2 topic echo /pode2/tf --no-daemon \| grep -cE '^transforms: \[\]'` 와 `timeout 5 ros2 topic echo /pode2/tf --no-daemon \| grep -c child_frame_id` | 빈 TF 메시지가 있는지 | 12-03 bag의 빈 TF 14.7/s가 지금도 나는지. 누가 내는지는 `ros2 topic info -v /pode2/tf --no-daemon`의 낸 쪽 목록으로 좁힌다 |

## 5. 기본 부팅 대상과 데스크톱 관련 서비스

| 명령 | 보는 것 | 결과로 정하는 것 |
|---|---|---|
| `systemctl get-default` | `graphical.target`인지 `multi-user.target`인지 | 데스크톱을 끄는 안(계획 6절)이 해당하는지 |
| `loginctl list-sessions` 와 `loginctl show-session $(loginctl list-sessions --no-legend \| awk 'NR==1{print $1}') -p Type -p Class -p Service` | 열린 로그인 세션(자동 로그인된 데스크톱 세션이 있는지) | `gnome-shell`이 자동 로그인 세션에서 도는지 |
| `systemctl list-units --type=service --state=running --no-pager` | 도는 서비스 전부 | 데스크톱 · 블루투스 · 그 밖에 판에 필요 없는 서비스 후보 |
| `systemctl status gdm3 display-manager plymouth-quit-wait.service plymouth-quit.service bluetooth --no-pager` | 화면 관리자, 부팅 화면(plymouth), 블루투스 상태 | 12-03 top에서 `plymouthd`가 부팅 뒤에도 3.1 %를 쓴 까닭(부팅 화면이 끝나지 않았는지) |
| `ps -eo pid,etimes,pcpu,args --sort=-pcpu \| grep -E '[g]nome-shell\|[p]olkitd\|[d]bus-daemon\|[b]luetoothd\|[p]lymouthd\|[w]ireplumber'` | 데스크톱 · 시스템 프로세스와 쓰는 CPU | 스택 없이도 그만큼 쓰는지 |
| `journalctl --list-boots --no-pager \| tail -3` | 지난 부팅 기록이 남는지 | 아래 명령으로 12-03 판 시각을 볼 수 있는지 |
| `journalctl -b -1 --since "20:14" --until "20:16:10" --no-pager -o short-precise \| grep -E 'sshd\|logind\|polkit\|New session\|Removed session' \| head -60` (12-03 C1 판이 지난 부팅에 있을 때) | ssh 접속마다 `systemd-logind` 새 세션 · `polkitd`가 찍혔는지 | README 8절 [추측](ssh 새 로그인 → logind · polkit · D-Bus)을 확정할 근거. 지난 부팅이 그 판이 아니면 건너뛴다 |
| `sshd -T 2>/dev/null \| grep -iE '^(usepam\|maxsessions)'` (권한이 없으면 `grep -iE '^(UsePAM\|MaxSessions)' /etc/ssh/sshd_config`) | PAM 사용, 한 접속당 세션 수 | `SSH_MUX=1`(접속 공유)이 서버에서 허용되는지 |

## 6. 결과 적는 칸

| 절 | 결과 | 정한 것 |
|---|---|---|
| 1 `python3` 정체 | | |
| 2 launch 출처 · md5 | | |
| 3 `/joint_states` 구독자 · 이름 | | |
| 4 빈 TF | | |
| 5 부팅 대상 · 데스크톱 · ssh 세션 | | |
