# pode_touch_guard

관제 에이전트가 시킨 움직임에만 쓰는 충돌 검사입니다. 기본은 꺼져 있고, 지금은 시뮬에서만 켭니다. 실물 키트(`tools/real_pode`)에는 켜는 스위치가 없습니다.

## 왜 있나

진열대에 붙어 선 로봇은 local costmap의 칸(1.25 cm)이 몸 안으로 들어와 보여, 실제로는 떨어져 있어도 늘 "이미 닿음"입니다. Nav2의 보통 검사는 그 상태에서 어떤 움직임도 보내지 않으므로, 진열대와 나란히 물러나는 것까지 거절합니다(2026-12-24 점검, `results/2026-12-23/tight_spots/README.md` 8.5절).

## 규칙

goal을 시작한 자리에서 몸과 겹쳐 보이는 칸을 적어 두고, 갈 자세마다 다음을 봅니다.

- 적어 둔 물체에 처음보다 2 mm 넘게 가까워지면 보내지 않습니다. 곧은 면(진열대 · 벽)은 면 하나로 재고, 나머지는 칸마다 잽니다.
- 처음에 겹치지 않던 칸에 닿으면 보내지 않습니다(새 물체).
- 지도 밖으로 나가거나 지도가 없으면 보내지 않습니다.

걸리면 속도 0을 내고 잠깐(기본 1초) 다시 보다가, 그대로면 실패로 끝냅니다.

## 켜는 법

| 어디 | 이름 | 하는 일 |
|---|---|---|
| `nav2.launch.py` | `agent_guard:=true agent_touch:=true` | `FollowPathGuarded`를 `TouchShim`으로 감싸고 `FollowPathReverseGuarded`와 후진 동작 `backup_guarded`를 더합니다 |
| `pode_fsm.launch.py` | `guarded_backup_action:=backup_guarded` `guarded_reverse_controller_id:=FollowPathReverseGuarded` | `target_id`가 `AGENT_BACK`인 이동을 받습니다. 하나라도 비면 `NAV_UNAVAILABLE`로 거절합니다 |
| `fleet_params.yaml` | `agent_touch: true` | 에이전트가 시킨 후진을 `AGENT_BACK`으로 보냅니다. 에이전트에 묻기 전의 후진(`agent_back_first_m`)과 규칙의 후진은 그대로 보통 검사를 받습니다 |

셋을 함께 켭니다. `AGENT_BACK`을 모르는 옛 `pode_fsm`은 그 이동을 앞으로 가는 보통 이동으로 받으므로, 관제만 켜면 안 됩니다.

## 한계

- 칸의 떨림을 6 mm까지 같은 면으로 봅니다. 진열대 면에서 8 mm쯤만 튀어나온 얇은 물체는 놓칠 수 있습니다(합성 지도 60번 중 두께 8 mm는 5번, 15 mm는 1번 놓쳤고, 10 · 12.5 · 20 mm 이상은 놓치지 않았습니다).
- 처음부터 겹쳐 보이는 물체가 실제로 닿아 있는지는 가르지 못합니다. 더 가까워지지 않게만 합니다.

## 시험

`test_touch`는 ROS 없이 도는 계산 시험이고, `test_touch_plugins`는 진짜 costmap과 RPP controller를 띄운 시험입니다(`colcon test --packages-select pode_touch_guard`).
