# pode_touch_guard

관제 에이전트가 시킨 움직임에만 쓰는 충돌 검사입니다. 기본은 꺼져 있습니다. 실물 키트(`tools/real_pode`)에서는 `AGENT_TOUCH=1`로 켭니다. 실물에서는 아직 켜 보지 않았습니다.

## 왜 있나

진열대에 붙어 선 로봇은 local costmap의 칸(1.25 cm)이 몸 안으로 들어와 보여, 실제로는 떨어져 있어도 늘 "이미 닿음"입니다. Nav2의 보통 검사는 그 상태에서 어떤 움직임도 보내지 않으므로, 진열대와 나란히 물러나는 것까지 거절합니다(2026-12-24 점검, `results/2026-12-23/tight_spots/README.md` 8.5절).

## 규칙

goal을 시작한 자리에서 몸과 겹쳐 보이는 칸을 적어 두고, 갈 자세마다 다음을 봅니다.

- 적어 둔 물체에 처음보다 2 mm 넘게 가까워지면 보내지 않습니다. 곧은 면(진열대 · 벽)은 면 하나로 재고, 나머지는 칸마다 잽니다.
- 처음에 겹치지 않던 칸에 닿으면 보내지 않습니다(새 물체). 곧은 면은 칸이 세 칸 안으로 이어진 데까지만 같은 물체입니다. 같은 선 위에 있어도 떨어져 있으면 새 물체로 봅니다.
- 지도 밖으로 나가거나, 지도가 없거나, 후진 동작에서 지도가 2초 넘게 안 오거나 다른 틀(odom이 아닌 것)로 오면 보내지 않습니다.

걸리면 속도 0을 내고 잠깐(기본 1초) 다시 보다가, 그대로면 실패로 끝냅니다.

`pode_fsm`도 두 가지를 봅니다. 후진하는 길이 로봇에서 5 cm 넘게 떨어져 시작하거나 로봇의 뒤쪽에서 10도 넘게 틀어져 있으면 받지 않습니다. 그리고 에이전트의 길은 받은 때의 자리로 odom 틀에 옮겨 보냅니다. 가는 중에 위치 추정(AMCL)이 1 ~ 2 cm 고쳐져도 길이 로봇의 옆으로 옮겨지지 않게 하려는 것입니다.

## 켜는 법

| 어디 | 이름 | 하는 일 |
|---|---|---|
| `nav2.launch.py` | `agent_guard:=true agent_touch:=true` | `FollowPathGuarded`를 `TouchShim`으로 감싸고 `FollowPathReverseGuarded`와 후진 동작 `backup_guarded`를 더합니다 |
| `pode_fsm.launch.py` | `guarded_backup_action:=backup_guarded` `guarded_reverse_controller_id:=FollowPathReverseGuarded` | `target_id`가 `AGENT_BACK`인 이동을 받습니다. 하나라도 비면 `NAV_UNAVAILABLE`로 거절합니다 |
| `fleet_params.yaml` | `agent_touch: true` | 에이전트가 시킨 후진을 `AGENT_BACK`으로 보냅니다. 에이전트에 묻기 전의 후진(`agent_back_first_m`)과 규칙의 후진은 그대로 보통 검사를 받습니다 |

실물 키트는 `AGENT_RECOVERY=1 AGENT_TOUCH=1` 하나로 셋을 함께 켭니다(`tools/real_pode/transport_cleaner/README.md` 7절). 로봇에서는 이 패키지만 따로 빌드합니다. 이 패키지를 빌드하지 않은 곳에서 `agent_touch:=true`를 주면 controller_server가 플러그인을 찾지 못해 뜨지 않습니다(실물 `start.sh`는 그 전에 멈춥니다).

셋을 함께 켭니다. `AGENT_BACK`을 모르는 옛 `pode_fsm`은 그 이동을 앞으로 가는 보통 이동으로 받으므로, 관제만 켜면 안 됩니다.

## 한계

- 2 mm는 goal마다 새로 셉니다. 여러 번 나눠 가면 그만큼 쌓일 수 있습니다.
- 진열대에 이어 붙어 새로 놓인 물체는 앞면에서 6 mm 넘게 튀어나와야 새 물체로 봅니다. 그보다 덜 나온 것에도 몸이 처음보다 깊이 들어가지는 않습니다.
- costmap은 몸이 덮는 칸을 매번 지웁니다(Nav2의 `footprint_clearing_enabled`). 시작한 순간 겹쳐 보이는 칸이 다 지워져 있으면 옆의 진열대를 적어 두지 못해, 나란히 가는 것도 새 물체에 닿는 것으로 보고 거절합니다(12-24 점검 3회차 H1의 F-1).
- 자세를 4 mm 간격으로 봅니다. 그 사이에 모서리가 칸 끝을 스치는 것은 놓칠 수 있습니다.
- 칸의 떨림을 6 mm까지 같은 면으로 봅니다. 진열대 면에서 8 mm쯤만 튀어나온 얇은 물체는 놓칠 수 있습니다(합성 지도 60번 중 두께 8 mm는 5번, 15 mm는 1번 놓쳤고, 10 · 12.5 · 20 mm 이상은 놓치지 않았습니다).
- 처음부터 겹쳐 보이는 물체가 실제로 닿아 있는지는 가르지 못합니다. 더 가까워지지 않게만 합니다.

## 시험

`test_touch`는 ROS 없이 도는 계산 시험이고, `test_touch_plugins`는 진짜 costmap과 RPP controller를 띄운 시험입니다(`colcon test --packages-select pode_touch_guard`).
