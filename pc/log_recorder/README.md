# log_recorder (로그 기록 노드)

고른 ROS 2 토픽을 로그 DB(TimescaleDB)에 기록합니다. 기록 노드가 멈추거나 DB가 끊겨도 운영에는 영향이 없고(IR-55), 기록 노드의 콜백은 DB를 기다리지 않습니다(IR-31). 설계는 `docs/설계/로그_기록_서비스_기술_조사.md` 7장(`LG-nn`)입니다.

## 준비

```bash
bash tools/db/setup_logdb_secrets.sh                       # 처음 한 번: 비밀번호 · ~/.pgpass · ~/.pg_service.conf
docker compose -f design/logdb/compose.yaml up -d          # 로그 DB 켜기 (자세히: design/logdb/README.md)
```

## 실행

ROS와 `install/setup.bash`를 `source`한 뒤 가상환경을 켜고, 서비스 브리지처럼 모듈로 실행합니다(`ros2 run` 아님. `docs/개발_규칙.md` "가상환경").

```bash
source /opt/ros/jazzy/setup.bash && source "$IPONIC_WS/install/setup.bash"
source ~/venv/iponic/bin/activate
iponic_local                                   # 또는 iponic_real (net_ds.sh)
IPONIC_LOGDB_DSN=service=ifp_log python -m log_recorder.main
# 선택: --config 설정.yaml  --contract contract.yaml
```

- `IPONIC_LOGDB_DSN`이 없거나 설정이 틀리면(토픽 51개 이상, 같은 토픽 두 번 등) ROS를 켜기 전에 이유를 출력하고 종료 코드 2로 끝납니다.
- Ctrl-C · SIGTERM이면 남은 줄을 쓰고 `recorder_log`에 STOP을 남긴 뒤 끝납니다.

기록을 보는 방법(호스트에 psql이 없어도 됨):

```bash
docker compose -f design/logdb/compose.yaml exec -T db psql -U log_reader -d ifp_log \
  -c "SELECT topic, count(*) FROM topic_log GROUP BY 1"
```

호스트에 psql이 있으면 `psql service=ifp_log_reader -c "..."`도 됩니다.

## 설정 (`config/topics.yaml`)

| 칸 | 뜻 |
|---|---|
| `topics` | 항목 목록. 항목마다 `key` 또는 `name` 중 하나 |
| `key` | contract 키. 이름 틀(`{robot}` 등)을 모두 펼치고, 이름 · 타입 · QoS는 contract에서 읽음 |
| `name` | contract 밖 토픽(`/rosout` 등). `type`과 `qos`(프로필 이름 또는 `{reliability, durability, depth}`)를 모두 적음 |
| `state` | `true`면 상태 토픽: 값이 바뀔 때와 1초마다 한 번만 기록. 생략하면 받은 것 모두 기록 |
| `min_level` | `rcl_interfaces/msg/Log`에만. 이 수준 이상만 기록(`/rosout`은 30 = WARN) |
| `max_topics` | 펼친 토픽 수 한도. 기본 · 상한 모두 50. 넘으면 켜지지 않음 |

상태 토픽 더하기: 해당 항목에 `state: true` 한 줄을 적습니다(QoS로 짐작하지 않음).

```yaml
  - key: arm_state
    state: true
```

`system_mode` 토픽은 설정에 없어도 늘 구독해 행의 `system_mode`(`NORMAL` · `TEST` · `UNKNOWN`)에 씁니다. 설정에 없으면 기록하지는 않습니다. `heartbeat`는 기록하지 않습니다(R-05).

## 시험

```bash
source /opt/ros/jazzy/setup.bash && source "$IPONIC_WS/install/setup.bash"
IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest pc/log_recorder/test design/logdb/tests -q
```

`IFP_LOGDB_ADMIN_DSN`이 없으면 DB 시험은 건너뜁니다. rclpy 시험은 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`와 개인 도메인(87)에서 돕니다.
