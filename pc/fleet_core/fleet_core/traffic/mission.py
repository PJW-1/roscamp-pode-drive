# ---- 로봇 단계, 상태, 목표 종류 상수 ----
from __future__ import annotations

from fleet_core.fleet_map.model import FILL as FILL
from fleet_core.fleet_map.model import SWAP as SWAP

# ---- 관제 단계와 고장 상태 ----
IDLE = "IDLE"
PARKED = "PARKED"
TO_PARK = "TO_PARK"
TO_WORK = "TO_WORK"
TO_OUTBOUND = "TO_OUTBOUND"
DOCKING = "DOCKING"
AT_STATION = "AT_STATION"
CLEANING = "CLEANING"
ERROR = "ERROR"
OUT_OF_SERVICE = "OUT_OF_SERVICE"
COMM_LOST = "COMM_LOST"
RECOVERING = "RECOVERING"
PLACEMENT_CONFLICT = "PLACEMENT_CONFLICT"
NO_FAULT = "NONE"
BASKET_CHECK = "BASKET_CHECK"  # 바구니 확인 대기 표시의 fault_reason 값 (C-01 F-18)
# ---- 로봇이 보고하는 주행 상태와 묶음 ----
SELF_RECOVERING = "RECOVERING"
ON_A_GOAL = ("MOVING", "DOCKING", SELF_RECOVERING)
BLOCKED = "BLOCKED"
HANDOVER = "handover"  # BLOCKED의 local_yield: 로봇이 사람 앞에서 기다릴 만큼 기다렸다(실물 PERSON_DODGE)
# 그 막힘은 관제가 다시 세지 않는다. 앞 goal의 늦은 보고를 새 goal의 것으로 읽지 않게 보고 두세 번(5 Hz)이 이어지는지만 본다
HANDOVER_S = 0.5
LOCALIZING = "LOCALIZING"
NOT_PLACEABLE = ON_A_GOAL + (BLOCKED, LOCALIZING)
# 결과를 잃은 goal을 정하는 로봇 상태(IR-62)
ROBOT_IDLE = "IDLE"
ROBOT_DOCKED = "DOCKED"
ROBOT_ESTOP = "ESTOP"  # 비상정지로 멈춘 로봇 상태 (ES-09)
# ---- 통신 끊김과 목표 실패 사유 ----
HEARTBEAT_LOST = "HEARTBEAT_LOST"
_COMM_REASON = {COMM_LOST: "NO_STATE", RECOVERING: "CHECKING_POSE"}
STALLED = "STALLED"
NOT_AT_TARGET = "NOT_AT_TARGET"
PATH_NOT_CONNECTED = "PATH_NOT_CONNECTED"
NAV_ABORTED = "NAV_ABORTED"
NAV_UNAVAILABLE = "NAV_UNAVAILABLE"
GOAL_RESULT_LOST = "GOAL_RESULT_LOST"
ROBOT_TIMEOUT = "ROBOT_TIMEOUT"
ROBOT_ERROR = "ROBOT_ERROR"  # 로봇이 상태 ERROR를 보고함 (RQ-F3)

# ---- 운행 모드 ----
RUN = "RUN"
PAUSE = "PAUSE"
STOP = "STOP"

# ---- 목표 종류 ----
MOVE = "move"
DOCK = "dock"
RETREAT = "retreat"
CLEAN = "clean"
