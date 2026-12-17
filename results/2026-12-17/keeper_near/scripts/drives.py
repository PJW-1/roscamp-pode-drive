# ---- 재생할 달림: 운반 로봇이 홀 목표(nav_goal)로 달린 때(로봇 시계). bag의 첫 plan과 마지막 plan 시각이다 ----
import datetime

S8, D16 = "results/2026-12-14/real_s8_integrated", "results/2026-12-16/real_1216"
Q2, P2 = (1.66, 0.15), (0.38, 0.24)
# 판: (날짜, 운반 로봇, 청소 로봇, 로봇 bag, PC bag)
RUNS = {"s8": ("2026-12-14", "pode3", "pode2", f"{S8}/robot/pode3/1214_s8_run1/1214_s8_run1_0.mcap.zst",
               f"{S8}/pc_bag/bag_pc_1214_s8_run1_0.mcap.zst")}
RUNS.update({t: ("2026-12-16", r, "pode2", f"{D16}/robot/{r}/1216_{t}/1216_{t}_0.mcap.zst",
                 f"{D16}/pc_bag_1216_{t}/pc_bag_1216_{t}_0.mcap.zst")
             for t, r in (("na3", "pode3"), ("na4", "pode3"), ("na5", "pode3"), ("na6", "pode1"), ("fix1", "pode1"))})
_TIMES = {"s8": (("20:16:52.6", "20:17:04.9", Q2), ("20:18:28.0", "20:19:02.0", Q2), ("20:20:26.6", "20:20:34.4", P2),
                 ("20:21:17.3", "20:21:35.0", Q2), ("20:23:03.3", "20:23:51.5", Q2)),
          "na3": (("16:31:51.9", "16:32:02.8", Q2), ("16:33:25.3", "16:33:45.5", Q2)),
          "na4": (("16:45:41.4", "16:45:52.4", Q2), ("16:47:36.5", "16:47:59.8", Q2)),
          "na5": (("17:54:36.4", "17:54:57.4", Q2), ("17:56:22.8", "17:56:45.5", Q2)),
          "na6": (("18:31:24.6", "18:31:42.4", Q2), ("18:33:29.8", "18:33:51.4", Q2), ("18:35:15.9", "18:35:34.2", Q2),
                  ("18:37:00.6", "18:37:14.6", Q2), ("18:38:51.4", "18:38:56.8", P2)),
          "fix1": (("20:20:10.0", "20:20:22.5", Q2), ("20:22:06.6", "20:22:26.7", Q2))}


def _at(day, text):
    zone = datetime.timezone(datetime.timedelta(hours=9))
    return datetime.datetime.strptime(f"{day} {text}", "%Y-%m-%d %H:%M:%S.%f").replace(tzinfo=zone).timestamp()


# 달림 이름(판-번호) → (판, 첫 요청, 마지막 요청, 목표)
DRIVES = {f"{run}-{i}": (run, _at(RUNS[run][0], a), _at(RUNS[run][0], b), goal)
          for run, rows in _TIMES.items() for i, (a, b, goal) in enumerate(rows, 1)}
CELLS = (("off", "끔(KEEP_TIMED=1)", 0.0), ("on", "켬(KEEP_NEAR_M=0.5)", 0.5))
PHASES = (0.0, 0.2, 0.4, 0.6, 0.8)
