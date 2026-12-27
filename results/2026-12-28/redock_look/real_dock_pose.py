# 실물 도킹 상태 기계(pode_dock DockFsm)를 실패한 자세에서 닫힌 고리로 돌려 본다 (ROS · 카메라 영상 없음)
import math, sys
sys.path[:0] = ['pode/pode_dock/test', 'pode/pode_dock']
import conftest as C
from pode_dock import geometry as g
CAM, HALF = 0.033, math.radians(31.0)
class Sim(C.Sim):
    def visible(self):
        cx, cy = self.x + CAM*math.cos(self.yaw), self.y + CAM*math.sin(self.yaw); out = []
        for m in self.markers:
            dx, dy = m.x - cx, m.y - cy
            fwd, left = math.cos(self.yaw)*dx + math.sin(self.yaw)*dy, -math.sin(self.yaw)*dx + math.cos(self.yaw)*dy
            h = g.wrap(self.yaw - (m.facing + math.pi))
            if fwd > 0.03 and abs(math.atan2(left, fwd)) < HALF and abs(h) < math.radians(60):
                out.append(C.make_pose(m.id, fwd, -left, h))
        return tuple(out)
def run(name, x, y, deg):
    s = Sim([C.Marker(1, 1.98, 0.475, math.pi)], x, y, math.radians(deg), params=C.DockParams(dock_markers=['WORK:1']))
    lo = hi = math.degrees(s.yaw); found = None; r = None; east = 0
    while r is None and s.t < 300:
        r = s.tick().result; d = math.degrees(s.yaw)
        if found is None:
            lo, hi = min(lo, d), max(hi, d)
            if s.fsm.phase != 'SEARCH': found = s.t - 100
        east = max(east, s.x)
    print(f'{name}: ({x},{y}) {deg}deg -> ok={r.success} {r.reason} phase={r.phase} {s.t-100:.1f}s, marker found at {found} s, searched {lo:.0f}..{hi:.0f} deg, end ({s.x:.3f},{s.y:.3f}) {math.degrees(s.yaw):.0f}, max x {east:.3f}')
run('failed pose', 1.825, 0.432, -10)
run('1 deg worse', 1.825, 0.432, -11)
run('3 deg worse', 1.825, 0.432, -13)
run('W_F exact', 1.82, 0.475, 0)
run('faces marker', 1.825, 0.432, math.degrees(math.atan2(.043, .155)))
