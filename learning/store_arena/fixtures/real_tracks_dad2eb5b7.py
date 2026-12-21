"""여러 물체 추적: 검출 자리(odom 틀)를 물체마다 등속 칼만 필터로 이어 속도와 2초 뒤 자리를 낸다 (ROS 없이 돈다).

출처: 작업 폴더의 `pinky_dynamic_v424.py`(v424)
- `_kalman_tracker`의 `CVKalman`(등속 칼만 필터)과 그 상수: 가속 표준편차 0.15 m/s², 처음 속도 표준편차 0.20 m/s,
  MAX_AGE 0.5 s, RESET_GAP 0.5 s, MIN_SAMPLES 5, MIN_DURATION 0.3 s, GATE 9.21(2차원 마할라노비스 제곱).
- `_trajectory_predictor_v416`(v416)의 등속 예측 `predict`: 지평 2.0 s, 간격 0.1 s, 측정 시각에서 지난 시간(age)만큼 앞으로.
가져오지 않은 것: 바퀴 명령, 길 계획, 절대 토픽 이름(`/human_tracking/...`), ROS 노드 부분.
바꾼 것:
- 물체 하나가 아니라 여럿을 따른다. 프레임마다 검출을 추적에 짝짓는다(게이트 안 마할라노비스 비용이 작은 것부터,
  종류가 같을 때만). 짝이 없는 검출은 새 추적, `reset_gap_s` 넘게 못 본 추적은 버린다.
- 시각은 나노초 정수 대신 초(float)로 받는다.
- 측정 표준편차 기본값을 0.01 m(출처에 "provisional"로 적힘)에서 0.05 m로 바꿨다. 검출 자리는 라이다 덩어리의
  가장 가까운 점이라 걸음마다 몇 cm 흔들리고, 0.01이면 게이트 9.21에 자주 걸려 같은 사람이 새 추적으로 갈린다.
- REJECT(게이트 밖)인 검출은 그 추적을 바꾸지 않고(출처와 같음), 다른 추적과도 짝이 없으면 새 추적이 된다.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrackParams:
    measurement_std: float = 0.05     # m (출처 0.01, 위 "바꾼 것")
    accel_std: float = 0.15           # m/s²
    initial_velocity_std: float = 0.20  # m/s
    max_age_s: float = 0.5            # 마지막 측정이 이보다 오래되면 유효하지 않음
    reset_gap_s: float = 0.5          # 이보다 오래 못 보면 추적을 버림
    min_samples: int = 5
    min_duration_s: float = 0.3
    gate: float = 9.21
    horizon_s: float = 2.0
    step_s: float = 0.1


class CVKalman:
    """상태 (x, y, vx, vy). 출처 `CVKalman`과 같은 식이고, 시각만 초로 받는다."""

    H = np.array([[1., 0., 0., 0.], [0., 1., 0., 0.]])

    def __init__(self, p: TrackParams):
        self.p = p
        self.x = self.P = self.stamp = self.start = None
        self.samples = 0
        self.R = np.eye(2) * p.measurement_std ** 2

    def initialize(self, z, stamp):
        p = self.p
        self.x = np.array([z[0], z[1], 0., 0.])
        self.P = np.diag([p.measurement_std ** 2] * 2 + [p.initial_velocity_std ** 2] * 2)
        self.stamp = self.start = stamp
        self.samples = 1

    def _predict(self, z, stamp):
        dt = stamp - self.stamp
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0.], [0., dt * dt / 2], [dt, 0.], [0., dt]])
        Q = self.p.accel_std ** 2 * (G @ G.T)
        xp = F @ self.x
        Pp = F @ self.P @ F.T + Q
        residual = np.asarray(z, dtype=float) - self.H @ xp
        S = self.H @ Pp @ self.H.T + self.R
        d2 = float(residual @ np.linalg.solve(S, residual))
        return xp, Pp, residual, S, d2

    def distance(self, z, stamp):
        """짝짓기 비용: 이 시각으로 예측한 자리와 z의 마할라노비스 제곱. 시각이 앞서지 않으면 inf."""
        if self.x is None or stamp <= self.stamp:
            return math.inf
        return self._predict(z, stamp)[4]

    def update(self, z, stamp):
        if self.x is None:
            self.initialize(z, stamp)
            return "INIT", 0., 0.
        dt = stamp - self.stamp
        if dt <= 0:
            return "OLD", dt, 0.
        if dt > self.p.reset_gap_s:
            self.initialize(z, stamp)
            return "RESET", dt, 0.
        xp, Pp, residual, S, d2 = self._predict(z, stamp)
        if d2 > self.p.gate:
            return "REJECT", dt, d2   # 마지막으로 받은 상태와 시각을 그대로 둔다
        K = np.linalg.solve(S, self.H @ Pp).T
        self.x = xp + K @ residual
        A = np.eye(4) - K @ self.H
        self.P = A @ Pp @ A.T + K @ self.R @ K.T
        self.P = (self.P + self.P.T) / 2
        self.stamp = stamp
        self.samples += 1
        return "UPDATE", dt, d2

    @property
    def ready(self):
        return (self.samples >= self.p.min_samples
                and self.stamp - self.start >= self.p.min_duration_s)


def predict(x, y, vx, vy, age, p: TrackParams):
    """출처 v416 `predict`: 측정 뒤 age초가 지난 지금부터 지평까지 간격마다 등속 자리."""
    return [(x + vx * (age + i * p.step_s), y + vy * (age + i * p.step_s))
            for i in range(round(p.horizon_s / p.step_s) + 1)]


class Track:
    def __init__(self, track_id, kind, z, stamp, p):
        self.id, self.kind = track_id, kind
        self.kf = CVKalman(p)
        self.kf.initialize(z, stamp)


class Tracker:
    """프레임(한 스캔의 검출 묶음)을 받아 추적을 잇는다. 자리는 odom 틀, 시각은 초."""

    def __init__(self, params: TrackParams | None = None):
        self.p = params or TrackParams()
        self.tracks = []
        self.next_id = 1

    def prune(self, now):
        self.tracks = [t for t in self.tracks if now - t.kf.stamp <= self.p.reset_gap_s]

    def update(self, stamp, detections):
        """detections: [(종류, x, y)] (odom 틀). 같은 종류끼리만, 비용이 작은 짝부터 정한다."""
        self.prune(stamp)
        pairs = []
        for di, (kind, x, y) in enumerate(detections):
            for ti, t in enumerate(self.tracks):
                if t.kind != kind:
                    continue
                d2 = t.kf.distance((x, y), stamp)
                if d2 <= self.p.gate:
                    pairs.append((d2, ti, di))
        pairs.sort()
        used_t, used_d = set(), set()
        for _, ti, di in pairs:
            if ti in used_t or di in used_d:
                continue
            used_t.add(ti)
            used_d.add(di)
            _, x, y = detections[di]
            self.tracks[ti].kf.update((x, y), stamp)
        for di, (kind, x, y) in enumerate(detections):
            if di not in used_d:
                self.tracks.append(Track(self.next_id, kind, (x, y), stamp, self.p))
                self.next_id += 1

    def snapshot(self, now):
        """지금(now) 남은 추적. x · y · vx · vy는 마지막 측정 시각의 추정, x2 · y2는 지금부터 지평 뒤 자리."""
        self.prune(now)
        out = []
        for t in self.tracks:
            x, y, vx, vy = (float(v) for v in t.kf.x)
            age = now - t.kf.stamp
            x2, y2 = predict(x, y, vx, vy, age, self.p)[-1]
            out.append({"id": t.id, "kind": t.kind, "x": x, "y": y, "vx": vx, "vy": vy,
                        "speed": math.hypot(vx, vy), "x2": x2, "y2": y2,
                        "valid": bool(t.kf.ready and 0.0 <= age <= self.p.max_age_s),
                        "age_s": age, "samples": t.kf.samples})
        return out


def moved(entries, tx, ty, yaw):
    """추적 목록을 다른 틀로: 자리는 돌리고 옮기고, 속도는 돌리기만 한다."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for e in entries:
        e = dict(e)
        for kx, ky in (("x", "y"), ("x2", "y2")):
            e[kx], e[ky] = tx + c * e[kx] - s * e[ky], ty + s * e[kx] + c * e[ky]
        e["vx"], e["vy"] = c * e["vx"] - s * e["vy"], s * e["vx"] + c * e["vy"]
        out.append(e)
    return out
