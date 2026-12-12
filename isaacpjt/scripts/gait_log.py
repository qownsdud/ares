"""로봇별 50 Hz 걸음 기록 + 넘어짐 직전 3 초 저장, cmd_vel 다듬기 (데모용 임시 완화책). Isaac · ROS 없이 테스트 가능.

run_go2_multi_bridge.py 가 쓴다: --gait-log <디렉터리>, --cmd-max-vx / --cmd-max-wz / --cmd-acc-vx / --cmd-acc-wz /
--cmd-deadband / --cmd-min-vx / --cmd-turn-stop (모두 기본 꺼짐), --cmd-smooth = SMOOTH 값을 한꺼번에 켬.
"""
import csv
import json
import math
import os
from collections import deque

FEET = ("FL", "FR", "RL", "RR")
JOINTS = tuple(f"{leg}_{j}" for j in ("hip", "thigh", "calf") for leg in FEET)       # 정책 관절 순서
FIELDS = (["t", "rtf", "cmd_rx", "raw_vx", "raw_vy", "raw_wz", "cmd_vx", "cmd_vy", "cmd_wz", "x", "y", "z", "roll_deg", "pitch_deg",
           "yaw_deg", "tilt_deg", "vx_b", "vy_b", "vz_b", "wx_b", "wy_b", "wz_b", "clear_mean", "clear_min"]
          + [f"contact_{f}" for f in FEET] + [f"tau_{j}" for j in JOINTS] + ["tau_ratio_max", "tau_sat"]
          + [f"act_{j}" for j in JOINTS])

TILT_GZ = -0.25          # 몸 아래 방향 중력 성분이 이보다 크면 넘어짐 (기울기 75.5 도)
LOW_Z, CROUCH_Z, CROUCH_S = 0.05, 0.21, 2.0


def rpy_deg(R):
    """회전행렬 (몸 → 세상) → roll, pitch, yaw [deg]"""
    pitch = -math.asin(max(-1.0, min(1.0, float(R[2][0]))))
    return (math.degrees(math.atan2(float(R[2][1]), float(R[2][2]))), math.degrees(pitch),
            math.degrees(math.atan2(float(R[1][0]), float(R[0][0]))))


def tilt_deg(grav_z):
    return math.degrees(math.acos(max(-1.0, min(1.0, -float(grav_z)))))


def fall_reasons(grav_z, z, crouch_s):
    """브리지 넘어짐 조건 중 걸린 것 (빈 목록 = 넘어지지 않음)."""
    out = []
    if float(grav_z) > TILT_GZ:
        out.append(f"기울기 {tilt_deg(grav_z):.0f}도 > {math.degrees(math.acos(-TILT_GZ)):.1f}도")
    if float(z) < LOW_Z:
        out.append(f"높이 {float(z):.3f} m < {LOW_Z} m")
    if crouch_s >= CROUCH_S:
        out.append(f"높이 {CROUCH_Z} m 미만이 {crouch_s:.1f} s 계속")
    return out


# --cmd-smooth [이름] 이 켜는 값
SMOOTH = {
    "full": {"max_vx": 0.5, "max_wz": 0.6, "acc_vx": 0.5, "acc_wz": 1.0, "deadband": 0.05, "min_vx": 0.3, "turn_stop": 0.4},
    # 느린 구간 건너뛰기와 상한만. 변화율 제한 · 제자리 회전 규칙 없음 (명령을 천천히 올리면 선 채로 얼어붙는 일이 있었다)
    "skip-only": {"max_vx": 0.5, "max_wz": 0.6, "min_vx": 0.3},
    # skip-only + 제자리 회전 대신 걸으면서 돌기 (nvidia 정책이 제자리 회전 명령에 얼어붙는 것을 피함).
    # 회전 반경 약 0.43 / 0.55 = 0.8 m → 유턴은 옆으로 1.6 m 가 필요하다 (벽 · 잔해를 보고 피하지는 않음)
    "skip-arc": {"max_vx": 0.5, "max_wz": 0.55, "min_vx": 0.3, "arc_vx": 0.43},
}


class CmdShaper:
    """cmd_vel 다듬기. 0 = 그 기능 끔, 모두 0 이면 입력을 그대로 돌려준다.

    nvidia 정책은 0.15~0.25 m/s 로 걸으면 평지에서도 넘어진다 → 그 구간의 명령을 아예 내지 않는다.
      deadband   축마다 |값| 이 이하이면 0
      max_*      최대 속도
      min_vx     0 < |vx| < min_vx 는 절반 이상이면 min_vx, 아니면 0. 출발은 0 → min_vx, 정지는 바로 0 (중간 값 없음)
      turn_stop  |wz| (입력 또는 출력) 가 이보다 크면 vx = 0 (제자리 회전)
      arc_vx     돌아야 할 때 (|wz| > 0.4, 또는 vx = 0 인데 |wz| > 0.1) vx 를 이 값 이상으로 (후진 명령은 그대로)
      acc_vx     vx 변화율 제한. min_vx 가 있으면 |vx| ≥ min_vx 안에서만
      acc_wz     회전 변화율 제한
    """

    KEYS = ("max_vx", "max_wz", "acc_vx", "acc_wz", "deadband", "min_vx", "turn_stop", "arc_vx")
    ARC_WZ, ARC_WZ_STILL = 0.4, 0.1

    def __init__(self, max_vx=0.0, max_wz=0.0, acc_vx=0.0, acc_wz=0.0, deadband=0.0, min_vx=0.0, turn_stop=0.0,
                 arc_vx=0.0):
        vals = (max_vx, max_wz, acc_vx, acc_wz, deadband, min_vx, turn_stop, arc_vx)
        if any(not math.isfinite(v) or v < 0.0 for v in vals):
            raise ValueError("--cmd-* 값은 0 이상")
        if max_vx and min_vx > max_vx:
            raise ValueError("--cmd-min-vx 가 --cmd-max-vx 보다 큼")
        if arc_vx and (turn_stop or (max_vx and arc_vx > max_vx)):
            raise ValueError("--cmd-arc-vx 는 --cmd-turn-stop 과 같이 쓸 수 없고 --cmd-max-vx 이하여야 함")
        for k, v in zip(self.KEYS, vals):
            setattr(self, k, float(v))
        self.enabled = any(vals)
        self.prev = (0.0, 0.0, 0.0)

    def reset(self):
        self.prev = (0.0, 0.0, 0.0)

    @staticmethod
    def _slew(prev, target, acc, dt):
        return prev + max(-acc * dt, min(acc * dt, target - prev)) if acc else target

    def update(self, cmd, dt):
        vx, vy, wz = (float(v) for v in cmd)
        if not self.enabled:
            return vx, vy, wz
        if self.deadband:
            vx, vy, wz = (0.0 if abs(v) <= self.deadband else v for v in (vx, vy, wz))
        if self.max_wz:
            wz = max(-self.max_wz, min(self.max_wz, wz))
        if self.max_vx:
            vx, vy = (max(-self.max_vx, min(self.max_vx, v)) for v in (vx, vy))
        wz_out = self._slew(self.prev[2], wz, self.acc_wz, dt)
        if self.turn_stop and max(abs(wz), abs(wz_out)) > self.turn_stop:
            vx = 0.0
        if self.arc_vx and vx >= 0.0 and abs(wz) > (self.ARC_WZ if vx else self.ARC_WZ_STILL):
            vx = max(vx, self.arc_vx)
        if self.min_vx:
            if abs(vx) < self.min_vx:
                vx = math.copysign(self.min_vx, vx) if abs(vx) >= 0.5 * self.min_vx - 1e-9 else 0.0
            if vx:                            # 같은 방향으로 이미 걷고 있지 않으면 min_vx 에서 시작
                sign = math.copysign(1.0, vx)
                vx = sign * self._slew(max(self.min_vx, sign * self.prev[0]), abs(vx), self.acc_vx, dt)
        else:
            vx = self._slew(self.prev[0], vx, self.acc_vx, dt)
        self.prev = (vx, self._slew(self.prev[1], vy, self.acc_vx, dt), wz_out)
        return self.prev

    def describe(self):
        return ", ".join(f"{k}={getattr(self, k):g}" for k in self.KEYS if getattr(self, k)) or "끔 (입력 그대로)"


class GaitLog:
    """<dir>/<ns>_50hz.csv 에 정책 스텝마다 한 줄. fall() 은 직전 window 초를 <dir>/falls/<ns>_fall<N>.csv · .json 으로 저장."""

    def __init__(self, directory, ns, window=3.0, flush_every=50):
        self.dir, self.ns, self.window, self.flush_every = directory, ns, float(window), int(flush_every)
        os.makedirs(os.path.join(directory, "falls"), exist_ok=True)
        self.path = os.path.join(directory, f"{ns}_50hz.csv")
        self._f = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(FIELDS)
        self.buf = deque()
        self.rows = 0

    @staticmethod
    def _cell(v):
        return "" if v is None else f"{v:.4f}" if isinstance(v, float) else v

    def add(self, row):
        """row: FIELDS 이름 → 값 (없는 값은 빈 칸)"""
        cells = [self._cell(row.get(k)) for k in FIELDS]
        self._w.writerow(cells)
        self.rows += 1
        if self.rows % self.flush_every == 0:
            self._f.flush()
        self.buf.append((float(row["t"]), cells))
        while self.buf and self.buf[0][0] < float(row["t"]) - self.window:
            self.buf.popleft()

    def fall(self, n, t, reasons, extra=None):
        """넘어진 순간까지의 기록을 따로 저장하고 버퍼를 비운다. 반환: CSV 경로"""
        base = os.path.join(self.dir, "falls", f"{self.ns}_fall{n}")
        with open(base + ".csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(FIELDS)
            w.writerows(c for _t, c in self.buf)
        with open(base + ".json", "w", encoding="utf-8") as fh:
            json.dump({"robot": self.ns, "n": n, "t": round(float(t), 3), "reasons": reasons, "rows": len(self.buf),
                       **(extra or {})}, fh, ensure_ascii=False, indent=1)
        self.buf.clear()
        self._f.flush()
        return base + ".csv"

    def close(self):
        if not self._f.closed:
            self._f.close()
