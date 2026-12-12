"""정책 확인용 고정 명령 순서와 걸음 지표 (순수 numpy, Isaac Lab · 병원 브리지 공용).

명령 순서 (시뮬레이션 시간, 합 105 s)
  ① stop     0 ~ 10 s   (0, 0, 0)
  ② straight 10 ~ 30 s  vx 0.5 m/s
  ③ pause    30 ~ 35 s  (0, 0, 0)
  ④ turn     35 ~ 45 s  wz 0.5 rad/s
  ⑤ idle     45 ~ 105 s (0, 0, 0)  명령 0 으로 60 s: 밀린 거리

지표 (로봇별, 정책 스텝 50 Hz 표본)
  straight_v      ② 에서 몸체 x 속도 평균 [m/s] (처음 2 s 는 가속 구간이라 뺌), straight_err = straight_v - 0.5
  straight_world_v ② 에서 world 이동 거리 / 시간 (옆으로 간 것 포함 안 함: 시작 방향 성분)
  veer_deg        ② 동안 실제 이동 방향이 시작 방향에서 옆으로 휜 각도 = atan2(옆 이동, 앞 이동)
  heading_drift_deg ② 동안 몸 yaw 변화
  turn_ratio      ④ 의 yaw 속도 평균 (처음 1 s 뺌) / 0.5
  idle_drift_m    ⑤ 시작 → 끝 수평 이동 거리, idle_yaw_deg 같은 구간 yaw 변화
  falls           넘어짐 (종료) 횟수
  slip_m_per_m    디딤 중 발 수평 이동 거리 합 / 발 수 / 몸이 움직인 거리 (②),
                  디딤 판정: 접촉 힘 > 1 N (Isaac Lab ContactSensor · 브리지는 PhysX contact report)
                  slip_stand_m: ①③⑤ (서 있는 구간) 의 디딤 중 발 미끄러짐 합 / 발 수
"""
import csv
import math

PHASES = (
    ("stop", 0.0, 10.0, (0.0, 0.0, 0.0)),
    ("straight", 10.0, 30.0, (0.5, 0.0, 0.0)),
    ("pause", 30.0, 35.0, (0.0, 0.0, 0.0)),
    ("turn", 35.0, 45.0, (0.0, 0.0, 0.5)),
    ("idle", 45.0, 105.0, (0.0, 0.0, 0.0)),
)
TOTAL_S = PHASES[-1][2]
STRAIGHT_V = 0.5
TURN_W = 0.5
CONTACT_FORCE_N = 1.0


def phase_at(t):
    """시뮬레이션 시간 t [s] → (이름, 명령 (vx, vy, wz)). 끝나면 ('done', 0)."""
    for name, a, b, cmd in PHASES:
        if a <= t < b:
            return name, cmd
    return "done", (0.0, 0.0, 0.0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GaitRecorder:
    """로봇 한 대의 표본을 모아 지표를 낸다. add() 를 정책 스텝마다 부른다."""

    def __init__(self, name):
        self.name = name
        self.rows = []          # (t, phase, x, y, yaw, vx_b, vy_b, wz, z)
        self.falls = 0
        self.slip = {}          # phase → 디딤 중 발 미끄러짐 합 [m]
        self.slip_samples = {}  # phase → 디딤 표본 수
        self.n_feet = 4

    def add(self, t, x, y, yaw, vx_b, vy_b, wz, z):
        self.rows.append((t, phase_at(t)[0], float(x), float(y), float(yaw), float(vx_b), float(vy_b),
                          float(wz), float(z)))

    def add_slip(self, t, foot_speeds, stance, dt):
        """foot_speeds: 발 수평 속도 [m/s] (발 개수만큼), stance: 디딤 여부 (bool) 또는 접촉 힘 [N]."""
        ph = phase_at(t)[0]
        self.n_feet = len(foot_speeds)
        for v, f in zip(foot_speeds, stance):
            if (f is True) or (not isinstance(f, bool) and f > CONTACT_FORCE_N):
                self.slip[ph] = self.slip.get(ph, 0.0) + float(v) * dt
                self.slip_samples[ph] = self.slip_samples.get(ph, 0) + 1

    def fell(self):
        self.falls += 1

    def _phase(self, name, skip=0.0):
        a = next(p[1] for p in PHASES if p[0] == name)
        return [r for r in self.rows if r[1] == name and r[0] >= a + skip]

    def summary(self):
        out = {"robot": self.name, "falls": self.falls}
        st = self._phase("straight", skip=2.0)
        if len(st) > 2:
            out["straight_v"] = sum(r[5] for r in st) / len(st)
            out["straight_err"] = out["straight_v"] - STRAIGHT_V
            out["straight_vy_rms"] = math.sqrt(sum(r[6] ** 2 for r in st) / len(st))
            full = self._phase("straight")
            x0, y0, yaw0 = full[0][2], full[0][3], full[0][4]
            dx, dy = full[-1][2] - x0, full[-1][3] - y0
            fwd = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            lat = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
            dur = full[-1][0] - full[0][0]
            out["straight_dist"] = fwd
            out["straight_world_v"] = fwd / dur if dur > 0 else float("nan")
            out["veer_deg"] = math.degrees(math.atan2(lat, fwd)) if abs(fwd) > 1e-6 else float("nan")
            out["heading_drift_deg"] = math.degrees(self._yaw_change(full))
            out["z_mean"] = sum(r[8] for r in st) / len(st)
            moved = sum(math.hypot(b[2] - a[2], b[3] - a[3]) for a, b in zip(full, full[1:]))
            out["slip_m_per_m"] = (self.slip.get("straight", 0.0) / self.n_feet) / moved if moved > 0 else float("nan")
        tu = self._phase("turn", skip=1.0)
        if len(tu) > 2:
            dur = tu[-1][0] - tu[0][0]
            out["turn_rate"] = self._yaw_change(tu) / dur if dur > 0 else float("nan")
            out["turn_ratio"] = out["turn_rate"] / TURN_W
            tu_full = self._phase("turn")
            out["turn_drift_m"] = math.hypot(tu_full[-1][2] - tu_full[0][2], tu_full[-1][3] - tu_full[0][3])
        idle = self._phase("idle")
        if len(idle) > 2:
            out["idle_s"] = idle[-1][0] - idle[0][0]
            out["idle_drift_m"] = math.hypot(idle[-1][2] - idle[0][2], idle[-1][3] - idle[0][3])
            out["idle_yaw_deg"] = math.degrees(self._yaw_change(idle))
        stand = sum(self.slip.get(p, 0.0) for p in ("stop", "pause", "idle"))
        out["slip_stand_m"] = stand / self.n_feet
        return out

    @staticmethod
    def _yaw_change(rows):
        tot = 0.0
        for a, b in zip(rows, rows[1:]):
            tot += wrap(b[4] - a[4])
        return tot

    def write_csv(self, path):
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t", "phase", "x", "y", "yaw", "vx_b", "vy_b", "wz", "z"])
            for r in self.rows:
                w.writerow([f"{r[0]:.3f}", r[1]] + [f"{v:.5f}" for v in r[2:]])


SUMMARY_KEYS = ("straight_v", "straight_err", "straight_world_v", "veer_deg", "heading_drift_deg", "straight_vy_rms",
                "turn_rate", "turn_ratio", "turn_drift_m", "idle_drift_m", "idle_yaw_deg", "falls", "slip_m_per_m",
                "slip_stand_m", "z_mean")


def mean_summary(summaries):
    """로봇별 요약 → 평균 (숫자 키만)."""
    out = {"robots": len(summaries)}
    for k in SUMMARY_KEYS:
        vals = [s[k] for s in summaries if k in s and isinstance(s[k], (int, float)) and not math.isnan(s[k])]
        if vals:
            out[k] = sum(vals) / len(vals)
    return out


def write_summary(path, label, per_robot, extra=None):
    """요약 CSV 한 파일 (로봇별 줄 + mean 줄)."""
    keys = ["label", "robot"] + list(SUMMARY_KEYS) + sorted((extra or {}).keys())
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for s in per_robot:
            w.writerow({"label": label, **(extra or {}), **{k: _fmt(v) for k, v in s.items()}})
        m = mean_summary(per_robot)
        w.writerow({"label": label, "robot": "mean", **(extra or {}), **{k: _fmt(v) for k, v in m.items()}})
    return mean_summary(per_robot)


def _fmt(v):
    return round(v, 4) if isinstance(v, float) else v


def format_table(rows):
    """[(label, mean_summary)] → 마크다운 표."""
    cols = [("직진 v", "straight_v", "{:.3f}"), ("오차", "straight_err", "{:+.3f}"), ("휨°", "veer_deg", "{:+.1f}"),
            ("yaw 변화°", "heading_drift_deg", "{:+.1f}"), ("회전 비율", "turn_ratio", "{:.2f}"),
            ("정지 60s 밀림 m", "idle_drift_m", "{:.3f}"), ("정지 yaw°", "idle_yaw_deg", "{:+.1f}"),
            ("넘어짐", "falls", "{:.1f}"), ("미끄러짐 m/m", "slip_m_per_m", "{:.3f}"), ("몸 높이", "z_mean", "{:.3f}")]
    lines = ["| 조건 | " + " | ".join(c[0] for c in cols) + " |", "|---" * (len(cols) + 1) + "|"]
    for label, m in rows:
        cells = [(fmt.format(m[k]) if k in m else "-") for _, k, fmt in cols]
        lines.append(f"| {label} | " + " | ".join(cells) + " |")
    return "\n".join(lines)

