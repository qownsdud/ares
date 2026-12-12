#!/usr/bin/env python3
"""Isaac 녹화 + 웹 녹화를 벽시계로 맞춰 나란히 붙인다 (각 960x540 → 1920x540).
compose.py <run폴더> <isaac.mp4> <출력.mp4> [--from 초] [--to 초] [--speed 배속]   초 = Isaac 녹화 시작 기준. --still 초 면 그 시각 PNG"""
import argparse, subprocess, tempfile
from pathlib import Path
a = argparse.ArgumentParser(); a.add_argument("run"); a.add_argument("isaac"); a.add_argument("out"); a.add_argument("--from", dest="a", type=float, default=0); a.add_argument("--to", dest="b", type=float, default=1e9); a.add_argument("--speed", type=float, default=1); a.add_argument("--frames", default="webframes", help="오른쪽 화면 폴더 (webframes 웹, mapframes 지도)"); A = a.parse_args()
t0 = float(open(A.isaac + ".start").read()); dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", A.isaac], capture_output=True, text=True).stdout)
A.b = min(A.b, dur); fr = sorted((int(p.stem) / 1000 - t0, p) for p in (Path(A.run).expanduser() / A.frames).glob("*.jpg")); fr = [f for f in fr if f[1].stat().st_size > 1000]
i0 = max([i for i, f in enumerate(fr) if f[0] <= A.a] or [0]); sel = [f for f in fr[i0:] if f[0] < A.b]; L = tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False)
for k, (t, p) in enumerate(sel):
    s = max(t, A.a) if k else A.a; e = sel[k + 1][0] if k + 1 < len(sel) else A.b; L.write(f"file '{p}'\nduration {max(e - s, 0.01):.3f}\n")
L.write(f"file '{sel[-1][1]}'\n"); L.close(); v = f"setpts=(PTS-STARTPTS)/{A.speed},fps=15,scale=960:540:force_original_aspect_ratio=decrease,pad=960:540:(ow-iw)/2:(oh-ih)/2,setsar=1"
subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(A.a), "-t", str(A.b - A.a), "-i", A.isaac, "-f", "concat", "-safe", "0", "-i", L.name, "-filter_complex", f"[0:v]{v}[x];[1:v]{v}[y];[x][y]hstack,format=yuv420p[o]", "-map", "[o]", "-t", str((A.b - A.a) / A.speed),
                "-c:v", "libx264", "-preset", "veryfast", "-crf", "24", "-movflags", "+faststart", A.out], check=True)
