#!/bin/bash
# one.sh <이름> <legacy|scope> <사람> [지켜보는 최대 초(벽시계), 기본 3600] : 임무 제한 시간 없이 전체 임무 1번 (창 없이, 도메인 102). AREA=full = 병원 전체. GUI=" " = Isaac Sim 창을 켬. SCOPE_SET=use_iso=false 처럼 설정을 바꿀 수 있다
R=$(cd "$(dirname "$0")/../../../.." && pwd); W=~/ares_logs/scope; n=$1; L=$W/$n; export ROS_DOMAIN_ID=102 NOFILM=1 ARES_REC_FPS=4; Z() { python3 -c "import time;time.sleep($1)"; }
[ "$(df --output=avail -BG ~ | tail -1 | tr -dc 0-9)" -lt 20 ] && { echo "디스크 부족"; exit 1; }
pgrep -af "isaacsim/kit/python|int4/run.py|sim_2robots.py" | grep -v "bash -c\|pgrep" && { echo "다른 시뮬이 돌고 있음 → 그만둠"; exit 1; }
rm -rf "$L"; mkdir -p "$L"; echo "$3" > "$L/people.txt"; echo "$2 ${SCOPE_SET}" > "$L/explorer.txt"; git -C "$R" rev-parse HEAD > "$L/commit.txt"
tmux new-session -d -s scope_run "export ROS_DOMAIN_ID=102 ARES_REC_FPS=4 SCOPE_SET='$SCOPE_SET'; cd $R; exec python3 int4/run.py --log $L --note $L/restarts.md --stack full --explorer $2 --area ${AREA:-part} --slam ${SLAM:-off} --yolo ${YOLO:-recall} --sim '${GUI:---headless} --lidar2 ray --people=$3' > $L/run.out 2>&1"
for i in $(seq 240); do [ -f "$L/up" ] && break; Z 1; done; [ -f "$L/up" ] || { echo "켜지 못함"; tmux send-keys -t =scope_run: C-c; exit 1; }
source /opt/ros/jazzy/setup.bash; source "$R/install/setup.bash"
python3 "$R/int4/slam_records/E30_scope/scripts/e30_log.py" "$L" > "$L/e30_log.txt" 2>&1 & A=$!; python3 "$R/int4/tools/perf_log.py" --out "$L/perf.csv" > "$L/perf.txt" 2>&1 & P=$!
echo "$L/isaac.mp4" > "$L/rec.ctl"; Z 25; r=$(grep -o "RTF=[0-9.]*" "$L/sim.log" | tail -2 | tr -d 'RTF=' | sort -n | head -1); echo "$n 처음 RTF $r"
if python3 -c "import sys;sys.exit(0 if float('${r:-0}') < .75 else 1)" && [ -n "$RTFSTOP" ]; then echo "RTF 가 0.75 미만 → 멈춤"; else node "$R/int4/tools/web_driver.mjs" "$L" http://localhost:5175 "${4:-3600}" 1 > "$L/web.out" 2>&1; fi
grep -q "임무 시작" "$L/nav.log" || echo "$n 출동이 접수되지 않음"; grep -q "임무 종료" "$L/nav.log" || echo "$n 임무를 끝내지 못함"
rm -f "$L/rec.ctl"; Z 5; kill -INT $A $P; wait $A $P; tmux send-keys -t =scope_run: C-c; for i in $(seq 60); do tmux has-session -t =scope_run 2>/dev/null || break; Z 1; done; echo DONE > "$L/done"; echo "$n $(tail -1 "$L/perf.txt")"
