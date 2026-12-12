#!/usr/bin/env bash
# 터미널 3: 관제 웹 → http://localhost:5173 (처음 한 번 npm install 을 한다)
source "$(dirname "$0")/env.sh"; cd "$REPO/ui_web"; [ -d node_modules ] || npm install; exec npm run dev -- --port "${PORT:-5173}" --strictPort
