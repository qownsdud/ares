#!/bin/bash
# E30 전체: 배치 3가지 x (legacy 2, scope 2). 순서를 섞어 시간대 차이를 줄인다. 이미 끝난 주행은 건너뛴다
H=$(cd "$(dirname "$0")" && pwd); W=~/ares_logs/scope
declare -A P=([A]="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" [B]="7.03,8.48,132,side;-8.17,-2.12,179,prone;5.38,6.38,92,stand" [C]="-8.32,2.98,125,side;8.18,4.93,231,prone;4.13,9.18,19,stand")
for p in A B C; do for q in legacy:1 scope:1 scope:2 legacy:2; do e=${q%:*}; n=E30_${p}_${e}_${q#*:}; [ -f $W/$n/done ] && continue; echo "## $n $(date +%T)"; bash $H/one.sh $n $e "${P[$p]}" || { echo "중단"; exit 1; }; done; done; echo ALLDONE
