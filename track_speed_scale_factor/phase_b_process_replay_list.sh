#!/bin/bash
# Phase B Step 2 (a)-(c) の一括処理: replay_list.txt の有効行ごとに内側 bag (record_replay_*/record_replay_*/) を見つけ、
# SW / NE の sections で Stage 1 を回して通過した側を採用し、Stage 2 まで進める。
#
#   使い方: phase_b_process_replay_list.sh [--only-done] [LIST] [SUMMARY_LOG]
#     --only-done  SUMMARY_LOG に "[i/N] done" がある行だけ処理する (再生と並行して回すとき)
#     LIST         既定 ~/scripts_for_autoware/launch_replay_localization/replay_list.txt
#     SUMMARY_LOG  既定 ~/log/replay_list_*/summary.log の最新
#   環境変数: OUT_TAG (既定 pb → runs_sw53_pb / runs_ne53_pb)、MAP、SECTIONS_SUFFIX (既定 a4_53_a9_53)
#
#   run_id は bag パスの 2026MMDD_HHMMSS から MMDD_HHMMSS (例 0727_100817)。ベースライン (07-23) の HHMMSS と
#   区別でき、取得日が増えても衝突しない。出力ディレクトリの内側 bag は「最新の record_replay_*」を取る。
#   SW / NE どちらも通過 0 の走行 (別ルート・周回外) は "???" と出して何も残さない。
#
# 設計: docs/localization/phase_B/phase_b_execution_plan.md §4.3 / 実施記録 §1
set -u
cd "$(dirname "$0")"
ONLY_DONE=""
[ "${1:-}" = "--only-done" ] && { ONLY_DONE=1; shift; }
LIST=${1:-$HOME/scripts_for_autoware/launch_replay_localization/replay_list.txt}
SUMMARY=${2:-$(ls -t $HOME/log/replay_list_*/summary.log 2>/dev/null | head -1)}
MAP=${MAP:-$HOME/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm}
OUT_TAG=${OUT_TAG:-pb}
SFX=${SECTIONS_SUFFIX:-a4_53_a9_53}
mapfile -t LINES < <(grep -v '^\s*#' "$LIST" | grep -v '^\s*$')
N=${#LINES[@]}
for i in "${!LINES[@]}"; do
  idx=$((i+1))
  if [ -n "$ONLY_DONE" ] && ! grep -q "\[$idx/$N\] done" "$SUMMARY"; then continue; fi
  src=$(echo "${LINES[$i]}" | awk '{print $2}'); src=${src/\$HOME/$HOME}; src=${src/#\~/$HOME}
  inner_dir=$(dirname "$src")
  out_dir=$(ls -d "$inner_dir"/record_replay_* 2>/dev/null | tail -1)
  [ -z "$out_dir" ] && { echo "[$idx/$N] SKIP: 出力 record_replay_* が無い: $inner_dir"; continue; }
  bag=$(ls "$out_dir"/*.db3 2>/dev/null | head -1)
  [ -z "$bag" ] && { echo "[$idx/$N] SKIP: db3 が無い: $out_dir"; continue; }
  # 走行ディレクトリ (x2_dev_<uuid>_<YYYYMMDD_HHMMSS>) の stamp。record_replay_* の日時を拾わないよう x2_dev_ で縛る
  stamp=$(echo "$inner_dir" | grep -o 'x2_dev_[^/]*_20[0-9]\{6\}_[0-9]\{6\}' | tail -1 | grep -o '20[0-9]\{6\}_[0-9]\{6\}$')
  rid="${stamp:4:4}_${stamp:9:6}"
  if [ -e results/runs/runs_sw53_${OUT_TAG}/${rid}.run.json ] || [ -e results/runs/runs_ne53_${OUT_TAG}/${rid}.run.json ]; then echo "[$idx/$N] $rid 済"; continue; fi
  dir=""
  for d in sw ne; do
    o=results/runs/runs_${d}53_${OUT_TAG}; mkdir -p "$o"
    log=$(nice -n 19 python3 sf_extract_run.py --bag "$bag" --sections results/sections/sf_measurement_sections_${d}_${SFX}.yaml --map "$MAP" --run-id "$rid" -o "$o" 2>&1)
    pass=$(echo "$log" | grep -o '通過 [0-9]* / [0-9]* 区間')
    found=${pass#通過 }; found=${found%% *}
    if [ "${found:-0}" -gt 0 ]; then dir=$d; echo "[$idx/$N] $rid -> ${d^^}  ($pass)"; break; fi
    rm -f "$o"/${rid}.*
  done
  [ -z "$dir" ] && { echo "[$idx/$N] $rid -> ??? (SW/NE どちらも通過 0。周回外)  bag=$bag"; continue; }
  o=results/runs/runs_${dir}53_${OUT_TAG}
  nice -n 19 python3 sf_aggregate_run.py --sections results/sections/sf_measurement_sections_${dir}_${SFX}.yaml --passes "$o/${rid}.passes.csv" -o "$o" -q 2>&1 \
    | grep -i "P2\|x̂_run\|regress_gap\|fingerprint" | grep -v "場所効果\|検算" | sed 's/^/      /'
done
