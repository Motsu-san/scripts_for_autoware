#!/usr/bin/env bash
#
# Phase C の取得日 1 日ぶんを「ダウンロード → ルート判定 → 1 段目再生 → 2 段目再生 → 測定」
# まで無人で通す。docs/localization/phase_C/phase_c_execution_plan.md §3 の手順をそのまま並べたもの。
#
# Usage:
#   phase_c_acquire_day.sh --day 20260721 --url '<Mobility Observer の検索 URL>' [options]
#
# Options:
#   --day YYYYMMDD        取得日。走行ディレクトリ名と run_id の決定に使う（必須）
#   --url 'URL'           rosbag_download_filter_merge.sh に渡す検索 URL（必須。要シングルクォート）
#   --from STEP           このステップから始める（download|route|replay1|list2|replay2|measure）
#   --to STEP             このステップまでで止める
#   --rm-mcap-after-stage1
#                         1 段目が成功した走行の原本 mcap を消す。**取り消せない。**
#                         07-23 / 07-30 と同じ運用で、これを付けないと 07-21 は容量が足りない見込み
#   --min-free-gb N       各ステップ前に要求する空き容量（既定 60）。下回ったら止める
#   --dry-run             実行せずに、やることとリストの中身だけ出す
#   -h, --help            このヘルプ
#
# 途中で落ちても同じコマンドで再開できる（済んだステップは state ファイルで飛ばす）。
# 明示的にやり直すときは --from を使う。
#
# 設計: 1 段目は pilot-auto.x2、2 段目は autoware と**ワークスペースが違う**ので、
# 再生はそれぞれサブシェルで source してから呼ぶ。ワークスペースは再ビルドしない（計画 §3.1 の凍結項目）。

set -uo pipefail

SPD="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LRL="$HOME/scripts_for_autoware/launch_replay_localization"
LIST="$LRL/replay_list.txt"
RUN_LIST_SH="$LRL/run_replay_list.sh"
DOWNLOAD_SH="$HOME/repos/tier4/localization_evaluator_tools/script/rosbag/rosbag_download_filter_merge.sh"
MAP_ABS="$HOME/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150"
MAP_LIT='$HOME/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150'
WS_STAGE1="$HOME/pilot-auto.x2"
WS_STAGE2="$HOME/autoware"
VEHICLE_ID="e14508f0-5cc8-410c-886b-23aea4a8d5d8"
WEATHER_CSV="$HOME/Downloads/data.csv"

DAY=""; URL=""; FROM=""; TO=""; RM_MCAP=false; MIN_FREE_GB=60; DRY_RUN=false

usage() { awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "${BASH_SOURCE[0]}"; }

while [ $# -gt 0 ]; do
  case "$1" in
    --day) DAY="$2"; shift 2 ;;
    --url) URL="$2"; shift 2 ;;
    --from) FROM="$2"; shift 2 ;;
    --to) TO="$2"; shift 2 ;;
    --rm-mcap-after-stage1) RM_MCAP=true; shift ;;
    --min-free-gb) MIN_FREE_GB="$2"; shift 2 ;;
    --dry-run) DRY_RUN=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "不明な引数: $1" >&2; usage >&2; exit 1 ;;
  esac
done

[ -z "$DAY" ] && { echo "--day が要ります" >&2; exit 1; }
[ -z "$URL" ] && [ "$FROM" = "" -o "$FROM" = "download" ] && { echo "--url が要ります" >&2; exit 1; }

SRC="$HOME/rosbag_replay/x2_dev_${VEHICLE_ID}_${DAY}_090000"
MMDD="${DAY:4:4}"
STAMP="$(date '+%Y%m%d_%H%M%S')"
LOGDIR="$HOME/log/phase_c_${DAY}_${STAMP}"
STATEDIR="$HOME/.local/state/phase_c_${DAY}"
mkdir -p "$LOGDIR" "$STATEDIR"
MAIN_LOG="$LOGDIR/main.log"
REPORT="$LOGDIR/REPORT.txt"

STEPS=(download route replay1 list2 replay2 measure)

log() { echo "[phase-c $(date '+%F %T')] $*" | tee -a "$MAIN_LOG"; }
die() { log "FATAL: $*"; log "ここで中断。再開は --from <step> で。ログ: $LOGDIR"; exit 1; }

step_index() { local s="$1" i; for i in "${!STEPS[@]}"; do [ "${STEPS[$i]}" = "$s" ] && { echo "$i"; return; }; done; echo -1; }

FROM_I=0; TO_I=$(( ${#STEPS[@]} - 1 ))
[ -n "$FROM" ] && { FROM_I=$(step_index "$FROM"); [ "$FROM_I" -lt 0 ] && die "--from が不正: $FROM"; }
[ -n "$TO" ]   && { TO_I=$(step_index "$TO");   [ "$TO_I" -lt 0 ]   && die "--to が不正: $TO"; }

free_gb() { df -BG --output=avail "$1" 2>/dev/null | tail -1 | tr -dc '0-9'; }

require_free() {
  local d="$1" need="$2" have
  mkdir -p "$d" 2>/dev/null
  have=$(free_gb "$d")
  [ -z "$have" ] && { log "空き容量を読めない: $d（続行）"; return 0; }
  log "空き容量 ${have} GB（要求 ${need} GB）: $d"
  [ "$have" -lt "$need" ] && die "空き容量が足りない（${have} GB < ${need} GB）。--rm-mcap-after-stage1 を検討する"
  return 0
}

# ---- リスト書き換え（既存の有効行はコメントにして履歴として残す。ユーザの既存の運用に合わせる）
rewrite_list() {   # rewrite_list <見出し> <行ファイル>
  local title="$1" body="$2" tmp
  cp -a "$LIST" "$LOGDIR/replay_list.before_${title}.bak" 2>/dev/null || true
  tmp="$(mktemp)"
  sed -e 's/^\([^#[:space:]]\)/# \1/' "$LIST" > "$tmp" 2>/dev/null || : > "$tmp"
  { echo; echo "# --- Phase C ${DAY} ${title}  (phase_c_acquire_day.sh ${STAMP}) ---"; cat "$body"; } >> "$tmp"
  if [ "$DRY_RUN" = true ]; then
    log "[dry-run] $LIST に書く内容:"; sed 's/^/    /' "$body" | tee -a "$MAIN_LOG"
  else
    mv "$tmp" "$LIST"; log "$LIST を更新（$(grep -vc '^\s*#\|^\s*$' "$LIST") 行が有効）"
  fi
  rm -f "$tmp"
}

# =====================================================================  1 download
do_download() {
  require_free "$HOME/rosbag_replay" "$MIN_FREE_GB"
  log "ダウンロード開始（ログ: $LOGDIR/download.log）"
  [ "$DRY_RUN" = true ] && { log "[dry-run] $DOWNLOAD_SH '<URL>'"; return 0; }
  ( bash "$DOWNLOAD_SH" "$URL" ) >>"$LOGDIR/download.log" 2>&1
  local rc=$?
  [ $rc -ne 0 ] && die "ダウンロードが exit=$rc で終了。$LOGDIR/download.log を見る"
  local n; n=$(ls -d "$SRC"/*/final_merged/final_merged_0.mcap 2>/dev/null | wc -l)
  log "ダウンロード完了: mcap ${n} 本"
  [ "$n" -eq 0 ] && die "mcap が 1 本も無い"
  return 0
}

# =====================================================================  2 route
do_route() {
  local mcaps route body
  mapfile -t mcaps < <(ls -d "$SRC"/*/final_merged/final_merged_0.mcap 2>/dev/null)
  [ "${#mcaps[@]}" -eq 0 ] && die "mcap が無い: $SRC"
  route="$LOGDIR/route_${DAY}.txt"
  log "ルート判定（${#mcaps[@]} 本、GNSS だけで読むので 1 本 2 秒）"
  python3 "$SPD/check_route_coverage.py" "${mcaps[@]}" 2>&1 | tee "$route" | sed 's/^/    /' | tee -a "$MAIN_LOG"
  cp -a "$route" "$SPD/route_${DAY}.txt" 2>/dev/null || true

  body="$LOGDIR/list_stage1.txt"; : > "$body"
  local kept=0 dropped=0 hhmmss m
  while read -r hhmmss; do
    m="$SRC/x2_dev_${VEHICLE_ID}_${DAY}_${hhmmss}/final_merged/final_merged_0.mcap"
    [ -f "$m" ] || { log "警告: 判定に出たが mcap が無い: $hhmmss"; continue; }
    echo "$MAP_LIT \$HOME/${m#$HOME/} 0 true concatenated_only --rate 1.0" >> "$body"
    kept=$((kept+1))
  done < <(grep -v '周回外' "$route" | awk '{print $1}' | grep -E '^[0-9]{6}$')
  dropped=$(grep -c '周回外' "$route")
  log "測定周回 ${kept} 本 / 周回外 ${dropped} 本"
  [ "$kept" -eq 0 ] && die "測定周回が 1 本も無い。この日は使えない（07-29 と同じ）"
  rewrite_list "stage1" "$body"
  echo "$kept" > "$STATEDIR/n_loop_runs"
  return 0
}

# =====================================================================  3 replay1 (pilot-auto.x2)
do_replay1() {
  require_free "$HOME/rosbag_replay" "$MIN_FREE_GB"
  [ -f "$WS_STAGE1/install/setup.bash" ] || die "ワークスペースが無い: $WS_STAGE1/install/setup.bash"
  log "1 段目再生（$WS_STAGE1 / concatenated_only）。ログ: $LOGDIR/replay1"
  [ "$DRY_RUN" = true ] && { log "[dry-run] cd $WS_STAGE1 && source install/setup.bash && run_replay_list.sh -l $LIST"; return 0; }
  (
    # ROS の setup.bash は未定義変数を参照するので set -u を外してから source する
    # (/opt/ros/humble/setup.bash:8 AMENT_TRACE_SETUP_FILES: unbound variable)
    set +u
    cd "$WS_STAGE1" || exit 1
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash || exit 1
    # shellcheck disable=SC1091
    source install/setup.bash || exit 1
    "$RUN_LIST_SH" -l "$LIST" --log-dir "$LOGDIR/replay1"
  ) >>"$LOGDIR/replay1.log" 2>&1
  local rc=$?
  log "1 段目 exit=$rc"
  [ $rc -ne 0 ] && log "警告: 失敗した本がある。$LOGDIR/replay1/summary.log を見る（続行する）"
  local made
  made=$(ls -d "$SRC"/*/final_merged/record_replay_*/record_replay_*_0.db3 2>/dev/null | wc -l)
  log "1 段目の出力 ${made} 本"
  [ "$made" -eq 0 ] && die "1 段目が 1 本も出力していない。$LOGDIR/replay1.log を見る"
  if [ "$RM_MCAP" = true ]; then
    local removed=0 d db mcap
    while read -r d; do
      mcap="$d/final_merged/final_merged_0.mcap"
      db=$(ls "$d"/final_merged/record_replay_*/record_replay_*_0.db3 2>/dev/null | tail -1)
      if [ -n "$db" ] && [ -f "$mcap" ] && [ "$(stat -c %s "$db")" -gt 1000000000 ]; then
        rm -f "$mcap" && removed=$((removed+1))
      fi
    done < <(ls -d "$SRC"/x2_dev_* 2>/dev/null)
    log "--rm-mcap-after-stage1: 原本 mcap を ${removed} 本削除"
  fi
  return 0
}

# =====================================================================  4 list2
do_list2() {
  # **走行ディレクトリを直接見る。**前は route が書いた $LOGDIR/list_stage1.txt を読んでいたが、
  # LOGDIR は起動ごとに変わるので --from replay1 で再開すると空振りする（2026-09-16 に踏んだ）。
  # 1 段目の出力がある走行＝測定周回なので、周回外は自然に外れる。
  local body d db sz n=0
  body="$LOGDIR/list_stage2.txt"; : > "$body"
  for d in "$SRC"/x2_dev_*; do
    [ -d "$d" ] || continue
    db=$(ls "$d"/final_merged/record_replay_*/record_replay_*_0.db3 "$d"/record_replay_*/record_replay_*_0.db3 2>/dev/null \
         | grep -v '/record_replay_[0-9_]*/record_replay_[0-9_]*/' | tail -1)
    [ -z "$db" ] && { log "1 段目の出力が無い（飛ばす）: $(basename "$d" | tail -c 7)"; continue; }
    sz=$(stat -c %s "$db")
    if [ "$sz" -lt 1000000000 ]; then
      log "1 段目の出力が小さすぎる $(( sz / 1000000 )) MB（飛ばす）: $(basename "$d" | tail -c 7)"; continue
    fi
    echo "$MAP_LIT \$HOME/${db#$HOME/} 0 true speed_scale_estimator_evaluation --rate 1.0 --force-sample-vehicle" >> "$body"
    n=$((n+1))
  done
  log "2 段目の対象 ${n} 本"
  [ "$n" -eq 0 ] && die "1 段目の db3 が 1 本も見つからない"
  rewrite_list "stage2" "$body"
  return 0
}

# =====================================================================  5 replay2 (autoware)
do_replay2() {
  require_free "$HOME/rosbag_replay" 20
  [ -f "$WS_STAGE2/install/setup.bash" ] || die "ワークスペースが無い: $WS_STAGE2/install/setup.bash"
  log "2 段目再生（$WS_STAGE2 / speed_scale_estimator_evaluation）。ログ: $LOGDIR/replay2"
  [ "$DRY_RUN" = true ] && { log "[dry-run] cd $WS_STAGE2 && source install/setup.bash && run_replay_list.sh -l $LIST"; return 0; }
  (
    # ROS の setup.bash は未定義変数を参照するので set -u を外してから source する
    set +u
    cd "$WS_STAGE2" || exit 1
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash || exit 1
    # shellcheck disable=SC1091
    source install/setup.bash || exit 1
    "$RUN_LIST_SH" -l "$LIST" --log-dir "$LOGDIR/replay2"
  ) >>"$LOGDIR/replay2.log" 2>&1
  local rc=$?
  log "2 段目 exit=$rc"
  [ $rc -ne 0 ] && log "警告: 失敗した本がある。$LOGDIR/replay2/summary.log を見る（続行する）"
  return 0
}

# =====================================================================  6 measure
do_measure() {
  [ "$DRY_RUN" = true ] && { log "[dry-run] Stage1/Stage2 処理 + 評価"; return 0; }
  cd "$SPD" || die "cd できない: $SPD"

  log "Stage 1 / Stage 2 処理（sf_extract_run.py + sf_aggregate_run.py）"
  ./phase_b_process_replay_list.sh "$LIST" "$LOGDIR/replay2/summary.log" 2>&1 | tee "$LOGDIR/process.log" | sed 's/^/    /' >> "$MAIN_LOG"

  {
    echo "==================== Phase C ${DAY} 実行結果 ===================="
    echo "生成: $(date '+%F %T')   ログ: $LOGDIR"
    echo
    echo "---------- ルート判定 ----------"
    cat "$LOGDIR/route_${DAY}.txt" 2>/dev/null
    echo
    echo "---------- 再生 ----------"
    grep -E 'finished:' "$LOGDIR/replay1/summary.log" 2>/dev/null | sed 's/^/1段目 /'
    grep -E 'finished:' "$LOGDIR/replay2/summary.log" 2>/dev/null | sed 's/^/2段目 /'
    echo
    echo "---------- 走行ごとの QC（計画 §4）----------"
    python3 "$SPD/phase_c_day_qc.py" "$MMDD" 2>&1
    echo
    echo "---------- σ_run 評価 ----------"
    echo "=== SW ==="
    python3 "$SPD/sf_sigma_run.py" --baseline results/baseline/baseline_sw.json --runs 'results/runs/runs_sw53_pb/*.run.json' 2>&1 | tail -22
    echo "=== NE ==="
    python3 "$SPD/sf_sigma_run.py" --baseline results/baseline/baseline_ne.json --runs 'results/runs/runs_ne53_pb/*.run.json' 2>&1 | tail -22
    echo
    echo "---------- 路面判定・気温補正した日平均 ----------"
    if [ -f "$WEATHER_CSV" ]; then
      python3 "$SPD/phase_c_weather_join.py" --csv "$WEATHER_CSV" 2>&1 | sed -n '/実効気温/,$p'
    else
      echo "(気象 CSV が無い: $WEATHER_CSV)"
    fi
  } > "$REPORT" 2>&1

  # δ QC は P2 合格本だけで測る（原本 db3 を読むので時間がかかる。最後に回す）
  local rids
  rids=$(python3 - "$SPD" "$MMDD" <<'PY'
import glob, json, os, sys
base, day = sys.argv[1], sys.argv[2]
out = []
for g in ("sw", "ne"):
    for f in sorted(glob.glob(os.path.join(base, "results", "runs", "runs_%s53_pb" % g, day + "_*.run.json"))):
        d = json.load(open(f))
        if d.get("p2_verdict"):
            out.append(d["run_id"].split("_")[1])
print(",".join(sorted(set(out))))
PY
)
  if [ -n "$rids" ]; then
    log "δ QC（P2 合格 $(echo "$rids" | tr ',' '\n' | wc -l) 本）"
    {
      echo
      echo "---------- δ QC（計画 §1.3-2 / §4-4）----------"
      nice -n 19 python3 "$SPD/sf_delta_identity.py" lag --base "$SRC" --runs "$rids" 2>&1 | tail -22
    } >> "$REPORT" 2>&1
  else
    echo -e "\n---------- δ QC ----------\n(P2 合格が 0 本のため省略)" >> "$REPORT"
  fi

  log "レポート: $REPORT"
  cat "$REPORT"
  return 0
}

# =====================================================================  main
log "========== Phase C ${DAY} 取得〜測定 =========="
log "走行ディレクトリ: $SRC"
log "ステップ: ${STEPS[*]:$FROM_I:$((TO_I-FROM_I+1))}"
log "原本 mcap の削除: $RM_MCAP / 最低空き容量: ${MIN_FREE_GB} GB / dry-run: $DRY_RUN"

for i in "${!STEPS[@]}"; do
  s="${STEPS[$i]}"
  [ "$i" -lt "$FROM_I" ] && continue
  [ "$i" -gt "$TO_I" ] && break
  marker="$STATEDIR/done_$s"
  if [ -f "$marker" ] && [ -z "$FROM" ]; then log "--- [$s] 済（$(cat "$marker")）。飛ばす"; continue; fi
  log "--- [$s] 開始"
  t0=$(date +%s)
  "do_$s" || die "[$s] で失敗"
  t1=$(date +%s)
  [ "$DRY_RUN" = false ] && date '+%F %T' > "$marker"
  log "--- [$s] 完了（$((t1-t0)) 秒）"
done

log "========== 全ステップ完了 =========="
log "朝いちで見るもの: $REPORT"
