#!/usr/bin/env bash
#
# 地図 + rosbag のリストを上から順に launch_autoware.sh で連続再生するスクリプト。
#
# Usage:
#   cd ~/autoware   # install/setup.bash があるディレクトリ(launch_autoware.sh の前提)
#   ~/scripts_for_autoware/launch_replay_localization/run_replay_list.sh \
#       [-l LIST_FILE] [-i INTERVAL_SEC] [--timeout SEC] [--repeat N] \
#       [--stop-on-error] [--skip-missing] [--dry-run] [--log-dir DIR] \
#       [-- <全エントリ共通で追加する launch_autoware.sh 引数...>]
#
# LIST_FILE の書式(1 行 1 再生。行頭または空白の後の '#' 以降はコメント、空行は無視):
#   <MAP_PATH> <ROSBAG_PATH> [POSE_SOURCE_ID] [SAVE_LAUNCH_LOG] [TOPIC_TYPE] [--rate 0.2 ...]
#   - 行の内容はそのまま launch_autoware.sh の引数として渡される(-t / -T / --rate なども行ごとに書ける)
#   - '~' と '$HOME' は展開される
#   - パスに空白が含まれる場合は、区切りをタブにすればタブ区切りとして解釈される
#
# Example (list.txt):
#   $HOME/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150 \
#     $HOME/rosbag_replay/x2_dev_.../final_merged/final_merged_0.mcap 0 true
#   $HOME/autoware_map/another_map  $HOME/rosbag_replay/another/final_merged_0.mcap 0 true --rate 0.5
#
# Example (実行):
#   ./run_replay_list.sh -l ~/replay_list.txt
#   ./run_replay_list.sh -l ~/replay_list.txt -- 0 true      # 共通引数を後ろに付ける
#
# Options:
#   -l, --list FILE       リストファイル(複数指定可。省略時は標準入力から読む)
#   -i, --interval SEC    1 本終わってから次を始めるまでの待ち時間(default: 15)
#       --timeout SEC     1 本あたりの上限時間。超えたら SIGINT で打ち切る(default: 0 = 無制限)
#       --repeat N        リスト全体を N 周する(default: 1、0 または inf で無限)
#       --stop-on-error   1 本でも異常終了したらそこで止める(default: 続行)
#       --skip-missing    地図 / rosbag が見つからない行は中止せずスキップ(default: 事前チェックで中止)
#       --dry-run         実行せずに、実行予定のコマンドだけ表示する
#       --log-dir DIR     ログ出力先(default: $HOME/log/replay_list_<日時>)
#   -h, --help            このヘルプ
#
# Ctrl-C: 実行中の 1 本を止めて、リスト全体も終了する(もう一度押すと強制)。

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LAUNCH_SH="$SCRIPT_DIR/launch_autoware.sh"
KILL_SH="$SCRIPT_DIR/kill_autoware.sh"

usage() { awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "${BASH_SOURCE[0]}"; }

LIST_FILES=()
INTERVAL=15
RUN_TIMEOUT=0
REPEAT=1
STOP_ON_ERROR=false
SKIP_MISSING=false
DRY_RUN=false
LOG_DIR=""
COMMON_ARGS=()

while [ $# -gt 0 ]; do
    case "$1" in
        -l|--list)       LIST_FILES+=("$2"); shift 2 ;;
        -i|--interval)   INTERVAL="$2"; shift 2 ;;
        --timeout)       RUN_TIMEOUT="$2"; shift 2 ;;
        --repeat)        REPEAT="$2"; shift 2 ;;
        --stop-on-error) STOP_ON_ERROR=true; shift ;;
        --skip-missing)  SKIP_MISSING=true; shift ;;
        --dry-run)       DRY_RUN=true; shift ;;
        --log-dir)       LOG_DIR="$2"; shift 2 ;;
        -h|--help)       usage; exit 0 ;;
        --)              shift; COMMON_ARGS=("$@"); break ;;
        *)               echo "Error: unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

case "$REPEAT" in
    0|inf|infinite) REPEAT=0 ;;
    ''|*[!0-9]*) echo "Error: --repeat は 0 以上の整数か inf: $REPEAT" >&2; exit 1 ;;
esac

if [ ! -x "$LAUNCH_SH" ]; then
    echo "Error: not executable: $LAUNCH_SH" >&2
    exit 1
fi
if [ "$DRY_RUN" != true ] && [ ! -f "$PWD/install/setup.bash" ]; then
    echo "Error: カレントディレクトリに install/setup.bash がありません: $PWD" >&2
    echo "       Autoware のビルド済みディレクトリ(例: \$HOME/autoware)で実行してください。" >&2
    exit 1
fi

# ---- リスト読み込み -------------------------------------------------------
# 各エントリを "TAB 区切りの引数列" として ENTRIES に、表示用ラベルを LABELS に入れる
ENTRIES=()
LABELS=()

expand_path() {
    local s="$1"
    s="${s/#\~\//$HOME/}"
    s="${s//\$HOME/$HOME}"
    s="${s//\$\{HOME\}/$HOME}"
    printf '%s' "$s"
}

parse_list_stream() {
    local src="$1"
    local lineno=0 line
    while IFS= read -r line || [ -n "$line" ]; do
        lineno=$((lineno + 1))
        line="${line%%$'\r'}"
        if [[ "$line" =~ ^[[:space:]]*# ]]; then
            continue
        fi
        if [[ "$line" =~ ^(.*[^[:space:]])[[:space:]]+#.*$ ]]; then
            line="${BASH_REMATCH[1]}"             # 空白の後のコメントを除去
        fi
        line="${line#"${line%%[![:space:]]*}"}"  # 前後の空白除去
        line="${line%"${line##*[![:space:]]}"}"
        [ -z "$line" ] && continue

        local -a fields=()
        if [[ "$line" == *$'\t'* ]]; then
            IFS=$'\t' read -r -a fields <<< "$line"
        else
            read -r -a fields <<< "$line"
        fi

        local -a args=()
        local f
        for f in "${fields[@]}"; do
            f="${f#"${f%%[![:space:]]*}"}"
            f="${f%"${f##*[![:space:]]}"}"
            [ -z "$f" ] && continue
            args+=("$(expand_path "$f")")
        done
        if [ "${#args[@]}" -lt 2 ]; then
            echo "Error: $src:$lineno: MAP_PATH と ROSBAG_PATH の 2 つが必要です: $line" >&2
            exit 1
        fi
        local i joined=""
        for ((i = 0; i < ${#args[@]}; i++)); do
            [ "$i" -gt 0 ] && joined+=$'\t'
            joined+="${args[$i]}"
        done
        ENTRIES+=("$joined")
        LABELS+=("$(basename "${args[0]}") | $(basename "${args[1]}")")
    done
}

if [ "${#LIST_FILES[@]}" -eq 0 ]; then
    if [ -t 0 ]; then
        echo "Error: -l LIST_FILE を指定するか、標準入力からリストを与えてください。" >&2
        echo >&2
        usage >&2
        exit 1
    fi
    parse_list_stream "<stdin>" < /dev/stdin
else
    for lf in "${LIST_FILES[@]}"; do
        lf="$(expand_path "$lf")"
        if [ ! -f "$lf" ]; then
            echo "Error: list file not found: $lf" >&2
            exit 1
        fi
        parse_list_stream "$lf" < "$lf"
    done
fi

if [ "${#ENTRIES[@]}" -eq 0 ]; then
    echo "Error: 実行できるエントリがありません。" >&2
    exit 1
fi

# ---- 事前チェック(地図 / rosbag の存在)----------------------------------
VALID_ENTRIES=()
VALID_LABELS=()
MISSING=0
for idx in "${!ENTRIES[@]}"; do
    IFS=$'\t' read -r -a args <<< "${ENTRIES[$idx]}"
    problem=""
    [ -d "${args[0]}" ] || problem="map not found: ${args[0]}"
    if [ -z "$problem" ] && [ ! -e "${args[1]}" ]; then
        problem="rosbag not found: ${args[1]}"
    fi
    if [ -n "$problem" ]; then
        MISSING=$((MISSING + 1))
        echo "Warning: entry $((idx + 1)): $problem" >&2
        [ "$SKIP_MISSING" = true ] && continue
    fi
    VALID_ENTRIES+=("${ENTRIES[$idx]}")
    VALID_LABELS+=("${LABELS[$idx]}")
done

if [ "$MISSING" -gt 0 ] && [ "$SKIP_MISSING" != true ]; then
    echo "Error: $MISSING 件のエントリでパスが見つかりません。修正するか --skip-missing を付けてください。" >&2
    exit 1
fi
if [ "${#VALID_ENTRIES[@]}" -eq 0 ]; then
    echo "Error: 有効なエントリがありません。" >&2
    exit 1
fi
ENTRIES=("${VALID_ENTRIES[@]}")
LABELS=("${VALID_LABELS[@]}")

# ---- ログ / シグナル ------------------------------------------------------
STARTED_AT=$(date '+%Y%m%d_%H%M%S')
LOG_DIR="${LOG_DIR:-$HOME/log/replay_list_$STARTED_AT}"
SUMMARY=/dev/null
if [ "$DRY_RUN" != true ]; then
    mkdir -p "$LOG_DIR"
    SUMMARY="$LOG_DIR/summary.log"
fi
log() { echo "[replay-list $(date '+%F %T')] $*" | tee -a "$SUMMARY"; }

STOP_REQUESTED=false

# launch_autoware.sh は「フォアグラウンドで・同じプロセスグループ」で実行する。
#   - lib/playback.sh が ros2 bag play の stdin を /dev/tty に繋ぐため、別プロセスグループ
#     (バックグラウンド)で動かすと tty read で SIGTTIN 停止し、再生が始まらない
#   - & 起動だと非対話シェルの子は SIGINT が SIG_IGN 継承になり、launch_autoware.sh 側の
#     INT トラップ(録画の正常終了処理)が効かない
# 端末から起動していれば Ctrl-C はプロセスグループ全体(= launch_autoware.sh にも)届く。
# tty が無い場合(nohup 等)だけ、こちらから子へシグナルを転送する。
forward_signal_to_child() {
    local sig="$1" pids p
    pids=$(pgrep -P $$ -f "$LAUNCH_SH" 2>/dev/null)
    [ -z "$pids" ] && return 0
    for p in $pids; do
        kill -"$sig" "$p" 2>/dev/null
    done
}

on_int() {
    if [ "$STOP_REQUESTED" = true ]; then
        log "2 回目の Ctrl-C: 強制終了します。"
        forward_signal_to_child KILL
        "$KILL_SH" >/dev/null 2>&1
        exit 130
    fi
    STOP_REQUESTED=true
    log "Ctrl-C を受け取りました。今の 1 本を止めてリスト実行を終了します(もう一度押すと強制終了)。"
    [ -t 0 ] || forward_signal_to_child INT   # 端末経由なら子には既に届いている
}
trap on_int INT TERM

interruptible_sleep() {  # 前面 sleep だと trap が待たされるため background + wait
    local sec="$1"
    [ "$sec" -le 0 ] 2>/dev/null && return 0
    sleep "$sec" &
    wait $! 2>/dev/null
}

# ---- dry-run -------------------------------------------------------------
if [ "$DRY_RUN" = true ]; then
    echo "dry-run: ${#ENTRIES[@]} entries x $([ "$REPEAT" -eq 0 ] && echo 'infinite' || echo "$REPEAT") lap(s)"
    for idx in "${!ENTRIES[@]}"; do
        IFS=$'\t' read -r -a args <<< "${ENTRIES[$idx]}"
        printf '  [%d] %s' "$((idx + 1))" "$LAUNCH_SH"
        printf ' %q' "${args[@]}" "${COMMON_ARGS[@]}"
        printf '\n'
    done
    exit 0
fi

# ---- 実行 ----------------------------------------------------------------
log "=========================================="
log "run_replay_list.sh start"
log "  cwd        : $PWD"
log "  entries    : ${#ENTRIES[@]}"
log "  laps       : $([ "$REPEAT" -eq 0 ] && echo 'infinite' || echo "$REPEAT")"
log "  interval   : ${INTERVAL}s"
log "  timeout    : $([ "$RUN_TIMEOUT" -eq 0 ] && echo 'none' || echo "${RUN_TIMEOUT}s")"
log "  common args: ${COMMON_ARGS[*]:-(none)}"
log "  log dir    : $LOG_DIR"
log "=========================================="

RUN=0
OK=0
NG=0
INTERRUPTED=0
LAP=0

while [ "$REPEAT" -eq 0 ] || [ "$LAP" -lt "$REPEAT" ]; do
    [ "$STOP_REQUESTED" = true ] && break
    LAP=$((LAP + 1))
    [ "$REPEAT" -ne 1 ] && log "===== lap $LAP ====="

    for idx in "${!ENTRIES[@]}"; do
        [ "$STOP_REQUESTED" = true ] && break
        IFS=$'\t' read -r -a entry_args <<< "${ENTRIES[$idx]}"
        RUN=$((RUN + 1))
        RUN_LOG="$LOG_DIR/run_$(printf '%03d' "$RUN")_lap${LAP}_entry$((idx + 1)).log"

        log "--- [$((idx + 1))/${#ENTRIES[@]}] start: ${LABELS[$idx]}"
        log "    args: ${entry_args[*]} ${COMMON_ARGS[*]:-}"
        log "    log : $RUN_LOG"

        "$KILL_SH" >>"$RUN_LOG" 2>&1   # 前の残骸を掃除
        interruptible_sleep 3
        [ "$STOP_REQUESTED" = true ] && break

        RUN_START=$(date +%s)
        # フォアグラウンド実行(理由は forward_signal_to_child のコメント参照)。
        # --timeout 指定時は timeout --foreground で SIGINT を送る(プロセスグループは変えない)。
        if [ "$RUN_TIMEOUT" -gt 0 ]; then
            timeout -s INT -k 60 --foreground "$RUN_TIMEOUT" \
                "$LAUNCH_SH" "${entry_args[@]}" "${COMMON_ARGS[@]}" >>"$RUN_LOG" 2>&1
            RC=$?
            if [ "$RC" -eq 124 ] || [ "$RC" -eq 137 ]; then
                log "    (timeout ${RUN_TIMEOUT}s を超えたため打ち切り)"
            fi
        else
            "$LAUNCH_SH" "${entry_args[@]}" "${COMMON_ARGS[@]}" >>"$RUN_LOG" 2>&1
            RC=$?
        fi

        ELAPSED=$(( $(date +%s) - RUN_START ))
        "$KILL_SH" >>"$RUN_LOG" 2>&1   # 取り残しを掃除

        if [ "$RC" -eq 0 ]; then
            OK=$((OK + 1))
            log "--- [$((idx + 1))/${#ENTRIES[@]}] done (exit=$RC, ${ELAPSED}s)"
        elif [ "$STOP_REQUESTED" = true ]; then
            INTERRUPTED=$((INTERRUPTED + 1))
            log "--- [$((idx + 1))/${#ENTRIES[@]}] interrupted (exit=$RC, ${ELAPSED}s)"
        else
            NG=$((NG + 1))
            log "--- [$((idx + 1))/${#ENTRIES[@]}] FAILED (exit=$RC, ${ELAPSED}s) -> $RUN_LOG"
            if [ "$STOP_ON_ERROR" = true ] && [ "$STOP_REQUESTED" != true ]; then
                log "--stop-on-error 指定のため終了します。"
                STOP_REQUESTED=true
                break
            fi
        fi

        [ "$STOP_REQUESTED" = true ] && break
        if [ "$idx" -lt "$(( ${#ENTRIES[@]} - 1 ))" ] || [ "$REPEAT" -ne "$LAP" ]; then
            log "次まで ${INTERVAL}s 待機..."
            interruptible_sleep "$INTERVAL"
        fi
    done
done

log "=========================================="
log "finished: total=$RUN ok=$OK ng=$NG interrupted=$INTERRUPTED"
log "logs: $LOG_DIR"
log "=========================================="

[ "$NG" -gt 0 ] && exit 1
[ "$STOP_REQUESTED" = true ] && exit 130
exit 0
