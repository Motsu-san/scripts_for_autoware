#!/usr/bin/env bash
# 推定車速 SF の場所依存性を XY 地図上で可視化し、走行間再現性で定量化する。
#
# ROS 2 / Autoware の source が必要(rosbag のデシリアライズ用)。未 source なら
# AUTOWARE_WS から自動で source する。--synthetic のみ source 不要。
#   source /opt/ros/humble/setup.bash
#   source ~/autoware/install/setup.bash
#
# Usage:
#   ./plot_speed_scale_factor_map.sh --run <bag_day1> --run <bag_day2> -o sf_map.html
#   ./plot_speed_scale_factor_map.sh --synthetic -o /tmp/synth.html
#
# --run は 1 走行。1 走行が複数 bag に分かれている場合は --run a,b,c とカンマ区切り。
# 詳細は README.md、背景は
#   docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
AUTOWARE_WS="${AUTOWARE_WS:-$HOME/autoware}"

if ! python3 -c "import rosbag2_py" >/dev/null 2>&1; then
  # shellcheck disable=SC1091
  [ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1091
  [ -f "$AUTOWARE_WS/install/setup.bash" ] && source "$AUTOWARE_WS/install/setup.bash"
fi

if ! python3 -c "import plotly" >/dev/null 2>&1; then
  echo "error: plotly が必要です。'pip install plotly' を実行してください" >&2
  exit 1
fi

exec python3 "$SCRIPT_DIR/plot_speed_scale_factor_map.py" "$@"
