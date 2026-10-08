#!/bin/bash
# Phase C-ex §9-1: δ 補正を回帰勾配ベース (delta_model: regress_slope) に改めたので、
# 既存の判定群 / ベースライン群を **同じ bag・同じ sections.yaml** で再抽出・再集計する。
#
#   使い方: reprocess_delta_model.sh [DIR ...]      (既定: runs_{sw,ne}53_{pa,pb})
#
# 旧出力は <DIR>.bak-delta-endpoint/ に退避し (既にあれば中止)、bag パス・sections・run_id は
# 旧 meta.json から取る。0730 の 3 本は meta.json の path が再生 bag に更新済みなのでそれを使う。
# 設計: docs/localization/phase_C/phase_c_ex_ne0721_investigation.md §10
set -u
cd "$(dirname "$0")"
MAP=${MAP:-$HOME/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm}
DIRS=("$@"); [ ${#DIRS[@]} -eq 0 ] && DIRS=(results/runs/runs_sw53_pa results/runs/runs_ne53_pa results/runs/runs_sw53_pb results/runs/runs_ne53_pb)
for d in "${DIRS[@]}"; do
  bak="${d}.bak-delta-endpoint"
  if [ -e "$bak" ]; then echo "中止: $bak が既にある"; exit 2; fi
  [ -d "$d" ] || { echo "skip: $d が無い"; continue; }
  mv "$d" "$bak"; mkdir -p "$d"
  n=$(ls "$bak"/*.meta.json | wc -l); i=0
  for m in "$bak"/*.meta.json; do
    i=$((i+1)); rid=$(basename "$m" .meta.json)
    bag=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['bags']['bags'][0]['path'])" "$m")
    sec=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['sections']['path'])" "$m")
    # 2026-10-07 の整理で sections.yaml は results/sections/ に移った。旧 meta.json は素のファイル名を持つ
    [ -f "$sec" ] || sec="results/sections/$(basename "$sec")"
    [ -f "$bag" ] || { echo "[$d $i/$n] $rid SKIP: bag が無い $bag"; continue; }
    log=$(nice -n 19 python3 sf_extract_run.py --bag "$bag" --sections "$sec" --map "$MAP" --run-id "$rid" -o "$d" 2>&1) \
      || { echo "[$d $i/$n] $rid extract 失敗"; echo "$log" | tail -3; continue; }
    agg=$(nice -n 19 python3 sf_aggregate_run.py --sections "$sec" --passes "$d/${rid}.passes.csv" -o "$d" -q 2>&1)
    old=$(python3 -c "import json,sys;print('%.6f'%json.load(open(sys.argv[1]))['x_hat_run'])" "$bak/${rid}.run.json")
    new=$(python3 -c "import json,sys;print('%.6f'%json.load(open(sys.argv[1]))['x_hat_run'])" "$d/${rid}.run.json" 2>/dev/null || echo "NA")
    p2=$(echo "$agg" | grep -o "P2: [^ ]*" | head -1)
    echo "[$d $i/$n] $rid  x̂ $old -> $new  $p2"
  done
done
echo "done"
