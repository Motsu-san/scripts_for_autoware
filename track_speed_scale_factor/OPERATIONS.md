# 運用手順 — 固定区間での車速 SF 測定

[`track_speed_scale_factor/`](README.md) を**実際に回す人**向けの手順書。ツールの概要・前提・
スクリプト一覧は [README](README.md)、設計判断と導出は
[技術レビュー用設計書](../docs/localization/design/技術レビュー用設計書_0_目次.md) にある。

> 2026-10-08 に README から分離した（Phase D #12 の運用手順書）。
> コマンドは本ディレクトリを cwd にして走らせる。

## 目次

| 節 | 内容 |
|---|---|
| [1 回の判定を通す](#1-回の判定を通すstage-3--判定提案適用sf_decidepy--台帳と運用手順) | 取得 → Stage 1 → Stage 2 → 路面判定 → 判定 → 提案 → レビュー → 適用の通しコマンドと終了コード |
| [毎回守ること](#1-毎回守ること守らないと母集団が壊れる) | 守らないと母集団が壊れる 7 項目 |
| [`policy.yaml`](#2-policyyamlpolicy_odaiba_shinagawayaml) | 節ごとの意味（全キーは設計書 §6.3） |
| [`action` の読み方](#3-action-の読み方) | `none` / `proposed` / `blocked` / `escalated` |
| [台帳](#4-台帳-ledgersf_ledgercsv) | append-only の規則 |
| [検証](#5-検証v6--v8--v10) | V6 / V8 / 単体テスト |
| [2 群の合流](#6-2-群sw--neの合流) | 差の検定で門番して逆分散加重 |
| [取得日ごとの処理](#取得日ごとの処理リプレイ経路) | リプレイ経路の 1 日ぶん（Phase B / C で使った手順） |
| [取得日 1 日を通す](#取得日-1-日を通す--phase_c_acquire_daysh) | `phase_c_acquire_day.sh` の 6 ステップと落とし穴 |
| [キャンペーンを回す](#キャンペーンを回す) | `sf_campaign.py` の 9 ステップ・課題の記録・読むときの注意 |

---

# 1 回の判定を通す（Stage 3 — 判定・提案・適用（`sf_decide.py` + 台帳）と運用手順）

> 設計: [オフライン集計設計 §Stage 3](../docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md) /
> [Phase D 実行計画](../docs/localization/phase_D/phase_d_execution_plan.md) /
> [実施記録](../docs/localization/phase_D/phase_d_execution_record.md)

## 0. 1 回の判定でやること（通し）

```bash
cd ~/scripts_for_autoware/track_speed_scale_factor
M=~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm
S=results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml      # 群ごとに別

# (1) ルート判定（リプレイ前。周回を通る bag だけ残す）
python3 check_route_coverage.py --bag <bag> --sections $S

# (2) Stage 1（bag → passes.csv）。**--map と --vehicle-param は必須**
#     生 bag を読むときは --pose-source vehicle_raw（既定 auto は bag から推定する）
python3 sf_extract_run.py --bag <bag> --sections $S --map $M \
    --vehicle-param <車載の vehicle_velocity_converter.param.yaml> \
    -o results/runs/runs_sw53_pb --run-id <MMDD_hhmmss>

# (3) Stage 2（passes.csv → run.json）
python3 sf_aggregate_run.py --passes results/runs/runs_sw53_pb/<id>.passes.csv --sections $S -o results/runs/runs_sw53_pb

# (4) 路面判定（取得日ぶんをまとめて）
python3 phase_c_weather_join.py --write-road-state phase_c_road_state_<date>.json

# (5) 判定（dry-run。台帳に残す）
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --report results/reports/ --json results/ledger/decide_<date>.json

# (6) action=proposed のときだけ: 提案を出す → **人がレビュー** → 適用
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --emit-proposal -o proposals/
patch --dry-run -p1 -d <param_file の親> -i proposals/<date>.patch     # 確認
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
    --emit-proposal --apply --applied-by <名前>
```

終了コード: **0** `none`（書き換え不要）/ **1** `proposed` / **2** 入力不正 / **3** `escalated` / **4** `blocked`。

## 1. 毎回守ること（守らないと母集団が壊れる）

| # | 守ること | 破ったときに起きること |
|---|---|---|
| 1 | **同じ向き・同じ経路**を走る | 往復混在は P2 の前提を壊す（設計 未決事項 4） |
| 2 | **降雨中・直後は解析から除外**（`--road-state`） | 雨中込みでは点推定でも完了条件を通らない（Phase C §14.1） |
| 3 | 構成（地図・区間 yaml・δ・ワークスペース）を**凍結** | `config_fingerprint` が割れ、ベースラインが使えなくなる |
| 3b | **pose の出どころを混ぜない**（生 bag と replay） | 同じ走行でも 80 m 窓で 0.11% 違う。`pose_source` が fatal なので自動で割れるが、割れたら別母集団として扱う |
| 4 | **N は複数日で積む**（現行区間で 20 本前後・3〜4 取得日） | 1 日 8 本では c(8)=0.0386% で σ̂ 0.044% が通らず `blocked` |
| 5 | Stage 1 に **`--vehicle-param` を必ず渡す** | `applied_global_sf` が空になり、`G_old` を台帳から復元できない。既存 70 本は空のままで、適用値が同じことは mtime と bag 時刻の突き合わせでしか示せていない（Phase D 実施記録 §7.4）|
| 6 | `--apply` は**提案をレビューしてから** | `--emit-proposal` なしの `--apply` はツールが拒否する |

## 2. `policy.yaml`（`policy_odaiba_shinagawa.yaml`）

| 節 | 内容 |
|---|---|
| `groups` | 群ごとの `baseline` / `runs` / `sections`。測定区間が方向ごとに別なので群も別 |
| `population` | 入力条件 — `road_state`（雨中・ウェットを外す）・`wet_policy`・`min_days`・構成の同一性 |
| `merge` | 群をまたいだ合流。`difference_test`（計画 §2.6） |
| `decision` | `k`（既定 2.5）・`min_runs`・`require_sigma_le_c_n`・`max_step`・目標 0.02%・偏りの注記 |
| `write_target` | **`global` 固定**（per_area は同時に動かさない＝二重補正ガード） |
| `global` / `per_area` | 書き換え先（**車載の実効パス**。ここの現在値が $G_{old}$ になる）と、実効スケール併記用の per-area 参照 |

**全キーの一覧と、各ルールを決めた日・出典**は
[技術レビュー用設計書 §6.3](../docs/localization/design/技術レビュー用設計書_6_運用設計.md)。
ここには運用で引く節の意味だけを置く。

## 3. `action` の読み方

| action | 意味 | 次にやること |
|---|---|---|
| `none` | 差は検出限界以下（\|Δ\| ≤ k·σ_eff） | 何もしない。台帳に残る |
| `proposed` | 有意 | 提案を出してレビュー → `--apply` |
| **`blocked`** | **この判定群では判定できない**（N 不足 / 単日 / σ̂ > c(N)） | **「差が無い」ではない。**走行を足す。必要 N がレポートに出る |
| `escalated` | \|Δ\| > `max_step`、または**群間の Δ が説明できない** | 人が見る。群間不一致は場所・当日条件側の疑い |

## 4. 台帳 `ledger/sf_ledger.csv`

**append-only。** `record_type` が `run`（走行 1 本）か `decision`（判定 1 回）。
同じ走行は 2 回書かない（鍵 = `run_id` + `passes_csv_sha256`）。
`--apply` は**行を書き換えず** `action=applied` の行を追記し、`parent_ts` で提案行を指す。
その行の `x_bar` が次の $\hat{x}_{base}$ になる。

## 5. 検証（V6 / V8 / V10）

```bash
# V6: ティック集計とのクロスチェック（bag は要らない）
python3 sf_verify_v6_v8.py v6 --runs results/runs/runs_sw53_pa

# V8: 欠損への頑健性（bag を写して topic を落とす。1 本 2 秒 + コピー時間）
python3 sf_verify_v6_v8.py v8 --bag <bag dir> --sections $S --run-id <id> --map $M

# V10 ほか単体テスト
python3 test_sfagg_decide.py && python3 test_sfagg_ledger.py \
  && python3 test_sfagg_proposal.py && python3 test_sfagg_report.py
```

**V6 の読み方**: ティック集計と区間弧長比の差は **一致を要求しない**。ティックごとの比の
ばらつきが sd 1.8%/tick あり、20〜35 本では SE 0.43% になる —— 区間弧長比の加重 SE 0.0072% より
**60 倍粗い**。差の内訳は 射影（弧長 vs 弦長）−0.042% / 窓ズレ（半ティック）0.017% /
量子化 0.001% で、いずれも 1 桁以上小さい。合格基準は「残差がティック雑音の 3σ 以内」。

## 6. 2 群（SW / NE）の合流

`|Δ_SW − Δ_NE| ≤ k·√(σ_eff,SW² + σ_eff,NE²)` を満たすときだけ合流し、外れたら `escalated`。
車両側の SF ドリフトは両方向に同符号・同程度で出るはずなので、**片群だけの Δ は場所・当日条件側の量**
（Phase C が SW だけに見た −0.094% のステップ）。黙って半分に薄めて提案しない。
**符号一致は要件にしない**（片群が Δ≃0 だと永久に提案が出ない）。
式の導出は [技術レビュー用設計書 §4.6](../docs/localization/design/技術レビュー用設計書_4_観測量と統計モデル.md)。

2026-09-17 の初回判定（dry-run）: SW Δ −0.0459%（デッドバンド 0.0477% の 0.96 倍）/ NE −0.0002% /
**合流 Δ −0.0225%、デッドバンド 0.0334% → `action=none`**。
Δ には $\hat{x}_{base}$ が 07-23 単日であることの偏り −0.02〜−0.03% が乗っている（rationale に必ず出る）。

---

# 取得日ごとの処理（リプレイ経路）

実施記録: `docs/localization/phase_B/phase_b_execution_record.md`。

```bash
# (a) リプレイ後 (run_replay_list.sh)、replay_list.txt の有効行を一括で Stage 1 → Stage 2。
#     SW / NE 両方の sections で Stage 1 を回し、通過した側に置く。run_id は MMDD_HHMMSS (例 0727_100817)。
#     周回外 (どちらも通過 0) は「???」と出して成果物を残さない。--only-done で再生と並行実行できる
./phase_b_process_replay_list.sh [--only-done] [replay_list.txt] [summary.log]
# (d) δ QC。--base で取得日フォルダを差し替える (既定は 07-23)。final_merged/ が 1 段深い階層も探す
python3 sf_delta_identity.py lag --base ~/rosbag_replay/x2_dev_…_20260727_090000 --runs 100817,101932,…
# Step 3
python3 sf_sigma_run.py --baseline results/baseline/baseline_sw.json --runs 'results/runs/runs_sw53_pb/*.run.json' \
    --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml --json results/analysis/phase_b/phase_b_sigma_run_sw_<日付>.json
```

| 置き場 | 中身 |
|---|---|
| `runs_sw53_pb/` `runs_ne53_pb/` | 判定群（`_pa` はベースラインで凍結。混ぜない）。07-27: SW 6 / NE 6 本 |
| `phase_b_sigma_run_{sw,ne}_20260914.json` | 1 日目の `sf_sigma_run.py --json` |

**2026-09-15: 2 日目（07-28）で Phase B は打ち切り。** $F$ 比が両群とも臨界超過（日間変動）。
**Phase A の σ_run（SW 0.0266% / NE 0.0241%）は単一日 7 本の下振れ**で、3 日で引き直すと日内だけで
約 0.040%、必要 N は 36〜45 本。日効果は δ 補正前でも端点推定でも同じ大きさで出るので観測量の
アーティファクトではない。SW と NE で 3 倍違う非対称は未解明 → Phase C。詳細は
[Phase B 実施記録](../docs/localization/phase_B/phase_b_execution_record.md) §6〜§8、§10。


---

# 取得日 1 日を通す — `phase_c_acquire_day.sh`

ダウンロードから測定までを 6 ステップで順に流す。1 日ぶんが無人で終わる。

```bash
./phase_c_acquire_day.sh --day 20260721 --url '<Mobility Observer の検索 URL>' --rm-mcap-after-stage1
./phase_c_acquire_day.sh --day 20260721 --from replay2          # 途中から再開
```

| ステップ | 内容 |
|---|---|
| `download` | `rosbag_download_filter_merge.sh` で取得 |
| `route` | `check_route_coverage.py` で周回外を外し、1 段目の `replay_list.txt` を生成 |
| `replay1` | `~/pilot-auto.x2` で `concatenated_only` 再生 |
| `list2` | 1 段目の db3 を探して 2 段目の `replay_list.txt` を生成 |
| `replay2` | `~/autoware` で `speed_scale_estimator_evaluation` 再生 |
| `measure` | Stage 1 / Stage 2 処理、σ_run 評価、気象突き合わせ、δ QC。`REPORT.txt` に出す |

**1 段目と 2 段目でワークスペースが違う**ので、再生はそれぞれサブシェルで `source` する。ワークスペースは再ビルドしない（凍結項目）。
ステップの完了は `~/.local/state/phase_c_<DAY>/` に記録し、落ちても同じコマンドで続きから走る。やり直すときは `--from`。

**`nohup` や `setsid` を付けない。** `launch_autoware.sh` は `ros2 bag play` の標準入力を `/dev/tty` から取るので、
制御端末を切り離すと再生が始まらないまま 60 秒のタイムアウトで終わる（1 本 79 秒・記録 32 KB が症状）。

`--rm-mcap-after-stage1` は 1 段目が成功した走行の原本 mcap を消す（**取り消せない**）。
07-21 は 22 セッションで、これを付けないと容量が足りない。


---

# キャンペーンを回す

数カ月分を 1 日ずつ無人で処理する（`sf_campaign.py`）。ツールの概要は
[README](README.md#数カ月キャンペーンの日次自動処理--sf_campaignpy)、設計と現状は
[キャンペーン計画](../docs/localization/campaign/campaign_automation_plan.md)。

```bash
cp campaign_example.yaml campaign_<name>.yaml && $EDITOR campaign_<name>.yaml
python3 sf_campaign.py --config campaign_<name>.yaml --dry-run    # 9 ステップの計画を確認する
python3 sf_campaign.py --config campaign_<name>.yaml              # 実行
python3 sf_campaign.py --config campaign_<name>.yaml --status     # 進捗と課題の集計
```

## 1 日の 9 ステップ

順序そのものが仕様で、`sfagg/campaign.py` の `DAY_STEPS` が唯一の定義。

| # | 段 | 中身 |
|---|---|---|
| 1 | `weather` | **処理の前に**取る。路面判定は 48 h 遡るので 2 日前から。失敗したら `weather_missing` として記録し、その日は「不明」扱い（判定群に入れない） |
| 2 | `download` | `log-file search` → `pull-filtered-rosbag`。**単位は走行（録画セッション）**で、要求は本数ではなく非圧縮サイズの合計で切る |
| 3 | `extract` | Stage 1。全群の sections で回し、通過のあった群に置く（`run_id` は `MMDD_hhmmss`） |
| 4 | `aggregate` | Stage 2 |
| 5 | `road` | `phase_c_weather_join.py --write-road-state` |
| 6 | `sigma` | 群ごとに `sf_sigma_run.py`。ベースライン凍結前は skip |
| 7 | `decide` | `sf_decide.py`。**dry-run 固定**（`--apply` は持たせない。`proposed` が出たら `--emit-proposal` の結果を保存するだけ） |
| 8 | `report` | `campaign_report.md` に 1 日 1 行 |
| 9 | `cleanup` | `keep_bags: false` なら bag を消す（passes / trace は残るので後から再集計できる） |

**冪等**。同じコマンドで再実行すると全ステップ skip する。**`state.json` を消しても出力を見て
skip する**（state は記録であって真実ではない）。SIGTERM / SIGINT は `KeyboardInterrupt` に
寄せてあるので、kill しても lock と state が残り、同じコマンドで続きから通る。

## 課題は `issues.jsonl` に構造化して残る

`{day, step, kind, detail}`。**kind は `sfagg/campaign.py` の `ISSUE_KINDS` に定数で固定**されていて、
**知らない kind を書こうとすると例外になる**（`--status` の集計表から漏れるのを防ぐため）。

| 系統 | kind |
|---|---|
| 取得・読み出し | `download_fail` / `bag_unreadable` / `missing_topic` / `no_loop_run` / `disk_low` |
| 走行単位の分割 | `split_missing` / `session_clipped` / `bag_time_gap` / `oversize_split` |
| 期間を通じた同一性 | `identity_change` / `vehicle_id_changed` / `map_version_mismatch` / `fingerprint_split` |
| 処理・判定 | `step_fail` / `slow_step` / `weather_missing` / `no_sections` / `baseline_pending` / `blocked_reason` |
| 構成変更の間接的な証人 | `regress_gap_band` |

**期間を通じた同一性**は初日の値を `identity_baseline.json` に凍結して毎日比べる。監視するのは
`area_map_version_id` / `autoware_version` / `catalog_id` / `environment_id` / `vehicle_id` の 5 つ。
**`firmware_release_id` は監視しない** —— 実測で日ごとに変わるので、入れると毎日課題が出て
本物の変化が埋もれる（記録はする）。

## 結果を読むときの注意 3 点

- **webauto の `environment_id` と `sfagg` の `environment_id` は全くの別物。** 前者は走行サイト
  （お台場・羽田など）、後者は LL2 の `degenerate_area`（トンネル内/外。Stage 1 の `env_all_zero`
  ゲート）。設定とコードでは前者を `webauto_environment_id` と明示的に書き分けている。
- **`observed_gates` を Phase B〜D と並べるときは同じ量ではない。** 実機のノードは NDT 安定性
  チェックを使っていないが、手元の replay は有効な状態で回していた。キャンペーンが記録するのは
  **実機のゲート**で、測りたいのは実機なのでこれ自体は正しい方向。
- **毎日の判定は多重検定になる。** 同じ母集団に毎日判定を当てると偽の `proposed` が出やすい。
  キャンペーンの結果としては「誤提案が何回出たか」を数えること。
