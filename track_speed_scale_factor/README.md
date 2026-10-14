# track_speed_scale_factor

運行後の走行ログから、**地図上に固定した区間**で車速スケールファクタ（SF）を測り、基準値との差を
統計的に判定して、必要なら設定ファイルの書き換えを提案・適用し、判断を台帳に残すオフラインの
パイプライン。

```
区間の固定        走行ごとの観測量        判定・提案・適用
Stage A / B   →   Stage 1 / 2 (sfagg)  →  Stage 3 (sf_decide.py) + 台帳
地図と実走で      bag → passes.csv →      基準値との差 Δ を検定し、
区間を決めて      run.json (x̂_run)       提案 patch を出して台帳に残す
以後動かさない
```

**測れるのは「SF が変わったか」であって「SF はいくつか」ではない。** 窓の端点に乗る場所固定の
オフセットが x̂ に直接入るので絶対値は言えないが、区間と窓を凍結している限り差分では完全に
相殺する。この性質がツール全体の設計を決めている（[設計書 §2.2](../docs/localization/design/技術レビュー用設計書_2_設計の骨格.md)）。

SF の場所依存性を XY 地図上で可視化・定量化する元のツール（ICC・置換検定・L_corr）は
[`../analyze_speed_scale_place_dependency/`](../analyze_speed_scale_place_dependency/README.md)
に分けた（2026-10-07。旧フォルダ名 `speed_scale_place_dependency/`）。

## 前提

- **本ディレクトリを cwd にして**走らせる（出力パスがここからの相対）
- Python 3。`numpy` / `pyyaml` が要る。bag の読み出しは `sfagg/bagio.py` で完結していて **ROS は要らない**
  （`.db3` は CDR を直接、`.mcap` は `mcap` ライブラリで読む）。例外は `phase_c_ndt_lat_stratify.py`
  だけで、これは `/diagnostics` を読むので `rosbag2_py` と `diagnostic_msgs` が要る
- Stage 1 には **`--map`（lanelet2 地図）と `--vehicle-param`（車載の
  `vehicle_velocity_converter.param.yaml`）が必須**。落とすと壊れていない走行が `env_all_zero` で
  棄却されたり、適用中の SF が記録されず $G_{old}$ を台帳から復元できなくなる

## 使い方

**1 回の判定を通す手順・毎回守ること・`policy.yaml`・台帳・検証・キャンペーンの回し方は
[OPERATIONS.md](OPERATIONS.md)** にある。最短の形はこう:

```bash
M=~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm
S=results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml

python3 sf_extract_run.py --bag <bag> --sections $S --map $M \
    --vehicle-param <車載の vehicle_velocity_converter.param.yaml> \
    -o results/runs/runs_sw53_pb --run-id <MMDD_hhmmss>        # Stage 1: bag -> passes.csv
python3 sf_aggregate_run.py --passes results/runs/runs_sw53_pb/<id>.passes.csv \
    --sections $S -o results/runs/runs_sw53_pb                 # Stage 2: passes.csv -> run.json
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml \
    --ledger results/ledger/sf_ledger.csv --report results/reports/   # Stage 3: 判定（dry-run）
```

**各スクリプトのオプションは `--help` に出る。** 設計の意図と「なぜこの形か」は各ファイル冒頭の
docstring にある（`rescore_sf_sections_arc.py` なら 151 行、`extract_sf_measurement_sections.py` なら
84 行）。この README には**一覧と、壊れる操作と、制限**だけを置く。

## ディレクトリ構成（2026-10-07 整理）

スクリプト・`sfagg/`・テスト・設定の雛形（`policy_odaiba_shinagawa.yaml`・`campaign_example.yaml`）は
直下、計測・解析の出力は `results/` に置く。

| 置き場 | 中身 |
|---|---|
| `results/sections/` | 区間選定の成果物（`sf_measurement_sections*.yaml`・`candidates_*`・`passes_*.csv`・`route_cells_*.csv`） |
| `results/baseline/` | `baseline_{sw,ne}.json` |
| `results/runs/` | 走行ごとの出力 `runs_*`（Stage 1 / 2）。旧 `runs/`（09-02 の 2 本）は `runs_0902/` |
| `results/analysis/phase_b/`, `phase_c/` | σ_run 評価 JSON・路面判定・NDT 層別など Phase B/C の解析出力 |
| `results/analysis/window_sens/`, `delta_id/` | 窓感度・δ 同定のログ |
| `results/ledger/`, `results/reports/` | Stage 3 の台帳・判定ログとレポート |
| `results/weather/` | `fetch_jma_weather.py` が落とす気象 CSV（取得日ごと） |
| `results/campaigns/<name>/` | キャンペーンの作業ディレクトリ。**自己完結**（区間・ベースライン・走行・台帳・レポート・`policy.yaml`・`state.json`・`issues.jsonl` を内包し、上の `results/` 直下には触らない） |
| `results/_backup/` | 再処理前の退避（`*.bak-*`。ファイル・`runs_*` とも） |

`results/runs/`・`results/_backup/runs_*/`・`results/analysis/{window_sens,delta_id}/`・
`results/campaigns/`・`results/weather/` は git 管理外。`docs/localization/` 本文中の識別子としての
ファイル名（例「`runs_ne53_pb` の 31 本」）は整理前の書き方のままなので、上の表で読み替えること。

## スクリプト一覧

### 本番パイプライン

| スクリプト | 何をするか |
|---|---|
| [`sf_extract_run.py`](sf_extract_run.py) | **Stage 1**。bag から区間ごとの通過を切り出して `passes.csv` と `trace.csv.gz` を書く。`--pose-source` で pose の出どころを明示できる |
| [`sf_aggregate_run.py`](sf_aggregate_run.py) | **Stage 2**。`passes.csv` を長さ加重して走行代表値 `x̂_run` を出し `run.json` に書く |
| [`sf_sigma_run.py`](sf_sigma_run.py) | ベースラインの凍結（`--write-baseline`）と σ̂_run / c(N) / 必要 N の評価。exit 0 = 完了条件を満たした / 1 = まだ / 2 = 同じ母集団でない |
| [`sf_decide.py`](sf_decide.py) | **Stage 3**。判定・提案 patch・適用・台帳・レポート。終了コードは 0 `none` / 1 `proposed` / 2 入力不正 / 3 `escalated` / 4 `blocked` |
| [`sf_campaign.py`](sf_campaign.py) | 数カ月分を 1 日ずつ無人で処理する。設定は [`campaign_example.yaml`](campaign_example.yaml)（キーの意味はファイル自身に書いてある） |
| [`sf_verify_v6_v8.py`](sf_verify_v6_v8.py) | V6（ティック集計とのクロスチェック）と V8（欠損への頑健性） |
| [`sf_wear_trend.py`](sf_wear_trend.py) | **済んだキャンペーンの経時トレンド**（段差・摩耗・日内ドリフト）。`sf_decide.py` が 1 回の判定を出すのに対し、こちらは半年の並びを出す。図 8 枚 ＋ 日次 CSV。**bag は要らない** |
| [`sf_backfill_odometer.py`](sf_backfill_odometer.py) | 済んだキャンペーンに**オドメーターと適用中 SF**を後付けする。`run_meta.json` の log-file ID から記録用 3 トピックだけ再要求する。`run.json` は書き換えない（台帳の `run_json_sha256` が壊れるため）|
| [`sfagg/`](sfagg/) | 上記が共有する実装。`bagio`（bag 読み出し）/ `observable`（観測量）/ `sections` / `aggregate` / `stats` / `decide` / `ledger` / `proposal` / `report` / `config`（fingerprint）/ `campaign` / `wear`（経時トレンド）|

### 区間の選定（Stage A / B）

| スクリプト | 何をするか |
|---|---|
| [`extract_sf_measurement_sections.py`](extract_sf_measurement_sections.py) | **Stage A**。LL2 地図だけで候補区間を切る（A1〜A10）。`--sweep` で閾値スイープ表、`--validate` で座標系と勾配計算の検算。**新しい地図では必ず `--validate` を回す** |
| [`rescore_sf_sections_arc.py`](rescore_sf_sections_arc.py) | **Stage B**。実走ログで候補を採点して確定区間を決める。`--pass-report` が全候補 × 走行の合否 CSV を出す（**棄却区間の内訳はここにしか残らない**） |
| [`score_sf_measurement_sections.py`](score_sf_measurement_sections.py) | 旧 Stage B（セル統計での採点）。現行は `rescore_*` を使う |
| [`sf_route_cells.py`](sf_route_cells.py) | bag から `--validate` 用のセル CSV を作る |
| [`check_route_coverage.py`](check_route_coverage.py) | `nav_sat_fix` だけで周回外の走行を外す。**原本 mcap のまま読める**（31 GB が 1.8 秒）ので、1 本 8〜13 分のリプレイの**前**に使う |

### 切り分け・感度解析

| スクリプト | 何をするか |
|---|---|
| [`sf_window_sensitivity.py`](sf_window_sensitivity.py) | `trace.csv.gz` から窓を切り直して x̂ / σ_run の窓依存を出す（**bag は要らない**）。9 モード（`selfcheck` / `profile` / `trim` / `slide` / `pair` / `width` / `offset` / `estimator` / `groupest`）。**判定に使う数字が要るときは `groupest`** |
| [`sf_delta_identity.py`](sf_delta_identity.py) | δ（pose と `velocity_status` の stamp 相対オフセット）を測り、どちら側の量かを切り分ける。4 モード（`stamp` / `lag` / `gnss` / `accuracy`）。**`lag` は生 bag / mcap / 分割も読む**（`--bag rid=a.mcap,b.mcap`）。`--json` で機械可読の結果を出す |
| [`fetch_jma_weather.py`](fetch_jma_weather.py) | 気象庁から取得日ぶんの毎時データを落とす。路面判定が 48 h 遡るので**2 日前から**取り、当日ぶんはアメダス JSON で埋める |
| [`phase_c_weather_join.py`](phase_c_weather_join.py) | 気象データを各走行の中央時刻に当て、路面状態（乾 / 要注意 / ウェット / 雨中）を判定する。`--write-road-state` が Stage 3 の入力になる |

### Phase C の調査用（使い捨てではないが、現行の判定経路には入らない）

| スクリプト | 何を見たか |
|---|---|
| [`phase_c_speed_dependency.py`](phase_c_speed_dependency.py) | 日効果が車速依存で説明できるか（**棄却**。説明率 −14〜+3%） |
| [`phase_c_day_qc.py`](phase_c_day_qc.py) | 取得日 1 日ぶんの `run.json` を QC 観点で 1 行にまとめる |
| [`phase_c_lat_corr_by_day.py`](phase_c_lat_corr_by_day.py) | 区間 × 日の r(x̂, 横位置)。雨中を除いて引き直す |
| [`phase_c_lat_slope_by_section.py`](phase_c_lat_slope_by_section.py) | 横位置依存が `sf_101` 固有か NE 全体か（**区間固有**。走査用の区間は測定区間ではない） |
| [`phase_c_nbase_recheck.py`](phase_c_nbase_recheck.py) | 07-21 を 07-23 に合流して $N_{base}$ を上げてよいかの試算 |
| [`phase_c_within_day_sigma.py`](phase_c_within_day_sigma.py) | 日内 σ_run と必要 N の再試算 |
| [`phase_c_ndt_lat_stratify.py`](phase_c_ndt_lat_stratify.py) | 横位置依存が NDT の収束品質で説明できるか（`/diagnostics` を読むので ROS 2 が要る） |
| [`phase_c_ex_ne0721.py`](phase_c_ex_ne0721.py) | 07-21 NE の浮きの分解 |
| [`phase_c_acquire_day.sh`](phase_c_acquire_day.sh) / [`phase_b_process_replay_list.sh`](phase_b_process_replay_list.sh) | リプレイ経路で取得日 1 日を通す。手順は [OPERATIONS.md](OPERATIONS.md#取得日-1-日を通す--phase_c_acquire_daysh) |
| [`reprocess_delta_model.sh`](reprocess_delta_model.sh) | δ の当て方を変えたときの 70 本の再処理 |

## 壊れる操作

母集団・ベースライン・観測量の同一性を壊すもの。**運用で毎回守ることは
[OPERATIONS.md](OPERATIONS.md#1-毎回守ること守らないと母集団が壊れる)** にある。

- **区間集合・窓・δ・地図を変えたら `config_fingerprint` が割れる。** それが正しい挙動で、
  割れたベースラインは使えない。閾値を触る（A4、B8b、`--rollup rate`、`--b3-mode gate` …）のは
  すべて「区間集合の変更」として同じ扱いになる
- **δ は構成の属性で、CLI からは渡せない。** `sections.yaml` の `meta.aggregation.delta_ms` に置く。
  `sf_aggregate_run.py --delta-ms` は廃止した（観測量に昇格した後も残すと**二重に当たる**）。
  感度解析は `sf_window_sensitivity.py --deltas-ms`。**既定値は置かない** —— δ は
  ルート・車両ごとの定数なので、変わったら `sf_delta_identity.py lag` で測り直す。
  キャンペーンは**初日の走行で自動的に測る**（`delta_ms: measure`）
- **生 bag と replay を混ぜない。** 同じ走行でも 80 m 窓で x̂ が 0.11% 違う。`pose_source` が
  `FATAL_KEYS` に入っているので自動で割れるが、割れたら別母集団として扱うこと
- **旧 `passes.csv` は読めない（意図的）。** Phase A 前のものは `x_hat_regress_arc` が無いので
  exit 2 になる。再抽出すること
- **1 走行が複数ファイルに分かれていたら `--bag id=a.mcap,b.mcap` と渡す。** 別々の走行として
  渡すと、ファイル境界をまたぐ通過が両方で「通過なし」になる
- **A4 を 1 m 上げると使える長さは 2 m 減る**（停止地物の前後から引かれるため）。地物を足すと
  長さだけ削れて改善しないので、変えるなら比較表を作り直すこと
- **`--mode profile` の局所 x̂ を「場所ごとの SF」と読んではいけない。** グリッドを 1.5 m ずらす
  だけでビン値が最大 0.34% 動く。推定量の比較も窓 1 つでやってはいけない（σ_run は窓位置で
  3.5 倍振れる）
- **`phase_c_acquire_day.sh` に `nohup` / `setsid` を付けない。** `ros2 bag play` の標準入力が
  `/dev/tty` なので、制御端末を切り離すと再生が始まらないまま 60 秒で終わる

## 既知の制限

- **A8 は隣接車線を弾かない。** 並行車線の等価クラス宣言（`parallel_group`）は実装済だが、
  `lane_change` タグによる除外は未実装。代表の選択は Stage B の B8b が受けている
- **1 区間あたり 1 パスしか取らない**（`rescore_sf_sections_arc.py` は最長の連続塊、
  `sf_window_sensitivity.py` は `--pass-idx 0`）。同じ区間を 1 走行で複数回通る運行では取りこぼす
- **σ_run は判定入力としては正しいが、物理量としては読めない。** 実測のほぼ全部が端点ノイズで、
  `runs_needed` は窓位置を 2 m 刻みで振ると 3, 4, 5, …, 132, None と跳ぶ。単一の値として読まないこと
- **`k_end` は地図固有**（odaiba_shinagawa 3.55〜3.75 cm / odaiba_rinkai 1.2〜2.3 cm）。
  窓くじを固定値で見積もるとルートによって 3 倍外す
- **δ の帰属は 63〜100% が車両側までしか絞れていない。** $L_{imu}$ が唯一の未知量で、
  `/sensing/imu/from_can_bus` を記録すれば閉じる
- **δ を測り直すと母集団が切れる。** δ は `FATAL_KEYS` なので、値が変われば
  `config_fingerprint` が必ず割れる。キャンペーンは**自動では測り直さない** ——
  車両が変わったら `delta_stale` を出すだけで、実行は `--redo delta` の手動トリガ。
  測り直したらその日から新しい母集団になり、ベースラインを取り直すまで `baseline_pending`
- **生 bag の δ は replay の δ と違う。** 同じツールで測って 07-14 の生 bag 37.8 ms
  （SE 2.6、19 走行）に対し 07-23 の replay は 49.9 ms。pose が違うので当然だが、
  **差 12 ms は 80 m 区間で 0.0071%** に効くので、replay で測った値を実機に当ててはいけない
- **PCD 地図の変更は、bag の外から検知する**（2026-10-14）。`area_map_version_id` は LL2 を
  含む版 ID なので PCD の変化を直接は表さず、**生 bag に PCD は入っていない**。代わりに
  車両に配られたのと同じ地図を `webauto map area-map pull` で取り直し、**測定区間の周辺
  タイルの内容ダイジェスト**で母集団を分ける（`sf_map_digest.py` / `map_digests.yaml`、
  [設計書 §6.4.7](../docs/localization/design/技術レビュー用設計書_6_運用設計.md)）。
  **NDT パラメータとキャリブレーションには今も材料が無く**、`policy.yaml` の
  `epochs:` 宣言で受ける

## 資料

| 資料 | 内容 |
|---|---|
| [OPERATIONS.md](OPERATIONS.md) | **運用手順**。1 回の判定の通し、毎回守ること、`policy.yaml`、台帳、検証、取得日の処理、キャンペーンの回し方 |
| [概要設計書](../docs/localization/design/オフライン車速SF測定ツール_概要設計書.md) | 何を作り、どこまで動いていて、何が分かったか。**理由と導出は書かない** |
| [技術レビュー用設計書](../docs/localization/design/技術レビュー用設計書_0_目次.md) | 設計判断の導出・実測表・比較した案・変更履歴。§2 設計の骨格 / §3 システム構成 / §4 観測量と統計モデル / §5 検証と実測結果 / §6 運用設計 |
| [キャンペーン計画](../docs/localization/campaign/campaign_automation_plan.md) | `sf_campaign.py` の設計と現状、実データ調査、残っている課題 |
| [キャンペーン結果評価](../docs/localization/campaign/campaign_result_evaluation.md) | **半年 191 日の結果を読む（2026-10-09）。「タイヤ摩耗を追跡できるか」への回答。** 離散ステップは 08-04 の 1 回（−0.23%）だけで、地図は半年間不変。段差の切り分けは「%が揃うか絶対量が揃うか」で行う |
| [Phase A〜D の記録](../docs/localization/README.md) | 観測量の昇格（A）/ 走行を積む（B）/ 日効果の切り分け（C）/ 判定機構（D）の計画と実施記録 |
| [σ_run 実施記録](../docs/localization/sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) | 一次資料。§14 実装 #1〜#5、§16 窓依存の機構、§17 δ の正体、§18 推定量の比較 |

**用語**（`c(N)` / `c(inf)` / 3 つの掃引・観測量の定義・4 推定量・`regress_gap`）は
[技術レビュー用設計書 §4](../docs/localization/design/技術レビュー用設計書_4_観測量と統計モデル.md) にまとめてある。
