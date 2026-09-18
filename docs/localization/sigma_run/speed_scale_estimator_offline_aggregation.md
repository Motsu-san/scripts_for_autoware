# 車速SF オフライン集計・判定ツール 設計（TODO#2 / S2-5）

> **状態**: 設計確定（2026-09-04）。実装 **#0 / #1 / #1b / #2 / #3 / #4 / #5 完了**（2026-09-04）／**#6 / #7 / #8 完了**（2026-09-08）／#9 以降未着手。
> **関連**: [測定区間の抽出](speed_scale_estimator_measurement_section_extraction.md) ／ [場所依存性の測定](../report/investigations/speed_scale_estimator_place_dependency_measurement.md) ／ [タイヤ起因ドリフトの補正方針](../report/investigations/speed_scale_estimator_tire_drift_correction_policy.md) ／ [報告資料 本編](../report/オンライン車速SF推定_報告資料_本編_新構成.md)
>
> 本文中の実測値は、既存 2 走行
> `record_replay_20260902_161231` / `record_replay_20260902_172304` に対して
> 本設計の検討中に実測したもの。bag の実体（`sf_map.csv` と同一の 2 走行）:
>
> ```
> ~/rosbag_replay/Odaiba_Rinkai/x2_dev_cfa23601-…-edfc7e080d8c_20250213_111100/
>     record_replay_20260717_170118_concatenated/
>     record_replay_20260902_161231_for_SF_evaluation/record_replay_20260902_161231_0.db3   # run1
> ~/rosbag_replay/Odaiba_Rinkai/x2_dev_cfa23601-…-edfc7e080d8c_20250213_141300/
>     record_replay_20260626_160245_concatenated/
>     record_replay_20260902_172304/record_replay_20260902_172304_0.db3                     # run2
> ```

## Context

`../report/オンライン車速SF推定_報告資料_本編_新構成.md` §6.3 TODO#2（S2-5）「オフライン集計の仕組み化（固定した測定区間での差分集計）」の実装。

§4.1 の運用像がゴール:

```
運行中：SF 推定値を蓄積（書き換えはしない）
運行後：固定した測定区間でオフライン集計 → 推定値 x̂ と ばらつき σ_eff
判定  ：|x̂ − ベースライン| > k·σ_eff  （k = 2.5。2026-09-17 に 2 → 2.5、下の §判定式の注記）
走行前：有意ならパラメータを書き換える（人手レビュー可能な離散変更）
```

前段の測定区間固定は完了済み（`speed_scale_estimator_measurement_section_extraction.md`）。確定 9 区間 / 1,335 m が `~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml` にある。

このツールが解く問題:
1. **カバレッジバイアスの構造的除去** — 固定 9 区間を**区間単位で**集計する。セル単位のままだと固定区間内でも Jaccard 0.59 にしかならず復活する
2. **TODO#1（σ_run の実測）** — N 走行分の x̂_run が出れば副産物として得られる。§6.5 のクリティカルパス 2 本のうち片方がこれで埋まる

---

## 中核の設計判断：観測量をノードから独立させる

**オンライン推定器（KF）の役割は異常検知に限定し、計測はオフラインで生の NDT pose と車速から独立に行う。**
§7.4 の役割分担（主計測器 vs 副計測器 B-2/B-3）と §6.4 穴6「診断集計はオフライン化」に忠実な構成。

### 観測量

```
x̂_s = D_pose(区間 s の通過)  /  ∫ v_wheel dt   （同一の時間窓 [t_entry, t_exit]）

D_pose : /localization/pose_estimator/pose（= 生の NDT スキャンマッチ結果、10 Hz）の弧長
v_wheel: /vehicle/status/velocity_status（= 生の車輪速、100 Hz、グローバル SF 適用前）
```

区間 1 通過 = 1 サンプル。窓長は 11〜22 秒 / 110〜215 m。

### 実測比較（既存 2 走行、本計画で実施）

| 観測量 | 走行間差 std（9区間） | ルート平均の加重SE |
|---|---|---|
| ノードのティック（0.3 s 窓）を区間集計 | 0.0566〜0.0777% | 0.0209〜0.0228% |
| **区間の弧長比（本設計）** | **0.0209〜0.0236%** | **0.0072〜0.0080%** |

区間境界を pose 補間で厳密に切り直しても SE は 0.0072% → 0.0074% でほぼ不変。弦長（両端 2 点のみ）で計算しても 0.0080%。~~**窓の切り方に依存しない頑健な精度**であることを確認済み。~~

> **2026-09-10 訂正 — 「窓の切り方に依存しない」は誤りだった。**
> 実測記録 [§16](verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) が反例を出している:
> **同一車線の入れ子の窓（135 m ⊃ 80 m）だけで平均 x̂ が 0.120% 動き**、窓位置を数 m 振るだけでも
> x̂ が 0.1% 級で動く。窓の選び方に由来する不確かさ（窓くじ）は 1σ で **SW 0.034% / NE 0.067%**
> あり、**デッドバンド 0.02% の 1.7〜3.4 倍**である。
>
> 上の 3 つの比較（pose 補間で境界を切り直す／弦長にする）は、**窓の端点を同じ場所に置いたままの
> 小さな摂動しか見ていない。** 実際に効くのは端点の**位置**を動かしたときの縦オフセット差
> $\Delta e/D$（$e_{rms}=3.5$ cm の場所固定成分）で、この摂動群では原理的に検出できない量だった。
> 3 つの値が一致したのは頑健性の証拠ではなく、**同じ端点を共有していたから**である。
>
> **帰結:** 本設計の観測量（区間の弧長比）を採用した根拠のうち、**「窓の切り方に頑健」という 1 本は崩れている。**
> 残る根拠（窓ズレアーティファクトの消滅・量子化の平均化・旋回の射影誤差が無い・ノード実装からの独立）は
> そのまま有効で、**ティック集計より 1 桁良いという結論も変わらない。**
> ただし **絶対 SF の精度をこの SE（0.0072〜0.0080%）で語ってはいけない。**
> SE は走行間ばらつきの標準誤差であって、**窓くじは N を積んでも下がらない**（§16.7 (1)）。
> **判定はベースラインとの差分（同一区間集合・同一窓）でのみ 0.02% が成立する**（§16.7 (4)）。
> なお窓くじ自体は推定量を全 pose 回帰（`regress_arc`）に替えると NE で 0.0159% まで下がる（§18.1）。

参考値: run1 ルート平均比 0.997044 / run2 0.996818 / 現在適用中 `speed_scale_factor` 0.995975。

### なぜ良くなるか

| 理由 | 内容 |
|---|---|
| **窓ズレアーティファクトが原理的に消える** | 0.3 s 窓では $-a\Delta t/(2v)$ が乗る。区間全体を 1 窓にすると始点・終点の速度差だけで決まり、巡航区間ではほぼゼロ |
| **量子化が平均される** | `v_wheel` の量子化 0.0102 m/s（6 m/s で 0.17%）は「値が保持される区間で相関する」ためセル平均では消えない（place_dependency §4）。窓を 60 倍長くすることで解ける |
| **旋回による過小評価が無くなる** | ノードの $v_{pose} = \mathrm{dot}(\Delta p,\ \text{車体x軸})/dt$ は**射影**なので旋回時に経路長を過小評価する（`AngularVelocityTooHigh` ゲートの存在理由）。$D_{arc}=\Sigma\|\Delta p\|$ は射影しないのでこの誤差が無い |
| **ノード実装から独立** | ゲート閾値・窓定義・KF の Q/R が変わっても過去データを一貫条件で再集計できる。TODO#3（推定パラメータ再調整）と干渉しない。ティック位相の復元問題も消える |

---

## ノードのゲート：必要情報とオフライン実施可否

**全ゲートの入力が記録可能で、ノードが動いていなくても判定できる。**

| ノードのゲート | 必要な情報 | トピック | オフライン | 区間パス単位への読み替え |
|---|---|---|---|---|
| `TimeDifferenceTooLarge` (≤0.5 s) | pose stamp | pose | ✅ | `pose_gap_max_s`（欠測検知） |
| `VelocityReportTimestampMismatch` (≤0.2 s) | velocity stamp | velocity_status | ✅ | `vel_gap_max_s` |
| `ImuTimestampMismatch` (≤0.2 s) | imu stamp | **imu** | ✅ | `imu_gap_max_s` |
| `AngularVelocityTooHigh` (\|ω_z\| ≤ 0.0105) | **IMU ω_z** | **imu** | ✅ | **区間内 \|ω_z\| の p99 / max / ゲート超過率** |
| `VelocityTooHigh` / `TooLow` (6〜17 m/s) | v_pose | pose | ✅ | 区間内 `v_min` / `v_max` |
| `VelocityReportTooSmall` | v_wheel | velocity_status | ✅ | 停止検知 |
| `NdtCorrectionTooLarge` (long ≤ 0.15, lat ≤ 0.25) | NDT 補正 | initial_to_result_relative_pose（**または pose+車速から代替**、下記） | ⚠️ | 区間内 \|補正\| の max / 平均 |
| `DegenerateEnvironment` (env ∈ [0]) | pose の位置 + LL2 | **トピック不要**（下記） | ✅ | `env_all_zero` |
| `PoseEmpty` / `ImuEmpty` / `VelocityReportEmpty` | — | — | ✅ | 欠測 |
| `WaitingForNextPose` | — | — | — | 該当なし（初回のみ） |

**→ SF 更新ループは完全にオフラインで完結する。** ノードにしか無い状態は ①KF の内部状態 ②タイマ位相 の 2 つだけで、どちらも本設計では使わない。

唯一の例外は「**ノードが実際に何を採択したかのティック単位の完全再現**」で、タイマ位相が bag から復元できない（place_dependency §2.1）。これはクロスチェック専用なので `debug_info` を記録しておけば足りる。

### debug 出力への依存をどこまで外せるか

`environment_id` と `initial_to_result_relative_pose` はどちらも debug 出力なので、恒久的な依存にすべきでない。実測で確認した:

| 対象 | オフライン再現 | 根拠 |
|---|---|---|
| **`environment_id`** | ✅ **トピック不要** | `EnvironmentClassifier::classify()`（`environment_classifier.cpp:68-100`）は LL2 の `degenerate_area` ポリゴンに対する `boost::geometry::within` の**単純な 2D 点-多角形判定のみ**。ヒステリシスもバッファも無く、外側は `default_environment_id: 0`、内側は subtype→id マップ。入力 pose は `/localization/pose_estimator/ndt_scan_matcher/pose_with_covariance` で、記録済みの `pose` と同一位置。**実測で 2 走行 48,300 サンプル、不一致 0 件の完全一致を確認** |
| **NDT 補正の「大きさ」** | ✅ **トピック不要** | pose と車速だけで作れる **10 Hz ステップ残差 $\|\Delta p\| - \int v\,dt$ の std** が代替になる。実測 19〜55 mm、`ndt_long_absmax` との **corr = 0.774** |
| **NDT 補正の「符号つき平均」** | ⚠️ **代替不可** | 定義は `inverse_transform_pose(result_pose, interpolated_initial_pose)`（`ndt_scan_matcher_core.cpp:810-815`、初期 pose は `:648` の `interpolation_result.interpolated_pose`）。EKF が NDT に渡した**補間済み** pose が要るので、`initial_pose_with_covariance`（これも debug 出力）を録るか、EKF の `biased_pose` を録って `SmartPoseBuffer::interpolate` を再実装するかしかない。**どちらも依存が減らず増える** |

**方針**:
- **`environment_id` はトピック記録をやめ、LL2 + pose からオフラインで判定する。** 副次効果として §6.4 穴3（`environment_adaptor` が起動していないと `environment_id` が来ず推定が一度も更新されない）の依存が消え、**`environment_adaptor` が動いていない bag でも集計できる**
- **`initial_to_result_relative_pose` は必須トピックとして扱う。** AWF 上流では debug 出力の位置づけだが、**pilot.auto 側では必須扱いとする**方針が確定した（本計画の調査で判明）。したがって:
  - **記録を必須とし、欠けた走行は P2 で棄却する**（「取れれば見る」ではない）
  - `ndt_step_resid_std_mm`（corr 0.774）は**冗長系**として併記し、両者が乖離したら記録の健全性を疑う材料にする
  - 上流の AWF 側で debug 扱いのまま remap 名や publish 条件が変わるリスクがあるので、**`config_fingerprint` に「このトピックが存在したか」を含める**（実装 #7: `topic_presence` / `topic_map` として **warn バケツ**に入れた。fatal にすると `debug_info` を落とした bag が別グループに落ちて V8④ が壊れる）
  - なお `ndt_long_signed`（符号つき）は extraction doc §E が「$v_{pose}$ は NDT pose 差分から作られるため `ratio` と機械的に結合している可能性がある」と指摘しており、**選定基準・QC としては使えるが因果の主張には使えない**。この但し書きはレポートに常時表示する

### IMU は必要（記録する）

$D_{arc}$ も $\int v\,dt$ も**同じ実走行経路**を測るので、車線変更で経路が伸びれば両方伸び、比そのものにバイアスは生じない。それでも IMU が要る理由は 5 つ:

1. **区間の同一性の検証** — 差分で系統項（ε_map）が消える前提は「毎回同じ経路を通る」こと。車線変更が起きた走行は違う ε_map を通るので棄却が要る。**実測では 2 走行の横位置差が 0.04〜0.23 m で前提は成立しているが、確認しないと分からない**
2. **タイヤ横すべり角** — 横方向操作中は転がり距離 = 経路長 / cos(slip)。slip 1° で 0.015% と、目標 0.02% と同オーダー
3. **pose 由来の yaw rate では代替にならない** — pose 10 Hz に対し IMU は 193 Hz。数値微分のノイズが下表の 0.007〜0.018 rad/s を分解できない
4. **ノードのゲート再現に必須** — `AngularVelocityTooHigh` は IMU ω_z のみが入力
5. **A8（隣接車線なし）が未実装**（区間抽出の残件#1）— 区間に隣接車線がある前提で設計する

### 区間パス単位の QC（実測値、全 9 区間 × 2 走行）

| QC 項目 | 実測レンジ | 扱い |
|---|---|---|
| `env_all_zero`（**LL2 から計算**） | 全区間 True | **ハードゲート** |
| 窓内最低速度 (≥ `min_speed` 6.0) | 9.03〜9.75 m/s | **ハードゲート** |
| 通過の連続性（停止・区間離脱なし） | 全区間 連続 | **ハードゲート** |
| **\|ω_z\| p99** | 0.0071〜0.0154 rad/s | QC。車線変更なら 1 桁大きい |
| **\|ω_z\| max** | ≤ 0.0183 rad/s | QC |
| **ノードのゲート 0.0105 超過率** | 0.0〜4.8% | QC。**直線区間でも超過する**（R=500 m は 10 m/s で ω=0.02 rad/s に相当し、ノードのゲートは元々際どい） |
| **区間内の横位置レンジ** | 0.10〜0.49 m（sf_004 のみ 2.07〜2.35 m） | QC |
| **走行間の横位置差**（同一 s での比較） | 0.04〜0.23 m | **区間同一性の直接指標。これが最重要** |
| NDT 縦補正の窓内 \|max\| | 0.077〜0.165 m | QC。sf_011 run1 が 0.165（ノード閾値 0.15 超）。ハードゲートにせず記録 |
| `arc − chord`（曲率の効果） | 0.0038〜0.0269% | 健全性。走行間で動いたら pose ノイズ水準の変化を警告 |

> 区間ポリラインは left/right 境界から**生成した**センターラインで、実走行ラインとは 0.6〜3.6 m ずれる。**横位置の絶対値を基準に使ってはいけない。** 使うのは ①区間内のレンジ（区間内の相対変化）②走行間の同一 s での差（区間同一性）の 2 つ。

### 何を失うか

- **Stage B の区間採点をやり直す必要がある** — 確定 9 区間はセル/ティック統計（かつ `max_ndt_lateral_correction = 0.15` の誤った既定値）で採点された。Stage A の地図基準は有効なので区間集合はおそらく変わらないが、**新観測量での再採点は必須**（実装 #0）。→ **実施済み。区間集合は変わらなかった**（下記「実装 #0 の結果」）
- **§5.2 のサイジングが変わる** — 「0.02% に 14 km」は 0.3 s 窓の 1 サンプルノイズ 1.07% からの逆算。区間単位では **1 走行で SE 0.0072%** に達するので距離は律速でなくなる。残る律速は σ_run（積載・気温の走行ごとオフセット）だけで、これは §5.2 の予測どおり

`debug_info` は**引き続き記録する**（1.7 MB / 38分）。用途は ①§7.4 B-2/B-3 の異常検知記録（棄却理由ヒストグラム・KF トレンド）②観測量のクロスチェック。**計測には使わない。**

---

## 決定事項（ユーザー確認済み）

| 項目 | 決定 |
|---|---|
| 書き換え先 | **グローバル `speed_scale_factor`**（`vehicle_velocity_converter.param.yaml`） |
| サンプルデータ形式 | **bag → CSV の2段構え**。CSV が一次資料、bag は破棄可 |
| 自動化範囲 | 提案 diff 生成 + **`--apply` オプション（既定 off、バックアップ付き）** |
| 実行形態 | **全部手動 CLI**（systemd 化はしない） |

> ⚠️ **書き換え先についての申し送り**（決定は覆さない）
> 資料 §2.4/§7.4 は「維持ループの書き換え先は per-area `longitudinal_scale_factor`」「グローバルと per-area の二重補正は禁止」としている。per-area 値（お台場トンネル 0.993876913529）は**現在のグローバル値 0.9959749935162547 に対する絶対値としてチューニングされている**ので、グローバルを動かすとトンネル内の実効スケール（積 0.98987）が変わる。
> → **グローバル更新後は per-area の再検証が必要。** ツールは提案 diff に「トンネル内実効スケールの変化量」を必ず併記し、レポートで警告する。policy.yaml に `write_target: global` を明示し、per-area を同時に動かす提案は出さない（二重補正ガード）。

---

## 適用チェーンと更新対象

```
/vehicle/status/velocity_status  (v_raw, 100 Hz, 量子化 0.0102 m/s)
   │  ← 本ツールの分母。speed_scale_estimator もここを購読（グローバル SF 適用前）
   ▼
vehicle_velocity_converter:  v1 = v_raw × speed_scale_factor        ← ★更新対象 (0.9959749935162547)
   ▼
environment_adaptor:         v2 = v1 × longitudinal_scale_factor    ← 触らない (外 1.0 / トンネル 0.993876913529)
   ▼
gyro_odometer → ekf_localizer
```

- 更新対象: `vehicle_velocity_converter.param.yaml`（`src/launcher/autoware_launch/sensor_kit/sample_sensor_kit_launch/sample_sensor_kit_description/config/vehicle_velocity_converter.param.yaml`）
- 適用コード: `vehicle_velocity_converter.cpp:34`（`src/core/autoware_core/sensing/autoware_vehicle_velocity_converter/src/vehicle_velocity_converter.cpp`）
- per-area 値の実体: `lanelet2_map.osm` の `degenerate_area` way の `<tag k="longitudinal_scale_factor" .../>`
- 既存の書き換え慣習: 同ディレクトリに `*.bak_fine_tune_20260803_142132` が残っている → `--apply` はこの命名に合わせる

---

## 全体構成

```
~/scripts_for_autoware/speed_scale_place_dependency/     ← 既存 4 スクリプトと同居
├── sfagg/                          【新規パッケージ】
│   ├── bagio.py        ★ROS 依存はこのファイルだけ
│   ├── sections.py     Section / load_sections / project_to_polyline / 通過区間の切り出し
│   ├── environment.py  ★LL2 の degenerate_area → environment_id（点-多角形判定）
│   ├── observable.py   区間弧長比の計算（弧長・弦長・車速積分・QC 指標）
│   ├── pathqc.py       ★経路同一性 QC（ω_z 統計・横位置プロファイル・走行間比較・合成注入）
│   ├── debug_info.py   debug_info パーサ（異常検知記録・クロスチェック用）
│   ├── aggregate.py    ★P2（走行採否）・走行代表値 x̂_run・V7（実装 #6 で新設）
│   ├── stats.py        加重SE / n_eff / χ²区間 / 成分分解
│   ├── config.py       構成フィンガープリント
│   ├── ledger.py       台帳 I/O（append-only）
│   └── report.py       Markdown + HTML レポート
├── sf_extract_run.py   Stage 1  bag → 区間パス CSV + トレース CSV   （要 ROS）
├── sf_aggregate_run.py Stage 2  → 走行代表値・P2 判定               （ROS 不要）
└── sf_decide.py        Stage 3  N 走行 → 判定・提案・適用           （ROS 不要）
```

```
bag(pose, velocity_status, ndt, env_id, debug_info)
        │
      ──S1──▶  runs/<run_id>.passes.csv          (9行)   ← 完成した観測量
               runs/<run_id>.trace.csv.gz        (~20k行) ← 区間内の pose+車速。窓を切り直せる
               runs/<run_id>.ticks.csv.gz        (~7.6k行) ← debug_info 由来（異常検知記録）
               runs/<run_id>.meta.json
        │  ← ここで bag を捨ててよい
sf_measurement_sections.yaml ──S2──▶ runs/<run_id>.run.json  ← P2 採否 + x̂_run
        │
ledger/sf_ledger.csv ──S3──▶ reports/<date>.md/.html, proposals/<date>.patch, 台帳追記
```

---

## Stage 1 — 抽出 `sf_extract_run.py`（要 ROS）

```bash
sf_extract_run.py --bag <dir>[,<bag2>...] [--run-id ID] -o runs/ \
    --sections <sf_measurement_sections.yaml> \
    [--lateral-gate 8.0] [--max-dheading-deg 60] [--boundary-trim 1.0] \
    [--topic-pose ...] [--topic-velocity ...] [--topic-imu ...] \
    [--topic-ndt ...] [--topic-environment-id ...] [--topic-debug-info ...] \
    [--storage-id ...] [--gzip]
```

### 区間通過の切り出し

1. 各 pose を区間ポリラインに投影（`score_sf_measurement_sections.py:127 assign_cells()` の幾何を `sfagg/sections.py::project_to_polyline()` に切り出して流用）
2. 横ゲート 8.0 m かつ進行方向一致 ±60° を満たす pose の**最長連続塊**を 1 パスとする
3. 弧長 `s = 0` と `s = L` を横切る時刻・位置を pose 列の線形補間で求め、窓 `[t_entry, t_exit]` を確定

> 境界を厳密に切っても SE はほぼ変わらない（0.0072% vs 0.0074%）ことを実測済み。ただし**個々の区間の差は境界定義に敏感**（sf_008 で −0.0004% ↔ +0.0596%）なので、**境界の定義を凍結して sections.yaml の `meta` に記録**する。走行間で定義が揺れると区間別内訳の読みが壊れる。

### 観測量の計算

```
D_arc  = Σ |Δp| （境界補間した端点を含む pose 列の弧長）      ← 主
D_chord= |p_exit − p_entry|                                    ← 副（一致性チェック）
D_wheel= ∫ v_wheel dt   台形則 + 両端の線形内挿
         （ノードの calc_mean_velocity_report と同じ流儀）
x̂_s    = D_arc / D_wheel
```

> **`D_arc` は pose ノイズで上振れする**（$\approx \sigma^2/(2|\Delta p|^2)$、σ=3 cm で約 0.05%）。これは時間不変なので**差分で消える**が、pose ノイズ水準が変わると完全には消えない。そのため `D_chord` も必ず計算し、両者の差が走行間で動いていないかをレポートで監視する。実測では両者の SE は 0.0072% / 0.0080% でほぼ一致。

### 出力 1: `<run_id>.passes.csv`（9 行 = 区間 × 1 パス）

| 分類 | 列 |
|---|---|
| 識別 | `run_id`, `section_id`, `length_m`, `weight`, `pass_idx` |
| 窓 | `t_entry_ns`, `t_exit_ns`, `duration_s`, `n_poses`, `n_vel_samples`, `n_imu_samples` |
| 観測量 | `d_arc_m`, `d_chord_m`, `d_wheel_m`, `x_hat_arc`, `x_hat_chord`, `arc_chord_pct` |
| QC（ハードゲート） | `coverage`（切り出せた弧長 / `length_m`）, `contiguous`, `env_all_zero`, `v_min` |
| QC（yaw / 区間同一性） | `wz_abs_p99`, `wz_abs_max`, `wz_over_node_gate_frac`, `lat_range_m`, `dheading_p95` |
| QC（NDT、必須） | `ndt_long_mean`, `ndt_long_absmax`, `ndt_lat_absmax`（`initial_to_result_relative_pose` 由来） |
| QC（NDT、冗長系） | **`ndt_step_resid_std_mm`**（10 Hz ステップ残差 $\|\Delta p\|-\int v\,dt$ の std。実測 19〜55 mm）, `ndt_step_resid_p95_mm`。`ndt_long_absmax` と corr 0.774。両者が乖離したら記録の健全性を疑う |
| QC（その他） | `v_max`, `v_mean`, `a_long_p90`, `pose_gap_max_s`, `vel_gap_max_s`, `imu_gap_max_s` |

**境界クランプ試料の除去**: ポリライン端に投影がクランプされた pose（`s ≤ 1 m` または `s ≥ L − 1 m` に張り付く）は横位置・弧長を汚すので、窓の確定後に除外する。実装時にこれを忘れると横位置レンジが 0.3 m → 7.7 m に化ける（本計画で実際に踏んだ）。

### 出力 2: `<run_id>.trace.csv.gz`（区間内のみ、~44k 行）

`section_id`, `t_ns`, `src`(`pose`/`vel`/`imu`/`ndt`), `x`, `y`, `z`, `heading_rad`, `pitch_rad`, `s_along`, `lat_offset_signed`, `v_wheel`, `wz`, `ndt_long`, `ndt_lat`, `environment_id`（**LL2 から計算した値**）

**bag を捨てても、窓の切り直し・別のゲート・別の推定量（弦長／区分分割／回帰）・走行間の経路比較を後から試せる**ようにするためのもの。約 2 MB / 走行。

### 出力 3: `<run_id>.ticks.csv.gz`（debug_info 由来、~7.6k 行）

`tick_idx`, `t_tick_ns`, `accepted`, `reason`, `kf_sf`, `kf_std`, `kalman_gain`, `v_pose`, `v_wheel_win`, `v_wheel_point`, `a_long`, `ndt_long`, `ndt_lat`, `environment_id`, `last_sf`, および棄却文字列から抽出した `ctx_*`

**計測には使わない。** 用途は ①異常検知（§7.4 B-2/B-3）の記録 ②観測量のクロスチェック ③ゲート閾値の実測抽出（下記）。

> **ゲート閾値は bag から実測抽出できる。** `speed_scale_estimator_processor.cpp:70-124`（`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator_processor.cpp`） の棄却文字列に `{:.3f}` で閾値が埋め込まれている（実測: `threshold: 0.500` / `max angular velocity: 0.011` / `min velocity: 6.000` / `longitudinal: ... (threshold: 0.150), lateral: ... (threshold: 0.250)`）。本ツールの観測量はこれらに依存しないが、**ノード側の構成変化を検知する材料**として meta.json に記録する。

### 出力 4: `<run_id>.meta.json`

`schema_version`, `tool_version`(git sha), `bags`(path/sha256/bytes/start_ns/duration), `topic_counts`,
`sections_yaml_sha256`, `map_sha256`, `boundary_definition`,
`n_passes_found`, `reason_histogram`(debug_info 由来), `accept_rate`,
`observed_gates`(棄却文字列から実測抽出。未観測は `null`), `config_fingerprint`,
`path_qc`(実装 #4。ω_z / 横位置の分布と経路ゲートの判定)

---

## Stage 2 — 集計 `sf_aggregate_run.py`（ROS 不要）

```bash
sf_aggregate_run.py --sections <sf_measurement_sections.yaml> \
    --passes runs/<run_id>.passes.csv -o runs/ \
    [--estimator arc|chord]   # 既定 arc
    [--meta <meta.json> | --no-meta]      # 既定は passes.csv の隣を見る
    [--min-coverage ...] [--min-speed ...] [--max-wz ...] [--max-lat-range ...]
    [--max-pose-gap ...] [--max-vel-gap ...] [--max-imu-gap ...]  # 上書きは run.json に残る

# --passes は複数 / glob を受ける（実装 #6）。渡した全走行で V7 の対称差も見る
sf_aggregate_run.py --sections <sections.yaml> --passes 'runs/*.passes.csv' -o runs/
```

終了コード: **0** = P2 合格 ／ **1** = P2 棄却（**エラーではなく正常な棄却**。V8①）／
**2** = 構成の食い違い（区間集合・重みが sections.yaml と違う等。集計しても意味が無い）。

### P2 判定（走行採否）

```
run_accepted = 全 9 区間について
    coverage ≥ min_coverage      (既定 0.98)
    AND contiguous
    AND env_all_zero              (LL2 から計算)
    AND ndt_topic_present         (initial_to_result_relative_pose は必須)
    AND v_min ≥ min_speed        (6.0 m/s)
    AND wz_abs_max ≤ max_wz      (既定 0.05 rad/s ← 車線変更の検知。ノードの 0.0105 ではない)
    AND lat_range_m ≤ max_lat_range  (既定 3.0 m ← 車線変更の検知)
    AND pose_gap_max_s ≤ max_pose_gap_s   (既定 0.5 s) ┐ ★実装 #6 で追加。
    AND vel_gap_max_s  ≤ max_vel_gap_s    (既定 0.2 s) │ 時間領域の欠測。
    AND imu_gap_max_s  ≤ max_imu_gap_s    (既定 0.2 s) ┘ V8① / V8② はここで落ちる
    AND x̂_s が有限                                       （d_wheel = 0 などの病的な窓）
```

> **欠測ゲート 3 本は設計時に抜けていた。** `contiguous` が見ているのは
> 「ゲートで落ちた pose を跨いだ塊が割れたか」で、**publish されなかった欠測は
> 配列にインデックスの穴を作らないので検出できない**（実装 #2 で判明）。
> V8①「区間を途中で外れた走行」と V8②「IMU が欠けた bag」はどちらも時間領域の話なので、
> チャンネルごとの上限を足した。既定値は実測（pose 0.100 / vel 0.020〜0.026 /
> imu 0.015〜0.025 s）に対して 4〜8 倍の余裕がある。**nan（測れなかった）は一律不合格**。

> **yaw の棄却閾値はノードの 0.0105 rad/s を使わない。** 実測で直線区間でも 0〜4.8% のサンプルが 0.0105 を超えており、そのまま使うと全区間が落ちる。目的は「旋回サンプルの除去」ではなく「**車線変更・回避挙動の走行を丸ごと落とす**」ことなので、1 桁上の 0.05 rad/s に置く。`wz_abs_p99` と `lat_range_m` はレポートに出して分布を見ながら運用開始後に調整する。
1 本でも落ちたら**走行を丸ごと捨てる**。`--allow-partial` のようなフラグは**作らない**（作れば必ず使われ、カバレッジバイアスが復活する）。

> 区間単位の観測量にしたことで **coverage が実質バイナリ**（区間を連続で通過できたか否か）になり、P2 の実装も判定もセル単位より単純かつ堅牢になる。

### 走行代表値

```
x̂_run = Σ w_s · x̂_s ,   w_s = L_s / ΣL   （固定・全走行共通）
```
**重みを走行ごとのサンプル数にしてはいけない。** サンプル数は走行ごとに変わるので、区間集合が固定でも重みが動きカバレッジバイアスの縮小版が復活する。長さ重みは sections.yaml から決定論的に定まり fingerprint に入る。

`sf_measurement_sections.yaml` の `meta` に集計条件を**凍結**（CLI 上書きは記録を残したうえでのみ許す）:
```yaml
meta:
  aggregation:                  # ★新設
    observable: arc_length_ratio
    boundary: interpolated_at_s0_and_sL
    lateral_gate_m: 8.0
    max_dheading_deg: 60.0
    boundary_eps_m: 0.5         # 窓を s=0 / s=L で切るときの逃げ幅（実装 #0 で分離）
    clamp_trim_m: 1.0           # 横位置 QC からクランプ試料を外す幅（同）
    min_coverage: 0.98
    min_speed: 6.0
    max_wz: 0.05                # 車線変更検知（ノードの 0.0105 とは目的が違う）
    max_lat_range_m: 3.0
    weights: length
    # ↓ 実装 #6 で追加した欠測ゲート。既定と同じ値なら yaml には書かれない
    #    （`as_meta()` が既定から動いたときだけ出す。既存 yaml と差分を出さないため）
    # max_pose_gap_s: 0.5
    # max_vel_gap_s: 0.2
    # max_imu_gap_s: 0.2
  environment:                  # ★env_id をトピックでなく LL2 から判定するための定義
    source: lanelet2            # topic ではなく地図
    area_type: degenerate_area
    default_environment_id: 0
    subtype_to_environment_id: {uniform_road: 1, feature_poor_road: 2}
    allowed_environment_ids: [0]
```

> `subtype_to_environment_id` は `environment_adaptor.param.yaml` の `area_subtype_*` と同じ値を写す。**両者が食い違うとオフライン判定が実機と乖離する**ので、`config.py` が両ファイルを突合して fingerprint に含める。

### 出力 `<run_id>.run.json`
`p2_verdict`, `p2_failed_sections`, `x_hat_run`, `x_hat_run_chord`, `arc_chord_gap`, `coverage_min`, `n_passes`, `wz_abs_max_over_sections`, `lat_range_max_over_sections`, `sections_yaml_sha256`, `map_sha256`, `config_fingerprint`

実装 #6 はこれに加えて次を残す（#9 の判定と #11 のレポートが直接この JSON から作れるようにするため）:
`p2_gate_histogram`（落ちたゲート別の区間数）, `p2_thresholds`, `p2_sections`（区間別の判定内訳）,
`x_hat_by_section`, `x_hat_run_se_sections`, `n_eff_sections`, `estimator`, `full_coverage`,
`v_min_over_sections`, `pose/vel/imu_gap_max_over_sections`, `arc_chord_pct_max_over_sections`,
`sections_all`, `weights`, `weights_sha256`, `sections_geometry_sha256`, `total_length_m`,
`aggregation`（判定に使った条件）, `aggregation_overrides`, `inputs`（passes.csv の sha256・Stage 1 の版・bag）,
`v7`（使用区間集合と対称差）, `warnings`

### 走行間の経路同一性（Stage 3 で評価）
`trace.csv` があるので、**同じ区間の同じ弧長 s における横位置を走行間で比較**できる。実測（run1 vs run2）は平均 \|差\| が 0.04〜0.23 m。
Stage 3 はこれを全採用走行の総当たりで計算し、**0.5 m を超えるペアがあれば「経路が違う走行が混ざっている」と警告**する。ε_map が差分で消える前提の直接的な検証にあたる。

---

## Stage 3 — 判定・提案 `sf_decide.py`（ROS 不要）

```bash
sf_decide.py --runs runs/*.run.json --ledger ledger/sf_ledger.csv \
    --policy policy.yaml -o reports/ [--k 2.0] [--min-runs 3] \
    [--emit-proposal]     # patch を書く（既定 off = dry-run）
    [--apply]             # ★明示時のみ書き換え。--emit-proposal と併用必須
```

`policy.yaml`（バージョン管理下に置く）:
```yaml
write_target: global            # ★global のみ。per_area は同時に動かさない（二重補正ガード）
global:
  param_file: <...>/sample_sensor_kit_description/config/vehicle_velocity_converter.param.yaml
  key: speed_scale_factor
per_area:                       # 参照のみ（実効スケール変化量の併記に使う）
  map_file: ~/autoware_map/odaiba_rinkai/1155-.../lanelet2_map.osm
  way_id: 2017675
  attribute: longitudinal_scale_factor
decision:
  k: 2.0
  min_runs: 3
  max_step: 0.005               # 0.5% 超の提案は出さずエスカレーション
  sigma_run_floor: 0.00001      # σ_run 過小推定の下限 (0.001%)  ★実装 #8 で 0.0005 から変更
  require_same_config: true
  require_same_map: true
```

> **⚠️実装 #8 で 0.0005 → 0.00001 に変更（ユーザー確認済み）**: 旧値 0.0005（0.05%）は
> 実測レンジ（走行間差 std 0.0160%）の 3 倍あり、**σ_run が常に floor に張り付いていた**。
> しかも未決事項 2 の N_base = 6 と組み合わせると σ_eff の下限が **0.0204%** になり、
> 走行をいくら積んでも目標 0.02% に到達しなかった（σ_eff は N→∞ でも σ̂_run/√N_base
> までしか下がらないため）。
>
> **新値 0.00001（0.001%）は実測の 1/16 で、事実上 floor を無効化している。**
> 過小推定に対する本来の歯止めは χ² の信頼区間（`SigmaRun.ci`）と `--min-runs 3`
> であって、floor はその粗い代用でしかない。加えて提案は必ず人手レビューを通る
> （`--apply` は既定 off、`max_step` 0.5% でエスカレーション）ので、floor を
> 二重の歯止めとして厚く積む理由が無い。実体は `sfagg/stats.py`
> `DEFAULT_SIGMA_RUN_FLOOR`。詳細は「実装 #8 の結果」①。

### 判定式
```
N        = 採用走行数（P2 合格 かつ config_fingerprint 一致）
x̄_cur    = mean(x̂_run over N)
σ̂_run    = max( std(x̂_run over N, ddof=1), sigma_run_floor )
σ_eff    = σ̂_run · sqrt(1/N + 1/N_base)     ← baseline が本ツール由来のとき
Δ        = x̄_cur − x̂_base
significant = |Δ| > k · σ_eff
```

> **⚠️ 2026-09-14 改訂（[Phase B 計画書 §2.2](../phase_B/phase_b_execution_plan.md)、ユーザー確認済み）** — σ̂_run は判定側 N 走行の std ではなく、
> **ベースライン群と判定群の分散をプール**して推定する（二標本 t の標準形。平均は違ってよいが分散は同じと仮定）:
>
> ```text
> σ̂_run²  = [ (N_base−1)·s_base² + (N−1)·s_cur² ] / (N_base + N − 2)      df = N_base + N − 2
> σ̂_run   = max( sqrt(σ̂_run²), sigma_run_floor )
> F       = s_cur² / s_base²        ← F_{0.95}(N−1, N_base−1) を超えたら等分散が破れている（日間変動の印）。
>                                      その場合はプールせず判定群のみの std（上の旧式）で読み、Phase C の判定材料にする
> ```
>
> 理由: df が N−1 から N+N_base−2 に増えて χ² CI が締まり、目標達成の証明に要る判定側 N が SW 12 → 9 / NE 10 → 7 に落ちる。
> `sigma_run_floor` の扱い、`--min-runs 3`（N_cur に対して）、σ_eff・Δ・significant の式は変わらない。実装は `sfagg.stats.sigma_run_pooled()`（Phase B Step 0）。

> **⚠️ 2026-09-17 改訂（[Phase C 実施記録 §14](../phase_C/phase_c_execution_record.md)、[ロードマップ §6](speed_scale_estimator_sigma_eff_roadmap.md)、ユーザー確認済み）**
>
> - **完了条件は σ̂_run の点推定 ≤ c(N)。** 90% CI 上限は併記に降格（到達状況表に σ_eff の CI 上限として載せる）。
> - **k = 2.5**（`sfagg.stats.DEFAULT_K`）。σ̂ を CI 上限で確保しない代わりに、真の σ が点推定の 1.28 倍（df≈30 の 90% 上限）でも両側の誤警報率が 5% に収まる値。
> - **F は診断。** 破れたら上の旧式（判定群だけの std）で σ̂ を読む、という既存の文言が合否の手続きそのもの。ベースラインは 1 日・判定群は複数日なので、当日条件を分散として受け入れる限り破れうる。
> - **N は複数日で積んだ判定群の本数。** Phase D の 1 判定も同じ N（現行区間で 20 本前後、3〜4 取得日）を要する。1 日 8 本の判定は c(8) = 0.0386% で現行 σ̂ では通らない。
> - **雨中・ウェットの走行は判定群に入れない**（Phase C 計画 §2.4 の路面ルール。`sf_sigma_run.py --road-state`）。
> - **$\hat{x}_{base}$ は 07-23 の 1 日の値**なので、複数日の判定群との Δ には 07-23 の日効果ぶん（−0.02〜−0.03% 程度、Phase C 実施記録 §13.4）が偏りとして残る。`sf_decide.py` の rationale に注記する。

**`x̂_base` は「現在適用中のパラメータを設定した時点の、この同じ 9 区間での x̂」**であって、適用値そのものではない。

> **設計の芯**: §4.1 補足④「差分で見るため時間不変な系統項（ε_map・カバレッジ・量子化オフセット・弧長のノイズ上振れ）が消える」を成立させるには**推定値どうしの差**が要る。「x̂ と適用値の差」を取ると ε_map が丸ごと乗る（実測 +0.10%）。
> → **初回運用時に N≥6 のキャリブレーション走行フェーズ**を設け、その平均を `x̂_base` として台帳に固定する。以後は差分のみで判定する。

### 書き換え提案
```
G_new = G_old × (x̄_cur / x̂_base)
```
`proposals/<date>.patch`（unified diff、`git apply` 可能）+ `proposals/<date>.rationale.md`（Δ / σ_eff / N / 採用走行一覧 / 各区間の x̂ / 棄却走行と理由 / fingerprint）。

**必ず併記する警告**:
```
トンネル内実効スケール:  G_old × A = 0.9959749935 × 0.9938769135 = 0.98987...
                    →   G_new × A = ...                          （変化量 +0.043%）
per-area 値 A は現行グローバル値に対する絶対値としてチューニングされているため、
本適用後は per-area の再検証（トンネル出口残差の再測定）が必要。
```

**`--apply` の挙動**: `<param_file>.bak_sf_<YYYYmmdd_HHMMSS>` を作ってから `speed_scale_factor` の**行だけを置換**（YAML 全体の再シリアライズはしない＝コメント・書式を壊さない）。適用後に diff を標準出力に出し、台帳の `applied_ts` / `applied_by` を埋める。`--emit-proposal` なしの `--apply` は拒否。

### 台帳 `ledger/sf_ledger.csv`（append-only、`record_type` で 2 種）

| type | 列 |
|---|---|
| `run` | `ts`, `run_id`, `p2_verdict`, `x_hat_run`, `x_hat_run_chord`, `coverage_min`, `n_passes`, `sections_sha256`, `map_sha256`, `config_fingerprint`, `tool_version`, `passes_csv_sha256` |
| `decision` | `ts`, `n_runs`, `run_ids`, `x_bar`, `sigma_run`, `sigma_run_ci_lo/hi`, `sigma_eff`, `x_hat_base`, `delta`, `k`, `significant`, `action`(none/proposed/blocked/escalated), `write_target`, `old_value`, `new_value`, `patch_sha256`, `applied_ts`, `applied_by` |

`applied_ts` が埋まった時点で、その `decision` 行の `x_bar` が次の `x̂_base` になる。
**この台帳から σ_run の実測値（TODO#1 / S2-1）がそのまま読める。**

---

## σ_run の統計処理

### 一次推定は仮定不要
```
σ̂_run = std(x̂_run,1 … x̂_run,N, ddof=1)
```
区間集合も重みも固定なので `x̂_run` は**走行あたり 1 個のスカラー**。そのばらつきを直接測れば、区間間の空間自己相関（実測 +0.320）も実効独立本数も**一次推定には効かない**。効くのは (a) N が小さく σ_run が推定できないときの代用 SE、(b) 診断用の成分分解、の 2 箇所だけ。

σ_run の信頼区間は χ²（Wilson–Hilferty 近似で実装。**scipy は使わない** — この環境の scipy 1.8.0 は numpy 1.26.4 と非互換警告を出す）。N=7 で 90% CI ≈ ±35%。**レポートには必ず CI を併記**する。
`--min-runs 3` 未満（特に N=2）では **σ_run を「推定不能」と出力し判定を行わない**（自由度 1 では相対誤差 76%）。

> **⚠️実装 #8 で 2 点訂正**（下記「実装 #8 の結果」②③）:
> - **Wilson–Hilferty 単体では足りない。** df=2（= N 3、`--min-runs` の下限）の 5% 点で **−23%** 外し、σ_run の CI 上端が 1.14 倍に広がる。WH を初期値に正則化不完全ガンマで Newton 補正する形にした（scipy は使わないまま）。設計どおりの WH 単体は `chi2_ppf(..., refine=False)` で残してある
> - **「N=7 で 90% CI ≈ ±35%」は片側だけ。** 実際は **[−31%, +92%]** で強く非対称（N=3 なら [−42%, **+342%**]）。「±xx%」と書くとレポートが上側を 3 分の 1 に見せるので、区間そのものを出すこと
> - 「自由度 1 では相対誤差 76%」は漸近形 1/√(2df) = 71% ではなく **c4 の厳密式** √(1−c4²)/c4 = 75.6%（`std_relative_error(df)`）

### 成分分解（診断用、N≥5）
```
x̂_{r,s} = μ + a_r + b_s + e_{r,s}
  b_s      区間固有の場所効果（ε_map・弧長ノイズ上振れ）。時間不変 → 差分で消える
  a_r      走行オフセット（積載・気温・タイヤ）→ 走行数 N のみで 1/√N
  e_{r,s}  測定ノイズ
二元配置（繰り返しなし）: σ̂_e² = MS_resid,  σ̂_a² = (MS_run − MS_resid)/S
```
使い道は「次に何をすべきか」の意思決定:
- `σ_a ≫ σ_e/√S_eff` → 物理ばらつき律速。**走行数を積むしかない**（区間を足しても無駄）
- `σ_a ≪ σ_e/√S_eff` → 測定ノイズ律速。**区間を増やす／長くする**が効く

`σ̂_a² < 0` なら「走行効果は検出限界以下」と報告（0 にクリップせず負値のまま出す）。

### 実効独立本数 S_eff（診断と N<5 フォールバックのみ）
```
S_eff,w = (Σw)²/Σw² = 8.4                        （9 区間の長さから決定論的）
S_eff,ρ = S / (1 + 2Σ(1−k/S)ρᵏ) ≈ 9/1.64 = 5.5   （ρ₁=0.320、N<5 の保守既定）
S_eff   = min(S_eff,w, S_eff,ρ) ≈ 5.1
```
N≥5 では残差 `ê_{r,s}` を区間の経路順に並べ `newey_west_neff`（`plot_speed_scale_factor_map.py:1160` を流用）で実測。
**レポートには 3 通り（独立 9.0 / 重み補正 8.4 / 相関込み 5.1）を並記し、判定には保守側（5.1）を使う。** ドリフトを見逃す方が、誤って走行前パラメータを動かすより安全。

> **⚠️実装 #8 で訂正**（下記「実装 #8 の結果」④）:
> - 上の `S_eff = min(S_eff,w, S_eff,ρ) ≈ 5.1` は min では出ない（min(8.4, 5.5) = 5.5）。**5.1 = 8.4 × 5.5 / 9 の積**。`SEff.correlated` はこの積で実装した
> - **「残差 ê_{r,s} を区間の経路順に並べて ρ を実測」は成立しない。** 二元配置の残差は行・列とも中心化されている（各走行の残差和が 0）ので構造的に負の自己相関を持ち、実測 R·S=90 本で S_eff が **21.0** と S を超える（保守側という意図と逆）。ρ は **区間レベルの系列**（成分分解の b_s）で測るべき量
> - **ただし S=9 では測れない。** 標本 ρ̂₁ のバイアス −(1+4ρ)/n は n=9 / ρ=0.32 で **−0.253** と値そのものと同じ大きさ。ρ=0.32 の AR(1) を注入して b_s から測り直すと ρ̂₁ = −0.089 になる。`s_eff()` は系列が 20 本に満たなければ **ρ₁ を測らず** 実測 0.320 を使い、測った値は診断として併記する
> - 幾何既定 ρ_k = ρ₁ᵏ での実値は 独立 9.000 / 重み補正 **8.366** / 相関のみ 5.035 / 相関込み **4.681**（設計の 5.1 より保守側）

---

## 構成の同一性チェック

`config_fingerprint = sha256(canonical_json(...))`:

> **⚠️実装 #7 で 2 点変えた**（下記「実装 #7 の結果」）:
> ① `sections_sha256`（ファイル hash）は **fatal から warn へ移した**。代わりに
> `sections_geometry_sha256`（幾何だけの hash）を fatal 材料にしている。
> ② `config_fingerprint` は **fatal 材料だけの digest** にした。warn 材料まで
> 同じ hash に入れると「warn が実質 fatal」になる（Stage 3 が走行を混ぜなくなる）ので、
> warn / baseline はバケツごとに別の digest を出す。

| 材料 | 取得元 | 不一致時 |
|---|---|---|
| `sections_sha256` | sections.yaml のファイル hash | ~~**fatal**~~ → **warn**（実装 #7） |
| `sections_geometry_sha256` | 区間の幾何だけの hash（実装 #2 で追加） | **fatal**（実装 #7 で追加） |
| `map_sha256` | sections.yaml `meta.map_sha256` **と** 車載 `lanelet2_map.osm` の実 hash の両方 | **fatal** |
| `meta.aggregation`（観測量・境界定義・ゲート） | sections.yaml | **fatal** |
| `meta.environment`（env 判定の定義） | sections.yaml **と** `environment_adaptor.param.yaml` の `area_subtype_*` を突合 | **fatal**（食い違うとオフライン判定が実機と乖離する） |
| `observed_gates` | debug_info の棄却文字列から実測抽出 | 観測量には影響しないが、**ノード構成変化の検知**として warn + 記録。debug_info が無ければ `null` |
| `applied_global_sf`, `applied_per_area_sf` | 運行前スナップショット | 変化したら新ベースライン区間の開始として台帳に区切りを入れる |

Stage 3 は `config_fingerprint` の異なる走行を**黙って混ぜない**。混ぜるには `--allow-mixed-config` を明示し、その事実がレポートと台帳の両方に残る。

> `max_ndt_lateral_correction` の 0.15→0.25 ドリフトで採択数が 4.7 倍ずれた事故があったが、**本設計の観測量はノードのゲートに依存しないため、この事故クラスの影響を受けない。** ただし区間採点（Stage B）はその影響下にあるので、実装 #0 で再採点する。

---

## 車載 PC 運用

### 記録トピック

| トピック | 用途 | Hz | サイズ / 38分 | 必須 |
|---|---|---|---|---|
| `/localization/pose_estimator/pose` | **分子 D_pose** ＋ 経路 ＋ **env_id 判定** | 10 | 1.7 MB | ✅ |
| `/vehicle/status/velocity_status` | **分母 D_wheel** ＋ NDT ステップ残差 QC | 100 | 9.1 MB | ✅ |
| `/sensing/imu/imu_data` | **ω_z（区間同一性・すべり角・ゲート再現）** | 193 | **143 MB** | ✅ |
| `/localization/pose_estimator/initial_to_result_relative_pose` | **QC（NDT 符号つき補正、ε_map 代理）** | 10 | 1.7 MB | ✅ |
| `/sensing/speed_scale_estimator/debug_info` | 異常検知記録・クロスチェック | 3.3 | 1.7 MB | — |
| **合計** | | | **約 157 MB**（≒ 250 MB/h） | |

**`/localization/environment_adaptor/debug/environment_id` は記録しない** — LL2 + pose からオフラインで判定する（実測で完全一致）。
`/localization/kinematic_state`（82 MB）・`/localization/acceleration`（41 MB）・`/diagnostics`（175 MB）も**不要**。
`/localization/environment_adaptor/debug/longitudinal_scale_factor` は 100 Hz で過剰 → **運行開始時に 1 回 `ros2 topic echo --once` でスナップショット**を取り bag には入れない。

> **必須は 4 本**（pose / velocity_status / imu / initial_to_result_relative_pose）。`initial_to_result_relative_pose` は AWF 上流では debug 出力だが、**pilot.auto 側では必須扱いとする**方針。`debug_info` だけが任意で、欠けても集計は成立する。

> IMU が記録量の 90% を占めるが、**Stage 1 が区間内の ω_z だけを trace に抜き出すので bag は破棄できる**。これが 2 段構えの主な利点。

### 保持ポリシー

| 保持物 | / 走行 | 5走行/日 × 1年 |
|---|---|---|
| bag（上記構成） | 158 MB | 288 GB（**30 日ローテーション必須** → 24 GB） |
| `passes.csv` + `run.json` | 5 KB | 9 MB |
| `trace.csv.gz` + `ticks.csv.gz` | **約 2 MB** | **3.6 GB** ← 一次資料、**無期限保持** |

区間内の総滞在時間は実測 137 秒/走行なので、trace は pose 1.4k + velocity 13.7k + **imu 26.4k** + ndt 1.4k + env 1.4k ≈ 44k 行。

### ROS 依存の閉じ込め
`sfagg/bagio.py` **1 ファイルのみ**が `rosbag2_py` / `rclpy.serialization` / `rosidl_runtime_py` を import。トップレベル import は try/except で包み、失敗時はメッセージだけ保持（既存 `plot_speed_scale_factor_map.py:70-77` と同じ流儀）。Stage 2/3 は `pandas` + `numpy` + `PyYAML` のみ。

### 運用手順（全部手動 CLI）
```bash
# 1. 走行ごと（運行後）
sf_extract_run.py --bag <bag> --sections <sections.yaml> -o runs/
sf_aggregate_run.py --sections <sections.yaml> --passes runs/<id>.passes.csv -o runs/
#    → ここで bag を破棄してよい

# 2. データが溜まったら
sf_decide.py --runs runs/*.run.json --ledger ledger/sf_ledger.csv --policy policy.yaml -o reports/

# 3. 有意判定が出たら reports/<date>.md をレビューして
sf_decide.py ... --emit-proposal              # patch と rationale を生成
sf_decide.py ... --emit-proposal --apply      # レビュー後、明示的に適用（.bak 自動生成）
```

---

## レポートの形（人間が判断するのは 4 つ）

**1. 判定（1 行で結論）**
```
判定: 有意（書き換えを提案）
  Δ = +0.043%   k·σ_eff = 0.028%   (k=2, N=7, σ_run=0.037% [90%CI 0.024–0.061%])
  書き換え先: global speed_scale_factor
             0.9959749935162547 → 0.9964032...  （+0.043%）
  ⚠️ トンネル内実効スケールが 0.98987 → 0.99030 に変わる。per-area の再検証が必要
```

**2. 走行の採否** — `run_id` / 日時 / P2 / 落ちた区間 / 最小被覆 / x̂_run。
**捨てた走行を必ず表示する。** 捨てた率が高止まりすると P2 が破綻する（区間側の見直しが要る）ので監視対象。

**3. 区間別の内訳** — `section_id` / w / x̂ 平均 / 走行間 std / ベースラインからの差 / QC。
**区間ごとの差が全部同じ向きに揃っていれば車両起因（＝書き換えてよい）**、バラバラなら測定ノイズ、1 本だけ飛んでいれば地図/工事の疑い。この 1 枚が実質的な判断材料。

**4. 経路同一性と構成の健全性** — **走行間の横位置差（最大ペア）**、区間ごとの `wz_abs_max` / `lat_range_m`、`arc − chord` の乖離推移（pose ノイズ水準の変化検知）、sections/map の sha256、debug_info の棄却理由ヒストグラム推移（ノード側の異常検知）。
**「毎回同じ経路を通っているか」が差分で ε_map が消える前提そのもの**なので、これは監視対象であって参考情報ではない。

**図（HTML のみ、4 枚）**
1. `x̂_run` 時系列 + ベースライン線 + ±k·σ_eff デッドバンド帯 → 「いつ帯を出たか」
2. 区間別 x̂ の走行重ね書き → 相関成分か測定ノイズかの識別
3. σ_eff vs N の収束曲線 + 目標 0.02% 線 → 「あと何走行で書き換え可能か」
4. **区間別の横位置プロファイル（横軸 s、走行重ね書き）** → 車線変更・経路のばらつきが一目で分かる

---

## 検証

| # | 内容 | 合格基準 |
|---|---|---|
| **V0** | 合成データ（既知 SF・既知の場所効果を注入した pose + velocity）で S1→S3 を通す | 既知 SF を 1e-5 で回収 / 既知 σ_a・σ_e を成分分解が ±30% で回収（N=10, S=9） → **実装 #8 で合格**（SF 2.3e-8、σ_a +6.3% / σ_e +9.9%）。ただし **σ_a の ±30% は N=10 では 400 seed 中 80% しか満たさない**（90% に届くのは N≥18）。σ_e は 400/400。詳細は「実装 #8 の結果」⑥ |
| **V1** | 既存 2 走行での再現（**本計画で実測済み**） | 区間別 x̂ が下表と一致。ルート平均 run1 0.997044 / run2 0.996818、走行間差 std 0.0209〜0.0236%、加重SE **0.0072〜0.0080%** |
| **V2** | 弧長 vs 弦長の一致性 | 両者の SE 差 < 0.002%（実測 0.0072% vs 0.0080%）。`arc − chord` が走行間で 0.01% 以上動いたら pose ノイズ水準の変化を警告 |
| **V3** | 境界定義への非感受性 | ~~境界を ±5 m 動かしてもルート平均 SE が 0.002% 以上動かないこと~~ → **実装 #3 の実測で再現しなかったので基準を置き換えた**: 平坦なのは `boundary_eps_m` **0.3〜1.0 m の帯**（SE 0.0072〜0.0081%）で、そこを出ると 0.0134% まで劣化する。**個々の区間は敏感（実測 sf_011 で 0.14%）** なのでこちらは区間別内訳の脚注に明記。詳細は「実装 #3 の結果」 |
| **V4** | **経路同一性の QC**（**本計画で実測済み**） | 区間内 \|ω_z\| p99 0.0071〜0.0154 / max ≤0.0183 rad/s、ノードのゲート 0.0105 超過率 0.0〜4.8%、区間内の横位置レンジ 0.10〜0.49 m（sf_004 のみ 2.07〜2.35 m）、**走行間の同一 s での横位置差 0.04〜0.23 m** を再現すること。合成した車線変更（3.5 m / 4 s）を注入すると `wz_abs_max` > 0.05 と `lat_range_m` > 3.0 の両方で棄却されること  → **実装 #4 で全項目合格**（実測 p99 0.0071〜0.0154 / max 0.0183 / 超過率 0.0〜4.7% / 横位置レンジ 0.100〜0.486・sf_004 2.071〜2.351 / 走行間差 **0.039〜0.233 m**）。注入は 9 区間すべてで 2 本とも棄却（wz 0.125〜0.144 / lat 3.48〜5.85）。**V4b を追加**: 車線変更したまま戻らない走行は区間内 QC を素通りし走行間比較でしか捕まらない。詳細は「実装 #4 の結果」 |
| **V5** | 端のクランプ試料の除去 | `boundary_trim` を効かせた場合と切った場合で横位置レンジが 0.3 m ↔ 7.7 m と桁で変わること（実装忘れの検出器） |
| **V5b** | **`environment_id` のオフライン再現**（**本計画で実測済み**） | LL2 の `degenerate_area` 2 ポリゴン（way 2017674 subtype=uniform_road lsf=1.0 / way 2017675 subtype=uniform_road lsf=0.993876913529）に対する点-多角形判定が、記録トピックと **2 走行 48,300 サンプルで 100.000% 一致**すること。1 件でも不一致なら座標系か subtype マップの誤り |
| **V5c** | **NDT 代替 QC の妥当性**（**本計画で実測済み**） | `ndt_step_resid_std_mm` が `ndt_long_absmax` と `corr ≥ 0.7`（実測 0.774）。ただし `ndt_long_mean`（符号つき）とは corr 0.211 でしかなく、**符号つき成分は代替できない**ことをレポートに明記 |
| **V6** | ティック集計とのクロスチェック | `ticks.csv` から従来方式で区間集計し、区間別 x̂ の差が説明できること（窓ズレ・量子化・射影の寄与）。**一致は要求しない** |
| **V7** | カバレッジ由来項が構造的にゼロ | Stage 3 が毎回「全走行の使用区間集合の対称差 = 空」をアサートする。将来の「取れた区間だけ使う」退行を防ぐ |
| **V8** | 欠損への頑健性 | ①区間を途中で外れた走行 → P2 で棄却（**エラーではなく正常な棄却**）②IMU が欠けた bag → `imu_gap_max_s` 超過で棄却 ③`initial_to_result_relative_pose` が欠けた bag → **P2 で棄却され、その理由が明示されること**（必須扱い）④**`debug_info` を落とした bag でも x̂ と P2 判定が変わらないこと** ⑤`environment_adaptor` を起動していない bag でも env 判定が働くこと |

実測済みの V1 期待値（弧長比・境界補間版）:

| 区間 | L | run1 | run2 | 差 |
|---|---|---|---|---|
| sf_001 | 215 | 0.997420 | 0.997149 | +0.0271% |
| sf_003 | 210 | 0.997304 | 0.997171 | +0.0133% |
| sf_004 | 185 | 0.997679 | 0.997238 | +0.0440% |
| sf_006 | 140 | 0.996267 | 0.996301 | −0.0033% |
| sf_008 | 135 | 0.996626 | 0.996030 | +0.0596% |
| sf_009 | 115 | 0.997047 | 0.997019 | +0.0028% |
| sf_010 | 115 | 0.997623 | 0.997170 | +0.0453% |
| sf_011 | 110 | 0.996872 | 0.996910 | −0.0037% |
| sf_012 | 110 | 0.995812 | 0.995748 | +0.0064% |

> 6 桁に丸めた値。突合の許容は最終桁 ±1（`1e-6`）で取ること。sf_011 run2 の真値は
> `0.99690950` でちょうど丸めの境界にあり、`5e-7` で比べると落ちる（実装 #3 で踏んだ）。

---

## 実装順序

| # | タスク | 依存 | 見積 |
|---|---|---|---|
| ~~**0**~~ | **✅完了** **Stage B の新観測量での再採点** — 弧長比で採点し直し、**区間集合は変わらず**（下記「実装 #0 の結果」）。ツール `rescore_sf_sections_arc.py` | — | 1 日 |
| ~~**1**~~ | **✅完了** `sfagg/bagio.py`（必須4 + 任意2 トピック。ROS 不要の cdr / 保険の ros の 2 バックエンド。実 bag 全読み 3.7 秒）。下記「実装 #1 の結果」 | — | 0.5 日 |
| ~~**1b**~~ | **✅完了** `sfagg/environment.py`（LL2 の `degenerate_area` → env_id 判定。**V5b: 実 bag 2 走行 48,300 サンプルで不一致 0 件**）。下記「実装 #1b の結果」 | 1 | 0.3 日 |
| ~~**2**~~ | **✅完了** `sfagg/sections.py`（区間の幾何 + 窓の確定。**score / rescore の両方を載せ替え、標準出力・出力 YAML ともバイト一致**。`extract_...` の非決定性も解消）。下記「実装 #2 の結果」 | 0 | 1 日 |
| ~~**3**~~ | **✅完了** `sfagg/observable.py` + `sf_extract_run.py`（**V1 / V2 / V5 / V5c 合格、V3 は判定基準のほうを実測に置き換えた**）。下記「実装 #3 の結果」 | 1,1b,2 | 1.5 日 |
| ~~**4**~~ | **✅完了** `sfagg/pathqc.py`（ω_z 統計・横位置プロファイル・走行間比較・合成車線変更の注入）。**V4 全項目合格。未決事項 1b（車線変更の棄却閾値）が解消**。下記「実装 #4 の結果」 | 3 | 0.5 日 |
| ~~**5**~~ | **✅完了** `sfagg/debug_info.py`（ticks.csv 出力・ゲート閾値抽出）。**実 bag 2 走行 16,187 ティックで Unknown 0 件、閾値は yaml と 0 mismatch。`TimeDifferenceTooLarge` の 100% が他の棄却の二次的な結果だと分かった**。下記「実装 #5 の結果」 | 1 | 0.5 日 |
| ~~**6**~~ | **✅完了** `sfagg/aggregate.py` + `sf_aggregate_run.py`（P2・走行代表値）。**V1 / V1b / V2 / V7 合格**（x̂_run を 1e-6 で再現、走行間差 std 0.0236% / 加重SE 0.0072% / n_eff 8.4 も一致）。P2 に欠測ゲート 3 本を追加。下記「実装 #6 の結果」 | 3,4 | 0.5 日 |
| ~~**7**~~ | **✅完了** `sfagg/config.py`（fingerprint）。**fatal / warn / baseline の 3 バケツに分け、`config_fingerprint` は fatal だけの digest**にした。確定 9 区間の digest `64d79062…` を固定。Stage 1 と Stage 2 で 3 digest が一致、2 走行で全一致。実機 3 yaml との突合を追加（`--env-param` / `--node-param` / `--vehicle-param`）。下記「実装 #7 の結果」 | 5,6 | 0.5 日 |
| ~~**8**~~ | **✅完了** `sfagg/stats.py`（加重SE / n_eff / χ² / 成分分解）+ **V0 合格**（既知 SF を 2.3e-8 で回収、σ_a/σ_e を +6.3%/+9.9% で回収）。χ² は WH を初期値に Newton 補正（WH 単体は N=3 で 23% 外す）。**`sigma_run_floor` を 0.0005 → 1e-5 に変更**（旧値では目標 0.02% に到達不能だった）。下記「実装 #8 の結果」 | — | 1 日 |
| 9 | `sfagg/ledger.py` + `sf_decide.py`（判定まで） | 6,7,8 | 1 日 |
| 10 | 提案 patch 生成 + `--apply`（バックアップ・行単位置換・二重補正ガード） | 9 | 0.5 日 |
| 11 | `sfagg/report.py`（Markdown + HTML 4 図） | 9 | 1 日 |
| 12 | 運用手順書（README への追記）+ V6/V8 | 10,11 | 0.5 日 |
| 13 | `plot_speed_scale_factor_map.py` のバグ修正 2 件（**別コミット・別レビュー**） | 0 | 0.2 日 |

**合計 約 10.5 人日。** #0〜#6（約 5.8 日）が終わった時点で **σ_run 測定の材料が揃う**（TODO#1 の副産物が先に取れる）→ **✅ここまで完了（2026-09-08）。あとは走行を積むだけで σ_run が出る**（`runs/<id>.run.json` の `x_hat_run` を N 本集めればよい）。#9 以降は N≥5 のデータが集まってからでも遅くない。

**#7 まで完了（約 6.3 日）。** 集めた `x_hat_run` を **どの走行と平均してよいか**が `config_fingerprint` で機械判定できるようになった（走行を積むフェーズに入る前に必要だったのはここまで）。次は #8（`sfagg/stats.py`）だが、**判定に使う統計は N≥5 が集まってからでよい**ので、走行の蓄積と並行して進められる。

**#8 まで完了（約 7.3 日）。** 判定に使う統計（σ̂_run / χ² CI / σ_eff / 成分分解 / S_eff）が揃い、V0 も通った。あわせて `sigma_run_floor` を **0.0005 → 1e-5（0.001%）** に変更した —— 旧値は実測レンジ（0.016%）の 3 倍あり σ_run が常に張り付いていたうえ、N_base=6 と組み合わせると目標 0.02% に永久に届かなかった（下記「実装 #8 の結果」①）。**σ_run は #9 を待たずに測れる状態** で、あとは走行を積むだけ（N=3 から出るが、実用になるのは N≥10）。

**既存ファイルへの変更は 3 点のみ**（実装 #2 で 2 件増えた。下記「実装 #2 の結果」。なお `sfagg/` 配下は #7 で 2 ファイルに手が入った → 「実装 #7 の結果」の「実装が触った既存ファイル 5 点」）:
- `score_sf_measurement_sections.py` — `load_sections`/幾何を `sfagg.sections` から import に置換（回帰テストで標準出力バイト一致を確認、一致しなければ import を諦めて重複を許容）→ **✅一致を確認して置換済み**
- `plot_speed_scale_factor_map.py:207` — `max_ndt_lateral_correction` `0.15` → `0.25`（ノード yaml と一致させる）
- `plot_speed_scale_factor_map.py:105` — `"Velocity report timestamp mismatch"` → `"Velocity report does not cover the pose interval"`（ノードの実文言。現状この棄却が常に `Unknown` に落ちる潜在バグ）

`plot_speed_scale_factor_map.py`（2,725 行）の**リファクタリングはしない** — ROS・plotly・合成データ・15 図表が絡み、触るリスクがコピー分の負債を上回る。

---

## 着手前に決めたい未決事項

| # | 事項 | 提案する既定 |
|---|---|---|
| 1 | 区間パスの棄却基準（NDT 縦補正の窓内 \|max\|。実測 0.077〜0.165 m で 1 件がノード閾値 0.15 を超えた） | **ハードゲートにせず QC として記録**。debug トピックが無い環境では `ndt_step_resid_std_mm`（実測 19〜55 mm）で代替。運用開始後、棄却率と再現性のトレードオフを見て決める。→ **実装 #0 で、区間採点側の B4（NDT 縦補正の符号つき平均の偏差）も同じ理由で QC に降格した**（`--b4-mode` 既定 `qc`）|
| 1d | `initial_to_result_relative_pose` が AWF 上流では debug 出力のままなこと（remap 名や publish 条件が変わるリスク） | **pilot.auto 側で必須トピックとして扱う**方針が確定。記録必須・欠けたら P2 棄却。上流の変更に備え、トピックの有無を `config_fingerprint` に含め、`ndt_step_resid_std_mm` を冗長系として常時併記する。→ **実装 #7 で `topic_presence` / `topic_map` を warn バケツに入れた**（fatal ではない: 欠けた走行は P2 が棄却するので二重に止める必要が無く、fatal にすると `debug_info` を落とした bag まで別グループに落ちて V8④ が壊れる） |
| ~~1b~~ | ~~**車線変更の棄却閾値**（`max_wz` 0.05 rad/s / `max_lat_range_m` 3.0 m）。実測 2 走行には車線変更が無いので閾値の妥当性は未検証~~ | **✅解消（実装 #4）**。実走行に 3.5 m / 4 s を注入すると 9 区間すべてで 2 本とも棄却され、素の走行では 1 区間も落ちない。実測は閾値の 1/2 以下（wz 0.0183 / 0.05、lat 2.35 / 3.0）で偽陽性の余裕もある。**暫定採用でよい**。分布は `meta.json` の `path_qc.distribution` に毎走行残るので、N が増えたら引き直す。→ **⚠️実装 #6 で訂正**: 上の「実測は閾値の 1/2 以下」は `wz` は正しい（0.0183 / 0.05 = 0.37 倍）が、**`lat_range_m` は誤り**（2.351 / 3.0 = **0.78 倍**）。しかも余裕を決めているのは **sf_004 1 本だけ**で、それを除けば 0.486 / 3.0 = 0.16 倍。**lat ゲートの余裕は 1.28 倍しか無い** ので、sf_004 の経路が少し暴れると走行が丸ごと落ちる |
| 1c | **走行間の経路同一性の警告閾値**（0.5 m）。実測 2 走行では 0.04〜0.23 m | 暫定 0.5 m。N が増えたら実測分布から決め直す。**実装 #4 で 0.039〜0.233 m を再現**し、閾値の 1/2 以下であることを確認した（判定は依然 N=2 の 9 ペアだけ） |
| 2 | ベースライン `x̂_base` の初期値（無いと「x̂ − 適用値」が ε_map 込みになる。実測 +0.10%） | ~~**N≥6 のキャリブレーション走行フェーズ**を設け、その平均を台帳に固定~~ → **✅確定（2026-09-14 / [Phase B 計画書 §2.1](../phase_B/phase_b_execution_plan.md)）: odaiba_shinagawa の 07-23 既存 7 本（Phase A 構成で再抽出済）を群ごとにベースラインとする。N_base=7、x̂_base SW 0.997662 / NE 0.994853、fingerprint `d76a3af379db…` / `7b4abf21034c…`。台帳（#9）ができるまでは `baseline_<dir>.json` に置く** |
| 3 | 区間境界の定義（厳密補間か pose インデックスか。ルート平均 SE は不変だが個々の区間は ±0.06% 動く） | **厳密補間で凍結**し sections.yaml `meta.aggregation.boundary` に記録 |
| 4 | A10 双方向対が 1 組しか成立していない（勾配起因の方向差 0.13〜0.17% が x̂ に乗る。ただし時間不変なので差分で消える） | 現状のまま。ただし**走行のたびに同じ向きに走ること**を運用要件として明記（往復の混在は P2 の前提を壊す） |
| ~~5~~ | ~~`--apply` の適用対象は開発ワークスペースの yaml か車載のデプロイ済み config か~~ | policy.yaml の `param_file` で指定。**車載の実効パスを指すこと**を手順書に明記 → **✅解消（2026-09-17 / [Phase D 実施記録 §7.4](../phase_D/phase_d_execution_record.md)）**: 現行の `sample_sensor_kit_description/config/vehicle_velocity_converter.param.yaml` は **j6_gen2_15 / aip_x2_gen2 の実機値のコピー**（1.00038、2026-09-08 20:00:05 設定・以後不変）で、判定に使った 70 本の実 bag（最古 09-08 20:04:32）はすべてこの適用値。$G_{old}$ はこれで正しい |

---

# 実装 #0 の結果（2026-09-04）

## 結論：区間集合は変わらない。確定 9 区間をそのまま使う

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/lanelet2_map.osm
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

# ① Stage A のルート限定候補 12 区間を再生成（保存済みファイルは要らない。実測で一致を確認）
#    ⚠️ この 2 行は 2026-09-04 時点の記録。`--route-from-cells` は 2026-09-08 に
#       **廃止した**ので、いまこのコマンドは通らない（下記「ルート限定の廃止」参照）。
#       現在の手順は `extract_sf_measurement_sections.py $M -o candidates.yaml`
#       （ルート限定なし = 51 候補）で、Stage B 後は 8 区間 / 1,515 m になる。
python3 extract_sf_measurement_sections.py $M --route-from-cells ~/autoware/sf_map.csv \
    -o candidates.yaml

# ② 新観測量で採点し直し、現行の確定区間と比べる（ROS 不要。2 走行で 4 秒）
python3 rescore_sf_sections_arc.py candidates.yaml \
    --bag run1=<...>/record_replay_20260902_161231_0.db3 \
    --bag run2=<...>/record_replay_20260902_172304_0.db3 \
    --compare $S -o sf_measurement_sections_v2.yaml
```

| 段階 | 旧（セル/ティック統計） | 新（区間弧長比） |
|---|---|---|
| Stage A ルート限定候補 | 12 区間 / 1,855 m | 同じ（Stage A は観測量に依らない） |
| Stage B 通過 | **9 区間 / 1,335 m** | **9 区間 / 1,335 m（同一）** |
| 棄却された区間 | sf_002 / sf_005 / sf_007 | **同じ 3 本** |

棄却理由も一貫している: sf_007 は 2 走行とも通過パスが取れない（B1）、sf_002 / sf_005 は
`|a_long| p90` が 0.277 / 0.283 で閾値 0.2 を超える（B3）。**採用側の最大値は 0.130** なので
B3 の閾値は 0.131〜0.277 の空きに落ちており、際どくない。

## 実装が設計時プロトタイプと一致することの確認

`--boundary-eps 0.5` で設計検討時の実測値を**完全に再現**した:

| 量 | 設計時の実測（本文 §「実測比較」） | 実装 #0 |
|---|---|---|
| run1 ルート平均比 | 0.997044 | **0.997044** |
| run2 ルート平均比 | 0.996818 | **0.996818** |
| 走行間差 std（9区間） | 0.0236% | **0.0236%** |
| ルート平均の加重SE | 0.0072% | **0.0072%** |
| 実効独立本数 (Σw)²/Σw² | 8.4 | **8.4** |

区間別の走行間差も一致（sf_008 が +0.0596% で最大、sf_009 が +0.0028% で最小）。
本文が「個々の区間の差は境界定義に敏感（sf_008 で −0.0004% ↔ +0.0596%）」と書いた
その +0.0596% 側にあたる。

## 設計から変えた点 2 つ

### 1. `boundary_trim_m` を 2 つのパラメータに分離した

設計では `boundary_trim_m: 1.0` の 1 個だったが、**役割の違う 2 つが混ざっていた**:

| 新パラメータ | 既定 | 役割 |
|---|---|---|
| `boundary_eps_m` | **0.5** | 観測量の窓を $s=0$ / $s=L$ で切るときの逃げ幅。ポリライン端では投影がクランプされて $s$ が 0 / L に張り付く平坦域ができ、ちょうど 0 では横切り時刻が一意に決まらない。実質 `boundary: interpolated_at_s0_and_sL` の実装 |
| `clamp_trim_m` | **1.0** | 横位置・ヘディングの **QC から**クランプ試料を外す幅。設計本文が「これを忘れると横位置レンジが 0.3 m → 7.7 m に化ける」と書いているのはこちら |

**1 個にまとめて 1.0 m にすると加重SE が 0.0072% → 0.0081% に悪化する。** 窓は短くすべきでなく、
QC だけクランプを外すのが正しい。`meta.aggregation` も 2 キーに変更した。

### 2. B4（NDT 縦補正偏差）をハードゲートから QC に降格した（`--b4-mode` 既定 `qc`）

旧 Stage B は `|ndt_long_signed − ルート平均| ≤ 0.03 m` を足切りに使っていた。
**新観測量ではこの根拠が成立しない。**

| 根拠 | 実測 |
|---|---|
| ① 走行間再現性を予測しない | `corr(\|ndt_long_dev\|, \|Δx̂\|) = −0.441`。**符号が逆**（偏差が大きい区間のほうが再現性が良い）。旧はセル単位で「<0.03 に絞るとばらつき 0.196%→0.138%」が根拠だった |
| ② 閾値が基準線の定義の中に埋もれる | ルート平均の定義を「sf_map の全セル平均（−0.0244 m）」から「ルート全体・v≥6 m/s・距離加重（−0.0173 m）」に変えると全区間の偏差が **+0.0071 m** 動く。これは閾値 0.03 m の **24%** で、0.03 付近の区間（sf_005 / sf_011）の採否が定義だけで反転する |
| ③ ゲートにしても精度が改善しない | sf_011 が落ちて 8 区間 / 1,225 m になるが、加重SE は 0.0072% → **0.0074%**（悪化）。しかも sf_011 は走行間差 0.0037% で全候補中 3 位の good な区間 |
| ④ 区間を 1 本失う代償が大きい | extraction doc の部分カバレッジ表より「9 本中 1 本欠落 → ルート平均が最大 0.0239% シフト」。目標 0.02% と同オーダー |
| ⑤ そもそも目的が差分集計で満たされている | B4 の目的は「地図歪み $\varepsilon_{map}$ の大きい場所を避ける」。$\varepsilon_{map}$ は時間不変なので**差分で消える**（§4.1 補足④）。`x̂_base` をキャリブレーション走行から取る限り B4 は冗長 |

これは未決事項 #1（区間パスの棄却基準を「ハードゲートにせず QC として記録」）と同じ判断を
区間採点側にも適用したもの。値は `stage_b_arc.ndt_long_dev` として記録し続ける。

## 副産物：選定基準が新観測量でどれだけ仕事をしているか

`corr(基準, |Δx̂|)`（候補 11 区間、2 走行）:

| 基準 | corr | 読み |
|---|---|---|
| `\|a_long\| p90`（B3） | **+0.708** | 新観測量でも効く。窓を長くしても加減速の影響は残る |
| **走行間の横位置差** | **+0.714** | 設計が「区間同一性の直接指標。これが最重要」としたのは正しい。**採点基準に昇格させる候補**（N が増えたら閾値を決める） |
| 区間長 | +0.472 | 長い区間ほど走行間差が大きい。区間内の場所効果の積み上がりと解釈できる |
| `\|ndt_long_dev\|`（B4） | **−0.441** | 上記のとおり降格 |

> n=11 / 2 走行なので符号の向きを見る程度。**閾値の再校正には走行本数が要る**（S2-1）。

## 新 Stage B の採点項目（旧からの読み替え）

| # | 旧 | 新 | 扱い |
|---|---|---|---|
| B1 | 採択セルが取れた弧長の割合 ≥ 0.8 | 区間を連続で通過できた弧長の割合 ≥ **0.98**（実測は全区間 1.000。区間単位にして実質バイナリ） | ゲート |
| B2 | `accept_rate` ≥ 0.90 | **廃止し置換**。ノードのゲート依存なので観測量が変わった時点で意味を失う。同じ役割を `env_all_zero` かつ 停止・欠測なし かつ `v_min ≥ 6.0` に置き換え | ゲート |
| B3 | \|`a_long`\| p90 ≤ 0.2 | 同じ。ただし**車輪速の 0.3 s 差分を弧長 24.8 m ビンで平均してから** p90（旧のセル統計と同じ 2 段集計）。この 2 段目を省くと車輪速の量子化 0.0102 m/s が 0.034 m/s² の見かけの加速度として残り p90 が **1.8 倍**に膨らむ | ゲート |
| B4 | \|`ndt_long_signed` 偏差\| ≤ 0.03 | 同じ量を計算するが**ゲートしない**（上記） | QC |
| B5 | 走行間再現性で順位付け | 同じ（`x̂_arc` の走行間差） | 順位付け |
| B6 | 1 パスあたりサンプル数 ≥ 30 | 1 パスあたり pose 数 ≥ 30（実測 107〜224） | ゲート |
| B7 | — | \|ω_z\| max ≤ 0.05 rad/s（車線変更検知。**ノードの 0.0105 ではない**） | ゲート（新規） |
| B8 | — | 区間内の横位置レンジ ≤ 3.0 m | ゲート（新規） |

B7 / B8 は P2（走行採否）と同じ閾値にした。区間採点と走行採否で条件が食い違うと、
採点を通った区間で走行が落ち続ける。

## 成果物

| 種別 | パス |
|---|---|
| 再採点ツール | `~/scripts_for_autoware/speed_scale_place_dependency/rescore_sf_sections_arc.py` |
| 区間定義（**反映済み**） | `~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml` |
| 反映前のバックアップ | 同ディレクトリ `sf_measurement_sections.yaml.bak_arc_rescore_20260904_094158` |

ツールは ROS を要求せず、`.db3` の CDR を直接デコードする（`sqlite3` + `struct`）。
`sfagg/bagio.py`（実装 #1）と `sfagg/sections.py`（#2）の素形になる。

**区間定義の更新内容**: 区間集合は変わらないので設計上の「変わったら v2 を発行」には該当しないが、
`meta.aggregation` / `meta.environment`（実装 #2 以降が読み、`config_fingerprint` の材料になる
凍結ブロック）と新採点の記録を入れるため上書きした。**区間 9 本と polyline は完全に同一**で、
追加されたのは meta 6 キー（`aggregation` / `environment` / `sections_schema_version` /
`stage_b_observable` / `stage_b_env_source` / `stage_b_ndt_baseline_m`）と区間ごとの
`stage_b_arc`。**旧採点は `stage_b_cell_legacy` として保存**し、「どの観測量で選ばれた区間か」を
辿れるようにした。

```
meta.stage                    : A+B  ->  A+B(arc)
meta.sections_schema_version  : （なし） -> 2
sections_sha256               : 634c37e8bc2450d6346a901032f33e438d833e331a2386df4e3076568380d413
```

`sections_sha256` は `config_fingerprint` の **fatal** 材料なので、ここから先これを動かすときは
台帳に区切りを入れる。ベースライン `x̂_base` はまだ無い（キャリブレーション走行フェーズ未実施）
ので、今回の上書きで無効化されるものは無い。

## 残件（#0 由来）

| # | 内容 |
|---|---|
| ~~1~~ | ~~**`env_all_zero` の判定に `environment_id` トピックを使っている。**~~ **✅解消（実装 #1b）。** `--env-source ll2` を既定にし、LL2 の点-多角形判定で作った env_id で採点するようにした。`--env-source topic` との採点結果はバイト一致（下記「実装 #1b の結果」）|
| 2 | **走行間の横位置差を採点基準に昇格させるか未決。** `corr(\|Δx̂\|) = +0.714` で B3 と同等以上に効くが、2 走行では閾値が決められない |
| 3 | **B3 の閾値 0.2 は旧定義のまま流用した。** 採用側最大 0.130 / 棄却側最小 0.277 で空きが広いので当面問題ないが、根拠は旧セル統計にある |

---

# 実装 #1 の結果（2026-09-04）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/bagio.py`（914 行）。
`rescore_sf_sections_arc.py` の読み出し部を素形に、Stage 1 が要る **必須 4 + 任意 2** トピックを
まとめて扱えるようにした。自己テスト `test_sfagg_bagio.py`（合成 .db3、ROS も実 bag も不要、34 チェック）付き。

## バックエンドを 2 つにした

設計は「`bagio.py` 1 ファイルだけが ROS を import」としているが、**実際に ROS が要るのは
mcap を読むときだけ**にした。`.db3` は CDR blob を `sqlite3` + `struct` で直接デコードする。

| reader | 実装 | 使う場面 |
|---|---|---|
| `cdr`（既定） | sqlite3 + struct | `.db3`。ROS の source 不要 |
| `ros` | `rosbag2_py` + `deserialize_message` | mcap、`--reader ros` 明示時 |

ROS の import は既存 `plot_speed_scale_factor_map.py:70-77` と同じ流儀で try/except に包み、
失敗時は `ROS_IMPORT_ERROR` に保持して `ros` バックエンドを選んだときだけ落とす。
両バックエンドは `_Decoder.names` を共有するので**列名も列順も同一**。

**両者がビット一致することを実測で確認した**（`--verify-decoders 3000`、実 bag run1、6 トピック全て一致）:

```
pose           OK  n=3000  fields=x,y,z,qx,qy,qz,qw
velocity       OK  n=3000  fields=longitudinal_velocity,lateral_velocity,heading_rate
imu            OK  n=3000  fields=wx,wy,wz,ax,ay,az
ndt            OK  n=3000  fields=x,y,z,qx,qy,qz,qw
debug_info     OK  n=3000  fields=data
environment_id OK  n=3000  fields=data
```

これで「CDR を手で剥いている」ことの怖さは、`rosbag2_py` が入っている環境ならいつでも
1 コマンドで潰せる。BE の CDR（`encapsulation != 0x0001`）は黙って誤読せず例外にする。

## 読み出し性能

IMU 440k msg を含む**実 bag 1 走行の全 6 トピック読み出しが 3.7 秒**（571 MiB, sqlite3）。
設計が心配していた IMU の読み出しは律速にならない。
事前確保 + `fetchmany(20000)` + `np.array(list_of_tuples)` の 3 点で足りた。

| bag | pose | velocity | imu | ndt | debug_info | env_id | 全読み |
|---|---|---|---|---|---|---|---|
| run1 (2279 s) | 22,641 | 227,846 | 440,364 | 22,751 | 7,597 | 22,641 | 3.7 s |
| run2 (2577 s) | 25,659 | 257,647 | 481,110 | 25,748 | 8,590 | 25,659 | 4.1 s |

## プロトタイプとの一致

`rescore_sf_sections_arc.py` の `read_pose` / `read_velocity` / `read_imu_wz` / `read_ndt` /
`read_int32` と全件比較して、**件数・値ともに完全一致**（run1）。V1 の期待値は動かない。
唯一の差は velocity の時刻で、これは下記の並べ直しによる（最大 0.51 ms）。

## 設計から変えた点 3 つ

### 1. 必須トピックが欠けても例外にしない

V8③ が「`initial_to_result_relative_pose` が欠けた bag は **P2 で棄却され、その理由が明示される**」
を求めている以上、bagio が落ちては Stage 1 が meta.json すら書けない。
そこで **bagio は policy を持たない**ことにした:

- 欠けたトピックは**空の `Channel`** として返し、`RunData.warnings` に理由を積む
- `REQUIRED_TOPIC_KEYS`（pose / velocity / imu / ndt）は定数として公開するだけ
- 判定は `RunData.missing_required()` / `topic_presence()` を呼ぶ Stage 1・2 の仕事

`topic_presence()` はそのまま `config_fingerprint` の「このトピックが存在したか」になる。

トピック名が合っていても**型が期待と違えば読まずに警告**する（`EXPECTED_TYPES`）。
remap 名の変化で別トピックを掴んだまま数字が出る、という壊れ方を防ぐため。

### 2. IMU は ω_z だけでなく角速度 3 軸 + 加速度 3 軸を取る

143 MB のトピックを 2 度読みたくない。1 回の `struct.unpack_from` が 2 回になるだけで、
440k msg あたり +21 MB。設計が挙げた「タイヤ横すべり角」の検討に横加速度が要ったときに
bag を掘り直さずに済む。`velocity` も同様に `lateral_velocity` / `heading_rate` まで取る
（同じ 1 回の unpack に入っている）。

### 3. 時刻はヘッダ stamp を一次とし、int64 ns で保持する

- ノードのゲート（`TimeDifferenceTooLarge` など）が見ているのは **stamp** なので stamp を一次時刻にし、
  bag の記録時刻は `t_recv_ns` に別に持つ（記録側の詰まりを診断する材料）
- プロトタイプは全部 float64 に入れていたが、1.7e18 ns は float64 の仮数 53 bit を超えて
  **分解能が 256 ns に落ちる**。int64 に変えた。x̂ への影響は 1e-7 未満で V1 の 6 桁は動かない
- stamp が逆転していたら**安定ソートで並べ直し、件数を `Channel.n_reordered` に残す**
  （`searchsorted` による窓の切り出しが昇順を前提にするため）

## 実 bag で見つかったデータの性質（#3 への申し送り）

**`/vehicle/status/velocity_status` は 1 サンプルにつき 2 通ずつ記録されている。**

| | run1 | run2 |
|---|---|---|
| 件数 | 227,846 | 257,647 |
| 隣接間隔 < 2 ms のペア | 113,838（50.0%） | 128,497（49.9%） |
| そのうち値が同一 | 99.9% | 99.8% |
| 2 ms 超のときの間隔 median | 0.0195 s（≒51 Hz） | 0.0195 s |
| stamp 逆転（並べ直した件数） | 12（最大 0.51 ms） | 4 |

つまり公称 100 Hz の実体は **≒51 Hz × 2 通**で、stamp 逆転はこの重複ペアの中でだけ起きている。
原因（publisher が 2 つか、concatenate の副作用か）はここでは切り分けていない。

**`D_wheel = ∫ v dt` を台形則で取る限り無害**（間隔 0.5 ms で値が同じ 2 点は面積をほとんど足さない）。
プロトタイプの V1 実測値もこの状態で出ているので期待値は動かない。
ただし **点サンプリングや「サンプル数で割る」形の推定量に変えると 2 倍ずれる**ので、
#3 で `D_wheel` を実装するときは台形則を守ること。`n_vel_samples`（passes.csv の列）も
「有効サンプル数」ではなくメッセージ数である点に注意。

## API（#2 以降が使うもの）

```python
from sfagg import bagio

bag = bagio.open_run("<bag ディレクトリ | .db3 | カンマ区切り>")   # reader は拡張子から自動
run = bag.load()                       # RunData: 必須4 + 任意2 を一括読み
run.pose["x"], run.imu["wz"], run.velocity["longitudinal_velocity"]
run.missing_required()                 # -> ["ndt"] など。P2 の棄却理由
run.topic_presence()                   # -> config_fingerprint の材料
ch = run.pose.window(t_entry_ns, t_exit_ns)   # 区間パスの切り出しはこれ 1 行
ch.gap_max_s, ch.hz, ch.n_reordered, ch.frame_id
bag.describe()                         # meta.json の bags / topic_counts / storage 部分
```

- 複数チャンク（`_0.db3` / `_1.db3`）は `metadata.yaml` の `relative_file_paths` 順、
  無ければ自然順で連結する
- `bagio.add_topic_arguments(parser)` / `topics_from_args(args)` で Stage 1 の
  `--topic-*` / `--storage-id` / `--reader` を共有する

## CLI（疎通確認用）

```bash
python3 -m sfagg.bagio <bag>                    # トピック一覧（必須 * / 任意 + の印つき）
python3 -m sfagg.bagio <bag> --summary          # 件数・Hz・gap_max・逆転件数・frame_id
python3 -m sfagg.bagio <bag> --meta             # meta.json の bags/topic_counts 部分
python3 -m sfagg.bagio <bag> --verify-decoders 3000   # cdr と ros の一致確認（要 ROS）
python3 test_sfagg_bagio.py                     # 自己テスト 34 件（ROS も実 bag も不要）
```

`--summary` は必須 4 本が欠けていれば exit 1 と「この走行は P2 で棄却される」を出す。
運行後に bag を捨てる前の 1 コマンド点検に使える。

## 残件（#1 由来）

| # | 内容 |
|---|---|
| 1 | **mcap の実物で `ros` バックエンドを通していない。** `.db3` に対する `--reader ros` では両バックエンド一致を確認済みだが、mcap 特有の経路（`_ros_uri` のディレクトリ判定、チャンク跨ぎ）は未検証。車載が mcap で録るなら #3 の前に 1 本流す |
| 2 | **velocity の 2 通重複の原因が未切り分け。** 台形則なら無害なので #3 の実装制約として申し送るに留めた。記録設定の見直しでトピック量を半減できる可能性がある（9.1 MB → 4.6 MB / 38 分） |

---

# 実装 #1b の結果（2026-09-04）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/environment.py`（687 行）。
自己テスト `test_sfagg_environment.py`（合成 osm、ROS も実地図も実 bag も不要、61 チェック）付き。

## 結論：V5b 合格。`environment_id` トピックへの依存を切った

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/lanelet2_map.osm

python3 -m sfagg.environment $M --verify run1=<bag1> --verify run2=<bag2>
```

```
2 領域:
         way subtype            env              lsf    頂点    面積[m^2]  bbox
     2017674 uniform_road         1                1        598       7508  (90324.4,40284.1)-(90916.1,41194.4)
     2017675 uniform_road         1   0.993876913529        489       7404  (90879.0,41027.4)-(91297.2,41789.9)

  run1: 22,641 サンプル  不一致 0  一致率 100.000%  記録 {0: 20773, 1: 1868} / LL2 {0: 20773, 1: 1868}
  run2: 25,659 サンプル  不一致 0  一致率 100.000%  記録 {0: 23761, 1: 1898} / LL2 {0: 23761, 1: 1898}
  合計: 48,300 サンプル  不一致 0  一致率 100.000%  ✓ V5b 合格
```

設計の V5b 期待値（way 2017674 subtype=uniform_road lsf=1.0 / way 2017675 subtype=uniform_road
lsf=0.993876913529、48,300 サンプル 100.000% 一致）を**そのまま再現**した。
これで §6.4 穴3（`environment_adaptor` が起動していないと env 判定が働かない）の依存が消え、
記録トピックからも `environment_id` を外せる（V8⑤）。

48,300 点の判定は **0.06 秒**。#3 の Stage 1 で毎走行 1 回呼んでも律速にならない。

## ノードの実装に合わせた 4 点

`EnvironmentClassifier::classify()` は `boost::geometry::within` を掛けるだけだが、
**「どのポリゴンが載るか」と「境界の扱い」でズレると V5b が落ちる**。実装で明示的に合わせたのは:

| # | 合わせた点 | 根拠 | 外すとどうなるか |
|---|---|---|---|
| 1 | `polygonLayer` に載るのは **`area=yes` の way だけ** | `lanelet2_io/src/OsmHandlerLoad.cpp:114-119`。`area=yes` が無ければ LineString になる | `type=degenerate_area` だけ見ていると、ノードが見ていない領域で env を立ててしまう |
| 2 | 座標は node の **`local_x` / `local_y`** | `autoware_map_loader/.../lanelet2_map_loader_node.cpp:183-190`（LOCAL 投影時に pointLayer の x/y を上書き）。`extract_sf_measurement_sections.py` / `sf_map.csv` / PCD と同じ系 | lat/lon をそのまま使うと数万 m ずれて全点が外側になる |
| 3 | `within` は **開集合**。境界上・頂点上は「内側でない」 | boost の `within(point, polygon)` の定義 | 境界ぎわの 1 サンプルで不一致が出る。crossing number だけだと境界の扱いが実装依存になる |
| 4 | **最初に当たった領域で打ち切り**、`subtype` → `environment_id` は param 由来 | `environment_classifier.cpp:75-90` / `environment_adaptor.cpp:84-99` | 領域が重なるときに値が変わる（お台場の 2 領域は重なっていないので実害なし。`overlapping_area_ids()` で毎回確認する） |

3 は `_on_boundary()` で **許容誤差ゼロ**（double の厳密比較）で判定している。
「境界から 1 mm 内側は内側」をノードと同じにするには、ここに ε を置いてはいけない。

`area_type`（`"degenerate_area"`）だけは ROS パラメータではなく C++ の定数
（`environment_classifier.cpp:36` の `kAreaType`）なので、`param.yaml` からは読めない。
`EnvParam.area_type` の既定値として持ち、`config_fingerprint` に載せる。

> ⚠️ `autoware_launch/config/localization/environment_adaptor.param.yaml` のコメントは
> 「The lanelet2 polygon type must be "feature_environment_specify"」と書いているが、
> コードは `degenerate_area` をハードコードしている（パッケージ既定の param.yaml のコメントは
> `degenerate_area` で正しい）。**コメントだけの食い違いで動作に影響は無い**が、
> 上流にコメント修正の PR を出す価値はある。

## API（#2 以降が使うもの）

```python
from sfagg import environment as sfenv

envmap = sfenv.load_environment_map(map_osm)              # EnvParam 省略時は設計の既定値
envmap.classify(x, y)          # -> int32 配列。ノードの classify() と等価
envmap.scale_factor(x, y)      # -> longitudinal_scale_factor 配列（適用チェーンの検証用）
envmap.all_allowed(x, y)       # -> bool。区間パスの env_all_zero ゲートそのもの
envmap.overlapping_area_ids(x, y)   # 領域の重なり（先勝ちの順序が未定義になる条件）
envmap.describe()              # meta.environment / config_fingerprint の材料

sfenv.EnvParam.from_ros_param_yaml(environment_adaptor_param_yaml)
sfenv.EnvParam.from_sections_meta(sections_doc["meta"])
p_node.diff(p_sections)        # 空でなければ fingerprint の fatal（設計 §「構成の同一性チェック」）
sfenv.verify_against_topic(envmap, run)   # V5b。run は bagio.RunData
```

`describe()` は領域ごとに `ring_sha256`（頂点座標のハッシュ）を出す。
地図を差し替えたのに `map_sha256` の確認を忘れた、という事故を `config_fingerprint` 側で拾える。

## `rescore_sf_sections_arc.py` を LL2 判定に切り替えた（#0 残件 1 の解消）

`--env-source {ll2,topic}` を足し、**既定を `ll2`** にした。地図は候補 yaml の
`meta.map_file` を候補 yaml のディレクトリ → `--compare` のディレクトリの順で探し、
`meta.map_sha256` と照合する（違えば中断）。`--map` で明示指定もできる。

**同じ候補 yaml に対して `--env-source topic` と `ll2` の採点結果はバイト一致**した
（区間集合・x̂・ルート平均・SE すべて同一。差分は `meta.stage_b_env_source` /
`meta.stage_b_env_areas` / `meta.stage_b_env_v5b` の追記のみ）。設計の見込みどおり
「トピック依存を外しても採点は変わらない」。

`--env-source ll2` のときは**走行を読むたびに V5b を回す**ようにした。
記録トピックがあれば不一致件数を標準出力と `meta.stage_b_env_v5b` に残し、
無ければ「比較しない」と明示して LL2 判定だけで進む。座標系や `subtype` マップが
将来動いたとき、採点の前に気づける。

## 実 bag での再確認（#0 の数値は動かない）

`--env-source ll2` で #0 と同じ 2 走行を再採点した結果:

| 量 | 実装 #0（topic） | 実装 #1b（ll2） |
|---|---|---|
| Stage B 通過 | 9 区間 / 1,335 m | **9 区間 / 1,335 m** |
| run1 ルート平均比 | 0.997044 | **0.997044** |
| run2 ルート平均比 | 0.996818 | **0.996818** |
| 走行間差 std（9区間） | 0.0236% | **0.0236%** |
| ルート平均の加重SE | 0.0072% | **0.0072%** |
| 実効独立本数 | 8.4 | **8.4** |

## 途中で見つかった別件：`extract_sf_measurement_sections.py` の出力が非決定的

#0 の手順どおり候補 12 区間を再生成して比べたところ、**同じ入力・同じコードで実行のたびに
`section_id` の割り当てが変わる**（3 回連続で sha256 が 3 通り）。
`PYTHONHASHSEED` を固定すると再現するので、原因は **str キーの集合／辞書の反復順**。
`sections.sort(key=lambda s: -s.length)` に同長のタイブレークが無いため、
長さの等しい組（215 m の sf_001/sf_002、135 m の sf_007/sf_008、115 m の sf_009/sf_010）で
ラベルが入れ替わる。

**幾何・採点結果は不変**（採用 9 区間の集合、x̂、ルート平均 0.997044/0.996818、SE 0.0072%、
実効独立本数 8.4 はどの実行でも同一）なので #0 の結論は揺らがない。影響するのは 2 点:

- `--compare` の「追加/脱落」判定が `section_id` の突合なので、ラベルが入れ替わっただけで
  「区間集合が変わった」と誤報する（今回まさに `sf_001` ↔ `sf_002` で誤報した）
- **`sections_sha256` は `config_fingerprint` の fatal 材料**なのに、候補 yaml を作り直すと
  値が変わる。設計 #0 の「保存済みファイルは要らない。実測で一致を確認」は
  `PYTHONHASHSEED` 固定でしか成り立たない

確定済みの `sf_measurement_sections.yaml` は**そのまま有効**（幾何は不変）なので、今回は
何も上書きしていない。修正は **#2（`sfagg/sections.py` の切り出し + 標準出力バイト一致の
回帰テスト）** で一緒にやるのが筋 — 決定性はその回帰テストの前提でもある。

## 残件（#1b 由来）

| # | 内容 |
|---|---|
| ~~1~~ | ~~**`extract_sf_measurement_sections.py` の出力が非決定的**~~ **✅解消（実装 #2）。** 集合の反復を排除し同長のタイブレークを置いた。5 回連続で sha256 一致。加えて確定ラベルを守るための `--stable-ids` と、`--compare` の幾何突合を入れた（下記「実装 #2 の結果」）|
| 2 | **`autoware_launch` 側の `environment_adaptor.param.yaml` のコメントが `feature_environment_specify` のまま。** コードは `degenerate_area`。動作に影響は無いが上流に修正 PR を出す価値がある |
| 3 | **領域が重なる地図での先勝ち順序が未定義**（ノードの `polygonLayer` は `unordered_map`）。お台場では重なりが無いことを `overlapping_area_ids()` で確認済み。重なる地図を扱うことになったら、ノード側に決定的な順序を入れてもらう必要がある |

---

# 実装 #2 の結果（2026-09-04）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/sections.py`（817 行）。
自己テスト `test_sfagg_sections.py`（合成 sections.yaml + 合成 pose 列、ROS も実地図も実 bag も不要、
65 チェック）と、載せ替えの回帰テスト `test_score_sections_regression.py`（14 チェック）付き。

## 結論：載せ替えても結果は 1 バイトも変わらない

設計は「一致しなければ import を諦めて重複を許容」と逃げ道を用意していたが、**使わずに済んだ**。

| 対象 | 比較 | 結果 |
|---|---|---|
| `score_sf_measurement_sections.py` | 確定 9 区間 yaml + `sf_map.csv` の標準出力 | **2,335 バイト一致** |
| 同上 | `-o` の出力 YAML | **25,078 バイト一致** |
| 同上 | Stage A 候補 12 区間 yaml でも | **一致** |
| 同上 | 合成データ（3 区間 × 2 走行、ゲート 3 通り） | 標準出力 1,339 B / YAML 2,327 B 一致 |
| `rescore_sf_sections_arc.py::extract_pass` | 合成走行 9 通過 × **戻り値 36 列すべて** | **差分 0 件** |
| 同上（窓の確定部だけ） | 実装 #0 の凍結コピーと 10 項目 × 8 ケース | **ビット一致** |

幾何そのものも配列レベルで突き合わせた: 採択セルの**集合が完全一致**、弧長 `s` の差は
最大 `1.4e-14 m`、横距離の差は最大 `7.1e-15 m`。式の形が変わった（旧はセグメントを 1 本ずつ
走査 + `np.hypot`、新はベクトル化 + `np.linalg.norm`）ぶんの最下位ビットの差で、
200 m に対する相対差 1e-16。ゲートも表示桁も動かない。

**回帰テストは「載せ替え前のコードを凍結コピーとしてテストファイルに持つ」形にした。**
`speed_scale_place_dependency` は git 管理外なので「以前の版」を VCS から引けない。
凍結側を直したくなったら、それは「幾何を変えた」ということなので、テストではなく設計に戻る。

## 載せ替えたもの（設計の「変更は 3 点のみ」から 2 件増えた）

| ファイル | 変更 | 理由 |
|---|---|---|
| `score_sf_measurement_sections.py` | `Section` / `load_sections` / `assign_cells` を削除し `sfagg.sections` を import | 設計どおり |
| **`rescore_sf_sections_arc.py`** | `Section` / `load_sections` / `project_to_polyline` / `extract_pass` の窓確定部を削除し `sfagg.sections` に委譲 | 実装 #0 は「`sfagg/sections.py` の素形」として書いたもの。残すと**同じ幾何が 3 か所**になり、窓の定義が実装ごとに揺れる。#2 の目的そのものに反する |
| **`extract_sf_measurement_sections.py`** | 非決定性の修正 + `--stable-ids` | 実装 #1b 残件 1 |

`rescore` は **実 bag 2 走行で載せ替え前後を突き合わせて確認済み**（下記「実 bag での再確認」）。
標準出力は意図した 1 行（幾何突合の注記）以外が一致し、出力 YAML は sha256 まで一致した。

## 非決定性の修正（実装 #1b 残件 1）

原因は 2 つあり、**両方直さないと決定的にならない**。

| # | 原因 | 修正 |
|---|---|---|
| 1 | `build_chains()` の `for lid in set(allowed)` — str のハッシュ順、つまり `PYTHONHASHSEED` に依存してチェーンの並びが変わる | 集合は membership にしか使わず、反復は `list(dict.fromkeys(allowed))`（= osm の lanelet 出現順）で固定 |
| 2 | `sections.sort(key=lambda s: -s.length)` に同長のタイブレークが無い | `(-length, lanelet_ids[0], s_start, heading)` にした |

`PYTHONHASHSEED=random` で **5 回連続、出力 yaml の sha256 が完全一致**（修正前は 3 回で 3 通り）。
幾何は修正前後で不変（polyline 12 本の集合が一致）。

### ただし「決定的にした」だけでは足りなかった

決定的なタイブレークを入れても、**確定済み `sf_measurement_sections.yaml` のラベルとは
一致しない**（9 区間中 5 件がずれる）。同長の組は 4 つ（215 m / 135 m / 115 m / 110 m）あり、
確定 yaml のラベルはそのうち 3 組が「lanelet_id 降順」、1 組が「昇順」に相当する——
つまり **どんな規則でも再現できないランダムな結果**が凍結されている。

`sf_001` / `sf_008` / `sf_011` といったラベルはレポート本文・台帳・区間別内訳から
参照されているので、付け替えは許されない。そこで:

| 対策 | 内容 |
|---|---|
| **`--stable-ids <確定 yaml>`**（新規） | 既存 yaml と**幾何が一致する区間には その `section_id` を引き継ぐ**。参照に無い区間には空いている最小番号を長さ降順で振る。実測: 確定 9 区間が 9 件とも引き継がれ、残り 3 本に `sf_002` / `sf_005` / `sf_007` が付いて**元の候補 12 区間のラベルを完全再現**。`PYTHONHASHSEED=random` 3 回で sha256 一致 |
| **`--compare` を幾何突合にした** | 「追加/脱落」の突合鍵を `section_id` から polyline そのものに変えた。ラベルが入れ替わっただけで「区間集合が変わった」と誤報する経路（実装 #1b で `sf_001` ↔ `sf_002` を実際に誤報した）が原理的に消える。ラベルだけがずれている場合は `! 同じ幾何に別の section_id が付いている N 件` と警告し、`--stable-ids` で作り直すよう促す |

> 手順の変更: 設計 #0 の「保存済みファイルは要らない。実測で一致を確認」は
> **`--stable-ids <確定 yaml>` を付ける前提**に読み替える。付けずに作り直すと
> ラベルが確定 yaml とずれる（幾何と採点結果は変わらないが、`--compare` が
> 上記の警告を出す）。

## 設計から足したもの 4 つ

### 1. `geometry_sha256`（幾何だけのハッシュ）を `file_sha256` と別に持つ

設計の `sections_sha256` は**ファイル全体の sha256** で、`config_fingerprint` の fatal 材料。
これは正しいが、「meta に注記を 1 行足した」でも動いてしまう（実装 #0 の上書きが
まさにそれで、区間 9 本と polyline は完全に同一なのに sha が変わった）。

`SectionSet` は両方を出す:

| 量 | 定義 | 用途 |
|---|---|---|
| `file_sha256` | ファイルのバイト列 | 設計の `sections_sha256`。実測で確定 yaml の `634c37e8...` を再現 |
| `geometry_sha256` | `section_id + length_m + heading_rad + polyline` を id 順に並べて連結したハッシュ | **区間の並び順にも meta の追記にも `PYTHONHASHSEED` にも依らない**。#7 が「幾何が変わった（fatal）」と「注記が増えた（非 fatal）」を区別できる。実測 `e5065566...`。座標を 1 mm 動かせば変わる |

### 2. `find_passes()`：区間あたり複数通過

設計の `passes.csv` は `pass_idx` 列を持っているのに、実装 #0 は最長の 1 塊しか返していなかった。
`find_passes()` が全通過を時刻順に返し、`extract_pass()` は従来どおり最長 1 本を返す
（#0 との一致はこちらで保つ）。周回走行で同じ区間を 2 回通る場合に、Stage 1 が
どちらを使うか / 両方使うかを #3 が選べる。

### 3. `block` / `core` / `qc` の 3 段を明示的に持たせた

`block ⊇ core ⊇ qc`。V5（クランプ除去の実装忘れ検出）が**自己テストで再現できる**ようになった:
隣接車線から合流してくる走行を合成すると、合流部の pose は横方向ゲート 8 m を通るので
`block` に入るが投影は s=0 にクランプされる。同じ通過で

```
横位置レンジ  qc 基準 0.000 m  ->  block 基準 7.500 m
```

と桁で変わる。設計本文の「0.3 m ↔ 7.7 m」と同じ現象を、実 bag なしで踏める。
なお `clamp_trim_m <= 0` は「外さない」（`qc = core`）と定義した——
`0.0` にすると `s > 0` が exact に効いて中途半端に外れるため。

### 4. `AggregationParams`（`meta.aggregation` の型つき表現）

`sfenv.EnvParam` と同じ流儀。`from_meta()` / `as_meta()` / `diff()` を持ち、
CLI 上書きがあれば `diff()` が材料を返す（設計の「CLI 上書きは記録を残したうえでのみ許す」）。
`as_meta()` は設計のキー順をそのまま保つので、既存 yaml と無駄な差分が出ない。

## 実装中に分かったこと：`contiguous` は欠測を検出しない

実装 #0 から引き継いだ「3 サンプル以下の欠けは繋ぐ」（`np.diff(idx) > 3`）が見ているのは
**pose 配列のインデックス差**であって、時間ではない。したがって:

| 状況 | `contiguous` | `pose_gap_max_s` |
|---|---|---|
| 区間内で横に逸れてゲートで落ちた | **False**（塊が割れる）| 正常値 |
| pose が publish されず 1.0 s 欠測した | **True**（配列にインデックスの穴ができないため）| **1.100 s** |

つまり `contiguous` は「ゲートで落ちた pose の跨ぎ」、欠測は時間領域の `pose_gap_max_s`
（設計 passes.csv の同名列）が担当する。**P2 は両方を見ないと V8① / V8② が成立しない。**
`PassWindow` に `pose_gap_max_s` を持たせて #3 に渡す。
あわせて、`max_gap_samples` の既定 3 は「インデックス差 3」= **落ちた pose 2 個まで**であって
「3 個まで」ではない（#0 のコメントは「3 サンプル以下の欠け」と書いていた）。挙動は #0 のまま。

## API（#3 以降が使うもの）

```python
from sfagg import sections as sfsec

ss = sfsec.load_sections(sections_yaml)     # -> SectionSet
ss["sf_008"], ss.ids, len(ss), ss.total_length_m
ss.weights()                  # {section_id: L_s/ΣL}。走行に依らない固定重み
ss.aggregation                # -> AggregationParams (meta.aggregation)
ss.environment_meta           # -> sfenv.EnvParam.from_sections_meta() に渡す
ss.describe()                 # meta.json / config_fingerprint の材料
ss.file_sha256, ss.geometry_sha256

p = sfsec.AggregationParams.from_meta(ss.meta, boundary_eps_m=args.boundary_eps)
p.diff(ss.aggregation)        # 空でなければ CLI 上書きの記録が要る

xy = sfsec.pose_xy(run.pose)                          # bagio.Channel -> (N,2)
w  = sfsec.extract_pass(sec, run.pose.t_ns, xy, p)    # 最長 1 通過 (実装 #0 と同じ)
ws = sfsec.find_passes(sec, run.pose.t_ns, xy, p)     # 全通過 (pass_idx つき)
sfsec.extract_all(ss, run.pose.t_ns, xy, p)           # 全区間ぶんまとめて

w.found, w.reason, w.t_entry_ns, w.t_exit_ns, w.p_entry, w.p_exit
w.span_m, w.coverage, w.contiguous, w.pose_gap_max_s
w.block, w.core, w.qc         # block ⊇ core ⊇ qc
w.s_along, w.lat_signed, w.dheading   # 全 pose 分。trace.csv.gz の素
w.lat_range_m(), w.lat_range_m(w.block), w.dheading_p95()
w.summary()                   # passes.csv の「窓」列。観測量列は observable.py が足す

sfsec.project_to_polyline(xy, polyline)   # -> (s, 符号つき横距離。左が正)
sfsec.assign_points(sec, xy, heading, lateral, max_dheading_rad)   # 旧 score との橋
```

## CLI

```bash
python3 -m sfagg.sections <sections.yaml>               # 区間一覧・重み・2 つの sha256
python3 -m sfagg.sections <sections.yaml> --meta        # describe() を JSON で
python3 -m sfagg.sections <sections.yaml> --bag <bag>   # 実 bag で通過を切り出して確認
python3 -m sfagg.sections <sections.yaml> --bag <bag> --all-passes

python3 test_sfagg_sections.py                          # 自己テスト 65 件
python3 test_score_sections_regression.py \
    --sections <確定 yaml> --sf-map ~/autoware/sf_map.csv   # 載せ替えのバイト一致
```

`--bag` は合成 bag（`test_sfagg_bagio.py` の書き出しを流用）で疎通を確認した。
200 m 直線を 10 m/s で通る合成走行に対し `span 199.00 m / coverage 1.000 / 19.90 s`
と、解析値（`(200 − 2×0.5) / 10`）を再現する。

## 実 bag での再確認（載せ替え前後がバイト一致 / #0 の数値は動かない）

既存 2 走行（`sf_map.csv` と同一）で、載せ替え前のコピーと現行を同じ引数で流した。

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/lanelet2_map.osm
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

# ① 候補 12 区間を作り直す。--stable-ids で確定ラベルを引き継ぐ（#2 で追加）
#    ⚠️ `--route-from-cells` は 2026-09-08 に廃止（下記「ルート限定の廃止」）。
#       いまは `extract_sf_measurement_sections.py $M --stable-ids $S -o candidates.yaml`
python3 extract_sf_measurement_sections.py $M --route-from-cells ~/autoware/sf_map.csv \
    --stable-ids $S -o candidates.yaml
#   section_id を引き継ぎ: sf_measurement_sections.yaml の 9 区間中 9 件が一致
#     参照に無い区間に新規採番: sf_002,sf_005,sf_007

# ② 再採点（ROS 不要。実 bag 2 走行で 5.8 秒）
python3 rescore_sf_sections_arc.py candidates.yaml \
    --bag run1=<...>/record_replay_20260902_161231_0.db3 \
    --bag run2=<...>/record_replay_20260902_172304_0.db3 \
    --compare $S --map $M -o sf_measurement_sections_v2.yaml
```

### 載せ替え前後の突合

| 対象 | 結果 |
|---|---|
| 標準出力 | **意図した 1 行以外が完全一致**。差は `現行 9 区間 / 新採点 9 区間` に `(突合は polyline の幾何)` が付いた行のみ |
| 出力 YAML | **sha256 まで一致**（`eb513d72276ef736...`）。`stage_b_criteria` のキー順も含めて同一 |

### 実測値（実装 #0 / #1b の数字がすべて動かない）

| 量 | 実装 #0 / #1b | 実装 #2 |
|---|---|---|
| Stage B 通過 | 9 区間 / 1,335 m | **9 区間 / 1,335 m** |
| run1 ルート平均比 | 0.997044 | **0.997044** |
| run2 ルート平均比 | 0.996818 | **0.996818** |
| 走行間差 std（9区間） | 0.0236% | **0.0236%** |
| ルート平均の加重SE | 0.0072% | **0.0072%** |
| 実効独立本数 (Σw)²/Σw² | 8.4 | **8.4** |
| V5b（env の LL2 再現） | 48,300 サンプル 不一致 0 | **不一致 0（100.000%）** |
| 棄却された区間 | sf_002 / sf_005（B3）/ sf_007（B1）| **同じ 3 本・同じ理由** |
| `corr(\|a_long\| p90, \|Δx̂\|)` | +0.708 | **+0.708** |
| `corr(走行間 横位置差, \|Δx̂\|)` | +0.714 | **+0.714** |
| `corr(\|ndt_long_dev\|, \|Δx̂\|)` | −0.441 | **−0.441** |

区間別 x̂ も §「実測済みの V1 期待値」の 9 行と一致（sf_001 0.997420/0.997149 … sf_012 0.995812/0.995748）。

### `#1b` の誤報が消えたことの実証

`--stable-ids` **なし**で作り直した候補（ラベルが 5 件ずれる）を、同じ確定 yaml と比べた:

```
### 修正前（section_id 突合）
  追加: ['sf_002']
  脱落: ['sf_001']
  → 区間集合は変わった。v2 の発行が必要
    sf_001 の脱落理由: B3            ← 存在しない棄却理由まで出る

### 修正後（幾何突合）
  追加: なし
  脱落: なし
  → 区間集合は変わらない。v2 の発行は不要
  ! 同じ幾何に別の section_id が付いている 5 件:
      sf_001->sf_002, sf_009->sf_010, sf_010->sf_009, sf_011->sf_012, sf_012->sf_011
    候補 yaml を作り直したなら `--stable-ids <確定 yaml>` で作り直すこと
```

実装 #1b が「まさに `sf_001` ↔ `sf_002` で誤報した」と書いたその誤報を再現し、
修正後は「集合は変わらない」+ ラベルずれの警告になることを確認した。
旧実装は**存在しない脱落理由（`sf_001` の B3）まで出していた** — 実際に B3 で落ちたのは
`sf_002`（ラベルが入れ替わった相手）で、`section_id` 突合の誤りがそのまま診断に漏れていた。

### `sfagg.sections --bag` の実測（#3 の窓の下見）

```bash
python3 -m sfagg.sections $S --bag <run1> --all-passes     # 4.1 秒 / pose 22,641 件
```

| 区間 | poses (run1/run2) | span_m | 被覆 | 連続 | lat 幅 m (run1/run2) | dh p95 deg |
|---|---|---|---|---|---|---|
| sf_001 | 224 / 227 | 214.00 | 1.000 | ✅ | 0.309 / 0.250 | 0.74 / 0.79 |
| sf_003 | 214 / 212 | 209.00 | 1.000 | ✅ | 0.425 / 0.358 | 0.83 / 0.90 |
| sf_004 | 189 / 181 | 184.00 | 1.000 | ✅ | **2.351 / 2.071** | 1.24 / 1.33 |
| sf_006 | 145 / 146 | 139.00 | 1.000 | ✅ | 0.304 / 0.168 | 1.18 / 1.03 |
| sf_008 | 140 / 140 | 134.00 | 1.000 | ✅ | 0.214 / 0.174 | 1.21 / 1.34 |
| sf_009 | 118 / 120 | 114.00 | 1.000 | ✅ | 0.254 / 0.148 | 0.69 / 0.62 |
| sf_010 | 117 / 113 | 114.00 | 1.000 | ✅ | 0.486 / 0.363 | 0.74 / 0.93 |
| sf_011 | 110 / 107 | 109.00 | 1.000 | ✅ | 0.100 / 0.112 | 0.71 / 0.57 |
| sf_012 | 109 / 107 | 109.00 | 1.000 | ✅ | 0.254 / 0.271 | 0.73 / 0.82 |

- **横位置レンジ 0.10〜0.49 m、sf_004 のみ 2.07〜2.35 m** — 設計 V4 の期待値
  「0.10〜0.49 m（sf_004 のみ 2.07〜2.35 m）」をそのまま再現
- `span_m` は全区間で `length_m − 2×boundary_eps_m` にぴたり一致（境界補間が効いている）
- **`--all-passes` でも区間あたり 1 通過**。38 分の実走行で偽の分割は起きていない
- `pose` 数が rescore の表と違うのは、rescore 側が 2 走行の **min**（`n_poses_min`）を
  出しているため。run2 の値が min になっており両者は整合している

## 残件（#2 由来）

| # | 内容 |
|---|---|
| ~~1~~ | ~~**`rescore_sf_sections_arc.py` を実 bag で再実行していない。**~~ **✅解消。** 実 bag 2 走行で載せ替え前後の突合、`--stable-ids` → `--compare` の一連の流れ、`#1b` の誤報の再現と解消まで確認した（下記「実 bag での再確認」）|
| 2 | **`--stable-ids` を使わずに候補を作り直すと確定ラベルとずれる。** 誤報はしなくなった（`--compare` が幾何突合になり警告も出る）が、手順書（#12）に「候補の再生成には必ず `--stable-ids` を付ける」と明記する必要がある |
| ~~3~~ | ~~**`geometry_sha256` を `config_fingerprint` のどちらの区分に置くかは #7 の判断。**~~ → **✅解消（実装 #7）**。この行の「自然」なほうを採った: **`geometry_sha256` が fatal / `file_sha256` は warn**。決め手は実装 #0 の実測（区間 9 本と polyline が同一なのに meta の注記で file hash が動いた）で、file hash を fatal にすると注記 1 行で台帳が切れる |
| 4 | **同長タイブレークの `lanelet_ids[0]` は、地図更新で lanelet id が振り直されると変わる。** お台場では固定だが、`--stable-ids` があるので実害は無い。id が振り直される地図更新は `map_sha256` が変わるので fingerprint 側で気づける |

---

# 実装 #3 の結果（2026-09-04）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/observable.py`（654 行）と
Stage 1 の `sf_extract_run.py`（387 行）。自己テスト `test_sfagg_observable.py`
（合成 pose / 車輪速、ROS も実 bag も不要、58 チェック）と、実 bag 2 走行の検証
`test_sfagg_observable_real.py`（V1/V2/V3/V5/V5c、23 チェック、13 秒）付き。

## 結論：V1 / V2 / V5 / V5c 合格。V3 だけ **判定基準のほうが誤っていた**

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

# Stage 1（1 走行 5.5 秒。うち 1.5 秒が bag の sha256）
python3 sf_extract_run.py --bag <bag ディレクトリ> --sections $S -o runs/

# 検証（2 走行 13 秒）
python3 test_sfagg_observable_real.py --sections $S \
    --bag run1=<...>/record_replay_20260902_161231_0.db3 \
    --bag run2=<...>/record_replay_20260902_172304_0.db3
```

| 検証 | 結果 |
|---|---|
| **V1** 既存 2 走行での再現 | **合格**。区間別 x̂ 9 本 × 2 走行が設計の表と 6 桁一致。ルート平均 run1 **0.997044** / run2 **0.996818**、走行間差 std **0.0236%**、加重SE **0.0072%**、実効独立本数 **8.4** |
| **V2** 弧長 vs 弦長 | **合格**。SE は arc 0.0072% / chord 0.0080%（差 0.0008% < 0.002%）。`arc − chord` の走行間差は最大 0.0070%（sf_006）で 0.01% 以下 |
| **V3** 境界定義への非感受性 | **設計の基準は再現せず、基準を実測に置き換えた**（下記） |
| **V5** クランプ試料の除去 | **合格**。横位置レンジが qc 基準 0.100〜2.351 m に対し block 基準 0.883〜7.992 m で **最大 75.8 倍**。設計本文の「0.3 m ↔ 7.7 m」を実 bag で再現した |
| **V5c** NDT 代替 QC | **合格**。`corr(ndt_step_resid_std_mm, ndt_long_absmax) = 0.767`（設計 0.774）。符号つき `ndt_long_mean` とは **−0.198** で代替不可 |

プロトタイプ（`rescore_sf_sections_arc.py::extract_pass`）との突合も取った:
**18 パス全部で x̂ の差が 0.02 ppm 以下**（`d_wheel` も 1 µm 以下）。V1 の期待値は動かない。

## V3：平坦な帯は ±5 m ではなく `boundary_eps_m` 0.3〜1.0 m

設計は「境界を ±5 m 動かしてもルート平均 SE が 0.002% 以上動かない」としていたが、
`boundary_eps_m` を振って実測すると**そうならない**。

| `boundary_eps_m` | run1 平均 | run2 平均 | 走行間差 std | **加重SE** |
|---|---|---|---|---|
| 0.1 | 0.997041 | 0.996928 | 0.0386% | 0.0100% |
| 0.3 | 0.997038 | 0.996856 | 0.0290% | 0.0080% |
| **0.5（凍結値）** | **0.997044** | **0.996818** | **0.0236%** | **0.0072%** |
| 0.75 | 0.997070 | 0.996798 | 0.0220% | 0.0072% |
| 1.0 | 0.997115 | 0.996835 | 0.0268% | 0.0081% |
| 2.0 | 0.997232 | 0.996939 | 0.0486% | 0.0131% |
| 3.0 | 0.997083 | 0.996971 | 0.0499% | 0.0134% |
| 5.5 | 0.997178 | 0.997084 | 0.0286% | 0.0102% |
| pose インデックス（補間なし） | 0.997046 | 0.996822 | 0.0310% | 0.0101% |

劣化の原因は**帯の上下で別物**だった。切り分けは「ポリライン端で `s` をクランプせず、
端セグメントの無限直線に外挿する」実験版を作って比較した:

| 領域 | 原因 | 外挿版にすると |
|---|---|---|
| `eps < 0.3` | **窓の入口を補間する相手の pose が端でクランプされ `s` が 0 に張り付く**。run1 では 9 区間中 **4 区間**（sf_008/009/010/011）で発生していて、補間の重みが壊れる | eps=0.1 の SE が 0.0100% → **0.0082%** に改善。eps=0.5 でも 0.0072% → 0.0070% |
| `eps > 1.0` | **区間の端の実道路を落とすので、走行間で $\varepsilon_{map}$ が相殺しなくなる**。クランプとは無関係 | eps ≥ 0.75 では**外挿版と現行が完全に同値**（0.0072/0.0081/0.0131/0.0134/0.0102%）。つまりこちらはクランプの話ではない |

**「境界の定義を凍結する」（未決事項 #3）は書類上の約束ではなく、精度を保つ条件そのもの。**
`meta.aggregation.boundary_eps_m` が `config_fingerprint` の fatal 材料であることが
ここで初めて実質的な意味を持った。

付随して分かったこと 2 つ:

- **ルート平均そのものは境界定義で 0.0194% 動く**（0.997038〜0.997232）。差分判定
  （$\bar{x}_{cur} - \hat{x}_{base}$）では消えるが、**`x̂_base` と同じ境界定義であることが前提**。
  キャリブレーション走行と運用走行で定義が違えば、その 0.02% が丸ごと $\Delta$ に化ける
- **個々の区間は設計の想定よりさらに敏感**。設計は「sf_008 で −0.0004% ↔ +0.0596%」と
  書いていたが、境界を振ると **sf_011 が +0.019% ↔ −0.100%（幅 0.14%）** 動く

> ⚠️ **N=2 での測定であることに注意。** SE は 9 区間の差から作った統計量（自由度 8）なので
> 点推定の相対誤差は 25〜35% ある。「0.3〜1.0 m の帯」という幅は N≥5（S2-1）で引き直す。
> それまでは凍結値 0.5 m を動かさないこと。

## 設計から変えた点 4 つ

### 1. `sfagg/observable.py` は **何もゲートしない**

設計の passes.csv は「QC（ハードゲート）」という列分類を持っているが、実装では
**落とす判断を一切入れなかった**。`found=False` は「観測量が作れなかった」だけを意味する。

理由は 2 つ。① 走行採否（P2）は Stage 2 の仕事で、両方に閾値があると食い違う
② ゲートを観測量側に置くと、出てくる統計が「落ちなかったもの」の統計になり、
**棄却率そのものが監視できなくなる**（設計 §レポート 2「捨てた走行を必ず表示する」が
成立しない）。

同じ理由で `compute_run()` は **通過が取れなかった区間も行として返す**。
これが無いと「取れた区間だけ使う」への退行（V7 が構造的に禁じているもの）を
Stage 2 が検出できない。

### 2. passes.csv に V5 の常設検出器を 2 列足した

設計の列に加えて `lat_range_core_m` / `lat_range_block_m` を出す。
`lat_range_m`（= qc 基準）だけだと、クランプ除去を将来外しても数字が
「それらしく」出てしまう。3 つ並べておけば **比が桁で違うこと自体が検出器**になる
（実測 run1: qc 0.100〜2.351 / core 0.106〜2.383 / block 0.883〜7.992 m）。

同じ趣旨で `a_long_p90_tick`（2 段目のビン平均を省いた版）も併記した。
実測（2 走行 18 パス）で `a_long_p90` 0.0237〜0.1301 に対し tick 版は 0.0943〜0.2321 と
**中央値 2.0 倍**膨らむ（設計本文の見積りは 1.8 倍）。2 段目を省いた実装への退行を、
出力そのものが毎回検出する形にしてある。

### 3. trace.csv に `pass_idx` と `qc` を足した

設計の列（`section_id` / `t_ns` / `src` / `x` / `y` / `z` / `heading_rad` / `pitch_rad` /
`s_along` / `lat_offset_signed` / `v_wheel` / `wz` / `ndt_long` / `ndt_lat` /
`environment_id`）に 2 列。`pass_idx` は周回走行で同じ区間を 2 回通ったときに行が混ざらない
ようにするため、`qc` は **trace から横位置 QC を作り直すたびに `clamp_trim` を推測せずに済む**
ようにするため（これが無いと V5 の再現性が落ちる）。

`heading_rad` / `pitch_rad` は **pose の quaternion 由来**にした（軌跡の差分ではない）。
勾配起因の方向差（A10 双方向対の 0.13〜0.17%）を bag なしで追えるようにするため。

実測の行数は設計の見積り（44k 行 / 約 2 MB）どおり:

| 走行 | pose | vel | imu | ndt | 合計 | gz サイズ |
|---|---|---|---|---|---|---|
| run1 | 1,366 | 13,662 | 26,163 | 1,366 | **42,557** | **0.59 MB** |
| run2 | 1,353 | 13,526 | 25,166 | 1,353 | **41,398** | **0.58 MB** |

### 4. `tool_version` は git sha ではなくソースの内容ハッシュ

設計は `tool_version`(git sha) としているが、`speed_scale_place_dependency/` は
**git 管理外**（実装 #2 が回帰テストを凍結コピー方式にしたのと同じ理由）。
`sf_extract_run.py` + `sfagg/*.py` 6 ファイルの内容 sha256 を一次の版とし、
ファイル別の短縮 sha も併記する。git 管理下に入れば `git_sha` も埋まる。

## 実 bag での実測（Stage 1、run1）

```
record_replay_20260902_161231_for_SF_evaluation: pose 22,641 / vel 227,846 / imu 440,364 / ndt 22,751
  V5b: 記録トピックと 22,641 サンプル比較 / 不一致 0  (100.000% 一致)

      id      w     D_arc   D_wheel      x_hat    a-c%     被覆  env0  v_min   wzmax   lat幅 ndt|max| resid_mm
  sf_001 0.1610   214.015   214.569   0.997420  0.0056  1.000  True   9.44  0.0183  0.309    0.077     30.5
  sf_003 0.1573   209.015   209.580   0.997304  0.0063  1.000  True   9.13  0.0115  0.425    0.130     44.2
  sf_004 0.1386   184.200   184.629   0.997679  0.0039  1.000  True   9.64  0.0115  2.351    0.130     54.5
  sf_006 0.1049   139.037   139.558   0.996267  0.0269  1.000  True   9.24  0.0144  0.304    0.144     39.4
  sf_008 0.1011   134.079   134.533   0.996626  0.0230  1.000  True   9.03  0.0129  0.214    0.129     42.4
  sf_009 0.0861   114.113   114.451   0.997047  0.0059  1.000  True   9.57  0.0126  0.254    0.117     35.2
  sf_010 0.0861   114.220   114.492   0.997623  0.0046  1.000  True   9.70  0.0115  0.486    0.119     39.9
  sf_011 0.0824   109.021   109.363   0.996872  0.0037  1.000  True   9.64  0.0144  0.100    0.165     54.6
  sf_012 0.0824   109.006   109.465   0.995812  0.0061  1.000  True   9.75  0.0091  0.254    0.105     24.2
```

設計 §「区間パス単位の QC」の実測レンジをすべて再現した（`wz_abs_p99` 0.0071〜0.0154 /
`wz_abs_max` ≤0.0183 / ノードのゲート 0.0105 超過率 0.0〜4.7% / `arc − chord` 0.0027〜0.0269% /
NDT 縦補正 \|max\| 0.077〜0.165 で sf_011 run1 が 0.165、`ndt_step_resid_std_mm` 19.3〜54.6）。

**1 点だけ設計の表が間違っていた**: 「窓内最低速度 9.03〜9.75 m/s」は **run1 だけ**のレンジで、
run2 は sf_011 / sf_012 が 10.03〜10.04 m/s ある（プロトタイプでも同値）。
2 走行合わせたレンジは **9.03〜10.04 m/s**。ノードの `min_velocity` 6.0 に対しては
どちらにせよ十分上。

## 欠損への頑健性（V8 の下見。本番は #12）

合成 bag で Stage 1 の劣化経路を通した:

| 状況 | Stage 1 の挙動 |
|---|---|
| `ndt` が無い | **落ちない**。`missing_required: ["ndt"]` と `ndt_present: False` を残し、passes.csv も meta.json も書いて exit 1。Stage 2 が理由つきで P2 棄却できる（V8③ の前提） |
| `environment_id` が無い | LL2 判定だけで進み、`v5b.reason` に「比較しない」と残す（V8⑤） |
| 地図が無い | `env_all_zero` を全区間 False にし、`meta.environment.error` に理由を残す。**黙って True にしない** |
| 地図が `sections.yaml` の `map_sha256` と違う | **exit 2 で中断**。違う地図で env を判定すると x̂ は変わらないのに `env_all_zero` だけ化ける |
| pose が無い | 全区間 `found=False` / `reason="no_pose"` の passes.csv を書いて exit 1 |

`sf_extract_run.py` の exit コードは「抽出できたか」だけを表す。**走行採否ではない。**

## 実装中に分かったこと：窓の端の時刻が 256 ns 単位に量子化されている

合成データ（既知 SF を注入した等速直線）で x̂ を回収すると、**1.3e-8 の相対誤差が残る**。
原因は `sfagg.sections::_window_from_block()` の `cross()` が補間時刻を
**float64 の絶対 ns** で返していること。1.7e18 ns は float64 の仮数 53 bit を超えるので
分解能が 256 ns に落ちる — 実装 #1 が bagio で潰したのと同じ事象が、窓の端だけに残っていた。

| 量 | 値 |
|---|---|
| 窓長の理論値 | 19.900000000 s |
| 実装の窓長 | 19.900000256 s |
| x̂ への影響 | 1.3e-8（= **0.0000013%**） |

**目標 0.02% の 4 桁下なので実害は無く、V1 の 6 桁も動かない。** 直すと
`test_sfagg_sections.py [7]`（実装 #0 の凍結コピーとのビット一致）が落ちるので、
**#3 では直さない**。自己テストのほうを「誤差が 256 ns 量子化で説明できる範囲か」を
測る形にして、境界として押さえてある。

## 成果物

| 種別 | パス | 行数 |
|---|---|---|
| 観測量モジュール | `sfagg/observable.py` | 654 |
| Stage 1 | `sf_extract_run.py` | 387 |
| 自己テスト（合成、58 チェック） | `test_sfagg_observable.py` | 404 |
| 実 bag 検証（V1/V2/V3/V5/V5c、23 チェック） | `test_sfagg_observable_real.py` | 371 |

```bash
python3 -m sfagg.observable <sections.yaml> --bag <bag>   # 疎通確認
python3 test_sfagg_observable.py                          # 自己テスト 58 件
python3 test_sfagg_observable_real.py --sections ... --bag run1=... --bag run2=...
```

`sf_extract_run.py` は **1 走行 5.5 秒**（bag 571 MiB。うち bag の読み出しが 3.7 秒〈実装 #1〉、
sha256 は 0.3 秒で `--no-sha256` にしても 5.2 秒にしかならない）。設計の運用手順どおり、
これを走らせた時点で bag を捨ててよい。

## API（#4 以降が使うもの）

```python
from sfagg import observable as sfobs

sig = sfobs.RunSignals.from_run(run, env_id, allowed_environment_ids=(0,))
obs = sfobs.compute_run(ss, sig, params, run_id=..., all_passes=False)   # 区間ごとに 1 行
o = obs[0]
o.found, o.reason, o.weight, o["x_hat_arc"], o["lat_range_m"], o.row()   # row() -> passes.csv
o.window                                        # sfsec.PassWindow（窓を切り直す材料）
sfobs.trace_rows(sec, o.window, sig)            # trace.csv.gz の行
sfobs.integrate_velocity(t_ns, v, t0, t1)       # 台形則。窓を跨いでいなければ None
sfobs.weighted_mean / weighted_se / n_eff_weights
sfobs.PASSES_COLUMNS, sfobs.TRACE_COLUMNS
```

## 残件（#3 由来）

| # | 内容 |
|---|---|
| 1 | **V3 の「平坦な帯 0.3〜1.0 m」は N=2 の測定。** SE の自由度は 8 で点推定の相対誤差が 25〜35% あるので、N≥5（S2-1）で引き直す。それまで `boundary_eps_m` 0.5 を動かさない |
| 2 | **ポリライン端の `s` をクランプせず外挿する案を保留した。** `eps < 0.3` の劣化は消えるが（0.0100% → 0.0082%）、凍結値 0.5 m でも x̂ が 1e-5 動く（0.997044 → 0.997041）ので **V1 の期待値を打ち直すことになる**。採るなら #4 以降で、台帳に区切りを入れてから |
| 3 | **窓端の 256 ns 量子化（上記）。** 実害は無いが、`sfagg.sections::cross()` を int64 相対で計算すれば消える。直すと実装 #0 とのビット一致テストが落ちるので、幾何を触る別の機会にまとめる |
| ~~4~~ | ~~**`config_fingerprint` は `null` のまま。**~~ → **✅解消（実装 #7）**。meta.json に `config_fingerprint`（fatal digest）と `config`（材料・issue の全体）が入る。区分は「実装 #7 の結果」の 3 バケツ表 |
| ~~5~~ | ~~**`reason_histogram` / `accept_rate` / `observed_gates` / `ticks_csv` も `null`。** debug_info パーサ（#5）待ち~~ → **✅解消（実装 #5）**。4 項目とも埋まり、収まらない診断量は `meta.debug_info` に入れた |
| 6 | **`--all-passes` を実 bag で使っていない。** 実装 #2 が「38 分の実走行で偽の分割は起きていない」と確認済みなので、区間あたり 1 通過の経路しか通っていない。周回走行を録ったら要確認 |

---

# 実装 #4 の結果（2026-09-04）

## 結論：V4 全項目合格。未決事項 1b（車線変更の棄却閾値）が解消した

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

# 自己テスト（ROS も実 bag も不要。75 チェック）
python3 test_sfagg_pathqc.py

# V4（実 bag 2 走行 + 合成注入。22 チェック、9 秒）
python3 test_sfagg_pathqc_real.py --sections $S \
    --bag run1=<...>/record_replay_20260902_161231_0.db3 \
    --bag run2=<...>/record_replay_20260902_172304_0.db3 \
    --runs runs/          # sf_extract_run.py の出力があれば trace 経由の一致も見る

# 疎通確認（bag は要らない。trace.csv と passes.csv だけで走る）
python3 -m sfagg.pathqc $S --trace runs/run1.trace.csv.gz --trace runs/run2.trace.csv.gz \
                           --passes runs/run1.passes.csv --passes runs/run2.passes.csv
```

| V4 の判定基準 | 設計の実測 | 実装 #4 |
|---|---|---|
| 区間内 \|ω_z\| p99 | 0.0071〜0.0154 rad/s | **0.0071〜0.0154** |
| 区間内 \|ω_z\| max | ≤ 0.0183 rad/s | **0.0091〜0.0183** |
| ノードゲート 0.0105 の超過率 | 0.0〜4.8% | **0.0〜4.7%** |
| 区間内の横位置レンジ（sf_004 以外） | 0.10〜0.49 m | **0.100〜0.486 m** |
| 同（sf_004） | 2.07〜2.35 m | **2.071〜2.351 m** |
| 走行間の同一 s での横位置差 | 0.04〜0.23 m | **0.039〜0.233 m** |
| 合成車線変更（3.5 m / 4 s）の棄却 | `wz_abs_max` > 0.05 と `lat_range_m` > 3.0 の両方 | **9 区間すべてで両方** |

## 閾値には偽陽性・偽陰性の両側に余裕がある

未決事項 1b が求めていたのは「実測 2 走行に車線変更が無いので、閾値が**きつすぎないか**も
**ゆるすぎないか**も分からない」の解消。両側を実測で埋めた:

| | 実測（素の 2 走行） | 閾値 | 注入後（9 区間） |
|---|---|---|---|
| `wz_abs_max` [rad/s] | 0.0091〜**0.0183** | 0.05 | **0.1254〜0.1440** |
| `lat_range_m` [m] | 0.100〜**2.351** | 3.0 | **3.481〜5.851** |

**実測は閾値の 1/2 以下、注入後は閾値の 1.2〜2.9 倍**で、間に 1 桁近い空きがある。
`max_wz` を 0.05 に置いた設計の判断（ノードの 0.0105 ではない）も、実測の 4.7% 超過が
そのままでは全区間を落とすことを再現して裏づけた。**暫定採用でよい。**

注入後の x̂ は **+0.069〜+0.220%** 動く（弧長が伸びるため）。ベースライン差の実測 +0.10% と
同じ桁なので、**この走行を丸ごと落とすゲートが無いと判定が壊れる**ことの直接の確認になる。

区間別（run1、区間の通過の中央に注入）:

| 区間 | wz 素 | wz 注入 | lat 素 | lat 注入 | x̂ 素 | x̂ 注入 |
|---|---|---|---|---|---|---|
| sf_001 | 0.0183 | 0.1371 | 0.309 | 3.520 | 0.997420 | 0.998114 |
| sf_003 | 0.0115 | 0.1288 | 0.425 | 3.605 | 0.997304 | 0.998538 |
| sf_004 | 0.0115 | 0.1321 | 2.351 | 5.851 | 0.997679 | 0.999080 |
| sf_006 | 0.0144 | 0.1440 | 0.304 | 3.654 | 0.996267 | 0.997974 |
| sf_008 | 0.0129 | 0.1336 | 0.214 | 3.714 | 0.996626 | 0.998582 |
| sf_009 | 0.0126 | 0.1396 | 0.254 | 3.481 | 0.997047 | 0.999068 |
| sf_010 | 0.0115 | 0.1355 | 0.486 | 3.986 | 0.997623 | 0.999828 |
| sf_011 | 0.0144 | 0.1346 | 0.100 | 3.554 | 0.996872 | 0.998971 |
| sf_012 | 0.0091 | 0.1254 | 0.254 | 3.659 | 0.995812 | 0.997616 |

## V4b を足した：区間内 QC と走行間比較は別の仕事をしている

設計の V4 は「車線変更を注入したら落ちること」までしか書いていないが、**車線変更は
普通そのまま戻らない**。走行開始時（最初の区間に入る 568 s 前）に注入して 3.5 m ずれたまま
平行に走らせると:

| | 結果 |
|---|---|
| 区間内 QC（`wz_abs_max` / `lat_range_m`） | **9 区間すべて素通り**（不合格 0/9） |
| 走行間比較（同一 s での横位置差） | **9 区間すべてで警告**、符号つき平均 3.500〜3.501 m |

区間の中で車線を変えなければ `lat_range_m` は小さいままで、ω_z も変わらない。
**片方だけ実装すると「車線を変えたまま走り続けた走行」を落とせない。**
符号つき平均（`mean_signed_m`）を併記しているのはここで効く — 蛇行なら符号が混ざって
0 に寄り、車線違いなら符号が揃って車線幅そのものになる。V4b はこの退行の検出器。

## 設計から変えた点 3 つ

### 1. `sfagg/pathqc.py` を新設した（設計の全体構成には無いモジュール）

設計は経路同一性を「Stage 3 で評価」とだけ書いていて、置き場所を決めていなかった。
実際には ①区間内の ω_z / 横位置は Stage 1 の passes.csv、②走行間比較は Stage 3 の
trace.csv、③閾値の妥当性は合成注入、と**3 つのステージにまたがる**ので、
ステージではなく関心でまとめた 1 モジュールにした。`observable.py` が観測量だけを見る層、
`sections.py` が幾何だけを見る層であるのと同じ切り方。

`path_gates()`（P2 のうち `max_wz` / `max_lat_range_m` の 2 本）もここに置いた。
閾値の根拠（合成注入で検出できること）が同じファイルにあるほうが読める。
P2 の残り（coverage / contiguous / env / ndt / v_min）は #6 の担当のまま。

### 2. 横位置プロファイルの格子を 5 m → **1 m** にした

走行間比較の格子は最初 5 m にしていたが、実 bag で刻みを振ると平均 \|横位置差\| の最大
（sf_011）が動く:

| 刻み [m] | 0.10 | 0.25 | 0.50 | **1.0** | 1.5 | 2.0 | 5.0 | 10 | 20 |
|---|---|---|---|---|---|---|---|---|---|
| 最大 \|差\| [m] | 0.2335 | 0.2335 | 0.2333 | **0.2331** | 0.2338 | 0.2324 | 0.2351 | 0.2398 | 0.2424 |

**平坦なのは 0.1〜1.0 m** で、そこを出ると「格子がどこに当たるか」に平均が左右されて
1.0 m 比で +4% 動く。pose の間隔（10 Hz × 9.5 m/s ≒ 0.95 m）に合わせた 1 m を既定にした
（それより細かくしても pose 間の補間が増えるだけ）。設計 V4 の実測値 0.04〜0.23 m は
この平坦な帯の値で、5 m のままだと 0.235 になって基準の外に出る。

> V3 の `boundary_eps_m` と同じ構図（平坦な帯があり、その外で劣化する）だが、
> **こちらは x̂ に一切影響しない** — 格子は QC 専用で観測量には入らないので、
> `meta.aggregation` の凍結ブロックではなく `PathQcParams` 側に置いてある。

### 3. 合成車線変更を 3 次 smoothstep から **5 次**（6u⁵−15u⁴+10u³）にした

3 次（3u²−2u³）は 2 階微分が両端で 6·W/T² から 0 に飛ぶので、**注入した ω_z が
車線変更の開始した瞬間に階段になり、しかもそこが最大値になる** — まだ直進している時刻に
最大の角速度が立つ、という物理的にありえない波形で検出器を試すことになる。
5 次なら両端で 1 階も 2 階も 0 で、極値は解析的に決まる:

```
max|ḋ| = 1.875·W/T          (u = 1/2)              → 3.5 m / 4 s で 1.641 m/s
max|d̈| = (10/√3)·W/T²       (u = (1 ± 1/√3)/2)     → 同 1.263 m/s²
max|ω_z| ≒ (10/√3)·W/T²/v_ref                       → v_ref 10 m/s で 0.126 rad/s
```

実 bag への注入で 0.1254〜0.1440 rad/s（区間ごとの v_ref の違いぶん）が出ており、
解析値と 2% 以内で一致する。自己テストがこの解析式との一致を毎回見る。

> ψ / ψ̇ を実測車輪速の微分ではなく**参照速度 v_ref の解析式**で作っているのも意図的。
> 車輪速の量子化 0.0102 m/s を 200 Hz で微分すると 0.026 rad/s の見かけの ω_z になり、
> 閾値 0.05 の半分を占めてしまう。検出器の試験にノイズを持ち込まない。

## Stage 1 と Stage 3 が同じ値を出すことの確認

同じプロファイルを ①`PassWindow` から直接（Stage 1、bag がある）と
②`trace.csv.gz` から（Stage 3、bag は無い）作って突き合わせた:

| 走行 | 区間 | 最大差 |
|---|---|---|
| run1 | 9 | **4.9e-13 m** |
| run2 | 9 | **4.9e-13 m** |

設計の「Stage 1 を走らせた時点で bag を捨ててよい」が、経路 QC についても成立している。
`trace.csv` の `qc` 列（クランプ試料を外したか）を実装 #3 が持たせておいたのが効いていて、
これが無いと Stage 3 側で `clamp_trim_m` を推測することになり一致しない。

## 既存ファイルへの変更 1 点

`sf_extract_run.py` — 経路ゲートの判定と ω_z / 横位置の分布を `meta.json` の
`path_qc` ブロックに残し、ゲートに落ちた区間を stderr に出す（**棄却はしない**。
Stage 1 の約束どおり判定は Stage 2）。`--profile-step` を追加。

**`passes.csv` と `trace.csv.gz` は変更前とバイト一致**を確認済み（sha256 一致）。
`meta.json` は `path_qc` が増え、`tool_version.source_sha256` が `sfagg/pathqc.py` を
含むぶん動く（意図どおり）。

## 成果物

| 種別 | パス | 行数 |
|---|---|---|
| 経路 QC モジュール | `sfagg/pathqc.py` | 684 |
| 自己テスト（合成、75 チェック） | `test_sfagg_pathqc.py` | 448 |
| 実 bag 検証（V4 / V4b、22 チェック） | `test_sfagg_pathqc_real.py` | 314 |

V4 は実 bag 2 走行 + 注入 10 本で **9 秒**。

## API（#6 / #9 以降が使うもの）

```python
from sfagg import pathqc as sfpq

# ① ω_z / 横位置の分布（passes.csv の列を束ねるだけ。判定はしない）
sfpq.qc_distribution(obs_list)                  # -> {列: {n,min,p50,p90,max}}

# ② P2 のうち経路同一性の 2 本（#6 が残り 5 本と AND を取る）
g = sfpq.path_gates(o, agg_params)              # -> GateResult(passed, failed, ...)
sfpq.path_gates_run(obs_list, agg_params)

# ③ 横位置プロファイルと走行間比較（#9 / #11）
prof = sfpq.profile_from_window(sec, o.window, run_id)      # Stage 1（bag がある）
profs = sfpq.profiles_from_trace(path, ss, run_id)          # Stage 3（bag は要らない）
sfpq.profiles_from_run(ss, obs_list, run_id)
d = sfpq.compare_profiles(a, b)                 # -> ProfileDiff(mean_abs_m, mean_signed_m, ...)
sfpq.pairwise_diffs(profs)                      # 区間ごとに全走行の総当たり
sfpq.route_identity(profs)                      # -> {verdict: ok|warn|no_pairs, worst, per_section}

# ④ 合成注入（閾値の妥当性を確かめる側。運用では使わない）
sig2 = sfpq.inject_lane_change(sig, t_start_ns, width_m=3.5, duration_s=4.0,
                               return_to_lane=False)
sfpq.PathQcParams(grid_step_m=1.0, warn_lat_diff_m=0.5, min_overlap_frac=0.5)
```

`route_identity()` は **棄却しない**（`verdict` は `ok` / `warn` / `no_pairs`）。
経路が違う走行が混ざっていることを人に知らせるのが目的で、どれを外すかは人の判断
——設計 §レポート「人間が判断するのは 4 つ」の 4 番目にあたる。

## 残件（#4 由来）

| # | 内容 |
|---|---|
| 1 | **走行間比較の判定は依然 N=2 の 9 ペアだけ。** 0.5 m という閾値そのものは実測分布から決めたものではない（実測 0.039〜0.233 m の 2 倍強に置いただけ）。未決事項 1c のとおり N≥5 で引き直す |
| 2 | **`min_overlap_frac` 0.5 に実測の根拠が無い。** 実 bag では全ペアが重なり 100% なので効いていない。区間を途中で外れた走行が出てから決める（V8① と同じ材料） |
| 3 | **注入は「区間の中央」と「走行開始時」の 2 通りしか試していない。** 区間の境界をまたぐ車線変更（窓の端で切れる）は未確認。`--all-passes` の周回走行（#3 残件 6）と同じく、実走行が録れてから |
| 4 | **`dheading_p95` を分布に出しているだけでゲートにしていない。** 実測 0.0099〜0.0234 rad と小さく、車線変更でも `wz_abs_max` のほうが先に立つので当面は不要。分布は毎走行残る |
| ~~5~~ | ~~**`path_qc` を `config_fingerprint` に入れていない。**~~ → **✅解消（実装 #7）**。**warn 側に入れた**（`path_qc_params`）。x̂ を 1 ビットも動かさないので fatal ではないが、`grid_step_m` が走行間比較の値を動かすので記録は残す |

---

# 実装 #5 の結果（2026-09-04）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/debug_info.py`（919 行）。
自己テスト `test_sfagg_debug_info.py`（合成文字列のみ、ROS も実 bag も不要、93 チェック）と、
実 bag 2 走行の検証 `test_sfagg_debug_info_real.py`（R1〜R8、30 チェック、3 秒）付き。
Stage 1（`sf_extract_run.py`）に組み込み、`meta.json` の 4 項目と `ticks.csv.gz` を埋めた。

## 結論：パーサは実データを取りこぼさない。**そして棄却理由の読み方が 1 つ変わった**

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
Y=~/autoware/src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/config/speed_scale_estimator.yaml
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

python3 test_sfagg_debug_info.py                              # 自己テスト 93 件
python3 test_sfagg_debug_info_real.py \
    --bag run1=<...>/record_replay_20260902_161231_0.db3 \
    --bag run2=<...>/record_replay_20260902_172304_0.db3 \
    --node-params $Y --sections $S --runs runs/               # R1〜R8、30 件、3 秒

python3 -m sfagg.debug_info --bag <bag> --node-params $Y      # 疎通確認（要約 1 画面）
python3 -m sfagg.debug_info --ticks runs/<id>.ticks.csv.gz    # bag なしで読み直す
```

| 検証 | 内容 | 結果 |
|---|---|---|
| **R1** | 実 bag の debug_info が `Unknown` にならない | **2 走行 16,187 ティックで 0 件**（8 種の理由を全部読めた） |
| **R2** | ティック数 = トピックのメッセージ数 | 7,597 / 7,597・8,590 / 8,590 |
| **R3** | 実測抽出した閾値 vs ノードの yaml | **mismatch 0 件**（観測できたのは 5 / 7） |
| **R4** | `TimeDifferenceTooLarge` の cascade | **100.0%**（2,647 / 2,647・2,943 / 2,943） |
| **R5** | タイマ間隔 = `update_interval` | 0.300000788 / 0.299997662 s、**ティック落ち 0** |
| **R6** | ticks.csv の書き→読みで summary 一致 | 12 項目すべて一致（0.28 / 0.35 MB） |
| **R7** | ノードが棄却した env_id と許可集合 | 採択 [0] / 棄却 [1]、矛盾なし |
| **R8** | **V6 の下見**（一致は要求しない） | 区間弧長比との差 run1 −0.173〜+0.053% / run2 −0.059〜+0.041% |

## 分かったこと：`TimeDifferenceTooLarge` は他の棄却の二次的な結果でしかない

**実 bag 2 走行で、TDL の 100.0% が「直前のティックが非採択」だった。**

`previous_pose_` が更新されるのは **採択時と TDL 時だけ**
（`speed_scale_estimator.cpp:164,341`）。だから 1 回でも他の理由で棄却されると、
次のティックでは pose 間隔が `update_interval` 分だけ伸びて `max_pose_lag` 0.5 を超え、
**必ず TDL になる**。実測の `time_diff` は 0.5〜0.9 s の範囲に **0.1 s 刻み**
（= pose の 10 Hz の量子化）でしか出ず、最多は **0.6 s = `update_interval` 2 ティック分**
（run1 1,671 / 2,647 件、run2 2,924 / 2,943 件）。「pose が飛んだ」のではなく
「ティックを 2 回分待った」の形になっている。

| 走行 | ティック | 採択 | TDL | TDL の割合 | うち cascade |
|---|---|---|---|---|---|
| run1 | 7,597 | 1,973 (25.97%) | 2,647 | 34.8% | **100.0%** |
| run2 | 8,590 | 2,689 (31.30%) | 2,943 | 34.3% | **100.0%** |

これを独立な原因として読むと「**pose が 0.6 秒飛んでいる**」という誤診に直結する
（実際の pose は健全な 10 Hz で、`pose_gap_max_s` にも異常は出ていない）。
§7.4 B-2/B-3 の異常検知は棄却理由ヒストグラムの推移を見る設計なので、
ここを取り違えると「記録系の異常」を探し始めることになる。

対策として `cascaded` 列を ticks.csv に常設し、`meta.debug_info.cascade` と
Stage 1 の標準出力にも出す。**レポート（#11）では TDL を独立な理由として並べず、
「他の棄却の随伴」として括る**こと。

実質的な棄却理由の内訳は TDL を除いた側で読む:

| 理由 | run1 | run2 |
|---|---|---|
| Accepted | 1,973 (25.97%) | 2,689 (31.30%) |
| AngularVelocityTooHigh | 1,270 (16.7%) | 1,271 (14.8%) |
| VelocityTooLow | 1,234 (16.2%) | 1,273 (14.8%) |
| NdtCorrectionTooLarge | 441 (5.8%) | 382 (4.5%) |
| DegenerateEnvironment | 20 (0.26%) | 24 (0.28%) |
| PoseEmpty | 11 | 7 |
| WaitingForNextPose | 1 | 1 |

## ゲート閾値は 7 つのうち 5 つが実測できた。**丸めを織り込まないと毎回誤報する**

| ノードのパラメータ | 実測（`{:.3f}`） | yaml | 突合 |
|---|---|---|---|
| `max_pose_lag` | 0.500 | 0.5 | ok |
| `max_angular_velocity` | **0.011** | **0.0105** | **ok（丸め）** |
| `min_speed` | 6.000 | 6.0 | ok |
| `max_ndt_longitudinal_correction` | 0.150 | 0.15 | ok |
| `max_ndt_lateral_correction` | 0.250 | 0.25 | ok |
| `max_stamp_lag` | — | 0.2 | unobserved |
| `max_speed` | — | 17.0 | unobserved |

棄却文字列の数値は `{:.3f}` なので **`max_angular_velocity` は 0.0105 が 0.011 と出る**。
素の `!=` で比べると毎走行「ノードの構成が変わった」と誤報するので、突合は
`compare_gates()`（丸め幅 5e-4 を許容）を通す。この誤報は
`max_ndt_lateral_correction` の 0.15→0.25 ドリフト事故（設計 §構成の同一性チェック）
と同じ種類の見落としを、**逆向きに**引き起こすところだった。

未観測の 2 つ（`max_stamp_lag` / `max_speed`）は **その棄却が 1 度も起きなかっただけ**で
異常ではない。`compare_gates` の `status` を `unobserved` と `mismatch` で分けてあるので、
#7 は「未観測を fatal にしない」判断ができる。

`max_stamp_lag` は 4 つの理由（velocity report / IMU / NDT / env id のタイムスタンプ）
から観測できるので、**食い違ったら運行中の書き換えを疑う材料**として
`gate_conflicts` に残す（実 bag では食い違い 0 件）。

## 設計から変えた点 5 つ

### 1. ticks.csv に `run_id` / `t_recv_ns` / `cascaded` を足した（設計の列 + 3）

- `run_id` — Stage 3 が複数走行の ticks を連結する（passes.csv と同じ理由）
- `t_recv_ns` — ティックの stamp はノードの `now()` なので、記録時刻との差が開いたら
  「ノードは回っていたが記録が落ちていた」と分かる（実測の記録遅れ max 10.7 / 14.9 ms）
- `cascaded` — 上記。無いと読む側が毎回導出し直すことになる

`ctx_*` は設計どおり棄却文字列から抽出した 13 列。**Updated 側の
`ndt_long` / `ndt_lat` / `environment_id` と `ctx_*` を同じ列に混ぜていない** —
前者は fmt の `{}`（丸めなし）、後者は `{:.3f}` で、混ぜると精度の違う値が
1 列に同居する。

### 2. ticks.csv だけ **12 桁丸めをしない**

passes.csv / trace.csv の `_fmt_cell` は 12 桁に丸めて `1e-17` のゴミを消しているが、
ticks.csv の数値は**こちらが計算したものではなく `debug_info` の文字列から読んだ値
そのまま**なので、丸めるべき float 演算の残差が存在しない。そして ticks.csv は
一次資料として無期限保持し bag は捨てる（§保持ポリシー）ので、ここで桁を落とすと
**ノードの KF 軌跡を後から再現できなくなる**。`repr` は最短往復表現なので、
書き→読みでビット一致する（R6 が全列で確認）。

### 3. `meta.json` に `debug_info` ブロックを足した（設計の 4 項目に収まらない分）

設計 §出力 4 は `reason_histogram` / `accept_rate` / `observed_gates` / `ticks_csv` の
4 項目。実装ではそれを埋めたうえで、収まらない診断量を `meta.debug_info` に入れた:

`gate_conflicts` / `reason_templates` / `unknown` / `tick_timing` / `cascade` /
`environment_ids` / `flags_implied` / `kf_trend` / `ndt_stability_no_sample` / `warnings`

`reason_templates` は **棄却文字列から数値を抜いた雛形**（例
`"Angular velocity is too high (IMU), angular velocity: {}, max angular velocity: {}"`）。
生の文言は実測値が混ざるので毎走行変わるが、雛形は変わらない。
**ノードの文言が変わったことを検知する fingerprint 材料**として #7 が使える。
実際、`VelocityReportTimestampMismatch` は上流で文言が変わっており
（旧「Velocity report timestamp mismatch」→ 現「Velocity report does not cover the
pose interval」）、パーサは両方を同じ理由名に落として雛形で区別する。

### 4. ノードの 2 つの有効化フラグを推定する（`flags_implied`）

`enable_ndt_stability_check: false` だと NDT 補正が **常に厳密に 0.0** で publish される
（`speed_scale_estimator.cpp:259-260` の初期値がそのまま出る）。実データの補正が
厳密に 0 になることは無いので、これは確実に判別できる。

`enable_degenerate_environment_check` は false でも `environment_id` が 0 で出るだけで、
「常に通常環境を走った」場合と区別できない。**証拠があるときだけ `True`、無ければ
`None`（不明）を返し、`False` と断定しない。** ここを `False` と書くと
「実機は env を見ていない」という誤った申し送りになる。

これが要る理由は、オフラインの `env_all_zero` ハードゲート（LL2 判定）が
**ノードが実際に env を見ていたかとは独立**だから。ノードが env チェックを切って
走った bag は、オフライン集計は成立するが「ノードの棄却記録」の意味が変わる。

### 5. `NdtStabilityUnavailable` の context 空を閾値として拾わない

「窓に NDT 補正が 1 件も無い」ときも同じ理由名で出るが、そのとき context は既定値の
ままなので文言が `stamp_diff: 0.000, threshold: 0.000` になる
（`speed_scale_estimator.cpp:270` が context 無しで返す）。これを閾値の実測値として
拾うと **`max_stamp_lag = 0` と誤報する**。0/0 の組を除外し、件数だけ
`ndt_stability_no_sample` に別途数える（「あるが遠い」＝記録の時刻ずれ と
「1 件も無い」＝記録の欠落 は原因が別）。

## V6 の下見（本番は #12）

区間の窓 `[t_entry, t_exit]` に入る**採択ティック**から従来方式（Σv_pose / Σv_wheel）で
比を作り、区間弧長比と比べた:

| 区間 | run1 x̂_arc | ティック | 差% | run2 x̂_arc | ティック | 差% |
|---|---|---|---|---|---|---|
| sf_001 | 0.997420 | 75 / 72 | −0.0578 | 0.997149 | 76 / 76 | −0.0097 |
| sf_003 | 0.997304 | 72 / 72 | +0.0530 | 0.997171 | 70 / 66 | +0.0034 |
| sf_004 | 0.997679 | 63 / 63 | −0.0310 | 0.997238 | 60 / 56 | +0.0405 |
| sf_006 | 0.996267 | 48 / 46 | −0.0185 | 0.996301 | 49 / 49 | +0.0175 |
| sf_008 | 0.996626 | 47 / 47 | +0.0357 | 0.996030 | 47 / 47 | +0.0373 |
| sf_009 | 0.997047 | 39 / 39 | +0.0315 | 0.997019 | 40 / 40 | −0.0585 |
| sf_010 | 0.997623 | 39 / 39 | −0.0292 | 0.997170 | 38 / 38 | +0.0192 |
| sf_011 | 0.996872 | 36 / **33** | **−0.1727** | 0.996909 | 35 / 35 | +0.0251 |
| sf_012 | 0.995812 | 37 / 37 | +0.0252 | 0.995748 | 36 / 36 | +0.0209 |

差は **±0.06% にほぼ収まり、最悪が sf_011 run1 の −0.173%**。区間弧長比の加重SE が
0.0072% なので、ティック集計は **1〜2 桁粗い** — V6 が「一致は要求しない」のはこのため。

外れているのが sf_011 run1 だというのは筋が通っている。この区間・この走行は
`ndt_long_absmax` が **0.165 m でノードの閾値 0.15 を超えた 1 件**（設計 §区間パス単位の
QC / 未決事項 1）で、窓 36 ティック中 3 本が `NdtCorrectionTooLarge` で落ちている。
**「ノードのゲートが落とした分だけティック集計が偏る」というカバレッジバイアスが、
そのまま観測できている** — 本設計が観測量をノードのゲートから切り離した理由の実例。

R8 は 0.5% を上限にした緩いチェックしか入れていない（配線ミスの検出器）。
V6 の「差が説明できること」の本番は #12。

## 実装が触った既存ファイル 2 点（どちらもツール自身のファイル）

- `sf_extract_run.py` — `sfagg.debug_info` の呼び出し、`meta.json` の 4 項目、
  `ticks.csv.gz` の出力、`--no-ticks`、標準出力 2〜3 行を追加。
  `_TOOL_FILES` に `sfagg/debug_info.py` を足したので `tool_version.source_sha256` は動く（意図どおり）
- `sfagg/__init__.py` — `__all__` に `debug_info` / `observable` / `pathqc` を追加
  （#3 / #4 で追加し忘れていた分）

**`passes.csv` と `trace.csv.gz` は変更前と同一。** 実 bag 2 走行で
区間別 x̂ が V1 の期待値 **9 区間 × 2 走行の 18 件すべてと 1e-6 で一致**することを
確認した。Stage 1 の実行時間は `--no-ticks` 5.2 秒 ↔ ticks あり 5.3 秒
（どちらも `--no-sha256`。sha256 込みならどちらも 5.6 秒）で、
**7,597 ティックのパースと 0.28 MB の gzip 書き出しで +0.1 秒**。

## 成果物

| 種別 | パス | 行数 |
|---|---|---|
| debug_info パーサ | `sfagg/debug_info.py` | 919 |
| 自己テスト（合成、93 チェック） | `test_sfagg_debug_info.py` | 501 |
| 実 bag 検証（R1〜R8、30 チェック） | `test_sfagg_debug_info_real.py` | 295 |

ticks.csv.gz は **0.28 / 0.35 MB（37〜41 B/行）**。設計の見積り（1.7 MB / 38 分の bag →
7.6k 行）どおりで、trace.csv.gz（0.59 MB）と合わせて **約 0.9 MB / 走行**。
§保持ポリシーの「trace + ticks で約 2 MB」に収まっている。

## API（#6 / #7 / #9 / #11 以降が使うもの）

```python
from sfagg import debug_info as sfdbg

st = sfdbg.from_run(run, run_id=...)            # RunData から。debug_info が無ければ None
st = sfdbg.parse_stream(channel, run_id=...)    # bagio.Channel から
st = sfdbg.read_ticks_csv(path)                 # bag を捨てた後（Stage 2/3）

len(st), st.n_accepted, st.accept_rate
st.reason_histogram()                           # GATE_ORDER 順。最初に落ちたゲートの内訳
st.observed_gates()                             # {パラメータ名: 値 | None}
st.gate_conflicts()                             # 同じゲートに複数の閾値が出た件
st.tick_timing() / st.cascade() / st.kf_trend()
st.environment_ids() / st.flags_implied()
st.in_window(t_entry_ns, t_exit_ns)             # -> [Tick]  V6 のクロスチェック
st.summary()                                    # meta.json に入る形（JSON 化可能）

sfdbg.write_ticks_csv(path, st.ticks)           # 12 桁丸めをしない（KF 軌跡の再現用）
sfdbg.parse_debug_info(text)                    # 1 メッセージ -> {"reason": ..., ...}
sfdbg.reason_template(text)                     # 数値を抜いた雛形（文言変化の fingerprint）
sfdbg.node_params_from_yaml(path)               # speed_scale_estimator.yaml -> {パラメータ: 値}
sfdbg.compare_gates(observed, expected)         # {:.3f} 丸めを織り込んだ突合
sfdbg.TICKS_COLUMNS, sfdbg.NODE_REASONS, sfdbg.GATE_ORDER, sfdbg.GATE_SOURCES
```

`TickStream` は **何もゲートしない**。走行採否（P2）は Stage 2、構成変化の fatal / warn の
区分は #7 の判断で、ここは値と材料を作るだけ。`compare_gates()` も `status` を
`ok` / `mismatch` / `unobserved` / `unexpected` の 4 値で返すだけで、判定はしない。

## 残件（#5 由来）

| # | 内容 |
|---|---|
| 1 | **観測できたゲートは 5 / 7 だけ。** `max_stamp_lag` / `max_speed` は実 bag でその棄却が 1 度も起きていない。→ **実装 #7 で織り込んだ**（`observed_gates` は warn バケツ。あわせて `gates_unobserved` = 未観測ゲートの一覧を毎走行残し、warn issue としても名指しする）。**ただし限界そのものは残る** — 「一致した」ではなく「検証できていない」ことが記録されるだけで、検知にはならない。ノード側の構成変化は `reason_templates_sha256` と併用して見る |
| 2 | **`flags_implied.enable_degenerate_environment_check` は `False` を返せない。** 実 bag では `DegenerateEnvironment` が出ているので `True` と分かるが、degenerate area を通らない走行では常に不明になる。切ってある実機を検知するには `environment_adaptor` の起動有無を別に記録するしかない |
| 3 | **V6 / V8④ は #12 に残っている。** R8 は 0.5% の緩い上限しか見ておらず、差の内訳（窓ズレ・量子化・射影の寄与）を分解していない。`debug_info` を落とした bag で x̂ と P2 が変わらないことの確認（V8④）も #12 |
| 4 | **`ctx_*` 13 列のうち実 bag で埋まるのは 11 列。** `ctx_stamp_diff` / `ctx_stamp_diff_threshold` は 2 走行で 1 度も出ていない（対応する 4 つのタイムスタンプ棄却がどれも起きていないため。残件 1 と同じ理由）。列を削ると「出なかった」と「出せない」が区別できなくなるので残してあるが、#11 のレポートでは空列を出さないこと |
| 5 | **ティック時刻と区間窓の対応は半ティック（0.15 s ≒ 1.4 m）の粗さがある。** `in_window` は両端を含む単純な包含判定で、窓の端をまたぐティックの按分をしていない。V6 の差 ±0.06% のうちどれだけがこれかは #12 で分解する |

---

# 実装 #6 の結果（2026-09-08）

## 結論：走行代表値の層でも V1 の実測値がそのまま出る

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
S=~/autoware_map/odaiba_rinkai/1155-20240731082427587906/sf_measurement_sections.yaml

# ① Stage 1（要 ROS。#3 の成果物。各 9 秒）
sf_extract_run.py --bag <...>/record_replay_20260902_161231_0.db3 \
    --run-id 20260902_161231 --sections $S -o runs/
sf_extract_run.py --bag <...>/record_replay_20260902_172304_0.db3 \
    --run-id 20260902_172304 --sections $S -o runs/

# ② Stage 2（ROS 不要。2 走行で 0.1 秒）
sf_aggregate_run.py --sections $S --passes 'runs/*.passes.csv' -o runs/

# ③ 検証
python3 test_sfagg_aggregate.py                               # 合成 136 項目
python3 test_sfagg_aggregate_real.py --sections $S --runs runs/  # 実 2 走行
```

| 量 | 設計 §検証 の実測 | 実装 #6 |
|---|---|---|
| run1 の x̂_run | 0.997044 | **0.997044152** |
| run2 の x̂_run | 0.996818 | **0.996818244** |
| 区間別 x̂（2 走行 × 9 区間） | V1 の表 | **全 18 個が 1e-6 で一致** |
| 区間別の走行間差 | +0.0271 … −0.0037% | **全 9 個が 1e-4% で一致** |
| 走行間差 std（9 区間） | 0.0209〜0.0236% | **0.0236%** |
| 走行間差の加重SE（弧長） | 0.0072% | **0.0072%** |
| 走行間差の加重SE（弦長） | 0.0080% | **0.0080%** |
| 実効独立本数 (Σw)²/Σw² | 8.4 | **8.37** |
| V2: 弧長と弦長の SE 差 | < 0.002% | **0.0008%** |
| V2: `arc − chord` の走行間の動き | < 0.01% | **0.0008%**（+0.0093% → +0.0101%） |

実装 #0 が**区間採点側**で再現した 3 つの数字（ルート平均比・走行間差 std・加重SE）が、
**走行代表値という別の層**でも同じ値になった。両者は独立な実装（#0 は `rescore_sf_sections_arc.py`、
#6 は `sfagg.aggregate` + Stage 1 の passes.csv 経由）なので、これは単なる再実行ではない。

**P2 は実 2 走行ともに合格。** ゲートの余裕:

| ゲート | 2 走行の最悪値 | 閾値 | 比 |
|---|---|---|---|
| `coverage` | 1.0000 | 0.98 以上 | 1.02x |
| `v_min` | 9.027 | 6.0 以上 | 1.50x |
| `wz_abs_max` | 0.0183 | 0.05 以下 | 0.37x |
| `lat_range_m` | 2.351 | 3.0 以下 | **0.78x** |
| `pose_gap_max_s` | 0.100 | 0.5 以下 | 0.20x |
| `vel_gap_max_s` | 0.0262 | 0.2 以下 | 0.13x |
| `imu_gap_max_s` | 0.0250 | 0.2 以下 | 0.13x |

## 設計から変えた点 5 つ

### 1. `sfagg/aggregate.py` を新設した（設計の構成には Stage 2 用モジュールが無い）

設計は Stage 2 の中身を `sf_aggregate_run.py` に直接書く形になっていたが、
**#9 の判定と #11 のレポートが passes.csv の区間別内訳を読み直す**（§レポート 3
「区間別の内訳」）ので、`load_passes` / `p2_verdict` / `run_value` は import できる
場所に置いた。実装 #4 で `pathqc.py` を新設したのと同じ理由（ステージではなく関心で切る）。
スクリプト側は CLI と表示だけになった。

`P2` の 2 本（`max_wz` / `max_lat_range_m`）は **`pathqc.path_gates()` をそのまま呼ぶ**。
実装 #4 が「P2 の残り（coverage / contiguous / env / ndt / v_min）は #6 の担当のまま」と
書いていた分担をそのまま守っている。閾値の実装が 2 箇所に分かれると食い違うので、
`aggregate.py` は経路の 2 本を自分では判定しない。

### 2. P2 に欠測ゲート 3 本を足した（設計の 7 本では V8①/V8② が成立しない）

`pose_gap_max_s` / `vel_gap_max_s` / `imu_gap_max_s` の上限を追加した。理由は実装 #2 の
「`contiguous` は欠測を検出しない」で、設計の 7 本はすべて `contiguous` か区間内統計なので
**時間領域の欠測をどのゲートも見ていなかった**。

既定は実測から決めた（実 bag 2 走行 18 パス）:

| チャンネル | 実測の最大 | 既定 | 根拠 |
|---|---|---|---|
| pose | 0.1000 s（10 Hz の公称ちょうど。落ちが 1 つも無い） | **0.5 s** | 5 周期。ノードの `max_pose_lag` 実測値 0.500 と同値 |
| velocity_status | 0.0198〜0.0262 s | **0.2 s** | 実測最大の約 8 倍 |
| imu | 0.0150〜0.0250 s | **0.2 s** | 同 |

`as_meta()` は既定から動いたときだけ yaml に出すので、**既存 `sections.yaml` に差分は出ない**
（`max_gap_samples` と同じ扱い）。#7 の `config_fingerprint` はこの 3 本も材料に取る必要がある。

### 3. `x̂_run` の算出条件を P2 と分離した（`full_coverage`）

設計は「P2 不合格 → 走行を丸ごと捨てる」だけを書いていたが、§レポート 2 が
**「捨てた走行を必ず表示する」**（`run_id` / P2 / 落ちた区間 / **x̂_run**）を求めている。
そこで 2 つの条件を分けた:

| 条件 | 意味 | 効果 |
|---|---|---|
| `full_coverage` | 9 区間すべてに有限の x̂ がある | これが偽なら `x_hat_run` は **`null`** |
| `p2_verdict` | 9 区間すべてがゲートを通った | これが偽なら Stage 3 は使わない |

「ゲートは落ちたが 9 区間そろっている走行」（例: 車線変更で `lat_range_m` 超過）は
x̂_run が出るのでレポートに並べられる。**区間が欠けた走行は x̂_run が出ない** ——
部分集合の平均を返す経路が実装に存在しない、というのが V7 の中身。

### 4. nan は一律不合格にし、`<name>_missing` として区別する

`pathqc.path_gates()` が `wz_abs_max` の nan を通さないのと同じ方針を全ゲートに広げた。
落ちたゲートは「閾値超過」なら `coverage`、「値が無い」なら `coverage_missing` として
別の名前で出る。IMU が丸ごと無い bag は `imu_gap_max_s_missing` + `wz_abs_max_missing` で
落ちるので、V8② が「閾値超過」ではなく「測れなかった」として読める。

### 5. 加重SE の名前を `x_hat_run_se_sections` にした

設計の「ルート平均の加重SE 0.0072%」は **走行間差 Δx̂_s の加重SE** で、
走行 1 本の中の**区間間ばらつき**の加重SE（実測 run1 0.0197% / run2 0.0176%）とは
別物である。run.json に前者は入れられない（走行 1 本では作れない）ので、
入っているのは後者だけ。同じ「加重SE」という名前だと必ず取り違えるので、
`x_hat_run_se_sections` に改名し、docstring と標準出力の両方に
**「場所効果 b_s を含むので x̂_run の精度としては過大」**と書いた。

## 実装中に分かったこと

### ① 横位置レンジゲートの余裕は 1.28 倍しか無く、sf_004 1 本で決まっている

未決事項 1b は「実測は閾値の 1/2 以下（wz 0.0183 / 0.05、lat 2.35 / 3.0）」と書いているが、
**2.351 / 3.0 = 0.78 倍**で 1/2 ではない。しかも sf_004 を除けば最大 0.486 m（0.16 倍）まで
落ちるので、**この余裕は sf_004 1 本が作っている**。sf_004 は設計 V4 が名指しで別扱いに
している区間（実測 2.07〜2.35 m）で、区間内に構造的な横位置変化がある。

含意は 2 つ:
- sf_004 の経路が 0.65 m 暴れるだけで **走行が丸ごと落ちる**（P2 は all-or-nothing）
- 逆に「sf_004 での車線変更」は `lat_range_m` では検出余裕が小さい。`wz_abs_max` 側
  （0.37 倍）と走行間比較（実装 #4 の V4b）が実質の検出器になる

N が増えたら `max_lat_range_m` を区間別にするか、sf_004 を区間集合から外すかを
判断する材料が要る。**いま外すのは損**（extraction doc の部分カバレッジ表より
「9 本中 1 本欠落 → ルート平均が最大 0.0239% シフト」で、目標 0.02% と同オーダー）。

### ② 走行内の区間間ばらつきは走行間差の 2.5 倍あり、差分集計の必要性を直接示している

| 量 | 実測 |
|---|---|
| 走行内の区間間ばらつきの加重SE | run1 **0.0197%** / run2 **0.0176%** |
| 走行間差 Δx̂_s の加重SE | **0.0072%** |

比は 2.5〜2.7 倍。区間間ばらつきの大部分が**走行間で同じ向きに同じ大きさで出る**
＝ 時間不変な場所効果 $b_s$（$\varepsilon_{map}$・弧長のノイズ上振れ）であることを意味する。
§4.1 補足④「差分で見るため時間不変な系統項が消える」が、成分分解（#8）を待たずに
この 2 つの数字の比として読める。**x̂ を絶対値で判定する設計だと 0.02% は到達できない。**

### ③ ルート平均の走行間差は加重SE の 3.1 倍ある

+0.0226% / 0.0072% = 3.1。N=2 なので σ_run は推定しない（設計どおり `--min-runs 3` 未満は
判定しない）が、**2 走行だけでも「測定ノイズでは説明できない差がある」ことは見えている**。
これが積載・気温・タイヤの走行オフセット $a_r$ なのか、時間的なドリフトなのかは
N を積んで Stage 3 で分ける。

## V7 の実装形

設計は V7 を「Stage 3 が毎回『全走行の使用区間集合の対称差 = 空』をアサートする」と
書いていたが、**Stage 3 まで待つと退行の入り口が開いたまま**なので、3 段で押さえた:

| 段 | 場所 | 何をするか |
|---|---|---|
| 入口 | `check_against_sections()` | passes.csv の区間 id 集合が sections.yaml と違えば **読み込みの時点で例外**。重み・長さも 1e-9 / 1e-6 で照合（別の sections.yaml で作られた passes.csv を弾く） |
| run 内 | `assert_full_coverage()` | P2 合格の走行が全区間を使っていることをアサート。P2 が all-or-nothing である限り必ず通るので、**通らなくなったときが退行** |
| 走行間 | `symmetric_difference()` | 設計どおりの対称差。Stage 3 が使う。`sf_aggregate_run.py` に複数渡したときはここでも出す |

あわせて **`--allow-partial` 相当が存在しないことをテストで固定した**（CLI の
option strings、`aggregate.py` のソース、`p2_verdict` のシグネチャの 3 通り）。
設計が「作れば必ず使われる」と書いている以上、無いことを検証項目にしないと意味が無い。

## 検証（`test_sfagg_aggregate.py` 136 項目 / `test_sfagg_aggregate_real.py`）

合成側で押さえたもの:

- **P2 の 19 ケース**（12 ゲート × 閾値超過 / 値が無い）を 1 本ずつ落として、
  落ちたゲートが名前で出ること。**閾値ちょうどは合格側**（8 ケース）
- **重みが sections.yaml 由来**であること —— passes.csv の `n_poses` / `n_vel_samples` /
  `duration_s` を区間ごとに 10¹〜10⁹ に振っても x̂_run が **1 ビットも動かない**
  （サンプル数重みへの退行の検出器。設計「重みを走行ごとのサンプル数にしてはいけない」）
- 空セルの型（float → nan / bool → `None` / int → `None`）。**bool を False に丸めない**
  —— 丸めると `contiguous` が空の passes.csv が「塊が割れた」に化けて理由がずれる
- `t_entry_ns` が float を経由せず int で往復すること（実装 #3 で踏んだ 256 ns 量子化）
- V8③ `ndt` 欠落 → `ndt_present` で 9 区間全部が落ち、`warnings` にも必須トピック名が出る
- **V8④ `debug_info` の有無で run.json が 1 バイトも変わらない** こと。あわせて
  `aggregate.py` のソースに `reason_histogram` / `accept_rate` / `observed_gates` /
  `ticks` が現れないことを固定（将来「せっかくあるから使う」への退行を防ぐ）
- run.json に **NaN / Infinity が入らない**こと（`json.dumps(allow_nan=False)`）
- exit コード: 0 合格 / **1 P2 棄却（エラーではない）** / 2 構成の食い違い
- **Stage 2 だけを別プロセスで import すると ROS が入らない**こと

実 bag 側は上の表（V1 / V1b / V2 / P2 / V7）と、実 passes.csv から 1 区間削ると
入口で拒否されることを見ている。

## 残件（#6 由来）

| # | 内容 |
|---|---|
| 1 | **`x̂_base` がまだ無い**（未決事項 2）。run.json は `x_hat_run` を出すだけで、判定は #9。台帳（#9）が入るまで「N≥6 のキャリブレーション走行フェーズ」を始められない |
| ~~2~~ | ~~**`config_fingerprint` は `null` のまま**（#7 の担当）~~ → **✅解消（実装 #7）**。`aggregation` は `AggregationParams` の **15 キー全部**（欠測ゲート 3 本 + `max_gap_samples` を含む）を材料にした。`as_meta()` の疎な形をそのまま使うと**既定値で走った走行と既定値を yaml に明記した走行の digest が割れる**ので、完全形にしてある |
| ~~3~~ | ~~**Stage 1 との食い違いは warn で止めている。**~~ → **✅解消（実装 #7）**。区間定義・地図・env 定義・**窓の定義**（`WINDOW_KEYS`）の食い違いは **fatal で exit 2**、P2 の閾値（`GATE_KEYS`）の上書きは warn。続けるには `--allow-mixed-config` を明示し、`config.ok` が偽のまま run.json に残る |
| 4 | **`max_lat_range_m` の余裕が 1.28 倍しか無い**（上記「実装中に分かったこと ①」）。N≥5 で引き直すか、sf_004 を別扱いにするかを決める |
| 5 | **走行間の経路同一性（0.5 m 警告）は Stage 3 のまま。** `sfagg.pathqc.route_identity()` は #4 で実装済みだが、run.json には入れていない（trace.csv を読む必要があり、Stage 2 は passes.csv だけで閉じる設計にしたため）。#9 / #11 が呼ぶ |
| 6 | **周回走行（`--all-passes`）は代表 1 パスしか使わない。** `pass_idx` 最小を機械的に選ぶ実装にした（「観測量が良いほうを選ぶ」は重みが動くので禁止）。同じ区間を複数回通る走行をどう扱うかは未設計 |

---

# 実装 #7 の結果（2026-09-08）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/config.py`（1,081 行）。

## 結論：`config_fingerprint` は fatal 材料だけの digest にした。確定 9 区間で `64d79062…`

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/odaiba_rinkai/1155-20240731082427587906
A=~/autoware/src
ENV=$A/launcher/autoware_launch/autoware_launch/config/localization/environment_adaptor.param.yaml
NODE=$A/universe/autoware_universe/sensing/autoware_speed_scale_estimator/config/speed_scale_estimator.yaml
VEH=$A/launcher/autoware_launch/sensor_kit/sample_sensor_kit_launch/sample_sensor_kit_description/config/vehicle_velocity_converter.param.yaml

# ① 区間定義だけから fingerprint を出す（bag も走行も要らない）
python3 sfagg/config.py --sections $M/sf_measurement_sections.yaml --map $M/lanelet2_map.osm

# ② Stage 1 に実機 3 yaml を渡す（任意。渡さなくても digest は変わらない）
sf_extract_run.py --bag <run1> --run-id 20260902_161231 --sections $M/sf_measurement_sections.yaml \
    -o runs/ --env-param $ENV --node-param $NODE --vehicle-param $VEH

# ③ Stage 2。構成が食い違えば exit 2
sf_aggregate_run.py --sections $M/sf_measurement_sections.yaml --passes 'runs/*.passes.csv' -o runs/

# ④ 走行間の突合とグループ分け
python3 sfagg/config.py --run-json 'runs/*.run.json'
```

| 量 | 実測 |
|---|---|
| `config_fingerprint`（fatal digest） | **`64d7906266daad8b19eb8b39345683d645f1b505c91af2bfe4cb15048f6ddf71`** |
| `warn_fingerprint` | `40f4476214cf392b…`（実機 3 yaml を渡したとき） |
| `baseline_fingerprint` | `7696069bc6412fa0…` |
| fatal 材料の canonical_json | 1,012 バイト（7 キー） |
| `config` ブロック全体 | 4,231 バイト（warn 13 キー / baseline 2 キー / issue） |
| Stage 1 と Stage 2 の digest | **3 つとも一致**（2 走行 × 3 digest = 6 件） |
| 2 走行のグループ | **1 個**（fatal / warn / baseline すべて同一） |
| 実機 3 yaml との突合 | **fatal 0 件**。warn は `gates_unobserved` 1 件だけ |

## 設計から変えた 3 点

### 1. `config_fingerprint` を fatal バケツだけの digest にした（3 バケツに分けた）

設計 §構成の同一性チェックの表は「不一致時」が **fatal / warn / 台帳に区切り** の
3 値なのに、`config_fingerprint = sha256(canonical_json(...))` は 1 個しか無い。
そのまま全材料を 1 個の hash に入れると、**warn 材料が動いただけで Stage 3 が
走行を混ぜなくなる**（判定式の `N = 採用走行数（P2 合格 かつ config_fingerprint 一致）`
が減る）。つまり warn が実質 fatal になる。

そこでバケツごとに digest を出した:

| バケツ | 材料 | digest | 動いたときの扱い |
|---|---|---|---|
| `fatal` | `sections_geometry_sha256` / `map_sha256` / `weights_sha256` / `section_ids` / `total_length_m` / `aggregation`（15 キー全部） / `environment` | **`config_fingerprint`** | 平均してはいけない。Stage 3 のグループ分けの鍵 |
| `warn` | `sections_file_sha256` / `observable_params` / `path_qc_params` / `topic_map` / `topic_presence` / `observed_gates` / `gates_unobserved` / `reason_templates_sha256` / `node_flags_implied` / 実機 yaml のスナップショット 4 キー | `warn_fingerprint` | x̂ は変わらない。記録して読む |
| `baseline` | `applied_global_sf` / `applied_per_area_sf` | `baseline_fingerprint` | 台帳に区切り（新しい `x̂_base` 区間の開始） |

### 2. `sections_sha256`（ファイル hash）を fatal から warn に降格した

未決事項ではなく**実装 #2 の残件 3 の判断**（「幾何が変わった = fatal / file だけ
変わった = 警告 が自然」）を採った。理由は実測: **実装 #0 で、区間 9 本と polyline が
完全に同一なのに meta の注記だけで file hash が変わった**（実装 #2 の「設計から
足したもの 1」）。file hash を fatal にすると、注記を 1 行足すたびに台帳が切れて
`x̂_base` を取り直すことになる。物理が変わっていないのに区切るのは損しかない。

代わりに `sections_geometry_sha256` を fatal 材料にした。**座標を 1 mm 動かせば動き、
meta の追記でも区間の並び順でも `PYTHONHASHSEED` でも動かない。**
実測で両方を確認済み（合成テスト 2 件 + 実 sections.yaml で 1 件）。

### 3. `estimator`（arc / chord）は fingerprint に入れなかった

x̂_run の値は estimator で変わるので入れたくなるが、**Stage 1 は両方を計算する**ので
入れると Stage 1 と Stage 2 の digest が原理的に一致しなくなる。digest が両段で
一致することは「fingerprint をグループ分けの鍵にできる」ことそのものなので、
そちらを優先した。

→ **Stage 3 は `(config_fingerprint, estimator)` の組でグループ分けすること。**
`sf_aggregate_run.py` は複数走行を渡されたとき estimator が混ざっていれば警告する。

## 未決だった配属の判断（4 件）

| 由来 | 事項 | #7 の判断 |
|---|---|---|
| #2 残件 3 | `geometry_sha256` をどちらの区分に置くか | **fatal**（上記 2）。`file_sha256` は warn |
| #4 残件 5 | `path_qc` を warn 側に入れるか | **warn に入れた**。`PathQcParams` は x̂ を 1 ビットも動かさないが、`grid_step_m` は走行間の横位置比較の値を動かすので記録は要る |
| #5 残件 1 | `observed_gates` を材料にするなら「未観測が続く項目は永久に検知できない」ことを織り込む | **warn バケツに入れ、あわせて `gates_unobserved`（未観測ゲートの一覧）を毎走行残す。** 実測 `["max_speed","max_stamp_lag"]`。「一致した」ではなく「**検証できていない**」ことが台帳に残る。`verify_node_param()` がこれを warn issue としても名指しする |
| #6 残件 2 | 欠測ゲート 3 本も材料に入れる | **`aggregation` は `AggregationParams` の 15 キー全部**を入れた。`as_meta()` は既定から動いたときだけ出す疎な形なので、そのまま材料にすると**既定値で走った走行と、既定値を yaml に明記した走行の digest が割れる**。両者が同じ digest になることをテストで固定した |

## 実装中に分かったこと

### ① `as_dict()` がキーを落として digest の往復が壊れていた

`--node-param` が warn バケツに足した材料（`node_gate_params` など）が `WARN_KEYS` に
無く、`as_dict()` の `for k in WARN_KEYS if k in self.warn` で**黙って消えていた**。
結果、Stage 1 の `warn_fingerprint`（1559b346…）を Stage 2 が再現できず 15b31b00…
になっていた。fatal digest は無事だったので実害は「warn が毎回違って見える」だけだが、
**書いた形から材料を復元できないと台帳（#9）が意味を失う**。

直し方は 2 段:
- `_ordered()` が**知らないキーも必ず後ろに残す**（キーを落とす経路を消す）
- `as_dict()` → `from_payload()` で **3 digest が往復すること**をテストで固定（合成 + 実データの両方）

`verify_payload()` も足した。ブロックの `digest` 欄と材料を突き合わせるので、
**run.json を手で編集したら気づける**（実測: `boundary_eps_m` を書き換えると
`config_digest_mismatch` が fatal で出る）。

### ② Stage 2 が Stage 1 の issue を落としていた

`build_stage2()` は warn **材料**を Stage 1 から引き継いでいたが **issue は引き継いで
いなかった**。Stage 3 が読むのは run.json だけなので、これだと
「実機の `environment_adaptor.param.yaml` と食い違っている」のような
**Stage 1 でしか分からない fatal が判定に届かない**。

引き継ぐようにし、出所が分かるよう文言に `(Stage 1) ` を前置きした（`code` は
機械突合に使うので触らない）。テストで、Stage 1 でしか検出できない
`allowed_env_ids_mismatch` が Stage 2 でも fatal のまま残ることを固定した。

### ③ baseline のスナップショットは 12 桁で落ちる（変化の検出器であって正本ではない）

`_canonical` は 1e-17 のゴミで digest が動かないよう 12 桁で丸めるので、
実ファイルの `speed_scale_factor: 0.9959749935162547` は台帳に
**`0.995974993516`** として残る。SF は 1.0 前後で意味のある分解能が 1e-4 なので
「変わったかどうか」には十分すぎるが、

> **このスナップショットを `G_old` としてそのまま書き戻してはいけない。**
> 正本は常に `param_file` の側で、`--apply`（#10）は適用の直前に yaml を
> 読み直して行単位で置換すること。

これを `baseline_materials()` の docstring と実データテストの両方に明記した。

### ④ `--no-meta` の Stage 2 は warn バケツを作ってはいけない

最初の実装は `ss.file_sha256` だけで warn バケツを埋めていたが、それだと
**「トピック構成もノードのゲートも分かっていない」のに `warn_fingerprint` が出る**。
Stage 1 の値と当然食い違うので「構成が変わった」と誤読される。
`--no-meta` では warn 材料を全部 `None` にし、`warn_fingerprint` は `null`、
`config_warn_unknown` を warn issue として残す形にした。**fatal digest は
`--no-meta` でも一致する**（材料が sections.yaml + 閾値だけなので）。

### ⑤ ノードのゲート閾値の丸めは実データで効いている

`max_angular_velocity` は yaml `0.0105` / 棄却文字列の実測 `0.011`。素の `!=` で
比べると**毎走行「構成が変わった」と誤報する**。実装 #5 の
`compare_gates(tol=5e-4)` をそのまま使うことで誤報 0 件を実測で確認した。

`allowed_environment_ids` は `speed_scale_estimator.yaml` 側との突合を **fatal** に
した（`EnvParam.diff` は既定で比較から外すキーだが、これは**オフラインの
`env_all_zero` ハードゲートの定義そのもの**なので、実機と違えば判定が乖離する）。

## 実装が触った既存ファイル 5 点

- `sfagg/sections.py` — `WINDOW_KEYS` / `GATE_KEYS`（実装 #6 で `aggregate` に
  置いていたもの）と `SectionSet.weights_sha256` をここに移した。`sfagg.config` が
  同じ分割を使うので、`AggregationParams` の隣に置かないと
  `config` → `aggregate` → `config` の循環 import になる。
  **`aggregate` 側は別名で残してある**ので呼び出し側と run.json のキーは不変
  （`weights_sha256` が `b3b5517e…` のままであることを実測で確認）
- `sfagg/aggregate.py` — 上記を別名化、`config` ブロックを run.json に追加。
  **issue は `warnings` に混ぜない**（`stage1_consistency()` の警告文と重なるため。
  役が違うのでどちらも残す: `warnings` は記録、`config.issues` は fatal / warn の判定）
- `sf_extract_run.py` — `--env-param` / `--node-param` / `--vehicle-param`、
  `meta.config_fingerprint` と `meta.config`、標準出力 1〜2 行
- `sf_aggregate_run.py` — `--allow-mixed-config`、構成の表示、**fatal で exit 2**、
  複数走行のグループ分け
- `sfagg/__init__.py` — `__all__` に `config`

**`passes.csv` / `trace.csv.gz` / `ticks.csv.gz` は変更前と同一。** 実 bag 2 走行で
V1 の実測値（run1 0.997044152 / run2 0.996818244、区間別 18 件）が**そのまま再現**する。

## Stage 2 の exit コードが増えた（実装 #6 残件 3 の解消）

実装 #6 は「Stage 1 との食い違いは warn で止めている。#7 でここを fatal に上げる」と
していた。区分を入れた:

| 差分 | 区分 | なぜ |
|---|---|---|
| `sections_geometry_sha256` / `map_sha256` / `weights_sha256` / `section_ids` / `environment` | **fatal** → exit 2 | passes.csv が別の区間定義・別の地図・別の env 定義で作られている。観測量そのものが別物 |
| `aggregation` の `WINDOW_KEYS`（`boundary_eps_m` ほか 8 本） | **fatal** → exit 2 | 観測量が凍結条件で作られていない。**再抽出しかない** |
| `aggregation` の `GATE_KEYS`（P2 の閾値 7 本） | warn → exit 0 | Stage 1 の出力には影響しない。judge し直しは正当な操作で、run.json に記録が残る |

続けるには `--allow-mixed-config` を明示する（設計の Stage 3 のフラグと同名にした）。
そのとき **`config.ok` は偽のまま run.json に残る**ので、後から「混ぜて集計した」
ことが分かる。

> `config_fingerprint` そのものは **Stage 2 が再計算した値**を採る。fingerprint は
> 「この数字がどの条件で出たか」を表すものなので、CLI で閾値を上書きしたなら
> digest も動くのが正しい（その走行は別条件の走行として台帳に載る）。

## 検証（`test_sfagg_config.py` 115 項目 / `test_sfagg_config_real.py` 48 項目）

fingerprint は「動かないこと」と「動くこと」の**両方**が仕様なので、1 本ずつ固定した:

| 何をしても digest が動かない | 何をすると digest が動く |
|---|---|
| meta への注記追記（= file hash の変化） | 区間の幾何 1 mm |
| 既定値を yaml に明記したかどうか | 区間集合（1 本抜く） |
| QC の定数（`cell_m` / `grid_step_m` ほか） | 長さ重み |
| `debug_info` の有無（V8④） | 窓の定義（`boundary_eps_m`） |
| `estimator`（arc / chord） | P2 の閾値（**欠測ゲート 3 本を含む**） |
| ツールの版・ワークスペースのパス | env 判定の定義 / 地図 |
| `--no-meta`（fatal バケツのみ） | 区間の並び順（`section_ids`） |

そのほか合成側で押さえたもの:

- **canonical_json** — キー順に依らない / `6` と `6.0` が同一視される（yaml でどちらも
  書けるので、割れると台帳が切れる）/ `0.1+0.2` と `0.3` が同一 / 1e-11 の差は動く /
  NaN・Inf は例外 / numpy スカラが素の型と同じ digest
- **往復** `as_dict()` → `from_payload()` で 3 digest 一致、`WARN_KEYS` に無いキーも
  残ること、手編集が `config_digest_mismatch` として出ること（上記①の回帰テスト）
- **突合** 実機 3 yaml の 8 通り（一致 / subtype 不一致 = fatal / `allowed_environment_ids`
  不一致 = fatal / ゲート閾値不一致 = warn / 丸めで誤報しない / 未観測の名指し /
  フラグ不一致 = warn / `flags_implied` が `None` なら黙る）
- **Stage 1 / Stage 2** digest 一致、issue の引き継ぎ（上記②）、window は fatal・
  gate は warn、実装 #7 より前の meta.json（`config` ブロックが無い）でも落ちない
- **exit コード** 0 合格 / **2 構成の食い違い** / `--allow-mixed-config` で 0 に戻る
- `sfagg.config` を import しても **ROS が入らない**こと

実データ側は上の表と、V8④ の実測（`debug_info` の有無で fatal digest が動かない）、
トンネル内実効スケール `G × A = 0.9898765525` が台帳から再現できることを見ている。

## 残件（#7 由来）

| # | 内容 |
|---|---|
| 1 | **`x̂_base` はまだ無い**（未決事項 2 / #6 残件 1）。`baseline_fingerprint` は出るが、「この digest 区間の `x̂_base` は誰か」を持つのは台帳（#9）。**#9 が入るまで N≥6 のキャリブレーション走行フェーズを始められない** |
| 2 | **`applied_global_sf` は `--vehicle-param` を渡したときだけ埋まる。** 渡し忘れると `applied_global_sf_unknown` の warn だけが残り、実効スケール `G × A` の併記ができない。運用手順書（#12）に「Stage 1 は必ず 3 yaml を渡す」と書く必要がある。**車載の実効パスを指すこと**（未決事項 5 と同じ注意） |
| 3 | **`max_speed` / `max_stamp_lag` は実 bag 2 走行で 1 度も観測されていない。** `gates_unobserved` に毎走行出るが、これは「検証できていない」の記録であって検知にはならない。ノード側の構成変化は `reason_templates_sha256` と併用して見るしかない（実装 #5 残件 1 の構造的な限界。#7 では解消していない） |
| 4 | **`enable_degenerate_environment_check` を切った実機を検知できない**（実装 #5 残件 2）。`flags_implied` が `None` を返すので `verify_node_param` は黙る。`environment_adaptor` の起動有無を別に記録するしかない |
| 5 | **`policy.yaml` はまだ読んでいない。** 設計 §Stage 3 の `policy.yaml` には `param_file` / `key` / `require_same_config` / `require_same_map` があり、`--vehicle-param` と `--allow-mixed-config` はその一部を CLI 引数で先取りした形になっている。#9 で policy.yaml を入れるときに一本化すること |
| 6 | **確定集合を 8 区間 / 1,515 m に入れ替えるなら fatal digest が変わる**（「ルート限定の廃止」残件 2）。**いま入れ替えるのが最も安い**（台帳も `x̂_base` もまだ無いので、切り替えコストは実質ゼロ）。入れ替えたら `test_sfagg_config_real.py` の `EXPECTED_*` 4 定数を打ち直すこと |

---

# ルート限定の廃止（2026-09-08）

## 結論：`extract_sf_measurement_sections.py` の `--route-from-cells` / `--route-radius` を削除した

Stage A が「実際に走った道だけを候補にする」ために `sf_map.csv` のセル位置から 15 m 以内で
マスクしていたが、**不要かつ有害**だったので削除した。`sfagg` 側の変更は無い。

| Stage A の入力 | 候補 | Stage B 後 | 加重SE |
|---|---|---|---|
| `--route-from-cells sf_map.csv`（旧既定。確定 9 区間の出所） | 12 / 1,855 m | 9 / 1,335 m | 0.0072% |
| `--route-from-cells route_cells.csv`（生 pose 由来） | 18 / 3,215 m | **8 / 1,515 m** | **0.0056%** |
| **ルート限定なし（現在）** | 51 / 8,045 m | **8 / 1,515 m** | **0.0056%** |

下 2 段は区間の**幾何ハッシュまで一致**する。つまりルート限定は結果に効いていない。

## 不要な理由

**ルート限定の仕事は Stage B が既にやっている。** `rescore_sf_sections_arc.py` の
B1（通過パスが取れない）と `coverage ≥ 0.98` が「実際に走った道」だけを残す。51 候補のうち
大半が `NG:B1` で落ちる。しかも Stage B は**実走行の pose から**判定するので、
セル位置の近傍近似（半径 15 m）より厳密。

旧実装の docstring 自身が「ルート lanelet id の一覧があるならそちらのほうが厳密」と
認めており、[測定区間の抽出](speed_scale_estimator_measurement_section_extraction.md) の
残件 4 に挙がっていた項目でもある。

## 有害だった理由

### ① マスクは A9 の前に AND される（後段フィルタではない）

`extract_sections()` はサンプル点ごとの `ok` フラグを A2〜A6 で作り、**そのあと A9 が
「連続する `ok` の並び」を 1 区間にする**。ルートマスクはこの `ok` に AND されていたので、
**マスクの縁が区間を途中で切る**。区間の境界と長さがマスクの形に依存していた。

### ② `sf_map.csv` は「ルートの地図」ではなく「SF の地図」

`sf_map.csv` は `plot_speed_scale_factor_map.py` が `debug_info` ティック（3.3 Hz /
セルあたり中央値 7 サンプル）から作る SF 分布図で、**ノードが推定を試みなかった場所は
まるごと欠ける**。走ったルートの被覆として測ると:

| `sf_map.csv` のセルからの距離 | 該当（v ≥ 6 m/s で走った経路セル 724 個中） |
|---|---|
| 15 m 超（`--route-radius` の外） | **237 個 = 32.7%** |
| 100 m 超 | 109 個 = **15.1%** |
| 最近傍距離 | 中央値 7.6 m / p95 363.6 m / 最大 574.3 m |

①と②が重なって区間が短く切られ、確定集合が 8 区間 / 1,515 m ではなく
**9 区間 / 1,335 m** になっていた。加重SE 0.0072% vs 0.0056% の差（22% 悪化）はこれが原因。

## 現在の手順

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency

# Stage A（ルート限定なし）。まず --sweep で収量を見る
python3 extract_sf_measurement_sections.py <map.osm> --sweep
python3 extract_sf_measurement_sections.py <map.osm> -o candidates.yaml
#   確定集合を作り直すときはラベルを維持する:
#   python3 extract_sf_measurement_sections.py <map.osm> --stable-ids <確定 yaml> -o candidates.yaml

# 座標系と勾配計算の検算。**新しい地図では必ず回す**（x, y, pitch を持つ CSV が要る）
python3 sf_route_cells.py --bag <bag1> --bag <bag2> ... -o route_cells.csv
python3 extract_sf_measurement_sections.py <map.osm> --validate route_cells.csv
#   期待: 傾き -1 付近 / corr -0.83 付近。外れたら座標系か勾配計算を疑う

# Stage B（実走行で絞る）。往復走行では**向きごとに 2 回**回すこと（§未決事項 4）
python3 rescore_sf_sections_arc.py candidates.yaml --map <map.osm> \
    --bag out1=... --bag out2=... -o sections_outbound.yaml
python3 rescore_sf_sections_arc.py candidates.yaml --map <map.osm> \
    --bag ret1=... --bag ret2=... -o sections_return.yaml
```

`sf_route_cells.py`（新規）は `--validate` に渡す CSV を bag の pose から作るだけのツール。
これまで `x, y, pitch` を持つ CSV は `plot_speed_scale_factor_map.py`（2,725 行・ROS 依存）の
`sf_map.csv` しか無く、新しい地図のためにあれを回すのは重かった。既知地図で回帰を突合し、
実質一致することを確認済み:

| | `sf_map.csv` | `sf_route_cells.py` |
|---|---|---|
| 回帰の傾き（物理的に −1 付近） | −1.041 | **−1.031** |
| corr(grade, pitch)（期待 −0.83 付近） | −0.876 | **−0.893** |
| 切片（IMU 取付けピッチバイアス） | −0.27° | **−0.28°** |

出力の `dir` 列（`plot_speed_scale_factor_map.py:849` と同じ定義）で、**往復がどのセルで
重なっているか**が分かる。既存 2 走行では 65 幾何セルが双方向で重なっていた。

## 影響と残件

| # | 内容 |
|---|---|
| 1 | **確定 `sf_measurement_sections.yaml`（9 区間 / 1,335 m）は現在のツールでは再生成できない。** `--route-from-cells` が無くなったため。`meta.criteria` にルート限定の記録が無いので、廃止前も yaml 単体からは再現できなかった（これ自体が記録漏れ） |
| 2 | **確定集合を 8 区間 / 1,515 m に再発行するかは未決。** SE は 0.0072% → 0.0056% に改善するが、区間集合が変わる。**いまなら台帳（#9）も `x̂_base`（未決事項 2）もまだ無いので、切り替えコストは実質ゼロ。**入れ替えるならこのタイミングが最も安い。実施時は `--stable-ids` でラベルを維持すること |
| 3 | 実効独立本数は 8.4 → **7.1** に下がる（区間が 9→8 本になり長さの不均一が増える）。加重SE は改善するが、χ² 区間・成分分解（#8）は S_eff が小さいほうを見るので、両方をレポートに並記する必要がある |
| 4 | `--route-from-cells` を含む過去の再現コマンド（実装 #0 / #2 の結果）は**通らなくなった**。該当箇所にその旨を注記した |

---

# 実装 #8 の結果（2026-09-08）

`~/scripts_for_autoware/speed_scale_place_dependency/sfagg/stats.py`（805 行）。
自己テスト `test_sfagg_stats.py`（832 行 / **157 項目、V0 を含む**）と
`test_sfagg_stats_real.py`（170 行。実 2 走行の `run.json` に統計層を当てる）。

## 結論：V0 合格。ただし **既定の `sigma_run_floor` 0.05% では目標 0.02% に永久に届かない**

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
python3 test_sfagg_stats.py               # 157 項目 (V0 込み)。ROS も scipy も要らない。3 秒
python3 test_sfagg_stats_real.py --runs runs/   # 実 2 走行の run.json に当てる
```

V0 は 2 本立てで合格した:

| V0 | 内容 | 結果 |
|---|---|---|
| ① | 注入した区間別 SF を **区間別 x̂ が回収**（S1→S2 の測定チェーン） | 最悪 **2.3e-8**（基準 1e-5 の 1/400） |
| ①b | ノイズ 0（場所効果のみ）なら **x̂_run = 既知 SF** | 差 **+3.9e-9** |
| ② | 既知 σ_a・σ_e を成分分解が ±30% で回収（N=10, S=9） | σ_a 0.0300% → **0.0319%**（+6.3%）／σ_e 0.0150% → **0.0165%**（+9.9%） |
| ③ | 場所効果 b_s・走行オフセット a_r の回収 | 最大誤差 0.0085% / 0.0075%（σ_e = 0.0150% 相当） |
| ④ | σ̂_run の 90% CI が理論値 √(σ_a²+σ_e²Σw²) を含む | 理論 0.0304% / σ̂ 0.0327% / CI [0.0239%, 0.0538%] |

合成は **実物の関数だけを通している**（`sfobs.compute_run` → `write_passes_csv` →
`sfagg2.load_passes` / `p2_verdict` / `run_value` → `sfst.*`）。bag の読みだけは
合成 RunSignals で置き換えた（bag 経路は `test_sfagg_bagio.py` の担当）。
Stage 3 の CLI は #9 なので、ここでの「S3」は **#8 が担当する統計の中身**。

**合成の作り方**（`test_sfagg_stats.py::v0_signals`）: 9 区間を x 軸上に 60 m の隙間を
空けて一列に並べ、pose を等速 10 m/s で走らせる。車輪速は区間 s の中で `10/x_{r,s}` に
固定し、**段差は隙間の中央に置く**ので台形則の平滑化が窓に入らない。だから ① が 1e-8 で
出る。場所効果 b_s は **長さ重みで中心化した AR(1)（ρ=0.32）** —— 中心化しないと
Σw·b_s が x̂_run にオフセットとして残り、「既知 SF の回収」が ε_map 込みの回収になる。

---

## 実装中に分かったこと

### ① 旧既定 `sigma_run_floor` 0.05% は σ_eff の下限を 0.0204% に固定していた → **0.001% に変更して解消**

σ_eff = σ̂_run·√(1/N + 1/N_base) は N→∞ でも **σ̂_run/√N_base** までしか下がらない。

| σ_run | N_base | σ_eff の下限 | 0.02% に届く N |
|---|---|---|---|
| 0.0160%（実測 2 走行の std） | 6 | 0.0065% | 1 |
| 0.0370%（設計の想定値） | 6 | 0.0151% | **8** |
| **0.0500%（既定 floor）** | **6** | **0.0204%** | **届かない** |
| 0.0500%（既定 floor） | 30 | 0.0091% | 8 |

旧既定の floor 0.05% と未決事項 2 の「N≥6 のキャリブレーション走行フェーズ」を
そのまま組み合わせると、走行をいくら積んでも目標 0.02% に到達しなかった。
しかも実測レンジ（走行間差 std 0.0160%）は floor の 1/3 なので、**σ_run は常に
floor に張り付いていた** —— 判定のデッドバンドがデータではなく policy の定数で
決まる状態。

**→ `DEFAULT_SIGMA_RUN_FLOOR` を 0.0005 から 1e-5（0.001%）に変更した**（ユーザー確認済み）。
実測 0.0160% の 1/16 で、**事実上 floor を無効化**している。理由:

- 過小推定に対する本来の歯止めは **χ² の信頼区間**（N=3 なら上端が σ̂ の 4.4 倍に
  広がるので「まだ測れていない」ことが数字で出る）と **`--min-runs 3`** であって、
  floor はその粗い代用でしかない
- 提案は必ず人手レビューを通る（`--apply` は既定 off、`max_step` 0.5% で
  エスカレーション）ので、floor を二重の歯止めとして厚く積む理由が無い
- floor を残す唯一の役目は「N 本の走行がたまたま完全に一致して σ̂ ≈ 0 になったとき
  にゼロ除算相当を防ぐ」ことなので、実測より 1 桁以上下にあれば足りる

`floored` フラグと `reason` はそのまま残してあり、万一 floor が効いた走行があれば
レポートに出る。自己テストは **旧既定 0.05% に差し戻すと張り付きが復活すること**を
検出器として固定してある。

| σ_run | N_base | σ_eff の下限 | 0.02% に届く N |
|---|---|---|---|
| **0.0010%（新既定 floor）** | **6** | **0.0004%** | **1** |
| 0.0500%（旧既定 floor） | 6 | 0.0204% | 届かない |

`runs_needed(σ, target, N_base)` が「届かない」を `None` で返すので、#11 の収束曲線
（設計 §レポート 図 3）は「あと何走行」ではなく「そもそも届くか」から出せる。

### ② Wilson–Hilferty 単体では N=3（`--min-runs` の下限）で 23% 外す

設計は「χ²（Wilson–Hilferty 近似で実装）」としていたが、WH は **小さい df の下側**で外す:

| df (= N−1) | p | 真値 | WH | 誤差 | 補正後 |
|---|---|---|---|---|---|
| 1 (N=2) | 0.05 | 0.003932 | **0.000000** | **−100%** | 0.003932 |
| 2 (**N=3**) | 0.05 | 0.102587 | 0.079028 | **−23.0%** | 0.102587 |
| 6 (N=7) | 0.05 | 1.635383 | 1.620604 | −0.90% | 1.635383 |
| 72 | 0.05 | 53.46233 | 53.46199 | −0.001% | 53.46233 |

下側の χ² は **CI の上端**に効く（hi = s·√(df/χ²_{α/2})）ので、N=3 では
σ_run の CI 上端が √(0.102587/0.079028) = **1.14 倍**に広がる。運用の入口
（`--min-runs 3`）でいちばん効く場所なので、**WH を初期値に正則化不完全ガンマで
Newton 補正する**形に変えた。scipy は使っていない（`_gammap` は Numerical Recipes
6.2 の級数＋連分数を自前実装）。補正後は公表表と **相対 1e-7 未満**で一致し、
`chi2_cdf` は閉形式（df=1 の erf / df=2,4 の指数形）と **3.3e-16** で一致する。
設計どおりの WH 単体は `chi2_ppf(..., refine=False)` と `chi2_ppf_wh()` で残してあり、
自己テストが両方の誤差を毎回表にして出す。

なお **素の Newton では裾で発散する**。WH は df=5 / p=1e-6 で立方の中身が負になり
x=0 に潰れ、そこから Newton を回すと 7.5e12 まで飛んだ。括りを作ってから
Newton が括りを出たら二分に落とす安全化を入れてある（往復の総当たりで検証）。

### ③ 「N=7 で 90% CI ≈ ±35%」は片側だけ。実際は [−31%, +92%] で強く非対称

| N | df | 90% CI（σ̂ 倍） | 下側 | 上側 | SD(s)/E(s) |
|---|---|---|---|---|---|
| 3 | 2 | [0.578, 4.415] | −42% | **+342%** | 52% |
| 5 | 4 | [0.649, 2.372] | −35% | +137% | 36% |
| 7 | 6 | [0.690, 1.915] | −31% | **+92%** | 29% |
| 10 | 9 | [0.729, 1.645] | −27% | +65% | 24% |
| 20 | 19 | [0.794, 1.370] | −21% | +37% | 16% |

**σ_run を「±xx%」と書くとレポートが上側を 3 分の 1 に見せる。**
`SigmaRun` は σ̂ 単体を取り出せる形にしていない（`.sigma_run` と `.ci` が同じ
dataclass に入る）ので、レポートが CI を落とすには意図的に落とす必要がある。

なお設計 §σ_run の「自由度 1 では相対誤差 76%」は漸近形 1/√(2df) = 71% ではなく
**c4 の厳密式** √(1−c4²)/c4 = 75.6% の値。小さい df でこそ使う数字なので
`std_relative_error(df)` は厳密式で実装した。

### ④ 設計 §S_eff の「相関込み 5.1」は min ではなく積。ただし ρ_k は実測できない

設計本文は `S_eff = min(S_eff,w, S_eff,ρ) ≈ 5.1` と書いているが、
min(8.4, 5.5) = 5.5 で 5.1 にならない。**5.1 = 8.4 × 5.5 / 9**（重み補正と相関補正の積）
なので、そちらを `SEff.correlated` として実装した。

さらに大きな問題として、**S=9 では ρ₁ を測れない**。平均を引いた長さ n の系列の
標本 ρ̂₁ は −(1+4ρ)/n のバイアスを持ち、n=9 / ρ=0.32 では **−0.253** ——
値そのものと同じ大きさになる。V0 で ρ=0.32 の AR(1) を注入して b_s から測り直すと
**ρ̂₁ = −0.089**（500 seed の中央値 +0.087、正に出る割合 60%）で、注入した正の相関が
消える。設計の「N≥5 では残差 ê_{r,s} を区間の経路順に並べ `newey_west_neff` で実測」は
さらに悪く、**二元配置の残差は行・列とも中心化されている**（各走行の残差和が 0）ので
構造的に負の自己相関を持ち、そのまま測ると S_eff が S を超える（実測 R·S=90 本で
**21.0**）—— 保守側を取るという設計意図と逆を向く。

そこで:

- `s_eff()` が受けるのは **長さ S の区間レベル系列**（推奨は `VarianceComponents.section_series()` = b_s）。長さ R·S の残差を渡すと **例外**（事故の検出器）
- 系列が `RHO_MIN_SERIES_LEN`（既定 20）に満たなければ **ρ₁ を測らず** extraction doc の実測 0.320 を使い、測った値は `rho1_measured` と `note` に**診断として併記**する
- `newey_west_neff` は `plot_speed_scale_factor_map.py:1160` から**式を 1 文字も変えず**移設し、自己テストが元実装と出力一致を毎回突き合わせる。S=9 では `max_lag=10` に届かず S をそのまま返す（縮退した正直な答え）

**実データは ρ₁ = 0.320 を支持している。** 実 2 走行の b_s から測ると
ρ̂₁ = **+0.120**、上のバイアス −0.253 を戻すと **+0.374** で、extraction doc の
セル単位の実測 0.320 と符号も桁も合う（`test_sfagg_stats_real.py` [4]）。
「S=9 では測れない」のは**推定量として使えない**という意味で、
**診断としては読める** —— だから `rho1_measured` を捨てずに併記している。

幾何既定 ρ_k = ρ₁ᵏ での確定 9 区間の値:

| | 値 |
|---|---|
| 独立 | 9.000 |
| 重み補正 (Σw)²/Σw² | **8.366**（設計の 8.4 と一致） |
| 相関のみ S/(1+2Σ(1−k/S)ρ_k) | 5.035（設計の 5.5 は測定 ρ_k 前提。幾何だと分母 1.787） |
| 相関込み = 8.366×5.035/9 | **4.681**（設計の 5.1 より保守側） |
| **保守（判定に使う）** | **4.681** |

### ⑤ 走行内の区間間ばらつきを代用 SE にすると 3.9 倍過大になる

`fallback_sigma_run()`（N<5 の代用）を V1 の run1 に当てると **0.0280%**。
走行間差 Δx̂_s の加重SE は 0.0072% なので **3.9 倍**。原因は実装 #6 の結果 ② と同じで、
区間間ばらつきの大部分が時間不変な b_s だから。**判定を通りにくくする側に外す**ので
保険としては使えるが、`SigmaRun.estimable` は偽のままにしてある —— 代用値で判定して
よいかは #9 / policy の判断で、この層では決めない。

### ⑥ V0 ② の ±30% は N=10 では 80% の確率でしか満たせない

`σ̂_a² = (MS_run − MS_resid)/S` の MS_run は自由度 N−1 しかない。400 seed の Monte Carlo:

| N | σ_a を ±30% で回収できた割合 |
|---|---|
| 10 | **80.0%** |
| 12 | 81.2% |
| 14 | 85.0% |
| 16 | 88.5% |
| **18** | **90.2%** |
| 24 | 96.2% |
| 30 | 97.8% |

σ_e のほうは自由度 (N−1)(S−1) = 72 あるので **400/400 で合格**（中央値の偏り −0.4%）。
つまり **V0 ② の合格は seed の選び方に 2 割依存する**。今回の seed（20260908）は
+6.3% で通ったが、設計が「N=10 で ±30%」と書いた基準は本来 **N≥18** 相当。
運用上の含意は「成分分解を診断として信用してよいのは σ_e だけ。σ_a は N が
20 に近づくまで桁の判断にしか使えない」。`variance_components` は N<5 で
`estimable=False` を返すが、**σ_a の実用的な下限は 5 ではなく 18** ということ。

---

## API

```python
from sfagg import stats as sfst

# σ_run の一次推定 (仮定不要)。CI と「推定不能」が同じ型に入っている
sr = sfst.sigma_run(x_hat_runs, floor=5e-4, min_runs=3, ci_level=0.90)
sr.estimable, sr.sigma_run, sr.sigma_run_raw, sr.ci, sr.floored, sr.reason

# 判定量
se  = sfst.sigma_eff(sr.sigma_run, n=7, n_base=6)     # σ̂·√(1/N + 1/N_base)
db  = sfst.dead_band(se, k=2.0)
nn  = sfst.runs_needed(sr.sigma_run, target=2e-4, n_base=6)   # None = 届かない

# 成分分解 (診断用)
mat, rids, sids = sfst.matrix_from_runs([rv.x_hat_by_section, ...], ss.ids, run_ids)
vc = sfst.variance_components(mat, rids, sids)
vc.sigma_a, vc.sigma_e, vc.b_s, vc.a_r, vc.run_effect_below_detection

# 実効独立本数と律速判定
sf = sfst.s_eff(weights, section_series=vc.section_series())
sfst.bottleneck(vc.sigma_a, vc.sigma_e, sf.conservative)   # runs / sections / balanced

# N<5 の代用 SE (過大。estimable は偽のまま)
fb = sfst.fallback_sigma_run(x_by_section, weights, sf.conservative)
sr = sfst.sigma_run(x_hat_runs, fallback=fb)
```

`weighted_mean` / `weighted_se` / `n_eff_weights` は `sfagg.observable` の再輸出で、
**再実装していない** —— 式が 2 箇所にあると Stage 1 の passes.csv と Stage 3 の
レポートで数字が割れる。

## 検証（`test_sfagg_stats.py` 157 項目）

- **分位関数**: `norm_ppf` を教科書値 5 点と 2e-9 で突合（Acklam + `erfc` の Halley 1 段）。`chi2_cdf` を **閉形式**（df=1 の erf / df=2,4 の指数形）と 3.3e-16 で突合し、公表表 14 点と 1e-9 で突合。`chi2_ppf` の往復を **df 11 通り × p 13 通り（1e-9 〜 1−1e-9）で総当たり**して最悪相対 7e-13。WH 単体と補正後の誤差を毎回表で出す
- **σ_run**: N=0/1/2 の推定不能 3 段（理由の文言込み）、floor の張り付きと生値の保存、fallback を渡しても `estimable` が偽のまま、nan/None を本数に数えない、`as_dict` に nan が残らない
- **σ_eff**: 設計 §レポート例の `k·σ_eff = 0.028%` を再現し、**それが N_base を数えていない側の値**であること（N_base=6 なら 0.041% に広がる）を固定
- **成分分解**: 加法モデルちょうどで a_r / b_s を厳密回収・残差 0、平方和の分解が閉じる、**σ̂_a² < 0 をクリップしない**、区間が 1 本でも欠けた走行を `matrix_from_runs` が拒否（V7 が成分分解にも効く）
- **S_eff**: 重み補正 8.4 の再現、ρ=0 で S_eff,ρ = S、ρ>0 で下がり ρ<0 で上がる、**長さ R·S の系列を渡すと例外**、S=9 では ρ を測らない、`newey_west_neff` が元実装と出力一致
- **V0 / V0b**: 上表 + 400 seed の Monte Carlo（回収率と、±30% に 90% 届く N の探索）
- **実測 2 走行（合成側）**: x̂_run 0.997044 / 0.996818、走行内の加重SE 0.0197% / 0.0176%、走行間差の加重SE 0.0072%（すべて実装 #6 の実測と一致）、N=2 は推定不能
- **実測 2 走行（`test_sfagg_stats_real.py`）**: 実 `run.json` から成分分解まで素通しで組めること、N=2 が推定不能で止まること、ρ̂₁ のバイアス補正が 0.320 と整合すること、**既定 policy では目標 0.02% に到達不能**であることを実データの σ で確認。実測 σ̂_e = 0.0167% / σ̂_b = 0.0578% / 代用 SE 0.0280%（走行間差の 3.9 倍）

## 残件（#8 由来）

| # | 内容 |
|---|---|
| ~~1~~ | ~~**`sigma_run_floor` 0.05% と N_base 6 の組み合わせでは目標 0.02% に到達不能**~~ → **✅解消**。`DEFAULT_SIGMA_RUN_FLOOR` を 0.0005 → **1e-5（0.001%）** に変更（上記 ①、ユーザー確認済み）。実測 0.0160% の 1/16 で floor は事実上無効。過小推定の歯止めは χ² CI と `--min-runs 3` に一本化した。#9 の `policy.yaml` はこの値を写すこと |
| 2 | **σ_a の診断は N≥18 まで信用できない**（上記 ⑥）。#11 のレポートは σ_a に必ず「N=xx では ±yy%」を併記すること。σ_e 側は N=10 で十分 |
| 3 | **ρ₁ = 0.320 は extraction doc のセル単位の実測**で、区間単位で測り直せていない（S=9 では測れない）。8 区間案（「ルート限定の廃止」残件 2）に切り替えると S_eff,w が 8.4→7.1 に下がるので、`s_eff()` を両方の重みで回して並記する必要がある |
| 4 | **`x̂_base` はまだ無い**（未決事項 2 / 実装 #6 残件 1 のまま）。`sigma_eff(..., n_base=None)` の経路は Δ に ε_map が乗るので、#9 はこの経路を使ったことを警告すること |
| 5 | **交互作用と測定ノイズが交絡している。** 繰り返しの無い二元配置なので σ̂_e² は「測定ノイズ + 走行×区間の交互作用」。区間を 2 回通る周回走行（実装 #6 残件 6）が使えるようになれば分けられる |
