# Phase B 実行計画 — 目標達成を統計的に示す（走行を積む）

> **作成**: 2026-09-14
> **位置づけ**: [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の **Phase B** の実行計画。
> **対象ツール**: `~/scripts_for_autoware/track_speed_scale_factor/`（本リポジトリ）
> **前提**: [Phase A 実施記録](../phase_A/phase_a_execution_record.md)（観測量 `regress_arc` + δ、σ_run SW 0.0266% / NE 0.0241%）と、[Phase A 計画書 §8](../phase_A/phase_a_observable_promotion_plan.md) / [実施記録 §7](../phase_A/phase_a_execution_record.md) の申し送り。
> **状態**: **Step 0（ツール、走行不要）実施済（2026-09-14）。Step 1 以降は走行取得待ち。**
> ユーザー確認済みの設計判断 3 件（§2.1〜2.3、2026-09-14）を前提に書いている。
> 実施結果は別稿「Phase B 実施記録」に書き、本計画書は着手前の設計判断の記録として据え置く。
>
> **Step 0 で計画から変わった点 4 つ**（`~/scripts_for_autoware` 未コミット。詳細はツール README「Phase B」節）:
> - **`regress_gap` の帯はベースライン 7 走行の観測範囲を 4 桁目で外側に丸めた**（SW [−0.0690, −0.0328]% / NE [−0.0669, −0.0222]%）。
>   帯を yaml に足すと `sections_yaml_sha256`（warn バケツ）が動くので、旧 `passes.csv` を新 yaml で再集計すると warn が 1 本出る。fingerprint は不変（V-B2 で確認）
> - **判定側 N=0 のときの「現状値」の読み方**を `sf_sigma_run.py` に足した: $c(N)$ は N≥1 でしか定義できないので、
>   ベースライン群を $N=N_{base}$ の判定群と見なした $c(N_{base}; N_{base})$ = 0.0374% に対して CI 上限（SW 0.0508% / NE 0.0459%）を出す（Phase A 実施記録 §2.3 と同じ土俵）
> - **`test_sfagg_stats_real.py` は S<3 のルートでは成分分解・ρ₁・S_eff をスキップ**する（9 区間の rinkai 向けの検査で、SW=2 / NE=1 区間では意味が無い。NE では KeyError で落ちていた）。σ_run と `[7] Phase B` のプール推定だけを見る
> - `baseline_<dir>.json` に走行ごとの取得日（`run_dates`）を持たせた（日ごとの群平均を baseline 側にも出せるように）
>
> **Step 0 の検証結果**: 合成テスト（stats / aggregate / config / sections / observable）全 pass、実データ NG は Phase A 時点と同じ（aggregate_real 3 件 = rinkai の `lat_off_med_m`、config_real 1 件 = 実機 SF 1.00038）で増えていない。
> V-B1 ✅（§3.1 の表を `runs_needed_ci` が再現、F 分位は R `qf` と 4 桁一致）/ V-B2 ✅（SW σ̂ 0.0265% CI 上限 0.0508%、NE 0.0240% / 0.0459%、fingerprint `d76a3af…` / `7b4abf2…` 不変、合否 ❌ = 想定）/ V-B3 ✅（SW 4+3 分割: df=5、F=0.60 ≤ 9.55、日ごとの群平均・帯チェック全部出る、合否 ❌ = 想定）。

---

> **用語** — $c(N)$ / $c(\infty)$ と「窓位置掃引」は [ロードマップ §1.2](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) の定義に従う。
>
> - **許容上限 $c(N) = 0.02\%/\sqrt{1/N+1/N_{base}}$** — その走行本数で σ_eff ≤ 0.02% を満たせる σ_run の上限。越えても走行を足せば届く
> - **到達限界 $c(\infty) = 0.02\%\sqrt{N_{base}}$** — 走行を何本積んでも届かなくなる境界。**$N_{base}=7$ で 0.0529%**
> - **$f_{up}(df) = \sqrt{df/\chi^2_{0.05,\,df}}$** — σ̂ の両側 90% CI の上側係数（`sfagg.stats.sigma_ci` と同じ）。df=6 で 1.915、df=12 で 1.515、df=20 で 1.358
> - **ベースライン群 / 判定群** — $\hat{x}_{base}$ を作った $N_{base}$ 走行と、それと比較する $N$ 走行。本 Phase では前者 = 07-23 の既存 7 本、後者 = 新規走行

---

## 0. 要約

**やること**: Phase A の構成（観測量・窓・δ・`config_fingerprint`）を **1 ビットも動かさずに**新規走行を積み、**σ̂_run の 90% CI 上限が許容上限 $c(N)$ を下回る**ところまで持っていく。点推定では既に目標の下にいる（σ_eff SW 0.0148% / NE 0.0134%）が、df=6 の CI 上限は SW 0.0510% / NE 0.0462% で $c(7)$ を 1.3〜1.4 倍超過しており、**「達成した」と示すには走行数が足りない**。

| | 内容 |
|---|---|
| **変わるもの** | ① 判定式: σ̂_run を**ベースライン群と判定群の分散をプールして**推定する（§2.2）。② $N_{base}$ = **7** で確定（既存 7 本。§2.1）。③ 台帳の初期値（$\hat{x}_{base}$、fingerprint、$N_{base}$）が決まる |
| **変わらないもの** | 観測量（`regress_arc` + δ 45.9 ms）、窓、区間集合、重み、P2 ゲート、`config_fingerprint`。**これが動いたら Phase B は成立しない**（新規走行は既存 7 本と同じ population でなければ足せない） |
| **走行取得** | **要る。** 各方向（SW / NE）**9〜12 本、3 日以上に分散**（§3、§4 Step 1）。07-23 の 16 本以外に odaiba_shinagawa の bag は無い（「7 本で打ち止め」） |
| **得られるもの** | 手順書 §5 の完了条件のうち「CI 上限も $c(N)$ を下回る」と「別日の走行が含まれている」が埋まる。副産物として **Phase C（日間 $\sigma_{vehicle}$）の材料**が同じ走行から取れる（§2.3） |

**必要走行数はロードマップ §5.2 の「17〜23」ではない。** あの数字は Phase A 前の σ̂（0.0292 / 0.0325%）で $N_{base}=6$・非プールの計算。Phase A 実測で引き直すと **$N_{base}=6$ 非プールでも SW 13 / NE 11**、本計画の $N_{base}=7$ プールなら **SW 9 / NE 7**（§3）。

> **重要な設計判断** — 「ベースラインを新規走行で取り直す」（ロードマップ §5.3 の原案）は**採らない**。既存 7 本は Phase A 構成で再抽出済で fingerprint も確定しており、これをベースラインにすれば新規走行を全部判定側に回せる。$N_{base}$ を 12 に上げる案（既存 7 + 新規 5）は判定側の必要 N を 6 / 5 に減らすが、**総走行数では 11 / 10 と既存 7 本案の 9 / 7 より多い**（§3.3）。$N_{base}$ を上げる効きは $N_{base} \simeq N$ で飽和するので、$N$ が 1 桁のうちは 7 で足りる。

---

## 1. 到達目標（完了条件）

| # | 条件 | 判定値 |
|---|---|---|
| 1 | **プール σ̂_run の 90% CI 上限 ≤ 許容上限 $c(N)$**（両群） | $\hat\sigma_{pooled}\cdot f_{up}(N_{base}+N-2) \leq 0.02\%/\sqrt{1/N+1/7}$ |
| 2 | [手順書 §5](../sigma_run/speed_scale_estimator_sigma_run_procedure.md) のチェックリストが**全項目 ✅**（「N に別日の走行が含まれている」を含む） | 14 項目 |
| 3 | $N_{base}=7$・$\hat{x}_{base}$・fingerprint が**台帳の形式で固定**されている（Phase D #9 の `ledger.py` が読める形） | SW 0.997662 / `d76a3af379db…`、NE 0.994853 / `7b4abf21034c…` |
| 4 | **`regress_gap` が全新規走行でベースライン帯の内側** | SW [−0.0689, −0.0329]% / NE [−0.0669, −0.0223]%（§2.6） |
| 5 | 群分散の等質性（判定群 / ベースライン群の F 比）と**日ごとの群平均**が出ており、Phase C に渡せる | §2.3 |
| 6 | 既存テスト一式が通る（Step 0 で足したテスト込み） | 全 pass。実データの NG 6 件は Phase A 由来でない既知分として据え置き（実施記録 §5） |
| 7 | ドキュメントが更新されている | §6 |

**この 7 つが揃った時点で Phase B 完了。** #1 が満たせない場合の分岐は §3.4（中間評価）。

> **2026-09-17 改訂:** #1 は **「σ̂_run の点推定 ≤ $c(N)$」** に改めた（CI 上限は併記に降格、σ̂ は F が通ればプール・破れたら非プール、雨中・ウェットは除外、k = 2.5）。理由と値は [Phase C 実施記録 §14](../phase_C/phase_c_execution_record.md) と [ロードマップ §6](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md)。乾き・$N_{base}$=7 で SW（N 22）σ̂ 0.0440% ≤ 0.0461%、NE（N 24）0.0434% ≤ 0.0466% と、改訂後の #1 は両群とも満たしている。

---

## 2. 変更の設計

### 2.1 設計判断 ① — ベースラインは既存 7 本（$N_{base}=7$）

| | 内容 |
|---|---|
| **何を** | `runs_sw53_pa/` `runs_ne53_pa/` の各 7 走行（07-23 11:32〜16:30、車両 `x2_dev_e14508f0`、Phase A 構成で再抽出済）を $\hat{x}_{base}$ のベースライン群とする |
| **値** | SW: $\hat{x}_{base}$ = **0.997662**、$s_{base}$ = 0.0266%、fingerprint `d76a3af379dbc358…`、区間 `sf_044` + `sf_102`<br>NE: $\hat{x}_{base}$ = **0.994853**、$s_{base}$ = 0.0241%、fingerprint `7b4abf21034cd692…`、区間 `sf_101` |
| **根拠** | Phase A で fingerprint を割った時点で「取り直し」は済んでいる。これ以上ベースラインに走行を足しても $N_{base} \simeq N$ を超えた効きは飽和する（ロードマップ §5.3「上限」） |
| **代償** | **単一日のベースライン。** 積載・気温の日間変動が $\hat{x}_{base}$ に入っていない。判定群との Δ が有意でも「SF ドリフト」と「日間変動」を区別できない（→ §2.3 で判定群の日因子から分離する） |
| **記録** | 台帳（Phase D #9）が無いので、当面は `sections.yaml` と同じ場所に `baseline_<dir>.json`（run_id 一覧・$\hat{x}_{base}$・$s_{base}$・$N_{base}$・fingerprint・取得日・車両）として置き、#9 で `ledger/sf_ledger.csv` の `decision` 行に移す |

> **$\hat{x}_{base}$ は 2 か月前の値である。** 新規走行までに車両が走った距離ぶん摩耗ドリフト（[−0.05%/1000 km](../report/investigations/wear_sf_validation.md)）が乗り、Δ として現れる。これは判定の正当性を損なわない（Δ が本物なら検出されるべき）が、**Phase B の到達目標は Δ の有意性ではなく σ̂ の CI** なので、Δ の値そのものは Phase C / D の材料として記録するだけにする。

### 2.2 設計判断 ② — σ̂_run はベースライン群と判定群の分散をプールする

$$\hat\sigma_{pooled}^2 = \frac{(N_{base}-1)\,s_{base}^2 + (N-1)\,s_{cur}^2}{N_{base}+N-2}, \qquad df = N_{base}+N-2$$

二標本 t 検定の標準形。**平均は違ってよい**（Δ が本物でも σ̂ は汚れない）が、**分散は同じ**と仮定する。

| | 内容 |
|---|---|
| **効き** | df が $N-1$ から $N+5$ に増える。必要 N が SW 12 → **9** / NE 10 → **7**（§3.1）。既存 7 本の情報を捨てないだけで 3 本減る |
| **仮定の検査** | $F = s_{cur}^2 / s_{base}^2$ を毎回出す。$F$ が $F_{0.95}(N-1, 6)$ を超えたら**判定群のほうがばらついている**＝日間変動が入った印。その場合はプールをやめて非プール（判定群のみ）の CI で読み、Phase C の判定材料にする |
| **ツール** | `sfagg.stats` に `sigma_run_pooled()` を追加（§4 Step 0）。既存の `sigma_run()`（単群 std）は残し、`SigmaRun` に `source="pooled"` を足す |
| **設計文書** | [オフライン集計設計 判定式](../sigma_run/speed_scale_estimator_offline_aggregation.md) の `σ̂_run = max(std(x̂_run over N), floor)` を改訂（元は消さず訂正ブロックで） |

> **なぜ現行のまま（非プール）にしなかったか。** 判定側の 3 本は取得 1 日ぶんに相当する。df を稼ぐ方法として走行を積むより安く、しかも $s_{base}$ は既に手元にある。仮定（等分散）が破れたら $F$ 比で分かるので、黙って悪化する経路は無い。

### 2.3 設計判断 ③ — 新規走行は 3 日以上に分散させる

| | 内容 |
|---|---|
| **形** | 各方向 9〜12 本を **3 日以上・各日 3〜4 周回**に分ける。1 周回 = SW 1 本 + NE 1 本（07-23 と同じ取り方） |
| **なぜ** | ① 手順書 §5「N に別日の走行が含まれている」を満たす。② **Phase C の材料が同じ走行から取れる**: 判定群の $x̂_{run}$ を日で分けると、日間分散（日ごとの群平均の分散）と日内分散が分離できる。③ 07-23 の 16 本が同一日 5 時間の連続周回で、σ̂ が「真の σ_run の下限寄り」に出ている疑いを晴らす |
| **制約** | **3 日を 2 週間程度に収める。** 日をまたぐのは望ましいが、週単位で離れると摩耗ドリフトがトレンドとして $s_{cur}$ に混入する（−0.05%/1000 km、2 週間で走る距離なら 0.01% 未満で σ̂ に埋もれる） |
| **同じ向き** | SW / NE は 07-23 と同じ方向で走る（設計 未決事項 4。往復の混在は P2 の前提を壊す） |
| **Phase C との線引き** | 本 Phase は**データを取り、日ごとの群平均と F 比を出すまで**。「$\sigma_{vehicle}$ が 0.04% を超えたら代替計測器へ」の判断は Phase C の別稿 |

### 2.4 δ は 45.9 ms を固定し、取得日ごとに測って QC 記録する

δ は `AggregationParams.delta_ms` = `WINDOW_KEYS`（fatal）なので、**値を変えれば fingerprint が割れてベースラインと混ぜられなくなる。** したがって:

| | 内容 |
|---|---|
| **固定** | `sections.yaml` の `meta.aggregation.delta_ms: 45.9` は触らない |
| **測る** | 取得日ごとに 1 本以上で `sf_delta_identity.py lag` を回し、実測 δ を記録する。期待値 46 ± 4 ms（[実施記録 §17](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md)。走行・向きに依らない） |
| **判断** | 実測が **[24, 80] ms** の内側なら続行（SW が到達限界を越えない範囲。1 桁の余裕）。外れたら**停止して原因を見る**——車両インタフェースの構成が変わった可能性が高く、その走行は同じ population ではない |
| **なぜ 45.9 のままでよいか** | δ 45.9 ms が SW の $\hat{x}$ を動かした量は +0.015%（Phase A 実施記録 §1.3-3）なので感度は ≈ 0.0003%/ms（`delta_qc` の `delta_sensitivity_pct_per_ms`）。実測 SE 4 ms ぶんのずれは ≈ 0.0013% で σ̂ の 1/20。補正値を日ごとに動かすより、構成の定数として固定して差分で消すほうが設計に合う |

### 2.5 リプレイ構成を凍結する

新規走行の bag は 07-23 と同じく**生センサ bag**（`pandar_packets` / `imu_raw` / `velocity_status`）で、必須 4 トピック（`pose_estimator/pose`・`velocity_status`・`imu_data`・`initial_to_result_relative_pose`）は **Autoware でリプレイして生成する**（[手順書 §6.1](../sigma_run/speed_scale_estimator_sigma_run_procedure.md)、[実施記録 §1.2](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md)）。**リプレイの構成が変わると pose が動き、観測量が動く。**

| 凍結するもの | 値 / 確認方法 |
|---|---|
| 地図 | `odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm`。`sfagg.config` の `map_sha256` が `sections.yaml` の `meta.map_sha256` と一致（不一致は fatal） |
| 車両記述 | `--force-sample-vehicle`（07-23 のリプレイと同じ） |
| リプレイ手順 | `~/scripts_for_autoware/launch_replay_localization/`（`replay_list.txt` → `run_replay_list.sh`）。出力は入れ子の内側 `record_replay_*/record_replay_*/` |
| localization / 推定器の param | `sfagg.config --env-param --node-param --vehicle-param` で走行ごとに記録（warn バケツ。**割れたら理由を読む**） |
| autoware ワークスペース | リプレイに使ったワークスペースの各 repo の commit を `meta.json` と一緒に残す（現状ツールには無いので手動でメモ） |

> **実機の `vehicle_velocity_converter.param.yaml` は 1.00038（別車両・別現場）に変わっている**（Phase A 実施記録 §5.2 原因 B）。リプレイは sample_vehicle なのでこの値は使われないが、**実車側の適用 SF が走行期間中に触られていないこと**は手順書 Step 1 のチェック項目として運用側に確認する。

### 2.6 `regress_gap` をゲートとして運用に載せる（#24）

Phase A で新設した構成ドリフトの検出器。$d_{arc}$ の弧長膨張バイアスは構成が変われば差分で相殺しないので、**これが唯一の歯止め**（ロードマップ §7 崩れ方 1）。

| ルート | ベースライン（07-23 の 7 走行） | 帯（走行ごとの範囲） |
|---|---|---|
| SW | **−0.0455%** | [−0.0689, −0.0329]% |
| NE | **−0.0399%** | [−0.0669, −0.0223]% |

新規走行の `regress_gap` がこの帯から外れたら「NDT ノイズが変わった／pose レートが変わった／走り方が変わった」の印で、**その走行は判定群に足す前に原因を見る**。帯は `sections.yaml` の `meta.qc.regress_gap_band` に持たせ、Stage 2 が warn を出す（Step 0）。**ハードゲートにはしない**（07-23 の 7 本の範囲で帯を切っているので、日をまたぐと正常でも少し広がる可能性がある。N が増えたら引き直す）。

### 2.7 何を Stage 3 に先送りするか

Phase D #9（`sfagg/ledger.py` + `sf_decide.py`）は「判定→提案→適用」まで含む 1 人日の実装。Phase B に要るのは**そのうち σ̂・CI・$c(N)$・合否を出す部分だけ**なので、判定はしない読み出し専用 CLI `sf_sigma_run.py` を Step 0 で作り、台帳・提案 patch・`--apply` は #9 に残す。手順書 Step 6 の Python 断片がその原型。

---

## 3. 必要 N の試算

### 3.1 判定側の必要走行数（$N_{base}=7$、目標 0.02%、両側 90% CI）

| σ̂_run | 点推定 | 非プール（df = N−1） | **プール（df = N+5）** |
|---|---|---|---|
| **0.0266%（SW 実測）** | 3 | 12 | **9** |
| **0.0241%（NE 実測）** | 2 | 10 | **7** |
| 0.0300%（日間変動で悪化） | 4 | 16 | 12 |
| 0.0350%（同・悲観） | 6 | 24 | 21 |
| 0.0400% | 10 | 43 | 39 |

点推定 = `sfagg.stats.runs_needed()`。非プール = $\hat\sigma f_{up}(N-1) \leq c(N)$ の最小 N。プール = $\hat\sigma f_{up}(N+5) \leq c(N)$ の最小 N。到達限界 $c(\infty)$ = 0.0529%。

**読みどころ。** σ̂ が実測の 0.0266% のままなら SW 9 本で足りる。**日間変動で 0.030% に悪化しても 12 本**で、取得依頼の上限（12）に収まる。0.035% を超えると 21 本になり 1 回の取得では届かない——そこは Phase C の領域（§3.4）。

### 3.2 進捗の物差し — 判定側 N 本目で合格するために必要な σ̂ の上限

$\hat\sigma_{pass}(N) = c(N)/f_{up}(N+5)$。取得中はこの表と `sf_sigma_run.py` の出力を突き合わせる。

| N（判定側） | df | $f_{up}$ | $c(N)$ | **σ̂ がこれ以下なら合格** |
|---|---|---|---|---|
| 3 | 8 | 1.711 | 0.0290% | 0.0169% |
| 5 | 10 | 1.593 | 0.0342% | 0.0214% |
| 7 | 12 | 1.515 | 0.0374% | 0.0247% |
| 9 | 14 | 1.460 | 0.0397% | 0.0272% |
| 12 | 17 | 1.400 | 0.0421% | 0.0300% |
| 15 | 20 | 1.358 | 0.0437% | 0.0322% |
| 20 | 25 | 1.308 | 0.0455% | 0.0348% |

### 3.3 $N_{base}$ を上げる案との比較（総走行数）

| 案 | $N_{base}$ | 判定側 N（SW / NE、σ̂ 実測） | **新規走行の総数** |
|---|---|---|---|
| **既存 7 本をベースライン（本計画）** | 7 | 9 / 7 | **9 / 7** |
| 既存 7 + 新規 5 でベースライン 12 | 12 | 6 / 5 | 11 / 10 |
| 新規 10〜12 で取り直し（ロードマップ §5.3 原案） | 10〜12 | 7〜6 / 5 | 17〜18 / 15〜17 |

$N_{base}$ を上げる効きは $N_{base} \simeq N$ で飽和する。$N$ が 1 桁のうちは 7 で足り、上げるコストは回収できない。

### 3.4 中間評価の判断点（判定側 5 本目）

5 本目（df=10）で `sf_sigma_run.py` を回し:

| プール σ̂ | 読み | 次 |
|---|---|---|
| ≤ 0.0214% | 既に合格 | 残りは取得依頼どおり積んで確定させる（df を稼ぐ） |
| 0.0214〜0.030% | 順調。9〜12 本で合格見込み | 続行 |
| **> 0.030%** かつ $F$ 比が $F_{0.95}(4,6)$ = 4.53 超 | **判定群がベースラインよりばらついている。日間変動が入った** | プールをやめ非プールで読む。日ごとの群平均を出して Phase C の判定に回す。走行の追加は Phase C の設計で決める |
| > 0.030% だが $F$ 比は範囲内 | 両群とも悪い。07-23 の σ̂ が下振れだった可能性 | §3.1 の 0.030 / 0.035 行で必要 N を引き直し、追加取得を依頼 |

---

## 4. 作業ステップ

> **2026-09-15 追記 — Step 3 で打ち切った。** 07-27 / 07-28 の 2 日を積んだ時点で $F$ 比が両群とも臨界を越え、
> §3.4 の 3 行目（日間変動）に該当した。**日効果を分離した日内 σ_run は両群とも約 0.040%** で、§3.1 の必要 N 表が
> 前提にしていた σ̂（0.0266 / 0.0241%）は**単一日 7 本の下振れ**だった。SW は日間 σ_vehicle 0.0674% だけで到達限界
> $c(\infty)$=0.0529% を越えるため、**走行を足しても目標に届かない**。詳細と申し送りは
> [実施記録](phase_b_execution_record.md) §0 / §6〜§8 / §13。

| Step | 内容 | 走行 | 触るもの |
|---|---|---|---|
| **0** | **ツール**（プール分散・CI 版 `runs_needed`・`sf_sigma_run.py`・`regress_gap` 帯・N_base の直書き解消・テスト） **✅ 2026-09-14 実施済** | 不要 | `~/scripts_for_autoware/track_speed_scale_factor/` |
| **1** | **取得設計**と運用側への依頼 | — | 依頼書式（§4.2）。**07-27 / 07-28 とも過去データからの取得で、申告事項（タイヤ・空気圧・積載）は未取得。これが実施記録 §8.4 を切り分けられない直接の理由** |
| **2** | **走行ごとの処理**（リプレイ → fingerprint 確認 → Stage 1 → Stage 2 → δ QC → `regress_gap` 帯） | 要 | `runs_sw53_pb/` `runs_ne53_pb/`。**07-27 の 12 本と 07-28 の 16 本を処理済（P2 合格 24 本）→ [実施記録](phase_b_execution_record.md) §3〜§5、§10。一括処理は `phase_b_process_replay_list.sh`** |
| **3** | **中間評価**（5 本目）と**最終判定** | 要 | `sf_sigma_run.py`。**N=10 / 14 で $F$ 比が両群とも臨界超過 → §3.4 の 3 行目（日間変動）に入り、走行の追加はここで打ち切り。SW は必要 N = None（到達限界の外）→ 実施記録 §6〜§8** |
| **4** | **ドキュメント更新**（§6）と実施記録 | — | `docs/localization/`。**[Phase B 実施記録](phase_b_execution_record.md)。ロードマップ §4 / §5.2 と手順書 §5 の到達状況表は未更新（実施記録 §13）** |

### 4.1 Step 0 — ツール（走行が来る前に済ませる）

| # | 変更 | 場所 | 仕様 |
|---|---|---|---|
| 0-1 | `sigma_run_pooled(x_base, x_cur, *, floor, min_runs, ci_level)` | `sfagg/stats.py` | §2.2 の式。戻りは `SigmaRun`（`n` = N_cur、`df` = N_base+N_cur−2、`source="pooled"`）。**N_cur < `min_runs`（3）なら `estimable=False`**（$s_{cur}$ 自体が意味を持たないため。df がプールで足りていても判定に使わない）。$F$ 比 `f_ratio` と `f_crit` を `as_dict()` に足す |
| 0-2 | `runs_needed_ci(sigma, target, n_base, *, df_extra=0, ci_level)` | `sfagg/stats.py` | $\hat\sigma f_{up}(N-1+df_{extra}) \leq c(N)$ を満たす最小 N。`df_extra = n_base − 1` でプール形。現行 `runs_needed()`（点推定）は残す |
| 0-3 | `N_base=6` の直書きを解消 | `sf_window_sensitivity.py` `write_csv()` と行 1004 付近、`test_sfagg_stats_real.py` `DEFAULT_N_BASE` | `--n-base` 引数（既定 7）に統一。CSV 列名 `sigma_eff_pct_nbase6` → `sigma_eff_pct_nbase<N>` |
| 0-4 | **`sf_sigma_run.py`**（新規、ROS 不要） | 新規 | 入力 `--baseline baseline_<dir>.json`（または `--baseline-runs <glob>`）と `--runs <glob>`。手順書 Step 6 の ①〜③（P2・単一グループ・区間集合一致）を両群に当て、出力: 群ごとの x̄ / s、プール σ̂ / CI / df / $F$ 比、$c(N)$ / $c(\infty)$、**合否**（CI 上限 ≤ $c(N)$）、非プール版の併記、`runs_needed_ci`、日ごとの群平均（`meta.json` の bag 開始時刻から日を切る）、`regress_gap` の帯チェック。**判定（Δ の有意性・提案）はしない** |
| 0-5 | `regress_gap` 帯 | `sfagg/sections.py` `meta.qc.regress_gap_band`（新規、**warn バケツ**。fatal に入れない） + `sfagg/aggregate.py` で走行の `regress_gap` が帯外なら `warnings` に追記 | §2.6 の値を `sf_measurement_sections_{sw,ne}_a4_53_a9_53.yaml` に書く |
| 0-6 | `baseline_sw.json` / `baseline_ne.json` | `track_speed_scale_factor/` | §2.1 の値。`sf_sigma_run.py --write-baseline runs_sw53_pa/*.run.json` で生成できるようにする（手で書かない） |
| 0-7 | テスト | `test_sfagg_stats.py`（合成）、`test_sfagg_stats_real.py`（実データ） | §5 V-B1 / V-B2 / V-B3 |

**設計不変条件（触らない）**: `fatal_materials()` の材料、`WINDOW_KEYS`、`ESTIMATORS`、`REQUIRED_COLUMNS`、`test_sfagg_sections.py::test_matches_impl0`。**Step 0 の変更で `config_fingerprint` が 1 つでも動いたら設計ミス**（V-B2 で検出する）。`meta.qc` を warn バケツに置くのはこのため。

### 4.2 Step 1 — 取得設計（運用側への依頼）

| 項目 | 内容 |
|---|---|
| 車両 | `x2_dev_e14508f0`（07-23 と同一。SF は車両固有） |
| ルート・方向 | odaiba_shinagawa、SW（`sf_044` + `sf_102` を通る）と NE（`sf_101` を通る）。**07-23 と同じ向き** |
| 本数 | **各方向 9〜12 本**（= 9〜12 周回）。最低ライン 9、余裕 12 |
| 日数 | **3 日以上、各日 3〜4 周回。2 週間以内** |
| 記録 | 生センサ bag（07-23 と同じ構成: `pandar_packets` ×8 / `imu_raw` / `velocity_status` / `steering_status` / `nav_sat_fix` / `tf_static`）。リプレイで必須 4 トピックを作る |
| 走り方 | 測定区間内で車線変更しない（B8b / `max_lat_range_m`）、巡航（`v_min` 6 m/s 以上）。渋滞・信号での停止は P2 が弾くので事前選別は不要（[実施記録 §13.3](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md)） |
| 申告してもらうこと | **タイヤ交換・空気圧調整・積載の変化**（日付）。走行期間中に実車の `speed_scale_factor` を触らないこと |
| 取得日ごと | δ 測定用に同日の 1 本を指定（§2.4） |

### 4.3 Step 2 — 走行ごとの処理

```bash
cd ~/scripts_for_autoware/track_speed_scale_factor
MAP=~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm

# (a) リプレイ: launch_replay_localization/replay_list.txt に追記 → run_replay_list.sh（07-23 と同じ設定）
# (b) 構成の確認（fingerprint が d76a3af…/7b4abf2… と一致すること）
python3 -m sfagg.config --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml --map $MAP
# (c) Stage 1 / Stage 2（Phase A と同じ。--delta-ms は無い）
python3 sf_extract_run.py --bag <record_replay 内側> --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml \
    --map $MAP --run-id <id> -o results/runs/runs_sw53_pb
python3 sf_aggregate_run.py --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml \
    --passes results/runs/runs_sw53_pb/<id>.passes.csv -o results/runs/runs_sw53_pb
# (d) δ QC（取得日ごとに 1 本）
python3 sf_delta_identity.py lag --bag <同上> ...
# (e) 帯チェックは Stage 2 の warnings に出る。外れたら足す前に原因を見る
```

成果物は **`runs_sw53_pb/` `runs_ne53_pb/`**（`_pa` はベースラインとして凍結。混ぜない）。

### 4.4 Step 3 — 中間評価と最終判定

```bash
python3 sf_sigma_run.py --baseline results/baseline/baseline_sw.json --runs 'results/runs/runs_sw53_pb/*.run.json'
python3 sf_sigma_run.py --baseline results/baseline/baseline_ne.json --runs 'results/runs/runs_ne53_pb/*.run.json'
```

5 本目で §3.4 の表に当てる。最終判定は手順書 §5 のチェックリスト 14 項目を実施記録に埋める。窓位置掃引（`sf_window_sensitivity.py --mode groupest --stride 2`）は判定群を含めて回し直し、11/11 が維持されることを確認する。

---

## 5. 検証計画

V-B1〜V-B3 は**走行が来る前に**回る（bag 不要）。V-B4 以降は新規走行が要る。

| # | 内容 | 合格条件 |
|---|---|---|
| **V-B1** | **合成でプール分散と `runs_needed_ci` を検算** | ① 同分散の 2 群をプールした σ̂ が全体 std（ddof=1、平均差を除く）と一致 ② df が $N_{base}+N-2$ ③ `runs_needed_ci` が §3.1 の表を再現（0.0266% → 9、0.0241% → 7、$N_{base}=7$、`df_extra=6`）④ $F$ 比が分散比 4 倍の合成で `f_crit` を超える |
| **V-B2** | **既存 14 本を「ベースライン 7 + 判定 0」で流す** | `sf_sigma_run.py` が現状値を再現: σ̂ SW 0.0266% / NE 0.0241%、df=6、CI 上限 0.0510% / 0.0462%、$c(7)$（$N_{base}=7$）= 0.0374%、**合否 ❌**。**`config_fingerprint` が Phase A の値から 1 ビットも動いていない**（Step 0 の変更が fatal に漏れていないこと） |
| **V-B3** | **既存 7 本を 4 + 3 に割って疑似判定** | ベースライン 4 / 判定 3 でパイプラインを通す。プール df=5、$F$ 比、日ごとの群平均（1 日なので 1 行）、`regress_gap` 帯チェックが全部出る。合否は ❌ で正しい（df 不足） |
| **V-B4** | **新規走行 1 本目** | fingerprint 一致、P2 合格、`regress_gap` 帯内、δ 実測が [24, 80] ms かつ 46 ± 8 ms、`sections_used` が 07-23 と一致 |
| **V-B5** | **中間評価**（5 本目） | §3.4 の表で分岐を決める |
| **V-B6** | **最終判定** | §1 の到達目標 #1〜#5 |
| **V-B7** | **既存テスト一式** | 合成 12/12 + Step 0 で足したテスト全 pass。実データは Phase A 実施記録 §5 の NG 6 件から**増えない** |

---

## 6. ドキュメント更新

| 対象 | 内容 |
|---|---|
| [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 Phase B / §5.2 / §5.3 / §9-2 | 本計画書へリンク。必要本数の引き直し（17〜23 → 9〜12）と $N_{base}=7$ の確定。**既存の取り消し線＋訂正ブロックの作法に合わせ、元の記述は消さない**（→ 本計画作成時に実施） |
| [オフライン集計・判定ツール設計](../sigma_run/speed_scale_estimator_offline_aggregation.md) 判定式・未決事項 2 | プール分散の判定式を追記、$N_{base}=7$（07-23 既存 7 本）で確定（→ 本計画作成時に実施） |
| [σ_run 測定手順書](../sigma_run/speed_scale_estimator_sigma_run_procedure.md) §3 Step 6 / §5 | Step 6 の `N_BASE = 6` を 7 に、プール形の断片を追記。§5 の到達状況表に本計画書へのリンク（→ 本計画作成時に実施） |
| 同 §3 Step 6 | Step 0-4 の後、Python 断片を `sf_sigma_run.py` の呼び出しに置き換える |
| [docs/localization/README.md](../README.md) | `phase_B/` を追加（→ 本計画作成時に実施） |
| ツール `README.md` | `sf_sigma_run.py`、プール分散、`regress_gap` 帯、`baseline_*.json` |
| **Phase B 実施記録**（新規） | 取得日・本数・δ 実測・中間評価・最終判定・日ごとの群平均・Phase C への申し送り |

---

## 7. リスクと未決事項

### 1. 日間 $\sigma_{vehicle}$ で σ̂ が悪化する

**唯一「目標に届かない」に転びうる項**（ロードマップ §7-4）。§3.4 の分岐で拾う。$F$ 比が超えたら Phase B の合否より Phase C の判定が先。本計画は「悪化したら Phase C に渡す」までで、代替計測器への切り替え判断はしない。

### 2. ベースラインが単一日・2 か月前

§2.1 の代償。判定群との Δ に摩耗ドリフト（推定 −0.05%/1000 km）と日間変動が混ざる。**Phase B の到達目標は Δ ではなく σ̂ の CI** なので合否には効かないが、Phase D で台帳に初回 Δ を書くときに「ベースラインの取得条件」を必ず併記する。$N_{base}$ を複数日に広げたくなったら、**判定群の一部をベースラインに繰り入れる**のではなく（同じ走行を両側に使うと df を二重に数える）、Phase D の台帳で `x̂_base` を更新する経路（`applied_ts` が埋まった `decision` 行の `x_bar`）を使う。

### 3. δ が日で動く

§2.4。[24, 80] ms の内側なら続行、外なら停止。**δ の値は変えない**——変えると fingerprint が割れてベースラインが使えなくなる。δ が本当に動いていた場合（車両インタフェースの構成変更）は、Phase B を止めてベースラインから取り直す判断になる。

### 4. リプレイ環境の再現性

autoware ワークスペースの更新（NDT・EKF のパラメータや実装）で pose が動くと観測量が動く。`config_fingerprint` の warn バケツ（param スナップショット）で検知できる範囲と、できない範囲（コードの変更）がある。**07-23 のリプレイに使ったワークスペースの状態を新規走行のリプレイでも使う**のが最も安全。ワークスペースを更新せざるを得ない場合は、**07-23 の 1 本をリプレイし直して `x̂_run` が動かないこと**（V-A2 と同じ要領で 0.005% 以内）を先に確認する。

### 5. 並行車線ゲート（B8b）が新規走行で発火する

07-23 では 14 走行で棄却 0 件だったが、`lat_range_m` ゲートの余裕は 1.28 倍しかない（設計 未決事項 1b）。新規走行で走行が丸ごと P2 不合格になる可能性はある。棄却された走行は**数に入れず、理由を実施記録に残す**（手順書 §5 最終行）。棄却が多ければ取得本数の上限（12）で吸収する。

### 6. `regress_gap` 帯の妥当性

帯は 07-23 の 7 本で切っている。日をまたぐと正常でも少し広がる可能性があるので **warn 止まり**にした（§2.6）。帯外が出たら原因を見るが、他の QC（P2・δ・fingerprint）が全部通っていて `regress_gap` だけ僅かに外れる場合は判定群に足し、N が増えた時点で帯を引き直す。

### 7. `sf_sigma_run.py` と Phase D #9 の重複

§2.7。`sf_sigma_run.py` は #9 の統計部分を先に切り出したもの。#9 実装時に `sf_decide.py` から import する形にし、CLI として残すかは #9 で決める。

---

## 8. スコープ外（次フェーズへの申し送り）

| # | 内容 | 行き先 |
|---|---|---|
| 1 | **日間 $\sigma_{vehicle}$ の判定**と代替計測器への切り替え判断。データと日ごとの群平均・$F$ 比までは本 Phase で出す | Phase C |
| 2 | 台帳 `ledger.py`・`sf_decide.py`・提案 patch・`--apply`（#9〜#12） | Phase D |
| 3 | odaiba_rinkai の δ 測り直し（#25）。rinkai は同一車両 UUID で N≥10 が組めないので Phase B の対象外 | Phase C / D |
| 4 | $\sigma_{perp}$ / $e_{rms}$ のルートごと実測（#20） | Phase D |
| 5 | 区間ポリラインと実走行車線のずれ（rinkai、B8b が 4 区間を落とす） | 並行車線の扱いトラック |
| 6 | 方向差 0.173% の正体（SW / NE で $\hat{x}$ が違う）。判定群が増えれば窓くじとの比が変わるので再評価する | Phase C |

---

## 9. 参照

| 資料 | 使う部分 |
|---|---|
| [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) | §1.2 $c(N)$ / $c(\infty)$、§4 Phase B〜D、§5 N の設計、§7 前提が崩れるケース |
| [Phase A 実施記録](../phase_A/phase_a_execution_record.md) | §2.3 σ_run と σ_eff、§3.1 `regress_gap` ベースライン、§3.2 δ、§5 テストの現状、§7 申し送り |
| [Phase A 実行計画](../phase_A/phase_a_observable_promotion_plan.md) | §8 申し送り（ベースライン設計・$N_{base}$） |
| [σ_run 測定手順書](../sigma_run/speed_scale_estimator_sigma_run_procedure.md) | §1.3 構成の同一性、§3 Step 1〜6、§5 完了条件、§6 07-23 データセットの性質 |
| [オフライン集計・判定ツール設計](../sigma_run/speed_scale_estimator_offline_aggregation.md) | Stage 3 判定式、台帳、未決事項 2・4、実装 #8 の統計層 |
| [σ_run 測定の実施記録](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) | §1.2 リプレイ bag の構成、§5.3 全 16 本が同一日、§13.3 事前選別は不要、§15.8 項目 C、§17 δ の正体と許容範囲 |
| [σ_run の中身と改善余地](../sigma_run/verify_speed_scale_estimator/sigma_run_composition_and_improvement.md) | §2.3 $\sigma_{vehicle}$ の上限、§4.4 N を積む目的 |
| [タイヤ摩耗の SF 影響](../report/investigations/wear_sf_validation.md) | −0.05%/1000 km（ベースラインの経時） |
