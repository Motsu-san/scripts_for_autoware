# Phase A 実行計画 — 観測量の昇格（`regress_arc` + δ 補正）

> **作成**: 2026-09-11
> **位置づけ**: [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) §4 の **Phase A** の実行計画。
> **対象ツール**: `~/scripts_for_autoware/track_speed_scale_factor/`（本リポジトリ）
> **前提**: [実施記録 §18](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) の採用判断（ユーザー確認済み）と、[σ_run の中身と改善余地 §5](../sigma_run/verify_speed_scale_estimator/sigma_run_composition_and_improvement.md) の推奨順序。
> **状態**: **実施完了（2026-09-11）。** 結果は [Phase A 実施記録](phase_a_execution_record.md)。
> 本計画書は**着手前の設計判断の記録として据え置く**（実測で変わった点は実施記録側に書く）。
>
> **実施で変わった点 2 つ**（詳細は実施記録 §0 / §3.5 / §2.2）:
> - **到達目標 #4 の判定値は単一窓では満たせない。** SW +0.012% / NE −0.007% は **11 窓位置の平均**で、
>   窓位置ごとの 1σ は 0.028% / 0.069% ある。条件を「11 窓位置の平均で一致し、単一窓はその窓くじの範囲に入る」に書き直した
> - **V-A2 の「許容差を先に固定する」段取りは回帰では不要だった。** 回帰は窓の内側の pose だけで決まるので
>   窓外アンカーの欠落に影響されず、本番とオラクルが中央値 0.000% で一致する（端点は 0.03〜0.24%）

---

## 0. 要約

**やること**: 検証用スクリプト `sf_window_sensitivity.py` で最良と確認済みの **`regress_arc`（窓内の全 pose で $\Sigma\lVert\Delta p\rVert$ の累積を車輪積分距離に OLS した傾き）** と **δ 補正（45.9 ms）** を、本番パイプライン `sfagg` の**観測量そのもの**に昇格させる。

| | 内容 |
|---|---|
| **変わるもの** | 走行代表値 $\hat{x}_{run}$ の定義。`config_fingerprint` が割れる。ベースラインは取り直し |
| **変わらないもの** | **窓の切り方**（`_window_from_block`）、区間集合、重み（長さ比）、P2 ゲートの構造。絶対 $\hat{x}$ の値も **SW +0.012% / NE −0.007%** しか動かない |
| **走行取得** | **不要。** 既存の `runs_sw53/` `runs_ne53/` `runs/` の `trace.csv.gz` / `passes.csv` だけで検証まで回る（bag を開かない） |
| **得られるもの** | σ_run が SW 0.0733 → **0.0292%** / NE 0.0573 → **0.0325%**、σ_eff が **0.0162% / 0.0181%**（N=7, N_base=6）で**目標 0.02% の下**に入る。かつ**窓位置掃引の 11 窓位置すべてで `runs_needed` が有限**になり、初めて単一の値として読める |

**なぜ今やるか** — レバー 1（$D\sqrt{S}$ を伸ばす）と項目 H（odaiba_rinkai で N を積む）が実施不能と確定したので、「`config_fingerprint` を割るタダの機会（区間集合の変更）を待つ」という戦略は成立しない。**待っても機会は来ないので、意図的に割る。**

> **重要な発見（本計画の設計判断）** — `regress_arc` は既に動くプロトタイプがあり、δ 補正の関数も既に `sfagg` 側にある。**本作業の実体は「新規実装」ではなく「既存プロトタイプの移植」と「δ を QC から観測量へ格上げすること」**である。後者は `sfagg/observable.py` が明文で禁じている 3 つの不変条件を反転させる作業なので、**コメントとテストの書き換えが変更の主戦場**になる。

---

## 1. 到達目標（完了条件）

| # | 条件 | 判定値 |
|---|---|---|
| 1 | 本番パイプライン（Stage 1 → Stage 2）で σ_run が再現する | **SW 0.0292% / NE 0.0325%** |
| 2 | σ_eff が目標を下回る（N=7, N_base=6） | **SW 0.0162% / NE 0.0181%** ≤ 0.02% |
| 3 | 窓位置掃引で `runs_needed` が有限になる窓位置の割合 | **SW 11/11 / NE 11/11** |
| 4 | 絶対 $\hat{x}$ の動きが想定内（endpoint 比） | **SW +0.012% / NE −0.007%** |
| 5 | `config_fingerprint` が旧構成と**割れている**ことを機械的に確認できる | 新旧で digest 不一致・`mixed_config` が検出される |
| 6 | 既存テスト一式が（更新後に）通る | §5 の 9 本を更新して全 pass |
| 7 | ドキュメント（完了条件・設計・ロードマップ）が更新されている | §6 |

**この 7 つが揃った時点で Phase A 完了**、Phase B（N を積んで CI 上限で示す）に進む。

---

## 2. 変更の設計

### 2.1 いまの実装がどうなっているか（調査結果）

| 対象 | 場所 | 現状 |
|---|---|---|
| $\hat{x}$ の計算 | `sfagg/observable.py:429` | `"x_hat_arc": d_arc / d_wheel` と**辞書リテラル内にハードコード**。推定量の差し替え口は無い |
| 分子・分母 | 同 `:367-371` | `d_arc = arc_length(pts)`（境界補間した端点を含む pose 列の弧長）／`d_wheel = integrate_velocity(...)`（台形則 + 両端の線形内挿） |
| 窓の確定 | `sfagg/sections.py:665 _window_from_block` | `cross()` が $s$ 境界を横切る点を線形補間して `p_entry` / `p_exit` / `t_entry_ns` / `t_exit_ns` を作る。**observable はこれを消費するだけ** |
| δ 補正 | `sfagg/observable.py:536-578` | 関数（`delta_bias_frac` / `delta_correct` / `delta_sensitivity_pct_per_ms`）は**既にある**。ただし直上のコメントが 3 つの不変条件を明文で課している（下記） |
| δ の適用 | `sfagg/aggregate.py:564 delta_qc()` → `:825` | `run.json` の `delta_qc` キーに**併記するだけ**。`x_hat_run` にも `p2_verdict` にも `config_fingerprint` にも効かない |
| fatal digest | `sfagg/config.py:461 fatal_materials()` `:476-478` | `AggregationParams` の**全 dataclass フィールド**を `aggregation` として digest に入れる |
| 走行代表値 | `sfagg/aggregate.py:456` | `ESTIMATORS = ("arc", "chord")` / `_ESTIMATOR_COLUMN = {"arc": "x_hat_arc", ...}` ——**列を選ぶだけで計算はしない** |

**`observable.py:536-556` が課している 3 つの不変条件**（今回これを反転する）:

```
# δ 補正 (実装 #4)。**QC であって観測量ではない**
#   * `x_hat_arc` / `x_hat_chord` を**上書きしない**
#   * 採否 (P2 / Stage B) に**一切効かせない**
#   * `config_fingerprint` の材料に**入れない**
```

**この制約が置かれた理由は「δ の正体が未確定」だったこと**だが、[§17](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) で δ は車両側の CAN 到着時刻 stamp に由来すると確定し、**物理的な正当化は済んでいる**。残っていた唯一の理由（版管理）を、本 Phase で意図的に引き受ける。

### 2.2 既に動くプロトタイプがある

| 対象 | 場所 |
|---|---|
| 回帰の材料づくり | `sf_window_sensitivity.py:756 pose_wheel(tr, s_lo, s_hi, min_poses=10, depvar)` |
| OLS（切片あり）の傾き | 同 `:837-839` — `A = np.column_stack([wd, np.ones_like(wd)]); lstsq(A, sm)[0][0]` |
| `_arc` 分岐 | 同 `:770-774` — `sm = cumsum(hypot(diff(x), diff(y)))`（`depvar="arc"`） |
| δ の適用位置 | 同 `:347-349` — **区間ごとに `delta_correct` を当ててから長さ加重平均** |

プロトタイプは `arc_length` / `integrate_velocity` / `velocity_at` を **`sfagg.observable` から import して使っている**（「分母の流儀を書き写すと気づけないズレが入るため」）。移植でもこの 3 つはそのまま使う。

### 2.3 分子は `d_arc` を保つ（`regress` ではなく `regress_arc`）

| 分子 | バイアス | 性質 |
|---|---|---|
| $d_{arc}=\Sigma\lVert\Delta p\rVert$（現行・採用） | **+0.017%** pose ノイズによる弧長膨張 | **localization 構成依存。構成が変われば差分で相殺しない** |
| `s_along`（区間ポリラインへの投影） | **−0.026%** 実際の蛇行を射影で落とす | 走者・ルート依存で場所固定寄り。**同一ルートの差分では相殺する** |

**車輪は実経路（蛇行込み）を回すので、分子として正しいのは $d_{arc}$。** `regress`（投影分子）は QC 併記に回し、**`regress` − `regress_arc` の差を構成ドリフトの検出器として使う**（ルート固有: odaiba_shinagawa −0.040/−0.043%、odaiba_rinkai −0.028%）。

### 2.4 設計判断 ① — 推定量は列を足す。`x_hat_arc` は残す

`compute_pass()` が **endpoint / regress_arc / regress を全部計算**し、`PASSES_COLUMNS` に列を足す。`x_hat_arc`（endpoint）は**消さずに QC 列として残す**。

| 理由 | |
|---|---|
| ファイル自体で新旧が区別できる | 列の有無で判別でき、旧 `passes.csv` を誤って混ぜても `REQUIRED_COLUMNS` で止まる |
| QC 併記がタダになる | §2.3 の検出器（`regress` − `regress_arc`）と、endpoint との対比が同じ行から取れる |
| 後から選び直せる | `endavg_arc` は SW では最良（0.0258%）だが NE で 7/11 に崩れる。**区間長・pose 密度で最良の推定量が変わる可能性が残っている**ので、計算だけしておく |

### 2.5 設計判断 ② — fingerprint を割るのは δ だけ。`estimator` は fatal に入れない

`config.py:50` は `estimator` を fatal から**意図的に外している**:

> `estimator` (arc / chord) | Stage 1 は両方を計算するので、ここに入れると **Stage 1 と Stage 2 の digest が原理的に一致しなくなる**。x̂_run の値は estimator で変わるので、Stage 3 は `(config_fingerprint, estimator)` の組でグループ分けすること

**§2.4 のとおり Stage 1 が全推定量を計算するなら、この除外理由はそのまま成立し続ける。** したがって:

| 変更 | 場所 | fatal か |
|---|---|---|
| `estimator` に `regress_arc` を追加 | `aggregate.py:456` `ESTIMATORS` / `_ESTIMATOR_COLUMN` | **fatal に入れない**（既存規約どおり Stage 3 が `(digest, estimator)` で group 分け） |
| **`delta_ms` を追加** | `sections.py:109 AggregationParams` + `:193 WINDOW_KEYS` | **fatal に入る**（`fatal_materials` が全フィールドを読むため自動的に） |

> **これで break が 1 回で済み、既存の設計不変条件（`estimator` は fingerprint を動かさない）を壊さずに済む。**
>
> **break は「フィールドを足した瞬間」に起きる。** `fatal_materials` は `AggregationParams.__dataclass_fields__` を全部読むので、`delta_ms=None` でも digest は動く。δ の値がルート・車両ごとに変われば以後も割れるが、**それは意図した挙動**（δ は構成の定数）。

### 2.6 設計判断 ③ — δ は推定量の後段で当てる

プロトタイプの根拠（`sf_window_sensitivity.py:289-296`）:

> **δ 補正は推定量に依らず後段で当たる** — `dv_over_D` は窓端の速度差 / 車輪距離で、推定量の選び方と独立だから。だから 2 つは合成できる。

**区間ごとに `delta_correct` を当ててから長さ加重平均する順序を守る。** 逆順（平均してから補正）にすると区間ごとの $\Delta v/D$ の違いが潰れる。

**どの列に δ を当てるか** は実装時に決める。推奨は「**補正後の列を正とし、未補正の生値も別列で残す**」——δ の値を後から検算できるようにするため。

### 2.7 移植時に注意する非対称性

| # | 内容 | 対応 |
|---|---|---|
| 1 | プロトタイプ `pose_wheel` は**窓の内側の pose だけ**を使う（strict interior、`min_poses=10`）。本番の窓は境界補間した端点を持つ | **回帰には端点補間は要らない。** ただし重み（`span_m`）・`dv_over_D`・`v_min`・`arc_chord_pct` は**従来どおり窓から取る**（プロトタイプも `estimate_x` は `x_hat_arc` だけを差し替えている） |
| 2 | `trace.csv.gz` からは**窓外のアンカー pose が復元できない** | プロトタイプと本番の**完全一致は原理的に取れない**。差の大きさは既存の `--mode selfcheck` が測っているので、**その値を許容差として先に固定してから**一致検証する（→ V-A2） |
| 3 | `min_poses=10` を下回る窓は推定不能 | `found=False` にするか nan を出すかを決め、`x_hat_finite` ゲート（`aggregate.py:378`）の対象列を追従させる |
| 4 | `velocity_status` は同値 2 重 publish で実質 50 Hz | 回帰は pose ごとに `integrate_velocity` を呼ぶので、**台形則の性質（重複 stamp への耐性）を保つこと**。`test_sfagg_observable.py:171 test_duplicate_velocity` が守っている性質 |

---

## 3. 作業ステップ

| Step | 内容 | 触るもの |
|---|---|---|
| **0** | **ツールを版管理下に置く**（前提条件。§7-0） | `~/scripts_for_autoware` |
| **1** | 回帰推定量を実装、`PASSES_COLUMNS` 拡張、δ を観測量に適用。`:536-556` のコメントを書き換え | `sfagg/observable.py` |
| **2** | `delta_ms` を `AggregationParams` / `WINDOW_KEYS` / `DEFAULT_AGGREGATION` に追加 | `sfagg/sections.py` |
| **3** | `ESTIMATORS` / `_ESTIMATOR_COLUMN` / `REQUIRED_COLUMNS` / `x_hat_finite` / `delta_qc` を追従 | `sfagg/aggregate.py` |
| **4** | CLI 追従 | `sf_extract_run.py` / `sf_aggregate_run.py` |
| **5** | **検証**（§4） | — |
| **6** | **ドキュメント更新**（§6） | `docs/localization/` |

### Step 0 — ツールを版管理下に置く（着手前に必須）

**`~/scripts_for_autoware/speed_scale_place_dependency/` は git に 1 ファイルも登録されていない**（`git ls-files` が 0 件、ネストした `.git` も無し）。版管理は `tool_version()` の内容 sha256 だけで、**履歴が無い**。

Phase A は `config_fingerprint` を意図的に割る作業なので、**旧観測量を再現できる状態が先に要る。**

```bash
cd ~/scripts_for_autoware
# .gitignore に追加してからコミットする
#   speed_scale_place_dependency/runs*/
#   speed_scale_place_dependency/window_sens/
#   speed_scale_place_dependency/__pycache__/
#   speed_scale_place_dependency/.pytest_cache/
git add speed_scale_place_dependency
git commit -m "chore: snapshot speed_scale_place_dependency before observable promotion"
```

- **コミットするもの**: `*.py`（ツール本体・テスト）、`README.md`、区間定義の `*.yaml` / `*.csv`
- **コミットしないもの**: `runs*/`（実測成果物、数十 MB）、`window_sens/`（ログ）、キャッシュ類
  → **旧観測量の実測ログはディスク上にそのまま残す。** Phase A 後は別 population になるので、再生成せず比較用として保存する

### Step 4 — CLI の方針

| | 方針 |
|---|---|
| Stage 1（`sf_extract_run.py`） | **δ 用の引数は足さない。** δ は `sections.yaml` の `meta.aggregation.delta_ms` 由来（＝構成の属性）にする |
| Stage 2（`sf_aggregate_run.py`） | `--estimator` の選択肢に `regress_arc` を追加。既定値を `arc` から `regress_arc` にするかは要判断（§7-1） |
| `--delta-ms` | **去就を決める**（§7-1）。観測量に昇格した後もそのまま残すと**二重に δ を当てる事故**が起こりうる |

---

## 4. 検証計画 — bag を開かない

全項目が既存の `runs_sw53/` `runs_ne53/` `runs/`（`trace.csv.gz` / `passes.csv`）だけで回る。

| # | 内容 | 合格条件 |
|---|---|---|
| **V-A1** | **合成データで既知 SF を回収**（`test_sfagg_observable.py:136 test_known_sf` の回帰版） | 既知 SF を回収。**許容差は回帰の誤差モデルで引き直す** —— 旧 `1e-7` は端点の 256 ns 量子化を根拠にした値なので流用しない |
| **V-A2** | **オラクル一致** — 同一窓で `sf_window_sensitivity.py` の `regress_arc` と本番 Stage 1 の新列を突き合わせ | `--mode selfcheck` が測る端点アンカー由来の差の範囲内（§2.7-2。**先に許容差を固定してから**回す） |
| **V-A3** | **σ_run の再現** — `runs_sw53` / `runs_ne53` の 7 走行ずつを Stage 1 から通し直す | **SW 0.0292% / NE 0.0325%**（11 窓位置の中央値）、σ_eff **0.0162% / 0.0181%** |
| **V-A4** | **窓位置掃引で 11/11** | `--mode groupest --stride 2` で SW / NE とも 11 窓位置すべて |
| **V-A5** | **絶対 $\hat{x}$ の動き** | endpoint 比で **SW +0.012% / NE −0.007%** |
| **V-A6** | **fingerprint が割れている** | 新旧 digest が不一致。旧 `run.json` と混ぜると `sf_aggregate_run.py` が exit 2（`--allow-mixed-config` が必要） |
| **V-A7** | **odaiba_rinkai で退行しない** | `runs/`（N=2、9 区間）で `runs_needed = 1` / 11 窓位置すべてが維持される（[§18.4](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) のとおり、このルートでは利得ゼロが予測値） |
| **V-A8** | 既存テスト一式が通る（§5 の更新込み） | 全 pass |

### 検証コマンド（オラクル側。既に動く）

```bash
cd ~/scripts_for_autoware/track_speed_scale_factor

# V-A3 / V-A4 の期待値を作っているコマンド（= 既存の実測。再現確認に使う）
python3 sf_window_sensitivity.py results/runs/runs_sw53 --mode groupest --stride 2 \
    --deltas-ms=-,45.9 --estimators endpoint,regress_arc,regress
python3 sf_window_sensitivity.py results/runs/runs_ne53 --mode groupest --stride 2 \
    --deltas-ms=-,45.9 --estimators endpoint,regress_arc,regress

# V-A7
python3 sf_window_sensitivity.py runs --mode groupest --stride 2 --min-n 2 \
    --deltas-ms=-,45.9 --estimators endpoint,regress_arc,regress

# V-A2 の許容差の材料
python3 sf_window_sensitivity.py results/runs/runs_sw53 --mode selfcheck
```

---

## 5. 影響範囲（blast radius）

### 5.1 書き換えが要る既存テスト

| ファイル | 何を固定しているか | なぜ壊れるか |
|---|---|---|
| `test_sfagg_observable.py:208 test_v5_clamp` | golden $\hat{x}$ = `0.9959749935162547` | **確実に動く。**期待値を引き直す |
| 同 `:136 test_known_sf` | `abs(x_hat_arc - sf) < 1e-7`、誤差 ≤ 256 ns 量子化の 2 倍 | 誤差モデルが変わる（→ V-A1） |
| 同 `:293 test_qc_and_trace` | `set(row()) == set(PASSES_COLUMNS)`、`None` を含まない | 列を足すので `_empty_values()` の追従が要る |
| 同 `:419 test_delta_columns` | 「δ 補正は観測量の**外**で当たる」 | **今回の変更の仕様そのもの。**新しい振る舞いの spec に書き換える |
| `test_sfagg_observable_real.py` | `V1_EXPECTED`（9 区間）+ `V1_ROUTE_MEAN = (0.997044, 0.996818)` | 実 bag 由来の golden。**新観測量での値を取り直す** |
| `test_sfagg_aggregate.py:176 test_load` | `tbl.columns == PASSES_COLUMNS`（タプル同一性） | 列追加で壊れる |
| 同 `:375 test_run_value` | `estimator="regression"` を「未知」として拒否することを固定 | **regress_arc を受け付けるように反転** |
| 同 `:758 test_delta_qc` | **「delta_qc 以外は 1 ビットも変わらない」** | **今回反転する中心的な不変条件。**最も慎重に書き換える |
| `test_sfagg_config.py:108 test_fatal_materials` | `aggregation` は `AggregationParams` の全フィールド（コメントは「15 キー」だが**実際は 16、追加後 17**） | フィールド追加で digest が動く |
| 同 `:569 test_groups` | 「`estimator` は fingerprint を動かさない」 | **§2.5 の設計なら維持できる。**通り続けることが設計判断の担保になる |
| `test_sfagg_sections.py:344 test_aggregation_params` | `as_meta()` == `DEFAULT_AGGREGATION` | `delta_ms` を両方に足す |
| `test_sfagg_aggregate_real.py` / `test_sfagg_config_real.py` | 実データの $\hat{x}_{run}$ と digest | 旧 digest 前提。取り直す |

> **`test_sfagg_sections.py:442 test_matches_impl0`（窓ロジックの凍結）は触らない。**
> 窓は変えないので、**このテストが通り続けることが「窓を壊していない」ことの担保**になる。

### 5.2 同じ観測量を計算している別の場所

| 場所 | 内容 | Phase A で触るか |
|---|---|---|
| `rescore_sf_sections_arc.py:434-435` | Stage B（区間の採点）が同じ `d_arc / d_wheel` を持つ。独自の `--delta-ms` QC ブロックもある（`:1135-1147`） | **触らない。**区間の採否は現行観測量のままでよい（採点の相対比較にしか使わない）。ただし**採点と本番で観測量が違う**ことを README に注記する |
| `sf_delta_identity.py` | δ の測定ツール | 触らない |
| `sf_extract_run.py:403` / `sf_aggregate_run.py:97` | `x_hat_arc` を表示するだけ | 表示の追従のみ |

### 5.3 旧成果物の扱い

`runs*/` の `run.json` / `meta.json` は**旧 digest**。新旧を混ぜると `sf_aggregate_run.py` が exit 2 になる（`--allow-mixed-config` が必要）。**再生成せず、比較用としてそのまま残す。**

---

## 6. ドキュメント更新（本 Phase のスコープ内）

| 対象 | 内容 | 対応するツール反映候補 |
|---|---|---|
| [σ_run 測定手順書](../sigma_run/speed_scale_estimator_sigma_run_procedure.md) §5 | 完了条件を[ロードマップ §6](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) の書き換え案に差し替え（「N≥10」→「σ_run ≤ 現 N での許容上限 $c(N)$」、**有限窓位置割合の併記**、**窓くじ 1σ の併記**、**CI 上限の条件**） | #21 / #22 / #8 |
| 同 §0 / §1.3 | 観測量の定義（`regress_arc` + δ）と、`config_fingerprint` に `delta_ms` が入ったことを反映 | #14 / #19 |
| [オフライン集計・判定ツール設計](../sigma_run/speed_scale_estimator_offline_aggregation.md) | 実装 #19 / #14 を完了として追記。**既存の取り消し線＋訂正ブロックの作法に合わせ、元の記述は消さない** | — |
| [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) | Phase A の状態を更新し、本計画書へリンク | — |
| [docs/localization/README.md](../README.md) | `phase_A/` を 3 本目のトラックとして追加 | — |
| ツール `README.md` | 観測量の定義、`--estimator` の選択肢、§5.2 の「Stage B とは観測量が違う」注記 | — |

**窓くじ 1σ の併記について** — $e_{rms}$ は既存の `--mode offset` で出せる（**要 N≥3**）。一方 **$\sigma_{perp}$ を測るコードはリポジトリに存在しない**（`window_sens/kend_rinkai.log` はアドホックなスニペットの出力で、どの `.py` にも残っていない）。したがって Phase A では **$e_{rms}$ ベースの併記まで**とし、$\sigma_{perp}$ の実装（#20）は次フェーズに送る（§8）。

---

## 7. リスクと未決事項

### 0. ツールが版管理外（着手前に解消する）

§3 Step 0 のとおり。**これが済むまで Step 1 に入らない。**

### 1. `--delta-ms` の去就 —— 二重補正の事故

観測量に昇格した後も Stage 2 の `--delta-ms` をそのまま残すと、**構成の δ と CLI の δ が二重に当たる**。取りうる案は 3 つ:

| 案 | 内容 | 評価 |
|---|---|---|
| (a) 廃止する | Stage 2 から `--delta-ms` を削除 | **最も安全。**ただし「δ を振って感度を見る」用途が失われる |
| (b) 意味を変える | 「構成の δ との**差分**」を渡す引数にする | 感度解析が残るが、**引数名と意味がずれる**ので誤用を招く |
| (c) QC 専用として残す | `delta_qc` だけに効き、観測量には効かないことを明示 | 現行の作りに最も近いが、**同名で意味が二重**になる |

**要判断。** 現時点の推奨は **(a)**（感度解析は `sf_window_sensitivity.py --deltas-ms` が担うので、本番パイプラインに残す理由が薄い）。

### 2. Stage 2 `--estimator` の既定値

既定を `arc`（endpoint）のまま据え置くか `regress_arc` に変えるか。**既定を変えると、明示しないまま回した過去のコマンドが別の値を出す。** 一方、既定を据え置くと「昇格した」と言いながら既定が旧観測量という状態になる。
**推奨: 既定を `regress_arc` に変え、`run.json` の `estimator` 列で必ず判別できるようにする**（既に列はある）。

### 3. `endavg_arc` を採らなかった根拠は残る

SW では `endavg_arc` が最良（0.0258% < `regress_arc` 0.0292%）だが、NE で 7/11 に崩れる。**区間長・pose 密度によって最良の推定量が変わる可能性は残っている。** §2.4 のとおり列としては出しておき、後から選び直せるようにする。

### 4. `regress` − `regress_arc` の差を運用に載せる

§2.3 の検出器。**ベースライン取得時にこの差を記録しておくこと**を運用手順に書く。差がそこから外れたら「NDT ノイズが変わった / pose レートが変わった / 走り方が変わった」の印になる。これは **§2.3 の「$d_{arc}$ は構成依存で差分では相殺しない」という弱点に対する唯一の歯止め**なので、省略しない。

### 5. δ は odaiba_rinkai で測り直していない

45.9 ms は odaiba_shinagawa・2026-07-23・特定車両の値。**rinkai は別車両 UUID・別日**なので、`delta_ms` を構成の属性にする以上は測り直すべき（`sf_delta_identity.py lag`）。Phase A の V-A7 は「退行しないこと」の確認までで、**rinkai の δ 確定は次フェーズ**。

### 6. Stage B（区間採点）とは観測量が違う状態になる

§5.2 のとおり `rescore_sf_sections_arc.py` は endpoint のまま。**区間の採否は相対比較なので実害は無い**と判断しているが、**その判断を明文で残す**こと（後から「なぜ 2 つの観測量があるのか」を再発見する羽目にならないように）。

---

## 8. スコープ外（次フェーズへの申し送り）

| # | 内容 | 行き先 |
|---|---|---|
| 1 | **ベースライン走行の取得設計**（本数・日程・構成の固定） | Phase B |
| 2 | **$N_{base}$ を 6 → 10〜12 に上げる判断**（[ロードマップ §5.3](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md)。必要 N が 17→12 / 23→14 に落ちる） | Phase B（ベースライン設計と同時） |
| 3 | **日をまたいだ $\sigma_{vehicle}$ の測定** | Phase C |
| 4 | **$\sigma_{perp}$ 測定の実装**（#20。リポジトリに無い） | Phase D |
| 5 | **Stage 3 `sf_decide.py` ほか実装 #9〜#12** | Phase D |
| 6 | **代替計測器の成立条件確認**（S1-1c / S1-1d） | 並行トラック |

---

## 9. 参照

| 資料 | 使う部分 |
|---|---|
| [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) | §4 Phase A の定義、§6 完了条件の書き換え案、§5.3 $N_{base}$ |
| [σ_run 測定の実施記録](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) | §18.1 群レベルの判定数字、§18.2 分子の定義、§18.5 採用判断、§17 δ の正体 |
| [σ_run の中身と改善余地](../sigma_run/verify_speed_scale_estimator/sigma_run_composition_and_improvement.md) | §4.2 / §4.3 レバー 2・3、§5 推奨する順序 |
| [σ_run 測定手順書](../sigma_run/speed_scale_estimator_sigma_run_procedure.md) | §0 観測量の定義、§1.3 構成の同一性、§5 完了条件 |
| [オフライン集計・判定ツール設計](../sigma_run/speed_scale_estimator_offline_aggregation.md) | Stage 1/2/3 の役割、判定式、実装順序 |
