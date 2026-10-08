# Phase A 実施記録 — 観測量の昇格（`regress_arc` + δ 補正）

> **実施**: 2026-09-11
> **計画書**: [Phase A 実行計画](phase_a_observable_promotion_plan.md)
> **対象ツール**: `~/scripts_for_autoware/track_speed_scale_factor/`（本リポジトリ）
> **走行取得**: **無し。** 既存 bag 16 本（SW 7 / NE 7 / rinkai 2）を Stage 1 から通し直しただけ
> **状態**: **完了。** 到達目標 7 件のうち 6 件を満たし、1 件（#4）は**判定値の読み方が計画時に誤っていた**ことが分かったので、実測に基づいて条件を書き直した（§3.5）

---

> **用語** — 本稿の $c(N)$ / $c(\infty)$ と「窓位置掃引」は
> [ロードマップ §1.2](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) の定義に従う
> （2026-09-11 に旧称「崖」「窓掃引」から統一）。
>
> - **許容上限 $c(N) = 0.02\%/\sqrt{1/N+1/N_{base}}$** — その走行本数で σ_eff ≤ 0.02% を満たせる
>   σ_run の上限。**越えても走行を足せば届く。** $N$=7, $N_{base}$=6 で **0.0359%**
> - **到達限界 $c(\infty) = 0.02\%\sqrt{N_{base}}$** — 走行を何本積んでも届かなくなる境界
>   （`runs_needed` = `None`）。$N_{base}$=6 で **0.0490%**
> - **窓位置掃引** — 測定窓の長さを変えずに区間内を 2 m 刻みで平行移動し、**11 窓位置**それぞれで
>   σ_run を出すこと（`sf_window_sensitivity.py --mode groupest --stride 2`）。
>   窓の長さを変える「窓長掃引」、両端を詰める「詰め掃引」とは別物

---

## 0. 要約

| | 結果 |
|---|---|
| **σ_run** | SW **0.0713% → 0.0266%**（2.7 倍改善）／ NE **0.0305% → 0.0241%** |
| **σ_eff**（$N=7,\ N_{base}=6$） | SW **0.0148%** / NE **0.0134%** —— 目標 0.02% の**下**（計画時の見込み 0.0162 / 0.0181% より良い） |
| **窓位置掃引の有限割合** | SW **11/11** / NE **11/11**（旧構成は 1/11 と 4/11） |
| **`config_fingerprint`** | 意図どおり割れた。旧 `passes.csv` は必須列が無いので**読み込みの時点で弾かれる**（二重の歯止め） |
| **テスト** | 合成 12 本すべて pass。実データ 6 本のうち 3 本 pass、3 本に計 6 件の NG —— **全件 Phase A 由来ではない**ことを変更前コードで確認済（§5） |

**計画からの最大の差分は 2 つ。**

1. **本番パイプラインの σ_run は、オラクル（窓位置掃引）の中央値より良かった。** 計画の期待値 SW 0.0292 / NE 0.0325% は **11 窓位置の中央値**で、本番が使う窓はその分布の中の 1 つ。実測は SW 0.0266 / NE 0.0241% で、どちらもオラクルの範囲 [0.0160, 0.0395] / [0.0155, 0.0435] の内側に入った。
2. **到達目標 #4「絶対 $\hat{x}$ の動きが SW +0.012% / NE −0.007%」は単一窓では原理的に満たせない。** この数字も **11 窓位置の平均**で、窓位置ごとの 1σ は SW 0.028% / NE 0.069% ある。単一窓の値がそこからずれるのは**窓くじそのもの**であって、退行ではない（§3.5）。

---

## 1. 実装した変更

計画書 §3 の Step 0〜4。**新規実装ではなく、既に動いていたプロトタイプ（`sf_window_sensitivity.py`）の移植**という位置づけは計画どおりだった。

| Step | 内容 | 触ったもの |
|---|---|---|
| 0 | ツールを版管理下に置く | `~/scripts_for_autoware` に `c108204 chore: snapshot ... before observable promotion` |
| 1 | 回帰推定量の実装、`PASSES_COLUMNS` 拡張、δ を観測量に適用、不変条件のコメント反転 | `sfagg/observable.py` |
| 2 | `delta_ms` を `AggregationParams` / `WINDOW_KEYS` に追加 | `sfagg/sections.py` |
| 3 | `ESTIMATORS` / `REQUIRED_COLUMNS` / `x_hat_finite` / `run_value` / `delta_qc` の追従 | `sfagg/aggregate.py` |
| 4 | Stage 1 の表示、Stage 2 の `--delta-ms` 廃止と δ QC の表示 | `sf_extract_run.py` / `sf_aggregate_run.py` |

### 1.1 `passes.csv` に増えた列

```
x_hat_regress_arc       主の観測量。窓内の全 pose で OLS した傾き + δ 補正済み
x_hat_regress           投影分子版（QC 併記）
x_hat_regress_arc_raw   δ 未補正（検算用）
x_hat_regress_raw       同上
regress_gap_pct         (regress − regress_arc)/regress_arc [%] = 構成ドリフトの検出器
regress_n_poses         回帰に入った pose 本数（10 未満なら推定不能 = nan）
regress_intercept_m     切片
regress_resid_rms_m     残差 RMS
delta_ms_applied        Stage 1 が実際に当てた δ [ms]（未設定なら空）
```

`x_hat_arc`（端点）は**値を変えずに残した**。計画書 §2.4 の狙いどおり、これが「窓を壊していない」ことの担保として機能した（§4 の V-A8）。

### 1.2 δ は `sections.yaml` の構成値になった

```yaml
meta:
  aggregation:
    weights: length
    delta_ms: 45.9   # ← Phase A で追加
```

`AggregationParams.delta_ms` は `WINDOW_KEYS`（= fatal）。食い違うと Stage 2 が exit 2 で止まり、

```
! 窓の定義が Stage 1 と違う: delta_ms 45.9 -> 40.0。**観測量が凍結条件で作られていない** (再抽出すること)
```

と名指しする。**Stage 2 の `--delta-ms` は廃止**した（渡すと exit 2 + 移行先の案内）。二重補正の事故を構造的に塞ぐため。感度解析は `sf_window_sensitivity.py --deltas-ms` が引き続き担う。

### 1.3 計画になかった実装判断 3 つ

| # | 判断 | 理由 |
|---|---|---|
| 1 | **`delta_qc` は `*_raw` 列から出発する** | δ は Stage 1 で既に当たっているので、補正後の列を使うと QC 内で**二重に**当たる。`*_raw` + δ が `x_hat_run` を再現するかを `reproduces_x_hat_run` として出し、QC を **what-if から検算に**作り替えた |
| 2 | **`delta_applied_in_observable` は `passes.csv` の `delta_ms_applied` 列で判定する** | 構成の `delta_ms` から推測すると、「構成に δ を足したが再抽出していない `passes.csv`」を当たっているものとして扱ってしまい、検算が素通りする |
| 3 | **`endpoint_gap` は δ 未補正どうしで比べる** | 端点列には δ が当たっていないので、補正後の回帰と突き合わせると δ のぶん（SW +0.015%）が混ざり、**推定量を替えた効果を測れない**。δ 自体の動きは `delta_qc.x_hat_run_shift_pct` が持つ |

### 1.4 `estimator` は fingerprint に入れなかった（計画どおり）

Stage 1 が 4 推定量すべてを計算するので、`estimator` を fatal に入れると Stage 1 と Stage 2 の digest が原理的に一致しなくなる。この既存の設計不変条件は維持した。`test_sfagg_config.py::test_groups` が 4 推定量すべてで fingerprint が動かないことを固定しており、**それが通り続けていることがこの設計判断の担保**になっている。

---

## 2. 検証結果

計画書 §4 の V-A1〜V-A8。**bag は V-A3 / V-A5 / V-A6 / V-A8 でのみ開いた**（Stage 1 を通し直すため）。V-A1 / V-A2 / V-A4 / V-A7 は合成データと `trace.csv.gz` だけで回った。

| # | 内容 | 結果 |
|---|---|---|
| **V-A1** | 合成データで既知 SF を回収 | ✅ **回帰は 1.1e-16（1 ulp）で回収**。端点は 1.3e-8。許容差は 1e-13 に引き直した（§2.1） |
| **V-A2** | オラクル一致 | ✅ **回帰は中央値 0.000% / 最大 0.005%**。端点は中央値 0.029〜0.042% / 最大 0.083〜0.241%（§2.2） |
| **V-A3** | σ_run の再現 | ✅ SW 0.0266% / NE 0.0241%。オラクルの 11 窓位置の範囲の内側（§2.3） |
| **V-A4** | 窓位置掃引で 11/11 | ✅ SW 11/11 / NE 11/11 |
| **V-A5** | 絶対 $\hat{x}$ の動き | ⚠️ **判定値の定義が誤っていた。** 11 窓位置の平均では +0.0123 / −0.0073% と期待どおり。単一窓は +0.059 / −0.036%（§3.5） |
| **V-A6** | fingerprint が割れている | ✅ 3 構成すべてで割れた。旧 `passes.csv` は必須列欠落で先に弾かれる（§2.4） |
| **V-A7** | odaiba_rinkai で退行しない | ✅ `runs_needed = 1` / 11/11 を維持。σ_run はむしろ 0.0091 → 0.0065% に改善 |
| **V-A8** | 既存テスト一式 | ⚠️ 合成 12/12 pass。実データに 6 件の NG（全件 Phase A 由来ではない。§5） |

### 2.1 V-A1 — 許容差を誤差モデルで引き直した

旧テストの `1e-7` は**端点の 256 ns 量子化**を根拠にした値だった（`sfagg.sections.cross()` が補間時刻を float64 の絶対 ns で返すので、1.7e18 ns では分解能が 256 ns に落ちる）。

**回帰は境界補間した端点を使わない。** pose の生 stamp（int64）と台形則だけで決まるので、この量子化は効かない。残るのは `lstsq` を通る float64 の丸めだけで、条件数を掛けても 1e-13 の水準。実測は **1.1e-16（1 ulp）** だった。

同じ合成データに pose ノイズ（縦横 3 cm）を入れて 80 回回すと:

| | 散らばり | 弧長膨張バイアス |
|---|---|---|
| 端点 | 0.0156% | +0.0877% |
| 回帰 | 0.0108% | +0.0876% |

**改善は 1.44 倍**（実測の $k_{end}$ 比 3.55〜3.75 → 2.30〜2.70 cm = 1.3〜1.6 倍と一致）。弧長膨張のバイアスは**両方に同じだけ乗る**——推定量では消えない、分子の流儀の話であることが合成でも確認できた。

### 2.2 V-A2 — 回帰は本番とオラクルがほぼ厳密に一致する

計画書 §2.7-2 は「`trace.csv.gz` からは窓外のアンカー pose が復元できないので**完全一致は原理的に取れない**」と書いていた。これは**端点推定量についてだけ正しい**。

| 群 | 推定量 | \|Δ\| 中央値 | \|Δ\| 最大 |
|---|---|---|---|
| SW | **回帰** | **0.00000%** | 0.00470% |
| SW | 端点 | 0.02929% | 0.08287% |
| NE | **回帰** | **0.00000%** | 0.00117% |
| NE | 端点 | 0.04185% | 0.24070% |

回帰は窓の**内側の pose だけ**で決まるので、アンカーが無いことの影響を受けない。残る 0.005% は、`--mode selfcheck` が `velocity_window_not_covered` で落とす 2 パス（trace の車輪速が窓端を覆っていない）由来。

**つまり「許容差を先に固定してから一致検証する」（計画書 §2.7-2）という段取り自体が、回帰では不要だった。**

### 2.3 V-A3 — σ_run と σ_eff

$\sigma_{eff} = \hat\sigma_{run}\sqrt{1/N + 1/N_{base}}$、$N=7,\ N_{base}=6$ で係数 0.5563、**許容上限 $c(7) = 0.0359\%$**。

| 群 | 構成 | σ_run | σ_eff | 目標 0.02% | `config_fingerprint` |
|---|---|---|---|---|---|
| SW | 旧: endpoint / δ 無 | 0.0713% | 0.0397% | ❌ 2.0× | `cd600fde83a3` |
| **SW** | **新: `regress_arc` + δ** | **0.0266%** | **0.0148%** | ✅ **0.74×** | `d76a3af379db` |
| NE | 旧: endpoint / δ 無 | 0.0305% | 0.0170% | ✅ 0.85× | `00576f1ef9c2` |
| **NE** | **新: `regress_arc` + δ** | **0.0241%** | **0.0134%** | ✅ **0.67×** | `7b4abf21034c` |

x̂_run（新構成）:

- SW: 0.997207 / 0.997910 / 0.997669 / 0.997539 / 0.998010 / 0.997558 / 0.997743（x̄ 0.997662）
- NE: 0.994710 / 0.994646 / 0.994647 / 0.995332 / 0.994948 / 0.994833 / 0.994851（x̄ 0.994853）

> **NE は旧構成でも点推定では許容上限 $c(7)$ の下にいた**（0.0305% < 0.0359%）。ただし窓位置掃引では 11 窓位置中 4 つしか有限にならず、**単一の値として読める状態ではなかった**。Phase A の利得はこちらのほうが本質的である（[ロードマップ §2.1](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) の読み方 2）。

**CI 上限はまだ目標 0.02% を超えている**（SW 0.0283% / NE 0.0256%、$df=6$ の χ² 90% 上限 1.915$\hat\sigma$ 換算の σ_eff）。これは Phase B の仕事で、Phase A のスコープではない。

> **追記（2026-09-17）:** 上の σ̂_run（SW 0.0266 / NE 0.0241%）は 2026-07-23 の単一日 7 本の値。**日をまたいで 3 日で引き直すと日内 σ_run は両群とも約 0.040%**（[Phase B 実施記録 §7](../phase_B/phase_b_execution_record.md)）、5 日・乾きでは SW 0.0399 / NE 0.0390%（[Phase C 実施記録 §12 / §15](../phase_C/phase_c_execution_record.md)）。本稿の数値は当時の 7 本での正しい値として据え置く。

### 2.4 V-A6 — 歯止めは二重に効いている

| 混ぜ方 | 挙動 |
|---|---|
| 旧 `passes.csv` を新構成で読む | `passes.csv に必須列が無い: x_hat_regress_arc` で **exit 2**（`REQUIRED_COLUMNS`） |
| 新 `passes.csv` を δ の違う構成で読む | `窓の定義が Stage 1 と違う: delta_ms 45.9 -> 40.0` で **exit 2**（`WINDOW_KEYS` = fatal） |
| Stage 2 に `--delta-ms` を渡す | 廃止の案内を出して **exit 2** |
| `aggregate_run(delta_s=...)` を構成と違う値で呼ぶ | `AggregateError: δ の食い違い` |

rinkai の fatal digest も割れた: `64d7906266daad8b…` → `7d6efbad6de21f47…`。理由は `fatal_materials()` が `AggregationParams` の**全フィールド**を材料にするので、`delta_ms` が `None` のままでも**キーが増えた時点で**動くこと（計画書 §2.5 の予測どおり）。この履歴は `test_sfagg_config_real.py` のコメントに残した。

---

## 3. 運用に持ち越すもの

### 3.1 構成ドリフトの検出器のベースライン（計画書 §7-4）

`regress_gap` = (投影分子 − 弧長分子)/弧長分子 [%]。**ルート固有**なので、ここから外れたら「NDT ノイズが変わった／pose レートが変わった／走り方が変わった」の印。

| ルート | ベースライン | 走行ごとの範囲 |
|---|---|---|
| odaiba_shinagawa SW | **−0.0455%** | [−0.0689, −0.0329] |
| odaiba_shinagawa NE | **−0.0399%** | [−0.0669, −0.0223] |
| odaiba_rinkai | **−0.0256%** | 2 走行とも −0.0256% |

**$d_{arc}$ の弧長膨張バイアスは構成が変われば差分で相殺しない**ので、これが唯一の歯止めである（ロードマップ §7 の崩れ方 1）。省略しないこと。実データ golden として `test_sfagg_aggregate_real.py::test_phase_a` に固定した（rinkai は ±0.005%）。

### 3.2 δ は odaiba_rinkai で測り直していない

45.9 ms は odaiba_shinagawa・2026-07-23・車両 `e14508f0` の値。**rinkai は別車両 UUID・別日**なので、`sections.yaml` には δ を入れていない。したがって rinkai の観測量は「回帰のみ、δ 無し」である。測り直しは `sf_delta_identity.py lag`。計画書 §7-5 のとおり次フェーズ。

### 3.3 Stage B（区間採点）とは観測量が違う（計画書 §7-6）

`rescore_sf_sections_arc.py` は端点推定量のまま。**区間の採否は相対比較にしか使わないので実害は無い**と判断した。この判断をここに明文で残す——後から「なぜ 2 つの観測量があるのか」を再発見しなくて済むように。

### 3.4 `observable: arc_length_ratio` は据え置いた

`sections.yaml` の `meta.aggregation.observable` は `arc_length_ratio` のまま。この値が指すのは**分子と分母の組**（弧長 / 車輪積分）で、Phase A で替えたのはその比の**推定の仕方**である。推定量の選択は意図的に fingerprint の外（§1.4）なので、ここを動かすと設計がねじれる。fingerprint を割る役は `delta_ms` が単独で担う。

### 3.5 到達目標 #4 は条件を書き直した

**計画時の誤り**: 「絶対 $\hat{x}$ の動きが endpoint 比で SW +0.012% / NE −0.007%」を単一走行・単一窓の判定値として書いていた。この数字は[実施記録 §18.2](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) の **11 窓位置の平均**である。

窓位置ごとに測り直した実測:

| 群 | 11 窓位置の平均 | 窓位置ごとの 1σ | 範囲（11 窓位置） | 本番窓（単一） |
|---|---|---|---|---|
| SW | **+0.0123%** | 0.0282% | [−0.0339, +0.0595] | +0.0591% |
| NE | **−0.0073%** | 0.0693% | [−0.0851, +0.1514] | −0.0359% |

11 窓位置の平均は期待値どおり。本番窓の値は SW が範囲の上端（≈1.7σ）、NE が範囲の内側（≈0.4σ）。**ずれの大きさは窓くじそのもの**（SW 端点 0.056% / NE 端点 0.073%）で説明がつく。

**書き直した条件**: 「**11 窓位置の平均**の endpoint_gap が SW +0.012% / NE −0.007% であり、単一窓の値がその窓くじの範囲に入っていること」。単一窓での等値は求めない。

---

## 4. 到達目標の達成状況（計画書 §1）

| # | 条件 | 判定値 | 結果 |
|---|---|---|---|
| 1 | 本番パイプラインで σ_run が再現する | SW 0.0292% / NE 0.0325% | ✅ **SW 0.0266% / NE 0.0241%**（オラクルの 11 窓位置の範囲内。§2.3） |
| 2 | σ_eff が目標を下回る | ≤ 0.02% | ✅ **SW 0.0148% / NE 0.0134%** |
| 3 | 窓位置掃引で `runs_needed` が有限 | 11/11 | ✅ **SW 11/11 / NE 11/11** |
| 4 | 絶対 $\hat{x}$ の動き | SW +0.012% / NE −0.007% | ⚠️ **11 窓位置の平均では一致。条件を §3.5 のとおり書き直した** |
| 5 | `config_fingerprint` が割れている | 新旧で不一致 | ✅ 3 構成すべて。混ぜると exit 2（§2.4） |
| 6 | 既存テスト一式が通る | 全 pass | ⚠️ 合成 12/12。実データに 6 件（§5） |
| 7 | ドキュメントが更新されている | §6 | ✅ 本稿 + 計画書 + 手順書 + 設計 + ロードマップ + ツール README |

---

## 5. テストの現状と、Phase A 由来でない 6 件

### 5.1 合成テスト（ROS も bag も不要）: 12/12 pass

| ファイル | Phase A で足した / 書き換えた spec |
|---|---|
| `test_sfagg_observable.py` | **節 [2b] を新設**（回帰推定量の利得・`min_poses`・重複 stamp 耐性・検出器の応答）。[2] に回帰の回収精度、[12] を「δ は観測量」の spec に反転、[5] に「回帰も合流部に汚されない」 |
| `test_sfagg_aggregate.py` | `synth_rows` に回帰列と δ 適用を追加。[4] に 4 推定量の選択・2 つの gap、**[9] を「反転した不変条件」の spec に全面書き換え**（δ で x̂_run が動く / fingerprint が割れる / P2 は動かない / 検算 / 二重補正の遮断） |
| `test_sfagg_config.py` | fatal 材料の**キー数を直書きするのをやめた**（フィールドを足したら材料も増えるのが仕様）。δ で digest が割れること、4 推定量すべてで fingerprint が動かないこと |
| `test_sfagg_sections.py` | `delta_ms` の既定 None・`as_meta` の疎な出力・`WINDOW_KEYS` 所属 |

**`test_sfagg_sections.py::test_matches_impl0`（窓ロジックの凍結）は触っていない。** 通り続けていることが「窓を壊していない」ことの担保。

### 5.2 実データテスト: 3/6 pass、NG 6 件はすべて Phase A 由来ではない

| ファイル | 結果 |
|---|---|
| `test_sfagg_observable_real.py` | ✅ **無修正で全 pass** —— 端点の V1 golden（9 区間 × 2 走行、ルート平均 0.997044 / 0.996818）がそのまま通る。**これが「窓も端点観測量も 1 ビットも動いていない」ことの最も強い担保** |
| `test_sfagg_debug_info_real.py` / `test_sfagg_stats_real.py` | ✅ 全 pass |
| `test_sfagg_aggregate_real.py` | ⚠️ NG 3 件（すべて `lat_off_med_m`）。Phase A の golden（`x̂_run` = 0.997224 / 0.997061、区間別 9 × 2、`endpoint_gap`、`regress_gap`）は**新設して pass** |
| `test_sfagg_config_real.py` | ⚠️ NG 1 件（適用中グローバル SF） |
| `test_sfagg_pathqc_real.py` | ⚠️ NG 2 件（`lat_off_med_m`） |

#### 原因 A（5 件）— odaiba_rinkai の区間ポリラインが実走行車線から 3.5〜7 m ずれている

`sf_003 +3.46 / sf_004 −3.72 / sf_009 −3.48 / sf_010 −7.07 m`。B8b ゲート `max_lat_offset_m`（既定 1.75 m）が 4 区間を落とし、走行が丸ごと P2 不合格になる。

**Phase A 由来でないことの確認**: Step 0 のスナップショット `c108204`（Phase A 前のコード）を worktree に出して同じ bag を Stage 1 から通したところ、**同一の 4 区間が同一のゲートで落ちた**。

そもそもこれが今まで表に出ていなかったのは、`runs/` に残っていた rinkai の `passes.csv` が**実装 #4〜#6 より前**に作られたもので、`lat_off_med_m` 列自体が無く、ゲートが不活性だったから。Phase A で再抽出したことで顕在化しただけである。

**決着先**: [並行車線の扱い（A8 / B8b）](../sigma_run/verify_speed_scale_estimator/speed_scale_estimator_parallel_lane_handling.md)。区間定義を引き直すか、このルートだけ `max_lat_offset_m` を構成で上げるかの判断で、**Phase A のスコープ外**。

#### 原因 B（1 件）— 実機の `vehicle_velocity_converter.param.yaml` が変わっている

golden は `0.9959749935162547`（2026-09-08 時点のスナップショット）。現在のファイルは `1.00038`。`autoware_launch` の

```
1fb7d827 feat(sample_sensor_kit): add fine tuning results for IMU and velocity converter j6_gen2_32 20260319 haneda_airport
```

で**別車両・別現場**の値に置き換わったもの。golden は「2026-09-08 時点の実機の値」という記録なので、**黙って更新しない**。どちらを正とするかは台帳（#9）の話。

---

## 5b. レビューで直したもの（2026-09-11）

実装レビューで 4 件の指摘が出て、いずれも合成データで再現を確認したうえで直した。
**3 件は「観測量を昇格させたことで新しく入った穴」で、Phase A の設計意図
（事故を構造的に塞ぐ）に対する取りこぼしだった。**

### (1) δ の食い違いが片方向にしか見えていなかった — **観測量が静かに混ざる**

`aggregate_run` は「引数の `delta_s` と構成の `delta_ms` が違えば例外」は見ていたが、
**`passes.csv` に実際に当たっている δ**（`delta_ms_applied` 列）と構成を比べていなかった。
そのため **δ 補正済みの `passes.csv` を δ 無しの `sections.yaml` で集計**すると、

```
x_hat_run = 0.997413647 / raw = 0.997044146  差 +0.0371 %
delta_applied_in_observable = True   delta_ms_in_passes = 45.9   delta_s = None
config ok = True     fatal 材料の delta_ms = None      exit code = 0
```

となり、**補正後の x̂_run が「δ 無し」の digest で記録されて未補正の走行と平均される**。
ずれは 0.037% で、目標 0.02% より大きい。

`meta.json` があれば窓の食い違い（`WINDOW_KEYS`）として fatal になるが、
**`--no-meta` や sidecar 無しで `passes.csv` を運ぶと `meta_json_absent` の warn に落ちる**
ので、そこが素通りだった。

**直し方**: `delta_ms_in_passes(tbl)` を足し、`aggregate_run` が
`check_delta_against_config()` で**データ自身と構成を突き合わせる**ようにした
（両方向 + 値違い + 1 走行内の混在）。上の再現は exit 2 で止まる。

### (2) δ QC の表示が実態と逆のことを言っていた

(1) の状態で Stage 2 は「**δ 未設定なので補正値は出さない … `sections.yaml` に書くと
観測量に当たる**」と表示していた。**すでに当たっている δ をもう一度足せ**という案内である。
`delta_applied_in_observable = True` と `delta_ms_in_passes = 45.9` は手元にあったのに
早期 return で捨てていた。実態を先に出すよう直した。

### (3) グループ分けの鍵が `estimator` を見ていなかった

設計は「Stage 3 は `(config_fingerprint, estimator)` の組でグループ分けすること」
（`estimator` を意図的に fingerprint から外した見返り）だが、**唯一のグループ分け実装
`group_runs()` は digest だけを見ていた**。Phase A で既定が `arc` → `regress_arc` に
変わり推定量が 2 → 4 に増えたので、**同じ `runs/` に貯まった新旧の run.json が
1 グループになる**。指摘どおり再現した:

```
estimator arc / regress_arc   x_hat_run 0.997044146 / 0.997413647  差 +0.0371 %
group_runs   = {同じ digest: ['A', 'B']}     mixed_config = False
```

**直し方**: 鍵を `"<digest>@<estimator>"` にし、`explain_groups()` が
「推定量だけで割れた」場合を名指しするようにした（digest の比較が空になって
「差分を説明できない」と出てしまうため）。表示も `<digest>... / <estimator>` に。

### (4) 観測量のゲートが 1 本にまとまっていて、どちらが欠けたか分からなかった

`x_hat_finite` が端点と回帰の両方を見ていた。**両方を求めること自体は維持する**
——P2 は `estimator` を知らない（知ると採否が推定量依存になり「P2 は推定量に依らない」
という不変条件が壊れる）ので、どの推定量を選んでも `run_value` が全区間を使えるよう
「全部の観測量が有限」を求めるしかない。緩めると、端点で P2 を通した走行で回帰が nan の
区間が `sections_used` から外れ、**`assert_full_coverage` が V7 違反で例外になる**。

ただし**落ちたときに原因が読めない**のは確かなので、`x_hat_finite`（端点）と
`x_hat_regress_finite`（回帰）に分けた。回帰だけ落ちれば窓内 pose 不足、
端点も落ちれば車輪積分が壊れている、と histogram だけで切り分けられる。

**なお実データでは到達しない**: 窓内 pose の実測最小は 73 本で、閾値
`DEFAULT_MIN_REGRESS_POSES = 10` に対し **7.3 倍**の余裕がある（全 39 パス）。
これが出たら区間設計か pose レートのほうを疑うべき水準。

### 影響

σ_run・x̂_run・fingerprint の実測値は**1 つも動いていない**（SW 0.0265% / NE 0.0240%、
単一グループ、7/7 採用を再確認）。合成テスト 12/12 pass、実データの NG も修正前と同じ 6 件で
新規は無し。追加した退行検出器は 17 件。

---

## 6. 再現手順

```bash
cd ~/scripts_for_autoware/track_speed_scale_factor

# Stage 1（bag が要る。δ は sections.yaml から読む）
python3 sf_extract_run.py --bag <bag> --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml \
    --map <lanelet2_map.osm> --run-id <id> -o results/runs/runs_sw53_pa

# Stage 2（--delta-ms は廃止。既定の推定量は regress_arc）
python3 sf_aggregate_run.py --sections results/sections/sf_measurement_sections_sw_a4_53_a9_53.yaml \
    --passes 'results/runs/runs_sw53_pa/*.passes.csv' -o results/runs/runs_sw53_pa

# オラクル（bag 不要。trace.csv.gz だけ）
python3 sf_window_sensitivity.py results/runs/runs_sw53 --mode groupest --stride 2 \
    --deltas-ms=-,45.9 --estimators endpoint,regress_arc,regress
```

成果物の置き場:

| ディレクトリ | 中身 |
|---|---|
| `runs_sw53/` `runs_ne53/` `runs/` | **旧観測量の実測ログ。再生成せず比較用に残す**（別 population） |
| `runs_sw53_pa/` `runs_ne53_pa/` `runs_pa/` | Phase A の観測量で取り直したもの |

---

## 7. 次フェーズへの申し送り

計画書 §8 に加えて、本実施で新たに出たもの:

| # | 内容 | 行き先 |
|---|---|---|
| 1 | odaiba_rinkai の δ を測り直す（`sf_delta_identity.py lag`） | Phase B / C |
| 2 | odaiba_rinkai の区間ポリラインと実走行車線のずれ（B8b が 4 区間を落とす） | 並行車線の扱いトラック |
| 3 | 実機 `vehicle_velocity_converter.param.yaml` の値と台帳の対応づけ | Phase D（#9 台帳） |
| 4 | `regress_gap` のベースラインを運用手順に載せる（§3.1） | Phase B（ベースライン設計と同時） |
| 5 | Stage B（`rescore_sf_sections_arc.py`）を回帰に揃えるかの判断 | 未定（§3.3 のとおり現状は実害無し） |

---

## 8. 参照

| 資料 | 使う部分 |
|---|---|
| [Phase A 実行計画](phase_a_observable_promotion_plan.md) | 設計判断、検証計画、影響範囲 |
| [σ_eff 目標達成への道筋](../sigma_run/speed_scale_estimator_sigma_eff_roadmap.md) | §2.1 構成別の到達状況、§4 Phase A/B、§5 N の設計、§7 前提が崩れるケース |
| [σ_run 測定の実施記録](../sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md) | §16 窓依存、§17 δ の正体、§18 群レベルの判定数字 |
| [σ_run の中身と改善余地](../sigma_run/verify_speed_scale_estimator/sigma_run_composition_and_improvement.md) | §4.2 / §4.3 レバー 2・3 |
| [オフライン集計・判定ツール設計](../sigma_run/speed_scale_estimator_offline_aggregation.md) | Stage 1/2/3 の役割、実装 #14 / #19 |
| [並行車線の扱い（A8 / B8b）](../sigma_run/verify_speed_scale_estimator/speed_scale_estimator_parallel_lane_handling.md) | §5 の原因 A の決着先 |
