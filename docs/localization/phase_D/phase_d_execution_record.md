# Phase D 実施記録 — 判定機構の実装（#9〜#12）

> **作成**: 2026-09-17
> **計画**: [Phase D 実行計画](phase_d_execution_plan.md)
> **対象ツール**: `~/scripts_for_autoware/track_speed_scale_factor/`
> **状態（2026-09-17）**: **Step 0〜4 まで完了（#9〜#12）。** 判定・提案 patch・`--apply`・レポート・運用手順書と、V6 / V8 / V9 / V10 / V11 の検証まで通した。
> 本稿は実施の記録で、着手前の設計判断は計画書に置いてある。

---

## 0. 現在地

| Step | 内容 | 状態 |
|---|---|---|
| **0** | 統計層の一本化（`sfagg/decide.py`） | ✅ **完了。** 移設前の出力 JSON と**完全一致**（§1.2） |
| **1** | **#9** `sfagg/ledger.py` + `sf_decide.py`（判定まで） | ✅ **完了。** 実データ 2 群で `action=none`、台帳に run 46 + decision 3 行（§2.5 / §2.6） |
| **2** | **#10** 提案 patch + `--apply` | ✅ **完了。** 行単位置換・`.bak_sf_*`・二重補正の併記。V10 a〜i 合格（§3） |
| **3** | **#11** `sfagg/report.py` | ✅ **完了。** Markdown + 単体で開ける HTML + 4 図（§4） |
| **4** | **#12** 運用手順書 + V6 / V8 | ✅ **完了。** `OPERATIONS.md` に通し手順（2026-10-08 までは README の節）。**V6 / V8 とも実データで合格**（§5） |

**判定・提案・適用・レポートが 1 本の手続きとして回るようになった。** ただし計画 §0 のとおり**ばらつきは 1 つも良くなっていない** —— $\hat\sigma$ 0.044%、σ_eff 0.019%、デッドバンド 0.047%（合流で 0.033%）は Phase C の値そのままである。

09-17 時点の判定は **`action=none`**（合流 $\Delta$ −0.0225%、デッドバンド 0.0334%）で、実機パラメータには触れていない。

---

## 1. Step 0 — 統計層の一本化

### 1.1 何を移したか

`sf_sigma_run.py` にしか無かった母集団づくりと判定統計を **`sfagg/decide.py`** に移し、CLI 側は表示だけにした（計画 §2.2。Phase B 計画 §7.3 の「`sf_sigma_run.py` と #9 の重複」への回答）。

| 層 | 関数 | 備考 |
|---|---|---|
| 入力 | `expand` / `load_runs` / `load_baseline` / `build_baseline` | run.json と baseline.json |
| 母集団 | `split_accept`（P2）/ **`apply_road_state`**（新規）/ `population_issues` | 路面ルールは `main()` に直書きだったのを関数に出した |
| 統計 | `evaluate` / `day_groups` | $\hat\sigma$ のプール・非プールの選択、c(N)、σ_eff、必要 N |
| QC | `band_check` | `regress_gap` の帯 |
| 書式 | `pct` / `mark` | |

**関数の中身は 1 文字も変えていない。** 唯一の変更は `apply_road_state` の切り出しで、これも判定順序・棄却文言・`wet_base` の扱いを元のまま保った。

### 1.2 回帰（R0）

Phase C 09-17 と同じ引数で `sf_sigma_run.py` を走らせ、凍結してある `phase_c_sigma_run_{sw,ne}_20260917_dry.json` と突き合わせた。

| 群 | 結果 |
|---|---|
| SW | **完全一致**（`generated_at` と渡したパス以外の全鍵） |
| NE | **完全一致** |

`test_sfagg_decide.py` の R0 として常設した（走行データが無い環境では skip）。既存テスト 9 本（stats / aggregate / sections / config / observable / pathqc / traffic / debug_info / environment）も全て OK。

---

## 2. Step 1 — #9 台帳と `sf_decide.py`

### 2.1 作ったもの

| ファイル | 行 | 役割 |
|---|---|---|
| `sfagg/decide.py` | 515 | Step 0 の移設ぶん + **`group_action`**（action 4 値）/ **`merge_groups`**（計画 §2.6）/ `bias_note`（同 §2.5） |
| `sfagg/ledger.py` | 172 | append-only CSV。`run` / `decision` の 2 レコード型、冪等な `append_runs`、`current_baseline` |
| `sf_decide.py` | 326 | Stage 3 の CLI（判定まで）。`policy.yaml` → 群ごとの母集団 → 評価 → action → 合流 → 台帳 |
| `policy_odaiba_shinagawa.yaml` | 51 | 判定方針（計画 §2.3 の形） |
| `test_sfagg_decide.py` | 360 | R0〜R8（32 項目） |
| `test_sfagg_ledger.py` | 119 | V9 a〜f（13 項目） |

### 2.2 `action` の 4 値（計画 §2.4）

```
none       |Δ| ≤ k·σ_eff。書き換えない
proposed   |Δ| > k·σ_eff。提案 patch を出すべき（生成は #10）
blocked    N < min_runs / 判定群が単日 / σ̂ > c(N)  ← **「差が無い」ではない**
escalated  |Δ| > max_step、または群間の Δ が説明できない
```

終了コードは `none` 0 / `proposed` 1 / 入力不正 2 / `escalated` 3 / `blocked` 4。

### 2.3 合流の実装（計画 §2.6）

```
門番:  |Δ_i − Δ_j|  ≤  k·√(σ_eff,i² + σ_eff,j²)      全ペアで満たすこと
合流:  Δ̄ = Σ(Δ_g/σ_eff,g²) / Σ(1/σ_eff,g²)、σ_eff = 1/√Σ(1/σ_eff,g²)
判定:  significant = |Δ̄| > k·σ_eff
```

門番が外れたら **`escalated`**（場所・当日条件側の疑い）。片群が `blocked` なら合流しない。符号の食い違いは `sign_mismatch` に残すだけで門番にはしない（計画 §2.6 の決定どおり）。

### 2.4 `policy.yaml`

計画 §2.3 の形で実装した。`--vehicle-param` / `--allow-mixed-config` を CLI で先取りしていたぶん（設計 実装 #7 残件 5）は `policy.yaml` に畳んだ。入力条件（路面・最小日数・最小本数・`require_sigma_le_c_n`）と書き換え対象（`write_target: global` 固定）が 1 ファイルに載っている。

### 2.5 実データでの初回判定（dry-run、`--apply` なし）

```bash
sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger results/ledger/sf_ledger.csv \
             --json results/ledger/phase_d_decide_20260917.json
```

| 群 | N（日数） | $\hat\sigma$（出どころ, df） | c(N) | 点推定 | σ_eff | k·σ_eff | Δ | **action** |
|---|---|---|---|---|---|---|---|---|
| **SW** | 22（4 日） | 0.0440%（プール, 27） | 0.0461% | ✅ | 0.0191% | 0.0477% | **−0.0459%** | `none`（比 **0.96**） |
| **NE** | 24（4 日） | 0.0434%（プール, 29） | 0.0466% | ✅ | 0.0187% | 0.0466% | −0.0002% | `none`（比 0.00） |
| **合流** | 46 | — | — | — | 0.0133% | 0.0334% | **−0.0225%** | **`none`**（比 0.68） |

門番: Δ の差 **−0.0457%** vs 判定幅 **0.0667%** → 通る。重み SW 48.9% / NE 51.1%。
棄却は路面ルールで NE の 3 本（`0728_150842` `0728_154506` `0728_162208`、いずれも雨中）。

**計画 §0.2 の手計算をそのまま再現した。** 読みどころは 3 つ。

1. **SW 単独ではデッドバンドの 0.96 倍**。合流すると 0.68 倍まで下がる（σ_eff が 0.0191 → 0.0133% に締まるため）。**合流は判定を鈍らせるのではなく鋭くする**が、それは 2 群が同じ量を測っている場合に限る —— だから門番が要る。
2. **偏りを引くと合流 Δ は −0.0025 〜 +0.0075%** になる（申し送り 2 の −0.02〜−0.03%）。つまり**いま見えている差はほぼ全部、ベースラインが 07-23 単日であることで説明できる**。
3. **`old_value` は 1.00038**。これは `sample_sensor_kit_description` に置かれているが、**j6_gen2_15 / aip_x2_gen2 の実機値のコピー**で、70 本すべてがこの適用値で記録されている（§7.4）。$G_{new}$ のアンカーはこれでよい。

### 2.6 台帳

`ledger/sf_ledger.csv` に **run 46 行 + decision 3 行**。2 回目の実行では run 行が 0 本追記（既出 46 本はスキップ）で、`decision` 行だけが増える。

---

## 3. Step 2 — #10 提案 patch と `--apply`

### 4.1 作ったもの

`sfagg/proposal.py`（180 行）。**YAML 全体の再シリアライズはしない** —— 値のトークンだけを置き換え、インデント・末尾コメント・キー順・改行を残す。

```
G_new = G_old × (x̄_cur / x̂_base)
proposals/<date>.patch         unified diff（speed_scale_factor の行だけ）
proposals/<date>.rationale.md  Δ / σ_eff / N / 採用走行 / 棄却理由 / 区間別 x̂ / fingerprint / 偏りの注記
```

| ガード | 実装 |
|---|---|
| `--emit-proposal` なしの `--apply` | 拒否（exit 2） |
| `action` が `proposed` 以外 | 提案を作らない。`--apply` は exit 2 |
| 同じキーが 2 本ある yaml | **拒否**。どれを書き換えるか推測しない |
| バックアップ | `<param_file>.bak_sf_<YYYYmmdd_HHMMSS>` を**書く前に**作る。同名があれば拒否 |
| 適用直前 | ファイルを読み直し、提案を作った時点と 1 バイトでも違えば拒否 |
| 二重補正 | `write_target: global` 固定。per-area の実効スケール $G \times A$ の変化量を rationale に**必ず併記** |

### 4.2 設計から変えた点 — patch のヘッダは相対パスにした

設計は「unified diff、`git apply` 可能」とだけ書いていた。**絶対パスをヘッダに書くと `patch` も `git apply` も「危険なファイル名」として拒否する**（実測: `Ignoring potentially dangerous file name`）。`param_file` はワークスペース外（車載の config）を指すので、`a/<basename>` `b/<basename>` で差分を作り、適用先とコマンドを前置きのコメント行に残す形にした。

```
# 適用先: /path/to/vehicle_velocity_converter.param.yaml
# 当て方: patch -p1 -d /path/to -i <このファイル>
--- a/vehicle_velocity_converter.param.yaml
+++ b/vehicle_velocity_converter.param.yaml
```

### 4.3 合流の倍率だけは相対量で計算し直す

判定（`merge_groups`）は $\Delta$ を**絶対量**で合流する。$\hat{x}$ は 1 前後の無次元量なので判定の土俵ではそれでよいが、書き換えは倍率なので `proposal.merged_ratio()` で $r_g = \bar{x}_{cur,g} / \hat{x}_{base,g}$ を逆分散加重して計算し直す。両者の差は **1.2e-6（0.00012%）** で、目標 0.02% の 1/170。V10f で常時確認している。

---

## 4. Step 3 — #11 レポート

`sfagg/report.py`（330 行）。`sf_decide.py --report reports/` で 3 つ出る。

| 出力 | 内容 |
|---|---|
| `<date>.md` | 本文。数式は LaTeX（VSCode のプレビューが KaTeX で描く） |
| `<date>.html` | **単体で開ける**（外部参照ゼロ。図は data URI、数式は Unicode に戻す） |
| `<date>_figN.png` | 4 図 |

| 図 | 何が読めるか |
|---|---|
| ① 走行別 $\hat{x}$ と $\hat{x}_{base}$ 帯 | どの日が浮いているか。日の境目と `regress_gap` 帯外を明示 |
| ② 区間別 $\hat{x}$ | どの区間が $\Delta$ を作っているか |
| ③ $\hat\sigma$ の点推定と 90% CI、$c(N)$ / $c(\infty)$ | 判定に耐える $\hat\sigma$ か。**CI は必ず併記**（設計） |
| ④ $\Delta$ とデッドバンド | 有意性そのもの。群ごと + 合流、偏りを引いた実効 $\Delta$ の幅も |

**レポートの先頭に「判定の鋭さは上がっていない」を出す**ようにした（申し送り 3）。読み手が「判定できる = 精度が上がった」と取り違えないための注記で、テスト（R4）で常時確認している。

### 5.1 ② が最初に出した所見 — SW の $\Delta$ は `sf_102` に偏っている

| 群 | 区間 | $\hat{x}$ − その群の $\hat{x}_{base}$ |
|---|---|---|
| SW | `sf_044`（120 m） | **−0.010%** |
| SW | `sf_102`（75 m） | **−0.103%** |
| NE | `sf_101`（80 m） | −0.000% |

SW の $\Delta$ −0.046% は 2 区間の加重平均（重み 0.615 / 0.385）で、**ほぼ全部が `sf_102` 由来**である。Phase C が SW にだけ見た日効果（C-ex §16.4 では `sf_101` 以外の NE 区間にも同じ並びが出ていた）と整合するかは Phase D の範囲では追っていない。**レポートを作って初めて見えた**ので記録に残す。

---

## 5. Step 4 — #12 運用手順書と V6 / V8

### 6.1 運用手順書

`track_speed_scale_factor/OPERATIONS.md`（2026-10-08 までは README の「Stage 3 — 判定・提案・適用と運用手順」節）。取得 → Stage 1 → Stage 2 → 路面判定 → 判定 → 提案 → レビュー → 適用の通しコマンド、**毎回守ること 7 項目**（2026-10-07 に pose の出どころを追加）、`policy.yaml` の節ごとの意味、`action` の読み方、台帳の規則、検証コマンド。

### 6.2 V6 — ティック集計とのクロスチェック（実データ 7 走行 14 パス）

`sf_verify_v6_v8.py v6 --runs runs_sw53_pa`。bag は要らない（`ticks.csv.gz` + `passes.csv` で閉じる）。

差 $D$ =（ティック集計）/（区間弧長比）− 1 を分解した中央値:

| 項 | 大きさ | 中身 |
|---|---|---|
| **ティック雑音（SE）** | **0.43%** | ティックごとの比の sd が **1.80%/tick**。20〜35 本なので SE = sd/√n |
| 射影（弧長 vs 弦長） | −0.042% | `v_pose` は姿勢の直線変位/Δt なので弦長側に寄る |
| 窓ズレ（半ティック ±0.15 s） | 0.017% | 窓の端をまたぐティックを按分していないぶん |
| 量子化 | 0.0010% | 車輪速の分解能 1.9e-6 m/s。**測ったら効かない** |

**合格基準は「残差がティック雑音の 3σ 以内」**（= 差が説明できる）。実測は 14 パスすべてで最大 **1.61σ**。
ティック集計の SE 0.43% は区間弧長比の加重 SE 0.0072% の **60 倍**で、設計が「一致は要求しない」と書いた理由がこれで定量化できた（設計の「1〜2 桁粗い」は正しかった）。採択ティックの時間被覆は中央値 54% で、ノードのゲートが半分弱を落としている。

### 6.3 V8 — 欠損への頑健性（実 bag を壊して 5 通り）

`sf_verify_v6_v8.py v8`。bag を db3 ごと写し、sqlite3 でトピックを消す／途中で切る。Stage 1 は 1 本 2 秒。

| # | 壊し方 | 結果 |
|---|---|---|
| ① | **区間 `sf_044` の途中**で記録を止めた（189,588 件削除） | ✅ P2 棄却（`found` 1 / `coverage` 1）。**エラーではなく正常な棄却** |
| ② | `/sensing/imu/imu_data` を 126,072 件削除 | ✅ P2 棄却（`wz_abs_max_missing` / `imu_gap_max_s_missing`） |
| ③ | `initial_to_result_relative_pose` を 6,338 件削除 | ✅ P2 棄却（`ndt_present`）。理由が明示される |
| ④ | `debug_info` を 2,134 件削除 | ✅ P2 判定も $\hat{x}_{run}$ も**1 ビットも変わらない**（0.9971188476841539） |
| ⑤ | `environment_id` を 6,338 件削除 | ✅ 同上。env 判定は LL2 側で働く |

**②③ でも $\hat{x}_{run}$ の値自体は基準と一致する** —— 落ちるのはゲートであって観測量ではない。これは設計どおりだが、「棄却された走行の run.json にも $\hat{x}$ が入っている」ことを運用で誤読しないよう手順書に書いた。

> **回してみて分かった手順の穴**: V8 の基準走行が最初 `env_all_zero` で P2 棄却になった。Stage 1 に `--map` を渡していなかったためで、**実処理と同じ引数で回さないと検証にならない**。手順書の「毎回守ること」に `--map` / `--vehicle-param` を必須として書いた。

---

## 6. 検証

| # | 項目 | 結果 |
|---|---|---|
| **R0** | 統計層の移設で数値が動かない | ✅ SW / NE とも凍結出力と完全一致 |
| R1〜R5 | `apply_road_state` / `split_accept` / `evaluate` / `day_groups` / `band_check` | ✅ 19 項目 |
| **R6（V11）** | **`blocked` と `none` の区別** | ✅ N 不足・単日・$\hat\sigma$ > c(N) の 3 経路がいずれも `blocked`。`require_sigma_le_c_n=False` で判定に進む |
| **R7** | 合流（門番・逆分散加重・blocked の伝播・符号違い） | ✅ 片群だけ 0.094% 動かすと門番が落ちて `escalated`、両群が同符号に 0.055〜0.060% 動くと `proposed` |
| R8 | 偏りの注記 | ✅ |
| **V9** | **台帳の append-only 性と冪等性** | ✅ a〜f 13 項目（2 回目は 0 本 / `passes_csv_sha256` が違えば別行 / 既存バイト列が動かない / 不正な `action` は書けない） |
| **V10** | **提案 patch と `--apply` の可逆性** | ✅ a〜i 13 項目。行単位置換 / `.bak` からバイト一致で復元 / `patch -p1 -d` が通る / 重複キー拒否 / 適用直前の変化を検出 / 通し（patch・rationale・台帳の `applied` 行） |
| **#11** | レポート | ✅ R1〜R6 17 項目（HTML が外部参照ゼロ・LaTeX が漏れない・端のケースで落ちない） |
| **V6** | ティック集計との突合 | ✅ 実データ 14 パス。残差は最大 1.61σ（§5.2） |
| **V8** | 欠損への頑健性 | ✅ 実 bag を壊して 5 通りすべて（§5.3） |

---

## 7. 実装して分かったこと

### 7.1 設計から変えた点 — `applied_ts` は行の書き換えではなく追記にした

設計は「`--apply` 後に台帳の `applied_ts` / `applied_by` を埋める」と書いていたが、**append-only と両立しない**。既存行を書き換えると「いつ何を見て決めたか」が後から変わることになり、σ_run の実測値がそのまま読める場所という台帳の役割（TODO#1 / S2-1）が壊れる。

**採った形**: `--apply` は `action=applied` の `decision` 行を**新たに追記**し、`parent_ts` で元の提案行を指す。`current_baseline()` は「`applied_ts` が埋まった最後の `decision` 行」を返すので、$\hat{x}_{base}$ の更新経路（計画 §2.1 経路 ①）は設計どおり動く。#10 はこの形で実装する。

### 7.2 `evaluate` の `sigma_used_source` は N=0 でも `pooled` を返す

判定群が空でもプールの式は成立する（df = N_base−1、$\hat\sigma$ は s_base ちょうど）ので、`baseline` の分岐は N_base < 2 のときしか通らない。**値は正しい**（R3 で確認済）が、JSON だけを見ると「プールした」と読めてしまう。表示側は N=0 のとき別経路（現状値の読み）を通るので実害は無い。**直すと凍結出力が動く**ので、Step 0 の回帰（R0）を優先して据え置いた。#11 のレポートで N=0 を扱うときに注記する。

### 7.3 合流の門番は現データでは広い

判定幅 $k\sqrt{\sigma_{eff,SW}^2+\sigma_{eff,NE}^2}$ = **0.0667%**。Phase C が見た片群だけの 0.094% は捕まえるが、**0.05% 級の食い違いは素通りする**。$N$ が増えて σ_eff が下がれば門番も締まるので閾値は固定にせず毎回計算している（計画 §5-1）。いまの SW−NE の食い違い 0.0457% は、この門番では検出できない大きさである。

### 7.4 $G_{old}$ の正体 — `applied_global_sf` は空だが、値は確定している

`config.baseline.applied_global_sf` は **70 本すべて `null`**（Stage 1 に `--vehicle-param` を渡していなかったため）。設計はこれを「適用値が変わったら台帳に区切りを入れる」ための変化の検出器として置いていたので、**記録からは「判定群とベースラインで適用値が同じか」を確認できない**状態だった。

**確認した結果、値は確定している**（2026-09-17、ユーザー確認 + 時系列で裏付け）:

| 事実 | 根拠 |
|---|---|
| `policy.yaml` が指す `sample_sensor_kit_description` の `1.00038` は、**j6_gen2_15 / aip_x2_gen2 の実機値をコピーしたもの** | ユーザー確認。`vehicle_hash_map.yaml` の `e14508f0 → j6_gen2_15 / aip_x2_gen2` と対応 |
| その値が入ったのは **2026-09-08 20:00:05** | ファイルの mtime。git HEAD は別の値（`1.0000700223249448`）で、作業ツリーだけが変わっている |
| 判定に使った実 bag の**最古が 2026-09-08 20:04:32**（4 分 27 秒後）、最新が 09-16 12:31 | 70 本の `inputs.stage1_bags` |
| mtime は 09-08 20:00:05 のまま動いていない | 以後変更なし |

→ **70 本すべてが同じ適用値 1.00038 で記録されている。** ベースライン群（07-23 のリプレイ、09-08 20:04〜22:34）と判定群（09-14〜09-16）で適用値は変わっておらず、$\hat{x}_{base}$ の区間に区切りは要らない。$G_{old}$ = 1.00038 が正しいアンカーである。

**それでも今後は `--vehicle-param` を必須にする。** 今回は mtime と bag の記録時刻を突き合わせて確認したが、これは**記録ではなく痕跡**で、ファイルが 1 回でも触られれば消える。run.json に `applied_global_sf` が入っていれば台帳から機械的に追える（設計が意図していた形）。

> **なお $\hat{x}$ 自体は適用値を含まない。** ノードは `/vehicle/status/velocity_status`（生の車輪速）に `speed_scale_factor` を掛けて EKF 用の twist を作る（[`vehicle_velocity_converter.cpp:34`](file:///home/motsu/autoware/src/core/autoware_core/sensing/autoware_vehicle_velocity_converter/src/vehicle_velocity_converter.cpp)）。Stage 1 が読むのは掛ける前の生値で、`d_wheel` はこれを積分している。だから $\Delta$・$\hat\sigma$・判定は適用値に依らず、$G_{old}$ が効くのは**書き換える数字を決める最後の 1 行だけ**である。

### 7.5 patch のヘッダに絶対パスは書けない（#10）

→ §3.2。設計の「`git apply` 可能」を実装したら `patch` も `git apply` も拒否した。`param_file` がワークスペース外を指す以上、相対パス + 前置きコメントにするしかない。**設計が想定していたのはリポジトリ内のファイルだった**。

### 7.6 レポートを作って初めて見えたこと（#11）

→ §4.1。SW の $\Delta$ −0.046% は**ほぼ全部が `sf_102`（75 m）由来**で、`sf_044`（120 m）は −0.010% しか動いていない。判定は群の加重平均しか見ないので、区間別の内訳は図を描くまで誰も見ていなかった。

### 7.7 V6 の「差」は雑音で、系統ではなかった（#12）

→ §5.2。設計は差を「窓ズレ・量子化・射影の寄与」に分解せよと書いていたが、**実測ではその 3 つを足しても差の 1/10 にも届かない**。主項はティックごとの比のばらつき（sd 1.80%/tick）で、20〜35 本では SE 0.43% になる。合格基準を「残差が 3σ 以内」に置いたのはこのため。設計の 3 項目は**効かないことを測って示した**という位置づけになった。

### 7.8 検証は実処理と同じ引数で回さないと意味がない（#12）

→ §5.3。V8 の基準走行が `--map` を渡し忘れて P2 棄却になり、「壊していないのに落ちる」状態から始まった。手順書の「毎回守ること」に `--map` / `--vehicle-param` を必須として書いた。

## 8. 残件

| # | 項目 | 行き先 |
|---|---|---|
| 1 | ~~車載の実効 `param_file` の確認（設計 未決事項 5）~~ | **✅ 解消（2026-09-17）。** `policy.yaml` が指す `1.00038` が実機値のコピーで、70 本すべて同じ適用値と確認できた（§7.4）。`--apply` はまだ実機に当てていない |
| 2 | 今後の取得で `--vehicle-param` を必須にする | 手順書に書いた。**既存 70 本は `applied_global_sf` が空のまま**で、適用値の同一性は mtime と bag 時刻の突き合わせに依存している（§7.4） |
| 3 | 運用側への照会 2 件（積載、07-21 の横位置） | Phase C 申し送り 7。回答待ち |
| 4 | `$D\sqrt{S}$` 再選定 | 申し送り 6 の再発動条件（点推定が c(N) 超、または σ_eff の CI 上限 > 0.03%）を満たしたとき |
| 5 | `evaluate` の `sigma_used_source` の表示（§7.2） | 直すと凍結出力が動くので据え置き。#11 のレポートで N=0 を扱うときに注記する |
| 6 | SW の $\Delta$ が `sf_102` に偏っていること（§4.1） | 機構は追っていない。次の取得日で再現するかを見る材料 |
| 7 | 測定エポックの実装（`policy.yaml` の `epoch:` / 台帳の `epoch` 行 / `group_key` / `blocked` 理由 / 手順書） | **§10.5 で方針決定（2026-09-18）。未着手。** 実装の粒度は Phase D 計画側に起こす |
| 8 | 生 bag 切替の可否 | §10.4 末尾の確認待ち（`p0900_N` を数本落として生 pose の荒さを複数走行で見る）。構成変更の扱いは §10.5 で決着済み |

---

## 9. 成果物

| 場所 | 内容 |
|---|---|
| `sfagg/decide.py` / `ledger.py` / `proposal.py` / `report.py` | Stage 3 の実体（統計・台帳・提案・レポート） |
| `sf_decide.py` | Stage 3 の CLI。判定 → 提案 → 適用 → 台帳 → レポート |
| `sf_verify_v6_v8.py` | V6 / V8 の検証ドライバ |
| `policy_odaiba_shinagawa.yaml` | 判定方針 |
| `ledger/sf_ledger.csv` | 台帳（run 46 + decision 3 行） |
| `ledger/phase_d_decide_20260917.{txt,json}` | 09-17 の判定 |
| `ledger/phase_d_v6_20260917.txt` / `phase_d_v8_20260917.txt` | V6 / V8 の実行記録 |
| `reports/20260917_*.{md,html,png}` | 判定レポート（4 図） |
| `test_sfagg_{decide,ledger,proposal,report}.py` | 追加したテスト 4 本（計 75 項目） |
| `OPERATIONS.md`「1 回の判定を通す」 | 運用手順書（#12）。2026-10-08 までは README の節 |

---

## 10. 検討 — 生 bag から Stage 1 の入力を直接取れるか（2026-09-17 夕）

**問い**: リプレイ（1 本 ≈ 20 分）を省き、車両が録った生 bag（`*_p0900_N.mcap`、60 s 分割・7〜8 GB/分）から Stage 1 を直接回せるか。オドメーター（摩耗追従の x 軸）と適用 SF の記録も同じ生 bag にある。

### 10.1 トピックの有無（a9e0847f 08-25 と e14508f0 07-30 の生 bag で確認）

| Stage 1 のキー | 生 bag | 備考 |
|---|---|---|
| pose / velocity / imu（必須） | ✅ | 車両の本番 NDT の出力 |
| **ndt `initial_to_result_relative_pose`（必須）** | ❌ | `inverse_transform_pose(result, initial)`（[ndt_scan_matcher_core.cpp:811](file:///home/motsu/pilot-auto.x2/src/autoware/core/localization/autoware_ndt_scan_matcher/src/ndt_scan_matcher_core.cpp)）で**再構成可**。`initial_pose_with_covariance` は同じ補間済み initial（637 行）、stamp は result と 1:1 |
| debug_info（任意） | ✅ | |
| environment_id（任意） | ❌ | LL2 側で判定（V8⑤） |
| **`/j6/can/status/t2_status.total_distance`** | ✅ | **車両オドメーター。単位 km・分解能 0.1 km・1 Hz**（車輪速積分 677 m ↔ +0.6 km で確定）。e14508f0 は 07-30 に 6,730.5 km |
| `vehicle_velocity_converter/twist_with_covariance` | ✅ | velocity_status との比 = **1.000380**（07-30、4,796 組）。適用 SF が bag から確定できる |

必要トピックの容量は **6.8 MB/分（生 bag の 0.09%）**。落としているのは `rosbag_download_filter_merge.sh --loc` の `TOPICS_LOCALIZATION`（pose 系・t2_status・twist が無い）と `record_rosbag_localization_replay.sh` の許可リスト。**Phase B 計画 §2.5 の「必須トピックはリプレイで生成する」は、無いものを作っていたのではなく、ダウンロード時に捨てたものを作り直していた。**

### 10.2 同一走行（`0730_160637`、NE `sf_101`）で生 pose と replay pose を突き合わせた結果

生 bag と replay から `RunSignals` を組み、**Stage 1 の実物 `compute_run`** を通した（replay 側の再計算は passes.csv と全列一致 → 構築は正しい）。

| | replay | 生 bag | 差 |
|---|---|---|---|
| $\hat{x}_{arc}$ | 0.995186 | 0.997251 | +0.207% |
| **$\hat{x}_{regress\_arc}$（判定に使う観測量）** | 0.994324 | 0.995424 | **+0.110%** |
| `regress_resid_rms_m` | 0.0499 | 0.0522 | 同等 |
| pose ノイズ（歩幅の 2 階差分 sd） | 12.0 cm | 11.9 cm | 同等 |
| 車輪積分・v_min | 同一 | 同一 | — |

差はノイズ膨張ではなく、**2 つの NDT 解の進行方向位置が窓の入口と出口で違う量だけずれている**ことによる。60 s（450 m）の Δ_along（replay − 生）は mean −1.4 cm（10 s ごとの平均 −0.5〜−3.3 cm、ほぼ定数）だが sd 5.9 cm、範囲 ±19 cm で空間的にうねる。80 m 窓を 10 m 刻みで掃引すると弧長比の差は **mean −0.013%、sd 0.109%、|max| 0.28%**（重なりあり、実効 N≈5〜6）。

**読み**: (1) 系統オフセットはほぼゼロ → 生と replay を**混ぜなければ**差分判定 Δ は汚れない。(2) 80 m 窓あたり ±0.1% の**走行ごとのランダム差**が乗る → σ_run 0.044% の 2.5 倍で、**混ぜると母集団が壊れる**。(3) 任意の 80 m 窓で pose を車輪と比べると生 0.54% / replay 0.35%（sd、重なりあり）で生のほうが荒い可能性があるが n=1 走行・450 m で結論できない。

### 10.3 設計上の穴 — fingerprint は pose の出どころを見ていない

`FATAL_KEYS` = sections geometry / map_sha256（**lanelet2 の**）/ weights / section_ids / total_length / aggregation / environment。`topic_map` `topic_presence` は warn。**「車両 NDT か replay NDT か」「PCD 地図の版」「NDT パラメータ」はどこにも入っていない**（replay ではワークスペースを凍結することで暗黙に固定していた）。生 bag に切り替えるなら **pose の出どころを fatal に足す**必要があり、切り替えた時点で fingerprint が割れ、新ベースラインになる（$N_{base}$ の取り直しと同時にやればコストは増えない）。

### 10.4 判断は保留（ユーザー側）

> **→ 構成変更（PCD 地図 / NDT / キャリブ）の扱いは §10.5 で決着（2026-09-18）。生 bag 切替そのものは本節末尾の確認待ち。**

得るもの: リプレイ 1 本 20 分の削減、オドメーター、適用 SF の記録、**測るべき対象そのもの（車両の EKF に入る pose）**。
失うもの: 構成の凍結が車両側に移る（PCD 地図・NDT 設定・キャリブの変更を検知する手段が要る。`regress_gap` の帯と、定期的な replay 1 本との突き合わせ）。
残る確認: 生 pose の荒さが replay より本当に大きいか（複数走行で）。**生 bag の分割 `p0900_N` で区間通過を含むものを数本ダウンロードすれば決着する**（`0730_160637` は 461〜469 s = `p0900_7`）。

### 10.5 判断（2026-09-18） — 3 つの構成変更は「検知」ではなく適用プロセスに載せる

**決めたこと**: PCD 地図の差し替え / NDT の変更 / キャリブレーションの変更は、いずれも**ベースラインの作り直し（1 から再測定）を伴う**。したがってツール側で digest を突き合わせて検知しても、分かるのは**もう走ってしまった後**で、得られるのは無駄になった走行の事後確認でしかない。効くのは予防側（変更を測定キャンペーンと噛み合わせること）で、これはツールの外側にしか作れない。

→ **ノード（`autoware_speed_scale_estimator`）の `debug_info` に構成 digest を毎ティック載せる案は取らない。** upstream PR と実車配備のラグが critical path から外れる。

**切り分け** — §10.3 が挙げた fatal 候補のうち、車両側の宣言に頼る必要があるのは 3 つだけである。

| 材料 | 誰が知っているか | どこで入れるか |
|---|---|---|
| pose の出どころ（車両 NDT か replay NDT か） | **ツール自身**（どの bag のどのトピックを読んだか） | Stage 1 が fatal に書く。ノード改造も宣言も要らない |
| 適用 SF | **生 bag**（`twist_with_covariance` / `velocity_status` の比、§10.1） | Stage 1 が baseline バケツに書く。**ただし replay bag の同じ比は使えない**（リプレイ中の `vehicle_velocity_converter` は dev 側の param を使うので、映るのは車両の適用値ではない）。残件 2 の mtime 依存が消えるのは生 bag を読む走行だけ |
| PCD 地図の版 / NDT パラメータ / キャリブレーション | 車両側（他チームの変更） | **エポック宣言**（下） |

**機構 — 測定エポック**: 手順書に「変更したら再測定」と書くだけでは守られたかが後から読めない。台帳に乗せて `sf_decide` が従う形にする。

1. `policy.yaml` に `epoch:` を宣言する（`id` / `started` / `reason` ∈ {`pcd_map`, `ndt_param`, `calibration`, `autoware_deploy`} / `declared_by` / `note`）。`policy_sha256` は既に `decision` 行にあるので、宣言はバージョン管理と台帳の両方に残る
2. 台帳に `record_type=epoch` 行を足す（append-only の 3 型目。既存 2 型はそのまま）
3. グループ鍵を `(config_fingerprint, estimator, epoch_id)` にする。`epoch_id` は `run_date` とエポック表の突き合わせで**後から引ける**ので、Stage 1 / 2 の再実行は要らない。既存の `require_same_config` と合流の門番はそのまま効く
4. 新エポックで N が足りない間は `action=blocked, reason=epoch_rebaselining`（例: `E2 開始 2026-09-08、N=4 / N_base=7、別日 1/2`）を返す。**宣言すると何本走り直しになるかがその場で出る**ので、宣言が「面倒だから黙っておく」対象になりにくい。古いベースラインを新エポックの走行と比べる取り違えも構造的に防げる

**運用手順書に足すこと**: 変更の通知経路は他チーム持ちなので、

- (a) 変更した人ではなく**受け取った測定側がエポックを切る**（受け取りを記録する場所を決める）
- (b) 取得日ごとに「地図版・Autoware 版・最終キャリブ日」の 3 文字列を当日メタに残す。1 回の通知ではなく**毎回の記録**で取りこぼしを拾う（`--vehicle-param` と同じ扱い）
- (c) キャンペーン中は 3 つを触らない期間として合意する（$N_{base}$ 7 本 × 別日 ≥2 を無駄にしないため）

**残るリスクと、それに払う最小のコスト**: 宣言に頼る以上、**未宣言の変更は静かに混ざる**。結果は「ツールが落ちる」ではなく「摩耗と誤読して誤った SF を実機に当てる」で、台帳に署名付きで残る分だけ後から厄介である。新規には作らず、既にある材料で証人を 1 つ残す。

- 台帳の `regress_gap_pct` / `regress_resid_rms_m` / pose ノイズの帯を、エポック内で監視する（列は既にある）
- §10.4 の**定期 replay 1 本との突合**を、頻度を決めて手順書に書く
- 適用 SF は毎回生 bag の比から確定する（自分たちの変更は宣言に頼らずに取れる）

**10.4 への効き**: 「失うもの」の**「構成の凍結が車両側に移る」は、「構成の区切りを人が宣言し、台帳が強制する」に置き換わった。** 生 bag 切替そのものはまだ決めていない —— 残るのは §10.4 末尾の確認（生 pose の荒さが replay より本当に大きいか、複数走行で）だけである。
