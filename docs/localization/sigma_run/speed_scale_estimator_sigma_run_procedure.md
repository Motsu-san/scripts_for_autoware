# σ_run 測定手順書（TODO#1 / S2-1）

> **対象**: `speed_scale_estimator_offline_aggregation.md` の実装 #0〜#8 完了状態で、走行を積んで σ_run を実測するまでの手順。
> **状態**: 2026-09-11 時点。**観測量は Phase A で `regress_arc` + δ に昇格済**（§0）。実装 #9（`sf_decide.py`）は**未着手**なので、σ_run の算出は `sfagg.stats` を直接叩く小スクリプトで行う。
> **関連**: [オフライン集計・判定ツール設計](speed_scale_estimator_offline_aggregation.md) ／ [測定区間の抽出](speed_scale_estimator_measurement_section_extraction.md)
> **ツール**: `~/scripts_for_autoware/speed_scale_place_dependency/`

---

## 0. σ_run とは何か（測る対象の定義）

```text
x̂_s   = OLS(切片あり) で Σ‖Δp‖ の累積を車輪積分距離に回帰した傾き / (1 + δ·Δv/D)
                                                  … 区間 1 通過 = 1 サンプル
x̂_run = Σ_s w_s · x̂_s                            … 走行あたり 1 スカラー（w_s = 区間長重み）
σ_run = std(x̂_run over N 走行, ddof=1)            … ★これが測定対象
```

> **観測量は 2026-09-11（Phase A）に変わった。** それ以前は
> `x̂_s = D_arc(窓の端点間の弧長) / ∫ v_wheel dt` で、**窓内に pose が何本あっても両端 2 本
> でしか決まっていなかった**（窓端の縦オフセット差 Δe が丸ごと x̂ に乗る）。窓内の全 pose で
> 回帰することで σ_run が 1.4〜2.7 倍下がり、δ（`velocity_status` の stamp オフセット）を
> 観測量に当てることで両群とも**窓位置掃引の 11 窓位置すべて**で `runs_needed` が有限になった。
> → [Phase A 実施記録](../phase_A/phase_a_execution_record.md) / [実行計画](../phase_A/phase_a_observable_promotion_plan.md)
>
> | | 列 | 役 |
> |---|---|---|
> | **主** | `x_hat_regress_arc` | 回帰 + δ 補正済み。`--estimator regress_arc`（既定） |
> | 併記 | `x_hat_regress` | 投影分子版。**`regress` − `regress_arc` が構成ドリフトの検出器** |
> | 併記 | `x_hat_arc` / `x_hat_chord` | 端点（旧観測量）。δ は当たらない。対比用 |
> | 検算 | `x_hat_regress_arc_raw` / `x_hat_regress_raw` | δ 未補正。`run.json` の `delta_qc.reproduces_x_hat_run` がこれで検算する |
>
> **δ は構成の属性**で、`sections.yaml` の `meta.aggregation.delta_ms` に書く（`config_fingerprint`
> の fatal 材料）。CLI からは渡せない —— 二重に当たる事故を構造的に塞ぐため。
> **ルート・車両が変われば `sf_delta_identity.py lag` で測り直すこと**（odaiba_shinagawa /
> 2026-07-23 / 車両 `e14508f0` は 45.9 ms。odaiba_rinkai は未測定なので δ 無しで運用中）。

**σ_run は「同じ区間集合を同じ重みで通ったときの、走行ごとのオフセットのばらつき」**。積載・気温・タイヤ状態など走行ごとに変わる要因の合計であって、区間内の測定ノイズではない。

区間集合も重みも固定なので `x̂_run` は走行あたり 1 個のスカラーになる。そのばらつきを直接測れば、**区間間の空間自己相関も実効独立本数も一次推定には効かない**（設計 §σ_run の統計処理）。だから手順は「N 本の `x̂_run` を集めて std を取る」だけに落ちる。難しさは統計ではなく **N 本が本当に同一条件かを保証すること** にある。

### なぜ重要か
σ_eff = σ̂_run · √(1/N + 1/N_base) が判定式のデッドバンドを決める。距離はもう律速でない（1 走行で SE 0.0072%）ので、**σ_run だけが「何走行積めば書き換え判定ができるか」を決める**。§6.5 のクリティカルパス 2 本のうちの片方。

---

## 1. 前提条件（ここを外すと測っても意味が無い）

### 1.1 bag に必須トピックが 4 本あること

| トピック | 用途 | Hz | 必須 |
|---|---|---|---|
| `/localization/pose_estimator/pose` | **分子 D_pose** ＋ 経路 ＋ env_id 判定 | 10 | ✅ |
| `/vehicle/status/velocity_status` | **分母 D_wheel** ＋ NDT ステップ残差 QC | 100 | ✅ |
| `/sensing/imu/imu_data` | ω_z（区間同一性・すべり角・ゲート再現） | 193 | ✅ |
| `/localization/pose_estimator/initial_to_result_relative_pose` | QC（NDT 符号つき補正、ε_map 代理） | 10 | ✅ |
| `/sensing/speed_scale_estimator/debug_info` | 異常検知記録・クロスチェック | 3.3 | — |

- `/localization/environment_adaptor/debug/environment_id` は**不要**（LL2 + pose からオフライン判定。実測で完全一致）
- **生センサ bag（lidar packets + `imu_raw` + `velocity_status`）はそのままでは使えない。** `pose` が無いので分子が作れない。Autoware でリプレイして localization 出力を録り直す
- `imu_raw` ≠ `imu_data`。`imu_corrector` を通した後の `imu_data` が必要
- 欠けていても `sf_extract_run.py` は例外にせず「全区間 found=False」で `passes.csv` を書く。**エラーが出ないことを「取れた」と誤読しないこと**（`meta.json` の `topic_presence` を必ず見る）

### 1.2 全走行が同一の測定区間を通ること

σ_run は「固定した同一区間集合」が前提。`sfagg.stats.matrix_from_runs()` は区間集合が 1 走行でも違えば例外を投げる。

- **走行前に、対象の地図とルートに対して測定区間が抽出済みであること** → **Step 0**
- **地図が変わったら区間は使い回せない。** `sf_measurement_sections.yaml` は特定の `lanelet2_map.osm` の幾何に紐づいており、`map_sha256` は `config_fingerprint` の **fatal** キーに入っている
- 区間は最低 100 m・巡航速度 6 m/s 以上が必要。stop&go の都市路では区間が取れないことがある

### 1.3 構成が同一であること

`config_fingerprint` が違う走行は混ぜない。fatal に入るのは以下で、**1 つでも変われば別グループ**になり σ_run を一緒に計算してはいけない。

```text
sections_geometry_sha256, map_sha256, weights_sha256,
section_ids, total_length_m, aggregation, environment
```

`sections_file_sha256` / `topic_presence` / `topic_map` / ノードの param スナップショットは **warn** バケツ（`debug_info` を落とした bag を別グループに落とさないため意図的に fatal にしていない）。

**`aggregation` には `delta_ms` が入る（Phase A）。** δ は観測量そのものを動かすので `WINDOW_KEYS`（= 食い違ったら再抽出しかない）に属し、値が違えば自動的に別グループになる。歯止めは二重で、

| 混ぜ方 | 止まり方 |
|---|---|
| Phase A 前の `passes.csv` | `passes.csv に必須列が無い: x_hat_regress_arc` で exit 2（`REQUIRED_COLUMNS`） |
| δ の違う構成 | `窓の定義が Stage 1 と違う: delta_ms 45.9 -> 40.0` で exit 2（fatal） |

**`estimator` は fingerprint に入らない。** Stage 1 が 4 推定量すべてを計算するので、入れると Stage 1 と Stage 2 の digest が原理的に一致しなくなる。**その代わりグループ分けの鍵は `(config_fingerprint, estimator)` の組**（`sfagg.config.group_key()`。run.json の表示も `<digest>... / <estimator>` になる）。digest だけで束ねると、同じ `runs/` に貯まった `--estimator arc` の run.json と既定 `regress_arc` の run.json が 1 グループになり、**端点比で 0.01〜0.02% 違う x̂_run が黙って一緒に平均される。**

**δ は `passes.csv` 自身とも突き合わせる。** `config_fingerprint` は「構成が何を指示したか」しか見ておらず、**観測量に実際に何が当たったかは `passes.csv` の `delta_ms_applied` 列にしか書いていない**。この 2 つが食い違うと Stage 2 が exit 2 で止まる:

```
エラー: δ の食い違い: passes.csv に当たっている δ と構成 (sections.yaml の meta.aggregation.delta_ms) が違う
  passes.csv (delta_ms_applied): 45.9 ms
  構成 (meta.aggregation.delta_ms): 無し
```

この検査が要る理由は、**`meta.json` を伴わずに `passes.csv` を運ぶと（`--no-meta` や sidecar の付け忘れ）窓の食い違い検査が warn に落ちる**こと。データ自身を正とするこの検査だけが、そこでも効く。

---

## 2. 必要走行数

| N | できること |
|---|---|
| 1 | σ_run 不能。代用 SE のみ（`fallback_sigma_run`、走行内の区間間ばらつき／√S_eff。**実測で 2.7 倍過大**） |
| 2 | σ_run **推定不能**（自由度 1 で相対誤差 76%）。`min_runs=3` 未満は設計どおり判定しない |
| 3 | σ_run が出る最小。ただし 90% CI が ±35% 超で実用にならない |
| 5 | 成分分解（σ_a / σ_b / σ_e）が回る（`VC_MIN_RUNS`） |
| **10 以上** | **実用レンジ。ここを目標にする** |

> 走行を「1 日 5 本」で積む前提なら 2 日で N=10。**同一構成・同一ルートである限りにおいて**、日を分けても問題ない（むしろ積載・気温の変動を拾うので σ_run の意味に合う）。

> **2026-09-17 追記**: 「10 以上」は最小限の目安。現行区間（odaiba_shinagawa、$N_{base}$=7）で完了条件（§5、点推定 ≤ $c(N)$）を満たす必要本数は **SW 16 / NE 15 本**（σ̂ 0.0440 / 0.0434%、乾き、複数日プール）で、実績は 22 / 24 本（§5 の到達状況表）。1 日に取れる合格本数は 2〜8 本なので **3〜4 取得日**を要し、同一日で完結させる設計は成立しない（[Phase C 実施記録 §12.4](../phase_C/phase_c_execution_record.md)）。CI 上限で示すなら 76 / 68 本。

---

## 3. 手順

> **用語の注意 — 2 種類の「ステージ」がある。混同しないこと。**
>
> | 呼び方 | 何の段階か | 頻度 |
> |---|---|---|
> | **Stage A / Stage B** | **測定区間の抽出**（どこを測るか決める）。Step 0 | 地図・ルートごとに 1 回 |
> | **Stage 1 / Stage 2** | **オフライン集計ツールの処理段**（Stage 1 = bag→`passes.csv`、Stage 2 = `passes.csv`→`run.json`）。Step 2 / Step 3 | 走行ごと |

作業ディレクトリ:
```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
SECTIONS=~/autoware_map/<map>/<version>/sf_measurement_sections.yaml
MAP=~/autoware_map/<map>/<version>/lanelet2_map.osm
```

### Step 0 — 測定区間を抽出する（Stage A → Stage B）

**地図かルートが変わったら必ずここから始める。** 詳細は [測定区間の抽出](speed_scale_estimator_measurement_section_extraction.md)。

この段は σ_run 測定の**前提を作る手順**で、ルート・地図ごとに 1 回だけ実施する。以後は出力を固定して使う。

| | Stage A | Stage B |
|---|---|---|
| 位置づけ | **必要条件** | **十分条件** |
| 入力 | `lanelet2_map.osm` **のみ**（bag 不要） | Stage A の候補 ＋ **実走行 2 本以上の pose** |
| 判定 | A1〜A10: 勾配 ≤0.5% / Rmin ≥500 m / 停止地物から ≥30 m / 単路 / `degenerate_area` から ≥50 m / 制限速度 ≥40 km/h / 連続長 ≥100 m / 方向別 | B1 カバレッジ ≥0.98 / B2 min_speed 6.0 / B3 \|a_long\| p90 ≤0.2 / B6 パスあたり pose ≥30 / B7 \|ω_z\| ≤0.05 / B8 横位置レンジ ≤3.0 m |
| ツール | `extract_sf_measurement_sections.py` | `rescore_sf_sections_arc.py` |
| 出力 | `candidates.yaml` | **`sf_measurement_sections.yaml`** ← Step 2 以降の入力 |

#### 0-a. 地図の同一性を確認する（使い回せるかの判定）

```bash
sha256sum ~/autoware_map/<map>/<version>/lanelet2_map.osm
python3 -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['meta']['map_sha256'])" \
    <既存の sf_measurement_sections.yaml>
```

**一致しなければ Stage A から作り直す。** 地図名やエリア名が同じでも版が違えば別物で、以下がすべて変わる:
`ele`（A2 勾配）／境界ジオメトリ（A3 曲率半径・センターライン生成）／`stop_line`・`traffic_light`・`crosswalk_polygon`（A4 クリアランス）／`degenerate_area`（A6）／`speed_limit`（A7）／lanelet の接続（A5 単路判定）。

> **地図が違う状態で区間を使い回すと `config_fingerprint` の fatal（`map_sha256` / `sections_geometry_sha256`）で別グループに落ち、σ_run を一緒に計算できない。** 気づかずに `--allow-mixed-config` で通すのが最悪の失敗。

#### 0-b. Stage A（地図のみ）

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/<map>/<version>/lanelet2_map.osm

python3 extract_sf_measurement_sections.py $M --sweep            # 閾値スイープ表だけ見る
python3 extract_sf_measurement_sections.py $M -o candidates.yaml # 候補を出す
```

- **`--sweep` を先に見る。** A4 クリアランス × A2 勾配で「どの閾値でどれだけの長さが取れるか」の表が出る。閾値は決め打ちにせずここから選ぶ
- 確定集合を作り直すときは `--stable-ids <既存の確定 yaml>` で区間ラベルを維持する（付け替わると台帳が読めなくなる）
- **ルート限定はしない。** `--route-from-cells` は 2026-09-08 に廃止済み（実走行での絞り込みは Stage B の仕事で、そちらのほうが厳密）

参考値（odaiba_rinkai `1155-20240731082427587906`、2026-09-08 実測）: A1/A5/A7 通過 995 lanelet → チェーン 436 本 → A2-A6 通過 21,070 m → **A9 適用後 51 区間 / 8,045 m**、双方向 12 組。

#### 0-c. 座標系と勾配計算の検算（新しい地図では必ず回す）

```bash
python3 sf_route_cells.py --bag <bag1> --bag <bag2> ... -o route_cells.csv
python3 extract_sf_measurement_sections.py $M --validate route_cells.csv
#   期待: 傾き -1 付近 / corr -0.83 付近
```

LL2 の `ele` から出した勾配が実測 pitch を予測できているかの確認。**ここがずれていたら A2 が機能していないので Stage A の結果を信用してはいけない。**

#### 0-d. Stage B（実走行の pose で採点）

```bash
python3 rescore_sf_sections_arc.py candidates.yaml --map $M \
    --bag run1=<bag1> --bag run2=<bag2> \
    --compare <既存の確定 yaml>  \
    -o sf_measurement_sections.yaml
```

- **走行 2 本以上が必要**（B5 走行間再現性のため）
- **往復走行では向きごとに 2 回回す**（A10: dir 0/1 は別区間として扱う）
- `--env-source ll2`（既定）で `degenerate_area` 判定を LL2 から行う。`environment_id` トピックは不要
- `--b4-mode qc`（既定）で B4（`ndt_long_signed` 偏差）は記録のみ。ハードゲートにしない
- `--compare` を付けると区間集合が変わったかを判定してくれる
- Stage B は `pose` / `velocity_status` / `imu_data` / `initial_to_result_relative_pose` を bag から読む（§1.1 と同じ 4 本）

出力を `~/autoware_map/<map>/<version>/sf_measurement_sections.yaml` に置き、**以後これを固定する**。

チェック:
- [ ] `--sweep` の表を見て閾値を選んだ（決め打ちしていない）
- [ ] `--validate` の傾き・corr が期待範囲
- [ ] Stage B 後の区間数と総延長が σ_run に足りる（参考: 確定 9 区間 / 1,335 m で 1 走行あたり加重 SE 0.0072%）
- [ ] 出力 yaml の `meta.map_sha256` が実際の地図の sha256 と一致

---

### Step 1 — 走行前に構成を固定して記録する

```bash
python3 -m sfagg.config --sections "$SECTIONS" --map "$MAP" \
    --env-param   <...>/environment_adaptor.param.yaml \
    --node-param  <...>/speed_scale_estimator.yaml \
    --vehicle-param <...>/vehicle_velocity_converter.param.yaml
```

出力の `config_fingerprint` を記録しておく。**以後の全走行でこれが一致していることが σ_run の成立条件。**

チェック:
- [ ] `sf_measurement_sections.yaml` が対象ルートのものである
- [ ] `map_sha256` が `sections.yaml` の `meta.map_sha256` と一致（不一致は fatal）
- [ ] 走行期間中に `speed_scale_factor` を触らない（触ったら baseline が動く）

### Step 2 — 走行ごとに Stage 1（bag → passes.csv）

```bash
python3 sf_extract_run.py \
    --bag <bag ディレクトリ or db3/mcap> \
    --sections "$SECTIONS" \
    --map "$MAP" \
    --env-param <...>/environment_adaptor.param.yaml \
    --node-param <...>/speed_scale_estimator.yaml \
    --vehicle-param <...>/vehicle_velocity_converter.param.yaml \
    --run-id <YYYYmmdd_HHMMSS> \
    -o runs/
```

出力:

| ファイル | 内容 |
|---|---|
| `runs/<id>.passes.csv` | 区間パスごとの観測量と QC（**完成した観測量**） |
| `runs/<id>.meta.json` | `topic_presence` / `topic_map` / `config` / bag の sha256 |
| `runs/<id>.trace.csv.gz` | 区間内の生系列（窓を切り直せる。一次資料） |
| `runs/<id>.ticks.csv.gz` | `debug_info` 由来（無ければ書かれない） |

**この時点で bag は破棄してよい**（設計の 2 段構え）。ただし `trace.csv.gz` / `passes.csv` は無期限保持。

チェック（`meta.json`）:
- [ ] `topic_presence` の pose / velocity / imu / ndt が全て `true`
- [ ] `missing_*` が空

### Step 3 — 走行ごとに Stage 2（passes.csv → run.json）

```bash
python3 sf_aggregate_run.py --sections "$SECTIONS" \
    --passes runs/<id>.passes.csv -o runs/
```

`runs/<id>.run.json` の見るべきフィールド:

| フィールド | 意味 |
|---|---|
| `p2_verdict` | **走行の採否**。`false` なら σ_run に入れない |
| `p2_failed_sections` | 落ちた区間と理由 |
| `x_hat_run` | **★σ_run の材料。走行代表値** |
| `sections_used` / `sections_missing` | 区間集合。全走行で一致していること |
| `x_hat_by_section` | 区間別 x̂（成分分解に使う） |
| `weights` / `weights_sha256` | 区間長重み |
| `x_hat_run_se_sections` | 走行内 SE（σ_run とは別物。混同しない） |
| `config_fingerprint` | グループ分けの鍵 |
| `arc_chord_gap` | 弧長と弦長の差。走行間で動いたら pose ノイズ水準の変化を疑う |
| `estimator` | 使った推定量（既定 `regress_arc`）。**Stage 3 はこれと `config_fingerprint` の組でグループ分けする** |
| `x_hat_run_regress_arc` / `x_hat_run_regress` / `x_hat_run_arc` / `x_hat_run_chord` | 4 推定量の走行代表値。**どれを選んでも 4 つとも出る** |
| `regress_gap` | **構成ドリフトの検出器**（投影分子 − 弧長分子）[%]。ルート固有の値なので**ベースラインで記録し、そこから外れたら構成が動いた印**（SW −0.0455% / NE −0.0399% / rinkai −0.0256%） |
| `endpoint_gap` | 端点からの動き [%]。**δ 未補正どうしの比較**なので、推定量を替えた効果だけが出る |
| `delta_qc.reproduces_x_hat_run` | **δ の検算。** `*_raw` + δ が `x_hat_run` を再現するか。`false` なら `passes.csv` の δ と構成の δ が食い違っている（再抽出） |
| `delta_qc.x_hat_run_shift_pct` | δ が x̂_run を動かした量 [%]（補正前基準） |

P2 のハードゲート（既定値、`run.json` の `p2_thresholds`）:

```text
min_coverage 0.98 / min_speed 6.0 m/s / max_wz 0.05 rad/s / max_lat_range 3.0 m
max_pose_gap 0.5 s / max_vel_gap 0.2 s / max_imu_gap 0.2 s
env_all_zero / contiguous / ndt_present
```

> **P2 での棄却はエラーではなく正常な棄却。** 区間を途中で外れた走行、IMU が欠けた走行、`initial_to_result_relative_pose` が無い走行はここで落ちるのが設計どおり。棄却された走行は理由と一緒に台帳に残す。

### Step 4 — Step 2〜3 を N 走行ぶん繰り返す

```bash
for bag in <bag1> <bag2> ...; do
  python3 sf_extract_run.py --bag "$bag" --sections "$SECTIONS" --map "$MAP" -o runs/
done
python3 sf_aggregate_run.py --sections "$SECTIONS" --passes runs/*.passes.csv -o runs/
```

`sf_aggregate_run.py` は複数 `passes.csv` を受けられるが、**構成が食い違うと停止する**（`--allow-mixed-config` で明示的に上書き可能。ただし σ_run では原則使わない）。

### Step 5 — 構成グループを確認する

```bash
python3 -m sfagg.config --run-json runs/*.run.json
```

グループが 2 つ以上に割れたら、**割れた理由が名指しで出る**。σ_run は**グループごとに別々に計算する**。混ぜてよいのは warn 差分だけ。

### Step 6 — σ_run を算出する

実装 #9（`sf_decide.py`）が未実装なので、`sfagg.stats` を直接使う。最小形:

```python
# PYTHONPATH=~/scripts_for_autoware/speed_scale_place_dependency で実行
import glob, json
from sfagg import config as sfcfg, stats as sfst

runs = [json.load(open(p)) for p in sorted(glob.glob("runs/*.run.json"))]
runs = [r for r in runs if r["p2_verdict"]]                    # ① P2 で落ちた走行を外す
assert len(sfcfg.group_runs(runs)) == 1, sfcfg.explain_groups(runs)   # ② 構成が 1 グループ
sets = {tuple(r["sections_used"]) for r in runs}
assert len(sets) == 1, sets                                    # ③ 区間集合が同一
section_ids = list(next(iter(sets)))

sr = sfst.sigma_run([r["x_hat_run"] for r in runs])            # ④ σ_run
print(sr.as_dict())
```

`SigmaRun` の読み方:

| フィールド | 意味 |
|---|---|
| `estimable` | **これが `True` のときだけ σ_run を使ってよい** |
| `reason` | `estimable=False` の理由（N<2 / N<min_runs） |
| `sigma_run` | 判定に使う値（floor 適用後） |
| `sigma_run_raw` | `std(ddof=1)` そのもの |
| `floored` | floor に持ち上げられたか（`True` なら σ_run は推定値ではなく下限値） |
| `ci_lo` / `ci_hi` | χ² の信頼区間（既定 90%） |
| `df` | 自由度 N−1 |
| `source` | `"runs"` / `"fallback_sections"` / `"none"` |

続けて判定用の量:

```python
N_BASE = 7            # x̂_base を作った走行数（2026-09-14 確定: 07-23 の既存 7 本。Phase B 計画書 §2.1）。未確定なら None（下の警告を読む）
seff = sfst.sigma_eff(sr.sigma_run, sr.n, N_BASE)      # σ̂_run·√(1/N + 1/N_base)
band = sfst.dead_band(seff)                            # k·σ_eff, k=2.5（2026-09-17。旧 2.0）
need = sfst.runs_needed(sr.sigma_run, 2e-4, N_BASE)    # σ_eff ≤ 0.02% に必要な N（点推定）。None = 到達不能
```

> **2026-09-14 — σ̂_run はベースライン群とプールする**（[Phase B 計画書 §2.2](../phase_B/phase_b_execution_plan.md)、[設計の判定式](speed_scale_estimator_offline_aggregation.md)）。
> 上の `sr` は判定群だけの std で、これは **F 比の検査と非プール版の併記**に使う。判定に使う σ̂ は
>
> ```python
> base = [json.load(open(p)) for p in sorted(glob.glob("runs_sw53_pa/*.run.json"))]   # ベースライン群（凍結）
> srp = sfst.sigma_run_pooled([r["x_hat_run"] for r in base], [r["x_hat_run"] for r in runs])   # Phase B Step 0 で追加
> # srp.df = N_base + N − 2、srp.ci_hi が c(N) = 2e-4 / sqrt(1/N + 1/N_BASE) 以下なら §5 の「CI 上限」条件を満たす
> # srp.as_dict()["f_ratio"] が f_crit を超えたらプールせず sr（判定群のみ）で読む
> ```
>
> **`sf_sigma_run.py` ができた（2026-09-14）。** 上の断片と同じことを、母集団の検査（P2・単一グループ・`sections_used`）・
> F 比・$c(N)$・合否・必要 N・日ごとの群平均・`regress_gap` 帯まで込みで出す:
>
> ```bash
> cd ~/scripts_for_autoware/speed_scale_place_dependency
> python3 sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \
>     --sections sf_measurement_sections_sw_a4_53_a9_53.yaml [--json report_sw.json]
> # exit 0 = 完了条件（CI 上限 ≤ c(N)）を満たした / 1 = まだ / 2 = 同じ母集団でない
> ```

N≥5 なら成分分解も回る（σ_run の中身の診断）:

```python
M, rids, sids = sfst.matrix_from_runs([r["x_hat_by_section"] for r in runs],
                                      section_ids, [r["run_id"] for r in runs])
vc = sfst.variance_components(M, rids, sids)
# vc.sigma_a … 走行効果（σ_run の中身）
# vc.sigma_b … 場所効果（ε_map など。差分では消える項）
# vc.sigma_e … 残差（測定ノイズ + 走行×区間の交互作用）
se = sfst.s_eff([runs[0]["weights"][s] for s in section_ids],
                section_series=vc.section_series())
```

---

## 4. 間違いやすい点（チェックリスト）

### 定義の取り違え
- [ ] **`x_hat_run_se_sections` を σ_run と読まない。** これは走行内の区間間ばらつきから作った SE で、場所効果 b_s を含む。実測で「走行内 0.0197% vs 走行間 0.0072%」と 2.7 倍過大
- [ ] **`fallback_sigma_run()` の値を σ_run として報告しない。** `estimable` は偽のまま。判定を通りにくくする側に外すので保険にはなるが推定値ではない
- [ ] **`floored=True` のときの `sigma_run` は下限値。** 既定 floor は 1e-5（0.001%）で実測（0.0160%）の 1/16 なので通常は張り付かないが、張り付いたら記録の健全性を疑う

### 統計の報告のしかた
- [ ] **σ_run は必ず CI を併記する。** N=7 で 90% CI ≈ ±35%。N=3 では ±35% を大きく超える
- [ ] **「±xx%」と書かない。** χ² CI は非対称で、対称表記にすると上側を 3 分の 1 に見せてしまう。`[lo, hi]` で書く
- [ ] `N_base` を `None` にした σ_eff は 1/N_base 項が落ちている。**その場合 Δ に ε_map が丸ごと乗る**（実測 +0.10%）ので、σ_eff だけ見て判定に進まない
- [ ] `runs_needed()` が `None` を返すのは「到達不能」。バグではない（σ_eff は N→∞ でも σ̂_run/√N_base までしか下がらない）

### 区間と地図
- [ ] **地図が変わったら Stage A から作り直す**（Step 0-a）。地図名やエリア名が同じでも版が違えば別物
- [ ] 別ルート・別地図の `sf_measurement_sections.yaml` を使い回さない
- [ ] Stage A の閾値を `--sweep` を見ずに決め打ちしない
- [ ] 新しい地図で Step 0-c（`--validate`）を飛ばさない。A2 が機能していない可能性を潰せない
- [ ] 確定集合を作り直すとき `--stable-ids` を付ける（区間ラベルが付け替わると台帳が読めなくなる）

### データの取り扱い
- [ ] **構成グループを跨いで σ_run を計算しない**（Step 5 を飛ばさない）
- [ ] **`--allow-mixed-config` で地図違いを通さない。** これが最悪の失敗（fatal を無効化して別地図の x̂ を混ぜる）
- [ ] **P2 で落ちた走行を混ぜない**、かつ **落ちた走行を黙って消さない**（棄却理由を残す）
- [ ] 区間集合が 1 走行でも違ったら止まる。欠けた区間を nan で埋めて先に進むと b_s の意味が走行ごとに変わる
- [ ] 走行期間中に `speed_scale_factor` を書き換えない
- [ ] `ndt_long_signed`（NDT 符号つき補正）は **選定基準・QC には使えるが因果の主張には使えない**（`v_pose` が NDT pose 差分由来なので `ratio` と機械的に結合している可能性がある）

### 環境
- [ ] `scipy` を使わない（この環境の scipy 1.8.0 は numpy 1.26.4 と非互換警告を出す）。χ² は `sfagg.stats.chi2_ppf`（Wilson–Hilferty 初期値 + Newton 補正）を使う
- [ ] `sfagg` の import には `PYTHONPATH` にツールディレクトリが必要

---

## 5. 完了条件

> **用語 — $c(N)$ / $c(\infty)$ と「窓位置掃引」**（[ロードマップ §1.2](speed_scale_estimator_sigma_eff_roadmap.md) が定義。2026-09-11 に旧称「崖」「窓掃引」から統一）
>
> | 記号・語 | 意味 | 越えたら / 値 |
> |---|---|---|
> | **許容上限 $c(N) = 0.02\%/\sqrt{1/N+1/N_{base}}$** | **その走行本数 $N$ で** σ_eff ≤ 0.02% を満たせる σ_run の上限 | **走行を足せば届く**（必要本数が増えるだけ）。$N$=7, $N_{base}$=6 で **0.0359%** |
> | **到達限界 $c(\infty) = 0.02\%\sqrt{N_{base}}$** | $N$ をいくら積んでも σ_eff ≤ 0.02% に届かなくなる境界 | **走行では解決しない**（`runs_needed` = `None`）。$N_{base}$=6 で **0.0490%** |
> | **窓位置掃引** | 測定窓の**長さを変えずに**、区間内を `--stride` 刻みで**平行移動**して各位置で σ_run を出すこと（`sf_window_sensitivity.py --mode groupest`）。既定は 2 m 刻み × 11 窓位置 | 窓の**長さ**を変える「窓長掃引」、両端を詰める「詰め掃引」とは別物 |


> **2026-09-11 に書き換えた。** 旧版は「N ≥ 10」と「`runs_needed` が有限値」の 2 行が機能して
> いなかった（[ロードマップ §6](speed_scale_estimator_sigma_eff_roadmap.md) / [実施記録 §18.5 (3)](verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md)）。
> N ≥ 10 は odaiba_shinagawa では達成不能（7 本で打ち止め）、`runs_needed` は
> **到達限界 $c(\infty)$ の直上では窓位置だけで有限と `None` を跳ぶ**。前者は
> 「現 N での**許容上限** $c(N)$ を下回る」に、後者は「**窓位置掃引**で有限になった窓位置の割合」
> に置き換えた（$c(N)$ / $c(\infty)$ の定義は下の用語ブロック）。

- [ ] Step 0 完了: 対象地図に対する Stage A → Stage B が通り、`sf_measurement_sections.yaml` の `meta.map_sha256` が実地図と一致
- [ ] 全走行で `p2_verdict=true`、`config_fingerprint` 単一グループ、`sections_used` 全走行一致
- [ ] **観測量が `regress_arc` + δ 補正であり、`endpoint` / `regress` が QC 併記されている**（`run.json` の `estimator` と `delta_qc.delta_applied_in_observable`）
- [ ] **`delta_qc.reproduces_x_hat_run = true`**（δ の検算が通っている）
- [ ] `SigmaRun.estimable = True` かつ `floored = False`
- [ ] σ̂_run と 90% CI が出ている
- [ ] **$\hat\sigma_{run} \leq$ 許容上限 $c(N) = 0.02\% / \sqrt{1/N + 1/N_{base}}$** ← **完了条件（2026-09-17 改訂）。** σ̂ は F が通ればプール、破れたら判定群だけの std。N は複数日で積んだ判定群の本数
- [ ] ~~**$\hat\sigma_{run}$ の 90% CI 上限も許容上限 $c(N)$ を下回る** ← **本来の完了条件。Phase B の到達点**~~ → **併記のみ**（2026-09-17。σ_eff の CI 上限を到達状況表に載せ、Phase D の k=2.5 で受ける。[ロードマップ §6](speed_scale_estimator_sigma_eff_roadmap.md)）
- [ ] **雨中・ウェットの走行を除外して評価している**（[Phase C 計画 §2.4](../phase_C/phase_c_execution_plan.md)。`sf_sigma_run.py --road-state <phase_c_weather_join.py --write-road-state の JSON>`、2026-09-17）
- [ ] **窓位置掃引で `runs_needed` が有限になる窓位置の割合が 11/11**
- [ ] **窓くじ 1σ が併記されており、それが「絶対値の不確かさ」であることが明記されている**（N では下がらない量）
- [ ] **`regress_gap` がベースラインから外れていない**（構成ドリフトの検出器。§0 の表）
- [ ] **N に別日の走行が含まれている**（日間 $\sigma_{vehicle}$ が入っていること。Phase C）
- [ ] 成分分解（σ_a / σ_b / σ_e）が出ており、σ_a が σ̂_run と整合している（S ≥ 3 が要る）
- [ ] 棄却走行の一覧と理由が残っている

**2026-09-11 時点の到達状況**（odaiba_shinagawa / N=7 / N_base=6。[Phase A 実施記録](../phase_A/phase_a_execution_record.md)）:

| 群 | σ̂_run | σ_eff | 許容上限 $c(7)$ = 0.0359% | CI 上限での σ_eff | 有限窓位置 |
|---|---|---|---|---|---|
| SW | 0.0266% | 0.0148% | ✅ | 0.0283% ❌ | 11/11 |
| NE | 0.0241% | 0.0134% | ✅ | 0.0256% ❌ | 11/11 |

**点推定は満たした。CI 上限がまだ満たせていない** —— そこが Phase B。

**2026-09-17 時点の到達状況**（odaiba_shinagawa / $N_{base}$=7 / 判定群は 07-21・27・28・30 の 4 日、乾き、B8b 2.5 m。`sf_sigma_run.py --road-state phase_c_road_state_20260917.json`、[Phase C 実施記録 §14](../phase_C/phase_c_execution_record.md)）:

| 群 | N | σ̂_run（プール） | c(N) | 点推定 | σ_eff | σ_eff の CI 上限 | F（臨界） | 非プール σ̂ → 点推定 |
|---|---|---|---|---|---|---|---|---|
| SW | 22 | 0.0440% | 0.0461% | ✅ | 0.0191% | 0.0247% | 2.66（3.86） | 0.0474% ❌（必要 N 29） |
| NE | 24 | 0.0434% | 0.0466% | ✅ | 0.0187% | 0.0239% | **3.84（3.85）** | 0.0472% ❌（必要 N 28） |

**改訂後の完了条件（点推定 + 別日 + 雨中除外）は両群とも満たした。** ただし NE の F は境界にあり、日を積んで破れれば σ̂ は非プールで読み、あと 1 取得日分（5〜6 本）が要る。CI 上限（旧条件）は SW 0.0569 / NE 0.0556% で未達（必要 N 76 / 68）。点推定条件での必要 N は **SW 16 / NE 15**（`runs_needed_point`）で、22 / 24 本はこれを満たしている。

**2026-09-14 追記**: Phase B の実行計画を作成（[Phase B 実行計画](../phase_B/phase_b_execution_plan.md)）。N_base は **7**（上表の既存 7 本をベースラインに凍結）、σ̂_run は**ベースライン群とプール**して推定、新規走行は各方向 **9〜12 本を 3 日以上**に分散。N_base=7 での許容上限は $c(7)$ = 0.0374%、到達限界 $c(\infty)$ = 0.0529%。

---

## 6. 実測所見: 2026-07-23 の 16 走行（`x2_dev_e14508f0-…_20260723_090000`）

**このデータセットは現状の確定 9 区間には使えない。** 2026-09-08 に確認した内容:

### 6.1 bag の中身
`final_merged/final_merged_0.mcap`（各 26〜71 GB、16 走行）は**生センサ bag**（13 トピック）。

| 必須トピック | 有無 |
|---|---|
| `/localization/pose_estimator/pose` | ❌ |
| `/vehicle/status/velocity_status` | ✅ |
| `/sensing/imu/imu_data` | ❌（`/sensing/imu/tamagawa/imu_raw` のみ） |
| `/localization/pose_estimator/initial_to_result_relative_pose` | ❌ |

中身は `pandar_packets` ×8 / `imu_raw` / `velocity_status` / `steering_status` / `nav_sat_fix` / `tf_static`。
同ディレクトリの `record_replay_*`（6 トピック）は点群連結までの中間 bag で、localization 出力は無い。16 走行すべて同様。

→ **Autoware でリプレイして localization 出力を録り直せば必須 4 本が揃う**（lidar packets・`imu_raw`・`velocity_status` が生で残っているため）。

### 6.2 ルートが確定 9 区間と一致しない

> **⚠️ 以下の距離は GNSS（`/sensing/gnss/septentrio/nav_sat_fix`）由来の粗いスクリーニング。**
> pose がまだ無い（§6.1）ため暫定値である。**ルートの同一性・区間の通過可否を GNSS で決めてはいけない**:
> ①単点 GNSS のマルチパス誤差は数十 m ある ②当該 bag の GNSS は凍結区間がある（同一 lat/lon が連続）
> ③`status` が 0 に落ちる箇所がある。
> **権威ある判定は pose ベースの Stage B**（`rescore_sf_sections_arc.py`）で行う。

GNSS 軌跡を LL2 のノード（lat/lon ↔ local_x/y、84,254 点）から作った変換で地図ローカル座標に写し、9 区間のポリラインと突き合わせた:

| | 結果 |
|---|---|
| 最も近い区間までの距離 | **1,045 m** |
| 地図の被覆 | odaiba_rinkai で覆われている（GNSS 点の 94% が LL2 ノードから 10 m 以内） |

1,045 m は GNSS 誤差に対して桁が違うので、**「確定 9 区間は 1 本も通っていない」は GNSS だけで言える**。ルートが別エリアである。

### 6.2b Stage A / Stage B の両方をやり直す

**地図が違うので、確定 9 区間も、odaiba_rinkai に対する Stage A 候補も、どちらも使えない。**
このデータセットは車両も日付も別（`x2_dev_e14508f0-…` / 2026-07-23、確定 9 区間は `x2_dev_cfa23601-…` の走行由来）で、リプレイに使う地図が確定 9 区間の `meta.map_sha256`（`7f4a0685908fe9a1…`）と一致しない。

→ **Step 0 を 0-a から通す。** Stage A（地図のみ）→ 0-c の検算 → Stage B（pose）の順。

> **参考: odaiba_rinkai `1155-20240731082427587906` で Stage A を回した結果**（2026-09-08、地図のみ）
>
> ```text
> A1/A5/A7 通過 lanelet 995 本 → チェーン 436 本 → A2-A6 通過 21,070 m
> → A9 (≥100 m) 適用後  51 区間 / 8,045 m   双方向の対 12 組
> ```
>
> 設計文書の記録値と一致する。**ただしこれは確定 9 区間と同じ地図に対する結果で、07-23 のリプレイに使う地図には流用できない。**
> Stage A の判定材料（`ele` / 境界ジオメトリ / `stop_line`・`traffic_light`・`crosswalk_polygon` / `degenerate_area` / `speed_limit` / lanelet 接続）は地図版に依存する。

> GNSS でこの 51 候補を 07-23 ルートに突き合わせると 8 区間 / 1,010 m が該当したが、**この数字は採用しない**。
> 判定閾値 15 m が GNSS 誤差の中にあるうえ、地図自体が違うので候補集合そのものが無効。

### 6.3 速度プロファイル（4 走行ぶん実測、残り 12 走行は未計測）

| 走行 | 走行距離 | v_max | 6 m/s 以上の距離 | 50 m 超の巡航塊 [m] |
|---|---|---|---|---|
| 113252 | 1,302 m | 9.48 m/s | 790 m | 232 / 211 / 172 / 126 |
| 114350 | 1,865 m | 10.43 m/s | 1,429 m | 796 / 224 / 207 / 104 / 97 |
| 120221 | 1,268 m | 9.62 m/s | 675 m | 243 / 160 / 114 / 90 |
| 121127 | 1,979 m | 10.66 m/s | 1,355 m | 481 / 249 / 216 / 196 / 130 / 81 |

**低速の stop&go ルート**（113252 は 641 秒で 1,302 m、速度中央値 0）。区間抽出に影響する 2 点:

1. **100 m 以上の巡航塊が 1 走行あたり 4〜6 本しかない。** 現行 9 区間 / 1,335 m と同等の区間集合を組めるか要確認
2. **Stage A の A4（停止要素からの離隔 30 m）と A7（制限速度 40 km/h 以上）が効きやすい。** stop&go ルートの巡航塊は停止線の間にあるため、離隔条件で削られる可能性がある

### 6.4 走行間で経路が違う
走行距離が 1,268〜1,979 m とばらつき、GNSS の座標範囲も一致しない（例: 113252 は x 88966–89440 / y 42413–43242、114350 は x 89066–89585 / y 42124–43207）。

→ **16 走行が同一ルートではない。** σ_run に使うには「共通区間を通る走行だけを選別する」作業が要る。全 16 走行の GNSS 軌跡を突き合わせて共通部分を出すのが先。

### 6.5 このデータセットで σ_run に進む場合の順序

**Step 0 を 0-a から全部やる。** 地図が違うので Stage A の候補も確定 9 区間も流用できない（§6.2b）。

1. **リプレイで必須 4 トピックを録り直す**（§6.1）。ここが全ての前提。使った地図のパスと sha256 を記録する
2. **Step 0-a**: 地図の sha256 を既存 yaml の `meta.map_sha256` と比較 → 不一致を確認
3. **Step 0-b**: Stage A（`--sweep` → `-o candidates.yaml`）。**リプレイに使った地図に対して**回す
4. **Step 0-c**: `sf_route_cells.py` → `--validate` で座標系と勾配の検算（新しい地図なので必須）
5. **Step 0-d**: Stage B（`rescore_sf_sections_arc.py`）。ここで初めてルート上の区間が確定する
6. **どの走行が同じ区間集合を通るかを選別する**（§6.4。走行距離が 1,268〜1,979 m とばらつく）
7. Step 1 に戻る

> **Stage B で区間が足りなかった場合**、σ_run は既存の Odaiba Rinkai ルート（確定 9 区間を通る走行）で積むしかない。現状 N=2（`record_replay_20260902_161231` / `record_replay_20260902_172304`）で、これは設計どおり **σ_run 推定不能**（`min_runs=3` 未満、自由度 1 の相対誤差 76%）。
>
> 速度が制約になる見込み（§6.3）。6 m/s 以上の距離は走行あたり 675〜1,429 m で、`min_speed 6.0` と `coverage ≥ 0.98` を満たす区間は限られる。**確定 9 区間 / 1,335 m と同等の集合が取れるかは Stage B の結果次第。**
