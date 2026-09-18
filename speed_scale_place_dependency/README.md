# speed_scale_place_dependency

`autoware_speed_scale_estimator` の推定車速スケールファクタ (SF) が**地図上の場所によって系統的に変動する**という観測を、XY 地図上で可視化し、走行間再現性で定量化するツール。

実走で「同一車両・別時期の走行でも、同じ場所なら同程度の推定値になる」という結果が出ており、仮説は点群地図の局所スケール歪み (ε_map)。ただしこの観測は**誤差が場所の関数であることしか示さず**、タイヤ温度ドリフト・勾配スリップ・速度依存・NDT pitch バイアスといった対立仮説を棄却しない。

そこで本ツールは絵を描くだけでなく、次の 4 つを데ータから決める。

| # | 問い | 出す答え |
|---|------|---------|
| 1 | 場所固定性は実在するか | ノイズ床 B と場所効果 C を分離した **ICC** と、巡回シフト置換検定の **p 値** |
| 2 | 交絡因子で説明できるか | v_wheel / 縦加速度 / pitch / 経過時間 / 曲率 / NDT 縦補正 で回帰した後の **残差 ICC** |
| 3 | 場所効果の空間相関長は | 走行間クロス共分散から求める **L_corr** |
| 4 | そもそもノード実装のアーティファクトでは | **ratio_node と ratio_matched の比較** |

背景と結論は [`docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md`](../docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md) を参照。本ツールは同ドキュメント §9 のアクション 1・3、および §2.3 の未決問題に対応する。

---

## 4 番目が最重要 — v_wheel のサンプリング不整合

ノードの観測は `z = v_pose = x · v_wheel` だが、**2 つの量の時間窓が揃っていない**。

- `v_pose` は窓 `[t_prev, t_curr]` (≈0.3 s) の**平均** ≒ `v(t_mid)`
- `v_wheel` は `t_curr` の**点サンプル** = `v(t_mid + 0.15)`

したがって加減速中は

```
ratio = v_pose / v_wheel  ≈  1 − a · dt / (2 · v_wheel)
```

のバイアスが乗る。**a = 0.5 m/s², v = 16 m/s で −0.47 %** ——追っている 0.1〜0.3 % より大きい。しかも IMU のゲートは `angular_velocity.z` だけで加減速ゲートは存在しないため、これは素通りする。

固定ルートを走れば毎回同じ場所で加減速するので、**この人工物は完全に場所固定かつ日をまたいで再現する**。つまり地図歪み仮説とまったく同じ見え方をする。

本ツールは `v_wheel` も同じ窓で台形則平均した `ratio_matched` を併記する。

> **`ratio_matched` で場所構造が消えるなら、地図歪みではなくノードの実装問題であり、この調査は終わる。**

---

## ノード実装の再現について (ソース検証済み)

オフライン再計算はノードのタイマループを忠実に再現している。特に次の 3 点は素朴に書くと外す。

| 事実 | 影響 |
|------|------|
| `previous_pose_` は**ラッチ**で、更新成功時と `TimeDifferenceTooLarge` 時のみ前進する ([`speed_scale_estimator.cpp:322`](../../autoware/src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator.cpp)) | 採択サンプルは**重複しない** 0.3 s 窓・最大 3.33 Hz。スライディング窓ではない。1 回の棄却は 2 ティック分の損失になる (次ティックは dt≈0.6 > `max_pose_lag` 0.5 でラッチリセット) |
| `find_worst_ndt_correction` は窓内 max に加え、**窓外でも両端に最も近いサンプルを無条件に折り込む** | 窓内 max だけで再現するとノードが棄却したサンプルを採択してしまう |
| `scale_factor` / `debug_info` の stamp は `get_clock()->now()` (タイマ時刻) | 位置貼り付けには使えない。記録値との照合は「n 番目の更新」の系列で行う |

---

## 統計の考え方

### 独立の単位はサンプルではなく「パス」

25 m セルは 3.33 Hz で約 5 サンプル入るが、それらは 1 回・1.6 s の通過に由来する**1 つの物理観測**であり、NDT 誤差の相関時間はそれよりずっと長い。`n_eff` は 5 ではなく 1。件数ベースの標準誤差は意味を持たない。

そこでまず `(セル, パス)` 単位に集約し、セル平均はパス平均の平均、SE はパス間ばらつきから取る。パスが 1 本しかないセルの SE は未定義になる —— それが正しく、だからこそ次の走行間推定量が要る。

### 一元配置分散分析は使わない

固定ルートでは**時間と場所が交絡している**ので、緩やかにドリフトする信号 (＝棄却したいタイヤ温度仮説そのもの) でも F 検定は有意になる。仮説の切り分けができない。

代わりにセル平均を `m_c^(r) = μ + b_r + p_c + e_c^(r)` とモデル化する。差 `d_c = m_c^(2) − m_c^(1)` を取ると場所効果 `p_c` は厳密に消えるので、**サンプル内相関について何も仮定せずに**ノイズ床が推定できる (サンプル相関・NDT 誤差相関・量子化をすべて吸収する)。

```
A   = std_c(mean_c)                 観測された走行間セル間ばらつき
B   = sqrt(var_c(d_c) / 2)          1 走行あたりのセル平均ノイズ床
C   = sqrt(max(0, A² − B²/2))       再現する場所効果
SNR = C / B
ICC = C² / (C² + B²)                減衰補正した期待 Pearson r  ← 「実在するか」の答え
```

`A < B/√2` のときは `場所効果: 未解像` と正直に出す。

補足:
- 散布図の傾きは **OLS ではなく TLS (主軸)**。両軸に同程度のノイズがあるので OLS はゼロ方向に減衰し、場所固定性を過小評価する。
- 有意性は **巡回シフト置換検定**。セルは空間自己相関しているので `n_cells` に基づく Fisher-z は大幅な過大評価。弧長順に並べた系列を巡回シフトすると、各走行の自己相関を保ったまま場所の対応だけが壊れる。
- **走行が 1 本のとき**は各セルのパスを奇数/偶数に分けて代用するが、これはノイズ床の**下界**でしかない (パス間・日間の誤差を取りこぼす)。

### 空間相関長 L_corr

2 走行のノイズは独立なので、走行間クロス共分散

```
C(h) = mean over cells c of ( m_c^(1) − μ1 )( m_c+h^(2) − μ2 )
```

は **h = 0 を含む全ラグでノイズフリー**。`C(h)/C(0)` が 1/e を切るラグが L_corr。

- 短い (数十 m のパッチ状) → feasibility ドキュメント §2.3 の「継ぎ目状・パッチ状」。リアルタイム SF フィードバックはルート平均を使うより**悪化**する側。
- 長い (km スケール) → 「長波長」。外挿がそこそこ当たる側。

同時に適切なセルサイズ (`cell ≪ L_corr`) も決まる。既定の 25 m は当て推量なので、初回実行後に振り直すこと。

### 方向分割は必須

地図スケール歪みは進行方向の反転に対して**対称**だが、勾配スリップと NDT pitch バイアスは**符号が反転**し、タイヤ温度は時間の関数で方向に依らない。逆走 (feasibility ドキュメント §9 アクション 2) はこれらの識別子であり、素の 2D 格子が往復を 1 セルに潰すとその情報が失われる。既定でセル内の最初のサンプルの方位を基準に 2 分割する (固定方位セクタは継ぎ目が恣意的になるので使わない)。

---

## 前提

- **ROS 2 / Autoware をビルドして source 済み** (rosbag のデシリアライズに必要)。`--synthetic` のみ不要。

  ```bash
  source /opt/ros/humble/setup.bash
  source ~/autoware/install/setup.bash
  ```
- Python: `numpy`, `scipy`, `pandas`, **`plotly`** (`pip install plotly`)。
- 解析前に **`enable_degenerate_environment_check` の状態を固定**すること (feasibility ドキュメント §11)。`config/speed_scale_estimator.yaml` は `true` だが README は「デフォルト無効」と書いており記述が食い違っている。`true` かつ `environment_id` が来ていないと**実車のノードは一度も更新していない**。bag に当該トピックが無い場合、本ツールはレポート冒頭に警告を出す。

## 記録するトピック

```bash
ros2 bag record -o ssf_run1 \
  /localization/pose_estimator/pose \
  /localization/pose_estimator/initial_to_result_relative_pose \
  /localization/environment_adaptor/debug/environment_id \
  /vehicle/status/velocity_status \
  /sensing/imu/imu_data \
  /sensing/speed_scale_estimator/scale_factor \
  /sensing/speed_scale_estimator/debug_info \
  /tf /tf_static /clock
```

必須は `pose` / `velocity_status` / `imu`。`initial_to_result_relative_pose` と `environment_id` はゲート再現に、`scale_factor` / `debug_info` は再現の正当性照合に使う。

---

## 使い方

```bash
# 2 走行を比較 (これが本来の使い方)
./plot_speed_scale_factor_map.sh --run ~/bags/ssf_day1 --run ~/bags/ssf_day2 -o sf_map.html

# 1 走行が複数 bag に分かれている場合はカンマ区切り (「N bag = N 走行」との取り違え防止)
python3 plot_speed_scale_factor_map.py --run bag_a,bag_b --run bag_c -o sf_map.html

# bag なしでパイプライン全体を自己検証 (既知の場所効果を注入して回収できるか見る)
python3 plot_speed_scale_factor_map.py --synthetic -o /tmp/synth.html
```

出力は 3 つ。

| 出力 | 内容 |
|------|------|
| `<out>.html` | 自己完結インタラクティブレポート (plotly を inline 同梱、CDN 参照なし、約 5 MB) |
| `<out>.csv` | セル単位の集計表。追加の回帰を bag 再パースなしでやるため |
| 標準出力 | 統計レポート (HTML にも同じものが埋め込まれる) |

### HTML レポートの中身

| 図 | 読み方 |
|----|--------|
| **XY マップ** | 行 = ratio 種別 (node / matched)、列 = 走行。色は中心化基準からの偏差。パネルの軸は連動ズーム、hover にセル平均・パス数・SE・v_wheel・加速度・pitch・NDT 縦補正・採択率・弧長 |
| **XY マップ 3D** | 走行を同パネルに重ねた折れ線。色＝走行、Z＝偏差 [%]。上段 ratio_node / 下段 ratio_matched。`--z-aspect` で Z 強調、`--no-3d` で省略 |
| **生の比・フィルタ後 SF 3D** | 採択サンプルの絶対値を重ね書き。上段 `v_pose/v_wheel`（ratio_node）、下段 KF フィルタ後 SF（Q=1e-6）。時刻順の折れ線。軌跡は Z=1 |
| ノイズ床マップ | run2 − run1。差を取ると場所効果は厳密に相殺されるので、これは信号ではなく**「どこで推定が信用できないか」**のマップ |
| 弧長スタック | ratio と交絡因子候補を同じ弧長軸に揃えたもの。ratio の凹凸が v_wheel・加速度・pitch のどれと位相が合っているかを目で追える |
| 再現性散布図 | run1 vs run2 セル平均、1:1 線、TLS 傾き、r / ICC / 置換 p |
| クロス相関バリオグラム | `C(h)/C(0)` → L_corr |
| 交絡因子回帰 | 標準化係数を「%/1σ」で CI つき横棒に |
| KF 再現 (`--replay-kf`) | 横軸は時刻ではなく**採択サンプル通番**。記録 `scale_factor` との照合と Q スイープ |

**中心化は既定で走行ごと**。`SF_vehicle` は日によって違う (タイヤ空気圧・温度＝まさに §7 の交絡因子) ので、共通中心＋対称スケールにすると run1 が一様に青・run2 が一様に赤になって何も見えない。走行間オフセットはレポートに別途出す。

マーカーはピクセル固定 (plotly の scatter に data 単位のサイズ指定が無い) なので、初期表示でほぼ隙間なく並ぶ大きさを自動見積もりしている。ズームすると個々のセルが分離して見えるのは仕様。`--marker-size` で上書き可。

### 主なオプション

| オプション | 既定 | 意味 |
|---|---|---|
| `--cell` | 25 | XY セルサイズ [m]。**初回実行後 L_corr を見て振り直す** |
| `--cell-z` | 20 | 高さ方向のセルサイズ [m]。高架/トンネルが地表道路に重なる区間の分離用 |
| `--no-split-direction` | — | 往復を同一セルに混ぜる (既定は方向で分割) |
| `--min-passes` / `--min-samples-per-pass` | 1 / 3 | セル・パスの採用条件。どちらも統計フィルタではなく**カバレッジ**フィルタ |
| `--max-accel` | 無効 | ノードには無い追加ゲート。`0.2` などを指定すると加減速サンプルを落とせる |
| `--no-ndt-gate` / `--no-env-gate` | — | 対応トピックが無い bag 用。ノードの実挙動と乖離するので注意 |
| `--center` | `run-median` | `global-median` / 数値も可（例: デプロイ中の `speed_scale_factor`） |
| `--z-aspect` | `0.45` | 3D マップの Z 軸相対長（XY=1）。大きくすると偏差がより立って見える |
| `--no-3d` | — | 3D マップを省略 |
| `--theme` | `auto` | `auto` は OS 設定に従い、右上のボタンで切り替え可。`light` / `dark` で固定 |
| `--replay-kf` | — | KF オフライン再現と Q スイープを追加 |

---

## 解析の進め方

1. **`--synthetic` を通す。** 注入した場所効果を `ratio_matched` がほぼ 100 % 回収すれば、弧長・ビニング・統計の全経路が正しい。
2. **`--replay-kf` でティック再現を検証する。** 採択数が記録 `debug_info` の `Updated:` 行数と一致し、`RMS |再現 − 記録|` が十分小さいこと。**ここが合わないうちは他のどの数字も信用しない。**
3. **`ratio_node` と `ratio_matched` の XY マップを比べる。** 差が予測アーティファクト量と一致し、`ratio_matched` で構造が消えるなら結論は「ノードの実装問題」。
4. **ICC と置換 p を見る。** 場所固定性が有意か。
5. **残差 ICC を見る。** 速度・加速度・pitch・経過時間・曲率・NDT 補正を抜いても残るか。残るならそれらのどれでもない。
6. **L_corr を見る。** パッチ状か長波長か。ここでリアルタイム SF フィードバックの効果の符号が決まる。
7. 場所効果が実在し実害があるなら → **地図を修正**、または `environment_adaptor` の per-area `longitudinal_scale_factor` に落とす (位置インデックスでの静的補正)。

なお本ツールは**逆走・温間スタート**の走行 (§9 アクション 2) を与えられれば、方向分割と `t_since_start` の回帰係数を通じてタイヤ温度仮説の切り分けにも使える。

## 既知の制限

- 弧長軸は 1 走行目の全 pose 軌跡から作った基準ポリラインに投影して定義する。周回コースでは同じセルを何周も通るので、セルの弧長は「最初に到達した周」の値に揃えている。車線変更・分岐で基準から 5 m (`--lateral-gate`) 以上外れたサンプルは棄却され、棄却率をレポートに出す。
- `yaw_rate` は `max_angular_velocity: 0.0105 rad/s` のゲート後の値なので変動幅が小さく、回帰の説明力はほとんど無い。緩曲線の交絡を本気で見るなら `steering_status` を足す必要がある。
- 巡回シフト置換検定は弧長順の系列に対して行うため、弧長が付かなかったセルは検定から外れる。

---

# 測定区間の固定 — `extract_sf_measurement_sections.py` / `score_sf_measurement_sections.py`

## なぜ必要か

走行ごとに集計に使うセル集合が食い違うだけで、同じルートを走ってもルート平均比の平均値がずれる（**カバレッジバイアス**）。$\varepsilon_{map}$ は日をまたいで一定なので同じ区間集合で比べれば厳密に消えるが、集合が変われば消えない。つまりこれは統計ノイズではなく**サンプリング設計の欠陥**で、走行数 $N$ を増やしても $1/\sqrt{N}$ で落ちない。

対処は「毎回まったく同じ区間だけを使う」の一点。その区間を LL2 地図から機械的に決めるのがこの 2 本のツールで、人が地図を眺めて選ぶ工程（再現不能・根拠が残らない）を置き換える。

**2 段構えにしてある。** 地図で落とせるのは幾何と規制だけで、窓ズレ修正後の比 `ratio_matched` を最もよく説明するのは `ndt_long_signed`（NDT 縦補正の符号つき平均、corr +0.52）＝地図歪みの代理指標であり、LL2 の属性には情報が一切ない。だから最後は実走ログで採点する。

## Stage A — LL2 のみで判定する必要条件

```bash
# 候補の抽出（ルート限定はしない。下記参照）
python3 extract_sf_measurement_sections.py <lanelet2_map.osm> -o candidates.yaml

# 閾値スイープ表（長さとばらつきの交換関係を見て閾値を決める）
python3 extract_sf_measurement_sections.py <map.osm> --sweep

# 座標系と勾配計算の検算。**新しい地図では必ず回す**
#   x, y, pitch を持つセル CSV を渡す。bag から作るには sf_route_cells.py
python3 sf_route_cells.py --bag <bag1> --bag <bag2> ... -o route_cells.csv
python3 extract_sf_measurement_sections.py <map.osm> --validate route_cells.csv
```

> **ルート限定（旧 `--route-from-cells` / `--route-radius`）は 2026-09-08 に廃止した。**
> 「実際に走った道だけ残す」のは Stage B の仕事（B1「通過パスが取れない」と
> `coverage >= 0.98`）で、そちらは実走行の pose から判定するので厳密。実測すると
> 最終的な区間集合は**幾何ハッシュまで一致**し、ルート限定には害しか無かった:
>
> | Stage A の入力 | 候補 | Stage B 後 | 加重SE |
> |---|---|---|---|
> | `--route-from-cells sf_map.csv`（旧既定） | 12 / 1,855 m | 9 / 1,335 m | 0.0072% |
> | ルート限定なし（現在） | 51 / 8,045 m | **8 / 1,515 m** | **0.0056%** |
>
> ①マスクは A9（連続する ok の並びを区間にする）の**前**に AND されるので、
> マスクの縁が**区間を途中で切る** ②`sf_map.csv` は「ルートの地図」ではなく
> 「SF の地図」で、`debug_info` ティック（3.3 Hz）由来なのでノードが推定を試みなかった
> 場所がまるごと欠ける（実測: v≥6 m/s で走った経路の **32.7% が 15 m 超、15.1% が
> 100 m 超**）。詳細は `extract_sf_measurement_sections.py` 冒頭。

| # | 指標 | 既定 | 根拠 |
|---|------|------|------|
| A1 | `subtype == road` | — | 歩道・横断歩道・路肩を除外 |
| A2 | \|縦断勾配\| ≤ 0.5 % | `--max-grade 0.005` | 地図 `ele` が実測 pitch を corr −0.83 で予測する。\|grade\|>2 % のセルは SF ばらつき 0.68 %、<0.5 % では 0.375 % |
| A3 | 曲率半径 ≥ 500 m | `--min-radius 500` | ノードの \|w_z\| ≤ 0.0105 rad/s ゲートは 10 m/s で R ≥ 950 m 相当。ゲートで落ちない幾何を選ぶ意味 |
| A4 | 停止を強いる地物から ≥ 30 m | `--min-clearance 30` | 下記参照 |
| A5 | 単路（`turn_direction` 無し・`intersection_area` 無し・分岐合流なし） | — | `turn_direction` 付きで `intersection_area` 無しが 351 本あるので**両方見る** |
| A6 | `degenerate_area` の外かつ ≥ 50 m | `--min-deg-clearance 50` | ノードは `allowed_environment_ids` でここを弾くので、地図上は良い直線でもサンプルが 1 個も取れない |
| A7 | `speed_limit` ≥ 40 km/h | `--min-speed-limit 40` | ノードの `min_speed: 6.0 m/s` (21.6 km/h) を安定して上回る |
| A8 | 並行する隣接車線を**等価クラスとして宣言**する | `--parallel-max-lat 5.0` / `--parallel-min-overlap 0.10` / `--parallel-max-dheading 15` | **実装済**（2026-09-09）。「弾く」ではなく「宣言する」。Stage A は pose を持たないのでどの車線を走るか知らない。代表の選択は Stage B の **B8b**（`abs(lat_off_med_m) <= 1.75`）に委ねる。下記参照 |
| A9 | 連続長 ≥ 100 m | `--min-length 100` | 下記参照 |
| A10 | 進行方向ごとに別区間、逆方向の対を検出 | — | 同一場所の往復で SF が 0.13〜0.17 % 違う（corr(ΔSF, Δpitch) = −0.49 で勾配起因）。双方向で平均すると相殺できる |

### A4 の対象地物は 3 種だけ — 増やしてはいけない

対象は **`stop_line` / `traffic_light` / `crosswalk_polygon`**。`--stop-feature-types` で差し替えられるが、地物を足すと長さだけ削れて効果が出ない。

| 地物セット | Stage A 長さ | Stage B 採用 | 走行間Δ 中央値 |
|---|---|---|---|
| 既定の 3 種 | 1,855 m | 9 区間 / 1,335 m | 0.0555 % |
| ＋ `intersection_area` | 1,145 m | 6 区間 / 855 m | 0.0550 % |

`intersection_area` は A5 でトポロジーとして既に落ちているので二重。ポリゴン境界までの距離は「減速する場所」と対応しない。`pedestrian_marking` は路面ペイント全般（2,236 way / 11,193 点）で減速要因ではない。**地物を追加するときは必ずこの表を作り直して、長さの代償に見合う改善があるか確認すること。**

### A4 は**向きを持たない** — 減速距離と加速距離の両方を 1 個の値が担っている

`clear = stop_nn.dist(ch.C[:, :2])`（`extract_sf_measurement_sections.py:553`）は
**最近傍の停止地物までのユークリッド距離**で、進行方向を見ていない。したがって A4 は
**停止地物の前後 ±`min_clearance` を一律に落とす**:

```
      停止地物                          停止地物
         |<-- A4 -->|  区間  |<-- A4 -->|
         ↑                              ↑
   発進後の加速区間              停止前の減速区間
```

**「停止までの減速距離」と「発進後の加速距離」を分けて 2 個のパラメータにする必要はない。**
実測でも 2 つはほぼ同じ長さで、A4 を単一値にしてよい根拠になっている:

| | 必要距離 | 出典 |
|---|---|---|
| 減速（v 10 → 6 m/s、実測 0.45 m/s²） | **40 m** | odaiba_shinagawa §12.2 |
| 実停止点からの v≥6 回復（中央値） | **43.5 m (SW) / 42.5 m (NE)** | 同 §13.4 |

**A9 と混同しないこと。A9 は加速距離ではなく最小連続長である**（次節）。
2 つの関係は「同じ量の両端」ではなく、停止地物の間隔 $G$ に対して

$$G \;\ge\; 2A_4 + A_9$$

で、**A4 は両側から 2 回引かれ、A9 はその残りに課される。A4 を 1 m 上げると使える長さは 2 m 減る。**

### A4 の閾値 — 30 m は飽和ではなかった（地図依存）

閾値 30 m の根拠は、採択サンプルが `min_speed: 6.0 m/s` で下切りされることから

$$d = \frac{v_{cruise}^2 - v_{min}^2}{2\,a_{comfort}}\quad(v_{cruise}=10,\ v_{min}=6,\ a=1.0 \Rightarrow 32\ \mathrm{m})$$

odaiba_rinkai では A9 と併用すると 30 m で飽和し、50/80 m に上げても走行間再現性は動かず長さだけ半減した。

> **この「飽和」は一般化できない（2026-09-10）。** odaiba_shinagawa の SW 方向では
> **A4 = 30 m だと Stage B の採用が 0 区間**で、**53 m に上げて初めて 2 区間 195 m が取れた。**
> 原因は A4 が**停止線までを測るのに車両は停止線の 8.4 m 手前で止まる**こと（`a_comfort = 1.0` も
> 実測 0.45 m/s² より楽観的）で、信号交差点が連続する経路では 30 m は足りない。
> 現在の推奨は **A4 = 53 m**（実測の減速 40 m / 加速回復 43.5 m から）。
> 詳細: `docs/localization/sigma_run/verify_speed_scale_estimator/sigma_run_odaiba_shinagawa_20260909.md` §12.2 / §13.4 / §14.9 / §14.10

### A9 は**統計的な下限**で、加速距離ではない

**A9 = `--min-length` = 区間の最小連続長**（連続する ok の並びの長さ）。**幾何・運動学の量ではない。**
「発進から定速までの加速距離」と読み違えやすいが、加速距離を見ているのは A4 である（前節）。
A9 は「これ以上短いと端の揺らぎで区間平均が動く」という**一方向の下限**なので、
**A4 と同じ値に揃える幾何的な理由は無い**（値として揃えるのは構わないが、根拠は別物として書くこと）。

### A9 が最も効く。ガードバンドは置かない

端のサンプルが入る/入らないの揺らぎ（ティック位相は bag から復元できない）が区間平均を動かす量は $2\sigma/n = 5.57/L$ [%]（$L$ は区間長 [m]、$\sigma$ = 1 サンプル 0.78 %）。100 m で 0.056 %、300 m で 0.019 %。

> **この式は旧観測量（セル平均）のもので、`rescore_sf_sections_arc.py` の新観測量には当てはまらない（2026-09-10）。**
> 新観測量は窓の両端を内挿する（`meta.aggregation` の `boundary: interpolated_at_s0_and_sL` /
> `boundary_eps_m: 0.5`）のでティック位相の揺らぎがそもそも入らない。実測（odaiba_shinagawa、7 走行）:
>
> | 区間 | $L$ | 式 $5.57/L$ | 実測 走行間Δ |
> |---|---|---|---|
> | NE `sf_101` | 80 m | 0.070 % | **0.0303 %**（式の 0.43 倍） |
> | SW `sf_044` | 120 m | 0.046 % | **0.0670 %**（式の 1.44 倍） |
>
> さらに**同一車線の入れ子窓で走行間Δ が $L$ に対して単調でない**（135 m → 0.0288 % /
> 100 m → 0.0639 % / 80 m → 0.0303 %）。**窓をどこに置くかが長さより効く。**
> **新観測量での A9 の再導出は宿題。** 詳細は §14.10。

**端を切り落としても境界が移動するだけでこの揺らぎは消えない**ので、ガードバンドは意味がない。効くのは区間を長くすることだけ。逆に A9 を外すと長さは 1.9 倍取れるがセル間ばらつきは 0.20 % → 0.39 % に戻る。**長さは周回数で稼ぎ、区間長は削らないこと。**

### 実装メモ — lanelet2 の python バインディングは使わない

- MGRSProjector が入っておらず local frame の座標が出せない
- `lanelet2.io.load` は例外を投げ `loadRobust` が必須で、未サポートの `road_marking` regulatory element 74 個とそれを参照する lanelet が連鎖脱落する（527 エラー）

node の `local_x` / `local_y` / `ele` タグを直接読めば PCD・`sf_map.csv` と同じ座標系になる（この地図は全 84,254 node に欠損なく入っている）。センターラインは明示 `centerline` role が 3 本しか無いので left/right 境界の平均から自前生成する。後続/先行は境界 way の端点ノード共有で決めるので RoutingGraph は不要。

## Stage B — 実走ログで採点する

```bash
python3 score_sf_measurement_sections.py sections.yaml sf_map.csv -o scored.yaml --coverage-bias
```

| # | 指標 | 既定閾値 | 意味 |
|---|------|---------|------|
| B1 | カバレッジ完全性 | ≥ 0.8（全走行で） | 全走行で採択サンプルが取れた弧長の割合。**最重要**（カバレッジバイアスの発生源そのもの） |
| B2 | `accept_rate` | ≥ 0.90 | 採択率。走行間再現性と corr −0.27 |
| B3 | \|`a_long`\| p90 | ≤ 0.2 m/s² | A4 が実際に効いているかの確認 |
| B4 | `ndt_long_signed` の**偏差** | ≤ 0.03 m | 地図歪みの代理 |
| B5 | 走行間再現性 \|ΔSF\| | 昇順に採用 | 最終的な良し悪しの直接指標 |
| B6 | 1 パスあたりサンプル数 | ≥ 30 | 区間長 100 m 相当 |

**B4 は絶対値ではなくルート全体の平均からの偏差で見る。** `ndt_long_signed` はルート全体で −0.024 m 程度の共通オフセットを持っており（センサ構成・NDT 設定に由来）、絶対値でゲートすると場所ごとの歪みではなくその共通オフセットを弾いてしまう（実際、絶対値ゲートだと 12 区間中 7 区間が B4 で落ちる）。

**`ndt_long_signed` の解釈には注意**: `v_pose` は NDT pose 差分から作られるので、比と機械的に結合している可能性がある。「NDT 残差の大きい場所を避ける」という**選定基準としては使えるが、因果の主張には使えない**。

## お台場・臨海副都心での実行結果

走行 2 本（`record_replay_20260902_161231` / `_172304`、385 (cell,dir)）での実測。

| 段階 | 結果 |
|---|---|
| 地図全域 Stage A | 51 区間 / 8,045 m |
| ルート限定 Stage A | 12 区間 / 1,855 m |
| Stage B 通過 | **9 区間 / 1,335 m** |
| カバレッジ一致率 (Jaccard) | 0.62 → **0.92** |
| カバレッジ由来項 (`ratio_matched`) | 0.0178 % → **0.0058 %** |
| 目標 0.02 % に必要なパス数 | 4.1 回 |
| 双方向の対が揃った区間 | **9 区間中 1 組だけ** |

**A10（双方向平均による勾配項の相殺）は現状ほとんど機能しない。** Stage A では 3 組の対が取れるが、逆方向側は走行 2 本で片側しか通っていないか採択率が足りず、B1 で落ちて 1 組しか残らない。勾配起因の方向差（0.13〜0.17 %）を相殺したいなら、**測定走行の計画側で往復を揃える**必要がある。

### 判明したこと 2 件

1. **既存の手作業区間 `segment_lengths.csv`（13 区間 / 410 m）は全て `degenerate_area`（トンネル）の内部**で、全区間が 100 m 未満、8 区間は勾配条件も外れる。トンネル出口誤差の調査用に切られた区間であって、地上区間の SF 測定用ではない。実走 2 本で 1 セルも当たっていなかったのはこのため（ノードが `allowed_environment_ids: [0]` で全部弾いている）。
2. **地図上の「最長の直線」は使えない。** lanelet 1915523→1915561 のチェーンは 1,735 m でヘディング変化 0.006 rad だが、中央 1,170 m がお台場トンネルでサンプルがゼロ。A6 を切ると 7 区間 / 1,230 m が増え、**その全てが端点をトンネル内に持つ**。

# Stage B の再採点 — `rescore_sf_sections_arc.py`

オフライン集計ツール（`speed_scale_estimator_offline_aggregation.md`、実装 #0）の観測量

```
x_hat_s = D_arc(区間 s の通過) / ∫ v_wheel dt      （同一の時間窓）
```

で Stage B を採点し直すツール。**上の `score_sf_measurement_sections.py` を置き換えるものではなく、
別の観測量での採点**。両方の採点が sections.yaml に残る（`stage_b` / `stage_b_arc`）。

```bash
python3 rescore_sf_sections_arc.py <Stage A のルート限定候補>.yaml \
    --bag run1=<...>_0.db3 --bag run2=<...>_0.db3 \
    --compare <現行の確定区間>.yaml -o sf_measurement_sections_v2.yaml
```

**ROS を要求しない** — `.db3` の CDR を `sqlite3` + `struct` で直接デコードする。2 走行で 4 秒。

## 走行別の合否と合格率を出す（実装 #1）

採否のロールアップは**全走行の NG 理由の和集合**（AND）なので、集約値だけでは
**「0/7 で慢性的に測れない区間」と「6/7 で 1 本だけ不運だった区間」が同じ `NG:B2`** になる。
前者はゲート閾値や Stage A の見直し、後者は走行の追加が打ち手で、**区別できないと手が選べない。**

**採否は変えていない。** 和集合を取る前の情報を捨てないだけの変更（合格率でのロールアップは別件）。

出るもの:

| 出力 | 内容 |
|---|---|
| 表の `合格` 列 | `合格本数/通過本数`。通過ゼロの区間は `--` |
| `=== 区間ごとの走行別合否 ===` | 通過があった区間について走行ごとに `OK` / NG 理由 / `--`（未通過）。下に `v_min` と `a_long_p90` の実値を並べる |
| yaml `stage_b_arc.n_runs` / `n_found` / `n_pass` / `pass_rate` | 合格率（分母は通過本数） |
| yaml `stage_b_arc.per_run` | 走行 ID ごとに `rejected_by` とゲートに使った素の値（`coverage` / `n_poses` / `v_min` / `a_long_p90` / `wz_abs_max` / `lat_range_m` / `x_hat_arc`） |
| `--pass-report <csv>` | **(全候補区間 × 走行) の合否 CSV。** yaml は採用区間しか残さないので、**棄却区間の内訳はここにしか残らない**（「なぜ 0 区間になったか」を後から数えるための出力） |

```bash
python3 rescore_sf_sections_arc.py candidates.yaml --map <map.osm> \
    --bag 113252=<...>_0.db3 ... -o out.yaml --pass-report passes.csv
```

**B4 は `per_run` / `pass_rate` に入らない。** 走行平均の偏差という区間の集約量なので走行に帰属できない。
`--b4-mode gate` で B4 だけが落ちた区間は「合格 7/7 なのに `NG:B4`」として表に出る。

**`config_fingerprint` は動かない。** 追加したのは記録だけで、fatal 材料の `geometry_sha256` /
`weights_sha256` / `aggregation` は不変（実測で一致を確認）。動くのは warn 側の
`sections_sha256`（ファイル hash）だけで、これは `sfagg/config.py` が意図的に warn に置いている。

## なぜ採点し直すのか

`score_sf_measurement_sections.py` の採点は ①集計単位がセル ②ノードのゲートを通った採択
サンプルだけ（しかも `max_ndt_lateral_correction` が誤った既定値 0.15）という 2 つの依存を持つ。
オフライン集計の観測量はノードから完全に独立なので、**採点した量と運用で使う量が食い違う**。

## 旧 B1〜B6 からの読み替え

| # | 旧 | 新 | 扱い |
|---|---|---|---|
| B1 | 採択セルが取れた弧長の割合 ≥ 0.8 | 区間を連続で通過できた弧長の割合 ≥ **0.98**（区間単位にしたので実質バイナリ） | ゲート |
| B2 | `accept_rate` ≥ 0.90 | **廃止**。ノードのゲート依存。同じ役割を `env_all_zero` かつ 停止・欠測なし かつ `v_min ≥ 6.0` に置換 | ゲート |
| B3 | \|`a_long`\| p90 ≤ 0.2 | 同じ量を計算する（車輪速の 0.3 s 差分を弧長 24.8 m ビンで平均してから p90）が、**ゲートしない**（下記） | QC |
| B4 | \|`ndt_long_signed` 偏差\| ≤ 0.03 | 同じ量を計算するが**ゲートしない**（下記） | QC |
| B5 | 走行間再現性で順位付け | 同じ | 順位付け |
| B6 | 1 パスあたりサンプル数 ≥ 30 | 1 パスあたり pose 数 ≥ 30 | ゲート |
| B7 | — | \|ω_z\| max ≤ 0.05 rad/s（車線変更検知。**ノードの 0.0105 ではない**） | ゲート |
| B8 | — | 区間内の横位置レンジ ≤ 3.0 m | ゲート |

### B3 の 2 段集計を省いてはいけない

`a_long` は「車輪速の 0.3 s 差分」を pose 時刻（10 Hz）で評価し、**さらに弧長 24.8 m ビンで
平均してから** p90 を取る。旧のセル統計と同じ 2 段構えにするため。2 段目を省いて 100 Hz の
生の差分で p90 を取ると、車輪速の量子化 0.0102 m/s が 0.0102/0.3 = **0.034 m/s² の見かけの
加速度**として残り、p90 が 1.8 倍に膨らむ（実測 0.058〜0.130 → 0.102〜0.233）。閾値 0.2 の
意味が変わり、無関係な区間が落ちる。

### B3 は QC に降格した（`--b3-mode` 既定 `qc`）

新観測量では B3 の根拠が成立しない:

- **防ごうとしていた窓ズレアーティファクトが消えている。** 区間全体を 1 窓にすると分子と分母が
  同一窓になるので、始点・終点の速度差だけで決まり巡航区間ではほぼゼロ。**根拠が消えた閾値だけが残っていた**
- **残る誤差機構は別の統計量。** タイムスタンプ相対オフセット δ による
  `x̂ ≈ x̂_true(1 + δ·Δv/D)` で効くのは両端の**正味の**速度差 Δv。B3 は区間内の局所的な荒さ（p90）を見ている。
  プール回帰（n=49）の R² は **Δv/D 0.563 に対し \|a\|p90 0.027**。B3 が効いて見えるのは
  `corr(|a|p90, |Δv|) = +0.840` の**代理としてのみ**
- **片側量なので符号が無い。** 「毎回減速する場所」（構造バイアス、N で消えない）と
  「たまに強くブレーキする場所」（分散、N で √ 減衰）が同じ値になる
- **x̂ に線形に入らないので補正できない。** 交通依存がそのままサンプル損失になる。しかも AND
  ロールアップと組むと「走行を足すほど区間集合が痩せる」= **σ_run の N を増やす操作が測定定義を劣化させる**

`--b3-mode gate` で旧挙動に戻せる。降格しても `|a_long| p90` は表・yaml・`--pass-report` に出続ける
（捨てるのは判定だけ）。**採用区間のうち旧 B3 なら落ちていたものは
`=== B3 を QC に降格した影響 ===` に必ず出る**（ゲートを外したのに何が入ったか分からない、をなくすため）。

> **`config_fingerprint` が割れる可能性がある。** 降格で区間集合が変われば
> `geometry_sha256` / `section_ids` / `total_length_m` が動くので fatal。理由は「区間集合の変更」で、
> A4 を直す場合とまったく同じ扱いになる（観測量そのものは変えていない）。

### Δv/D の記録（実装 #2、ゲートしない）

`x̂ ≈ x̂_true(1 + δ·Δv/D)` の Δv/D を**記録だけ**する。
Δv = `v_exit − v_entry`（窓端を積分と同じ流儀で内挿）、D = 車輪速積分（= 観測量の分母そのもの。区間の公称長ではない）。

| 出力 | 内容 |
|---|---|
| 表の `Δv/D` / `±sd` 列 | パス平均と走行間の散らばり |
| 走行別合否ブロックの `dv_over_D` 行 | 走行ごとの生値 |
| yaml `stage_b_arc.dv_over_D_mean` / `dv_over_D_sd` | 同上 |
| yaml `stage_b_arc.per_run.{v_entry, v_exit, dv, dv_over_D}` | 走行ごと |
| `--pass-report` の `v_entry` / `v_exit` / `dv` / `dv_over_D` 列 | 棄却区間ぶんも |

**平均と散らばりを分けて出すのが要点。**

| | 意味 | N を増やすと |
|---|---|---|
| **mean Δv/D** | 構造バイアス（毎回同じ信号に突っ込む） | **消えない** |
| **sd Δv/D** | 交通分散（たまに詰まる） | √ 減衰。δ 補正も効く |

**ゲートにはしない。** Δv/D も交通依存なので Stage B の区間選定ゲートに 1:1 で置くと
**B3 と同じ病理**（N 本の交通スナップショットから区間の恒久的性質を決め、AND で痩せる）を引き継ぐ。
正しい置き場所はパス単位の P2（`P2_GATES` に `a_long` は無いが `v_min` は B2 と P2 の両方にある）か
x̂ の補正項で、そちらは別実装。

### ロールアップを AND から合格率へ（実装 #5、`--rollup` 既定 `and`）

区間の採否は既定では**全走行の NG 理由の和集合**（AND）で決まる。0/7 の区間と 6/7 の区間が
同じ「不採用」になるが、**この保守性は恣意的ではない。**

> `sfagg/aggregate.py` の `p2_verdict`: 「走行採否。**1 区間でも落ちたら走行を丸ごと捨てる。**
> 設計: `--allow-partial` のようなフラグは作らない（作れば必ず使われ、カバレッジバイアスが復活する）」

P2 が区間について AND なので、**合格率 p の区間を採用集合に足すと、その区間ぶんの長さが増える
代わりに採択される走行が p 倍に減る。** 得と損が同じ天秤に乗るので、「合格率 τ 以上なら採る」の
固定閾値には根拠が置けない。代わりに **走行 1 本あたりの期待測定長**

$$E(S) = P(\text{1 走行で } S \text{ の全区間を通せる}) \times \sum_{s \in S} L_s$$

を最大化する部分集合を選ぶ。区間 $s$ を足す条件は $p_s > \sum L / (\sum L + L_s)$、
長さがそろっていれば **約 $S/(S+1)$**。

| S（採用区間数） | 足す条件 | 走行 7 本の標本で通る合格率 |
|---|---|---|
| 1 | 0.50 | 4/7 以上 |
| 2 | 0.67 | 5/7 以上 |
| 5 | 0.83 | 6/7 以上 |
| **9**（目標のルート） | **0.90** | **7/7 のみ**（6/7 = 0.857 は不合格） |

**S が大きいほど AND に一致する。** つまりこの規則は AND を捨てるものではなく、
**「AND が過保護になるのは集合が小さいときだけ」という境界を引く**ものである。

**対象は P2 と閾値を共有するゲートだけ**（`P2_SHARED_GATES = B1 / B2 / B7 / B8 / B8b`）。
B3・B4・B6 は `sfagg.aggregate.P2_GATES` に対応する量が無く「先に落とす」論理が成り立たないので、
緩める緩めない以前に AND のままでよい（B3・B4 はそもそも `--b3-mode` / `--b4-mode` で QC に降格済み）。
この対応は `test_rescore_rollup.py` の [7] が `P2_GATES` と突き合わせて検査している。

同時通過は**積（独立仮定）ではなく実データの走行集合の積集合**で数える。交通で落ちる走行は
区間をまたいで相関するため（実測: $p^2 = 0.51$ に対し実際は 4/7 = 0.57）。候補が 16 本以下なら
全部分集合を総当たりする — 貪欲法は「単独では損だが組めば得」を取り逃し、取り逃したことを
自分で判定できない（`test_rescore_rollup.py` の [4] が実際に外す例を持っている）。

```bash
python3 rescore_sf_sections_arc.py candidates.yaml --map <map.osm> --bag ... -o out.yaml
#   -> === ロールアップの天秤 === が **--rollup and のままでも**出る（反実仮想）
python3 rescore_sf_sections_arc.py ... --rollup rate -o out.yaml     # 採用に切り替える
```

| 出力 | 内容 |
|---|---|
| `=== ロールアップの天秤 ===` | 候補ごとの `p_hat` と「足す条件 p >」、AND 対 合格率の区間数 / 総延長 / P2 を通る走行数 / E |
| 同ブロックの走行間Δ の 2 列 | 全走行の値と **P2 を生き残る走行だけ**の値 |
| yaml `meta.stage_b_rollup` | 上の天秤そのもの。`applied` で採用に使ったかどうかが分かる |
| yaml `stage_b_arc.{rollup, n_pass_p2, p2_pass_rate, p2_rejected_by}` | **分母は `n_found` ではなく `n_runs`**（`found` も `P2_GATES` の 1 つ） |
| yaml `stage_b_arc.inter_run_dsf_p2` | P2 を生き残る走行だけで数えた走行間Δ。AND では `inter_run_dsf` と一致する |
| `--pass-report` の `section_n_pass_p2` / `section_n_runs` | 棄却区間ぶんも |

**既定 `and` では採否が 1 区間も変わらない**（実測: odaiba_shinagawa の A4=A9=53 で採用区間・
`stage_b_arc` の既存キーとも完全一致、`geometry_sha256` / `weights_sha256` 不変）。
`--rollup rate` で区間集合が動いたときだけ `config_fingerprint` が割れる — 理由は「区間集合の変更」で、
A4 を直す場合と同じ扱い。

> **この天秤に乗っていないコストが 2 つある。**
> ① **走行の代表性。** P2 で落ちる走行は渋滞に当たった走行に偏るので、緩めるほど残る走行が
> 「空いている側」に寄る。E では測れない（`=== 走行の交通依存指標 ===` で別途見ること）。
> ② **走行間Δ の読み替え。** 採用区間の `inter_run_dsf` は全走行の値のままなので、
> 合格率で採ると P2 で捨てられる走行が混ざっている。運用で見えるのは `inter_run_dsf_p2` のほう
> （実測で 0.0591% → 0.0791% と 0.0932% → 0.0541% の両方向に動いた）。

### 走行の交通依存指標（実装 #3c、ゲートしない）

Step 0-d の入力レポートに `=== 走行の交通依存指標 ===` を出す（`sfagg.traffic`）。
**足切りには使わない。** σ_run doc §13.3 で「交通による走行の事前選別は不要」が実測で
結論されている — 走行効果は `v_min` 分散の **70%** を占めるのに、どの事前指標も
相関 |r| ≤ 0.33 でそれを予測できない（効いているのは「隣接する 1 つの信号の位相」で、
走行全体の交通環境とは別物）。用途は **σ_run の解釈への注記** ひとつだけ。

| 出力 | 内容 |
|---|---|
| 群レベルの行 | 速度プロファイルの分散分解。`構造分散 : 交通分散`（場所間 : 同一場所の走行間）とビンごとの走行間 sd 中央値 / p90 |
| 走行レベルの表 | 所要 s / 遅延率 / 停止超過 s / 停止時間（地物 ≤20 m と >20 m）/ 交通低速% / 平均速度 |
| yaml `meta.traffic_context` | 上と同じ値 + `params`（定義値）+ `n_stop_features` |

```bash
# --map があると A4 対象地物 (stop_line / traffic_light / crosswalk_polygon) からの
# 距離が使える。--no-traffic-report で丸ごと止まる（採点結果は変わらない）
python3 rescore_sf_sections_arc.py candidates.yaml --map <map.osm> --bag ... -o out.yaml
```

読むときの約束が 3 つある。

- **群レベルは 2 本以上でないと出ない。** 「同一場所の走行間分散」なので原理的に 1 本では
  計算できない。SW 89% : 11% / NE 86% : 14% のようにほぼ同じなら、**方向で交通状況が
  違ったのではない**ことが 1 つの数値で言える
- **走行レベルは時間ベースだけ。** 空間ビンの平均速度（LOO 速度プロファイル偏差）は
  停止時間に鈍感で、**最も滞留していた走行が最も良く見えてしまう**（doc §13.1(d) の実測）。
  同じ理由で `停止超過 s` は「同一点（20 m 以内）に止まった他走行の中央値」からの超過で、
  stop&creep&stop は 1 回の待ちにまとめてから比べる
- **「交通低速% が 0 だから測定はクリーン」とは言えない。** B2 合格・区間内低速ゼロ・
  交通低速% 0.0% のまま δ·Δv/D バイアスがデッドバンドの 4 倍乗るパスが実在する（doc §13.2）。
  汚染を見る量は **パスごとの Δv/D** と `v_min` の余裕で、スコープも別（ここは全軌跡、
  汚染判定は区間内）

### δ 補正の QC 併記（実装 #4、`--delta-ms`）

`x̂_true = x̂ / (1 + δ·Δv/D)`（doc §7.4）を **QC として併記**する。
**観測量そのものは変えない** — 出力 yaml の `x_hat_*` も採否も動かないので
`config_fingerprint` は割れない（実測: `--delta-ms` の有無で yaml は `traffic_context` を
除いてバイト一致）。

```bash
python3 rescore_sf_sections_arc.py ... --delta-ms 45.9     # Stage B（区間ごとの縮小率）
python3 sf_aggregate_run.py     ... --delta-ms 45.9        # Stage 2（走行代表値の QC）
```

| 段 | 出るもの |
|---|---|
| Stage B | 採用区間ごとに `Δv/D` / バイアス% (= δ·mean Δv/D) / 走行間Δ% の補正前後と縮小率 |
| Stage 2 | `run.json` の `delta_qc`: 区間ごとの `dv_over_D` / バイアス% / 補正後 x̂、走行の `x_hat_run_corrected` と `x_hat_run_shift_pct` |

**δ を渡さなくても感度（δ 1 ms あたりの x̂ のずれ [%]）は出る。** δ の相対確度がそのまま
採用区間数に効く（doc §12.4: ±10% なら実効長 135 → 250 m、±40% なら SW 全滅）ので、
δ を決める前でも「この走行がどれだけ δ に敏感か」は読めたほうがよい。
**既定値は置かない** — δ は構成ごとの定数（14 走行平均 45.9 ms、個々の走行の 95% CI は
ゼロを跨ぐ）なので、測ってから渡すもの。

> **前提だった実装の穴を塞いだ。** 実装 #2 の Δv/D は `rescore_sf_sections_arc.py`
> （Stage B 側）にしか無く、`sfagg` の `passes.csv` には 1 列も無かった。
> `sfagg/observable.py` の `PASSES_COLUMNS` に **`v_entry` / `v_exit` / `dv` / `dv_over_D`**
> を足した（`REQUIRED_COLUMNS` には足していないので**旧 `passes.csv` もそのまま読める** —
> その場合 `delta_qc.available: false` になる）。`P2_GATES` には入れない: Δv/D も交通依存で、
> ゲートに置くと B3 と同じ病理（N 本の交通スナップショットから区間の恒久的性質を決める）を
> 引き継ぐ。

### B4 は QC に降格した（`--b4-mode` 既定 `qc`）

新観測量では旧 B4 の根拠が成立しない:

- `corr(|ndt_long_dev|, |Δx_hat|) = −0.441` で**符号が逆**。走行間再現性を予測しない
- ルート平均の定義を変えると全区間の偏差が **+0.0071 m**（閾値 0.03 m の 24%）動く。
  0.03 付近の区間の採否が定義だけで反転する
- ゲートにすると sf_011 が落ちるが加重SE は 0.0072% → **0.0074%** で改善しない。
  区間を 1 本失うとルート平均が最大 0.0239% シフトする
- そもそも B4 の目的（地図歪み ε_map の大きい場所を避ける）は、**差分集計で ε_map が
  時間不変項として消える**ことで既に満たされている

`--b4-mode gate` で旧挙動に戻せる。

### 窓の逃げ幅と QC のクランプ除去は別物

| オプション | 既定 | 役割 |
|---|---|---|
| `--boundary-eps` | 0.5 m | 観測量の窓を s=0 / s=L で切るときの逃げ幅。ポリライン端では投影がクランプされて s が張り付く平坦域ができ、ちょうど 0 では横切り時刻が一意に決まらない |
| `--clamp-trim` | 1.0 m | 横位置・ヘディングの **QC から**クランプ試料を外す幅。省くと横位置レンジが 0.3 m → 7.7 m に化ける |

**1 個にまとめて 1.0 m にすると加重SE が 0.0072% → 0.0081% に悪化する。**

## お台場・臨海副都心での再採点結果（2026-09-04）

| 段階 | 旧（セル/ティック統計） | 新（区間弧長比） |
|---|---|---|
| Stage B 通過 | 9 区間 / 1,335 m | **9 区間 / 1,335 m（同一）** |
| 棄却 | sf_002 / sf_005 / sf_007 | **同じ 3 本**（sf_007 は B1、他 2 本は B3） |
| run1 / run2 ルート平均比 | — | 0.997044 / 0.996818 |
| 走行間差 std（9区間） | 0.0566% | **0.0236%** |
| ルート平均の加重SE | 0.0209% | **0.0072%** |

**区間集合は変わらない。** B3 は採用側最大 0.130 / 棄却側最小 0.277 で閾値 0.2 の前後が広く空いており、際どくない。

## 検証コマンド

```bash
M=<map.osm>; C=sf_map.csv
# 1. パース健全性 (node 84,254 / lanelet 2,414 / road 1,970 本 95,020 m / 中央値 35.3 m)
python3 extract_sf_measurement_sections.py $M -o /tmp/a.yaml
# 2. 座標系と勾配計算 (corr -0.876 / 傾き -1.041 / 切片 -0.27 deg = IMU 取付けバイアス)
python3 extract_sf_measurement_sections.py $M --validate $C -o /tmp/a.yaml
# 3. A6 の効果 (A6 なしで 58 区間 9,275 m、あり 51 区間 8,045 m。差分 7 区間はすべてトンネル内)
python3 extract_sf_measurement_sections.py $M --no-a6 -o /tmp/noa6.yaml
# 5. 閾値スイープ
python3 extract_sf_measurement_sections.py $M --sweep
# 6/7. カバレッジバイアスの消失と必要パス数
python3 score_sf_measurement_sections.py /tmp/a.yaml $C --coverage-bias
```

## 既知の制限

- **A8（隣接車線なし）は未実装。** 車線変更で横位置がぶれると弧長・セル割当がぶれるが、`lane_change` タグを lanelet 側からどう引くかが確定していない。
- ~~**ルート限定を `sf_map.csv` の位置でやっている。**~~ → **2026-09-08 に廃止（上記 Stage A 節）。** Stage B が実走行の pose から絞るので Stage A 側のマスクは不要で、区間を途中で切る害だけがあった。
- **`--sweep` はセル単位のばらつきを出さない**（Stage B を通さないため）。長さと区間数の交換関係しか見えないので、最終判断は Stage B の走行間Δまで見ること。
- **σ_run（走行間再現性）はこのツールでは測れない。** 必要パス数の算出はランダム成分のみで、積載・タイヤ温度など走行共通のオフセットは別途 S2-1 で実測する必要がある。
- **`rescore_sf_sections_arc.py` の `env_all_zero` は `environment_id` トピックで判定している。** LL2 の `degenerate_area` からの点-多角形判定（実測で不一致 0 件）への置き換えは実装 #1b。どちらで採点したかは `meta.stage_b_env_source` に記録される。
- **`rescore_sf_sections_arc.py` は 1 区間あたり 1 パスしか取らない**（最長の連続塊）。同じ区間を 1 走行で複数回通る運行では取りこぼす。実装 #3（`sf_extract_run.py`）で複数パスに対応する。

---

# 本番パイプラインの観測量 — `sfagg` (Stage 1 / Stage 2)

`sf_extract_run.py`（bag → `passes.csv`）と `sf_aggregate_run.py`（`passes.csv` → `run.json`）。
**σ_run の判定に使う数字はこのパイプラインが出す。** 設計は Autoware 側の
`docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md`。

## 用語 — `c(N)` / `c(inf)` と 3 つの掃引

doc（ロードマップ §1.2）の定義。**旧称「崖」「窓掃引」はどちらも 1 語で別のものを指していた**ので、
2026-09-11 に書き分けた。**過去のログ（`window_sens/*.log`）には旧称が残っている。**

| 語 | 意味 | 値 / モード |
|---|---|---|
| **許容上限 `c(N)` = 目標/√(1/N + 1/N_base)** | **その走行本数 N で** σ_eff ≤ 0.02% を満たせる σ_run の上限。**越えても走行を足せば届く** | N=7, N_base=6 で 0.0359%。**N_base=7（Phase B の確定値）で 0.0374%** |
| **到達限界 `c(inf)` = 目標·√N_base** | N をいくら積んでも届かない境界。`runs_needed` が `None` を返す | N_base=6 で 0.0490%。**N_base=7 で 0.0529%** |
| **窓位置掃引** | 窓の**長さを変えずに**区間内を `--stride` 刻みで平行移動 | `--mode groupest`（既定 2 m × 11 窓位置） |
| **窓長掃引** | 窓の**長さ** W を振る | `--mode width` |
| **詰め掃引** | 両端 / 片端を c [m] 詰める | `--mode trim` |

## 観測量の定義（2026-09-11 / Phase A で変わった）

```text
x̂_s   = OLS(切片あり) で Σ‖Δp‖ の累積を車輪積分距離に回帰した傾き / (1 + δ·Δv/D)
x̂_run = Σ_s w_s · x̂_s                              w_s = sections.yaml の長さ重み
```

**それ以前は `x̂_s = D_arc(窓の端点間の弧長) / ∫v_wheel dt`** で、窓内に pose が 100 本以上
あっても**両端 2 本でしか決まっていなかった**。窓端の縦オフセット差 Δe が丸ごと x̂ に乗るので
σ ≃ k_end/(D√S) のノイズ（場所固定なら「窓くじ」というバイアス）になる。

窓内の全 pose で回帰すると k_end が 3.55〜3.75 cm → 2.30〜2.70 cm に下がる。**1.5 倍が
頭打ち**なのは自己相関ではなく共線性 —— e(s) のうち s に線形な成分は「x が違う」ことと
区別できずフィットに吸収される。だから GLS も頑健回帰も OLS に勝たない。**切片ありの OLS で確定。**

実測（odaiba_shinagawa / 2026-07-23 / N=7）:

| 群 | σ_run 旧（端点・δ 無） | σ_run 新（回帰 + δ） | σ_eff (N=7, N_base=6) | 窓位置掃引の有限割合 |
|---|---|---|---|---|
| SW | 0.0713% | **0.0266%** | **0.0148%** | 1/11 → **11/11** |
| NE | 0.0305% | **0.0241%** | **0.0134%** | 4/11 → **11/11** |

## `passes.csv` の 4 推定量

| 列 | 分子 | 推定 | δ |
|---|---|---|---|
| **`x_hat_regress_arc`** | Σ‖Δp‖ | 窓内全 pose の OLS | **当たる**（主） |
| `x_hat_regress` | s_along（ポリライン投影） | 同上 | 当たる |
| `x_hat_arc` | Σ‖Δp‖（端点補間込み） | 端点 2 点 | 当たらない |
| `x_hat_chord` | ‖p_exit − p_entry‖ | 端点 2 点 | 当たらない |

`x_hat_regress_arc_raw` / `x_hat_regress_raw` に δ 未補正の値が残るので、**δ は後から検算できる**
（`run.json` の `delta_qc.reproduces_x_hat_run`）。

**`--estimator` の選択肢は `regress_arc`（既定）/ `arc` / `chord` / `regress`。**
どれを選んでも `run.json` には 4 つとも出る。**`estimator` は `config_fingerprint` に入らない**
—— Stage 1 が 4 つとも計算するので、入れると Stage 1 と Stage 2 の digest が原理的に一致しなくなる。
**その代わりグループ分けの鍵が `(config_fingerprint, estimator)` の組**（`sfagg.config.group_key()`）。
digest だけで束ねると、同じ `runs/` に貯まった `--estimator arc` の run.json と既定
`regress_arc` の run.json が 1 グループになり、**端点比で 0.01〜0.02% 違う x̂_run が
黙って一緒に平均される。**

### 分子の流儀は 2 つあり、これは分散ではなくバイアスの話

| 分子 | バイアス | 性質 |
|---|---|---|
| `arc` = Σ‖Δp‖ | **+0.017%** pose ノイズで弧長が膨らむ | **localization 構成依存。構成が変われば差分で相殺しない** |
| `proj` = s_along | **−0.026%** 実際の蛇行を射影で落とす | 走者・ルート依存で場所固定寄り。同一ルートの差分では相殺する |

**車輪は実経路（蛇行込み）を回すので、分子として正しいのは `arc`。**
`proj` 側は `x_hat_regress` として併記し、**2 つの差 `regress_gap` を構成ドリフトの検出器**に使う。
ルート固有の値になるので、ベースラインで記録しておけば「NDT ノイズが変わった / pose レートが
変わった / 走り方が変わった」の印になる:

| ルート | `regress_gap` ベースライン |
|---|---|
| odaiba_shinagawa SW | **−0.0455%** |
| odaiba_shinagawa NE | **−0.0399%** |
| odaiba_rinkai | **−0.0256%** |

`arc` 側のバイアスは構成が変われば差分で相殺しないので、**この検出器が唯一の歯止め。省略しないこと。**

## δ は構成の属性（CLI からは渡せない）

```yaml
# sections.yaml
meta:
  aggregation:
    delta_ms: 45.9   # pose に対する velocity_status の stamp オフセット
```

`AggregationParams.delta_ms` は `WINDOW_KEYS`（= fatal）なので、**δ が違えば
`config_fingerprint` が割れ、混ぜられなくなる。** それが正しい挙動（δ は構成の定数）。

- **`sf_aggregate_run.py --delta-ms` は廃止した。** 観測量に昇格した後も残すと**二重に当たる**。
  渡すと exit 2 で移行先を案内する。**感度解析は `sf_window_sensitivity.py --deltas-ms`。**
- **δ は推定量の後段で当たる。** `dv_over_D` は窓端の速度差 / 車輪距離で推定量と独立なので
  合成できる。**区間ごとに当ててから長さ加重平均する順序を守ること**（逆順だと区間ごとの
  Δv/D の違いが潰れる）。
- **既定値は置かない。** 45.9 ms は odaiba_shinagawa / 2026-07-23 / 車両 `e14508f0` の値。
  **ルート・車両が変われば `sf_delta_identity.py lag` で測り直す**（odaiba_rinkai は未測定なので
  δ 無しで運用中）。

## δ は `passes.csv` 自身とも突き合わせる

`config_fingerprint` は「構成が何を指示したか」しか見ていない。**観測量に実際に何が当たったかは
`passes.csv` の `delta_ms_applied` 列にしか書いていない**ので、Stage 2 はこの 2 つを突き合わせて
食い違えば exit 2 にする（`sfagg.aggregate.check_delta_against_config`）:

```
エラー: δ の食い違い: passes.csv に当たっている δ と構成 (sections.yaml の meta.aggregation.delta_ms) が違う
  passes.csv (delta_ms_applied): 45.9 ms
  構成 (meta.aggregation.delta_ms): 無し
```

**この検査が要る理由**: `meta.json` があれば窓の食い違い（`WINDOW_KEYS`）として fatal になるが、
**`--no-meta` や sidecar 無しで `passes.csv` を運ぶと warn に落ちる。** そこでも効くのは
データ自身を正とするこの検査だけ。放置すると δ 補正済みの x̂_run が「δ 無し」の digest で
記録され、**未補正の走行と 0.037% ずれたまま平均される**（目標 0.02% より大きい）。

## 旧 `passes.csv` は読めない（意図的）

`x_hat_regress_arc` を `REQUIRED_COLUMNS` に入れてあるので、Phase A 前の `passes.csv` は
読み込みの時点で exit 2 になる。**観測量が違うものを混ぜないための構造的な歯止め**で、
`config_fingerprint` の break と合わせて二重になっている。再抽出すること。

## Stage B（区間採点）とは観測量が違う

`rescore_sf_sections_arc.py` は**端点推定量のまま**で、Phase A では触っていない。
**区間の採否は相対比較にしか使わないので実害は無い**という判断。
後から「なぜ 2 つの観測量があるのか」を再発見しないよう、ここに明文で残す。

## Stage 3 — 判定・提案・適用（`sf_decide.py` + 台帳）と運用手順（Phase D、#9〜#12）

> 設計: [オフライン集計設計 §Stage 3](../docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md) /
> [Phase D 実行計画](../docs/localization/phase_D/phase_d_execution_plan.md) /
> [実施記録](../docs/localization/phase_D/phase_d_execution_record.md)

### 0. 1 回の判定でやること（通し）

```bash
cd ~/scripts_for_autoware/speed_scale_place_dependency
M=~/autoware_map/odaiba_shinagawa_copied_from_xx1/2231-20260708102310245150/lanelet2_map.osm
S=sf_measurement_sections_sw_a4_53_a9_53.yaml      # 群ごとに別

# (1) ルート判定（リプレイ前。周回を通る bag だけ残す）
python3 check_route_coverage.py --bag <bag> --sections $S

# (2) Stage 1（bag → passes.csv）。**--map と --vehicle-param は必須**
python3 sf_extract_run.py --bag <bag> --sections $S --map $M \
    --vehicle-param <車載の vehicle_velocity_converter.param.yaml> \
    -o runs_sw53_pb --run-id <MMDD_hhmmss>

# (3) Stage 2（passes.csv → run.json）
python3 sf_aggregate_run.py --passes runs_sw53_pb/<id>.passes.csv --sections $S -o runs_sw53_pb

# (4) 路面判定（取得日ぶんをまとめて）
python3 phase_c_weather_join.py --write-road-state phase_c_road_state_<date>.json

# (5) 判定（dry-run。台帳に残す）
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger ledger/sf_ledger.csv \
    --report reports/ --json ledger/decide_<date>.json

# (6) action=proposed のときだけ: 提案を出す → **人がレビュー** → 適用
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger ledger/sf_ledger.csv \
    --emit-proposal -o proposals/
patch --dry-run -p1 -d <param_file の親> -i proposals/<date>.patch     # 確認
python3 sf_decide.py --policy policy_odaiba_shinagawa.yaml --ledger ledger/sf_ledger.csv \
    --emit-proposal --apply --applied-by <名前>
```

終了コード: **0** `none`（書き換え不要）/ **1** `proposed` / **2** 入力不正 / **3** `escalated` / **4** `blocked`。

### 1. 毎回守ること（守らないと母集団が壊れる）

| # | 守ること | 破ったときに起きること |
|---|---|---|
| 1 | **同じ向き・同じ経路**を走る | 往復混在は P2 の前提を壊す（設計 未決事項 4） |
| 2 | **降雨中・直後は解析から除外**（`--road-state`） | 雨中込みでは点推定でも完了条件を通らない（Phase C §14.1） |
| 3 | 構成（地図・区間 yaml・δ・ワークスペース）を**凍結** | `config_fingerprint` が割れ、ベースラインが使えなくなる |
| 4 | **N は複数日で積む**（現行区間で 20 本前後・3〜4 取得日） | 1 日 8 本では c(8)=0.0386% で σ̂ 0.044% が通らず `blocked` |
| 5 | Stage 1 に **`--vehicle-param` を必ず渡す** | `applied_global_sf` が空になり、`G_old` を台帳から復元できない。既存 70 本は空のままで、適用値が同じことは mtime と bag 時刻の突き合わせでしか示せていない（Phase D 実施記録 §7.4）|
| 6 | `--apply` は**提案をレビューしてから** | `--emit-proposal` なしの `--apply` はツールが拒否する |

### 2. `policy.yaml`（`policy_odaiba_shinagawa.yaml`）

| 節 | 内容 |
|---|---|
| `groups` | 群ごとの `baseline` / `runs` / `sections`。測定区間が方向ごとに別なので群も別 |
| `population` | 入力条件 — `road_state`（雨中・ウェットを外す）・`wet_policy`・`min_days`・構成の同一性 |
| `merge` | 群をまたいだ合流。`difference_test`（計画 §2.6） |
| `decision` | `k`（既定 2.5）・`min_runs`・`require_sigma_le_c_n`・`max_step`・目標 0.02%・偏りの注記 |
| `write_target` | **`global` 固定**（per_area は同時に動かさない＝二重補正ガード） |
| `global` / `per_area` | 書き換え先（**車載の実効パス**。ここの現在値が $G_{old}$ になる）と、実効スケール併記用の per-area 参照 |

### 3. `action` の読み方

| action | 意味 | 次にやること |
|---|---|---|
| `none` | 差は検出限界以下（\|Δ\| ≤ k·σ_eff） | 何もしない。台帳に残る |
| `proposed` | 有意 | 提案を出してレビュー → `--apply` |
| **`blocked`** | **この判定群では判定できない**（N 不足 / 単日 / σ̂ > c(N)） | **「差が無い」ではない。**走行を足す。必要 N がレポートに出る |
| `escalated` | \|Δ\| > `max_step`、または**群間の Δ が説明できない** | 人が見る。群間不一致は場所・当日条件側の疑い |

### 4. 台帳 `ledger/sf_ledger.csv`

**append-only。** `record_type` が `run`（走行 1 本）か `decision`（判定 1 回）。
同じ走行は 2 回書かない（鍵 = `run_id` + `passes_csv_sha256`）。
`--apply` は**行を書き換えず** `action=applied` の行を追記し、`parent_ts` で提案行を指す。
その行の `x_bar` が次の $\hat{x}_{base}$ になる。

### 5. 検証（V6 / V8 / V10）

```bash
# V6: ティック集計とのクロスチェック（bag は要らない）
python3 sf_verify_v6_v8.py v6 --runs runs_sw53_pa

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

### 6. 2 群（SW / NE）の合流

`|Δ_SW − Δ_NE| ≤ k·√(σ_eff,SW² + σ_eff,NE²)` を満たすときだけ合流し、外れたら `escalated`。
車両側の SF ドリフトは両方向に同符号・同程度で出るはずなので、**片群だけの Δ は場所・当日条件側の量**
（Phase C が SW だけに見た −0.094% のステップ）。黙って半分に薄めて提案しない。
**符号一致は要件にしない**（片群が Δ≃0 だと永久に提案が出ない）。

2026-09-17 の初回判定（dry-run）: SW Δ −0.0459%（デッドバンド 0.0477% の 0.96 倍）/ NE −0.0002% /
**合流 Δ −0.0225%、デッドバンド 0.0334% → `action=none`**。
Δ には $\hat{x}_{base}$ が 07-23 単日であることの偏り −0.02〜−0.03% が乗っている（rationale に必ず出る）。

---

## Phase B — ベースラインとプール σ̂（`sf_sigma_run.py`、2026-09-14）

> **2026-09-17 改訂（Phase C 実施記録 §14）— 完了条件は「σ̂_run の点推定 ≤ c(N)、かつ N に別日を含む」。**
> 90% CI 上限は併記（合否に使わない）。σ̂ は F が通ればプール、破れたら判定群だけの std（F は診断）。
> 雨中・ウェットは計画 §2.4 の路面ルールで判定群から外す（`--road-state`）。exit 0 は `complete_ok`。k の既定は 2.5。
>
> ```bash
> python3 phase_c_weather_join.py --write-road-state phase_c_road_state_20260917.json      # 走行ごとの路面判定
> python3 sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \
>     --sections sf_measurement_sections_sw_a4_53_a9_53.yaml \
>     --road-state phase_c_road_state_20260917.json [--wet-policy default|strict] --json out.json
> ```
> 2026-09-17 の値（乾き）: SW N 22 σ̂ 0.0440% ≤ c 0.0461% ✅ / NE N 24 σ̂ 0.0434% ≤ c 0.0466% ✅（NE の F は 3.84 vs 3.85 の境界。破れると非プール 0.047% で ❌、必要 N 28〜29）。

doc: `docs/localization/phase_B/phase_b_execution_plan.md`。Stage 3（`sf_decide.py`、#9）の**統計部分だけ**を
先に切り出した読み出し専用 CLI。判定（Δ の有意性・提案 patch・台帳）はしない。

```bash
# ベースラインを凍結する（既存 7 本から。手で書かない）。台帳 (#9) ができたら decision 行に移す
python3 sf_sigma_run.py --write-baseline baseline_sw.json --baseline-runs 'runs_sw53_pa/*.run.json' --label sw
# 判定群を足して評価する（--runs 0 本 = 現状値）。exit 0 = 完了条件を満たした / 1 = まだ / 2 = 同じ母集団でない
python3 sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \
    --sections sf_measurement_sections_sw_a4_53_a9_53.yaml [--json report_sw.json]
```

**設計判断 3 つ（ユーザー確認済み）**:

| | 内容 | 実体 |
|---|---|---|
| **N_base = 7** | odaiba_shinagawa / 07-23 の既存 7 本（Phase A 構成）を群ごとにベースラインに凍結。新規走行は全部判定側 N | `baseline_sw.json` / `baseline_ne.json`（x̂_base SW 0.997662 / NE 0.994853、fingerprint `d76a3af…` / `7b4abf2…`）。`sfagg.stats.DEFAULT_N_BASE` |
| **σ̂_run はプール** | σ̂² = [(N_base−1)s_base² + (N−1)s_cur²]/(N_base+N−2)。平均は違ってよい（Δ は汚さない）が分散は同じと仮定し、**F = s_cur²/s_base² で検査**。F > F_0.95 なら判定群のほうがばらついている（日間変動の印）→ プールせず判定群のみの std で読む | `sfagg.stats.sigma_run_pooled()`（`SigmaRun.source == "pooled"`、`f_ratio` / `f_crit` / `f_ok`） |
| **完了条件は CI 上限** | σ̂·f_up(df) ≤ c(N)。点推定（`runs_needed`）と CI 版（`runs_needed_ci`）は 4〜5 倍違う | `sfagg.stats.runs_needed_ci(σ̂, target, n_base, df_extra=n_base−1)`、`c_n()` / `c_inf()` / `f_up()` |

**必要 N（Phase A 実測 σ̂ SW 0.0266% / NE 0.0241%、N_base=7）**: 点推定 3 / 2、非プール CI 12 / 10、**プール CI 9 / 7**。
日間変動で σ̂ が 0.030% に悪化しても 12。ロードマップ §5.2 の「17〜23」は Phase A 前の σ̂ で古い。
進捗の物差し σ̂_pass(N) = c(N)/f_up(N_base+N−2): N=5 で 0.0214%、7 で 0.0247%、9 で 0.0272%、12 で 0.0300%。

**`regress_gap` の帯（構成ドリフトの検出器）は `sections.yaml` の `meta.qc.regress_gap_band`** に置いた
（SW [−0.0690, −0.0328]% / NE [−0.0669, −0.0222]%。ベースライン 7 走行の観測範囲を外側に丸めたもの）。
Stage 2 が帯外なら `warnings` に名指しで出す（`run.json` の `regress_gap_band.inside`）。
**`meta.qc` は fingerprint の材料に入らない**（warn バケツ）—— fatal に入れると帯を引き直すたびに
ベースラインが使えなくなる。`test_sfagg_aggregate.py [10]` がそれを固定している。
帯を yaml に足すと `sections_yaml_sha256` が動くので、**旧 passes.csv を新 yaml で再集計すると
「sections_yaml_sha256 が Stage 1 と違う」の warn が出る**（fatal ではない。geometry は同じ）。

**横位置補正の併記列（Phase C-ex §12、2026-09-16）**: NE `sf_101` の x̂ は横位置 `lat_off_med_m` に +0.116 %/m の
一次依存がある（乾いた走行 5 日すべてで正、C-ex §5）。区間エントリ `sections[sf_101].lateral_correction:
{slope_per_m, lat_ref_m, source}` に凍結値を置くと、Stage 2 が **`x_hat_run` を動かさずに** 併記列
`x_hat_run_latcorr`（= Σ w_s·(x̂_s − slope·(lat_s − ref)））と `lateral_correction{applied, spec, by_section}` を
run.json に出す。fingerprint には入れない（幾何ではない）ので旧 passes.csv の再抽出は不要、Stage 2 だけ回し直す。

```bash
# 併記列で σ_run / 日間差を評価する。ベースラインも同じ列で読むので baseline.json は 09-16 以降の形
# (x_hat_runs_latcorr を持つ) が要る。補正定義が走行間・ベースラインで違えば exit 2。SW (補正なし) も exit 2
python3 sf_sigma_run.py --baseline baseline_ne.json --runs 'runs_ne53_pb/*.run.json' \
    --sections sf_measurement_sections_ne_a4_53_a9_53.yaml --lat-corrected --json phase_c_sigma_run_ne_<日付>_latcorr.json
```

Phase D の判定は `x_hat_run` で行う。補正列は日効果の解釈（Phase C）の材料。勾配は走行を足しても再推定しない。

### 取得日ごとの処理（Step 2。1 日目 = 2026-07-27 を 2026-09-14 に処理）

実施記録: `docs/localization/phase_B/phase_b_execution_record.md`。

```bash
# (a) リプレイ後 (run_replay_list.sh)、replay_list.txt の有効行を一括で Stage 1 → Stage 2。
#     SW / NE 両方の sections で Stage 1 を回し、通過した側に置く。run_id は MMDD_HHMMSS (例 0727_100817)。
#     周回外 (どちらも通過 0) は「???」と出して成果物を残さない。--only-done で再生と並行実行できる
./phase_b_process_replay_list.sh [--only-done] [replay_list.txt] [summary.log]
# (d) δ QC。--base で取得日フォルダを差し替える (既定は 07-23)。final_merged/ が 1 段深い階層も探す
python3 sf_delta_identity.py lag --base ~/rosbag_replay/x2_dev_…_20260727_090000 --runs 100817,101932,…
# Step 3
python3 sf_sigma_run.py --baseline baseline_sw.json --runs 'runs_sw53_pb/*.run.json' \
    --sections sf_measurement_sections_sw_a4_53_a9_53.yaml --json phase_b_sigma_run_sw_<日付>.json
```

| 置き場 | 中身 |
|---|---|
| `runs_sw53_pb/` `runs_ne53_pb/` | 判定群（`_pa` はベースラインで凍結。混ぜない）。07-27: SW 6 / NE 6 本 |
| `phase_b_sigma_run_{sw,ne}_20260914.json` | 1 日目の `sf_sigma_run.py --json` |

**2026-09-15: 2 日目（07-28）で Phase B は打ち切り。** 判定群 SW 10 / NE 14 本で **$F$ 比が両群とも臨界超過**
（SW 7.05 > 4.10 / NE 4.23 > 3.98）→ 日間変動。`sf_sigma_run.py` の [5] で日効果を分離すると:

| 群 | 日内 σ_run（3 日プール） | 日間 σ_vehicle | 到達限界 c(∞) | 必要 N（プール CI） |
|---|---|---|---|---|
| SW | 0.0395% | **0.0674%** | 0.0529% | **None（届かない）** |
| NE | 0.0410% | 0.0224% | 0.0529% | 62 |

**Phase A の σ_run（SW 0.0266% / NE 0.0241%）は単一日 7 本の下振れだった。** 3 日で引き直すと日内だけで約 0.040%、
必要 N は 36〜45 本。日効果は **δ 補正前でも端点推定でも同じ大きさで出る**ので観測量のアーティファクトではなく、
横位置幅で調整しても 1 割しか縮まない。SW と NE で日効果が 3 倍違う非対称は未解明 → Phase C。
δ は 45.9 → 49.6 → 53.8 ms と日ごとに単調増加（いずれも許容 [24,80] ms 内）。詳細は実施記録 §6〜§8、§10。

出力の読み方（`[4] 完了条件`）: ✅/❌ は「σ̂ ≤ c(N)」「CI 上限 ≤ c(N)（プール = Phase B の到達点）」
「同（非プール）」「等分散」の 4 行。判定側 N=0 のときは c(N) が定義できないので、ベースライン群を
N=N_base の判定群と見なした c(N_base; N_base) に対する現状値を出す（Phase A 実施記録 §2.3 と同じ土俵）。
`[5]` の日ごとの群平均と日間 / 日内 std は Phase C の材料。

- `--n-base` を持つ CLI（`sf_window_sensitivity.py`）の既定は `DEFAULT_N_BASE` に揃えた。CSV の列名は
  `sigma_eff_pct_nbase<N>` と N_base の値を含む（6 の直書きをやめた）
- `test_sfagg_stats_real.py` は S<3 のルート（shinagawa SW=2 / NE=1 区間）では成分分解・ρ₁ を
  スキップし、σ_run と `[7] Phase B` のプール推定だけを見る

---

# 窓依存性の感度解析 — `sf_window_sensitivity.py`

`sf_extract_run.py` の `trace.csv.gz` から**窓を切り直して** x̂ / σ_run の窓依存を出す。
**bag は要らない**（trace が窓の中の pose / vel / imu / ndt を持っているため）。

doc §16 の実装。発端は「同一車線の入れ子の窓だけで平均 x̂ が 0.120% 動く」（doc §15.3）。

## 何が分かったか — 窓依存は端点の縦オフセット差である

pose に**場所固定の縦オフセット** `e` が乗っていると、pose 列の弧長は増分の和なので
`e` は**両端だけに残る**（テレスコープする）:

```
d_arc   = D_true + (e(s_hi) - e(s_lo))
d_wheel = D_true / x_true
=>  x_hat = x_true * (1 + Delta_e / D)
```

- **効きが 1/D。** 窓長を 5 倍振って `W * sd_pos` は 12% しか動かない
- **`e` は場所固定。** 走行間のペア相関 0.50〜0.65、再現成分 rms 3.2〜3.8 cm（p2p 12〜19 cm）、
  非再現成分の 1.34〜2.34 倍。**走行を積んでも消えないバイアス**である
- **`ndt_long` と符合する。** corr +0.63〜+0.83、振幅 2.7〜3.2 cm。`ndt_long` は区間ポリラインに
  触らない量なので「折れ線の弧長が局所的に短い」という地図側の説明は落ちる
- **`e` の帰属（pose 側か車輪側か）は切り分けていない。** 補正式はどちらでも同じで、
  上流の直し方だけが変わる（`delta_ms` の δ と同じ構図）

### 帰結（お台場・品川ルート、e_rms 3.5 cm）

| | 値 |
|---|---|
| x̂ の「窓くじ」1σ = `sqrt(2)*e_rms/(D*sqrt(S))` | SW（120+75 m）**0.034%** / NE（80 m）**0.067%** |
| 効く量 | **`ΣD` ではなく `D*sqrt(S)`。** 0.02% に収めるには `D*sqrt(S) >= 247 m` |
| NE の σ_run 0.0303% の正体 | **まるごと端点ノイズ**（純 1/D が相対残差 5.3% で当たる）。走行間の真のばらつきは 0.020% 以下 |
| SW の σ_run にある 1/D で落ちない床 | δ 補正で `sigma_inf` 上限 0.084% → 0.038%（`--delta-ms` で確認できる） |
| 差分測定（ベースライン比較） | **`Delta_e/D` は窓に固定された定数なので完全に相殺する。** 区間集合と窓を凍結している限り 0.02% の判定は成立する |

**つまり「SF が変わったか」は判定できるが、「SF はいくつか」はこのルートでは言えない。**
`geometry_sha256` を fatal 材料に置いている設計はこれの回避であり、形式的な厳しさではない。

## σ_run の中身 — 判定に使ってよいが、物理量としては読めない

`--mode width` / `offset` / `estimator` の帰結（doc `sigma_run_composition_and_improvement.md`）:

```
sigma_run ~= (3.8cm / (D*sqrt(S)))  (+)  delta*sd(dv/D)  (+)  sigma_vehicle
              端点ノイズ                交通項(SW固有)      < 0.02%
```

- **判定入力としては正しい。** σ_run に乗る成分（非再現）と、ベースライン差分で消えない成分が
  ぴったり一致している。デッドバンドの計算はそのまま使ってよい
- **「車両の走行間ばらつき」としては読めない。** 実測のほぼ全部が端点ノイズ
- **`runs_needed` を単一の値として読まない。** 同じ区間・同じ 7 走行で窓位置を 2 m 刻みで振ると
  **3, 4, 5, ..., 132, None** と跳ぶ（25 窓中 9 窓が None）。σ_eff の下限 `sigma_run/sqrt(N_base)` が
  0.02% を跨ぐ所に不連続があり、そこに窓くじが直撃するため
- **効くレバーの順**: (1) `D*sqrt(S)` を伸ばす (2) δ 補正 (3) 推定量の作り替え (4) N を積む。
  **N は一番弱い**（`N->inf` でも `sigma_run/sqrt(6)` の床）
- **2026-09-10: (1) は実施不能と確定した**（ルートを伸ばす手が無く、odaiba_rinkai も N>=10 が
  組めない）。**残ったのは (2)+(3) を観測量に昇格させることだけ** → `--mode groupest`

### `--mode estimator` — 現行は実質「両端 2 点」の推定量

分子 `d_arc` は窓の公称スパンにほぼ等しいので、揺れは分母の**両端 2 点**だけから入る
（窓内に pose は 100 本以上ある）。全 pose を使う回帰に替えると改善する。

**推定量の比較を窓 1 つでやってはいけない。** σ_run は窓位置で 3.5 倍振れるので、
窓 1 つだと (b)/(a) 比が 0.30〜1.38 とばらばらに出る。`--stride` で位置を振った平均で見ること。

**このモードは区間ごとの `sd_run` しか出さず、`--delta-ms` も受け取らない。**
判定に効くのは長さ加重した走行代表値の σ_run なので、**`--mode groupest` を使うこと**（下記）。

### `--mode groupest` — 群レベルで δ × 推定量を同時に当てる（doc §18）

判定に使う数字そのもの（長さ加重の x̂_run の σ_run と `runs_needed`）を、
**群まるごとの窓を平行移動しながら**出す（= **窓位置掃引**。窓の長さを変える「窓長掃引」
`--mode width`、両端を詰める「詰め掃引」`--mode trim` とは別物）。詰め掃引だと窓が入れ子になって相関するので、
平行移動を既定にした。

```bash
python3 sf_window_sensitivity.py runs_sw53 --mode groupest --stride 2 \
    --deltas-ms=-,45.9,52 \
    --estimators endpoint,regress,regress_arc,endavg_arc,gls_arc,theilsen,nointercept_arc
python3 sf_window_sensitivity.py runs --mode groupest --stride 2 --min-n 2 \
    --deltas-ms=-,45.9 --estimators endpoint,regress_arc,regress   # odaiba_rinkai (N=2)
```

#### 分子の流儀が 2 つある —— **これは分散ではなくバイアスの話**

| 分子 | バイアス | 性質 |
|---|---|---|
| `arc` = `Σ‖Δp‖`（現行 `d_arc` と同じ） | **+0.017%** pose ノイズによる弧長膨張 `E‖Δp‖ ≈ d + σ_perp²/(2d)` | σ_perp と pose 間隔に依存 = **localization 構成依存。構成が変われば差分で相殺しない** |
| `proj` = `s_along`（区間ポリラインへの投影） | **−0.026%** 実際の蛇行を射影で落とす | 走者・ルート依存で場所固定寄り。**同一ルートの差分では相殺する** |

**車輪は実経路（蛇行込み）を回すので、分子として正しいのは `arc`。**
`_arc` 付きの推定量（`regress_arc` など）は「現行と同じ分子のまま全 pose 平均化だけ入れる」もので、
**絶対値をほとんど動かさずに分散だけ取りに行ける**（SW +0.012% / NE −0.007%。
`regress`（投影）だと −0.031% / −0.047%）。

#### 結果 — δ と推定量は代替関係にない

δ=45.9 ms、11 窓の σ_run 中央値 / 有限になった窓の数:

| 推定量 | SW | NE | 判定 |
|---|---|---|---|
| `endpoint`（現行） | 0.0526% / **3-11** | 0.0638% / **3-11** | — |
| **`regress_arc`** | **0.0292% / 11-11** | **0.0325% / 11-11** | **最良・一貫。これを採る** |
| `regress`（投影分子） | 0.0320% / 11-11 | 0.0310% / 11-11 | 同等だが絶対値が動く → **QC 併記に回す** |
| `endavg_arc` | 0.0258% / 11-11 | 0.0416% / **7-11** | SW 最良だが NE で崩れる |
| `theilsen` | 0.0345% / 11-11 | 0.0317% / 11-11 | **利得なし** |
| `gls_arc` | 0.0387% / 8-11 | 0.0560% / 5-11 | **OLS に負ける**（下記） |
| `nointercept_arc` | 0.0627% / 3-11 | 0.0976% / **0-11** | **明確に悪化** |

**SW は δ が無いと 0/11 窓、NE は回帰が無いと 3/11 窓。両方入れて初めて両群が判定可能。**
N=7 で 0.02% に届く条件は σ_run <= **0.0359%**。

**効いたのは σ_run の値より「窓くじの消滅」である。** `endpoint`+δ は 11 窓のうち 3 窓しか
有限にならない（doc §15.5 の「SW = 8」はその 1 回の引き）。`regress_arc`+δ は 11/11。

#### GLS は効かない。頭打ちの理由は自己相関ではなく共線性

`Σ = (1-g)exp(-|Δs|/λ) + g I` を λ 1〜300 m × nugget 0.02〜0.5 で掃引しても
**OLS に一度も勝たない**（λ を伸ばすほど単調に悪化 = `endpoint` に戻る方向）。

理由: 固定窓の OLS 残差を走行間で分解すると、**非再現成分の自己相関は Δs=1 m で 0.10〜0.27、
2 m で ≈0 の実質白色**（rms 2.5 cm）。白色で n=130 なら `k` は 0.8 cm まで下がるはずだが
実測は 2.3〜2.7 cm で止まる。**`e(s)` のうち `s` に線形な成分は「x が違う」ことと区別できず、
フィットに吸収されて残差に現れない。** 重み付けでは原理的に取れない。

#### `k_end` は地図固有

| ルート | σ_perp（白色成分） | `k_end`（endpoint） |
|---|---|---|
| odaiba_shinagawa | 1.47〜1.91 cm | 3.55〜3.75 cm |
| **odaiba_rinkai** | **0.63〜1.39 cm** | **1.2〜2.3 cm** |

**窓くじを固定 3.5 cm で見積もるとルートによって 3 倍外す。**
σ_perp は `trace.csv.gz` から 1 走行で測れる。
odaiba_rinkai（`D*sqrt(S)`=445）ではどの推定量・どの δ でも `runs_needed` = 1（11/11 窓）で、
**推定量の作り替えは何も買わない。レバー 3 の価値は `D*sqrt(S)` と pose ノイズの両方に依存する。**

## 使い方

```bash
D=runs_ne_old1     # sf_extract_run.py の出力ディレクトリ

# 再構成の忠実度（元の窓 vs trace 再構成）。**最初にこれを見る**
python3 sf_window_sensitivity.py $D --mode selfcheck

# 縦オフセット e(s) の復元と走行間再現性 → 場所固定かノイズかの判定
python3 sf_window_sensitivity.py $D --sections sf_057 --mode offset --step 2

# 窓長掃引 (W を振る)。W*sd_pos が一定なら 1/D スケーリングと整合
python3 sf_window_sensitivity.py $D --sections sf_057 --mode width --stride 5

# 推定量の比較（区間ごと。(a)端点2点[現行] / (b)全pose回帰 / (c)両端平均）
python3 sf_window_sensitivity.py $D --sections sf_057 --mode estimator --stride 5

# 窓位置掃引で δ × 推定量（**判定に使う数字はこちら**）
python3 sf_window_sensitivity.py $D --mode groupest --stride 2 --deltas-ms=-,45.9 \
    --estimators endpoint,regress_arc,regress

# 局所 x̂ プロファイル（**素朴に「場所ごとの SF」と読まないこと。下記の注意**）
python3 sf_window_sensitivity.py $D --sections sf_057 --mode profile --bin 20

# 詰め掃引 (両端 / 片端を詰める。群まるごと。長さ加重で x̂_run を作る)
python3 sf_window_sensitivity.py $D --mode trim --side both --trims 1,2,3,5,10,20 -o trim.csv
python3 sf_window_sensitivity.py $D --mode slide --width 40 --stride 10 -o slide.csv

# 2 つの窓を直接比較（入れ子窓の差の追試）
python3 sf_window_sensitivity.py $D --mode pair --pair-a 0.5,134.5 --pair-b 30.5,109.5

# δ 補正を x̂ に当てた状態で見る（QC。判定用の値ではない）
python3 sf_window_sensitivity.py $D --mode width --delta-ms 45.9
```

窓の確定は `sfagg.sections._window_from_block` の手順を再実装しているが、
**観測量は `sfagg.observable` の関数（`arc_length` / `integrate_velocity` / `velocity_at`）を
import して共有している。** 分母の流儀を書き写すと気づけないズレが入るため。

## 注意 3 点

### 1. 元の窓そのものは再現できない（`--mode selfcheck` がその床を出す）

trace は**窓の中だけ**を持つので、元の窓 `[0.5, L-0.5]` の端点補間に使われた
**窓の外側の pose 2 本が無い**。実測で `|Δx̂|` 中央値 0.025〜0.029%（平均はほぼ 0 で、
出ているのは走行ごとのばらつき）。

内側に 1 pose 間隔（10 Hz × 10 m/s = 1.0 m）以上詰めた窓は anchor が揃うので**手順まで同一**に
なる。`--margin`（既定 1.5 m）を土台の内側に置いているので、**グリッド上の窓はすべて
同一手順で作られる**。既定は 10 m/s 前提なので、低速区間ではもっと小さくて足りる。

入れ子の外側から内側の本番値を再現する検証は通っている（`sf_057` を `sf_101` の窓に
切り直して `|Δ|` 中央値 **0.0014%**、σ_run 0.0301% vs 本番 0.0305%）。

### 2. `--mode profile` の値を「場所ごとの SF」と読んではいけない

20 m ビンの局所 x̂ はレンジ 1.07% で振れるが、**グリッドを 1.5 m ずらすだけでビン値が
最大 0.34% 動く**（ビン平均の SE 0.076% の 4 倍）。20 m 窓の x̂ は中身より端点で決まっている。
機構を見るなら `--mode offset`、量を見るなら `--mode width` を使う。

### 3. `sd_run` の分解は**相対残差**で解くこと

`sd_run(W)^2 = sigma_inf^2 + (k/W)^2` を二乗の絶対残差で解くと、W の小さい側
（sd が 5 倍大きい）だけで決まって `sigma_inf` が過大に出る。実際それで NE に 0.0312% の
床が見えたが、相対残差で解くと**純 1/D（`sigma_inf` = 0）が残差 5.3% で当たる**。
ツールは相対残差で解き、`sigma_inf` の上限は「当てはまりが 1.5 倍悪化する手前」で出している。

## 既知の制限

- **1/D の検定力は「土台の長さ」次第。** 土台 129 m の `sf_057` で `W*sd_pos` のばらつき 12%、
  74 m の `sf_101` では窓が 3〜11 個しか取れず検定に使えない（33% と出る）。
  **長い区間が無いと窓依存の測定そのものができない**
- **`--mode slide` / `width` は 1 区間ずつ回す前提。** 複数区間を渡すと各区間で独立に
  滑らせるので、群の x̂ としては読めない。群まるごと見るのは `--mode trim`
- **`e` の帰属は未了**（上記）。`e_rms` がこの地図・この NDT 設定に固有の値かも未確認
- **パスは `--pass-idx` 0 のみ**（既定）。1 走行で同じ区間を複数回通る運行には未対応

---

# δ の正体の切り分け — `sf_delta_identity.py`

`pose` と `velocity_status` のタイムスタンプ相対オフセット δ ≈ 46 ms（doc §7）が
**どちら側の量なのか**を決める。doc §17 の実装（§15.8 の項目 B / 項目 E）。

用語: 信号 X が header stamp $t$ で報告する値が物理的には時刻 $t - L_X$ のものであるとき、
$L_X$ を**未計上の遅れ**と呼ぶ（$L>0$ = 報告が古い）。この言葉で
$\delta = L_{wheel} - L_{pose}$ であり、

- **H1** stamp のずれ（車両側）: $L_{wheel} \approx +46$ ms, $L_{pose} \approx 0$
- **H2** pose パイプラインの実効リード: $L_{wheel} \approx 0$, $L_{pose} \approx -46$ ms

## 何が分かったか — 車両側の stamp のずれ（H1）

$$L_{pose} \in [-18.4,\,0]\ \text{ms}, \quad L_{wheel} \in [31.5,\,49.9]\ \text{ms}
\quad\Longrightarrow\quad \textbf{δ の 63〜100\% が車両側}$$

決め手は**構造的な 2 つの不等式**で、これがデータの片側を閉じる。

| | 根拠 |
|---|---|
| $L_{wheel} > 0$, $L_{imu} > 0$ | `velocity_status` の stamp は **SocketCAN を読んだ時刻**。`socket_can_receiver` → `j6_can_interface`（`stamp = msg->header.stamp`）→ `j6_interface`（`current_velocity_.header.stamp = msg->stamp`）と素通しで、**測定時刻はチェーンのどこにも無い。** IMU も同じ経路 |
| $L_{pose} \leq 0$ | pose stamp は **LiDAR 自身の時計によるスキャン開始時刻**（実測: `pkt0 − header = 0.00 ms`）。歪み補正が読む `time_stamp` は `std::uint32_t` なので**点の時刻は header 以降にしかならない** |

## 使い方

```bash
# stamp の付け方の監査 — 原本 bag (26 GB mcap) を開く唯一のモード。60 s 窓で 6 秒
python3 sf_delta_identity.py stamp --run 113252
python3 sf_delta_identity.py stamp --run 113252 --t0 0 --dur 0     # 全走行。2 分

# IMU を第 3 の時計にしたラグ推定 (14 走行で 40 秒)
python3 sf_delta_identity.py lag --runs all
python3 sf_delta_identity.py lag --runs all --vmin 6               # doc §7.3 と同条件寄り
python3 sf_delta_identity.py lag --runs 113252,114350 --shift-pose-ms 30   # 符号規約の検証

# GNSS のエポック位相を絶対基準にした裏取り
python3 sf_delta_identity.py gnss --vmin 4 --cell 10

# δ の確度要件 (到達限界 c(inf) = 0.049% を越えない δ の範囲)
python3 sf_delta_identity.py accuracy
```

## 読みどころ 4 点

### 1. `stamp` モードは**原本 bag でしか意味を持たない**

リプレイ bag は sim time なので `t_recv` が `/clock` 駆動になり、`t_recv - t_stamp` が
「stamp の付け方」を反映しない。原本（`final_merged/*.mcap`）を見ること。

```
/vehicle/status/velocity_status   log-stamp[ms] med   0.54     ← 到着時刻で stamp
/sensing/imu/tamagawa/imu_raw     log-stamp[ms] med   0.46     ← 同じ
/sensing/lidar/left_lower/...     log-stamp[ms] med 101.41  pkt0-stamp 0.00  span 99.78
```

**log−stamp ≈ 0 は「遅れが未計上」の印。** LiDAR だけ「スキャン幅 + 1.6 ms」で、
これは LiDAR 自身の時計による測定時刻である（ホスト時計とのずれは 1.6 ms 以下）。

### 2. ラグ推定は**窓積分どうし**で突き合わせること

$$y_k \simeq g\left[\Phi(e_k^{hi}-\tau) - \Phi(e_k^{lo}-\tau)\right] + c\,\Delta t_k,
\qquad \Phi(t)=\int^t v_{hi}$$

低レート側（pose、10 Hz）は箱平均なので、点ごとの回帰（doc §9.2）だとフィルタ不整合で
一次のバイアスが乗る。**区間積分を同じ区間の積分に当てる**とこれが消える。
$\tau^\ast = L_{low} - L_{high}$。

### 3. **gain 列が健全性のチェックになっている**

| 組 | gain | 判定 |
|---|---|---|
| pose の yaw 差 vs IMU $\omega_z$ | **1.000** | 健全。NDT の yaw とジャイロのスケールが一致 |
| pose の弧長 vs 車輪速 | 0.9922〜0.9963 | 健全。これは $\hat{x}$ そのもの |
| `heading_rate` vs IMU $\omega_z$ | **1.088** | **不合格。使ってはいけない**（下記） |
| $dv_{wheel}/dt$ vs IMU $a_x$ | **0.889** | **不合格。**残り 11% は路面勾配 |

**gain が 1 から離れているチャンネルの $\tau$ は読んではいけない。**
勾配は場所固定で速度と交絡するので、加速度チャンネルは $\tau$ が格子端まで走る。

### 4. `heading_rate` はヨーレートセンサではない

`j6_interface` の `onM2Status` が $v\tan(\text{steer})/4.76$ で作る**運動学推定**。
車体のヨー応答に対して先行するので、**ヨーレートの基準として使えない。**

同じ経路で分かったこと: **`longitudinal_velocity` の実質更新周期は 20 ms（50 Hz）**。
`velocity_status` は 100 Hz 出ているが、バースト内 0.49 ms の 2 通は 99.9% 同値で、
車輪速起点と操舵起点の 2 回 publish が理由である。

## 既知の制限

- **$L_{imu}$ を測っていない。** 唯一の未知量で、収支の幅（$L_{pose}$ の 18.4 ms）が
  そのままこれ。`/sensing/imu/from_can_bus`（`socket_can_receiver` の出力）を記録すれば閉じる
- **`gnss` モードの系統誤差の床は ±25 ms。** 横方向差の対照が 0 にならない（+25.7 ms 相当）。
  マルチパスが場所と速度の両方に相関しているため、セルを細かくしても消えない
- **1 車両・1 日・1 構成。** δ の値は車両依存（この車両は x2 / `j6_interface`）。
  **転用できるのは値ではなく「stamp の付け方を監査する」手順のほう**
- **δ の速度依存を分離していない。** `--vmin` 3 → 6 で 49.9 → 44.9 ms と動くが、
  VCU 側フィルタの速度依存なのか窓の取り方なのかは分からない
- **走行 ID と bag のパスがハードコード**（`BASE` / `SW` / `NE`）。別データセットでは書き換えが必要

---

# 車速依存の切り分け — `phase_c_speed_dependency.py`

Phase C §2.1。日効果（日ごとの x̂ の差）が**車速依存の車輪 SF 非線形性**で説明できるかを、
走行データの追加なしに判定する。入力は Phase A / Phase B の成果物 `runs_{sw,ne}53_{pa,pb}/*.passes.csv` のみ。

```bash
python3 phase_c_speed_dependency.py
```

やっていること。pass 単位の `v_mean` と `x_hat_regress_arc` を**日内で中心化**して回帰し、
その傾きに**日ごとの平均速度差**を掛けて日効果の予測値を作り、実測との比（説明率）を出す。
P2 棄却の走行は `*.run.json` の `p2_verdict` で自動的に外す。

**結果（2026-09-15、3 日 24 走行）: 棄却。** 説明率は −14〜+3%。
さらに SW の 2 区間で日内相関の符号が逆（`sf_044` +0.605 / `sf_102` −0.385）で、
車両の性質である車輪 SF の速度非線形性なら両区間で同符号のはず。
日内で見えている速度相関は区間固有の交絡であって、車両側の機構ではない。

---

# 毎時気象データの突き合わせ — `phase_c_weather_join.py`

Phase C §2.2 / §2.3。気象庁「過去の気象データ・ダウンロード」の毎時値（羽田、CP932 の CSV）を
**各走行の中央時刻**に当て、run 単位で気温・降水量と x̂ を突き合わせる。

```bash
python3 phase_c_weather_join.py --csv ~/Downloads/data.csv
```

走行の中央時刻は `*.passes.csv` の `t_entry_ns` / `t_exit_ns` の最小・最大の中点（JST）。
気温は毎正時の線形補間、降水量は「その時刻までの 1 時間」の積算なので直前 1 / 3 / 12 時間に遡って合計する。
出力は ① run ごとの気温・降水・x̂、② 日ごとの走行時刻の実効気温、③ 乾いた走行だけの気温係数、
④ 乾きのみ・30 ℃ 補正した日平均、⑤ 同一日内の雨 − 乾 の差。

**結果（2026-09-15、3 日 38 走行）。**

- **日最高・最低の中点は実効気温を代表しない。** 07-28 は中点 25.25 ℃ に対し走行時刻の平均 28.3 ℃。
  **07-27 と 07-28 の実効気温はほぼ同じ**で、両日の x̄ の差（SW −0.107%）は気温では説明できない。
- **07-28 の 15〜17 時に降雨 2.0 mm。** 下振れしていた 3 本（NE `0728_154506` / `0728_162208`、SW `0728_161354`）はすべて降雨中。
- **同一日内で雨 − 乾 = NE −0.0931%（3.6σ）/ SW −0.0443%（1.1σ、N=2）。**
- **乾いた走行だけを残すと NE の日効果は消える**（3 日で ±0.006%）。**SW にだけ −0.094% のステップ**が 07-27 → 07-28 に残る。
- 乾きのみの気温係数は **NE +0.018 ± 0.022 %/10℃** で、repo 既存検証の物理係数 +0.035%/10℃ と整合（−0.8σ）。
  SW の +0.093 ± 0.043 はステップに汚染されているので採らない。

**教訓**: 気温を説明変数に使う検証は、日代表値ではなく走行時刻の毎時値を当てる。
日較差が 10 ℃ を超える夏季では日代表値の誤差が効果そのものと同程度になる。

---

# ルート判定（リプレイ不要） — `check_route_coverage.py`

`nav_sat_fix` の緯度経度だけで、その走行が測定区間 `sf_044` / `sf_102`（SW）/ `sf_101`（NE）を通るかを判定する。
**原本 mcap のまま読める**ので、1 本 8〜13 分かかる 2 段目リプレイの**前**に周回外を外せる。

```bash
python3 check_route_coverage.py ~/rosbag_replay/x2_dev_..._20260729_090000/*/final_merged/final_merged_0.mcap
python3 check_route_coverage.py <1 段目リプレイの db3>            # db3 でも読める
```

区間の緯度経度は、走行の pose 局所座標と `nav_sat_fix` を時刻で結び、相似変換を最小二乗で求めて逆算した（残差 RMS **0.1 m**）。

| 区間 | 緯度 | 経度 |
|---|---|---|
| SW `sf_044` | 35.62204〜35.62261 | 139.77638〜139.77747 |
| SW `sf_102` | 35.62102〜35.62138 | 139.77456〜139.77523 |
| NE `sf_101` | 35.62029〜35.62095 | 139.77929〜139.77962 |

**検証**: 07-28 の既知 7 本（SW 2 / NE 1 / 別ルート 4）で Stage 1 の結果と **100% 一致**。

**速度**: mcap はインデックスを使って `nav_sat_fix` のチャンクだけ読むので、**31 GB の原本 mcap が 1.8 秒**。
トピックを絞らずに `iter_messages()` を回すと全部展開してしまうので、`read_mcap()` のトピック指定は外さないこと。

**実績**: 07-29 の `102347`（31 GB）を判定 → `lat 35.6234〜35.6342 / lon 139.7775〜139.7949`、
区間への最接近は SW `sf_044` 130 m / `sf_102` 373 m / NE `sf_101` 278 m で**周回外**。07-28 の別ルートと 4 桁まで一致。

**用途**: お台場の周回（lat 35.6197〜35.6268）と、東京テレポート ↔ 国際展示場の別ルート（lat 35.6232〜35.6342）は
**緯度方向に 65 m 離れていて重なりがない**。別ルートは Stage 1 で通過 0 になり成果物を残さないので、事前に外す。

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

# 走行ごとの QC 一覧 — `phase_c_day_qc.py`

取得日 1 日ぶんの `run.json` を、手順書 §4 の QC 観点で 1 行にまとめる。

```bash
python3 phase_c_day_qc.py 0721
```

P2 の採否、`config_fingerprint` の一致、δ 検算、`regress_gap` の帯内外、pose 間隔、群ごとの平均と SE を出す。
**棄却された走行は、落ちた区間とゲートを実測値つきで並べる**（例: `sf_102: lat_off_med_m=-1.947`）。

# 横位置と x̂ の日別相関 — `phase_c_lat_corr_by_day.py`

Phase C 実施記録 §4.2 の「区間 × 日の r(x̂, lat_med)」表を再現し、乾いた走行だけで引き直す（C-ex §13）。
`runs_{sw,ne}53_{pa,pb}/` の passes.csv だけを読み、区間ごとに `found == True` の全通過を使う（P2 の採否は見ない）。

```bash
python3 phase_c_lat_corr_by_day.py                                   # 現行 δ
python3 phase_c_lat_corr_by_day.py --runs-suffix .bak-delta-endpoint  # 元の §4.2 の表を再現
```

雨中（07-28 の 15〜17 時、NE 3 本 + SW 3 本）を除いた日別 r、プール勾配、日固定効果つき勾配、07-28 の 1 本ごとの内訳を出す。

---

# 別区間で横位置勾配が出るか — `phase_c_lat_slope_by_section.py`

`sf_101` の横位置依存（+0.116 %/m、C-ex §12.1）が区間固有か NE 側全体かを見る（C-ex §16）。
NE ルート上には Stage A 基準を満たす別区間が無いので、`extract_sf_measurement_sections.py` を緩めた基準
（min_length 30 / min_clearance 5 / min_radius 250 / max_grade 0.02 / min_speed_limit 20）で切った候補から
自車線で通過できる 9 区間と `sf_101` を `phase_c_latscan_sections_ne.yaml` にまとめ、Stage 1 だけを 34 本に回し直す。

```bash
# Stage 1 の再抽出（1 本 4 s。本番 runs_ne53_{pa,pb}/ は触らない。bag は runs_ne53_*/ の meta.json の path）
python3 sf_extract_run.py --bag <2 段目 bag> --sections phase_c_latscan_sections_ne.yaml     --map <lanelet2_map.osm> --run-id <run_id> -o runs_ne53_latscan_{pa|pb} --no-ticks --no-sha256
python3 phase_c_lat_slope_by_section.py --json phase_c_lat_slope_by_section_ne_20260917.json     --fig ../docs/localization/figures/phase_c_ex_fig4_lat_slope_by_section.png
```

出すのは 5 表: A 区間ごとの勾配（プール / 日固定効果つき、日抜き、高レバレッジ抜き）、B 走行レベルの混同の検査
（他区間の x̂ を `sf_101` の横位置で説明できるか）、C 日別 r、D 雨中 − 乾き の区間ごとの差、
E 区間ごとの日効果（07-23 比）を SW 2 区間と並べる。**走査用の区間は測定区間ではない**（判定・ベースラインには使わない）。

---

# 07-21 と 07-23 の再比較（$N_{base}$ と `151355` の判断材料）— `phase_c_nbase_recheck.py`

δ 補正式の修正（C-ex §10）と横位置補正列（C-ex §12）を当てた値で、07-21 を 07-23 に合流させて $N_{base}$ を上げてよいか、
`0721_151355` を判定群に残してよいかの材料を出す（C-ex §15）。`runs_{sw,ne}53_{pa,pb}/*.run.json`（P2 合格のみ）と
気温補正のための気象庁 CSV（`phase_c_weather_join.py` と同じ）を読む。**ベースライン json は書かない**（合流は数値の試算だけ）。

```bash
python3 phase_c_nbase_recheck.py [--csv ~/Downloads/data.csv] [--wet-policy default|strict]
```

出すのは 3 表: A 07-21 対 07-23 の日平均差（列 × `151355` 込み/除く × 生値/30 ℃ 補正、日内分散の F）、
B 合流の試算（$N_{base}$ 7 → 15 にしたときの x̂_base / s_base / c(N) / プール σ̂ / 完了条件）、
C 日内 leave-one-out z（各走行を同日の他の走行で測り |z| ≥ 2 を列挙）。

---

## B8b（`max_lat_offset_m`）は 2.5 m — 2026-09-17 の変更と、B8 を締めない理由

Phase C 実施記録 §13。`sf_measurement_sections_{sw,ne}_a4_53_a9_53.yaml` の `meta.aggregation.max_lat_offset_m` を **1.75 → 2.5 m** にした。
SW `sf_102` を −1.80〜−2.33 m の**一定オフセット**で通った 4 本（レンジ 0.5〜1.2 m、wz ≤ 0.016）が B8b で落ちていたが、隣車線の中心（約 3.5 m）とは区別でき、
`sf_102` の x̂ に横位置依存は無い（日内勾配 −0.008 ± 0.015 %/m）。B8b は精度ではなく同一性のゲート（並行車線の扱い §6.1）なので、区間ポリラインが車線中心にある前提で 2.5 m まで広げてよい。

- **x̂ は動かない**が、閾値は fingerprint の材料なので digest が動く。Stage 2 を 70 本回し直し、`baseline_{sw,ne}.json` を同じ 07-23 の 7 本から再生成した（$\hat{x}_{base}$ 不変）。旧は `runs_*.bak-pre-b8b25/`、`baseline_*.json.bak-pre-b8b25`。
- **`max_lat_offset_m` は `GATE_KEYS`**（`sfagg/sections.py`）。それまでどちらにも入っておらず、Stage 1 との突合で fatal になっていた。Stage 1 の passes.csv はこの値に依らない。
- **B8（`max_lat_range_m` 3.0 m）は締めない。** 斜めの直進や緩やかな横移動は x̂ = D_arc / D_wheel を汚さない（分子も分母も同じ経路を測る）。回避走行の害はヨーレート（B7）、減速（v_min / dv/D / δ 補正量）に出る。加えて 1.75 m 以下にするとベースライン 07-23 の走行（`sf_044` レンジ 1.94 m）が落ちる。

---

# 日内 σ_run の見直しと必要 N の再試算 — `phase_c_within_day_sigma.py`

Phase C 実施記録 §10.3-7 → §12。計画 §0.6 の「日内 σ_run ≈ 0.040%、必要 N 40 / 49」を、5 日（07-21 / 23 / 27 / 28 / 30）・δ 修正後の値で引き直す。
入力は `phase_c_nbase_recheck.py` と同じ（`runs_{sw,ne}53_{pa,pb}/*.run.json` の P2 合格 + passes.csv の走行中央時刻 + 気象庁 CSV）。
**ベースライン json も run.json も書かない。** $N_{base}$ は 7 が現行で、他の $N_{base}$ は計画 §0.6 と同じ感度の試算。

```bash
python3 phase_c_within_day_sigma.py [--csv ~/Downloads/data.csv] [--wet-policy default|strict] [--json phase_c_within_day_sigma_YYYYMMDD.json]
```

群 × 列（SW: `x_hat_run` / NE: `x_hat_run`, `x_hat_run_latcorr`）× 部分集合（全走行 = `sf_sigma_run.py` の土俵 / 乾のみ = 計画 §2.4 の既定）ごとに 4 表:
A 日ごとの n / x̄ / 日内 sd（90% CI）と 07-23 との分散比 F、
B 日内 σ_w（一元配置の残差。5 日 / 判定 4 日、90% CI）、Bartlett の等分散検定、判定 4 日を 1 群にした sd（日効果込み）、
C 必要 N（$N_{base}$ 7 / 10 / 14 / 21 × σ̂ の候補 {旧前提, σ_w, σ_w の CI 上限, 最悪日 sd}。**プール CI / 非プール CI（点推定）** を併記。計画 §0.6 の 40 / 49 は非プール、Phase B §7 の 36 / 45 はプール）、
D 1 日に N 本取れたとき通るために要る σ̂_run（点推定の上限 c(N)、CI の上限 σ_pass(N) = c(N)/f_up、実測 σ_w との比、$N_{base}$→∞ の上限）と、各取得日をその物差しに当てた合否。

---

# NDT 診断値の横位置層別 — `phase_c_ndt_lat_stratify.py`

NE `sf_101` の x̂ が横位置に依存する（C-ex §5）のが NDT の収束品質の変化によるものかを、2 段目 bag の `/diagnostics` で確かめる（C-ex §14）。
`runs_ne53_{pa,pb}/` の meta.json から 2 段目 bag を開き、`ndt_scan_matcher: scan_matching_status` のうち区間 [t_entry, t_exit] のサンプルを取る（1 本 0.5 s）。

```bash
python3 phase_c_ndt_lat_stratify.py [--no-fig] [--csv OUT.csv]
```

run ごとの TP / NVTL / 反復回数 / initial_to_result 距離 / 振動数 / 実行時間と trace の NDT 補正量、横位置 3 層の平均 ± SE、
横位置への回帰と x̂ との偏相関、雨中と乾きの比較を出し、`phase_c_ndt_lat_ne_<日付>.csv` と `docs/localization/figures/phase_c_ex_fig3_ndt_vs_lat.png` を書く。
`rosbag2_py` と `diagnostic_msgs`（ROS 2 環境）が要る。

---

## 路面ウェットの判定 — `phase_c_weather_join.py --wet-policy`

Phase C §2.4。降雨中だけでなく、前日などの降雨で路面が濡れている可能性が高い走行も外す。

| 判定 | 条件 | `default` | `strict` |
|---|---|---|---|
| 雨中 | 走行時刻を含む 1 時間に降水 | 除外 | 除外 |
| ウェット | 最終降雨（≥ 0.5 mm/h）から 6 時間未満 | 除外 | 除外 |
| 要注意 | 48 h 積算 ≥ 15 mm かつ最終降雨から 24 時間未満 | **使う** | 除外 |
| 乾 | 上記以外 | 使う | 使う |

既定は `default`。`strict` にすると 07-27 の 12 本（07-26 の 18 mm から 14〜18 h）が落ち、
**SW の乾いた走行が 2 日だけになって気温と日効果が完全に交絡する**（気温係数が +0.093 → +0.226 %/10℃ に跳ねる artifact）。
07-27 は気温補正後で 07-23 比 +0.017%（SW）/ −0.001%（NE）と**下振れしていない**ので、路面は乾いていたと読むのが自然。
**NE 側の結論（日効果なし）は方針によらず変わらない。**
