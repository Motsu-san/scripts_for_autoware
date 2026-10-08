# analyze_speed_scale_place_dependency

`autoware_speed_scale_estimator` の推定車速スケールファクタ (SF) が**地図上の場所によって系統的に変動する**という観測を、XY 地図上で可視化し、走行間再現性で定量化するツール。

実走で「同一車両・別時期の走行でも、同じ場所なら同程度の推定値になる」という結果が出ており、仮説は点群地図の局所スケール歪み (ε_map)。ただしこの観測は**誤差が場所の関数であることしか示さず**、タイヤ温度ドリフト・勾配スリップ・速度依存・NDT pitch バイアスといった対立仮説を棄却しない。

そこで本ツールは絵を描くだけでなく、次の 4 つをデータから決める。

| # | 問い | 出す答え |
|---|------|---------|
| 1 | 場所固定性は実在するか | ノイズ床 B と場所効果 C を分離した **ICC** と、巡回シフト置換検定の **p 値** |
| 2 | 交絡因子で説明できるか | v_wheel / 縦加速度 / pitch / 経過時間 / 曲率 / NDT 縦補正 で回帰した後の **残差 ICC** |
| 3 | 場所効果の空間相関長は | 走行間クロス共分散から求める **L_corr** |
| 4 | そもそもノード実装のアーティファクトでは | **ratio_node と ratio_matched の比較** |

背景と結論は [`docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md`](../docs/localization/report/investigations/speed_scale_estimator_realtime_sf_feasibility.md) を参照。本ツールは同ドキュメント §9 のアクション 1・3、および §2.3 の未決問題に対応する。


SF を固定区間で継続的に測り、基準との差を判定して書き換えを提案する追跡パイプラインは [`../track_speed_scale_factor/`](../track_speed_scale_factor/README.md) に分けた（2026-10-07）。本ツールの `sf_map.csv` はその区間採点（Stage B 旧・セル採点）の入力にもなる。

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
