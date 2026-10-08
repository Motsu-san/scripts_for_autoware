# 推定車速 SF のリアルタイム位置推定利用に関する検討

## 概要

`autoware_speed_scale_estimator` の実走確認において、**地図上の場所によって推定 SF が系統的に変動し、その変動が別時期の走行でも再現する**という観測が得られた。仮説は「点群地図がわずかに歪んでおり、区間ごとに地図上の走行距離が車輪速の走行距離と食い違う」というもの。

本ドキュメントは、この仮説が正しいと仮定したうえで **推定 SF をリアルタイムに位置推定へフィードバックすることに効果があるか** を検討した結果をまとめる。

| 項目 | 判定 |
|------|------|
| リアルタイム SF フィードバックの効果 | ❌ **ほぼ無い**（効く場面と観測できる場面が排反、かつ効果量が EKF 想定ノイズ以下） |
| 「地図座標系と整合する SF が正しい」という理屈 | ⭕ 概念としては成立。ただし**位置インデックスで持つ場合に限る** |
| 場所依存補正の正しい置き場所 | ✅ `environment_adaptor` の per-area `longitudinal_scale_factor` |
| 地図歪み仮説そのもの | ⚠️ **未確定**。同等の再現性を出す代替仮説が複数残っている |
| 現状の KF チューニング | ⚠️ `process_noise_covariance` が「追従器」の値。期待（±0.1% 収束）と不整合 |

---

## 1. 背景と観測事実

### 観測

- 地図上の特定の直線区間で SF をファインチューニングした
- 他区間でも ±0.1% 程度に収束することを期待したが、その範囲を超えた
- **同一車両・別時期の走行データで比較したところ、同じ走行場所では同程度の推定値になる**

### 対象パッケージ

| 種別 | 内容 |
|------|------|
| パッケージ | `autoware_speed_scale_estimator`（`src/universe/autoware_universe/sensing/`） |
| 適用先 | `autoware_vehicle_velocity_converter`（`src/core/autoware_core/sensing/`） の `speed_scale_factor` |
| 観測モデル | $z = v_{pose} = x \cdot v_{wheel}$（$v_{pose}$ は NDT pose 差分の車体前後軸射影） |
| 主要パラメータ | `update_interval: 0.3`、`process_noise_covariance: 1.0e-6`、`measurement_noise_covariance: 20.0`、`min_speed: 6.0`、`max_speed: 17.0` |

### 問い

> 地図歪みが真因であったとして、推定 SF をリアルタイムに位置推定に用いることは効果があるか。

---

## 2. 結論

**効果はほぼ無い。** 理由は 3 つで、いずれも定量的に示せる。

### 2.1 効果量が EKF の想定ノイズより 1 桁小さい

`src/core/autoware_core/sensing/autoware_vehicle_velocity_converter/config/vehicle_velocity_converter.param.yaml` の `velocity_stddev_xx: 0.2` [m/s] は、EKF に入力される twist の縦速度不確かさである。16 m/s 走行時：

$$\frac{0.2}{16} = 1.25\ \%\ (1\sigma)$$

今回問題にしている場所依存差は 0.1〜0.3% オーダーであり、**EKF が既にモデル化しているノイズの 1/10〜1/4 σ の内側**に収まる。ここを補正しても事後分布はほとんど変化しない。

### 2.2 NDT 健全時のデッドレコニング地平線が短すぎる

NDT が正常に動作している間、DR が担うのは NDT 周期（10 Hz → 0.1 s）の区間のみ。

| SF 誤差 | 0.1 s / 16 m/s（= 1.6 m）での位置誤差 |
|---------|--------------------------------------|
| 0.1% | 1.6 mm |
| 0.5% | 8 mm |
| 1.0% | 16 mm |

`ndt_scan_matcher` の `output_pose_covariance[0] = 0.0225`（σ = 0.15 m）に対して完全に埋没する。

### 2.3 効く場面では、その場所の SF が観測できない

スケール誤差が実害になるのは NDT が長時間使えない区間である。

| DR 継続時間 | 距離（16 m/s） | 0.1% | 0.5% |
|-------------|----------------|------|------|
| 10 s | 160 m | 16 cm | 80 cm |
| 50 s | 800 m | 80 cm | **4.0 m** |

800 m は [臨海副都心トンネル調査](odaiba_tunnel_6m_longitudinal_error.md) の直線部と同じスケールで、実際にそこでは 6 m（0.75%）のズレが観測されている。**この領域では SF 誤差は確実に効く。**

ところが `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator.cpp:242-307` の設計は、まさにその区間で更新を停止する。

- NDT 安定性ゲート（`max_ndt_longitudinal_correction`）
- degenerate 環境ゲート（`allowed_environment_ids`）
- そもそも信頼できる $v_{pose}$ が得られない

つまり **ブラックアウト中に使われる SF は「別の場所で推定した値のホールド」**である。

| $\varepsilon_{map}$ の空間特性 | 外挿の妥当性 |
|------------------------------|-------------|
| 長波長（SLAM 軌跡の累積ドリフト、km スケール） | そこそこ当たる |
| 継ぎ目状・パッチ状（マッピングセッション境界、GNSS 不良区間） | **ルート平均を使うより悪化する** |

どちらになるかは $\varepsilon_{map}$ の空間自己相関長で決まり、現状データからは判断できない。**効果の符号すら確定していない。**

---

## 3. 概念整理：推定 SF が吸収している量

推定値は以下の積として観測される。推定器はこれらを分離できない。

$$SF_{est}(s) = SF_{vehicle}(t) \times \bigl(1 + \varepsilon_{map}(s)\bigr) \times \bigl(1 + \varepsilon_{other}(s, t)\bigr)$$

| 項 | 性質 | 本来の扱い |
|----|------|-----------|
| $SF_{vehicle}$ | 車両物性（タイヤ半径・摩耗・空気圧・温度）。時間の緩やかな関数 | グローバルなキャリブレーション値 |
| $\varepsilon_{map}$ | 地図の局所スケール歪み。**位置の関数** | 位置インデックスの補正、または地図修正 |
| $\varepsilon_{other}$ | スリップ・勾配・速度依存など | 除去 or モデル化 |

「EKF の出力座標系は（歪んだ）地図なのだから、地図座標系と整合する SF が正しい」という主張自体は成立する。**しかしそれは $\varepsilon_{map}(s)$ が位置の関数である以上、位置で引ける形で持たなければ意味がない。** グローバルなスカラを時間変動させる実装は、位置インデックスを「現在時刻の直近履歴」で代用しているに過ぎず、2.3 の通りブラックアウト区間では代用が破綻する。

---

## 4. 既存調査による裏付け

[臨海副都心トンネル調査](odaiba_tunnel_6m_longitudinal_error.md) で、既に決定的な実験結果が得られている。

| 操作 | 結果 |
|------|------|
| 出口残差に相当する分だけ SF を補正 | 縦誤差がほぼ 0 に |
| 複数回の再現性 | ばらつき 2 cm 以下 |
| **補正後 SF を地上区間に適用** | **悪化する** |

最後の行が本検討に対する直接の反証データである。**局所最適な SF を別区間へ持ち込むと性能が劣化することが実測で確認されている。** リアルタイム適応は、まさにこの「ある区間の SF を別区間へ持ち込む」動作を自動で行うものであり、同じ劣化を招く。

同調査の当面の対策も「トンネル DR 区間のみ SF 補正を適用、地上用 SF はグローバルには変更しない」という**区間別・静的**な方針であり、本検討の結論と一致する。

---

## 5. 場所依存補正の正しい置き場所

`autoware_environment_adaptor` が既にその器を持っている。

- lanelet2 の `degenerate_area` ポリゴンに `longitudinal_scale_factor` 属性を付与し、twist の `linear.x` をエリア別にスケールする（`src/universe/autoware_universe/localization/autoware_environment_adaptor/doc/degenerate_area_setup.md` に `v='1.0075'` の例あり — トンネル調査の δ ≈ 0.75% と一致）
- README も *"environments where localization accuracy or wheel-speed reliability changes predictably by location"* と明記しており、今回の状況そのもの

| 比較軸 | リアルタイム SF | per-area `longitudinal_scale_factor` |
|--------|----------------|--------------------------------------|
| 索引 | 時刻（直近履歴） | **位置** |
| ブラックアウト区間での値 | 進入直前の別区間の値 | **その区間の正しい値** |
| 決定性・再現性 | 走行履歴依存 | 決定論的 |
| レビュー可能性 | 不可 | 地図差分としてレビュー可 |
| 車両 SF との分離 | 不可（混入） | 分離される |

---

## 6. リアルタイム適用の副作用

1. **診断価値の喪失** — SF はタイヤ空気圧低下・摩耗の観測量でもある。地図歪みが混入すると、徐々に抜けるタイヤと歪んだ区間の走行を区別できなくなる。
2. **キャリブレーション値の非可搬性** — `vehicle_velocity_converter` に書き戻す値がルート依存になり、別ルート・別地図に持って行けない。
3. **二重補正** — `environment_adaptor` を併用すると 2 つの補正が干渉する。トンネル対策として後者は既に採用方針にあるため、現実的なリスク。
4. **ループの閉塞** — SF → EKF 予測 → NDT 初期値 → `initial_to_result_relative_pose` → ゲート判定 → 採択サンプル分布、という弱いフィードバック経路が生じる。現状の 0.15 m ゲートでは影響は小さいが、オープンループ評価ではこの経路を検証できていない。
5. **EKF のノイズモデルとの不整合** — EKF は twist 誤差を固定共分散の零平均ノイズとして扱う。時間変動する SF は緩やかなバイアスであり、このモデルに合わない。

なお、`vehicle_velocity_converter` の出力は gyro_odometer → EKF 専用で、制御系は生の `/vehicle/status/velocity_status` を参照する。したがって **SF を弄っても計画・制御に報告される物理速度は汚染されない。** この点だけはリスクではない。

---

## 7. 地図歪み仮説は未確定である

**「別時期の走行でも同じ場所なら同程度」は、誤差が場所の関数であることしか示さない。地図歪みの証拠にはならない。** 同じ「場所固定」の見え方をする代替仮説が複数残っている。

| 代替仮説 | 想定オーダー | 判別方法 |
|----------|-------------|----------|
| **タイヤ温度・空気圧の時間ドリフト** — 固定ルートを同じ車庫から同様に走ると「時刻」と「場所」が相関するため、地図歪みと区別がつかない | 冷間→温間で 0.2〜0.5% | **逆走 / 温間スタート / 途中長時間停車**。SF-対-位置の曲線がずれたら地図ではない |
| **勾配依存のスリップ率** — 駆動トルク ∝ 勾配で車輪速が上振れ、降坂・制動で逆。[勾配レビュー](speed_scale_estimator_road_gradient_review.md) でも「加減速ゲート自体が無い」と指摘済み | 0.1〜0.5% | pitch・縦加速度・アクセル開度で回帰 |
| **速度依存** — タイヤの遠心成長、車輪速センサのスケール非線形 | 0.1〜0.3% | `v_wheel` で回帰。区間ごとの巡航速度差を確認 |
| **NDT の pitch バイアス / 地図の高さ** — $\Delta\mathbf{p}$ は 3 成分すべて使うので路面沿い速度になるが、pitch が偏れば場所固定の誤差になる | 5% 勾配で 0.12% | 勾配区間を除外して再集計 |
| **緩曲線の交絡** — `max_angular_velocity: 0.0105` rad/s は 16 m/s で R ≈ 1500 m を通す | 車両 IF 依存 | steering angle で回帰 |
| 地図歪み | ? | 下記の決定的検証 |

### 決定的な切り分け

**RTK-GNSS 軌跡と地図座標系（NDT）軌跡の累積距離を同一区間で比較する。** 車輪を一切経由せずに $\varepsilon_{map}$ を直接測れるため、1 回の走行で決着する。GNSS ドップラー速度（`fix_velocity`）が取れていれば、車輪も NDT も介さない絶対速度が得られるのでさらに強い。

トンネル調査で「POSLV なしでは切り分け不能」とされた点は、地上区間であれば RTK-GNSS で代替できる。

---

## 8. 現状の KF チューニングの分析

`process_noise_covariance` $Q = 10^{-6}$、`measurement_noise_covariance` $R = 20$、`update_interval` $\Delta t = 0.3$ s、$H = v_{wheel} \approx 16$。$H^2 P^- \ll R$ が成立するので定常解は：

$$P^- \approx \frac{\sqrt{QR}}{H}, \qquad KH \approx H\sqrt{Q/R}, \qquad \tau \approx \frac{\Delta t}{H\sqrt{Q/R}}$$

| $Q$ | 定常 $\sigma_{ss}$ | 時定数 $\tau$（採択サンプル換算） | 性格 |
|-----|-------------------|--------------------------------|------|
| $10^{-6}$（現状） | **1.7%** | **84 s** ≒ 実走で数分・数 km | 局所追従器 |
| $10^{-10}$ | 0.17% | 2.3 h | 長期キャリブレータ |

$Q = 10^{-6}$ / 0.3 s は「SF が 0.3 秒で 0.1% ランダムウォークする」という意味であり、タイヤ物性としては非物理的（実際は 0.1% / 時間オーダー）。

> **つまり現状のフィルタは、km スケールの場所依存変動を「追従するように」チューニングされている。観測結果は仕様通りの挙動であり、「±0.1% に収束するはず」という期待のほうが現在の $Q$ と整合していない。**

車両特性としての SF を得たいなら $Q \approx 10^{-10}$ にすれば $\sigma_{ss} \approx 0.17\%$、$\tau \approx 2.3$ h となり、場所依存分は積分で均される。安価に試せるので最初に確認すべき。

---

## 9. 推奨アクションプラン

| # | 内容 | 目的 |
|---|------|------|
| 1 | SF（および生の観測比 $v_{pose}/v_{wheel}$）を**地図上の弧長**でプロットし、2 走行を重ね書き | 場所固定性の定量化 |
| 2 | **逆走 or 温間スタート**で再走し、同じ曲線が出るか確認 | タイヤ温度・時間ドリフト仮説の棄却 |
| 3 | 残差を pitch・縦加速度・`v_wheel`・steering・`environment_id` で回帰 | スリップ／速度依存／曲線の寄与分離 |
| 4 | **RTK-GNSS 軌跡 対 地図軌跡**の累積距離比較 | $\varepsilon_{map}$ の直接測定 |
| 5 | $\varepsilon_{map}$ が実在し実害があるなら → **地図を修正**、または `environment_adaptor` の per-area `longitudinal_scale_factor` に落とす | 位置インデックスでの静的補正 |
| 6 | 本推定器は**モニタ／キャリブレータ**の位置づけを維持し、$Q$ を下げてグローバル SF を出す | タイヤ診断価値の保全 |

### それでもリアルタイム適応を試す場合の必須条件

1. キャリブレーション値の **±1% 以内にハードクリップ**（悪い区間で暴走させない）
2. ゲート不成立時はホールド（現状実装通り。`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/node.cpp:101-104` で更新成功時のみ publish）
3. 出力は EKF 入力に限定（現状の配線で既に満たされている）

ただし優先度は 1〜5 より明確に低い。

---

## 10. 検証用 rosbag 記録トピック

再生時に記録する。**入力を録っておけばオフラインで何度でも再計算できる**（$Q$ を振った再計算も可能）ため、入力を主、出力を照合用とする。すべて軽量メッセージで、点群・画像は不要。

### 必須

| トピック | 型 | 用途 |
|----------|----|----- |
| `/localization/pose_estimator/pose` | `geometry_msgs/PoseStamped` | 横軸（弧長）の生成元、$v_{pose}$ 再計算、pitch |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/VelocityReport` | $v_{wheel}$ |
| `/sensing/imu/imu_data` | `sensor_msgs/Imu` | 角速度ゲート再現、縦加速度 |
| `/localization/pose_estimator/initial_to_result_relative_pose` | `geometry_msgs/PoseStamped` | NDT 補正。**ゲートは絶対値なので「小さいが常に片側に偏った補正」は通過する**。地図局所ずれはこの符号バイアスに出る |
| `/localization/environment_adaptor/debug/environment_id` | `autoware_internal_debug_msgs/Int32Stamped` | degenerate ゲート再現 |
| `/sensing/speed_scale_estimator/scale_factor` | `autoware_internal_debug_msgs/Float32Stamped` | ノード出力 SF（照合用） |
| `/sensing/speed_scale_estimator/debug_info` | `autoware_internal_debug_msgs/StringStamped` | 0.3 s 毎に必ず出る。更新成功時は $v_{pose}$/$v_{wheel}$/σ/K/NDT 補正/env_id、失敗時は**棄却理由**（`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator_processor.cpp:158-182`）。区間別の採択率算出に必須 |
| `/tf`, `/tf_static`, `/clock` | — | 再生・再処理用 |

### 交絡要因の切り分け用

| トピック | 型 | 潰せる仮説 |
|----------|----|----------|
| `/localization/kinematic_state` | `nav_msgs/Odometry` | 共通の弧長軸、EKF 平滑後 vx |
| `/localization/acceleration` | `geometry_msgs/AccelWithCovarianceStamped` | 勾配依存スリップ |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/SteeringReport` | 緩曲線の交絡 |
| `/vehicle/status/actuation_status` | 車両 IF 依存 | アクセル／ブレーキ開度＝トルク直接指標 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 不良区間のマスク |

### 後続ステップ（RTK-GNSS 検証）用

同じ bag に入れておけば追加走行が不要になる。

- `/sensing/gnss/pose_with_covariance` — `geometry_msgs/PoseWithCovarianceStamped`
- `/sensing/gnss/fix_velocity` — 車輪も NDT も介さない絶対速度
- RTK fix status（`NavSatFix` / 車両 IF 固有の GNSS status）

### コマンド

```bash
ros2 bag record -o ssf_run1 \
  /localization/pose_estimator/pose \
  /localization/pose_estimator/initial_to_result_relative_pose \
  /localization/kinematic_state \
  /localization/acceleration \
  /localization/environment_adaptor/debug/environment_id \
  /localization/environment_adaptor/debug/longitudinal_scale_factor \
  /vehicle/status/velocity_status \
  /vehicle/status/steering_status \
  /vehicle/status/actuation_status \
  /sensing/imu/imu_data \
  /sensing/gnss/pose_with_covariance \
  /sensing/gnss/fix_velocity \
  /sensing/speed_scale_estimator/scale_factor \
  /sensing/speed_scale_estimator/debug_info \
  /diagnostics /tf /tf_static /clock
```

走行前に `ros2 topic list | grep -E "speed_scale|environment_adaptor|gnss"` で実在を確認する。

---

## 11. 解析時の注意

### `enable_degenerate_environment_check` の状態を先に固定する

`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/config/speed_scale_estimator.yaml:19` は `true` だが、README は「デフォルト無効」と記載しており記述が食い違っている。`true` かつ `environment_id` が来ていないと**推定は一度も更新されない**。2 走行で条件を揃えるため明示的に確認・固定すること。

### header stamp で join する

`scale_factor` / `debug_info` の stamp は `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/node.cpp:98` の通りタイマ時刻（`get_clock()->now()`）であり、実際に使った pose の stamp ではない。最大 0.3 s（16 m/s で約 5 m）ずれる。km スケールのプロットには無害だが、精密にやるなら pose 側 stamp で再計算する。bag の受信時刻ではなく header stamp で結合すれば、記録時の `use_sim_time` の有無は問題にならない。

### フィルタ後 SF ではなく生の比をプロットする

8 節の通り現状のフィルタは $\tau \approx 84$ s（採択サンプル換算、実走で数 km）の時定数を持つ。**場所依存性をこの SF で見ると空間解像度が時定数で潰れる。** $v_{pose}/v_{wheel}$ を弧長でビン分けし、平均と標準誤差を出すのが正しい見方で、これなら $Q$ に依存しない結論が得られる。

### 2 走行の弧長軸を揃える

各走行の累積距離を独立に積むと、開始位置のずれ・停車・車線選択で軸がずれる。1 走行目の軌跡を間引いたポリラインを基準線とし、両走行の位置を最近傍投影して弧長を定義する。これで初めて「重ね書き」が意味を持つ。

---

## 関連ドキュメント

- [臨海副都心トンネル走行における縦方向 6 m 位置ズレの調査まとめ](odaiba_tunnel_6m_longitudinal_error.md) — 区間別 SF 補正の実測と当面の対策
- [speed_scale_estimator における道路勾配の取り扱い調査まとめ](speed_scale_estimator_road_gradient_review.md) — $v_{pose}$ の射影化、勾配スリップの未対応
- [推定車速 SF の場所依存性：実走 2 本による測定結果](speed_scale_estimator_place_dependency_measurement.md) — **本ドキュメント §9 アクション 1 の実施結果**。窓を揃えると場所固定性は未解像になること、加減速アーティファクトが 0.64 % 1σ で支配的であること、`v_wheel` が 0.0102 m/s で量子化されていることを実測
- [`analyze_pose_velocity_bias.py`](../../tools/analyze_pose_velocity_bias.py) — 既存の解析スクリプト
- [`speed_scale_estimator_plotjuggler.xml`](../../tools/speed_scale_estimator_plotjuggler.xml) — PlotJuggler レイアウト
- `~/scripts_for_autoware/analyze_speed_scale_place_dependency/` — **本ドキュメント §9 のアクション 1・3 と §2.3 の未決問題（$L_{corr}$）を実施するツール**（本リポジトリ）。SF と生の観測比を XY 地図に描き、2 走行の一致度から ICC・巡回シフト置換検定・交絡因子回帰・空間相関長を出す。§11 の注意（生の比を使う／2 走行の軸を揃える／`enable_degenerate_environment_check` の状態確認）はすべて実装済み

### 追記：$v_{wheel}$ のサンプリング不整合（上記ツールの実装中に判明）

$v_{pose}$ は窓 $[t_{prev}, t_{curr}]$ の**平均**（≒ $v(t_{mid})$）だが、$v_{wheel}$ は $t_{curr}$ の**点サンプル**（= $v(t_{mid}+0.15)$）である（`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator.cpp:176-192`）。加減速中は

$$\frac{v_{pose}}{v_{wheel}} \approx 1 - \frac{a \cdot \Delta t}{2\, v_{wheel}}$$

$a = 0.5\ \mathrm{m/s^2}$、$v = 16\ \mathrm{m/s}$、$\Delta t = 0.3\ \mathrm{s}$ で **−0.47 %** ——本ドキュメントが問題にしている 0.1〜0.3 % より大きい。IMU のゲートは `angular_velocity.z` のみで加減速ゲートは無いため素通りする（[勾配レビュー](speed_scale_estimator_road_gradient_review.md) の「加減速ゲート自体が無い」指摘と同根）。

**固定ルートでは毎回同じ場所で加減速するので、この人工物は場所固定かつ日をまたいで再現し、地図歪み仮説と同じ見え方をする。** 7 節の代替仮説表に加えるべき項目であり、切り分けは $v_{wheel}$ を同じ窓で平均した比と比較するだけで済む（上記ツールが `ratio_node` / `ratio_matched` として並べて出す）。
