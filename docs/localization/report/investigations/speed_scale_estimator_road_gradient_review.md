# speed_scale_estimator における道路勾配の取り扱い調査まとめ

## 概要

`autoware_speed_scale_estimator` について、**入力される位置・速度そのもの**および**内部ロジック**に道路勾配（縦断勾配）の影響が考慮されているかを確認した。

調査時点の結論として、**明示的な勾配処理・勾配パラメータは一切存在しなかった**（パッケージ内に `pitch` / `slope` / `gradient` の語は皆無）。ただし勾配が最も効く箇所 —— 姿勢差分に鉛直成分を含めること —— は結果的に正しい実装になっていた。一方で勾配に絡む抜け穴が 2 点あり、**そのどちらも 3 節の案 A（車体前後軸への射影）の適用で解消した**。

| 項目 | 判定 | 影響度 |
|------|------|--------|
| 姿勢差分に鉛直成分を含めること | ✅ 勾配整合（意図せずとも正しい） | — |
| NDT 安定性チェックの z 成分 | ✅ 案 A 適用により不要と判明 | — |
| `dz` ノイズによる正バイアス | ✅ 案 A 適用により除去 | 適用前 0.014〜0.35% |
| ピッチレート（縦断曲線）ゲート | ⚠️ 無し | 無視可（〜1e-7） |
| 勾配路でのホイールスリップ | ⚠️ 無し（加減速ゲート自体が無い） | データ依存 |
| IMU 重力成分の混入 | ✅ 問題なし（加速度・姿勢を未使用） | — |

> **実装状況** — 案 A は `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp` の `calc_pose_velocity()` に適用済み。$v_{pose}$ の定義は $\|\Delta\mathbf{p}\|/\Delta t$ から $\Delta\mathbf{p}\cdot\hat{\mathbf{u}}/\Delta t$ に変わっている。以下 1〜2 節は変更前の状態を前提とした調査記録であり、現行実装の説明ではない。

---

## 調査対象

| 種別 | 内容 |
|------|------|
| パッケージ | `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator` |
| 入力 pose | `/localization/pose_estimator/pose`（NDT、map フレームの 3D pose） |
| 入力 velocity | `/vehicle/status/velocity_status`（車両生の `VelocityReport`） |
| 入力 IMU | `/sensing/imu/imu_data` |
| 主要パラメータ | `update_interval: 0.3`、`min_speed: 6.0`、`max_speed: 17.0`、`max_angular_velocity: 0.0105`、`measurement_noise_covariance: 20.0` |

---

## 1. 勾配が実質的に考慮されている箇所：3D ノルム

`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp:37-41` が `dz` を含めた 3D 距離を使っている。

```cpp
const double dz = pose_b.pose.position.z - pose_a.pose.position.z;
return std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
```

これは偶然ではなく必然的に正しい選択である。理由：

- 入力の `longitudinal_velocity` は車輪回転由来なので、物理的に **路面に沿った** 移動速度である。
- 推定スケールの適用先 `src/core/autoware_core/sensing/autoware_vehicle_velocity_converter/src/vehicle_velocity_converter.cpp:33` は `twist.linear.x = longitudinal_velocity * speed_scale_factor` であり、これは base_link 縦軸方向 = 傾いた路面に沿った速度という定義である。
- その定義は下流の EKF 実装にも現れている。`src/core/autoware_core/localization/autoware_ekf_localizer/src/ekf_module.cpp:239-243` が `vx` を「傾いた base_link 軸方向の速度」とみなして `cos(pitch)` で水平面に射影し、`src/core/autoware_core/localization/autoware_ekf_localizer/src/ekf_module.cpp:379` が `delta_z = vx * dt * sin(-pitch)` で z を補正している。

つまり 3D ノルムを使うことで観測 $z = v_{pose}$ と状態の定義が一致する。

**もし `dz` を落として 2D ノルムにしていた場合**、スケールは推定走行区間の平均 $\cos(\text{勾配})$ を吸収してしまい、以下の過小推定が生じる（しかも推定ルート依存で再現性が無い）。

| 勾配 | ピッチ角 | 2D 化した場合のスケール過小推定 |
|------|----------|------------------------------|
| 5% | 2.86° | 約 0.12% |
| 10% | 5.71° | 約 0.50% |

現実装は 3D なのでこの誤差は無い。

### 補足：下流 EKF の勾配補正設定

本パッケージの問題ではないが、下流の挙動として設定が分かれている点に注意。

| 設定ファイル | `enable_slope_velocity_correction` |
|--------------|-----------------------------------|
| `src/launcher/autoware_launch/autoware_launch/config/localization/ekf_localizer.param.yaml:8` | `false` |
| `src/launcher/autoware_launch/tier4_universe_launch/tier4_localization_launch/config/standalone/ekf_localizer.param.yaml:8` | `true` |
| `src/core/autoware_core/localization/autoware_ekf_localizer/config/ekf_localizer.param.yaml:8`（デフォルト） | `false` |

`false` の場合、EKF は `vx` を水平速度として扱うため勾配路で水平移動距離を $1/\cos(\text{pitch})$ 倍だけ過大評価する。これは EKF 側の 3DoF 近似に起因するもので、speed_scale_estimator の推定値の正しさとは独立である。

---

## 2. 考慮されていない点

### (a) NDT 安定性チェックが z 成分を見ていない ← 実質的な抜け穴

`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator.cpp:265-267` と `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp:157-158` は `initial_to_result_relative_pose` の `position.x` / `position.y` しか評価していない。`position.z`（鉛直方向の NDT 補正量）は完全に無視されている。

```cpp
// utils.cpp:157-158
worst_longitudinal = std::max(worst_longitudinal, std::abs(ndt_correction.pose.position.x));
worst_lateral = std::max(worst_lateral, std::abs(ndt_correction.pose.position.y));
// position.z は集計されない
```

しかし $v_{pose}$ は `dz` を含んでいるため、鉛直方向に NDT が大きく引っ張られたサンプルは $v_{pose}$ を直接汚染する。**「$v_{pose}$ を汚す軸をゲートする」という本チェックの設計意図**（README の該当節が縦方向について明記している内容）に対して、z が漏れているのは論理的な非対称である。勾配変化点や高さ方向に特徴の乏しい環境で実際に発生し得る。

#### 案 A 適用により z ゲートは不要と判明

当初は `max_ndt_vertical_correction` の追加を最優先の対応としていたが、3 節の案 A を適用すると不要になる。理由は 2 つ。

1. **既存の縦方向ゲートが既に正しい軸を見ている。** `initial_to_result_relative_pose` は NDT 初期推測姿勢（＝予測 `base_link` 姿勢）のフレームで表現されるため、その x 軸は案 A が射影する $\hat{\mathbf{u}}$ と共通である。つまり `max_ndt_longitudinal_correction` は「$v_{pose}$ を汚す軸」を厳密にゲートしている。
2. **z 誤差が残す経路はゼロ平均項だけになる。** z 誤差が $v_{pose}$ に入る一次感度 $\hat{u}_z = -\sin(\text{pitch})$ はノルム方式と射影方式で同じで、平坦路では実質ゼロ。差は二次のバイアス項の有無だけであり（3 節の対比表を参照）、案 A がそれを除去する。残るのは $\sin(\text{pitch})$ で減衰したゼロ平均ノイズで、カルマンフィルタが平均化できる。

つまり、この非対称性の正体は「z が見られていないこと」ではなく「**ノルムが z ノイズを系統誤差に変換していたこと**」だった。ゲートを足すのではなく観測量を線形にするのが正しい修正である。

### (b) `dz` のノイズが $v_{pose}$ を常に正方向にバイアスさせる

`sqrt` は非負なので、進行方向に垂直な成分のノイズは距離を必ず膨らませる。

$$
E\left[\|\Delta \mathbf{p}\|\right] \approx d + \frac{\sigma_\perp^2}{2d}
$$

`ndt_scan_matcher` の `output_pose_covariance[14] = 0.0225`（$\sigma_z = 0.15$ m）、`update_interval = 0.3` s より $d \approx 1.8$〜5.1 m（`min_speed` 6 〜 `max_speed` 17 m/s）。連続 2 姿勢の z 誤差は相関するため実効差分ノイズを 0.05〜0.15 m とすると：

| 実効 $\sigma_{dz}$ | 速度 | $d$ | スケール正バイアス |
|-------------------|------|-----|-----------------|
| 0.05 m | 10 m/s | 3.0 m | 約 0.014% |
| 0.15 m | 10 m/s | 3.0 m | 約 0.125% |
| 0.15 m | 6 m/s | 1.8 m | 約 0.35%（最悪） |

`measurement_noise_covariance = 20.0` によりカルマンフィルタは強く平均化するが、**平均化で消えるのはランダム成分だけで、このバイアスは消えない**。平坦路では `dz` に信号は無くノイズだけなので、この分は純粋な損である。

ただし勾配路での 0.12〜0.5% 誤差（1 節の表）を避けるほうが優先なので、**3D を維持する判断が妥当**。なお同じ効果は横方向ノイズにもあり、勾配固有の問題ではない。

### (c) ピッチレート（縦断曲線）のゲートが無い

`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/speed_scale_estimator.cpp:208-215` は `angular_velocity.z` のみを見ており、`angular_velocity.y`（ピッチレート）は未チェック。$\omega_z$ の閾値が担っている「弦 vs 弧」の誤差抑制が、鉛直面内のカーブには効いていない。

ただし影響は無視できる：

- 一定勾配区間では 3D 空間で直線なので弦 = 弧で誤差ゼロ。
- 縦断曲線半径 $R = 2000$ m、$v = 16$ m/s ならピッチレート 0.008 rad/s。$\Delta t = 0.3$ s で $\varphi = 0.0024$ rad、弧/弦 $- 1 \approx \varphi^2/24 \approx 2.4 \times 10^{-7}$。

閾値追加の必要は無い。

同様に、$\omega_z$ を車体固定フレームで見ていること（鉛直軸まわりの真のヨーレートとは $\cos(\text{pitch})\cos(\text{roll})$ 倍だけ異なる）も、現実的な勾配・カントでは 0.5% 未満のずれであり、0.0105 rad/s の閾値に対して無意味な差である。

### (d) 勾配路でのホイールスリップに対するゲートが無い

加減速度に対する制約が一切ない（速度制約は $v_{pose}$ の絶対値のみ）。登坂中の駆動トルク・降坂中の制動は平坦路よりスリップ率が上がり、車輪速度が真の速度から系統的に乖離する。README は低速市街地の頻繁な加減速には言及しているが、勾配起因のスリップは扱われていない。実運用で問題になるかはデータ次第。

### (e) 問題にならない点

IMU の `linear_acceleration` と `orientation` は一切使っていない（`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp:64` が `angular_velocity.z` のみ取得）ため、**勾配に伴う重力成分の混入という典型的な落とし穴は踏んでいない**。カルマンフィルタ本体も勾配とは無関係なスカラーモデルである。

---

## 3. (b) `dz` ノイズ正バイアスへの対策検討

### 問題の本質

バイアスの原因は「**ノルムが非負 = 非線形**」であること。$\|\Delta \mathbf{p}\|$ は進行方向に垂直なノイズを符号によらず必ず加算方向に拾うため、$\sigma_\perp^2/(2d)$ の系統誤差が残り、カルマンフィルタの平均化では消えない。

したがって根本対策は「**ノイズに対して線形な観測量に変える**」こと。

z 誤差の入り方を両方式で分解すると、違いは二次項だけであることがはっきりする。

| 方式 | z 誤差の一次感度 | 二次のバイアス項 |
|------|----------------|----------------|
| ノルム $\|\Delta\mathbf{p}\|$ | $\hat{u}_z = -\sin(\text{pitch})$ | $\sigma_{dz}^2\cos^2(\text{pitch})/(2d)$ |
| 射影 $\Delta\mathbf{p}\cdot\hat{\mathbf{u}}$ | $\hat{u}_z = -\sin(\text{pitch})$（同じ） | **なし** |

一次感度は両者同じで、平坦路では $\sin(\text{pitch}) \approx 0$ なので実質ゼロ。つまり平坦路で z 誤差が $v_{pose}$ に効く経路は**二次のバイアス項だけ**であり、射影はそれを根本から除去する。これが 2 節 (a) の z ゲートが不要になる理由でもある。

### 検討した案の比較

| 案 | 内容 | 判定 |
|----|------|------|
| A | 進行方向（車体前後軸）への射影 | ✅ **推奨** |
| B | ベースライン $d$ を伸ばす（`update_interval` 増加） | ○ 案 A と併用可、単独では次善 |
| C | バイアスの解析的除去（$\sigma_\perp$ を引く） | ❌ 却下（$\sigma_\perp$ が得られない） |
| D | `dz` をピッチから再構成 | △ 案 A があれば不要 |
| E | `dz` を捨てて 2D 化 | ❌ 却下（勾配誤差が復活） |

### 案 A：進行方向（車体前後軸）への射影 ← 推奨

$$
v_{pose} = \frac{\Delta \mathbf{p} \cdot \hat{\mathbf{u}}}{\Delta t}, \quad \hat{\mathbf{u}} = \text{車体 x 軸（pose の quaternion から）}
$$

内積は $\Delta \mathbf{p}$ に対して線形なので、**ゼロ平均の位置ノイズはゼロ平均のまま**通り、バイアスが原理的に消える。

残る誤差は $\hat{\mathbf{u}}$ の向き誤差 $\varepsilon$ による $-d(1-\cos\varepsilon)$、相対で $\varepsilon^2/2$。NDT の姿勢共分散は roll/pitch/yaw すべて `0.000625`（$\sigma = 0.025$ rad ≒ 1.43°）。

| 方式 | 相対バイアス | $d$ 依存性 |
|------|------------|-----------|
| 現行（ノルム） | $\sigma_\perp^2/(2d^2)$ = 0.014〜**0.35%** | $1/d^2$ で悪化（低速で最悪） |
| 案 A（射影） | $\varepsilon^2/2$ = **0.031%** | なし |

最悪ケースで約 1 桁の改善。**低速側で悪化しない**点が重要で、`min_speed` を下げたい将来の要求と相性が良い。

#### 副次的なメリット

1. **観測モデルとの厳密な一致** — `longitudinal_velocity` は「車体前後軸方向の速度」なので、射影のほうが $z = x \cdot v_{wheel}$ の定義に正確に対応する。ノルムは横滑り角 $\beta$ がある場合 $\beta^2/2$ 分だけ過大になる。
2. **潜在バグの解消** — 現行の $v_{pose}$ は常に非負だが `v_wheel` は符号付き。後退走行時は $z > 0$, $H < 0$ となりスケールが負方向に引っ張られる。`min_speed: 6.0` のため通常運用では踏まないが、手動運転のデータ収集で 6 m/s（21.6 km/h）超の後退があれば発生する。射影なら符号が自然に一致し、`min_speed` ゲートが後退を正しく棄却する。

#### 実装（新規依存なし）

`src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp:30-42` の差し替え。quaternion → 車体 x 軸は 3 行の算術で済むため `tf2` / `autoware_utils_geometry` への依存追加は不要（現在どちらも依存に含まれていない）。

```cpp
namespace
{
// Body x-axis of a pose, expressed in the map frame.
std::array<double, 3> body_x_axis(const geometry_msgs::msg::Quaternion & q)
{
  return {
    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    2.0 * (q.x * q.y + q.w * q.z),
    2.0 * (q.x * q.z - q.w * q.y)};
}
}  // namespace

double calc_pose_velocity(const PoseStamped & pose_a, const PoseStamped & pose_b)
{
  const double dt = calc_time_diff(pose_a, pose_b);
  if (std::abs(dt) < std::numeric_limits<double>::epsilon()) {
    return 0.0;
  }

  // Project the displacement onto the body longitudinal axis rather than taking its norm. The norm
  // is non-negative, so pose noise perpendicular to the travel direction inflates it by
  // sigma_perp^2 / (2 d) irrespective of sign, which the Kalman filter cannot average away. The
  // projection is linear in the position error, so a zero-mean pose error stays zero-mean. It also
  // matches what VelocityReport measures (speed along the body x-axis) and keeps the sign.
  const auto axis_a = body_x_axis(pose_a.pose.orientation);
  const auto axis_b = body_x_axis(pose_b.pose.orientation);
  double ux = axis_a[0] + axis_b[0];
  double uy = axis_a[1] + axis_b[1];
  double uz = axis_a[2] + axis_b[2];
  const double u_norm = std::sqrt(ux * ux + uy * uy + uz * uz);
  if (u_norm < std::numeric_limits<double>::epsilon()) {
    return 0.0;  // degenerate: opposing headings
  }
  ux /= u_norm;
  uy /= u_norm;
  uz /= u_norm;

  const double dx = pose_b.pose.position.x - pose_a.pose.position.x;
  const double dy = pose_b.pose.position.y - pose_a.pose.position.y;
  const double dz = pose_b.pose.position.z - pose_a.pose.position.z;

  return (dx * ux + dy * uy + dz * uz) / dt;
}
```

$\hat{\mathbf{u}}$ は `pose_b` 単独でも十分（ヨーレートゲート 0.0105 rad/s × 0.3 s = 0.003 rad なので $\hat{\mathbf{u}}_a \approx \hat{\mathbf{u}}_b$、誤差 $4.5 \times 10^{-6}$）。ただし上記のように平均・正規化しておけば `max_angular_velocity` を将来緩めても持つ。

#### 理論的な残差

pose の姿勢はサスペンションのピッチ（加減速時のノーズダイブ等）を含むため、車体 x 軸は路面接線とわずかにずれる。車輪速度は路面に沿った速度なのでこの差 $\delta$ が誤差になるが、$\delta^2/2$（1° で 0.015%）の二次量で無視できる。

### 案 B：ベースライン $d$ を伸ばす（案 A と併用可）

相対バイアスは $\sigma_\perp^2/(2d^2)$ なので、`update_interval` を 0.3 → 1.0 s にすれば $d$ が 3.3 倍、バイアスは **1/11** になる。コード変更ゼロ。

- 弦 vs 弧は依然無視可（$\omega = 0.0105$, $\Delta t = 1.0$ → $\varphi = 0.0105$ → $4.6 \times 10^{-6}$）
- 代償：サンプル頻度低下、`max_pose_lag` / `sensor_buffer_duration` の再調整、直線条件を長く保つ必要があるため棄却率上昇

案 A を入れると $d$ 依存性が消えるので優先度は下がる。案 A なしで手早く緩和したい場合の選択肢。

「タイマは 0.3 s のまま、pose バッファから約 1 s 離れた姿勢差分を取る」変種も可能だが、ウィンドウが重複するとサンプル間相関が KF の独立仮定を破る（共分散が過信になる）ため、非重複でサブサンプルするのが無難。

### 案 C：バイアスの解析的除去 ← 却下

$v = \sqrt{\max(0,\ \|\Delta\mathbf{p}\|^2 - \sigma_\perp^2)}/\Delta t$ で理屈上は消せるが、$\sigma_\perp$ が手に入らない。

- `/localization/pose_estimator/pose` は `PoseStamped` で共分散を持たない
- `pose_with_covariance` を取っても `covariance_estimation_type: 0`（FIXED_VALUE）なので設定値の定数 0.0225 が返るだけで、瞬時のノイズではない
- 決定的なのは**連続 2 姿勢の誤差が相関している**こと。差分の実効分散は $2\sigma^2$ よりずっと小さく値が不明で、$\sigma_\perp$ を過大に見積もると過補正して負バイアスに転じる

### 案 D：`dz` をピッチから再構成

$d = d_{horizontal} / \cos(\text{pitch})$ で、生の `dz` を避けつつ勾配整合を保つ方式。ただし横方向ノイズのバイアス $\sigma_{lat}^2/(2 d_h)$ が残る。案 A が縦横まとめて解決するので、案 A があれば不要。

### 案 E：`dz` を捨てて 2D 化 ← 却下

勾配 $\cos$ 誤差が復活する（5% 勾配で 0.12%、10% で 0.50%、しかもルート依存で再現性なし）。z ノイズ由来の 0.014〜0.35% と同程度以上で、かつ系統的なのでトレードオンにならない。

### 確定していること / 未確定なこと

本節の議論のうち、コードと数式だけで結論が出る部分と、実データがないと決まらない部分を切り分けておく。

**確定（データ不要）**

- **バイアスが存在すること** — $\sigma_\perp > 0$ なら $E[\|\Delta\mathbf{p}\|] > d$ は数学的に必ず成立。符号も常に正。
- **KF の平均化で消えないこと** — 系統誤差なので `measurement_noise_covariance` をいくら大きくしても残る。
- **低速側で悪化すること** — $1/d^2$ 依存は数式から確定。
- **後退時の符号バグ** — $v_{pose}$ が非負で `v_wheel` が符号付き。コードを読めば確定。
- **観測モデルとの不一致** — `longitudinal_velocity` の定義（車体前後軸方向）に対してノルムは横滑り角分ずれる。定義の問題。

**未確定（データが必要）**

- **バイアスの絶対値** — 0.014% なのか 0.35% なのか。連続 2 姿勢の NDT 誤差の相関度合い（実効 $\sigma_{dz}$）次第で、コードからは分からない。NDT の位置誤差は 0.3 s 間隔では地図レジストレーション由来の成分がコモンモードでかなり相関しているはずで、その場合は 0.014% 側に寄る。

### 許容値のアンカー

大きさを測る価値は、追っている問題の規模と比較すれば判断できる。[`odaiba_tunnel_6m_longitudinal_error.md`](odaiba_tunnel_6m_longitudinal_error.md) の事例は **6 m / 800 m ≒ 0.75% のスケール誤差**である。

| 実バイアス | 0.75% に対する割合 | 評価 |
|-----------|-----------------|------|
| 0.014% | 約 1/50 | 無視可 |
| 0.35% | 約 **1/2** | 無視できない |

「推定器自身が持つ系統誤差が、追っている問題の半分を占めうる」か「50 分の 1 でしかない」かの差であり、この幅は測らないと埋まらない。**測らずに「対策不要」と結論する根拠はない。**

### 実効 $\sigma_{dz}$ の計測方法

[`analyze_pose_velocity_bias.py`](../../tools/analyze_pose_velocity_bias.py) を用意した。

```bash
python3 analyze_pose_velocity_bias.py <rosbag_dir> [--plot-dir out]
```

rosbag から `/localization/pose_estimator/pose` を読み、`update_interval` 相当の間隔で姿勢対を作って以下を出力する。速度帯は `min_speed` / `max_speed` と同じ範囲でフィルタするので、実際に推定に使われるサンプルと同じ母集団を見る。

- **実測バイアス** $\mathrm{mean}(v_{norm} - v_{proj})$ — この走行でノルム方式が実際に持っていた系統誤差。これが本命の数値。
- **実効 $\sigma_{dz}$** — 平坦直線区間では真値 $dz \approx 0$ なので `dz` の標準偏差がそのまま鉛直ノイズになる。設定値 0.15 m より大幅に小さければ、連続 2 姿勢の誤差が強く相関して打ち消し合っていることを意味する。
- **バイアスの鉛直寄与** $\sigma_{dz}^2/(2d)/\Delta t$ — 全体のバイアスのうち z 軸由来が何割かの分解。水平方向は実際の経路曲率と混ざって分離できないため、鉛直軸だけがこの形で切り出せる。

合成データ（10 m/s 直進、y と z に $\sigma = 0.05$ m のゼロ平均ノイズ）で検算済み：実効 $\sigma_{dz} = 0.0707 = 0.05\sqrt{2}$、実測バイアス 0.00544 m/s に対し理論値 $(\sigma_{lat}^2+\sigma_{dz}^2)/(2d)/\Delta t = 0.00556$ m/s、鉛直寄与はちょうど半分、射影側の平均は真値 10.000 m/s に一致。

可視化の下地として [`speed_scale_estimator_plotjuggler.xml`](../../tools/speed_scale_estimator_plotjuggler.xml) も同ディレクトリにある。

### 案 A の位置づけ

**案 A を入れる判断自体はバイアスの大きさに依存しない。** 上記「確定」のうち後退時の符号バグと観測モデルの不一致は、バイアスがゼロでも独立に存在する欠陥であり、案 A はそれらを同時に解消する。実装コストは 1 関数の差し替えである。

| 目的 | データ計測は必要か |
|------|-----------------|
| 案 A を入れるか決める | **不要**（バイアス以外の理由だけで正当化できる） |
| 案 A の効果を定量的に主張する / 優先度を決める | **必要** |
| 「対策不要」と結論する | **必要**（これだけは測らないと言えない） |

採用理由は、期待される改善幅そのものよりも **どの方向にも損がない**点にある：

- 実装コストが小さい（新規依存なし、1 関数の差し替え）
- 観測モデルとの整合性が上がる
- 後退時の符号バグも同時に解消される
- $d$ への依存が消えて `min_speed` を下げやすくなる

したがって $\sigma_{dz}$ の計測は案 A の実装の前提条件ではなく、効果の検証と他項目との優先度付けのために別途行うものである。

---

## 対応状況

### 完了

1. **(b) 案 A（進行方向への射影）の適用** — `src/universe/autoware_universe/sensing/autoware_speed_scale_estimator/src/utils.cpp` の `calc_pose_velocity()` を差し替え。新規依存・新規パラメータともゼロ。バイアス除去に加えて観測モデルとの整合性向上と後退時の符号バグ解消を同時に得た。
2. **(a) NDT の z 補正量チェック** — 追加**不要**と結論（2 節の「案 A 適用により z ゲートは不要と判明」を参照）。既存の `max_ndt_longitudinal_correction` が射影軸を厳密にゲートしており、z が残す経路は $\sin(\text{pitch})$ 減衰のゼロ平均項のみ。
3. **ドキュメント** — README のアルゴリズム節に射影の定義と 3 つの根拠（バイアス／観測モデル整合／符号）を記載。鉛直成分を含める理由が勾配整合であることも明記し、将来 2D 化される事故を防ぐ。ブロック図の `3D distance / dt` も更新。
4. **テスト** — `test_utils.cpp` に 4 件追加（鉛直オフセットに対する不偏性、勾配路で路面に沿った速度を返すこと、姿勢回転への追従、後退時の負値）。既存テストは pose を +x 方向のみに動かし orientation がデフォルトのため 1 件も壊れていない。
5. **計測ツール** — [`analyze_pose_velocity_bias.py`](../../tools/analyze_pose_velocity_bias.py) を追加（合成データで検算済み）。

### 残作業

- **実データでの効果測定** — 上記スクリプトを実走行 rosbag に適用し、実効 $\sigma_{dz}$ と適用前バイアスを記録する。3 節の「実効値は未計測」を実測値に置き換える。合わせてリプレイで `debug_info` の `Not updated:` 理由分布が変わっていないこと（射影化で棄却率が跳ねていないこと）を確認する。

### 対応不要 / 別途判断

- **(c) ピッチレートゲート** — 縦断曲線の弦 vs 弧誤差は $2.4\times10^{-7}$ で対応不要。
- **(d) 加減速ゲート** — 勾配路のホイールスリップ対策。効果がデータ依存なので別途判断。
- **案 B（`update_interval` 延長）** — 案 A でバイアスの $d$ 依存性が消えたため不要。
