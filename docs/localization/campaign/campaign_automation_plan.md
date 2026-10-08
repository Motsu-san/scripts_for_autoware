# 数カ月キャンペーンの日次自動処理 — 計画（track_speed_scale_factor）

> 2026-10-07 作成 / 同日更新。**状態: 着手中**。P1（ダウンロード経路）・P2（生 bag の読み出しと ndt 再構成）・P3（`pose_source` を fatal に）・P4（Stage B の mcap 対応）・P5（走行集合と日付の一般化）・気象データの日次取得・**本体 `sf_campaign.py`（`--dry-run` と 1 日の実走まで）**が済み。残るのは実データでの短期間の実走。

## Context

track_speed_scale_factor の一連の処理を、数カ月分の走行ログに対して 1 日ずつ無人で回すスクリプトを作る。流れは「ダウンロード → 区間定義 → ベースライン決め → 区間計測 → 走行集計 → 精度評価 → 判定 → 台帳 → レポート」。目的は、実車で自動起動させる運用を見据えた**動作検証と課題出し**。

ユーザーの決定（2026-10-07）:
- **入力は生 bag を直接読む。** リプレイはしない。SF 用のトピックに絞ると 6.8 MB/分で済む（Phase D 実施記録 §10）。
- **区間も、キャンペーン先頭の K 日分の走行で定義し直す**（Stage A/B を自動で回す）。

既存の [phase_c_acquire_day.sh](../../../track_speed_scale_factor/phase_c_acquire_day.sh) はリプレイ前提で、パスも 1 日・固定区間に直書きされている。このため流用するのは構造（ステップ・状態ファイル・空き容量の確認）だけにする。生 bag の走行はリプレイの走行と同じ群に混ぜられない（[Phase D 実施記録 §10.2](../phase_D/phase_d_execution_record.md)）。そこでキャンペーンは**独立した母集団**とし、既存の `results/` には一切触らない。

## 調査で分かった、前提として要る改修（このままでは生 bag で通らない）

| # | 対象 | 問題 | 改修 |
|---|---|---|---|
| P1 | ダウンロード | 既存の `rosbag_download_filter_merge.sh` は生 bag を丸ごと（6.8 GB/分）落としてから手元でトピックを絞る。07-21 は 1 日分に約 6 時間かかった | **`webauto data log-file pull-filtered-rosbag`（トピックの絞り込みと時間の切り出しをサーバ側で行う）を使う。** 1 日分の log-file ID は、既存スクリプトの `log-file search` の部分を流用して取る。そのうえで `--topics <SF 用の一覧> --log-file-ids ...` を投げる。1 回の要求は展開後 80 GB 以下、同じ Project / Environment / Vehicle に限られる。webauto は v0.81.0 に更新済みで、このサブコマンドがあることを確認した（2026-10-07）。上限 80 GB は、指定した LogFile の非圧縮サイズの合計に掛かる。60 秒の分割 1 本が非圧縮で約 9.5 GB なので、1 回の要求は約 8 本（8 分ぶん）が上限になる。1 日分は ID を 8 本ずつに分けて投げる。出力は `$target_dir/$filtered_rosbag_id/{file_name}`。ファイルごとに出るか結合されるかは実物で確認する。`log-file search` の JSON には `autoware_version` / `area_map_version_id` / `firmware_release_id` / `reference_lat_lon` / `start_timestamp` が入っている。版の 3 項目は取得日ごとのメタに残す（設計 §6.4 (b) を自動で満たせる）。**実測（2026-10-07、07-30 の分割で試験）**:
- 1 本 → 62 秒、1.4 MiB。7 本（非圧縮 75.7 GB）→ 424 秒、9.6 MB の**結合済み mcap 1 本**（`filtered_<vehicle>_<開始>_<終了>_p0900_0.mcap`、`metadata.yaml` は無い）。9 トピックすべて入っていた。7 本の継ぎ目で途切れはなかった（最大の間隔は pose 0.306 s・IMU 0.138 s。`tf_static` は分割ごとに 1 回）。サーバの処理時間は**分割 1 本あたり約 1 分**で、走行時間とほぼ同じ。
- 07-30 は 1 日で 114 本・非圧縮 1,154 GB → 1 日分すべてを取ると約 2 時間（17 回の要求）。
- `--geo-bbox` を SW `sf_102` の箱にすると、その日 1 日分の中から**SW 群の 5 走行（6 本）だけ**が当たった。NE と周回外は 1 本も当たらなかった。当たった本の `reference_lat_lon` は箱の外にあるので、絞り込みは軌跡で判定していると読める（内部の仕様は未確認）。
- 方針: 区間の定義後は、区間ごとの bbox で当たった本と、その前後 1 本だけを取る（窓が分割の境界をまたぐ場合に備えるため）。これで 1 日あたり数十本・数十分に収まる見込み。区間定義の K 日分は、区間がまだ無いので 1 日分すべてを取る。要求の並列化が効くかは未確認。SF 用の一覧（pose、`pose_with_covariance`、`initial_pose_with_covariance`、`velocity_status`、`imu_data`、`t2_status`、`vehicle_velocity_converter/twist_with_covariance`、`speed_scale_estimator/debug_info`、`tf_static`）は本リポジトリに置く |
| P2 ✅ | [sfagg/bagio.py](../../../track_speed_scale_factor/sfagg/bagio.py) | 必須の `ndt` は `initial_to_result_relative_pose` だけを読むが、このトピックは生 bag に無い。加えて mcap は ROS を source しないと読めなかった | **実装済み（2026-10-07）**。(a) `inverse_transform_pose(②, ①)` で ndt を再構成（stamp が完全一致した組だけ。補間はしない）。`meta.ndt_source` ∈ {`recorded`, `reconstructed`, `absent`} と `meta.ndt_reconstruction`（突き合わせ件数）を残す。**記録されていればそちらを使い、再構成はしない**。(b) `mcap` ライブラリで直接読む **mcap バックエンド**を足した（ROS 不要。`.mcap` の既定）。(c) `PoseWithCovarianceStamped` のデコーダを追加。詳細は下の「P2 / P3 の実装と検証」 |
| P3 ✅ | [sfagg/config.py](../../../track_speed_scale_factor/sfagg/config.py) `FATAL_KEYS` | pose の出どころ（生 bag か replay か）が fingerprint に入っていない（Phase D §10.3） | **実装済み（2026-10-07）**。`pose_source` を `FATAL_KEYS` に足した。**既定値 `replay` のときはキーごと省く**ので既存 70 本（実測 317 本）の digest は 1 つも動かない。Stage 1 が bag から推定し（`--pose-source` で明示可）、Stage 2 は Stage 1 の記録から引き継ぐ |
| P4 ✅ | [rescore_sf_sections_arc.py](../../../track_speed_scale_factor/rescore_sf_sections_arc.py)（Stage B） | sqlite（db3）しか読めず、生 bag の mcap を読めない。ndt も直読み | **実装済み（2026-10-07）**。`_rows` / `_header` / `read_*` 5 本（約 70 行）を消して `load_run()` 1 本にし、読み出しを `sfagg.bagio` に一本化した。採点の中身は触っていない。得たもの: mcap が読める / ndt が再構成される / 分割 bag をまとめて 1 走行として読める / 型の取り違えを読む前に弾く。**退行なし**（下の検証）|
| P5 ✅ | [phase_c_weather_join.py](../../../track_speed_scale_factor/phase_c_weather_join.py) | 走行の glob が `results/runs/runs_*53_p*` に直書きされている。日付ラベルも `"2026-07-" + rid[2:4]` で **7 月に固定**されている | **実装済み（2026-10-07）**。`--runs GROUP=GLOB`（複数可・任意の群名）を足し、**日付は passes.csv の通過時刻から取る**ようにした。群の一覧も走行から取る（`("SW","NE")` 直書きをやめた）。`--csv` は glob も受ける。序盤に必ず通る「乾いた走行が 1 日ぶんしか無い／気温が動いていない」で傾きが `inf` になる経路を塞いだ |
| P6 | [check_route_coverage.py](../../../track_speed_scale_factor/check_route_coverage.py) | 区間の緯度経度が直書き | キャンペーンでは使わない。bag が小さいので、Stage 1 の通過数で周回外を判定する |
| P7 | [sf_delta_identity.py](../../../track_speed_scale_factor/sf_delta_identity.py) | パスが直書きで、replay db3 前提 | 今回は改修しない。δ は現行値（45.9 ms）を引き継いで凍結し、その事実を課題として記録する。**★ ただし下記の通り、この凍結は対象期間中の車両交代と衝突する** |

## P2 / P3 の実装と検証（2026-10-07）

### 検証に使った bag

P1 の試験で落とした 2 本（`~/rosbag_replay/campaign_p1_filtered/` に移した。合わせて 11 MB）。

| 分割 | 範囲 | 中身 |
|---|---|---|
| `..._16-06-40_16-13-40_p0900_0.mcap` | 走行開始から 0〜420 s | p0900_0〜6 の結合済み 1 本 |
| `..._16-13-40_16-14-40_p0900_0.mcap` | 420〜480 s | p0900_7。**NE `sf_101` の通過（461〜469 s）はここにしか無い** |

### 結果

1. **ndt の再構成は厳密に正しい。** 4,168 組すべてで stamp が一致し、1 組も落ちなかった。値は scipy の独立実装（`Rotation.inv()`）と **1e-16 まで一致**。`pose` と `pose_with_covariance` は同じ stamp で**完全に同じ値**（最大差 0.0）だった。
2. **Stage 1 が生 bag で通り、Phase D §10.2 の実測値を完全に再現した。** 2 本を `--bag a.mcap,b.mcap` で渡して Stage 1 → Stage 2 を通した結果:

   | | Phase D §10.2（手組みの `RunSignals`） | 今回（Stage 1 の実物を mcap から） |
   |---|---|---|
   | $\hat{x}_{regress\_arc}$ | 0.995424 | **0.995424** |
   | $\hat{x}_{arc}$ | 0.997251 | **0.997251** |
   | replay との差 | +0.110% | **+0.1106%** |

   §10.2 は手で組んだ信号を `compute_run` に通したもので、今回は mcap → `bagio` → Stage 1 → Stage 2 という**独立した経路**。同じ値が出たので、再構成も mcap 読み出しも Stage 1 の配線も正しい。所要は 2 本・480 s で **5.4 秒**。
3. **fingerprint が狙いどおり割れた。** 生 bag `6002e3d8...` / replay `842693bf...`。`explain_groups()` が理由を `[fatal] pose_source: None != 'vehicle_raw'` と名指しする。
4. **既存 317 本の run.json は digest が 1 つも動かない**（全件で材料からの再計算が記録値と一致）。グループ分けも 12 グループのまま変わらない。
5. **テスト**: 自己完結テスト 15 本すべて通過。`test_sfagg_bagio.py` に ndt 再構成（既知の回転での符号確認・stamp 不一致の切り捨て・記録があれば再構成しない）と mcap バックエンド（db3 と同じ値を返すこと）を、`test_sfagg_config.py` に `pose_source` の digest 互換と Stage 1→2 の引き継ぎを追加した。

### ★ 新たに分かったこと — 車両のノードと手元の replay は NDT 安定性チェックの設定が逆

同じ走行（0730_160637）の生 bag と replay で、`debug_info` の中身が違う。

| | 車両（生 bag） | 手元の replay |
|---|---|---|
| `enable_ndt_stability_check`（出力から推定） | **false** | **true** |
| `NdtCorrectionTooLarge` による棄却 | **0 件** | 76 件 |
| 採択ティックの NDT 補正値 | **行そのものが無い**（1,591 ティックすべて） | 193 件が非ゼロ |
| 採択率 | 14.1% | 10.1% |

車両の採択ティックの文言は `Updated:` + SF / 標準偏差 / pose 速度 / 車輪速 / カルマンゲイン だけで、**NDT 補正の行が一切出ていない**。つまり**実機に載っているノードは NDT 安定性チェックを使っていない**（設定が false か、その機能が入る前の版）。手元の replay は有効な状態で回していた。

**効き方**:
- $\hat{x}$ には効かない。Stage 1 の観測量は `debug_info` を使わない（V8④）。P2 判定にも効かない。
- **V6（ノードの SF とツールの x̂ のクロスチェック）に効く。** replay で取った V6 の結果は、実機のノードの挙動を代表していない。実機は replay が棄却していたティックも採択している。
- キャンペーンが生 bag を読むようになると、記録されるゲートは**実機のもの**になる。測りたいのは実機なので、これ自体は正しい方向。ただし Phase B〜D の `observed_gates` と並べるときは、**同じ量ではない**ことを明示する必要がある。
- `pose_source` が fatal なので母集団は自動的に分かれる。この差で Phase B〜D の走行とキャンペーンの走行が混ざることはない。

**残る確認**: 実機のノードの版と設定（`speed_scale_estimator.yaml` の `enable_ndt_stability_check`）を車両側に照会する。Phase D §10.5 の「エポック宣言」で受け取る 3 項目（地図版・Autoware 版・最終キャリブ日）に、**ノードの版**を足すかどうかもここで決める。

### P4 の検証（2026-10-07）

**退行が無いことの確認**: 07-30 の replay 2 走行（`0730_143928` / `0730_160637` の 2 段目）× 候補 148 区間で、改修の前後を比べた。

- 出力 yaml が **バイト単位で完全一致**（sha256 `35728006e8e1300f...`）
- `--pass-report` の 296 行（coverage / v_min / `a_long_p90` / `wz_abs_max` / `lat_range_m` / `x_hat_arc` …）も **バイト単位で完全一致**
- 標準出力の差は**出力ファイル名の 2 行だけ**

**生 mcap で Stage B が通る**: 同じ候補 148 区間に生 bag（2 分割・480 s）を渡して、3 区間が通過した。ndt は再構成が効いている。

| 区間 | replay の $\hat{x}_{arc}$ | 生 bag の $\hat{x}_{arc}$ | 差 |
|---|---|---|---|
| sf_084 | 0.994030 | 0.996312 | +0.230% |
| sf_100 | 0.995212 | 0.997361 | +0.216% |
| **sf_101** | **0.995186** | **0.997251** | **+0.207%** |

sf_101 の 3 つの数字は Phase D §10.2 の実測値と**完全に一致**する。§10.2 は 1 区間での観測だったが、**同じ走行の別の場所でも +0.21〜0.23% で同じ向き・同じ大きさ**だった（3 区間とも同一走行なので独立ではない）。$\hat{x}_{arc}$（端点比）で見ると系統差があり、判定に使う $\hat{x}_{regress\_arc}$ では +0.110% とおよそ半分になる。§10.2 の「系統オフセットはほぼゼロ」は後者についての読みで、**端点比には系統差が残る**。

**挙動が 1 点変わる（修正）**: 以前は bag の**記録時刻順**に並べていたが、`bagio` は**メッセージの stamp 順**に並べ直す。`np.interp` / `np.searchsorted` は昇順を前提にしているので、QoS の詰まりで記録順と stamp 順が食い違う bag では以前のほうが誤っていた。上の 2 走行では並びの食い違いが無く、出力はバイト一致している。

**テスト**: `test_rescore_rollup.py` に [8] を追加（配列の列の順と形、db3 と mcap の一致、空トピックが `(0, k)` で返ること）。自己完結テスト 15 本すべて通過。

### P5 の検証（2026-10-07）

- **既定の出力はバイト単位で完全一致**（Phase C の 70 本・5 日ぶんの表と係数）。`--runs` で既定と同じ 4 ソースを明示した場合も一致する。
- 直書きの日付（`"2026-07-" + rid[2:4]` と `pa` の固定値 `2026-07-23`）と、passes.csv の通過時刻から取った日付は **Phase C の 70 本すべてで一致**した。置き換えても過去の解析は動かない。
- 新規テスト [`test_phase_c_weather_join.py`](../../../track_speed_scale_factor/test_phase_c_weather_join.py)（4 群 20 項目）。**10 月・翌年 1 月・うるう日（2028-02-29）の走行で日付が正しく取れること**、run_id の綴りと実時刻が食い違っても実時刻が勝つこと、任意の群名が通ること、passes.csv が欠けた run.json を落とさず飛ばすこと、CLI 通しで road_state が書けることを固定した。

### 既存の不整合 → 追認して更新した（2026-10-07）

`test_sfagg_config_real.py` の `EXPECTED_FATAL_DIGEST` が、現在の `sf_measurement_sections.yaml`（9 区間・1,335 m）から出る digest と合っていなかった。差は **`aggregation.delta_model` が `None` → `regress_slope`** の 1 点だけで、区間の幾何・地図・重みはどれも動いていない（`geometry_sha256` / `map_sha256` / `weights_sha256` は 09-08 の値のまま）。

**原因**: Phase C-ex §10（09-16）で δ の当て方を端点式から回帰勾配式に改めたとき、`AggregationParams` に `delta_model` フィールドが増えた。`fatal_materials()` は dataclass の全フィールドを材料にするので、**値が既定のままでもキーが増えた時点で digest が動く**。`delta_ms` を足した 09-11 とまったく同じ構図で、**意図された break**（δ の当て方が違う走行を同じ母集団として平均してはいけない）。Phase C-ex は 70 本を再処理してベースラインも作り直している（`reprocess_delta_model.sh`）ので、**追従が漏れていたのは期待値の更新だけ**。

期待値を `d9a7c1eb96ae9064...` に更新し、テスト冒頭の履歴に 09-16 の break として 1 件追記した（このテストは「値が動いたら理由を書き残す」履歴を持つ設計なので、理由なしには更新しない）。

## 本体: `track_speed_scale_factor/sf_campaign.py` ＋ `campaign_<name>.yaml`

Python で書く。日付ループ、状態 JSON、生 bag ごとの分岐を bash で書くと保守しにくいため。各段は既存の CLI を subprocess で呼ぶ。新しい計算は書かない。

**`campaign_<name>.yaml`**（バージョン管理する）: `vehicle_id`、`url_template`（実際の 1 日分の URL をもとに日付パラメータを `{date}` に置き換えたもの）、日付の範囲（または一覧）、地図、`vehicle_param`、`bootstrap: {section_days: K, criteria: <現行 a4_53_a9_53 の meta.criteria>, n_base: 7, baseline_min_days: 2}`、気象 CSV、`min_free_gb`、`keep_bags: false`。

**作業ディレクトリ** `results/campaigns/<name>/`: `sections/`、`baseline/`、`runs/<group>/`、`ledger/sf_ledger.csv`、`reports/`、`policy.yaml`（`sf_decide` はパスを policy からの相対で解決する（[sf_decide.py:93](../../../track_speed_scale_factor/sf_decide.py#L93)）ので、ここで自己完結する）、`state.json`、`issues.jsonl`、`campaign_report.md`。

### フェーズ（日付順に進め、状態で切り替える）

1. **区間定義**（`section_days` の K 日が揃ったら 1 回だけ実行）
   - Stage A: `extract_sf_measurement_sections.py <map> -o candidates.yaml`。閾値は campaign.yaml に固定する
   - 走行の群分け: 各走行がどの候補を通過したか（向きも含めて）で走行をクラスタにまとめ、群（現行の SW/NE に相当）を自動で決める。結果は表で出す。campaign.yaml に `groups:` を手書きした場合はそちらを優先する
   - Stage B: 群ごとに `rescore_sf_sections_arc.py candidates.yaml --map <map> --bag id=... --pass-report` を回して `sections_<group>.yaml` を作る。`meta.qc.delta_ms` は引き継いだ値を書く
   - 区間が 0 本の群は、その群を止めて `issues` に記録する
2. **ベースライン決め**（区間定義の翌日以降の走行で行う）
   - 区間を選んだのと同じ走行をベースラインに使うと選択の偏りが入るので、K 日分の走行は使わない
   - 群ごとに、乾いた走行が `n_base` 本以上かつ別日 2 日以上たまった時点で `sf_sigma_run.py --write-baseline baseline/<g>.json --baseline-runs ...` を実行して凍結する
   - 続けて、ベースライン走行の `regress_gap` の最小値・最大値に余裕を持たせて `meta.qc.regress_gap_band` に書く。この項目は fingerprint に入らない（README の Phase B 節）
   - 凍結に使った走行は、判定側の母集団からは外す
3. **日次処理**（毎日実行）
   0. `weather`: **処理の前に**、`fetch_jma_weather.py --date <day> -o <ws>/weather/` で取得日ぶんの気象データを落とす（下の「気象データの取得」）。exit 2（取得失敗）なら `weather_missing` として記録し、その日の路面は「不明」として扱う（判定群には入れない）
   1. `download`: `log-file search`（区間の bbox で絞る）→ `pull-filtered-rosbag`（8 本ずつ）。P1 の実測を参照
   2. `extract`: セッションの bag ごとに全群の sections で `sf_extract_run.py --vehicle-param` を回し、通過のあった群に置く（[phase_b_process_replay_list.sh](../../../track_speed_scale_factor/phase_b_process_replay_list.sh) と同じ規則。`run_id` は `MMDD_hhmmss`）
   3. `aggregate`: `sf_aggregate_run.py`
   4. `road`: `phase_c_weather_join.py --csv <ws>/weather/jma_*.csv --runs ... --write-road-state road_<day>.json`
   5. `sigma`: 群ごとに `sf_sigma_run.py --baseline --runs --road-state --json`。ベースライン凍結前は skip
   6. `decide`: `sf_decide.py --policy policy.yaml --ledger ... --report reports/ --json decide_<day>.json`。**dry-run 固定**で、`--apply` は持たせない。`proposed` が出たら `--emit-proposal` の結果を保存するだけにする
   7. `report`: `campaign_report.md` に 1 日 1 行を追記する。項目は日付、セッション数、周回内の本数、群ごとの採否、路面、σ̂ / c(N)、Δ / デッドバンド、action、各段の所要時間、ディスク使用のピーク、`issues` の件数
   8. `cleanup`: `keep_bags=false` のときは、その日の bag を削除する。passes / trace の約 2 MB/本 は残るので、後から再集計できる

### 再開と無人運転

- `state.json` に `{day: {step: {status, ts, rc, outputs}}}` を書く。各段は冪等にする（Stage 1 は run.json があれば skip、台帳は `run_id`＋sha で重複を弾く、decide は日ごとの JSON で判定）
- CLI は `--days` / `--from-step` / `--redo DAY:STEP` / `--until DAY` / `--dry-run` / `--status`
- `flock` で二重起動を防ぐ。1 日が失敗したら `failed` として記録して翌日へ進む（`--stop-on-fail` で止められる）。ただし区間定義やベースラインが未完了の段階で失敗したら止める
- **課題出しの仕組み**: 異常をすべて `issues.jsonl` に構造化して残す（`{day, step, kind, detail}`。kind の例: `download_fail`、`missing_topic`、`no_loop_run`、`fingerprint_split`、`weather_missing`、`disk_low`、`blocked_reason`、`slow_step`）。最後に `--status` で集計表を出す

## 着手前に共有しておく課題（この検討で見えたもの）

- **ダウンロード時間**: `pull-filtered-rosbag` を使えば、手元に落とすのは必要なトピックだけになる。残るのはサーバ側の処理時間（非同期で数分〜。データ量に依存）で、1 日あたりの実時間はまず 1 日分で測る。80 GB の上限があるので、1 日分を何回の要求に分けるかもこのとき決める。
- **毎日の判定は多重検定になる。** 同じ母集団に毎日判定を当てると、偽の `proposed` が出やすくなる。キャンペーンの結果として「誤提案が何回出たか」を数える。
- **`proposed` の後に適用しないので、ベースラインは更新されない。** 適用した場合の挙動は今回は検証しない（範囲外）。
- **★ δ の凍結は対象期間中の車両交代と衝突する。** ツール README の「δ は構成の属性」節は
  **「ルート・車両が変われば `sf_delta_identity.py lag` で測り直す」**と定めている。45.9 ms は
  odaiba_shinagawa / 2026-07-23 / 車両 `e14508f0` の値である。ところが実データでは
  **2026-08-24 → 08-25 で車両 ID が重なり 0 日で完全に切り替わっている**（下の実データ調査）。
  P7 で `sf_delta_identity.py` を改修しないと決めた以上、**08-25 以降の走行には測り直していない δ が
  当たり続ける**。δ の相対確度は採用区間数に直接効く（±10% で実効長 135 → 250 m、±40% で SW 全滅）。
  キャンペーンの結果を読むときは、**08-24 を挟んだ前後で x̂ の系統差が出ても、それが車両の違いなのか
  δ のずれなのか切り分けられない**ことを前提にすること。切り分けるには `sf_delta_identity.py` を
  生 bag 対応にして 08-25 以降の 1 日で δ を測り直す必要がある（未実施）。
- 気象データは日ごとに自動で取得するようにした（下の節）。ただし公開 API ではないので、ページが作り替えられれば壊れる。実車で定常的な経路にしてよいか（ネットワークとセキュリティの制約）は、設計書 §8-2 の照会事項のまま残る。δ は引き継いだ値で凍結する（P7）。

## 気象データの取得（2026-10-07 実装・確認済）

[`fetch_jma_weather.py`](../../../track_speed_scale_factor/fetch_jma_weather.py) で、取得日ごとに **2 日前の 00 時から取得日の 24 時まで**を 1 本の CSV に落とす。出力は手で落としていた `data.csv` と同じ CP932・同じ列配置なので、`phase_c_weather_join.py --csv` がそのまま読む。

- **2 日前から取る理由**: 路面判定は直前 48 h の積算降水を見る。しかも `hours_since_rain` は CSV の先頭より前を「降雨なし」と読む。当日ぶんだけだと、前夜の雨を見落として「乾」と誤判定する。
- **経路**: 気象庁「過去の気象データ・ダウンロード」の POST `risk/obsdl/show/table`（ページの JS が組むフォームと同じもの）。地点は羽田 `a0371`、要素は気温 `201` と降水量（前 1 時間）`101`。
- **当日ぶんは obsdl に無い**（期間の終わりに当日を入れるとエラーページが返る）。当日の時刻は、防災情報ページのアメダス JSON（`bosai/amedas/data/point/44166/<YYYYMMDD>_<HH>.json`、10 分値、約 10 日で消える）の毎正時の値で埋める。その行の品質情報列は `rt` にして区別する。obsdl の前日 24 時とアメダスの当日 0 時は 21.7 ℃ で一致した（2026-10-07）。実車で当日処理をするときはこの経路になる。翌日以降に `--force` で取り直せば確定値に置き換わる。
- **冪等**: 取得日の 24 時間がそろった CSV が既にあれば取り直さない。終了コードは 0（そろった）/ 1（欠けあり。CSV は書く）/ 2（取得失敗。CSV は書かない）。
- **検証**: 07-21 / 23 / 27 / 28 / 30 の 5 日分を日ごとに取得した。手で落とした `data.csv` と比べて、既存の 65 走行の路面判定（乾 48 / 要注意 12 / 雨中 5）が全件一致した。

## 本体の検証（2026-10-07）

実装は [`sf_campaign.py`](../../../track_speed_scale_factor/sf_campaign.py)（CLI）と [`sfagg/campaign.py`](../../../track_speed_scale_factor/sfagg/campaign.py)（設定・状態・段取り）。テストは [`test_sfagg_campaign.py`](../../../track_speed_scale_factor/test_sfagg_campaign.py)（11 群 60 項目）。

### 動いたこと

- **`--dry-run` が 9 ステップ全部の計画を出す。** 呼ぶコマンドをそのまま並べるので、引数を目で確認できる。`sf_decide.py` に `--apply` が入らないことをテストで固定した（dry-run 固定は設計の約束なので、将来うっかり足されないようにする）。
- **手元の生 mcap で 9 ステップが通った**（07-30 の 2 分割、`--skip-setup` で区間を与えて）。出た x̂_run は **0.995424017274** で Phase D §10.2 の生 bag の値と完全一致。`pose_source=vehicle_raw` / `ndt_source=reconstructed`（4,768 組）も meta に残った。路面判定「乾」、`campaign_report.md` に 1 行、`state.json` に 9 ステップの進捗。
- **冪等**。同じコマンドで再実行すると全ステップ skip。**`state.json` を消しても出力を見て skip する**（state は記録であって真実ではない、という設計どおり）。`campaign_report.md` の行も重複しない（同じ日の行は差し替える）。
- **SIGTERM で kill しても再開できる。** 同じコマンドで続きから通り、x̂ も同じ値になった。

### 実走させて見つかった問題（3 件、すべて修正済み）

1. **★ 1 走行が複数ファイルに分かれると、区間の通過が消える。** `pull-filtered-rosbag` は 1 回の要求 = 1 ファイルで、80 GB の上限があるので **1 回の走行が複数回の要求に割れる**。これを 1 本ずつ別の走行として Stage 1 に渡すと、ファイルの境界をまたぐ通過が両方のファイルで「通過なし」になる。07-30 の 2 ファイル（0〜420 s と 420〜480 s、sf_101 の通過は 461〜469 s）で実際に踏んだ。
   → まず応急処置として「落としたファイル名の時刻の連続性」でまとめたが、**10-08 に根本対処（ダウンロードを走行単位にする）へ置き換えて削除した**（下の「要件への適合」）。`--bag a.mcap,b.mcap` で 1 走行として渡すこと自体は変わらない。
2. **`--redo` が何もしていなかった。** state を消すだけだったので、各段の「出力があれば skip」で黙って飛ばされていた。**頼んだやり直しが起きないのが一番たちが悪い**ので、`--redo` で名指しされた段は出力があっても作り直すようにした（`fetch_jma_weather.py` には `--force` を渡す）。

3. **★ ダウンロードが走行の境界を見ていなかった**（10-08 に判明）。1 日の全 log-file を一律 8 本ずつに切っていたので、(a) 1 走行が分裂し、(b) **別々の走行が 1 ファイルに結合され**、(c) run_id が走行開始時刻にならなかった（実測で 3 秒ずれ）。加えて `_search()` の並べ替えが辞書順で `p0900_10` が `p0900_2` の前に来る既存のバグもあった。
   → **ダウンロードの単位を走行（録画セッション）にした**。詳細は下の「要件への適合」。

加えて、無人運転のために **SIGTERM / SIGINT を `KeyboardInterrupt` に寄せた**。既定のハンドラだとプロセスが即死して `finally` が走らず、lock ファイルが残り state も書かれなかった。

### 設計どおりにしたところ

- **判定は dry-run 固定**。`sf_decide.py --apply` は持たせていない。`proposed` が出たら `--emit-proposal` の結果を保存するだけ。
- **既存の `results/` に触らない**。作業は `results/campaigns/<name>/` に閉じる。`pose_source` が fatal なので、万一混ざっても fingerprint が割れて止まる。
- **異常はすべて `issues.jsonl` に構造化して残す**。kind は 12 種を定数で固定し、**知らない kind を書こうとしたら例外**にした（`--status` の集計表から漏れるのを防ぐため）。
- **版の 3 項目**（`autoware_version` / `area_map_version_id` / `firmware_release_id`）を取得日ごとのメタに残す。1 日の中で割れていたらそれ自体を `fingerprint_split` として課題に出す（Phase D §10.5 (b) を自動で満たす）。

### 残っている制限

- **群の自動決定は未実装。** 計画書 §フェーズ 1 の「走行がどの候補を通過したかでクラスタにまとめる」は入れていない。いまは `campaign.yaml` の `bootstrap.groups` に手書きが要る（無いと区間定義段で止まり、理由を課題に出す）。
- **webauto を叩く経路（download）は実データで未検証。** argv の組み立てと JSON の読み取りはテストで固定したが、実際の検索・取得は 3 日間の実走で確かめる。
- **区間の bbox 絞り込みは、sections.yaml に緯度経度が入っている場合だけ効く。** 入っていなければ 1 日分すべてを取る（安全側）。

## 要件への適合（2026-10-08）— ダウンロードの設計をやり直した

ユーザーが要件を明示した:

> ここでのダウンロードは**日毎の走行終了時に rosbag が作成されること**を模擬する。やりたいことは「**(数ヶ月に渡る)指定期間の同じ環境(地図)、同じ車両(車両そのままに id が変わることもある)の rosbag**」を**1 日分ずつダウンロードしながら測定スクリプトを走らせる**こと。

これに対して 10-07 までの実装は**適っていなかった**。足りなかったのは 4 点。

| 要件 | 10-07 時点 | 対処 |
|---|---|---|
| 同じ車両（ID が変わりうる） | `vehicle_id` が単一の文字列 | `vehicle_ids` を複数受け、`--vehicle-ids` にカンマ区切りで渡す |
| 同じ環境（地図） | `--environment-ids` を渡していなかった | 走行サイトはサーバ側で絞り、**地図版はクライアント側で弾く**（サーバに手段が無い） |
| 期間を通じた同一性 | 版の比較が**その日の中だけ** | 初日の値を `identity_baseline.json` に凍結し、毎日比べる |
| 走行（セッション）単位の取得 | 1 日の全 log-file を一律 8 本ずつに切る | log-file 名の session key でまとめ、**走行ごとに要求** |

### 実データで分かったこと（対象期間の全 7,747 件を実取得）

ユーザーの Console URL が指す範囲（2026-04-01〜10-08、190 日、車両 2 つ、environment `ce963c1f`）:

| 項目 | 値 |
|---|---|
| log-file | 7,747 件 / 走行 874 / 非圧縮 87.8 TB |
| **走行があった日** | **62 日 / 190 日**。平日のみで土日ゼロ |
| 1 日あたり（中央値） | 131 ファイル / 14 走行 / 1.5 TB |
| `area_map_version_id` | **10 版**。うち **4 日は 1 日の中で 2 版が混在**（08-04 / 09-16 / 09-24 / 09-25）。版は時系列で単調ではない（#7 と #8 が入れ子） |
| `catalog_id` / `area_map_id` | 全期間 1 種類ずつ（監視しても動かない） |
| `autoware_version` | v4.3 → v4.4（05-28 切替）。**null が 125 件** |
| 車両 | **08-24 → 08-25 で完全に切り替わり、重なり 0 日** |
| 1 走行あたりの分割数 | 中央値 **9**、最大 **61**。**8 分割超が 53.8%** |

**「同じ地図で数カ月」は実データでは成立しない**（1 版あたり 3〜4 週間）。

### ★ 80 GB 上限の実測（2026-10-08）

ヘルプの文言は「指定したLogFileの非圧縮合計サイズが80GBまで」。**フィルタ前**のサイズに掛かるので、出力が 9.6 MB でも関係ない。実際に投げて確認した:

```
10 分割 (100,609,608,904 B = 93.70 GiB) -> 0.9 秒で拒否
  Error: total uncompressed file size of the log files [93 GB]
         exceeds the limit [80 GB]. Splitting into multiple filtered rosbags
 9 分割 (88.40 GiB) -> 同じく拒否（表示 [88 GB]）
```

**サーバは GiB（2^30）で計算して「GB」と表示している**（93.70 GiB → "93 GB"、88.40 GiB → "88 GB" で一致）。したがって実際の上限は **80 GiB = 85,899,345,920 B**。同期バリデーションなので、超えた要求は時間を使わずに弾かれる。

→ 要求は**本数ではなく `uncompressed_file_size` の合計**で切る（既定 78 GiB）。1 分割が平均 11.6 GB・走行あたり中央値 9 分割なので、本数で切ると超えるか余らせる。`--slicing-*` は上限を緩めないので**使わない**。

### 実装

| 変更 | 中身 |
|---|---|
| `parse_console_url()` | Mobility Observer の URL から project_id / **vehicle_ids（複数）** / webauto_environment_ids / 期間を取る。`urllib.parse` で正しくデコードする |
| `group_log_files()` / `Session` | log-file 名の `rsplit("_", 1)[0]` を session key にして走行にまとめる（既存の `rosbag_download_filter_merge.sh` と同規則）。走行内は **split_index 昇順** |
| `session_requests()` | 当たりの前後 1 本を**その走行の範囲にクリップ**し、小さい穴を埋め、**サイズで**切る |
| `session_integrity()` | 分割の欠けを「bbox による間引き（正常）」と「サーバ側の取りこぼし（異常）」に分ける |
| `identity_of()` / `compare_identity()` | 期間を通じた同一性。**`firmware_release_id` は日ごとに変わるので監視しない** |
| `filter_by_map_version()` | 地図版のクライアント側フィルタ。**1 日の中で混ざる日があるので log-file 単位** |
| `run_dirs_in_day()` | `bags/<day>/<run_id>/<uuid>/*.mcap` を走行ごとに集める。**時刻順**（UUID 順だと `bagio` の `n_reordered` が壊れる） |
| 削除 | `chunk()` / `neighbors()` / `group_bags_into_sessions()`（本数で切る前提と、落としたファイル名から走行を推定する応急処置） |

### ★ 既存スクリプトの欠陥（踏まないようにした）

`rosbag_download_filter_merge.sh` の URL パース（L441-448）は

```
re_vehicle_id='vehicle_id%3A%28([^%)]+)%29'
```

で、除外文字に `%` を含む。ID の区切りは `%2C` なので、**2 つ目以降の vehicle_id を黙って捨てる**。ユーザーの URL（車両 2 つ）をそのまま渡すと `383ab402-…` のデータが落ちる。エラーにならないので気づけない。`environment_id` も既存スクリプトは読まない。

### PCD 地図の変更検知は未解決（今後の課題）

地図版が変わっても**測定は止めず、記録して続ける**（ユーザー決定）。理由:

- SF に効くのは **PCD（点群）地図**だが、`area_map_version_id` は LL2 を含む版 ID なので「PCD が変わったか」を直接は表さない
- 版が上がるたびに止めると、3〜4 週間ごとに測定が止まって進まない

**この判断の含意**: 地図版が変わった日以降も同じ母集団に入るので、**PCD が実際に変わっていれば x̂ の系統差が摩耗と区別できない**。日ごとの `area_map_version_id` の記録が、後から切り分けるための唯一の材料になる。`regress_gap` の帯チェック（既存）が間接的な証人になる。

検知の材料として考えられるもの（実装しない）: 車両側の宣言（§10.5 のエポック宣言、未実装）/ `regress_gap` 帯からの逸脱 / **生 bag に PCD は入っていないので bag だけからは原理的に判定できない**。

### ★ 実データでの検証（2026-10-08、webauto から実際に落として確認）

対象: 07-30 の `0730_160637` の走行（**10 分割・100.6 GB 非圧縮**、既存の replay 結果と突き合わせられる）。

| # | 確認したこと | 結果 |
|---|---|---|
| 0 | 80 GB 上限の実体 | **80 GiB。同期的に拒否される**（上記） |
| 1 | 環境・車両でサーバ側に絞れる | `--environment-ids` + `--vehicle-ids` が通り、地図版は 1 種類だけ残った |
| 2 | **要求が走行ごとに分かれる** | 走行 1 本 → **要求 2 回**（70.5 GiB + 23.2 GiB、どちらも上限 78 GiB 以内）。所要 **1.4 分** |
| 3 | 出力のディレクトリ構成 | `bags/2026-07-30/0730_160637/{05djT3t5,6xX28eto}/*.mcap`。**UUID の 1 段ネストを実物で確認** |
| 4 | **run_id が走行開始時刻** | `0730_160637`。既存の `results/runs/runs_ne53_pb/0730_160637.run.json` と一致（応急処置版は `0730_160640` で 3 秒ずれていた） |
| 5 | 分割の欠けの記録 | `run_meta.json` に `all_indices` / `hit_indices` / `requested_indices` が分かれて残り、`holes: []`、`contiguous: true` |
| 6 | **Stage 1/2 まで通る** | **x̂_run = 0.995424017274** —— Phase D §10.2 の生 bag の値と**完全一致**。`pose_source=vehicle_raw`、ndt 再構成 5,710 組 |
| 7 | 同一性の基準の凍結 | `identity_baseline.json` に地図版・Autoware 版・catalog・環境・車両が記録された |

落ちた 2 ファイルは `16-06-40〜16-13-40` と `16-13-40〜16-16-14` で**時刻が連続**しており、2 要求に割れても走行として切れていない。9 ステップすべて通過、**課題 0 件**。

### 要件への適合の検証で見つけて直したもの

**`day_window` を絞っても、索引用に広げた窓（±30 分）の走行まで取得対象になっていた。** 走行の帰属を「開始時刻の**日付**」で判定していたため。16:00-16:20 を指定したのに 15:32 開始の走行が落ち始めて気づいた。帰属を「`day_window` の中に始まったか」に変えた。`pad_min` は索引（分割の欠けの判定）にだけ使う。

### 用語の衝突に注意

`sfagg/environment.py` の `environment_id` は「LL2 の `degenerate_area` によるトンネル内/外」（Stage 1 の `env_all_zero` ゲート）。webauto の `environment_id` は「走行サイト」。**同じ名前で別の概念**なので、設定とコードでは `webauto_environment_id` と明示的に区別する。

## 実施順

~~P1~~ → ~~P2/P3（単体テスト）~~ → ~~P4~~ → ~~P5~~ → ~~`sf_campaign.py`（`--dry-run` まで）~~ → **短い期間での実走** → 期間全体。

## 検証

1. ~~**P2**~~ ✅ **ただし当初の方法は取れなかった。** 「replay の db3 で `initial_to_result_relative_pose` を隠して再構成し、元の値と比較する」は**できない** —— 手元の db3 **185 本すべてを調べたが、ndt と再構成の材料（①②）を両方記録した bag は 1 本も無い**。replay は ndt を録り ①② を録らず、生 bag はその逆。代わりに (a) scipy の独立実装との一致（1e-16）、(b) 既知の回転を与えた合成 bag での符号と値の確認、(c) **Stage 1 を通して Phase D §10.2 の実測値を完全再現**、の 3 つで押さえた。(c) が実質的に一番強い。厳密な突き合わせをやるなら、**①② と ndt を同時に録る replay を 1 本取る**必要がある（未実施）。
2. ~~**P3**~~ ✅ 既存 **317 本**の run.json で digest が 1 つも動かないこと、生 bag とは fatal で割れること、Stage 2 が Stage 1 から引き継ぐこと、`--no-meta` では引き継げず warn が出ることを確認した。
3. ~~**sf_campaign**~~ ✅（2026-10-07、1 日ぶんで実施）。`--dry-run` が 9 ステップ全部の計画を出すこと、手元の生 mcap で 9 ステップが通ること、冪等であること、SIGTERM で kill しても再開できること、`--redo` が実際にやり直すことを確認した（下の §本体の検証）。**残るのは実データでの 3 日間**（webauto からのダウンロードを含む通し）。
4. 3 日分を通したら、`campaign_report.md` と `issues.jsonl` をユーザーと読み合わせてから、期間全体に広げる。
