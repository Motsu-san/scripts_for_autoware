# scripts_for_autoware

Autoware の開発・評価(主に Localization 周り)で使う自作スクリプト集。

rosbag を再生した Localization のリプレイ・評価、NDT 姿勢のばらつき測定、オドメトリ較正、rosbag / 点群の各種変換など、開発中に繰り返し使うツールをまとめている。

> 各ツールの細かい使い方は、それぞれのディレクトリ内の README / ドキュメント(下表のリンク)を参照。ここではリポジトリ全体の概要のみを示す。

## ディレクトリ構成

| パス | 概要 |
|------|------|
| [`launch_replay_localization/`](launch_replay_localization/README.md) | 録画済み rosbag を再生して Localization(NDT / EKF)をリプレイ・評価する `launch_autoware.sh` 一式 |
| [`launch_unified_localization/`](launch_unified_localization/) | `unified_localization`(NDT+EKF を 1 ノード化)専用のランチスクリプト |
| [`measure_ndt_pose_mean/`](measure_ndt_pose_mean/) | direct NDT を複数回実行し、姿勢の平均・ばらつきを測定するツール |
| [`compare_mean_pose/`](compare_mean_pose/) | 測定した平均姿勢 YAML 同士を比較 |
| [`fine_tune_odom_calibration/`](fine_tune_odom_calibration/) | rosbag からオドメトリ(車速・角速度)較正値を推定・適用 |
| [`track_speed_scale_factor/`](track_speed_scale_factor/README.md) | 地図上の固定区間で車速 SF を走行ごとに測り、基準との差を判定して書き換えを提案・記録するオフラインパイプライン（**移設済み・更新停止**。[下記](#車速-sf-の場所依存性解析)参照） |
| [`analyze_speed_scale_place_dependency/`](analyze_speed_scale_place_dependency/README.md) | 推定車速 SF の場所依存性を XY 地図上で可視化し、走行間再現性で定量化 |
| [`ndt_direct_measure`](https://github.com/Motsu-san/autoware_tools/tree/feat/add_1_shot_ndt_scan_matcher/localization/ndt_direct_measure)(本リポジトリ外) | direct NDT align を直接実行する C++ パッケージ(上記測定ツールが利用)。autoware_tools の `localization/ndt_direct_measure` にあり、ワークスペースでは `src/tools/localization/ndt_direct_measure` |
| [`py/`](py/) | rosbag / 点群 / 診断まわりの Python ユーティリティ群 |
| [`sh/`](sh/) | rosbag マージ・再生・DLR 実行・ビルドなどの補助シェルスクリプト群 |
| [`docs/`](docs/) | 手順ドキュメント |
| [`docs/localization/`](docs/localization/README.md) | 車速 SF（`autoware_speed_scale_estimator`）検討資料一式 — 報告資料・個別調査・σ_run 実測・Phase A/B/C 実行記録（**移設済み・更新停止**） |

## 主なツール

### Localization リプレイ・評価

| ツール | 説明 |
|--------|------|
| [`launch_replay_localization/`](launch_replay_localization/README.md) | rosbag 再生 → Autoware 起動 → 初期位置設定 → 出力録画 / RViz 録画までを統括 |
| [`sh/launch_unified_localization.sh`](sh/launch_unified_localization.sh) | `unified_localization` 専用ランチ |
| [`docs/run_deviation_estimator_with_bag.md`](docs/run_deviation_estimator_with_bag.md) | rosbag 再生による車速・角速度パラメータ推定手順 |
| [`sh/batch_replay.sh`](sh/batch_replay.sh) / [`sh/batch_compare_localization.sh`](sh/batch_compare_localization.sh) | 複数構成をまとめて再生・比較 |
| [`py/compare_replay_vs_recorded.py`](py/compare_replay_vs_recorded.py) | 1 本の録画 bag（`TOPIC_TYPE=output`）内で、再生出力と当時の出力（`*_recorded`）の位置姿勢差を車両座標系（縦・横・高さ・roll/pitch/yaw）で評価し、CSV と図を出力 |
| [`sh/DLR_command*.sh`](sh/) / [`sh/download_dlr_results.sh`](sh/download_dlr_results.sh) | `driving_log_replayer` の実行・結果ダウンロード |

### NDT 姿勢測定・比較

| ツール | 説明 |
|--------|------|
| [`measure_ndt_pose_mean/measure_ndt_pose_mean.md`](measure_ndt_pose_mean/measure_ndt_pose_mean.md) | direct NDT を N 回実行し平均 pose・ばらつきを出力 |
| [`measure_ndt_pose_mean/measure_ndt_direct.md`](measure_ndt_pose_mean/measure_ndt_direct.md) | `convergence_evaluator` 方式の direct NDT align(1 時刻・1 点群) |
| [`compare_mean_pose/`](compare_mean_pose/) | 平均姿勢 YAML 同士の差分比較 |

### オドメトリ較正

| ツール | 説明 |
|--------|------|
| [`fine_tune_odom_calibration/`](fine_tune_odom_calibration/) | rosbag から車速係数・角速度オフセット等を推定し設定へ適用 |

### 車速 SF の場所依存性解析

> `track_speed_scale_factor/` と `docs/localization/` は [tier4/track_speed_scale_factor](https://github.com/tier4/track_speed_scale_factor) に移設した（資料は移設先の `docs/`）。ここに残っているのは移設前のスナップショットで、今後は更新しない。

| ツール | 説明 |
|--------|------|
| [`track_speed_scale_factor/`](track_speed_scale_factor/README.md) | 固定区間での SF 測定（区間抽出 Stage A/B → 走行ごとの観測量 Stage 1/2 → 判定・提案・適用 Stage 3）。判定の履歴は追記専用の台帳に残る |
| [`analyze_speed_scale_place_dependency/`](analyze_speed_scale_place_dependency/README.md) | `autoware_speed_scale_estimator` の推定 SF を XY 地図に描き、2 走行の一致度 (ICC・置換検定) で場所固定性を検定。交絡因子回帰・空間相関長 L_corr・`v_wheel` サンプリング不整合の検証まで、1 ファイルのインタラクティブ HTML に出力 |
| [`docs/localization/`](docs/localization/README.md) | 上記ツールを用いた検討の資料一式。報告資料、要因別検証（空気圧・気温・摩耗・積載）、σ_run 実測手順と実施記録、Phase A/B/C の計画・記録 |

### rosbag ユーティリティ(`py/`, `sh/`)

| ツール | 説明 |
|--------|------|
| [`py/filter_rosbag_exclude_topics.py`](py/filter_rosbag_exclude_topics.py) | 指定トピックを除外した rosbag2 の複製を作成 |
| [`py/merge_rosbag_topic.py`](py/merge_rosbag_topic.py) | 別 rosbag から特定トピックをリマップして追加 |
| [`py/inject_tf_static_from_bag.py`](py/inject_tf_static_from_bag.py) | 別 bag から `/tf_static` を取り出し先頭時刻に合わせて注入 |
| [`py/rewrite_bag_timestamps.py`](py/rewrite_bag_timestamps.py) | `header.stamp` を bag のタイムスタンプで上書き |
| [`py/convert_pointcloud_type.py`](py/convert_pointcloud_type_README.md) | PointCloud2 レイアウト変換(Autoware pointcloud_preprocessor 互換) |
| [`py/extract_cropped_pointcloud.py`](py/extract_cropped_pointcloud_README.md) | 指定ボックス領域で点群をクロップして抽出 |
| [`sh/merge_rosbag.sh`](sh/merge_rosbag.sh) / [`sh/merge_many_rosbag.sh`](sh/merge_many_rosbag.sh) | rosbag のマージ |
| [`sh/merge_pcd_maps.sh`](sh/merge_pcd_maps.sh) | PCD 地図のマージ |
| [`sh/play_mcap_with_rviz.sh`](sh/play_mcap_with_rviz.sh) | MCAP を再生して RViz で可視化 |

### 診断・チェック(`py/`, `sh/`)

| ツール | 説明 |
|--------|------|
| [`py/check_ekf_diagnostics_frequency.py`](py/check_ekf_diagnostics_frequency.py) | EKF localizer の diagnostics publish 頻度をチェック |
| [`py/check_ekf_diagnostics_stamp_delta.py`](py/check_ekf_diagnostics_stamp_delta.py) | `/diagnostics` の stream ごとの stamp 間隔を表示 |
| [`py/compare_localization_diff.py`](py/compare_localization_diff.py) | Localization 結果の差分比較 |
| [`py/timestamp_checker.py`](py/timestamp_checker.py) / [`sh/timestamp_checker.sh`](sh/timestamp_checker.sh) | トピックのタイムスタンプ確認 |
| [`sh/check_direct_auto_conflict.sh`](sh/check_direct_auto_conflict.sh) | DIRECT / AUTO モードの同時実行を検出 |
| [`sh/search_ndt_crash_detailed.sh`](sh/search_ndt_crash_detailed.sh) | `ndt_scan_matcher` クラッシュの詳細検索 |

### その他

| ツール | 説明 |
|--------|------|
| [`py/extract_vehicle_configs.py`](py/extract_vehicle_configs.py) | launch ログから車両モデル / ID / センサモデルの組を抽出 |
| [`py/make_pointcloud_map_metadata.py`](py/make_pointcloud_map_metadata.py) | 点群地図の metadata 生成 |
| [`py/pose_publisher.py`](py/pose_publisher.py) | YAML の固定 pose を可視化用に publish |
| [`sh/build_commands.sh`](sh/build_commands.sh) | リポジトリ管理・ビルド用コマンド集 |
| [`sh/iv_to_auto.sh`](sh/iv_to_auto.sh) | AutowareIV → Autoware への変換補助 |
