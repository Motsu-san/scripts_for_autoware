"""sfagg — 車速 SF オフライン集計・判定ツールの共通パッケージ。

設計: docs/localization/sigma_run/speed_scale_estimator_offline_aggregation.md

ROS (rosbag2_py / rclpy / rosidl_runtime_py) を import するのは `sfagg.bagio` **だけ**。
Stage 2 / Stage 3 は numpy + pandas + PyYAML だけで動く。
"""

__all__ = ["aggregate", "bagio", "config", "debug_info", "decide", "environment",
           "ledger", "observable", "pathqc", "proposal", "report", "sections",
           "stats", "traffic"]
