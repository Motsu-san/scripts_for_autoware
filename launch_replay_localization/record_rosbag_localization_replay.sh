#!/bin/bash

# 使用方法: ./record_rosbag_localization_replay.sh <SAVE_DIR> [TOPIC_TYPE]
# TOPIC_TYPE: default, lidar-marker, full-sensing, pose-comparison, convergence, occlusion
# デフォルト: default

SAVE_DIR=$1
TOPIC_TYPE=${2:-default}

# SAVE_DIRが既に存在する場合は削除(ros2 bag recordが既存ディレクトリを許可しない場合があるため)
if [ -d "$SAVE_DIR" ]; then
    echo "Warning: SAVE_DIR already exists, removing: $SAVE_DIR"
    rm -rf "$SAVE_DIR"
fi

# 引数チェック
if [ -z "$SAVE_DIR" ]; then
    echo "Error: SAVE_DIR is required"
    echo "Usage: $0 <SAVE_DIR> [TOPIC_TYPE]"
    echo "  TOPIC_TYPE: default, concatenated_only, concatenated_output, calibration, lidar-marker_replay, full-sensing_replay, output, output_pose_mean, output_lidar-marker, convergence, occlusion, output_localization_evaluation_scrpts"
    exit 1
fi

# トピックリストの選択
# 入力 bag に当時の localization 出力が入っていると、lib/playback.sh が再生時に *_recorded へ
# remap する(REMAP_RECORDED_OUTPUT)。output 系ではそれも録っておき、再生結果 bag 1 本で
# 当時 vs 今を比較できるようにする(入力 bag に無ければ何も記録されないだけ)。
# /diagnostics_recorded は容量が大きいので入れない。
RECORDED_REFERENCE_TOPICS=(
  /localization/kinematic_state_recorded
  /localization/pose_estimator/pose_with_covariance_recorded
  /localization/pose_estimator/transform_probability_recorded
  /localization/pose_estimator/nearest_voxel_transformation_likelihood_recorded
  /localization/pose_estimator/iteration_num_recorded
  /localization/pose_estimator/exe_time_ms_recorded
  /localization/pose_twist_fusion_filter/biased_pose_with_covariance_recorded
)

case "$TOPIC_TYPE" in
    "default")
        # For localization replay (Default)
        TOPICS=(
          /sensing/lidar/concatenated/pointcloud \
          /sensing/imu/imu_data \
          /vehicle/status/velocity_status \
          /sensing/gnss/pose_with_covariance \
          /tf_static
        )
        ;;
    "concatenated_only")
        # For localization replay (only concatenated pointcloud )
        TOPICS=(
          /sensing/lidar/concatenated/pointcloud \
          /vehicle/status/velocity_status \
          /sensing/imu/tamagawa/imu_raw \
          /sensing/lidar/front_center/livox/imu \
          /sensing/gnss/septentrio/nav_sat_fix \
          /sensing/gnss/ublox/nav_sat_fix \
          /tf_static \
          /clock
        )
        ;;
    "concatenated_output")
        # concatenated_only + localization outputs: the recorded bag can be both a replay
        # input (measure_ndt_pose_mean) and a source for extract_area_scenes.py
        # (velocity_status + EKF pose + NDT pose). /diagnostics is left out (too large).
        # *_recorded is NOT added: when this bag is replayed later, its /localization/* are
        # remapped to *_recorded and would collide with the vehicle's *_recorded topics.
        TOPICS=(
          /sensing/lidar/concatenated/pointcloud \
          /vehicle/status/velocity_status \
          /sensing/imu/tamagawa/imu_raw \
          /sensing/lidar/front_center/livox/imu \
          /sensing/gnss/septentrio/nav_sat_fix \
          /sensing/gnss/ublox/nav_sat_fix \
          /tf_static \
          /localization/pose_with_covariance \
          /localization/kinematic_state \
          /localization/pose_estimator/pose \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_estimator/nearest_voxel_transformation_likelihood \
          /localization/pose_estimator/transform_probability \
          /localization/pose_estimator/iteration_num \
          /localization/pose_estimator/exe_time_ms \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /clock
        )
        ;;
    "calibration")
        # オドメトリ調整(POSE_SOURCE_ID=99、または 0 + environment_adaptor): EKF pose + 車速・IMU + environment_id
        TOPICS=(
          /vehicle/status/velocity_status \
          /sensing/imu/tamagawa/imu_raw \
          /sensing/lidar/front_center/livox/imu \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /localization/environment_adaptor/debug/environment_id \
          /tf_static \
          /clock
        )
        ;;
    "lidar-marker_replay")
        # For localization replay (For lidar-marker without sensing components)
        TOPICS=(
          /localization/util/downsample/pointcloud \
          /sensing/lidar/top_left/rectified/pointcloud_ex \
          /sensing/lidar/top_right/rectified/pointcloud_ex \
          /sensing/lidar/front_lower/rectified/pointcloud_ex \
          /sensing/lidar/top_left_lower/rectified/pointcloud_ex \
          /sensing/lidar/top_right_lower/rectified/pointcloud_ex \
          /sensing/imu/imu_data \
          /sensing/vehicle_velocity_converter/twist_with_covariance \
          /sensing/gnss/pose_with_covariance \
          /tf_static \
          /clock
        )
        ;;
    "full-sensing_replay")
        # For localization replay (with full sensing components)
        TOPICS=(
          /sensing/lidar/top/velodyne_packets \
          /sensing/lidar/top/pandar_packets \
          /sensing/lidar/top_left_lower/pandar_packets \
          /sensing/lidar/top_left/pandar_packets \
          /sensing/lidar/top_right_lower/pandar_packet \
          /sensing/lidar/top_right/pandar_packets \
          /sensing/lidar/front/pandar_packets \
          /sensing/lidar/front_upper/pandar_packets \
          /sensing/lidar/front_lower/pandar_packets \
          /sensing/lidar/front_center/pandar_packets \
          /sensing/lidar/front_right/pandar_packets \
          /sensing/lidar/front_left/pandar_packets \
          /sensing/lidar/rear/pandar_packets \
          /sensing/lidar/rear_upper/pandar_packets \
          /sensing/lidar/rear_lower/pandar_packets \
          /sensing/lidar/rear_center/pandar_packets \
          /sensing/lidar/left_upper/pandar_packets \
          /sensing/lidar/left_lower/pandar_packets \
          /sensing/lidar/right_upper/pandar_packets \
          /sensing/lidar/right_lower/pandar_packets \
          /sensing/lidar/side_right/pandar_packets \
          /sensing/lidar/side_left/pandar_packets \
          /vehicle/status/steering_status \
          /vehicle/status/velocity_status \
          /sensing/imu/tamagawa/imu_raw \
          /sensing/lidar/front_center/livox/imu \
          /sensing/gnss/septentrio/nav_sat_fix \
          /sensing/gnss/ublox/nav_sat_fix \
          /tf_static \
          /clock
        )
        ;;
    "output")
        TOPICS=(
          /diagnostics \
          /localization/kinematic_state \
          /localization/pose_estimator/exe_time_ms \
          /localization/pose_estimator/iteration_num \
          /localization/pose_estimator/pose \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_estimator/transform_probability \
          /localization/pose_estimator/nearest_voxel_transformation_likelihood \
          /localization/pose_estimator/initial_to_result_relative_pose \
          /localization/pose_estimator/ndt_marker \
          /localization/pose_twist_fusion_filter/pose \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /localization/pose_twist_fusion_filter/kinematic_state \
          /localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose \
          /clock
        )
        ;;
    "output_pose_mean")
        # output に /localization/util/downsample/pointcloud を追加(複数回再生・平均姿勢評価用)
        TOPICS=(
          /diagnostics \
          /localization/kinematic_state \
          /localization/pose_estimator/exe_time_ms \
          /localization/pose_estimator/iteration_num \
          /localization/pose_estimator/pose \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_estimator/transform_probability \
          /localization/pose_estimator/nearest_voxel_transformation_likelihood \
          /localization/pose_estimator/initial_to_result_relative_pose \
          /localization/pose_estimator/ndt_marker \
          /localization/pose_twist_fusion_filter/pose \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /localization/pose_twist_fusion_filter/kinematic_state \
          /localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose \
          /localization/util/downsample/pointcloud \
          /clock
        )
        ;;
    "output_lidar-marker")
        # For pose comparison evaluation on lidar_marker_localizer
        TOPICS=(
          /diagnostics \
          /localization/kinematic_state \
          /localization/pose_estimator/exe_time_ms \
          /localization/pose_estimator/iteration_num \
          /localization/pose_estimator/pose \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_estimator/transform_probability \
          /localization/pose_estimator/nearest_voxel_transformation_likelihood \
          /localization/pose_estimator/initial_to_result_relative_pose \
          /localization/pose_estimator/ndt_marker \
          /localization/pose_twist_fusion_filter/pose \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /localization/pose_twist_fusion_filter/kinematic_state \
          /localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose \
          /localization/pose_estimator/lidar_marker_localizer/top_left/lidar_marker_localizer/debug/pose_with_covariance \
          /clock
        )
        ;;
    "convergence")
        # For convergence evaluation / For fluctuation evaluation
        TOPICS=(
          /diagnostics \
          /localization/util/downsample/pointcloud \
          /localization/pose_estimator/pose \
          /localization/twist_estimator/twist_with_covariance \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /clock
        )
        ;;
    "occlusion")
        # For occlusion adding
        TOPICS=(
          /sensing/imu/tamagawa/imu_raw \
          /sensing/gnss/ublox/fix_velocity \
          /sensing/gnss/ublox/nav_sat_fix \
          /sensing/gnss/ublox/navpvt \
          /vehicle/status/velocity_status \
          /sensing/lidar/top/pointcloud_raw_ex \
          /tf_static \
          /localization/pose_twist_fusion_filter/biased_pose_with_covariance \
          /clock
        )
        ;;
    "output_localization_evaluation_scrpts")
        # For localization evaluation scripts
        # https://github.com/autowarefoundation/autoware_tools/tree/main/localization/autoware_localization_evaluation_scripts
        TOPICS=(
          /localization/pose_estimator/ndt_marker \
          /localization/pose_estimator/initial_to_result_relative_pose \
          /localization/pose_estimator/pose \
          /localization/pose_estimator/pose_with_covariance \
          /localization/pose_estimator/iteration_num \
          /localization/pose_estimator/nearest_voxel_transformation_likelihood \
          /diagnostics \
          /localization/util/downsample/pointcloud \
          /system/processing_time_checker/metrics \
          /localization/pose_estimator/points_aligned \
          /map/vector_map_marker \
          /driving_log_replayer/localization/results \
          /localization/reference_kinematic_state \
          /map/pointcloud_map \
          /tf \
          /localization/kinematic_state \
          /localization/pose_estimator/transform_probability \
          /localization/acceleration \
          /localization/pose_estimator/exe_time_ms \
          /clock
        )
        ;;
    "speed_scale_estimator_evaluation")
        # For speed scale estimator evaluation script
        TOPICS=(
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
          /diagnostics \
          /tf_static \
          /clock
        )
        ;;
    *)
        echo "Error: Unknown TOPIC_TYPE: $TOPIC_TYPE"
        echo "Available types: default, concatenated_only, concatenated_output, calibration, lidar-marker_replay, full-sensing_replay, output, output_pose_mean, output_lidar-marker, convergence, occlusion, output_localization_evaluation_scrpts"
        exit 1
        ;;
esac

case "$TOPIC_TYPE" in
    output|output_pose_mean|output_lidar-marker)
        TOPICS+=("${RECORDED_REFERENCE_TOPICS[@]}")
        ;;
esac

echo "Recording rosbag to: $SAVE_DIR"
echo "Topic type: $TOPIC_TYPE"
echo "Topics: ${TOPICS[*]}"

# exec: ラッパ PID がそのまま ros2 bag record になり、親からの SIGINT が確実に届く
exec ros2 bag record -o "$SAVE_DIR" --use-sim-time "${TOPICS[@]}"
