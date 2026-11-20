#!/bin/bash

launch_autoware_nodes() {
    local _LOCALIZATION_STANDALONE_XML=""
    local _CALL_DIR_LS_XML="$CALL_DIR/install/tier4_localization_launch/share/tier4_localization_launch/launch/localization_standalone.launch.xml"
    if [ -f "$_CALL_DIR_LS_XML" ]; then
        _LOCALIZATION_STANDALONE_XML="$_CALL_DIR_LS_XML"
    else
        local _loc_pkg_prefix
        _loc_pkg_prefix=$(ros2 pkg prefix tier4_localization_launch 2>/dev/null || true)
        if [ -n "$_loc_pkg_prefix" ]; then
            local _pkg_ls_xml="$_loc_pkg_prefix/share/tier4_localization_launch/launch/localization_standalone.launch.xml"
            if [ -f "$_pkg_ls_xml" ]; then
                _LOCALIZATION_STANDALONE_XML="$_pkg_ls_xml"
            fi
        fi
    fi

    if [ -n "$_LOCALIZATION_STANDALONE_XML" ]; then
        echo "Using localization standalone launch (absolute path): $_LOCALIZATION_STANDALONE_XML" | tee -a $LAUNCH_LOG_FILE
        local _LOC_STANDALONE_ARGS=(
            preset:=logging
            map_path:=$MAP_PATH
            vehicle_model:=$VEHICLE_MODEL
            sensor_model:=$SENSOR_MODEL
            gnss_receiver:=$GNSS_RECEIVER
            launch_sensing:=$LAUNCH_SENSING
            launch_api:=$LAUNCH_API
            launch_default_ad_api:=$LAUNCH_DEFAULT_AD_API
            launch_rviz_adaptors:=$LAUNCH_RVIZ_ADAPTORS
            launch_sensing_driver:=$LAUNCH_DRIVER
            use_sim_time:=$USE_SIM_TIME
            rviz:=$RVIZ
            "${_POSE_SOURCE_LAUNCH_ARG[@]}"
        )
        [ -n "$RVIZ_CONFIG" ] && _LOC_STANDALONE_ARGS+=( "rviz_config:=$RVIZ_CONFIG" )
        ros2 launch "$_LOCALIZATION_STANDALONE_XML" "${_LOC_STANDALONE_ARGS[@]}" \
            2>&1 | tee -a $LAUNCH_LOG_FILE &
        unset _LOC_STANDALONE_ARGS
    else
        echo "Info: localization_standalone.launch.xml not found; falling back to autoware_launch logging_simulator.launch.xml" | tee -a $LAUNCH_LOG_FILE
        local _LOGGING_SIM_ARGS=(
            map_path:=$MAP_PATH
            vehicle_model:=$VEHICLE_MODEL
            vehicle_id:=$VEHICLE_ID
            sensor_model:=$SENSOR_MODEL
            launch_driver:=$LAUNCH_DRIVER
            sensing:=$LAUNCH_SENSING
            localization:=$LAUNCH_LOCALIZATION
            perception:=$LAUNCH_PERCEPTION
            planning:=$LAUNCH_PLANNING
            control:=$LAUNCH_CONTROL
            use_sim_time:=$USE_SIM_TIME
            rviz:=$RVIZ
            # is_redundant=auto(level4) だと EKF の trigger_node が service_divider 経由にリマップされるが、
            # logging_simulator(is_multi_domain=false) では generic_service_divider が起動せず応答しなくなるため無効化
            is_redundant:=false
            "${_POSE_SOURCE_LAUNCH_ARG[@]}"
        )
        [ -n "$RVIZ_CONFIG" ] && _LOGGING_SIM_ARGS+=( "rviz_config:=$RVIZ_CONFIG" )
        # 大きな分割地図では全体読み込みが終わるまで差分読み込みサービスが立たず、初期位置の
        # NDT align が "No InputTarget" で失敗するため、既定では全体読み込みを無効化した
        # パラメータに差し替える(MAP_WHOLE_LOAD=true で upstream の設定のまま)。
        local _PCD_LOADER_PARAM="$SCRIPT_DIR/config/pointcloud_map_loader.differential_only.param.yaml"
        if [ "${MAP_WHOLE_LOAD:-false}" != "true" ] && [ -f "$_PCD_LOADER_PARAM" ]; then
            echo "Pointcloud map loader: differential only (MAP_WHOLE_LOAD=true to load the whole map): $_PCD_LOADER_PARAM" | tee -a $LAUNCH_LOG_FILE
            _LOGGING_SIM_ARGS+=( "pointcloud_map_loader_param_path:=$_PCD_LOADER_PARAM" )
        else
            echo "Pointcloud map loader: upstream parameters (whole load enabled)" | tee -a $LAUNCH_LOG_FILE
        fi
        ros2 launch autoware_launch logging_simulator.launch.xml "${_LOGGING_SIM_ARGS[@]}" \
            2>&1 | tee -a $LAUNCH_LOG_FILE &
        unset _LOGGING_SIM_ARGS _PCD_LOADER_PARAM
    fi
    unset _LOCALIZATION_STANDALONE_XML _CALL_DIR_LS_XML _loc_pkg_prefix _pkg_ls_xml _POSE_SOURCE_LAUNCH_ARG

    sleep 3

    echo "Calling trigger_node service..." | tee -a $LAUNCH_LOG_FILE
    # サービスが現れない場合に無言で止まり続けないようタイムアウトを設ける
    local _TRIGGER_TIMEOUT_SEC=60
    timeout "$_TRIGGER_TIMEOUT_SEC" ros2 service call /localization/pose_twist_fusion_filter/trigger_node std_srvs/srv/SetBool "{data: false}" 2>&1 | tee -a $LAUNCH_LOG_FILE
    if [ "${PIPESTATUS[0]}" -ne 0 ]; then
        echo "Warning: trigger_node service call timed out after ${_TRIGGER_TIMEOUT_SEC}s (/localization/pose_twist_fusion_filter/trigger_node not available)" | tee -a $LAUNCH_LOG_FILE >&2
    fi

    sleep 3

    if [ -f "$INITIAL_POSE_YAML" ] && initial_pose_skip_localization "$INITIAL_POSE_YAML"; then
        echo "Info: skip_initial_localization=true in $INITIAL_POSE_YAML -> stopping pose_initializer nodes before rosbag play" | tee -a $LAUNCH_LOG_FILE
        stop_pose_initializer_nodes
    fi
}
