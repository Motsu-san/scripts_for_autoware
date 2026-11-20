#!/bin/bash

bag_has_clock_topic() {
    local bag_path="$1"
    ros2 bag info "$bag_path" 2>/dev/null | awk '
        /Topic:[[:space:]]*\/clock[[:space:]]*\|/ { found=1 }
        END { exit(found ? 0 : 1) }
    '
}

bag_has_tf_static_topic() {
    local bag_path="$1"
    ros2 bag info "$bag_path" 2>/dev/null | awk '
        /Topic:[[:space:]]*\/tf_static[[:space:]]*\|/ { found=1 }
        END { exit(found ? 0 : 1) }
    '
}

# Recorded localization outputs that collide with the live Autoware graph when replayed.
# Prints one "OLD:=OLD<suffix>" rule per line (nothing if the bag has none).
#   include: /localization/* and /diagnostics
#   exclude: /localization/util/* (e.g. downsample/pointcloud is the NDT *input* in lidar-marker_replay bags)
# Both can be overridden with RECORDED_OUTPUT_TOPIC_REGEX / RECORDED_OUTPUT_EXCLUDE_REGEX (awk ERE).
# NOTE: ros2 bag play --remap is nargs='+' in Humble. Repeating "--remap X --remap Y" keeps only Y,
#       so pass every rule after a single --remap.
RECORDED_OUTPUT_TOPIC_REGEX="${RECORDED_OUTPUT_TOPIC_REGEX:-^/localization/|^/diagnostics\$}"
RECORDED_OUTPUT_EXCLUDE_REGEX="${RECORDED_OUTPUT_EXCLUDE_REGEX:-^/localization/util/}"

# Reads topic names (one per line) on stdin and prints "OLD:=OLD<suffix>" for the ones
# matching RECORDED_OUTPUT_TOPIC_REGEX and not RECORDED_OUTPUT_EXCLUDE_REGEX.
recorded_output_remaps_from_topics() {
    local suffix="${1:-_recorded}"
    awk -v re="$RECORDED_OUTPUT_TOPIC_REGEX" -v ex="$RECORDED_OUTPUT_EXCLUDE_REGEX" -v sfx="$suffix" '
        {
            t = $1
            if (t == "" || t !~ re) next
            if (ex != "" && t ~ ex) next
            if (substr(t, length(t) - length(sfx) + 1) == sfx) next
            if (t in seen) next
            seen[t] = 1
            print t ":=" t sfx
        }
    '
}

# Same rules, applied to the topics stored in a bag.
bag_recorded_output_remaps() {
    local bag_path="$1"
    local suffix="${2:-_recorded}"
    ros2 bag info "$bag_path" 2>/dev/null \
        | awk 'match($0, /Topic:[[:space:]]*[^[:space:]|]+/) {
                   t = substr($0, RSTART, RLENGTH); sub(/^Topic:[[:space:]]*/, "", t); print t
               }' \
        | recorded_output_remaps_from_topics "$suffix"
}
