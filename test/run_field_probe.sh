#!/usr/bin/env bash
# Source the local ROS workspace before running. No serial or navigation nodes.
set -e
dir=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
prefix=$(ros2 pkg prefix terrain_analyzer)
log=$(mktemp)
"$prefix/lib/terrain_analyzer/terrain_analyzer_node" --ros-args \
    --params-file "$dir/../config/terrain_analyzer.yaml" -p pointcloud_topic:=/probe_cloud \
    -r /tf:=/field_probe/tf -r /tf_static:=/field_probe/tf_static \
    -r /tunnel_status:=/field_probe/status -r /terrain_filtered_points:=/field_probe/cloud >"$log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
if ! python3 "$dir/field_probe.py" --ros-args -r /tf:=/field_probe/tf -r /tf_static:=/field_probe/tf_static \
    -r /tunnel_status:=/field_probe/status -r /terrain_filtered_points:=/field_probe/cloud; then
    tail -10 "$log"
    exit 1
fi
rm -f "$log"
