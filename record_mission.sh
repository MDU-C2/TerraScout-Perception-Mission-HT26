#!/usr/bin/env bash
# To record:
# cp record_mission.sh .sage/run/1/
# make shell TARGET=terrascout-physical
# bash /run/sage/record_mission.sh <mission_name>

set -euo pipefail

NAMESPACE="terrascout1"
BAG_NAME="${1:-mission_$(date +%Y%m%d_%H%M%S)}"
RECORDING_DIR="/run/sage/recordings/${NAMESPACE}"

mkdir -p "$RECORDING_DIR"
cd "$RECORDING_DIR"

if [[ -e "$BAG_NAME" ]]; then
    echo "ERROR: Recording '$BAG_NAME' already exists."
    exit 1
fi

TOPICS=(
    # TF and robot description
    tf
    tf_static
    robot_description
    joint_states

    # Localization
    odom
    fixposition/datum
    fixposition/odometry_llh
    fixposition/odometry_enu
    fixposition/fpa/odomstatus
    fast_lio/odometry
    fast_lio/path
    fast_lio/gnss_alignment_smoothed

    # FAST-LIO2 diagnostics
    microstrain/imu/data
    microstrain/ekf/imu/data
    fast_lio/gnss_alignment_candidate
    fast_lio/gnss_alignment_tf_preview

    # Navigation
    global_costmap/costmap
    local_costmap/costmap
    plan
    goal_pose
    cmd_vel
    map

    # Mission
    mission_state
    mission_waypoint_markers
    clicked_point
    waypoints_geo
    keepout_zones_geo
    keepout_zone_marker

    # Perception
    lidar_points_filtered
    tracked_objects
    oakd/detections_image
    oakd/rgb/camera_info
)

# Add namespace to each topic
for i in "${!TOPICS[@]}"; do
    TOPICS[$i]="/${NAMESPACE}/${TOPICS[$i]}"
done

# Global ROS logging topic
TOPICS+=("/rosout")

echo "========================================"
echo "TerraScout mission recording"
echo "========================================"
echo "Recording: ${BAG_NAME}"
echo "Directory: ${RECORDING_DIR}"
echo "Topics:    ${#TOPICS[@]}"
echo "========================================"
echo "Available disk space:"
df -h "$RECORDING_DIR"
echo "========================================"
echo "Press Ctrl+C to stop recording."

exec ros2 bag record \
    -s mcap \
    -o "$BAG_NAME" \
    --topics "${TOPICS[@]}"