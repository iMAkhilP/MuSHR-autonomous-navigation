#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "$here/../.." && pwd)
if (($# != 2)); then
    printf 'Usage: %s {record|info|play} BAG_DIRECTORY\n' "$0" >&2
    exit 2
fi
source "$root/scripts/bridge_env.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
topics=(
    /clock /joint_states /imu/data /imu/velocity /scan /points /camera/image_raw /camera/camera_info
    /tf /tf_static /wheel/odometry /odometry/filtered /map /perception/lidar/occupied_cells
    /perception/camera/detections /mushr/wheel_radius /mushr/sensor_epoch
    /mushr/autonomy/plan /mushr/autonomy/goal /mushr/autonomy/reference_horizon /mushr/autonomy/prediction
    /mushr/autonomy/status /mushr/autonomy/events /mushr/bridge/diagnostics
    /mushr/localization/diagnostics /mushr/wheel_odometry/diagnostics /mushr/rgb_perception/diagnostics
)
case "$1" in
    record)
        exec ros2 bag record -s mcap -o "$2" --use-sim-time --disable-keyboard-controls -p 50 \
            --qos-profile-overrides-path "$here/bag_qos.yaml" --topics "${topics[@]}" /drive
        ;;
    info)
        exec ros2 bag info "$2"
        ;;
    play)
        export ROS_DOMAIN_ID="${MUSHR_INSPECTION_DOMAIN:-89}"
        # Isolate all replay traffic, including TF and the recorded clock.
        remaps=()
        for topic in "${topics[@]}"; do
            remaps+=("$topic:=/mushr/inspection$topic")
        done
        exec ros2 bag play "$2" --disable-keyboard-controls \
            --qos-profile-overrides-path "$here/bag_qos.yaml" --topics "${topics[@]}" \
            --remap "${remaps[@]}"
        ;;
    *)
        printf 'Unknown bag action %s\n' "$1" >&2
        exit 2
        ;;
esac
