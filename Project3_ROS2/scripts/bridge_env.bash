# Source from Bash. Colcon and ros2 retain the Ubuntu system interpreter.
_mushr_activate() {
    local root prefix dep package interpreter runtime
    root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || return
    runtime="$(realpath -m -- "${MUSHR_RUNTIME_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/mushr-project3}")" || return
    interpreter="$(realpath -ms -- "${MUSHR_SIM_PYTHON:-$runtime/venv/bin/python}")" || return
    if [[ ! -f "$interpreter" || ! -x "$interpreter" ]]; then
        printf 'MuSHR simulation Python is missing or not executable: %s\nRun bash scripts/setup_runtime.bash, or set MUSHR_SIM_PYTHON to an installed Python 3.12 environment.\n' "$interpreter" >&2
        return 1
    fi
    for package in mushr_mujoco_bridge mushr_localization mushr_autonomy; do
        if [[ ! -f "$runtime/install/$package/share/ament_index/resource_index/packages/$package" ]]; then
            printf 'MuSHR ROS package %s is missing from %s/install. Run bash scripts/setup_runtime.bash with this MUSHR_RUNTIME_DIR.\n' "$package" "$runtime" >&2
            return 1
        fi
    done
    if [[ ! -r "$runtime/install/local_setup.bash" ]]; then
        printf 'MuSHR ROS overlay setup is missing: %s/install/local_setup.bash\n' "$runtime" >&2
        return 1
    fi
    source "$root/.vscode/ros-jazzy.bash" || return
    [[ "${ROS_DISTRO:-}" == jazzy ]] || return 1
    for dep in ackermann vision; do
        prefix="$runtime/ros-deps/$dep/opt/ros/jazzy"
        if [[ -d "$prefix/share/ament_index" ]]; then
            export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}"
            export PYTHONPATH="$prefix/lib/python3.12/site-packages:${PYTHONPATH:-}"
            export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
        fi
    done
    source "$runtime/install/local_setup.bash" || return
    export MUSHR_RUNTIME_DIR="$runtime"
    export MUSHR_WORKSPACE="$root/dependencies/mushr_core_linux"
    export MUSHR_SIM_PYTHON="$interpreter"
    MUSHR_OUTPUT_DIR="$(realpath -m -- "${MUSHR_OUTPUT_DIR:-$runtime/outputs}")" || return
    export MUSHR_OUTPUT_DIR
    case "${ROS_LOG_DIR:-}" in
        "$MUSHR_OUTPUT_DIR"/*) ;;
        *) export ROS_LOG_DIR="$MUSHR_OUTPUT_DIR/ros_logs" ;;
    esac
    export ROS_HOME="${ROS_HOME:-$runtime/ros}"
    export XDG_CACHE_HOME="${XDG_CACHE_HOME:-$runtime/cache}"
    export MPLCONFIGDIR="$runtime/cache/matplotlib"
    export PYTHONDONTWRITEBYTECODE=1
}
_mushr_activate
