#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
runtime="$(realpath -m -- "${MUSHR_RUNTIME_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/mushr-project3}")"
case "$runtime" in
    "$root"|"$root"/*)
        printf 'Choose a MUSHR_RUNTIME_DIR outside the source checkout: %s\n' "$root" >&2
        exit 1
        ;;
esac
source "$root/.vscode/ros-jazzy.bash"
if [[ "${ROS_DISTRO:-}" != jazzy ]] || ! command -v colcon >/dev/null; then
    printf 'Install ROS 2 Jazzy and the Colcon development tools listed in README.md.\n' >&2
    exit 1
fi

core="$root/dependencies/mushr_core_linux"
(cd "$core" && sha256sum --strict --quiet -c SHA256SUMS)
mkdir -p -- "$runtime"
cd "$runtime"
export COLCON_HOME="$runtime/colcon" PYTHONDONTWRITEBYTECODE=1
export XDG_CACHE_HOME="$runtime/cache"
/usr/bin/python3 -m venv "$runtime/venv"
python="$runtime/venv/bin/python"
"$python" -m pip --disable-pip-version-check install --only-binary=:all: -r "$core/requirements-linux-py312.txt"

# Setuptools writes build and package metadata next to the files it builds.
core_build="$(mktemp -d "$runtime/core-build.XXXXXXXX")"
trap 'rm -rf -- "$core_build"' EXIT
cp -a -- "$core/pyproject.toml" "$core/src" "$core_build/"
"$python" -m pip --disable-pip-version-check install --no-deps --no-build-isolation "$core_build"
"$python" -m pip --disable-pip-version-check check

colcon --log-base "$runtime/log" build --base-paths "$root/src" \
    --build-base "$runtime/build" --install-base "$runtime/install" \
    --packages-select mushr_mujoco_bridge mushr_localization mushr_autonomy --executor sequential

export MUSHR_RUNTIME_DIR="$runtime" MUSHR_SIM_PYTHON="$python"
source "$root/scripts/bridge_env.bash"
if ! "$python" -c 'import ackermann_msgs.msg, rclpy, rosbag2_py, vision_msgs.msg'; then
    printf 'Check the Jazzy message and rosbag2 prerequisites in README.md.\n' >&2
    exit 1
fi
printf 'Runtime installed at %s\nSource scripts/bridge_env.bash from the checkout to activate it.\n' "$runtime"
