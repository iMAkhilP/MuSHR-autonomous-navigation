# Workspace Bash startup file for the VS Code WSL terminal profile.
# Start with Ubuntu tools and remove inherited Python and ROS overlays.
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:/usr/local/bin:/usr/local/sbin
unset BASH_ENV PYTHONHOME PYTHONPATH VIRTUAL_ENV
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL CONDA_EXE CONDA_PYTHON_EXE
unset LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION

if [[ -r /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
else
    printf 'ROS 2 Jazzy setup is unavailable at /opt/ros/jazzy/setup.bash.\n' >&2
fi
