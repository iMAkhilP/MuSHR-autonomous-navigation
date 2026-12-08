from shlex import quote

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def start_bridge(context):
    interpreter = LaunchConfiguration("sim_python").perform(context)
    if not interpreter:
        raise RuntimeError("Set MUSHR_SIM_PYTHON by sourcing scripts/bridge_env.bash, or pass sim_python")
    return [Node(
        package="mushr_mujoco_bridge",
        executable="bridge",
        prefix=[quote(interpreter)],
        output="screen",
        parameters=[LaunchConfiguration("config"), {
            "reliable_sensors": ParameterValue(LaunchConfiguration("reliable_sensors"), value_type=bool),
        }],
        additional_env={
            "MUJOCO_GL": "egl",
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "MESA_SHADER_CACHE_DISABLE": "true",
            "LP_NUM_THREADS": "2",
            "OPENBLAS_NUM_THREADS": "1",
            "OMP_NUM_THREADS": "1",
        },
    )]


def generate_launch_description():
    default_config = PathJoinSubstitution([FindPackageShare("mushr_mujoco_bridge"), "config", "bridge.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("sim_python", default_value=EnvironmentVariable("MUSHR_SIM_PYTHON", default_value="")),
        DeclareLaunchArgument("reliable_sensors", default_value="false"),
        OpaqueFunction(function=start_bridge),
    ])
