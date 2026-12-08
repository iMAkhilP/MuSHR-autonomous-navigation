from shlex import quote

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def start(context):
    interpreter = LaunchConfiguration("sim_python").perform(context)
    if not interpreter:
        raise RuntimeError("Source scripts/bridge_env.bash or pass sim_python")
    autonomy = Node(
        package="mushr_autonomy", executable="autonomy", prefix=[quote(interpreter)], output="screen",
        parameters=[LaunchConfiguration("config"), {
            "enabled": ParameterValue(LaunchConfiguration("enabled"), value_type=bool),
        }],
        additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"},
    )
    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mushr_localization"), "launch", "pipeline.launch.py"])),
        launch_arguments={
            "config": LaunchConfiguration("localization_config"),
            "bridge_config": LaunchConfiguration("bridge_config"),
            "sim_python": interpreter,
        }.items(),
    )
    return [autonomy, pipeline]


def generate_launch_description():
    def config(name):
        return PathJoinSubstitution([FindPackageShare("mushr_autonomy"), "config", name + ".yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config("autonomy")),
        DeclareLaunchArgument("localization_config", default_value=config("localization")),
        DeclareLaunchArgument("bridge_config", default_value=config("bridge")),
        DeclareLaunchArgument("enabled", default_value="false"),
        DeclareLaunchArgument("sim_python", default_value=EnvironmentVariable("MUSHR_SIM_PYTHON", default_value="")),
        OpaqueFunction(function=start),
    ])
