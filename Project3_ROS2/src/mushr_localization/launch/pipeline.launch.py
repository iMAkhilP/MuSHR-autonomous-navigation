from shlex import quote

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def start(context):
    interpreter = LaunchConfiguration("sim_python").perform(context)
    if not interpreter:
        raise RuntimeError("Source scripts/bridge_env.bash or pass sim_python")
    config = LaunchConfiguration("config")
    reliability = LaunchConfiguration("reliable_sensors")
    parameters = [config, {"reliable_sensors": ParameterValue(reliability, value_type=bool)}]
    nodes = [
        Node(package="mushr_localization", executable=name, prefix=[quote(interpreter)],
             parameters=parameters, output="screen",
             additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"})
        for name in ("wheel_odometry", "localization", "rgb_perception")
    ]
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mushr_mujoco_bridge"), "launch", "bridge.launch.py"])),
        launch_arguments={"config": LaunchConfiguration("bridge_config"),
                          "sim_python": interpreter, "reliable_sensors": reliability}.items(),
    )
    ready = ExecuteProcess(
        cmd=[interpreter, "-m", "mushr_localization.startup"],
        condition=IfCondition(LaunchConfiguration("with_bridge")),
        name="wait_for_sensor_subscribers", output="screen",
    )

    def after_discovery(event, context):
        if context.is_shutdown:
            return []
        if event.returncode == 0:
            return [bridge]
        return [EmitEvent(event=Shutdown(reason="Localization sensor subscribers did not become ready"))]

    return [RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=after_discovery)), *nodes, ready]


def generate_launch_description():
    def default(package, name):
        return PathJoinSubstitution([FindPackageShare(package), "config", name])

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default("mushr_localization", "pipeline.yaml")),
        DeclareLaunchArgument("bridge_config", default_value=default("mushr_mujoco_bridge", "bridge.yaml")),
        DeclareLaunchArgument("with_bridge", default_value="true"),
        DeclareLaunchArgument("reliable_sensors", default_value="true"),
        DeclareLaunchArgument("sim_python", default_value=EnvironmentVariable("MUSHR_SIM_PYTHON", default_value="")),
        OpaqueFunction(function=start),
    ])
