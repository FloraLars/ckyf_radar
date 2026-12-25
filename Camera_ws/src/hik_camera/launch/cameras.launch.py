import signal
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_node(arguments, params, retries=3):
    def on_exit(event, context):
        # Only restart segmentation faults. Leave assertion failures visible.
        if event.returncode != -signal.SIGSEGV or context.is_shutdown or not retries:
            return []
        return [TimerAction(period=2.0, actions=[camera_node(arguments, params, retries-1)])]

    return Node(package="hik_camera", executable="hik_camera_node",
                arguments=arguments, parameters=params, output="screen", on_exit=on_exit)


def cameras(context):
    debug = LaunchConfiguration("debug").perform(context)
    detect = LaunchConfiguration("detect").perform(context) == "true"
    folder = Path(LaunchConfiguration("model_dir").perform(context)).expanduser()
    armor = detect and LaunchConfiguration("armor").perform(context) == "true"
    extra = [str(Path(LaunchConfiguration(key).perform(context)).expanduser())
             for key in ("armor_engine", "digit_model")] if armor else []
    params = [{"timing": LaunchConfiguration("timing").perform(context) == "true",
               "blue": LaunchConfiguration("blue").perform(context) == "true"}]
    nodes = []
    for role in ("main", "aux0", "aux1"):
        if LaunchConfiguration(role).perform(context) != "true":
            continue
        model = folder / ("car_1280.engine" if role == "main" else "car_640.engine")
        options = list(params)
        if role == "main":
            options.append({"close_range": LaunchConfiguration("close_range").perform(context) == "true"})
        nodes.append(camera_node([role, debug, str(model) if detect else "off", *extra], options))
    if nodes and detect and LaunchConfiguration("receiver").perform(context) == "true":
        nodes.append(Node(package="position_buffer", executable="position_receiver",
                          parameters=params, output="screen"))
    return nodes


def generate_launch_description():
    models = Path(get_package_share_directory("hik_camera")) / "models"
    return LaunchDescription([
        *[DeclareLaunchArgument(role, default_value="true", choices=["true", "false"])
          for role in ("main", "aux0", "aux1")],
        DeclareLaunchArgument("close_range", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("timing", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("receiver", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("blue", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("debug", default_value="dis_dug", choices=["on_debug", "dis_dug"]),
        DeclareLaunchArgument("detect", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("armor", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("armor_engine", default_value=str(
            models / "armor/armor_best.engine")),
        DeclareLaunchArgument("digit_model", default_value=str(
            models / "digit/digit.engine")),
        DeclareLaunchArgument("model_dir", default_value=str(models / "car")),
        OpaqueFunction(function=cameras),
    ])
