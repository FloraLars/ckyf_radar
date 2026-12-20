from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def cameras(context):
    debug = LaunchConfiguration("debug").perform(context)
    detect = LaunchConfiguration("detect").perform(context) == "true"
    folder = Path(LaunchConfiguration("model_dir").perform(context)).expanduser()
    armor = detect and LaunchConfiguration("armor").perform(context) == "true"
    extra = [str(Path(LaunchConfiguration(key).perform(context)).expanduser())
             for key in ("armor_engine", "digit_model")] if armor else []
    params = [{"blue": LaunchConfiguration("blue").perform(context) == "true"}]
    nodes = []
    for role in ("main", "aux0", "aux1"):
        model = folder / ("car_1280.engine" if role == "main" else "car_640.engine")
        nodes.append(Node(package="hik_camera", executable="hik_camera_node",
                          parameters=params,
                          arguments=[role, debug, str(model) if detect else "off", *extra],
                          output="screen"))
    if detect and LaunchConfiguration("receiver").perform(context) == "true":
        nodes.append(Node(package="position_buffer", executable="position_receiver",
                          parameters=params, output="screen"))
    return nodes


def generate_launch_description():
    models = Path(get_package_share_directory("hik_camera")) / "models"
    return LaunchDescription([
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
