# Launch syncai_camera_feeder: one node per camera of the robot model, under <robot_id>/<camera>.
#
# robot_id and robot_model are read from the system config INI at launch time. TF frame names are
# not namespaced by ROS, so frame_id is prefixed with robot_id here.

import configparser
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Absolute path so the INI resolves no matter what cwd the launch is started from. ~/robot_ws is
# the workspace inside the robot container, where docker-compose bind-mounts the per-robot instance
# INI over config/system.ini.
DEFAULT_SYSTEM_INI = os.path.expanduser("~/robot_ws/config/system.ini")
DEFAULT_CALIBRATION_DIR = os.path.expanduser("~/robot_ws/config/calibration")
FALLBACK_ROBOT_ID = "default_robot"
FALLBACK_ROBOT_MODEL = "g23"
# Every model's cameras: one node each, under its own namespace and with its own
# params/models/<model>_<camera>.yaml (rclrs matches only a bare /** key, so two nodes cannot share
# one file). A model missing here is refused rather than guessed: a guess would open another
# model's device or stream.
MODEL_CAMERAS = {"g23": ["front", "rear"], "m20": ["front", "rear"]}

logger = launch_logging.get_logger("camera_feeder.launch")


def read_system(config_path: str, key: str, fallback: str) -> str:
    """[system] `key` of the INI; `fallback`, with a warning, when the file or the key is missing."""
    config = configparser.ConfigParser()
    config.read(config_path)
    value = config.get("system", key, fallback="").strip()
    if not value:
        logger.warning(f"No [system] {key} in '{config_path}'; falling back to '{fallback}'")
        return fallback
    return value


def camera_node(namespace, params, overrides, remappings):
    # No `name=`: the node is constructed as "syncai_camera_feeder", and the params file uses a
    # bare /** key (rclrs does not expand /**/syncai_camera_feeder-style wildcards).
    #
    # respawn: this node is the only thing holding its camera, so if it dies both the WebRTC view
    # and the recorded topic go dark until it is back.
    return Node(
        package="syncai_camera_feeder",
        executable="camera_feeder_node",
        namespace=namespace,
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        parameters=[*params, overrides],
        remappings=remappings,
    )


def launch_setup(context, *args, **kwargs):
    # LaunchConfiguration values only resolve inside an OpaqueFunction, and we need the resolved
    # robot_id here to namespace the node and its frame.
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_system(config_path, "robot_id", FALLBACK_ROBOT_ID)
    robot_model = read_system(config_path, "robot_model", FALLBACK_ROBOT_MODEL).lower()
    params_file = LaunchConfiguration("params_file")

    cameras = MODEL_CAMERAS.get(robot_model)
    if not cameras:
        raise RuntimeError(
            f"robot_model '{robot_model}' has no cameras in MODEL_CAMERAS "
            f"(known: {', '.join(sorted(MODEL_CAMERAS))})"
        )

    pkg_share = get_package_share_directory("syncai_camera_feeder")
    nodes = []
    for camera in cameras:
        model_file = os.path.join(pkg_share, "params", "models", f"{robot_model}_{camera}.yaml")
        if not os.path.isfile(model_file):
            raise RuntimeError(f"robot_model '{robot_model}' has no {model_file}")
        namespace = f"{robot_id}/{camera}"
        # Per robot, beside the instance INI the robot_id came from: the calibration belongs to
        # the camera mounted on that robot. The node publishes no camera_info (with a warning)
        # when the file does not exist, so a camera that was never calibrated still streams.
        camera_info_file = os.path.join(DEFAULT_CALIBRATION_DIR, robot_id, f"camera_{camera}.yaml")
        # Later entries in the parameters list take precedence over the params files.
        overrides = {
            "frame_id": f"{robot_id}/{camera}_camera_optical_frame",
            "camera_info_file": camera_info_file,
        }
        logger.info(
            f"robot_model '{robot_model}': camera '{camera}' at /{namespace} "
            f"with {model_file}, camera_info from {camera_info_file}"
        )
        # The IMU is the robot's, not the camera's: livox/imu would otherwise resolve under
        # <robot_id>/<camera>, where nothing publishes it.
        remappings = [("livox/imu", f"/{robot_id}/livox/imu")]
        nodes.append(camera_node(namespace, [params_file, model_file], overrides, remappings))
    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory("syncai_camera_feeder")
    default_params_file = os.path.join(pkg_share, "params", "camera_feeder_params.yaml")

    declare_system_config = DeclareLaunchArgument(
        "system_config",
        default_value=DEFAULT_SYSTEM_INI,
        description="Path to the system INI file providing [system] robot_id and robot_model",
    )

    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Full path to the camera_feeder parameters YAML file",
    )

    return LaunchDescription(
        [
            declare_system_config,
            declare_params_file,
            OpaqueFunction(function=launch_setup),
        ]
    )
