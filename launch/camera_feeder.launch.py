# Launch the syncai_camera_feeder node — the sole opener of /dev/syncai/camera0, fanning its MJPEG
# stream out to the WebRTC worker (RTP/JPEG on 127.0.0.1) and to ROS (image_raw/compressed). See
# PROPOSAL.md for the design. On a robot_model in MODEL_CAMERAS (the M20) the cameras are RTSP
# streams instead, one node per camera under <robot_id>/<camera>.
#
# robot_id is read from the system config INI at launch time (same convention as
# robot_state.launch.py) and is used as the node namespace and to prefix frame_id, since TF frame
# names are not namespaced by ROS.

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
# A model whose cameras are not a V4L2 device here: one node per camera, each under its own
# namespace and with its own params/models/<model>_<camera>.yaml (rclrs matches only a bare /**
# key, so two nodes cannot share one file).
MODEL_CAMERAS = {"m20": ["front", "rear"]}

logger = launch_logging.get_logger("camera_feeder.launch")


def read_robot_id(config_path: str) -> str:
    config = configparser.ConfigParser()
    if not config.read(config_path):
        logger.warning(
            f"System config '{config_path}' not found; "
            f"falling back to robot_id '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    robot_id = config.get("system", "robot_id", fallback="").strip()
    if not robot_id:
        logger.warning(
            f"No [system] robot_id in '{config_path}'; "
            f"falling back to '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    return robot_id


def read_robot_model(config_path: str) -> str:
    config = configparser.ConfigParser()
    config.read(config_path)
    model = config.get("system", "robot_model", fallback="").strip().lower()
    if not model:
        logger.warning(
            f"No [system] robot_model in '{config_path}'; "
            f"falling back to '{FALLBACK_ROBOT_MODEL}'"
        )
        return FALLBACK_ROBOT_MODEL
    return model


def camera_node(namespace, params, overrides):
    # No `name=`: the node is constructed as "syncai_camera_feeder", and the params file uses a
    # bare /** key (rclrs does not expand /**/syncai_camera_feeder-style wildcards).
    #
    # respawn: this node is the only thing holding the camera, so if it dies both the WebRTC view
    # and the recorded topic go dark until it is back (PROPOSAL.md §8 item 3).
    return Node(
        package="syncai_camera_feeder",
        executable="camera_feeder_node",
        namespace=namespace,
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        parameters=[*params, overrides],
    )


def launch_setup(context, *args, **kwargs):
    # LaunchConfiguration values only resolve inside an OpaqueFunction, and we need the resolved
    # robot_id here to namespace the node and its frame.
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_robot_id(config_path)

    params_file = LaunchConfiguration("params_file")

    robot_model = read_robot_model(config_path)
    camera_info_arg = LaunchConfiguration("camera_info_file").perform(context)

    cameras = MODEL_CAMERAS.get(robot_model)
    if cameras:
        pkg_share = get_package_share_directory("syncai_camera_feeder")
        nodes = []
        for camera in cameras:
            model_file = os.path.join(pkg_share, "params", "models", f"{robot_model}_{camera}.yaml")
            if not os.path.isfile(model_file):
                raise RuntimeError(f"robot_model '{robot_model}' has no {model_file}")
            overrides = {
                "frame_id": f"{robot_id}/{camera}_camera_optical_frame",
                "camera_info_file": os.path.join(
                    DEFAULT_CALIBRATION_DIR, robot_id, f"camera_{camera}.yaml"
                ),
            }
            nodes.append(
                camera_node(f"{robot_id}/{camera}", [params_file, model_file], overrides)
            )
        return nodes

    # Per robot, beside the instance INI the robot_id came from: the calibration belongs to the
    # camera mounted on that robot. The node publishes no camera_info (with a warning) when the
    # file does not exist, so a robot that was never calibrated still streams.
    camera_info_file = camera_info_arg or os.path.join(
        DEFAULT_CALIBRATION_DIR, robot_id, "camera0.yaml"
    )

    # Later entries in this list take precedence over the params file.
    overrides = {
        "frame_id": f"{robot_id}/camera_optical_frame",
        "camera_info_file": camera_info_file,
    }
    return [camera_node(robot_id, [params_file], overrides)]


def generate_launch_description():
    pkg_share = get_package_share_directory("syncai_camera_feeder")
    default_params_file = os.path.join(pkg_share, "params", "camera_feeder_params.yaml")

    declare_system_config = DeclareLaunchArgument(
        "system_config",
        default_value=DEFAULT_SYSTEM_INI,
        description="Path to the system INI file providing [system] robot_id",
    )

    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Full path to the camera_feeder parameters YAML file",
    )

    declare_camera_info_file = DeclareLaunchArgument(
        "camera_info_file",
        default_value="",
        description="camera_calibration YAML for camera_info; empty = "
        f"{DEFAULT_CALIBRATION_DIR}/<robot_id>/camera0.yaml; ignored on a multi-camera model "
        "(camera_<camera>.yaml there)",
    )

    return LaunchDescription(
        [
            declare_system_config,
            declare_params_file,
            declare_camera_info_file,
            OpaqueFunction(function=launch_setup),
        ]
    )
