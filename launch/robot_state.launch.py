# Launch the syncai_robot_state node. Three things come from the system INI:
#
# - [system] robot_id: the node's namespace, its `robot_id` parameter, and the prefix of the
#   base_frame / body_frame / lidar_frame parameters (TF frame names are not namespaced by ROS;
#   global_frame stays "map").
# - [system] robot_model (g23 when absent): picks params/models/<robot_model>.yaml, loaded after
#   robot_state_params.yaml. A model with no file, or one that leaves out a key, fails the
#   launch: the code defaults are the G23's, and another robot on them would look healthy with
#   half its state missing.
# - [map] name: the `map` parameter, so RobotState.map is the map this instance loaded.

import configparser
import os

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Absolute, so the INI resolves whatever cwd the launch is started from. ~/robot_ws is the
# workspace inside the robot container.
DEFAULT_SYSTEM_INI = os.path.expanduser("~/robot_ws/config/system.ini")
FALLBACK_ROBOT_ID = "default_robot"

# An INI with no [system] robot_model is a G23's.
DEFAULT_ROBOT_MODEL = "g23"

# What a model's file must set. An empty topic is a deliberate "not subscribed"; a missing key
# would silently be the G23's.
MODEL_KEYS = (
    "odom_topic",
    "battery_state_topic",
    "wifi_status_topic",
    "motor_states_topic",
    "mode_topic",
    "safety_locked_topic",
    "driver_status_topic",
    "lidar_frame",
    "footprint",
)

logger = launch_logging.get_logger("robot_state.launch")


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
    """[system] robot_model of the INI, `g23` when the key (or the file) is missing."""
    config = configparser.ConfigParser()
    config.read(config_path)
    model = config.get("system", "robot_model", fallback="").strip().lower()
    if not model:
        logger.warning(
            f"No [system] robot_model in '{config_path}'; reading it as '{DEFAULT_ROBOT_MODEL}'"
        )
        return DEFAULT_ROBOT_MODEL
    return model


# The [sensor.lidar] source values that are a robot model's own lidar: its params are the model's
# file, so there is no <source>.yaml over it. bringup.launch.py checks the value against the model.
OWN_LIDARS = ("mid360", "mid360s", "robosense")


def read_lidar_source(config_path: str) -> str:
    """[sensor.lidar] source: empty is the model's own lidar (OWN_LIDARS), anything else names
    params/models/<model>/<source>.yaml, laid over the model's file."""
    config = configparser.ConfigParser()
    config.read(config_path)
    source = config.get("sensor.lidar", "source", fallback="").strip().lower()
    return "" if source in OWN_LIDARS else source


def read_params(path: str, what: str) -> dict:
    if not os.path.isfile(path):
        raise RuntimeError(
            f"{what} has no {path} in syncai_robot_state; add one (see params/models/g23.yaml) "
            "and rebuild, or fix the INI"
        )
    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        return (data.get("/**") or {}).get("ros__parameters") or {}
    except (OSError, yaml.YAMLError, AttributeError) as e:
        raise RuntimeError(f"{what}: '{path}' is unreadable ({e})") from e


def model_params(model: str, source: str) -> tuple[list, dict]:
    """The model's params file (and the lidar source's over it) and their merged parameters.

    Raises when a file is missing, unreadable, or the two leave out one of MODEL_KEYS. A new file
    needs a colcon build of this package before a launch finds it (--symlink-install links each
    file, not the directory).
    """
    models = os.path.join(get_package_share_directory("syncai_robot_state"), "params", "models")
    files = [os.path.join(models, f"{model}.yaml")]
    params = read_params(files[0], f"robot_model '{model}'")
    if source:
        files.append(os.path.join(models, model, f"{source}.yaml"))
        params.update(read_params(files[1], f"robot_model '{model}', lidar source '{source}'"))
    missing = [k for k in MODEL_KEYS if k not in params]
    if missing:
        raise RuntimeError(
            f"robot_model '{model}': {files} leave {missing} unset under /** "
            "(the code defaults are the G23's)"
        )
    skipped = [k for k in MODEL_KEYS if k.endswith("_topic") and not params[k]]
    logger.info(
        f"robot_model '{model}': {files}"
        + (f"; not subscribed: {', '.join(skipped)}" if skipped else "")
    )
    return files, params


def read_map(config_path: str) -> str | None:
    """[map] name of the INI: the loaded map's bare name, as the workspace's launch files and the
    backend read it.

    An INI that names no map (an empty `name:` is a robot with no map yet, the first deployment's
    INI) returns "": RobotState.map is then empty rather than some other map's name. None only
    when the INI cannot be read, which leaves the params-file `map` in place.
    """
    config = configparser.ConfigParser()
    if not config.read(config_path):
        return None

    name = config.get("map", "name", fallback="").strip()
    if not name:
        logger.info(f"No [map] name in '{config_path}'; publishing an empty RobotState.map")
        return ""

    logger.info(f"Map from '{config_path}': {name}")
    return name


def launch_setup(context, *args, **kwargs):
    # LaunchConfiguration values only resolve inside an OpaqueFunction, and we need the resolved
    # robot_id here to namespace the node and its frames.
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_robot_id(config_path)
    map_value = read_map(config_path)
    model_files, model = model_params(read_robot_model(config_path), read_lidar_source(config_path))

    params_file = LaunchConfiguration("params_file")

    overrides = {
        "robot_id": robot_id,
        "base_frame": f"{robot_id}/base_link",
        "body_frame": f"{robot_id}/pointlio_body",
        # The model's link that closes the height chain, prefixed like the other frames.
        "lidar_frame": f"{robot_id}/{model['lidar_frame']}",
    }
    # An INI with no map overrides too (with ""), so a stale params-file value is never published
    # for a robot that has none; only an unreadable INI leaves the params file's value.
    if map_value is not None:
        overrides["map"] = map_value

    # No `name=`: the node names itself "syncai_robot_state".
    robot_state_node = Node(
        package="syncai_robot_state",
        executable="robot_state_node",
        namespace=robot_id,
        output="screen",
        # All under /**, so a later entry wins key by key.
        parameters=[
            params_file,
            *model_files,
            overrides,
        ],
    )

    return [robot_state_node]


def generate_launch_description():
    pkg_share = get_package_share_directory("syncai_robot_state")
    default_params_file = os.path.join(pkg_share, "params", "robot_state_params.yaml")

    declare_system_config = DeclareLaunchArgument(
        "system_config",
        default_value=DEFAULT_SYSTEM_INI,
        description="Path to the system INI file providing [system] robot_id and robot_model",
    )

    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Full path to the robot_state parameters YAML file",
    )

    return LaunchDescription(
        [
            declare_system_config,
            declare_params_file,
            OpaqueFunction(function=launch_setup),
        ]
    )
