"""Each robot model's cameras, as the launch starts them, against their params files.

ROS-free (PyYAML and pytest only): MODEL_CAMERAS is read out of the launch file's source rather
than imported, so this runs wherever Python does. Run from the repo root:

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test
"""

import ast
import pathlib

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / "launch" / "camera_feeder.launch.py"
FACTORY_FILE = PACKAGE / "params" / "camera_feeder_params.yaml"
MODELS_DIR = PACKAGE / "params" / "models"


def read_model_cameras():
    """MODEL_CAMERAS as the launch file assigns it."""
    tree = ast.parse(LAUNCH_FILE.read_text())
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "MODEL_CAMERAS"
            for target in statement.targets
        ):
            return ast.literal_eval(statement.value)
    raise AssertionError(f"no MODEL_CAMERAS assignment in {LAUNCH_FILE}")


def read_params(path):
    """The ros__parameters of a params file's bare /** key, the only key rclrs matches."""
    return yaml.safe_load(path.read_text())["/**"]["ros__parameters"]


def model_file(model, camera):
    """Where the launch looks for one camera's parameters."""
    return MODELS_DIR / f"{model}_{camera}.yaml"


def effective_params(model, camera):
    """The factory file with the camera's file over it, key by key, as rcl merges the two."""
    params = dict(read_params(FACTORY_FILE))
    params.update(read_params(model_file(model, camera)))
    return params


def capture_source(params):
    """What a camera's pipeline opens: its source_override when set, else its V4L2 device."""
    return params["source_override"] or params["device"]


def rtp_destinations(params):
    """Every host:port a camera's RTP/JPEG is sent to: the worker's, then the extra receivers."""
    extra = [entry.strip() for entry in params["rtp_extra_clients"].split(",") if entry.strip()]
    return [f"{params['rtp_host']}:{params['rtp_port']}", *extra]


def ros_rate(params):
    """The rate image_raw/compressed runs at, as parameters.rs's ros_rate resolves it."""
    capture_rate = params["framerate"]
    requested_rate = params["ros_framerate"]
    if requested_rate <= 0 or requested_rate >= capture_rate:
        return capture_rate
    return requested_rate


MODEL_CAMERAS = read_model_cameras()
CAMERAS = [(model, camera) for model, cameras in MODEL_CAMERAS.items() for camera in cameras]


def test_the_default_model_has_cameras():
    # The launch reads a missing robot_model as g23 and refuses a model with no cameras.
    assert MODEL_CAMERAS.get("g23")


@pytest.mark.parametrize("model, camera", CAMERAS)
def test_every_camera_has_its_model_file(model, camera):
    assert model_file(model, camera).is_file()


@pytest.mark.parametrize("model, camera", CAMERAS)
def test_model_files_set_only_factory_parameters(model, camera):
    # A misspelt key would be silently ignored and leave the factory value in place.
    unknown = set(read_params(model_file(model, camera))) - set(read_params(FACTORY_FILE))
    assert not unknown


@pytest.mark.parametrize("model", MODEL_CAMERAS)
def test_cameras_of_a_model_open_different_sources(model):
    # Two nodes on one V4L2 device: the second dies on EBUSY and respawns every 2 s.
    sources = [capture_source(effective_params(model, camera)) for camera in MODEL_CAMERAS[model]]
    assert len(sources) == len(set(sources))


@pytest.mark.parametrize("model", MODEL_CAMERAS)
def test_cameras_of_a_model_send_to_different_ports(model):
    # Two cameras on one port: the receiver gets both streams' packets interleaved in one view.
    destinations = [
        destination
        for camera in MODEL_CAMERAS[model]
        for destination in rtp_destinations(effective_params(model, camera))
    ]
    assert len(destinations) == len(set(destinations))


@pytest.mark.parametrize("model, camera", CAMERAS)
def test_ros_rate_divides_the_capture_rate(model, camera):
    # The rate limit keeps frames by PTS, so 60 -> 25 alternates 33 and 50 ms gaps, and a
    # consumer tuned for one period (the ArUco detector, the charging approach) sees jitter.
    params = effective_params(model, camera)
    assert params["framerate"] % ros_rate(params) == 0


def test_every_model_file_belongs_to_a_camera():
    # A file the launch never reads, e.g. left behind by a renamed camera, edits nothing.
    expected = {model_file(model, camera).name for model, camera in CAMERAS}
    present = {path.name for path in MODELS_DIR.glob("*.yaml")}
    assert present == expected
