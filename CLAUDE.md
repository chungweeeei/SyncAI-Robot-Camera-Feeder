# CLAUDE.md

The ROS 2 package `syncai_camera_feeder`, in Rust (`rclrs` 0.8) with GStreamer (`gstreamer` 0.24
crates, built for GStreamer 1.20). It is the **sole opener of each of the robot's cameras**, one
node per camera. [README.md](README.md) has the topics, the parameters' behaviour, the robot
models and the operator's view; this file has what you need to change the code.

The repo root is the package itself; SyncAI-Robot-Workspace pulls it into
`src/syncai_camera_feeder` with vcstool. Its layout, Dev Container and CI are copied from
SyncAI-Robot-State and SyncAI-Robot-Driver-Manager, and their rclrs pitfalls apply unchanged: read
SyncAI-Robot-State's CLAUDE.md ("rclrs pitfalls") before writing node code. `git show
5f21fc6^:PROPOSAL.md` reads the original design document (Chinese).

## Build and test

Everything runs in the Dev Container `syncai-camera-feeder` (VS Code Reopen in Container, or
`devcontainer up --workspace-folder .`). `/workspace` is a named volume and this repo is mounted at
`/workspace/src/syncai_camera_feeder`. Only `cargo fmt` works on the host.

```bash
docker exec syncai-camera-feeder bash -lc 'cd /workspace && colcon build --symlink-install --packages-select syncai_camera_feeder'
docker exec syncai-camera-feeder bash -lc 'cd /workspace/src/syncai_camera_feeder && cargo fmt --check'
docker exec syncai-camera-feeder bash -lc 'cd /workspace/src/syncai_camera_feeder && cargo clippy --target-dir /workspace/build/.clippy --all-targets'
docker exec syncai-camera-feeder bash -lc 'cd /workspace/src/syncai_camera_feeder && cargo test --target-dir /workspace/build/.clippy'
docker exec syncai-camera-feeder bash -lc 'cd /workspace/src/syncai_camera_feeder && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test'
```

- `cargo clippy` and `cargo test` need one `colcon build` first: it generates
  `/workspace/.cargo/config.toml`.
- Ignore warnings from `/opt/ros2_rust_underlay/...` and the "Patch `<pkg>` was not used in the
  crate graph" notices. Ours must be zero, and every test must pass, before finishing.
- CI runs the same commands (`.github/scripts/ci.sh`, and `cargo fmt --check` on the bare runner).
  Keep the script and this list in step.

### Without a camera

`source_override` replaces the `v4l2src` head of the pipeline:

```bash
ros2 run syncai_camera_feeder camera_feeder_node --ros-args -r __ns:=/default_robot \
  -p "source_override:=videotestsrc is-live=true ! video/x-raw,format=YUY2,width=1280,height=720,framerate=60/1 ! jpegenc"
# then: ros2 topic hz /default_robot/image_raw/compressed     (10 Hz)
# and:  gst-launch-1.0 udpsrc port=5008 caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! rtpjitterbuffer ! rtpjpegdepay ! jpegdec ! fakesink
```

Keep `format=YUY2` (or `I420`): left to negotiate, `videotestsrc` picks a format whose JPEG chroma
sampling RTP/JPEG cannot carry, and `rtpjpegpay` rejects every frame while the ROS branch works.

For the stabilized path add `-p stabilize:=true -p imu_use_header_stamp:=false` (`ros2 topic pub`
leaves the stamp at zero) and `pattern=ball` to make the warp visible, and publish a fake IMU:

```bash
ros2 topic pub -r 200 /default_robot/livox/imu sensor_msgs/msg/Imu "{header: {frame_id: livox_frame}, angular_velocity: {z: 0.3}, linear_acceleration: {z: 1.0}}"
# expect 10 Hz on both image topics and on RTP, a "stabilizing" log line, and a throttled IMU
# warning (with the stream continuing) once the publisher is stopped
```

On the robot, add `--device=/dev/syncai/camera0` to `runArgs` in `devcontainer.json`; Docker
refuses to start a container whose device is missing, so it is not there by default.

## Architecture (`src/camera_feeder_node/`)

| File | Responsibility |
| --- | --- |
| `mod.rs` | Wiring: parameters → publishers → pipelines → appsink callbacks → bus watch; `Drop` takes the pipelines to NULL |
| `parameters.rs` | Declares the parameters (`Declarer` keeps the read-only handles) and validates them into `Config` |
| `pipeline.rs` | **Pure** pipeline descriptions and the `extra-controls` string |
| `stamp.rs` | **Pure** capture-stamp math (node clock now − frame age on the pipeline clock) |
| `rate_limit.rs` | **Pure** choice of which frames to keep for `ros_framerate`, by PTS |
| `camera_info.rs` | **Pure** parser / validator of `camera_calibration`'s `ost.yaml`; rejects rather than publishes a wrong calibration |
| `bus.rs` | Bus watch thread: WARNING → throttled log; ERROR / EOS → NULL, `exit(1)` for `respawn` |
| `math.rs` | **Pure** `Quat` / `Mat3` (no nalgebra: nothing current builds on rustc 1.85) |
| `imu.rs` | **Pure** Mahony filter and orientation history (`ImuBuffer`) |
| `eis.rs` | **Pure** stabilizer: orientation at a frame → homography |
| `warp.rs` | **Pure** I420 bilinear inverse warp, row-parallel with rayon |
| `warp_bridge.rs` | The raw appsink callback between the two stabilized pipelines |

New logic that can be expressed over plain Rust types goes in a pure module with unit tests.

With `stabilize` off there is one pipeline, which neither decodes nor encodes. With it on there are
two: the capture pipeline tees into the ROS appsink and a decoder ending in a raw appsink; the warp
maps each frame into a low-passed "virtual camera"; the output pipeline (`appsrc ! <encoder> !
tee`) carries the RTP branch and `image_stabilized/compressed`. The two pipelines have different
clocks, so a warped frame's capture stamp crosses in a PTS-keyed table (`StampTable`).

### Rules that break silently

- **`image_raw/compressed` is never warped.** `camera_info`, the camera's TF and the LIO pose at the
  frame's stamp describe the physical camera, and the semantic mapping projects lidar points into
  the image with them.
- **Nothing between the source and a stamp may restamp a frame.** The message stamp is the buffer's
  PTS turned into node time, and the warp looks the IMU up at it. `jpegparse` and `videorate` both
  rewrite PTS without any error, so neither may appear in a chain; the rate limit is a pad probe
  on `identity name=rate_limit` instead. The tell is stamps on an exact grid (period jitter
  ~0.02 ms at 30 fps; real capture stamps have ~0.3 ms).
- **`identity drop-buffer-flags=corrupted` heads every pipeline.** The camera starts most streams
  with four empty buffers, and `nvv4l2decoder` fails on one about half the time.
- **An appsink callback must not capture a `gst::Pipeline`**: the pipeline owns the appsink, which
  owns the callback, a cycle that is never freed. Read the clock and base time off `sink`
  (`capture_stamp_ns` in `mod.rs`). Holding the other pipeline's `AppSrc`, or an element as
  `follow_exposure_override` does, is fine.
- **A callback must not return an error to GStreamer** for one bad frame: it stops the whole
  pipeline, the RTP branch with it.
- **ISP modes are enums** (`Exposure`, `WhiteBalance`, `PowerLineFrequency`), because the two auto
  switches have opposite polarity. Raw V4L2 numbers exist only where the params file is parsed and
  where the `extra-controls` string is rendered, each switch before the value it gates.

Unit tests guard the first three.

### Threading

No rclrs worker or timer. The executor thread runs two callbacks: the IMU subscription, which only
pushes into the buffer shared with the warp, and `exposure_override_us`'s `on_change`, which sets
`v4l2src`'s `extra-controls`. Frames are published from the appsinks' streaming threads; the warp
runs on the capture pipeline's, fanned out across rayon's workers. Each pipeline's bus is polled on
its own thread.

### Failure handling is "exit and respawn"

Any bus ERROR or EOS ends the process with code 1 and the launch file restarts it. Do not add
in-process pipeline rebuilding: a fresh process is the one restart that is certain to have released
the V4L2 device. Only a `device` missing at start is waited for (`wait_for_device`), before any
pipeline is built and before the executor spins.

### Hardware JPEG (stabilized path only)

`jpeg_codec: auto` asks the GStreamer registry for the L4T elements (`NVIDIA_CODEC_ELEMENTS`) and
falls back to `jpegdec` / `jpegenc`. No image contains them: the nvidia container runtime mounts
them from the host, so the Dev Container always runs the software chain. The copy out of NVMM stays
because the warp needs system memory, and reading NVMM needs unsafe FFI, which is forbidden here.
`nvjpegdec` cannot emit system memory for this camera's 4:2:2 JPEG.

## Robot models

A new model or camera is an entry in the launch's `MODEL_CAMERAS` plus a
`params/models/<model>_<camera>.yaml`, never a launch branch: one file per camera, because rclrs
matches only a bare `/**` key. `test/test_model_params.py` checks the two against each other.

- `ros_framerate` is the factory file's for every camera; the ArUco detector's frame counts and
  the charging approach depend on it.
- The launch remaps `livox/imu` to `/<robot_id>/livox/imu`: relative, it would resolve under the
  camera's namespace, where nothing publishes it.
- In the M20's `source_override`, keep `h265parse config-interval=-1`: without it `nvv4l2decoder`
  joining mid-GOP never outputs a frame. The M20 files do not run in the Dev Container.

## Tuning the stabilization (`tools/eis_fit.py`)

An offline tool, not built or run by CI. It needs `rosbag2_py`, OpenCV and NumPy, so run it in the
robot container, without `python3 -I`, which drops the ROS `PYTHONPATH`. Its docstring describes
the subcommands (`filters`, `offset`, `residual`) and which bags each can use.

- It reads `ros_framerate` from the params file as the frame rate. For a bag recorded at another
  rate than the factory 10 Hz, pass `--params` (before the subcommand) with a copy that has the
  recording's.
- A zstd-compressed bag cannot be read from a read-only mount; decompress a copy first.
- Its filter and low-pass mirror `imu.rs` and `eis.rs` line for line, and its params reading
  mirrors `parameters.rs`: change them together.
- What the current values were measured on is in `docs/stabilization-tuning.md`, a dated record.

## GStreamer version pin

The robot container is Ubuntu 22.04 with GStreamer **1.20.3**, which the Tegra elements are built
against, so it will not be upgraded. Keep the crates at the `v1_20` feature: a higher one compiles
and then fails to resolve symbols on the robot.

A new element in a pipeline string goes in SyncAI-Robot-Workspace's
`scripts/release/check_runtime.sh` list too, and its plugin package in `package.xml` and that repo's
`runtime-base` stage, or the release image is only found missing it on a robot.

## Real-robot safety

The Dev Container uses the host network and `ROS_DOMAIN_ID=2`. This node commands nothing, but it
**takes the camera**: whichever process opens the device first wins and the rest fail with `EBUSY`.
Check `fuser -v /dev/video*` before starting it on a robot.

## Conventions

- Code, config and docs are in English. Log messages carry a `[Module]` prefix.
- Comments say **why**, in two or three lines, where the constraint bites. Dated history goes in
  the commit message, measurements in `docs/`.
- Formatting follows `rustfmt.toml` (max_width 100); Cargo.toml enables `unsafe_code = "forbid"`
  and `clippy::all`.
- Commits use Conventional Commits (`.github/prompt/copilot-commit-message-instructions.md`).
