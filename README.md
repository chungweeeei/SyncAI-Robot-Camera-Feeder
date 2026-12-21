# syncai_camera_feeder (Rust)

The ROS 2 package `syncai_camera_feeder`, written with [`ros2_rust`](https://github.com/ros2-rust/ros2_rust)
(`rclrs` 0.8) and GStreamer, plus a Docker environment for developing it on its own.

It is the single owner of each of the robot's cameras, one node per camera, so the WebRTC worker
and ROS can stream the same camera at the same time. One camera's node (the G23's front one):

```
/dev/syncai/camera0 ── v4l2src (MJPEG 1280x720@60) ── tee ─┬─ rtpjpegpay ─ udpsink 127.0.0.1:5008 ──► WebRTC worker
                                                           └─ appsink ─► <robot_id>/front/image_raw/compressed ──► ros2 bag record
```

With `stabilize: true` the WebRTC branch is fed by a gyro-stabilized image instead
(electronic image stabilization from the lidar's IMU, Karpenko-style: rotation only, CPU warp),
while `image_raw/compressed` stays the camera's own JPEG, teed off before the decoder, so that
`camera_info` and the camera's TF still describe it. The warped frames also go to ROS, on
`image_stabilized/compressed`. On a Jetson the JPEG decode and re-encode run on the hardware JPEG
blocks (`jpeg_codec: auto`); elsewhere they fall back to `jpegdec` / `jpegenc`:

```
v4l2src (MJPEG @60) ── rate limit @10 ── tee ─┬─ appsink ─► image_raw/compressed (+ camera_info)
                                              └─ nvv4l2decoder ─ nvvidconv (I420) ── appsink ─┐
                                                        <robot_id>/livox/imu ─┤ warp by the orientation at capture time (Rust)
                       appsrc ── nvjpegenc ── tee ─┬─ rtpjpegpay ─ udpsink ◄──────────────────┘
                                                   └─ appsink ─► image_stabilized/compressed
```

The design and the alternatives that were rejected (v4l2loopback, shm, the worker as owner) were in
`PROPOSAL.md` (Chinese), removed in `5f21fc6`; `git show 5f21fc6^:PROPOSAL.md` reads it.

**Status:** started by SyncAI-Robot-Workspace's nav, mapping and calibration sessions, one node
per camera of the robot model (see "The robot model" below). On the G23 the front camera
(`/dev/syncai/camera0`) has run on robot01 since 2026-10; the rear one (`/dev/syncai/camera1`)
was added on 2026-12-18 and has not run under this launch yet. On the Lynx M20 it reads the
perception board's RTSP streams instead: the front camera measured on m20_103 on 2026-12-17, the
rear one not yet run.

## The node

| Direction | Name | Type / format | Notes |
|---|---|---|---|
| Publish | `image_raw/compressed` | `sensor_msgs/CompressedImage`, `format: jpeg` | 10 Hz (`ros_framerate`, one value for every camera); SensorData QoS (best effort, keep last 5), as `vizionsdk_ros2` published it. The camera's own JPEG in both modes |
| Publish | `image_stabilized/compressed` | `sensor_msgs/CompressedImage`, `format: jpeg` | Only with `stabilize` on: the warped, zoomed frames the WebRTC worker gets, at `ros_framerate`, same QoS. No `camera_info` describes them |
| Publish | `camera_info` | `sensor_msgs/CameraInfo` | Once at start, latched (reliable, transient local, depth 1); only with a valid `camera_info_file`. Describes `image_raw/compressed` |
| Subscribe | `livox/imu` (`imu_topic`) | `sensor_msgs/Imu` | Only with `stabilize` on (off by default). The launch remaps it to `<robot_id>/livox/imu`, the robot's IMU, out of the camera's namespace |
| Send | `udp://127.0.0.1:<rtp_port>` | RTP/JPEG (RFC 2435), payload type 26 | 60 Hz (`framerate`), for the WebRTC worker's `rtpjpeg` source: 5008 the first camera (`VIDEO_RTP_IN_PORT`), 5018 the second (`VIDEO_RTP_IN_PORT_2`); stabilized at `ros_framerate` with `stabilize` on |
| Send | each of `rtp_extra_clients` | the same RTP/JPEG packets | Empty by default. For another GStreamer receiver beside the worker: the branch becomes `multiudpsink`, payloaded once; see below |

- **Nothing is decoded** (by default). The camera's JPEG bytes go to both branches untouched, each
  behind its own leaky queue so neither consumer can stall the capture or the other.
- **Stabilization** (`stabilize: true`, off by default) decodes, warps and re-encodes every frame
  at `ros_framerate` for the WebRTC view, which then runs at 10 fps, and for
  `image_stabilized/compressed`. `image_raw/compressed` is still the camera's own JPEG: a warped
  frame is a virtual camera rotated away from the physical one by a different few degrees every
  frame and magnified by `zoom`, so a consumer that projects lidar points into the image with
  `camera_info` and TF (the semantic mapping) needs the unwarped one. Until 2026-10-20 both
  branches carried the warped image, so bags recorded with `stabilize` on before then have no
  usable frames for that. The warp is on the CPU; the JPEG codec
  is the Jetson's hardware when the L4T GStreamer plugins are present (`jpeg_codec`; in robot01
  at 30 fps the node went from ~2.5 to ~1.9 cores and stabilized frames reach ROS ~35 ms after
  capture instead of ~53) and the CPU otherwise. It needs the
  camera intrinsics and the IMU-to-camera rotation calibrated; the parameters file explains each
  knob. Without IMU samples the frames pass through (zoomed, unwarped) and a throttled warning
  says so. The virtual camera follows the real one through two cascaded first-order low-pass
  stages (`smoothing_order`, `smoothing_time_constant_s`), which leave ~40 % less of the walking
  shake than one stage did wherever turns have not used up the zoom's margin. While the robot
  turns, the stages are shortened (`turn_damping_*`), so the view keeps up with the turn instead
  of sliding on for a second after the robot has stopped; and the warp is fitted so that no
  output pixel falls outside the frame (no black corners). The orientation
  comes from a Mahony filter started level with gravity whose accelerometer gain (`mahony_kp`) is
  kept small, so the gait's surge is not read as tilt.
  `tools/eis_fit.py` fits `imu_time_offset_ms` and compares these settings offline, from a rosbag
  (see CLAUDE.md).
- **Stamps are capture time**, not arrival time: node clock now minus the frame's age on the
  pipeline clock (`src/camera_feeder_node/stamp.rs`); for `image_stabilized/compressed`, the
  stamp computed on the capture pipeline travels to the output pipeline's appsink keyed by PTS.
  The rate limit
  down to `ros_framerate` drops frames by PTS and restamps none
  (`src/camera_feeder_node/rate_limit.rs`); `videorate`, which did it until 2026-10-16, put
  every stamp up to 16.7 ms early, so stamps in bags recorded before then are biased.
- **`camera_info`** comes from the YAML `camera_calibration` writes (`ost.yaml`), read once at
  start. The launch file looks for it at
  `~/robot_ws/config/calibration/<robot_id>/camera_<camera>.yaml`, since intrinsics belong to one
  physical camera. A missing
  or malformed file, or one calibrated at another resolution, publishes no `camera_info` and
  warns. The images go on in every case. `stabilize` does not change it, since it describes
  `image_raw/compressed`, which is unwarped in both modes. It is **published once and latched**,
  not beside every frame: subscribe with
  `TRANSIENT_LOCAL` durability (a volatile subscriber that joins later receives nothing), and do
  not pair it with images by stamp — its stamp is the node's start. `ros2 bag record` picks the
  durability up from the publisher; `ros2 bag play` on Humble needs a QoS override marking the
  topic transient local for late joiners to get it.
- **ISP controls** (exposure, white balance, gain, flicker) are written at capture start with the
  WebRTC worker's measured values; see `params/camera_feeder_params.yaml`.
- **The exposure can be overridden while streaming** with `exposure_override_us` (microseconds;
  0 = none, back to the configured `auto_exposure` / `exposure_time`):
  ```bash
  ros2 param set /<robot_id>/front/syncai_camera_feeder exposure_override_us 4000
  ros2 param set /<robot_id>/front/syncai_camera_feeder exposure_override_us 0
  ```
  `syncai_landmark_detection`'s ArUco detector is its caller: auto exposure meters the whole frame
  and stops at 8333 µs, so the dock's marker (0.4 % of the frame) burns out, and the detector,
  which knows where the marker is, asks for the exposure that shows it. The request is clamped to
  100–16600 µs and rounded to the driver's 100 µs; the node rewrites `v4l2src`'s `extra-controls`
  with the capture-start string and only the exposure changed, and logs the string and how long
  the write took. Limits to know:
  - **Every viewer of the camera gets the darker picture** while it lasts (the console, a bag
    recording): there is one sensor.
  - **A failed write is not reported.** The property set returns nothing; check with
    `v4l2-ctl -d /dev/syncai/camera0 --get-ctrl exposure_time_absolute`.
  - **Nothing gives the override back for a caller that died**; it lasts until a set of 0 or this
    node's restart (a respawn starts at 0).
  - **Another writer of the camera's controls** (SyncAI-Robot-Charger's `camera_control.py`,
    `v4l2-ctl` by hand) is not seen and wins until the next set.
  - With `stabilize` on, the warp's IMU time offset keeps assuming the configured exposure (one
    warning); `image_raw/compressed` is unaffected.
  - Not yet run against the camera: that the sensor follows a mid-stream change, how many frames
    it takes, and the capture rate over minutes of manual exposure (the charger saw it step down
    from 60 to 30 Hz through `vizion-ctl`, cause unknown; ROS stays at 10 Hz either way) are
    still to be measured on robot01.
- **On any pipeline error the node exits** and the launch file respawns it. A `device` that does
  not exist at start (a G23 without its rear camera, or one unplugged) is waited for instead,
  checked every 5 s, with one warning; the node serves no parameters until it appears.
- **Another GStreamer receiver** gets the RTP stream through `rtp_extra_clients`
  (`"127.0.0.1:5010"`, comma-separated for more), never by opening the camera or by binding the
  worker's 5008 (unicast: a second socket there takes packets from the worker instead of copying
  them). Raw RTP carries no SDP, so the receiver states the caps:
  ```bash
  gst-launch-1.0 udpsrc port=5010 \
      caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" \
    ! rtpjitterbuffer latency=50 ! rtpjpegdepay ! jpegdec ! videoconvert ! autovideosink
  ```
  In another container it needs host networking to be reachable at `127.0.0.1`. There is no RTSP
  server here; one (MediaMTX, `gst-rtsp-server`) would be such a receiver.

Parameters (all read-only but `exposure_override_us`) are documented in
[`params/camera_feeder_params.yaml`](params/camera_feeder_params.yaml).

## The robot model

The launch reads `[system] robot_model` from the instance INI (missing = `g23`, with a warning)
and runs **one node per camera** in its `MODEL_CAMERAS`, each under `<robot_id>/<camera>` with
`params/models/<model>_<camera>.yaml` laid over the factory file. It refuses a model with no
entry there and a camera with no file, and logs each camera it starts. Every camera gets
`frame_id` `<robot_id>/<camera>_camera_optical_frame` and its `camera_info` from
`config/calibration/<robot_id>/camera_<camera>.yaml`, and `livox/imu` is remapped to the robot's
`<robot_id>/livox/imu`.

| Model | Camera | Source | RTP to |
|---|---|---|---|
| g23 | front | `/dev/syncai/camera0` (V4L2) | 5008, and 5010 (robotdog) |
| g23 | rear | `/dev/syncai/camera1` (V4L2) | 5018 |
| m20 | front | `rtsp://10.21.31.103:8554/video1` | 5008 |
| m20 | rear | `rtsp://10.21.31.103:8554/video2` | 5018 |

`test/test_model_params.py` holds the table and the files together: every camera has its file,
a model file sets only keys the factory file has, and no two cameras of a model open the same
source or send to the same port.

### The G23

Two TechNexion VCS-AR0234-C, told apart by the udev rules' serial match, both at the factory
file's 1280x720@60 MJPEG with its ISP controls, and on ROS at its 10 Hz (every sixth frame).
`exposure_override_us` reaches each camera's own node; `syncai_landmark_detection` drives the
front one's. A G23 calibrated before the rear camera
came has its intrinsics as `camera0.yaml`: rename it to `camera_front.yaml`, or the front camera
streams without `camera_info`. A G23 without the rear camera runs its node anyway: it waits for
`/dev/syncai/camera1` and sends nothing.

### The M20

- Each stream is H.265 1280x720 at 30 fps from the perception board. The `source_override`
  depays it, decodes on `nvv4l2decoder` and encodes JPEG with `nvjpegenc`. That needs the L4T
  plugins (the robot container's nvidia runtime), and there is no software fallback, so the
  M20 files do not run in the Dev Container.
- `h265parse config-interval=-1` is required: `nvv4l2decoder` joining the stream mid-GOP
  otherwise never outputs a frame.
- RTP keeps the stream's 30 fps; ROS gets every third frame at the factory `ros_framerate`, 10.
  Measured on m20_103's front camera: ~28 fps RTP, 8-10 Hz ROS, frames 10-30 ms old at a
  subscriber.
- With no `v4l2src` the ISP controls are not written and `exposure_override_us` has no effect.

**This repo is itself a single colcon package** (`package.xml` / `Cargo.toml` live at the root),
laid out like SyncAI-Robot-State and SyncAI-Robot-Driver-Manager, and is pulled into
SyncAI-Robot-Workspace with vcstool as `src/syncai_camera_feeder`.

## Development environment

Open the repo in the Dev Container (`.devcontainer/`): ROS 2 Humble, Rust 1.85, the ros2_rust
underlay (built from source on the first image build, which is slow), GStreamer 1.20 with its
development headers, and `v4l-utils`. Build and test commands are in [CLAUDE.md](CLAUDE.md).

```bash
cd /workspace && colcon build --symlink-install
ros2 launch syncai_camera_feeder camera_feeder.launch.py
```

There is no camera in the Dev Container; see CLAUDE.md for the `videotestsrc` stand-in and for
passing the real device through on the robot.
