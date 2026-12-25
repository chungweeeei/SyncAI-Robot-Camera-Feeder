# syncai_camera_feeder (Rust)

The ROS 2 package `syncai_camera_feeder`, written with [`ros2_rust`](https://github.com/ros2-rust/ros2_rust)
(`rclrs` 0.8) and GStreamer. It is the single owner of each of the robot's cameras, one node per
camera, so that the WebRTC worker and ROS can stream the same camera at the same time:

```
/dev/syncai/camera0 ── v4l2src (MJPEG 1280x720@60) ── tee ─┬─ rtpjpegpay ─ udpsink 127.0.0.1:5008 ──► WebRTC worker
                                                           └─ rate limit @10 ─ appsink ─► <robot_id>/front/image_raw/compressed
```

SyncAI-Robot-Workspace pulls it in with vcstool as `src/syncai_camera_feeder` and starts it in its
nav, mapping and calibration sessions. It has run on both cameras of the G23 and of the Lynx M20.

## The node

| Direction | Name | Type / format | Notes |
|---|---|---|---|
| Publish | `image_raw/compressed` | `sensor_msgs/CompressedImage`, `format: jpeg` | The camera's own JPEG, at `ros_framerate` (10 Hz). Best effort, keep last 5: subscribe with SensorData QoS |
| Publish | `camera_info` | `sensor_msgs/CameraInfo` | Describes `image_raw/compressed`. Once at start, latched; only with a valid `camera_info_file` |
| Publish | `image_stabilized/compressed` | `sensor_msgs/CompressedImage`, `format: jpeg` | Only with `stabilize` on: the warped frames the WebRTC worker gets. No `camera_info` describes them |
| Subscribe | `livox/imu` (`imu_topic`) | `sensor_msgs/Imu` | Only with `stabilize` on. The launch remaps it to `<robot_id>/livox/imu`, out of the camera's namespace |
| Send | `udp://<rtp_host>:<rtp_port>` | RTP/JPEG (RFC 2435), payload type 26 | For the WebRTC worker, at `framerate` (`ros_framerate` with `stabilize` on) |
| Send | each of `rtp_extra_clients` | the same RTP/JPEG packets | Empty by default; see [Another RTP receiver](#another-rtp-receiver) |

Parameters are documented in [`params/camera_feeder_params.yaml`](params/camera_feeder_params.yaml).
All are read-only but `exposure_override_us`.

- **Stamps are capture time**, not arrival time.
- **On any pipeline error the node exits** and the launch file respawns it 2 s later. A `device`
  that does not exist at start (a G23 without its rear camera) is waited for instead, checked every
  5 s, with one warning; the node serves no parameters until it appears.

### Calibration (`camera_info`)

The YAML `camera_calibration` writes (`ost.yaml`), at
`~/robot_ws/config/calibration/<robot_id>/camera_<camera>.yaml`. A missing or malformed file, or
one calibrated at another resolution, publishes no `camera_info` and warns; the images go on.

It is latched, not beside every frame: subscribe with `TRANSIENT_LOCAL` durability (a volatile
subscriber that joins later receives nothing), and do not pair it with images by stamp, which is
the node's start. `ros2 bag play` on Humble needs a QoS override marking the topic transient local.

### Exposure override

`exposure_override_us` changes the exposure while streaming (microseconds, clamped to 100–16600
and rounded to 100; 0 = back to the configured `auto_exposure` / `exposure_time`):

```bash
ros2 param set /<robot_id>/front/syncai_camera_feeder exposure_override_us 4000
ros2 param set /<robot_id>/front/syncai_camera_feeder exposure_override_us 0
```

`syncai_landmark_detection`'s ArUco detector is its caller: auto exposure meters the whole frame,
so the dock's marker burns out. Limits to know:

- **Every viewer of the camera gets the darker picture** while it lasts: there is one sensor.
- **A failed write is not reported.** Check with
  `v4l2-ctl -d /dev/syncai/camera0 --get-ctrl exposure_time_absolute`.
- **Nothing gives the override back for a caller that died**; it lasts until a set of 0 or this
  node's restart.
- **Another writer of the camera's controls** (`v4l2-ctl` by hand, SyncAI-Robot-Charger's
  `camera_control.py`) is not seen and wins until the next set.
- Not yet measured on the camera: how many frames a change takes to show, and the capture rate
  over minutes of manual exposure.

### Stabilization

`stabilize: true` (off by default) feeds the WebRTC branch a gyro-stabilized image: rotation only,
from the lidar's IMU. `image_raw/compressed` stays the camera's own JPEG, so `camera_info` and TF
still describe it.

```
v4l2src (MJPEG @60) ── rate limit ── tee ─┬─ appsink ─► image_raw/compressed
                                          └─ JPEG decode (I420) ── appsink ─┐
                                                <robot_id>/livox/imu ───────┤ warp by the orientation at capture time (Rust)
                 appsrc ◄───────────────────────────────────────────────────┘
                   └─ JPEG encode ── tee ─┬─ rtpjpegpay ─ udpsink ──► WebRTC worker
                                          └─ appsink ─► image_stabilized/compressed
```

- It needs the intrinsics (`fx` … `cy`) and `imu_to_camera_rpy_deg` calibrated.
- The WebRTC view then runs at `ros_framerate`, 10 fps at the factory value. The smoothing was
  fitted at 30 fps, so a camera that turns it on sets its own `ros_framerate`.
- On a Jetson the JPEG codec runs in hardware (`jpeg_codec: auto`), elsewhere on the CPU; the warp
  is always on the CPU.
- Without IMU samples the frames pass through, zoomed but unwarped, with a throttled warning. That
  is what an M20 would do: nothing publishes `livox/imu` there, and no other `imu_topic` has been
  tried.

How the values were measured is in [docs/stabilization-tuning.md](docs/stabilization-tuning.md),
with what is wrong with bags recorded before 2026-10-20; `tools/eis_fit.py` fits them again from a
bag.

### Another RTP receiver

Give it a port through `rtp_extra_clients` (`"127.0.0.1:5010"`, comma-separated for more), never by
opening the camera or by binding the worker's port, which would take packets from the worker. Raw
RTP carries no SDP, so the receiver states the caps:

```bash
gst-launch-1.0 udpsrc port=5010 \
    caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" \
  ! rtpjitterbuffer latency=50 ! rtpjpegdepay ! jpegdec ! videoconvert ! autovideosink
```

In another container it needs host networking to be reachable at `127.0.0.1`.

## Robot models

```bash
ros2 launch syncai_camera_feeder camera_feeder.launch.py   # system_config:=<ini>  params_file:=<yaml>
```

The launch reads `[system] robot_id` and `robot_model` (missing = `g23`, with a warning) from the
instance INI and runs one node per camera of the model under `<robot_id>/<camera>`, with
`params/models/<model>_<camera>.yaml` laid over the factory file and `frame_id`
`<robot_id>/<camera>_camera_optical_frame`. It refuses a model or a camera it has no entry or file
for.

| Model | Camera | Source | RTP to |
|---|---|---|---|
| g23 | front | `/dev/syncai/camera0` (V4L2) | 5008, and 5010 (robotdog) |
| g23 | rear | `/dev/syncai/camera1` (V4L2) | 5018 |
| m20 | front | `rtsp://10.21.31.103:8554/video1` | 5008 |
| m20 | rear | `rtsp://10.21.31.103:8554/video2` | 5018 |

5008 and 5018 are the worker's `VIDEO_RTP_IN_PORT` and `VIDEO_RTP_IN_PORT_2`.

**G23**: two TechNexion VCS-AR0234-C, told apart by the udev rules' serial match. A G23 calibrated
before the rear camera came has its intrinsics as `camera0.yaml`: rename it to `camera_front.yaml`,
or the front camera streams without `camera_info`.

**M20**: each stream is H.265 1280x720 at 30 fps from the perception board, transcoded to JPEG on
the Jetson's hardware (no software fallback). With no `v4l2src` the ISP controls are not written
and `exposure_override_us` has no effect. Measured on m20_103's front camera: ~28 fps RTP, 8–10 Hz
ROS, frames 10–30 ms old at a subscriber.

## Development

Open the repo in the Dev Container (`.devcontainer/`): ROS 2 Humble, Rust 1.85, the ros2_rust
underlay (built from source on the first image build, which is slow) and GStreamer 1.20.
[CLAUDE.md](CLAUDE.md) has the build and test commands, the stand-in for the camera that a
development machine does not have, and the constraints on the code.
