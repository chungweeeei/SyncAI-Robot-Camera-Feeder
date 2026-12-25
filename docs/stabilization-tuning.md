# Stabilization: how the values were measured

A dated record of the measurements behind the stabilization values in
`params/camera_feeder_params.yaml`. It is not kept up to date; the params file says what is in
use. Everything here was measured on robot01 (G23, AGX Orin,
front camera), at 30 fps unless stated.

## Bags recorded before the two fixes

- **Before 2026-10-16 17:50 (`ece6437`)** `videorate` did the rate limit and stamped each frame
  0-16.7 ms early, by an amount fixed per recording. An `imu_time_offset_ms` fitted on such a bag
  includes it.
- **Before 2026-10-20** `image_raw/compressed` carried the *warped* frames when `stabilize` was on,
  so those bags have no frames usable with `camera_info`.

## Intrinsics, rotation, zoom and time offset (2026-10-13)

Offline fit on `record/dp1f_1013_with_image`. The per-frame image shift against the yaw rate gives
fx ~675 px; a sweep of the other three minimised the far-field shake. `imu_to_camera_rpy_deg`
takes the lidar's 0.25 rad (14.3°) pitch back out. `imu_time_offset_ms` came out at +10 ms, flat
from +5 to +15.

`tools/eis_fit.py offset` on `record/dp1f_with_image` finds +11 ms, flat to ±1 ms and the same in
every 30 s window, and a scale of 1.08 on the gyro-predicted shift (fx ~726 px), possibly the lens
distortion. Both bags have `videorate` stamps, so the true offset lies between about -6 and +11 ms.

## Smoothing (2026-10-16 bag)

`tools/eis_fit.py filters` on `record/dp1f_with_image` (784 s). Vertical gait-band (1-6 Hz) shake
at the zoomed focal length; raw is 6.30 px. The pitch peaks at 3.8 Hz, the yaw at 1.9 Hz.

| Stages × τ | Pan lag | Outside clamped stretches | Overall | Clamped |
|---|---|---|---|---|
| 1 × 0.5 s (until 2026-10-19) | 0.5 s | 0.84 px (17 % of raw) | 1.73 px | 10.8 % |
| 2 × 0.25 s | 0.5 s | 0.66 px (14 %) | 1.67 px | 12.3 % |
| **2 × 0.35 s** | 0.7 s | 0.51 px (10.5 %) | 1.64 px | 13.2 % |

The overall column barely moves because the real shake passes straight through while the clamp
holds the view.

## Turn damping (2026-10-20)

Same bag and tool. Shake is vertical / horizontal, in px; "slide" is how far the view still turns
after a synthetic 0.5 rad/s turn stops.

| Reference (rad/s) | Slide | Walking straight | Turning | View behind in turns (median) |
|---|---|---|---|---|
| off | 5.6° | 0.89 / 6.31 | 3.21 / 17.61 | 4.7° |
| 0.30 | 3.2° | 0.99 / 6.13 | 3.80 / 16.79 | 4.2° |
| 0.20 | 1.1° | 1.12 / 6.45 | 4.71 / 16.98 | 3.6° |
| **0.15** | 0.4° | 1.28 / 6.89 | 5.38 / 17.84 | 3.2° |
| 0.10 | 0.0° | 1.55 / 7.70 | 6.09 / 20.41 | 2.4° |
| raw | | 5.09 / 17.52 | 8.51 / 24.22 | |

## Mahony gain

On the same bag the accelerometer term added 2.0 px RMS of vertical gait-band shake at `mahony_kp`
0.5 (the value until 2026-10-19), as much as the low-pass left of the real shake, and 0.2 px at
0.05.

## JPEG codec

Hardware against software, with a 200 Hz IMU and a release build: the node fell from ~2.5 to ~1.9
cores (the rayon warp dominates the rest), a frame's age at the warp from ~34 to ~23 ms and at a
ROS subscriber from ~53 to ~35 ms. The ages were measured on `videorate`'s stamps, so each is
overstated by up to 16.7 ms. At 60 fps the hardware codec saved nothing measurable (~3.2-3.3 cores
either way). The first frame after a start is ~370 ms old at the warp while the decoder
initialises.
