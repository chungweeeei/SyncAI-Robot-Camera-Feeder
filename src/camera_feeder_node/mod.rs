mod bus;
mod camera_info;
mod eis;
mod imu;
mod math;
mod parameters;
mod pipeline;
mod rate_limit;
mod stamp;
mod warp;
mod warp_bridge;

use std::error::Error;
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::{Duration, Instant};

use gstreamer as gst;
use gstreamer::prelude::*;
use gstreamer_app as gst_app;
use rclrs::*;
// Aliased: `rclrs::*` also exports a `Time` (the clock reading), and the message type must not be
// mistaken for it.
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::{CameraInfo, CompressedImage, Imu};
use ros_env::std_msgs::msg::Header;

use bus::BusWatch;
use eis::Stabilizer;
use imu::{ImuBuffer, ImuSample, SharedImu};
use parameters::{Config, Parameters, StabilizeConfig};
use pipeline::{JpegCodec, JpegCodecChoice, PipelineConfig, SensorControls, StabilizedPipelines};
use rate_limit::RateLimiter;
use stamp::FrameTiming;
use warp_bridge::{SharedStamps, WarpTiming};

/// Two seconds of IMU history at 200 Hz.
const IMU_HISTORY: usize = 400;
/// How often a missing camera device is looked for again.
const DEVICE_POLL_PERIOD: Duration = Duration::from_secs(5);
/// How often a warning that would otherwise repeat for every frame is logged.
const LOG_THROTTLE: Duration = Duration::from_secs(5);

/// The sole opener of one camera: a capture pipeline whose MJPEG stream is teed to the WebRTC
/// worker as RTP/JPEG and to ROS on `image_raw/compressed`.
///
/// With `stabilize` on, the capture pipeline also tees into a raw appsink, each decoded frame is
/// warped by the IMU orientation at its capture time (`warp_bridge.rs`), and a second, output
/// pipeline encodes the warped frames for the RTP branch and for `image_stabilized/compressed`
/// (see `pipeline::build_stabilized_pipelines`).
///
/// # Threading
///
/// No rclrs worker or timer. Two callbacks run on the executor thread `main.rs` spins: the IMU
/// subscription, which only pushes the sample into the buffer shared with the warp, and a set of
/// `exposure_override_us` (`follow_exposure_override`). Frames are published straight from an
/// appsink's GStreamer streaming thread (an rclrs `Publisher` is an `Arc` and `publish` takes
/// `&self`); the warp runs on the capture pipeline's streaming thread, fanned out across rayon's
/// workers. Each pipeline's bus is watched on a thread of its own.
pub struct CameraFeederNode {
    // Drop::drop takes the pipelines to NULL first; the fields then drop in declaration order, so
    // the bus watchers are joined before the last pipeline references and the node go away.
    _bus_watches: Vec<BusWatch>,
    _imu_subscription: Option<Subscription<Imu>>,
    /// Held, never published to again: the latched sample lives in this writer, so dropping it
    /// would take the calibration away from every subscriber that joins later.
    _camera_info: Option<Publisher<CameraInfo>>,
    /// The capture pipeline: the one that opens the camera.
    pipeline: gst::Pipeline,
    /// The stabilized path's output pipeline (`appsrc ! jpegenc|nvjpegenc ! tee …`).
    output_pipeline: Option<gst::Pipeline>,
    _parameters: Parameters,
    node: Node,
}

impl CameraFeederNode {
    pub fn new(node: Node) -> Result<Self, Box<dyn Error>> {
        let (parameters, config) = Parameters::declare(&node)?;

        // A model's table names every camera it may carry, and a robot may lack one (a G23 with no
        // rear camera): wait for the device rather than fail, exit and respawn every 2 s.
        if config.pipeline.source_override.trim().is_empty() {
            wait_for_device(&node, &config.pipeline.device);
        }

        let publisher = image_publisher(&node, "image_raw/compressed")?;
        let camera_info = camera_info_publisher(&node, &config)?;

        let (pipeline, stabilized) = match &config.stabilize {
            None => {
                let description = pipeline::build_pipeline_string(&config.pipeline);
                log_info!(node.logger(), "[CameraFeederNode] pipeline: {description}");
                (parse(&description)?, None)
            }
            Some(stabilize) => {
                let codec = jpeg_codec(stabilize.jpeg_codec, node.logger())?;
                let StabilizedPipelines { capture, output } =
                    pipeline::build_stabilized_pipelines(&config.pipeline, codec);
                log_info!(
                    node.logger(),
                    "[CameraFeederNode] capture pipeline: {capture}"
                );
                log_info!(
                    node.logger(),
                    "[CameraFeederNode] output pipeline: {output}"
                );
                let (capture, output) = (parse(&capture)?, parse(&output)?);
                let imu = connect_warp(&node, &config, stabilize, &capture, &output)?;
                (capture, Some((output, imu)))
            }
        };
        let (output_pipeline, imu_subscription) = stabilized.unzip();

        // The camera's own frames, in both modes.
        limit_rate(&pipeline, &config.pipeline)?;
        appsink(&pipeline, pipeline::ROS_SINK_NAME)?.set_callbacks(frame_publisher(
            publisher,
            node.get_clock(),
            node.logger().clone(),
            config.frame_id.clone(),
            StampSource::PipelineClock,
        ));

        // Before PLAYING, so an error during the state change is already being watched for.
        let mut bus_watches = Vec::new();
        for p in output_pipeline.iter().chain(std::iter::once(&pipeline)) {
            bus_watches.push(BusWatch::start(p.clone(), node.logger().clone())?);
        }

        // The output pipeline first: it must be ready to take frames when the capture starts.
        if let Some(output) = &output_pipeline {
            start(output, node.logger())?;
        }
        if let Err(err) = start(&pipeline, node.logger()) {
            if let Some(output) = &output_pipeline {
                stop(output, node.logger());
            }
            return Err(err);
        }

        follow_exposure_override(
            &parameters.exposure_override_us,
            &pipeline,
            config.pipeline.sensor_controls.clone(),
            config.stabilize.is_some(),
            node.logger(),
        );

        log_streaming(&config, node.logger());

        Ok(Self {
            _bus_watches: bus_watches,
            _imu_subscription: imu_subscription,
            _camera_info: camera_info,
            pipeline,
            output_pipeline,
            _parameters: parameters,
            node,
        })
    }
}

impl Drop for CameraFeederNode {
    fn drop(&mut self) {
        // Runs only on an orderly shutdown — rclrs installs no SIGINT handler, so Ctrl-C and
        // SIGTERM end the process without it, and the kernel closes the device instead.
        // Capture first (it holds the device and feeds the other), then the output.
        stop(&self.pipeline, self.node.logger());
        if let Some(output) = &self.output_pipeline {
            stop(output, self.node.logger());
        }
    }
}

/// The two ends of the warp: the capture pipeline's raw appsink feeds the output pipeline's appsrc
/// through it, and the output's appsink publishes `image_stabilized/compressed`. Returns the IMU
/// subscription the warp takes its orientations from.
fn connect_warp(
    node: &Node,
    config: &Config,
    stabilize: &StabilizeConfig,
    capture: &gst::Pipeline,
    output: &gst::Pipeline,
) -> Result<Subscription<Imu>, Box<dyn Error>> {
    let appsrc = output
        .by_name(pipeline::WARPED_SRC_NAME)
        .and_then(|element| element.downcast::<gst_app::AppSrc>().ok())
        .ok_or("the output pipeline has no appsrc for the warped frames")?;

    // The camera's frame_id although no fixed K or TF describes the warped frames: they are for
    // watching and recording the operator's view, not projecting.
    let stamps: SharedStamps = Arc::default();
    appsink(output, pipeline::STABILIZED_SINK_NAME)?.set_callbacks(frame_publisher(
        image_publisher(node, "image_stabilized/compressed")?,
        node.get_clock(),
        node.logger().clone(),
        config.frame_id.clone(),
        StampSource::Table(Arc::clone(&stamps)),
    ));

    let imu: SharedImu = Arc::new((
        Mutex::new(ImuBuffer::new(IMU_HISTORY, stabilize.mahony)),
        Condvar::new(),
    ));
    appsink(capture, pipeline::RAW_SINK_NAME)?.set_callbacks(warp_bridge::raw_frame_warper(
        appsrc,
        Arc::clone(&imu),
        Stabilizer::new(stabilize.eis),
        WarpTiming {
            frame_time_offset_ns: stabilize.frame_time_offset_ns,
            max_imu_wait: stabilize.max_imu_wait,
            frame_duration: gst::ClockTime::from_nseconds(
                1_000_000_000 / u64::from(config.pipeline.ros_framerate.max(1)),
            ),
        },
        stamps,
        node.get_clock(),
        node.logger().clone(),
    ));
    Ok(imu_subscription(node, stabilize, imu)?)
}

/// The one startup line that says what this node streams and where.
fn log_streaming(config: &Config, logger: &Logger) {
    let PipelineConfig {
        width,
        height,
        framerate,
        ros_framerate,
        ..
    } = &config.pipeline;
    let rtp_destinations = config.pipeline.rtp_destinations();
    let Some(StabilizeConfig {
        imu_topic,
        eis,
        mahony,
        ..
    }) = &config.stabilize
    else {
        log_info!(
            logger,
            "[CameraFeederNode] streaming {width}x{height}@{framerate} to {rtp_destinations} \
             (RTP/JPEG) and image_raw/compressed @{ros_framerate}"
        );
        return;
    };
    let turn_damping = eis.turn_damping.map_or_else(
        || "no turn damping".to_string(),
        |d| {
            format!(
                "turn damping above {} rad/s, halved at +{} rad/s",
                d.deadband_rad_s, d.reference_rad_s
            )
        },
    );
    log_info!(
        logger,
        "[CameraFeederNode] streaming {width}x{height}@{framerate}, stabilized by {imu_topic} \
         (zoom {}, {} x tau {} s, {turn_damping}, mahony kp {}) at {ros_framerate} fps to \
         {rtp_destinations} (RTP/JPEG) and image_stabilized/compressed; image_raw/compressed \
         unstabilized",
        eis.zoom,
        eis.smoothing_order.stages(),
        eis.smoothing_tau_s,
        mahony.kp,
    );
}

/// The publisher of a JPEG topic. SensorData QoS: a best-effort publisher cannot satisfy a
/// RELIABLE subscriber, so subscribe with SensorData QoS too.
fn image_publisher(node: &Node, topic: &str) -> Result<Publisher<CompressedImage>, RclrsError> {
    node.create_publisher(topic.keep_last(5).best_effort().volatile())
}

/// The stabilized path's codec: `choice` resolved against the elements the GStreamer registry
/// actually has, because the same params file runs on the robot (L4T plugins injected by the
/// nvidia runtime) and in the Dev Container (none).
fn jpeg_codec(choice: JpegCodecChoice, logger: &Logger) -> Result<JpegCodec, Box<dyn Error>> {
    let missing =
        pipeline::missing_nvidia_elements(|name| gst::ElementFactory::find(name).is_some());
    let codec = pipeline::resolve_codec(choice, &missing)
        .map_err(|err| format!("[CameraFeederNode] {err}"))?;
    if choice == JpegCodecChoice::Auto && codec == JpegCodec::Software {
        log_info!(
            logger,
            "[CameraFeederNode] jpeg_codec auto: no {} in this GStreamer, so frames are decoded \
             and encoded on the CPU",
            missing.join(" / ")
        );
    } else {
        log_info!(
            logger,
            "[CameraFeederNode] jpeg_codec {choice:?}: decoding and encoding with {codec:?}"
        );
    }
    Ok(codec)
}

fn parse(description: &str) -> Result<gst::Pipeline, Box<dyn Error>> {
    Ok(gst::parse::launch(description)?
        .downcast::<gst::Pipeline>()
        .map_err(|_| "the pipeline description did not produce a gst::Pipeline")?)
}

/// Drops frames down to `ros_framerate` at the pipeline's rate-limit element, by PTS and without
/// restamping the ones it keeps (`rate_limit.rs` has why not `videorate`). Nothing to do at full
/// rate, where the element does not exist.
///
/// A sink-pad probe, so a dropped frame never enters the element, nor the queue and decoder after
/// it on the stabilized path. The lock is never contended; a probe must be `Fn + Sync`.
///
/// A rejected frame is returned as `Handled`, not `Drop`: on `Drop` gstreamer-rs (0.24.5, and
/// 0.25.4 the same) frees the buffer and GStreamer 1.20 then unrefs the NULL left behind, a
/// CRITICAL for every dropped frame. `Handled` says the probe consumed the buffer, which is what
/// the binding did.
fn limit_rate(pipeline: &gst::Pipeline, config: &PipelineConfig) -> Result<(), Box<dyn Error>> {
    if !pipeline::is_rate_limited(config) {
        return Ok(());
    }
    let pad = pipeline
        .by_name(pipeline::RATE_LIMIT_NAME)
        .and_then(|element| element.static_pad("sink"))
        .ok_or("the pipeline has no rate-limit element")?;
    let limiter = Mutex::new(RateLimiter::new(config.framerate, config.ros_framerate));
    pad.add_probe(gst::PadProbeType::BUFFER, move |_, info| {
        let pts = info
            .buffer()
            .and_then(|buffer| buffer.pts())
            .map(gst::ClockTime::nseconds);
        if limiter
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .keep(pts)
        {
            gst::PadProbeReturn::Ok
        } else {
            gst::PadProbeReturn::Handled
        }
    })
    .ok_or("the rate-limit probe could not be added")?;
    Ok(())
}

fn appsink(pipeline: &gst::Pipeline, name: &str) -> Result<gst_app::AppSink, Box<dyn Error>> {
    pipeline
        .by_name(name)
        .and_then(|element| element.downcast::<gst_app::AppSink>().ok())
        .ok_or_else(|| format!("the pipeline has no appsink named {name}").into())
}

/// Blocks until `device` exists. A missing udev symlink is a camera this robot does not have or
/// one that is unplugged; the pipeline is built only once it is there, so nothing is rebuilt.
fn wait_for_device(node: &Node, device: &str) {
    let path = std::path::Path::new(device);
    if path.exists() {
        return;
    }
    log_warn!(
        node.logger(),
        "[CameraFeederNode] {device} does not exist (no such camera on this robot, or unplugged); \
         waiting for it"
    );
    while !path.exists() {
        std::thread::sleep(DEVICE_POLL_PERIOD);
    }
    log_info!(
        node.logger(),
        "[CameraFeederNode] {device} appeared; starting"
    );
}

/// PLAYING, or back to NULL so the device is released before the process exits for respawn.
fn start(pipeline: &gst::Pipeline, logger: &Logger) -> Result<(), Box<dyn Error>> {
    if let Err(err) = pipeline.set_state(gst::State::Playing) {
        stop(pipeline, logger);
        return Err(format!(
            "[CameraFeederNode] pipeline {} failed to start: {err}",
            pipeline.name()
        )
        .into());
    }
    Ok(())
}

fn stop(pipeline: &gst::Pipeline, logger: &Logger) {
    if let Err(err) = pipeline.set_state(gst::State::Null) {
        log_error!(
            logger,
            "[CameraFeederNode] pipeline {} did not reach NULL: {err}",
            pipeline.name()
        );
    }
}

/// Applies `exposure_override_us` to the streaming camera, now and at every later set.
///
/// The write is `v4l2src`'s `extra-controls` property, which GStreamer 1.20 applies at once while
/// the device is open, with the string the capture starts on and only the exposure changed. It
/// runs on the executor thread while the streaming thread dequeues buffers from the same device.
///
/// **A failed write is not visible here**: the property set returns nothing. The line this logs is
/// what was asked of the camera; `v4l2-ctl --get-ctrl` is what it did.
///
/// Under a `source_override` there is no camera: a set is accepted (the caller must not have to
/// know) and logged as having no effect.
fn follow_exposure_override(
    parameter: &MandatoryParameter<i64>,
    pipeline: &gst::Pipeline,
    base: SensorControls,
    stabilized: bool,
    logger: &Logger,
) {
    let source = pipeline.by_name(pipeline::CAMERA_SRC_NAME);
    let logger = logger.clone();
    let previous_us = AtomicI64::new(0);
    let warned_stabilized = AtomicBool::new(false);
    let apply = move |requested_us: &i64| {
        let requested_us = *requested_us;
        let previous_us = previous_us.swap(requested_us, Ordering::Relaxed);
        let Some(source) = &source else {
            log_warn!(
                &logger,
                "[CameraFeederNode] exposure_override_us {previous_us} -> {requested_us}: no \
                 effect, the pipeline has no v4l2src (source_override is set)"
            );
            return;
        };
        let controls =
            pipeline::sensor_controls(&pipeline::with_exposure_override(&base, requested_us));
        let structure = match controls.parse::<gst::Structure>() {
            Ok(structure) => structure,
            Err(err) => {
                log_error!(
                    &logger,
                    "[CameraFeederNode] exposure_override_us {previous_us} -> {requested_us}: \
                     not written, \"{controls}\" is not a GstStructure: {err}"
                );
                return;
            }
        };
        let started = Instant::now();
        source.set_property("extra-controls", structure);
        log_info!(
            &logger,
            "[CameraFeederNode] exposure_override_us {previous_us} -> {requested_us}: wrote \
             \"{controls}\" in {:.1} ms",
            started.elapsed().as_secs_f64() * 1e3
        );
        // The warp's frame_time_offset_ns is computed once, from the configured exposure. Not
        // followed: the fleet runs stabilize off, and the detector reads image_raw/compressed.
        if stabilized && requested_us != 0 && !warned_stabilized.swap(true, Ordering::Relaxed) {
            log_warn!(
                &logger,
                "[CameraFeederNode] exposure_override_us is set with stabilize on: the warp's \
                 IMU time offset still assumes the configured exposure, so the stabilized view \
                 is warped up to half the exposure difference early or late while it lasts"
            );
        }
    };
    let initial_us = parameter.get();
    if initial_us != 0 {
        apply(&initial_us);
    }
    parameter.on_change(apply);
}

/// The IMU subscription: every sample goes into the shared buffer, and the warp waiting for one
/// is woken.
fn imu_subscription(
    node: &Node,
    config: &StabilizeConfig,
    imu: SharedImu,
) -> Result<Subscription<Imu>, RclrsError> {
    let use_header_stamp = config.imu_use_header_stamp;
    let accel_scale = config.accel_scale;
    let clock = node.get_clock();
    let logger = node.logger().clone();
    // SensorData QoS: compatible with a reliable or a best-effort publisher (the Livox driver's
    // is best-effort).
    node.create_subscription(
        config.imu_topic.as_str().sensor_data_qos(),
        move |msg: Imu| {
            let stamp_ns = if use_header_stamp {
                i64::from(msg.header.stamp.sec) * 1_000_000_000
                    + i64::from(msg.header.stamp.nanosec)
            } else {
                clock.now().nsec
            };
            let sample = ImuSample {
                stamp_ns,
                gyro_rad_s: [
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                ],
                accel_m_s2: [
                    msg.linear_acceleration.x * accel_scale,
                    msg.linear_acceleration.y * accel_scale,
                    msg.linear_acceleration.z * accel_scale,
                ],
            };
            let (buffer, condvar) = &*imu;
            let accepted = buffer
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .push(sample);
            if accepted {
                condvar.notify_all();
            } else {
                log_warn!(
                    logger.throttle(LOG_THROTTLE),
                    "[ImuSubscription] dropped a sample that is not newer than the previous one \
                     (or not finite); stamp {stamp_ns}"
                );
            }
        },
    )
}

/// Publishes the calibration once, latched, and returns the publisher that holds it; `None` (with
/// the reason logged) when there is no calibration that describes `image_raw/compressed`.
///
/// Only a TRANSIENT_LOCAL subscriber gets the sample after it went out, and nothing pairs an image
/// with it by stamp: the header stamp is the node's start.
///
/// None of the failures stops the node: the camera still serves its streams without a
/// calibration, and an exit would only respawn into the same file.
fn camera_info_publisher(
    node: &Node,
    config: &Config,
) -> Result<Option<Publisher<CameraInfo>>, RclrsError> {
    let path = config.camera_info_file.as_str();
    if path.is_empty() {
        log_info!(
            node.logger(),
            "[CameraFeederNode] no camera_info_file; camera_info is not published"
        );
        return Ok(None);
    }
    let parsed = std::fs::read_to_string(path)
        .map_err(|err| err.to_string())
        .and_then(|text| camera_info::parse(&text, config.pipeline.width, config.pipeline.height));
    let calibration = match parsed {
        Ok(calibration) => calibration,
        Err(err) => {
            log_warn!(
                node.logger(),
                "[CameraFeederNode] {path}: {err}; camera_info is not published"
            );
            return Ok(None);
        }
    };
    log_info!(
        node.logger(),
        "[CameraFeederNode] camera_info from {path}: {} fx {} fy {} cx {} cy {}",
        calibration.distortion_model,
        calibration.k[0],
        calibration.k[4],
        calibration.k[2],
        calibration.k[5],
    );

    // Reliable as well as transient local: DDS hands the stored sample to a late joiner only over
    // a reliable connection. Depth 1 because there is only ever the one sample.
    let publisher: Publisher<CameraInfo> =
        node.create_publisher("camera_info".keep_last(1).reliable().transient_local())?;
    let (sec, nanosec) = stamp::to_sec_nanosec(node.get_clock().now().nsec);
    let message = CameraInfo {
        header: Header {
            stamp: TimeMsg { sec, nanosec },
            frame_id: config.frame_id.clone(),
        },
        width: calibration.width,
        height: calibration.height,
        distortion_model: calibration.distortion_model,
        d: calibration.d,
        k: calibration.k,
        r: calibration.r,
        p: calibration.p,
        ..Default::default()
    };
    if let Err(err) = publisher.publish(message) {
        // Nothing would ever retry it, so a failure here means no calibration for this run.
        log_warn!(
            node.logger(),
            "[CameraFeederNode] camera_info publish failed: {err}; camera_info is not published"
        );
        return Ok(None);
    }
    Ok(Some(publisher))
}

/// Where an appsink's callback takes a frame's capture stamp from.
enum StampSource {
    /// Computed here from the pipeline clock: the appsink is on the capture pipeline
    /// (`image_raw/compressed`, in both modes).
    PipelineClock,
    /// Looked up by PTS: the appsink is on the output pipeline (`image_stabilized/compressed`),
    /// and the warp recorded the stamp it computed on the capture pipeline.
    Table(SharedStamps),
}

/// The capture stamp of the frame in `buffer`, read off the pipeline `sink` is on: both its clock
/// and its base time are the sink's too, so a callback needs no pipeline reference. `ros_now` must
/// have been read just before the call.
fn capture_stamp_ns(sink: &gst_app::AppSink, buffer: &gst::BufferRef, ros_now: i64) -> i64 {
    let timing = FrameTiming {
        clock_now: sink.clock().map(|clock| clock.time().nseconds()),
        base_time: sink.base_time().map(gst::ClockTime::nseconds),
        pts: buffer.pts().map(gst::ClockTime::nseconds),
    };
    stamp::capture_stamp_ns(ros_now, timing)
}

/// The appsink callbacks: each sample becomes one `CompressedImage`, published on the streaming
/// thread.
///
/// A publish error is logged (throttled) and the frame dropped: returning an error to GStreamer
/// would stop the whole pipeline, the RTP branch with it. The closure must not capture the
/// pipeline, which owns the appsink, which owns the closure: a cycle that is never freed.
///
/// The first-frame log is a flag of this closure's, not `logger.once()`: rclrs keeps `once` per
/// call site, and with `stabilize` on two of these closures share it.
fn frame_publisher(
    publisher: Publisher<CompressedImage>,
    clock: Clock,
    logger: Logger,
    frame_id: String,
    stamp_source: StampSource,
) -> gst_app::AppSinkCallbacks {
    let topic = publisher.topic_name();
    let mut published_any = false;
    gst_app::AppSinkCallbacks::builder()
        .new_sample(move |sink| {
            let sample = sink.pull_sample().map_err(|_| gst::FlowError::Eos)?;
            let Some(buffer) = sample.buffer() else {
                return Ok(gst::FlowSuccess::Ok);
            };
            let map = buffer.map_readable().map_err(|_| gst::FlowError::Error)?;

            let ros_now = clock.now().nsec;
            let stamp_ns = match &stamp_source {
                StampSource::PipelineClock => capture_stamp_ns(sink, buffer, ros_now),
                StampSource::Table(table) => buffer
                    .pts()
                    .and_then(|pts| {
                        table
                            .lock()
                            .unwrap_or_else(PoisonError::into_inner)
                            .take(pts.nseconds())
                    })
                    .unwrap_or_else(|| {
                        log_warn!(
                            logger.throttle(LOG_THROTTLE),
                            "[CameraFeederNode] no capture stamp recorded for this frame; \
                             stamped on arrival"
                        );
                        ros_now
                    }),
            };
            let (sec, nanosec) = stamp::to_sec_nanosec(stamp_ns);

            let message = CompressedImage {
                header: Header {
                    stamp: TimeMsg { sec, nanosec },
                    frame_id: frame_id.clone(),
                },
                format: "jpeg".to_string(),
                data: map.as_slice().to_vec(),
            };

            match publisher.publish(message) {
                Ok(()) if !published_any => {
                    published_any = true;
                    log_info!(
                        &logger,
                        "[CameraFeederNode] first frame published on {topic} ({} bytes)",
                        map.len(),
                    );
                }
                Ok(()) => {}
                Err(err) => log_warn!(
                    logger.throttle(LOG_THROTTLE),
                    "[CameraFeederNode] publish on {topic} failed, frame dropped: {err}",
                ),
            }
            Ok(gst::FlowSuccess::Ok)
        })
        .build()
}
