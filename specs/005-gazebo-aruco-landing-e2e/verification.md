# Verification: Gazebo ArUco Landing End-to-End

**Date**: 2026-11-28
**Base commit**: `e84de55`
**Physical hardware/flight**: NOT RUN

- `./uavcup sim-setup`: 6 packages built. Host `colcon test` and
  `colcon test-result --verbose`: 109 tests, zero failures. `bash -n uavcup`
  and `shellcheck uavcup` passed.
- Docker `./uavcup unit-test` and `./uavcup doctor`: unavailable on this PC.
- `sim-landing-gazebo` (headless), `sim-landing-agent`, `sim-landing-px4`,
  `sim-qgc`, and `sim-landing-stack`: PX4 attached to the free-flight world,
  XRCE used UDP 8890 and domain 42, and PX4 reported a localhost MAVLink
  partner and Ready for takeoff.
- `sim-landing-check startup`: PASS with preflight, local XY/Z and attitude
  valid. PX4 reported arming state 1, nav state 4, and landed true.
- `sim-request-offboard` with adapter disabled and `sim-landing-start` with
  PID disabled returned `success=False`. Explicit PID enable left it
  enabled and idle. It was then disabled.
- `sim-landing-record`: startup bag
  `artifacts/gazebo_aruco_landing/landing_20261128_075201` contains 9,213
  messages over 54.4 seconds. Counts were zero for cmd_vel, heartbeat,
  trajectory setpoint, and vehicle command. Bridge publisher endpoints are
  present when the full stack is loaded. The detector-only profile is separate.
- Explicit adapter enable while disarmed produced zero horizontal velocity and
  an altitude target clamped to 0.20 m. Adapter disable stopped publication.
  PX4 was kept disarmed throughout these checks.
- NOT RUN: manual QGC arm, takeoff, approach, airborne Offboard takeover,
  descent, landing/disarm and flight rosbag. Follow
  `docs/GAZEBO_ARUCO_LANDING_E2E.md`.
- NOT RUN: Raspberry Pi synchronization and physical hardware checks.

## Camera freshness follow-up

Base `bd0b7de`. Camera-only verification used `UAV_SIM_HEADLESS=1 ./uavcup
sim-gazebo` and the production detector with `input_mode:=ros_topic`,
without PX4, PID or the adapter running. The bridge probe instruments callback
entry, ROS publisher entry, ROS receipt and pose receipt. A Gazebo clock
subscriber in a separate process is the time reference. The local probe is
`artifacts/sitl_camera_latency_probe.py` and needs the host ROS/workspace setup
and the SITL domain 42 environment. Run it instead of a second camera bridge.

Median capture age per 5 s window, in seconds of Gazebo simulation time:

| Revision | Raw Gazebo receiver | Bridge callback entry | ROS Image publish | ROS Image receipt |
|---|---|---|---|---|
| Baseline | 0.586 / 1.360 / 2.148 | 0.520 / 1.300 / 2.074 | 0.598 / 1.372 / 2.154 | 0.604 / 1.360 / 2.148 |
| Patched | 0.008 / 0.008 / 0.008 | 0.008 / 0.008 / 0.008 | 0.016 / 0.016 / 0.016 | 0.020 / 0.020 / 0.020 |

The baseline raw-image observer shares the Python process with the instrumented
bridge. The clock observer is separate to avoid delayed clock callbacks masking
the increasing image age. The comparable 15 s runs observed 191 and 225 calls
at the ROS publisher. Worst publish age was 2.556 s and 0.064 s, respectively.
The earlier 199 s field observation was not reproduced at that magnitude.
The fixed-size 640×480 RGB conversion took 76.25 ms versus 0.62 ms in a
microbenchmark. The change avoids the per-byte ROS message setter validation
and moves conversion/publish out of transport callbacks.

The 60 s patched run with the independent clock recorded 900 image publish
calls (15 FPS). Publish age had a 20 ms median in each of the 12 windows and
an 88 ms maximum. Pose age peaked at 92 ms including startup. No accumulating
lag was observed.

`./uavcup sim-setup` built six packages. Host `colcon test` across perception,
control, bridge, bringup and simulation reported 114 tests and zero failures.
Regression tests verify latest-frame replacement, rejection of increasing
but stale timestamps in PID/readiness, and checks for pause/reset.
`./uavcup unit-test` and `./uavcup doctor` could not start because Docker
is unavailable on the PC.

No flight or Pi tests were performed for this patch. In a separate static
raw-image test around 1.7 m, the native detector recognized 0/24, versus 24/24
when the same frames were enlarged 3× offline. Upscaling is not in the patch.
The adapter altitude target on ABORT remains unchanged.

## Gazebo 1280×960 camera update

- `./uavcup sim-setup`: 6 packages built in 11.6 s.
- `colcon test --packages-select px4_uavcup_simulation px4_uavcup_perception px4_uavcup_control px4_uavcup_px4_bridge px4_uavcup_bringup`
  and `colcon test-result --verbose`: 114 tests, 0 errors, 0 failures, 0 skipped
  (including `test_simulation_assets.py` verifying `1280×960`,
  `horizontal_fov=1.176`, `update_rate=15.0`, and 2× scaled intrinsics).
- Live headless detector-only run (`UAV_SIM_HEADLESS=1 ./uavcup sim-gazebo`
  with `sim_aruco_detector.launch.py`):
  - `/camera/down/image_raw`: `1280×960`, `rgb8`, `step=3840`, `3686400` bytes,
    `frame_id='down_camera_optical_frame'`.
  - `/camera/down/camera_info`: `1280×960`, `plumb_bob`, `D=[0.0]*5`,
    `K=[960.250208, 0.0, 640.54438, 0.0, 960.44852, 457.39227, 0.0, 0.0, 1.0]`.
  - Detection: `ids=[0]`, `marker_count=1`, `target_marker_id=0`,
    `target_visible=true`, `target_pose=(-0.0009, -0.0005, 0.8967)` m, and
    `0` publishers on `/fmu/in/trajectory_setpoint`.
  - With `publish_debug_image:=true` (`./uavcup sim-aruco`): bridge logged
    `11.0–13.5 FPS`; detector `latency_ms` was `510.29–701.21 ms` (up to
    `1019.69 ms` in the first sample) and `pose_age_s` reached `0.552 s`
    because `array_to_image` in `px4_uavcup_perception/common/image.py` still
    assigns `contiguous.tobytes()` on 3.68 MB debug images.
  - With `publish_debug_image:=false` (matching `sim_aruco_landing.launch.py`):
    bridge logged `10.0–12.5 FPS`; detector `latency_ms` was
    `13.02–26.48 ms` (median `17.87 ms`) and `pose_age_s` vs `/uav/sim/clock`
    was `0.0160–0.0640 s` (median `0.0400 s`).
- NOT RUN in this verification: full free-flight `aruco_landing` flight/rosbag
  at `1280×960`, Docker `./uavcup unit-test`, and Raspberry Pi sync/hardware.

## Operator flight interruption and disarmed follow-up

The previous flight attempt did not reach Offboard. PX4 ULog
`/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-11-28/11_35_48.ulg`
showed `manual_control_signal_lost=true` in Position mode before Hold/RTL;
`gcs_connection_lost=false` and `battery_warning=0`. PX4 also emitted
`Accel #0 fail: TIMEOUT`. IMU timeout events appeared in an older 640×480
session, so a camera-resolution cause is unproven.

In the later disarmed session with ULog `.../2026-11-28/14_17_17.ulg`, a
30 s live ROS probe recorded 108 manual-control samples (27 invalid),
54/107 failsafe samples with `manual_control_signal_lost=true`, and a
maximum approximately 2.9 s gap between valid manual samples. All observed
vehicle-status samples were disarmed, in Position, and not in PX4 failsafe;
GCS loss stayed false. A same-session QGC live telemetry inspection showed
outgoing `MANUAL_CONTROL` falling from approximately 25 Hz to approximately
1 Hz, with occasional roughly 3 s gaps. The cause of that QGC rate change
was not established. These live probe results were not saved as a CSV or bag;
repeat the paired 60 s measurement before drawing a final conclusion.

As of the 2026-12-05 handoff, no Gazebo/PX4/QGC processes were running.
An end-to-end 1280×960 landing, physical flight, Docker `./uavcup unit-test`,
and Raspberry Pi SSH/Git synchronization remain **NOT RUN**.

Handoff verification on 2026-12-05: `./uavcup context` reported branch
`feature/sitl-aruco-1280x960` based on `dcd22d3`; `./uavcup sim-setup`
built six packages; host `colcon test --packages-select` for the five project
packages followed by `colcon test-result --verbose` reported 114 tests,
0 errors, 0 failures, 0 skipped. `git diff --check` passed. No live flight
test was run during this handoff.
