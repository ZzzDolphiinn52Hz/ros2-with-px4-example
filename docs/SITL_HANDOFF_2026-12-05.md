# SITL ArUco landing checkpoint — 2026-12-05

Use this checkpoint with `AGENTS.md` and `./uavcup context` when starting a new
chat or agent session. The active feature is `specs/005-gazebo-aruco-landing-e2e/`
on branch `feature/sitl-aruco-1280x960`, based on `dcd22d3`. Historical
1280×960 evidence remains on the branch, but the current Gazebo profile is
restored to 640×480 with a 250 mm simulation marker. The Raspberry Pi camera
and physical target profile remains calibrated at 640×480 and 80 mm.

## What is verified

- The Gazebo down camera renders 1280×960 at the original field of view with
  2× scaled IMX500 intrinsic parameters and `D=0`. The detector-only run found
  ID 0 at approximately 0.90 m, with no `/fmu/in/trajectory_setpoint`
  publisher. `./uavcup sim-setup` built six packages and the five-package
  `colcon test` run passed 114/114 tests. See the active feature
  `verification.md` for exact commands and measurements.
- With `publish_debug_image:=false` (the landing-stack default), detector
  latency was 13–27 ms and pose age was 16–64 ms in the detector-only run.
  The optional debug image at 1280×960 caused 510–1020 ms detector latency;
  optimize `common/image.py` before relying on that debug mode.
- The camera bridge keeps the newest frame, and simulated readiness/PID reject
  captures older than 0.35 s against the Gazebo clock. These guards passed
  their regression tests. No physical Pi flight validation followed.
- The current detector-only profile verified 640×480 `rgb8`, the original
  `horizontal_fov=1.1760` and measured 640×480 intrinsics, with ID 0 visible
  using the 160 mm simulation target. The simulation launch overrides
  `marker_size_m=0.16`; the real Pi `aruco.yaml` remains `0.08`.

## Flight test and control-link findings

- An earlier full SITL run stopped after PX4 logged `Accel #0 fail: TIMEOUT`,
  Hold, then RTL. In
  `/home/dolphiinn/Documents/px4-myself/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-11-28/11_35_48.ulg`, the flight entered
  `manual_control_signal_lost` while in Position mode; GCS loss was false and
  `battery_warning=0`. No Offboard landing was reached. A 640×480 run had
  also logged IMU timeouts, so the 1280×960 change is not established as their
  cause. Keep the IMU timeout and manual-control cadence investigations
  separate.
- In the latest disarmed SITL session (PX4 ULog
  `.../log/2026-11-28/14_17_17.ulg`), a 30 s ROS probe saw 108
  `manual_control_setpoint` samples, 27 invalid; 54/107 `failsafe_flags`
  samples reported `manual_control_signal_lost=true`. The largest gap between
  valid manual samples was about 2.9 s. PX4 stayed disarmed in Position,
  `gcs_connection_lost=false`, and no accel timeout appeared in the final
  30 simulated seconds. The associated QGC live telemetry stream showed
  outgoing `MANUAL_CONTROL` falling from roughly 25 Hz to roughly 1 Hz, with
  gaps close to 3 s. The exact trigger for the QGC slowdown is unknown.
- QGC settings had `virtualJoystick=true`, `ActiveJoystick=Xbox 360 Controller`
  and 25 Hz configured, but no `/dev/input/js*` device was present at one
  inspection. Those settings do not prove which input source QGC actually used.
  The saved QGC tlog `2026-11-28 20-21-54.tlog` belongs to a different session;
  do not combine its packet timing with the latest ULog.
- As checked on 2026-12-05, Gazebo, PX4 SITL, XRCE Agent, ROS landing stack,
  and QGroundControl were not running. Do not assume a live vehicle state from
  this document.

## Next concrete action

Start the SITL stack using `docs/GAZEBO_ARUCO_LANDING_E2E.md`, but keep PX4
**disarmed**. In the same 60 s interval, record QGC outgoing `MANUAL_CONTROL`
cadence and ROS `/fmu/out/manual_control_setpoint` plus
`/fmu/out/failsafe_flags`. Check whether the rate drop correlates with QGC
window focus and whether a real USB joystick changes it. Confirm
`manual_control_signal_lost=false` throughout a repeatable disarmed run before
resuming arm/takeoff trials. Do not raise `COM_RC_LOSS_T` or disable failsafes
to conceal the dropout. Investigate any remaining IMU timeouts separately.

After the manual-control path is stable, follow each explicit flight gate in
the runbook: QGC arm/takeoff/approach, `sim-landing-check takeover`, adapter
enable, Offboard request and ACK/nav check, PID enable, then landing start.
The end-to-end landing, touchdown/disarm, physical Raspberry Pi verification,
and Pi synchronization remain **NOT RUN**.

## New-chat starting text

> Continue the ArUco Gazebo SITL landing task in `/home/dolphiinn/ros2_ws`.
> Read `AGENTS.md`, run `./uavcup context`, and read
> `docs/SITL_HANDOFF_2026-12-05.md` plus the active spec/verification. First
> diagnose QGC `MANUAL_CONTROL` cadence while SITL is disarmed; the latest
> 30-second check saw `manual_control_signal_lost` in 54/107 samples and a
> roughly 2.9-second gap. Do not arm or change failsafe parameters while
> diagnosing. Preserve the real Pi camera/target settings and use the current
> 640×480 Gazebo profile with the 250 mm simulation marker. Report measurements
> and propose the next safe test.
