# Feature Specification: Gazebo ArUco Landing End-to-End

**Feature Branch**: `feature/gazebo-aruco-landing-e2e`
**Created**: 2026-11-27
**Status**: Implemented and verified disarmed. Operator flight pending.

## Goal

SITL adds an 8×8×5 cm package carrying an 80 mm ID 1 marker beside the
250 mm ID 0 pad. Each marker is pose-estimated with its own physical size.
The landing PID starts on ID 0 and switches once to ID 1 at ID 0 camera range
≤0.8 m after three recent ID 1 frames. Missing ID 1 holds zero motion and
reaches marker timeout. The real Pi profile remains single-marker.
In SITL, visual ID 1 tracking continues to 0.40 m camera-to-marker range
(about 0.25 m nominal gripper clearance; 0.30 m before 2026-12-06 22:30), then the controller latches XY/yaw
and continues PID Z descent at 0.05 m/s. It requests PX4 Land on ground
contact and disarm only after PX4 confirms landed.

Ground contact in SITL `visual_final_descent` is PX4 `ground_contact` /
`maybe_landed` or the controller's stalled-descent evidence. PX4 v1.17 does not
report `ground_contact` in Offboard below a 0.275 m/s descent setpoint
(`1.1 * LNDMC_Z_VEL_MAX`), so the 0.05 m/s descent needs the second path.
Stalled-descent evidence requires all of: at least 2 s since latch; measured
descent since latch of at least max(0.03 m, half the gripper clearance at
latch); a full 1.5 s local-position window with downward progress at most 25%
of the commanded descent; |vz| ≤0.25 m/s and horizontal speed ≤0.30 m/s;
valid, gap-free (≤0.3 s) PX4 samples; descent still commanded; held for 1.0 s.
A fresh ID 1 pose showing more than 0.08 m clearance vetoes it. Marker range
alone, a single zero-velocity sample or a missing marker never confirm
contact. The evidence only requests PX4 Land; disarm still requires
`landed=true`. Without evidence for 30 s the controller aborts to latched hold.

Extend the verified Gazebo/PX4 SITL perception environment into a realistic,
operator-gated precision-landing workflow: QGroundControl performs manual arm,
takeoff and approach; the existing ROS 2 detector, landing controller and PX4
adapter then take over only after each explicit service gate is invoked.

## Acceptance Criteria

- The shared Gazebo down-camera model renders the original 640×480 profile at
  the existing field of view and publishes matching CameraInfo. Pi retains its
  calibrated profile.

- A free-flight world starts the X500 on the ground away from the 250 mm ID 0
  target and contains no invisible detector stand.
- QGroundControl can connect to PX4 SITL and remains the only documented path
  for arm, takeoff and manual approach to the target.
- A simulation launch composes the Gazebo camera bridge, production detector,
  landing PID and production PX4 adapter.
- PID and adapter start disabled. Starting the stack creates no Offboard
  request and does not arm the vehicle.
- Enabling the landing controller does not start motion; a separate
  `start_landing` request is required.
- The documented operator sequence explicitly checks target visibility and
  PX4 health, enables the adapter, waits for setpoint heartbeat, requests
  Offboard, verifies ACK/nav state, enables PID, and starts landing.
- Abort, return-to-POSCTL and disable commands are documented as distinct
  operator actions.
- A ROS bag profile records pose, command, state, PX4 status/local position,
  setpoints and command acknowledgements for post-flight analysis.
- Software tests and a SITL end-to-end landing run provide evidence; physical
  flight remains NOT RUN.

## Safety Boundaries

- SITL may latch XY/yaw only after a fresh ID 1 pose at camera range ≤0.40 m
  and confirmed XY/yaw alignment; it requests PX4 AUTO_LAND on PX4 ground
  contact or confirmed stalled-descent evidence, never on marker range alone.
  It must wait for Land nav state and PX4 landed confirmation before requesting
  disarm; timeouts abort to latched hold. Real Pi profile remains unchanged.
- SITL continues visual XY/yaw/Z control until that handoff and sends no
  blind Z velocity. Shared/Pi 0.30 m blind transition is unchanged.

- Visual approach aligns body yaw to the marker's printed +X axis using the
  detector quaternion and bounded body-FLU yaw rate. Land handoff requires
  both XY and yaw alignment, then latches current yaw. Missing or invalid
  orientation cannot generate a yaw command.

- The simulation consumes only recent ArUco captures relative to the Gazebo
  world clock. The camera bridge keeps one pending frame. The flight adapter's
  altitude behavior on abort and the 250 mm detection range are separate work.

- No command or launch file automatically arms, enables PID/adapter, or
  requests Offboard.
- Operator actions remain one gate per command; no bundled landing-start
  script bypasses intermediate verification.
- The detector-only phase-2 profile continues to publish no `/fmu/in/*`.
- The free-flight simulation is not evidence that the physical UAV is safe to
  fly.
