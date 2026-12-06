# Verification: Gazebo ArUco Landing End-to-End

## Missed Offboard ground contact and SITL touchdown evidence — 2026-12-06

Inputs: bag `artifacts/gazebo_aruco_landing/landing_20261206_163441` and ULog
`2026-12-06/09_34_09.ulg` (16:34 run); ULog `2026-12-06/08_52_15.ulg` (15:52
run). The 15:52 bag with images (1.42 GB) exceeded the analysis transfer
limit, so that run uses ULog only. Times below are seconds since ULog start.
Bag events were mapped to ULog time with `VehicleStatus.nav_state_timestamp`
anchors at the four mode changes (SITL ran about 0.88× wall time), so bag
event times are approximate to about ±0.1 s.

16:34 run:

- Offboard: bridge request (src 1/1) 75.51 s, `nav_state=14` 75.52 s.
  PID `search` 82.18 s, `visual_approach` 82.89 s, `visual_final_descent`
  117.52 s with ID 1 range 0.237 m, horizontal error 0.045 m and yaw error
  0.032 rad (gate frames 5).
- Z setpoints: before latch PX4 received a Z-position ramp that reached
  −0.21 m at 117.48 s (0.20 m minimum-altitude clamp). From 117.52 s the
  setpoint held latched N/E (−0.01, 2.23) and yaw with Z position NaN and
  Z velocity ramping to +0.05 m/s (NED down) by 117.70 s, unchanged until
  140.15 s.
- Last ID 1 pose 120.31 s at 0.145 m range; the pose stream had a 1.2 s gap
  at 118.8–120.0 s. After latch ID 1 is no longer used for control.
- Physical contact: Gazebo ground-truth Z first ≥0 at 122.07 s; resting at
  +0.012 m and stationary from about 126.5 s (small rocking 124–126 s). XY
  ground truth moved 0.06/0.09 m while resting under the latched setpoint.
- 122–140 s in Offboard: `ground_contact`, `maybe_landed`, `landed`,
  `in_descend` and `has_low_throttle` all false; `vertical_movement` false.
  Thrust 0.59–0.74 stayed above PX4's low-throttle threshold (about 0.46 with
  the hover-thrust estimate 0.68–0.74). `dist_bottom_valid=false`. Estimated
  Z continued down about 7 cm after contact, then drifted 0.13 m upward while
  ground truth stayed still.
- **PID abort condition**: `landing_status.abort_reason='operator abort'` at
  140.11 s (the `~/abort` service), about 18 s after contact. It was not a
  marker, Z-reset, latch or timeout abort. `cmd_vel` Z then returned to 0.
- Afterwards: POSCTL request through the bridge service (src 1/1) at
  141.94 s, `nav_state=2` at 141.95 s; QGC Land (src 255/190, param1=209) at
  148.43 s, `nav_state=18` at 148.45 s; PX4 `in_descend` 148.84 s,
  `ground_contact` 149.18 s, `maybe_landed` 149.52 s, `landed` 149.86 s;
  `Disarmed by landing` (PX4 auto-disarm) 151.87 s. No PID disarm request.

15:52 run (ULog): Offboard 62.61 s. The pre-latch PX4 Z-position target sat at
the −0.200 m clamp from about 112 s to 172 s while ground truth hovered at
−0.23 to −0.34 m. Latch at 173.18 s (Z velocity +0.05 m/s), ground-truth
contact 173.80 s, then 16 s on the ground in Offboard with `ground_contact`,
`in_descend` and `has_low_throttle` false (thrust 0.56–0.71). QGC Land
(param1=145) at 189.92 s; PX4 `ground_contact` 198.86 s, `landed` 199.54 s,
auto-disarm 201.54 s.

Root cause (PX4 v1.17 source in the local PX4-Autopilot tree,
`src/modules/land_detector/MulticopterLandDetector.cpp`): with climb-rate
control enabled, `ground_contact &= _in_descend` until maybe-landed, and
`_in_descend` requires `trajectory_setpoint.velocity[2] >= 1.1 *
LNDMC_Z_VEL_MAX`. Both ULogs have `LNDMC_Z_VEL_MAX=0.25`, so the threshold is
0.275 m/s. The SITL final descent commands 0.05 m/s, so PX4 cannot set
`ground_contact` in Offboard unless thrust falls below the low-throttle
threshold. PX4 Land uses `MPC_LAND_SPEED=0.7 m/s`, which explains why Land
detects contact within about 1–10 s.

Change: `landing/touchdown.py` adds stalled-descent evidence for
`visual_final_descent` (thresholds in `spec.md`). The PID requests PX4 Land
on PX4 `ground_contact`/`maybe_landed` or confirmed evidence, aborts to
latched hold after 30 s without evidence, and still requests disarm only
after PX4 `landed=true` (the bridge also checks `landed`). Status adds
`touchdown_reason`, `touchdown_progress_m`, `touchdown_window_progress_m` and
`land_request_reason`. The shared/Pi `landing.yaml` and the bridge are
unchanged.

Offline replay of the detector on ULog `vehicle_local_position` with a
0.05 m/s command:

| Run | Latch | Ground-truth contact | Confirmed | Delay |
| --- | --- | --- | --- | --- |
| 16:34, clearance 0.087 m | 117.52 s | 122.07 s | 126.06 s | +3.99 s |
| 15:52, clearance unknown (0) | 173.18 s | 173.80 s | 176.18 s | +2.38 s |

Both are well before the operator actions (140.11 s and 189.92 s). A
false-positive sweep started the detector every 0.5 s through Offboard
before contact, using the descent command PX4 actually received
(`trajectory_setpoint` vz, or the Z-position ramp rate). It gave 0 airborne
confirmations in 91 starts (16:34, 36.5 s airborne with descent command
≥0.04 m/s) and 220 starts (15:52, 34.5 s). A synthetic sweep that assumed a
descent command during the 15:52 Z-clamp hover *did* produce airborne
confirmations. Therefore the detector runs only after latch, when the
bridge sends a true velocity setpoint, and its only action is a Land
request.

Automated tests (this session, Python 3.13, no ROS):

- `python3 -m pytest -q src/px4_uavcup_control/test/test_touchdown.py`:
  23 passed (continuous/slow descent, hover, brief stall, single zero
  sample, too early, zero command, invalid/NaN, sample gap, duplicates,
  vertical/horizontal motion, upward EKF drift, marker veto vs marker-only,
  configuration errors, and two recorded SITL traces in `test/data/`).
- With temporary local stubs for rclpy and message packages (not
  committed), the control test folder passed 52/52. This includes new node
  tests: continued descent without evidence, Land on stalled descent
  without disarm, marker veto, immediate Land on PX4 `ground_contact`, and a
  30 s timeout abort.
- `python3 -m pytest -q src/px4_uavcup_simulation/test/test_simulation_assets.py`:
  7 passed. `test_small_package_has_80mm_id_one_marker_next_to_id_zero`
  failed only because local OpenCV lacks `cv2.aruco.detectMarkers`. This is
  an environment API difference, unrelated to this change.
- `python3 -m py_compile` passed for the changed node, detector and tests.

NOT RUN: `./uavcup sim-setup`, `colcon build`/`colcon test`,
`./uavcup unit-test` (this session could reach the workstation only through
file transfer, without a shell); operator-gated SITL flight with automatic
Land → `landed=true` → PID disarm; Raspberry Pi sync and hardware tests.

## SITL ID 1 latch at 0.30 m — 2026-12-06

The current SITL camera-to-ID1 latch gate is 0.30 m, giving approximately
0.15 m nominal gripper clearance. Five fresh aligned ID1 poses are still
required; after latch, the PID Z descent remains limited to 0.05 m/s.
Operator flight verification: NOT RUN.

## Range versus PX4 altitude plot — 2026-12-06

`tools/plot_two_marker_landing.py` now writes `*_range_altitude.png` using
active ID 0/1 pose range from rosbag and PX4 local Z estimate / Z target from
ULog. Reproduced on bag `landing_20261206_160446` and ULog `09_04_14.ulg`.
The ID 1 range remained near 0.35–0.40 m while the PX4 Z target was clamped
at 0.20 m altitude, then fell through the 0.25 m latch gate near 105 s after
PID SEARCH. ROS bag and ULog clocks are aligned approximately by mode events.

## ID 1 latch at 0.25 m — 2026-12-06

The 15:32 bag `landing_20261206_153220` lost ID 1 after a last reported
range of 0.199 m and aborted before the old 0.18 m latch. SITL now latches
at ≤0.25 m with the existing horizontal/yaw and five fresh-pose gates.
The post-latch 0.05 m/s Z descent and contact-triggered Land logic remain.
Flight evidence for the new threshold: NOT RUN.

## ID1 PID touchdown handoff — 2026-12-06

The SITL visual handoff now enters `visual_final_descent` after the ID1
XY/yaw latch. The adapter holds latched X/Y/yaw while the PID commands a
0.05 m/s downward Z velocity. On PX4 `ground_contact` the controller requests
AUTO_LAND; it requests disarm only after PX4 reports `landed=true`. This avoids
using visual alignment alone as evidence of touchdown and avoids retaining an
old Offboard altitude target after contact. Automated control, capture-clock,
and simulation asset tests: 32 passed; build, Python compile and
`git diff --check` passed. Flight verification: NOT RUN.

## ID 1 descent limit — 2026-12-06

SITL now commands at most 0.05 m/s downward while ID 1 is active; ID 0
retains the 0.10 m/s limit. The shared/Pi profile is unchanged. This is a
command limit, not a measured PX4 vertical-speed guarantee. Asset tests:
8 passed; landing PID tests: 19 passed; two packages built; Python compile
and `git diff --check` passed. Flight verification: NOT RUN.

## Plots for 09:45 visual-handoff flight — 2026-12-06

Generated from `landing_20261206_094549` and ULog `02_45_11.ulg` with
`tools/plot_two_marker_aborted_flight.py`. Outputs are
`artifacts/gazebo_aruco_landing/flight_20261206_094549_trajectory_3d.png`,
the standalone interactive `..._trajectory_3d.html`, and
`..._marker_tracking_error.png`. The 3D path uses Gazebo ground truth from
the first PID SEARCH to stationary ground contact after QGC Land (about
60.65 s). Bag/ULog events are aligned approximately by PX4 Offboard and
Land mode transitions.

The marker plot shows body-FLU forward/left offsets, marker yaw error and
horizontal norm for active ID 0/1 in both attempts; the gaps after abort
contain no active PID tracking. First attempt active ID 1: 8 pose samples,
last horizontal offset 0.122 m and yaw error 1.68°. Second attempt active
ID 1: 12 samples, last horizontal offset 0.071 m and yaw error 1.29°.
Both attempts aborted on ID 1 loss before visual Land handoff. The ground
contact shown on the 3D plot followed an operator QGC Land request, not an
automatic PID handoff. This flight preceded the later 0.10 m/s SITL descent
command cap.

## SITL visual descent speed cap — 2026-12-06

`sim_aruco_landing.launch.py` now overrides the PID's maximum visual descent
command from 0.20 to 0.10 m/s. Shared/Pi configuration and bridge limits
remain unchanged. The bridge integrates this into a PX4 Z-position target,
so 0.10 m/s is a command cap, not a hard bound on measured vertical speed.
The next operator ULog must verify actual descent speed. This does not solve
the observed ID 1 loss before the 0.18 m visual Land gate.

## Operator flight 09:45 with visual handoff — 2026-12-06

Bag `landing_20261206_094549` and ULog `2026-12-06/02_45_11.ulg` are the
latest matching records. The bag contains 720 ID 0 and 146 ID 1 poses.
Two explicit landing starts reached active ID 1, but neither reached the
configured 0.18 m visual Land handoff:

- First attempt: active ID 1 by bag time 196.44 s; the last status range
  was 0.255 m, horizontal error 0.122 m. ID 1 became stale, zero motion was
  published, then PID aborted at 200.43 s with `ID 1 lost before visual Land
  handoff`.
- Second attempt: active ID 1 by 235.44 s; the last status range was
  0.222 m, horizontal error 0.071 m, yaw error 0.023 rad. ID 1 became stale
  and PID aborted again at 239.44 s. There was no `px4_land` PID state and
  no controller-requested Land command in the bag.
- ULog shows the later AUTO_LAND mode request used `param1=145` at ULog
  258.21 s, distinct from the bridge's `param1=209` Land request. Ground
  truth was stationary near z=+0.012 m by about 260 s. A disarm command was
  recorded at 274.43 s and PX4 reported disarmed/landed by log end. Thus
  touchdown/disarm were operator-mediated, not automatic visual handoff.

The 0.18 m handoff is below the last reliable ID 1 pose in both attempts.
Investigate camera frames and detection continuity before selecting a new
handoff range or reducing confirmation frames. No parameters were changed
after this run.

## Plots for 09:01 two-marker flight — 2026-12-06

Generated from `landing_20261206_090143` and ULog `02_00_57.ulg` using
`tools/plot_two_marker_landing.py`:

- `artifacts/gazebo_aruco_landing/flight_20261206_090143_trajectory_3d.png`
  and the standalone, rotatable `..._trajectory_3d.html` use Gazebo
  `vehicle_local_position_groundtruth` from PID SEARCH to first physical
  ground contact, about 23.93 s. Bag and ULog event times were aligned by
  the first Offboard and AUTO_LAND transitions; intermediate event marker
  times are approximate because the ROS bag receive clock and ULog clock do
  not advance identically.
- `artifacts/gazebo_aruco_landing/flight_20261206_090143_marker_tracking_error.png`
  plots target offsets in body FLU (forward/left), marker yaw error and
  horizontal norm from the active ID 0 and ID 1 pose topics. Grey dotted
  ID 1 samples after visual latch are observations only, not active PID
  feedback. The active ID 1 portion has 7 samples: horizontal RMSE 0.069 m,
  last offset 0.013 m and yaw error 1.86°. ID 0 had 127 active samples and
  ended at 0.048 m horizontal offset. An ID 1 detection gap leaves the
  visible break after the target switch.

This is the **earlier blind-descent profile**, before the new 0.6 m switch
and direct visual-to-PX4-Land handoff. PX4 did not confirm landed at this
first physical contact, so the path ends at contact rather than the later
manual mode sequence and disarm.

## Visual ID 1 handoff replaces SITL blind descent — 2026-12-06

The SITL landing launch now switches from ID 0 to ID 1 at ID 0 camera range
≤0.6 m after three fresh ID 1 poses. The PID continues visual XY/yaw/Z
tracking to ID 1 range ≤0.18 m, about 0.03 m nominal gripper clearance with
the configured 0.15 m camera-to-gripper offset. Five aligned fresh poses are
required before latch; horizontal error must be ≤0.08 m and yaw error
≤0.12 rad. After a confirmed latch, the PID requests PX4 AUTO_LAND directly
and skips `BLIND_FINAL_DESCENT`. If the active ID 1 pose is older than 0.35 s,
it publishes zero velocity while waiting; the existing 2 s marker timeout
still aborts visual approach. The shared/Pi launch remains on its prior
single-marker blind-descent path. PX4 Land still controls the final contact
and remains subject to PX4's `landed` confirmation before disarm.

- `PYTHONPATH=src/px4_uavcup_control python3 -m pytest -q
  src/px4_uavcup_control/test/test_landing_pid.py`: **19 passed**.
- `PYTHONNOUSERSITE=1 python3 -m pytest -q
  src/px4_uavcup_simulation/test/test_simulation_assets.py`: **8 passed**.
- `PYTHONNOUSERSITE=1 colcon build --packages-select px4_uavcup_control
  px4_uavcup_simulation --symlink-install`: **2 packages built**.
- Initial full `colcon test` found a fixture missing `active_target_id`;
  fixture updated. Rerun of `colcon test --packages-select
  px4_uavcup_control px4_uavcup_simulation` passed **45/45 control** and
  **15/15 simulation** tests, including direct visual handoff and stale-pose
  rejection. `colcon test-result --verbose`: **0 failures** across 126
  recorded workspace tests.
- Python compile and `git diff --check`: **passed**. New SITL flight and Pi
  hardware test: **NOT RUN**.

The earlier 09:01 rosbag showed a 2.23 s ID 1 pose gap and first-contact
PX4 `landed=false`; this change is not evidence those issues are resolved.
The next operator flight must inspect both before treating the handoff as
reliable.

## Two new rosbag runs, ID 1 switch and repeated landed timeout — 2026-12-06

The latest landing bag is
`artifacts/gazebo_aruco_landing/landing_20261206_090143` (218.8 s,
54,136 messages), paired with PX4 ULog `2026-12-06/02_00_57.ulg`.
The earlier `landing_20261206_085602` bag (188.9 s) has ID 0 pose but no
ID 1 pose or landing state transitions; it is an approach-only recording.

In the 09:01 bag, times below are seconds from the bag start:

- ID 0 had 492 pose samples and ID 1 had 39. The PID entered SEARCH at
  85.51, LOCK at 85.91 and VISUAL_APPROACH at 86.66. Landing status changed
  `active_target_id` from 0 to 1 by 108.77. At the first observed ID 1
  status, marker range was 0.468 m and horizontal error was 0.264 m, which
  is consistent with moving from the large pad to the adjacent package.
- The last ID 1 pose before a gap was at bag time 108.01; detection resumed
  at 110.24, a 2.23 s bag-time gap. On resumption, ID 1 camera range was
  0.244 m. The PID entered BLIND_FINAL_DESCENT at 111.32. Its last visual
  status reported horizontal error 0.013 m, yaw error 0.032 rad and estimated
  gripper clearance 0.099 m. This is **below** the configured 0.25 m blind
  transition threshold; the recorded pose gap and late transition need a
  separate timing investigation before changing control thresholds.
- PX4 entered AUTO_LAND at 112.85. The PID entered `px4_land` at 112.86,
  but at 127.81 it aborted with `PX4 Land timed out without landed` after
  the configured 15 s. The operator invoked another abort at 191.77,
  requested POSCTL at 194.25 (accepted at 194.45), and then requested a
  second AUTO_LAND at about 200.23. PX4 reported ground contact at 201.21,
  `landed=true` at 202.11 and disarmed at 204.47.
- ULog ground truth confirms the vehicle was already physically stationary
  at about +0.012 m NED from roughly 145 s after ULog start, shortly after
  the first AUTO_LAND request, through the later mode requests. PX4 did not
  confirm landed at that first contact. This run independently verifies the
  ID 0 → ID 1 switch and accurate final visual alignment; it does **not**
  verify automatic first-touchdown completion/disarm.

The repeated first-contact landed failure is open. No PX4 parameter or
failsafe change was made. Next evidence should include camera images if the
2.23 s ID 1 gap repeats, and inspect PX4 height/land-detector inputs while
ground truth is stationary. Avoid POSCTL as a routine post-contact step.

## Operator landing and POSCTL climb — 2026-12-06

The latest PX4 ULog is
`~/Documents/px4-myself/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-06/01_44_59.ulg`
(285 s). There is no matching new rosbag: the latest landing bag remains
`landing_20261206_003357`. The operator reports accurate contact on ID 1;
the ULog alone cannot verify the marker ID or PID switch.

Using seconds since ULog start:

- 197.88: PX4 entered OFFBOARD. At 235.29 it entered AUTO_LAND; both mode
  requests had accepted ACKs.
- 236–263: Gazebo `vehicle_local_position_groundtruth.z` stayed near
  +0.012 m NED, with near-zero ground-truth vertical speed: the vehicle was
  physically stationary at the target. PX4 `vehicle_land_detected` still
  reported `ground_contact=false` and `landed=false` throughout. PX4 local
  estimated Z drifted from about +0.006 m at 236 s to -1.04 m by 263 s;
  the apparent climb in estimated position was not real motion.
  `dist_bottom_valid` was false, so PX4 had no valid bottom-distance cue.
- 262.74: an external POSCTL mode request was accepted while PX4 still
  reported armed and not landed. Around 264 s, POSCTL held estimated Z near
  -0.948 m. Gazebo ground truth then moved from near ground to roughly
  -1.11 m by 278 s: this was the actual takeoff after the mode change.
- 278.58: another external AUTO_LAND request was accepted. PX4 then reported
  ground contact at 281.39 s, landed at 282.08 s and disarmed automatically
  at 284.10 s (`latest_disarming_reason=6`, landing).

This explains the reported rise after the abort/POSCTL sequence. The
controller's `abort` stops its own commands but does not cancel PX4
AUTO_LAND; POSCTL can hold a drifting estimated altitude even when Gazebo
shows ground contact. The first touchdown cannot be called an automatic
landing success because PX4 never confirmed landed. Root cause of the
first missed landed detection and estimator drift remains open; no PX4
failsafe or land-detector parameter was changed. The operator procedure now
separates airborne abort from post-touchdown verification and avoids POSCTL
as a routine completion step on apparent ground contact.

## Two-marker SITL target switch — 2026-12-06

The landing world now has the existing 250 mm ID 0 pad and a static
8×8×5 cm box, 0.215 m from its center, with an 80 mm ID 1 marker on top.
Both SITL detector launches estimate ID 0 with 0.25 m and ID 1 with 0.08 m
physical marker sizes. ID 1 publishes `/uav/aruco/secondary_pose`; the
original ID 0 pose topic remains unchanged. The landing controller begins on
ID 0, holds zero motion when ID 0 range reaches 0.5 m without a confirmed
ID 1, and switches one way after three fresh ID 1 captures. The existing
2 s marker timeout still aborts a visual approach if the active target is
lost. `active_target_id` is exposed in landing status and both poses are in
the landing rosbag profile. Shared/Pi configuration is still ID 0 only.
The switch also requires the triggering ID 0 capture to be no more than
0.35 s old according to Gazebo capture clock.

- `PYTHONNOUSERSITE=1 python3 -m pytest -q
  src/px4_uavcup_simulation/test/test_simulation_assets.py`: **8 passed**;
  includes package geometry and ID 1 texture decoding.
- `PYTHONPATH=src/px4_uavcup_control python3 -m pytest -q
  src/px4_uavcup_control/test/test_landing_pid.py`: **18 passed**;
  includes switch distance, confirmation and freshness gates.
- `python3 -m py_compile` on detector, PID and both launches; `bash -n uavcup`;
  `git diff --check`: **passed**.
- ROS workspace build/unit-test and live detector-only Gazebo: **NOT RUN**;
  Docker is unavailable and the host lacks ROS Python packages. Live ID 1
  detection, actual switch and landing/disarm remain **NOT RUN**.

Next operator check: build the workspace, start Gazebo and the detector-only
launch while disarmed, verify IDs 0 and 1 and both metric pose topics at close
range, then use the documented explicit landing gates and record rosbag.
Inspect `active_target_id` transition, XY/yaw alignment, blind latch,
PX4 AUTO_LAND confirmation, `landed=true` and disarm. The static package is
only target geometry; grasping and attachment are outside this change.

## SITL blind transition set for X500 frame — 2026-12-06

The `sim_aruco_landing.launch.py` profile now overrides the shared blind
transition from 0.30 m to 0.25 m gripper clearance for the X500 frame. The
SITL measured local-Z descent gate is 0.15 m, leaving approximately 0.10 m
nominal clearance for PX4 AUTO_LAND. Shared/Pi defaults remain unchanged.

The latest rosbag `landing_20261206_001838` contains two visual approach
attempts but no successful blind descent: the first aborted on marker loss at
estimated gripper clearance 0.189 m, and the second was operator-aborted.
The marker was still recorded at distance 0.372 m near the second attempt's
end. The data supports latching earlier at 0.25 m, but marker visibility and
Land/disarm completion at the new transition are NOT RUN.

- `PYTHONNOUSERSITE=1 python3 -m pytest -q
  src/px4_uavcup_simulation/test/test_simulation_assets.py -k
  sitl_blind_transition`: **1 passed**. The environment variable avoids a
  local user-site NumPy 2/OpenCV incompatibility.
- Focused landing tests: **17 passed**; launch `py_compile` and
  `git diff --check`: **passed**.

## PX4 Land handoff after contact-detection stall — 2026-12-06

ULog `2026-12-05/16_03_43.ulg` shows blind XY/yaw latch at UTC
1796486864.685 with PX4 local altitude about 0.324 m. Gazebo ground-truth Z
reached its stationary near-ground level around UTC 1796486866, but PX4
`ground_contact`, `maybe_landed` and `landed` all stayed false while Offboard
continued commanding +0.10 m/s NED-down velocity. The previous 12 s blind
timeout stopped descent. QGC later switched to Land mode at UTC 1796486891.45;
PX4 reported `ground_contact` at 1796486892.685 and `landed` at 1796486893.365.
`dist_bottom_valid` was false throughout the relevant near-ground samples.

The SITL launch now opts into a measured-descent handoff: after a confirmed
XY/yaw latch, fresh local Z must progress at least 0.15 m NED-down and at
least 1.0 s must pass. The bridge accepts a Land mode request only while armed,
Offboard, enabled, latched and position-valid. The PID stops descent commands,
requires PX4 `nav_state=18` within 3 s, waits for PX4 `landed=true` within 15 s,
then requests disarm. Lack of progress still reaches the existing blind
timeout. The Pi/default profile remains disabled.

- ULog replay of the new pure gate: would trigger at UTC 1796486865.697,
  1.012 s after latch, after 0.150 m local-Z progress. **Offline inference;
  no PX4 mode change was exercised.**
- `PYTHONPATH=src/px4_uavcup_control python3 -m pytest -q
  src/px4_uavcup_control/test/test_landing_pid.py`: **17 passed**.
- `python3 -m py_compile` on changed control, bridge and launch files and
  `git diff --check`: **passed**.
- Bridge ROS tests and `./uavcup unit-test`: **NOT RUN**; Docker is unavailable
  and the host Python lacks `rclpy`.
- New SITL end-to-end Land/landed/disarm sequence and Pi hardware: **NOT RUN**.
  Next trial must inspect PX4 mode ACK, landing status and disarm before this
  handoff is considered verified.

## Marker yaw tracking change — 2026-12-05

The landing PID now converts the detector PoseStamped quaternion's marker
+X axis from camera optical into body FLU, projects onto the body horizontal
plane and publishes bounded `Twist.angular.z` during visual approach. The
blind transition requires |yaw error| ≤ 0.12 rad as well as the existing XY
and height gates. Invalid orientation is rejected. The adapter's existing
0.3 rad/s yaw rate and 0.5 rad/s² acceleration clamps still apply; its blind
XY/yaw latch holds the achieved heading.

- `PYTHONPATH=src/px4_uavcup_control python3 -m pytest -q src/px4_uavcup_control/test/test_landing_pid.py`: **15 passed**.
- `python3 -m py_compile` on the changed PID modules and `git diff --check`:
  **passed**.
- `./uavcup unit-test`: **NOT RUN**; Docker executable unavailable.
- Entire control test directory: **NOT RUN**; local Python environment lacks
  `rclpy` and `geometry_msgs` even after sourcing `/opt/ros/humble/setup.bash`.
- SITL orientation, yaw tracking, touchdown/disarm and physical flight:
  **NOT RUN**. Operator must use explicit gates and inspect yaw sign in a
  controlled SITL trial before hardware use.

The Gazebo ID 0 target is now 250 mm, with a 330 mm white backing and 2 mm
collision thickness. Six asset tests passed. A brief detector-only check
returned ID 0 in 47/47 and 40/40 status samples around 3 m estimated range;
no free-flight test was performed. Docker unit tests could not start because
Docker is unavailable. The operator will run the next trial.

## Operator run 2026-12-05 15:39 and diagnostic recording

In `landing_20261205_153942`, visual approach aborted with marker distance
0.485 m and calculated gripper clearance 0.335 m. A pose receipt gap of
0.401 s exceeded the 0.35 s marker timeout. Root cause is not established;
the bag lacks camera images and simulation clock. In the subsequent blind
descent the commanded vertical velocity was -0.10 m/s and PX4 trajectory
setpoint velocity was +0.10 m/s NED; landed remained false until the 12 s
timeout. Local Z moved from -0.273 m to +0.077 m then -0.017 m during that
interval; contact/dynamics and landing detection require further investigation.

The recording command now includes simulation clock and optionally raw images
with `UAV_RECORD_IMAGES=1`. Detector-only test with the 2 mm backing returned
ID 0 pose z=0.9997 m. Diagnostic bag `landing_20261205_154638` recorded 99
images and 367 clock messages in 7.32 s (87.2 MiB). `bash -n uavcup` and
`git diff --check` passed. No PX4 or flight was run in this test.

## Operator run 2026-12-05 14:32

Bag `artifacts/gazebo_aruco_landing/landing_20261205_143236` shows repeated
`marker lost before blind transition` aborts, then a blind descent timeout
without landed. Restart commands resumed from ABORT. The cause of marker loss
and touchdown remain unverified. The target backing and collision were reduced
from 100 mm to 2 mm thick; asset tests passed (6 passed). A detector and
landing run with the thin target is NOT RUN.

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

## Paired disarmed MANUAL_CONTROL follow-up

On 2026-12-05 the free-flight Gazebo world, XRCE Agent on UDP 8890, PX4 SITL,
QGroundControl, and `sim_aruco_landing.launch.py` were run together. No arm,
adapter/PID enable, Offboard request, or failsafe parameter change was made.
The QGC AppImage was started with `--appimage-extract-and-run` under `strace`
because the normal AppImage FUSE mount was unavailable. QGC MAVLink
`MANUAL_CONTROL` packets were identified as MAVLink 2 message ID 69 sent to
PX4 UDP port 18570; the ROS probe subscribed to
`/fmu/out/manual_control_setpoint`, `/fmu/out/failsafe_flags`, and
`/fmu/out/vehicle_status_v1`.

The first paired 60 s window was healthy:

- ROS received 1,055 manual-control samples in 60.034 s (17.57 Hz); all 1,055
  were valid and the largest arrival gap was 0.208 s (median 0.040 s).
- QGC sent 1,031 `MANUAL_CONTROL` packets in the corresponding window
  (17.18 Hz); the largest QGC gap was 0.554 s and no gap exceeded 1 s.
- PX4 reported `manual_control_signal_lost=false` for 107/107 failsafe
  samples, `gcs_connection_lost=false` for 107/107, and battery warning zero.
  All 115 vehicle-status samples were disarmed, `nav_state=2` (POSCTL).

The same QGC process later entered a slow mode. In a second 60 s paired window,
ROS received 248 manual-control samples (191 valid), with a 1.394 s maximum
gap and 0.200 s median gap. QGC sent 65 `MANUAL_CONTROL` packets (1.08 Hz)
with approximately 1 s spacing. PX4 reported `manual_control_signal_lost=true`
in 97/213 failsafe samples, while GCS loss and battery warning remained zero;
all 170 vehicle-status samples were still disarmed and `nav_state=2`.

The QGC window was then made active explicitly. The following 20 s contained
24 QGC `MANUAL_CONTROL` packets (1.20 Hz; maximum gap 1.377 s), so focus alone
did not restore the configured cadence. No `/dev/input/js*` device was present,
therefore a real USB joystick comparison is **NOT RUN**. The evidence confirms
that the PX4 manual-control loss follows the QGC source-rate drop, but does not
yet establish why QGC transitions from the initial approximately 17 Hz stream
to approximately 1 Hz. The latest `sim-landing-check startup` was read-only and
passed with PX4 disarmed; it is not evidence that the preceding 60 s had no
transient manual-control loss.

PX4 also logged `Accel #0 fail: TIMEOUT` at startup in this run. That remains a
separate IMU/SITL investigation and was not attributed to the camera or
manual-control result.

## Restored Gazebo camera and 160 mm simulation marker

On 2026-12-05 the requested Gazebo profile was restored from the later 1280×960
variant to the original 640×480 mode. The FOV remains the original
`horizontal_fov=1.1760`; the 640×480 CameraInfo uses
`K=[480.125104, 0.0, 320.272190, 0.0, 480.224260, 228.696135, 0.0, 0.0, 1.0]`
and `D=[0.0]*5`. The Gazebo-only launch overrides the detector to
`marker_size_m=0.16` while the real Pi `aruco.yaml` remains at `0.08`.

- `./uavcup sim-setup`: 6 packages built successfully.
- `python3 -m pytest -q src/px4_uavcup_simulation/test/test_simulation_assets.py`:
  6 passed.
- Live detector-only run confirmed `/camera/down/image_raw` is `640×480`,
  `rgb8`, `step=1920`, and the detector logged `marker_size=0.160m`.
- Live `/uav/aruco/status` reported `marker_count=1`, `target_marker_id=0`,
  and `target_visible=true`; target pose was approximately
  `(-0.0015, -0.0013, 0.8986) m`.
- `/fmu/in/trajectory_setpoint` had no topic/publisher in the detector-only
  profile. PX4 was not started for this verification.

The 240 mm white backing gives the 160 mm marker a visible white margin at
640×480. The asset directory retains its historical `aruco_cargo_80mm` name
to avoid changing generated build-cache paths; its geometry and documentation
now identify the simulated black square as 160 mm.

## 160 mm marker recognition at two heights

The white backing is 240 mm around the 160 mm black square; it is not part of
the marker-size measurement. A 30 s detector-status probe at the original
pose distance of approximately `0.8986 m` recorded `357/357` samples with
`target_visible=true`, `target_marker_id=0`, and `marker_count=1` (100%).

The Gazebo model was then moved at runtime with gravity disabled for this
perception-only check. After tuning the pose to a measured target distance of
`1.5064 m`, a second 30 s probe recorded `284/284` samples with the same
visibility/ID result (100%); no sample was invisible or had a wrong ID. Detector
latency in the 1.5 m run was `98.38–129.73 ms`. PX4 was not started, and no
`/fmu/in/*` publisher was present.
