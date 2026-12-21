# Project Handoff Status

**Updated**: 2026-12-22 (feature 006: landing on a moving UGV in SITL)

Branch `feature/moving-platform-landing` (pushed for review into `main`). The airframe was
destroyed, so the remaining experiments are done in PX4/Gazebo SITL only. See
`specs/006-moving-platform-landing/verification.md` for results and
`docs/GAZEBO_MOVING_UGV_LANDING.md` to re-run them. Batch done: 105 trials; successes none 5/35, CV 27/35, CTRV 35/35. Thesis chapter 5
(`report_thesis2/sections/Chuong5.tex`, figures from
`tools/sitl_experiments/thesis_figures.py`) written from these results, with chapter 6, abstract, abbreviation list and
assignment page. Host pytest on 2026-12-22: control 99, simulation 19, px4_bridge
32, perception 45 passed; `./uavcup unit-test` (Docker) NOT RUN.
Next: review the pull request and merge.

ID 0 is back to 250 mm in this branch (ID 1 80 mm, offset 215 mm), the size of
the successful static runs. The Raspberry Pi still has the 160 mm change
(`1ee47a04`, 149/149 tests) and was not synced.

Pi profile now runs the SITL two-marker visual final descent (ID 0 250 mm,
ID 1 80 mm, latch 0.40 m, PID Land request, disarm after PX4 `landed`).
Pi synced to `ec38b64e`, 149/149 unit tests. Camera and PX4 links checked
disarmed; the FC publishes unversioned `/fmu/out/vehicle_local_position`,
now used by the Pi launch. Next: props-off bench and first flight per
`docs/PI_ARUCO_LANDING_BENCH.md` (NOT RUN). Not flight-approved.


SITL repeatability at the 0.40 m ID 1 latch gate: 5/5 valid runs (22:38,
22:56, 23:16, 23:22, 23:25) went Offboard → ID 0 → ID 1 → latch →
touchdown evidence → PID Land request → PX4 `landed` (~1.5 s) → PID disarm,
with no QGC intervention. ID 1 final error 0.007–0.043 m, yaw < 2.2°. Runs
with PX4 SITL accel timeouts or truncated bags were excluded. Bags are now
recorded without images (older bags were stripped of images). The plot
script now accepts a run whose `search` state was too brief to record. This
is SITL evidence only, not hardware readiness. Open: adapter behaviour after
disarm; PX4 SITL IMU timeouts; hardware bench procedure.

SITL ID 1 latch gate raised from 0.30 to 0.40 m (SITL launch only) after a
~70 s stall at the 0.20 m minimum-altitude clamp in run 22:23. With 0.30 m:
3/3 valid runs autonomous Land → landed → disarm. Next: repeat runs at
0.40 m (count them separately).

22:04 SITL landing (bag `landing_20261206_220413`): with the AUTO_LAND
setpoint pause, PID requested Land from touchdown evidence, PX4 reported
`landed` 1.5 s later and the PID disarm request was accepted, with no QGC
intervention. PASS for one SITL run only. Open: repeatability runs; adapter
resumes setpoints after disarm (nav_state reverts to 14).

21:56 SITL landing: automatic Land request worked again, but PX4 stayed in
Land 80 s without `landed`; PID aborted correctly after 15 s. Root cause: the
enabled adapter kept publishing Offboard setpoints during AUTO_LAND on the
same uORB `trajectory_setpoint`. Fixed in `cmd_vel_to_px4.py` (pause outputs
while nav_state=18) with regression test; bridge 31/31, control 73/73,
simulation 15/15. Next: SITL flight with the fix, no QGC intervention,
expect `landed=true` then PID disarm.

21:46 operator SITL landing (bag `landing_20261206_214642`, ULog
`14_44_22.ulg`, host power profile `performance`): ID 0→ID 1 switch, latch
and the **automatic PX4 Land request from SITL stalled-descent evidence**
worked (Land 2.3 s after ground-truth contact, ACK accepted, nav_state 18, no
QGC mode change). PX4 had not reported `landed` 6.8 s into Land when QGC
force-disarmed, so autonomous landed + PID disarm is still NOT VERIFIED. The
PID abort text `PX4 did not enter Land mode` after that disarm is misleading.
Accel timeouts disappeared in flight after leaving the `balanced` power
profile. Plots: `artifacts/gazebo_aruco_landing/flight_20261206_214642_*`.
Next: repeat the landing and let PX4 Land run (PID 15 s landed timeout)
without manual disarm.

Missed Offboard contact, diagnosed from bag `landing_20261206_163441`, ULog
`09_34_09.ulg` and ULog `08_52_15.ulg`. PX4 v1.17 sets `ground_contact` in a
climb-rate mode only when the descent setpoint is at least
1.1·`LNDMC_Z_VEL_MAX` (0.275 m/s) or thrust is very low. At the 0.05 m/s
final descent it therefore stayed false for 18 s and 16 s on the ground.
In the 16:34 run the PID abort was `operator abort` at 140.11 s. Contact had
occurred at 122.07 s; Land came later from QGC. SITL `visual_final_descent`
now also requests PX4 Land on sustained stalled-descent evidence from PX4
local position (`landing/touchdown.py`; marker-veto, progress, speed,
validity and persistence guards). It aborts to latched hold after 30 s
without evidence; disarm still requires PX4 `landed=true`. Offline replay
confirmed contact 4.0 s and 2.4 s after ground-truth contact, with no
airborne confirmations in either log's commanded-descent sweep. Detector
tests passed 23/23. Control tests passed 52/52 with local ROS stubs. ROS
build and colcon tests now pass on this host: `./uavcup sim-setup` built 6
packages; control 73/73 and simulation 15/15 pytest (simulation needs
`PYTHONNOUSERSITE=1` because the user-site numpy 2.x shadows system cv2). The
SITL flight is **NOT RUN**. Pi config is unchanged. Next: a human-gated SITL
landing. Check `land_request_reason`, nav_state 18,
`landed=true` and PID disarm without QGC intervention.

The plotting script now generates `*_range_altitude.png` alongside the 3D
path and tracking errors. The 16:04 bag/ULog shows a long ID 1 range plateau
around 0.35–0.40 m while PX4's Z target stays at its 0.20 m minimum altitude.

SITL switches from ID 0 to ID 1 at a 0.8 m camera range. Visual descent is
capped at 0.10 m/s on ID 0 and 0.05 m/s on ID 1.
The SITL ID 1 latch range is now 0.30 m, about 0.15 m nominal gripper
clearance. The 16:04 bag held near 0.35–0.40 m for a long time before
crossing the prior 0.25 m gate.
After ID1 alignment, SITL now enters `visual_final_descent`, latches X/Y/yaw,
continues PID Z descent at 0.05 m/s, requests PX4 Land on `ground_contact`,
and requests disarm only after `landed=true`.
The 10:33 operator bag showed ID 1 loss at 0.148 m camera range and an abort
before PX4 Land; PX4 remained in Offboard with a -0.20 m NED height target
after physical contact. The descent cap does not resolve this handoff issue.

Plots for the 09:45 flight are saved as
`artifacts/gazebo_aruco_landing/flight_20261206_094549_*`: Gazebo
ground-truth 3D path (PNG and interactive HTML) and two-attempt ID 0/1
tracking error (PNG). Both PID attempts aborted before Land handoff; the
ground contact on the trajectory followed QGC Land. These plots predate
the new 0.10 m/s descent command cap.

SITL visual PID maximum commanded descent is now 0.10 m/s, overridden only
in `sim_aruco_landing.launch.py`; the shared/Pi 0.20 m/s setting is unchanged.
PX4 follows a Z-position target, so actual descent speed must be checked in
the next ULog. The 0.18 m ID 1 handoff visibility problem remains open.

The 09:45 operator bag and ULog tested the new visual handoff. PID switched
to ID 1 twice, then aborted on ID 1 loss at last reported camera ranges
0.255 m and 0.222 m, before the 0.18 m PX4 Land gate. A later QGC Land
request and disarm completed the flight; there was no autonomous PID Land
handoff. Next: inspect images/pose gaps near 0.22–0.26 m and choose a visual
handoff range that the 80 mm ID 1 can reliably support. See verification.

The 09:01 two-marker flight now has a Gazebo ground-truth 3D trajectory
(PNG and standalone interactive HTML) and marker-relative X/Y/yaw error plot
under `artifacts/gazebo_aruco_landing/flight_20261206_090143_*`.
`tools/plot_two_marker_landing.py` reproduces them from the matching bag and
ULog. These plots describe the earlier blind profile; no flight with the new
visual handoff has been recorded yet. See active feature verification for
timing and data limits.

The next SITL profile now switches ID 0 → ID 1 at 0.8 m camera range, keeps
visual ID 1 XY/yaw/Z control to 0.30 m camera range (about 0.15 m nominal
gripper clearance), then latches XY/yaw and continues PID Z descent at 0.05
m/s until ground contact before requesting PX4 Land. The shared/Pi blind path
is unchanged. A stale active ID 1 pose stops motion after 0.35 s and the
existing 2 s marker timeout aborts. Two packages built and their 60 tests
passed; no new SITL flight has run. Next: operator-gated landing with rosbag,
checking ID 1 visibility near handoff, whether PX4 reports landed on first
contact, and automatic disarm. The previous first-contact PX4 landed failure
remains unresolved.

New 09:01 rosbag `landing_20261206_090143` and ULog `02_00_57.ulg` confirm
the live ID 0 → ID 1 switch: 492 ID 0 poses, 39 ID 1 poses and
`active_target_id=1` by bag time 108.77 s. At the last visual status before
blind descent, horizontal error was 0.013 m and yaw error 0.032 rad.
However, ID 1 pose had a 2.23 s bag-time gap and the blind transition
occurred at estimated gripper clearance 0.099 m, below its 0.25 m setting.
PX4 touched the target physically in the first AUTO_LAND yet did not mark
`landed`; PID timed out after 15 s. The operator later changed to POSCTL and
requested Land again; this second request produced `landed=true` and disarm.
Next: investigate the pose gap/late blind transition and PX4's missed first
landed detection. No automatic first-touchdown/disarm success is claimed.

Latest operator flight ULog `2026-12-06/01_44_59.ulg` confirms physical
stationary contact on the target at 236–263 s, but PX4 did not report
`landed`. Estimated local Z drifted about 1 m while Gazebo ground-truth Z
stayed near +0.012 m. POSCTL requested at 262.74 s then held the incorrect
estimated altitude and the vehicle actually rose about 1.1 m. A second
AUTO_LAND at 278.58 s ended with PX4 `landed=true` at 282.08 s and automatic
disarm at 284.10 s. No matching rosbag was saved, so the ID 1 switch is
operator observation, not independently verified by pose/status records.
The operator guide now distinguishes airborne abort from post-touchdown
completion. Next: investigate the missed first landed detection/height drift
and record both pose topics plus landing status in the next SITL trial.

The earlier two-marker SITL change added a static 8×8×5 cm package beside the
250 mm ID 0 pad, with an 80 mm ID 1 marker on top. Gazebo detector launches
estimate both IDs at their own sizes and publish separate poses. The landing
controller starts on ID 0 and switches once to ID 1 at ID 0 camera range
≤0.6 m after three fresh ID 1 captures; missing ID 1 produces a zero command
and then the existing marker timeout. The shared Raspberry Pi profile remains
single-marker. Asset tests passed 8/8 and focused landing tests 18/18;
detector-only Gazebo and operator-gated landing are NOT RUN. Next action:
rebuild the ROS workspace, verify both IDs and pose ranges while disarmed,
then run an operator-gated SITL landing with rosbag and inspect the ID switch,
touchdown and PX4 disarm. This working tree contains earlier uncommitted
landing changes, which were preserved.

The historical SITL blind transition was 0.25 m gripper clearance for the X500 frame.
The SITL Land handoff requires 0.15 m local-Z progress after latch, leaving
approximately 0.10 m nominal clearance. The shared/Pi 0.30 m profile is
unchanged. The latest rosbag aborted at 0.189 m clearance before blind descent;
the new 0.25 m profile has not yet been flight-tested. Static SITL override
test passed 1/1 and focused landing tests passed 17/17.

The 16:03 SITL ULog showed ground-truth contact while PX4's landed detector
remained false during Offboard vertical-velocity descent. A new SITL-only
handoff requests PX4 Land after 0.08 m measured local-Z progress following
the XY/yaw latch; PID then verifies Land nav state and landed before requesting
disarm. Focused landing tests passed 17/17 at the earlier threshold; the new
SITL override has a static asset check. Bridge ROS tests and a live SITL trial are NOT RUN because this
host lacks Docker/ROS Python runtime. Next action: build and run the operator-
gated SITL landing, verify Land ACK/nav_state=18, landed and disarmed without
manual QGC mode changes. Pi/default handoff remains disabled.

The landing PID now commands bounded yaw rate from the ID 0 marker quaternion
during visual approach and requires yaw alignment before blind XY/yaw latch.
The focused landing tests passed 15/15; Docker workspace tests and SITL yaw
trial are NOT RUN. Next: operator-gated SITL check of yaw direction, yaw error
at latch, touchdown and disarm. The working tree also contains earlier
uncommitted landing/camera changes; they were preserved.

The 15:39 landing bag shows a 0.401 s pose gap before marker-loss abort and
blind descent commanded down but timed out without landed. The recorder now
includes simulation clock and optionally raw images for diagnosis. Detector-only
recording with the 2 mm backing passed; full landing retest remains open.

The 14:32 operator landing bag shows repeated marker-loss aborts and a blind
descent timeout, without confirmed landed. The simulation target backing is
now 2 mm thick; live detector and landing retests remain NOT RUN. See feature
verification for evidence.

**Active feature**: `specs/005-gazebo-aruco-landing-e2e/`

**Branch**: `feature/sitl-aruco-1280x960`
**State**: Gazebo uses the 640×480 camera and a 250 mm ID 0 simulation marker
on a 330 mm × 330 mm × 2 mm backing. Full landing with this target remains
unverified. In the earlier paired disarmed MANUAL_CONTROL diagnosis, QGC changes
from an initial approximately 17 Hz stream to approximately 1 Hz even after a
focus test; a USB-joystick comparison and separate PX4 SITL IMU timeout
investigation remain open. See `docs/SITL_HANDOFF_2026-12-05.md` and the latest
section of the active `verification.md`.

## Last Completed

- Operator confirmed the phase 1–2 GUI check. Added the free-flight world,
  QGC entry point, production ROS pipeline, explicit service commands and a
  landing rosbag profile.
- Verified QGC connection, PX4 telemetry, disabled startup and distinct PID
  enable/start gates. See `specs/005-gazebo-aruco-landing-e2e/verification.md`.

- Added the optional PC-only `px4_uavcup_simulation` package with a Gazebo
  Harmonic X500/down-camera model, 160 mm ID 0 marker cargo and detector world.
- Added a Harmonic-native one-way camera adapter and reused the production
  ArUco detector through the ROS image/CameraInfo contract.
- Added safe `./uavcup sim-*` commands for setup, Gazebo, XRCE Agent, PX4 SITL,
  detector and combined status evidence.
- Verified PX4 v1.17 DDS, valid SITL local position, simulated camera, marker
  ID 0 and target pose while PX4 remained disarmed and `/fmu/in/trajectory_setpoint`
  had zero publishers.
- Corrected the PX4 v1.17 local-position topic contract to
  `/fmu/out/vehicle_local_position_v1` in bridge/control config and defaults.
- Updated the latest centred camera mount offset to `[0.0, 0.0, 0.0]` while
  retaining the separate 0.15 m lens-to-contact vertical clearance.

- Generated an A4 `DICT_5X5_50`, ID 0 target with an 80 mm black outer
  square and a matching 300 DPI PNG.
- Changed the ArUco runtime contract from the former 160 mm target to
  `marker_size_m: 0.08`, while leaving IMX500 intrinsics and mounting geometry
  unchanged.
- Added a regression test that keeps dictionary, target ID and physical size
  synchronized with the printed target.
- Recorded a 10-minute GPIO-powered Raspberry Pi 5 IMX500 + ArUco bench test
  with one-second CSV sampling and PNG plots.
- Stored the accepted test evidence and limits in
  `specs/002-pi-gpio-power-validation/verification.md` and the Pi artifact
  directory documented there.
- Added the repeatable manual operator procedure in
  `docs/PI_GPIO_POWER_TEST.md`.
- Preserved the first sampler attempt as invalid evidence because its voltage
  parser was corrected before the accepted run.
- Initialized Spec Kit 1.4.3 with the agent-neutral `none` integration.
- Added the project constitution and shared `AGENTS.md` entry point.
- Added architecture, ROS contract, and multi-agent workflow documentation.
- Added a compact, read-only `./uavcup context` handoff command.
- Added the mandatory Raspberry Pi SSH/push/pull/commit-comparison gate.
- Completed shell, Spec Kit, integration-key, and artifact verification.

## Last Evidence

The previous Gazebo `1280×960` down-camera update is recorded in
`specs/005-gazebo-aruco-landing-e2e/verification.md`. The current requested
profile is restored to the original 640×480 mode. The live follow-up confirmed
640×480 image/CameraInfo, ID 0 visibility and the 160 mm simulation target;
the detailed evidence is in the latest section of `verification.md`.

Historical 1280×960 evidence remains below for provenance:
`./uavcup sim-setup` built 6 packages, `colcon test` passed 114/114 tests, and
a headless detector-only Gazebo run confirmed `1280×960` `rgb8` images, 2×
scaled `CameraInfo` (`fx=960.250208`, `D=0`), ID 0 pose `z=0.8967 m`, and 0
publishers on `/fmu/in/trajectory_setpoint`. With `publish_debug_image:=false`
(the landing launch default), detector latency was `13.02–26.48 ms` and pose
age was `16–64 ms`; with `publish_debug_image:=true` (`sim-aruco`),
`array_to_image` (`contiguous.tobytes()`) increased detector latency to
`510–1020 ms`.

See the camera freshness follow-up in `specs/005-gazebo-aruco-landing-e2e/verification.md`.
The camera-only baseline did not reproduce the earlier 199 s lag. The revised
bridge sustained 15 FPS and stale-capture regressions passed.

Read `specs/004-gazebo-aruco-sitl/verification.md`. Host build passed and the
five project packages produced 104 passing tests. Headless end-to-end evidence
showed target ID 0, `target_visible=true`, pose z approximately 0.901 m, valid
PX4 local position, disarmed status and no trajectory-setpoint publisher.

## Working Tree

This handoff follows base commit `dcd22d3` on
`feature/sitl-aruco-1280x960`. The 1280×960 model, contracts, tests, feature
evidence and this checkpoint are the current branch change. On 2026-12-05,
the Gazebo/PX4/QGC processes were stopped. Raspberry Pi sync is NOT RUN.

Phase 1–2 implementation is recorded in `6f931d6`. Phase 3 verification
covers the feature branch with the disarmed test procedure documented in
`specs/005-gazebo-aruco-landing-e2e/verification.md`. Raspberry Pi sync is
NOT RUN. The shared PID service contract now requires enable and start as
separate calls.

## Next Action

Current (supersedes older items below): build and colcon-test control and
simulation, then run the operator-gated SITL landing from
`docs/GAZEBO_ARUCO_LANDING_E2E.md`. Do not select Land in QGC while
`touchdown_reason` is still progressing. Record the bag and ULog, then verify
Land request reason, ACK, `nav_state=18`, `landed=true` and PID disarm.

The paired disarmed QGC/PX4 measurement is recorded in the active
`verification.md`. Do not arm until a repeatable window keeps
`manual_control_signal_lost=false`; next compare a real USB joystick if one is
available and continue the independent IMU timeout investigation. Only then
run the operator QGC flight and ROS takeover procedure in
`docs/GAZEBO_ARUCO_LANDING_E2E.md` at 640×480 (`sim_aruco_landing.launch.py`,
where `publish_debug_image:=false`) and record Offboard, landing state
transitions, touchdown and disarm. Optionally optimize
`array_to_image` in `px4_uavcup_perception/common/image.py` before running
`publish_debug_image:=true` (`./uavcup sim-aruco`) at 640×480. Keep the
1.7 m recognition test separate and leave the Raspberry Pi 640×480 calibrated
profile unchanged.

## Known Constraints

- Agent-specific integration files are intentionally not committed. Each
  checkout selects `codex`, `claude`, `grok`, or `agy` locally.
- Camera/UART/flight checks require Raspberry Pi hardware and remain separate
  from software-only verification.
- Gazebo Ogre2 does not render Brown lens distortion, so the simulation uses
  the measured IMX500 intrinsic matrix with `D=0`; real calibration is unchanged.
- The accepted power artifacts are on the Pi and are not committed because
  `artifacts/` is intentionally ignored. Their path and summary are recorded
  in the feature verification file.
- Chat history is not project state. Future agents must update this file and
  the active feature artifacts before handoff.

## Note 2026-12-21: turn15/CTRV landing quality (SITL)

- In the 105-trial batch, 3 of 67 "successful" landings rest tilted with one skid on the cargo box (`rest_height_m` >= 0.31): `turn10_ctrv_01`, `turn15_ctrv_01`, `turn10_cv_03`.
- 4 extra turn15/CTRV reruns with video (`artifacts/moving_platform/figure_runs/`, git-ignored, not part of the batch statistics): 1 level, 2 tilted on the box, 1 ended off the deck. Cause not investigated.
- Thesis Figures for the 1.5 m/s turning filmstrips use the level rerun `turn15_ctrv_01` from that folder; the chapter text does not mention the tilted landings (user's choice).
