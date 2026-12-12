# Tasks: Gazebo ArUco Landing End-to-End

- [x] Plot 09:45 two-attempt Gazebo ground-truth 3D path and active ID 0/1
  tracking error from its matching bag and ULog; document QGC Land boundary.

- [x] Limit SITL PID visual descent command to 0.10 m/s in the launch profile;
  verify the override in simulation asset tests.
- [ ] Measure actual Z speed in the next operator ULog after the 0.10 m/s cap.

- [x] Plot Gazebo ground-truth 3D path and active-marker body-FLU X/Y/yaw
  offsets from `landing_20261206_090143` with a reproducible script;
  inspect PNGs and record event-alignment limits in `verification.md`.

- [x] Add 8×8×5 cm package and ID 1 texture to Gazebo; verify geometry and
  marker identity in simulation asset tests.
- [x] Publish distinct metric poses for IDs 0/1 with individual marker sizes;
  enable the secondary path in SITL launches and record both poses.
- [x] Switch SITL PID once to ID 1 at ID 0 range ≤0.6 m after three fresh
  ID 1 frames; hold and time out if ID 1 is missing.
- [x] Keep SITL visual ID 1 control to 0.18 m camera range, then latch XY/yaw
  and request PX4 Land directly; verify pure handoff gate and launch override.
- [ ] Operator-gated SITL flight with new visual handoff: record ID 1
  continuity, handoff range, AUTO_LAND, landed and disarm.
- [ ] Verify both IDs in detector-only Gazebo, then measure switch timing,
  ID 1 visibility and touchdown in an operator-gated landing.
- [x] Confirm the live ID 0 → ID 1 switch, both pose topics, and final visual
  XY/yaw error in `landing_20261206_090143`; see `verification.md`.
- [ ] Investigate the 2.23 s ID 1 pose gap and 0.099 m effective blind
  transition despite the configured 0.25 m threshold.
- [ ] Investigate PX4 height-estimator drift and missing landed detection
  after the first ID 1 touchdown in ULog `2026-12-06/01_44_59.ulg`; verify a
  complete landed/disarm sequence without a POSCTL climb.

- [x] Historical profile: set the SITL-only blind transition to 0.25 m for the X500 frame and set
  PX4 Land handoff progress to 0.15 m in `sim_aruco_landing.launch.py`; verify with
  `pytest src/px4_uavcup_simulation/test/test_simulation_assets.py -k sitl_blind_transition`.
- [ ] Confirm stable marker visibility, XY/yaw alignment and automatic
  Land/landed/disarm through the new visual SITL handoff.

- [x] Diagnose the 16:03 SITL ULog and add the guarded PX4 Land handoff in
  `aruco_pid_node.py`, `pid.py`, `cmd_vel_to_px4.py` and the SITL launch;
  verify the pure gate with `test_landing_pid.py`.
- [ ] Run the next human-gated SITL trial and confirm AUTO_LAND ACK/nav state,
  `landed=true`, automatic disarm and no manual mode intervention.

- [x] Add marker-orientation yaw control in
  `src/px4_uavcup_control/px4_uavcup_control/landing/{pid.py,aruco_pid_node.py}`
  and parameter defaults in `config/landing.yaml`; verify with
  `pytest src/px4_uavcup_control/test/test_landing_pid.py`.
- [ ] Run a human-gated SITL landing and inspect yaw error/rate, alignment
  before latch, touchdown and disarm with the updated controller.

- [x] Use a 250 mm ID 0 target in both Gazebo launch profiles and verify the
  matching model, 2 mm collision backing, and detector-only response.
- [ ] Verify target visibility throughout free-flight approach with the 250 mm marker.

- [ ] Investigate marker-loss aborts and blind-descent timeout in the 2026-12-05
  operator bag; retest the 2 mm target and verify touchdown.

- [x] Add the free-flight world and validate its geometry.
- [x] Add the full simulation landing launch with disabled defaults.
- [x] Separate PID enable from landing start and add regression tests.
- [x] Add explicit operator commands and read-only readiness/status checks.
- [x] Add rosbag recording for landing analysis.
- [x] Document QGC/manual approach and ROS takeover step by step.
- [x] Build and run automated tests.
- [x] Verify safe startup publishes no setpoint messages before adapter enable.
- [ ] Run and record an end-to-end SITL landing.
- [x] Update contracts, architecture and project handoff state.
- [x] Measure raw Gazebo, bridge callback and ROS camera timing with the
  detector-only setup and compare before/after.
- [x] Check capture age in readiness and PID and regression-test an
  increasing backlog, pause, reset and duplicate poses.
- [x] Restore the shared Gazebo down-camera model to the original 640×480
  profile and update asset tests.
- [x] Verify 640×480 rendered image size, CameraInfo and ID 0 detection in a
  Gazebo detector-only run after the profile change.
- [ ] Diagnose intermittent QGC `MANUAL_CONTROL` rate loss in a paired,
  disarmed QGC/PX4 60 s capture before repeating an operator flight. Paired
  healthy/slow windows and a focus test are recorded in `verification.md`;
  the root cause and real USB-joystick comparison remain open.
- [ ] Investigate PX4 SITL IMU timeout events independently of camera
  resolution and QGC control-link loss. 2026-12-06 isolation (verification):
  40 ms PX4 accel timeout, occurs at baseline; full stack raises the rate.
  Next: compare `performance` power profile and `PX4_SIM_SPEED_FACTOR`.
- [x] Limit SITL visual descent to 0.05 m/s after switching to ID 1; retain
  0.10 m/s on ID 0 and the shared/Pi defaults. Asset and PID tests passed.
- [x] Move the SITL ID 0 to ID 1 switch range to 0.8 m; retain the 0.05 m/s
  ID 1 descent limit.
- [x] Move the SITL ID 1 XY/yaw latch gate to 0.25 m after the 15:32 bag
  lost ID 1 around 0.199 m; keep the alignment and five pose checks.
- [x] Increase the current SITL ID 1 XY/yaw latch gate to 0.30 m, keeping
  the alignment and five fresh-pose conditions.
- [x] Plot active camera-marker range against PX4 estimated altitude and
  Z target on a shared timeline; document the fourth output artifact.
- [x] Change SITL ID1 handoff to latch XY/yaw, continue PID Z descent at
  0.05 m/s, request PX4 Land on ground contact, then disarm only after
  `landed=true`.
- [x] Diagnose 16:34 bag `landing_20261206_163441` + ULog `09_34_09.ulg`
  and 15:52 ULog `08_52_15.ulg`: abort reason, contact time, nav_state and
  Z setpoints; root cause in PX4 `MulticopterLandDetector` (`in_descend`
  needs ≥0.275 m/s). Evidence in `verification.md`.
- [x] Add SITL stalled-descent touchdown evidence
  (`src/px4_uavcup_control/px4_uavcup_control/landing/touchdown.py`,
  `aruco_pid_node.py`) and 30 s final-descent timeout
  (`sim_aruco_landing.launch.py`); verify with
  `python3 -m pytest -q src/px4_uavcup_control/test/test_touchdown.py`
  (23 passed) and node tests in `test_capture_clock.py`.
- [x] `./uavcup sim-setup` and `colcon test` for control + simulation on the
  ROS workstation: build passed; control 73/73 and simulation 15/15 pytest
  (simulation needs `PYTHONNOUSERSITE=1` on this host). See the 2026-12-06
  18:56 section of `verification.md`.
- [x] Human-gated SITL flight: automatic Land after touchdown evidence,
  `landed=true` and disarm with no QGC mode change. PASS once at 22:04
  (`landing_20261206_220413`) after pausing adapter setpoints in AUTO_LAND.
- [x] Raise SITL ID 1 latch gate to 0.40 m (launch override, asset test,
  plot default, docs); simulation 15/15, control 73/73.
- [x] Repeat the SITL landing for repeatability at the 0.40 m gate: 5/5
  valid PASS (22:38, 22:56, 23:16, 23:22, 23:25; see verification.md).
  Runs with accel timeouts or truncated bags not counted.
- [x] Port the SITL two-marker visual final descent to the Pi profile
  (`aruco.yaml`, `landing.yaml`, Pi launch local-position topic, `pi-*`
  commands); unit tests 149/149 on Pi; camera and PX4 topics checked
  disarmed on the bench (2026-12-11).
- [ ] Re-run SITL landing with the 160 mm ID 0 marker (NOT RUN).
- [ ] Hardware bench with props off and first flight per
  `docs/PI_ARUCO_LANDING_BENCH.md` (NOT RUN).
- [ ] Decide whether the adapter stays paused after disarm (nav_state
  reverts to 14 and setpoints resume).
