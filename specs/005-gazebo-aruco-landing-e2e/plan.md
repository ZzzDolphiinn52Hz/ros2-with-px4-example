# Implementation Plan: Gazebo ArUco Landing End-to-End

1. Add a free-flight Gazebo world with a visible takeoff zone, a 250 mm marker
   target and the camera-equipped X500 starting away from the target.
2. Add a simulation landing launch that reuses component-owned ArUco, landing
   and bridge configuration while overriding only the simulated camera input.
3. Separate controller enable from `start_landing` so the operator has two
   explicit gates and enabling alone cannot create motion commands.
4. Add root commands for the free-flight world, QGroundControl, landing stack,
   read-only readiness/status checks, one-action service gates and rosbag.
5. Document the exact multi-terminal workflow, go/no-go checks, abort sequence
   and expected QGC/PX4/ROS state transitions.
6. Add regression tests, build the workspace, run the static safety checks and
   execute a controlled SITL landing when the environment permits.
7. Measure simulation capture stamps at Gazebo, the bridge callback, and ROS.
   Keep one pending frame and add Gazebo-clock age checks to readiness/PID.
8. Keep the shared Gazebo camera at the original 640×480 resolution. Verify
   rendered image size, CameraInfo and ID 0 in a detector-only run.
9. Use the existing detector PoseStamped orientation and bridge yaw-rate path
   to align marker +X during visual approach. Bound the yaw rate in both
   controller and bridge; require yaw tolerance before XY/yaw latch. Verify
   geometry and invalid quaternion handling in control tests, then perform a
   human-gated SITL trial before treating yaw control as flight-ready.
10. Add a SITL-only near-ground PX4 Land handoff, gated on fresh local-Z
    progress after XY/yaw latch. Bridge validates armed Offboard and a valid
    latch before mode request. PID verifies Land nav state, then landed before
    disarm; preserve timeout abort and unchanged Pi defaults. Test pure gate
    logic and run a human-gated SITL landing for end-to-end confirmation.
11. Override the SITL-only blind transition to 0.25 m gripper clearance for
    the X500 landing legs and use 0.15 m measured descent before PX4 Land. Keep the shared/Pi
    defaults and verify the override remains below the transition threshold.
12. Add the adjacent 8×8×5 cm package with ID 1 texture; estimate IDs 0/1
    with individual sizes and separate pose topics. Switch the SITL PID once
    at the original ID 0 range ≤0.5 m after three fresh ID 1 frames. Record both poses;
    verify in detector-only Gazebo before the operator-gated landing trial.
13. Move the SITL switch to ID 0 range 0.6 m. Keep visual ID 1 XY/yaw/Z
    control to 0.18 m camera range, require fresh pose and alignment, latch
    XY/yaw and request PX4 Land directly. Skip the SITL blind velocity phase;
    retain the shared/Pi blind path. Verify the visual gate and launch profile,
    then run a human-gated SITL landing with rosbag.
14. After the 15:32 bag lost ID 1 at 0.199 m before the 0.18 m latch, move
    the current SITL latch gate to 0.25 m while retaining the alignment and
    five fresh-pose checks. Continue the current 0.05 m/s PID Z descent to
    ground contact after latch, then request PX4 Land.
15. Move the current SITL ID 1 latch gate to 0.30 m, retaining the five
    fresh-pose, XY and yaw requirements and 0.05 m/s final Z descent.
16. Diagnose the missed Offboard contact with the 16:34 bag/ULog and PX4
    `MulticopterLandDetector`: `ground_contact` needs a descent setpoint
    ≥1.1·`LNDMC_Z_VEL_MAX`. Add a pure SITL stalled-descent detector
    (`landing/touchdown.py`) fed by PX4 local position after latch; request
    PX4 Land only on PX4 contact or sustained evidence with progress, stall,
    speed, data-validity and marker-veto guards; add a 30 s final-descent
    timeout. Keep disarm on PX4 `landed=true`. Test synthetic faults and two
    recorded SITL touchdowns; confirm with a human-gated SITL flight.
