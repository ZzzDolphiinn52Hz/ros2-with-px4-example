# ROS 2 Contracts

SITL landing recording includes `/uav/sim/clock`; setting
`UAV_RECORD_IMAGES=1` also records `/camera/down/image_raw`. This changes only
the recording profile, not topic publishers or flight-control behavior.

This file is the cross-package interface index. The owning YAML and source are
authoritative for exact defaults; any interface change must update both this
index and its tests in the same feature.

## Frames and Units

| Name | Convention |
|---|---|
| Camera optical | `x` right, `y` down, `z` forward |
| Body FLU | `x` forward, `y` left, `z` up |
| PX4 local NED | `x` north, `y` east, `z` down |
| `down_camera_optical_frame` | IMX500; image top points toward vehicle nose |
| `front_camera_optical_frame` | front IMX219 optical frame |
| `base_link` | body-FLU command/advisory frame |

Distances and velocities with `_m` or `_m_s` suffixes are metric. Values on
`relative_*` topics are normalized/affine-relative and MUST NOT be interpreted
as metres.

## Perception Outputs

| Topic | Type | Contract |
|---|---|---|
| `/uav/aruco/target_pose` | `geometry_msgs/PoseStamped` | Target marker pose in the configured camera optical frame, metric translation |
| `/uav/aruco/secondary_pose` | `geometry_msgs/PoseStamped` | Optional ID 1 pose in camera optical frame, estimated with its own 80 mm size in SITL |
| `/uav/aruco/status` | `diagnostic_msgs/DiagnosticArray` | Visibility, count, latency, and detector/input health |
| `/uav/aruco/ids` | `std_msgs/Int32MultiArray` | Debug only; disabled in flight profile |
| `/uav/aruco/rvecs` | `std_msgs/Float64MultiArray` | Debug only |
| `/uav/aruco/tvecs` | `std_msgs/Float64MultiArray` | Debug only; metres |
| `/uav/aruco/debug_image` | `sensor_msgs/Image` | Debug only; sensor-data QoS |
| `/uav/depth/relative_free_space` | `std_msgs/Float32MultiArray` | `[left, center, right, nearest, valid]`, relative values |
| `/uav/depth/relative_corridor` | `std_msgs/Float32MultiArray` | Relative opening/corridor summary; not metric |
| `/uav/depth/status` | `diagnostic_msgs/DiagnosticArray` | Backend, FPS, latency, input and calibration state |
| `/uav/depth/free_space` | `std_msgs/Float32MultiArray` | Metric mode only; must not be trusted when calibration is disabled |
| `/camera/depth/image` | `sensor_msgs/Image` | Optional metric output; blocked unless metric calibration is enabled |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | Optional metric point cloud; blocked unless calibration is enabled |

Camera image topics use sensor-data/best-effort semantics. Control and status
topics currently use bounded in-process queue depths defined by their nodes.

The optional Gazebo profile publishes `/camera/down/image_raw` and
`/camera/down/camera_info` with the same frame and sensor-data QoS. It uses the
original measured IMX500 640×480 intrinsic matrix at the original field of
view, with an ideal pinhole model (`D=0`) because the Gazebo Harmonic Ogre2
renderer does not implement Brown lens distortion. This does not change the
real-camera calibration contract. The Gazebo detector launch overrides the
marker size to `0.25 m`; since 2026-12-11 the real Pi profile uses the same
two-marker target (ID 0 `0.25 m`, ID 1 `0.08 m`) and the same landing logic.
On the Pi, `pi_aruco_vehicle.launch.py` subscribes to the FC's unversioned
`/fmu/out/vehicle_local_position` (no `_v1` publisher on that FC; fields
decode with px4_msgs v1.17); SITL uses `_v1`.
The SITL detector publishes ID 1 on `/uav/aruco/secondary_pose`. The SITL
controller switches once from ID 0 to ID 1 when ID 0 range is at most 0.6 m
and three ID 1 captures arrive consecutively with the last at most 0.35 s old.
The triggering ID 0 capture must also be at most 0.35 s old by Gazebo clock.
It holds zero motion while waiting and aborts on the existing marker timeout.
The SITL controller also holds zero motion when the active ID 1 pose is older
than 0.35 s, then aborts at the existing 2 s timeout if visibility does not
return.

The Gazebo bridge keeps one pending frame and preserves its capture stamp. It
publishes the Gazebo world clock on `/uav/sim/clock` (`rosgraph_msgs/Clock`,
reliable, volatile, depth 1). SITL readiness and the landing PID require a
capture no more than 2.0 s behind this clock by default. They also require
clock progress within the same timeout in monotonic time. Restart the
simulation stack after a world-clock reset. The PID opts in through
`capture_clock_topic`. An empty value preserves the Pi socket behavior.

## Control Contracts

| Interface | Type | Contract |
|---|---|---|
| `/aruco_land/cmd_vel` | `geometry_msgs/Twist` | Bounded body-FLU velocity; landing controller starts disabled |
| `/uav/aruco/landing_state` | `std_msgs/String` | Landing state-machine state |
| `/uav/aruco/landing_status` | `diagnostic_msgs/DiagnosticArray` | State, abort reason, pose/landing health |
| `/aruco_landing_pid/enable` | `std_srvs/SetBool` | Explicitly prepares/disables controller; enabling remains `IDLE` and publishes no command |
| `/aruco_landing_pid/start_landing` | `std_srvs/Trigger` | Requires enabled controller, then starts `SEARCH`; does not request Offboard |
| `/aruco_landing_pid/abort` | `std_srvs/Trigger` | Aborts landing and returns to safe behavior |
| `/uav/local_controller/advisory_velocity` | `geometry_msgs/TwistStamped` | Shadow-only body-FLU advisory |
| `/uav/local_controller/cmd_vel` | `geometry_msgs/Twist` | Output of the optional bounded velocity gate |

Loss of the ArUco marker during visual approach produces zero motion commands.
Blind descent is allowed only after the bridge confirms latched XY/yaw and the
configured alignment/confirmation gates have passed.
In the SITL landing profile only, the PID continues visual ID 1 XY/yaw/Z
control until camera range is at most 0.18 m (approximately 0.03 m nominal
gripper clearance), with horizontal error at most 0.08 m, yaw error at most
0.12 rad and five confirming poses. It then latches XY/yaw and requests PX4
AUTO_LAND directly, without entering `blind_final_descent` or publishing blind
Z velocity. SITL caps the visual PID descent command at 0.10 m/s; the shared/Pi
default remains 0.20 m/s. PX4 position tracking can exceed that commanded
rate transiently. The shared/Pi profile keeps the 0.30 m blind transition and
`visual_land_handoff_enabled=false`. The controller stops commands while
requesting Land, requires `nav_state=18` within 3 s,
and waits up to 15 s for `VehicleLandDetected.landed`. Disarm is requested only
after `landed=true`; lack of progress or mode/landed confirmation aborts to a
latched hold. The visual range is a handoff gate, not proof of ground contact.
After PX4 enters AUTO_LAND, PID abort stops its own commands but cannot cancel
PX4 Land mode; the operator must change mode in QGC if needed.

Current SITL profile (supersedes the 0.18 m direct-Land text above): the ID 1
latch gate is 0.40 m (0.30 m before 2026-12-06 22:30); after latch the PID enters `visual_final_descent` and
commands 0.05 m/s downward while the bridge holds latched X/Y/yaw. PX4 v1.17
`MulticopterLandDetector` reports `ground_contact` in a climb-rate mode only
when the trajectory velocity setpoint is at least `1.1 * LNDMC_Z_VEL_MAX`
(0.275 m/s with the default 0.25 m/s) or thrust is below its low-throttle
threshold, so it does not report contact at this rate. The PID therefore
requests PX4 Land on either PX4 `ground_contact`/`maybe_landed` **or**
stalled-descent touchdown evidence from PX4 local position (PX4 sample
timestamps): at least 2.0 s after latch; at least
`max(0.03 m, 0.5 * gripper clearance at latch)` measured descent since latch;
a full 1.5 s window whose downward progress is at most 25% of the commanded
descent; `|vz| <= 0.25 m/s` and horizontal speed `<= 0.30 m/s` on every
window sample; valid `v_z`/`v_xy`; local-position gaps `<= 0.3 s`; the PID
still commanding at least 80% of the 0.05 m/s descent; and all of this held
for 1.0 s. A fresh ID 1 pose (`<= secondary_switch_fresh_s`) showing more than
0.08 m gripper clearance vetoes contact; a small or missing marker range never
confirms it. The evidence only requests Land. Disarm still requires PX4
`landed=true` in the PID and the bridge. Without evidence for
`visual_final_descent_timeout_s` (30 s in SITL), the PID aborts to latched
hold. Parameters (node defaults, SITL only): `touchdown_window_s`,
`touchdown_confirm_s`, `touchdown_min_elapsed_s`, `touchdown_stall_ratio`,
`touchdown_max_vertical_speed_m_s`, `touchdown_max_horizontal_speed_m_s`,
`touchdown_min_progress_m`, `touchdown_min_progress_ratio`,
`touchdown_max_sample_gap_s`, `touchdown_marker_veto_clearance_m`,
`visual_final_descent_timeout_s`. `landing_status` adds `touchdown_reason`,
`touchdown_progress_m`, `touchdown_window_progress_m` and
`land_request_reason`. The shared/Pi `landing.yaml` is unchanged and never
enters `visual_final_descent`.
During visual approach, marker quaternion +X is projected into body FLU to
produce a signed yaw error. The landing controller sends bounded body-FLU
`Twist.angular.z` (default maximum 0.25 rad/s) and requires yaw error within
0.12 rad before the blind-descent latch. `landing_status` includes
`yaw_error_rad`. Invalid orientation is rejected as an invalid pose; stale
marker handling remains in force. The bridge clamps yaw rate again and holds
the current yaw after latch.

## Moving-UGV Follower (SITL profile, feature 006)

`aruco_follow` starts disabled and never arms or requests a PX4 mode. Its
`cmd_vel` shares `/aruco_land/cmd_vel`; do not run it together with
`aruco_landing_pid`.

| Interface | Type | Contract |
|---|---|---|
| `/aruco_follow/enable` | `std_srvs/SetBool` | Prepare/disable; enabling stays `idle` |
| `/aruco_follow/start_following` | `std_srvs/Trigger` | Requires enable; starts `search` |
| `/aruco_follow/start_landing` | `std_srvs/Trigger` | Requires `tracking`; starts the moving-deck descent |
| `/aruco_follow/abort` | `std_srvs/Trigger` | Back to `idle`, publishes zero velocity |
| `/uav/aruco/follow_state` | `std_msgs/String` | `idle`, `search`, `tracking`, `coasting`, `reacquire`, `landed`; while landing `approach`, `commit`, `touchdown` |
| `/uav/aruco/follow_status` | `diagnostic_msgs/DiagnosticArray` | State, filter, height, error, landing phase and aborts |
| `/uav/aruco/target_estimate` | `nav_msgs/Odometry` | Predicted landing point and velocity; frame `px4_local_ned` |
| `/uav/aruco/target_measurement` | `geometry_msgs/PoseStamped` | Accepted measurement in `px4_local_ned`; `orientation.x` = marker ID, `orientation.w` = std (m), for offline replay |
| `/platform_driver/start`, `/platform_driver/stop` | `std_srvs/Trigger` | Manual start/stop of the simulated UGV |
| `/uav/sim/truth/platform`, `/uav/sim/truth/vehicle` | `geometry_msgs/PoseStamped` | Gazebo ENU ground truth, scoring only; no controller may subscribe |

Filter selection is the node parameter `filter_model` (`none`, `cv`, `ctrv`).

## PX4 Bridge Contract

Inputs:

- `/aruco_land/cmd_vel` (`geometry_msgs/Twist` by current configuration).
- `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_attitude`,
  `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_land_detected`, and
  `/fmu/out/vehicle_command_ack` using PX4 v1.17 messages.

Outputs:

- `/fmu/in/offboard_control_mode` (`px4_msgs/OffboardControlMode`).
- `/fmu/in/trajectory_setpoint` (`px4_msgs/TrajectorySetpoint`).
- `/fmu/in/vehicle_command` (`px4_msgs/VehicleCommand`).

While PX4 reports `nav_state=AUTO_LAND` (18), the enabled bridge publishes
neither `offboard_control_mode` nor `trajectory_setpoint`: Land writes the
same uORB topic, and interleaved setpoints prevent PX4 from detecting
`landed`. Publishing resumes automatically if PX4 leaves Land while the
adapter is still enabled.

PX4 subscriptions and publishers use best-effort, transient-local, keep-last
depth 1 QoS to match the current bridge implementation.

Services:

| Service | Type | Safety contract |
|---|---|---|
| `/cmd_vel_to_px4/enable` | `std_srvs/SetBool` | Reject enable without valid local position and attitude |
| `/cmd_vel_to_px4/request_offboard` | `std_srvs/Trigger` | Separate explicit action after adapter heartbeat/setpoints |
| `/cmd_vel_to_px4/request_posctl` | `std_srvs/Trigger` | Explicit return request |
| `/cmd_vel_to_px4/latch_xy_yaw` | `std_srvs/Trigger` | Hold current local XY/yaw for final landing handoff |
| `/cmd_vel_to_px4/release_xy_yaw` | `std_srvs/Trigger` | Release latched hold |
| `/cmd_vel_to_px4/request_land` | `std_srvs/Trigger` | Accept only armed Offboard with adapter enabled, valid position and latched XY/yaw; publish PX4 AUTO_LAND mode request |
| `/cmd_vel_to_px4/request_disarm` | `std_srvs/Trigger` | Allowed only when `VehicleLandDetected.landed` is true |
| `/cmd_vel_to_px4/request_force_disarm` | `std_srvs/Trigger` | Refused unless parameter `allow_force_disarm` is true (default false; set only by the moving-UGV SITL launch) |

The bridge starts disabled, never arms or requests Offboard automatically,
clamps velocity/acceleration, and brakes or holds on stale `cmd_vel` according
to the current mode. Its Land mode request is service-gated as above and used
only by the opted-in SITL landing controller after explicit landing start.

## Configuration Ownership

- Perception: `src/px4_uavcup_perception/config/`.
- Control: `src/px4_uavcup_control/config/`.
- PX4 bridge: `src/px4_uavcup_px4_bridge/config/px4_bridge.yaml`.
- Bringup may pass launch arguments but must not copy parameter sets.
