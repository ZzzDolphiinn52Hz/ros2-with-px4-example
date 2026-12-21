# PX4 UAV Cup Simulation

Moving-UGV landing (`sim_aruco_moving.launch.py`, `aruco_moving_landing.sdf`):
see [the run guide](../../docs/GAZEBO_MOVING_UGV_LANDING.md). SITL only.

This optional PC-only package replaces the real vehicle, IMX500 and UART with
Gazebo Sim, a simulated down camera and PX4 SITL. The production ArUco detector
is reused in `ros_topic` mode. It is not part of the Raspberry Pi default build.

The camera path uses a small one-way `gz.transport13` adapter instead of the
Ubuntu 22.04 `ros_gz_bridge` package. The latter targets an older Gazebo
transport ABI than the Gazebo Harmonic installation used by PX4 v1.17 on this
machine. The adapter publishes standard ROS 2 `sensor_msgs/Image` and
`sensor_msgs/CameraInfo` with sensor-data QoS.

The bridge replaces its single pending frame on arrival and publishes the
Gazebo world clock on `/uav/sim/clock`. The landing profile uses this clock
to check capture freshness while retaining the original image header stamp.
Both worlds share the original 640×480 down-camera model at 15 Hz with the
measured intrinsics
published through CameraInfo.

The phase-2 `aruco_detector.sdf` world places a disarmed X500 on an invisible
collision stand above a `DICT_5X5_50`, ID 0, 250 mm marker. The stand prevents
the vehicle from falling without introducing an automatic arm path.

The next-stage `aruco_landing.sdf` world removes that stand, starts the X500 on
a blue takeoff pad and places the ID 0 target 2 m away. An adjacent static
8×8×5 cm package carries an 80 mm ID 1 marker, 0.215 m from the ID 0 center.
The
`sim_aruco_landing.launch.py` profile mirrors the real detector → landing PID →
PX4 adapter path. The detector estimates the two IDs with separate physical
sizes and pose topics; the PID switches to ID 1 after ID 0 range falls to
0.8 m and ID 1 has three fresh captures. SITL retains visual control to
0.30 m ID 1 camera range, then latches XY/yaw and continues PID Z descent to
ground contact before requesting PX4 Land.
Both motion components still start disabled.

Run the commands documented in `docs/GAZEBO_ARUCO_SITL.md` from separate
terminals. These profiles do not enable the PID, enable the PX4 adapter, arm,
or request Offboard.
