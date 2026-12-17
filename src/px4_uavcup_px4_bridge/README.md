# px4_uavcup_px4_bridge

Package chỉ giữ adapter đang dùng:

```text
/aruco_land/cmd_vel -> cmd_vel_to_px4 -> PX4 OffboardControlMode
                                      -> PX4 TrajectorySetpoint
```

Adapter mặc định disabled và không tự arm. Enable bị từ chối nếu PX4 local
position (`xy_valid`, `z_valid`) hoặc attitude không hợp lệ. Request Offboard là
một service riêng, chỉ hoạt động sau khi adapter đã phát heartbeat/setpoint.

Các service chính:

- `/cmd_vel_to_px4/enable`
- `/cmd_vel_to_px4/request_offboard`
- `/cmd_vel_to_px4/request_posctl`
- `/cmd_vel_to_px4/request_land` (chỉ khi armed, Offboard, adapter enabled,
  XY/yaw latched và local position hợp lệ; SITL PID gọi gần mặt đất)
- `/cmd_vel_to_px4/latch_xy_yaw`
- `/cmd_vel_to_px4/release_xy_yaw`
- `/cmd_vel_to_px4/request_disarm`
- `/cmd_vel_to_px4/request_force_disarm` (bị từ chối trừ khi
  `allow_force_disarm:=true`; chỉ launch SITL bệ di động bật)

Disarm chỉ được gửi khi PX4 `VehicleLandDetected.landed == true`. Config duy
nhất nằm tại `config/px4_bridge.yaml`.

Trong workflow SITL/flight, operator phải enable adapter, chờ heartbeat tối
thiểu 2 giây rồi mới gọi `request_offboard`. Enable adapter không tự đổi mode.
