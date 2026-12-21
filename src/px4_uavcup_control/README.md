# px4_uavcup_control

Hai nhóm controller dùng trên Raspberry Pi 5:

- `obstacle/`: đọc relative corridor/free-space từ ZipDepth và tạo advisory
  velocity. Shadow/gate mặc định không điều khiển PX4 trực tiếp.
- `landing/`: PID ArUco, bù lever arm camera và chuyển pha sau khi căn giữa;
  SITL dùng visual Land handoff, Pi/chung vẫn có blind descent.

Landing PID chỉ publish `/aruco_land/cmd_vel`. Việc đổi hệ tọa độ và publish
PX4 setpoint do `px4_uavcup_px4_bridge` đảm nhiệm.

Config duy nhất của landing là `config/landing.yaml`. Gá hiện tại:

- IMX500 nhìn xuống, mép trên ảnh hướng về mũi drone.
- Camera nằm cùng tâm XY với cơ cấu gắp.
- Camera cao hơn điểm tiếp xúc cơ cấu gắp 0.15 m.
- Profile Pi/chung chuyển blind descent ở gripper AGL xấp xỉ 0.30 m.
  Profile SITL tiếp tục visual ID 1 xuống camera range 0.30 m, tương ứng
  khoảng 0.15 m độ hở cơ cấu gắp theo cấu hình; yêu cầu cả XY/yaw đủ nhỏ.
- Trong visual approach, quaternion của marker xác định sai số yaw theo trục
  +X in trên marker. PID gửi `Twist.angular.z` body-FLU, giới hạn 0.25 rad/s;
  handoff chỉ latch XY/yaw khi |yaw error| ≤ 0.12 rad. Marker mất hoặc
  orientation không hợp lệ thì không phát lệnh quay mới.

PID khởi động disabled, không arm và không tự request Offboard. Service
`enable` chỉ chuẩn bị controller ở trạng thái `IDLE`; operator phải gọi riêng
`start_landing` thì state machine mới vào `SEARCH` và bắt đầu xuất lệnh. Mất
marker ở visual phase tạo lệnh zero. Blind phase chỉ bắt đầu sau khi PX4
adapter xác nhận đã latch XY/yaw.

Profile SITL bật `visual_land_handoff_enabled` và
`px4_land_handoff_enabled`: PID giữ visual XY/yaw/Z theo ID 1 đến range
0.30 m, giới hạn lệnh hạ visual ở 0.05 m/s, yêu cầu 5 pose liên tiếp đủ căn
chỉnh, latch XY/yaw rồi tiếp tục PID hạ Z đến ground contact. Khi ID 1 cũ quá
0.35 s trước latch, PID ra lệnh zero; quá 2 s thì abort. Khi PX4 báo
`ground_contact`, controller yêu cầu AUTO_LAND; sau `landed=true` mới yêu cầu
disarm. Profile chung/Pi
giữ đường blind cũ; tín hiệu Z không được coi là bằng chứng chạm đất.

PX4 v1.17 chỉ báo `ground_contact` trong Offboard khi setpoint hạ ≥
`1.1 × LNDMC_Z_VEL_MAX` (0,275 m/s) hoặc thrust rất thấp, nên ở 0,05 m/s nó
không báo. `landing/touchdown.py` bổ sung bằng chứng SITL: sau latch ≥2 s,
đã hạ thật ≥ max(3 cm, 50% độ hở lúc latch), rồi trong cửa sổ 1,5 s tiến độ
hạ ≤25% lệnh, |vz| ≤0,25 m/s, vận tốc ngang ≤0,30 m/s, dữ liệu hợp lệ và
liên tục, và giữ đủ 1,0 s. Pose ID 1 mới còn độ hở >8 cm sẽ phủ quyết; range
marker nhỏ hoặc mất marker không tự xác nhận. Bằng chứng này chỉ yêu cầu Land;
disarm vẫn cần PX4 `landed=true`. Không có bằng chứng sau 30 s thì abort về
giữ latch. Test: `test/test_touchdown.py` (gồm hai vết ULog SITL thật trong
`test/data/`) và các test node trong `test/test_capture_clock.py`.

SITL tiếp cận theo ID 0, chuyển một chiều sang ID 1 khi range ID 0 ≤0.8 m
và đã nhận 3 pose ID 1 mới liên tiếp. Thiếu ID 1 thì giữ lệnh bằng 0 rồi
timeout/abort. `landing_status.active_target_id` ghi ID đang bám.

Profile SITL đặt `capture_clock_topic=/uav/sim/clock` để PID kiểm tra tuổi
ảnh theo thời gian Gazebo. Ngưỡng dùng chung với `marker_timeout_s` (2,0 s
mặc định). Khi Gazebo reset đồng hồ, khởi động lại stack. Profile Pi dùng giá
trị mặc định rỗng và tiếp tục kiểm tra thời điểm nhận pose như trước.

Test ZipDepth shadow không cần FC:

```bash
ros2 launch px4_uavcup_control pi_zipdepth_shadow.launch.py
```

## Bám và hạ trên mục tiêu di động (chỉ SITL)

`aruco_follow` (`config/follow.yaml`) ước lượng vị trí và vận tốc mục tiêu bằng
KF vận tốc không đổi (`cv`), EKF rẽ (`ctrv`) hoặc không lọc (`none`), bám theo
và hạ xuống UGV đang chạy. Node khởi động disabled, không arm, không xin
Offboard; không chạy cùng `aruco_landing_pid` vì dùng chung `cmd_vel`. Profile
phần cứng chưa có (cần đồng bộ thời gian và kiểm thử bench). Xem
`docs/GAZEBO_MOVING_UGV_LANDING.md`.
