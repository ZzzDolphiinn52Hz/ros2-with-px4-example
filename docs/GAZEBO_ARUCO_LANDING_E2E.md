# Gazebo ArUco Landing End-to-End

Quy trình này mô phỏng đúng luồng vận hành dự kiến trên UAV thật:

1. QGroundControl kết nối PX4, arm, takeoff và đưa UAV đến gần marker.
2. ROS 2 chỉ tiếp quản sau khi operator kiểm tra PX4 và ArUco.
3. Adapter, Offboard, PID và landing được kích hoạt bằng bốn thao tác riêng.
4. PID căn ngang và hạ theo ID 1 đến khi camera cách marker khoảng 0,40 m,
   chốt XY/yaw, tiếp tục hạ Z ở 5 cm/s đến khi có bằng chứng tiếp xúc (PX4
   `ground_contact` hoặc bằng chứng "hạ bị chặn" của SITL), rồi mới yêu cầu
   PX4 Land. PX4 xác nhận `landed` rồi bridge mới nhận yêu cầu disarm.

Không lệnh nào dưới đây tự arm. Không launch file nào tự enable adapter/PID hay
tự request Offboard.
Sau `sim-landing-start`, profile SITL tiếp tục phát lệnh hạ Z sau khi latch.
PX4 v1.17 không báo `ground_contact` khi Offboard chỉ yêu cầu hạ 0,05 m/s
(ngưỡng của land detector là ≥0,275 m/s), nên PID yêu cầu Land khi PX4 báo
`ground_contact` **hoặc** khi `landing_status.touchdown_reason` đạt
`contact_confirmed`: đã hạ thật sau latch, rồi Z ước lượng ngừng đi xuống dù
vẫn đang có lệnh hạ, liên tục ≥1,5 s + 1,0 s. Bằng chứng này chỉ được yêu cầu
Land, không disarm. Quan sát QGC đổi Offboard
→ Land (`nav_state=18`) và giữ sẵn đường abort thủ công. Nếu mode không đổi
trong 3 s hoặc PX4 không báo landed trong 15 s, PID abort thay vì tự disarm.
Sau khi QGC đã hiện Land, lệnh `sim-landing-abort` chỉ dừng PID; nó không hủy
PX4 Land mode. Nếu cần dừng pha này, người vận hành phải chọn mode phù hợp
trực tiếp trong QGC và xác nhận mode mới.

## 1. Chuẩn bị một lần

```bash
cd ~/ros2_ws
./uavcup sim-doctor
./uavcup sim-setup
```

World `aruco_landing` không có giá đỡ vô hình. X500 xuất phát trên pad màu xanh
tại `x=-1 m`; marker `DICT_5X5_50`, ID 0, cạnh 160 mm nằm trên tấm đích tại
`x=+1 m`. UAV phải được cất cánh và đưa từ pad đến vùng marker như ngoài thực
tế.

Vùng đích SITL có thêm kiện 8×8×5 cm gắn ID 1 cạnh 8 cm, lệch tâm ID 0
21,5 cm. PID bám ID 0 trước, chuyển sang ID 1 khi range ID 0 ≤0,8 m và
thấy ID 1 trong 3 ảnh mới liên tiếp. Theo dõi
`landing_status.active_target_id`; thiếu ID 1 thì PID dừng và timeout/abort.
Recorder ghi cả hai topic pose.

## 2. Khởi động sáu terminal

### Terminal 1 — Gazebo free-flight

```bash
cd ~/ros2_ws
./uavcup sim-landing-gazebo
```

### Terminal 2 — Micro XRCE-DDS Agent

```bash
cd ~/ros2_ws
./uavcup sim-landing-agent
```

### Terminal 3 — PX4 SITL

Chỉ chạy sau khi world Gazebo đã xuất hiện:

```bash
cd ~/ros2_ws
./uavcup sim-landing-px4
```

### Terminal 4 — QGroundControl

```bash
cd ~/ros2_ws
./uavcup sim-qgc
```

Chờ QGC báo `Ready To Fly`. QGC là đường duy nhất trong quy trình này dùng để
arm, takeoff và điều khiển tiếp cận marker.
Chọn đúng X500 SITL trong QGC. ROS của bài thử dùng domain 42 và XRCE UDP 8890.

### Terminal 5 — pipeline ROS 2 đầy đủ

```bash
cd ~/ros2_ws
./uavcup sim-landing-stack
```

Launch này chạy camera bridge, detector, landing PID và PX4 adapter. Hai node
điều khiển phải báo `disabled`/`IDLE`; chưa có setpoint nào được phát khi
adapter còn disabled.

Để xem trực tiếp camera hướng xuống khi stack đang chạy, mở terminal riêng:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run rqt_image_view rqt_image_view
```

Chọn `/camera/down/image_raw` trong cửa sổ Image View. Có thể mở hoặc đóng
cửa sổ này trong lúc mô phỏng. Dùng ảnh gốc khi thử hạ cánh để tránh tải xử lý
của ảnh debug có vẽ khung ArUco.

### Terminal 6 — rosbag minh chứng

```bash
cd ~/ros2_ws
./uavcup sim-landing-record
```

Rosbag được lưu dưới `artifacts/gazebo_aruco_landing/`. Dừng bằng `Ctrl+C` sau
khi hạ cánh để metadata được đóng đúng cách.

Để điều tra mất marker, ghi thêm ảnh camera (file có thể rất lớn):

```bash
UAV_RECORD_IMAGES=1 ./uavcup sim-landing-record
```

Kiểm tra dung lượng đĩa trước khi ghi. Cả hai chế độ đều ghi đồng hồ mô phỏng
`/uav/sim/clock`; chỉ chạy một recorder cho mỗi lần thử.

## 3. Kiểm tra trước khi cất cánh

Trong một terminal thao tác riêng:

```bash
cd ~/ros2_ws
./uavcup sim-landing-check startup
```

Chỉ tiếp tục khi local XY/Z, attitude, preflight và failsafe đều PASS. Ở bước
này UAV vẫn disarmed và marker chưa cần xuất hiện.

## 4. Arm, takeoff và đưa UAV đến marker bằng QGC

Trên QGC:

1. Arm thủ công.
2. Chọn Takeoff. Nếu thanh độ cao của QGC bắt đầu ở 2 m, cất cánh ở mức đó rồi
   điều chỉnh độ cao khi đã giữ vị trí.
3. Dùng joystick hoặc [virtual joystick của QGC](https://docs.qgroundcontrol.com/Stable_V5.0/en/qgc-user-guide/settings_view/virtual_joystick.html)
   và nhìn Gazebo để bay từ pad xanh đến phía trên marker. Hai vị trí chỉ cách
   nhau 2 m nên khó căn chính xác bằng bản đồ vệ tinh.
4. Giữ UAV trong Hold/POSCTL ở độ cao khoảng `0,8–1,2 m`.

Khi UAV đã gần marker, chạy:

```bash
./uavcup sim-landing-check takeover
```

Tất cả mục phải PASS, đặc biệt:

- `vehicle armed`;
- `vehicle airborne`;
- `ArUco target visible`;
- `ArUco target is ID 0`.

Nếu marker chưa visible, tiếp tục chỉnh UAV bằng QGC; không enable adapter.
Mục `ArUco capture fresh` cũng phải PASS. Readiness so timestamp chụp với
đồng hồ Gazebo và yêu cầu đồng hồ tiếp tục tiến. Nếu reset world, khởi động
lại stack mô phỏng trước khi thử tiếp.

## 5. Chuyển quyền điều khiển theo từng gate

### Gate 1 — enable adapter, vẫn giữ mode hiện tại

```bash
./uavcup sim-adapter-enable
```

Response phải `success=True` và target altitude phải xấp xỉ độ cao hiện tại.
Chờ ít nhất 2 giây để PX4 nhận heartbeat/setpoint zero. QGC lúc này vẫn ở
Hold/POSCTL.

### Gate 2 — request Offboard

```bash
./uavcup sim-request-offboard
```

Kiểm tra log adapter có ACK `ACCEPTED`, QGC hiển thị `Offboard`, rồi chạy:

```bash
./uavcup sim-landing-check offboard
```

Không tiếp tục nếu `PX4 nav_state is OFFBOARD` chưa PASS.

### Gate 3 — enable PID, nhưng chưa bắt đầu landing

```bash
./uavcup sim-pid-enable
```

Response phải ghi `waiting for explicit start_landing`. Landing status vẫn là
`enabled=true`, `state=idle`; enable đơn lẻ không được tạo chuyển động.

### Gate 4 — bắt đầu landing

```bash
./uavcup sim-landing-start
```

State mong đợi:

```text
SEARCH -> LOCK -> VISUAL_APPROACH -> VISUAL_FINAL_DESCENT -> PX4_LAND -> COMPLETE
```

Lệnh tổng hợp:

```bash
./uavcup sim-landing-check takeover
./uavcup sim-adapter-enable
./uavcup sim-request-offboard
./uavcup sim-pid-enable
./uavcup sim-landing-start
```

Sau đó disable:

```bash
./uavcup sim-pid-disable
./uavcup sim-adapter-disable
```

Ở `VISUAL_APPROACH`, PID tiếp tục dùng ID 1 để căn XY/yaw và giảm cao đến
camera range ≤0,40 m (xấp xỉ 25 cm độ hở cơ cấu gắp theo mô hình hiện tại).
Sau 5 pose đủ căn chỉnh, controller latch XY/yaw rồi tiếp tục hạ Z ở 5 cm/s;
bridge giữ X/Y/yaw đã latch. Khi PX4 báo `ground_contact` hoặc bằng chứng
tiếp xúc SITL được xác nhận, controller mới yêu cầu PX4 Land. ID 1 cũ quá 0,35 s thì PID giữ lệnh zero trước latch; quá
2 s thì abort. Khi PX4 xác nhận `landed`, bridge mới chấp nhận yêu cầu disarm.
Tiếp tục theo dõi `landing_status.px4_nav_state`, `ground_contact`, `landed`
và QGC. Trong `visual_final_descent`, theo dõi thêm:

- `touchdown_reason`: thường đi qua `too_early` → `descending` →
  `contact_candidate` → `contact_confirmed`. `insufficient_descent` nghĩa là
  UAV chưa hạ đủ sau latch; `marker_shows_clearance` nghĩa là ID 1 còn thấy độ
  hở >8 cm; `vertical_motion`/`horizontal_motion`/`invalid_sample`/
  `sample_gap` nghĩa là dữ liệu PX4 chưa đủ tin cậy.
- `land_request_reason`: `PX4 ground_contact` hoặc
  `SITL stalled-descent touchdown evidence`.
- Kỳ vọng từ phân tích ULog: xác nhận khoảng 2,5–5 s sau tiếp xúc vật lý, vì
  EKF vẫn báo hạ thêm vài cm ngay sau va chạm. Đừng chọn Land thủ công chỉ vì
  đã thấy chạm trong Gazebo; chờ tối đa 30 s. Nếu hết 30 s mà không có bằng
  chứng, PID abort và giữ X/Y/yaw latch; lúc đó UAV đã ở đất, chọn Land trong
  QGC (không dùng POSCTL, xem mục 6).

Theo dõi trực tiếp trong terminal đã source ROS và workspace:

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic echo /uav/aruco/landing_status
```

hoặc:

```bash
ros2 topic echo /fmu/out/vehicle_status_v1
```

## 6. Abort và trả quyền điều khiển

Khi UAV **còn ở trên không** và cần dừng PID, thực hiện từng lệnh theo thứ tự:

```bash
./uavcup sim-landing-abort
./uavcup sim-request-posctl
```

`abort` đưa `cmd_vel` về 0. `request_posctl` gửi yêu cầu chuyển mode. Nếu
PX4 từ chối, dùng QGC chọn Hold hoặc chế độ điều khiển phù hợp. Xác nhận QGC
đã rời Offboard rồi mới dừng controller và heartbeat bằng hai lệnh dưới đây.
Nếu PX4 đã vào AUTO_LAND, `abort` chỉ dừng PID; nó không hủy AUTO_LAND.

```bash
./uavcup sim-pid-disable
./uavcup sim-adapter-disable
```

Nếu UAV **đã chạm đất**, trước tiên kiểm tra QGC và
`/fmu/out/vehicle_land_detected`. Chỉ coi lượt hạ cánh hoàn tất khi
`landed=true` và UAV `disarmed`. Đừng chạy chuỗi abort → POSCTL để kết thúc
lượt bay khi PX4 vẫn `landed=false`: POSCTL có thể giữ độ cao ước lượng sai và
nhấc UAV lên khỏi đích. Trong SITL, nếu UAV nhìn như đã chạm đất nhưng PX4
vẫn không xác nhận landed, giữ nguyên AUTO_LAND và xử lý thủ công qua QGC;
không coi đó là một lượt tự hạ cánh thành công. Xem bằng chứng ULog trong
`specs/005-gazebo-aruco-landing-e2e/verification.md`.

### Mục cần kiểm tra trong lượt SITL kế tiếp

1. `landing_state` có `visual_final_descent` rồi `px4_land` mà không có thao
   tác QGC nào.
2. `land_request_reason=SITL stalled-descent touchdown evidence` (hoặc
   `PX4 ground_contact`), log bridge có `PX4 Land mode requested`, ACK
   `ACCEPTED`, `nav_state=18`.
3. Gazebo ground-truth trong ULog đã đứng yên trên đích **trước** lúc yêu cầu
   Land (không có Land khi còn bay).
4. PX4 `ground_contact` → `maybe_landed` → `landed=true`, sau đó PID mới gọi
   `request_disarm` và PX4 disarmed.

## 7. Kết thúc

1. Xác nhận `landed=true` và UAV disarmed trong QGC.
2. Dừng rosbag bằng `Ctrl+C`.
3. Dừng Terminal 5, 3, 2, 1 bằng `Ctrl+C`.
4. Đóng QGC.

## 8. Vẽ đồ thị sau mỗi lượt bay

Sau khi đã dừng recorder bằng `Ctrl+C`, xác định rosbag và ULog mới nhất:

```bash
cd ~/ros2_ws
find artifacts/gazebo_aruco_landing -maxdepth 1 -type d -name 'landing_*' \
  -printf '%T@ %p\n' | sort -n | tail -1
find ~/Documents/px4-myself/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log \
  -name '*.ulg' -printf '%T@ %p\n' | sort -n | tail -1
```

Đặt đúng đường dẫn của hai file vừa tìm được vào các biến dưới đây. ULog phải
là của cùng lượt bay với rosbag; nếu có nhiều lượt gần nhau, đối chiếu thời
gian tạo file và thời gian bay trong QGC:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42

BAG=artifacts/gazebo_aruco_landing/landing_YYYYMMDD_HHMMSS
ULOG=~/Documents/px4-myself/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log/YYYY-MM-DD/HH_MM_SS.ulg
OUT=artifacts/gazebo_aruco_landing/flight_YYYYMMDD_HHMMSS

PYTHONNOUSERSITE=1 python3 tools/plot_two_marker_landing.py \
  --bag "$BAG" \
  --ulog "$ULOG" \
  --output-prefix "$OUT"
```

Lệnh trên tạo bốn file:

```text
${OUT}_trajectory_3d.png          # quỹ đạo 3D tĩnh
${OUT}_trajectory_3d.html         # quỹ đạo 3D tương tác, xoay/zoom được
${OUT}_marker_tracking_error.png  # sai số X, Y, yaw và độ lệch ngang
${OUT}_range_altitude.png         # khoảng cách camera–marker và độ cao PX4 theo thời gian
```

Biểu đồ thứ tư lấy range ID0/ID1 từ rosbag, độ cao ước lượng `-z` và
setpoint Z của PX4 từ ULog. Vạch dọc cam là lúc chuyển ID1; vạch tím là lúc
latch hoặc kết thúc visual tracking. Đồng hồ rosbag và ULog được ghép theo
hai lần đổi mode Offboard/Land nên thời điểm ghép là xấp xỉ. Đường range chỉ
có điểm khi detector xuất pose; khoảng trống không có nghĩa range bằng 0.
Khi vẽ lượt bay cũ, thêm `--latch-range-m 0.30` (lượt trước 22:30 ngày 2026-12-06) hoặc `0.25` (cũ hơn) vào
lệnh trên để đường ngang trên biểu đồ phản ánh đúng cấu hình lượt đó.

Terminal sẽ in thêm RMSE sai số ID0/ID1, sai số cuối trước khi bàn giao Land,
thời điểm chuyển ID1 và thời điểm tiếp xúc đầu tiên. Nếu lượt bay dùng profile
SITL hiện tại (ID1 hạ bằng PID đến ground contact), script tự nhận state
`visual_final_descent`; các rosbag cũ có pha `blind_final_descent` hoặc
chuyển thẳng sang `px4_land` cũng được hỗ trợ.

SITL pass không phải là phê duyệt bay thật. Trước hardware flight vẫn phải
thực hiện bench test tháo cánh, kiểm tra nguồn, UART, local position, failsafe
và từng gate service trên UAV thật.
