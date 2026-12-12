# Quy trình bench và bay thử ArUco landing trên Raspberry Pi

Profile Pi dùng cùng logic với SITL (5/5 lượt SITL thành công ngày
2026-12-06): target hai marker (ID 0 160 mm, ID 1 80 mm), chuyển sang ID 1 ở
0,8 m, chốt XY/yaw ở 0,40 m khoảng cách camera, hạ Z bằng PID tới khi chạm
đất, gửi PX4 Land, rồi disarm khi PX4 báo `landed=true`.

Các lượt SITL đó dùng ID 0 cạnh 250 mm. ID 0 đã đổi thành 160 mm ngày
2026-12-12 và SITL **chưa chạy lại** với cỡ mới.

**Đây chưa phải phê duyệt bay.** Unit test và SITL đạt không chứng minh phần
cứng an toàn. Mọi bước dưới đây do người vận hành tự chạy. Người cầm RC luôn
sẵn sàng chuyển sang Position/Stabilized và kill switch.

## 0. Điều kiện trước khi bắt đầu

- Pi ở đúng commit của nhánh đã push (`./uavcup context` trên Pi và máy dev
  cùng commit, cùng `src/px4_msgs`).
- Target in đúng: ID 0 cạnh đen ngoài 160 mm, ID 1 cạnh 80 mm,
  `DICT_5X5_50`, phẳng, không bóng loá. File in (vector, mẫu trùng texture
  SITL), trong `src/px4_uavcup_perception/calibration/aruco_5x5_50/`:
  - `landing_target_id0_160mm_A4.pdf` — in A4;
  - `landing_target_id1_80mm_A4.pdf` — in A4.

  In ở **100 % / Actual size** (tắt "Fit to page"), đo thước thang 100 mm
  và cạnh đen ngoài (160 mm, 80 mm; sai ≤ 1 mm). Bố trí như SITL: dán ID 0
  lên tấm nền trắng mờ ≥ 330 × 330 mm; dán ID 1 lên mặt trên hộp
  80 × 80 × 50 mm, đặt bên phải ID 0 (khi chữ TOP hướng lên), tâm ID 1 cách
  tâm ID 0 215 mm (khe hở mép ≈ 95 mm). Hai marker **cùng hướng TOP**; nếu
  lệch hướng, yaw sẽ nhảy lúc chuyển sang ID 1. Tạo lại bằng
  `tools/make_landing_target_pdf.py --output-dir <thư mục>`.
- Đo lại khoảng cách camera → điểm tiếp xúc của gripper. Cấu hình hiện tại
  `camera_to_gripper_vertical_m: 0.15` và camera ở tâm ngang
  (`camera_position_body_flu_m: [0, 0, 0]`). Nếu khác, sửa `landing.yaml`
  trước khi bay.
- Pin đầy, RC đã bind, kill switch hoạt động, khu vực bay trống.

## 1. Bench, THÁO CÁNH QUẠT

Mỗi lệnh chạy trong một terminal SSH riêng trên Pi (`ssh raspi`, `cd ~/ros2_ws`).

```bash
./uavcup agent
```

```bash
./uavcup aruco-camera
```

```bash
./uavcup aruco-vehicle
```

```bash
./uavcup pi-status
```

Kỳ vọng: `/uav/aruco/status` ≈ 15 Hz, `vehicle_local_position` ≈ 95 Hz,
`vehicle_status_v1` ≈ 1–2 Hz, `vehicle_land_detected` ≈ 1 Hz. Log
`cmd_vel_to_px4` phải là `enabled=False` với `altitude=` một số (không phải
`unknown`).

Lưu ý: FC hiện publish local position **không có hậu tố `_v1`**
(`/fmu/out/vehicle_local_position`); launch Pi đã trỏ đúng topic này.

### 1.1 Camera và marker (cầm target dưới camera)

1. Cầm target cách camera ~1,5 m: `target_pose` có dữ liệu, `z` ≈ khoảng
   cách thật (đo bằng thước, sai < 10 %).
2. Hạ xuống < 0,8 m: `secondary_pose` (ID 1) xuất hiện, `z` ≈ khoảng cách
   thật.
3. Kiểm tra chiều trục: dịch target về **mũi** UAV → `horizontal_error`
   theo hướng forward; xoay target → `yaw_error_rad` đổi dấu đúng như SITL.

### 1.2 Đường lệnh PX4 (vẫn tháo cánh, có thể disarm)

```bash
./uavcup pi-adapter-enable
./uavcup pi-request-offboard
```

PX4 phải trả ACK; QGC hiển thị Offboard nếu điều kiện cho phép (khi
disarmed, PX4 có thể từ chối Offboard — ghi lại kết quả). Sau đó:

```bash
./uavcup pi-request-posctl
./uavcup pi-adapter-disable
```

### 1.3 PID không tự chuyển động

```bash
./uavcup pi-pid-enable
```

Trạng thái phải là `enabled=true`, `state=idle`; không có `cmd_vel` khác 0.

```bash
./uavcup pi-landing-abort
./uavcup pi-pid-disable
```

## 2. Lượt bay thử đầu tiên (lắp cánh)

Bắt đầu ghi log trong một terminal riêng:

```bash
./uavcup pi-landing-record
```

1. Arm và cất cánh bằng RC/QGC ở Position mode; đưa UAV tới trên target,
   cao ~1,5–2 m, ID 0 trong khung hình.
2. Gate 1: `./uavcup pi-adapter-enable` (vẫn ở Position).
3. Gate 2: `./uavcup pi-request-offboard` hoặc gạt công tắc Offboard trên RC.
   Xác nhận UAV giữ vị trí ổn định ≥ 5 s.
4. Gate 3: `./uavcup pi-pid-enable` → `state=idle`.
5. Gate 4: `./uavcup pi-landing-start`.

Chuỗi trạng thái mong đợi:

```text
SEARCH -> LOCK -> VISUAL_APPROACH -> VISUAL_FINAL_DESCENT -> PX4_LAND -> COMPLETE
```

Dừng ghi log chỉ **sau** khi thấy `complete` và UAV disarmed.

## 3. Abort

Còn trên không:

```bash
./uavcup pi-landing-abort
./uavcup pi-request-posctl
```

Nếu không về Position ngay, **gạt RC sang Position**. Sau đó:

```bash
./uavcup pi-pid-disable
./uavcup pi-adapter-disable
```

Đã chạm đất: không chạy abort → POSCTL khi PX4 còn `landed=false`; để PX4
Land tự hoàn tất hoặc disarm bằng RC.

Abort ngay khi: UAV trôi ngang > 0,3 m so với target, dao động yaw, hạ
nhanh bất thường, mất marker lâu, hoặc bất kỳ nghi ngờ nào.

## 4. Rủi ro riêng của phần cứng

- **Phát hiện chạm đất bằng "hạ không tiến triển"** dựa trên ước lượng độ
  cao PX4. Trên máy thật nhiễu hơn SITL (baro, rung, hiệu ứng mặt đất) nên
  có thể xác nhận sớm hoặc muộn. Guard: marker veto khi gripper còn
  > 0,08 m, tối thiểu 0,03 m hạ đã đo, giới hạn tốc độ, cửa sổ 1,5 s và
  xác nhận liên tục 1,0 s. Không có bằng
  chứng sau 30 s → abort về giữ vị trí đã chốt.
- **Trước khi chốt**, adapter kẹp độ cao tối thiểu 0,20 m theo local Z của
  EKF; nếu gốc Z trôi, UAV có thể dừng cao hơn dự kiến.
- **Ngưỡng chốt 0,40 m** được chỉnh trong SITL; với camera 640×480 trên Pi,
  ID 1 cỡ 80 mm vẫn đủ lớn ở 0,4 m, cần xác nhận ở bước 1.1.
- PX4 SITL hay có accel timeout; trên FC thật cần xem log ULog sau mỗi lượt.

## 5. Ghi nhận

Sau mỗi lượt, ghi vào `specs/005-gazebo-aruco-landing-e2e/verification.md`:
commit, đường dẫn bag `artifacts/pi_aruco_landing/...`, ULog từ FC, chuỗi
trạng thái, lý do Land, thời gian `landed`, có can thiệp RC hay không. Bước
chưa chạy ghi `NOT RUN`.
