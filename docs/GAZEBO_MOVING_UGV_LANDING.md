# Hạ cánh trên UGV di động (Gazebo SITL)

Drone bám một UGV đang chạy (0,5–1,5 m/s, đi thẳng hoặc rẽ góc), ước lượng vận
tốc mục tiêu bằng Kalman Filter, dự đoán khi mất marker và hạ xuống sàn xe.

**Chỉ dành cho mô phỏng.** Profile này bật force disarm và camera/marker lý
tưởng. Không dùng cho drone thật.

| Thành phần | Nội dung |
|---|---|
| UGV mô phỏng | sàn 1,2 × 1,0 m, cao 0,30 m, chạy thẳng hoặc vòng có góc bán kính 4 m |
| Marker | ID 0 cạnh 25 cm, ID 1 cạnh 8 cm trên kiện cao 5 cm, lệch 21,5 cm |
| Bộ lọc | `none` (không lọc), `cv` (KF vận tốc không đổi), `ctrv` (EKF vận tốc + tốc độ rẽ) |
| Trạng thái bám | `search → tracking → coasting → reacquire` |
| Pha hạ | `approach → commit → touchdown → landed` |

## Cách 1: chạy tự động (lấy số liệu cho báo cáo)

Không cần QGroundControl. Script tự đóng vai người vận hành **trong SITL**: arm,
takeoff, bật adapter, xin Offboard, cho UGV chạy và ra lệnh hạ. Vì vậy phải
truyền cờ `--sim-auto-arm`. Đóng mọi Gazebo/PX4 đang chạy trước khi bắt đầu.

```bash
cd ~/ros2_ws
./uavcup setup
```

Một chuyến thử (khoảng 1 phút):

```bash
./uavcup sim-moving-experiments --sim-auto-arm --scenarios turn10 --filters ctrv --trials 1 --redo --output artifacts/moving_platform/thu
```

Toàn bộ ma trận 7 kịch bản × 3 bộ lọc × 5 lần (khoảng 2–2,5 giờ). Chạy lại lệnh
này sẽ bỏ qua các chuyến đã có `result.json`; thêm `--redo` để bay lại:

```bash
./uavcup sim-moving-experiments --sim-auto-arm
```

Tổng hợp bảng, biểu đồ và ghép video:

```bash
./uavcup sim-moving-report --clips
```

| Kịch bản | Ý nghĩa |
|---|---|
| `static` | UGV đứng yên |
| `line05` `line10` `line15` | đi thẳng 0,5 / 1,0 / 1,5 m/s |
| `turn05` `turn10` `turn15` | đường vòng có góc rẽ, 0,5 / 1,0 / 1,5 m/s |

Đầu ra:

- `artifacts/moving_platform/runs/<kịch bản>_<bộ lọc>_<lần>/`: `result.json`,
  `timeseries.csv`, `measurements.csv`, `events.csv`, log; lần đầu của mỗi tổ
  hợp có thêm `chase.mp4`, `onboard.mp4` và ảnh PNG.
- `artifacts/moving_platform/clips/`: video ghép góc nhìn ngoài + camera drone.
- `docs/results/006_moving_platform/`: `summary.md`, `summary.csv`,
  `trials.csv`, biểu đồ `fig*.png`, ảnh đại diện.

`artifacts/` không được Git theo dõi; hãy tự sao lưu video nếu cần giữ.

Script chạy cô lập (ROS domain 57, Gazebo partition riêng, XRCE UDP 8891),
không tắt tiến trình do người khác khởi động.

## Cách 2: chạy tay với QGroundControl (quay video, trình diễn)

Mỗi lệnh ở một terminal, đều trong `~/ros2_ws`.

```bash
./uavcup sim-moving-gazebo
```

```bash
./uavcup sim-landing-agent
```

```bash
./uavcup sim-moving-px4
```

```bash
./uavcup sim-qgc
```

Trong QGC: Vehicle Setup → Parameters, tìm `MPC_XY_VEL_P_ACC` và đặt `3.0`
(mặc định 1,8 khiến drone trễ khi xe rẽ). Chọn bộ lọc (`none`, `cv`, `ctrv`),
tốc độ và đường chạy (`straight` hoặc `loop`) khi khởi động stack, ở terminal
thứ năm:

```bash
UAV_FILTER=ctrv UAV_UGV_SPEED=1.0 UAV_UGV_PATH=loop ./uavcup sim-moving-stack
```

Drone xuất phát ở (-1, 0) còn UGV ở (1, 0), tức UGV cách 2 m về phía đông.
Sau đó thao tác theo thứ tự, mỗi bước kiểm tra xong mới làm bước tiếp:

1. QGC: đợi "Ready To Fly", bấm Takeoff, đặt độ cao 2,5 m rồi trượt xác nhận.
   Drone tự dừng ở Hold. Đưa drone bay về phía đông khoảng 1–2 m cho tới khi
   marker nằm trong ảnh camera (chế độ Position với virtual joystick, hoặc
   "Go to location"). Kiểm tra có phát hiện marker:

   ```bash
   ros2 topic echo /uav/aruco/status
   ```

   Để drone ở Hold, đừng đổi sang mode khác trước khi vào Offboard.
2. Bật adapter:

   ```bash
   ./uavcup sim-adapter-enable
   ```

3. Xin Offboard:

   ```bash
   ./uavcup sim-request-offboard
   ```

4. Bật bộ bám rồi bắt đầu bám, sau đó đợi trạng thái chuyển thành `tracking`
   (xem lệnh theo dõi bên dưới):

   ```bash
   ./uavcup sim-follow-enable
   ```

   ```bash
   ./uavcup sim-follow-start
   ```

5. Cho UGV chạy, rồi đợi `tracking` trở lại:

   ```bash
   ./uavcup sim-ugv-start
   ```

6. Ra lệnh hạ. Từ đây không cần thao tác gì trong QGC: drone tự hạ, chạm sàn và
   disarm (force disarm chỉ có trong profile mô phỏng này):

   ```bash
   ./uavcup sim-follow-land
   ```

7. Sau khi hạ xong, dừng UGV và tắt bộ bám:

   ```bash
   ./uavcup sim-ugv-stop
   ```

   ```bash
   ./uavcup sim-follow-disable
   ```

Muốn bay lại: tắt Gazebo, PX4, Agent và stack rồi chạy lại từ đầu, vì UGV không
tự về điểm xuất phát.

Dừng khẩn: `./uavcup sim-follow-abort` (drone giữ vị trí trong Offboard), rồi
trong QGC chọn mode Hold hoặc Position để lấy lại quyền điều khiển. Dừng UGV:
`./uavcup sim-ugv-stop`.

Theo dõi trạng thái (terminal đã `source install/setup.bash` và
`export ROS_DOMAIN_ID=42`). Trạng thái bám là `search`, `tracking`, `coasting`
hoặc `reacquire`:

```bash
ros2 topic echo /uav/aruco/follow_state
```

Chi tiết sai số, bộ lọc và pha hạ:

```bash
ros2 topic echo /uav/aruco/follow_status
```

## Tham số chính

`src/px4_uavcup_control/config/follow.yaml`; giới hạn tốc độ của adapter cho SITL
nằm trong `sim_aruco_moving.launch.py`.

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `kp`, `ki`, `kd` | 1,5 / 0,1 / 0,3 | PID vị trí tương đối, cộng feed-forward vận tốc mục tiêu |
| `feedforward_lead_s` | 0,3 | bù trễ vòng vận tốc PX4 (chỉ có tác dụng với `ctrv`) |
| `max_coast_s` | 1,5 | mất marker lâu hơn thì leo lên tìm lại |
| `reacquire_dead_reckon_s` | 3,0 | tiếp tục bay theo dự đoán khi tìm lại |
| `landing_commit_height_m` | 0,6 | độ cao (so với mặt kiện) bắt đầu rơi dứt điểm |
| `landing_commit_radius_m` | 0,10 | sai số ngang tối đa để commit |

## Sự cố thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `another simulation is running` | tắt Gazebo/PX4/Agent cổng 8891 đang chạy |
| `timeout waiting for simulation topics` | xem `agent.log`, `stack.log` trong thư mục chuyến |
| `timeout waiting for PX4 preflight checks` | xem `px4.log` |
| `target lost while following` | bộ lọc không giữ được mục tiêu (hay gặp với `none`) |
| `not landed within 45 s` | không đạt điều kiện commit; kết quả hợp lệ, được tính là thất bại |
| Lỗi NumPy 2.x khi import | dùng lệnh `./uavcup ...`, đã đặt `PYTHONNOUSERSITE=1` |

Đặc tả và bằng chứng: `specs/006-moving-platform-landing/`.
