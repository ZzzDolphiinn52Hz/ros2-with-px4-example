# Kết quả hạ cánh trên UGV di động (chỉ mô phỏng SITL)

Sai số tính theo ground truth của Gazebo. "Thành công" = drone nằm trên sàn xe và đã disarm. Số liệu chạm sàn chỉ tính các lần thành công (trung bình ± độ lệch chuẩn). Trong hình 2 và 3, vạch ngang là trung vị, nên có thể khác số trung bình trong bảng.

| Kịch bản | Bộ lọc | Thành công | RMSE bám (cm, trung vị) | Lệch khi chạm (cm) | Vận tốc tương đối (cm/s) | Thời gian hạ (s) |
|---|---|---|---|---|---|---|
| Đứng yên | Không lọc | 5/5 | 1,7 | 0,7 ± 0,3 | 1,2 ± 0,4 | 8,1 ± 0,5 |
| Đứng yên | KF vận tốc không đổi | 5/5 | 1,8 | 1,2 ± 0,2 | 2,1 ± 0,5 | 7,7 ± 0,3 |
| Đứng yên | EKF rẽ (CTRV) | 5/5 | 1,6 | 1,9 ± 0,6 | 2,9 ± 1,4 | 8,0 ± 0,3 |
| Thẳng 0,5 m/s | Không lọc | 0/5 | 34,0 | – | – | – |
| Thẳng 0,5 m/s | KF vận tốc không đổi | 5/5 | 7,9 | 1,8 ± 0,8 | 2,6 ± 0,9 | 8,0 ± 0,4 |
| Thẳng 0,5 m/s | EKF rẽ (CTRV) | 5/5 | 8,6 | 2,5 ± 1,3 | 7,6 ± 3,7 | 8,2 ± 0,3 |
| Thẳng 1,0 m/s | Không lọc | 0/5 | 103,5 | – | – | – |
| Thẳng 1,0 m/s | KF vận tốc không đổi | 5/5 | 11,6 | 1,6 ± 1,1 | 2,3 ± 1,2 | 7,8 ± 0,2 |
| Thẳng 1,0 m/s | EKF rẽ (CTRV) | 5/5 | 12,6 | 2,6 ± 0,7 | 6,2 ± 4,5 | 9,1 ± 1,8 |
| Thẳng 1,5 m/s | Không lọc | 0/5 | 3113,3 | – | – | – |
| Thẳng 1,5 m/s | KF vận tốc không đổi | 5/5 | 14,6 | 6,0 ± 6,2 | 3,4 ± 3,0 | 8,3 ± 0,9 |
| Thẳng 1,5 m/s | EKF rẽ (CTRV) | 5/5 | 14,5 | 3,3 ± 1,1 | 8,6 ± 3,0 | 7,7 ± 0,1 |
| Rẽ 0,5 m/s | Không lọc | 0/5 | 33,8 | – | – | – |
| Rẽ 0,5 m/s | KF vận tốc không đổi | 5/5 | 8,3 | 3,5 ± 0,4 | 4,3 ± 1,7 | 8,0 ± 0,4 |
| Rẽ 0,5 m/s | EKF rẽ (CTRV) | 5/5 | 8,3 | 2,8 ± 1,5 | 3,7 ± 1,8 | 7,8 ± 0,3 |
| Rẽ 1,0 m/s | Không lọc | 0/5 | 110,9 | – | – | – |
| Rẽ 1,0 m/s | KF vận tốc không đổi | 2/5 | 14,8 | 17,1 ± 3,2 | 7,1 ± 3,8 | 7,3 ± 0,0 |
| Rẽ 1,0 m/s | EKF rẽ (CTRV) | 5/5 | 12,5 | 11,0 ± 9,5 | 5,8 ± 6,8 | 8,9 ± 1,3 |
| Rẽ 1,5 m/s | Không lọc | 0/5 | 854,5 | – | – | – |
| Rẽ 1,5 m/s | KF vận tốc không đổi | 0/5 | 23,6 | – | – | – |
| Rẽ 1,5 m/s | EKF rẽ (CTRV) | 5/5 | 20,0 | 5,8 ± 2,8 | 6,6 ± 2,3 | 10,7 ± 3,3 |

## Nguyên nhân thất bại

| Bộ lọc | Thông báo của script | Số lần |
|---|---|---|
| KF vận tốc không đổi | not landed within 45 s | 7 |
| KF vận tốc không đổi | vehicle is not on the deck after landing | 1 |
| Không lọc | not landed within 45 s | 25 |
| Không lọc | target lost while following | 5 |

## Dự đoán khi mất marker (phát lại offline)

Sai số vị trí trung vị (m) so với ground truth sau khi ngừng cấp phép đo cho bộ lọc.

| Trạng thái xe | Bộ lọc | 0,25 s | 0,5 s | 1 s | 1,5 s | 2 s | Số mẫu (ở 1 s) |
|---|---|---|---|---|---|---|---|
| Đi thẳng | Không lọc | 0,287 | 0,521 | 1,017 | 1,530 | 2,025 | 708 |
| Đi thẳng | KF vận tốc không đổi | 0,019 | 0,027 | 0,042 | 0,058 | 0,071 | 708 |
| Đi thẳng | EKF rẽ (CTRV) | 0,020 | 0,030 | 0,055 | 0,097 | 0,140 | 708 |
| Đang rẽ | Không lọc | – | 0,790 | 1,460 | 1,543 | 2,037 | 197 |
| Đang rẽ | KF vận tốc không đổi | – | 0,151 | 0,268 | 0,376 | 0,576 | 197 |
| Đang rẽ | EKF rẽ (CTRV) | – | 0,060 | 0,104 | 0,139 | 0,238 | 197 |
