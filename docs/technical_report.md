# Báo cáo kỹ thuật ROS2 Goofyah car

Cập nhật 15/12/2026. Xe tự chạy tới người đang giơ tay trong vùng 2–5 m trước hai camera cố định, dừng cách người 0.3 m, và tự xử lý va chạm với vật thấp hơn LiDAR. Phiên thử ngày 15/12: 4/4 lần tới đúng người, 0 lần Nav2 hủy goal, không va chạm.

## Tổng quan và kiến trúc

Hệ thống gồm bốn máy. Từ 14/12, **SLAM và Nav2 chạy trên laptop**, còn Pi trên xe chỉ chạy phần cứng.

| Máy | Vai trò | Lệnh bật |
| --- | --- | --- |
| pix (Pi 5 trên xe, 192.168.0.179, Wi-Fi) | RPLIDAR A2M8, ESP32 (2 động cơ có encoder), MPU9250, EKF, điều khiển bánh | `~/start_robot_hw.sh` |
| abc (Pi 5, camera trái, 192.168.0.147) | Camera IMX219, YOLO pose, đo khoảng cách stereo, khóa mục tiêu | `~/restart_left.sh` |
| cam1 (Pi 5, camera phải, 192.168.0.169) | Camera IMX219, YOLO pose | `~/restart_right.sh publish_annotated:=true` |
| Laptop Windows (192.168.0.115, Ethernet) | SLAM Toolbox, Nav2, RViz, `hand_goal.py`, time server, cửa sổ xem camera | `start_nav.ps1`, `follow_hand.bat`, `view_cameras.bat` |

Luồng dữ liệu:

1. cam1 gửi người phát hiện được (`/right/persons`) cho abc.
2. abc ghép cặp, tính khoảng cách, khóa người giơ tay và gửi `/hand_raise/target_point`.
3. Laptop: `hand_goal.py` biến vị trí người thành goal; Nav2 lập đường và gửi lệnh vận tốc.
4. pix nhận `/cmd_vel`, điều khiển bánh, và gửi ngược `/scan`, `/wheel_rpm`, `/imu/data_raw`, TF.

## Phần cứng, mạng và đồng bộ thời gian

- Tất cả máy chạy Ubuntu 24.04 + ROS 2 Jazzy (laptop: ROS 2 native trên Windows qua pixi/RoboStack), chung router AETA_212, Fast DDS multicast, `ROS_DOMAIN_ID` 0.
- Các Pi không có RTC. Laptop chạy `time_server.py` (UDP 7600); dịch vụ `laptop-timesync` trên pix chỉnh đồng hồ theo laptop. Đồng hồ abc và cam1 có thể lệch, nên khi build lại phải xóa `build/<gói>` và `install/<gói>` trước.
- Hai camera cách nhau khoảng 0.51 m. Khi bật SLAM, đuôi xe đặt ở giữa baseline và nhìn thẳng hướng camera; gốc map nằm trước điểm giữa baseline 0.25 m.

## Đế xe trên pix

`base_link` đặt ở trục bánh trước: mũi xe cách 0.045 m, đuôi cách 0.25 m, rộng 0.26 m. Bánh đường kính 0.068 m, encoder 1982 xung/vòng, tối đa 115 RPM.

- **ESP32:** nhận `V <RPM trái> <RPM phải>`, gửi `ODOM,t,L,R,dL,dR` ở 50 Hz.
- **`cmd_vel_to_rpm`:** đổi `/cmd_vel` thành RPM mục tiêu theo động học vi sai (khoảng cách hai bánh 0.226 m), điều khiển vòng kín: lệnh = mục tiêu + PI (kp 0.8, ki 6.0), lệnh tối thiểu 12 RPM khi chạy, dừng xe nếu không có lệnh trong 0.35 s. `/wheel_rpm` cho [mục tiêu, đo được, lệnh] mỗi bánh.
- **`wheel_odometry`:** khoảng cách hai bánh **0.2297 m** (đo bằng IMU).
- **IMU (MPU9250):** 100 Hz, con quay ±250°/s, gia tốc ±2 g.
- **EKF (robot_localization):** 30 Hz, 2D. **Tốc độ tiến lấy từ encoder, tốc độ quay chỉ lấy từ con quay IMU.** Phát TF `odom → base_link`.
- **LiDAR:** 360°, 720 tia, tầm 0.05–12 m, mặt quét cao 0.104 m. `scan_body_filter.py` bỏ các điểm nằm trong thân xe; đo thực tế thân xe không che tia nào. Vật thấp hơn khoảng 10 cm không được nhìn thấy.

## SLAM và Nav2 trên laptop

- **SLAM Toolbox (async):** map 5 cm/ô, ghép scan mỗi 0.1 m / 0.17 rad / 0.2 s. Phát TF `map → odom`. Map SLAM chỉ dùng để định vị và hiển thị.
- **Planner NavFn:** Dijkstra trên global costmap, cho phép đi qua vùng chưa biết.
- **Controller RPP:** 0.15 m/s, xoay tại chỗ **0.5 rad/s** khi lệch hướng quá 45°, giảm tốc ở đoạn cong, kiểm tra va chạm trên local costmap.
- **`transform_tolerance` 2.0 s** cho controller, hai costmap và behavior_server: TF đi qua Wi-Fi có thể trễ tới khoảng 2 s.
- **Global costmap** (24 × 24 m, cố định): `lidar_layer` (LiDAR 8 m, có xóa) + `bump_layer` (vật cản phát hiện qua va chạm, không bao giờ tự xóa) + vùng đệm 0.3 m. Không dùng map SLAM.
- **Local costmap** (4 × 4 m, trượt): `voxel_layer` (LiDAR) + `bump_layer` + vùng đệm 0.3 m.

## Thị giác và đo khoảng cách stereo

- **Camera:** IMX219, chế độ cảm biến 1640 × 1232, cắt vùng vuông `ScalerCrop` [574, 166, 2132, 2132], ra 640 × 640, góc nhìn khoảng 45°, 6–7 khung hình/giây sau YOLO.
- **YOLO11n-pose (NCNN, CPU):** ngưỡng người 0.4, điểm khớp 0.5. **Giơ tay** khi cổ tay cao hơn vai cùng bên quá 0.3 × chiều dài thân.
- **Calibration** (13/12): bàn cờ 8 × 5 góc trong, ô 4.2 cm, 20 cặp; RMS stereo 0.103 px, fx 781 px, baseline 51.3 cm. Chấp nhận khi fx 750–790 px và |k1|, |k2| < 0.5.
- **Tính khoảng cách:** rectify điểm khớp, ghép một–một người trái/phải giữ thứ tự, disparity d = trung vị (x_trái − x_phải), Z = f·B/d, lọc trung vị 7 lần đo. Sai số khoảng 0.9 cm/px ở 2 m và 6 cm/px ở 5 m.
- **Khóa mục tiêu:** giơ tay ≥ 3 khung thì là ứng viên; giữ 1 s thì khóa (bỏ qua mất nhận diện ≤ 0.2 s); gửi vị trí trong 1.5 s rồi nhả, không bám theo người.

## hand_goal: từ vị trí người tới goal

1. **Nhận vị trí người**, bù sai số (nếu đã có ≥ 3 mẫu), đổi sang map (x − 0.25 m).
2. **Lọc:** 5 điểm trong 3 s, chênh ≤ 0.25 m; bỏ qua khi đang chạy goal hoặc cùng người (< 0.4 m).
3. **Goal** trên đường xe → người, cách người 0.295 m, quay vào người. Nếu chỗ đứng bị chặn trên costmap, chọn vị trí khác quanh người (mỗi 30°), trống, gần xe nhất.
4. **Đường thẳng trống** khi: (a) cung quay tại chỗ của đuôi xe (bán kính khoảng 0.28 m) không chạm ô vật cản, và (b) đường của trung điểm mũi xe có chi phí costmap < 58 (khoảng 0.18 m tới vật cản). Trống thì gửi `follow_path` (đi thẳng); bị chặn hoặc controller hủy thì gửi `navigate_to_pose` (đi vòng) với cùng goal.
5. **Nav2 hủy goal:** gửi lại **đúng chỗ đó** sau 1 s, tối đa 3 lần, rồi mới đổi sang phía khác.
6. **Dừng sớm** khi mũi xe cách người ≤ 0.3 m (kiểm tra 10 lần/giây qua TF).

## Phát hiện và xử lý va chạm

| Cách | Điều kiện | Bắt được |
| --- | --- | --- |
| Encoder (`/wheel_rpm`) | Sau 1.5 s chạy: tốc độ đo < 50% lệnh (lệnh ≥ 10 RPM, lấy nhỏ nhất trong 0.4 s) suốt 0.3 s | Xe kẹt cứng, bánh không quay |
| IMU (`/imu/data_raw`) | Cú giật √((ax−nền)² + (az−nền)²) > **4.5 m/s²** | Va đập, kể cả khi bánh trước trượt trên vật trơn |

Khi va chạm: hủy goal, đánh dấu một dải 30 × 5 cm trước mũi xe trên `/bump_obstacles`, lùi 0.25 m, chọn lại chỗ đứng nếu bị chặn, rồi lập đường lại (tối đa 3 lần va chạm cho mỗi người). Xóa vật cản đã đánh dấu bằng `clear_bumps.bat` (gửi tin vật cản rỗng, rồi xóa hai costmap).

## Sau khi dừng: tìm người, căn chỉnh và tự bù sai số

1. **Tìm người trên tia camera:** điểm LiDAR (khung map) cách tia ≤ 0.2 m, lệch dọc tia ≤ 0.3 m, nằm trước mũi xe. Không tìm thấy thì chỉ xoay về vị trí camera, không tiến và không ghi mẫu.
2. **Xoay tại chỗ** vào người tới khi lệch ≤ 5°.
3. **Tiến hoặc lùi** (≤ 0.08 m/s) tới khi vật gần nhất phía trước cách đúng 0.3 m (chỉ khi vật trong 0.6 m).
4. **Ghi mẫu sai số** khi: xe nhìn người lệch ≤ 45° so với tia camera (tới từ phía camera), điểm LiDAR trước mũi xe cách cụm người ≤ **20 cm**, và chênh camera–thực tế < 0.8 m.
5. **Bù:** 1/Z_bù = 1/Z_camera − c, c = trung vị 10 mẫu gần nhất, **chỉ áp dụng khi đã có ≥ 3 mẫu**. Mẫu xóa khi kết thúc mỗi phiên SLAM.

## Lịch sử thay đổi và lý do

| Ngày | Thay đổi | Lý do |
| --- | --- | --- |
| 11/12 | FOV 28° → 45° (ScalerCrop) | Góc nhìn hẹp, YOLO hay mất người giơ tay |
| 11/12 | Xoay vào người sau khi dừng | Điều kiện 0.3 m kích hoạt khi RPP đang xoay, xe dừng lệch khoảng 70° |
| 13/12 | Calibration lại, kiểm tra fx và hệ số méo | Lần calibration đầu hỏng (fx 1895, k2 −17.6) do bảng ít nghiêng |
| 13/12 | Tìm người chỉ trên tia camera, phía trước mũi xe | Cụm LiDAR gần nhất có lúc là chân bàn, xe bám nhầm vật cản |
| 13/12 | Chỉ ghi mẫu khi tới từ phía camera | Tới từ phía sau, LiDAR đo vào lưng, mẫu lệch 15–29 cm và đẩy hệ số bù quá cao |
| 13/12 | Phát hiện va chạm bằng encoder rồi IMU, `bump_layer` | LiDAR không thấy vật dưới 10 cm; bánh trước trượt trên chân bàn nên encoder không thấy |
| 13/12 | Chọn chỗ đứng khác quanh người | Goal nằm sau chân bàn, xe đâm lại đúng chỗ cũ |
| 13/12 | Kiểm tra đường thẳng: cung quay đuôi + đường mũi xe | Cách cũ đặt thân xe theo hướng mới, báo chặn sai ngay sau đuôi xe |
| 13/12 | Global costmap dùng `lidar_layer`, bỏ map SLAM | SLAM ghi người đứng yên thành tường, vết người chặn đường mãi |
| 14/12 | EKF lấy hướng chỉ từ IMU; hai bánh 0.2297 m; xoay 0.5 rad/s; SLAM ghép mỗi 0.2 rad | Bánh trượt khi xoay (encoder 330° cho vòng quay thật 176°), map bị xoay khoảng 45° |
| 14/12 | SLAM + Nav2 chuyển sang laptop | pix quá tải (load 5.3 trên 4 nhân), Nav2 hủy goal 12 lần một phiên |
| 14/12 | `clear_bumps.bat` | Không có cách xóa vật cản đánh dấu nhầm |
| 15/12 | `transform_tolerance` 0.5 → 2.0 s | TF map → odom trễ 1.3–2.2 s qua Wi-Fi, Nav2 hủy goal hàng loạt |
| 15/12 | Gửi lại đúng chỗ 3 lần khi Nav2 hủy | Lỗi tạm thời làm hệ thống thử hết 12 vị trí trong vài giây rồi bỏ cuộc |
| 15/12 | Ngưỡng khớp mẫu 10 → 20 cm | Hai chân đứng lệch làm mẫu hợp lệ bị loại (13–17 cm) |
| 15/12 | Chỉ bù khi có ≥ 3 mẫu | Một mẫu ở 2 m làm bù sai 25–31 cm ở 5 m |

## Vận hành

1. Đặt xe ở baseline và **bật phiên ngay** (hướng xe trôi khoảng 0.3°/phút khi đứng yên). Nếu để lâu: khởi động lại phần cứng pix rồi mới bật SLAM.
2. Camera: abc `~/restart_left.sh`, cam1 `~/restart_right.sh publish_annotated:=true` (không tự bật sau khi Pi khởi động lại).
3. pix: `~/start_robot_hw.sh`.
4. Laptop: `start_nav.ps1` (SLAM + Nav2 + RViz + time server), `follow_hand.bat`, `view_cameras.bat`; tùy chọn `record_motion.py`.
5. Dừng: laptop `stop_nav.ps1`, pix `~/stop_robot.sh`, xóa `laptop/config/range_correction.json`.

## Giới hạn còn mở

- Phụ thuộc Wi-Fi: Wi-Fi mất lâu hơn 0.35 s thì xe tự dừng; TF trễ quá 2 s thì Nav2 vẫn hủy goal.
- Thử lại khi Nav2 hủy, ngưỡng mẫu 20 cm và bù từ 3 mẫu mới kiểm tra bằng dữ liệu giả.
- Ở gần 5 m camera có 3 lần lệch 27–38 cm, chưa rõ do camera hay người lùi lại.
- Ngưỡng IMU 4.5 bắt cả vật nhỏ như mảnh nhựa trên sàn.
- Vị trí xe có thể trôi sau va chạm mạnh (bánh trượt); chưa có bước sửa lại vị trí.
- `collision_monitor` có thể không đọc LiDAR (`min_height` 0.15 > 0.104 m).
