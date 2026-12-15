# ROS2-Goofyah-car

Xe tự hành vi sai (diff-drive) chạy ROS 2 Jazzy: tự lập bản đồ bằng SLAM, điều hướng bằng Nav2, và **tự chạy tới người đang giơ tay**. Người giơ tay được phát hiện bằng hai camera stereo đặt cố định.

## Hệ thống

| Máy | Vai trò | Thư mục |
|---|---|---|
| **pix**: Raspberry Pi 5 trên xe | Chỉ phần cứng: RPLIDAR, ESP32 (encoder và động cơ), MPU9250, EKF | [`robot_pi/`](robot_pi) |
| **abc**: Raspberry Pi 5, camera trái | Camera IMX219, YOLO pose (NCNN), đo khoảng cách stereo, calibration | [`camera_pi/`](camera_pi) |
| **cam1**: Raspberry Pi 5, camera phải | Camera IMX219, YOLO pose (NCNN) | [`camera_pi/`](camera_pi) |
| **Laptop Windows** | SLAM Toolbox, Nav2, RViz2, xem camera, `hand_goal.py` (người giơ tay → goal Nav2), cấp đồng hồ cho các Pi | [`laptop/`](laptop) |

Tất cả các máy dùng Ubuntu 24.04 + ROS 2 Jazzy, riêng laptop chạy ROS 2 native trên Windows qua pixi/RoboStack. Các máy nằm chung router 192.168.0.x và dùng Fast DDS multicast.

Từ 14/12/2026, SLAM và Nav2 chạy trên laptop thay vì trên pix, vì pix quá tải (load 5.3 trên 4 nhân) khiến Nav2 liên tục hủy goal. Chế độ cũ (`~/start_robot_full.sh` trên pix) vẫn dùng được.

### Luồng xử lý: người giơ tay → xe chạy tới

```
abc (cam trái) ─┐ /left/persons
                ├─► stereo_range (abc) ─► /hand_raise/target_point ─► hand_goal.py (laptop)
cam1 (cam phải) ┘ /right/persons                                        │
                                                                         ├─ đường thẳng trống: FollowPath (đi thẳng)
                                                                         ├─ bị chặn: NavigateToPose (đi vòng)
                                                                         ├─ va chạm (encoder/IMU): đánh dấu, lùi, lập lại
                                                                         └─ dừng 0.3 m → LiDAR tìm người trên tia camera
                                                                            → xoay vào người → tiến/lùi tới đúng 0.3 m
```

1. **Phát hiện** (`pose_detector`, chạy trên mỗi Pi camera): YOLO11n-pose tìm người và đánh dấu người đang giơ tay.
2. **Đo khoảng cách** (`stereo_range`, chạy trên abc):
   - Ghép người giữa ảnh trái và phải, rồi tính Z = f·B/d từ calibration chessboard.
   - Chỉ nhận người cách 2–5 m.
   - Giữ tay 1 s thì người đó được khóa. Vị trí được gửi trong 1.5 s rồi nhả khóa; xe không bám theo người.
3. **Goal** (`laptop/tools/hand_goal.py`):
   - Lúc bật SLAM, đuôi xe đặt ở giữa baseline camera, nên `map` = `stereo_mid` dịch về trước 0.25 m.
   - Goal nằm trên đường thẳng từ base_link tới người, cách người 0.25 m.
   - Nếu đường thẳng trống trên global costmap thì xe đi thẳng; nếu bị chặn thì Nav2 lập đường vòng và vẫn giữ goal. "Trống" nghĩa là:
     - khi xe xoay tại chỗ về phía người, phần đuôi (quét vòng bán kính khoảng 0.28 m quanh trục bánh trước) không chạm ô vật cản;
     - đường thẳng của trung điểm mũi xe không đi vào vùng costmap ≥ 58, tức cách vật cản khoảng 0.18 m (nửa bề rộng xe + 5 cm).
   - Nếu chỗ đứng ở goal bị vật cản chặn, hoặc Nav2 hủy goal, hệ thống chọn vị trí khác quanh người: vẫn cách người 0.25 m, xoay mỗi 30°, chọn chỗ trống gần xe nhất.
4. **Phát hiện va chạm** khi đang chạy. LiDAR đặt cao khoảng 10 cm nên không thấy vật thấp hơn, vì vậy có hai cách bổ sung:
   - **Encoder:** tốc độ bánh đo được < 50% tốc độ lệnh trong 0.3 s, dữ liệu từ `/wheel_rpm`.
   - **IMU:** cú giật gia tốc (trục x và z, so với mức nền) > 4.5 m/s², dữ liệu từ `/imu/data_raw`. Cách này bắt được cả khi bánh trượt trên vật trơn.
   - Khi phát hiện va chạm: dừng xe, đánh dấu vật cản trên topic `/bump_obstacles`, lùi 0.25 m, rồi lập đường mới tới cùng goal. Mỗi goal tối đa 3 lần.
   - Lớp `bump_layer` (ObstacleLayer) trong cả hai costmap đọc vật cản này. LiDAR không xóa được lớp này.
   - Global costmap **không dùng map SLAM** (`static_layer`), vì SLAM ghi người đứng yên thành tường. Thay vào đó là `lidar_layer`: đánh dấu những gì LiDAR thấy trong 8 m, và xóa lại khi tia quét xuyên qua chỗ đó (người đã đi chỗ khác). Map SLAM chỉ dùng để định vị.
5. **Sau khi dừng** (mũi xe cách người 0.3 m):
   - LiDAR tìm người dọc theo tia camera (từ giữa baseline tới người): lệch ngang tối đa 0.2 m, lệch khoảng cách tối đa 0.3 m, và phải nằm phía trước mũi xe.
   - Xe xoay vào người, rồi tiến hoặc lùi tới khi cách đúng 0.3 m.
   - Kết quả được ghi thành mẫu để tự bù sai số khoảng cách của camera. Mẫu chỉ được ghi khi xe tới từ phía camera (lệch ≤ 45°) **và** điểm LiDAR trước mũi xe thuộc cụm người (lệch ≤ 10 cm).

Các đường trên được vẽ trong RViz, topic `/hand_goal/markers`; vật cản phát hiện qua va chạm hiện màu đỏ. Script `laptop/tools/record_motion.py` ghi `/wheel_rpm`, IMU và odometry ra CSV để phân tích va chạm.

## Cấu trúc repo

```
robot_pi/                    # pix (trên xe)
  ros2_ws/src/
    robot_slam_bringup/      # launch phần cứng + SLAM + Nav2, ekf.yaml, nav2_params.yaml
    custom_odometry/         # serial_reader (ESP32), wheel_odometry
    mpu9250_driver/          # IMU
    tools/                   # cmd_vel_to_rpm.py, scan_body_filter.py
    assembly_3.urdf          # mô hình xe
  scripts/                   # start_robot_full.sh, start_robot_hw.sh, stop_robot.sh, tests/
  systemd/                   # laptop-timesync (đồng bộ đồng hồ theo laptop, UDP 7600)
camera_pi/                   # abc + cam1
  ros2_ws/src/
    hand_raise_msgs/         # Person, PersonArray, HandRaiseTarget
    stereo_hand_raise/       # pose_detector, stereo_range, stereo_calibrator, launch, model NCNN
  scripts/abc/               # restart_left.sh, calibrate.sh, start_camera.sh
  scripts/cam1/              # restart_right.sh, start_camera.sh
  calibration/stereo_calib.yaml   # calibration hiện tại (abc: ~/.ros/stereo_calib.yaml)
laptop/                      # Windows, pixi (C:\Users\Admin\robot_nav)
  pixi.toml, pixi.lock
  follow_hand.ps1            # chạy hand_goal.py
  view_robot.ps1             # RViz (map, LiDAR, costmap, plan, hand goal)
  view_cameras.ps1           # cửa sổ OpenCV xem 2 camera
  view_calib.ps1             # RViz preview khi calibration
  start_nav.ps1              # SLAM + Nav2 + RViz + time server trên laptop (chế độ mặc định)
  clear_bumps.bat/.ps1       # xóa vật cản đánh dấu qua va chạm
  config/  launch/  tools/  maps/
```

## Cài đặt

### Các Pi (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
# pix
cp -r robot_pi/ros2_ws/src/* ~/ros2_ws/src/
cd ~/ros2_ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git   # driver RPLIDAR (bên ngoài)
cd ~/ros2_ws && colcon build && cp ~/ROS2-Goofyah-car/robot_pi/scripts/*.sh ~/
sudo cp robot_pi/systemd/laptop_timesync.py /usr/local/bin/
sudo cp robot_pi/systemd/laptop-timesync.service /etc/systemd/system/ && sudo systemctl enable --now laptop-timesync

# abc và cam1
cp -r camera_pi/ros2_ws/src/* ~/ros2_ws/src/
cd ~/ros2_ws/src && git clone https://github.com/christianrauch/camera_ros.git  # cần libcamera của Raspberry Pi
cd ~/ros2_ws && colcon build
cp camera_pi/scripts/abc/*.sh ~/            # trên abc (cam1: scripts/cam1)
cp camera_pi/calibration/stereo_calib.yaml ~/.ros/   # chỉ abc
```

- Các gói Nav2, SLAM Toolbox, robot_localization và ncnn (python) cài qua apt/pip.
- Đồng hồ abc và cam1 hay bị lệch vì Pi không có RTC. Khi build lại sau khi sửa code, hãy xóa `build/<pkg>` và `install/<pkg>` trước.
- Mã nguồn firmware ESP32 chưa có trong repo. Giao thức serial: nhận `V <L_rpm> <R_rpm>`, gửi `ODOM,t,L,R,dL,dR` ở 50 Hz.

### Laptop (Windows)

Cài [pixi](https://pixi.sh), rồi chạy trong thư mục `laptop/`: `pixi install`. Chạy `firewall_setup.ps1` một lần với quyền admin.

## Chạy

1. **Đặt xe:** đuôi xe ở giữa baseline hai camera, thẳng hướng camera, rồi bật phiên ngay. Gốc map được lấy theo vị trí này; hướng xe trôi khoảng 0.3°/phút khi đứng yên.
2. **Camera:** trên abc chạy `~/restart_left.sh`, trên cam1 chạy `~/restart_right.sh publish_annotated:=true`.
3. **Xe:** trên pix chạy `~/start_robot_hw.sh` (chỉ phần cứng).
4. **Laptop:**
   - `start_nav.ps1`: SLAM + Nav2 + RViz + time server;
   - `view_cameras.bat`: xem camera;
   - `follow_hand.bat`: chạy hand_goal. Có thể thêm `--no-correction`, `--dry-run`, `--stop 0.25`…
   - `clear_bumps.bat`: xóa vật cản đánh dấu nhầm qua va chạm.
5. **Dừng:** trên laptop chạy `stop_nav.ps1`, trên pix chạy `~/stop_robot.sh`, rồi xóa `laptop/config/range_correction.json`, vì các mẫu bù sai số chỉ đúng trong một phiên.

### Calibration stereo

1. Trên cam1: `~/restart_right.sh detector:=false`.
2. Trên abc: `~/calibrate.sh`.
3. Trên laptop: `view_calib.ps1` để xem preview.

Dùng bảng caro ô 4.2 cm, 8×5 góc trong, và chụp 20 cặp ảnh. Bảng cần được nghiêng mạnh (30–45°) và đưa ra 4 góc ảnh. Ở chế độ 45° FOV, kết quả hợp lệ khi fx khoảng 750–790 px và hệ số méo |k1|, |k2| < 0.5.

## Thông số chính

| Thông số | Giá trị |
|---|---|
| Đường kính bánh / khoảng cách hai bánh | 0.068 m / 0.226 m |
| Encoder / tốc độ tối đa | 1982 CPR / 115 RPM |
| Footprint (từ base_link) | x −0.25 … 0.045 m, y ±0.13 m |
| Bộ điều khiển Nav2 | NavFn + Regulated Pure Pursuit, 0.15 m/s |
| Camera | IMX219 640×640, FOV khoảng 45°, baseline khoảng 0.51 m |
| Vùng nhận người | 2–5 m |

## Báo cáo thử nghiệm

Kết quả các lần thử (11–15/12/2026), các vấn đề gặp phải và cách giải quyết: [`docs/test_report.html`](docs/test_report.html) (tải về rồi mở bằng trình duyệt).

Mô tả chi tiết các hệ thống, thuật toán và lịch sử thay đổi kèm lý do: [`docs/technical_report.md`](docs/technical_report.md).
