# Đề Cương Ôn Tập Bảo Vệ, Kịch Bản Demo 3 Cửa Sổ & Phân Chia Chức Năng Mới Nhất

**Đề tài:** Smart Autonomous Patrol Rover (ROS 2 Humble & Gazebo Classic 11 — Bản Nâng Cấp Toàn Diện)  
**Lớp:** `24GIT1` — Trường ĐH CNTT & TT Việt – Hàn (VKU)  
**Giảng viên hướng dẫn:** TS. Nguyễn Nhật Ân  
**Thành viên:** Châu Anh Vũ (`24IT311`), Nguyễn Tiến Đạt (`24IT329`), Trần Việt Lộc, Vũ Hải Đăng  

---

## 1. TOÀN BỘ TÍNH NĂNG MỚI ĐÃ ĐƯỢC CẬP NHẬT TRỰC TIẾP TRONG GAZEBO & GITHUB

Khi chạy `~/start_gazebo.sh` trên máy ảo (hoặc `./run_simulation.sh` từ GitHub), hệ thống tự động bật **3 Cửa Sổ Đồng Bộ**:
1. **Cửa sổ 1 (Trái — Gazebo 3D `50m × 50m Metropolis`):**
   - Robot quét **vòng tròn tia LiDAR `360°` (180 tia, bán kính `8.0 m`)** bảo vệ cả phía trước, hai bên hông và phía sau khi lùi (`BACKING`).
   - Trên mặt đường nhựa có **9 vòng tròn Waypoint phát sáng màu xanh ngọc (`WP1` → `WP9`)** dẫn đường qua khắp 4 khu phố, vòng xoay đài phun nước và 4 vạch qua đường.
2. **Cửa sổ 2 (Góc trên phải — `speed_controller.py`):**
   - Hiển thị trực tiếp: `TRẠNG THÁI FSM` (`FORWARD`, `YIELD_PED`, `BACKING`, `TURNING`, `PAUSED`), khoảng cách `360 LiDAR` (Trước / Trái / Phải / **Sau**), tiến độ **Lộ trình `WP1..WP9`**, và kết quả **`Camera AI` + số ảnh `Snapshots`**.
   - Các nút bấm trực tiếp: `+ TĂNG TỐC`, `- GIẢM TỐC`, `TẠM DỪNG (Space)`, 4 mức `0.4 / 0.65 / 1.2 / 1.8 m/s`, **`CHẾ ĐỘ: DÒ ĐƯỜNG WP / TỰ DO (Phím M)`**, và **`CHUYỂN WP TIẾP >> (Phím N)`**.
3. **Cửa sổ 3 (Góc dưới phải — `camera_scanner.py` AI Camera + 360° LiDAR Fusion HUD):**
   - Hợp nhất cảm biến (**Camera + LiDAR Sensor Fusion**): chiếu các cụm tia LiDAR 3D lên khung hình `/camera/image_raw` và dùng OpenCV phân loại trực tiếp kèm khoảng cách mét:
     - **`PEDESTRIAN [YIELD]`** (Khung đỏ hồng — Người đi bộ): Xe tự động chuyển sang **`YIELD_PED` (dừng hẳn nhường đường chờ người đi qua)**!
     - **`CONE`** (Khung cam — Cọc tiêu/rào chắn công trường).
     - **`VEHICLE`** (Khung xanh lam — Xe buýt, taxi, sedan, xe tải).
     - **`OBSTACLE`** (Khung xanh lá — Khối hộp Box thầy thả xuống hoặc vật cản tĩnh): Xe tự động **`BACKING` → `TURNING`** lách qua rồi quay lại bám tiếp điểm **Waypoint**!
   - Góc dưới phải khung hình camera có **Mini-Radar `360 LIDAR`** kèm mũi tên chỉ hướng tới Waypoint tiếp theo.
   - **Tự động chụp ảnh sự cố (`Incident Snapshots`):** Lưu file `.png` có vẽ khung nhận diện + tọa độ `/odom (x, y)` vào `/tmp/patrol_snapshots/` mỗi khi gặp vật cản/người đi bộ ở cự ly gần.

---

## 2. KỊCH BẢN DEMO TRỰC TIẾP TRƯỚC MẶT GIẢNG VIÊN ("GHI ĐIỂM TUYỆT ĐỐI")

1. **Màn 1 — Dò đường Waypoint & Radar 360°:** Chỉ cho thầy thấy các vòng tròn xanh ngọc `WP1..WP9` dưới mặt đường, mũi tên dẫn hướng trên Mini-Radar và dòng `Lộ trình: WP...` giảm dần khoảng cách rồi tự chuyển sang Waypoint kế tiếp.
2. **Màn 2 — Phân biệt thông minh Người đi bộ vs Khối hộp tĩnh:**
   - Khi xe gặp người đi bộ ở vạch kẻ đường: cửa sổ AI Camera đóng khung đỏ **`PEDESTRIAN [YIELD]`**, bảng GUI hiện **`YIELD_PED`** (xe dừng lịch sự chờ người đi qua).
   - Dùng thanh công cụ Gazebo **thả 1 khối hộp (Box)** ngay trước mũi xe: cửa sổ AI Camera lập tức đóng khung xanh **`OBSTACLE 1.4m`**, tự chụp **Snapshot** (`Snapshots` tăng lên +1), và xe kích hoạt **`BACKING` (có LiDAR sau canh chừng) → `TURNING`** để lách qua khối hộp rồi tự bẻ lái quay về điểm **Waypoint**!
3. **Màn 3 — Đổi tốc độ & Đổi chế độ trực tiếp:** Bấm `Nhanh 1.2` / `Turbo 1.8` (ngưỡng `Safe` tự giãn từ `0.94 m` lên `1.60 m`), bấm phím `M` đổi giữa `DÒ ĐƯỜNG WP` ↔ `TỰ DO`, bấm `Space` dừng khẩn cấp.

---

## 3. PHÂN CHIA LẠI CHỨC NĂNG CHO 4 THÀNH VIÊN (MỚI NHẤT — ĐỀU 25%/NGƯỜI)

### Người 1: Châu Anh Vũ (`24IT311`) – Tổng quan hệ thống, Docker & Kiến trúc 4 Node ROS 2
- **Slide:** **Slide 1 → 5** (Mở đầu, Bài toán, Mục tiêu, Tổng quan linh kiện, Kiến trúc `Sense – Plan – Act`).
- **Chức năng phụ trách:**
  - Đóng gói Docker (`Dockerfile`, `run_simulation.sh`), xuất đồ họa X11 (`LIBGL_ALWAYS_SOFTWARE=1`) và chạy offline 100%.
  - Kiến trúc giao tiếp 4 thành phần: **Gazebo Plugins** (`/scan` 360°, `/camera/image_raw`, `/odom`, `/tf`) → **`camera_scanner.py`** (`/vision_detection`, `/camera/image_annotated`) → **`obstacle_avoidance.py`** (`/cmd_vel`, `/patrol_status`) ↔ **`speed_controller.py`** (`/patrol_speed_cmd`).
- **Cần nắm:** Sơ đồ kiến trúc hệ thống, cấu trúc `CMakeLists.txt`, `display.launch.py`, cách khởi chạy 1 lệnh `./run_simulation.sh`.
- **Demo:** Bật hệ thống 3 cửa sổ đồng bộ và giới thiệu luồng dữ liệu tổng thể giữa 3 cửa sổ.

### Người 2: Nguyễn Tiến Đạt (`24IT329`) – Mô hình URDF, LiDAR 360° & Phần cứng Sim-to-Real
- **Slide:** **Slide 6 → 11** (Raspberry Pi 4B, ESP32, Kiểm toán GPS, RPLiDAR A1M8 360°, Camera RGB, Động cơ `JGA25-370 + BTS7960`).
- **Chức năng phụ trách:**
  - Thiết kế vật lý xe vi sai `urdf/rover.urdf.xacro` (`4.5 kg`, mô-men `35 Nm`, bánh caster `μ = 0.001`, cây `TF2`).
  - Nâng cấp cảm biến **LiDAR `360°` (180 tia, `[-π, +π]` rad, `8.0 m`)** đặt trên trụ nóc cao `0.195 m` (cao hơn mui xe `0.16 m` để quét trọn 360° không bị thân xe che, nhưng thấp hơn vỉa hè `0.24 m` và cọc tiêu `0.46 m`) + Camera RGB góc `80°`.
  - Kiểm toán phụ kiện ngoài đời: `GPS` giữ làm tùy chọn mở rộng; bổ sung mạch hạ áp `Buck LM2596/XL4015 5V–5A`, `IMU MPU6050/BNO055`, `Pin 3S LiPo + Cầu chì 10A + E-Stop`.
- **Cần nắm:** File `rover.urdf.xacro`, thông số LiDAR 360° & Camera, sơ đồ ánh xạ sang Raspberry Pi 4B + ESP32.
- **Demo:** Giải thích vòng tia LiDAR 360° trên Gazebo (đặc biệt chỉ số `Sau: ...m` bảo vệ khi xe lùi) và góc nhìn Camera.

### Người 3: Trần Việt Lộc – Thuật toán Dò đường 9 Waypoints, Lọc tia & FSM Thích ứng
- **Slide:** **Slide 12 → 16** (Mạch nguồn cách ly, `Reactive Patrol Pipeline`, Bộ lọc `inf/NaN`, `Velocity-Adaptive FSM + Waypoint Pursuit`, Bảng điều khiển GUI/CLI).
- **Chức năng phụ trách:**
  - Toàn bộ thuật toán trong `scripts/obstacle_avoidance.py`:
    - Bộ lọc `sanitize_scan()` xử lý `+inf`/`NaN` theo lân cận cho mảng 180 tia 360° + tách 4 vùng (Trước / Trái / Phải / **Sau**).
    - **Kĩ năng dò đường 9 Waypoints (`WP1..WP9`):** Tính góc lệch `wp_heading_err` từ `/odom (x, y, yaw)` để lái mượt về điểm chốt, kết hợp cửa sổ `bypass` sau khi né vật cản và tự chuyển điểm nếu bị chặn quá `24 s`.
    - **FSM thông minh phân biệt đối tượng:** `YIELD_PED` (dừng chờ người đi bộ từ `/vision_detection`) vs `BACKING` (có khóa bảo vệ va chạm sau `min_rear <= 0.48 m`) → `TURNING` + luật phanh `d_safe(v)` + Watchdog chống kẹt `/odom`.
- **Cần nắm:** File `scripts/obstacle_avoidance.py` (`sanitize_scan`, `odom_callback` dò đường Waypoint, 4 trạng thái `FORWARD / YIELD_PED / BACKING / TURNING`).
- **Demo:** Thả khối hộp **Box** trước đầu xe và bấm nút `CHẾ ĐỘ: DÒ ĐƯỜNG WP (M)` / `CHUYỂN WP TIẾP (N)` để chứng minh xe vừa biết lách hộp vừa tự quay lại đúng lộ trình Waypoint.

### Người 4: Vũ Hải Đăng – Quét Camera AI + LiDAR Fusion, Thế giới 50×50m & Hướng phát triển
- **Slide:** **Slide 17 → 21** (+ chốt **Slide 22**) (`End-to-End Pipeline`, Bản đồ `50m × 50m Metropolis`, `Dual-Actor Pedestrians`, Thực nghiệm 3 cửa sổ & `Limitations & Future Work`).
- **Chức năng phụ trách:**
  - Node thị giác & hợp nhất cảm biến `scripts/camera_scanner.py`:
    - Gom cụm vật cản 3D từ `/scan` và chiếu lên ảnh 2D `/camera/image_raw` bằng mô hình pinhole (`fx = 381.3 px`).
    - Phân loại OpenCV HSV + kích thước vật lý + vận tốc thành `PEDESTRIAN`, `CONE`, `VEHICLE`, `WALL/CURB`, `OBSTACLE`; vẽ HUD + **Mini-Radar 360°** và tự lưu ảnh sự cố vào `/tmp/patrol_snapshots/`.
  - Giao diện `scripts/speed_controller.py`, bản đồ đô thị `worlds/patrol_world.world` (9 vòng Waypoint phát sáng + 5 người đi bộ **Dual-Actor ODE Hitbox**) và trình bày **Slide 21 (Hướng phát triển lên YOLOv8-TensorRT, RGB-D + IMU EKF, SLAM `slam_toolbox` + `Nav2`, và ráp xe thực tế)**.
- **Cần nắm:** File `scripts/camera_scanner.py`, cơ chế `Dual-Actor Hitbox` trong `patrol_world.world`, và 4 hướng phát triển nâng cao ở Slide 21.
- **Demo:** Thuyết minh cửa sổ **AI Camera + 360 LiDAR Fusion HUD** (chỉ rõ khung nhận diện `CONE`, `VEHICLE`, `PEDESTRIAN [YIELD]`, Mini-Radar 360° và ảnh Snapshot đã lưu), đồng thời thay đổi tốc độ `0.4 → 1.8 m/s` trên bảng GUI.
