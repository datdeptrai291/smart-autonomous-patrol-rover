# Đề Cương Ôn Tập Bảo Vệ, Kịch Bản Demo 3 Cửa Sổ & Phân Chia Chức Năng Mới

**Đề tài:** Smart Autonomous Patrol Rover (ROS 2 Humble & Gazebo Classic 11)  
**Lớp:** `24GIT1` — Trường ĐH CNTT & TT Việt – Hàn (VKU)  
**Giảng viên hướng dẫn:** TS. Nguyễn Nhật Ân  
**Thành viên:** Châu Anh Vũ (`24IT311`), Nguyễn Tiến Đạt (`24IT329`), Trần Việt Lộc, Vũ Hải Đăng  

---

## PHẦN 1: CẢI THIỆN NGAY CHO BUỔI DEMO (0% RỦI RO — KHÔNG SỬA CODE ROBOT)

### 1. Bố cục màn hình "3 Cửa Sổ Đồng Bộ" (Synchronized 3-Window Demo)
Khi lên bảo vệ, xếp gọn 3 cửa sổ hiển thị cùng lúc trên màn hình Ubuntu:
1. **Cửa sổ 1 (Bên trái - 60% màn hình): Gazebo 3D (`50m × 50m Metropolis`)** — nhìn toàn cảnh xe tuần tra, chùm tia laser xanh 91 tia và người đi bộ.
2. **Cửa sổ 2 (Góc trên bên phải): Bảng điều khiển tốc độ & FSM (`speed_controller.py`)** — Always-on-Top, hiển thị trực tiếp `TRẠNG THÁI FSM`, tốc độ thực tế, khoảng cách gần nhất `d_min` và ngưỡng phanh `Safe`.
3. **Cửa sổ 3 (Góc dưới bên phải): Camera góc nhìn thứ nhất (`rqt_image_view /camera/image_raw`)** — biến camera từ "chỉ gắn cho đủ" thành **màn hình kiểm chứng trực quan góc nhìn của robot theo thời gian thực**.

#### Lệnh mở nhanh Cửa sổ 3 (Camera FPV) trên máy ảo hiện tại:
- Nếu chạy bằng `./run_simulation.sh` mới nhất: **cả 3 cửa sổ tự động bật lên cùng lúc**.
- Nếu đang mở sẵn container trên máy ảo (`patrol_robot_env` hoặc `patrol_robot_sim`), chỉ cần mở thêm 1 tab terminal và gõ:
  ```bash
  # Thay patrol_robot_env bằng patrol_robot_sim nếu dùng run_simulation.sh
  docker exec -it -e DISPLAY=$DISPLAY patrol_robot_env bash -c \
    "source /opt/ros/humble/setup.bash && ros2 run rqt_image_view rqt_image_view /camera/image_raw"
  ```
  *(Lưu ý: Nếu trong container cũ chưa cài `rqt_image_view`, chạy 1 lần `docker exec -it patrol_robot_env bash -c "apt-get update && apt-get install -y ros-humble-rqt-image-view"` là dùng được ngay, hoàn toàn không đụng tới code của xe).*

### 2. Kịch bản tương tác trực tiếp trước mặt Giảng viên ("Ăn điểm tuyệt đối")
- **Bước 1 (Chạy tuần tra chuẩn 0.65 m/s):** Chỉ cho thầy thấy cả 3 cửa sổ đang hoạt động đồng bộ ở `13.5 FPS`.
- **Bước 2 (Tăng tốc trực tiếp lên 1.2 hoặc 1.8 m/s):** Bấm nút **`Nhanh 1.2`** (hoặc `+ TĂNG TỐC`) trên bảng GUI → chỉ ngay vào thông số **`Safe`** trên GUI tự động giãn từ `0.94 m` lên `1.26 m – 1.60 m` mà không cần khởi động lại node.
- **Bước 3 (Thả vật cản trực tiếp trước mặt thầy):**
  - Trên thanh công cụ phía trên của Gazebo, bấm biểu tượng **khối hộp (Insert Box)** rồi thả ngay trước đầu xe khoảng `2–3 m` (hoặc chờ xe tiến sát người đi bộ qua vạch kẻ đường).
  - Thuyết minh ngay lập tức khi 3 cửa sổ cùng phản ứng:
    1. **Camera FPV (`/camera/image_raw`):** Thấy khối hộp / người đi bộ tiến sát ngay trước mũi xe.
    2. **Bảng GUI (`speed_controller.py`):** Khoảng cách `d_min` tụt xuống dưới ngưỡng `Safe`, trạng thái nhảy tức thì **`FORWARD` → `BACKING` → `TURNING`**.
    3. **Gazebo 3D:** Xe phanh gấp, lùi lại mở góc và xoay sang phía rộng hơn rồi tiếp tục **`FORWARD`**.
- **Bước 4 (Dừng khẩn cấp):** Bấm **`TẠM DỪNG / TIẾP TỤC (Space)`** → xe đứng im tức thì (`/cmd_vel = 0`), trạng thái hiện `PAUSED`.

---

## PHẦN 2: HẠN CHẾ & 4 HƯỚNG PHÁT TRIỂN (ĐÃ ĐƯA VÀO SLIDE 21 ĐỂ CHẶN TRƯỚC CÂU HỎI PHẢN BIỆN)

Khi trình bày Slide 21 (**Limitations & Future Work**), nhóm chủ động nêu rõ 4 điểm này để giảng viên thấy nhóm nắm rất chắc bản chất kỹ thuật:

1. **Tích hợp AI nhận diện lên `/camera/image_raw` (`OpenCV / YOLOv8n`):**
   - *Hiện tại:* Camera mới đóng vai trò giám sát FPV trực quan (`640×480 @ 15 Hz`), chưa phân loại ngữ nghĩa vật cản.
   - *Hướng nâng cấp:* Viết thêm 1 node ROS 2 subscribe `/camera/image_raw` chạy `YOLOv8n` phân loại người đi bộ, xe cộ, rào chắn, biển báo → tách biệt hành vi thông minh: **gặp người đi bộ thì dừng hẳn chờ đi qua**, còn **gặp tường/xe đỗ tĩnh thì lùi và lách qua**.
2. **Hợp nhất cảm biến (`Sensor Fusion: Camera + LiDAR`):**
   - *Hiện tại:* `/camera/image_raw` và `/scan` hoạt động độc lập.
   - *Hướng nâng cấp:* Hiệu chuẩn ngoại tham số (extrinsic calibration) để chiếu bounding box 2D từ Camera sang góc tia của LiDAR `/scan` → vừa biết chính xác **đó là vật thể gì**, vừa biết **cách bao xa tính bằng mét**.
3. **Tuần tra theo lộ trình cố định (`SLAM + Nav2`):**
   - *Hiện tại:* FSM 3 trạng thái là điều hướng phản xạ cục bộ (reactive patrol), chưa lưu bản đồ hay đi theo tuyến cố định.
   - *Hướng nâng cấp:* Kết hợp `slam_toolbox` dựng bản đồ lưới chiếm chỗ 2D (Occupancy Grid) cho thành phố `50m × 50m` và dùng `Nav2` thiết lập lộ trình tuần tra qua danh sách các điểm chốt (`waypoints`) định sẵn.
4. **Nâng cấp LiDAR 360° & Cảnh báo sự cố tự động (Snapshot + Pose Logging):**
   - *Hiện tại:* Cảm biến tia quét góc `[-0.5, +0.5]` rad (`~57.3°` phía trước) nên còn điểm mù hai bên hông và phía sau khi xe lùi (`BACKING`).
   - *Hướng nâng cấp:* Mở rộng góc quét lên **`360°`** (đúng chuẩn `RPLiDAR A1M8` thực tế) để kiểm soát an toàn cả khi lùi; đồng thời tự động chụp ảnh snapshot từ `/camera/image_raw` gắn kèm tọa độ `/odom (x, y, θ)` lưu vào nhật ký tuần tra khi phát hiện sự cố.

---

## PHẦN 3: PHÂN CHIA LẠI CHỨC NĂNG, KIẾN THỨC CẦN HỌC & VAI TRÒ DEMO CHO 4 THÀNH VIÊN (MỚI NHẤT — ĐỀU 25%/NGƯỜI)

Bảng phân công mới này đã được **cập nhật lại hoàn toàn từ bản cũ**, đồng bộ với:
- Bộ **22 Slide mới nhất** (Slide 1 → 22, **Châu Anh Vũ mở đầu**),
- **Mã nguồn thực tế** đã push trên GitHub,
- **Màn Demo 3 cửa sổ đồng bộ** & **4 Hướng phát triển**.

---

### NGƯỜI 1: CHÂU ANH VŨ (`24IT311`) — Kiến Trúc Hệ Thống, Docker & Luồng Giao Tiếp ROS 2
- **Slide thuyết trình:** **Slide 1 → 5** (Mở đầu, Bài toán tuần tra, 6 Mục tiêu, Tổng quan linh kiện, Kiến trúc tổng thể `Sense – Plan – Act`).
- **Chức năng hệ thống phụ trách:**
  - Môi trường ảo hóa Ubuntu + đóng gói Docker (`docker/Dockerfile`, `run_simulation.sh`), cơ chế xuất đồ họa X11 & OpenGL phần mềm (`LIBGL_ALWAYS_SOFTWARE=1`) và chạy offline 100% (`GAZEBO_MODEL_DATABASE_URI=""`).
  - Cấu trúc package chuẩn `ament_cmake` (`package.xml`, `CMakeLists.txt`, `launch/display.launch.py`).
  - Kiến trúc Node & Topic toàn hệ thống: Gazebo plugins phát `/scan`, `/odom`, `/camera/image_raw`, `/tf` → node `patrol_fsm_controller` xử lý ở `25 Hz` phát `/cmd_vel` và `/patrol_status` ↔ giao tiếp 2 chiều với `patrol_speed_controller` qua `/patrol_speed_cmd`.
- **Kiến thức cần nắm chắc khi học sáng mai:**
  - Giải thích được sơ đồ **Sense – Plan – Act** ở Slide 5.
  - Biết lệnh `ros2 node list`, `ros2 topic list`, và tại sao dùng Docker giúp chạy trên mọi bản Ubuntu (20.04 → 26.04) mà không xung đột ROS 2 Humble.
- **Thao tác trong buổi Demo:**
  - Khởi động hệ thống, sắp xếp **3 cửa sổ đồng bộ** (Gazebo 3D + Bảng GUI tốc độ + Camera FPV `rqt_image_view`) lên màn hình và giới thiệu tổng quan toàn bộ hệ thống đang chạy.
- **Câu hỏi phản biện dễ gặp & cách trả lời:**
  - *Hỏi:* "Tại sao nhóm chạy ROS 2 Humble trong Docker mà không cài trực tiếp lên máy thật?"
  - *Đáp:* "ROS 2 Humble yêu cầu nền Ubuntu 22.04 cố định, trong khi máy host của nhóm chạy Ubuntu 26.04 / Windows. Đóng gói Docker kèm X11 forwarding giúp cả nhóm chạy chung 1 lệnh `./run_simulation.sh` giống hệt nhau 100%, không lỗi thư viện và khởi động offline dưới 2 giây."

---

### NGƯỜI 2: NGUYỄN TIẾN ĐẠT (`24IT329`) — Mô Hình Hóa Robot (URDF), Cảm Biến & Đối Chiếu Phần Cứng Thực Tế
- **Slide thuyết trình:** **Slide 6 → 11** (Raspberry Pi 4B, ESP32-WROOM-32, Kiểm toán GPS, RPLiDAR A1M8, Camera RGB, Truyền động `JGA25-370 + BTS7960`).
- **Chức năng hệ thống phụ trách:**
  - Mô hình vật lý & động học vi sai của robot trong `urdf/rover.urdf.xacro`: khung `base_link` (`0.40 × 0.30 × 0.12 m`, nặng `4.5 kg`), 2 bánh chủ động phía sau (`R = 0.08 m`, khoảng cách 2 bánh `L = 0.34 m`, ma sát `μ = 1.5`, mô-men `35 Nm`), bánh tự lựa caster phía trước (`μ = 0.001`) giúp quay tại chỗ mượt và không bị bốc đầu ở `2.0 m/s`.
  - Cây tọa độ `TF2` (`odom → base_footprint → base_link → wheels / laser_frame / camera_link`).
  - Thiết kế đặt cảm biến chống điểm mù cơ khí: `laser_frame` đặt tại `x = +0.12 m` (lùi `8 cm` sau cản trước `> 0.05 m range_min`) ở độ cao `0.175 m` (bắt được cả vỉa hè `0.24 m`, cọc tiêu `0.46 m` và chân người đi bộ); Camera RGB `640×480 @ 15 Hz` góc rộng `80°`.
  - Đối chiếu linh kiện Sim-to-Real: chỉ rõ linh kiện nào **dư** trong bản mô phỏng (`GPS NEO-M8N` chưa dùng, để mở rộng ngoài trời) và linh kiện nào **cần bổ sung ngoài đời** (`Buck 5V–5A LM2596/XL4015`, `IMU MPU6050/BNO055`, `Pin 3S LiPo + Cầu chì 10A + E-Stop`).
- **Kiến thức cần nắm chắc khi học sáng mai:**
  - Thông số vật lý trong `urdf/rover.urdf.xacro`, plugin `libgazebo_ros_diff_drive.so`, `libgazebo_ros_ray_sensor.so`, `libgazebo_ros_camera.so`.
  - Giải thích được vì sao phải lùi cảm biến laser vào trong mũi xe `8 cm`.
- **Thao tác trong buổi Demo:**
  - Chỉ trực tiếp vào cửa sổ **Camera FPV (`rqt_image_view /camera/image_raw`)** và chùm tia xanh LiDAR trong Gazebo để chứng minh vị trí lắp cảm biến giúp xe nhìn rõ cả cọc tiêu thấp lẫn người đi bộ phía trước.
- **Câu hỏi phản biện dễ gặp & cách trả lời:**
  - *Hỏi:* "Nếu mang code này xuống xe thật dùng Raspberry Pi 4 và RPLiDAR A1M8 thì phải sửa những gì?"
  - *Đáp:* "Node thuật toán `obstacle_avoidance.py` và `speed_controller.py` giữ nguyên 100% vì đều giao tiếp qua chuẩn `/scan`, `/odom` và `/cmd_vel`. Chỉ cần thay 2 plugin mô phỏng của Gazebo bằng driver `rplidar_ros` cho LiDAR thật và node `micro-ROS` trên ESP32 đọc encoder điều khiển PID động cơ."

---

### NGƯỜI 3: TRẦN VIỆT LỘC — Thuật Toán Lọc Tia `inf`/`NaN` & Máy Trạng Thái Hữu Hạn Thích Ứng (Adaptive FSM)
- **Slide thuyết trình:** **Slide 12 → 16** (Mạch nguồn cách ly 2 nhánh, Reactive Patrol Pipeline, Bộ lọc `Per-Ray inf/NaN Sanitization`, `Velocity-Adaptive 3-State FSM`, và `Live Speed Controller` kết nối FSM).
- **Chức năng hệ thống phụ trách:**
  - Toàn bộ luồng xử lý trong `scripts/obstacle_avoidance.py` (vòng lặp điều khiển `25 Hz`):
    1. **Bộ lọc `sanitize_scan()`:** Giải quyết lỗi kinh điển của Gazebo khi tia laser trả về `+inf` ở cả 2 trường hợp trái ngược (đường trống `> 8.0 m` VÀ chạm sát tường `< 0.05 m`). Thuật toán kiểm tra cửa sổ lân cận `[i-4 .. i+4]`: nếu các tia cạnh đó `< 0.90 m` thì ép tia `inf` về `0.0 m` (báo chạm vật cản ngay lập tức); ngược lại gán `8.0 m` (đường thoáng).
    2. **Phân tích 3 vùng (Sector Analysis):** Chia 91 tia (`[-0.5, +0.5]` rad) thành 3 vùng Phải / Giữa / Trái để tìm `d_min` và chọn hướng rẽ có khoảng trống trung bình lớn hơn (`avg_left` vs `avg_right`).
    3. **FSM 3 trạng thái + Luật phanh thích ứng:** `FORWARD → BACKING → TURNING` (+ `PAUSED`), công thức khoảng cách an toàn tự giãn theo tốc độ: `d_safe(v) = 0.85 + 0.58 * max(0, v - 0.50)`.
    4. **Cơ chế chống kẹt kép:** Khóa hướng rẽ ở góc hẹp (Corner Lock) + Watchdog theo dõi `/odom` (nếu đi `FORWARD` mà sau `2.5 s` dịch chuyển `< 0.08 m` thì tự cưỡng bức lùi và quay thoát kẹt).
- **Kiến thức cần nắm chắc khi học sáng mai:**
  - Đọc kỹ hàm `sanitize_scan()` và vòng lặp chuyển trạng thái `FORWARD / BACKING / TURNING` trong `scripts/obstacle_avoidance.py`.
  - Nhớ công thức `d_safe(v)` (ví dụ ở `0.50 m/s` là `0.85 m`, lên `1.40 m/s` tự tăng lên `1.37 m`).
- **Thao tác trong buổi Demo:**
  - Thực hiện màn **thả khối hộp (Box) từ thanh công cụ Gazebo ngay trước đầu xe** và thuyết minh trực tiếp sự thay đổi đồng bộ trên cả 3 cửa sổ: Camera thấy hộp → `d_min < Safe` → FSM nhảy `FORWARD → BACKING → TURNING` → xe lùi và rẽ thoát mượt mà.
- **Câu hỏi phản biện dễ gặp & cách trả lời:**
  - *Hỏi:* "Nếu xe đi vào góc chữ V hoặc kẹt vào gờ vỉa hè mà tia laser phía trước không thấy nhưng bánh xe bị kẹt thì sao?"
  - *Đáp:* "Nhóm đã cài sẵn bộ Anti-Stuck Watchdog dựa trên `/odom`: cứ mỗi `2.5 giây` đang ở trạng thái `FORWARD`, nếu quãng đường thực tế xe dịch chuyển nhỏ hơn `0.08 m`, FSM lập tức hiểu xe bị kẹt cơ học và tự động chuyển sang `BACKING` rồi `TURNING` kèm khóa hướng quay (Corner Lock) để không bị lắc qua lại."

---

### NGƯỜI 4: VŨ HẢI ĐĂNG — Điều Khiển Tốc Độ Thời Gian Thực, Bản Đồ Đô Thị 50×50m, Vật Cản Động & Hướng Phát Triển
- **Slide thuyết trình:** **Slide 17 → 21** (+ cùng cả nhóm chốt **Slide 22 Thank You**) (`Reactive Patrol End-to-End`, Bản đồ `50m × 50m Urban Metropolis`, `Dual-Actor Pedestrians`, Kết quả thực nghiệm & Demo 3 cửa sổ `9/9 PASS`, và **`Limitations & Future Work`**).
- **Chức năng hệ thống phụ trách:**
  - Node giao diện điều khiển tốc độ kép `scripts/speed_controller.py`:
    - Bảng **Tkinter GUI nổi** và chế độ **Phím nóng Terminal (`--cli`)**: tăng/giảm `±0.15 m/s` trong dải `0.10 – 2.00 m/s`, 4 mức preset (`0.40 / 0.65 / 1.20 / 1.80 m/s`), nút dừng khẩn cấp `Pause/Resume (Space)`.
    - Giao tiếp JSON qua `/patrol_speed_cmd`, ROS 2 Dynamic Parameters (`patrol_speed`, `paused`) và đọc telemetry `10 Hz` từ `/patrol_status`.
  - Thế giới đô thị `worlds/patrol_world.world` (`50m × 50m` thuần SDF 1.6 chạy offline `~13.5 FPS`): vòng xoay đài phun nước, 4 phân khu, 7 xe đỗ, cọc tiêu công trường `0.46 m`.
  - Kỹ thuật **Dual-Actor ODE Hitbox** cho 5 người đi bộ động: giải quyết việc `<actor>` hoạt ảnh `walk.dae` trong Gazebo 11 không có khối va chạm vật lý (tia LiDAR bắn xuyên qua) bằng cách ghép cặp đồng bộ từng người đi bộ với một khối trụ hitbox `ped_*_hitbox` trùng khít tọa độ và thời gian.
  - Trình bày **4 Hạn chế & Hướng phát triển** ở Slide 21 (`YOLOv8n` trên `/camera/image_raw`, `Camera + LiDAR Fusion`, `SLAM + Nav2`, và `LiDAR 360° + Snapshot sự cố`).
- **Kiến thức cần nắm chắc khi học sáng mai:**
  - Cơ chế truyền lệnh tốc độ trong `scripts/speed_controller.py` và cấu trúc `<actor>` + `ped_*_hitbox` trong `worlds/patrol_world.world`.
  - Thuộc chắc 4 ý ở Slide 21 (**Limitations & Future Work**) để chốt bài thuyết trình thật đanh thép.
- **Thao tác trong buổi Demo:**
  - Trực tiếp thao tác trên **Bảng GUI tốc độ** (hoặc phím nóng `--cli`): bấm chuyển các mức tốc độ `0.4 → 0.65 → 1.2 → 1.8 m/s`, bấm `Pause / Resume`, và dẫn xe tới vạch qua đường có **người đi bộ đang bước qua** để chứng minh LiDAR bắt trúng hitbox người đi bộ động và Camera FPV ghi nhận trực tiếp.
- **Câu hỏi phản biện dễ gặp & cách trả lời:**
  - *Hỏi:* "Hiện tại xe gặp người đi bộ và gặp bức tường thì phản ứng giống hay khác nhau? Làm sao cải thiện?"
  - *Đáp:* "Hiện tại ở tầng phản xạ LiDAR, cả hai đều kích hoạt FSM tránh va chạm an toàn. Đây chính là lý do nhóm đã đặt sẵn `/camera/image_raw` và đề xuất hướng phát triển số 1 & 2 ở Slide 21: tích hợp node `YOLOv8n` kết hợp khoảng cách từ `/scan` để khi nhận diện là *người đi bộ* thì xe dừng hẳn nhường đường chờ họ đi qua, còn khi là *vật cản tĩnh* thì lùi và đánh lái vượt qua."
