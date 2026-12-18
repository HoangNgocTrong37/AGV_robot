# SỔ TAY TRIỂN KHAI NHANH CHO CÁC DỰ ÁN XE TỰ HÀNH SAU (PLAYBOOK)

Tài liệu này tổng hợp **quy trình chuẩn từ lúc mới lắp phần cứng tới khi chạy SLAM + Navigation hoàn chỉnh** và **toàn bộ các lỗi thực tế đã gặp + cách xử lý triệt để** để các dự án tiếp theo rút ngắn thời gian từ nhiều ngày xuống chỉ còn vài giờ.

---

## PHẦN A — QUY TRÌNH 6 BƯỚC CHUẨN KHI DỰNG XE MỚI

### Bước 1: Kết nối & Thiết lập nền Raspberry Pi
1. Cài SSH key 1 lần (`ssh-copy-id -i ~/.ssh/id_rsa.pub user@<ip_pi>`) để tự động hóa toàn bộ quá trình build/nạp/test.
2. Tạo **Swap 2 GB** ngay từ đầu (đặc biệt với Pi 3 RAM 1GB):
   - Sửa `CONF_SWAPSIZE=2048` trong `/etc/dphys-swapfile` → `dphys-swapfile setup && swapon`.
3. Cấu hình Wi-Fi **Hotspot ưu tiên cao nhất (`priority=100`)** + **IP tĩnh theo SSID** trong `/etc/dhcpcd.conf` + `/etc/dhcpcd.exit-hook` để không bao giờ bị mất kết nối hay đổi IP khi mang xe đi trình diễn (xem mẫu trong `raspberry_pi/system_configs/`).
4. Cài `avrdude` trên Pi (`sudo apt-get install -y avrdude`) để nạp Arduino Nano từ xa qua USB, không cần rút cắm cáp.

### Bước 2: Kiểm tra phần cứng trước khi viết PID (BẮT BUỘC kê cao 2 bánh!)
1. Nạp firmware kiểm tra chân `arduino_nano/hw_pin_check/hw_pin_check.ino`.
2. Cho quay riêng **từng kênh L298N 2.5 giây**, quan sát bằng mắt kết hợp log Encoder để xác nhận:
   - Kênh A/B của L298N có bị tráo Trái/Phải so với Encoder không.
   - Chiều quay Tiến có khớp dấu `+` của Encoder không.
3. Chạy `raspberry_pi/tools/run_auto_tests.py` để tự động đo:
   - 4 hướng cơ bản (`FWD / REV / CCW / CW`) — phải đạt `|enc| == raw` (0 xung lỗi).
   - Ngưỡng khởi động **Deadzone PWM** (`min_start_pwm`, thường `~55–65` với L298N).
   - **Đặc tuyến tốc độ `ticks/s` theo PWM (`80..255`)** của riêng từng bánh → lấy thẳng hệ số Feedforward `ff0`, `kff` cho từng bánh!
   - Độ sụt áp nguồn INA219 khi cả 2 bánh chạy tải đồng thời.

### Bước 3: Nạp Firmware PID 50Hz & Kiểm thử tự động
- **Nguyên tắc thiết kế quan trọng:** Chạy PID trên Arduino theo đơn vị gốc **`ticks/s`** (thay vì `m/s`) và giữ toàn bộ chuyển đổi động học (`wheel_diameter`, `wheel_base`, `ticks_per_rev`) trên Raspberry Pi!
  - *Lợi ích:* Sau này đổi bánh xe hay hiệu chuẩn `ticks_per_rev` bằng Lidar chỉ cần sửa đúng 1 số trong `robot_params.yaml`, **không cần nạp lại Arduino hay chỉnh lại PID**.
- Dùng giao tiếp **Serial ASCII 115200 gọn nhẹ** thay cho `rosserial` trên ATmega328P → chỉ chiếm **29% SRAM** (`598/2048 bytes`), không bao giờ tràn RAM hay rớt sync.
- Bắt buộc có: Atomic Read (`noInterrupts/interrupts`), Anti-windup, Deadband dừng hẳn (`target == 0` → ngắt cầu H), **Watchdog 500ms**, và `Wire.setWireTimeout(25000, true)` cho I2C INA219.
- Nạp `arduino_nano/agv_pid_firmware/agv_pid_firmware.ino` và chạy `raspberry_pi/tools/test_pid.py` kiểm chứng sai số bám `< 2%` và Watchdog tự ngắt sau `~500 ms`.

### Bước 4: Kiểm tra Lidar LDS-006 & Tự hiệu chuẩn `ticks_per_rev` + `laser_yaw`
1. Kiểm tra Lidar trên `/dev/ttyAMA0` (`115200 baud`): gửi tách 2 nhịp `b"$"` → chờ `0.1s` → `b"startlds$"` (tắt bằng `b"$"` + `b"stoplds$"`).
2. Đặt xe xuống sàn phẳng trước tường phẳng cách `1.0 – 1.8 m`, chạy:
   ```bash
   python3 ~/robot_ws/src/agv_diff/scripts/calibrate_ticks_lidar.py --wall-angle 180 --speed 350 --duration 1.8 --apply
   ```
   Script tự đo lượt tiến + lượt lùi đối chiếu cả 2 bức tường, tự tính `ticks_per_rev` (sai số `< 1%`) và ghi thẳng vào `robot_params.yaml`.

### Bước 5: Triển khai ROS 1 `agv_diff` + Dịch vụ tự khởi động
1. Copy `raspberry_pi/ros_ws_src/agv_diff` vào `~/robot_ws/src/`, chạy `catkin_make --only-pkg-with-deps agv_diff`.
2. Cài `agv-robot.service` (`systemd`) chạy `agv_master.launch` (gồm Base Driver + Lidar + Web Control Center quản lý bật/tắt động `nav_nodes.launch` ↔ `slam_nodes.launch` mà không phải restart Nano/Lidar).

### Bước 6: Triển khai máy khách (Hotspot + RViz cô lập)
- Copy thư mục `laptop_client/` sang bất kỳ máy Ubuntu nào:
  - Lần đầu (có Internet): `./setup_and_run_rviz.sh` (cài cô lập qua `micromamba`, không cần `sudo`, không đụng ROS 2).
  - Hàng ngày (không cần Internet): `./hotspot_on.sh` → mở Web `http://192.168.60.10:8080` hoặc nháy đúp icon `AGV RViz Control`.

---

## PHẦN B — 8 BÀI HỌC LỖI THỰC TẾ ĐÃ GẶP & CÁCH FIX TRIỆT ĐỂ

| # | Lỗi thực tế gặp phải | Nguyên nhân gốc | Cách xử lý triệt để đã áp dụng |
|---|---|---|---|
| **1** | **Hai bánh lệch tốc độ 52% ở cùng PWM 120** dù lên PWM 255 gần bằng nhau | Chân `D5` (Timer0 ~976Hz) và `D10` (Timer1 ~490Hz) khác tần số PWM trên cầu H BJT L298N | Fit đường **Feedforward tuyến tính riêng cho từng bánh** (`ff0L/kffL` và `ff0R/kffR`) + PID 50Hz → cân bằng hai bánh sai số `< 2%` |
| **2** | **Lidar LDS-006 chỉ xuất `5A A5 ...` không có `0xFA 0xA0`** | Motor quay đầu Lidar chưa chạy hoặc gửi lệnh `$startlds$` dính liền không tách ký tự `$` | Cấp đủ `5V` cho motor + gửi `b"$"` → delay `0.1s` → `b"startlds$"` |
| **3** | **Xe không tránh vật cản mới (`local_costmap` trống `0` ô)** | Dùng Layered Costmap (`plugins:`) nhưng đặt `observation_sources` ở ngoài thay vì lồng trong `obstacle_layer:` | Lồng toàn bộ `observation_sources`, `laser_scan_sensor`, `obstacle_range`, `inf_is_valid: true` vào trong `obstacle_layer:` |
| **4** | **Xe đứng im không chạy (`DWA planner failed to produce path`)** | Vi phạm bất đẳng thức cửa sổ động: `acc_lim × dt <= min_vel` (từ trạng thái đứng yên `0`, mọi quỹ đạo mẫu bị loại bỏ) | Luôn đảm bảo `acc_lim_trans * (1/freq) > min_vel_trans` và `acc_lim_theta * (1/freq) > min_vel_theta` |
| **5** | **Xe xoay tròn / dao động lắc liên tục gần điểm đích** | (a) `acc_lim_trans` mặc định `0.1` quá nhỏ gây lố đích; (b) `min_vel_theta` nhỏ hơn ma sát tĩnh gây kẹt-giật; (c) `clearing_rotation_allowed: true` tự xoay 360° | Đặt `acc_lim_trans: 0.60`, `min_vel_x: 0.0`, `min_vel_theta: 0.25`, `twirling_scale: 0.5`, `clearing_rotation_allowed: false` (chỉ dùng `ClearCostmapRecovery`) |
| **6** | **Cảnh báo `TF_OLD_DATA` cho `laser_frame`** | `robot_state_publisher` chạy trên Laptop phát trùng TF `base_link -> laser_frame` với Pi (lệch đồng hồ giữa 2 máy) | Phát toàn bộ TF (kể cả bánh xe & caster) từ **cùng 1 đồng hồ trên Pi** trong `agv_base_driver.py`, tắt `robot_state_publisher` trên Laptop |
| **7** | **RViz 1 trên Ubuntu 24.04 (Mesa) lỗi `active samplers with a different type` → `/map` trắng xóa** | Shader `indexed_8bit_image.frag` (GLSL 120) chưa khai báo tường minh `layout(binding=0/1)` khi link trên Mesa mới | Thêm `#extension GL_ARB_shading_language_420pack : enable` và `layout(binding = 0/1)` (đã tự động vá trong `setup_and_run_rviz.sh`) |
| **8** | **Pi 3 không thấy Hotspot của laptop mới** | Laptop mặc định phát Hotspot băng tần `5 GHz` trong khi Pi 3 chỉ hỗ trợ `2.4 GHz` | Khóa cứng `802-11-wireless.band bg` (2.4GHz) trong `hotspot_on.sh` + cài `/etc/dhcpcd.exit-hook` tự restart ROS khi đổi IP |
