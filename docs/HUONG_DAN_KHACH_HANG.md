# HƯỚNG DẪN VẬN HÀNH & BÀN GIAO XE TỰ HÀNH AGV (`AGV_robot`)

Xe đã được cấu hình **tự khởi động toàn bộ ROS 1 (`agv-robot.service`)** khi bật nguồn và **tự động ưu tiên kết nối vào Hotspot của máy khách** (`AGV_Robot_Net`, băng tần 2.4GHz, IP xe cố định **`192.168.60.10`**) — không phụ thuộc router Wi-Fi bên ngoài.

---

## 1. Cài đặt lần đầu tiên trên máy khách Ubuntu (chỉ làm 1 lần, cần Internet)

*(Cần có Internet ở bước này để tải RViz cô lập `~450 MB`, chưa cần bật Hotspot)*

1. Copy file **`AGV_robot.tar.gz`** vào máy khách (ví dụ để tại thư mục Home `~`).
2. Mở Terminal và chạy 3 dòng sau:
   ```bash
   tar -xzf AGV_robot.tar.gz
   cd AGV_robot/02_Client_PC_RViz
   ./setup_and_run_rviz.sh
   ```
3. Chờ ~2 phút để script tự cài **RViz ROS 1 cô lập** trong `~/.local/agv_rviz_env` (không cần `sudo`, không đụng vào ROS 2 hay phần mềm khác trên máy), tự vá đồ họa Mesa GLSL và tự tạo biểu tượng **`AGV RViz Control`** ngoài Desktop. *(Đóng cửa sổ RViz vừa mở để chuyển sang bước kết nối xe bên dưới.)*

> **Lưu ý:** Nếu khách **chỉ dùng Web Map trên trình duyệt** (không cần RViz 3D), có thể bỏ qua hoàn toàn bước cài đặt này — chỉ cần chạy `./hotspot_on.sh` rồi mở trình duyệt!

---

## 2. Quy trình chạy hàng ngày (từ lần thứ 2 trở đi, không cần Internet)

### Bước 1 — Bật Hotspot trên máy khách để xe tự nối vào
Mở Terminal tại `AGV_robot/02_Client_PC_RViz` và chạy:
```bash
./hotspot_on.sh
```
*(Nếu máy có 2 card Wi-Fi, có thể chỉ định rõ card, ví dụ `./hotspot_on.sh wlp3s0`.)*

- Máy khách sẽ phát Wi-Fi **`AGV_Robot_Net`** (mật khẩu `agv12345678`, băng tần 2.4GHz, IP máy khách `192.168.60.1`).
- Bật công tắc nguồn xe AGV và chờ ~25 giây → script tự ping và báo **`XE AGV DA KET NOI THANH CONG (192.168.60.10)`**.

### Bước 2 — Điều khiển xe (chọn 1 trong 2 hoặc mở song song cả 2)
- **Cách A — Web Control Center (nhanh nhất, không cần cài gì):**
  Mở trình duyệt vào **`http://192.168.60.10:8080`**
- **Cách B — RViz 3D + Bảng điều khiển:**
  Nháy đúp biểu tượng **`AGV RViz Control`** trên Desktop *(hoặc chạy `./setup_and_run_rviz.sh`)*.

### Bước 3 — Vận hành trên giao diện (Web & RViz giống hệt nhau)
1. **Chạy tự hành & né vật cản (`NAV`):**
   - Bấm **`🧭 Tự định vị (Auto-Localize)`** (~2 giây để khớp vòng quét Lidar lên bản đồ).
   - Chọn **`2D Nav Goal`** trên RViz (hoặc click-kéo trực tiếp trên Web Map) vào điểm trống → xe tự lập đường **xanh lá**, né vật cản trong **vòng tròn `R = 1.05 m`** (đường **vàng DWA**).
   - Bấm **`⛔ HỦY ĐÍCH / DỪNG KHẨN CẤP`** hoặc phím **`Space`** để dừng ngay lập tức.
2. **Quét bản đồ phòng mới (`2 cm/ô`):**
   - Bấm **`🗺️ Quét Map (SLAM)`** → lái xe chậm bằng **`W / A / S / D`** hoặc phím mũi tên → bấm **`💾 Lưu Map`** → bấm lại **`🎯 Tự hành (NAV)`**.
3. **Kiểm tra phần cứng:** Xem bảng **Trạng thái linh kiện** (`Nano`, `Lidar`, `INA219`, `Pi 3`, `Costmap`) và nút **`📡 Bật/Tắt Lidar`** ngay trên giao diện.

### Bước 4 — Tắt xe & trả Wi-Fi máy khách về mạng thường
1. Tắt nguồn Pi an toàn trước khi ngắt pin (nếu cần):
   ```bash
   ssh agv_robot@192.168.60.10 "sudo shutdown -h now"
   ```
2. Tắt Hotspot để máy khách vào lại Wi-Fi Internet bình thường:
   ```bash
   ./hotspot_off.sh
   ```

---

## 3. Dùng máy Windows / macOS làm Hotspot (nếu không dùng máy Ubuntu)
Bật Mobile Hotspot trên máy tính với đúng thông số:
- **Tên Wi-Fi (SSID):** `AGV_Robot_Net`
- **Mật khẩu:** `agv12345678`
- **Băng tần:** **2.4 GHz** *(bắt buộc cho Raspberry Pi 3)*
- **Dải IP:** nếu Hotspot Windows dùng dải khác `192.168.60.x`, vẫn có thể đặt IP máy khách `192.168.60.1` hoặc xem IP của `raspberrypi` rồi mở `http://<IP_Pi>:8080`.

---

## 4. Thông số kỹ thuật & Sơ đồ đấu dây thực tế

- **Tài khoản Pi:** `agv_robot` | **IP qua Hotspot:** `192.168.60.10` | **Web UI:** `:8080` | **ROS Master:** `:11311`
- **Cổng thiết bị trên Pi:** Arduino Nano = `/dev/ttyUSB0` (`115200 baud`, Old Bootloader `57600`) | Lidar LDS-006 = `/dev/ttyAMA0` (`115200 baud`)
- **Cơ khí & hiệu chuẩn:** `D = 6.5 cm`, rộng bánh `2.5 cm`, `wheel_base = 21.0 cm`, trục sau → bánh đa hướng `18.5 cm`, Lidar `x = +10.5 cm`, cao sàn `14.5 cm`, `laser_yaw = 180°`, `ticks_per_rev = 477.35`, độ phân giải `0.02 m/ô`, PID `50 Hz`, Watchdog `500 ms`.

| Linh kiện | Chân kết nối trên Arduino Nano | Ghi chú |
|---|---|---|
| **Encoder Trái** | `A = D2 (INT0)`, `B = D4` | Đảo dấu trong code (`Tiến = +`) |
| **Encoder Phải** | `A = D3 (INT1)`, `B = D11` | `Tiến = +` |
| **L298N – Bánh Trái** | `ENB = D5 (PWM)`, `IN4 = D6 (Tiến)`, `IN3 = D7 (Lùi)` | Kênh B |
| **L298N – Bánh Phải** | `ENA = D10 (PWM)`, `IN2 = D8 (Tiến)`, `IN1 = D9 (Lùi)` | Kênh A |
| **INA219 (I2C)** | `SDA = A4`, `SCL = A5` (`0x40`) | Đo điện áp & dòng `5 Hz` |

- **Nạp lại Firmware Arduino Nano (nếu thay bo Nano mới):** chạy `./flash_nano_via_pi.sh` trong `03_Firmware_Arduino_Nano/`.
- **Gỡ sạch RViz khỏi máy khách (nếu không dùng nữa):** xóa `~/.local/agv_rviz_env` và `~/Desktop/AGV_RViz.desktop`.
