# AGV Robot — Xe Tự Hành Bánh Vi Sai ROS 1 Noetic (Raspberry Pi 3 + Arduino Nano + Lidar LDS-006)

Hệ thống robot tự hành 2 bánh vi sai tích hợp **PID vòng kín 50Hz**, **Odometry + INA219**, **SLAM (`gmapping`, 2 cm/ô)**, **Định vị (`AMCL` + Auto-Localize 1 chạm)**, **Lập quỹ đạo & Tránh vật cản thời gian thực (`move_base` + `DWA`)**, **Web Control Center** và **RViz 3D cô lập cho máy khách**.

---

## Cấu trúc thư mục

```text
AGV_robot/
├── README.md                              # Tổng quan & hướng dẫn chạy nhanh
├── docs/
│   ├── PLAYBOOK_DU_AN_MOI.md              # Sổ tay triển khai nhanh + các bài học lỗi thực tế cho dự án sau
│   ├── HUONG_DAN_KHACH_HANG.md            # Tài liệu vận hành bàn giao cho khách
│   └── Ke_Hoach_Do_An_Xe_Tu_Hanh_ROS1_Noetic.docx
├── arduino_nano/
│   ├── agv_pid_firmware/                  # Firmware chính: 50Hz PID + Feedforward + Watchdog 500ms + INA219
│   ├── hw_pin_check/                      # Firmware kiểm tra từng chân phần cứng (Encoder, L298N, I2C INA219)
│   ├── prebuilt/agv_pid_firmware.ino.hex  # File .hex đã biên dịch (ATmega328P Old Bootloader 57600)
│   └── flash_nano_via_pi.sh               # Lệnh nạp firmware từ xa qua Raspberry Pi
├── raspberry_pi/
│   ├── ros_ws_src/agv_diff/               # Gói ROS 1 Noetic (base driver, Web UI, Lidar calibrator, URDF, Nav 2cm/ô)
│   ├── tools/                             # Script test tự động động cơ/PID, bật/tắt an toàn Nano + Lidar
│   └── system_configs/                    # systemd autostart, dhcpcd per-SSID, dhcpcd.exit-hook, mẫu Wi-Fi
└── laptop_client/
    ├── hotspot_on.sh                      # 1 lệnh bật Hotspot 2.4GHz AGV_Robot_Net (192.168.60.1) & chờ Pi (192.168.60.10)
    ├── hotspot_off.sh                     # 1 lệnh tắt Hotspot trả Wi-Fi máy khách về mạng thường
    ├── setup_and_run_rviz.sh              # 1 lệnh cài cô lập RViz ROS 1 (không sudo, không đụng ROS 2) + tạo icon Desktop
    ├── agv_nav.rviz                       # Cấu hình RViz dựng sẵn (URDF 3D, Map, Costmap 2cm/ô, Vòng tròn 1.05m/1.30m)
    └── agv_rviz_dock.py                   # Bảng điều khiển PyQt5 đồng bộ 100% với Web Control Center
```

---

## Chạy nhanh (Quick Start)

### 1. Cài RViz cô lập trên máy khách Ubuntu (chỉ làm 1 lần, cần Internet, không cần `sudo`)
```bash
cd laptop_client
./setup_and_run_rviz.sh
```
*(Tự cài `ros-noetic-rviz` vào `~/.local/agv_rviz_env`, vá lỗi Mesa GLSL và tạo icon `AGV RViz Control` trên Desktop. Nếu chỉ dùng Web Map thì bỏ qua bước này.)*

### 2. Chạy hàng ngày qua Hotspot máy khách (không cần router / Internet)
```bash
cd laptop_client
./hotspot_on.sh          # Bật Hotspot AGV_Robot_Net (2.4GHz) -> Pi tự nối vào 192.168.60.10
```
- **Web Control Center:** mở trình duyệt `http://192.168.60.10:8080`
- **RViz 3D + Control Panel:** nháy đúp icon `AGV RViz Control` hoặc chạy `./setup_and_run_rviz.sh`
- **Tắt Hotspot khi xong:** `./hotspot_off.sh`

---

## Sơ đồ chân & thông số đã kiểm chứng

- **Cơ khí:** Đường kính bánh `6.5 cm`, rộng bánh `2.5 cm`, khoảng cách 2 bánh `21.0 cm`, trục sau → bánh đa hướng `18.5 cm`.
- **Lidar LDS-006 (`/dev/ttyAMA0`, `115200`):** `x = +10.5 cm`, cao mặt sàn `14.5 cm` (`z = +11.25 cm` so với `base_link`), `laser_yaw = 180°` (`3.14159 rad`).
- **Hiệu chuẩn:** `ticks_per_rev = 477.35` (tự hiệu chuẩn bằng Lidar, sai số tiến/lùi `0.6%`), PID `50 Hz`, Watchdog `500 ms`, SLAM & Costmap `0.02 m/ô`, vùng phát hiện vật cản tròn `R = 1.05 m` (`inflation = 0.25 m`).

| Linh kiện | Chân Arduino Nano | Ghi chú |
|---|---|---|
| **Encoder Trái** | `A = D2 (INT0)`, `B = D4` | Đảo dấu trong phần mềm (`Tiến = +`) |
| **Encoder Phải** | `A = D3 (INT1)`, `B = D11` | `Tiến = +` |
| **L298N – Bánh Trái** | `ENB = D5`, `IN4 = D6 (Tiến)`, `IN3 = D7 (Lùi)` | Kênh B của L298N |
| **L298N – Bánh Phải** | `ENA = D10`, `IN2 = D8 (Tiến)`, `IN1 = D9 (Lùi)` | Kênh A của L298N |
| **INA219 (I2C)** | `SDA = A4`, `SCL = A5` (`0x40`) | Đọc điện áp & dòng `5 Hz` |

Xem chi tiết quy trình tái sử dụng cho dự án mới tại [docs/PLAYBOOK_DU_AN_MOI.md](docs/PLAYBOOK_DU_AN_MOI.md) và hướng dẫn bàn giao khách hàng tại [docs/HUONG_DAN_KHACH_HANG.md](docs/HUONG_DAN_KHACH_HANG.md).
