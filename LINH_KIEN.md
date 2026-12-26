# Linh kiện, đấu dây và nguồn cho xe R3

Danh sách này lấy theo những gì mã nguồn thực sự dùng (cổng, giao tiếp, thông số trong `config/` và `install.sh`). Giá và nơi mua thay đổi theo thời điểm, nên không ghi ở đây.

## 1. Linh kiện bắt buộc

| # | Linh kiện | SL | Ghi chú |
|---|---|---|---|
| 1 | **Khung xe xích R3**, 2 động cơ DC giảm tốc **có encoder** (WHEELTEC MG513P30, 12 V) | 1 | Bản dùng khi viết code là khung R3 tiêu chuẩn, xem [ảnh gầm xe](docs/anh/r3_gam.jpg). Khung khác cũng được nếu là xe 2 bánh/xích vi sai có encoder: sửa `track_width` trong `config/r3_driver.yaml`. |
| 2 | **Waveshare General Driver for Robots** (ESP32, firmware `ugv_base_general`) | 1 | Điều khiển 2 động cơ, đọc encoder, đo điện áp pin. Pi gửi lệnh JSON qua UART 115200. Code chạy chế độ vòng kín PID theo encoder (`main_type: 3`). |
| 3 | **Raspberry Pi 5** | 1 | 4 GB chạy được. **8 GB** dư dả hơn khi bật cả SLAM, Nav2 và web. Kèm tản nhiệt có quạt (Active Cooler). |
| 4 | Thẻ microSD **32 GB+** (A2) hoặc SSD NVMe + mạch M.2 cho Pi 5 | 1 | Cài **Ubuntu 24.04** (bản cho Raspberry Pi) + **ROS 2 Jazzy**. SSD bền hơn khi xe ghi bản đồ liên tục. |
| 5 | **Intel RealSense D430** (bản có mạch USB) hoặc **D435 / D435i** | 1 | Gắn ở **mũi xe**, thấp khoảng 5,5 cm, nhìn thẳng. Vị trí mặc định trong code: trước tâm xe 0,14 m, cao 0,055 m (sửa `cam_x`, `cam_z` trong `launch/bringup.launch.py`). Cáp USB 3 ngắn, cắm **cổng USB 3 (màu xanh)** của Pi. |
| 6 | **Pin Li-ion 3S** (11,1–12,6 V), ví dụ 3 cell 18650 + mạch bảo vệ (BMS) | 1 | Cấp cho General Driver và động cơ. Code báo **PIN YẾU dưới 10,6 V**. Dưới mức này, sụt áp khi động cơ kéo có thể làm ESP32 hoặc Pi khởi động lại. |
| 7 | **Nguồn 5 V – 5 A cho Pi 5** | 1 | Lấy từ pin 3S qua mạch hạ áp 5 V **≥ 5 A** (cổng USB-C hoặc chân 5 V GPIO), hoặc dùng mạch UPS 3S cho Pi. Kiểm tra mạch ra được 5 V 5 A trước khi mua. Thiếu dòng thì Pi tự khởi động lại khi D430 và Nav2 chạy nặng. Không lấy nguồn Pi từ cổng 5 V nhỏ của mạch điều khiển động cơ. |
| 8 | Công tắc nguồn, đầu nối (XT30/XT60 hoặc tương đương), cầu chì nhỏ cho nhánh pin | 1 bộ | |
| 9 | Dây UART 3 sợi (Dupont/JST), ốc M2.5/M3, trụ đồng, tấm đế (nhựa in 3D, mica…) | 1 bộ | Đế gắn Pi, D430, pin: tự thiết kế theo khung. Cách xếp tầng trên xe mẫu: xem [ảnh khối mạch](docs/anh/r3_mach.jpg). |

## 2. Linh kiện tùy chọn

| Linh kiện | Dùng để | Ghi chú |
|---|---|---|
| **RPLIDAR S1** (kèm bộ USB-UART CP2102) | Quét 360°, xa hơn D430 nhiều. Xe được lùi khi phía sau trống. Bản đồ đẹp và định vị chắc hơn. | Code đang hỗ trợ **S1** (`r3 lidar s1`). `install.sh` tạo tên cố định `/dev/rplidar` cho bộ CP2102 (10c4:ea60). Lidar khác của Slamtec (S2, A2, C1…) cần sửa tham số trong `launch/bringup.launch.py`: chưa thử. Gắn chỗ cao, không bị cột camera hoặc dây che. |
| **Bo Xiaozhi AI** (ESP32-S3, có mic + loa) | Điều khiển xe bằng giọng nói qua xiaozhi.me (MCP). Đọc tin tức, thời tiết, tìm kiếm. | Ra lệnh bằng giọng nói (MCP) dùng được với firmware Xiaozhi thường. Chế độ **tự bắt chuyện** (`R3_PROACTIVE=1`) cần firmware Xiaozhi có sửa để hỏi Pi qua `http://<pi>:8090/xz/poll`: firmware này **không có trong kho**. |
| **Con thu ExpressLRS 2.4 GHz** (ra CRSF) + **tay khiển ELRS** (ví dụ RadioMaster AX12) | Lái tay như drone, chuyển chế độ bằng công tắc, xem pin trên tay khiển. | Cấp 5 V cho con thu. Kênh mặc định: CH5 = ARM, CH6 = đảo chiều (lùi), CH7 = chế độ 3 nấc. |

## 3. Đấu dây

### Pi 5 ↔ General Driver (bắt buộc)

| Pi 5 (chân GPIO) | General Driver | Ghi chú |
|---|---|---|
| GPIO14 / TXD (chân **8**) | RX | Mức logic 3,3 V |
| GPIO15 / RXD (chân **10**) | TX | |
| GND (chân **6**) | GND | **Bắt buộc nối chung GND** |

Trên Pi, cổng này là `/dev/ttyAMA0` (`port` trong `config/r3_driver.yaml`). Nếu không thấy `/dev/ttyAMA0`, thêm dòng `dtparam=uart0=on` vào `/boot/firmware/config.txt` rồi khởi động lại.

Động cơ và encoder cắm vào đúng cổng trên General Driver theo tài liệu của Waveshare. Nếu bấm **Tiến** mà xe chạy lùi, đặt `invert_forward: true`.

### Con thu ExpressLRS (tùy chọn)

| Pi 5 | Con thu ELRS |
|---|---|
| GPIO4 / TX UART2 (chân **7**) | RX |
| GPIO5 / RX UART2 (chân **29**) | TX |
| 5 V (chân 2 hoặc 4) | 5 V |
| GND | GND |

`system/install_autostart.sh` tự thêm `dtoverlay=uart2-pi5` để có `/dev/ttyAMA2`. Cần khởi động lại Pi một lần.

### USB

- **D430** → cổng **USB 3** của Pi.
- **RPLIDAR S1** → cổng USB bất kỳ, qua bộ CP2102 đi kèm. Kiểm tra bằng `ls -l /dev/rplidar`.

### Xiaozhi

Không cần dây tín hiệu: bo Xiaozhi và Pi nối chung mạng Wi-Fi. Nguồn cho bo Xiaozhi lấy 5 V (USB) từ nguồn 5 V của xe hoặc pin riêng.

## 4. Sơ đồ nguồn gợi ý

```
Pin Li-ion 3S (11,1–12,6 V)
  ├─ công tắc + cầu chì ─┬─> General Driver ──> 2 động cơ MG513
  │                      └─> mạch hạ áp 5 V ≥ 5 A ──> Raspberry Pi 5 ──> D430 (USB 3), RPLIDAR S1 (USB)
  └─ (GND chung cho tất cả)                                    └─> con thu ELRS (5 V từ Pi)
```

## 5. Đo rồi sửa sau khi lắp

| Thông số | File | Cách đo |
|---|---|---|
| `track_width` | `config/r3_driver.yaml` | Khoảng cách tâm hai xích (m) |
| `linear_scale`, `angular_scale` | tự ghi vào `~/r3_calib.yaml` | `r3 calib thang` (đi đúng 1 m) và `r3 calib quay` (quay đúng 1 vòng) |
| `cam_x`, `cam_z` | `launch/bringup.launch.py` | Vị trí D430 so với tâm xe (m) |
| `R3_LIDAR_X/Z/YAW`, `R3_BODY_*` | `system/r3.env` (chép từ `r3.env.mau`) | Vị trí lidar, kích thước thân xe. Xem mục Lidar trong [HUONG_DAN.md](HUONG_DAN.md) |
