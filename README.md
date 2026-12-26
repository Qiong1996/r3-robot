# Xe R3: robot xích tự lập bản đồ, tự đi trong nhà, điều khiển bằng web và giọng nói

Xe xích nhỏ chạy **ROS 2 Jazzy** trên **Raspberry Pi 5**:
- tự vẽ bản đồ ngôi nhà bằng camera độ sâu **Intel RealSense D430**, có thể thêm lidar **RPLIDAR S1**;
- tự tìm đường và né vật cản bằng **Nav2**;
- điều khiển qua trang web trên điện thoại, qua giọng nói với **Xiaozhi AI**, hoặc bằng tay khiển RC ExpressLRS.

Mã nguồn mở theo giấy phép [MIT](LICENSE). Tài liệu viết bằng tiếng Việt.

<p align="center"><img src="docs/anh/r3_nghieng.jpg" width="720" alt="Xe R3: camera RealSense D430 ở mũi, khối pin và mạch xếp tầng phía sau"></p>

> ⚠️ Đây là dự án tự làm, đang phát triển. Lần đầu chạy hãy **kê xích lên khỏi mặt đất**. Luôn có người trông khi xe tự đi, nhất là khi trong nhà có trẻ nhỏ, thú cưng hoặc cầu thang.

---

## Chức năng

| Nhóm | Xe làm được gì |
|---|---|
| **Lập bản đồ** | Vẽ bản đồ bằng `slam_toolbox` từ D430 (hoặc lidar S1). **Tự lưu** bản đồ và vị trí xe: tắt máy ở đâu, bật lại vẫn nhớ chỗ đó. Ghi qua file tạm nên mất điện giữa chừng không hỏng bản cũ. |
| **Tự khám phá** | Tự đi tới các vùng chưa biết trên bản đồ (frontier) cho tới khi vẽ xong cả nhà, xong thì tự lưu. Có thể bật ngay khi vừa bật nguồn. |
| **Tự đi tới điểm** | Bấm lên bản đồ trên web, hoặc lưu tên chỗ ("bếp", "phòng khách") rồi gọi xe tới. |
| **Né vật cản** | Dùng toàn bộ ảnh độ sâu D430 (không chỉ 1 dòng quét) để thấy chân bàn, chân người, vật thấp. Có lidar thì thấy được cả 360° và phía sau. Vật gần hơn 30 cm thì không cho tiến, áp dụng cho **mọi** nguồn lệnh. |
| **Hàng rào ảo** | Vẽ đường cấm trên web (cửa ra ban công, chân cầu thang…). Nav2 không lập đường đi xuyên qua, xe dừng trước hàng rào. |
| **Chống lạc vị trí** | Lúc tắt máy mà xe bị bê sang chỗ khác: xe so điểm quét với bản đồ cũ, chưa khớp thì không ghi đè bản đồ. Có nút **Tự tìm vị trí** (xe quay một vòng để dò lại). |
| **Đi lang thang** | Tự chạy quanh nhà và né vật cản, không cần bản đồ. |
| **Trang web** | Bản đồ trực tiếp, vị trí xe, điểm quét, camera độ sâu tô màu, lái tay, nút **DỪNG XE**, vẽ hàng rào, lưu chỗ, lưu bản đồ. Mở trên điện thoại: `http://<IP của Pi>:8000`. |
| **Giọng nói (Xiaozhi AI)** | Nói "đi khám phá nhà", "tới bếp", "dừng lại", "pin còn bao nhiêu"… Xiaozhi còn đọc tin tức, tìm kiếm web, xem thời tiết. Có chế độ **tự bắt chuyện** khi rảnh, và giờ yên lặng ban đêm. |
| **Tay khiển RC** | Lái như drone bằng tay khiển ExpressLRS (ví dụ RadioMaster AX12), có ARM / DISARM. Công tắc 3 nấc chuyển lái tay / lang thang / khám phá. Mất sóng thì dừng. Điện áp pin hiện trên màn hình tay khiển. |
| **An toàn** | Giới hạn tốc độ. Lùi chậm và ngắn khi không có lidar (không thấy phía sau). Mất lệnh 0,5 s thì dừng. Có lệnh dừng khẩn cấp `/r3/estop`. Cảnh báo pin yếu. |
| **Chạy khi bật nguồn** | Dịch vụ systemd tự khởi động. Lệnh tắt `r3` để xem trạng thái, xem lỗi, đổi chế độ, bật/tắt lidar, quản lý bản đồ, hiệu chỉnh quãng đường và góc quay. |

## Hình ảnh

| | |
|---|---|
| <img src="docs/anh/r3_truoc.jpg" width="360" alt="Mặt trước: D430 gắn thấp ở mũi xe"> | <img src="docs/anh/r3_ben.jpg" width="360" alt="Bên hông: xích, khối mạch xếp tầng"> |
| Mặt trước: D430 gắn thấp ở mũi xe (cao khoảng 5,5 cm) | Bên hông. Phía sau là trang web đang vẽ bản đồ |
| <img src="docs/anh/r3_mach.jpg" width="360" alt="Khối mạch: pin 18650 ở dưới, các tầng mạch và Raspberry Pi 5 ở trên"> | <img src="docs/anh/r3_gam.jpg" width="360" alt="Gầm xe: 2 động cơ WHEELTEC MG513P30 12V có encoder"> |
| Khối mạch xếp tầng: hộp pin 18650 ở dưới, mạch điều khiển và Raspberry Pi 5 ở trên, nút nguồn trên nắp | Gầm xe: 2 động cơ **WHEELTEC MG513P30 12 V** có encoder, dây encoder đi lên qua lỗ giữa |

## Linh kiện cần để lắp

Xem đầy đủ trong **[LINH_KIEN.md](LINH_KIEN.md)**: danh sách, cách đấu dây, nguồn điện. Tóm tắt:

| Bắt buộc | Tùy chọn |
|---|---|
| Khung xe xích R3, 2 động cơ có encoder (MG513) | Lidar **RPLIDAR S1** |
| **Waveshare General Driver for Robots** (ESP32) | Bo **Xiaozhi AI** (ESP32-S3) |
| **Raspberry Pi 5** (4 GB trở lên) + thẻ nhớ / SSD | Con thu **ExpressLRS** + tay khiển RC |
| **Intel RealSense D430** (bản có mạch USB) hoặc D435 | |
| Pin Li-ion **3S** + nguồn **5 V 5 A** cho Pi | |

## Cài đặt nhanh

Trên Pi 5 đã cài **Ubuntu 24.04** và **ROS 2 Jazzy** (`ros-jazzy-desktop` hoặc `ros-jazzy-ros-base`):

```bash
git clone https://github.com/Qiong1996/r3-robot.git ~/r3_nav
bash ~/r3_nav/install.sh            # cài gói ROS, quyền USB D430, driver lidar, build ~/r3_ws
source ~/.bashrc
```

Chạy thử từng phần (kê xích lên):

```bash
ros2 launch r3_robot bringup.launch.py   # driver + D430 + /scan
ros2 topic echo /battery_voltage --once  # điện áp pin
ros2 launch r3_robot slam.launch.py      # lập bản đồ + web
ros2 launch r3_robot nav.launch.py       # lập bản đồ + tự đi (bấm lên bản đồ trên web)
```

Cho xe tự chạy mỗi khi bật nguồn:

```bash
bash ~/r3_nav/system/install_autostart.sh
r3 start
r3          # xem danh sách lệnh
```

Hướng dẫn chi tiết (hiệu chỉnh, lidar, Xiaozhi, bản đồ) ở **[HUONG_DAN.md](HUONG_DAN.md)**.

## Cấu trúc thư mục

```
install.sh                  cài một lần trên Pi
HUONG_DAN.md                hướng dẫn dùng chi tiết
LINH_KIEN.md                linh kiện, đấu dây, nguồn
r3_robot/                   gói ROS 2 (ament_python)
  r3_robot/driver.py          ROS 2 <-> General Driver (JSON UART): /cmd_vel, /odom, pin, chặn vật cản
  r3_robot/obstacle.py        khoảng cách vật cản từ ảnh độ sâu D430
  r3_robot/lidar_guard.py     vật cản trước / sau từ lidar S1
  r3_robot/explorer.py        tự khám phá (frontier + Nav2)
  r3_robot/wander.py          đi lang thang né vật cản
  r3_robot/fence.py           hàng rào ảo -> lớp cấm của Nav2
  r3_robot/mapkeeper.py       tự lưu / nạp lại bản đồ và vị trí, chống hỏng bản đồ
  r3_robot/relocal.py         dò lại vị trí trên bản đồ đã lưu
  r3_robot/brain.py           "ý chí" của xe: khi nào Xiaozhi tự nói / tự làm
  r3_robot/rc_crsf.py         tay khiển ExpressLRS (CRSF)
  r3_robot/calib.py           hiệu chỉnh quãng đường / góc quay
  r3_robot/depth_viz.py       tô màu ảnh độ sâu để xem trên web
  config/                     nav2.yaml, slam.yaml, r3_driver.yaml, cây hành vi Nav2
  launch/                     bringup / slam / nav / web
  web/index.html              trang điều khiển
system/                     dịch vụ systemd, lệnh tắt `r3`, file cấu hình mẫu r3.env.mau
xiaozhi/                    MCP server cho Xiaozhi (r3_mcp.py) + lời nhắc vai trò
```

## Giấy phép và mã của bên khác

- Mã trong kho này: **MIT**, xem [LICENSE](LICENSE).
- `install.sh` **tải về lúc cài**, không đóng gói sẵn trong kho: các gói ROS 2 (slam_toolbox, Nav2, realsense2_camera, rosbridge…), [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) của Slamtec, [roslibjs](https://github.com/RobotWebTools/roslibjs) và luật udev của [librealsense](https://github.com/IntelRealSense/librealsense). Mỗi gói giữ giấy phép riêng của nó.
- Cầu nối Xiaozhi dùng `mcp_pipe.py` từ [78/mcp-calculator](https://github.com/78/mcp-calculator), không có trong kho này. Tải riêng theo [HUONG_DAN.md](HUONG_DAN.md).
- Giao tiếp với General Driver theo tài liệu lệnh JSON công khai của Waveshare (firmware `ugv_base_general`).

## Đóng góp

Báo lỗi hoặc góp ý qua mục **Issues**. Gửi sửa đổi qua **Pull request**. Khi báo lỗi, gửi kèm kết quả `r3 kiemtra` và `r3 loi`, nhớ xóa địa chỉ IP và tên Wi-Fi nếu có.
