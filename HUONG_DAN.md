# Xe R3: lập bản đồ, tự đi, xem trên web

## Cài (một lần)
Pi 5 cài sẵn Ubuntu 24.04 + ROS 2 Jazzy. Linh kiện và đấu dây: xem [LINH_KIEN.md](LINH_KIEN.md).
```bash
git clone https://github.com/Qiong1996/r3-robot.git ~/r3_nav
bash ~/r3_nav/install.sh
source ~/.bashrc
```
Tự chạy khi bật nguồn: `bash ~/r3_nav/system/install_autostart.sh` rồi `r3 start`. Gõ `r3` để xem các lệnh.

## Chạy thử từng phần (kê xích lên khi thử lần đầu)
```bash
ros2 launch r3_robot bringup.launch.py        # driver + D430 + /scan
ros2 topic echo /battery_voltage --once        # điện áp pin
ros2 topic hz /scan                            # phải ~15 Hz
```

## Lập bản đồ + web
```bash
ros2 launch r3_robot slam.launch.py
```
Mở trình duyệt: `http://<IP của Pi>:8000`. Lái xe bằng nút trên web hoặc nói với Xiaozhi.

## Tự đi + né vật cản
```bash
ros2 launch r3_robot nav.launch.py
```
Bấm lên bản đồ trên web để chọn điểm đến. Nút **DỪNG XE** dừng ngay.

## Lưu bản đồ
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ban_do_nha
```

## Xiaozhi (tùy chọn)
Cài một lần:
```bash
git clone https://github.com/78/mcp-calculator.git ~/r3_xiaozhi
cd ~/r3_xiaozhi && python3 -m venv .venv && .venv/bin/pip install -r requirements.txt pyserial
cp ~/r3_nav/xiaozhi/r3_mcp.py ~/r3_xiaozhi/
nano ~/r3_xiaozhi/.env      # một dòng: MCP_ENDPOINT=<địa chỉ MCP lấy ở trang cấu hình agent trên xiaozhi.me>
```
`MCP_ENDPOINT` là **khóa riêng** của tài khoản Xiaozhi: không gửi cho ai, không đưa lên GitHub (`.env` đã nằm trong `.gitignore`).
Dán nội dung `xiaozhi/VAI_TRO_XIAOZHI.txt` vào ô Vai trò của thiết bị trên xiaozhi.me.

Khi đang chạy ROS, cầu nối MCP phải gửi lệnh qua ROS (không mở UART trực tiếp):
```bash
cd ~/r3_xiaozhi && R3_SERIAL=udp .venv/bin/python mcp_pipe.py r3_mcp.py
```

## Thông số cần đo rồi sửa
- `config/r3_driver.yaml`: `track_width` (khoảng cách tâm 2 xích, m), `linear_scale`, `angular_scale`.
- Vị trí D430: `ros2 launch r3_robot slam.launch.py` dùng `cam_x`, `cam_z` mặc định 0.14 / 0.055 m (mũi xe, cao 5,5 cm),
  sửa trong `launch/bringup.launch.py`.

## Lidar RPLIDAR S1 (tùy chọn)

Khi bật, `/scan` lấy từ lidar (360°, xa hơn D430 nhiều), D430 chuyển sang `/scan_cam`. Nav2 dùng cả hai: lidar cho tầm xa và phía sau, D430 cho vật thấp dưới mặt quét của lidar. Xe được phép lùi khi lidar thấy phía sau trống, không còn giới hạn 3 giây.

1. **Cài một lần:** chạy lại `bash ~/r3_nav/install.sh`. Bước 2b tải driver Slamtec `sllidar_ros2` và tạo tên cố định `/dev/rplidar` cho bộ USB đi kèm lidar.
2. **Lắp:** lidar ở chỗ cao, không bị cột camera hoặc dây che. Cắm dây USB của lidar vào Pi, kiểm tra bằng `ls -l /dev/rplidar`.
3. **Khai báo vị trí** trong `~/r3_nav/system/r3.env` (chép các dòng mẫu từ `r3.env.mau` nếu chưa có):
   - `R3_LIDAR_X`, `R3_LIDAR_Z`: tâm lidar so với tâm xe (m).
   - `R3_LIDAR_YAW`: góc xoay, đổi thành `3.14` nếu lắp ngược.
   - `R3_BODY_FRONT`, `R3_BODY_REAR`, `R3_BODY_HALF_WIDTH`: khoảng cách từ tâm xe tới mũi, tới đuôi và nửa bề ngang xe (m). Điểm quét nằm trong thân xe bị bỏ qua.
4. **Bật:** `r3 lidar s1`, tắt bằng `r3 lidar none`. Chạy tay thì thêm `lidar:=s1`:
   `ros2 launch r3_robot slam.launch.py lidar:=s1`
5. **Kiểm tra hướng (bắt buộc lần đầu):** kê xích lên, đặt hộp cách mũi xe 0,5 m, chạy
   `ros2 topic echo /r3/lidar_front_dist` → phải ra khoảng 0,5 trừ đi `R3_BODY_FRONT`.
   Nếu số đó lại hiện ở `/r3/rear_dist` thì lidar đang lắp ngược: đổi `R3_LIDAR_YAW` (0 ↔ 3.14).
   Trên web, điểm đỏ phải trùng tường thật.
6. `r3 kiemtra` có thêm `/scan_cam`, `/r3/rear_dist` và kiểm tra `/dev/rplidar`.

Bản đồ cũ lập bằng D430 vẫn dùng được. Lập lại bằng lidar (`r3 newmap`) sẽ cho bản đồ đẹp hơn và định vị chắc hơn.
