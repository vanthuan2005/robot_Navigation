# robot_Navigation

Dự án ROS 2 Humble dành riêng cho robot thật: **encoder-only + depth scan + Nav2 chạy trên Jetson Nano**. Laptop hiển thị RViz, chọn vị trí ban đầu và gửi đích. Mất laptop không tự hủy đích Jetson đã nhận; nút dừng vật lý tại robot và watchdog MCU vẫn là các đường dừng độc lập.

Mã được trích có chọn lọc từ working tree hiện tại của dự án trước, sau đó tách thành 8 package `rn_*`. Không cần đọc mã, build tree hoặc database RTAB-Map từ dự án cũ. Danh sách nguồn và SHA256 lúc trích ở [docs/migration_manifest.json](docs/migration_manifest.json).

## Thành phần

| Package | Trách nhiệm |
|---|---|
| `rn_base` | Một chủ UART binary; đọc encoder/PS3, gửi heartbeat và vận tốc; tách publish ROS khỏi vòng UART |
| `rn_odometry` | Encoder C++; clock MCU model 2, phát `/odometry/filtered` và `odom → base_footprint`; hai executor độc lập |
| `rn_sensors` | Kiểm tra depth/CameraInfo; không có VO, RGB hay đường xử lý IMU |
| `rn_description` | URDF, mesh robot, vị trí lắp camera |
| `rn_navigation` | Nav2, behavior tree và cấu hình RViz |
| `rn_safety` | Quyền AUTO, chốt lỗi, kiểm tra nguồn TF và gốc bản đồ theo phiên |
| `rn_bringup` | Launch cảm biến, phần mềm Jetson và giao diện laptop; kích hoạt Nav2 sau pose |
| `rn_rviz` | Panel AUTO/DỪNG/Xóa lỗi |

```text
ESP32 → UART → encoder odometry → /odometry/filtered + odom → base_footprint
Depth 424×240 @15 → /scan (0,2–6 m) → costmap + Collision Monitor
RViz 2D Pose Estimate + odometry hiện tại → map → odom cố định theo phiên
/map → SmacPlanner2D → RPP → smoother → collision check → supervisor → ESP32
```

Scan và giới hạn marking/raytrace costmap cùng lấy dải đo từ `config/sensors.yaml`. Local costmap vẫn là cửa sổ 3 × 3 m; phạm vi 6 m không mở rộng kích thước lưới này. Global costmap sử dụng bản đồ đầy đủ. Độ chính xác depth ở 6 m chưa được nghiệm thu trên robot thật.

## Cấu hình duy nhất

- [config/robot.yaml](config/robot.yaml): hình học, giới hạn 0,10 m/s, 0,25 rad/s và mount camera danh định.
- [config/sensors.yaml](config/sensors.yaml): J50 `/dev/ttyS0`, binary 460800 baud, depth và scan.
- [config/navigation.yaml](config/navigation.yaml): Nav2 và watchdog encoder.
- [config/deployment.yaml](config/deployment.yaml): ROS domain, đường dẫn Jetson, image và profile DDS từng máy.
- [maps/active](maps/active): YAML, PGM và manifest checksum; không cần `.db`.

`docs/map_origin.json` lưu nguồn gốc bản đồ đã dựng trước đây nên còn tên `rtabmap.db`. Đây là hồ sơ lịch sử; runtime không đọc tệp database đó và không chạy RTAB-Map.

`runtime/` chỉ chứa tham số ROS sinh ra, chẩn đoán và thông tin phiên. Pose được ghi để đối chiếu, **không bao giờ tự nạp lại**. Mỗi phiên mới phải chọn lại vị trí/hướng thật.

Kiểm tra cấu hình và map, chưa mở thiết bị:

```bash
cd /home/user/Downloads/robot_Navigation
./tools/robot check
```

Host cần Docker, nhóm `docker` và `python3-yaml` cho CLI. Hình học firmware tham chiếu được sinh bằng `./tools/generate-geometry --write-reference`; công cụ này chỉ ghi header, không flash board. Thay hình học cần đồng bộ và hiệu chuẩn cả MCU lẫn host.

Thay IP/interface trong `deployment/dds/*.xml` theo mạng thực tế; địa chỉ đang lưu là mạng đã dùng ở dự án trước.

## Build trên laptop

### Đổi Wi-Fi/hotspot

`config/wifi.json` chứa SSID và interface từng máy. Tên SSID phân biệt chữ
hoa/thường và dấu cách; `Hihi` khác `Hi Hi`. Mật khẩu không nằm trong Git:
`tools/wifi connect` đọc file `password_file` trong cấu hình (quyền `600`) hoặc hỏi
mật khẩu trực tiếp nếu file chưa có. Sau khi kết nối thành công, NetworkManager
lưu profile theo `connection_name` và bật tự kết nối. Lệnh chỉ chạy khi các container RN
trên máy đó đã dừng.

Mạng hiện tại là `A10-211`, cả hai máy dùng DHCP. Peer DDS và SSH được đặt theo
địa chỉ laptop `192.168.0.127`, Jetson `192.168.0.121`. Nếu router cấp IP khác,
cập nhật lại bằng lệnh `peers` bên dưới; không dùng các địa chỉ hotspot cũ.
Mật khẩu A10-211 có thể dùng profile NetworkManager đã lưu qua lệnh `repair`;
không đưa mật khẩu vào Git. Công cụ lưu cấu hình IPv4 trước khi sửa ở
`runtime/wifi-ipv4-before-repair.json`.

Dừng phiên robot và viewer trước khi đổi mạng. Trên từng máy chạy:

```bash
./tools/wifi connect --role jetson  # chạy trực tiếp trên Jetson
./tools/wifi connect --role laptop # chạy trên laptop
```

SSH có thể mất kết nối khi đổi Wi-Fi. Dùng terminal trực tiếp trên Jetson để
xem địa chỉ mới qua `ip -brief address`. Khi hai máy cùng ở hotspot, trên laptop
cập nhật IP thực tế (thay các địa chỉ ví dụ):

```bash
./tools/wifi peers --laptop-ip 192.168.43.10 --jetson-ip 192.168.43.20
./tools/robot deploy --apply
```

Nếu Jetson tự quay về Wi-Fi cũ sau khi rớt hotspot, giữ LAN để quản trị, dừng
stack và chạy trên Jetson với tên profile NetworkManager thực tế:

```bash
sudo ./tools/wifi repair --role jetson --connection 'A10-211'
```

Lệnh này tắt tiết kiệm điện Wi-Fi, yêu cầu có IPv4, ưu tiên hotspot và tắt tự
kết nối các profile Wi-Fi khác. Không xóa profile, không thay cấu hình Ethernet.
Trạng thái tự kết nối cũ được lưu ở `runtime/wifi-repair-backup.json`; có thể
khôi phục từng profile bằng `sudo nmcli connection modify UUID
connection.autoconnect yes` nếu trước đó nó được bật.

Lệnh `peers` cập nhật SSH trong `config/deployment.yaml` và cả hai XML DDS;
không tự đoán địa chỉ DHCP. Nếu interface khác cấu hình, sửa `config/wifi.json`
trước. Hotspot phải cho phép các thiết bị liên lạc với nhau. Không cần build
lại image hoặc nạp ESP32; khởi động phiên mới và đặt lại pose sau khi đổi mạng.

Tạo image từ Dockerfile độc lập:

```bash
docker build -f deployment/Dockerfile --build-arg BUILD_ROLE=laptop -t rn-laptop:humble .
docker tag rn-laptop:humble rn-runtime:humble
./tools/robot build --role laptop
./tools/robot test --role laptop
```

Để dùng một image Humble đã có đầy đủ dependency khi phát triển, truyền `--image TEN_IMAGE` cho `build` và `test`. Workspace luôn mount ở `/workspace`; install trên laptop không được chuyển sang ARM.

Bản nguồn này đã được build/test trong image Humble có sẵn trên laptop. Dockerfile cài mới từ repository apt và bản ARM trên Nano chưa được kiểm chứng ở đợt tách dự án này; xem [reports/verification.json](reports/verification.json).

## Chuẩn bị Jetson sau này

Lệnh sau **chỉ xem trước** đồng bộ mã; chưa đụng dịch vụ cũ:

```bash
./tools/robot deploy
```

Khi quyết định triển khai, dùng `./tools/robot deploy --apply`. Đích mặc định là `/mnt/data/robot_Navigation`, không phải workspace cũ. `build/install/log/runtime` được loại khỏi rsync.

Trên Jetson, chọn base Humble chỉ chứa camera/SDK tương thích với kernel/librealsense hiện tại. Ví dụ tag base camera của hệ thống trước là `robot-ros:humble-jetson`; cần kiểm tra nội dung image trên Jetson trước khi dùng. Các image navigation/localization cũ kế thừa thêm RTAB/VO nên không dùng làm base cho dự án này:

```bash
cd /mnt/data/robot_Navigation
docker build -f deployment/Dockerfile \
  --build-arg BASE_IMAGE=robot-ros:humble-jetson \
  --build-arg BUILD_ROLE=jetson --build-arg INSTALL_REALSENSE=false \
  -t rn-runtime:humble .
docker tag rn-runtime:humble rn-sensors:humble
./tools/robot build --role jetson
```

`INSTALL_REALSENSE=false` giữ SDK/driver trong base camera; không tự thay SDK trên Nano. Các tag image có thể đổi trong `config/deployment.yaml`.

Mẫu udev ở `deployment/99-rn-camera.rules`; chỉ cài ở bước triển khai nếu cần quyền truy cập camera. CLI thêm nhóm của thiết bị vào container, không chạy toàn bộ stack với `--privileged`.

Có mẫu systemd, nhưng chưa được cài hay enable:

```bash
./tools/render-service --root /mnt/data/robot_Navigation --user rbslam \
  --output /tmp/rn-navigation.service
```

## Vận hành hai bước

Panel RViz có nút **Khởi động lại phiên** để thay hai lệnh `stop`/`start` trên
Jetson. Mở viewer bằng `./tools/robot view`; bộ điều khiển trên laptop dùng SSH
không mật khẩu theo `config/deployment.yaml` và vẫn nhận yêu cầu khi trạng thái
ROS của robot quá hạn. Nếu `jetson_ssh_fallback` trong `config/wifi.json` có cấu hình và dây LAN đang
thông, nút dùng đường quản trị LAN để tránh Wi-Fi chập chờn; không đổi đường
truyền DDS. Khi đang thực hiện, nút không nhận yêu cầu lặp; kết quả
hoặc lỗi SSH hiện ngay trên panel. Sau khi thành công, đặt lại **2D Pose Estimate**
và bật AUTO bằng tay. Nút không tự gửi đích hoặc bật AUTO. Nếu không SSH được
vào Jetson, nút báo lỗi và không tự thử lại. Nhật ký lần gần nhất nằm ở
`runtime/restart-session-last.json`. Không cần nạp ESP32 cho tính năng này.

Firmware mới hỗ trợ AUTO không cần kết nối/mở khóa PS3. Jetson chỉ bỏ điều kiện
này khi ESP32 quảng bá capability `CAP_PS3_OPTIONAL`; firmware cũ vẫn yêu cầu
PS3 như trước. Cần nạp firmware mới và cập nhật `rn_base`/`rn_safety` cùng nhau.
Tay cầm còn kết nối vẫn có thể giành quyền điều khiển bằng D-Pad/START và dừng
khẩn bằng X. Mất PS3 trong MANUAL vẫn dừng bánh. Dừng khẩn/lỗi động cơ vẫn chốt;
thao tác xác nhận tại robot bằng START giữ nguyên, không có xóa ESTOP từ RViz.
Các watchdog UART, odometry, depth/scan, TF và permit vẫn bắt buộc cho AUTO.

Sau khi dừng stack cũ một cách rõ ràng và xác nhận thiết bị:

1. Trên Jetson: `./tools/robot start --role jetson`.
2. Trên laptop: `./tools/robot view`.
3. Để robot đứng yên, thả cần PS3; chọn **2D Pose Estimate**, bấm vị trí và kéo đúng hướng đầu robot.
   Trước khi có anchor, robot/scan có thể chưa hiện trên bản đồ vì chưa có `map → odom`; panel vẫn hiển thị tình trạng cảm biến.
4. Gốc `map → odom` được tính từ pose map và pose odom hiện tại; không mặc định odom luôn bằng 0. Nav2 tự kích hoạt phần mềm sau khi pose được chấp nhận. **AUTO vẫn tắt**.
5. Khi các điều kiện bắt buộc sẵn sàng, nhấn AUTO rồi gửi đích gần.

Không có tìm định vị bằng quay, VO, RTAB-Map hoặc tự quay về hướng cuối đích. Vị trí chỉ dựa encoder và gốc đặt tay nên sai số tích lũy; cần hiệu chuẩn và nghiệm thu chạy thật.

Nếu lập/bám đường thất bại, Behavior Tree hủy `FollowPath` để bộ điều khiển
dừng, chờ 2 giây rồi lập đường lại. Mỗi goal có tối đa 18 lần thử lại (tổng 19
lượt); hết số lần vẫn thất bại thì hủy goal. Cơ chế áp dụng cho cả một đích và
chuỗi đích, không tự quay/lùi, không xóa costmap hoặc bật lại AUTO. DỪNG, hủy
goal và lỗi an toàn vẫn kết thúc quá trình phục hồi. Vật cản trong FrontStop
vẫn chặn vận tốc; chờ/thử lại không bảo đảm tìm được đường nếu lối bị chặn thật.

Dừng phần mềm mới trên Jetson:

```bash
./tools/robot stop --role jetson
```

Đóng RViz chỉ đóng viewer. Nếu đã có đích và AUTO hợp lệ, Jetson tiếp tục theo chính sách đã chọn. DỪNG trong RViz cần mạng để tới robot; nút dừng tại robot hoạt động độc lập.

Nếu odometry mất chuyển động hoặc đổi epoch/MCU boot, pose cũ hết hiệu lực. Không thể dùng Xóa lỗi để vượt qua `unknown_motion`; cần dừng, mở phiên mới và xác nhận vị trí thật.

## Chẩn đoán

```bash
./tools/robot status
./tools/diagnose --seconds 60
./tools/plot-continuity runtime/diagnostics/THOI_DIEM/continuity.csv
```

Chẩn đoán đọc dữ liệu encoder, odometry, scan, tuổi depth và lỗi UART; không subscribe ảnh raw hay phát vận tốc. HTML biểu đồ xem được offline trên laptop. Raw wheel/joint telemetry mặc định tắt; `/base/wheel_state_latest` và status vẫn chạy cho điều khiển.

## Kiểm chứng và giới hạn

- Python: giao thức wire/MCU, lease, clock drift, map checksum, cấu hình, anchor với odom khác 0 và mất laptop.
- C++: tích phân/quay/wrap, timestamp drift và chặn đầu ra 3,8 giây mà input tiếp tục.
- RViz: load plugin thật và thao tác nút qua dịch vụ ROS giả lập.
- Tích hợp: UART PTY + driver thật + encoder native + depth scan + Nav2 thật; kiểm tra pose, AUTO handshake, mất depth, NaN scan, TF trùng và mất encoder.

Mọi kiểm thử tích hợp chạy `--network none`, domain khác 42, UART PTY và ảnh giả lập. Không có lệnh nạp firmware hoặc chạy robot thật trong bộ test. Phần cứng, camera USB, độ chính xác 6 m và gián đoạn 3,75 giây trước đây vẫn cần nghiệm thu riêng; việc tách thư mục không chứng minh đã loại bỏ mọi nguyên nhân của lỗi đó.
