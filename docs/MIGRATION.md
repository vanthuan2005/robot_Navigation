# Phạm vi tách dự án

Nguồn là working tree tại thời điểm tách, gồm các bản sửa chưa commit. `migration_manifest.json` ghi tên tệp gốc và SHA256 trước biến đổi; đây là dữ liệu truy xuất nguồn, không phải đường dẫn mà runtime cần đọc.

## Giữ và thích nghi

- UART binary, CRC/COBS, sequence/session, HostPolicy, MCU clock v2, exclusive serial và tách publication.
- Bộ tích phân C++: giữ toán học encoder, timestamp integer, wrap counter, covariance, watchdog, chốt unknown motion và executor tách biệt. Loại phần tính gyro/IMU và nhánh VO/Python khỏi package mới.
- URDF/mesh và mount camera danh định; thay package URI thành rn_description.
- Nav2, BT không có Spin/BackUp, giới hạn vận tốc và vòng collision/safety.
- Panel RViz, TF authority monitor, các test wire/MCU/clock liên quan.
- Firmware ESP32 làm bản tham chiếu khớp giao thức; chưa flash. Firmware còn hỗ trợ RECORD để giữ tương thích PS3/board hiện tại; host điều hướng mới không chạy recorder và trả lỗi cho yêu cầu ghi dữ liệu.

## Viết mới hoặc tách lại

- RuntimeConfig đọc 4 YAML, sinh cùng một dải scan/costmap; không có dependency sqlite/RTAB-Map.
- Manual anchor theo từng phiên, tính với odometry hiện tại; không cần encoder luôn ở gốc khi chọn pose.
- Supervisor dùng scalar depth health, scan diagnostics riêng từng nguyên nhân và kiểm tra lifecycle tại robot. Mất laptop không làm hết lease chuyển động.
- Bringup cảm biến/map trước, Nav2 sau pose; không include launch RECORD.
- CLI build/check/start/view/stop/deploy, Dockerfile và mẫu systemd theo project root mới.

## Để ngoài runtime

Không chuyển build/install/log/runtime/backup/bag/database và kết quả ảnh/point cloud cũ. Không có package robot_mapping, robot_map_localization, RTAB-Map, VO, EKF, IMU odometry hoặc Gazebo trong bộ chạy Nano mới. Mô phỏng kiểm thử dùng UART PTY và ảnh depth giả lập; có thể bổ sung Gazebo trên laptop sau.

## Trạng thái thực nghiệm

Mã gốc đã có thử encoder theo dõi riêng 3 phút và test chặn publication. Những số liệu đó không được dùng làm nghiệm thu phần cứng của repo mới. Repo mới được build/test cách ly trên laptop; chưa thay dịch vụ Jetson, chưa thử chuyển động hoặc flash firmware ở đợt tách này.

Lần áp dụng lên robot cần dừng stack cũ, build ARM từ nguồn mới, kiểm tra nguồn TF/UART/camera, chọn pose mới và đo khi đứng yên rồi mới thử đích gần với nút dừng tại robot. Lỗi gián đoạn xử lý 3,75 giây trước đây chưa có bằng chứng xác định hết nguyên nhân gốc.

## Sửa tham chiếu image kế thừa

Hướng dẫn build ban đầu đã để sót tag base localization cũ. Tag đó kế thừa RTAB/VO dù launch rn_* không sử dụng, nên đã đổi ví dụ sang base camera. Dockerfile mặc định bắt đầu từ ros:humble-ros-base và chỉ liệt kê các dependency cần cho encoder/depth/Nav2. Nội dung base camera tùy chỉnh trên Jetson chưa được kiểm chứng trong đợt này. Hồ sơ map_origin.json được giữ để truy xuất nguồn gốc bản đồ, không phải cấu hình định vị runtime.
