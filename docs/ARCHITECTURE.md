# Kiến trúc và hợp đồng vận hành

## Chủ sở hữu đầu ra

| Đầu ra | Chủ duy nhất |
|---|---|
| UART | `rn_base`; khóa flock trên character device |
| `/odometry/filtered`, `odom → base_footprint` | `rn_encoder_odometry` |
| `map → odom` | `rn_manual_anchor`, đúng một transform static theo phiên |
| TF thân robot/camera mount | `rn_robot_state`, `rn_camera_mount`, camera driver cho TF bên trong camera |
| `/cmd_vel_safe`, `/base/auto_permit` | `rn_supervisor` |
| PWM, vòng PID bánh, watchdog và PS3 | Firmware ESP32 |

TF monitor dùng publisher GID từ RMW, không suy nguồn TF từ tên endpoint. Nó kiểm tra cả map→odom và odom→base; static map→odom thứ hai, dynamic map→odom, static odom→base hoặc nhiều nguồn odom đều chặn quyền chạy. CLI probe TF và khóa UART trước khi mở stack mới.

## Khởi động

Camera chạy riêng. Stack Jetson mở UART, odometry, robot description, scan, giám sát và map server. Map server được lifecycle manager riêng kích hoạt để RViz có bản đồ trước khi biết pose robot. Hai manager điều hướng ban đầu không autostart.

`rn_manual_anchor` yêu cầu odometry mới, bánh đứng yên liên tục 2 giây, base IDLE/MANUAL và AUTO/permit đều tắt. Một PoseWithCovarianceStamped mới trong frame `map` được nhận từ `/initialpose`. Transform được tính:

```text
T_map_odom = T_map_base(selected) × inverse(T_odom_base(current))
```

Node giữ odometry session, epoch và boot MCU đã gắn với anchor. Nó không đổi tọa độ giữa phiên, không phát vận tốc và không tự nạp lại pose từ ổ đĩa. Khi nguồn đo mất chuyển động hoặc đổi tham chiếu, anchor bị chốt hết hiệu lực.

Sau anchor, `rn_navigation_start` kích hoạt controller/smoother/collision monitor trước, rồi planner/BT. BT cần action FollowPath của controller đã có. AUTO là thao tác riêng sau đó, thông qua permit mới và nonce được MCU ACK.

## Đường thực thi

UART đọc/heartbeat ở thread riêng; DDS wheel và status ở các worker process khác nhau. Status phụ/raw không giữ vòng đọc UART. Odometry C++ dùng hai SingleThreadedExecutor độc lập cho input/tích phân và publication. Các phần này vẫn chia sẻ tài nguyên DDS/kernel/CPU; không phải bảo đảm thời gian thực.

Clock MCU v2 giữ epoch sau startup, bù sai lệch tần số có giới hạn từ mẫu ít trễ. Bộ tích phân dùng timestamp đã bù, không dựng thêm clock 1 ms cố định. ROS clock jump được phân biệt bằng chênh elapsed ROS và elapsed steady; một khoảng callback nghỉ dài vẫn làm watchdog nguồn/đầu ra dừng nếu thiếu dữ liệu.

## Lease và lỗi

| Nguồn | Điều kiện mặc định |
|---|---|
| Timestamp encoder/odom | không đi trước >20 ms; tuổi tối đa 150 ms |
| MCU encoder receipt | watchdog 200 ms; interval tối đa 150 ms |
| Depth/CameraInfo | source age tối đa 300 ms |
| Scan | source age <250 ms, ≥70% tia hợp lệ, đúng 424 cột và dải đo |
| TF authority | báo cáo mới và đúng một chủ cho mỗi cạnh |
| Nav2 | các node bắt buộc active, trạng thái lifecycle còn mới |
| Laptop | chỉ hiển thị, không phải lease chuyển động |

Scan quá hạn, sai hình học, timestamp lặp và thiếu tia có mã lỗi riêng. Supervisor giữ first_fault cùng scan/odom/camera/TF. Mất dữ liệu làm thu hồi permit, phát vận tốc 0 và hủy action. Phục hồi dữ liệu không tự cấp AUTO.

Telemetry giao diện dùng best effort để tránh đợi ACK từ laptop trong đường điều khiển. Panel vô hiệu hóa nút khi trạng thái hiển thị quá hạn. Các watchdog MCU/driver không phụ thuộc timer GUI. Sensor/actuator safety vẫn cần thực nghiệm khi CPU bận và Wi-Fi yếu.

## Cấu hình và triển khai

Bốn YAML ở `config/` là đầu vào; tham số ROS trong `runtime/<session>/` được sinh từ đó. Hình học sinh geometry ID bằng đúng CRC32 của hợp đồng firmware cũ; base kiểm tra ID MCU thực tế trước khi cho phép AUTO.

Map YAML/PGM được ghim bằng manifest; kiểm tra toàn vẹn không cần mở database RTAB-Map. Thay cấu hình/map trong lúc chạy làm runtime mất sẵn sàng và cần phiên mới.

Các container `rn-camera`, `rn-navigation`, `rn-rviz` và service `rn-navigation` có tên riêng. Startup từ chối các container cũ có khả năng tranh thiết bị/TF. Script stop chỉ dừng tên `rn-*`; không tự gỡ hoặc sửa service của dự án trước.
