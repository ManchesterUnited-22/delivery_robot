# ROBOT GIAO HÀNG TỰ HÀNH TRONG KHUÔN VIÊN TRƯỜNG HỌC

**Xây dựng và mô phỏng hệ thống bằng ROS 2, Gazebo Sim, thuật toán A* và DWA**

| Thông tin đồ án | Nội dung |
|---|---|
| Trường | [Tên trường] |
| Khoa / Bộ môn | [Tên khoa / bộ môn] |
| Học phần | [Tên học phần] |
| Giảng viên hướng dẫn | [Họ tên giảng viên] |
| Nhóm thực hiện | 4 thành viên |
| Repository | [delivery_robot](https://github.com/ManchesterUnited-22/delivery_robot) |

## Thành viên thực hiện

| STT | Họ và tên | MSSV | Phân công |
|:---:|---|---|---|
| 1 | Ngô Văn Lập | [MSSV] | [Nhiệm vụ] |
| 2 | Nguyễn Minh Huy | [MSSV] | [Nhiệm vụ] |
| 3 | Lê Thị Anh Mỹ | [MSSV] | [Nhiệm vụ] |
| 4 | Lê Bùi Trung Kiên | [MSSV] | [Nhiệm vụ] |

> **Hình 1. Tổng quan dự án.** Chèn ảnh toàn cảnh robot và khuôn viên trường học đang chạy trong Gazebo.
<!-- ![Tổng quan dự án](docs/images/overview.png) -->

## Mục lục

- [Lời mở đầu](#loi-mo-dau)
- [Chương 1. Giới thiệu đề tài](#chuong-1)
- [Chương 2. Công nghệ sử dụng](#chuong-2)
- [Chương 3. Thiết kế hệ thống và cấu tạo robot](#chuong-3)
  - [3.1. Kiến trúc hệ thống](#3-1)
  - [3.2. Linh kiện và cảm biến](#3-2)
  - [3.3. Giao tiếp ROS 2](#3-3)
- [Chương 4. Thuật toán và cơ chế hoạt động](#chuong-4)
  - [4.1. Bản đồ và đồ thị đường đi](#4-1)
  - [4.2. Thuật toán A*](#4-2)
  - [4.3. Làm mượt đường bằng Bézier](#4-3)
  - [4.4. Định vị và xử lý LiDAR](#4-4)
  - [4.5. Tránh vật cản và bám đường](#4-5)
  - [4.6. Thuật toán DWA và điều khiển Ackermann](#4-6)
  - [4.7. Điều phối nhiệm vụ và giao hàng](#4-7)
  - [4.8. Vật cản ngẫu nhiên và dừng an toàn](#4-8)
  - [4.9. Tối ưu hiệu năng](#4-9)
- [Chương 5. Triển khai hệ thống](#chuong-5)
  - [5.1. Cấu trúc mã nguồn](#5-1)
  - [5.2. Cài đặt và khởi chạy](#5-2)
  - [5.3. Luồng tích hợp](#5-3)
  - [5.4. Theo dõi và điều chỉnh](#5-4)
- [Chương 6. Giao diện và hoạt động thực tế](#chuong-6)
- [Chương 7. Kiểm thử và đánh giá](#chuong-7)
- [Chương 8. Kết luận và hướng phát triển](#chuong-8)
- [Tài liệu tham khảo](#tai-lieu)
- [Danh sách ảnh cần bổ sung](#danh-sach-anh)

---

<a id="loi-mo-dau"></a>
## Lời mở đầu

Robot tự hành đang được ứng dụng ngày càng nhiều trong vận chuyển, giao nhận hàng hóa và tự động hóa. Trong môi trường trường học, việc vận chuyển tài liệu, bưu phẩm và các vật dụng nhỏ giữa nhiều khu vực là một bài toán có thể áp dụng công nghệ robot để giảm thao tác thủ công.

Nhóm thực hiện đề tài **Robot giao hàng tự hành trong khuôn viên trường học** nhằm xây dựng một hệ thống có khả năng tự tìm đường đến các địa điểm giao hàng, phát hiện và tránh vật cản, điều khiển phương tiện di chuyển trên đường và dừng khi gặp khu vực không thể tiếp tục lưu thông.

Dự án sử dụng ROS 2 để kết nối các thành phần phần mềm, Gazebo Sim để mô phỏng robot và môi trường trường học, thuật toán A* để lập kế hoạch đường đi toàn cục và DWA để lựa chọn chuyển động cục bộ. Hệ thống được tổ chức thành một nhiệm vụ giao hàng liên tục, có hoạt ảnh giao nhận và thông báo trạng thái trên terminal.

Qua đề tài, nhóm vận dụng kiến thức lập trình, mô phỏng robot, xử lý dữ liệu cảm biến, thuật toán tìm đường và điều khiển tự động. Phiên bản hiện tại tập trung vào mô phỏng và kiểm thử phần mềm trước khi xem xét triển khai robot vật lý.

---

<a id="chuong-1"></a>
# CHƯƠNG 1. GIỚI THIỆU ĐỀ TÀI

## 1.1. Mục tiêu

Xây dựng robot giao hàng tự hành hoạt động trong bản đồ trường học với các mục tiêu:

- Tự động tìm tuyến đường từ kho đến các địa điểm giao hàng.
- Di chuyển trên mặt đường nhựa, ưu tiên hành lang bên phải trên đường chính.
- Rẽ trái, rẽ phải và bám đường theo mô hình xe Ackermann.
- Sử dụng LiDAR để phát hiện vật cản tĩnh và lựa chọn đường tránh khi cần.
- Thực hiện tuần tự hai lần giao hàng, có hoạt ảnh mở nắp và chuyển kiện hàng.
- Nhận biết đoạn đường bị chắn do thi công và dừng an toàn.
- Thay đổi vị trí vật cản ngẫu nhiên ở mỗi lần chạy để phục vụ kiểm thử.
- Quan sát toàn bộ quá trình thông qua Gazebo và terminal.

## 1.2. Quy trình hoạt động của dự án

Hệ thống chạy tự động một nhiệm vụ liên tục:

```mermaid
flowchart TD
    A["Xuất phát từ kho"] --> B["Di chuyển và tránh vật cản"]
    B --> C["Dừng giao hàng tại thư viện"]
    C --> D["Rẽ trái vào nhánh giảng đường"]
    D --> E["Dừng giao kiện hàng thứ hai"]
    E --> F["Đi qua vòng đường nội bộ"]
    F --> G["Phát hiện rào chắn thi công"]
    G --> H["Dừng xe và kết thúc nhiệm vụ"]
```

| Chặng | Địa điểm | Nhiệm vụ |
|---|---|---|
| 1 | Kho → Thư viện | Giao hàng cùng phía làn đang chạy |
| 2 | Thư viện → Giảng đường | Rẽ trái vào đường nhánh, giao hàng |
| 3 | Giảng đường → Đường chính | Tránh vật cản, dừng trước khu vực thi công |

Phiên bản hiện tại sử dụng vật cản tĩnh, không cần chọn kịch bản riêng. Sau khi giao xong hai kiện hàng và dừng trước rào, nhiệm vụ kết thúc. Robot chưa tự tìm đường quay lại kho.

## 1.3. Phạm vi triển khai

Đề tài triển khai mô phỏng phần mềm gồm robot tự hành, cảm biến, bản đồ, các thuật toán điều khiển và quy trình giao hàng. LiDAR và odometry là nguồn dữ liệu trực tiếp của bộ điều khiển. Camera, IMU và GPS được kết nối để cung cấp dữ liệu bổ sung; chưa được sử dụng trong thuật toán điều hướng hiện tại.

Các linh kiện vật lý ở Chương 3 được trình bày để giải thích cấu tạo và nguyên lý của robot thực tế tương ứng. Hình ảnh linh kiện là ảnh tham khảo bên ngoài, không phải bằng chứng nhóm đã chế tạo phần cứng.

---

<a id="chuong-2"></a>
# CHƯƠNG 2. CÔNG NGHỆ SỬ DỤNG

## 2.1. ROS 2

ROS 2 (Robot Operating System 2) là nền tảng phát triển phần mềm robot. Hệ thống được chia thành các node, mỗi node đảm nhận một chức năng và trao đổi thông tin thông qua topic.

Dự án sử dụng ba node chính:

| Node | Chức năng |
|---|---|
| `a_star_node` | Nhận yêu cầu đến địa điểm, tính đường đi và gửi danh sách waypoint |
| `dwa_node` | Nhận LiDAR, odometry, bám đường, tránh vật cản và phát lệnh vận tốc |
| `mission_node` | Điều phối từng chặng, giao hàng, kiểm tra trạng thái và kết thúc nhiệm vụ |

Các node sử dụng mô hình Publisher/Subscriber. Ví dụ, Gazebo gửi dữ liệu LiDAR qua topic `/scan`; DWANode nhận dữ liệu, xử lý và phát lệnh điều khiển lên `/cmd_vel`.

Các node của dự án sử dụng thời gian mô phỏng `/clock` để đồng bộ việc điều khiển và tiến trình giao hàng với Gazebo.

## 2.2. Gazebo Sim

Gazebo Sim là môi trường mô phỏng robot 3D, hỗ trợ mô hình vật lý, cảm biến, điều khiển và giao diện quan sát.

Trong dự án, Gazebo đảm nhiệm:

- Dựng trường học, đường giao thông, công trình, cây xanh và vật cản.
- Mô phỏng thân xe, bánh xe, hệ thống lái và chuyển động.
- Sinh dữ liệu LiDAR, odometry, camera, IMU và GPS từ mô hình.
- Nhận lệnh vận tốc để robot di chuyển.
- Hiển thị hoạt ảnh giao hàng và trạng thái của robot.

Mô hình robot được mô tả trong file `models/delivery_robot/delivery_robot.sdf`. Thế giới trường học được sinh tự động bởi `campus.py` dưới dạng SDF.

SDF (Simulation Description Format) là định dạng XML mô tả mô hình và thế giới mô phỏng. Các thẻ quan trọng gồm `model`, `link`, `joint`, `sensor`, `visual`, `collision`, `inertial` và `plugin`. Trong đó, visual dùng hiển thị, collision dùng mô tả hình học va chạm, joint liên kết các bộ phận và plugin thực hiện chức năng mô phỏng, điều khiển.

> **Hình 2.1.** Chụp cửa sổ Gazebo đang chạy bản đồ và robot, thấy rõ môi trường mô phỏng.
<!-- ![Gazebo Sim](docs/images/gazebo.png) -->

## 2.3. ROS–Gazebo Bridge

ROS và Gazebo dùng các kiểu message khác nhau. Package `ros_gz_bridge` thực hiện chuyển đổi dữ liệu giữa hai hệ thống.

- Từ Gazebo sang ROS 2: LiDAR, odometry, camera, IMU, GPS và clock.
- Từ ROS 2 sang Gazebo: lệnh vận tốc Twist điều khiển robot.

Package `ros_gz_sim` hỗ trợ tạo robot vào thế giới mô phỏng. File launch khởi động bridge, spawn robot và các node tự động, không cần chạy từng chương trình thủ công.

## 2.4. Ngôn ngữ, thư viện và công cụ

| Công nghệ | Ứng dụng trong dự án |
|---|---|
| Python 3 | Xây dựng các node, thuật toán và sinh bản đồ |
| rclpy | API ROS 2 cho Python: node, topic, timer, QoS |
| NumPy | Tính quỹ đạo DWA, khoảng cách, kiểm tra vật cản bằng mảng |
| Pillow | Sinh ảnh texture và biển tên công trình |
| heapq | Hàng đợi ưu tiên phục vụ A* |
| math | Tính toán tọa độ, khoảng cách, hướng và góc lái |
| random | Xáo trộn vị trí vật cản theo seed |
| JSON | Trao đổi yêu cầu, đường đi và trạng thái nhiệm vụ |
| threading / queue | Chạy hoạt ảnh mà không chặn vòng điều phối |
| ROS Launch / colcon | Khởi chạy và build hệ thống ROS 2 |
| Git / GitHub | Quản lý, lưu trữ mã nguồn |
| Linux | Môi trường chạy ROS 2 và Gazebo |

---

<a id="chuong-3"></a>
# CHƯƠNG 3. THIẾT KẾ HỆ THỐNG VÀ CẤU TẠO ROBOT

<a id="3-1"></a>
## 3.1. Kiến trúc hệ thống

```mermaid
flowchart TD
    M["MissionNode"] -->|Yêu cầu điểm đến| A["AStarNode"]
    A -->|Đường đi toàn cục| D["DWANode"]
    D -->|Trạng thái nhiệm vụ| M
    D -->|/cmd_vel| B["ROS–Gazebo Bridge"]
    B --> G["Gazebo Sim"]
    G -->|LiDAR và odometry| B
    B -->|Dữ liệu cảm biến| D
    G -->|Clock qua bridge| M
    M -->|Service hoạt ảnh| G
    G --> V["Giao diện 3D"]
    M --> T["Terminal"]
```

Hệ thống hoạt động theo một vòng phản hồi:

1. MissionNode gửi điểm xuất phát và điểm đến cho AStarNode.
2. AStarNode tạo đường đi và gửi cho DWANode.
3. DWANode lấy thông tin vị trí robot và các điểm vật cản.
4. Bộ điều khiển chọn vận tốc, gửi về Gazebo để xe di chuyển.
5. Gazebo cập nhật chuyển động và tiếp tục cung cấp dữ liệu cảm biến.
6. Khi đến đích và đã dừng, DWANode báo trạng thái; MissionNode thực hiện giao hàng và yêu cầu tuyến tiếp theo.

> **Hình 3.1.** Chèn ảnh đồ thị ROS 2 từ `rqt_graph` khi hệ thống chạy.
<!-- ![Kiến trúc ROS 2](docs/images/ros_graph.png) -->

<a id="3-2"></a>
## 3.2. Linh kiện và cảm biến

Phương tiện được mô phỏng với cấu trúc xe giao hàng có hệ thống lái Ackermann, thân xe, bánh xe, các cảm biến và khoang hàng. Các thành phần dưới đây mô tả vai trò của linh kiện vật lý tương ứng với mô hình.

**Quy ước hình ảnh:** sử dụng ảnh chụp linh kiện thật hoặc ảnh sản phẩm từ nhà sản xuất, không dùng ảnh mô phỏng Gazebo để minh họa từng linh kiện. Ghi nguồn dưới ảnh và ghi “ảnh linh kiện tham khảo”. Không tự gán mã sản phẩm, thông số điện hoặc thương hiệu cho robot trong Gazebo nếu chưa có xác nhận.

### 3.2.1. Khung xe và bánh xe

Khung xe (chassis) là bộ phận chịu lực chính, dùng để lắp bánh xe, cơ cấu lái, cảm biến và khoang hàng. Kết cấu khung cần đảm bảo độ ổn định khi xe di chuyển, rẽ và dừng.

Robot có mô hình bánh xe và hệ thống lái Ackermann. Khi bánh dẫn hướng thay đổi góc, xe tiến theo cung tròn. Trong code, bộ điều khiển sử dụng chiều dài cơ sở 0,70 m để tính vận tốc góc và giới hạn góc lái 0,50 rad.

Các khớp và hình học cơ khí của xe được khai báo trong SDF. Khi xây dựng robot thật, kích thước khung, loại bánh, tải trọng và bán kính quay cần được xác định theo thiết kế thực tế.

> **Hình 3.2. Khung xe và bánh xe.** Tìm ảnh chụp khung chassis xe robot bốn bánh hoặc chassis RC có bố trí lái Ackermann; nên thấy rõ bánh trước, bánh sau và khung chịu lực.
<!-- ![Ảnh chassis thực tế tham khảo](docs/images/parts/chassis.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.2. Động cơ và hệ thống lái Ackermann

Động cơ là bộ phận tạo chuyển động cho các bánh xe. Hệ thống lái điều chỉnh góc bánh dẫn hướng để xe rẽ theo tuyến. Đối với phần cứng thật, động cơ cần bộ điều khiển công suất (motor driver), nguồn điện và cơ cấu chấp hành góc lái.

Trong mô phỏng, plugin Gazebo đảm nhiệm việc nhận lệnh vận tốc từ ROS 2 và tác động lên mô hình. DWANode tính tốc độ tiến và tốc độ góc tương ứng, thay vì truyền trực tiếp điện áp hoặc tín hiệu PWM tới motor.

- Đầu vào điều khiển: `/cmd_vel`.
- `linear.x`: vận tốc tiến.
- `angular.z`: vận tốc góc quanh trục Z.
- Góc lái được lựa chọn từ giới hạn ±0,50 rad trong thuật toán.

Motor, driver và servo chưa được lắp đặt vật lý; chúng là các linh kiện tương ứng nếu chế tạo phương tiện thật.

> **Hình 3.3. Động cơ và cơ cấu lái.** Chèn ảnh linh kiện thật gồm động cơ giảm tốc, motor driver và/hoặc cơ cấu servo lái trên xe Ackermann. Có thể ghép thành một hình có tên từng bộ phận.
<!-- ![Động cơ và bộ lái tham khảo](docs/images/parts/drive_steering.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.3. Cảm biến LiDAR

LiDAR (Light Detection and Ranging) là cảm biến đo khoảng cách bằng ánh sáng. LiDAR quét môi trường theo các góc và thu dữ liệu khoảng cách đến vật thể. Đây là cảm biến quan trọng nhất đối với chức năng tránh vật cản của robot.

**Ứng dụng trong dự án:**

- Phát hiện điểm phản hồi từ xe đẩy, thùng rác, xe phục vụ và rào thi công.
- Tính toán vị trí của vật cản trong hệ tọa độ bản đồ.
- Kiểm tra vật cản có nằm trên tuyến robot đang chạy hay không.
- Đánh giá khoảng cách giữa quỹ đạo dự báo và vật cản.
- Phát hiện rào chắn để dừng xe.

Dữ liệu được truyền qua topic `/scan`, kiểu `sensor_msgs/msg/LaserScan`. Bộ điều khiển xử lý các điểm hợp lệ trong phạm vi 7 m và sử dụng độ lệch LiDAR 0,25 m về phía trước tâm xe. Đây là thông số xử lý của chương trình, không phải tầm đo danh định của thiết bị thương mại.

> **Hình 3.4. Cảm biến LiDAR thực tế.** Tìm ảnh chụp LiDAR quét 2D dùng cho robot di động, chẳng hạn ảnh sản phẩm RPLIDAR hoặc thiết bị tương đương. Chỉ ghi là minh họa tham khảo, không khẳng định dự án dùng đúng model đó.
<!-- ![Cảm biến LiDAR thực tế tham khảo](docs/images/parts/lidar.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.4. Encoder và odometry

Encoder là cảm biến thường dùng để đo chuyển động quay của bánh xe hoặc trục động cơ. Trong robot thực tế, dữ liệu encoder có thể được sử dụng để ước lượng quãng đường, vận tốc và kết hợp với các nguồn khác để tính odometry.

Odometry trong dự án là dữ liệu do mô hình Gazebo cung cấp, không phải kết quả đọc encoder vật lý. Nó có các thông tin chính:

- `position.x`, `position.y`: tọa độ.
- `orientation`: quaternion biểu diễn hướng xe.
- `twist.linear`, `twist.angular`: thông tin vận tốc.

DWANode lấy pose từ topic `/model/delivery_robot/odometry`, hiệu chỉnh gốc tọa độ, xác định hướng yaw và kiểm tra tốc độ xe khi đến điểm giao hàng.

> **Hình 3.5. Encoder bánh xe.** Chèn ảnh chụp encoder quay hoặc động cơ giảm tốc có encoder tích hợp. Ghi rõ encoder là phần cứng tham khảo tạo dữ liệu chuyển động cho odometry.
<!-- ![Encoder thực tế tham khảo](docs/images/parts/encoder.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.5. Cảm biến IMU

IMU (Inertial Measurement Unit) là cảm biến quán tính, cung cấp gia tốc và vận tốc góc; tùy loại thiết bị có thể cung cấp thông tin tư thế.

IMU trong hệ thống có bridge tới topic `/imu`, kiểu `sensor_msgs/msg/Imu`. Dữ liệu có thể hỗ trợ định vị, xác định hướng và phát hiện chuyển động. Tuy nhiên, phiên bản hiện tại xác định hướng xe từ odometry, chưa hợp nhất IMU vào thuật toán.

> **Hình 3.6. Cảm biến IMU thực tế.** Chèn ảnh module IMU dạng bảng mạch, ví dụ MPU-6050 hoặc module tương đương, với chú thích ảnh tham khảo.
<!-- ![IMU thực tế tham khảo](docs/images/parts/imu.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.6. Camera

Camera hỗ trợ thu hình ảnh phía trước hoặc xung quanh robot tùy vị trí lắp, phục vụ giám sát và có thể mở rộng nhận diện làn đường hoặc đối tượng.

Trong dự án, bridge camera truyền ảnh qua `/camera/image_raw`, kiểu `sensor_msgs/msg/Image`. Hiện tại A* và DWA không sử dụng camera để điều hướng; việc tránh vật cản dựa vào LiDAR và vị trí xe.

> **Hình 3.7. Camera thực tế.** Chèn ảnh camera USB hoặc module camera dùng cho robot di động, thấy rõ ống kính và phần kết nối.
<!-- ![Camera thực tế tham khảo](docs/images/parts/camera.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.7. GPS / GNSS

GPS cung cấp thông tin tọa độ địa lý. Thiết bị thu GNSS có thể hỗ trợ định vị robot ở môi trường ngoài trời khi xây dựng hệ thống vật lý.

Trong mô phỏng, dữ liệu NavSat được bridge qua topic `/gps`, kiểu `sensor_msgs/msg/NavSatFix`, gồm vĩ độ, kinh độ và độ cao. Robot hiện di chuyển theo hệ tọa độ mét cục bộ và odometry; GPS không trực tiếp tạo waypoint hay điều khiển xe.

> **Hình 3.8. Module GPS thực tế.** Chèn ảnh module thu GPS/GNSS kèm antenna, ví dụ module GNSS dùng cho robot hoặc thiết bị nhúng. Ghi tên sản phẩm đúng theo nguồn ảnh nếu có.
<!-- ![GPS thực tế tham khảo](docs/images/parts/gps.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.8. Khoang chứa hàng

Khoang hàng dùng để chứa và bảo vệ kiện hàng trong khi robot di chuyển. Khi đến địa điểm giao, robot dừng, mở khoang và chuyển kiện đến nơi nhận.

Trong chương trình, hai kiện hàng và nắp thùng được biểu diễn bằng các model `parcel_1`, `parcel_2`, `cargo_animation_lid`. MissionNode tạo hoạt ảnh bằng cách thay đổi pose của đạo cụ. Dự án chưa có cơ cấu gắp hàng, motor mở nắp hoặc xác nhận nhận hàng vật lý.

> **Hình 3.9. Khoang hàng thực tế.** Chèn ảnh khoang chứa hoặc thùng hàng của robot giao nhận hàng hóa ngoài thực tế, ưu tiên ảnh có nắp mở.
<!-- ![Khoang hàng robot tham khảo](docs/images/parts/cargo_box.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.9. Bộ xử lý và nguồn điện

Các linh kiện cần thiết nếu phát triển robot thực tế gồm máy tính nhúng để chạy ROS 2, vi điều khiển giao tiếp với động cơ, driver và pin cung cấp nguồn. Trong hệ thống hiện tại, toàn bộ thuật toán chạy trên máy tính mô phỏng, chưa có thiết kế mạch và nguồn điện vật lý.

> **Hình 3.10. Bộ xử lý và nguồn.** Chèn ảnh máy tính nhúng dùng cho robot (ví dụ Raspberry Pi hoặc Jetson), bộ điều khiển và pin có thông tin nguồn ảnh. Đây là linh kiện định hướng chế tạo, chưa phải danh sách thiết bị đã sử dụng.
<!-- ![Bộ xử lý và nguồn tham khảo](docs/images/parts/controller_power.jpg) -->
<!-- Nguồn ảnh: [điền URL hoặc tác giả] -->

### 3.2.10. Thông số xe và bộ điều khiển đang cấu hình

| Thông số | Giá trị |
|---|---:|
| Chiều dài cơ sở trong mô hình tính toán | 0,70 m |
| Bán kính footprint quy ước | 0,62 m |
| Độ lệch LiDAR | 0,25 m |
| Vận tốc tối đa | 1,20 m/s |
| Góc lái tối đa | ±0,50 rad |
| Gia tốc lấy mẫu | 0,80 m/s² |
| Phạm vi xử lý điểm LiDAR | 7 m |
| Khoảng nhìn trước bám đường | 1,50 m |
| Chu kỳ điều khiển | 0,1 s |

Các giá trị được khai báo trong `campus.py` và `dwa_node.py`. Kích thước, khối lượng và thông số riêng từng sensor trong mô phỏng cần đối chiếu SDF của robot khi nghiệm thu.

<a id="3-3"></a>
## 3.3. Giao tiếp ROS 2

| Topic | Kiểu dữ liệu ROS 2 | Vai trò |
|---|---|---|
| `/mission/request` | String | MissionNode yêu cầu A* tính đường |
| `/mission/path` | String | A* gửi danh sách waypoint cho DWA |
| `/global_path` | PoseArray | Quan sát đường A* ban đầu |
| `/mission/status` | String | Báo RUNNING, WAITING, ARRIVED, BLOCKED hoặc ERROR |
| `/scan` | LaserScan | Dữ liệu LiDAR dùng tránh vật cản |
| `/model/delivery_robot/odometry` | Odometry | Vị trí, hướng, tốc độ |
| `/cmd_vel` | Twist | Lệnh điều khiển robot |
| `/clock` | Clock | Đồng bộ thời gian mô phỏng |
| `/imu` | Imu | Dữ liệu IMU |
| `/camera/image_raw` | Image | Hình ảnh camera |
| `/gps` | NavSatFix | Tọa độ địa lý |

Yêu cầu đường được đóng gói dưới dạng JSON, ví dụ:

```json
{"id": 1, "start": "DEPOT", "goal": "LIBRARY"}
```

Kết quả gồm ID, đích và mảng tọa độ waypoint. ID giúp các node nhận biết đúng chặng đang xử lý. Đường toàn cục dùng QoS reliable, transient local với depth 1 để bên nhận tương thích có thể lấy đường mới nhất. Subscription cảm biến dùng QoS sensor data.

---

<a id="chuong-4"></a>
# CHƯƠNG 4. THUẬT TOÁN VÀ CƠ CHẾ HOẠT ĐỘNG

<a id="4-1"></a>
## 4.1. Bản đồ và đồ thị đường đi

Bản đồ gồm đường chính, hai nhánh và đoạn nối tạo thành vòng đường nội bộ. Để robot không cắt qua bãi cỏ, hệ thống mô hình hóa các đường bằng bốn vùng hình chữ nhật trong `campus.py`. Các vùng này vừa được sử dụng để dựng mặt đường trong Gazebo, vừa được kiểm tra khi tính quỹ đạo.

| Đường | Phạm vi X (m) | Phạm vi Y (m) |
|---|---|---|
| Đường chính | -22 đến 34 | -2,6 đến 2,6 |
| Nhánh trái | 4,8 đến 9,2 | 2,6 đến 12,7 |
| Nhánh phải | 16,8 đến 21,2 | 2,6 đến 12,7 |
| Đoạn nối | 9,2 đến 16,8 | 8,3 đến 12,7 |

Các điểm quan trọng được lưu trong `NODES`, còn những hướng di chuyển được phép lưu trong `EDGES`.

| Điểm | X (m) | Y (m) | Chức năng |
|---|---:|---:|---|
| DEPOT | -14 | -1 | Xuất phát từ kho |
| LIBRARY | 0 | -1 | Giao tại thư viện |
| J1 | 7 | -1 | Giao điểm vào nhánh trái |
| LECTURE | 7 | 5,8 | Giao tại giảng đường |
| J2 | 7 | 10,5 | Góc rẽ phía trên |
| J3 | 19 | 10,5 | Góc rẽ vào nhánh phải |
| J4 | 19 | -1 | Trở lại đường chính |
| FINISH | 31 | -1 | Đích tham chiếu sau rào chắn |

```mermaid
flowchart LR
    D["DEPOT"] --> L["LIBRARY"]
    L --> J1["J1"]
    J1 --> LE["LECTURE"]
    LE --> J2["J2"]
    J2 --> J3["J3"]
    J3 --> J4["J4"]
    J1 --> J4
    J4 --> F["FINISH"]
```

A* chỉ được tìm kiếm trên các cạnh của đồ thị. DWA tiếp tục kiểm tra vùng chiếm chỗ của xe trên vùng đường. Như vậy, robot không chỉ cần đến đúng đích mà còn phải bám theo mạng đường trong trường học.

> **Hình 4.1. Đồ thị đường đi.** Chụp bản đồ nhìn từ trên, đánh dấu kho, thư viện, giảng đường và các hướng di chuyển. Có thể vẽ thêm các waypoint trên ảnh.
<!-- ![Đồ thị đường đi](docs/images/road_graph.png) -->

<a id="4-2"></a>
## 4.2. Thuật toán A*

**Vị trí mã nguồn:** `campus.py → astar(), route_points()`; `a_star_node.py → AStarNode.request()`.

A* đảm nhiệm việc lập kế hoạch đường đi toàn cục. Khi MissionNode yêu cầu di chuyển từ điểm đầu đến điểm đích, A* tìm tuyến phù hợp trên đồ thị đường đã thiết kế.

Hàm đánh giá:

$$
f(n)=g(n)+h(n)
$$

- $g(n)$: tổng chi phí đường đã đi từ điểm xuất phát tới nút n.
- $h(n)$: khoảng cách ước lượng từ n tới đích.
- $f(n)$: giá trị dùng chọn nút tiếp theo.

Trong dự án, chi phí giữa hai điểm được tính bằng khoảng cách Euclid:

$$
d(A,B)=\sqrt{(x_B-x_A)^2+(y_B-y_A)^2}
$$

Hàm heuristic h cũng dùng khoảng cách Euclid tới điểm đích. Hàng đợi ưu tiên được cài đặt bằng `heapq`; chương trình lưu chi phí tốt nhất của từng nút và nút đứng trước để dựng lại tuyến.

### Trình tự xử lý

1. Nhận tên điểm xuất phát và đích.
2. Đưa điểm xuất phát vào hàng đợi với chi phí ban đầu bằng 0.
3. Lấy nút có f nhỏ nhất.
4. Duyệt những nút được phép đi tới trong EDGES.
5. Tính chi phí mới; nếu tốt hơn chi phí đã lưu, cập nhật lại đường đi.
6. Khi gặp đích, truy vết các nút trước đó và trả kết quả.
7. Chuyển tuyến thành waypoint đã bo góc rồi phát cho DWANode.

Ví dụ chặng thư viện đến giảng đường:

```text
LIBRARY (0, -1)
    → J1 (7, -1)
    → LECTURE (7, 5.8)
```

Robot đi dọc đường chính rồi rẽ vào nhánh trái, không đi thẳng xuyên công trình hoặc bãi cỏ. Đường trước làm mượt dài 7 + 6,8 = 13,8 m; sau bo góc, đường tham chiếu dài khoảng 12,97 m.

| Chặng | Tuyến A* | Waypoint sau làm mượt | Chiều dài tham chiếu |
|---|---|---:|---:|
| 1 | DEPOT → LIBRARY | 57 | 14,00 m |
| 2 | LIBRARY → J1 → LECTURE | 64 | 12,97 m |
| 3 | LECTURE → J2 → J3 → J4 → FINISH | 184 | 37,74 m |

Đây là chiều dài tính từ mã nguồn, không phải quãng đường xe đã chạy. Khi có vật cản, DWA và bộ tránh cục bộ điều chỉnh đường đi. Chặng cuối kết thúc trước FINISH vì rào chắn.

A* được gọi khi bắt đầu mỗi chặng, không lập lại đồ thị sau mọi lần quét LiDAR. Dữ liệu vật cản được xử lý ở tầng điều khiển cục bộ.

<a id="4-3"></a>
## 4.3. Làm mượt đường bằng Bézier

**Vị trí mã nguồn:** `campus.py → with_curves()`.

Kết quả A* ban đầu gồm các đoạn thẳng nối nhau. Vì robot sử dụng hệ thống lái Ackermann, nó cần một khoảng không gian để đổi hướng ở các góc rẽ. Hệ thống sử dụng đường cong Bézier bậc hai để bo góc.

Cho P là điểm góc rẽ, Q nằm trên đoạn đi vào và S nằm trên đoạn đi ra:

$$
B(t)=(1-t)^2Q+2(1-t)tP+t^2S,\quad 0\le t\le1
$$

Code xác định Q và S theo độ dài hai đoạn đường. Khoảng cắt góc tối đa là 2,2 m và không vượt 45% chiều dài từng đoạn. Mỗi đường cong được lấy mẫu theo 12 bước; sau đó các đoạn được chia nhỏ để waypoint cách nhau không quá 0,25 m.

Nhờ đó xe có tuyến tham chiếu với hướng thay đổi dần ở giao điểm. DWA vẫn cần kiểm tra góc lái, vùng đường và vật cản khi thực hiện tuyến.

> **Hình 4.2. Làm mượt góc rẽ.** Vẽ một đường góc vuông và đường cong bo góc, đánh dấu Q, P, S; kèm ảnh xe đi qua góc rẽ nếu có.
<!-- ![Đường cong Bézier](docs/images/bezier_path.png) -->

<a id="4-4"></a>
## 4.4. Định vị robot và xử lý LiDAR

### 4.4.1. Xác định vị trí bằng odometry

**Vị trí mã nguồn:** `dwa_node.py → odom_cb()`.

Robot được spawn tại (-14, -1, 0.2) với hướng yaw ban đầu bằng 0. Dữ liệu odometry có thể sử dụng gốc tọa độ khác so với world. Chương trình lấy mẫu odometry đầu tiên để tính độ lệch:

$$
\Delta x=x_{start}-x_{odom,0},\quad
\Delta y=y_{start}-y_{odom,0}
$$

Tọa độ robot trong bản đồ:

$$
x=x_{odom}+\Delta x,\quad y=y_{odom}+\Delta y
$$

Hướng yaw lấy từ quaternion:

$$
\psi=\operatorname{atan2}(2(q_wq_z+q_xq_y),1-2(q_y^2+q_z^2))
$$

Pose $(x,y,\psi)$ được dùng để xác định vị trí robot trên tuyến và quy đổi dữ liệu LiDAR. Tốc độ đo từ odometry được sử dụng để kiểm tra xe đã dừng trước khi giao hàng. Phép hiệu chỉnh hiện tại giả định hướng trục odometry phù hợp với map và robot spawn đúng cấu hình, không phải hệ thống định vị GPS hay SLAM.

### 4.4.2. Xử lý dữ liệu quét LiDAR

**Vị trí mã nguồn:** `dwa_node.py → scan_cb()`.

Mỗi lần LiDAR gửi LaserScan, chương trình đọc các khoảng cách trong mảng `ranges`, loại giá trị NaN, giá trị ngoài phạm vi đo và giữ những điểm phản hồi hợp lệ trong phạm vi 7 m. Giá trị dương vô cực được xem là mẫu không có phản hồi trong tầm quét và không được đưa vào tập điểm vật cản.

Với mẫu i, góc đo tương đối là:

$$
\theta_i=angle_{min}+i\times angle_{increment}
$$

LiDAR được quy ước nằm trước tâm robot 0,25 m. Tọa độ đầu đo:

$$
x_L=x+0.25\cos\psi,\quad y_L=y+0.25\sin\psi
$$

Với khoảng cách đo $r_i$, vị trí điểm vật cản được chuyển về hệ bản đồ:

$$
x_i=x_L+r_i\cos(\psi+\theta_i)
$$

$$
y_i=y_L+r_i\sin(\psi+\theta_i)
$$

Tập điểm $(x_i,y_i)$ được lưu và sử dụng cho vòng điều khiển tiếp theo. Code sử dụng pose mới nhất tại thời điểm xử lý scan.

> **Hình 4.3. Dữ liệu cảm biến.** Chụp terminal khi đọc /scan và odometry, hoặc vẽ sơ đồ robot, tia LiDAR và điểm phản hồi.
<!-- ![Dữ liệu LiDAR và odometry](docs/images/lidar_scan.png) -->

<a id="4-5"></a>
## 4.5. Tránh vật cản và bám đường

**Vị trí mã nguồn:** `dwa_node.py → path_clear(), find_detour(), target_point()`.

### 4.5.1. Xác định vật cản có chắn tuyến không

DWA cần một tuyến tham chiếu hợp lệ. Nếu có xe đẩy hoặc thùng rác chắn ngay tuyến ban đầu, chương trình kiểm tra bằng khoảng cách từ điểm LiDAR đến các đoạn đường hiện tại.

Với đoạn AB và điểm vật cản O, tính hình chiếu gần nhất P trên đoạn:

$$
t=\operatorname{clip}\left(\frac{(O-A)\cdot(B-A)}{\|B-A\|^2},0,1\right)
$$

$$
P=A+t(B-A),\quad d=\|O-P\|
$$

Nếu điểm LiDAR nằm trong khoảng 0,72 m của tuyến (bán kính footprint 0,62 m cộng 0,10 m), tuyến có thể bị chắn.

### 4.5.2. Tạo đường tránh

Chương trình xác định bốn vùng vật cản trên bản đồ và thử các waypoint đi vòng tương ứng. Khi LiDAR phát hiện vật cản chắn tuyến:

1. Kiểm tra các điểm quét trong vùng vật cản.
2. Nếu vật nằm ngoài hành lang di chuyển, tiếp tục bám tuyến ban đầu.
3. Nếu vật chắn đường, thử đường tránh ở các phía có đủ không gian.
4. Bo góc đường tránh và kiểm tra khoảng cách với vật cản; ngưỡng đường tránh là 0,68 m tính từ điểm LiDAR đến tuyến.
5. Kiểm tra toàn bộ waypoint tránh còn nằm trên vùng đường hợp lệ.
6. Thay tuyến hiện tại nếu có phương án an toàn và xe còn đủ khoảng cách chuyển hướng.
7. Nếu đã tiếp cận quá gần mà không có đường tránh phù hợp, dừng chờ.

Nhóm bố trí bốn vùng thử nghiệm là xe đẩy bảo trì, thùng thu gom rác, khu sửa cống và xe phục vụ. Tên vật cản trong log dựa vào vùng tọa độ được thiết kế, không phải nhận diện đối tượng bằng camera.

### 4.5.3. Kiểm tra xe có nằm trên đường không

Hàm `on_road()` và DWA sử dụng footprint hình tròn bán kính 0,62 m, gồm tâm xe và tám điểm mẫu xung quanh. Mọi điểm phải nằm trong hợp các vùng đường định nghĩa ở `ROADS`.

Nhờ kiểm tra cả vùng chiếm chỗ của thân xe, thuật toán hạn chế tình trạng tâm xe vẫn nằm trên đường nhưng mép xe chạy sang cỏ. Đây là phép xấp xỉ footprint phục vụ mô phỏng.

### 4.5.4. Bám đường bằng điểm nhìn trước

Node tìm điểm gần robot nhất trên tuyến rồi chọn một điểm cách vị trí đó 1,5 m dọc theo đường làm target. Target được cập nhật liên tục khi robot di chuyển, giúp xe không phải xoay hướng để đuổi từng waypoint nhỏ.

> **Hình 4.4. Tránh vật cản.** Chụp ba thời điểm xe tiến đến vật cản, đi vòng qua và trở lại tuyến. Đây là ảnh mô phỏng hoạt động, khác với ảnh linh kiện ở Chương 3.
<!-- ![Tránh vật cản tĩnh](docs/images/avoidance_sequence.png) -->

<a id="4-6"></a>
## 4.6. Thuật toán DWA (Dynamic Window Approach)

**Vị trí mã nguồn:** `dwa_node.py → DWAPlanner.plan(), DWANode.control(), drive()`.

DWA là phương pháp lập quỹ đạo cục bộ. Mỗi chu kỳ, xe tạo các phương án vận tốc và hướng lái, dự đoán vị trí trong tương lai, loại các phương án có nguy cơ va chạm hoặc đi khỏi đường rồi chọn phương án phù hợp nhất.

Trong dự án, DWA được điều chỉnh để làm việc với hệ thống lái Ackermann: thay vì cho xe xoay tại chỗ, chương trình lấy mẫu vận tốc tiến v và góc lái δ.

### 4.6.1. Mô hình động học Ackermann

Với chiều dài cơ sở L = 0,70 m, hướng robot ψ và góc lái δ:

$$
\omega=\frac{v}{L}\tan\delta
$$

$$
\dot{x}=v\cos\psi,\quad
\dot{y}=v\sin\psi,\quad
\dot{\psi}=\omega
$$

Các công thức được dùng để dự báo đường xe di chuyển và chuyển vận tốc, góc lái thành lệnh Twist. Khi v bằng 0, vận tốc góc cũng bằng 0.

### 4.6.2. Tạo cửa sổ vận tốc và góc lái

| Tham số | Giá trị |
|---|---:|
| MAX_SPEED | 1,2 m/s |
| MAX_STEER | ±0,5 rad |
| ACCEL | 0,8 m/s² |
| DT | 0,1 s |
| Bước lấy mẫu góc lái | 0,05 rad |
| Số góc lái | 21 |
| Số vận tốc mẫu tối đa | 3 |

Từ vận tốc lệnh trước $v_c$, chương trình xác định giới hạn lấy mẫu:

$$
v_{max}=\min(v_{limit},1.2,\max(0,v_c)+0.8\times0.1)
$$

$$
v_{min}=\min(v_{max},\max(0,v_c-0.8\times0.1))
$$

Chọn tối đa ba vận tốc gồm $v_{max}$, giá trị trung bình của $v_{min}$ và $v_{max}$, và $\max(v_{min},0.5v_{max})$. Các giá trị trùng hoặc nhỏ hơn 0,01 m/s bị loại. Kết hợp với 21 góc lái, mỗi vòng có tối đa **63 phương án điều khiển**.

### 4.6.3. Dự báo quỹ đạo

Mỗi phương án được mô phỏng trong 8 bước, mỗi bước 0,15 giây, tức khoảng thời gian dự báo 1,2 giây.

Ở mỗi bước, chương trình cập nhật hướng rồi cập nhật vị trí:

$$
\psi_{k+1}=\psi_k+\omega\times0.15
$$

$$
x_{k+1}=x_k+v\cos(\psi_{k+1})\times0.15
$$

$$
y_{k+1}=y_k+v\sin(\psi_{k+1})\times0.15
$$

Quỹ đạo bị loại nếu:

- Có điểm footprint nằm ngoài vùng đường nhựa.
- Khoảng cách tâm xe dự báo tới điểm LiDAR nhỏ hơn 0,66 m.
- Vị trí cuối quỹ đạo lệch tuyến quá 0,85 m.

Để giảm tính toán, DWA chỉ dùng các điểm vật cản trong phạm vi 3 m tính từ pose bắt đầu dự báo.

### 4.6.4. Chọn phương án tốt nhất

Các quỹ đạo hợp lệ được đánh giá bằng hàm chi phí trong code:

$$
J=d_g+0.60e_\psi+0.50|\delta_{ref}-\delta|+0.75d_{path}-0.20v+\frac{0.08}{c+0.10}
$$

| Thành phần | Ý nghĩa |
|---|---|
| $d_g$ | Khoảng cách đến điểm nhìn trước |
| $e_\psi$ | Sai lệch hướng tại cuối quỹ đạo |
| $\delta_{ref}$ | Góc lái tham chiếu tính theo hướng tới target |
| $d_{path}$ | Sai lệch so với tuyến đi |
| $v$ | Ưu tiên xe di chuyển nhanh hơn khi phù hợp |
| $c$ | Khoảng cách nhỏ nhất đến điểm vật cản trong dự báo, giới hạn trên 2 m |

Phương án có chi phí nhỏ nhất được chọn. Nếu không có phương án hợp lệ, DWA trả lệnh dừng. Các trọng số được cấu hình trong dự án để cân bằng tốc độ, hướng, bám đường và khoảng cách tới vật cản.

### 4.6.5. Sơ đồ xử lý DWA

```mermaid
flowchart TD
    A["Nhận vị trí, LiDAR và tuyến"] --> B["Chọn target trên tuyến"]
    B --> C["Lấy mẫu vận tốc và góc lái"]
    C --> D["Dự báo quỹ đạo Ackermann"]
    D --> E["Loại quỹ đạo ngoài đường hoặc gần vật cản"]
    E --> F{"Còn phương án hợp lệ?"}
    F -->|Có| G["Tính chi phí và chọn phương án"]
    G --> H["Gửi Twist tới Gazebo"]
    F -->|Không| I["Gửi lệnh dừng"]
    H --> A
    I --> A
```

Lệnh vận tốc:

```python
msg.linear.x = float(v)
msg.angular.z = float(v / WHEEL_BASE * math.tan(steer))
```

Robot lặp lại quá trình theo chu kỳ 0,1 giây thời gian mô phỏng. A* cung cấp tuyến toàn chặng, lớp tạo đường tránh chỉnh tuyến nếu bị cản và DWA chọn lệnh di chuyển theo tình hình hiện tại.

> **Hình 4.5. Minh họa DWA.** Có thể vẽ các quỹ đạo ứng viên tỏa từ robot, tô đỏ những đường có vật cản và xanh đường được chọn. Đây là sơ đồ minh họa thuật toán; code hiện không tự vẽ toàn bộ ứng viên lên Gazebo.
<!-- ![Minh họa quỹ đạo DWA](docs/images/dwa_trajectories.png) -->

<a id="4-7"></a>
## 4.7. Điều phối nhiệm vụ và hoạt ảnh giao hàng

**Vị trí mã nguồn:** `mission_node.py → LEGS, MissionNode, start_leg(), status_cb(), animate()`.

MissionNode quản lý lần lượt ba chặng và chỉ gửi chặng mới sau khi chặng trước đã giao hàng thành công.

| Trạng thái | Chức năng |
|---|---|
| WAIT | Chờ AStarNode sẵn sàng |
| DRIVING | Xe đang thực hiện chặng |
| ANIMATING | Xe dừng và giao hàng |
| DONE | Hai kiện đã giao, robot dừng trước rào |
| ERROR | Lỗi đường đi hoặc hoạt ảnh; cần kiểm tra |

Khi robot đến cách waypoint cuối không quá 0,32 m, DWANode gửi tốc độ 0. Sau khi tốc độ đo giảm dưới 0,06 m/s, node phát ARRIVED.

MissionNode tạo hoạt ảnh gồm:

1. Mở nắp thùng hàng qua chín bước, đến góc 1,1 rad.
2. Di chuyển kiện hàng từ robot đến kệ nhận qua 21 bước nội suy, thêm một cung nâng để trực quan.
3. Đóng nắp thùng qua chín bước.
4. Kiểm tra kết quả service cập nhật pose, ghi log giao thành công.
5. Tăng bộ đếm và yêu cầu đường tới điểm tiếp theo.

Hoạt ảnh được thực hiện qua service `/world/delivery_world/set_pose_vector`, dùng model kiện hàng và nắp thùng riêng. Thread hoạt ảnh trả kết quả về MissionNode qua hàng đợi, giúp node không bị chặn trong quá trình chạy. Robot thực tế trong Gazebo vẫn di chuyển bằng lệnh vận tốc, không bị dịch chuyển tới đích bằng service hoạt ảnh.

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> DRIVING
    DRIVING --> ANIMATING: Đến điểm giao hàng
    ANIMATING --> DRIVING: Giao thành công
    DRIVING --> DONE: Dừng trước rào ở chặng cuối
    DRIVING --> ERROR: Lỗi đường hoặc nhiệm vụ
    ANIMATING --> ERROR: Lỗi service
```

<a id="4-8"></a>
## 4.8. Vật cản ngẫu nhiên và dừng an toàn

### 4.8.1. Bố trí vật cản tĩnh

**Vị trí mã nguồn:** `campus.py → obstacle_layout(), create_world()`.

Để môi trường không luôn giống nhau, chương trình thay đổi vị trí ngang của bốn vật cản trong mỗi lần launch.

| Vật cản | Khu vực | Ý nghĩa |
|---|---|---|
| CART | Đường từ kho đến thư viện | Xe đẩy dụng cụ bảo trì |
| WASTE | Sau thư viện | Thùng thu gom rác |
| DRAIN | Đoạn nối phía trên | Khu vực sửa cống |
| SERVICE | Nhánh trở lại đường chính | Xe phục vụ trường học |

Bốn vị trí LEFT, RIGHT, CENTER và CURB được xáo trộn, mỗi vị trí được gán cho một vật cản. Vị trí sát lề còn có thể ở một trong hai phía. Các vật giữ nguyên vị trí trong lúc mô phỏng. Đây là ngẫu nhiên có ràng buộc theo vùng đường, không phải vật cản động.

Có thể đặt biến môi trường `DELIVERY_SEED` để tái tạo cách bố trí. Ví dụ seed 7:

| Vật cản | Vị trí | Tọa độ (x; y) |
|---|---|---|
| CART | CURB | (-8,8; -1,7) |
| WASTE | RIGHT | (3; -1) |
| DRAIN | LEFT | (13; 11,6) |
| SERVICE | CENTER | (19; 5,1) |

> **Hình 4.6. Vật cản ngẫu nhiên.** Chụp bản đồ ở hai lần chạy có seed khác nhau, kèm log tọa độ vật cản.
<!-- ![Vị trí vật cản ngẫu nhiên](docs/images/random_obstacles.png) -->

### 4.8.2. Điều chỉnh vận tốc

DWANode tự giới hạn tốc độ theo tình huống:

| Tình huống | Giới hạn |
|---|---:|
| Đoạn đường thông thường | 1,2 m/s |
| Đã tạo đường tránh (theo điều kiện từng chặng) | 0,8 m/s |
| Sai số hướng lớn hơn 0,25 rad | 0,65 m/s |
| Gần điểm giao hàng (dưới 1,5 m) | Giảm theo khoảng cách |
| Tiếp cận đoạn đường thi công | 0,4 m/s |
| Không có quỹ đạo an toàn | 0 m/s |

Nếu nhiều điều kiện cùng xảy ra, chương trình áp dụng giới hạn nhỏ nhất. Khi chưa có path, scan, odometry hoặc dữ liệu cảm biến cũ hơn 1,5 giây mô phỏng, xe cũng được gửi lệnh dừng.

### 4.8.3. Dừng ở đoạn đường thi công

Rào chắn cuối đường được đặt ngang toàn bộ mặt đường, biểu diễn một khu vực bị đóng do thi công. Khi robot chạy về đường chính, cảm biến LiDAR kiểm tra các điểm phản hồi phía trước xe trong vùng rào đã biết.

Khi khoảng cách theo trục X tới điểm phản hồi gần nhất không vượt 1,35 m, node gửi lệnh dừng. Sau khi tốc độ odometry nhỏ hơn 0,06 m/s, node báo BLOCKED. MissionNode kết thúc nhiệm vụ và thông báo đã giao hai kiện.

Ngưỡng 1,35 m được tính từ điểm quy chiếu robot tới điểm LiDAR; không phải khoảng cách đo từ mép thân xe.

Khác với vật cản nhỏ, rào thi công thể hiện đoạn đường không được phép tiếp tục. Robot không chạy lên cỏ để vượt rào. Phiên bản này dừng tại chỗ và không lập đường quay về kho.

<a id="4-9"></a>
## 4.9. Tối ưu hiệu năng

Vì Gazebo phải xử lý đồng thời vật lý, đồ họa và các cảm biến, bộ điều khiển cần hạn chế các phép tính không cần thiết để xe chạy mượt hơn.

Các tối ưu trong chương trình:

- Dùng NumPy để xử lý đồng thời các ứng viên DWA và tính khoảng cách.
- Lưu sẵn dữ liệu các đoạn của tuyến, chỉ tính lại khi tuyến thay đổi.
- Lọc điểm LiDAR theo phạm vi cần xử lý.
- Loại sớm nếu toàn bộ ứng viên không còn hợp lệ.
- Tạo mặt đường bằng các khối lớn, không dùng quá nhiều hình học va chạm cho chi tiết trang trí.
- Chạy hoạt ảnh riêng khỏi vòng điều phối và chỉ ghi log trạng thái khi thay đổi.

Bản đồ vẫn giữ đồ họa 3D, cây xanh, biển tên, bóng đổ và vật cản có hình dạng phù hợp. Mục tiêu thời gian mô phỏng là real time factor 1, bước vật lý 0,004 giây. RTF thực tế phụ thuộc cấu hình máy và cần ghi nhận khi nghiệm thu.

---

<a id="chuong-5"></a>
# CHƯƠNG 5. TRIỂN KHAI HỆ THỐNG

<a id="5-1"></a>
## 5.1. Cấu trúc mã nguồn

Các file chính của phiên bản đang sử dụng:

```text
delivery_robot/
├── README.md
├── package.xml
├── setup.py
├── delivery_robot/
│   ├── __init__.py
│   ├── campus.py
│   ├── a_star_node.py
│   ├── dwa_node.py
│   └── mission_node.py
├── launch/
│   └── demo.launch.py
├── models/
│   └── delivery_robot/
│       └── delivery_robot.sdf
└── docs/
    └── images/
        └── parts/
```

Cây trên tập trung vào các file đang thực hiện chức năng chính, không liệt kê toàn bộ file lịch sử hoặc cấu hình phụ trong repository.

| File | Nội dung |
|---|---|
| `campus.py` | Sinh bản đồ SDF, đồ thị đường, A*, Bézier, vùng đường và vị trí vật cản |
| `a_star_node.py` | Nhận yêu cầu từng chặng, gọi A*, phát tuyến đường |
| `dwa_node.py` | Xử lý LiDAR và odometry, tránh vật cản, DWA, điều khiển tốc độ |
| `mission_node.py` | Điều phối nhiệm vụ và hoạt ảnh giao hàng |
| `demo.launch.py` | Khởi chạy Gazebo, bridge, spawn robot và các node |
| `delivery_robot.sdf` | Mô tả hình học, khớp, cảm biến và plugin của robot |
| `package.xml`, `setup.py` | Khai báo package, dependency, entry point và dữ liệu cài đặt |

<a id="5-2"></a>
## 5.2. Cài đặt và khởi chạy

### Bước 1. Chuẩn bị môi trường

Cần có Linux, ROS 2, Gazebo Sim tương thích với bản ROS đang sử dụng, Python 3, NumPy, Pillow và colcon.

Kiểm tra phiên bản máy đang chạy:

```bash
echo "$ROS_DISTRO"
python3 --version
gz sim --versions
ros2 pkg prefix ros_gz_sim
ros2 pkg prefix ros_gz_bridge
```

Ví dụ môi trường tương thích: Ubuntu 24.04, ROS 2 Jazzy và Gazebo Harmonic. Không cần đổi phiên bản nếu hệ thống hiện tại đã hoạt động tốt.

Nếu thiếu các thư viện cần thiết, sau khi source ROS 2 đã cài:

```bash
sudo apt update
sudo apt install python3-numpy python3-pil fonts-dejavu-core \
    python3-colcon-common-extensions ros-${ROS_DISTRO}-ros-gz
```

### Bước 2. Chuẩn bị source

Nếu đã có workspace `~/delivery_robot_ws`, sử dụng mã nguồn hiện tại và bỏ qua bước clone. Nếu cài trên máy khác, clone repository sau khi nhóm đã cập nhật phiên bản cuối lên GitHub:

```bash
mkdir -p ~/delivery_robot_ws/src
cd ~/delivery_robot_ws/src
git clone https://github.com/ManchesterUnited-22/delivery_robot.git
cd ~/delivery_robot_ws
```

Cài dependency từ package nếu rosdep đã được thiết lập:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

### Bước 3. Build package ROS 2

```bash
cd ~/delivery_robot_ws
colcon build --symlink-install --packages-select delivery_robot
source install/setup.bash
```

Việc build cần được thực hiện sau khi thay đổi source/configuration cài đặt nếu cần. Khi mở terminal mới, phải source ROS 2 và workspace tương ứng.

### Bước 4. Khởi chạy hệ thống

```bash
ros2 launch delivery_robot demo.launch.py
```

Hệ thống sẽ tự sinh bản đồ, mở Gazebo, tạo robot và thực hiện nhiệm vụ giao hàng liên tục.

Nếu muốn kiểm thử lại đúng một cách bố trí vật cản, dùng seed:

```bash
DELIVERY_SEED=7 ros2 launch delivery_robot demo.launch.py
```

Khi kết thúc, nhấn Ctrl+C tại terminal launch. Chạy lại lệnh launch để bắt đầu nhiệm vụ mới. Reset world từ GUI không thay thế quy trình khởi tạo lại node và robot.

<a id="5-3"></a>
## 5.3. Luồng tích hợp khi launch

File `demo.launch.py` tổ chức khởi động:

1. Lấy đường dẫn model xe trong package.
2. Gọi `create_world()` để tạo bản đồ SDF và ảnh texture trong thư mục tạm.
3. Chạy Gazebo bằng `gz sim -r`.
4. Khởi động các bridge cảm biến, odometry, cmd_vel và clock.
5. Spawn robot vào world tên `delivery_world`, tọa độ (-14, -1, 0.2), yaw = 0.
6. Sau khi spawn thành công, chờ 3 giây rồi khởi động AStarNode, DWANode và MissionNode.
7. MissionNode bắt đầu yêu cầu đường; các node thực hiện các chặng tự động.
8. Khi robot đã giao hai kiện và dừng trước rào, terminal báo kết thúc.

Tên world trong launch và tên world trong SDF phải giống nhau để tránh lỗi spawn chờ service sai world. File launch bridge clock riêng của world sang `/clock` và bật `use_sim_time` cho các node.

<a id="5-4"></a>
## 5.4. Theo dõi và điều chỉnh hoạt động

Mở terminal khác khi mô phỏng đang chạy:

```bash
cd ~/delivery_robot_ws
source install/setup.bash

ros2 node list
ros2 topic list
ros2 topic echo /mission/status
ros2 topic echo /model/delivery_robot/odometry --once
ros2 topic echo /cmd_vel --once
```

Đo tần suất dữ liệu cảm biến và lệnh điều khiển:

```bash
ros2 topic hz /scan
ros2 topic hz /model/delivery_robot/odometry
ros2 topic hz /cmd_vel
```

Nếu robot không xuất hiện hoặc không di chuyển, kiểm tra Gazebo và clock:

```bash
gz model --list
gz service -l | grep '/create$'
ros2 topic echo /clock --once
ros2 topic info /scan -v
```

| Muốn kiểm tra / chỉnh | Vị trí trong code |
|---|---|
| Tốc độ xe | `dwa_node.py → MAX_SPEED, ACCEL, control()` |
| Góc lái | `dwa_node.py → MAX_STEER` |
| Điểm giao hàng và tuyến | `campus.py → NODES, EDGES, STATIONS` |
| Thứ tự giao hàng | `mission_node.py → LEGS` |
| Vùng đường nhựa | `campus.py → ROADS, on_road()` |
| Chướng ngại vật | `campus.py → obstacle_layout()`, `dwa_node.py → find_detour()` |
| Khoảng cách dừng rào | `dwa_node.py → STOP_DISTANCE` |
| Camera nhìn tổng quan | `campus.py → create_world()` |
| Camera và cảm biến robot | `delivery_robot.sdf` |
| Clock, spawn, bridge | `demo.launch.py` |

Khi tăng tốc độ hoặc thay mô hình xe, cần kiểm tra lại khả năng rẽ, tránh vật cản và dừng trước rào. Nếu bản đồ thay đổi, cập nhật đồng bộ vùng đường, đồ thị và vùng tạo đường tránh.

---

<a id="chuong-6"></a>
# CHƯƠNG 6. GIAO DIỆN VÀ HOẠT ĐỘNG CỦA HỆ THỐNG

## 6.1. Bản đồ trường học

Môi trường mô phỏng được thiết kế theo khuôn viên trường học với nền 64 × 30 m, đường chính rộng 5,2 m, vòng đường nội bộ và các khu vực chức năng:

- Kho xuất phát, thư viện, giảng đường và các khối trường học.
- Vỉa hè, vạch phân làn, cây xanh, ghế, đèn, sân bóng rổ và bãi xe đạp.
- Kệ nhận hàng tại hai địa điểm.
- Xe đẩy, thùng thu gom rác, khu sửa cống, xe dịch vụ và rào thi công.

Camera được đặt ở góc cao, giúp quan sát tổng thể đường đi và các công trình. Gazebo hỗ trợ xoay, dịch chuyển và phóng to/thu nhỏ góc nhìn bằng các công cụ camera của giao diện. Người dùng có thể quan sát từ nhiều hướng mà không thay đổi thuật toán điều khiển.

> **Hình 6.1. Bản đồ tổng quan.** Chụp bản đồ ở góc cao, rõ cả đường chính, thư viện, giảng đường và rào thi công.
<!-- ![Bản đồ trường học](docs/images/campus_map.png) -->

## 6.2. Giao diện robot

Giao diện 3D hiển thị mô hình robot, vị trí trên đường, trạng thái di chuyển và các kiện hàng. Entity Tree dùng kiểm tra robot và đạo cụ trong world.

> **Hình 6.2. Robot trong hệ thống.** Chụp cận cảnh robot trong Gazebo ở góc chéo, thấy thân xe, bánh xe, mặt đường và khoang hàng.
<!-- ![Robot mô phỏng trong Gazebo](docs/images/robot_closeup.png) -->

## 6.3. Giao hàng tại thư viện

Robot xuất phát từ kho, di chuyển theo làn phải trên đường chính, tránh xe đẩy nếu cần rồi dừng tại thư viện. Nắp thùng mở, kiện hàng được chuyển tới kệ nhận và robot chuẩn bị chặng tiếp theo.

> **Hình 6.3. Giao hàng tại thư viện.** Chụp xe đã dừng, kiện hàng được chuyển tới kệ, kèm tên công trình.
<!-- ![Giao hàng tại thư viện](docs/images/delivery_library.png) -->

## 6.4. Rẽ trái và giao hàng tại giảng đường

Từ thư viện, robot chạy tới J1, rẽ trái theo đường cong và dừng tại điểm LECTURE. Sau khi giao kiện thứ hai, robot tiếp tục đi theo vòng đường.

> **Hình 6.4. Robot rẽ vào giảng đường.** Chụp lúc xe đang đi qua giao điểm, thấy bánh xe và đường rẽ.
<!-- ![Rẽ vào giảng đường](docs/images/turn_lecture.png) -->

> **Hình 6.5. Giao hàng tại giảng đường.** Chụp xe và kiện thứ hai ở kệ nhận.
<!-- ![Giao hàng tại giảng đường](docs/images/delivery_lecture.png) -->

## 6.5. Tránh vật cản

Robot phát hiện các vật cản tĩnh bằng LiDAR. Khi vật nằm trong hành lang di chuyển, bộ tránh cục bộ và DWA điều chỉnh tuyến, giảm tốc nếu cần rồi đưa xe tiếp tục di chuyển trên mặt đường.

> **Hình 6.6. Robot tránh vật cản.** Chụp xe đang đi vòng qua xe đẩy, thùng thu gom hoặc xe phục vụ; nên thấy rõ khoảng trống giữa xe, vật cản và lề đường.
<!-- ![Xe tránh vật cản trên đường](docs/images/avoid_obstacles.png) -->

## 6.6. Dừng trước khu vực thi công

Khi robot đi tới đường chính và phát hiện rào chắn đóng toàn tuyến, nó giảm tốc và dừng. Mục tiêu là không va chạm, không vượt rào hoặc chạy lên khu vực cỏ.

> **Hình 6.7. Robot dừng trước rào.** Chụp xe đã dừng, thấy toàn bộ rào thi công, biển cảnh báo và khoảng cách xe tới rào.
<!-- ![Dừng trước đường bị đóng](docs/images/blocked_road.png) -->

## 6.7. Terminal và thông báo nhiệm vụ

Terminal hiển thị các thông báo về vị trí vật cản, chặng đang chạy, đường A*, trạng thái tránh vật cản, giao hàng và kết thúc nhiệm vụ.

Ví dụ nội dung thông báo dự kiến (lược bớt các log trung gian, không phải bản ghi nghiệm thu):

```text
MISSION START
Da nhan 2 kien hang tai kho (mo phong)
CHANG 1: DEPOT -> Thu vien
A*: DEPOT -> LIBRARY | 57 diem | 14.0 m
...
GIAO HANG THANH CONG 1/2
CHANG 2: LIBRARY -> Giang duong
...
GIAO HANG THANH CONG 2/2
CHANG 3: LECTURE -> Duong chinh
...
DWA: BLOCKED Duong dong do thi cong; khong duoc vuot rao
MISSION END | Da giao 2/2 | ROBOT STOPPED
```

> **Hình 6.8. Log hoàn thành nhiệm vụ.** Chụp terminal thật sau khi có đủ hai lần giao hàng, BLOCKED và MISSION END. Có thể chụp thêm log tránh vật cản.
<!-- ![Terminal hoàn thành nhiệm vụ](docs/images/mission_log.png) -->

---

<a id="chuong-7"></a>
# CHƯƠNG 7. KIỂM THỬ VÀ ĐÁNH GIÁ

## 7.1. Các tình huống kiểm thử

Các tình huống xuất hiện trong một nhiệm vụ liên tục, kết hợp những lần launch lại với seed khác nhau.

| STT | Kiểm thử | Kết quả cần đạt |
|---:|---|---|
| 1 | Khởi chạy | Robot xuất hiện và tự bắt đầu nhiệm vụ |
| 2 | Giao hàng cùng làn | Dừng đúng thư viện và giao kiện 1/2 |
| 3 | Rẽ trái giao hàng | Đi đúng nhánh, giao kiện 2/2 |
| 4 | Vật cản tĩnh chắn tuyến | Tạo đường đi vòng, không va chạm |
| 5 | Vật cản nằm sát lề | Duy trì tuyến nếu vật không chắn đường |
| 6 | Vật cản ngẫu nhiên | Thay đổi bố trí khi chạy seed khác |
| 7 | Tái lập bố trí | Cùng seed tạo cùng vị trí vật cản |
| 8 | Đường thi công | Robot dừng trước rào, không vượt rào |
| 9 | Kết thúc nhiệm vụ | Terminal báo đã giao 2/2 và ROBOT STOPPED |

## 7.2. Kết quả cần ghi nhận trên Gazebo

Để báo cáo có minh chứng rõ ràng, nhóm nên chạy thử nhiều lần, chụp ảnh và lưu kết quả thật. Các bảng dưới có thể điền sau khi nghiệm thu.

| Lần chạy | Seed | Số kiện giao | Va chạm | Dừng trước rào | Kết quả |
|---:|---:|---|---|---|---|
| 1 | 7 | [ ]/2 | [ ] | [ ] | [ ] |
| 2 | 21 | [ ]/2 | [ ] | [ ] | [ ] |
| 3 | 42 | [ ]/2 | [ ] | [ ] | [ ] |

| Thông số đo | Kết quả |
|---|---|
| Tổng thời gian hoàn thành nhiệm vụ | [giây] |
| Tần số LiDAR | [Hz] |
| Tần số lệnh cmd_vel | [Hz] |
| Khoảng cách thân xe tới rào khi dừng | [m] |
| Vận tốc đo sau khi kết thúc | [m/s] |
| Real Time Factor khi chạy | [giá trị] |

Không dùng thông số cài đặt thay cho số đo thực tế. Có thể tham khảo thời gian mô phỏng, topic odometry và World Stats của Gazebo để ghi kết quả.

## 7.3. Ưu điểm và hạn chế

**Ưu điểm:**

- Tự động điều khiển nhiều chặng trong một nhiệm vụ.
- Có lập kế hoạch toàn cục và điều khiển cục bộ.
- Phát hiện vật cản bằng LiDAR và kiểm tra vùng đường.
- Vật cản tĩnh có vị trí ngẫu nhiên, có thể tái hiện cùng seed.
- Có hoạt ảnh giao hàng và log để quan sát.
- Các chức năng được chia thành nhiều file và node, thuận tiện bảo trì.
- Sử dụng NumPy để giảm thời gian tính toán.

**Hạn chế:**

- Bản đồ và vùng tạo đường tránh được thiết kế trước, chưa tự khám phá bản đồ mới.
- Chưa xử lý vật cản động hoặc điều hướng tổng quát khi đường bất ngờ bị đóng ở khu vực khác.
- Chưa sử dụng camera, IMU và GPS trong thuật toán định vị, điều hướng.
- Chưa có cơ chế quay về kho hoặc phục hồi đầy đủ sau reset world.
- Kết quả điều khiển phụ thuộc cảm biến, mô hình và hiệu năng máy chạy Gazebo.
- Giao hàng và robot hiện mới được mô phỏng, chưa nghiệm thu trên phương tiện vật lý.

---

<a id="chuong-8"></a>
# CHƯƠNG 8. KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN

## 8.1. Kết luận

Đề tài xây dựng một hệ thống mô phỏng robot giao hàng tự hành trong trường học bằng ROS 2 và Gazebo Sim. Robot thực hiện lần lượt hai điểm giao hàng, sử dụng A* để xác định tuyến, Bézier để làm mượt đường, LiDAR để phát hiện vật cản và DWA thích nghi Ackermann để điều khiển.

Hệ thống kết hợp bản đồ trường học, các vật cản tĩnh ngẫu nhiên, hoạt ảnh giao hàng và cơ chế dừng ở đoạn đường thi công. Việc chia các chức năng thành node và sử dụng thông báo trạng thái giúp theo dõi rõ toàn bộ quy trình. Đề tài tạo nền tảng cho việc nghiên cứu tiếp robot tự hành trong môi trường thực tế.

## 8.2. Hướng phát triển

- Hoàn thiện định vị bằng cách kết hợp các nguồn cảm biến.
- Mở rộng khả năng tìm đường khi môi trường thay đổi và khi tuyến bị đóng.
- Nâng cấp phát hiện vật cản động trong các nghiên cứu tiếp theo.
- Xây dựng cơ chế giao hàng thực tế, quản lý nhiều đơn hàng và quay về kho.
- Chế tạo robot mẫu, hiệu chỉnh cảm biến, thử nghiệm trong khu vực kiểm soát.

---

<a id="tai-lieu"></a>
# TÀI LIỆU THAM KHẢO

1. [ROS 2 Documentation](https://docs.ros.org/en/jazzy/) — node, topic, QoS và công cụ ROS 2.
2. [Gazebo Sim Documentation](https://gazebosim.org/docs/harmonic/) — môi trường, cảm biến và mô phỏng.
3. [ROS–Gazebo Integration](https://gazebosim.org/docs/harmonic/ros2_integration/) — kết nối ROS 2 và Gazebo.
4. [SDFormat](http://sdformat.org/spec?ver=1.10) — định dạng mô tả robot và world.
5. [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136), Hart, Nilsson, Raphael (1968) — tài liệu A*.
6. [The Dynamic Window Approach to Collision Avoidance](https://doi.org/10.1109/100.580977), Fox, Burgard, Thrun (1997) — tài liệu DWA.
7. [NumPy Documentation](https://numpy.org/doc/stable/) — tính toán mảng và vector hóa.
8. [Repository dự án](https://github.com/ManchesterUnited-22/delivery_robot).

<a id="danh-sach-anh"></a>
# DANH SÁCH ẢNH CẦN BỔ SUNG

Tạo thư mục lưu ảnh trong repository:

```bash
mkdir -p docs/images/parts
```

### A. Ảnh linh kiện thực tế — tìm ảnh bên ngoài

Các ảnh này dùng để minh họa phần cứng tương ứng, **không lấy ảnh chụp Gazebo cho từng linh kiện**. Ưu tiên ảnh có giấy phép sử dụng phù hợp hoặc ảnh chính thức của nhà sản xuất, ghi nguồn.

| Tên ảnh | Nội dung |
|---|---|
| `parts/chassis.jpg` | Khung chassis thật và bánh xe Ackermann |
| `parts/drive_steering.jpg` | Động cơ, driver hoặc servo, cơ cấu lái thật |
| `parts/lidar.jpg` | LiDAR 2D thực tế |
| `parts/encoder.jpg` | Encoder hoặc động cơ có encoder |
| `parts/imu.jpg` | Module IMU |
| `parts/camera.jpg` | Module camera |
| `parts/gps.jpg` | GPS/GNSS và antenna |
| `parts/cargo_box.jpg` | Khoang hàng của robot thực |
| `parts/controller_power.jpg` | Bộ xử lý, điều khiển và pin tham khảo |

### B. Ảnh hệ thống và sơ đồ — chụp hoặc minh họa theo dự án

| Tên ảnh | Nội dung |
|---|---|
| `overview.png` | Tổng quan robot và campus |
| `gazebo.png` | Giao diện Gazebo |
| `ros_graph.png` | Đồ thị node/topic |
| `road_graph.png` | Bản đồ có chú thích tuyến |
| `bezier_path.png` | Sơ đồ bo góc |
| `lidar_scan.png` | Dữ liệu cảm biến hoặc sơ đồ xử lý LiDAR |
| `avoidance_sequence.png` | Trình tự tránh vật cản |
| `dwa_trajectories.png` | Sơ đồ quỹ đạo DWA (minh họa) |
| `random_obstacles.png` | Các bố trí vật cản với seed khác nhau |
| `campus_map.png` | Bản đồ nhìn từ trên cao |
| `robot_closeup.png` | Mô hình robot trong Gazebo |
| `delivery_library.png` | Giao hàng thư viện |
| `turn_lecture.png` | Xe rẽ trái tới giảng đường |
| `delivery_lecture.png` | Giao hàng giảng đường |
| `avoid_obstacles.png` | Xe đang tránh vật cản |
| `blocked_road.png` | Xe dừng trước rào |
| `mission_log.png` | Log terminal hoàn thành |

Các dòng chèn ảnh đã được đặt sẵn trong README dưới dạng comment HTML để tránh hiển thị ảnh lỗi khi chưa có file. Sau khi lưu ảnh đúng tên và đường dẫn, bỏ ký hiệu comment bao quanh dòng ảnh, ví dụ:

```markdown
![Cảm biến LiDAR thực tế tham khảo](docs/images/parts/lidar.jpg)

*Nguồn: [Tên tác giả hoặc trang sản phẩm](URL nguồn ảnh).*
```

Có thể sử dụng cùng ảnh hoặc ghép nhiều ảnh phù hợp nếu muốn giảm độ dài báo cáo. Không cần chèn tất cả ảnh ngay lần đầu, ưu tiên ảnh linh kiện chính và minh chứng hoàn thành nhiệm vụ.

---

**Nhóm thực hiện:** Ngô Văn Lập · Nguyễn Minh Huy · Lê Thị Anh Mỹ · Lê Bùi Trung Kiên.
