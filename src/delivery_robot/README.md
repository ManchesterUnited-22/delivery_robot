# XÂY DỰNG VÀ MÔ PHỎNG ROBOT GIAO HÀNG TỰ HÀNH TRONG KHUÔN VIÊN TRƯỜNG HỌC

**Ứng dụng ROS 2, Gazebo Sim và kết hợp thuật toán A* – Dynamic Window Approach (DWA)**

> Báo cáo đồ án kỹ thuật | Autonomous Campus Delivery Robot

| Thông tin | Nội dung |
|---|---|
| Trường | [Điền tên trường] |
| Khoa / Bộ môn | [Điền tên khoa hoặc bộ môn] |
| Học phần | [Điền tên học phần] |
| Giảng viên hướng dẫn | [Điền họ tên giảng viên] |
| Nhóm thực hiện | 04 thành viên |
| Mã nguồn | [ManchesterUnited-22/delivery_robot](https://github.com/ManchesterUnited-22/delivery_robot) |
| Phiên bản báo cáo | Mô phỏng nhiệm vụ liên tục, vật cản tĩnh ngẫu nhiên |

## Thành viên thực hiện

| STT | Họ và tên | Mã số sinh viên | Nhiệm vụ thực tế |
|:---:|---|---|---|
| 1 | Ngô Văn Lập | [MSSV] | [Điền phân công] |
| 2 | Nguyễn Minh Huy | [MSSV] | [Điền phân công] |
| 3 | Lê Thị Anh Mỹ | [MSSV] | [Điền phân công] |
| 4 | Lê Bùi Trung Kiên | [MSSV] | [Điền phân công] |

<!-- TODO: Điền thông tin trường, khoa, giảng viên, MSSV và phân công đúng thực tế. -->

> **Hình 0.1 — Tổng quan robot giao hàng tự hành trong trường học.**  
> Chèn ảnh chụp Gazebo lúc robot đang chạy trên đường nhựa, thấy rõ các tòa nhà, điểm giao hàng, vật cản và khu vực thi công. Ưu tiên ảnh ngang tỷ lệ 16:9.
<!-- ![Tổng quan robot giao hàng](docs/images/overview.png) -->

## Mục lục

- [Lời mở đầu](#loi-mo-dau)
- [Tóm tắt đề tài](#tom-tat)
- [Chương 1. Tổng quan đề tài](#chuong-1)
  - [1.1 Bối cảnh và bài toán](#1-1)
  - [1.2 Mục tiêu và yêu cầu](#1-2)
  - [1.3 Phạm vi và đối tượng](#1-3)
- [Chương 2. Cơ sở lý thuyết và công nghệ](#chuong-2)
  - [2.1 ROS 2 và mô hình truyền thông](#2-1)
  - [2.2 Gazebo Sim, SDF và ROS–Gazebo Bridge](#2-2)
  - [2.3 Python, NumPy, Pillow và công cụ phát triển](#2-3)
  - [2.4 Các khái niệm robot tự hành](#2-4)
- [Chương 3. Thiết kế hệ thống và mô hình robot](#chuong-3)
  - [3.1 Kiến trúc tổng thể](#3-1)
  - [3.2 Thành phần robot và linh kiện](#3-2)
  - [3.3 Giao tiếp topic, message và QoS](#3-3)
  - [3.4 Hệ tọa độ, động học và dữ liệu cảm biến](#3-4)
- [Chương 4. Thiết kế và triển khai thuật toán](#chuong-4)
  - [4.1 Mô hình đồ thị đường đi](#4-1)
  - [4.2 Thuật toán A*](#4-2)
  - [4.3 Làm mượt đường bằng Bézier](#4-3)
  - [4.4 Xử lý LiDAR và phát hiện vật cản](#4-4)
  - [4.5 Tránh vật cản cục bộ và giới hạn vùng đường](#4-5)
  - [4.6 Thuật toán DWA thích nghi với Ackermann](#4-6)
  - [4.7 Điều khiển vận tốc và dừng an toàn](#4-7)
  - [4.8 Bố trí vật cản tĩnh ngẫu nhiên](#4-8)
  - [4.9 Điều phối nhiệm vụ và hoạt ảnh giao hàng](#4-9)
  - [4.10 Tối ưu hiệu năng](#4-10)
- [Chương 5. Xây dựng môi trường và tổ chức mã nguồn](#chuong-5)
  - [5.1 Bản đồ trường học](#5-1)
  - [5.2 Cấu trúc mã nguồn](#5-2)
  - [5.3 Luồng triển khai và tích hợp](#5-3)
- [Chương 6. Cài đặt và vận hành](#chuong-6)
  - [6.1 Môi trường và thư viện](#6-1)
  - [6.2 Build và chạy mô phỏng](#6-2)
  - [6.3 Giám sát, điều chỉnh và khắc phục lỗi](#6-3)
- [Chương 7. Giao diện và minh họa hoạt động](#chuong-7)
- [Chương 8. Kiểm thử và đánh giá](#chuong-8)
  - [8.1 Kịch bản và tiêu chí](#8-1)
  - [8.2 Kiểm thử thuật toán ngoại tuyến](#8-2)
  - [8.3 Đo hiệu năng và thu thập kết quả thực nghiệm](#8-3)
  - [8.4 Ưu điểm và hạn chế](#8-4)
- [Chương 9. Kết luận và hướng phát triển](#chuong-9)
- [Tài liệu tham khảo](#tai-lieu)
- [Phụ lục. Danh sách ảnh cần bổ sung và thuật ngữ](#phu-luc)

---

<a id="loi-mo-dau"></a>
## Lời mở đầu

Trong xu hướng tự động hóa và chuyển đổi số, robot di động tự hành đang được nghiên cứu, phát triển và ứng dụng trong nhiều lĩnh vực như sản xuất, logistics, y tế, thương mại và giáo dục. Tại những khuôn viên có nhiều công trình và lối đi như trường học, nhu cầu vận chuyển tài liệu, giáo trình, bưu phẩm hoặc các vật dụng nhỏ giữa những địa điểm khác nhau đặt ra bài toán xây dựng phương tiện có khả năng di chuyển độc lập, xác định tuyến đường phù hợp và phản ứng với vật cản trong quá trình vận hành.

Khác với việc điều khiển xe từ xa, robot tự hành cần tiếp nhận thông tin từ môi trường, ước lượng vị trí, lập kế hoạch đường đi, lựa chọn lệnh điều khiển và giám sát trạng thái nhiệm vụ. Những thành phần này phải phối hợp đồng bộ để hạn chế va chạm, không đi vào vùng cấm và hoàn thành mục tiêu theo đúng thứ tự. Bên cạnh đó, một hệ thống mô phỏng trực quan giúp việc nghiên cứu, kiểm thử và đánh giá thuật toán trở nên thuận tiện hơn trước khi xem xét triển khai trên phần cứng thực tế.

Xuất phát từ các vấn đề trên, nhóm thực hiện đề tài **“Xây dựng và mô phỏng robot giao hàng tự hành trong khuôn viên trường học”**, sử dụng ROS 2 làm nền tảng trao đổi dữ liệu và điều phối các tiến trình, Gazebo Sim làm môi trường mô phỏng ba chiều, kết hợp thuật toán A* để lập kế hoạch tuyến đường với phương pháp DWA được điều chỉnh cho mô hình xe lái Ackermann để điều khiển và tránh vật cản cục bộ.

Đồ án tập trung xây dựng một quy trình giao hàng hoàn chỉnh: robot khởi hành từ khu vực kho, giao hàng lần lượt tại thư viện và giảng đường, tiếp tục di chuyển qua những khu vực có vật cản tĩnh rồi dừng an toàn khi phát hiện tuyến đường bị đóng do thi công. Những vật cản được bố trí theo các vị trí ngẫu nhiên có kiểm soát để tăng tính đa dạng của môi trường thử nghiệm. Hệ thống đồng thời cung cấp thông tin trạng thái qua terminal và minh họa quá trình giao hàng bằng hoạt ảnh trong Gazebo.

Nhóm mong muốn thông qua đề tài có thể vận dụng kiến thức về lập trình, hệ thống robot, mô hình động học, thuật toán tìm đường, xử lý dữ liệu cảm biến và tích hợp phần mềm vào một sản phẩm mô phỏng có tính thực tiễn. Do giới hạn của phạm vi đồ án, hệ thống hiện được đánh giá trong môi trường ảo; việc chế tạo phần cứng và kiểm chứng an toàn ngoài đời thực là hướng nghiên cứu tiếp theo.

<a id="tom-tat"></a>
## Tóm tắt đề tài

Hệ thống mô phỏng robot giao hàng tự hành được xây dựng theo kiến trúc phân tán gồm ba node ROS 2 chính: **AStarNode** lập kế hoạch đường đi toàn cục theo mạng đường đã biết; **DWANode** xử lý odometry, LiDAR, bám tuyến đường, tạo đường tránh và lựa chọn vận tốc – góc lái; **MissionNode** điều phối các chặng, thực hiện hoạt ảnh giao hàng và phát hiện kết thúc nhiệm vụ. Gazebo Sim cung cấp mô hình robot, thế giới trường học, mô phỏng chuyển động và cảm biến; ROS–Gazebo Bridge chuyển đổi các message giữa hai nền tảng.

Mạng đường được mô hình hóa thành đồ thị có hướng và các hình chữ nhật biểu diễn vùng được phép chạy. A* tìm đường theo chi phí khoảng cách Euclid, sau đó đường được bo góc bằng Bézier bậc hai và chia thành các waypoint nhỏ. Bộ điều khiển cục bộ sử dụng các phép chiếu hình học, lựa chọn đường tránh theo vùng vật cản, dự báo chuyển động Ackermann và đánh giá tối đa 63 cặp vận tốc – góc lái trong mỗi vòng điều khiển. Quỹ đạo không phù hợp với giới hạn mặt đường hoặc quá gần vật cản bị loại bỏ. Hệ thống áp dụng tính toán vector hóa bằng NumPy nhằm giảm tải thuật toán mà không phải cắt giảm chất lượng đồ họa.

Kết quả của đề tài là một mô phỏng nhiệm vụ liên tục có hai điểm giao hàng và một tình huống dừng trước đường bị chặn. Trong phạm vi bản đồ thiết kế, vị trí chướng ngại vật có thể thay đổi giữa các lần chạy và tái lập bằng seed. Các thông số đo thực tế, ảnh giao diện và log nghiệm thu được bổ sung từ các lần chạy trên máy của nhóm.

**Từ khóa:** ROS 2, Gazebo Sim, robot tự hành, A*, DWA, Ackermann, LiDAR, odometry, Bézier, tránh vật cản, điều phối nhiệm vụ.

---

<a id="chuong-1"></a>
# CHƯƠNG 1. TỔNG QUAN ĐỀ TÀI

<a id="1-1"></a>
## 1.1. Bối cảnh và phát biểu bài toán

Một robot giao hàng trong khuôn viên trường học cần giải quyết đồng thời ba vấn đề:

1. **Đi đâu?** Lựa chọn tuyến đường từ điểm hiện tại đến địa điểm giao hàng theo mạng đường cho phép.
2. **Đi như thế nào?** Điều khiển tốc độ và hướng lái phù hợp với đặc tính chuyển động của xe, bám đường, phát hiện và tránh vật cản.
3. **Thực hiện nhiệm vụ gì tiếp theo?** Dừng tại nơi giao hàng, mô phỏng chuyển giao kiện hàng, tiếp tục đến điểm kế tiếp hoặc kết thúc khi gặp điều kiện an toàn.

Đường đi ngắn nhất về hình học không nhất thiết là đường phù hợp. Chẳng hạn, đường thẳng nối kho và giảng đường có thể đi xuyên bãi cỏ hoặc qua công trình. Vì vậy, hệ thống phải phân biệt vùng giao thông cho phép với vùng không được phép chạy. Ngoài ra, một tuyến đường hợp lệ tại thời điểm lập kế hoạch có thể xuất hiện xe đẩy, thùng rác hoặc khu sửa chữa nằm trên đường; lúc này robot cần điều chỉnh cục bộ thay vì tiếp tục bám đường một cách cứng nhắc.

### Bài toán cụ thể trong đồ án

- Điểm xuất phát: kho hàng (`DEPOT`).
- Điểm giao hàng thứ nhất: thư viện (`LIBRARY`), cùng phía làn xuất phát.
- Điểm giao hàng thứ hai: giảng đường (`LECTURE`), cần rẽ trái vào nhánh đường tiếp cận.
- Sau khi giao xong, robot chạy tiếp theo vòng đường nội bộ, trở lại đường chính.
- Vật cản tĩnh được bố trí ở bốn khu vực khác nhau. Robot tránh khi chúng cản hành lang di chuyển, không nhất thiết phải đổi hướng nếu vật cản đã nằm ngoài hành lang.
- Rào chắn toàn chiều ngang đường biểu diễn đoạn đường đóng do thi công. Robot phải dừng trước rào, không lách qua bãi cỏ hoặc cố vượt rào.
- Nhiệm vụ kết thúc khi đã giao hai kiện và dừng an toàn; không quay lại kho trong phiên bản này.

<a id="1-2"></a>
## 1.2. Mục tiêu và yêu cầu

### 1.2.1. Mục tiêu tổng quát

Xây dựng hệ thống mô phỏng robot giao hàng có khả năng tự lập tuyến, điều khiển chuyển động và thực hiện tuần tự nhiều điểm giao hàng trong môi trường trường học được thiết kế bằng Gazebo Sim.

### 1.2.2. Mục tiêu cụ thể

- Xây dựng phương tiện di động có hệ thống lái, cảm biến và khả năng nhận lệnh vận tốc.
- Mô hình hóa trường học, đường chính, đường nhánh, vị trí công trình, các điểm nhận hàng và vật cản.
- Triển khai A* trên đồ thị tuyến đường đã biết.
- Làm mượt đường đi ở góc rẽ và tạo waypoint phục vụ bám đường.
- Triển khai DWA theo mô hình Ackermann, kết hợp dữ liệu LiDAR và vị trí robot.
- Kiểm tra kích thước quy ước của robot trong vùng đường, phát hiện vật cản và tạo đường tránh phù hợp.
- Tạo vị trí vật cản ngẫu nhiên có kiểm soát, hỗ trợ tái lập lần chạy.
- Điều phối quá trình giao hai kiện hàng bằng máy trạng thái.
- Giảm chi phí tính toán thuật toán để mô phỏng mượt hơn.
- Cung cấp môi trường trực quan và thông tin log giúp trình diễn, kiểm thử và phân tích.

### 1.2.3. Yêu cầu chức năng

| Mã | Chức năng | Điều kiện chấp nhận |
|---|---|---|
| F01 | Khởi tạo hệ thống | Thế giới và robot xuất hiện đúng tên world, các node và bridge hoạt động |
| F02 | Định vị trong mô phỏng | Nhận odometry, quy đổi tọa độ về hệ bản đồ |
| F03 | Lập kế hoạch toàn cục | A* trả tuyến hợp lệ tới đích của từng chặng |
| F04 | Bám đường | Robot duy trì chuyển động trên mặt đường, bo góc và rẽ tới điểm đích |
| F05 | Phát hiện vật cản | Đọc dữ liệu LiDAR, xác định điểm phản hồi trong hệ bản đồ |
| F06 | Tránh vật cản tĩnh | Chọn đường tránh khi hành lang bị cản và có quỹ đạo hợp lệ |
| F07 | Giao hàng cùng làn | Dừng tại thư viện, thực hiện hoạt ảnh, tiếp tục nhiệm vụ |
| F08 | Giao hàng qua nhánh trái | Rẽ tới giảng đường, dừng và thực hiện giao kiện thứ hai |
| F09 | Ngẫu nhiên hóa vật cản | Bốn vị trí phân bố trái, phải, giữa, sát lề; ghi seed |
| F10 | Dừng trước đường đóng | Phát hiện rào bằng LiDAR, dừng và xác nhận trạng thái BLOCKED |
| F11 | Theo dõi trạng thái | Terminal hiển thị chặng, đường đi, giao hàng, tránh vật cản và kết thúc |

### 1.2.4. Yêu cầu phi chức năng

- **Tính an toàn trong mô phỏng:** loại trừ quỹ đạo đi ra ngoài vùng đường hoặc quá gần điểm LiDAR; dừng khi thiếu dữ liệu cảm biến cần thiết.
- **Tính mô-đun:** tách bản đồ, lập kế hoạch, điều khiển, điều phối nhiệm vụ và khởi chạy.
- **Tính tái lập:** có thể dùng cùng seed để tái tạo cách bố trí vật cản.
- **Tính trực quan:** quan sát toàn cảnh và thay đổi góc nhìn bằng công cụ camera của Gazebo.
- **Tính hiệu năng:** điều khiển theo chu kỳ thời gian mô phỏng 0,1 giây, giảm phép tính lặp bằng NumPy.
- **Tính bảo trì:** dùng các hằng số có tên rõ ràng cho thông số xe, tốc độ, tọa độ và ngưỡng an toàn.

<a id="1-3"></a>
## 1.3. Phạm vi và đối tượng nghiên cứu

| Nội dung | Phạm vi hiện tại |
|---|---|
| Môi trường | Thế giới 3D trường học dựng sẵn, đường đi đã biết |
| Robot | Phương tiện mô phỏng lái Ackermann |
| Cảm biến điều hướng | LiDAR và odometry |
| Cảm biến bổ sung | Camera, IMU, GPS được kết nối qua bridge; không phải đầu vào bắt buộc của thuật toán hiện tại |
| Nhiệm vụ | Hai điểm giao hàng, sau đó dừng trước đoạn đường thi công |
| Vật cản | Tĩnh; vị trí ngẫu nhiên theo bốn vùng đã thiết kế |
| Điều khiển | Tự động, tiến về phía trước; không triển khai lùi hoặc quay tại chỗ như robot vi sai |
| Giao diện | Gazebo Sim và log terminal |
| Giao hàng | Hoạt ảnh mô phỏng bằng mô hình kiện hàng và nắp thùng; không có tay máy vật lý |

**Giới hạn phạm vi:** phiên bản cuối không sử dụng vật cản động, đèn xi nhan, xử lý đèn giao thông, bảng chọn kịch bản Tkinter, SLAM, Nav2, nhận diện đối tượng bằng AI, giao tiếp với máy chủ đơn hàng hoặc cơ cấu giao hàng vật lý. Những công nghệ này không được xem là chức năng đã triển khai. Hệ thống không phải sản phẩm đủ điều kiện vận hành an toàn trên đường thực.

---

<a id="chuong-2"></a>
# CHƯƠNG 2. CƠ SỞ LÝ THUYẾT VÀ CÔNG NGHỆ SỬ DỤNG

<a id="2-1"></a>
## 2.1. ROS 2 (Robot Operating System 2)

ROS 2 là hệ sinh thái phần mềm mã nguồn mở hỗ trợ phát triển hệ thống robot theo kiến trúc mô-đun. ROS 2 không phải hệ điều hành thay thế Linux; nó cung cấp middleware, thư viện lập trình, cơ chế giao tiếp, công cụ quản lý tiến trình và hệ sinh thái package. Trong đồ án, các thành phần lập đường, điều khiển và quản lý nhiệm vụ được triển khai dưới dạng các node riêng biệt bằng thư viện Python `rclpy` [1].

### 2.1.1. Node

Node là một đơn vị thực thi trong đồ thị ROS. Một node thực hiện một nhiệm vụ xác định và có thể giao tiếp với các node khác.

| Node | Trách nhiệm |
|---|---|
| `a_star_node` | Nhận yêu cầu, chạy A*, làm mượt và xuất waypoint |
| `dwa_node` | Đọc cảm biến, cập nhật vị trí, tránh vật cản, điều khiển xe |
| `mission_node` | Quản lý trình tự giao hàng, hoạt ảnh và trạng thái nhiệm vụ |
| `parameter_bridge` | Chuyển đổi kiểu message ROS 2 và Gazebo Transport |
| `ros_gz_sim create` | Khởi tạo entity robot vào world; tiến trình dùng khi khởi động |

### 2.1.2. Topic, Publisher và Subscriber

Topic là kênh truyền dữ liệu theo mô hình publish/subscribe. Publisher gửi message vào topic; subscriber đăng ký để nhận message mà không cần truy cập trực tiếp đối tượng của publisher. Ví dụ, `dwa_node` đăng ký `/scan` để nhận LaserScan và phát `/cmd_vel` để chuyển lệnh vận tốc cho Gazebo.

Ưu điểm của kiến trúc này là các module có thể phát triển, giám sát và thay đổi độc lập. ROS 2 thường sử dụng DDS thông qua lớp RMW để truyền message. Báo cáo không cố định một nhà cung cấp DDS vì phiên bản cài đặt thực tế quyết định RMW được sử dụng.

### 2.1.3. Quality of Service (QoS)

QoS quy định cách lưu và truyền thông tin giữa publisher và subscriber: độ tin cậy, lịch sử, độ bền dữ liệu và nhiều chính sách khác [2].

- `qos_profile_sensor_data`: được dùng cho subscriber nhận LaserScan và Odometry; phù hợp dữ liệu cảm biến cập nhật liên tục, ưu tiên mẫu mới thay vì chờ gửi lại toàn bộ mẫu cũ.
- `RELIABLE` + `TRANSIENT_LOCAL` + depth = 1: dùng cho đường toàn cục và đường nhiệm vụ, cho phép subscriber tương thích nhận message mới nhất đã được publisher lưu trong thời gian publisher còn tồn tại.
- Các topic nhiệm vụ, trạng thái và vận tốc thông thường sử dụng depth 10 theo cấu hình tạo publisher/subscriber.

Các chính sách cần tương thích giữa hai đầu. Nếu bridge có publisher và node có subscriber cấu hình QoS không tương thích, topic có thể tồn tại nhưng node không nhận dữ liệu.

### 2.1.4. Đồng hồ mô phỏng

Gazebo có thể chạy nhanh, chậm hoặc tạm dừng so với thời gian thực. Do đó, đồ án bridge thời gian của world `/world/delivery_world/clock` về topic ROS `/clock` và bật tham số `use_sim_time` cho ba node. Timer điều khiển và timer nhiệm vụ sử dụng đồng hồ mô phỏng thay vì mặc định dựa trên thời gian hệ điều hành [3].

Khi mô phỏng pause, thời gian mô phỏng không tiếp tục như bình thường; các timer và thời gian chờ hoạt ảnh dựa trên clock cũng được đồng bộ theo đó. Việc reset toàn bộ world hoặc xóa entity vẫn có thể đòi hỏi khởi chạy lại hệ thống; phiên bản hiện tại không cam kết khôi phục nhiệm vụ sau mọi kiểu reset.

<a id="2-2"></a>
## 2.2. Gazebo Sim, SDF và ROS–Gazebo Bridge

### 2.2.1. Gazebo Sim

Gazebo Sim là môi trường mô phỏng robot với hệ thống vật lý, đồ họa 3D, mô phỏng cảm biến, các plugin điều khiển và giao diện quản lý entity. Gazebo giúp nhóm thử nghiệm thuật toán mà chưa cần chế tạo robot thật.

Trong đồ án, Gazebo có các nhiệm vụ:

- Tạo thế giới trường học, nền đất, công trình, đường nhựa, cây xanh và vật cản.
- Mô phỏng thân xe, bánh xe, các khớp và cơ chế điều khiển lái.
- Sinh dữ liệu LaserScan, odometry và các dữ liệu cảm biến bổ sung được khai báo trong mô hình.
- Nhận lệnh vận tốc, tính chuyển động robot.
- Hiển thị trạng thái robot và hoạt ảnh giao hàng trong giao diện 3D.

### 2.2.2. Simulation Description Format (SDF)

SDF là định dạng XML dùng mô tả robot và thế giới mô phỏng [4]. Các thành phần cơ bản:

| Thẻ | Ý nghĩa |
|---|---|
| `<world>` | Môi trường chứa model, ánh sáng và plugin |
| `<model>` | Đối tượng robot, công trình hoặc đạo cụ |
| `<link>` | Thành phần vật lý của model |
| `<joint>` | Liên kết cơ khí giữa các link, quy định bậc tự do |
| `<pose>` | Tọa độ và góc quay của đối tượng |
| `<inertial>` | Khối lượng và tensor quán tính |
| `<collision>` | Hình học dùng để mô phỏng va chạm |
| `<visual>` | Hình học, vật liệu và màu sắc phục vụ hiển thị |
| `<sensor>` | Đặc tả cảm biến, kiểu dữ liệu, thông số |
| `<plugin>` | Tích hợp hệ điều khiển, cảm biến hoặc chức năng Gazebo |
| `<physics>` | Tham số bộ giải vật lý, bước thời gian và tốc độ mục tiêu |

Bản đồ được sinh bằng Python trong `campus.py`, sử dụng SDF 1.10 và tạo các texture PNG cục bộ. Mô hình xe được lấy từ `models/delivery_robot/delivery_robot.sdf`. Cần phân biệt **visual** và **collision**: một biển báo hoặc chi tiết trang trí có thể chỉ có tác dụng hiển thị; LiDAR và vật lý phụ thuộc vào cách bộ mô phỏng và hình học đối tượng được thiết lập. Các phép tránh của thuật toán còn dựa vào dữ liệu scan thực tế, không suy ra chỉ từ màu sắc hay hình ảnh.

### 2.2.3. ROS–Gazebo Bridge

Gazebo sử dụng Gazebo Transport và message riêng thay vì trực tiếp dùng toàn bộ kiểu message ROS. Package `ros_gz_bridge` đóng vai trò chuyển đổi hai hệ thống [5].

Ví dụ:

- ROS `geometry_msgs/msg/Twist` → Gazebo `gz.msgs.Twist`: gửi tốc độ.
- Gazebo `gz.msgs.LaserScan` → ROS `sensor_msgs/msg/LaserScan`: nhận điểm đo LiDAR.
- Gazebo `gz.msgs.Odometry` → ROS `nav_msgs/msg/Odometry`: nhận vị trí và vận tốc.
- Gazebo `gz.msgs.Clock` → ROS `rosgraph_msgs/msg/Clock`: đồng bộ thời gian.

Package `ros_gz_sim` hỗ trợ tương tác với Gazebo từ ROS 2. Lệnh `create` được sử dụng để spawn robot vào world đang chạy. Hệ thống chỉ khởi động các node điều khiển sau khi quá trình tạo robot kết thúc thành công.

### 2.2.4. Hệ vật lý và đồ họa

Bản đồ hiện tại sử dụng OGRE 2 cho kết xuất hình ảnh, bật đổ bóng và ánh sáng môi trường được điều chỉnh để công trình, cây cối và mặt đường dễ quan sát. Lưới nền được tắt, các đoạn đường được dựng bằng những hình khối lớn thay vì lát bằng nhiều ô vuông nhỏ.

Tham số vật lý:

- `max_step_size = 0.004` giây, tương đương mục tiêu 250 bước mô phỏng trên mỗi giây mô phỏng.
- `real_time_factor = 1`: đặt mục tiêu 1 giây mô phỏng tương ứng 1 giây thực.

Real Time Factor thực tế có thể thấp hơn giá trị mục tiêu khi CPU hoặc GPU quá tải. Việc giữ đồ họa đẹp không đảm bảo luôn đạt RTF = 1 trên mọi máy.

<a id="2-3"></a>
## 2.3. Python, NumPy, Pillow và công cụ phát triển

| Công nghệ | Vai trò trong đồ án | Ví dụ cụ thể |
|---|---|---|
| Python 3 | Ngôn ngữ triển khai thuật toán và node | Các file `campus.py`, `a_star_node.py`, `dwa_node.py`, `mission_node.py` |
| `rclpy` | API ROS 2 dành cho Python | Node, publisher, subscriber, timer, QoS |
| `heapq` | Hàng đợi ưu tiên min-heap | Lấy nút có điểm f nhỏ nhất trong A* |
| `math` | Hàm hình học và lượng giác | sin, cos, tan, atan2, hypot |
| NumPy | Tính toán vector và ma trận | Dự báo đồng thời nhiều quỹ đạo DWA, kiểm tra khoảng cách |
| Pillow (PIL) | Sinh texture PNG và biển tên | Các nhãn công trình, khu vực thi công |
| `random` | Ngẫu nhiên có kiểm soát | Xáo trộn vị trí vật cản theo seed |
| JSON | Mã hóa dữ liệu nhiệm vụ | Yêu cầu, đường đi, trạng thái theo id |
| `threading`, `queue` | Xử lý hoạt ảnh tách khỏi callback | Luồng animation và trả kết quả về timer nhiệm vụ |
| `subprocess` | Gọi lệnh Gazebo từ Python | Gọi service cập nhật pose kiện hàng, nắp thùng |
| ROS Launch | Tổ chức khởi chạy | `demo.launch.py`, xử lý sự kiện spawn |
| ament / colcon | Đóng gói, build và source workspace ROS | `colcon build --symlink-install` |
| Git / GitHub | Quản lý mã nguồn | Lưu phiên bản, chia sẻ dự án |
| Linux / Ubuntu | Môi trường thực thi ROS 2 | Workspace và shell Bash |

NumPy dùng các phép toán mảng và broadcasting [6] để thay thế các vòng lặp Python qua từng ứng viên. Điều này phù hợp với DWA vì tất cả ứng viên có cùng cấu trúc cập nhật trạng thái và kiểm tra va chạm. Pillow hỗ trợ tạo ảnh texture cục bộ [7]; code sinh bản đồ có cơ chế dùng màu thông thường khi không có texture thích hợp, nhưng nên cài Pillow để hiển thị đầy đủ biển tên.

> Phiên bản ROS 2, Gazebo, hệ điều hành, Python và máy tính sử dụng khi nghiệm thu cần lấy từ máy chạy thật; không suy đoán phiên bản chỉ dựa vào tên dự án. Xem cách ghi nhận ở Chương 6.

<a id="2-4"></a>
## 2.4. Các khái niệm robot tự hành

| Khái niệm | Giải thích trong đề tài |
|---|---|
| Global planning | Tìm tuyến đường từ điểm đầu đến điểm đích dựa trên đồ thị trường học |
| Local planning | Điều chỉnh đường và chọn chuyển động ngắn hạn dựa trên cảm biến |
| Waypoint | Điểm tọa độ robot cần bám theo |
| Odometry | Ước lượng vị trí, hướng và vận tốc từ trạng thái chuyển động |
| LiDAR | Cảm biến cung cấp các mẫu khoảng cách theo góc quét |
| Footprint | Vùng chiếm chỗ của thân xe được xấp xỉ bằng hình tròn |
| Path | Tuyến hình học không nhất thiết chứa thông tin thời gian |
| Trajectory | Quỹ đạo dự báo của robot theo thời gian với vận tốc và góc lái cụ thể |
| Feedback control | Dùng trạng thái cập nhật để tính lệnh mới theo chu kỳ |
| FSM | Máy trạng thái hữu hạn, điều phối nhiệm vụ theo các trạng thái rời rạc |

Việc kết hợp global planning và local planning giúp phân tách phạm vi giải quyết vấn đề. A* xác định tuyến đường thuộc mạng đường hợp lệ; DWA cùng bộ tạo đường tránh kiểm tra khả năng di chuyển trong tình huống hiện tại. Không thuật toán nào một mình thay thế toàn bộ các thành phần định vị, cảm biến, điều phối và an toàn.

---

<a id="chuong-3"></a>
# CHƯƠNG 3. THIẾT KẾ HỆ THỐNG VÀ MÔ HÌNH ROBOT

<a id="3-1"></a>
## 3.1. Kiến trúc tổng thể

Hệ thống được chia thành bốn tầng:

1. **Tầng mô phỏng:** robot, cảm biến, campus, vật cản, điểm giao hàng trong Gazebo.
2. **Tầng giao tiếp:** ROS–Gazebo Bridge chuyển dữ liệu cảm biến, thời gian và lệnh điều khiển.
3. **Tầng lập kế hoạch và điều khiển:** A*, Bézier, xử lý LiDAR, định vị odometry, đường tránh và DWA.
4. **Tầng nhiệm vụ và quan sát:** máy trạng thái giao hàng, hoạt ảnh, terminal và GUI Gazebo.

```mermaid
flowchart TD
    M["MissionNode: quản lý nhiệm vụ"] -->|/mission/request| A["AStarNode: A* và Bézier"]
    A -->|/mission/path| D["DWANode: tránh vật cản và điều khiển"]
    A -->|/global_path| P["Theo dõi đường toàn cục"]
    A -->|/mission/status ERROR| M
    D -->|/mission/status| M
    D -->|/cmd_vel| B["ROS–Gazebo Bridge"]
    B --> G["Gazebo: robot và thế giới 3D"]
    G -->|LiDAR, odometry, clock| B
    B -->|/scan, odometry, /clock| D
    B -->|/clock| M
    M -->|set_pose_vector| G
    G --> V["Gazebo GUI"]
    M --> L["Terminal log"]
    A --> L
    D --> L
```

**Hình 3.1 — Kiến trúc hệ thống và luồng trao đổi dữ liệu.** Sơ đồ Mermaid mô tả logic thực tế của các module. Có thể chụp sơ đồ đã render trên GitHub hoặc bổ sung ảnh từ rqt_graph để minh họa đồ thị ROS 2 khi hệ thống đang chạy.
<!-- ![Đồ thị ROS 2 thực tế](docs/images/ros_graph.png) -->

### 3.1.1. Vòng điều khiển phản hồi

Robot không chạy theo một chuỗi lệnh vận tốc được ghi sẵn. Sau khi nhận đường toàn cục, node điều khiển liên tục nhận trạng thái, xử lý dữ liệu, chọn quỹ đạo và gửi lệnh mới. Gazebo thực thi lệnh, sau đó sinh trạng thái cảm biến mới; vòng lặp tiếp tục đến khi tới đích hoặc gặp điều kiện dừng.

```mermaid
flowchart LR
    R["Tuyến tham chiếu A*"] --> C["DWA và kiểm tra an toàn"]
    S["Trạng thái pose"] --> C
    O["Điểm LiDAR"] --> C
    C --> U["Twist v, omega"]
    U --> E["Gazebo / xe Ackermann"]
    E --> S
    E --> O
```

<a id="3-2"></a>
## 3.2. Mô hình robot và các linh kiện

### 3.2.1. Phân biệt mô hình ảo và phần cứng thực

Trong phiên bản đồ án này, robot và linh kiện được mô phỏng bằng SDF và plugin Gazebo. Bảng dưới giải thích chức năng của từng thành phần trong hệ thống và liên hệ với phần cứng tương ứng nếu chế tạo thật. Nhóm không khẳng định đã lắp ráp, mua hoặc sử dụng một mã sản phẩm vật lý cụ thể. Những thông số như loại động cơ, điện áp pin, khối lượng, tầm quét gốc, tần số cảm biến và model thương mại phải được kiểm tra từ SDF hiện tại hoặc thiết kế phần cứng riêng.

| STT | Thành phần | Chức năng | Trạng thái |
|:---:|---|---|---|
| 1 | Chassis / khung xe | Gắn bộ truyền động, bánh xe, cảm biến và thùng hàng | Mô hình 3D |
| 2 | Bánh xe và khớp lái | Tiến và thay đổi hướng theo cơ chế Ackermann | Mô phỏng động học / vật lý |
| 3 | Bộ truyền động | Chuyển lệnh vận tốc thành chuyển động của mô hình | Plugin Gazebo; phần cứng motor chưa triển khai |
| 4 | LiDAR | Đo khoảng cách theo góc, phát hiện vật cản | Mô phỏng và dùng trong điều khiển |
| 5 | Odometry | Cung cấp pose và vận tốc robot | Topic từ mô hình; dùng trực tiếp |
| 6 | IMU | Biểu diễn đo gia tốc và vận tốc góc, có thể hỗ trợ ước lượng tư thế | Có bridge, chưa hợp nhất vào bộ định vị |
| 7 | Camera | Cung cấp hình ảnh môi trường | Có bridge, chưa dùng thị giác để điều hướng |
| 8 | GPS / NavSat | Cung cấp vị trí địa lý mô phỏng | Có bridge, chưa dùng để lập tuyến |
| 9 | Thùng hàng | Khu vực chứa hàng trên thân xe | Mô hình và hoạt ảnh |
| 10 | Kiện hàng và điểm nhận | Biểu diễn quá trình chuyển giao tại thư viện / giảng đường | Đạo cụ mô phỏng |
| 11 | Bộ điều khiển | Tính A*, DWA, nhận cảm biến và phát lệnh | Node ROS 2 chạy trên máy tính |
| 12 | Pin, driver động cơ, máy tính nhúng | Cấp nguồn, điều khiển motor và chạy chương trình nếu chế tạo thật | Định hướng thiết kế; chưa triển khai vật lý |

> **Hình 3.2 — Cấu tạo tổng thể robot.** Chụp xe trong Gazebo ở góc chéo 3/4, thêm chú thích khung xe, bánh trước, bánh sau, khu vực LiDAR, camera và thùng hàng. Chụp thêm một góc bên hông nếu vị trí cảm biến khó nhìn.
<!-- ![Cấu tạo robot](docs/images/robot_components.png) -->

### 3.2.2. Khung xe, bánh xe và hệ thống lái

Khung xe là kết cấu chứa các link, hình học hiển thị, hình học va chạm và vị trí cảm biến. Hệ thống lái Ackermann phù hợp cho mô hình xe vận chuyển nhỏ. Khi rẽ, bánh dẫn hướng thay đổi góc và thân xe đi theo cung cong; hệ thống không thể mặc định xoay quanh tâm tại chỗ như mô hình dẫn động vi sai. Trong mô hình xe đạp tương đương, hai bánh trước được quy về một bánh lái và hai bánh sau được quy về một bánh phía sau.

Bộ điều khiển đang sử dụng chiều dài cơ sở quy ước $L=0.70$ m và góc lái giới hạn $\pm0.50$ rad. Đây là các tham số được sử dụng trong Python; cần đối chiếu với khai báo joint và plugin trong file SDF để bảo đảm mô hình vật lý tương thích. Bán kính footprint không đồng nghĩa với bán kính bánh xe hoặc kích thước chính xác của toàn bộ thân xe.

> **Hình 3.3 — Hệ thống bánh xe và góc lái Ackermann.** Chụp cận cảnh xe lúc rẽ. Có thể vẽ sơ đồ minh họa chiều dài cơ sở L, hướng xe, góc lái δ và bán kính quay. Nếu dùng ảnh linh kiện thật, ghi rõ ảnh minh họa và nguồn.
<!-- ![Cấu tạo bánh xe và hệ lái](docs/images/ackermann_steering.png) -->

### 3.2.3. LiDAR

LiDAR biểu diễn dữ liệu khoảng cách từ cảm biến đến vật thể. Với quét hai chiều, mỗi giá trị khoảng cách ứng với một góc đo trong mặt phẳng. Nhóm sử dụng message `sensor_msgs/msg/LaserScan` với các trường `angle_min`, `angle_increment`, `range_min`, `range_max` và `ranges`.

Ưu điểm là trực tiếp thu được khoảng cách hình học, thuận tiện cho kiểm tra va chạm mà không cần huấn luyện mô hình nhận diện. Hạn chế là cảm biến có thể không nhìn thấy vật quá thấp, vật nằm ngoài mặt phẳng quét, phía khuất hoặc vùng ngoài tầm đo.

Trong code, đầu đo được quy ước lệch về phía trước tâm robot 0,25 m. Chỉ các điểm đo hợp lệ trong phạm vi xử lý tối đa 7 m được giữ lại để lập kế hoạch. Giá trị 7 m là giới hạn xử lý phần mềm, **không phải thông số tầm đo danh định của một thiết bị LiDAR thương mại**.

> **Hình 3.4 — Cảm biến LiDAR trên robot.** Chụp cận cảnh cảm biến trong Gazebo hoặc model editor. Kèm ảnh minh họa tia quét bằng cách biểu diễn LaserScan nếu có công cụ và cấu hình frame thích hợp. Có thể kèm ảnh linh kiện LiDAR thật có chú thích “tham khảo”, không gán tên model thiếu căn cứ.
<!-- ![Cảm biến LiDAR](docs/images/lidar.png) -->

### 3.2.4. Odometry

Odometry mô tả trạng thái di chuyển của robot, thường dựa vào thông tin chuyển động hoặc bộ ước lượng trạng thái. Gazebo cung cấp message `nav_msgs/msg/Odometry` chứa `pose` (vị trí, quaternion hướng) và `twist` (vận tốc tịnh tiến, vận tốc góc). Node điều khiển dùng odometry để xác định vị trí theo hệ bản đồ, hướng quay yaw và tốc độ hiện tại.

Không nên khẳng định hệ thống hiện tại có encoder vật lý hoặc bộ lọc hợp nhất cảm biến. Odometry trong mô phỏng là dữ liệu do mô hình/plugin phát. Ngoài môi trường thực, encoder có thể cần kết hợp IMU và các nguồn định vị khác để hạn chế sai số trượt bánh và tích lũy.

> **Hình 3.5 — Dữ liệu odometry.** Chụp terminal khi chạy `ros2 topic echo /model/delivery_robot/odometry --once`. Nên nhìn rõ frame_id, position, orientation và twist.
<!-- ![Odometry của robot](docs/images/odometry.png) -->

### 3.2.5. IMU, camera và GPS

- **IMU (Inertial Measurement Unit):** đo gia tốc, tốc độ góc và có thể cung cấp quaternion tư thế. Trong hệ thống, bridge `/imu` được khai báo để kết nối dữ liệu. Đây là nền tảng cho việc hợp nhất cảm biến về sau; phiên bản hiện tại lấy yaw từ odometry, không chạy EKF trên IMU.
- **Camera:** cung cấp ảnh từ góc nhìn robot qua `/camera/image_raw`. Camera hỗ trợ quan sát hoặc mở rộng sang nhận diện làn và vật thể. A* và DWA hiện không lấy ảnh làm đầu vào, không có thuật toán xử lý ảnh hoặc mô hình YOLO.
- **GPS (Global Positioning System) / NavSat:** cung cấp dữ liệu latitude, longitude, altitude qua `/gps`. Bản đồ và nhiệm vụ hiện sử dụng hệ tọa độ mét cục bộ; GPS không được chuyển thành điều khiển waypoint.

> **Hình 3.6 — Camera, IMU và GPS.** Chèn ảnh vị trí các sensor trong model hoặc đoạn khai báo sensor tại file SDF; nếu bổ sung ảnh phần cứng, ghi rõ “minh họa công nghệ”. Có thể chụp ảnh camera robot bằng `rqt_image_view` nếu đã cài công cụ.
<!-- ![Camera, IMU và GPS](docs/images/other_sensors.png) -->

### 3.2.6. Khoang hàng và điểm nhận

Xe mang thùng hàng, hai kiện hàng được biểu diễn là `parcel_1`, `parcel_2`. Mô hình `cargo_animation_lid` dùng tạo hoạt ảnh mở và đóng nắp. Khi robot đã dừng ở một điểm giao hàng, node nhiệm vụ điều khiển pose của đạo cụ để minh họa chuyển kiện tới kệ nhận.

Hoạt ảnh không mô phỏng trọng lực và cơ cấu gắp thả thực tế của kiện hàng. Phiên bản này không có bộ truyền động servo mở nắp đã được kiểm chứng hoặc tay máy. Nếu phát triển robot thật, khâu giao nhận sẽ cần cơ cấu mở khoang, khóa bảo vệ và xác nhận nhận hàng riêng.

> **Hình 3.7 — Thùng hàng và kiện hàng.** Chụp khoảnh khắc nắp đang mở, kiện hàng ở giữa xe và kệ nhận, sau đó chụp kiện đã được đặt trên kệ.
<!-- ![Khoang hàng và kiện hàng](docs/images/cargo.png) -->

### 3.2.7. Các thông số cơ bản được cấu hình trong code

| Thông số | Giá trị | Đơn vị | File khai báo |
|---|---:|---|---|
| Điểm xuất phát | (-14, -1) | m | `campus.py` |
| Chiều dài cơ sở L | 0,70 | m | `campus.py` |
| Lệch LiDAR theo trục dọc | 0,25 | m | `campus.py` |
| Bán kính footprint quy ước | 0,62 | m | `campus.py` |
| Cao độ đạo cụ nắp | 0,88 | m | `campus.py` |
| Vận tốc tối đa đặt | 1,20 | m/s | `dwa_node.py` |
| Góc lái tối đa | 0,50 | rad (~28,65°) | `dwa_node.py` |
| Gia tốc giới hạn lấy mẫu | 0,80 | m/s² | `dwa_node.py` |
| Chu kỳ điều khiển | 0,10 | s | `dwa_node.py` |
| Cự ly nhìn trước trên đường | 1,50 | m | `dwa_node.py` |
| Ngưỡng dừng rào | 1,35 | m | `dwa_node.py` |
| Sai số tới đích | 0,32 | m | `dwa_node.py` |
| Vận tốc xác nhận đã dừng | < 0,06 | m/s | `dwa_node.py` |

### 3.2.8. Linh kiện cần nghiên cứu khi chế tạo robot thực (đề xuất)

Đây là danh mục định hướng mở rộng, không phải BOM đã mua hoặc phần cứng đã thực hiện.

| Hạng mục | Yêu cầu cần xác định |
|---|---|
| Khung và bánh | Kích thước, chiều dài cơ sở, khối lượng, tải trọng, độ bám |
| Động cơ và driver | Mô-men, tốc độ, điện áp, dòng điện, điều khiển vận tốc |
| Cơ cấu lái | Loại actuator, giới hạn góc, hiệu chỉnh Ackermann |
| Encoder | Độ phân giải, tốc độ lấy mẫu, sai số |
| LiDAR | Góc quét, tầm đo, độ phân giải, công suất, driver ROS 2 |
| IMU | Dải đo, tần số, nhiễu, hiệu chuẩn |
| Camera | Vị trí, FOV, độ phân giải, kết nối |
| Bộ định vị GNSS (nếu sử dụng) | Độ chính xác, khả năng làm việc gần công trình |
| Máy tính nhúng và vi điều khiển | Năng lực xử lý, giao tiếp điều khiển và watchdog |
| Pin và bảo vệ | Điện áp, dung lượng, BMS, cầu chì, công tắc ngắt khẩn cấp |
| Khoang hàng | Tải trọng, cơ cấu chốt, chống rơi, xác nhận giao hàng |

Các model linh kiện, thông số điện và cơ khí chỉ được quyết định khi có yêu cầu tải trọng, ngân sách và thiết kế thực tế.

<a id="3-3"></a>
## 3.3. Thiết kế giao tiếp giữa các thành phần

### 3.3.1. Các topic của ROS 2

| Topic | Kiểu message ROS 2 | Publisher → Subscriber / đích sử dụng |
|---|---|---|
| `/mission/request` | `std_msgs/msg/String` | MissionNode → AStarNode |
| `/mission/path` | `std_msgs/msg/String` | AStarNode → DWANode |
| `/global_path` | `geometry_msgs/msg/PoseArray` | AStarNode → công cụ quan sát |
| `/mission/status` | `std_msgs/msg/String` | DWANode / AStarNode → MissionNode |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo qua bridge → DWANode |
| `/model/delivery_robot/odometry` | `nav_msgs/msg/Odometry` | Gazebo qua bridge → DWANode |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | DWANode → bridge → robot |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo qua bridge → các node dùng thời gian mô phỏng |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo qua bridge → ROS 2 |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo qua bridge → ROS 2 |
| `/gps` | `sensor_msgs/msg/NavSatFix` | Gazebo qua bridge → ROS 2 |

Lưu ý: ba topic cảm biến bổ sung được kết nối qua bridge nhưng không được đăng ký làm đầu vào trong bộ điều khiển hiện tại. `/global_path` chứa tuyến A* ban đầu dạng PoseArray, không phải kiểu `nav_msgs/msg/Path`; đường tránh được sửa trong bộ nhớ DWANode và không tự động được xuất lại trên topic này.

### 3.3.2. Message nhiệm vụ

Dữ liệu nhiệm vụ dùng JSON trong `std_msgs/msg/String`. Ví dụ yêu cầu chặng đầu:

```json
{
  "id": 1,
  "start": "DEPOT",
  "goal": "LIBRARY"
}
```

Phản hồi đường đi (ví dụ rút gọn, thực tế có nhiều waypoint):

```json
{
  "id": 1,
  "goal": "LIBRARY",
  "points": [[-14.0, -1.0], [-13.75, -1.0], [0.0, -1.0]]
}
```

Message trạng thái (ví dụ minh họa):

```json
{
  "id": 1,
  "state": "ARRIVED",
  "reason": "",
  "x": -0.18,
  "y": -0.99,
  "yaw": 0.01
}
```

ID giúp MissionNode chỉ xử lý trạng thái thuộc chặng hiện tại. DWANode bỏ qua đường có ID không lớn hơn ID đã nhận. Định dạng JSON đơn giản, dễ đọc terminal và triển khai nhanh, đổi lại không có kiểm tra kiểu mạnh như custom ROS message. Đây là điểm có thể nâng cấp bằng `.msg` hoặc ROS action trong tương lai.

### 3.3.3. Service Gazebo dùng cho hoạt ảnh

Node nhiệm vụ gọi service Gazebo Transport:

- Tên: `/world/delivery_world/set_pose_vector`.
- Kiểu request: `gz.msgs.Pose_V`.
- Kiểu response: `gz.msgs.Boolean`.
- Nội dung: tên model, vị trí và quaternion hướng.
- Mục đích: thay đổi pose các model đạo cụ `parcel_1`, `parcel_2`, `cargo_animation_lid`.

Service này không được dùng để dịch chuyển robot đến đích. Robot di chuyển bằng lệnh điều khiển vận tốc và tính toán vật lý. Phản hồi service phải thành công thì hoạt ảnh mới được tính là thành công.

<a id="3-4"></a>
## 3.4. Hệ tọa độ, động học và dữ liệu cảm biến

### 3.4.1. Hệ tọa độ

- World/map: hệ tọa độ toàn cục phẳng, đơn vị mét; trục X và Y xác định các đường, điểm giao hàng, vật cản.
- Odom: hệ tọa độ do nguồn odometry cung cấp, có thể lấy gốc tại vị trí spawn.
- Thân xe/chassis: trục dọc theo hướng tiến xe.
- LiDAR: gốc đầu đo đặt lệch trước thân xe.
- Z: cao độ dùng trong mô hình 3D, không dùng như biến điều khiển A*/DWA trên mặt phẳng.

Gazebo spawn xe ở (-14, -1, 0.2) với yaw = 0 rad. Tại mẫu odometry đầu tiên, code tính độ dời:

$$
\Delta x=x_{start}-x_{odom,0},\qquad \Delta y=y_{start}-y_{odom,0}
$$

Sau đó:

$$
x_{map}=x_{odom}+\Delta x,\qquad y_{map}=y_{odom}+\Delta y
$$

Cách quy đổi giả định trục odom và map song song, hướng spawn ban đầu phù hợp. Đây không phải hệ TF hoàn chỉnh từ map → odom → base_link, cũng không tự hiệu chỉnh sai số xoay. Nếu thay đổi vị trí hoặc góc spawn, phải cập nhật phép biến đổi tương ứng. Việc đồng nhất tọa độ giúp tránh lỗi robot đuổi theo đích sai vị trí hoặc chạy lòng vòng.

### 3.4.2. Quaternion sang yaw

Orientation trong ROS thường biểu diễn bằng quaternion $q=(q_x,q_y,q_z,q_w)$. Trên mặt phẳng, xe chủ yếu quay quanh Z. Yaw được tính:

$$
\psi=\operatorname{atan2}\left(2(q_wq_z+q_xq_y),1-2(q_y^2+q_z^2)\right)
$$

Hàm `atan2` bảo toàn góc phần tư. Sai số góc được chuẩn hóa về khoảng gần $[-\pi,\pi]$ để tránh tình huống hai hướng gần nhau nhưng bị tính sai lệch khoảng $2\pi$.

### 3.4.3. Mô hình động học Ackermann (bicycle model)

Với trạng thái $\mathbf{s}=(x,y,\psi)$, vận tốc tiến $v$, góc lái tương đương $\delta$ và chiều dài cơ sở $L$, mô hình xe đạp lý tưởng trên mặt phẳng [8]:

$$
\dot{x}=v\cos\psi,\qquad \dot{y}=v\sin\psi,\qquad
\dot{\psi}=\omega=\frac{v}{L}\tan\delta
$$

Bán kính quay lý tưởng của điểm quy chiếu theo mô hình:

$$
R=\frac{L}{|\tan\delta|}
$$

Với $L=0.70$ m và $|\delta|\le0.50$ rad, bán kính quay nhỏ nhất theo mô hình xấp xỉ:

$$
R_{min}=\frac{0.70}{\tan(0.50)}\approx1.28\ \text{m}
$$

Ví dụ: khi $v=1.2$ m/s, $\delta=0.30$ rad, $\omega\approx0.53$ rad/s. Đây là vận tốc góc dùng phát trong `Twist.angular.z`. Vận tốc và góc lái thực của Gazebo còn phụ thuộc vào plugin, mô hình khớp và vật lý. Không thể lấy bán kính quay lý tưởng làm khẳng định đã đo chính xác trên robot thật.

---

<a id="chuong-4"></a>
# CHƯƠNG 4. THIẾT KẾ VÀ TRIỂN KHAI THUẬT TOÁN

<a id="4-1"></a>
## 4.1. Mô hình đồ thị đường đi

### 4.1.1. Mô hình hóa bản đồ

Thay vì cho A* tìm đường trên toàn bộ mặt phẳng hoặc mọi ô lưới, nhóm biểu diễn mạng đường trường học dưới dạng đồ thị có hướng $G=(V,E)$. Mỗi đỉnh đại diện cho một điểm giao hàng hoặc giao điểm trên tuyến. Mỗi cạnh đại diện cho một đoạn di chuyển được thiết kế trước. Chi phí cạnh là khoảng cách Euclid.

| Tên đỉnh | X (m) | Y (m) | Vai trò |
|---|---:|---:|---|
| DEPOT | -14 | -1 | Trạm xuất phát |
| LIBRARY | 0 | -1 | Điểm giao thư viện |
| J1 | 7 | -1 | Chuẩn bị vào nhánh giảng đường |
| LECTURE | 7 | 5,8 | Điểm giao giảng đường |
| J2 | 7 | 10,5 | Góc trên bên trái vòng đường |
| J3 | 19 | 10,5 | Góc trên bên phải |
| J4 | 19 | -1 | Trở lại đường chính |
| FINISH | 31 | -1 | Đích tham chiếu sau rào, dùng thử tình huống dừng |

```mermaid
flowchart LR
    D["DEPOT (-14,-1)"] --> L["LIBRARY (0,-1)"]
    L --> J1["J1 (7,-1)"]
    J1 --> LE["LECTURE (7,5.8)"]
    LE --> J2["J2 (7,10.5)"]
    J2 --> J3["J3 (19,10.5)"]
    J3 --> J4["J4 (19,-1)"]
    J1 --> J4
    J4 --> F["FINISH (31,-1)"]
```

Cạnh J1 → J4 là tuyến đi thẳng trên đường chính. Tuy nhiên, nhiệm vụ chặng hai yêu cầu đích LECTURE, vì vậy robot phải đi qua nhánh trái thay vì đi tắt. Cấu trúc có hướng đảm bảo trình tự tuyến theo thiết kế; nó chưa phải mạng giao thông hai chiều đầy đủ.

**Vì sao sử dụng đồ thị thay cho lưới?** Môi trường trường học có tuyến đường định trước và số giao điểm ít, do đó đồ thị giúp giảm số trạng thái cần tìm kiếm, đơn giản hóa chi phí và tránh hiện tượng nối đường xuyên bãi cỏ. Nhược điểm là cần xây dựng và cập nhật đồ thị thủ công khi thay đổi môi trường; A* hiện không tự suy ra bản đồ từ LiDAR.

### 4.1.2. Hàm kiểm tra vùng được phép chạy

Bốn hình chữ nhật dùng chung để dựng nhựa đường và kiểm tra quỹ đạo:

| Đường | X min | X max | Y min | Y max | Kích thước |
|---|---:|---:|---:|---:|---|
| Đường chính | -22,0 | 34,0 | -2,6 | 2,6 | 56 × 5,2 m |
| Nhánh trái | 4,8 | 9,2 | 2,6 | 12,7 | 4,4 × 10,1 m |
| Nhánh phải | 16,8 | 21,2 | 2,6 | 12,7 | 4,4 × 10,1 m |
| Đoạn nối phía trên | 9,2 | 16,8 | 8,3 | 12,7 | 7,6 × 4,4 m |

Vùng đường là hợp $\mathcal R=R_1\cup R_2\cup R_3\cup R_4$. Một phương pháp chỉ kiểm tra tâm robot có thể cho phép bánh hoặc thân xe lấn ra ngoài đường. Vì vậy, đồ án dùng tâm và tám điểm xung quanh hình tròn bán kính 0,62 m. Mọi điểm mẫu phải nằm trong hợp bốn vùng đường.

> **Hình 4.1 — Đồ thị giao thông và vùng được phép chạy.** Chụp bản đồ nhìn từ trên, thêm mũi tên theo tuyến, đánh dấu DEPOT, LIBRARY, LECTURE, J1–J4 và FINISH; tô viền bốn vùng đường.
<!-- ![Đồ thị bản đồ](docs/images/road_graph.png) -->

<a id="4-2"></a>
## 4.2. Thuật toán A* (A-star)

### 4.2.1. Nguyên lý

A* là thuật toán tìm kiếm có heuristic do Hart, Nilsson và Raphael trình bày năm 1968 [9]. Thuật toán ưu tiên những đỉnh có tổng chi phí ước lượng từ nguồn đến đích nhỏ nhất:

$$
f(n)=g(n)+h(n)
$$

Trong đó:

- $g(n)$: chi phí tốt nhất đã biết từ điểm xuất phát đến nút $n$.
- $h(n)$: ước lượng chi phí từ nút $n$ đến đích.
- $f(n)$: độ ưu tiên dùng để lấy phần tử từ hàng đợi.

Đồ án sử dụng khoảng cách Euclid:

$$
c(u,v)=\sqrt{(x_v-x_u)^2+(y_v-y_u)^2}
$$

$$
h(n)=\sqrt{(x_g-x_n)^2+(y_g-y_n)^2}
$$

Các cạnh có chi phí không âm. Theo bất đẳng thức tam giác, tổng chiều dài các cạnh đến đích không nhỏ hơn khoảng cách thẳng đến đích. Do đó heuristic Euclid không đánh giá quá cao chi phí tối ưu trong đồ thị này (admissible), đồng thời thỏa $h(u)\le c(u,v)+h(v)$ (consistent). A* có thể tìm đường ngắn nhất theo tổng chi phí cạnh trong đồ thị đã khai báo khi tồn tại đường. Điều này không đồng nghĩa với tối ưu toàn bộ thời gian di chuyển hoặc đường tránh thực tế.

### 4.2.2. Cấu trúc dữ liệu

- `NODES`: ánh xạ tên đỉnh → tọa độ.
- `EDGES`: danh sách các đỉnh có cạnh đi tới.
- `heap`: min-heap chứa bộ (f, g, tên đỉnh).
- `cost`: từ điển lưu g nhỏ nhất đã biết.
- `parent`: lưu nút đứng trước để truy vết kết quả.

### 4.2.3. Mã giả của thuật toán

```text
Đầu vào: NODES, EDGES, start, goal
Đầu ra: danh sách đỉnh từ start đến goal

1. Kiểm tra start và goal tồn tại trong NODES
2. cost[start] = 0
3. Đưa (h(start), 0, start) vào min-heap
4. Trong khi heap chưa rỗng:
      Lấy (f, g, u) có f nhỏ nhất
      Nếu g lớn hơn cost[u]: bỏ mẫu cũ
      Nếu u là goal:
          Truy vết parent từ goal về start
          Đảo ngược và trả kết quả
      Với mỗi v kề có hướng từ u:
          new_g = g + distance(u, v)
          Nếu new_g nhỏ hơn cost[v]:
              cost[v] = new_g
              parent[v] = u
              Đưa (new_g + h(v), new_g, v) vào heap
5. Báo không tìm thấy đường nếu heap rỗng
```

### 4.2.4. Ví dụ tính toán chặng thư viện → giảng đường

Bắt đầu ở LIBRARY (0, -1), đích LECTURE (7, 5.8).

| Đỉnh | g (m) | h (m) | f (m) |
|---|---:|---:|---:|
| LIBRARY | 0 | √(7² + 6,8²) ≈ 9,76 | 9,76 |
| J1 | 7,00 | 6,80 | 13,80 |
| LECTURE | 13,80 | 0 | 13,80 |

Tại J1 còn có cạnh tới J4, nhưng đi theo đó không dẫn đến LECTURE trong đồ thị có hướng. Kết quả truy vết:

```text
LIBRARY → J1 → LECTURE
```

Đoạn thẳng từ LIBRARY đến LECTURE tuy có khoảng cách chỉ khoảng 9,76 m nhưng không phải tuyến giao thông hợp lệ. A* cho đường dài 13,8 m trước làm mượt, giữ xe đi trên mạng đường đã thiết kế.

### 4.2.5. So sánh với thuật toán Dijkstra

| Tiêu chí | Dijkstra | A* |
|---|---|---|
| Chi phí ưu tiên | g(n) | g(n) + h(n) |
| Sử dụng thông tin đích | Không dùng heuristic | Có |
| Đảm bảo tối ưu trên đồ thị phù hợp | Chi phí cạnh không âm | Heuristic phù hợp, chi phí cạnh không âm |
| Khả năng hướng tìm kiếm | Mở rộng theo chi phí đã đi | Hướng về đích bằng heuristic |
| Áp dụng trong đồ án | Phương pháp so sánh lý thuyết | Thuật toán sử dụng thực tế |

Với đồ thị nhỏ, sự khác biệt thời gian có thể không lớn. Ưu điểm chính của A* là có cơ sở để mở rộng tìm kiếm trên mạng đường lớn hơn. Với cài đặt heap và lưu chi phí tốt nhất, chi phí xử lý phụ thuộc số lần mở rộng đỉnh và relax cạnh; trong trường hợp heuristic nhất quán, có thể biểu diễn gần $O((|V|+|E|)\log |E|)$ đối với cách lưu phần tử heap có thể trùng; bộ nhớ gồm đồ thị và các bảng chi phí, parent, heap. Không nên tuyên bố độ phức tạp độc lập với kích thước bản đồ.

### 4.2.6. Triển khai trong dự án

Hàm `astar(start, goal)` nằm trong `campus.py`. Hàm `route_points(start, goal)` gọi A* rồi chuyển chuỗi đỉnh thành waypoint đã làm mượt. `AStarNode.request()` nhận JSON, tính tuyến, gửi đường và in số điểm cùng chiều dài.

| Chặng | Chuỗi đỉnh | Số waypoint | Chiều dài tham chiếu sau làm mượt |
|---|---|---:|---:|
| 1 | DEPOT → LIBRARY | 57 | 14,00 m |
| 2 | LIBRARY → J1 → LECTURE | 64 | 12,97 m |
| 3 | LECTURE → J2 → J3 → J4 → FINISH | 184 | 37,74 m |

Các giá trị được tính từ hàm tạo tuyến của phiên bản code mô tả trong báo cáo. Tổng tuyến danh nghĩa khoảng 64,71 m; chặng 3 thực tế kết thúc trước FINISH vì có rào, và các đường tránh có thể làm tăng chiều dài. Đây không phải quãng đường odometry đã đo trong Gazebo.

<a id="4-3"></a>
## 4.3. Làm mượt đường bằng đường cong Bézier

### 4.3.1. Vấn đề của waypoint góc vuông

Đường đi do A* trả về là các đỉnh nối bằng đoạn thẳng. Khi một xe Ackermann đến giao điểm có góc 90°, nó không thể đổi hướng ngay tại điểm đó với bán kính quay bằng 0. Nếu chỉ cho robot bám trực tiếp từng góc, xe có thể dao động, dừng hoặc rẽ lệch.

### 4.3.2. Bézier bậc hai

Tại góc gồm ba điểm $A,P,B$, chọn điểm $Q$ trên đoạn đi vào và $S$ trên đoạn đi ra. $P$ là đỉnh điều khiển của đường cong.

$$
\mathbf B(t)=(1-t)^2Q+2(1-t)tP+t^2S,\qquad 0\le t\le1
$$

Độ cắt góc trong code:

$$
r=\min(2.2,0.45\|P-A\|,0.45\|B-P\|)
$$

$$
Q=P-r\frac{P-A}{\|P-A\|},\quad
S=P+r\frac{B-P}{\|B-P\|}
$$

Code lấy mẫu t = 1/12, 2/12, …, 1, giữ điểm Q làm đầu đoạn cong, rồi chia các đoạn liên tiếp sao cho khoảng cách giữa waypoint không quá 0,25 m. Nếu ba điểm cùng phương hoặc đoạn không hợp lệ thì bỏ xử lý bo góc tương ứng.

Bézier cải thiện tính liên tục hướng của tuyến hình học. Nó không tự đảm bảo giới hạn gia tốc ngang, bán kính quay và collision; các kiểm tra đường, dữ liệu LiDAR và DWA vẫn cần thiết.

> **Hình 4.2 — Đường trước và sau làm mượt.** Vẽ hai tuyến từ cùng các tọa độ: màu xám cho các đoạn A* gốc, xanh cho Bézier, chấm waypoint, chú thích P, Q, S. Hoặc chụp robot ở góc rẽ để minh họa.
<!-- ![Làm mượt đường Bézier](docs/images/bezier_path.png) -->

<a id="4-4"></a>
## 4.4. Xử lý LiDAR và phát hiện vật cản

### 4.4.1. Dữ liệu từ LaserScan

Mỗi mẫu thứ $i$ có khoảng cách $r_i$ và góc tương đối:

$$
\theta_i=\text{angle\_min}+i\cdot\text{angle\_increment}
$$

Code kiểm tra dữ liệu:

1. Nếu giá trị là dương vô cực, xem đó là mẫu hợp lệ không có phản hồi trong tầm quét; không tạo điểm vật cản.
2. Loại NaN, âm vô cực và các giá trị ngoài `range_min`, `range_max`.
3. Chỉ đưa vào danh sách điểm chướng ngại khi khoảng cách không vượt quá 7 m.
4. Cập nhật thời điểm scan mới nhất nếu có ít nhất một mẫu hợp lệ.
5. Không xử lý tọa độ scan trước khi đã nhận odometry đầu tiên.

### 4.4.2. Biến đổi từ cực sang hệ map

Gọi robot có pose $(x,y,\psi)$ và độ lệch đầu LiDAR $l=0.25$ m.

$$
x_L=x+l\cos\psi,\qquad y_L=y+l\sin\psi
$$

Tọa độ điểm phản hồi trong map:

$$
x_i=x_L+r_i\cos(\psi+\theta_i)
$$

$$
y_i=y_L+r_i\sin(\psi+\theta_i)
$$

Ví dụ minh họa: robot ở (-10, -1), yaw = 0, LiDAR thấy vật trước mặt ở góc 0 và khoảng cách 2 m. Gốc đo nằm tại (-9.75, -1), do đó điểm phản hồi là (-7.75, -1). Đây là ví dụ tính toán, không phải số đo nghiệm thu.

Phép biến đổi giúp so sánh điểm vật cản với tọa độ các đoạn đường, thay vì chỉ nhìn khoảng cách theo thân xe. Code sử dụng pose gần nhất tại thời điểm callback; chưa nội suy odometry theo timestamp scan và chưa dùng TF để đồng bộ transform.

### 4.4.3. Ý nghĩa của dữ liệu LiDAR

LiDAR cung cấp tập điểm, không trực tiếp cho biết đó là thùng rác, xe đẩy hay rào. Tên vật cản hiển thị trong log được gán theo các vùng tọa độ đã biết. Không có bước nhận diện vật thể, phân cụm semantic hoặc tracking vận tốc vật cản. Đây là cơ chế hình học phù hợp phạm vi vật tĩnh.

> **Hình 4.3 — Phép biến đổi tọa độ và điểm quét.** Vẽ robot, gốc LiDAR lệch 0,25 m, tia đo r, góc θ, điểm vật cản trong map; kèm ảnh terminal `/scan`.
<!-- ![Xử lý dữ liệu LiDAR](docs/images/lidar_scan.png) -->

<a id="4-5"></a>
## 4.5. Tránh vật cản cục bộ và giới hạn vùng đường

DWA chỉ dự báo trong thời gian ngắn, vì vậy khi vật cản chắn đúng tuyến tham chiếu, việc tiếp tục tiến về cùng một waypoint có thể dẫn tới trạng thái không có quỹ đạo khả thi. Đồ án giải quyết vấn đề này bằng một lớp tạo đường tránh hình học trước DWA.

### 4.5.1. Khoảng cách từ điểm đến đoạn đường

Cho đoạn $AB$ của đường và điểm LiDAR $O$. Tính tham số hình chiếu:

$$
t=\operatorname{clip}\left(\frac{(O-A)\cdot(B-A)}{\|B-A\|^2},0,1\right)
$$

$$
P=A+t(B-A),\qquad d(O,AB)=\|O-P\|
$$

Giới hạn t trong [0,1] giúp tìm điểm gần nhất trên đoạn hữu hạn, không phải đường thẳng vô hạn. Nếu đoạn có độ dài gần 0, xử lý như một điểm.

Với nhiều đoạn và nhiều điểm LiDAR, hàm `path_clear()` dùng NumPy để tính các khoảng cách. Tuyến cũ được xem là bị cản nếu điểm trong vùng vật cản nằm trong biên quy ước $0.62+0.10=0.72$ m của đường. Đối với đường tránh đề xuất, ngưỡng kiểm tra là $0.62+0.06=0.68$ m.

### 4.5.2. Tạo tuyến tránh

Trình tự của `find_detour()`:

1. Dựa vào đích chặng và tọa độ hiện tại để chọn vùng cần xem xét (xe đẩy, thùng thu gom, sửa cống, xe phục vụ).
2. Lọc các điểm LiDAR thuộc vùng của vật cản.
3. Nếu không có điểm phản hồi hoặc tuyến cũ vẫn thông thoáng, giữ tuyến.
4. Nếu tuyến bị cản, thử các waypoint đi vòng đã thiết kế cho vùng tương ứng, ưu tiên những nhánh vòng phù hợp với làn phải.
5. Bo góc các waypoint mới, kiểm tra footprint trên đường và khoảng cách tới các điểm vật cản đang quan sát được.
6. Nếu có tuyến hợp lệ và robot còn đủ khoảng không theo ngưỡng vùng, thay đoạn tuyến hiện tại bằng tuyến tránh.
7. Nếu đã tiếp cận quá gần mà không thể chuyển sang tuyến tránh, phát trạng thái WAITING và lệnh vận tốc bằng 0.
8. Đánh dấu vùng đã xử lý sau khi thay đường thành công để tránh tạo đường liên tục trong cùng chặng.

| Vùng | Chặng áp dụng | Điều kiện còn đủ sớm để đổi tuyến |
|---|---|---|
| CART | Kho → thư viện | x < -11,7 |
| WASTE | Thư viện → giảng đường | x < 1,0 |
| DRAIN | Giảng đường → đoạn cuối | x < 10,45 |
| SERVICE | Giảng đường → đoạn cuối | y > 7,25 |

Nếu chưa đủ thông tin để tạo đường tránh và vẫn còn ở vùng sớm, node có thể tiếp tục đánh giá DWA và dữ liệu mới; khi đã quá gần vùng thì dừng chờ. Bản đồ được thiết kế để các phương án tránh có cơ hội thực hiện trước vật cản.

### 4.5.3. Kiểm tra footprint

Tập chín điểm gồm tâm và tám hướng cách nhau xấp xỉ 45° trên biên footprint. Tất cả phải nằm trong hợp các hình chữ nhật đường.

Đây là xấp xỉ rời rạc: không phải kiểm tra liên tục toàn bộ hình dạng thân xe hoặc miền quét giữa hai trạng thái. Kích thước 0,62 m là tham số bảo thủ được chọn cho mô hình. Nếu thay chassis, bánh hoặc vị trí trục, cần hiệu chỉnh lại.

### 4.5.4. Điều khiển bám đường và chọn điểm nhìn trước

Hàm `nearest()` tìm vị trí gần robot nhất trên các đoạn của tuyến bằng phép chiếu. Từ hình chiếu đó, `target_point()` đi dọc theo tuyến đến cự ly LOOKAHEAD = 1,5 m, hoặc dùng điểm đích nếu không đủ chiều dài.

Điểm nhìn trước thay đổi liên tục khi robot dịch chuyển. Cách này làm giảm việc quay đuổi từng waypoint rất gần và phối hợp với đánh giá hướng lái trong DWA. Tuyến tham chiếu nằm lệch về làn phải ở đường chính (y = -1 khi đi theo +X); khi cần tránh hoặc rẽ vào điểm giao hàng, robot có thể dịch sang phần mặt đường hợp lệ. Phiên bản này không triển khai luật giao thông đầy đủ hay quan sát xe động khi chuyển làn.

> **Hình 4.4 — Tránh vật cản và đường tham chiếu.** Chụp ba thời điểm: xe tiến tới vật cản, xe đi vòng qua, xe quay lại hành lang. Nếu có vẽ đường bằng script, phân biệt rõ tuyến A* và tuyến cục bộ, không dùng PoseArray gốc để khẳng định đó là đường tránh.
<!-- ![Tránh vật cản](docs/images/avoidance_sequence.png) -->

<a id="4-6"></a>
## 4.6. Thuật toán Dynamic Window Approach (DWA)

### 4.6.1. Tổng quan

Dynamic Window Approach được Fox, Burgard và Thrun công bố năm 1997 [10]. Ý tưởng là tìm các vận tốc phù hợp với giới hạn động học và động lực học, dự báo quỹ đạo trong thời gian ngắn, loại bỏ phương án không an toàn và chọn lệnh có giá trị mục tiêu tốt nhất.

DWA kinh điển tổ chức tìm kiếm trong không gian vận tốc tịnh tiến và vận tốc góc. Trong đồ án, thuật toán được **điều chỉnh cho xe Ackermann**, lấy mẫu cặp $(v,\delta)$ và tính $\omega=v\tan\delta/L$. Nhóm gọi module này là DWA thích nghi với Ackermann; đây không phải bản triển khai đầy đủ mọi điều kiện bảo đảm tránh va chạm, khả năng phanh và miền vận tốc admissible của DWA nguyên bản.

### 4.6.2. Tạo cửa sổ vận tốc

Từ vận tốc lệnh trước $v_c$, giới hạn gia tốc quy ước $a=0.8$ m/s² và chu kỳ $\Delta t=0.1$ s:

$$
v_{max}=\min(v_{limit},1.2,\max(0,v_c)+a\Delta t)
$$

$$
v_{min}=\min(v_{max},\max(0,v_c-a\Delta t))
$$

Ba giá trị vận tốc được lấy từ:

$$
\left\{v_{max},\frac{v_{max}+v_{min}}2,\max(v_{min},0.5v_{max})\right\}
$$

Loại các giá trị trùng nhau và các giá trị nhỏ hơn 0,01 m/s. Các góc lái từ -0,5 đến +0,5 rad với bước 0,05 rad, cho 21 giá trị. Số tổ hợp tối đa:

$$
N_{candidate}=3\times21=63
$$

Ví dụ tại $v_c=0.6$ m/s, giới hạn tốc độ không can thiệp, ta có $v_{min}=0.52$ và $v_{max}=0.68$ m/s. Ba vận tốc được kiểm tra là 0,52; 0,60; 0,68 m/s.

Cửa sổ hiện dùng tốc độ lệnh trước, không lấy trực tiếp tốc độ đo làm tâm cửa sổ. Tốc độ odometry được dùng để xác nhận đã dừng. Khi giới hạn an toàn giảm mạnh hoặc có lệnh dừng, vận tốc có thể hạ nhanh hơn bước giảm theo a; chuyển động thực do mô hình Gazebo xử lý.

### 4.6.3. Dự báo quỹ đạo

Mỗi ứng viên giữ nguyên v và δ trong khoảng dự báo. Code tích phân rời rạc theo bước $\tau=0.15$ s, gồm tám bước, tổng thời gian dự báo 1,2 giây:

$$
\omega=\frac{v}{L}\tan\delta
$$

$$
\psi_{k+1}=\psi_k+\omega\tau
$$

$$
x_{k+1}=x_k+v\cos(\psi_{k+1})\tau,qquad
y_{k+1}=y_k+v\sin(\psi_{k+1})\tau
$$

Ở tốc độ tối đa 1,2 m/s, chiều dài chuyển động dự báo lý tưởng khoảng 1,44 m. Với 63 quỹ đạo và tám bước, tối đa 504 trạng thái dự báo trong một lần lập lệnh, chưa tính phép kiểm tra nhiều điểm LiDAR và đoạn đường.

### 4.6.4. Điều kiện loại quỹ đạo

Ở mỗi bước:

- Kiểm tra chín điểm footprint đều nằm trong hợp các vùng đường.
- Chỉ sử dụng các điểm LiDAR nằm trong bán kính 3 m tính từ vị trí bắt đầu của vòng dự báo nhằm giảm chi phí.
- Tính khoảng cách tâm xe dự báo đến điểm vật cản gần nhất.
- Loại ứng viên nếu khoảng cách nhỏ hơn $0.62+0.04=0.66$ m.
- Sau tám bước, loại nếu độ lệch từ điểm cuối quỹ đạo đến tuyến tham chiếu lớn hơn 0,85 m.

Nếu toàn bộ ứng viên bị loại, trả (0,0) và dừng. Không khẳng định các điều kiện trên bảo đảm tuyệt đối an toàn trong mọi môi trường vì LiDAR có vùng khuất, quỹ đạo được lấy mẫu rời rạc và chưa có kiểm tra khoảng cách phanh đầy đủ.

### 4.6.5. Góc lái tham chiếu

Với target cách tâm robot một khoảng $d$, sai số hướng $\alpha$ là hướng tới target trừ yaw đã chuẩn hóa:

$$
\delta_{ref}=\operatorname{clip}\left(\operatorname{atan2}(2L\sin\alpha,\max(0.1,d)),-0.5,0.5\right)
$$

Công thức có dạng góc lái tham chiếu của phương pháp Pure Pursuit. Code sử dụng nó như một thành phần chấm điểm, không chạy một bộ điều khiển Pure Pursuit độc lập thay cho DWA.

### 4.6.6. Hàm chi phí DWA

Với ứng viên đã qua kiểm tra an toàn, code tính:

$$
J=d_g+0.60e_\psi+0.50|\delta_{ref}-\delta|
+0.75d_{path}-0.20v+\frac{0.08}{c+0.10}
$$

| Thành phần | Ký hiệu | Vai trò |
|---|---|---|
| Khoảng cách từ điểm cuối dự báo tới target | $d_g$ | Hướng xe tới waypoint nhìn trước |
| Sai số hướng tại điểm cuối | $e_\psi$ | Hạn chế đi sai hướng |
| Lệch góc lái tham chiếu | $|\delta_{ref}-\delta|$ | Khuyến khích góc lái phù hợp |
| Khoảng cách điểm cuối với tuyến | $d_{path}$ | Giữ robot bám tuyến chính hoặc đường tránh |
| Thành phần ưu tiên tốc độ | $-0.20v$ | Ưu tiên vận tốc cao hơn nếu an toàn |
| Thành phần clearance | $0.08/(c+0.10)$ | Phạt khi đi gần vật cản |

$c$ là khoảng cách nhỏ nhất từ tâm các trạng thái dự báo tới điểm LiDAR được xét, giới hạn trên ở 2 m trong phép tính. Những hệ số trên là tham số điều chỉnh thực nghiệm của code, không phải trọng số phổ quát của DWA. Các thành phần có đơn vị khác nhau và được phối hợp theo trọng số thiết kế.

Thuật toán chọn:

$$
(v^*,\delta^*)=\arg\min_{(v,\delta)\in\mathcal C_{safe}}J(v,\delta)
$$

### 4.6.7. Mã giả toàn bộ DWA

```text
Đầu vào: pose, tốc độ lệnh trước, đường, target, LiDAR, giới hạn tốc độ

Tính cửa sổ vận tốc và các góc lái
Tạo tối đa 63 ứng viên
Lọc điểm LiDAR trong phạm vi tính toán
Với 8 bước dự báo:
    Cập nhật đồng thời x, y, yaw của mọi ứng viên
    Kiểm tra 9 điểm footprint nằm trên đường
    Tính khoảng cách đến vật cản
    Đánh dấu các ứng viên không an toàn
    Nếu không còn ứng viên hợp lệ: trả (0, 0)
Tính độ lệch cuối quỹ đạo với tuyến
Loại phương án lệch quá ngưỡng 0.85 m
Tính góc lái tham chiếu và hàm chi phí
Gán chi phí vô cực cho phương án không an toàn
Lấy ứng viên có chi phí nhỏ nhất
Trả v*, delta*
```

```mermaid
flowchart TD
    A["Nhận pose, scan, tuyến"] --> B["Xác định target 1.5 m"]
    B --> C["Tạo cửa sổ v và 21 góc lái"]
    C --> D["Dự báo 8 bước Ackermann"]
    D --> E{"Footprint và khoảng cách hợp lệ?"}
    E -->|Không| F["Loại ứng viên"]
    E -->|Có| G["Tính cost"]
    F --> H{"Còn ứng viên hợp lệ?"}
    G --> H
    H -->|Có| I["Chọn cost nhỏ nhất"]
    H -->|Không| J["Phát v = 0, omega = 0"]
    I --> K["Phát Twist"]
    J --> A
    K --> A
```

### 4.6.8. Vai trò phối hợp A* – DWA

| Tiêu chí | A* | DWA thích nghi |
|---|---|---|
| Đầu vào | Đồ thị đường, start, goal | Pose, tốc độ, đường và LiDAR |
| Không gian tìm kiếm | Đỉnh và cạnh | Cặp vận tốc, góc lái |
| Phạm vi | Toàn chặng | Dự báo 1,2 giây |
| Thời điểm | Khi MissionNode yêu cầu | Mỗi 0,1 s mô phỏng |
| Đầu ra | Waypoint hình học | Twist |
| Xử lý vật cản | Không cập nhật đồ thị theo scan | Lựa chọn quỹ đạo kết hợp đường tránh |
| Vai trò | Xác định phải đi theo tuyến nào | Xác định điều khiển tức thời thế nào |

A* không trực tiếp điều khiển bánh xe. DWA không tự biết phải giao hàng tại thư viện hay giảng đường; nó cần tuyến và trạng thái nhiệm vụ. Lớp tạo đường tránh bổ sung giúp DWA thoát tình huống tuyến cũ bị chắn tại những vùng thiết kế.

> **Hình 4.5 — Minh họa các quỹ đạo DWA.** Nếu bổ sung script vẽ, dùng pose và scan của một lần chạy, vẽ quỹ đạo ứng viên, màu đỏ cho ứng viên bị loại và xanh cho ứng viên được chọn. Code hiện tại không tự hiển thị các quỹ đạo dự báo lên Gazebo; không gắn nhãn ảnh giả làm đầu ra thực.
<!-- ![Minh họa tập quỹ đạo DWA](docs/images/dwa_trajectories.png) -->

<a id="4-7"></a>
## 4.7. Điều khiển vận tốc và cơ chế dừng an toàn

### 4.7.1. Xuất lệnh điều khiển

Đầu ra từ bộ lập quỹ đạo được chuyển vào message Twist:

```python
msg.linear.x = float(v)
msg.angular.z = float(v / WHEEL_BASE * math.tan(steer))
```

Bridge truyền Twist tới Gazebo; plugin điều khiển xe xử lý lệnh. Khi v = 0, vận tốc góc tính theo công thức cũng bằng 0.

### 4.7.2. Giới hạn tốc độ theo tình huống

| Tình huống | Giới hạn trong code |
|---|---|
| Đường bình thường | Tối đa 1,2 m/s (4,32 km/h) |
| Đã thay đường tránh, tùy chặng | Tối đa 0,8 m/s |
| Sai số hướng lớn hơn 0,25 rad | Tối đa 0,65 m/s |
| Cách điểm đích dưới 1,5 m | Tối đa max(0,12; 0,5 × khoảng cách) m/s |
| Chặng FINISH và x > 22 m | Tối đa 0,40 m/s |
| Thiếu dữ liệu, đã dừng, không có quỹ đạo | 0 m/s |

Khi nhiều điều kiện cùng đúng, áp dụng giới hạn nhỏ nhất. Ở chặng FINISH, giới hạn 0,8 do đã đi vòng chỉ áp dụng khi y > 2,2; khi đã trở về đường chính, áp dụng các giới hạn còn lại. Việc giảm tốc khi rẽ và khi tiếp cận rào làm tăng khả năng điều khiển.

### 4.7.3. Xác nhận đến điểm giao hàng

Khi khoảng cách Euclid từ vị trí robot đến waypoint cuối ≤ 0,32 m, node gửi lệnh dừng. Chỉ khi tốc độ đo từ odometry nhỏ hơn 0,06 m/s, node mới phát ARRIVED. Như vậy không bắt đầu hoạt ảnh khi robot chỉ vừa tiến vào vùng đích mà còn đang chuyển động.

### 4.7.4. Dừng trước tuyến đường đóng

Rào thi công được đặt ngang toàn bộ mặt đường. Tọa độ mép trước quy ước $x_{barrier}=26.875$ m. FINISH được đặt ở (31,-1) có chủ ý để mô phỏng mục tiêu phía sau đoạn đóng; robot không được phép chạy tới đó bằng cách vượt qua vùng cấm.

Trong chặng FINISH, khi robot trở lại đoạn đường chính ($x>21.8$, $|y+1|<0.9$), code xét các điểm LiDAR thỏa mãn:

- $x_o>x$: vật ở phía trước theo hướng +X của đoạn đường này.
- $|y_o-y|<0.67$: điểm nằm trong hành lang trước xe.
- $|x_o-26.875|<0.75$: điểm ở vùng rào đã biết.

Nếu khoảng cách theo trục X nhỏ nhất không vượt quá STOP_DISTANCE = 1,35 m, robot gửi lệnh dừng và chờ vận tốc đo xuống dưới 0,06 m/s trước khi phát BLOCKED. Ngưỡng 1,35 m tính từ điểm quy chiếu robot đến điểm phản hồi theo X; không phải khoảng cách đã đo từ cản trước xe tới rào. Khi nghiệm thu, cần ghi cả pose và khoảng cách thân xe đến rào.

Ý nghĩa thực tiễn: vật cản thông thường có thể đi vòng trong vùng cho phép, còn biển báo và rào đóng đường thể hiện khu vực không thể tiếp tục di chuyển. Không nên lách lên bãi cỏ chỉ để đến đích. Phiên bản hiện tại không tìm đường vòng toàn cục hoặc quay về kho sau khi đường đóng.

### 4.7.5. Cơ chế dừng khi thiếu dữ liệu

DWANode phát vận tốc 0 khi:

- Chưa nhận tuyến hợp lệ.
- Chưa nhận odometry hoặc LaserScan hợp lệ.
- Dữ liệu odometry hoặc scan đã cũ hơn 1,5 giây theo thời gian mô phỏng.
- Nhiệm vụ chặng đã hoàn thành.
- Không còn quỹ đạo an toàn trong cửa sổ dự báo.
- Điều kiện dừng trước rào được kích hoạt.

Đây là cơ chế an toàn cấp ứng dụng trong mô phỏng; hệ thống thực còn cần watchdog phần cứng, nút dừng khẩn cấp, kiểm tra lỗi động cơ và xác nhận khoảng cách phanh.

<a id="4-8"></a>
## 4.8. Thuật toán bố trí vật cản tĩnh ngẫu nhiên

### 4.8.1. Mục đích và nguyên tắc

Nếu vật cản luôn ở một vị trí, robot có thể chỉ thực hiện một chuỗi tránh giống nhau, làm giảm giá trị đánh giá. Tuy nhiên, đặt ngẫu nhiên hoàn toàn có thể tạo chồng lấn với công trình hoặc khóa toàn bộ mặt đường ngoài phạm vi kiểm thử. Đồ án chọn **ngẫu nhiên có ràng buộc**: giữ vùng dọc tuyến của từng vật, thay đổi vị trí ngang giữa trái, phải, giữa và sát lề.

| Mã | Vật cản | Vị trí cơ sở | Ý nghĩa |
|---|---|---|---|
| CART | Xe đẩy bảo trì | x = -8,8 | Nhân viên để xe dụng cụ trên đường |
| WASTE | Cụm thùng thu gom rác | x = 3,0 | Vùng vệ sinh trường học |
| DRAIN | Khu sửa cống | x = 13,0, y cơ sở 10,5 | Công việc bảo trì hạ tầng |
| SERVICE | Xe phục vụ / căn tin | x cơ sở 19,0, y = 5,1 | Phương tiện dịch vụ đỗ tạm |
| Roadworks | Rào đóng đường | x quy ước 27,2 | Tình huống không thể vượt, cố định |

Các vị trí x hoặc y ngang là giá trị đối với vùng cụ thể. Khi xe đi theo -Y trên nhánh bên phải, phía trái của xe tương ứng với +X, không phải quy tắc tung độ của đoạn chính.

| Slot | Offset (m) |
|---|---:|
| LEFT | +1,10 |
| RIGHT | -1,00 |
| CENTER | 0 |
| CURB | ±1,70 trên đường chính; ±1,50 trên vòng đường |

Mỗi lần khởi chạy, danh sách bốn slot được trộn bằng `random.Random(seed).shuffle()` và gán lần lượt cho bốn đối tượng. Vì thế mỗi slot xuất hiện đúng một lần; slot CURB còn có thể ở một trong hai phía. Không tính nền trang trí và rào cố định, lý tưởng có $4!\times2=48$ cách bố trí rời rạc. Đây không phải tọa độ ngẫu nhiên liên tục và vật cản không di chuyển trong lúc robot chạy.

### 4.8.2. Mã giả

```text
Nếu môi trường DELIVERY_SEED tồn tại:
    seed = số nguyên từ biến môi trường
Ngược lại:
    seed = số ngẫu nhiên từ hệ thống
Tạo RNG với seed
slots = [LEFT, RIGHT, CENTER, CURB]
Xáo trộn slots
Với từng CART, WASTE, DRAIN, SERVICE:
    Lấy một slot chưa gán
    Tính offset theo vùng đường và hướng đi dự kiến
    Tạo model vật cản tại tọa độ tương ứng
In seed và vị trí ra terminal
Tạo rào thi công tại vị trí cố định
```

Ví dụ **tính trực tiếp từ hàm obstacle_layout(7)**:

| Đối tượng | Slot | Tọa độ (X, Y) m |
|---|---|---|
| CART | CURB | (-8,80; -1,70) |
| WASTE | RIGHT | (3,00; -1,00) |
| DRAIN | LEFT | (13,00; 11,60) |
| SERVICE | CENTER | (19,00; 5,10) |

Dùng lại seed 7 để tái tạo bố trí khi bản code và cách sinh vật cản không thay đổi. Chạy không đặt seed sẽ sinh seed mới; do chỉ có 48 cách bố trí, hai seed khác nhau có thể trùng bố trí.

> **Hình 4.6 — Các kiểu bố trí trái/phải/giữa/sát lề.** Chụp ít nhất hai lần chạy có seed khác nhau; thêm ảnh cận từng vật cản và terminal in seed.
<!-- ![Các bố trí vật cản ngẫu nhiên](docs/images/random_obstacles.png) -->

<a id="4-9"></a>
## 4.9. Điều phối nhiệm vụ và hoạt ảnh giao hàng

### 4.9.1. Lộ trình giao hàng liên tục

| Chặng | Mục tiêu | Kết quả mong đợi |
|---|---|---|
| 1 | DEPOT → LIBRARY | Giao kiện 1 cùng làn |
| 2 | LIBRARY → LECTURE | Rẽ trái, giao kiện 2 tại giảng đường |
| 3 | LECTURE → FINISH | Qua vòng đường, tránh chướng ngại, dừng ở rào |

MissionNode thực hiện danh sách LEGS theo thứ tự. Không cần chọn bốn kịch bản riêng, không phải khởi chạy lại giữa các chặng. Bốn tình huống kiểm thử (cùng làn, khác phía, tránh vật cản, dừng đường đóng) xuất hiện trong một nhiệm vụ.

### 4.9.2. Máy trạng thái hữu hạn

| Trạng thái | Ý nghĩa | Điều kiện chuyển |
|---|---|---|
| WAIT | Chờ kết nối với AStarNode | Có subscriber yêu cầu → DRIVING |
| DRIVING | Điều khiển theo chặng | ARRIVED tại chặng 1/2 → ANIMATING; BLOCKED ở chặng 3 → DONE |
| ANIMATING | Mở nắp, chuyển kiện, đóng nắp | Thành công → tăng bộ đếm và DRIVING chặng tiếp |
| DONE | Kết thúc sau hai lần giao và dừng rào | Không gửi thêm chặng |
| ERROR | Lỗi lập đường, hoạt ảnh hoặc đích cuối không đúng điều kiện | Dừng tiến trình nhiệm vụ, cần kiểm tra |

Trạng thái WAITING của DWANode không làm MissionNode bỏ qua chặng. MissionNode vẫn ở DRIVING để chờ trạng thái hợp lệ tiếp theo. Mỗi message được kiểm tra ID để tránh trạng thái của chặng cũ kích hoạt chặng mới.

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> DRIVING: AStarNode sẵn sàng
    DRIVING --> ANIMATING: ARRIVED ở chặng 1 hoặc 2
    ANIMATING --> DRIVING: Thành công và tăng bộ đếm
    DRIVING --> DONE: BLOCKED ở chặng 3
    DRIVING --> ERROR: Lỗi hoặc ARRIVED ở đích cuối
    ANIMATING --> ERROR: Service hoạt ảnh lỗi
    DONE --> [*]
    ERROR --> [*]
```

### 4.9.3. Hoạt ảnh mở nắp và chuyển hàng

Khi nhận ARRIVED, MissionNode tạo thread animation. Hoạt ảnh dùng vị trí xe đã dừng và kệ nhận định trước.

| Địa điểm | Tọa độ robot mục tiêu | Tọa độ kệ nhận kiện (X,Y,Z) |
|---|---|---|
| Thư viện | (0; -1) | (0; -3,55; 0,98) |
| Giảng đường | (7; 5,8) | (9,8; 5,8; 0,98) |

Mở nắp: chín bước từ góc 0 đến 1,1 rad. Chuyển kiện: 21 bước nội suy từ robot tới kệ. Đóng nắp: chín bước từ góc 1,1 về 0 rồi ẩn đạo cụ nắp ở z = -5.

Với $t\in[0,1]$, vị trí kiện:

$$
x(t)=(1-t)x_r+tx_s,\qquad
y(t)=(1-t)y_r+ty_s
$$

$$
z(t)=(1-t)(0.88+0.12)+tz_s+0.5\sin(\pi t)
$$

Thành phần sin tạo một cung nâng kiện để chuyển hàng trực quan hơn. Góc nắp được chuyển thành quaternion phù hợp với yaw của robot. Các thời gian chờ giữa bước dùng đồng hồ mô phỏng: 0,10 s khi mở/đóng, 0,12 s khi chuyển kiện và 0,3 s cuối. Thời gian hoàn thành thực tế còn phụ thuộc thời gian gọi Gazebo service, RTF và hiệu năng máy.

Thread gọi service tách khỏi timer ROS để tránh chặn vòng điều phối. Kết quả được đưa vào `queue.Queue`; timer 0,2 s kiểm tra, chỉ tăng bộ đếm giao hàng nếu hoạt ảnh thành công. Đây là minh họa quá trình giao nhận, không phải xác minh hàng bằng cảm biến hoặc tương tác với khách thật.

> **Hình 4.7 — Trình tự giao hàng.** Chụp xe dừng, nắp mở, kiện đang di chuyển, kiện nằm trên kệ. Ghép thành bốn ảnh theo đúng thứ tự.
<!-- ![Hoạt ảnh giao hàng](docs/images/delivery_animation.png) -->

<a id="4-10"></a>
## 4.10. Tối ưu hiệu năng

Mô phỏng đòi hỏi đồng thời CPU xử lý vật lý, ROS callback, thuật toán và GPU kết xuất 3D. Nếu mỗi chu kỳ DWA thực hiện nhiều vòng lặp Python lồng nhau theo ứng viên, bước dự báo, điểm vật cản và đoạn tuyến, chi phí có thể tăng mạnh.

### Các giải pháp đã áp dụng

1. **Vector hóa NumPy:** tạo mảng chứa tất cả ứng viên v, δ; cập nhật đồng thời x, y, yaw ở mỗi bước.
2. **Broadcasting:** kiểm tra các điểm footprint và khoảng cách đến các điểm LiDAR theo mảng thay vì duyệt từng tổ hợp bằng Python.
3. **Tiền xử lý tuyến:** lưu mảng đoạn đường, vector đoạn và bình phương chiều dài khi tuyến thay đổi. Nếu object tuyến không đổi, tái sử dụng cache.
4. **Lọc dữ liệu gần robot:** xử lý scan đến 7 m và lọc 3 m cho DWA.
5. **Loại sớm:** nếu toàn bộ ứng viên không an toàn trong dự báo, trả lệnh dừng ngay.
6. **Giới hạn số mẫu:** tối đa 63 ứng viên, 8 bước dự báo; không cần tìm kiếm dày đặc trong toàn không gian vận tốc.
7. **Sử dụng hình học bản đồ đơn giản:** mỗi đoạn đường là một khối mặt đường lớn; chi tiết visual không cần đều có collision.
8. **Tách luồng hoạt ảnh:** không chạy toàn bộ các lệnh service animation trong callback điều phối.
9. **Điều chỉnh log:** chỉ in trạng thái khi thay đổi, thay vì ghi cùng một nội dung 10 lần mỗi giây.

Nếu $K$ là số ứng viên, $H$ số bước, $P$ số điểm vật cản sau lọc và $S$ số đoạn tuyến, chi phí tính khoảng cách của DWA theo cách hiện tại phụ thuộc gần $O(KHP+KS)$, ngoài kiểm tra footprint. Vector hóa chủ yếu giảm overhead Python và cải thiện hằng số thực thi, không làm biến mất độ phức tạp số học.

Kết quả benchmark ngoại tuyến từng so sánh cài đặt trước/sau vector hóa được ghi ở Chương 8. Hiệu năng Gazebo thực cần đo riêng. Không hạ độ phân giải, tắt bóng hoặc giảm cây cối chỉ để kết luận thuật toán đã tối ưu.

---

<a id="chuong-5"></a>
# CHƯƠNG 5. XÂY DỰNG MÔI TRƯỜNG VÀ TỔ CHỨC MÃ NGUỒN

<a id="5-1"></a>
## 5.1. Thiết kế bản đồ trường học

### 5.1.1. Quy hoạch không gian

Bản đồ có nền 64 × 30 m, một tuyến đường chính dài 56 m rộng 5,2 m, hai nhánh và đoạn nối phía trên tạo thành đường nội bộ. Các công trình mô phỏng nằm ngoài các vùng dành cho xe.

| Khu vực | Vị trí / thành phần | Chức năng |
|---|---|---|
| Kho hàng | Gần điểm spawn, phía dưới đường chính | Bắt đầu nhiệm vụ |
| Thư viện | Gần x = 0, phía dưới đường | Điểm giao đầu tiên |
| Giảng đường | Khu vực bên trong vòng đường | Điểm giao thứ hai |
| Khối trường học | Hai cụm công trình bổ sung | Tạo cảnh quan |
| Sân bóng rổ | Gần (-3,8) | Minh họa không gian sinh hoạt |
| Bãi xe đạp | Phía tây bản đồ | Trang trí khuôn viên |
| Cây, ghế, đèn | Ven đường và gần công trình | Cảnh quan, phân biệt vỉa hè |
| Điểm nhận | Hai kệ nhận ngoài vùng đường | Minh họa giao hàng |
| Khu thi công | Đoạn cuối đường chính | Minh họa đóng đường có ý nghĩa |

Các công trình được dựng bằng hình học 3D và texture biển tên. Mặt đường màu xám đậm, vạch màu sáng, vỉa hè màu sáng hơn nền, cây xanh và khuôn viên có màu riêng giúp phân biệt khu vực được phép chạy. Một số chi tiết trang trí chỉ có visual; các đối tượng cần va chạm được cấu hình collision thích hợp.

### 5.1.2. Đường và vật cản

Bản đồ không sử dụng các hộp vuông vô nghĩa làm toàn bộ vật cản. Bốn loại vật cản đại diện cho công việc bảo trì, thu gom rác, sửa chữa hạ tầng và xe dịch vụ. Khu vực thi công có rào, biển báo và các chi tiết liên quan để giải thích nguyên nhân robot phải dừng. Không phải mọi chi tiết trang trí đều là vật cản vật lý riêng.

### 5.1.3. Camera quan sát

Camera GUI khởi tạo tại (13,-24,46) m, roll = 0, pitch khoảng 1,03038 rad (~59°), yaw khoảng π/2. Cách đặt camera hướng từ phía nam về khuôn viên, từ cao xuống, giữ đường chính tương đối ngang trên màn hình và tối ưu diện tích quan sát khi có Entity Tree.

Các plugin tương tác góc nhìn và camera của Gazebo cho phép xoay, dịch chuyển và zoom để xem xe. Camera GUI khác với camera cảm biến gắn trên xe. Góc nhìn không tự bám 360° quanh robot theo một vòng lặp điều khiển; người dùng có thể thao tác orbit hoặc dùng chức năng track của Gazebo tùy phiên bản. Không đánh đồng thay đổi góc nhìn GUI với dữ liệu từ topic camera.

> **Hình 5.1 — Bản đồ khi bắt đầu mô phỏng.** Chụp toàn cảnh thẳng, đủ thấy kho, thư viện, giảng đường, sân bóng, cây xanh, đường nhánh và rào cuối đường.
<!-- ![Bản đồ trường học](docs/images/campus_map.png) -->

<a id="5-2"></a>
## 5.2. Cấu trúc mã nguồn và trách nhiệm các file

Cấu trúc logic của package theo các file chính của phiên bản triển khai:

```text
delivery_robot_ws/
└── src/
    └── delivery_robot/                 # ROS 2 package
        ├── README.md
        ├── package.xml                 # metadata và dependency
        ├── setup.py                    # đóng gói/entry point
        ├── setup.cfg                   # cấu hình package Python (nếu có)
        ├── resource/                   # resource marker của ament (nếu có)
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
            └── images/                 # thư mục ảnh báo cáo: tạo/bổ sung
```

Cây trên trình bày các file trọng tâm, không phải danh sách tất cả file lịch sử trong Git. Có thể còn `worlds/`, thuật toán cũ hoặc script kịch bản cũ, nhưng cần đối chiếu với launch đang sử dụng; file tồn tại chưa có nghĩa là chức năng đang chạy. World campus hiện được tạo ở thư mục tạm mỗi lần launch, không bắt buộc sửa file world tĩnh cũ. Nếu repository bao ngoài một package, chỉnh đường dẫn README và docs tương ứng với nơi đặt README.

| File | Hàm / lớp quan trọng | Nhiệm vụ |
|---|---|---|
| `campus.py` | NODES, EDGES, ROADS, obstacle_layout(), astar(), with_curves(), route_points(), on_road(), create_world() | Nguồn dữ liệu chung, tạo đồ thị, thuật toán A*, dựng SDF và vật cản |
| `a_star_node.py` | AStarNode, request() | Nhận yêu cầu, xuất đường JSON và PoseArray |
| `dwa_node.py` | DWAPlanner.plan(), path_clear(), find_detour(), target_point(), DWANode | Phát hiện chướng ngại, đường tránh, tối ưu quỹ đạo, xử lý odometry / LiDAR, gửi Twist |
| `mission_node.py` | MissionNode, start_leg(), status_cb(), animate(), move_props() | Điều phối nhiệm vụ, kiểm tra trạng thái, hoạt ảnh |
| `demo.launch.py` | generate_launch_description(), after_spawn() | Tạo world, launch Gazebo, bridge, spawn và ba node |
| `delivery_robot.sdf` | model, links, joints, sensors, plugins | Cấu tạo và khả năng chuyển động/cảm biến robot |
| `package.xml`, `setup.py` | dependency, entry_points, data_files | Đóng gói và cài đặt |

### Cách xem mã nguồn khi bảo vệ đồ án

| Câu hỏi | Nên mở file / đoạn |
|---|---|
| A* nằm ở đâu? | `campus.py → astar()`, `a_star_node.py → request()` |
| Xe không đi vào cỏ bằng cách nào? | `campus.py → ROADS, on_road()`, `dwa_node.py → DWAPlanner.plan()` |
| Robot tránh vật cản bằng gì? | `dwa_node.py → scan_cb(), path_clear(), find_detour(), plan()` |
| Tốc độ điều chỉnh ở đâu? | `dwa_node.py → MAX_SPEED, ACCEL, control(), drive()` |
| Lấy vị trí robot thế nào? | `dwa_node.py → odom_cb()` |
| Vật cản ngẫu nhiên ở đâu? | `campus.py → obstacle_layout(), create_world()` |
| Điều khiển giao hai kiện thế nào? | `mission_node.py → LEGS, status_cb(), tick(), animate()` |
| Vì sao dừng rào? | `dwa_node.py → control()` phần FINISH; `mission_node.py → status_cb()` |
| Đồng bộ pause thế nào? | `demo.launch.py → clock, use_sim_time` |
| Giao tiếp với Gazebo bằng gì? | `demo.launch.py → topics, parameter_bridge`; `mission_node.py → move_props()` |

<a id="5-3"></a>
## 5.3. Quy trình khởi tạo và tích hợp hệ thống

1. ROS Launch xác định package share directory và đường dẫn SDF robot.
2. Tạo thư mục tạm `delivery_campus_...`, sinh SDF world và PNG texture.
3. Khởi chạy `gz sim -r` với file SDF vừa tạo.
4. Mở các bridge clock, cmd_vel, LiDAR, odometry, IMU, camera và GPS.
5. Gọi `ros_gz_sim create -world delivery_world` để spawn xe tại (-14,-1,0.2), yaw = 0.
6. Sau khi tiến trình spawn kết thúc thành công, chờ 3 giây theo TimerAction rồi khởi chạy AStarNode, DWANode và MissionNode.
7. MissionNode chờ AStarNode đăng ký, gửi chặng đầu.
8. AStarNode phát tuyến, DWANode bắt đầu điều khiển khi cảm biến sẵn sàng.
9. MissionNode xử lý ARRIVED, chạy hoạt ảnh, sau đó gửi chặng tiếp.
10. Khi chặng cuối nhận BLOCKED và robot đã dừng, MissionNode ghi MISSION END.
11. Graph ROS và Gazebo vẫn có thể được quan sát sau khi hoàn thành cho đến khi người dùng dừng launch.

Nếu spawn trả mã lỗi, launch phát sự kiện Shutdown thay vì khởi động các node điều khiển khi robot chưa tồn tại. Thư mục tạm được đăng ký dọn khi tiến trình launch kết thúc bình thường.

```mermaid
sequenceDiagram
    participant L as Launch
    participant G as Gazebo
    participant M as Mission
    participant A as A*
    participant D as DWA
    L->>G: Sinh world, spawn robot
    G-->>L: Spawn thành công
    L->>M: Khởi tạo node
    L->>A: Khởi tạo node
    L->>D: Khởi tạo node
    M->>A: Yêu cầu chặng 1
    A->>D: Đường đi
    loop Điều khiển theo cảm biến
        G-->>D: Scan, odometry qua bridge
        D->>G: Twist qua bridge
    end
    D-->>M: ARRIVED
    M->>G: Hoạt ảnh kiện 1
    M->>A: Yêu cầu chặng 2
    A->>D: Đường đi
    D-->>M: ARRIVED
    M->>G: Hoạt ảnh kiện 2
    M->>A: Yêu cầu chặng 3
    A->>D: Đường đi
    D-->>M: BLOCKED sau khi dừng
    M->>M: MISSION END
```

---

<a id="chuong-6"></a>
# CHƯƠNG 6. CÀI ĐẶT VÀ VẬN HÀNH HỆ THỐNG

<a id="6-1"></a>
## 6.1. Môi trường và thư viện

### 6.1.1. Yêu cầu

- Máy tính chạy Linux hoặc môi trường Linux có hỗ trợ GUI/đồ họa (ví dụ Ubuntu).
- ROS 2 và Gazebo Sim có phiên bản tương thích.
- Python 3, NumPy, Pillow, font chữ hỗ trợ tiếng Việt và colcon.
- ROS package `ros_gz_sim`, `ros_gz_bridge`, các message và thư viện launch cần thiết.
- GPU/driver hỗ trợ kết xuất OGRE 2; bộ nhớ và CPU đủ để chạy Gazebo cùng ROS 2.

Ví dụ một cặp phiên bản phổ biến được hỗ trợ là ROS 2 Jazzy và Gazebo Harmonic trên Ubuntu 24.04. **Không mặc định máy nhóm đang dùng đúng phiên bản này.** Nếu máy đang chạy tốt, giữ môi trường hiện có và kiểm tra trước khi thay phiên bản.

### 6.1.2. Ghi thông tin máy nghiệm thu

```bash
lsb_release -ds
echo "$ROS_DISTRO"
python3 --version
gz sim --versions
ros2 pkg prefix ros_gz_sim
ros2 pkg prefix ros_gz_bridge
python3 -c "import numpy, PIL; print(numpy.__version__, PIL.__version__)"
lscpu
free -h
```

Nếu `gz sim --versions` không được hỗ trợ ở phiên bản cài đặt, dùng `gz sim -h` hoặc xem package đã cài. Ghi kết quả vào bảng dưới. Có thể bổ sung tên GPU bằng `lspci` trên Linux hoặc thông tin GPU phù hợp với môi trường sử dụng.

| Thông số | Giá trị máy nghiệm thu |
|---|---|
| Hệ điều hành | [Điền] |
| ROS_DISTRO | [Điền] |
| Gazebo Sim | [Điền] |
| Python | [Điền] |
| NumPy | [Điền] |
| CPU | [Điền] |
| RAM | [Điền] |
| GPU | [Điền] |
| Môi trường native / WSL / máy ảo | [Điền] |

### 6.1.3. Cài thư viện (nếu còn thiếu)

Mở Bash, source bản ROS 2 đã cài trước. Ví dụ với Jazzy nếu đúng bản đang sử dụng:

```bash
source /opt/ros/jazzy/setup.bash
```

Kiểm tra đã có biến ROS_DISTRO, sau đó trên hệ Ubuntu có kho package ROS phù hợp:

```bash
sudo apt update
sudo apt install python3-numpy python3-pil fonts-dejavu-core \
    python3-colcon-common-extensions \
    ros-${ROS_DISTRO}-ros-gz
```

Nếu workspace đã có sẵn đầy đủ thư viện thì không cần cài lại. Dùng rosdep để giải quyết dependency khai báo nếu đã cấu hình rosdep:

```bash
cd ~/delivery_robot_ws
rosdep install --from-paths src --ignore-src -r -y
```

Trong `package.xml` cần khai báo các dependency thực tế của project như rclpy, std_msgs, geometry_msgs, sensor_msgs, nav_msgs, rosgraph_msgs, launch_ros, ament_index_python, ros_gz_sim, ros_gz_bridge và các thư viện Python cần thiết. `setup.py` cần cài launch, SDF và entry point `a_star_node`, `dwa_node`; mission được launch bằng `python -m delivery_robot.mission_node`. Không ghi đè các file cấu hình package đang hoạt động chỉ để áp dụng báo cáo.

<a id="6-2"></a>
## 6.2. Build và chạy mô phỏng

### 6.2.1. Chuẩn bị mã nguồn

Nếu đã có workspace, sử dụng trực tiếp bản code mới nhất đang hoạt động:

```bash
cd ~/delivery_robot_ws
ls src
```

Nếu cài trên máy mới và repository có đầy đủ các thay đổi cuối cùng, tải mã nguồn từ GitHub:

```bash
mkdir -p ~/delivery_robot_ws/src
cd ~/delivery_robot_ws/src
git clone https://github.com/ManchesterUnited-22/delivery_robot.git
cd ~/delivery_robot_ws
```

Nếu repository chưa cập nhật các thay đổi cục bộ, sử dụng bản source đã được nhóm kiểm thử thay vì giả định nhánh GitHub luôn giống bản đang chạy.

### 6.2.2. Build package

Tại workspace:

```bash
cd ~/delivery_robot_ws
colcon build --symlink-install --packages-select delivery_robot
source install/setup.bash
```

Kiểm tra package:

```bash
ros2 pkg prefix delivery_robot
ros2 pkg executables delivery_robot
```

Mở terminal mới phải source ROS và workspace phù hợp trước khi dùng lệnh ROS 2. Nếu sửa file launch hoặc thay đổi cấu hình cài đặt package, build lại trước khi chạy để tránh dùng bản cũ trong `install/`.

### 6.2.3. Khởi chạy nhiệm vụ hoàn chỉnh

```bash
cd ~/delivery_robot_ws
source install/setup.bash
ros2 launch delivery_robot demo.launch.py
```

Gazebo xuất hiện, robot được spawn, hệ thống tự khởi chạy ba chặng lần lượt. Không cần gửi lệnh vận tốc bằng tay, chọn scenario hoặc bật bảng điều khiển Tkinter.

### 6.2.4. Chạy với vị trí vật cản tái lập

Dùng seed cố định:

```bash
DELIVERY_SEED=7 ros2 launch delivery_robot demo.launch.py
```

Thử seed khác sau khi đã dừng lần chạy trước:

```bash
DELIVERY_SEED=21 ros2 launch delivery_robot demo.launch.py
```

Khi chạy bình thường không đặt seed, code sinh bố trí mới ngẫu nhiên:

```bash
unset DELIVERY_SEED
ros2 launch delivery_robot demo.launch.py
```

Khi mô phỏng hoàn thành hoặc cần bắt đầu lại, dùng Ctrl+C trong terminal launch, chờ các process kết thúc rồi khởi chạy lại. Không dùng lệnh reset GUI như phương thức khởi tạo nhiệm vụ mới vì reset có thể xóa robot spawn và làm lệch trạng thái các node.

<a id="6-3"></a>
## 6.3. Giám sát, điều chỉnh và xử lý sự cố

### 6.3.1. Lệnh quan sát

Trong terminal thứ hai, source workspace:

```bash
cd ~/delivery_robot_ws
source install/setup.bash

ros2 node list
ros2 topic list
ros2 topic info /scan -v
ros2 topic info /cmd_vel -v
ros2 topic echo /clock --once
ros2 topic echo /model/delivery_robot/odometry --once
ros2 topic echo /cmd_vel --once
ros2 topic echo /mission/status
```

Muốn xem riêng yêu cầu và đường:

```bash
ros2 topic echo /mission/request
ros2 topic echo /mission/path --qos-durability transient_local --once
ros2 topic echo /global_path --qos-durability transient_local --once
```

Đo tần suất dữ liệu (khi hệ thống đang hoạt động):

```bash
ros2 topic hz /scan
ros2 topic hz /model/delivery_robot/odometry
ros2 topic hz /cmd_vel
```

Có thể bật công cụ `rqt_graph` hoặc `rqt_image_view` nếu đã cài chúng. `rqt_graph` thể hiện node/topic, không tự hiển thị toàn bộ liên kết Gazebo Transport như một node ROS. `rqt_image_view` có thể xem `/camera/image_raw`.

Kiểm tra phía Gazebo:

```bash
gz model --list
gz topic -l | grep clock
gz service -l | grep '/create$'
gz service -l | grep set_pose_vector
```

### 6.3.2. Tham số điều chỉnh

| Muốn thay đổi | Vị trí | Lưu ý |
|---|---|---|
| Vận tốc tối đa | `dwa_node.py → MAX_SPEED` | Cần kiểm tra lại độ ổn định, khoảng phanh và DWA |
| Gia tốc lấy mẫu | `dwa_node.py → ACCEL` | Tăng nhẹ, không phá vỡ điều kiện dừng |
| Giới hạn góc lái | `dwa_node.py → MAX_STEER` | Phải phù hợp joint/plugin trong SDF |
| Kích thước footprint | `campus.py → ROBOT_RADIUS` | Không giảm tùy tiện để lách qua vật cản |
| Khoảng nhìn trước | `dwa_node.py → LOOKAHEAD` | Quá nhỏ dễ dao động; quá lớn dễ cắt góc |
| Dừng trước rào | `dwa_node.py → STOP_DISTANCE` | Đối chiếu vận tốc, cơ cấu xe và điểm tham chiếu |
| Vị trí vật cản | `campus.py → obstacle_layout()` | Nếu đổi vùng dọc tuyến phải cập nhật find_detour() |
| Điểm giao hàng | `campus.py → NODES, EDGES, STATIONS` và `mission_node.py → LEGS` | Đảm bảo tuyến nối trong vùng đường |
| Góc nhìn camera | `campus.py → create_world()`, camera_pose | Thay camera GUI, không ảnh hưởng góc đo LiDAR |
| Thông số vật lý/cảm biến | World SDF và delivery_robot.sdf | Phải kiểm tra cả bridge và bộ điều khiển |

Không nên chỉ tăng MAX_SPEED mà bỏ qua các giới hạn ở khúc cua, khi tránh vật cản và trước rào. Việc nâng vận tốc đòi hỏi thử lại nhiều seed; tốc độ cao hơn có thể cần dự báo dài hơn và mô hình phanh phù hợp.

### 6.3.3. Bảng chẩn đoán lỗi

| Hiện tượng | Nguyên nhân có thể | Cách kiểm tra |
|---|---|---|
| Robot không xuất hiện | Spawn tìm sai world hoặc SDF không tồn tại | Kiểm tra `gz service -l`, log create, package share |
| Chờ `/world/default/create` mãi | World thực là `delivery_world` | Đối chiếu tham số `-world` trong launch |
| Robot đứng im ngay đầu | Chưa có scan, odometry, clock hoặc path | Echo từng topic, xem QoS, log node |
| Xe chạy sai tọa độ hoặc lòng vòng | Odom và map lệch gốc / hướng | Kiểm tra spawn, offset, yaw, hệ tọa độ |
| Xe có xu hướng cắt cỏ | Sai vùng ROADS, footprint hoặc tuyến | Đối chiếu world, on_road(), lệnh điều khiển |
| Robot dừng trước vật nhỏ | DWA hết ứng viên hoặc không có bypass hợp lệ | Kiểm tra seed, LiDAR và trạng thái WAITING |
| Lag, cà giật | CPU/GPU quá tải, RTF thấp, vòng tính toán chậm | Kiểm tra RTF, tần suất topic, số ứng viên và timing |
| Hoạt ảnh không hiển thị | Thiếu model đạo cụ hoặc service lỗi | Kiểm tra entity và set_pose_vector; xem log ERROR |
| Pause rồi không tiếp tục | Clock/bridge không cập nhật, dữ liệu cũ, tình trạng điều khiển | Resume, kiểm tra /clock, /scan, odometry và log |
| Reset làm mất xe | Entity spawn không còn, trạng thái nhiệm vụ không tự reset | Dừng launch và chạy lại từ đầu |
| ModuleNotFoundError: numpy/PIL | Thiếu thư viện trong môi trường Python ROS | Kiểm tra python3 import, cài dependency phù hợp |

Không gửi lệnh điều khiển tay vào `/cmd_vel` đồng thời với DWANode khi đang nghiệm thu nhiệm vụ tự hành, vì nhiều publisher vận tốc có thể gây xung đột.

---

<a id="chuong-7"></a>
# CHƯƠNG 7. GIAO DIỆN HỆ THỐNG VÀ MINH HỌA HOẠT ĐỘNG

## 7.1. Giao diện Gazebo Sim

Giao diện chính được thiết kế dưới dạng mô phỏng 3D thay vì ứng dụng điều khiển “chọn kịch bản”. Người dùng có thể quan sát toàn bộ tiến trình từ thời điểm khởi hành tới lúc hoàn thành hai điểm giao hàng và dừng trước rào.

| Thành phần giao diện | Chức năng |
|---|---|
| Cửa sổ 3D | Hiển thị bản đồ, xe, vật cản, công trình và hoạt ảnh |
| World Control | Chạy / pause và các thao tác thời gian của Gazebo |
| Entity Tree | Xem danh sách world, campus, xe và các đạo cụ |
| Interactive View Control | Hỗ trợ thay đổi hướng và vị trí camera bằng thao tác giao diện |
| Camera Tracking | Hỗ trợ theo dõi entity tùy khả năng GUI |
| Terminal ROS 2 | Xem log, trạng thái, chặng hành trình, lỗi |
| Camera cảm biến | Quan sát ảnh từ camera robot qua topic, nếu dùng công cụ hiển thị riêng |

> **Hình 7.1 — Giao diện khi vừa khởi chạy.** Chụp toàn cửa sổ Gazebo, có Entity Tree và robot ở kho. Chừa đủ phần đường và công trình để người xem hiểu bố cục.
<!-- ![Giao diện Gazebo ban đầu](docs/images/gui_start.png) -->

> **Hình 7.2 — Góc nhìn gần robot.** Zoom vào xe, xoay góc camera sao cho thấy cả mặt đường phía trước và thân xe. Đây là góc nhìn của GUI, không phải ảnh từ sensor camera.
<!-- ![Góc nhìn cận cảnh robot](docs/images/gui_robot_closeup.png) -->

## 7.2. Giai đoạn 1: xuất phát và giao hàng cùng làn

Robot khởi hành từ DEPOT, chạy theo tuyến tham chiếu y = -1 tới thư viện. LiDAR kiểm tra khu vực xe đẩy bảo trì; nếu vật cản nằm trong hành lang, chọn tuyến đi vòng. Khi tới LIBRARY, robot dừng, mở nắp, chuyển kiện hàng thứ nhất vào kệ và đóng nắp.

> **Hình 7.3 — Xe xuất phát trên làn phải.** Chụp từ phía sau hoặc trên cao, thấy xe đi trên đường nhựa và bên phải vạch giữa theo hướng di chuyển.
<!-- ![Robot trên làn phải](docs/images/departure.png) -->

> **Hình 7.4 — Robot giao hàng tại thư viện.** Chụp xe đã dừng đúng vị trí, biển tên thư viện, kiện hàng và kệ nhận.
<!-- ![Giao hàng tại thư viện](docs/images/delivery_library.png) -->

## 7.3. Giai đoạn 2: rẽ trái và giao hàng tại giảng đường

Sau khi hoạt ảnh thư viện thành công, MissionNode gửi yêu cầu chặng hai. A* trả đường LIBRARY → J1 → LECTURE. Xe xử lý khu vực thùng rác, rẽ trái theo đoạn cong và đi vào nhánh đường hướng tới giảng đường. Sau khi dừng và giao kiện thứ hai, hệ thống tự chuyển sang chặng tiếp theo.

> **Hình 7.5 — Robot rẽ trái vào nhánh giảng đường.** Chụp lúc xe đang đổi hướng ở giao điểm; nên chụp góc cao để thấy không chạy xuyên cỏ.
<!-- ![Rẽ trái tới giảng đường](docs/images/turn_lecture.png) -->

> **Hình 7.6 — Giao hàng tại giảng đường.** Chụp xe, kệ nhận, kiện thứ hai và tên giảng đường.
<!-- ![Giao hàng tại giảng đường](docs/images/delivery_lecture.png) -->

## 7.4. Giai đoạn 3: tránh vật cản và dừng tại đường đóng

Sau khi giao kiện thứ hai, xe tiếp tục vòng đường J2 → J3 → J4, xử lý khu sửa cống và xe dịch vụ. Khi trở lại đường chính, xe giảm tốc ở đoạn cuối, phát hiện rào đóng đường từ LiDAR và dừng. MissionNode báo hoàn thành hai kiện, robot đã dừng.

> **Hình 7.7 — Xe tránh vật cản tĩnh.** Chụp hai hoặc ba thời điểm của cùng một seed, có vật cản thật trong world và khoảng không xe đang đi qua; thêm mũi tên nếu cần.
<!-- ![Robot tránh vật cản trên đường](docs/images/avoid_obstacles.png) -->

> **Hình 7.8 — Robot dừng trước rào thi công.** Chụp từ trên hoặc từ bên hông, thấy rõ khoảng cách thân xe tới rào, toàn chiều ngang đường bị đóng và vật cản/biển cảnh báo.
<!-- ![Robot dừng trước rào](docs/images/blocked_road.png) -->

## 7.5. Log và theo dõi nhiệm vụ

Các thông báo log giúp người kiểm thử xác định robot đang ở chặng nào, đường A* có bao nhiêu điểm, có tạo đường tránh hay không, hoạt ảnh có thành công và vì sao nhiệm vụ kết thúc.

Ví dụ minh họa những thông báo mà code có thể in (lược bỏ timestamp; thứ tự log tránh vật cản phụ thuộc seed; **không phải bản ghi thực nghiệm hoàn chỉnh**):

```text
[mission_node] MISSION START
[mission_node] Da nhan 2 kien hang tai kho (mo phong)
[mission_node] CHANG 1: DEPOT -> Thu vien
[a_star_node] A*: DEPOT -> LIBRARY | 57 diem | 14.0 m
[dwa_node] DWA: RUNNING
[dwa_node] DWA: ARRIVED
[mission_node] Da toi Thu vien; robot dung de giao hang
[mission_node] ANIMATION: Mo nap thung hang
[mission_node] ANIMATION: Chuyen kien hang toi diem nhan
[mission_node] ANIMATION: Dong nap thung hang
[mission_node] GIAO HANG THANH CONG 1/2
[mission_node] CHANG 2: LIBRARY -> Giang duong
[a_star_node] A*: LIBRARY -> J1 -> LECTURE | 64 diem | 13.0 m
...
[mission_node] GIAO HANG THANH CONG 2/2
[mission_node] CHANG 3: LECTURE -> Duong chinh
[a_star_node] A*: LECTURE -> J2 -> J3 -> J4 -> FINISH | 184 diem | 37.7 m
...
[dwa_node] DWA: BLOCKED Duong dong do thi cong; khong duoc vuot rao
[mission_node] LiDAR: Phat hien duong bi chan
[mission_node] DWA: Robot da dung an toan
[mission_node] MISSION END | Da giao 2/2 | ROBOT STOPPED
```

> **Hình 7.9 — Terminal kết thúc nhiệm vụ.** Chụp log thật có dòng giao hàng thành công 2/2, BLOCKED và MISSION END. Chụp thêm log seed và ít nhất một lần tránh vật cản để chứng minh hành vi.
<!-- ![Log nhiệm vụ](docs/images/mission_log.png) -->

---

<a id="chuong-8"></a>
# CHƯƠNG 8. KIỂM THỬ VÀ ĐÁNH GIÁ

<a id="8-1"></a>
## 8.1. Kịch bản kiểm thử và tiêu chí đánh giá

Kiểm thử đánh giá cả thuật toán độc lập và hệ thống tích hợp. Bốn tình huống chính được đưa vào một lần chạy nhiệm vụ, không phải bốn chế độ ứng dụng riêng.

| Mã | Tình huống | Cách kiểm thử | Kết quả mong đợi |
|---|---|---|---|
| TC01 | Khởi động | Launch từ terminal, kiểm tra entity và node | Spawn xe, A*, DWA, Mission hoạt động |
| TC02 | Giao hàng cùng làn | Quan sát chặng 1 | Dừng tại thư viện, giao 1/2 |
| TC03 | Giao hàng khác phía | Quan sát chặng 2 | Rẽ trái vào nhánh, giao 2/2 |
| TC04 | Vật cản trên tuyến | Chọn nhiều seed có vật nằm trong hành lang | Tạo đường tránh, đi qua không va chạm trong phạm vi thử |
| TC05 | Vật cản ngoài tuyến | Chọn seed có vật ở sát lề / phía không cản | Không đổi đường vô lý nếu không cần |
| TC06 | Đường đóng | Theo dõi chặng cuối | Giảm tốc, BLOCKED, robot dừng, MISSION END |
| TC07 | Tái lập vật cản | Chạy hai lần cùng seed | Cùng tọa độ bố trí |
| TC08 | Bố trí khác nhau | Chạy nhiều seed, so sánh log | Có đủ các kiểu trái/phải/giữa/sát lề |
| TC09 | Dữ liệu cảm biến | Theo dõi /scan, odometry, /clock | Có mẫu hợp lệ trong quá trình chạy |
| TC10 | Trạng thái kết thúc | Quan sát /cmd_vel sau MISSION END | Vận tốc lệnh 0, không tự phát chặng mới |
| TC11 | Pause/resume | Pause trong GUI rồi resume, kiểm tra clock | Tiếp tục theo trạng thái nếu world và dữ liệu còn hợp lệ |
| TC12 | Khởi động lại | Ctrl+C, chạy lại | Robot xuất hiện, nhiệm vụ bắt đầu từ đầu |

TC11 là kiểm thử cần ghi nhận riêng; không tuyên bố mọi lỗi pause/reset đã được xử lý nếu chưa có kết quả chạy thật. Không đánh giá khả năng tránh vật cản động trong phạm vi phiên bản cuối.

### Tiêu chí định lượng dự kiến

- Tỷ lệ giao thành công: $N_{delivered}/2\times100\%$ trên từng nhiệm vụ.
- Tỷ lệ hoàn thành nhiệm vụ: số lần giao hai kiện và dừng hợp lệ chia số lần thử.
- Số lần va chạm và số lần vượt ra ngoài vùng đường.
- Thời gian mô phỏng và thời gian thực để hoàn thành.
- Tổng chiều dài odometry, vận tốc trung bình, sai số vị trí cuối chặng.
- Khoảng cách dừng trước mép rào và khoảng cách thân xe thực tới rào.
- Thời gian tính một vòng DWA; tần suất lệnh điều khiển.

<a id="8-2"></a>
## 8.2. Kiểm thử thuật toán ngoại tuyến

### 8.2.1. Kiểm thử A* và đường tham chiếu

| Tuyến | Kết quả tính từ hàm route_points() | Số waypoint | Chiều dài |
|---|---|---:|---:|
| DEPOT → LIBRARY | DEPOT, LIBRARY | 57 | 14,00 m |
| LIBRARY → LECTURE | LIBRARY, J1, LECTURE | 64 | 12,97 m |
| LECTURE → FINISH | LECTURE, J2, J3, J4, FINISH | 184 | 37,74 m |

Đây là giá trị tính từ mã nguồn, không phải khoảng cách xe đã chạy. Khi thử lỗi tên đỉnh không tồn tại, hàm A* báo Invalid mission node; nếu không có đường, báo No A* route.

### 8.2.2. Kiểm thử tổ hợp vị trí vật cản

Trong quá trình phát triển, bộ kiểm thử Python ngoại tuyến sử dụng cùng đồ thị, bộ chọn đường tránh, DWA và mô hình động học Ackermann lý tưởng. Vật cản được xấp xỉ bằng tập điểm trên biên hình chữ nhật; tại mỗi vòng, các điểm trong phạm vi nhìn được đưa vào bộ điều khiển.

Kết quả kiểm thử logic đã ghi nhận: **48/48 bố trí rời rạc** hoàn tất trình tự chặng và đạt điều kiện BLOCKED của mô phỏng thuật toán. 

**Giới hạn của kết quả này:** phép thử không chạy physics Gazebo, không mô phỏng chính xác vùng khuất và thời điểm LiDAR, nhiễu cảm biến, quán tính thực, trượt bánh, plugin lái, điều kiện xác nhận vận tốc đo hoặc độ trễ ROS. Do đó không được thay số 48/48 thành tuyên bố “Gazebo nghiệm thu 48 lần thành công” hoặc “an toàn 100% ngoài thực tế”. Kết quả Gazebo cần được thu thập riêng. Script kiểm thử ngoại tuyến được sử dụng trong quá trình phát triển, không mặc định đã được đưa vào repository.

<a id="8-3"></a>
## 8.3. Đo hiệu năng và thu thập kết quả thực nghiệm

### 8.3.1. So sánh tối ưu DWA

Một phép benchmark Python trong quá trình phát triển đã so sánh cùng tập trường hợp tính toán của cài đặt DWA trước/sau vector hóa:

| Chỉ tiêu | Trước tối ưu | Sau vector hóa |
|---|---:|---:|
| Số lần gọi hàm lập quỹ đạo trong phép so sánh | 832 | 832 |
| Thời gian trung bình mỗi lần gọi | ~15,72 ms | ~2,14 ms |
| Lệnh v và góc lái được chọn trong tập so sánh | Bản tham chiếu | Trùng bản tham chiếu |

Mức cải thiện trung bình trong phép benchmark:

$$
\text{Speedup}=\frac{15.72}{2.14}\approx7.35
$$

$$
\text{Mức giảm thời gian}=\frac{15.72-2.14}{15.72}\times100\%\approx86.4\%
$$

Các số liệu thể hiện thời gian hàm Python trong môi trường thử phát triển, không phải thời gian đầu-cuối của node hoặc FPS/RTF Gazebo trên máy nghiệm thu. Cấu hình máy và script cần được bổ sung nếu muốn báo cáo phép đo chính thức có thể tái lập. Không suy diễn mức tăng 7,35 lần thành tăng FPS 7,35 lần.

### 8.3.2. Quy trình đo trên Gazebo

1. Ghi thông tin môi trường theo Chương 6.
2. Chạy một lần với seed xác định, lưu toàn bộ log từ terminal.
3. Đo tần số các topic chính trong khi xe di chuyển.
4. Quan sát vận tốc, các lần tránh và sai số đích; chụp ảnh ở những thời điểm quan trọng.
5. Kiểm tra tốc độ đo sau khi dừng.
6. Đọc thời gian mô phỏng và thời gian thực. RTF được tính bằng $\Delta t_{sim}/\Delta t_{wall}$; nên đo trong khoảng chạy ổn định, không tính thời gian pause nếu mục đích là đo hiệu năng khi chạy.
7. Lặp lại nhiều seed, so sánh và ghi cả những lần lỗi.

Có thể lưu log bằng Bash:

```bash
mkdir -p ~/delivery_robot_ws/test_logs
cd ~/delivery_robot_ws
source install/setup.bash
set -o pipefail
DELIVERY_SEED=7 ros2 launch delivery_robot demo.launch.py 2>&1 | tee test_logs/seed_7.log
```

Tại terminal khác, để ghi dữ liệu bằng rosbag2 nếu đã cài công cụ:

```bash
source ~/delivery_robot_ws/install/setup.bash
ros2 bag record /clock /scan /model/delivery_robot/odometry \
    /cmd_vel /mission/request /mission/path /mission/status
```

Dừng ghi khi hoàn thành. Lệnh trên là quy trình kiểm thử đề xuất, không có nghĩa là hệ thống đã tích hợp rosbag2 vào launch.

### 8.3.3. Bảng kết quả chạy thực tế (điền sau khi nghiệm thu)

| Lần | Seed | Giao thành công | Va chạm | Ra ngoài đường | BLOCKED / kết thúc | Thời gian mô phỏng | RTF trung bình |
|---:|---:|---|---|---|---|---|---|
| 1 | 7 | —/2 | — | — | — | — s | — |
| 2 | 21 | —/2 | — | — | — | — s | — |
| 3 | 42 | —/2 | — | — | — | — s | — |
| 4 | [seed] | —/2 | — | — | — | — s | — |
| 5 | [seed] | —/2 | — | — | — | — s | — |

| Phép đo | Kết quả |
|---|---|
| Tần số /scan | [Hz] |
| Tần số odometry | [Hz] |
| Tần số /cmd_vel thực đo | [Hz] |
| Sai số tại thư viện | [m] |
| Sai số tại giảng đường | [m] |
| Tọa độ x, y khi BLOCKED | [m] |
| Khoảng cách tối thiểu thân xe – rào | [m] |
| Vận tốc đo sau khi dừng | [m/s] |
| Số lần hoàn thành đạt yêu cầu / tổng số lần chạy | [số lần] |

**Cách tính chiều dài odometry:** với các mẫu vị trí $(x_i,y_i)$ liên tiếp trong cùng hệ tọa độ, tổng chiều dài xấp xỉ $\sum_i\sqrt{(x_i-x_{i-1})^2+(y_i-y_{i-1})^2}$. Không cộng qua lần reset hoặc bước nhảy tọa độ. Đo sai số đến đích bằng khoảng cách Euclid tại thời điểm ARRIVED. Để đo khoảng cách hình học thân xe – vật cản, cần dùng kích thước/collision của mô hình thay vì lấy trực tiếp sai số waypoint.

> **Hình 8.1 — Topic và dữ liệu thực nghiệm.** Chụp `ros2 node list`, `ros2 topic list`, tần số /scan, /cmd_vel và số đo odometry.
<!-- ![Kiểm thử dữ liệu ROS 2](docs/images/ros_diagnostics.png) -->

> **Hình 8.2 — Hiệu năng mô phỏng.** Chụp World Stats hoặc công cụ thống kê RTF/FPS, ghi cấu hình máy và điều kiện đo. Nếu vẽ biểu đồ so sánh, dùng các số đo thực trên cùng cấu hình.
<!-- ![Đo hiệu năng Gazebo](docs/images/performance.png) -->

<a id="8-4"></a>
## 8.4. Đánh giá ưu điểm và hạn chế

### Ưu điểm

- Kiến trúc rõ ràng, tách ba node chính, bridge và bản đồ.
- A* làm việc trên đồ thị đường, giảm khả năng sinh đường trực tiếp xuyên bãi cỏ.
- Bézier hỗ trợ bo góc phù hợp hơn với xe không quay tại chỗ.
- DWA thích nghi Ackermann kết hợp dữ liệu LiDAR, footprint, độ lệch tuyến và giới hạn tốc độ.
- Vật cản có ngữ cảnh thực tế trong trường học và bố trí ngẫu nhiên có thể tái lập.
- Quy trình giao hai điểm và kết thúc nhiệm vụ tự động, trực quan.
- Phân biệt vật cản có thể đi vòng với đường bị đóng.
- Vector hóa cải thiện chi phí tính toán mà không cần trực tiếp giảm đồ họa.

### Hạn chế

| Hạn chế | Nguyên nhân / hệ quả |
|---|---|
| Bản đồ cố định | Đồ thị và đường tránh phụ thuộc vị trí đã thiết kế |
| Không có SLAM | Robot không tự xây dựng bản đồ môi trường mới |
| Chưa tìm đường vòng tổng quát | DWA và bypass xử lý cục bộ, không thay đổi đồ thị A* theo LiDAR |
| Chưa tránh vật cản động | Không ước lượng vận tốc hoặc dự đoán chuyển động của đối tượng khác |
| Dữ liệu vị trí chưa hợp nhất | Chỉ dùng odometry, gốc map được hiệu chỉnh theo mẫu đầu |
| Đồng bộ cảm biến đơn giản | Dùng pose gần nhất, chưa nội suy timestamp hoặc TF đầy đủ |
| Giới hạn kiểm tra va chạm | Footprint tròn lấy mẫu, dự báo hữu hạn, chưa xét đầy đủ quỹ đạo phanh |
| Hoạt ảnh chưa là cơ cấu thật | Kiện hàng và nắp là đạo cụ, không xác minh giao nhận vật lý |
| Không có phục hồi nhiệm vụ đầy đủ | Reset, mất entity, lỗi dữ liệu hoặc tắc đường có thể cần chạy lại |
| Hiệu năng phụ thuộc máy | Vật lý, GUI, camera, cảm biến và CPU/GPU ảnh hưởng RTF |
| Chưa nghiệm thu phần cứng | Kết quả mô phỏng không đủ để khẳng định robot chạy an toàn ngoài đời |

Các hạn chế là phạm vi kỹ thuật cần ghi trong báo cáo, không phải bằng chứng các tình huống đó đã gây lỗi ở mọi lần chạy. Việc nêu rõ giới hạn giúp tránh nhầm lẫn giữa mô hình nghiên cứu và sản phẩm thương mại.

---

<a id="chuong-9"></a>
# CHƯƠNG 9. KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN

## 9.1. Kết luận

Đề tài đã xây dựng một mô hình robot giao hàng tự hành trong khuôn viên trường học bằng ROS 2 và Gazebo Sim, tích hợp lập kế hoạch toàn cục A*, nội suy Bézier, tránh vật cản cục bộ bằng dữ liệu LiDAR và điều khiển chuyển động theo DWA thích nghi Ackermann. Môi trường có đường chính, đường nhánh, công trình, vật cản tĩnh ngẫu nhiên và đoạn đóng đường do thi công.

Hệ thống được thiết kế để thực hiện một nhiệm vụ nhiều chặng: xuất phát từ kho, giao tại thư viện cùng làn, rẽ trái giao tại giảng đường, tiếp tục qua vòng đường rồi dừng ở đoạn bị chặn. Việc kết nối các node thông qua topic, đồng bộ thời gian mô phỏng, theo dõi trạng thái nhiệm vụ và minh họa giao hàng bằng hoạt ảnh giúp hệ thống thuận tiện cho trình diễn và phân tích.

Về mặt kỹ thuật, đề tài minh họa vai trò bổ trợ của global planning và local planning. A* định hướng tuyến dựa trên mạng đường, trong khi DWA và bộ tạo đường tránh tìm phương án điều khiển trước dữ liệu môi trường. Hệ thống không chỉ hướng tới việc đến tọa độ đích, mà còn ưu tiên duy trì vùng lưu thông và dừng khi không thể tiếp tục an toàn trong phạm vi mô phỏng.

Các kết quả kiểm thử thuật toán ngoại tuyến giúp đánh giá logic. Kết quả tích hợp Gazebo cần đối chiếu bằng log, ảnh và số đo thực nghiệm ghi ở Chương 8. Đồ án là cơ sở để tiếp tục phát triển phần mềm robot tự hành, chưa thay thế thử nghiệm an toàn và hiệu chỉnh trên phương tiện vật lý.

## 9.2. Hướng phát triển

**Những nội dung dưới đây là đề xuất, không phải chức năng đang có:**

1. Xây dựng bản đồ occupancy grid hoặc sử dụng SLAM khi môi trường chưa biết.
2. Hoàn thiện TF và hợp nhất odometry–IMU–GPS bằng bộ ước lượng trạng thái phù hợp.
3. Xây dựng costmap và bộ lập kế hoạch cục bộ tổng quát, giảm phụ thuộc vùng vật cản định trước.
4. Cập nhật đồ thị khi đường đóng, tìm tuyến thay thế nếu có, hoặc điều phối quay về kho theo mục tiêu mới.
5. Bổ sung theo dõi vật cản động, dự đoán quỹ đạo và các quy tắc ưu tiên giao thông.
6. Bổ sung cơ chế quản lý đơn hàng, ROS action, giao diện giám sát từ xa.
7. Thu thập rosbag và xây dựng bộ kiểm thử tự động có tiêu chí va chạm, sai số, RTF.
8. Chế tạo robot mẫu, hiệu chỉnh các thông số cơ khí và cảm biến, thử nghiệm trong khu vực kiểm soát với cơ chế dừng khẩn cấp.
9. Xây dựng cơ cấu giao nhận vật lý và xác nhận kiện hàng bằng cảm biến hoặc người nhận.

---

<a id="tai-lieu"></a>
# TÀI LIỆU THAM KHẢO

[1] Open Robotics, *ROS 2 Documentation — Understanding nodes, topics and ROS concepts*. [ROS 2 Jazzy Concepts](https://docs.ros.org/en/jazzy/Concepts.html).

[2] Open Robotics, *Quality of Service settings*. [ROS 2 QoS](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html).

[3] ROS 2 Design, *Clock and Time*. [ROS time design](https://design.ros2.org/articles/clock_and_time.html).

[4] SDFormat, *Simulation Description Format Specification*. [SDF 1.10](http://sdformat.org/spec?ver=1.10).

[5] Gazebo, *ROS 2 Integration and ros_gz*. [Gazebo Harmonic ROS 2 integration](https://gazebosim.org/docs/harmonic/ros2_integration/); [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge).

[6] NumPy Developers, *Broadcasting*. [NumPy User Guide](https://numpy.org/doc/stable/user/basics.broadcasting.html).

[7] Pillow Contributors, *Pillow Documentation*. [Pillow](https://pillow.readthedocs.io/en/stable/).

[8] Gazebo, *AckermannSteering System*. [Gazebo Sim 8 API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1AckermannSteering.html). Xem thêm S. M. LaValle, *Planning Algorithms*, Cambridge University Press, 2006, [Chapter 13: Differential Models](https://lavalle.pl/planning/ch13.pdf).

[9] P. E. Hart, N. J. Nilsson và B. Raphael, “A Formal Basis for the Heuristic Determination of Minimum Cost Paths,” *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, 1968. [DOI: 10.1109/TSSC.1968.300136](https://doi.org/10.1109/TSSC.1968.300136).

[10] D. Fox, W. Burgard và S. Thrun, “The Dynamic Window Approach to Collision Avoidance,” *IEEE Robotics & Automation Magazine*, vol. 4, no. 1, pp. 23–33, 1997. [DOI: 10.1109/100.580977](https://doi.org/10.1109/100.580977).

[11] Colcon, *Documentation*. [colcon.readthedocs.io](https://colcon.readthedocs.io/en/released/).

**Nguồn mã của đề tài:** [ManchesterUnited-22/delivery_robot](https://github.com/ManchesterUnited-22/delivery_robot), cùng phiên bản mã nguồn cập nhật trong quá trình phát triển. Báo cáo mô tả phiên bản nhiệm vụ liên tục với vật cản tĩnh ngẫu nhiên; khi công bố cần đối chiếu với commit thực tế của nhóm. Các đường dẫn tài liệu Jazzy/Harmonic dùng làm tham chiếu công nghệ, không xác nhận phiên bản máy nghiệm thu.

---

<a id="phu-luc"></a>
# PHỤ LỤC

## A. Danh sách ảnh cần bổ sung vào README

Tạo thư mục ảnh cạnh README:

```bash
mkdir -p docs/images
```

Các vị trí chèn ảnh đã được đặt trong từng chương dưới dạng chú thích có dòng Markdown nằm trong comment HTML để GitHub chưa hiển thị ảnh bị lỗi khi chưa có file. Sau khi lưu ảnh đúng tên, xóa ký hiệu mở/đóng comment bao quanh dòng ảnh. Ví dụ:

```markdown
![Bản đồ trường học](docs/images/campus_map.png)
```

Có thể thay ảnh minh họa khác nhưng giữ nội dung chú thích chính xác. Ảnh thật của project cần lấy từ chính lần chạy hệ thống; ảnh phần cứng tham khảo cần có nguồn và nhãn minh họa, không trình bày như linh kiện nhóm đã chế tạo.

| Mức độ | File ảnh | Vị trí | Nội dung cần chụp / vẽ |
|---|---|---|---|
| Cần | overview.png | Trang đầu | Toàn cảnh campus có robot |
| Nên | ros_graph.png | 3.1 | rqt_graph, ba node và topic |
| Cần | robot_components.png | 3.2.1 | Cận robot, chú thích từng bộ phận |
| Nên | ackermann_steering.png | 3.2.2 | Bánh xe khi rẽ hoặc sơ đồ động học |
| Cần | lidar.png | 3.2.3 | Cảm biến LiDAR trên xe |
| Nên | odometry.png | 3.2.4 | Terminal pose, orientation, twist |
| Nên | other_sensors.png | 3.2.5 | IMU, camera, GPS hoặc phần SDF tương ứng |
| Cần | cargo.png | 3.2.6 | Nắp thùng, kiện, kệ nhận |
| Cần | road_graph.png | 4.1 | Map từ trên, tọa độ đỉnh, mũi tên tuyến |
| Nên | bezier_path.png | 4.3 | Tuyến góc vuông và tuyến bo góc |
| Cần | lidar_scan.png | 4.4 | LaserScan/sơ đồ đổi tọa độ |
| Cần | avoidance_sequence.png | 4.5 | Trước, trong, sau khi đi vòng vật |
| Nên | dwa_trajectories.png | 4.6 | Ứng viên DWA, chú thích nếu là sơ đồ |
| Cần | random_obstacles.png | 4.8 | Hai hoặc nhiều bố trí vật cản khác nhau |
| Cần | delivery_animation.png | 4.9 | Mở nắp, chuyển kiện, đóng nắp |
| Cần | campus_map.png | 5.1 | Bản đồ trường học, công trình và đường |
| Cần | gui_start.png | 7.1 | Giao diện Gazebo lúc khởi tạo |
| Nên | gui_robot_closeup.png | 7.1 | Camera GUI gần xe |
| Cần | departure.png | 7.2 | Xe xuất phát, chạy bên phải |
| Cần | delivery_library.png | 7.2 | Giao tại thư viện |
| Cần | turn_lecture.png | 7.3 | Rẽ trái vào nhánh đường |
| Cần | delivery_lecture.png | 7.3 | Giao tại giảng đường |
| Cần | avoid_obstacles.png | 7.4 | Xe đi vòng vật cản có ngữ cảnh |
| Cần | blocked_road.png | 7.4 | Xe dừng trước rào thi công |
| Cần | mission_log.png | 7.5 | Log thật GIAO HANG THANH CONG 2/2 và MISSION END |
| Nên | ros_diagnostics.png | 8.3 | Danh sách topic, tần số, vận tốc |
| Nên | performance.png | 8.3 | RTF/FPS hoặc biểu đồ thời gian đo |

Để tránh lặp ảnh quá nhiều, có thể dùng lại cùng ảnh cho phần cấu tạo và phần giao diện nếu nội dung phù hợp, hoặc ghép các ảnh theo nhóm. Khi chuẩn bị bảo vệ đồ án, ưu tiên minh chứng: toàn map, cấu tạo xe, LiDAR, A*, DWA, giao cả hai điểm, tránh vật cản, dừng rào và terminal kết thúc.

## B. Bảng từ viết tắt

| Từ | Tên đầy đủ | Ý nghĩa |
|---|---|---|
| ROS | Robot Operating System | Hệ sinh thái phần mềm robot |
| SDF | Simulation Description Format | Định dạng mô tả mô phỏng |
| DDS | Data Distribution Service | Middleware truyền dữ liệu thường dùng trong ROS 2 |
| RMW | ROS Middleware | Lớp trừu tượng middleware |
| QoS | Quality of Service | Chính sách chất lượng truyền dữ liệu |
| DWA | Dynamic Window Approach | Phương pháp lập quỹ đạo cục bộ |
| LiDAR | Light Detection and Ranging | Đo khoảng cách bằng ánh sáng |
| IMU | Inertial Measurement Unit | Cảm biến quán tính |
| GPS | Global Positioning System | Hệ định vị vệ tinh GPS |
| GNSS | Global Navigation Satellite System | Hệ thống định vị vệ tinh toàn cầu |
| FSM | Finite State Machine | Máy trạng thái hữu hạn |
| GUI | Graphical User Interface | Giao diện đồ họa |
| RTF | Real Time Factor | Tỷ số thời gian mô phỏng / thời gian thực |
| FPS | Frames per Second | Số khung hình trên giây |
| SLAM | Simultaneous Localization and Mapping | Định vị và xây dựng bản đồ đồng thời |
| EKF | Extended Kalman Filter | Bộ lọc Kalman mở rộng |
| TF | Transform | Hệ thống biểu diễn biến đổi hệ tọa độ |
| JSON | JavaScript Object Notation | Định dạng trao đổi dữ liệu |

## C. Gợi ý câu hỏi khi bảo vệ

| Câu hỏi | Trọng tâm trả lời |
|---|---|
| Tại sao dùng ROS 2? | Node độc lập, publish/subscribe, bridge, QoS và công cụ kiểm thử |
| Tại sao dùng Gazebo? | Mô phỏng mô hình vật lý, cảm biến và môi trường trước khi có phần cứng |
| Tại sao A* không chạy xuyên cỏ? | Nó tìm trên đồ thị đường đã biết; DWA kiểm tra footprint trong hợp ROADS |
| A* có tự phát hiện xe đẩy không? | Không. LiDAR và bộ tránh cục bộ nhận chướng ngại |
| DWA khác A* thế nào? | A* tìm tuyến toàn chặng, DWA chọn cặp v – δ ngắn hạn |
| Tại sao phải dùng Bézier? | Làm mượt góc tuyến, giảm chuyển hướng đột ngột |
| Xe lấy tọa độ từ GPS không? | Không. Phiên bản hiện dùng odometry hiệu chỉnh gốc |
| Camera và IMU làm gì? | Có kết nối topic, chưa dùng trong thuật toán điều hướng |
| Khi vật cản không nằm trên tuyến thì sao? | Giữ đường nếu hành lang thông thoáng |
| Vì sao không vượt rào? | Rào thể hiện đường đóng, không phải vật đơn lẻ có thể tránh |
| Giao hàng thật hay mô phỏng? | Mô phỏng bằng pose của đạo cụ, robot dừng trước khi giao |
| Vật cản đang chạy hay tĩnh? | Tĩnh trong mỗi world, thay đổi vị trí theo seed khi launch |
| Làm sao chứng minh thuật toán tốt? | Log, ảnh, nhiều seed, tần số điều khiển, số lần giao đúng, không va chạm |
| Tối ưu mượt bằng cách nào? | Vector hóa NumPy, cache tuyến, lọc điểm gần, giới hạn mẫu, thread hoạt ảnh |
| Giới hạn lớn nhất? | Môi trường định trước, chưa tránh động, chưa có SLAM/TF đầy đủ hay thử phần cứng |

---

**Nhóm thực hiện:** Ngô Văn Lập · Nguyễn Minh Huy · Lê Thị Anh Mỹ · Lê Bùi Trung Kiên.
