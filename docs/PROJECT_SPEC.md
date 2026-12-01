# ĐẶC TẢ KỸ THUẬT DỰ ÁN NCKH

## 1. Thông tin chung
- **Tên đề tài:** Nghiên cứu thuật toán hiệu chuẩn và ước lượng góc hướng cho cảm biến quán tính 9 trục kháng nhiễu từ cục bộ trên hệ thống nhúng.
- **Mục tiêu:** Ước lượng góc tư thế (Roll, Pitch, Yaw) theo thời gian thực ở tần số 100 Hz trên vi điều khiển, giữ ổn định góc Yaw khi đi qua nguồn nhiễu từ cục bộ và ngăn nhiễu từ lan truyền làm sai lệch Roll/Pitch.

## 2. Phạm vi & Ràng buộc bắt buộc (Rules cho AI Agent)
- **KHÔNG** lập trình điều khiển xe tự hành AGV, SLAM hay tránh vật cản. Đối tượng kiểm chứng là bàn xoay phi từ tính có vạch chia độ chuẩn (Ground Truth).
- **KHÔNG** dùng thư viện lọc cảm biến đóng gói sẵn (Madgwick, Mahony, DMP tích hợp) làm thuật toán chính. Toàn bộ phép toán ma trận, khớp Ellipsoid và bộ lọc Kalman phải tự cài đặt tường minh.
- Mọi hàm toán học phải gắn chú thích rõ phương trình vật lý và đơn vị đầu vào/đầu ra.

## 3. Quy ước Hệ tọa độ & Đơn vị chuẩn
- **Hệ tọa độ thân máy (Body Frame):** Chuẩn **FRD** (X: hướng mũi cảm biến/vạch 0 độ, Y: bên phải, Z: hướng thẳng xuống).
- **Hệ tọa độ tham chiếu (World Frame):** Chuẩn **NED** (X: Bắc từ trường, Y: Đông, Z: hướng xuống đất).
- **Đơn vị chuẩn bắt buộc:**
  - Từ trường m = [mx, my, mz]^T: microtesla (uT)
  - Vận tốc góc omega = [wx, wy, wz]^T: rad/s
  - Gia tốc a = [ax, ay, az]^T: m/s^2

## 4. Kiến trúc hệ thống (2 Giai đoạn - 4 Khối chức năng)
### Giai đoạn 1: Hiệu chuẩn tĩnh ngoại tuyến (Python trên PC)
- Thu thập đám mây điểm 3D khi xoay cảm biến đủ mọi hướng trong vùng sạch nhiễu.
- Giải bài toán khớp mặt bậc hai Ellipsoid có ràng buộc (m^T * M * m + n^T * m + d = 0).
- Trích xuất vector bù Hard-iron b (3x1) và ma trận bù Soft-iron A^-1 (3x3).

### Giai đoạn 2: Ước lượng thời gian thực (100 Hz, dt = 0.01 s)
1. **Khối 1 - Tiền xử lý & Đồng bộ trục:** Chuyển đổi số đếm thô (LSB) sang đơn vị SI, trừ bias Gyroscope, đảo dấu/hoán đổi trục từ kế khớp về chuẩn FRD.
2. **Khối 2 - Hiệu chuẩn hình học tĩnh:** Tính m_cal = A^-1 * (m_raw - b).
3. **Khối 3 - Giám sát & Từ chối nhiễu động:** Kiểm tra độ lệch biên độ e_B, độ lệch góc nghiêng từ e_delta, và khoảng cách Mahalanobis d_M^2 để điều chỉnh thích nghi ma trận hiệp phương sai R_eff (suy giảm mũ mượt khi thoát vùng nhiễu).
4. **Khối 4 - Hợp nhất trạng thái tách nhánh (Decoupled ESKF/EKF):** Tích phân Quaternion bằng Gyro, hiệu chỉnh Roll/Pitch bằng Gia tốc kế, hiệu chỉnh độc lập Yaw bằng Từ kế.

## 5. Lộ trình thực hiện
- **Bước 1 (`python_sim/`):** Viết bộ sinh dữ liệu giả lập (mặt cầu chuẩn -> méo Ellipsoid + nhiễu xung cục bộ) -> Kiểm chứng thuật toán Ellipsoid Fitting và ESKF/EKF, xuất chỉ số RMSE.
- **Bước 2 (`firmware/`):** Chuyển thuật toán sang C/C++ chạy trên vi điều khiển, xuất dữ liệu qua UART để vẽ đồ thị đối chứng trên bàn xoay thực tế.
