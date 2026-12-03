# LỘ TRÌNH TỰ HỌC THUẬT TOÁN CHO DỰ ÁN NCKH (TỪ CON SỐ 0)

Tài liệu này được thiết kế dành cho thành viên mới bắt đầu tìm hiểu về **hiệu chuẩn từ kế 3 trục (Ellipsoid Fitting)** và **bộ lọc ước lượng góc tư thế kháng nhiễu từ cục bộ (Decoupled ESKF)** cho cảm biến IMU 9 trục MEMS theo đặc tả tại `docs/PROJECT_SPEC.md` và `docs/DE_CUONG_CHI_TIET.md`.

> **Nguyên tắc học hiệu quả:** Học theo chiều dọc — *cần kiến thức toán nào thì học đúng phần đó và chạy thử ngay trên mã nguồn `python_sim/`*, tránh đọc giáo trình dày cộp từ trang 1 gây quá tải.

---

## Giai đoạn 1: Vật lý cảm biến IMU 9 trục & Hình học 3D (3–5 ngày)

**Mục tiêu:** Hiểu cảm biến thực chất đo đại lượng vật lý nào và cách máy tính biểu diễn hướng xoay trong không gian 3D theo chuẩn FRD/NED.

### Nội dung cần nắm
- [ ] **Con quay hồi chuyển (Gyroscope – $\text{rad/s}$):** Đo vận tốc góc quay quanh 3 trục $X, Y, Z$; tích phân theo thời gian ra góc nhưng bị trôi (*drift*) do thiên vị (*bias*).
- [ ] **Gia tốc kế (Accelerometer – $\text{m/s}^2$):** Khi đứng yên đo phản lực trọng trường $[0, 0, -g]^T$ trong hệ FRD; tính được Roll và Pitch, nhưng không quan sát được góc Yaw.
- [ ] **Từ kế (Magnetometer – $\mu\text{T}$):** Đo vector từ trường Trái Đất (có góc nghiêng từ $\delta_0$ so với phương ngang); cung cấp tham chiếu tuyệt đối cho góc Yaw nhưng dễ nhiễu bởi vật liệu sắt từ.
- [ ] **Hệ tọa độ chuẩn dự án:**
  - Body Frame `{B}` (**FRD**): X hướng mũi cảm biến, Y bên phải, Z hướng xuống.
  - World Frame `{N}` (**NED**): X hướng Bắc từ trường, Y hướng Đông, Z hướng xuống đất.
- [ ] **Ba cách biểu diễn hướng xoay 3D:**
  - Góc **Euler** ($Z\text{-}Y\text{-}X$: Yaw $\psi$, Pitch $\theta$, Roll $\phi$) — trực quan nhưng bị khóa khớp (*Gimbal Lock*) tại $\theta = \pm 90^\circ$.
  - **Ma trận quay** $\mathbf{R}_B^N \in SO(3)$ — biến đổi tọa độ vector giữa `{B}` và `{N}`.
  - **Quaternion đơn vị** $\mathbf{q} = [q_w, q_x, q_y, q_z]^T$ — gọn nhẹ, không bị Gimbal Lock, dễ tích phân và chuẩn hóa.

### Thực hành gắn với mã nguồn
- [ ] Đọc các phương trình vật lý và chú thích trong `python_sim/math_utils.py` và `python_sim/data_generator.py`.
- [ ] Tự kiểm tra hiểu bài: Giải thích được bằng lời tại sao trong `python_sim/tests/test_calibration.py` (`test_turntable_frd_ned_convention`), khi cảm biến đặt phẳng trên bàn thì gia tốc kế trả về `[0, 0, -9.80665]`.

---

## Giai đoạn 2: Hiệu chuẩn tĩnh Từ kế — Ellipsoid Fitting (4–6 ngày)

**Mục tiêu:** Hiểu bản chất hình học của méo Hard-iron / Soft-iron và công thức hiệu chuẩn $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$.

### Nội dung cần nắm
- [ ] **Trực quan hình học 2D $\to$ 3D:**
  - Từ kế lý tưởng xoay mọi hướng tạo thành **mặt cầu** tâm gốc $(0,0,0)$, bán kính $B_0$.
  - **Hard-iron ($\mathbf{b}$):** Từ trường cố định gắn trên thân thiết bị làm **dịch tâm** mặt cầu.
  - **Soft-iron ($\mathbf{A}$):** Vật liệu sắt từ xung quanh làm **biến dạng** mặt cầu thành mặt **Ellipsoid**.
- [ ] **3 khái niệm Đại số tuyến tính cần ôn vừa đủ:**
  - Phép chuyển vị ($\mathbf{A}^T$) và nghịch đảo ma trận ($\mathbf{A}^{-1}$).
  - Bình phương tối thiểu (*Least Squares*) khớp phương trình mặt bậc hai $\mathbf{m}^T \mathbf{M} \mathbf{m} + \mathbf{n}^T \mathbf{m} + d = 0$.
  - Trị riêng và vector riêng (*Eigenvalues / Eigenvectors*) để tính căn bậc hai ma trận đối xứng xác định dương $\mathbf{M}^{1/2} = \mathbf{V}\boldsymbol{\Lambda}^{1/2}\mathbf{V}^T$.

### Thực hành gắn với mã nguồn
- [ ] Chạy `python python_sim/run_calibration_demo.py` và quan sát biểu đồ `python_sim/outputs/calibration_verification.png` (đám mây đỏ Ellipsoid được đưa về mặt cầu xanh bán kính $B_0$).
- [ ] Thử thay đổi tham số `hard_iron_b_uT` và `soft_iron_A` trong `python_sim/data_generator.py` (`SensorNoiseConfig`) rồi kiểm tra lại sai số khôi phục.
- [ ] Đọc từng bước tính toán trong `fit_ellipsoid_constrained()` ở `python_sim/ellipsoid_calibration.py`.

---

## Giai đoạn 3: Từ Bộ lọc đơn giản đến Bộ lọc Kalman (EKF / ESKF) (1–2 tuần)

**Mục tiêu:** Hiểu cơ chế hợp nhất cảm biến theo từng nấc thang từ dễ đến khó mà không bị quá tải công thức ma trận.

### Nấc 1 — Bộ lọc bù (Complementary Filter) 1 chiều (1 ngày)
- [ ] Hiểu công thức trực quan: $\hat{\theta}_k = 0.98(\hat{\theta}_{k-1} + \omega_k \Delta t) + 0.02\,\theta_{\text{accel},k}$.
- [ ] Hiểu triết lý cốt lõi: *tin Gyroscope trong ngắn hạn (nhanh, mượt) và tin Accelerometer/Magnetometer trong dài hạn (không bị trôi)*.

### Nấc 2 — Bộ lọc Kalman tuyến tính 1D (3–4 ngày)
- [ ] Nắm vững vòng lặp 2 pha: **Dự đoán (Predict)** và **Cập nhật (Update)**.
- [ ] Hiểu rõ ý nghĩa vật lý của 4 ma trận cốt lõi:
  - $\mathbf{P}$: Hiệp phương sai trạng thái (mức độ không chắc chắn hiện tại của ước lượng).
  - $\mathbf{Q}$: Hiệp phương sai nhiễu quá trình (độ nhiễu của Gyroscope và độ trôi bias).
  - $\mathbf{R}$: Hiệp phương sai nhiễu đo (độ nhiễu của gia tốc kế / từ kế — **$\mathbf{R}$ càng lớn thì bộ lọc càng ít tin phép đo đó**).
  - $\mathbf{K}$: Độ lợi Kalman (*Kalman Gain*) — tự động cân bằng niềm tin giữa dự đoán và phép đo.

### Nấc 3 — EKF và ESKF (Error-State Kalman Filter) (4–5 ngày)
- [ ] Hiểu tại sao hệ quay 3D là phi tuyến (chứa $\sin, \cos$, phép nhân Quaternion) và vai trò của **ma trận Jacobian** ($\mathbf{F}, \mathbf{H}$).
- [ ] Hiểu ưu điểm của **ESKF** so với EKF truyền thống:
  - Trạng thái danh định 7 chiều: $\mathbf{x} = [\mathbf{q}^T, \mathbf{b}_g^T]^T$.
  - Trạng thái sai số 6 chiều: $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^T, \delta\mathbf{b}_g^T]^T$ (chỉ ước lượng sai số góc nhỏ $\delta\boldsymbol{\theta} \in \mathbb{R}^3$, tránh suy biến chuẩn hóa Quaternion).
  - Nắm rõ chu trình **Predict $\to$ Update $\to$ Inject (nạp sai số vào $\mathbf{q}, \mathbf{b}_g$) $\to$ Reset ($\delta\mathbf{x} \leftarrow \mathbf{0}$)**.

---

## Giai đoạn 4: Kháng nhiễu từ cục bộ & Bộ lọc tách nhánh (5–7 ngày)

**Mục tiêu:** Làm chủ 2 đóng góp kỹ thuật quan trọng nhất của đề tài để giải thích rõ ràng khi báo cáo và bảo vệ NCKH.

### Khối 3 — Giám sát và từ chối nhiễu từ động
- [ ] **Độ lệch biên độ $e_B = \big|\,\|\mathbf{m}_{\text{cal}}\|_2 - B_0\,\big|$:** Phát hiện khi cường độ từ trường bị tăng/giảm bất thường do nam châm hoặc vật sắt từ.
- [ ] **Độ lệch góc nghiêng từ $e_\delta = |\hat{\delta} - \delta_0|$:** Phát hiện khi phương từ trường bị xoay lệch dù biên độ tình cờ vẫn xấp xỉ $B_0$.
- [ ] **Khoảng cách Mahalanobis $d_M^2 = \mathbf{r}_m^T \mathbf{S}_m^{-1} \mathbf{r}_m$:** Đánh giá mức độ bất thường thống kê (tương tự *z-score* nhiều chiều) giữa phép đo từ kế và dự đoán của bộ lọc.
- [ ] **Điều chỉnh thích nghi $\mathbf{R}_{\text{eff},k} = \alpha_k \mathbf{R}_{m,0}$ theo suy giảm mũ mượt:**
  - Khi phát hiện nhiễu: tăng nhanh $\alpha_k$ để giảm trọng số tin cậy của từ kế về gần $0$ (duy trì Yaw bằng Gyroscope).
  - Khi thoát vùng nhiễu: giảm $\alpha_k$ êm theo $e^{-\Delta t / \tau}$ để góc Yaw hội tụ mượt, không bị nhảy bậc đột ngột.

### Khối 4 — Cập nhật tách nhánh (Decoupled Update)
- [ ] Hiểu hiện tượng **lan truyền chéo (*cross-coupling*)** ở các bộ lọc thông thường (Madgwick, Mahony, EKF gộp): nhiễu từ làm lệch cả Roll và Pitch.
- [ ] Hiểu cách **Decoupled ESKF** cô lập hoàn toàn:
  - Nhánh gia tốc kế: chỉ hiệu chỉnh Roll và Pitch.
  - Nhánh từ kế: triệt tiêu thành phần xoay quanh $X_N, Y_N$ ($\delta\boldsymbol{\theta}_m^{(N)} = [0, 0, \delta\theta_{z,m}^{(N)}]^T$), chỉ cho phép hiệu chỉnh góc Yaw quanh trục $Z_N$.

---

## Giai đoạn 5: Chuyển thuật toán từ Python sang Vi điều khiển C/C++ (1–2 tuần)

**Mục tiêu:** Triển khai toàn bộ Khối 1–4 chạy thời gian thực ở $100\text{ Hz}$ ($\Delta t = 0.01\text{ s}$) trên vi điều khiển và đo đạc trên bàn xoay phi từ tính.

- [ ] Nắm giao tiếp I2C/SPI đọc dữ liệu thô (LSB) từ cảm biến IMU 9 trục (không bật DMP).
- [ ] Thực hiện quy đổi sang đơn vị SI ($\text{rad/s}, \text{m/s}^2, \mu\text{T}$) và ánh xạ/đảo dấu trục về chuẩn FRD (Khối 1).
- [ ] Tự cài đặt các phép toán ma trận nhỏ ($3\times 3$, $6\times 6$) bằng C/C++ dùng số thực `float`.
- [ ] Thiết lập vòng lặp định thời cứng $100\text{ Hz}$ (Timer Interrupt), đo thời gian thực thi $T_{\text{exec}} < 5\text{ ms}$ và xuất log qua UART về PC đối chứng với 4 kịch bản trên bàn xoay.

---

## Tài liệu học nền tảng khuyến nghị (Miễn phí & Dễ tiếp cận)

1. **Đại số tuyến tính & Quaternion trực quan:**
   - Kênh YouTube *3Blue1Brown*: chuỗi video *Essence of Linear Algebra* và *Visualizing Quaternions*.
2. **Kalman Filter từ số 0 (trực quan + Python):**
   - Website *kalmanfilter.net* (giải thích trực giác 1D $\to$ nhiều chiều).
   - Sách điện tử mã nguồn mở *Kalman and Bayesian Filters in Python* (Roger Labbe).
3. **Tài liệu chuẩn cho ESKF trên Quaternion:**
   - Joan Solà, *Quaternion kinematics for the error-state Kalman filter* (`arXiv:1711.02508`) — tập trung đọc Chương 1–5.
4. **Giáo trình tham khảo chuyên sâu (tra cứu khi cần):**
   - Dan Simon, *Optimal State Estimation* (2006).
   - Paul D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems* (2013).
