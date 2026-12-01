# ĐỀ CƯƠNG NGHIÊN CỨU KHOA HỌC CHI TIẾT

---

## 1. Tên đề tài

**Nghiên cứu thuật toán hiệu chuẩn và ước lượng góc hướng cho cảm biến quán tính 9 trục kháng nhiễu từ cục bộ trên hệ thống nhúng.**

---

## 2. Tính cấp thiết của đề tài

Trong các hệ thống đo lường định hướng và dẫn đường quán tính (AHRS – *Attitude and Heading Reference System*), cảm biến quán tính 9 trục công nghệ MEMS (gồm gia tốc kế 3 trục, con quay hồi chuyển 3 trục và từ kế 3 trục) ngày càng được ứng dụng rộng rãi nhờ chi phí thấp, kích thước nhỏ gọn và tiêu thụ năng lượng ít. Tuy nhiên, khi triển khai các cảm biến MEMS giá rẻ trong môi trường trong nhà hoặc môi trường công nghiệp, bài toán ước lượng góc tư thế — đặc biệt là góc hướng (Yaw) — đối mặt với nhiều thách thức nghiêm trọng:

1. **Hạn chế vật lý của từng cảm biến thành phần:**
   - **Con quay hồi chuyển (Gyroscope):** Có độ nhạy cao với chuyển động quay nhanh, nhưng tồn tại sai số thiên vị (bias) biến thiên theo nhiệt độ và nhiễu trắng. Quá trình tích phân vận tốc góc để tìm góc hướng dẫn đến hiện tượng trôi góc (drift) tích lũy không giới hạn theo thời gian.
   - **Gia tốc kế (Accelerometer):** Cung cấp tham chiếu phương thẳng đứng thông qua vector trọng trường $\mathbf{g}$, giúp hiệu chỉnh ổn định hai góc nghiêng Roll và Pitch, nhưng hoàn toàn không quan sát được góc quay quanh trục trọng trường (góc Yaw).
   - **Từ kế (Magnetometer):** Đo vector từ trường Trái Đất để cung cấp tham chiếu tuyệt đối cho góc Yaw. Tuy nhiên, tín hiệu từ kế MEMS rất dễ bị biến dạng bởi sai số lắp đặt cố định (nhiễu sắt cứng – *Hard-iron* và nhiễu sắt mềm – *Soft-iron*) và đặc biệt nhạy cảm với **nhiễu từ cục bộ** phát sinh từ kết cấu sắt thép, động cơ điện, nguồn xung, dây dẫn mang dòng lớn hoặc các vật liệu từ tính di chuyển gần cảm biến.

2. **Nhược điểm của các bộ lọc hợp nhất cảm biến thông thường:**
   - Các bộ lọc phổ biến như bộ lọc bù Madgwick, Mahony hay bộ lọc Kalman mở rộng chuẩn (Coupled EKF) thường sử dụng mô hình hợp nhất toàn phần với tham số độ lợi hoặc ma trận hiệp phương sai nhiễu đo cố định.
   - Khi đi qua hoặc dừng trong vùng có nhiễu từ cục bộ kéo dài, vector từ trường đo được bị lệch mạnh cả về biên độ lẫn phương (góc nghiêng từ). Các bộ lọc này không có cơ chế phát hiện và cô lập nhiễu từ động, khiến góc Yaw bị kéo lệch nghiêm trọng.
   - Nghiêm trọng hơn, do không tách rời kênh quan sát giữa gia tốc kế và từ kế trong bước cập nhật trạng thái (Quaternion), sai số từ trường không chỉ làm sai lệch góc Yaw mà còn **lan truyền chéo (cross-coupling)** sang làm méo góc Roll và Pitch. Ngoài ra, khi cảm biến thoát khỏi vùng nhiễu, các bộ lọc không có cơ chế phục hồi mềm thường gây ra bước nhảy đột ngột (discontinuity) trong tín hiệu góc hướng đầu ra.

Do đó, việc nghiên cứu một quy trình kết hợp giữa **hiệu chuẩn hình học tĩnh ngoại tuyến** và **thuật toán ước lượng góc tư thế thích nghi tách nhánh thời gian thực** có khả năng triển khai trực tiếp trên vi điều khiển là hết sức cần thiết, mang lại ý nghĩa cả về mặt học thuật lẫn giá trị ứng dụng thực tiễn.

---

## 3. Mục tiêu nghiên cứu

### 3.1. Mục tiêu tổng quát
Nghiên cứu, xây dựng mô hình toán học và cài đặt tường minh hệ thống thuật toán hiệu chuẩn từ kế 3 trục kết hợp bộ lọc ước lượng góc tư thế (Roll, Pitch, Yaw) thời gian thực có khả năng kháng nhiễu từ cục bộ cho cảm biến IMU 9 trục MEMS trên hệ thống nhúng; đảm bảo góc Yaw ổn định khi đi qua vùng nhiễu từ và ngăn chặn hoàn toàn hiện tượng nhiễu từ lan truyền làm sai lệch góc Roll/Pitch.

### 3.2. Mục tiêu cụ thể
1. Xây dựng chương trình hiệu chuẩn tĩnh ngoại tuyến (bằng Python) để bù sai số Hard-iron và Soft-iron của từ kế thông qua bài toán khớp mặt bậc hai Ellipsoid có ràng buộc.
2. Thiết kế khối giám sát và từ chối nhiễu từ động đa tiêu chí kết hợp cơ chế điều chỉnh thích nghi ma trận hiệp phương sai nhiễu đo $\mathbf{R}_{\text{eff}}$ theo quy luật suy giảm mũ mượt khi thoát khỏi vùng nhiễu.
3. Xây dựng và tự cài đặt tường minh bộ lọc Kalman mở rộng trạng thái sai số tách nhánh (Decoupled ESKF/EKF), tách biệt hoàn toàn cập nhật Roll/Pitch từ gia tốc kế và cập nhật Yaw từ từ kế.
4. Kiểm chứng toàn diện thuật toán qua hai giai đoạn: mô phỏng số trên Python và triển khai mã nguồn C/C++ chạy thời gian thực trên vi điều khiển, đối chứng trực tiếp trên bàn xoay phi từ tính có vạch chia độ chuẩn.

### 3.3. Chỉ tiêu định lượng dự kiến
Các chỉ tiêu kỹ thuật mục tiêu được thiết lập phù hợp với năng lực phần cứng cảm biến IMU 9 trục MEMS phổ thông và vi điều khiển nhúng:

| STT | Chỉ tiêu đánh giá | Ngưỡng mục tiêu dự kiến | Ghi chú |
| :---: | :--- | :---: | :--- |
| 1 | Tần số cập nhật thời gian thực trên MCU | $f_s = 100\text{ Hz}$ ($\Delta t = 0.01\text{ s}$) | Đảm bảo thời gian tính toán mỗi chu kỳ $< 10\text{ ms}$ |
| 2 | Sai số hình cầu sau hiệu chuẩn tĩnh từ kế | Độ lệch chuẩn biên độ $< 2\%$ so với $B_0$ | Đánh giá trên đám mây điểm 3D sạch nhiễu |
| 3 | Sai số RMSE góc Yaw (môi trường sạch nhiễu) | $< 1.5^\circ$ | Đối chứng theo vạch chia độ $0^\circ\text{--}360^\circ$ |
| 4 | Sai số RMSE góc Yaw (có nhiễu từ cục bộ) | $< 2.5^\circ$ | Trong kịch bản nhiễu từ cục bộ thoáng qua/cục bộ |
| 5 | Độ lệch góc Roll/Pitch khi có nhiễu từ | $< 0.5^\circ$ | Chứng minh hiệu quả tách nhánh chống lan truyền |

---

## 4. Đối tượng và Phạm vi nghiên cứu

### 4.1. Đối tượng nghiên cứu
- **Thuật toán:** Phương pháp hiệu chuẩn từ kế 3 trục (Ellipsoid Fitting) và thuật toán hợp nhất cảm biến quán tính 9 trục kháng nhiễu từ cục bộ (Decoupled ESKF/EKF kết hợp giám sát nhiễu thích nghi).
- **Đối tượng kiểm chứng thực nghiệm:** Bàn xoay phi từ tính (vật liệu nhựa/nhôm không nhiễm từ) có vạch chia độ chuẩn đóng vai trò giá trị tham chiếu gốc (*Ground Truth*), gắn cảm biến IMU 9 trục MEMS kết nối với vi điều khiển và truyền dữ liệu đo về máy tính qua giao tiếp UART.

### 4.2. Phạm vi và các ràng buộc bắt buộc
- **KHÔNG** mở rộng sang các bài toán điều khiển chuyển động xe tự hành (AGV), định vị đồng thời và lập bản đồ (SLAM), lập kế hoạch quỹ đạo hay tránh vật cản.
- **KHÔNG** sử dụng các thư viện lọc cảm biến đóng gói sẵn (như Madgwick, Mahony hoặc bộ xử lý chuyển động tích hợp DMP trên chip cảm biến) làm thuật toán chính. Toàn bộ phép toán đại số ma trận, giải bài toán khớp Ellipsoid và bộ lọc ESKF/EKF phải được tự cài đặt tường minh.
- Mọi hàm toán học trong mã nguồn (Python và C/C++) đều phải tuân thủ thống nhất quy ước hệ trục, đơn vị vật lý và gắn chú thích rõ phương trình vật lý cũng như đơn vị đầu vào/đầu ra.
- Phạm vi động lực học tập trung vào chuyển động quay trên bàn xoay chuẩn và các kịch bản kiểm chứng nhiễu từ trong phòng thí nghiệm (không xét gia tốc tuyến tính kéo dài cường độ cao).

---

## 5. Nội dung và Phương pháp nghiên cứu

### 5.1. Quy ước hệ tọa độ và đơn vị vật lý chuẩn

Toàn bộ mô hình toán học và mã nguồn triển khai tuân thủ chặt chẽ các quy ước sau:

- **Hệ tọa độ thân máy (Body Frame, $\{B\}$):** Chuẩn **FRD** (*Forward – Right – Down*)
  - Trục $X_B$: hướng mũi cảm biến (trùng với vạch $0^\circ$ trên bàn xoay).
  - Trục $Y_B$: hướng sang bên phải.
  - Trục $Z_B$: hướng thẳng xuống dưới theo quy tắc bàn tay phải.
- **Hệ tọa độ tham chiếu (World/Navigation Frame, $\{N\}$):** Chuẩn **NED** (*North – East – Down*)
  - Trục $X_N$: hướng Bắc từ trường.
  - Trục $Y_N$: hướng Đông.
  - Trục $Z_N$: hướng thẳng xuống tâm Trái Đất (cùng phương vector trọng trường $\mathbf{g}_N = [0, 0, g]^T$).
- **Biểu diễn định hướng:** Sử dụng Quaternion đơn vị $\mathbf{q} = [q_w, q_x, q_y, q_z]^T$ ($\|\mathbf{q}\|_2 = 1$) biểu diễn phép quay từ hệ $\{B\}$ sang hệ $\{N\}$, tương ứng với ma trận quay trực giao $\mathbf{R}_B^N(\mathbf{q}) \in SO(3)$ và chuỗi góc Euler $Z\text{-}Y\text{-}X$ gồm Yaw ($\psi$), Pitch ($\theta$), Roll ($\phi$).
- **Đơn vị vật lý chuẩn bắt buộc:**
  - Vector từ trường $\mathbf{m} = [m_x, m_y, m_z]^T$: microtesla ($\mu\text{T}$).
  - Vector vận tốc góc $\boldsymbol{\omega} = [\omega_x, \omega_y, \omega_z]^T$: $\text{rad/s}$.
  - Vector gia tốc $\mathbf{a} = [a_x, a_y, a_z]^T$: $\text{m/s}^2$.

### 5.2. Kiến trúc hệ thống và Mô hình toán học (2 Giai đoạn – 4 Khối chức năng)

Hệ thống được thiết kế gồm **2 giai đoạn** xử lý: Giai đoạn 1 thực hiện hiệu chuẩn tĩnh ngoại tuyến trên PC (Python) để trích xuất bộ tham số hiệu chuẩn; Giai đoạn 2 thực hiện ước lượng góc tư thế thời gian thực ở tần số $100\text{ Hz}$ ($\Delta t = 0.01\text{ s}$) thông qua **4 khối chức năng** nối tiếp.

#### Khối 1: Tiền xử lý & Đồng bộ trục
Dữ liệu thô dạng số nguyên (LSB) từ các thanh ghi cảm biến được quy đổi sang đơn vị chuẩn SI, loại bỏ sai số thiên vị tĩnh ban đầu của con quay hồi chuyển và đồng bộ hóa hệ trục cảm biến (đặc biệt là từ kế tích hợp thường có hướng trục khác với gia tốc kế/con quay hồi chuyển) về chuẩn **FRD**:

$$\boldsymbol{\omega}_{\text{FRD}} = \mathbf{P}_g \, (s_g \boldsymbol{\omega}_{\text{LSB}}) - \mathbf{b}_{g,0}, \qquad \mathbf{a}_{\text{FRD}} = \mathbf{P}_a \, (s_a \mathbf{a}_{\text{LSB}}), \qquad \mathbf{m}_{\text{raw}} = \mathbf{P}_m \, (s_m \mathbf{m}_{\text{LSB}})$$

trong đó $s_g, s_a, s_m$ là hệ số quy đổi độ nhạy sang $\text{rad/s}$, $\text{m/s}^2$, $\mu\text{T}$; $\mathbf{P}_g, \mathbf{P}_a, \mathbf{P}_m \in \mathbb{R}^{3\times 3}$ là các ma trận hoán đổi/đảo dấu trục (ma trận trực giao có phần tử thuộc $\{-1, 0, 1\}$); $\mathbf{b}_{g,0}$ là bias tĩnh khởi tạo của con quay hồi chuyển ước lượng khi cảm biến đứng yên.

#### Khối 2: Hiệu chuẩn hình học tĩnh (Khớp mặt bậc hai Ellipsoid có ràng buộc)
- **Giai đoạn 1 (Ngoại tuyến trên PC):** Trong môi trường sạch nhiễu, khi xoay cảm biến đủ mọi hướng trong không gian 3D, vector từ trường lý tưởng $\mathbf{m}_{\text{true}}$ nằm trên mặt cầu tâm gốc bán kính $B_0$ ($\|\mathbf{m}_{\text{true}}\|_2 = B_0$). Do ảnh hưởng của méo Soft-iron (ma trận biến dạng $\mathbf{A} \in \mathbb{R}^{3\times 3}$) và lệch tâm Hard-iron (vector $\mathbf{b} \in \mathbb{R}^{3\times 1}$), đám mây điểm đo được $\mathbf{m}_{\text{raw}}$ bị biến dạng thành một mặt Ellipsoid:

$$\mathbf{m}_{\text{raw}} = \mathbf{A}\,\mathbf{m}_{\text{true}} + \mathbf{b} + \boldsymbol{\eta}_m$$

  Phương trình tổng quát của mặt bậc hai Ellipsoid có dạng:

$$\mathbf{m}^T \mathbf{M} \mathbf{m} + \mathbf{n}^T \mathbf{m} + d = 0$$

  với $\mathbf{M} \in \mathbb{R}^{3\times 3}$ là ma trận đối xứng xác định dương, $\mathbf{n} \in \mathbb{R}^{3\times 1}$ và $d \in \mathbb{R}$. Giải bài toán bình phương tối thiểu có ràng buộc (ràng buộc đại số đảm bảo nghiệm thuộc họ mặt Ellipsoid xác định dương thông qua bài toán trị riêng tổng quát), ta trích xuất trực tiếp tham số hiệu chuẩn:

$$\mathbf{b} = -\frac{1}{2}\mathbf{M}^{-1}\mathbf{n}, \qquad \mathbf{A}^{-1} = \frac{B_0}{\sqrt{\mathbf{b}^T \mathbf{M} \mathbf{b} - d}}\,\mathbf{M}^{1/2}$$

  trong đó $\mathbf{M}^{1/2} = \mathbf{V}\boldsymbol{\Lambda}^{1/2}\mathbf{V}^T$ là căn bậc hai đối xứng xác định dương của $\mathbf{M}$ tính qua phân rã trị riêng $\mathbf{M} = \mathbf{V}\boldsymbol{\Lambda}\mathbf{V}^T$.

- **Giai đoạn 2 (Thời gian thực):** Tại mỗi chu kỳ $100\text{ Hz}$, vector từ trường sau hiệu chuẩn tĩnh được tính tường minh bằng biểu thức:

$$\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$$

#### Khối 3: Giám sát & Từ chối nhiễu từ động thích nghi
Để phát hiện kịp thời cả nhiễu từ làm thay đổi cường độ lẫn nhiễu từ làm xoay phương từ trường (kể cả trường hợp biên độ không đổi nhiều), hệ thống tính đồng thời **3 chỉ số giám sát nhiễu** tại bước thời gian $k$:

1. **Độ lệch biên độ từ trường ($e_B$):**
   $$e_B = \big|\,\|\mathbf{m}_{\text{cal}}\|_2 - B_0\,\big|$$
2. **Độ lệch góc nghiêng từ ($e_\delta$):** Góc nghiêng từ ước lượng $\hat{\delta}$ là góc hợp bởi vector từ trường $\mathbf{m}_{\text{cal}}$ và mặt phẳng nằm ngang (xác định qua vector đơn vị phương thẳng đứng hướng xuống $\hat{\mathbf{u}}_d = \mathbf{R}_N^B(\hat{\mathbf{q}})[0, 0, 1]^T$ trong hệ FRD):
   $$\hat{\delta} = \arcsin\!\left(\frac{\mathbf{m}_{\text{cal}}^T \hat{\mathbf{u}}_d}{\|\mathbf{m}_{\text{cal}}\|_2}\right), \qquad e_\delta = |\hat{\delta} - \delta_0|$$
   với $\delta_0$ là góc nghiêng từ chuẩn tại địa điểm đo.
3. **Khoảng cách Mahalanobis bình phương ($d_M^2$):** Đánh giá độ nhất quán thống kê giữa phép đo từ trường và giá trị dự đoán từ trạng thái hiện tại của bộ lọc:
   $$d_M^2 = \mathbf{r}_m^T \mathbf{S}_m^{-1} \mathbf{r}_m, \qquad \mathbf{S}_m = \mathbf{H}_m \mathbf{P}_{k|k-1} \mathbf{H}_m^T + \mathbf{R}_{m,0}$$
   trong đó $\mathbf{r}_m$ là vector phần dư đo (innovation), $\mathbf{H}_m$ là ma trận Jacobian quan sát từ kế, $\mathbf{P}_{k|k-1}$ là ma trận hiệp phương sai trạng thái dự đoán, và $\mathbf{R}_{m,0}$ là ma trận hiệp phương sai nhiễu đo danh định trong môi trường sạch nhiễu.

Từ bộ ba chỉ số $(e_B, e_\delta, d_M^2)$, hệ số khuếch đại nhiễu tức thời $\lambda_k \ge 1$ được xác định theo hàm ngưỡng mềm/mũ:

$$\lambda_k = \exp\!\left(c_B \max(0, e_B - \gamma_B) + c_\delta \max(0, e_\delta - \gamma_\delta) + c_M \max(0, d_M^2 - \gamma_M)\right)$$

với $\gamma_B, \gamma_\delta, \gamma_M$ là các ngưỡng phát hiện nhiễu và $c_B, c_\delta, c_M > 0$ là hệ số trọng số. Để vừa cô lập nhiễu ngay lập tức khi bước vào vùng nhiễu, vừa tránh bước nhảy góc Yaw khi rời khỏi vùng nhiễu, hệ số thích nghi $\alpha_k$ được cập nhật theo **quy luật suy giảm mũ mượt** với hằng số thời gian phục hồi $\tau > 0$:

$$\alpha_k = \max\!\Big(\lambda_k,\; 1 + (\alpha_{k-1} - 1)\,e^{-\Delta t / \tau}\Big), \qquad \mathbf{R}_{\text{eff}, k} = \alpha_k\,\mathbf{R}_{m,0}$$

Khi $\alpha_k$ vượt ngưỡng giới hạn trên $\alpha_{\max}$, bước cập nhật từ kế được tạm ngắt hoàn toàn (trọng số tin cậy về $0$), hệ thống duy trì ước lượng Yaw thuần túy bằng tích phân con quay hồi chuyển cho đến khi cảm biến rời vùng nhiễu.

#### Khối 4: Bộ lọc trạng thái sai số tách nhánh (Decoupled ESKF/EKF)
Hệ thống sử dụng cấu trúc **Error-State Kalman Filter (ESKF)** để tránh suy biến chuẩn hóa Quaternion và tuyến tính hóa chính xác quanh sai số góc nhỏ:

- **Trạng thái danh định (Nominal State):** $\mathbf{x} = \begin{bmatrix} \mathbf{q}^T & \mathbf{b}_g^T \end{bmatrix}^T \in \mathbb{R}^7$.
- **Trạng thái sai số (Error State):** $\delta\mathbf{x} = \begin{bmatrix} \delta\boldsymbol{\theta}^T & \delta\mathbf{b}_g^T \end{bmatrix}^T \in \mathbb{R}^6$, trong đó $\delta\boldsymbol{\theta} \in \mathbb{R}^3$ là vector sai số quay nhỏ và $\delta\mathbf{b}_g \in \mathbb{R}^3$ là sai số ước lượng bias con quay hồi chuyển.

1. **Bước dự đoán (Prediction – $100\text{ Hz}$):** Tích phân động học Quaternion bằng vận tốc góc đã bù bias $\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_{\text{FRD}} - \mathbf{b}_g$:
   $$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix} 0 \\ \hat{\boldsymbol{\omega}} \end{bmatrix}, \qquad \dot{\mathbf{b}}_g = \mathbf{0}$$
   Lan truyền ma trận hiệp phương sai trạng thái sai số $\mathbf{P} \in \mathbb{R}^{6\times 6}$:
   $$\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^T + \mathbf{Q}_k$$
   trong đó $\mathbf{F}_k$ là ma trận chuyển trạng thái rời rạc hóa tại $\Delta t = 0.01\text{ s}$ và $\mathbf{Q}_k$ là ma trận hiệp phương sai nhiễu quá trình (gồm nhiễu trắng Gyro và bước ngẫu nhiên của bias Gyro).

2. **Bước hiệu chỉnh tách nhánh (Decoupled Update):**
   - **Nhánh 1 – Hiệu chỉnh Roll và Pitch bằng Gia tốc kế:** Khi cảm biến không chịu gia tốc tuyến tính lớn ($\big|\,\|\mathbf{a}_{\text{FRD}}\|_2 - g\,\big| < \epsilon_a$), gia tốc kế đo vector phản lực trọng trường $\hat{\mathbf{a}}_B = -\mathbf{R}_N^B(\mathbf{q})\mathbf{g}_N$ (với $\mathbf{g}_N = [0, 0, g]^T$). Phép cập nhật Kalman được thực hiện để hiệu chỉnh sai số nghiêng theo phương Roll và Pitch cùng thành phần bias tương ứng.
   - **Nhánh 2 – Hiệu chỉnh độc lập góc Yaw bằng Từ kế:** Vector từ trường đã hiệu chuẩn $\mathbf{m}_{\text{cal}}$ được chiếu lên mặt phẳng nằm ngang của hệ $\{N\}$ bằng ước lượng Roll/Pitch hiện tại (hoặc tách phần dư chỉ lấy thành phần phương vị ngang $r_\psi$), sử dụng ma trận hiệp phương sai thích nghi $\mathbf{R}_{\text{eff}, k}$ từ Khối 3:
     $$\mathbf{K}_m = \mathbf{P}_{k|k-1}\mathbf{H}_m^T\big(\mathbf{H}_m\mathbf{P}_{k|k-1}\mathbf{H}_m^T + \mathbf{R}_{\text{eff}, k}\big)^{-1}$$
     Trong quá trình nạp sai số quay $\delta\boldsymbol{\theta}_m$ từ nhánh từ kế, các thành phần tác động lên góc nghiêng Roll và Pitch trong hệ tham chiếu $\{N\}$ được triệt tiêu tường minh (chỉ giữ lại thành phần quay quanh trục thẳng đứng $Z_N$):
     $$\delta\boldsymbol{\theta}_m^{(N)} = \begin{bmatrix} 0 & 0 & \delta\theta_{z,m}^{(N)} \end{bmatrix}^T$$
     Cơ chế tách nhánh này đảm bảo về mặt toán học rằng nhiễu từ cục bộ **không thể lan truyền** sang làm sai lệch góc Roll và Pitch trong mọi tình huống.

3. **Bước nạp sai số và đặt lại (Injection & Reset):**
   $$\mathbf{q} \leftarrow \frac{\mathbf{q} \otimes \delta\mathbf{q}(\delta\boldsymbol{\theta})}{\|\mathbf{q} \otimes \delta\mathbf{q}(\delta\boldsymbol{\theta})\|_2}, \qquad \mathbf{b}_g \leftarrow \mathbf{b}_g + \delta\mathbf{b}_g, \qquad \delta\mathbf{x} \leftarrow \mathbf{0}$$

---

## 6. Kế hoạch thực nghiệm và Tiêu chí đánh giá

### 6.1. Quy trình kiểm chứng 2 bước

1. **Bước 1 – Kiểm chứng trên mô phỏng số (`python_sim/`):**
   - Xây dựng bộ sinh dữ liệu giả lập tạo quỹ đạo góc tư thế chuẩn (Ground Truth) ở $100\text{ Hz}$.
   - Từ quỹ đạo chuẩn, tổng hợp dữ liệu cảm biến thô bằng cách đưa vào: méo mặt cầu thành Ellipsoid (biết trước $\mathbf{A}, \mathbf{b}$), nhiễu trắng Gauss, trôi bias con quay hồi chuyển và các xung nhiễu từ cục bộ (thoáng qua và kéo dài).
   - Kiểm chứng độ chính xác hồi phục tham số $(\hat{\mathbf{A}}^{-1}, \hat{\mathbf{b}})$ của thuật toán Ellipsoid Fitting và đánh giá bộ lọc Decoupled ESKF/EKF. So sánh định lượng với bộ lọc EKF chuẩn (không tách nhánh, $\mathbf{R}$ cố định) trên cùng tập dữ liệu.

2. **Bước 2 – Triển khai và kiểm chứng thực nghiệm trên hệ thống nhúng (`firmware/`):**
   - Chuyển đổi toàn bộ thuật toán Giai đoạn 2 (4 khối chức năng) sang ngôn ngữ C/C++ chạy trên vi điều khiển với chu kỳ trích mẫu cố định $10\text{ ms}$ ($100\text{ Hz}$).
   - Gắn cảm biến lên tâm **bàn xoay phi từ tính có vạch chia độ chuẩn** ($0^\circ\text{--}360^\circ$), căn chỉnh trục $X_B$ trùng vạch $0^\circ$.
   - Truyền gói dữ liệu thời gian thực (thời gian, góc Roll/Pitch/Yaw ước lượng, các chỉ số $e_B, e_\delta, d_M^2, \alpha_k$, thời gian thực thi chu kỳ) qua cổng UART về máy tính để ghi log, vẽ đồ thị và tính toán chỉ số sai số đối chứng.

### 6.2. Thiết kế 4 kịch bản đo trên bàn xoay phi từ tính

| Kịch bản | Mô tả thao tác thực nghiệm | Mục tiêu kiểm chứng |
| :--- | :--- | :--- |
| **Kịch bản 1:** Tĩnh, sạch nhiễu | Đặt cố định bàn xoay tại góc chuẩn trong vùng không có vật liệu sắt từ (thời lượng $120\text{--}300\text{ s}$). | Đánh giá độ nhiễu nền, độ ổn định và mức trôi dài hạn của Roll, Pitch, Yaw. |
| **Kịch bản 2:** Xoay góc chuẩn $0^\circ\text{--}360^\circ$ | Xoay bàn xoay dừng tại các mốc góc chuẩn (mỗi bước $30^\circ$ hoặc $45^\circ$) đủ vòng $0^\circ \to 360^\circ$ và chiều ngược lại $360^\circ \to 0^\circ$ trong vùng sạch nhiễu. | Đánh giá độ chính xác hiệu chuẩn Ellipsoid, sai số tuyến tính và độ lặp lại góc Yaw so với vạch chia độ Ground Truth. |
| **Kịch bản 3:** Nhiễu từ cục bộ thoáng qua | Giữ bàn xoay cố định (hoặc xoay đều), đưa nguồn nhiễu từ (nam châm/khối sắt) lại gần cảm biến trong $10\text{--}15\text{ s}$ rồi rút ra xa. | Đánh giá tốc độ phát hiện nhiễu của $(e_B, e_\delta, d_M^2)$, độ ổn định Yaw khi có nhiễu, không làm lệch Roll/Pitch và độ mượt phục hồi theo suy giảm mũ $\tau$. |
| **Kịch bản 4:** Nhiễu từ cục bộ kéo dài | Đặt nguồn nhiễu từ cố định gần cảm biến trong thời gian dài ($60\text{ s}$), kết hợp xoay bàn xoay sang một góc chuẩn đã biết (ví dụ $90^\circ$) trong khi vẫn duy trì nguồn nhiễu. | Đánh giá khả năng giữ bám góc Yaw bằng Gyroscope khi từ kế bị khóa mềm ($\mathbf{R}_{\text{eff}}$ lớn) và xác nhận hoàn toàn không có sai lệch lan truyền sang Roll/Pitch. |

### 6.3. Bảng thông số cần đo đạc và tiêu chí đánh giá

*(Lưu ý: Đề tài đang ở giai đoạn lập đề cương; các giá trị thực nghiệm sẽ được điền đầy đủ sau khi tiến hành mô phỏng và đo đạc thực tế.)*

| STT | Thông số đo đạc / Chỉ số đánh giá | Công thức / Phương pháp xác định | Đơn vị | Mục tiêu kỳ vọng |
| :---: | :--- | :--- | :---: | :---: |
| 1 | Sai số toàn phương trung bình góc Yaw ($\text{RMSE}_\psi$) | $\sqrt{\frac{1}{N}\sum_{k=1}^{N}(\hat{\psi}_k - \psi_{\text{GT},k})^2}$ | Độ ($^\circ$) | $< 1.5^\circ$ (sạch nhiễu); $< 2.5^\circ$ (có nhiễu từ) |
| 2 | Sai số cực đại góc Yaw ($\text{MaxErr}_\psi$) | $\max_k |\hat{\psi}_k - \psi_{\text{GT},k}|$ | Độ ($^\circ$) | Ghi nhận và so sánh giảm thiểu so với EKF chuẩn |
| 3 | Độ lệch góc Roll/Pitch khi có nhiễu từ ($\Delta\phi, \Delta\theta$) | $\max_k |\hat{\phi}_k - \phi_{\text{GT},k}|,\; \max_k |\hat{\theta}_k - \theta_{\text{GT},k}|$ | Độ ($^\circ$) | $< 0.5^\circ$ |
| 4 | Độ lệch chuẩn biên độ từ trường sau hiệu chuẩn ($\sigma_B / B_0$) | $\frac{1}{B_0}\sqrt{\frac{1}{N}\sum_{k=1}^{N}(\|\mathbf{m}_{\text{cal},k}\|_2 - B_0)^2} \times 100\%$ | $\%$ | $< 2\%$ |
| 5 | Thời gian thực thi mỗi chu kỳ lọc trên MCU ($T_{\text{exec}}$) | Đo bằng bộ đếm phần cứng (Timer/DWT cycle counter) | $\text{ms}$ | $< 5\text{ ms}$ (đảm bảo chạy ổn định ở $100\text{ Hz}$) |
| 6 | Độ mượt phục hồi góc Yaw khi thoát nhiễu | Tốc độ biến thiên góc cực đại $|\Delta\hat{\psi}/\Delta t|$ khi rút nguồn nhiễu | $^\circ/\text{s}$ | Hội tụ liên tục, không xuất hiện bước nhảy đột ngột |

---

## 7. Dự kiến tiến độ thực hiện (12 tuần) và Tài liệu tham khảo

### 7.1. Kế hoạch tiến độ thực hiện (12 tuần)

| Giai đoạn | Thời gian | Nội dung công việc chính | Sản phẩm đầu ra dự kiến |
| :--- | :---: | :--- | :--- |
| **Giai đoạn 1:** Nghiên cứu cơ sở lý thuyết | Tuần 1 – 2 | Tổng quan tài liệu về hiệu chuẩn Ellipsoid, ESKF/EKF tách nhánh và kháng nhiễu từ; hoàn thiện đề cương và chốt phương trình toán học. | Đề cương chi tiết được duyệt; tài liệu đặc tả toán học. |
| **Giai đoạn 2:** Mô phỏng hiệu chuẩn tĩnh | Tuần 3 – 4 | Xây dựng bộ sinh dữ liệu giả lập 3D (mặt cầu $\to$ méo Ellipsoid + nhiễu); tự cài đặt thuật toán Ellipsoid Fitting trên Python (`python_sim/`). | Mã nguồn Python hiệu chuẩn tĩnh; biểu đồ đám mây điểm trước/sau hiệu chuẩn. |
| **Giai đoạn 3:** Mô phỏng bộ lọc kháng nhiễu | Tuần 5 – 6 | Cài đặt Khối giám sát nhiễu ($e_B, e_\delta, d_M^2$, suy giảm mũ $\mathbf{R}_{\text{eff}}$) và Decoupled ESKF/EKF trên Python; chạy mô phỏng so sánh với EKF chuẩn. | Mã nguồn mô phỏng hoàn chỉnh; báo cáo kết quả mô phỏng (RMSE, đồ thị đối chứng). |
| **Giai đoạn 4:** Chuẩn bị phần cứng & Tiền xử lý | Tuần 7 – 8 | Lắp ráp bàn xoay phi từ tính có vạch chia độ chuẩn; kết nối IMU 9 trục với vi điều khiển; viết driver đọc cảm biến, đồng bộ trục FRD và giao tiếp UART (`firmware/`). | Hệ thống bàn xoay hoàn chỉnh; firmware đọc dữ liệu thô $100\text{ Hz}$ và thu thập dữ liệu hiệu chuẩn thực tế. |
| **Giai đoạn 5:** Triển khai thuật toán trên MCU | Tuần 9 – 10 | Chuyển đổi Khối 2, 3, 4 sang C/C++ tường minh trên MCU; kiểm tra độ chính xác số học dấu phẩy động và đo thời gian thực thi $T_{\text{exec}}$ ở $100\text{ Hz}$. | Firmware hoàn chỉnh chạy thời gian thực $100\text{ Hz}$ trên vi điều khiển. |
| **Giai đoạn 6:** Thực nghiệm & Đánh giá | Tuần 11 | Thực hiện đo đạc đầy đủ 4 kịch bản trên bàn xoay phi từ tính; thu thập log UART, tính toán RMSE và so sánh với mục tiêu đề ra. | Bộ dữ liệu thực nghiệm, đồ thị và bảng tổng hợp đánh giá định lượng. |
| **Giai đoạn 7:** Tổng kết & Báo cáo | Tuần 12 | Rà soát, chuẩn hóa chú thích mã nguồn; viết báo cáo tổng kết NCKH và chuẩn bị slide bảo vệ trước hội đồng. | Báo cáo NCKH hoàn chỉnh và kho mã nguồn sạch. |

### 7.2. Tài liệu tham khảo và Hướng tra cứu chuyên sâu

#### A. Giáo trình và tài liệu nền tảng kinh điển
1. **Dan Simon**, *Optimal State Estimation: Kalman, $H_\infty$, and Nonlinear Approaches*, John Wiley & Sons (2006) — Nền tảng lý thuyết về bộ lọc Kalman, EKF và xử lý nhiễu đo phi tuyến.
2. **Paul D. Groves**, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, Artech House (2nd ed., 2013) — Tài liệu chuẩn mực về hệ tọa độ NED/FRD, mô hình sai số cảm biến quán tính MEMS và tích hợp đa cảm biến.
3. **F. Landis Markley & John L. Crassidis**, *Fundamentals of Spacecraft Attitude Determination and Control*, Springer (2014) — Hệ thống hóa phép toán Quaternion, động học định hướng 3D và ước lượng tư thế.
4. **Joan Solà**, *Quaternion kinematics for the error-state Kalman filter*, Technical Report / arXiv:1711.02508 (2017) — Tài liệu tham khảo chuẩn xác về thiết lập phương trình động học, tuyến tính hóa và nạp sai số cho bộ lọc ESKF trên đa tạp Quaternion.

#### B. Nhóm chủ đề và từ khóa tra cứu tài liệu chuyên sâu (IEEE Xplore, ScienceDirect, MDPI Sensors)
- **Hiệu chuẩn từ kế 3 trục (Magnetometer Calibration):**
  - *Ellipsoid fitting magnetometer calibration hard-iron soft-iron*
  - *Constrained least squares ellipsoid fitting for 3-axis magnetometer*
  - *Two-step / algebraic ellipsoid fitting algorithm*
- **Kháng nhiễu từ cục bộ và Bộ lọc thích nghi cho AHRS:**
  - *Magnetic disturbance rejection for MARG / 9-DOF IMU attitude estimation*
  - *Adaptive Kalman filter / Adaptive ESKF for AHRS under magnetic perturbations*
  - *Magnetic dip angle and Mahalanobis distance gating for magnetometer*
- **Ước lượng tư thế tách nhánh (Decoupled Attitude Estimation):**
  - *Decoupled orientation estimation / pitch-roll and yaw decoupling in IMU*
  - *Preventing magnetic disturbance propagation to roll and pitch in EKF/ESKF*
