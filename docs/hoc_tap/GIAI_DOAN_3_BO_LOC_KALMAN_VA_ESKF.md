# GIAI ĐOẠN 3: TỪ BỘ LỌC ĐƠN GIẢN ĐẾN BỘ LỌC KALMAN (EKF / ESKF)

> Thuộc lộ trình tự học: [`docs/LO_TRINH_HOC.md`](../LO_TRINH_HOC.md) (Giai đoạn 3).
> Thời lượng gợi ý: 1–2 tuần.
> Giai đoạn trước: [Giai đoạn 2, Hiệu chuẩn tĩnh từ kế bằng khớp mặt Ellipsoid](GIAI_DOAN_2_HIEU_CHUAN_ELLIPSOID.md).
> Giai đoạn tiếp theo: Giai đoạn 4, Kháng nhiễu từ cục bộ và bộ lọc tách nhánh.

---

## 1. Sơ lược mục tiêu của tài liệu

Học xong tài liệu này, bạn cần làm được những việc sau:

1. **Hiểu triết lý hợp nhất cảm biến** qua bộ lọc bù 1 chiều: vì sao tin con quay trong ngắn hạn, tin gia tốc kế / từ kế trong dài hạn, và nhược điểm của trọng số cố định.
2. **Nắm vững vòng lặp Dự đoán – Cập nhật (Predict – Update)** của bộ lọc Kalman tuyến tính và giải thích được bằng lời ý nghĩa vật lý của 4 ma trận cốt lõi: $\mathbf{P}$, $\mathbf{Q}$, $\mathbf{R}$, $\mathbf{K}$.
3. **Hiểu cơ chế tự ước lượng bias con quay** ($\mathbf{b}_g$) của bộ lọc Kalman dù không có cảm biến nào đo trực tiếp bias.
4. **Phân biệt rõ EKF trực tiếp và ESKF** (*Error-State Kalman Filter*): vì sao bài toán định hướng 3D là phi tuyến, vai trò của ma trận Jacobian, và vì sao ESKF 6 trạng thái sai số vượt trội hơn EKF 7 trạng thái trực tiếp trên Quaternion.
5. **Viết và kiểm chứng được một bộ lọc ESKF chuẩn** (gộp gia tốc kế và từ kế, $\mathbf{R}$ cố định) ở $100\text{ Hz}$ trên dữ liệu giả lập, đồng thời **nhìn thấy tận mắt** hiện tượng nhiễu từ kéo lệch cả Yaw lẫn Roll/Pitch để chuẩn bị cho Giai đoạn 4.

---

## 2. Kiến thức cần nắm trước khi vào nội dung chính

### 2.1. Từ Giai đoạn 1 và Giai đoạn 2 (bắt buộc)

| Kiến thức | Vì sao cần ở Giai đoạn 3 | Xem lại |
| :--- | :--- | :--- |
| Mô hình đo của con quay, gia tốc kế, từ kế trong hệ FRD/NED | Lập mô hình dự đoán và mô hình đo cho bộ lọc | Giai đoạn 1, Đơn vị 1.3–1.5 |
| Phép nhân Quaternion, chuẩn hóa, động học $\dot{\mathbf{q}} = \tfrac{1}{2}\mathbf{q}\otimes[0, \boldsymbol{\omega}]^T$ | Pha Dự đoán (Predict) của ESKF | Giai đoạn 1, Đơn vị 1.8 |
| Đổi Quaternion sang ma trận quay $\mathbf{R}_B^N(\mathbf{q})$ và góc Euler | Tính phép đo dự đoán và đánh giá RMSE đầu ra | Giai đoạn 1, Đơn vị 1.7–1.8 |
| Từ trường đã hiệu chuẩn $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ | Bộ lọc giả sử dữ liệu từ kế đã sạch sai số tĩnh Hard-iron/Soft-iron | Giai đoạn 2, Đơn vị 2.1 và 2.7 |

### 2.2. Kiến thức toán và xác suất bổ sung

| Kiến thức | Mức độ cần biết | Tự kiểm tra nhanh |
| :--- | :--- | :--- |
| **Phân phối chuẩn (Gauss)** $\mathcal{N}(\mu, \sigma^2)$ | $\mu$ là giá trị trung bình, $\sigma$ là độ lệch chuẩn, $\sigma^2$ là phương sai (đo độ "bất định") | Nếu nhiễu có $\sigma = 2^\circ$, khoảng $\mu \pm 2\sigma$ chứa khoảng bao nhiêu % mẫu? |
| **Hiệp phương sai** $\operatorname{Cov}(X, Y)$ | Dương khi $X, Y$ có xu hướng tăng giảm cùng chiều; bằng $0$ khi không tương quan tuyến tính | Đường chéo của ma trận hiệp phương sai $\mathbf{P}$ chứa đại lượng gì? |
| **Khai triển Taylor bậc 1 & đạo hàm riêng** | Xấp xỉ hàm phi tuyến quanh điểm $x_0$: $f(x_0 + \delta x) \approx f(x_0) + f'(x_0)\,\delta x$ | Xấp xỉ bậc 1 của $\sin(\theta_0 + \delta\theta)$ quanh $\theta_0$ là gì? |
| **Ma trận phản đối xứng** $[\mathbf{v}]_\times$ | Biến tích có hướng thành phép nhân ma trận: $\mathbf{v}\times\mathbf{u} = [\mathbf{v}]_\times\,\mathbf{u}$ | $\mathbf{u}\times\mathbf{v}$ liên hệ thế nào với $[\mathbf{v}]_\times\mathbf{u}$? |

<details>
<summary>Đáp án tự kiểm tra</summary>

- Khoảng $95\%$ (quy tắc $68\text{–}95\text{–}99.7$).
- Chứa **phương sai** $\sigma_i^2$ của từng biến trạng thái.
- $\sin(\theta_0 + \delta\theta) \approx \sin\theta_0 + (\cos\theta_0)\,\delta\theta$.
- $\mathbf{u}\times\mathbf{v} = -(\mathbf{v}\times\mathbf{u}) = -[\mathbf{v}]_\times\,\mathbf{u}$. Tính chất đổi dấu này xuất hiện ngay trong đạo hàm Jacobian của ESKF (Đơn vị 3.8).

</details>

**Tài liệu ôn tập gợi ý:** trang web *kalmanfilter.net* (đọc hết phần 1D trước) và 4 chương đầu sách mã nguồn mở *Kalman and Bayesian Filters in Python* của Roger Labbe.

---

## 3. Vai trò của Giai đoạn 3 trong toàn bộ dự án

Giai đoạn 3 xây dựng **động cơ ước lượng cốt lõi** của dự án: bộ lọc ESKF chạy thời gian thực ở $100\text{ Hz}$ (**Khối 4**) và bộ lọc **đối chứng (baseline)** dùng để so sánh trong báo cáo.

```mermaid
flowchart LR
    K1["Khối 1: Tiền xử lý FRD (GĐ 1)"]
    K2["Khối 2: Hiệu chuẩn tĩnh m_cal (GĐ 2)"]
    BASE["ESKF chuẩn / gộp (GĐ 3 - đối chứng)"]
    K3["Khối 3: Giám sát nhiễu & R_eff (GĐ 4)"]
    K4["Khối 4: Decoupled ESKF (GĐ 3 + GĐ 4)"]
    OUT["Góc Roll, Pitch, Yaw (100 Hz)"]
    K1 --> K2
    K1 --> BASE
    K2 --> BASE
    K2 --> K3 --> K4
    K1 --> K4 --> OUT
```

| Thành phần dự án | Dùng kiến thức nào của Giai đoạn 3 |
| :--- | :--- |
| **Bộ lọc đối chứng (Baseline)** | Chính là ESKF gộp (coupled) với $\mathbf{R}$ cố định ở Đơn vị 3.7–3.9. Dùng để chứng minh trong báo cáo rằng bộ lọc chuẩn bị hỏng khi có nhiễu từ |
| **Khối 4: Decoupled ESKF** | Dùng nguyên bộ khung dự đoán, ma trận $\mathbf{F}_k, \mathbf{Q}_k, \mathbf{P}$, pha cập nhật gia tốc kế, nạp sai số và đặt lại của Giai đoạn 3; chỉ nâng cấp nhánh từ kế ở Giai đoạn 4 |
| **Khối 3: Giám sát nhiễu từ** | Dùng trực tiếp phần dư $\mathbf{r}_m$, hiệp phương sai phần dư $\mathbf{S}_m = \mathbf{H}_m\mathbf{P}\mathbf{H}_m^T + \mathbf{R}_{m,0}$ và cơ chế thay $\mathbf{R}_m$ bằng $\mathbf{R}_{\text{eff},k}$ (Đơn vị 3.3, 3.8) |
| **Firmware C/C++** | Toàn bộ phép toán ma trận $6\times 6$ và $3\times 3$ cần cài đặt ở Giai đoạn 5 đều bắt nguồn từ 5 phương trình ESKF của giai đoạn này |

> [!IMPORTANT]
> Hãy học Giai đoạn 3 theo đúng **3 nấc thang** (Bộ lọc bù $\to$ Kalman tuyến tính $\to$ EKF/ESKF). Nếu hiểu rõ ý nghĩa của $\mathbf{P}, \mathbf{Q}, \mathbf{R}, \mathbf{K}$ ở nấc 1D, thì sang ESKF 3D bạn chỉ đang áp dụng lại đúng tư duy đó cho ma trận.

---

## 4. Nội dung chính

Phần này gồm **9 đơn vị kiến thức**, chia theo 3 nấc thang từ dễ đến khó:

| Nấc | Đơn vị | Tên | Câu hỏi trả lời |
| :---: | :---: | :--- | :--- |
| **1** | 3.1 | Bộ lọc bù 1 chiều (Complementary Filter) | Hợp nhất con quay và gia tốc kế theo cách đơn giản nhất ra sao? |
| **2** | 3.2 | Phân phối chuẩn và ma trận hiệp phương sai | Bộ lọc biểu diễn "mức độ tự tin" vào ước lượng như thế nào? |
| **2** | 3.3 | Bộ lọc Kalman tuyến tính 1 chiều | Vòng lặp Predict – Update hoạt động ra sao? $\mathbf{R}$ lớn ảnh hưởng gì? |
| **2** | 3.4 | Bộ lọc Kalman nhiều chiều và $\mathbf{P}, \mathbf{Q}, \mathbf{R}, \mathbf{K}$ | Làm sao bộ lọc tự học được bias con quay? |
| **3** | 3.5 | Hệ phi tuyến, Jacobian và EKF | Khi phương trình có $\sin, \cos$, Quaternion thì Kalman xử lý thế nào? |
| **3** | 3.6 | Tư duy ESKF (Error-State Kalman Filter) | Vì sao nên ước lượng **sai số góc nhỏ** thay vì Quaternion trực tiếp? |
| **3** | 3.7 | Pha Dự đoán (Predict) của ESKF ở $100\text{ Hz}$ | Tích phân $\mathbf{q}$ và lan truyền ma trận $\mathbf{P}$ ($6\times 6$) bằng công thức nào? |
| **3** | 3.8 | Pha Cập nhật (Update), Nạp sai số và Đặt lại | Tính Jacobian $\mathbf{H}_a, \mathbf{H}_m$, cập nhật $\delta\mathbf{x}$, nạp vào $\mathbf{q}, \mathbf{b}_g$ thế nào? |
| **3** | 3.9 | Khởi tạo, chỉnh tham số và giới hạn khi gặp nhiễu từ | Vì sao ESKF chuẩn vẫn thất bại trước nhiễu từ cục bộ? |

---

### Đơn vị 3.1: Bộ lọc bù 1 chiều (Complementary Filter)

**Ý chính:** Xét bài toán đơn giản nhất: ước lượng một góc nghiêng $\theta$ (ví dụ Pitch) từ con quay đo $\omega_k$ và gia tốc kế tính ra $\theta_{\text{acc}, k}$ (Giai đoạn 1, Đơn vị 1.4).

Bộ lọc bù kết hợp hai nguồn bằng một phép **trung bình có trọng số** với hằng số $\alpha \in (0, 1)$, thường chọn $\alpha = 0.98$:

$$\hat{\theta}_k = \alpha\,\underbrace{\big(\hat{\theta}_{k-1} + \omega_k\,\Delta t\big)}_{\text{Dự đoán từ con quay}} + (1 - \alpha)\,\underbrace{\theta_{\text{acc}, k}}_{\text{Đo từ gia tốc kế}}$$

**Ý nghĩa vật lý:**

- **Thành phần con quay** có trọng số lớn ($0.98$) nên bám theo chuyển động nhanh tức thì và mượt; nói theo miền tần số, bộ lọc **giữ phần tần số cao** của con quay.
- **Thành phần gia tốc kế** có trọng số nhỏ ($0.02$), mỗi bước kéo nhẹ ước lượng về phương trọng lực để triệt tiêu trôi; nói theo miền tần số, bộ lọc **giữ phần tần số thấp** của gia tốc kế (lọc bỏ rung động tần số cao).
- Hai bộ lọc có tổng hàm truyền bằng $1$, tức là **bù cho nhau** (*complementary*).

**Hằng số thời gian:** Với chu kỳ $\Delta t = 0.01\text{ s}$ và $\alpha = 0.98$:

$$\tau = \frac{\alpha\,\Delta t}{1 - \alpha} = \frac{0.98 \times 0.01}{0.02} = 0.49\text{ s}, \qquad f_c = \frac{1}{2\pi\tau} \approx 0.325\text{ Hz}$$

Các biến thiên nhanh hơn $0.325\text{ Hz}$ chủ yếu lấy từ con quay; xu hướng chậm hơn $0.325\text{ Hz}$ lấy từ gia tốc kế.

**Ba nhược điểm khiến ta cần nâng cấp lên Kalman:**

1. **Không ước lượng được bias con quay:** Nếu con quay có bias không đổi $b_g$, bộ lọc bù bị một **sai số kéo lệch cố định** xấp xỉ $b_g\,\tau$ (ví dụ $b_g = 0.02\text{ rad/s}$ và $\tau = 0.49\text{ s}$ gây sai số tĩnh khoảng $0.56^\circ$).
2. **Trọng số $\alpha$ cố định:** Không tự thay đổi khi mức độ tin cậy của cảm biến thay đổi (ví dụ khi vừa khởi động hoặc khi có nhiễu từ).
3. **Không đánh giá được độ bất định:** Không cho ra phương sai ước lượng nên không tính được khoảng cách Mahalanobis ở Khối 3.

---

### Đơn vị 3.2: Mô tả bất định bằng phân phối chuẩn và ma trận hiệp phương sai

**Ý chính:** Điểm khác biệt lớn nhất của bộ lọc Kalman so với bộ lọc bù là nó **không chỉ lưu một con số ước lượng**, mà lưu **cả hai thông tin**:

1. **Giá trị ước lượng tốt nhất** (trung bình $\hat{\mathbf{x}}$).
2. **Độ không chắc chắn** của ước lượng đó (phương sai $P$ ở 1D, hoặc ma trận hiệp phương sai $\mathbf{P}$ ở nhiều chiều).

**Trong không gian 1 chiều:** Trạng thái được mô tả bởi phân phối chuẩn $\mathcal{N}(\hat{x}, P)$, với $P = \sigma^2$.

- $P$ **nhỏ** $\to$ đồ thị hình chuông hẹp, nhọn $\to$ bộ lọc **rất chắc chắn** về $\hat{x}$.
- $P$ **lớn** $\to$ đồ thị bè rộng $\to$ bộ lọc **kém chắc chắn** về $\hat{x}$.

**Trong không gian nhiều chiều** (ví dụ vector 2 trạng thái $\mathbf{x} = [\theta,\ b_g]^T$): Ma trận hiệp phương sai kích thước $2\times 2$ đối xứng xác định dương có dạng:

$$\mathbf{P} = \begin{bmatrix} \sigma_\theta^2 & \operatorname{Cov}(\theta, b_g) \\ \operatorname{Cov}(\theta, b_g) & \sigma_{b_g}^2 \end{bmatrix}$$

- **Đường chéo chính** ($\sigma_\theta^2, \sigma_{b_g}^2$): phương sai của từng trạng thái.
- **Phần tử ngoài đường chéo** ($\operatorname{Cov}(\theta, b_g)$): **mối liên hệ (tương quan)** giữa sai số góc và sai số bias.

> [!IMPORTANT]
> **Phần tử ngoài đường chéo là bí quyết của bộ lọc Kalman.** Vì $\theta_k = \theta_{k-1} + (\omega_k - b_g)\Delta t$, nếu ước lượng bias $b_g$ đang bị thấp hơn thực tế thì góc dự đoán $\hat{\theta}$ sẽ bị cao hơn thực tế (tương quan âm: $\operatorname{Cov}(\theta, b_g) < 0$). Khi gia tốc kế báo rằng góc thật thấp hơn góc dự đoán, bộ lọc **vừa kéo góc xuống, vừa tự động tăng bias $\hat{b}_g$ lên** thông qua phần tử hiệp phương sai chéo này!

---

### Đơn vị 3.3: Bộ lọc Kalman tuyến tính 1 chiều (vòng lặp Predict – Update)

**Ý chính:** Xét bài toán 1 chiều đơn giản: ước lượng một góc $x_k$ từ con quay $\omega_k$ (có nhiễu phương sai $Q$ trong mỗi bước tích phân) và phép đo góc trực tiếp $z_k$ từ gia tốc kế (có nhiễu phương sai $R$).

Mỗi chu kỳ $10\text{ ms}$, bộ lọc lặp đúng **2 pha**:

#### Pha 1: Dự đoán (Predict) — tin vào mô hình động học (con quay)

$$\hat{x}_{k|k-1} = \hat{x}_{k-1|k-1} + \omega_k\,\Delta t$$

$$P_{k|k-1} = P_{k-1|k-1} + Q$$

- Ký hiệu $k|k-1$ đọc là: *"ước lượng tại bước $k$, mới chỉ dùng dữ liệu đến hết bước $k-1$"* (tiên nghiệm).
- Sau bước dự đoán, độ bất định **luôn tăng lên** (cộng thêm $Q$), vì tích phân con quay luôn tích lũy thêm nhiễu.

#### Pha 2: Cập nhật (Update) — hiệu chỉnh bằng phép đo (gia tốc kế / từ kế)

1. **Phần dư đo (Innovation):** chênh lệch giữa phép đo mới và giá trị dự đoán:
   $$r_k = z_k - \hat{x}_{k|k-1}$$
2. **Độ lợi Kalman (Kalman Gain):** tỉ lệ giữa bất định của dự đoán và tổng bất định:
   $$K_k = \frac{P_{k|k-1}}{P_{k|k-1} + R} \in (0, 1)$$
3. **Cập nhật trạng thái và hiệp phương sai** (hậu nghiệm, ký hiệu $k|k$):
   $$\hat{x}_{k|k} = \hat{x}_{k|k-1} + K_k\,r_k, \qquad P_{k|k} = (1 - K_k)\,P_{k|k-1}$$

Sau bước cập nhật, độ bất định **luôn giảm đi** (nhân với $1 - K_k < 1$), vì có thêm thông tin mới từ cảm biến.

> **Ví dụ tính tay — hiểu ngay vai trò của $R$:**
> Giả sử sau Pha Dự đoán ta có $\hat{x}_{k|k-1} = 10.0^\circ$ với bất định $P_{k|k-1} = 4.0\ (^\circ)^2$, và cảm biến đo được $z_k = 13.0^\circ$ (phần dư $r_k = +3.0^\circ$).
>
> - **Trường hợp A — Cảm biến sạch nhiễu ($R = 1.0$):**
>   $$K = \frac{4}{4 + 1} = 0.8, \qquad \hat{x}_{k|k} = 10.0 + 0.8 \times 3.0 = 12.4^\circ, \qquad P_{k|k} = 0.2 \times 4 = 0.8$$
>   Bộ lọc **tin mạnh phép đo**, kéo góc gần sát $13.0^\circ$.
>
> - **Trường hợp B — Cảm biến nhiều nhiễu ($R = 16.0$):**
>   $$K = \frac{4}{4 + 16} = 0.2, \qquad \hat{x}_{k|k} = 10.0 + 0.2 \times 3.0 = 10.6^\circ, \qquad P_{k|k} = 0.8 \times 4 = 3.2$$
>   Bộ lọc **ít tin phép đo**, giữ góc gần giá trị dự đoán $10.0^\circ$.
>
> - **Trường hợp cực hạn — $R \to \infty$:** $K \to 0$, nên $\hat{x}_{k|k} = \hat{x}_{k|k-1}$ và $P_{k|k} = P_{k|k-1}$. Bộ lọc **bỏ qua hoàn toàn phép đo**.

> [!TIP]
> Hãy nhớ quy tắc vàng này cho **Giai đoạn 4**: *phóng đại $\mathbf{R}_{\text{eff}} = \alpha_k\mathbf{R}_{m,0}$ khi phát hiện nhiễu từ chính là làm $K \to 0$ một cách êm ái, để bộ lọc tự chuyển sang tin vào con quay thay vì từ kế!*

---

### Đơn vị 3.4: Bộ lọc Kalman tuyến tính nhiều chiều và ý nghĩa của $\mathbf{P}, \mathbf{Q}, \mathbf{R}, \mathbf{K}$

**Ý chính:** Mở rộng công thức 1D sang vector trạng thái $\mathbf{x}_k \in \mathbb{R}^n$ và vector phép đo $\mathbf{z}_k \in \mathbb{R}^m$.

**Mô hình không gian trạng thái tuyến tính:**

$$\mathbf{x}_k = \mathbf{F}_k\,\mathbf{x}_{k-1} + \mathbf{B}_k\,\mathbf{u}_k + \mathbf{w}_k, \qquad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{Q}_k)$$

$$\mathbf{z}_k = \mathbf{H}_k\,\mathbf{x}_k + \mathbf{v}_k, \qquad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{R}_k)$$

**5 phương trình kinh điển của Bộ lọc Kalman (Kalman, 1960):**

| Pha | Tên | Phương trình |
| :---: | :--- | :--- |
| **Predict** | 1. Dự đoán trạng thái | $\hat{\mathbf{x}}_{k|k-1} = \mathbf{F}_k\,\hat{\mathbf{x}}_{k-1|k-1} + \mathbf{B}_k\,\mathbf{u}_k$ |
| **Predict** | 2. Dự đoán hiệp phương sai | $\mathbf{P}_{k|k-1} = \mathbf{F}_k\,\mathbf{P}_{k-1|k-1}\,\mathbf{F}_k^T + \mathbf{Q}_k$ |
| **Update** | 3. Phần dư & Độ lợi Kalman | $\mathbf{r}_k = \mathbf{z}_k - \mathbf{H}_k\,\hat{\mathbf{x}}_{k|k-1}, \quad \mathbf{S}_k = \mathbf{H}_k\,\mathbf{P}_{k|k-1}\,\mathbf{H}_k^T + \mathbf{R}_k, \quad \mathbf{K}_k = \mathbf{P}_{k|k-1}\,\mathbf{H}_k^T\,\mathbf{S}_k^{-1}$ |
| **Update** | 4. Cập nhật trạng thái | $\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k\,\mathbf{r}_k$ |
| **Update** | 5. Cập nhật hiệp phương sai | $\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k\mathbf{H}_k)\,\mathbf{P}_{k|k-1}$ |

**Dạng Joseph ổn định số học (bắt buộc dùng trong code và firmware):** Trên máy tính dùng số thực `float`, công thức số 5 dạng rút gọn dễ bị mất tính đối xứng hoặc sinh phương sai âm do sai số làm tròn. Luôn thay bằng **dạng Joseph**:

$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k\mathbf{H}_k)\,\mathbf{P}_{k|k-1}\,(\mathbf{I} - \mathbf{K}_k\mathbf{H}_k)^T + \mathbf{K}_k\,\mathbf{R}_k\,\mathbf{K}_k^T$$

Tổng của hai ma trận dạng $\mathbf{A}\mathbf{P}\mathbf{A}^T$ luôn bảo đảm $\mathbf{P}_{k|k}$ **đối xứng và xác định dương**.

**Bảng tóm tắt 4 ma trận cốt lõi:**

| Ma trận | Kích thước | Ý nghĩa vật lý | Ai quyết định? |
| :---: | :---: | :--- | :--- |
| $\mathbf{P}$ | $n \times n$ | Bất định hiện tại của ước lượng trạng thái | Bộ lọc tự cập nhật liên tục |
| $\mathbf{Q}$ | $n \times n$ | Nhiễu của mô hình dự đoán (con quay + trôi bias) | Người thiết kế chọn (theo datasheet & tinh chỉnh) |
| $\mathbf{R}$ | $m \times m$ | Nhiễu của phép đo (gia tốc kế / từ kế) | Người thiết kế chọn (Khối 3 tự phóng đại khi có nhiễu từ) |
| $\mathbf{K}$ | $n \times m$ | Trọng số tối ưu cân bằng giữa dự đoán và phép đo | Bộ lọc tự tính từ $\mathbf{P}, \mathbf{H}, \mathbf{R}$ |

**Ví dụ 2 trạng thái $\mathbf{x} = [\theta,\ b_g]^T$** (kết nối trực tiếp sang bài toán IMU):

$$\begin{bmatrix} \theta_k \\ b_{g,k} \end{bmatrix} = \underbrace{\begin{bmatrix} 1 & -\Delta t \\ 0 & 1 \end{bmatrix}}_{\mathbf{F}} \begin{bmatrix} \theta_{k-1} \\ b_{g,k-1} \end{bmatrix} + \underbrace{\begin{bmatrix} \Delta t \\ 0 \end{bmatrix}}_{\mathbf{B}}\omega_k + \mathbf{w}_k, \qquad z_k = \underbrace{\begin{bmatrix} 1 & 0 \end{bmatrix}}_{\mathbf{H}}\begin{bmatrix} \theta_k \\ b_{g,k} \end{bmatrix} + v_k$$

Chạy thử trong Bài thực hành 1 (Mục 5) trên cùng một tín hiệu 1D ($b_g = 0.02\text{ rad/s}$, nhiễu gia tốc kế $\sigma = 2^\circ$):

| Phương pháp | RMSE góc | Ước lượng bias $\hat{b}_g$ |
| :--- | :---: | :---: |
| Chỉ tích phân con quay | $13.06^\circ$ | Không có |
| Chỉ dùng gia tốc kế | $1.99^\circ$ | Không có |
| Bộ lọc bù ($\alpha = 0.98$) | $0.62^\circ$ | Không có (còn sai số tĩnh $\approx 0.56^\circ$) |
| **Bộ lọc Kalman 2 trạng thái** | **$0.16^\circ$** | **$0.0200\text{ rad/s}$** (khớp giá trị thật) |

---

### Đơn vị 3.5: Hệ phi tuyến, ma trận Jacobian và Bộ lọc Kalman mở rộng (EKF)

**Ý chính:** Bộ lọc Kalman chuẩn chỉ đúng khi phương trình động học và phương trình đo đều **tuyến tính** (chỉ nhân ma trận và cộng vector). Bài toán ước lượng tư thế 3D là **phi tuyến**:

- Động học góc Euler chứa $\sin\phi, \cos\phi, \tan\theta$; động học Quaternion chứa phép nhân $\mathbf{q} \otimes [0, \boldsymbol{\omega}]^T$.
- Phương trình đo gia tốc kế $\mathbf{h}_a(\mathbf{q}) = -\mathbf{R}_N^B(\mathbf{q})\,\mathbf{g}_N$ và từ kế $\mathbf{h}_m(\mathbf{q}) = \mathbf{R}_N^B(\mathbf{q})\,\mathbf{m}_N$ chứa các số hạng bậc hai của $q_w, q_x, q_y, q_z$.

Khi một phân phối chuẩn đi qua hàm phi tuyến $h(\mathbf{x})$, đầu ra không còn là phân phối chuẩn nữa.

**Ý tưởng của EKF (Extended Kalman Filter):** Tại mỗi bước thời gian $k$, ta **xấp xỉ hàm phi tuyến bằng tiếp tuyến (mặt phẳng tiếp xúc)** ngay quanh điểm ước lượng hiện tại $\hat{\mathbf{x}}$ nhờ khai triển Taylor bậc 1:

$$f(\mathbf{x}) \approx f(\hat{\mathbf{x}}) + \mathbf{F}_k\,(\mathbf{x} - \hat{\mathbf{x}}), \qquad h(\mathbf{x}) \approx h(\hat{\mathbf{x}}) + \mathbf{H}_k\,(\mathbf{x} - \hat{\mathbf{x}})$$

trong đó **ma trận Jacobian** $\mathbf{F}_k$ và $\mathbf{H}_k$ tập hợp tất cả các đạo hàm riêng bậc nhất:

$$\mathbf{F}_k = \left.\frac{\partial f}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_{k-1|k-1}}, \qquad \mathbf{H}_k = \left.\frac{\partial h}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_{k|k-1}}$$

**Điểm thay đổi duy nhất từ KF sang EKF:**

- Dự đoán trạng thái $\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_k)$ và tính phần dư $\mathbf{r}_k = \mathbf{z}_k - h(\hat{\mathbf{x}}_{k|k-1})$ dùng **trực tiếp hàm phi tuyến thật**.
- Lan truyền hiệp phương sai $\mathbf{P}$ và tính độ lợi $\mathbf{K}$ dùng **ma trận Jacobian** $\mathbf{F}_k, \mathbf{H}_k$ thay cho $\mathbf{F}, \mathbf{H}$ cố định.

**Vấn đề nếu áp dụng EKF trực tiếp lên Quaternion 4 chiều ($\mathbf{x} = [\mathbf{q}^T, \mathbf{b}_g^T]^T \in \mathbb{R}^7$):**

1. **Dư chiều và suy biến hạng:** Định hướng 3D chỉ có 3 bậc tự do, nhưng $\mathbf{q}$ có 4 thành phần ràng buộc bởi $\|\mathbf{q}\|_2 = 1$. Khối hiệp phương sai $4\times 4$ của $\mathbf{q}$ bị suy biến hạng (có hướng phương sai bằng 0), dễ mất ổn định số học.
2. **Phép cộng phá vỡ hình học:** Bước cập nhật $\hat{\mathbf{q}} \leftarrow \hat{\mathbf{q}} + \mathbf{K}\mathbf{r}$ dùng phép cộng thông thường, khiến $\hat{\mathbf{q}}$ rời khỏi mặt cầu đơn vị $\|\mathbf{q}\| = 1$ và phải ép chuẩn hóa lại sau cập nhật (chỉnh sửa thô không phản ánh vào $\mathbf{P}$).
3. **Jacobian cồng kềnh:** Phải lấy đạo hàm từng phần tử của $\mathbf{R}_N^B(\mathbf{q})$ theo cả 4 thành phần $q_w, q_x, q_y, q_z$ và duy trì ma trận $\mathbf{P}$ kích thước $7\times 7$.

Đó chính là lý do dự án chọn **ESKF**.

---

### Đơn vị 3.6: Tư duy Bộ lọc Kalman trạng thái sai số (ESKF)

**Ý chính:** Thay vì dùng Kalman lọc trực tiếp trạng thái lớn và phi tuyến, **ESKF** (*Error-State Kalman Filter*, còn gọi là *Indirect Kalman Filter*) tách trạng thái thành **3 lớp**:

| Lớp trạng thái | Ký hiệu | Kích thước | Vai trò |
| :--- | :--- | :---: | :--- |
| **Trạng thái thật** (True) | $\mathbf{x}_t = [\mathbf{q}_t^T,\ \mathbf{b}_{gt}^T]^T$ | 7 | Giá trị thật ngoài tự nhiên (chưa biết) |
| **Trạng thái danh định** (Nominal) | $\mathbf{x} = [\mathbf{q}^T,\ \mathbf{b}_g^T]^T$ | 7 | Tích phân trực tiếp con quay (phi tuyến, chưa biết nhiễu) |
| **Trạng thái sai số** (Error) | $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^T,\ \delta\mathbf{b}_g^T]^T$ | **6** | Phần sai lệch **nhỏ** giữa thật và danh định — **bộ lọc Kalman chỉ ước lượng lớp này** |

**Quan hệ ghép giữa ba lớp** (quy ước nhiễu phải / hệ thân FRD, thống nhất với `docs/DE_CUONG_CHI_TIET.md` và Joan Solà):

$$\mathbf{q}_t = \mathbf{q} \otimes \delta\mathbf{q}(\delta\boldsymbol{\theta}), \qquad \mathbf{b}_{gt} = \mathbf{b}_g + \delta\mathbf{b}_g$$

trong đó $\delta\boldsymbol{\theta} = [\delta\theta_x, \delta\theta_y, \delta\theta_z]^T \in \mathbb{R}^3$ là **vector quay sai số nhỏ** (đơn vị rad) biểu diễn trong hệ thân `{B}`. Khi $\|\delta\boldsymbol{\theta}\|$ nhỏ:

$$\delta\mathbf{q}(\delta\boldsymbol{\theta}) = \begin{bmatrix} \cos(\|\delta\boldsymbol{\theta}\|/2) \\ \dfrac{\delta\boldsymbol{\theta}}{\|\delta\boldsymbol{\theta}\|}\sin(\|\delta\boldsymbol{\theta}\|/2) \end{bmatrix} \approx \begin{bmatrix} 1 \\ \tfrac{1}{2}\delta\boldsymbol{\theta} \end{bmatrix}$$

Tương đương dưới dạng ma trận quay (xấp xỉ bậc 1 cho góc nhỏ):

$$\mathbf{R}_B^N(\mathbf{q}_t) \approx \mathbf{R}_B^N(\mathbf{q})\,(\mathbf{I}_3 + [\delta\boldsymbol{\theta}]_\times), \qquad \mathbf{R}_N^B(\mathbf{q}_t) \approx (\mathbf{I}_3 - [\delta\boldsymbol{\theta}]_\times)\,\mathbf{R}_N^B(\mathbf{q})$$

với **ma trận phản đối xứng** $[\mathbf{v}]_\times$:

$$[\mathbf{v}]_\times = \begin{bmatrix} 0 & -v_z & v_y \\ v_z & 0 & -v_x \\ -v_y & v_x & 0 \end{bmatrix}, \qquad [\mathbf{v}]_\times^T = -[\mathbf{v}]_\times, \qquad [\mathbf{v}]_\times\mathbf{u} = \mathbf{v}\times\mathbf{u}$$

**Vì sao ESKF tốt hơn EKF trực tiếp?**

| Tiêu chí | EKF trực tiếp (7 trạng thái) | ESKF (6 trạng thái sai số) |
| :--- | :--- | :--- |
| Chiều ma trận $\mathbf{P}$ | $7\times 7$ (dư chiều, dễ suy biến hạng) | **$6\times 6$** (tối thiểu, khớp đúng 3 bậc tự do quay + 3 bias) |
| Độ chính xác tuyến tính hóa | Sai số lớn khi góc quay lớn | **Rất chính xác**, vì $\delta\boldsymbol{\theta}$ luôn gần $\mathbf{0}$ (đặt lại sau mỗi bước cập nhật) |
| Bảo toàn $\|\mathbf{q}\| = 1$ | Cộng thẳng làm hỏng chuẩn | Nhân Quaternion $\mathbf{q}\otimes\delta\mathbf{q}$ tự nhiên giữ $\mathbf{q}$ trên mặt cầu đơn vị |
| Độ gọn của Jacobian $\mathbf{H}$ | Công thức dài $3\times 4$ | **Cực gọn:** chỉ là ma trận $[\hat{\mathbf{y}}_B]_\times$ ($3\times 3$) |

**Chu trình 4 bước của ESKF tại mỗi chu kỳ $100\text{ Hz}$:**

```mermaid
flowchart LR
    P["1. Predict: tích phân q, b_g và lan truyền P"]
    U["2. Update: tính r, S, K và sai số dx"]
    I["3. Inject: nạp dx vào q và b_g"]
    R["4. Reset: đặt lại dx = 0"]
    P --> U --> I --> R --> P
```

---

### Đơn vị 3.7: Pha Dự đoán (Predict) của ESKF ở $100\text{ Hz}$

**Ý chính:** Khi nhận một mẫu vận tốc góc $\boldsymbol{\omega}_{\text{FRD}}$ (đơn vị $\text{rad/s}$) ở chu kỳ $\Delta t = 0.01\text{ s}$, Pha Dự đoán làm hai việc song song: cập nhật trạng thái danh định và lan truyền ma trận hiệp phương sai sai số $\mathbf{P} \in \mathbb{R}^{6\times 6}$.

#### 1. Dự đoán trạng thái danh định (7 chiều)

Trừ bias ước lượng hiện tại: $\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_{\text{FRD}} - \mathbf{b}_g$.

$$\mathbf{q}_{k|k-1} = \operatorname{normalize}\!\Big(\mathbf{q}_{k-1|k-1} \otimes \delta\mathbf{q}(\hat{\boldsymbol{\omega}}\,\Delta t)\Big), \qquad \mathbf{b}_{g, k|k-1} = \mathbf{b}_{g, k-1|k-1}$$

Do trạng thái sai số đã được đặt lại về $\mathbf{0}$ ở cuối bước trước, kỳ vọng của $\delta\mathbf{x}_{k|k-1}$ vẫn bằng $\mathbf{0}$, nên **không cần dự đoán vector $\delta\mathbf{x}$**, chỉ cần lan truyền hiệp phương sai $\mathbf{P}$ của nó!

#### 2. Phương trình động học trạng thái sai số và ma trận chuyển trạng thái $\mathbf{F}_k$

Từ quan hệ $\boldsymbol{\omega}_t = \hat{\boldsymbol{\omega}} - \delta\mathbf{b}_g - \boldsymbol{\eta}_g$, lấy đạo hàm theo thời gian của $\mathbf{q}_t = \mathbf{q}\otimes\delta\mathbf{q}$ (chứng minh chi tiết trong Joan Solà, Mục 5.3) thu được hệ phương trình vi phân **tuyến tính** cho sai số nhỏ:

$$\dot{\delta\boldsymbol{\theta}} = -[\hat{\boldsymbol{\omega}}]_\times\,\delta\boldsymbol{\theta} - \delta\mathbf{b}_g - \boldsymbol{\eta}_g, \qquad \dot{\delta\mathbf{b}}_g = \boldsymbol{\eta}_{bg}$$

Rời rạc hóa tại chu kỳ $\Delta t = 0.01\text{ s}$ cho ma trận chuyển trạng thái $\mathbf{F}_k \in \mathbb{R}^{6\times 6}$:

$$\mathbf{F}_k = \begin{bmatrix} \mathbf{R}^T(\hat{\boldsymbol{\omega}}\Delta t) & -\mathbf{I}_3\,\Delta t \\ \mathbf{0}_{3\times 3} & \mathbf{I}_3 \end{bmatrix} \approx \begin{bmatrix} \mathbf{I}_3 - [\hat{\boldsymbol{\omega}}]_\times\,\Delta t & -\mathbf{I}_3\,\Delta t \\ \mathbf{0}_{3\times 3} & \mathbf{I}_3 \end{bmatrix}$$

> **Ý nghĩa từng khối của $\mathbf{F}_k$:**
> - Góc trên trái ($\mathbf{I}_3 - [\hat{\boldsymbol{\omega}}]_\times\Delta t$): xoay vector sai số góc $\delta\boldsymbol{\theta}$ theo chuyển động quay của thân cảm biến trong khoảng $\Delta t$.
> - Góc trên phải ($-\mathbf{I}_3\Delta t$): **cầu nối giữa bias và góc** — sai số bias $\delta\mathbf{b}_g$ tích lũy vào sai số góc sau $\Delta t$, tạo ra hiệp phương sai chéo để bộ lọc tự học bias.
> - Hàng dưới ($\mathbf{0}, \mathbf{I}_3$): bias được mô hình là bước ngẫu nhiên biến thiên chậm.

#### 3. Ma trận hiệp phương sai nhiễu quá trình $\mathbf{Q}_k$ và lan truyền $\mathbf{P}$

$$\mathbf{P}_{k|k-1} = \mathbf{F}_k\,\mathbf{P}_{k-1|k-1}\,\mathbf{F}_k^T + \mathbf{Q}_k$$

với:

$$\mathbf{Q}_k = \begin{bmatrix} \sigma_{\theta,k}^2\,\mathbf{I}_3 & \mathbf{0}_{3\times 3} \\ \mathbf{0}_{3\times 3} & \sigma_{b,k}^2\,\mathbf{I}_3 \end{bmatrix}$$

> [!WARNING]
> **Rất hay nhầm khi tính $\sigma_{\theta,k}^2$ — cần phân biệt 2 đơn vị nhiễu con quay:**
> - Nếu bạn có **độ lệch chuẩn của từng mẫu đo rời rạc** $\sigma_g$ (đơn vị $\text{rad/s}$, đo trực tiếp khi đặt cảm biến đứng yên hoặc từ `gyro_noise_std_radps` trong mô phỏng): tích phân trong một bước nhân thêm $\Delta t$, nên phương sai góc cộng thêm là $\sigma_{\theta,k}^2 = (\sigma_g\,\Delta t)^2 = \sigma_g^2\,\Delta t^2$.
> - Nếu bạn đọc **mật độ nhiễu góc** (*Angle Random Walk*, $\sigma_{g,\text{cont}}$, đơn vị $\text{rad/s}/\sqrt{\text{Hz}}$) từ datasheet: khi đó $\sigma_g = \sigma_{g,\text{cont}} / \sqrt{\Delta t}$, nên $\sigma_{\theta,k}^2 = \sigma_{g,\text{cont}}^2\,\Delta t$.
> - Phần bước ngẫu nhiên của bias dùng mật độ trôi $\sigma_{bg}$ ($\text{rad/s}^2/\sqrt{\text{Hz}}$): $\sigma_{b,k}^2 = \sigma_{bg}^2\,\Delta t$.

---

### Đơn vị 3.8: Pha Cập nhật (Update), Nạp sai số (Inject) và Đặt lại (Reset)

**Ý chính:** Trong ESKF chuẩn (chưa tách nhánh), cả gia tốc kế và từ kế đều có chung cấu trúc phép đo: **một vector chuẩn cố định $\mathbf{v}_N$ trong hệ NED được quay sang hệ FRD**:

$$\mathbf{h}(\mathbf{q}) = \mathbf{R}_N^B(\mathbf{q})\,\mathbf{v}_N$$

- Với **gia tốc kế** (khi cảm biến không chịu gia tốc tuyến tính lớn, $\big|\,\|\mathbf{a}_{\text{FRD}}\|_2 - g\,\big| < \epsilon_a$): $\mathbf{v}_N = -\mathbf{g}_N = [0, 0, -g]^T$, nên dự đoán đo là $\hat{\mathbf{a}}_B = -\mathbf{R}_N^B(\mathbf{q})\,\mathbf{g}_N$.
- Với **từ kế** (đã qua Khối 2 hiệu chuẩn tĩnh): $\mathbf{v}_N = \mathbf{m}_N = [B_0\cos\delta_0, 0, B_0\sin\delta_0]^T$, nên dự đoán đo là $\hat{\mathbf{m}}_B = \mathbf{R}_N^B(\mathbf{q})\,\mathbf{m}_N$.

#### 1. Dẫn giải ma trận Jacobian đo $\mathbf{H}$ (chỉ mất 3 dòng!)

Đặt $\hat{\mathbf{y}}_B = \mathbf{R}_N^B(\mathbf{q})\,\mathbf{v}_N$ là giá trị đo dự đoán từ trạng thái danh định. Thay $\mathbf{R}_N^B(\mathbf{q}_t) \approx (\mathbf{I}_3 - [\delta\boldsymbol{\theta}]_\times)\,\mathbf{R}_N^B(\mathbf{q})$ vào mô hình đo:

$$\mathbf{h}(\mathbf{q}_t) \approx (\mathbf{I}_3 - [\delta\boldsymbol{\theta}]_\times)\,\hat{\mathbf{y}}_B = \hat{\mathbf{y}}_B - \delta\boldsymbol{\theta}\times\hat{\mathbf{y}}_B = \hat{\mathbf{y}}_B + \hat{\mathbf{y}}_B\times\delta\boldsymbol{\theta} = \hat{\mathbf{y}}_B + [\hat{\mathbf{y}}_B]_\times\,\delta\boldsymbol{\theta}$$

Vì phép đo không phụ thuộc trực tiếp vào $\delta\mathbf{b}_g$, ta thu được ngay ma trận Jacobian kích thước $3\times 6$:

$$\boxed{\mathbf{H} = \frac{\partial \mathbf{h}}{\partial \delta\mathbf{x}} = \begin{bmatrix} [\hat{\mathbf{y}}_B]_\times & \mathbf{0}_{3\times 3} \end{bmatrix}}$$

Cụ thể: $\mathbf{H}_a = \big[\,[\hat{\mathbf{a}}_B]_\times \;\; \mathbf{0}_{3\times 3}\,\big]$ cho gia tốc kế, và $\mathbf{H}_m = \big[\,[\hat{\mathbf{m}}_B]_\times \;\; \mathbf{0}_{3\times 3}\,\big]$ cho từ kế. Công thức ngắn gọn bất ngờ và chạy cực nhanh trên vi điều khiển!

#### 2. Tính phần dư, độ lợi Kalman và ước lượng sai số

Cho phép đo $\mathbf{z} \in \mathbb{R}^3$ (là $\mathbf{a}_{\text{FRD}}$ hoặc $\mathbf{m}_{\text{cal}}$) với ma trận hiệp phương sai nhiễu đo $\mathbf{R} \in \mathbb{R}^{3\times 3}$:

1. **Phần dư (Innovation):** $\mathbf{r} = \mathbf{z} - \hat{\mathbf{y}}_B \in \mathbb{R}^3$.
2. **Hiệp phương sai phần dư:** $\mathbf{S} = \mathbf{H}\,\mathbf{P}\,\mathbf{H}^T + \mathbf{R} \in \mathbb{R}^{3\times 3}$ (chỉ cần nghịch đảo ma trận $3\times 3$!).
3. **Độ lợi Kalman:** $\mathbf{K} = \mathbf{P}\,\mathbf{H}^T\,\mathbf{S}^{-1} \in \mathbb{R}^{6\times 3}$.
4. **Ước lượng trạng thái sai số:** $\delta\mathbf{x} = \begin{bmatrix} \delta\boldsymbol{\theta} \\ \delta\mathbf{b}_g \end{bmatrix} = \mathbf{K}\,\mathbf{r} \in \mathbb{R}^6$.
5. **Cập nhật hiệp phương sai (dạng Joseph):**
   $$\mathbf{P} \leftarrow (\mathbf{I}_6 - \mathbf{K}\mathbf{H})\,\mathbf{P}\,(\mathbf{I}_6 - \mathbf{K}\mathbf{H})^T + \mathbf{K}\,\mathbf{R}\,\mathbf{K}^T$$

> **Vì sao cập nhật tuần tự từng cảm biến?** Thay vì ghép gia tốc kế và từ kế thành vector 6 chiều (phải nghịch đảo ma trận $6\times 6$), ta cập nhật **lần lượt** gia tốc kế ($3\times 3$) rồi từ kế ($3\times 3$). Khi nhiễu hai cảm biến độc lập nhau, hai cách cho kết quả toán học giống hệt nhau, nhưng cách tuần tự **nhanh hơn nhiều trên MCU** và cho phép **bỏ qua riêng từng cảm biến** (bỏ qua gia tốc kế khi rung mạnh, hoặc bỏ qua/tách nhánh từ kế khi có nhiễu từ).

#### 3. Nạp sai số (Inject) và Đặt lại (Reset)

Sau khi có $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^T, \delta\mathbf{b}_g^T]^T$, ta "hấp thụ" sai số này vào trạng thái danh định rồi đưa sai số về $\mathbf{0}$:

$$\mathbf{q} \leftarrow \operatorname{normalize}\!\Big(\mathbf{q} \otimes \delta\mathbf{q}(\delta\boldsymbol{\theta})\Big), \qquad \mathbf{b}_g \leftarrow \mathbf{b}_g + \delta\mathbf{b}_g, \qquad \delta\mathbf{x} \leftarrow \mathbf{0}$$

*(Chú thích nâng cao: trong Joan Solà, bước Reset có thể biến đổi thêm $\mathbf{P} \leftarrow \mathbf{G}\mathbf{P}\mathbf{G}^T$ với $\mathbf{G} = \operatorname{diag}(\mathbf{I}_3 - \tfrac{1}{2}[\delta\boldsymbol{\theta}]_\times,\ \mathbf{I}_3)$. Vì ở $100\text{ Hz}$ sai số mỗi bước $\|\delta\boldsymbol{\theta}\|$ rất nhỏ, $\mathbf{G} \approx \mathbf{I}_6$ nên nhiều hệ thống nhúng giữ nguyên $\mathbf{P}$ sau dạng Joseph.)*

---

### Đơn vị 3.9: Khởi tạo, chỉnh tham số và giới hạn của ESKF chuẩn khi gặp nhiễu từ

#### a) Khởi tạo bộ lọc đúng cách

1. **Khởi tạo bias $\mathbf{b}_{g,0}$:** Giữ cảm biến đứng yên khoảng 2–5 giây lúc bật nguồn, lấy trung bình $\boldsymbol{\omega}_{\text{FRD}}$ làm $\mathbf{b}_{g,0}$ (Khối 1). Đặt trạng thái ban đầu $\mathbf{b}_g = \mathbf{0}$ (phần dư bias trôi chậm sẽ do ESKF tiếp tục ước lượng).
2. **Khởi tạo định hướng $\mathbf{q}_0$:** Từ trung bình gia tốc kế và từ kế đã hiệu chuẩn lúc đứng yên, tính $(\phi_0, \theta_0, \psi_0)$ bằng công thức Giai đoạn 1 (Đơn vị 1.4–1.5), rồi đổi sang $\mathbf{q}_0$.
3. **Khởi tạo $\mathbf{P}_0$:** Chọn đường chéo phản ánh sai số ban đầu, ví dụ $\sigma_{\theta,0} \approx 3^\circ\text{–}5^\circ$ ($0.05\text{–}0.09\text{ rad}$) và $\sigma_{b,0} \approx 0.02\text{ rad/s}$. Không đặt $\mathbf{P}_0 = \mathbf{0}$ (bộ lọc sẽ tự tin tuyệt đối và bỏ qua mọi phép đo).

#### b) Nguyên tắc chỉnh tham số $\mathbf{Q}$ và $\mathbf{R}$

| Tình huống điều chỉnh | Hiệu ứng quan sát được |
| :--- | :--- |
| Tăng $\mathbf{R}_a$ hoặc $\mathbf{R}_m$ (hoặc giảm $\mathbf{Q}$) | Góc đầu ra **mượt hơn**, bám theo con quay nhiều hơn, nhưng phản ứng chậm khi hiệu chỉnh trôi |
| Giảm $\mathbf{R}_a$ hoặc $\mathbf{R}_m$ (hoặc tăng $\mathbf{Q}$) | Bám theo gia tốc kế / từ kế nhanh hơn, nhưng **nhiễu rung lớn hơn** |
| Tăng $\sigma_{bg}$ quá lớn | Ước lượng bias $\hat{\mathbf{b}}_g$ dao động theo nhiễu đo thay vì hội tụ đều |

> [!TIP]
> **Không đoán mò $\mathbf{Q}, \mathbf{R}$:** Luôn bắt đầu từ **độ lệch chuẩn đo thực tế** khi cảm biến đặt yên trên bàn (phương sai $\sigma^2$), sau đó chỉ tăng nhẹ $\mathbf{R}_a, \mathbf{R}_m$ để tạo biên an toàn chống rung nhẹ.

#### c) Hạn chế chí mạng của ESKF chuẩn (kết quả mô phỏng trên 4 kịch bản)

Chạy chính bộ lọc ESKF gộp ở Đơn vị 3.7–3.8 (đã qua hiệu chuẩn Ellipsoid từ Giai đoạn 2, $\mathbf{R}_m$ cố định) trên 4 kịch bản giả lập ở $100\text{ Hz}$ của `python_sim/data_generator.py` (`seed=123`, $\mathbf{b}_g$ thật $= [0.012, -0.009, 0.015]\text{ rad/s}$, khởi tạo $\mathbf{b}_g = \mathbf{0}$):

| Kịch bản (`data_generator.py`) | RMSE Roll / Pitch / Yaw | Sai số cực đại Roll / Pitch / Yaw | $\hat{\mathbf{b}}_g$ cuối ($\text{rad/s}$) | Đánh giá so với chỉ tiêu |
| :--- | :---: | :---: | :---: | :--- |
| `static_clean` | $0.03^\circ / 0.03^\circ / 0.04^\circ$ | $0.18^\circ / 0.13^\circ / 0.49^\circ$ | $[0.0120,\ -0.0090,\ 0.0151]$ | **Rất tốt**, tự tìm đúng bias |
| `rotation_0_360` | $0.03^\circ / 0.03^\circ / 0.05^\circ$ | $0.18^\circ / 0.13^\circ / 0.49^\circ$ | $[0.0120,\ -0.0090,\ 0.0151]$ | **Rất tốt** trong vùng sạch nhiễu |
| `transient_disturbance` (nhiễu 10 s) | $4.73^\circ / 2.01^\circ / 26.14^\circ$ | **$8.85^\circ / 3.93^\circ / 60.29^\circ$** | $[0.0192,\ -0.0129,\ -0.0078]$ | **Hỏng hoàn toàn** (vượt xa $2.5^\circ$ và $0.5^\circ$) |
| `prolonged_disturbance` (nhiễu 28 s) | $1.84^\circ / 1.69^\circ / 26.50^\circ$ | **$3.07^\circ / 2.90^\circ / 34.03^\circ$** | $[0.0171,\ -0.0067,\ 0.0438]$ | **Hỏng hoàn toàn** + làm hỏng cả $\hat{\mathbf{b}}_g$ |

**Ba bài học lớn nhìn thấy trực tiếp từ bảng trên:**

1. Trong môi trường sạch nhiễu, ESKF chuẩn hoạt động xuất sắc và **tự hội tụ bias chính xác tới $10^{-4}\text{ rad/s}$**.
2. Ngay khi gặp nhiễu từ cục bộ, vì $\mathbf{R}_m$ cố định nên bộ lọc vẫn tin từ kế và bị kéo lệch Yaw tới **$60^\circ$**.
3. **Lan truyền chéo (Cross-coupling):** Do ma trận $\mathbf{H}_m = \big[[\hat{\mathbf{m}}_B]_\times,\ \mathbf{0}\big]$ cập nhật đồng thời cả 3 trục quay, thành phần thẳng đứng của nhiễu từ **kéo lệch cả Roll tới $8.85^\circ$ và Pitch tới $3.93^\circ$** (vượt xa chỉ tiêu $< 0.5^\circ$), đồng thời **làm nhiễm bẩn luôn ước lượng bias con quay**.

Đây chính là lý do dự án cần **Giai đoạn 4**: Khối 3 (giám sát nhiễu & phóng đại $\mathbf{R}_{\text{eff}}$) và Khối 4 nâng cấp (cập nhật tách nhánh).

---

## 5. Thực hành gắn với mã nguồn dự án

Chạy các đoạn code sau từ thư mục gốc dự án `NCKH/` để tự tay kiểm chứng từng nấc thang.

**Bài thực hành 1: So sánh 1D — Con quay thuần, Gia tốc kế thuần, Bộ lọc bù và Kalman 2 trạng thái.**

```python
import numpy as np

rng = np.random.default_rng(42)
dt, N = 0.01, 2000
t = np.arange(N) * dt
theta_true = np.deg2rad(20.0) * np.sin(0.5 * t)
omega_true = np.deg2rad(20.0) * 0.5 * np.cos(0.5 * t)
bias_true = 0.02  # rad/s

omega_meas = omega_true + bias_true + rng.normal(0.0, 0.005, N)
theta_acc = theta_true + rng.normal(0.0, np.deg2rad(2.0), N)

th_gyro, th_comp, th_kf = np.zeros(N), np.zeros(N), np.zeros(N)
x = np.array([0.0, 0.0])                    # [theta, b_g]
P = np.diag([0.1**2, 0.05**2])
F = np.array([[1.0, -dt], [0.0, 1.0]])
B = np.array([dt, 0.0])
H = np.array([[1.0, 0.0]])
Q = np.diag([(0.005 * dt)**2, (1e-4 * np.sqrt(dt))**2])
R = np.deg2rad(2.0)**2

for k in range(1, N):
    th_gyro[k] = th_gyro[k - 1] + omega_meas[k] * dt
    th_comp[k] = 0.98 * (th_comp[k - 1] + omega_meas[k] * dt) + 0.02 * theta_acc[k]
    x = F @ x + B * omega_meas[k]
    P = F @ P @ F.T + Q
    r = theta_acc[k] - (H @ x)[0]
    S = (H @ P @ H.T)[0, 0] + R
    K = (P @ H.T)[:, 0] / S
    x = x + K * r
    I_KH = np.eye(2) - np.outer(K, H[0])
    P = I_KH @ P @ I_KH.T + np.outer(K, K) * R
    th_kf[k] = x[0]

rmse = lambda a: np.rad2deg(np.sqrt(np.mean((a - theta_true)**2)))
print(f"RMSE (deg) | Gyro: {rmse(th_gyro):.2f} | Accel: {rmse(theta_acc):.2f} | Comp: {rmse(th_comp):.2f} | KF: {rmse(th_kf):.2f}")
print(f"Bias ước lượng: {x[1]:.4f} rad/s (thật: {bias_true} rad/s)")
```

**Bài thực hành 2: Kiểm chứng công thức Jacobian $\mathbf{H} = [\hat{\mathbf{y}}_B]_\times$ bằng sai phân hữu hạn.**

```python
import numpy as np
from python_sim.math_utils import euler_zyx_to_quaternion, normalize_quaternion, quaternion_to_rotmat

def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], dtype=float)

def quat_mul(p, q):
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw*qw - px*qx - py*qy - pz*qz, pw*qx + px*qw + py*qz - pz*qy,
        pw*qy - px*qz + py*qw + pz*qx, pw*qz + px*qy - py*qx + pz*qw,
    ])

def dq_small(dtheta):
    return normalize_quaternion(np.array([1.0, 0.5*dtheta[0], 0.5*dtheta[1], 0.5*dtheta[2]]))

q0 = euler_zyx_to_quaternion(0.25, -0.35, 1.1)
g_ned = np.array([0.0, 0.0, 9.80665])
h_acc = lambda q: -quaternion_to_rotmat(q).T @ g_ned

eps = 1e-7
H_num = np.column_stack([(h_acc(quat_mul(q0, dq_small(e))) - h_acc(quat_mul(q0, dq_small(-e)))) / (2*eps)
                         for e in eps * np.eye(3)])
H_ana = skew(h_acc(q0))
print("Sai khác lớn nhất giữa Jacobian giải tích và sai phân số:", np.max(np.abs(H_num - H_ana)))
```

Kỳ vọng sai khác cỡ $10^{-8}$ — chứng minh dấu cộng trong $[\hat{\mathbf{a}}_B]_\times$ là hoàn toàn chính xác.

**Bài thực hành 3: Tự nghiệm vai trò của $R$.** Trong Bài thực hành 1, thử nhân `R` lên `100` lần rồi chia `R` xuống `100` lần. Quan sát RMSE, độ mượt của `th_kf` và tốc độ hội tụ của `x[1]` (bias).

**Bài thực hành 4: Kiểm chứng ESKF chuẩn trên `data_generator.py`.** Viết một hàm chạy ESKF 6 trạng thái theo Đơn vị 3.7–3.8 trên hai kịch bản `rotation_0_360` và `transient_disturbance` (sau khi hiệu chuẩn bằng `ellipsoid_calibration.py`). In ra RMSE và sai số cực đại của Roll, Pitch, Yaw rồi đối chiếu với bảng ở Đơn vị 3.9.

---

## 6. Câu hỏi tự kiểm tra

1. Trong bộ lọc bù $\hat{\theta}_k = 0.98(\hat{\theta}_{k-1} + \omega_k\Delta t) + 0.02\,\theta_{\text{acc},k}$, nếu tăng hệ số từ $0.98$ lên $0.995$, kết quả mượt hơn hay nhiễu hơn? Thời gian khử trôi nhanh hơn hay chậm hơn?
2. Tại sao sau Pha Dự đoán thì phương sai $P$ luôn tăng, còn sau Pha Cập nhật thì $P$ luôn giảm?
3. Giả sử tại một bước thời gian, ta tăng ma trận $\mathbf{R}_m$ lên 1000 lần. Độ lợi Kalman $\mathbf{K}_m$ thay đổi như thế nào, và bộ lọc khi đó tin vào cảm biến nào?
4. Không có cảm biến nào đo trực tiếp bias con quay $\mathbf{b}_g$. Vậy nhờ đâu bộ lọc Kalman vẫn ước lượng được $\mathbf{b}_g$?
5. Nêu hai lý do chính khiến dự án dùng ESKF (6 trạng thái sai số) thay vì EKF trực tiếp trên Quaternion (7 trạng thái).
6. Trong ESKF, vì sao sau bước cập nhật gia tốc kế và từ kế, ta phải nạp $\delta\mathbf{x}$ vào $(\mathbf{q}, \mathbf{b}_g)$ rồi đặt lại $\delta\mathbf{x} \leftarrow \mathbf{0}$?
7. Vì sao trong ESKF chuẩn (gộp), nhiễu từ cục bộ không chỉ làm sai Yaw mà còn làm sai cả Roll và Pitch?

<details>
<summary>Đáp án gợi ý</summary>

1. Kết quả **mượt hơn** (lọc rung từ gia tốc kế mạnh hơn), nhưng thời gian khử trôi **chậm hơn** (hằng số thời gian $\tau$ tăng từ $0.49\text{ s}$ lên $1.99\text{ s}$, và sai số kéo lệch do bias tăng gấp 4 lần).
2. Pha Dự đoán cộng thêm nhiễu quá trình $Q$ do tích phân con quay nên bất định tăng. Pha Cập nhật bổ sung thêm thông tin độc lập từ cảm biến đo ngoài nên bất định giảm.
3. Khi $\mathbf{R}_m$ rất lớn, $\mathbf{S}_m = \mathbf{H}_m\mathbf{P}\mathbf{H}_m^T + \mathbf{R}_m$ rất lớn, nên $\mathbf{K}_m \approx \mathbf{0}$. Bộ lọc gần như bỏ qua phép đo từ kế và duy trì góc theo dự đoán của con quay.
4. Nhờ **tương quan chéo** giữa sai số góc và sai số bias trong ma trận hiệp phương sai $\mathbf{P}$ (sinh ra từ khối $-\mathbf{I}_3\Delta t$ trong $\mathbf{F}_k$). Khi phép đo phát hiện góc dự đoán liên tục lệch một chiều so với thực tế, cột tương ứng của $\mathbf{K}$ sẽ điều chỉnh $\mathbf{b}_g$.
5. (1) Tránh dư chiều và suy biến hạng của hiệp phương sai $4\times 4$ do ràng buộc $\|\mathbf{q}\|=1$; (2) tuyến tính hóa cực kỳ chính xác quanh $\delta\boldsymbol{\theta} \approx \mathbf{0}$ và phép nhân $\mathbf{q}\otimes\delta\mathbf{q}$ bảo toàn tự nhiên $\|\mathbf{q}\|=1$ cùng Jacobian cực gọn $[\hat{\mathbf{y}}_B]_\times$.
6. Để trạng thái danh định $(\mathbf{q}, \mathbf{b}_g)$ luôn giữ ước lượng tốt nhất hiện có và trạng thái sai số $\delta\boldsymbol{\theta}$ luôn nằm rất gần $\mathbf{0}$ — điều kiện bắt buộc để các xấp xỉ góc nhỏ ($\delta\mathbf{q} \approx [1, \tfrac{1}{2}\delta\boldsymbol{\theta}]^T$ và Jacobian) luôn đúng ở bước tiếp theo.
7. Vì ma trận Jacobian từ kế $\mathbf{H}_m = \big[[\hat{\mathbf{m}}_B]_\times,\ \mathbf{0}\big]$ nhạy với cả 3 trục quay (đặc biệt do từ trường Trái Đất có góc nghiêng $\delta_0 \ne 0$). Phần dư từ trường theo phương đứng hoặc phương lệch gây ra vector $\delta\boldsymbol{\theta}$ có thành phần khác 0 ở cả Roll và Pitch, rồi được nạp thẳng vào $\mathbf{q}$.

</details>

---

## 7. Tóm lược nội dung

**Những điều cốt lõi cần nhớ:**

1. **Bộ lọc bù 1D** đặt nền tảng trực giác: tin con quay trong ngắn hạn, tin gia tốc kế trong dài hạn. Tuy nhiên nó không ước lượng được bias và trọng số $\alpha$ bị cố định.
2. **Bộ lọc Kalman** theo dõi đồng thời ước lượng $\hat{\mathbf{x}}$ và độ bất định $\mathbf{P}$, lặp vòng **Dự đoán (Predict)** $\to$ **Cập nhật (Update)**.
3. **4 ma trận cốt lõi:** $\mathbf{P}$ (bất định trạng thái), $\mathbf{Q}$ (nhiễu quá trình/con quay), $\mathbf{R}$ (nhiễu đo), $\mathbf{K}$ (độ lợi tự động cân bằng). **$\mathbf{R}$ càng lớn thì $\mathbf{K}$ càng nhỏ** — bộ lọc càng ít tin phép đo đó.
4. **Cơ chế tự học bias:** Khối $-\mathbf{I}_3\Delta t$ trong $\mathbf{F}_k$ tạo tương quan chéo giữa góc và bias trong $\mathbf{P}$, cho phép bộ lọc hiệu chỉnh $\mathbf{b}_g$ từ phần dư góc.
5. **Dạng Joseph** cho cập nhật $\mathbf{P}$ giúp giữ tính đối xứng và xác định dương khi tính bằng số thực `float` trên vi điều khiển.
6. **EKF** xử lý hệ phi tuyến bằng cách tuyến tính hóa quanh ước lượng hiện tại qua ma trận Jacobian $\mathbf{F}_k, \mathbf{H}_k$; nhưng EKF trực tiếp trên Quaternion 4 chiều bị dư chiều và dễ suy biến.
7. **ESKF** tách trạng thái danh định 7 chiều $(\mathbf{q}, \mathbf{b}_g)$ và trạng thái sai số 6 chiều $(\delta\boldsymbol{\theta}, \delta\mathbf{b}_g)$, vận hành theo chu trình 4 bước **Predict $\to$ Update $\to$ Inject $\to$ Reset**.
8. **Jacobian đo của ESKF cực gọn:** Cả gia tốc kế ($\hat{\mathbf{a}}_B = -\mathbf{R}_N^B\mathbf{g}_N$) và từ kế ($\hat{\mathbf{m}}_B = \mathbf{R}_N^B\mathbf{m}_N$) đều có $\mathbf{H} = \big[[\hat{\mathbf{y}}_B]_\times,\ \mathbf{0}_{3\times 3}\big]$. Cập nhật tuần tự giúp chỉ cần nghịch đảo ma trận $3\times 3$.
9. **Chú ý đơn vị $\mathbf{Q}_k$:** Với độ lệch chuẩn mẫu rời rạc $\sigma_g$ ($\text{rad/s}$), phương sai góc mỗi bước là $\sigma_g^2\Delta t^2$; với mật độ nhiễu liên tục $\sigma_{g,\text{cont}}$ ($\text{rad/s}/\sqrt{\text{Hz}}$), phương sai là $\sigma_{g,\text{cont}}^2\Delta t$.
10. **Giới hạn của ESKF chuẩn:** Rất chính xác khi sạch nhiễu (RMSE $< 0.1^\circ$ trên mô phỏng), nhưng khi có nhiễu từ cục bộ, $\mathbf{R}_m$ cố định làm lệch nặng góc Yaw và **lan truyền chéo sang làm lệch cả Roll và Pitch** cùng bias con quay.

**Bảng công thức tra nhanh (ESKF chuẩn — 6 trạng thái sai số):**

| Bước | Công thức |
| :--- | :--- |
| Trạng thái danh định & sai số | $\mathbf{x} = [\mathbf{q}^T, \mathbf{b}_g^T]^T \in \mathbb{R}^7$, $\quad \delta\mathbf{x} = [\delta\boldsymbol{\theta}^T, \delta\mathbf{b}_g^T]^T \in \mathbb{R}^6$ |
| Predict danh định | $\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_{\text{FRD}} - \mathbf{b}_g$, $\quad \mathbf{q} \leftarrow \operatorname{norm}(\mathbf{q}\otimes\delta\mathbf{q}(\hat{\boldsymbol{\omega}}\Delta t))$ |
| Ma trận chuyển trạng thái $\mathbf{F}_k$ | $\mathbf{F}_k = \begin{bmatrix} \mathbf{I}_3 - [\hat{\boldsymbol{\omega}}]_\times\Delta t & -\mathbf{I}_3\Delta t \\ \mathbf{0}_{3\times 3} & \mathbf{I}_3 \end{bmatrix}$ |
| Predict hiệp phương sai | $\mathbf{P} \leftarrow \mathbf{F}_k\mathbf{P}\mathbf{F}_k^T + \mathbf{Q}_k$ |
| Dự đoán đo & Jacobian | $\hat{\mathbf{a}}_B = -\mathbf{R}_N^B(\mathbf{q})\mathbf{g}_N$, $\quad \hat{\mathbf{m}}_B = \mathbf{R}_N^B(\mathbf{q})\mathbf{m}_N$, $\quad \mathbf{H} = \big[[\hat{\mathbf{y}}_B]_\times,\ \mathbf{0}_{3\times 3}\big]$ |
| Update Kalman | $\mathbf{r} = \mathbf{z} - \hat{\mathbf{y}}_B$, $\quad \mathbf{S} = \mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R}$, $\quad \mathbf{K} = \mathbf{P}\mathbf{H}^T\mathbf{S}^{-1}$, $\quad \delta\mathbf{x} = \mathbf{K}\mathbf{r}$ |
| Update hiệp phương sai (Joseph) | $\mathbf{P} \leftarrow (\mathbf{I}_6 - \mathbf{K}\mathbf{H})\mathbf{P}(\mathbf{I}_6 - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$ |
| Inject & Reset | $\mathbf{q} \leftarrow \operatorname{norm}(\mathbf{q}\otimes\delta\mathbf{q}(\delta\boldsymbol{\theta}))$, $\quad \mathbf{b}_g \leftarrow \mathbf{b}_g + \delta\mathbf{b}_g$, $\quad \delta\mathbf{x} \leftarrow \mathbf{0}$ |

**Tài liệu tham khảo cho giai đoạn này:**

- Joan Solà, *Quaternion kinematics for the error-state Kalman filter*, `arXiv:1711.02508` (2017) — tài liệu trực tiếp cho toàn bộ phần ESKF ở Đơn vị 3.6–3.8 (đọc Chương 1–5).
- Roger Labbe, *Kalman and Bayesian Filters in Python* (sách mã nguồn mở trên GitHub) và trang *kalmanfilter.net* — phù hợp nhất cho Nấc 2 (Kalman tuyến tính 1D và nhiều chiều).
- Dan Simon, *Optimal State Estimation: Kalman, $H_\infty$, and Nonlinear Approaches*, John Wiley & Sons (2006) — giáo trình nền tảng về EKF và dạng Joseph.
- R. E. Kalman, *A new approach to linear filtering and prediction problems*, ASME Journal of Basic Engineering (1960) — bài báo gốc của bộ lọc Kalman.

**Chuẩn bị cho Giai đoạn 4:** Bạn đã xây dựng xong toàn bộ động cơ ESKF chuẩn và thấy rõ hai điểm yếu của nó khi gặp nhiễu từ cục bộ (lệch Yaw và lan truyền chéo sang Roll/Pitch). Ở Giai đoạn 4, ta sẽ lắp thêm **hai cơ chế cốt lõi của đề tài** ngay vào bộ khung ESKF này: (1) Khối 3 giám sát nhiễu từ qua bộ ba $(e_B, e_\delta, d_M^2)$ để phóng đại $\mathbf{R}_{\text{eff}}$ theo quy luật suy giảm mũ mượt; và (2) đổi sai số góc sang hệ NED ($\delta\boldsymbol{\theta}^{(N)} = \mathbf{R}_B^N\delta\boldsymbol{\theta}$) để **tách nhánh hoàn toàn** — chỉ cho từ kế chỉnh trục $Z_N$ (Yaw), cắt đứt lan truyền sang Roll và Pitch.
