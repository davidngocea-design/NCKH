# GIAI ĐOẠN 4: KHÁNG NHIỄU TỪ CỤC BỘ VÀ BỘ LỌC TÁCH NHÁNH

> Thuộc lộ trình tự học: [`docs/LO_TRINH_HOC.md`](../LO_TRINH_HOC.md) (Giai đoạn 4).
> Thời lượng gợi ý: 5–7 ngày.
> Giai đoạn trước: [Giai đoạn 3, Từ bộ lọc đơn giản đến bộ lọc Kalman (EKF/ESKF)](GIAI_DOAN_3_BO_LOC_KALMAN_VA_ESKF.md).
> Giai đoạn tiếp theo: Giai đoạn 5, Chuyển thuật toán từ Python sang vi điều khiển C/C++.

---

## 1. Sơ lược mục tiêu của tài liệu

Học xong tài liệu này, bạn sẽ nắm chắc **hai đóng góp kỹ thuật cốt lõi nhất của đề tài NCKH** để vừa cài đặt đúng trên Python/MCU, vừa tự tin trả lời hội đồng bảo vệ:

1. **Giải thích rõ vì sao cần đủ 3 chỉ số giám sát nhiễu từ động** ($e_B$, $e_\delta$, $d_M^2$) — chỉ ra được tình huống cụ thể mà từng chỉ số riêng lẻ bị đánh lừa.
2. **Hiểu và thiết kế đúng cơ chế thích nghi $\mathbf{R}_{\text{eff},k} = \alpha_k\mathbf{R}_{m,0}$** theo quy luật suy giảm mũ mượt, biết cách chọn trần $\alpha_{\text{cap}}$, ngưỡng ngắt $\alpha_{\max}$ và hằng số thời gian $\tau$ để vừa khóa nhiễu tức thì vừa không gây nhảy bậc Yaw khi thoát vùng nhiễu.
3. **Giải thích bằng toán học hiện tượng lan truyền chéo (cross-coupling)** từ từ kế sang góc Roll và Pitch ở các bộ lọc thông thường.
4. **Cài đặt được cơ chế tách nhánh (Decoupled ESKF):** nhánh gia tốc kế chỉ hiệu chỉnh Roll/Pitch, nhánh từ kế chỉ hiệu chỉnh góc Yaw quanh trục thẳng đứng $Z_N$ (và thành phần bias tương ứng).
5. **Đọc hiểu kết quả thí nghiệm tách thành phần (Ablation Study)** và giải thích trung thực giới hạn vật lý của phương pháp trước các câu hỏi phản biện.

---

## 2. Kiến thức cần nắm trước khi vào nội dung chính

### 2.1. Từ Giai đoạn 1, 2 và 3 (bắt buộc)

| Kiến thức | Vì sao cần ở Giai đoạn 4 | Xem lại |
| :--- | :--- | :--- |
| Từ trường chuẩn $\mathbf{m}_N = [B_0\cos\delta_0, 0, B_0\sin\delta_0]^T$, công thức tính Yaw có bù nghiêng | Tính chỉ số $e_B, e_\delta$ và phần dư góc hướng $r_\psi$ | Giai đoạn 1, Đơn vị 1.5 |
| Hiệu chuẩn tĩnh $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ | Khối 3 yêu cầu đầu vào đã nằm trên mặt cầu chuẩn bán kính $B_0$ | Giai đoạn 2, Đơn vị 2.7 |
| Vai trò của $\mathbf{R}$ trong bộ lọc Kalman ($\mathbf{R} \to \infty \Rightarrow \mathbf{K} \to \mathbf{0}$) | Nền tảng của cơ chế phóng đại $\mathbf{R}_{\text{eff},k}$ | Giai đoạn 3, Đơn vị 3.3 |
| Trạng thái sai số $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^T, \delta\mathbf{b}_g^T]^T$, phần dư $\mathbf{r}_m$, hiệp phương sai $\mathbf{S}_m$, dạng Joseph | Tính $d_M^2$ và nâng cấp pha Cập nhật thành bản tách nhánh | Giai đoạn 3, Đơn vị 3.6–3.8 |

### 2.2. Kiến thức toán và xác suất bổ sung

| Kiến thức | Mức độ cần biết | Tự kiểm tra nhanh |
| :--- | :--- | :--- |
| **Phân phối Chi-bình phương ($\chi^2_n$)** | Nếu $\mathbf{r} \sim \mathcal{N}(\mathbf{0}, \mathbf{S})$ trong $\mathbb{R}^n$ thì $\mathbf{r}^T\mathbf{S}^{-1}\mathbf{r}$ tuân theo phân phối $\chi^2$ với $n$ bậc tự do | Với $n = 1$, $r^2/\sigma^2 > 9$ tương ứng với độ lệch bao nhiêu $\sigma$? |
| **Ma trận chiếu trực giao** | Chiếu vector lên trục $\mathbf{e}_3 = [0, 0, 1]^T$: $\mathbf{P}_z = \mathbf{e}_3\mathbf{e}_3^T = \operatorname{diag}(0, 0, 1)$ giữ thành phần $z$, triệt tiêu $x, y$ | Tính $\operatorname{diag}(0, 0, 1)\,[a, b, c]^T$? |
| **Đổi hệ trục cho phép chiếu** | Biến đổi một phép quay nhỏ từ hệ thân sang hệ NED: $\delta\boldsymbol{\theta}^{(N)} = \mathbf{R}_B^N\,\delta\boldsymbol{\theta}^{(B)}$ | Nếu giữ chỉ trục $Z_N$ trong hệ NED rồi đổi lại về hệ thân thì nhân thêm ma trận nào? |
| **Suy giảm mũ** $y(t) = y_0\,e^{-t/\tau}$ | Sau mỗi khoảng thời gian $\tau$, giá trị giảm đi $e \approx 2.718$ lần (còn $\approx 36.8\%$) | Để giảm 10 lần ($e^{-t/\tau} = 0.1$) cần bao nhiêu $\tau$? |

<details>
<summary>Đáp án tự kiểm tra</summary>

- $r^2/\sigma^2 > 9 \iff |r| > 3\sigma$ (xác suất vượt ngưỡng chỉ khoảng $0.27\%$ nếu không có nhiễu).
- $[0, 0, c]^T$.
- Nhân trái với $\mathbf{R}_N^B = (\mathbf{R}_B^N)^T$: kết hợp thành $\mathbf{P}_z^{(B)} = \mathbf{R}_N^B\,\operatorname{diag}(0, 0, 1)\,\mathbf{R}_B^N$.
- $t = \tau\ln(10) \approx 2.30\,\tau$. Với $\tau = 2\text{ s}$, cần khoảng $4.6\text{ s}$ để giảm 10 lần.

</details>

---

## 3. Vai trò của Giai đoạn 4 trong toàn bộ dự án

Giai đoạn 4 chính là **"trái tim" của đề tài NCKH**: kết hợp **Khối 3** (Giám sát & từ chối nhiễu từ động) và phần nâng cấp **Khối 4** (Decoupled ESKF) để giải quyết trọn vẹn hai hạn chế đã phơi bày ở cuối Giai đoạn 3.

```mermaid
flowchart LR
    K2["Khối 2: m_cal (uT, FRD)"]
    K3A["Khối 3a: Tính e_B, e_delta, d_M^2"]
    K3B["Khối 3b: Cập nhật alpha_k (suy giảm mũ) và R_eff"]
    GATE{"alpha_k > alpha_max?"}
    SKIP["Tạm ngắt từ kế (giữ Yaw bằng Gyro)"]
    K4M["Khối 4 (Nhánh từ kế): Chỉ sửa Yaw quanh Z_N"]
    K4A["Khối 4 (Nhánh gia tốc kế): Chỉ sửa Roll/Pitch"]
    OUT["q, b_g -> Roll, Pitch, Yaw ổn định"]

    K2 --> K3A --> K3B --> GATE
    GATE -- "Có (nhiễu mạnh)" --> SKIP --> OUT
    GATE -- "Không" --> K4M --> OUT
    K4A --> OUT
```

| Thành phần dự án | Dùng kiến thức nào của Giai đoạn 4 |
| :--- | :--- |
| **Chỉ tiêu đề cương (Mục 3.3)** | Đưa $\text{RMSE}_\psi$ khi có nhiễu từ từ $> 26^\circ$ (ESKF chuẩn) xuống $< 2.5^\circ$, và độ lệch Roll/Pitch từ $\approx 8.8^\circ$ xuống $< 0.5^\circ$ |
| **Giai đoạn 2 của Lộ trình thực hiện** | Cài đặt Khối 3, Khối 4 và chạy **thí nghiệm tách thành phần (Ablation Study)** so sánh 4 biến thể bộ lọc trên 4 kịch bản |
| **Kịch bản 3 & 4 trên bàn xoay** | Kịch bản 3 kiểm chứng phát hiện nhiễu và phục hồi mượt $\tau$; Kịch bản 4 kiểm chứng giữ bám Yaw bằng con quay khi nhiễu kéo dài mà không làm lệch Roll/Pitch |
| **Bảo vệ trước hội đồng** | Phần lớn câu hỏi phản biện xoay quanh cách chọn ngưỡng $\gamma, \tau$, vai trò từng chỉ số và lý do tách nhánh (Đơn vị 4.8–4.9) |

---

## 4. Nội dung chính

Phần này gồm **9 đơn vị kiến thức**:

| Đơn vị | Tên | Câu hỏi trả lời |
| :---: | :--- | :--- |
| 4.1 | Phân loại nhiễu từ cục bộ và kiến trúc 3 lớp bảo vệ | Nhiễu từ trong thực tế có những dạng nguy hiểm nào? |
| 4.2 | Chỉ số 1 & 2: Độ lệch biên độ $e_B$ và góc nghiêng từ $e_\delta$ | Làm sao phát hiện nhiễu chỉ từ bất biến vật lý của Trái Đất? |
| 4.3 | Chỉ số 3: Khoảng cách Mahalanobis $d_M^2$ và ngưỡng $\chi^2$ | Làm sao bắt được nhiễu xoay ngang dù $B_0$ và $\delta_0$ không đổi? |
| 4.4 | Phóng đại $\mathbf{R}_{\text{eff}}$, suy giảm mũ mượt và trần $\alpha_{\text{cap}}$ | Làm sao khóa nhiễu tức thì nhưng phục hồi không bị giật góc Yaw? |
| 4.5 | Giải phẫu hiện tượng lan truyền chéo (Cross-coupling) | Chính xác vì sao nhiễu từ lại kéo lệch Roll và Pitch? |
| 4.6 | Cơ chế cập nhật tách nhánh (Decoupled ESKF) | Làm sao đảm bảo toán học rằng từ kế không bao giờ chạm vào Roll/Pitch? |
| 4.7 | Luồng thuật toán hoàn chỉnh Khối 1 $\to$ Khối 4 ở $100\text{ Hz}$ | Ghép tất cả các bước lại theo đúng thứ tự như thế nào? |
| 4.8 | Thí nghiệm tách thành phần (Ablation Study) trên mô phỏng | Bằng chứng định lượng cho từng khối đóng góp gì? |
| 4.9 | Chỉnh tham số, giới hạn vật lý và trả lời câu hỏi hội đồng | Chọn $\gamma, c, \tau, \alpha_{\text{cap}}$ ra sao và giới hạn thật của hệ là gì? |

---

### Đơn vị 4.1: Phân loại nhiễu từ cục bộ và kiến trúc 3 lớp bảo vệ

**Ý chính:** Sau Khối 2 (hiệu chuẩn tĩnh), từ trường đo được trong hệ FRD có dạng:

$$\mathbf{m}_{\text{cal}} = \mathbf{R}_N^B(\mathbf{q})\,\big(\mathbf{m}_N + \mathbf{d}_N(t)\big) + \tilde{\boldsymbol{\eta}}_m$$

trong đó $\mathbf{d}_N(t)$ là **vector nhiễu từ cục bộ** phát sinh từ nam châm, kết cấu thép, động cơ điện hay dây mang dòng lớn gần cảm biến.

Trong thực tế, $\mathbf{d}_N(t)$ gây ra **3 tình huống khó** khác nhau:

| Dạng nhiễu từ | Đặc điểm vật lý | Điểm yếu nếu chỉ dùng 1 bộ phát hiện |
| :--- | :--- | :--- |
| **1. Nhiễu thay đổi cường độ** | Đưa nam châm/khối sắt lại gần làm $\|\mathbf{m}_{\text{cal}}\|_2 \ne B_0$ | Dễ bắt bằng biên độ $e_B$ |
| **2. Nhiễu đổi phương đứng nhưng giữ gần đúng $B_0$** | Vector tổng $\mathbf{m}_N + \mathbf{d}_N$ có độ dài tình cờ gần bằng $B_0$, nhưng chúi sâu hơn hoặc ngóc lên so với $\delta_0$ | **Đánh lừa được $e_B$**, cần góc nghiêng từ $e_\delta$ |
| **3. Nhiễu xoay ngang giữ nguyên cả $B_0$ và $\delta_0$** | Thành phần ngang bị xoay lệch góc (ví dụ $40^\circ$) trong khi độ lớn và thành phần đứng hầu như không đổi | **Đánh lừa cả $e_B$ lẫn $e_\delta$**, cần so sánh với dự đoán của con quay qua $d_M^2$ |

Ngược lại, nếu **chỉ dùng $d_M^2$** mà bỏ qua $e_B$ và $e_\delta$, hệ thống dễ mắc **bẫy trôi chậm / tự khóa**: nếu nhiễu tăng rất từ từ hoặc bộ lọc khởi động ngay trong vùng nhiễu, ước lượng Yaw của bộ lọc bị kéo lệch theo nhiễu khiến phần dư $\mathbf{r}_m$ trở nên nhỏ và $d_M^2$ báo "bình thường".

Vì vậy, Khối 3 kết hợp **cả 2 bất biến vật lý tuyệt đối ($e_B, e_\delta$) lẫn 1 kiểm định thống kê động ($d_M^2$)**.

---

### Đơn vị 4.2: Chỉ số 1 & 2 — Độ lệch biên độ $e_B$ và góc nghiêng từ $e_\delta$

#### Chỉ số 1: Độ lệch biên độ từ trường ($e_B$, đơn vị $\mu\text{T}$)

Tại một địa điểm cố định và không có nhiễu cục bộ, độ lớn từ trường Trái Đất $B_0$ là hằng số bất biến theo mọi góc xoay của cảm biến:

$$e_B = \Big|\,\|\mathbf{m}_{\text{cal}}\|_2 - B_0\,\Big|$$

- **Ưu điểm:** Tính cực nhanh, **hoàn toàn độc lập với ước lượng góc của bộ lọc** (dù góc Roll, Pitch, Yaw đang sai thì $e_B$ vẫn đúng).
- **Hạn chế:** Không phát hiện được trường hợp $\|\mathbf{m}_N + \mathbf{d}_N\|_2 \approx B_0$.

#### Chỉ số 2: Độ lệch góc nghiêng từ ($e_\delta$, đơn vị rad)

Góc nghiêng từ $\delta$ là góc giữa vector từ trường và mặt phẳng nằm ngang (dương khi vector chúc xuống đất ở Bắc bán cầu). Do góc giữa vector từ trường $\mathbf{m}$ và phương thẳng đứng hướng xuống $\mathbf{u}_d$ bằng $\frac{\pi}{2} - \delta$, ta có $\cos(\frac{\pi}{2} - \delta) = \sin\delta$:

$$\hat{\mathbf{u}}_d = \mathbf{R}_N^B(\hat{\mathbf{q}})\begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}, \qquad \hat{\delta} = \arcsin\!\left(\operatorname{clip}\!\left(\frac{\mathbf{m}_{\text{cal}}^T\,\hat{\mathbf{u}}_d}{\|\mathbf{m}_{\text{cal}}\|_2},\ -1,\ 1\right)\right)$$

$$e_\delta = |\hat{\delta} - \delta_0|$$

**Kiểm tra tính nhất quán:** Vector $\hat{\mathbf{u}}_d$ chính là cột thứ 3 của $\mathbf{R}_N^B(\hat{\mathbf{q}})$ (hay hàng thứ 3 của $\mathbf{R}_B^N(\hat{\mathbf{q}})$):

$$\hat{\mathbf{u}}_d = \begin{bmatrix} -\sin\hat{\theta} \\ \cos\hat{\theta}\sin\hat{\phi} \\ \cos\hat{\theta}\cos\hat{\phi} \end{bmatrix}$$

> [!IMPORTANT]
> **Tính chất rất đẹp của $e_\delta$:** Trong biểu thức của $\hat{\mathbf{u}}_d$ **hoàn toàn không chứa góc Yaw $\hat{\psi}$**! Nghĩa là ngay cả khi góc Yaw đã bị trôi trong vùng nhiễu kéo dài, chỉ số $e_\delta$ vẫn chính xác miễn là Roll và Pitch còn đúng (mà Roll/Pitch luôn được bảo vệ nhờ cơ chế tách nhánh ở Đơn vị 4.6).

- **Chú ý thực tế:** Khi cảm biến có sai số gia tốc tuyến tính làm lệch nhẹ Roll/Pitch hoặc chưa hiệu chuẩn thẳng trục từ kế với gia tốc kế, $\hat{\delta}$ sẽ có độ lệch nền vài độ — cần cộng biên này vào ngưỡng $\gamma_\delta$.

---

### Đơn vị 4.3: Chỉ số 3 — Khoảng cách Mahalanobis $d_M^2$ và ngưỡng $\chi^2$

**Ý chính:** Trong thống kê 1 chiều, để biết một phép đo $z$ có bất thường so với dự đoán $\hat{y}$ hay không, ta không nhìn riêng độ lệch $|z - \hat{y}|$ mà chia cho độ lệch chuẩn $s$: đó là *z-score*, bình phương lên là $r^2 / s^2$.

**Khoảng cách Mahalanobis bình phương ($d_M^2$, không thứ nguyên)** chính là phiên bản nhiều chiều của $r^2/s^2$, tính từ **phần dư đo $\mathbf{r}_m$** và **hiệp phương sai phần dư danh định $\mathbf{S}_m$** của ESKF (Giai đoạn 3, Đơn vị 3.8):

$$\mathbf{r}_m = \mathbf{m}_{\text{cal}} - \mathbf{R}_N^B(\hat{\mathbf{q}})\,\mathbf{m}_N, \qquad \mathbf{S}_m = \mathbf{H}_m\,\mathbf{P}_{k|k-1}\,\mathbf{H}_m^T + \mathbf{R}_{m,0}$$

$$\boxed{d_M^2 = \mathbf{r}_m^T\,\mathbf{S}_m^{-1}\,\mathbf{r}_m}$$

> [!WARNING]
> **Lưu ý cực quan trọng khi tính $d_M^2$:** Trong công thức $\mathbf{S}_m$ **bắt buộc dùng ma trận nhiễu danh định $\mathbf{R}_{m,0}$** (chưa nhân $\alpha_k$). Nếu lỡ dùng $\mathbf{R}_{\text{eff}} = \alpha_k\mathbf{R}_{m,0}$, khi $\alpha_k$ đang lớn thì $\mathbf{S}_m^{-1}$ sẽ nhỏ đi $\alpha_k$ lần làm $d_M^2 \approx 0$, khiến bộ phát hiện tự "mù" ngay giữa vùng nhiễu!

**Chọn ngưỡng $\gamma_M$ bằng phân phối Chi-bình phương ($\chi^2_3$):**
Khi không có nhiễu từ và mô hình bộ lọc phù hợp, phần dư 3 chiều thỏa $\mathbf{r}_m \sim \mathcal{N}(\mathbf{0}, \mathbf{S}_m)$, nên $d_M^2 \sim \chi^2_3$. Ta tra trực tiếp bảng phân vị chuẩn:

| Độ tin cậy | Ngưỡng $\gamma_M$ ($\chi^2_3$) | Tỉ lệ báo động giả lý thuyết |
| :---: | :---: | :---: |
| $95\%$ | $7.81$ | $5\%$ |
| **$99\%$** | **$11.34$** | **$1\%$** (thường chọn) |
| $99.9\%$ | $16.27$ | $0.1\%$ |

**Bằng chứng mô phỏng — Kịch bản nhiễu xoay ngang $40^\circ$ (giữ nguyên $B_0 = 45\ \mu\text{T}$ và $\delta_0 = 28^\circ$):**

| Cấu hình Khối 3 | $e_B$ ($t=15\text{ s}$) | $e_\delta$ ($t=15\text{ s}$) | $d_M^2$ ($t=15\text{ s}$) | RMSE Yaw | Max Yaw |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Chỉ dùng $e_B + e_\delta$ | $0.33\ \mu\text{T}$ | $0.23^\circ$ | *(không dùng)* | **$22.15^\circ$** | **$48.63^\circ$** |
| **Dùng đủ $e_B + e_\delta + d_M^2$** | $0.33\ \mu\text{T}$ | $0.23^\circ$ | **$315.9 \gg 11.34$** | **$0.18^\circ$** | **$0.49^\circ$** |

Khi nhiễu xoay ngang đánh lừa hoàn toàn $e_B$ và $e_\delta$, chỉ số $d_M^2$ nhảy vọt lên $315.9$ và khóa nhiễu ngay lập tức.

---

### Đơn vị 4.4: Phóng đại $\mathbf{R}_{\text{eff}}$, suy giảm mũ mượt và trần $\alpha_{\text{cap}}$

**Ý chính:** Khi một trong ba chỉ số vượt ngưỡng, ta không dùng công tắc **bật/tắt cứng** (0 hoặc 1) mà tính **hệ số khuếch đại nhiễu tức thời $\lambda_k \ge 1$**:

$$s_k = c_B\max(0,\ e_B - \gamma_B) + c_\delta\max(0,\ e_\delta - \gamma_\delta) + c_M\max(0,\ d_M^2 - \gamma_M)$$

$$\lambda_k = \min\!\big(\exp(s_k),\ \alpha_{\text{cap}}\big)$$

trong đó $\gamma_B, \gamma_\delta, \gamma_M$ là các ngưỡng phát hiện nhiễu; $c_B, c_\delta, c_M > 0$ là hệ số trọng số; và **$\alpha_{\text{cap}}$ là trần trên hữu hạn của $\alpha$**.

Sau đó cập nhật **hệ số thích nghi $\alpha_k$ theo quy luật "tăng tức thì, giảm mũ mượt"** và tính ma trận hiệp phương sai hiệu dụng:

$$\boxed{\alpha_k = \max\!\Big(\lambda_k,\; 1 + (\alpha_{k-1} - 1)\,e^{-\Delta t / \tau}\Big), \qquad \mathbf{R}_{\text{eff}, k} = \alpha_k\,\mathbf{R}_{m,0}}$$

Nếu $\alpha_k > \alpha_{\max}$ (ngưỡng ngắt cứng, nhỏ hơn $\alpha_{\text{cap}}$), bước cập nhật từ kế được **tạm bỏ qua hoàn toàn** — bộ lọc chỉ chạy pha Dự đoán con quay và pha Cập nhật gia tốc kế.

#### Hai chi tiết kỹ thuật rất quan trọng khi triển khai

**1. Vì sao PHẢI có trần $\alpha_{\text{cap}}$?**
Nếu không giới hạn trên cho $\lambda_k$, khi gặp nam châm mạnh ($d_M^2 > 500$), $\exp(s_k)$ dễ chạm trần `float` hoặc $e^{50} \approx 5\times 10^{21}$. Lúc rời vùng nhiễu ($\lambda_k = 1$), thời gian để $\alpha_k$ giảm từ $\alpha_{\text{cap}}$ xuống dưới ngưỡng mở khóa $\alpha_{\max}$ là:

$$t_{\text{mở}} \approx \tau\,\ln\!\left(\frac{\alpha_{\text{cap}}}{\alpha_{\max}}\right)$$

- Không đặt trần ($\alpha \approx 5\times 10^{21}$, $\alpha_{\max} = 10^3$, $\tau = 2\text{ s}$): $t_{\text{mở}} \approx 86\text{ s}$ — từ kế bị khóa chết gần 1.5 phút sau khi đã hết nhiễu!
- Đặt $\alpha_{\text{cap}} = 10^4$, $\alpha_{\max} = 10^3$, $\tau = 2\text{ s}$: $t_{\text{mở}} = 2\ln(10) \approx 4.6\text{ s}$ — đủ lâu để chắc chắn cảm biến đã thoát hẳn vùng nhiễu chuyển tiếp, sau đó từ kế mở lại với $\mathbf{R}_{\text{eff}} = 1000\,\mathbf{R}_{m,0}$ rồi giảm êm về $\mathbf{R}_{m,0}$.

**2. Vì sao cần suy giảm mũ ($\tau > 0$) thay vì bật/tắt cứng ($\tau = 0$)?**
Giả sử trong 10 giây đi qua vùng nhiễu, con quay bị trôi thêm một lượng nhỏ không mô hình hóa được khiến góc Yaw lệch $+4.13^\circ$ tại thời điểm rời vùng nhiễu ($t = 22\text{ s}$). Kết quả chạy kiểm chứng so sánh hai cơ chế:

| Cơ chế thoát vùng nhiễu | Sai số Yaw tại $t=22\text{ s}$ | Tốc độ giật cực đại $|\Delta e_\psi/\Delta t|$ khi phục hồi | Hành vi đầu ra |
| :--- | :---: | :---: | :--- |
| Bật/tắt cứng ($\tau = 0$) | $+4.13^\circ$ | **$20.34\ ^\circ/\text{s}$** | Nhảy bậc đột ngột ngay tại $t = 22\text{ s}$ |
| **Suy giảm mũ ($\tau = 2.0\text{ s}$, $\alpha_{\text{cap}} = 10^4$)** | $+4.13^\circ$ | **$1.51\ ^\circ/\text{s}$** (giảm hơn **13 lần**) | Kéo góc Yaw hội tụ êm, liên tục, không giật cục |

---

### Đơn vị 4.5: Giải phẫu hiện tượng lan truyền chéo (Cross-coupling)

**Ý chính:** Trước khi sửa lỗi, ta cần thấy tận gốc vì sao ESKF chuẩn ở Giai đoạn 3 bị nhiễu từ kéo lệch cả Roll lẫn Pitch tới $8.85^\circ$ và $3.93^\circ$.

Xét cảm biến đặt phẳng hướng Bắc ($\mathbf{q} = [1, 0, 0, 0]^T$). Từ trường dự đoán trong hệ FRD là $\hat{\mathbf{m}}_B = [B_h,\ 0,\ B_v]^T$, với $B_v = B_0\sin\delta_0 \ne 0$. Ma trận Jacobian đo từ kế của ESKF chuẩn là:

$$\mathbf{H}_m = \Big[\,[\hat{\mathbf{m}}_B]_\times \quad \mathbf{0}_{3\times 3}\,\Big], \qquad [\hat{\mathbf{m}}_B]_\times = \begin{bmatrix} 0 & -B_v & 0 \\ B_v & 0 & -B_h \\ 0 & B_h & 0 \end{bmatrix}$$

Nhìn vào 3 cột đầu của $[\hat{\mathbf{m}}_B]_\times$ (tương ứng lần lượt với sai số **Roll $\delta\theta_x$**, **Pitch $\delta\theta_y$**, **Yaw $\delta\theta_z$**):

- **Cột 1 (Roll)** là $[0,\ B_v,\ 0]^T \ne \mathbf{0}$ (do $B_v \ne 0$): một nhiễu từ theo trục $Y$ (thành phần $r_{m,y}$) không chỉ tạo cập nhật Yaw (qua $-B_h$) mà **kéo trực tiếp Roll lệch theo** (qua $+B_v$)!
- **Cột 2 (Pitch)** là $[-B_v,\ 0,\ B_h]^T \ne \mathbf{0}$: một nhiễu từ theo trục $X$ hoặc $Z$ ($r_{m,x}, r_{m,z}$) **kéo trực tiếp Pitch lệch theo**!
- Nghiêm trọng hơn: vì $\mathbf{P}$ có tương quan chéo giữa góc và bias, sai số Roll/Pitch do từ kế sinh ra còn **kéo sai luôn ước lượng bias trục $X, Y$ của con quay** ($\delta b_{g,x}, \delta b_{g,y}$).

> [!NOTE]
> Thậm chí trong trường hợp nhiễu từ nhẹ **nằm ngay dưới ngưỡng phát hiện** của Khối 3 (hoặc trong giai đoạn chuyển tiếp khi cảm biến mới bước vào rìa vùng nhiễu), bộ lọc gộp vẫn để sai số từ trường rò rỉ sang Roll và Pitch. Vì vậy **Khối 3 và Tách nhánh phải đi đôi với nhau**: Khối 3 bảo vệ Yaw khỏi nhiễu từ, còn Tách nhánh tạo **tường lửa cứng** bảo vệ Roll và Pitch trong mọi điều kiện.

---

### Đơn vị 4.6: Cơ chế cập nhật tách nhánh (Decoupled ESKF)

**Ý chính:** Trong hệ tọa độ tham chiếu NED, ba bậc tự do định hướng tách rời rất rõ về mặt vật lý:

- Quay quanh $X_N, Y_N$ (nghiêng so với mặt phẳng ngang): xác định hoàn toàn bởi **gia tốc kế** (và con quay).
- Quay quanh $Z_N$ (góc hướng **Yaw**): xác định bởi **từ kế** (và con quay).

Ta thiết kế **hai nhánh cập nhật tách biệt hoàn toàn** cho Khối 4:

#### Nhánh 1: Gia tốc kế — chỉ hiệu chỉnh Roll và Pitch (không động vào Yaw)

Giữ nguyên mô hình đo và độ lợi Kalman $\mathbf{K}_a \in \mathbb{R}^{6\times 3}$ như Giai đoạn 3 (khi $\big|\,\|\mathbf{a}_{\text{FRD}}\|_2 - g\,\big| < \epsilon_a$). Để tránh tương quan chéo trong $\mathbf{P}$ khiến gia tốc kế đẩy nhẹ góc Yaw, ta chiếu phần cập nhật góc của $\mathbf{K}_a$ vào mặt phẳng ngang NED (triệt tiêu thành phần quay quanh $Z_N$):

$$\boldsymbol{\Pi}_{xy}^{(B)} = \mathbf{R}_N^B(\hat{\mathbf{q}})\,\operatorname{diag}(1, 1, 0)\,\mathbf{R}_B^N(\hat{\mathbf{q}}), \qquad \mathbf{K}_{a,\theta} \leftarrow \boldsymbol{\Pi}_{xy}^{(B)}\,\mathbf{K}_{a,\theta}$$

rồi cập nhật $\delta\mathbf{x}_a = \mathbf{K}_a(\mathbf{a}_{\text{FRD}} - \hat{\mathbf{a}}_B)$, nạp sai số và cập nhật $\mathbf{P}$ bằng **dạng Joseph** (dạng Joseph luôn đúng cho **mọi** ma trận $\mathbf{K}$, kể cả sau khi chiếu — đây là một lợi ích cực lớn nữa của dạng Joseph!).

#### Nhánh 2: Từ kế — chỉ hiệu chỉnh độc lập góc Yaw quanh trục $Z_N$

Khi $\alpha_k \le \alpha_{\max}$, ta thực hiện tách nhánh ở **cả 2 tầng**:

**Tầng 1 — Chiếu phép đo từ trường lên mặt phẳng ngang NED (tạo phần dư vô hướng $r_\psi$):**
Chuyển vector từ trường đã hiệu chuẩn sang hệ NED bằng định hướng hiện tại $\hat{\mathbf{q}}$:

$$\mathbf{m}_w = \mathbf{R}_B^N(\hat{\mathbf{q}})\,\mathbf{m}_{\text{cal}} = \begin{bmatrix} m_{w,x} \\ m_{w,y} \\ m_{w,z} \end{bmatrix}$$

Nếu góc Yaw hiện tại đúng, $\mathbf{m}_w$ phải chỉ đúng hướng Bắc từ trường ($m_{w,x} > 0,\ m_{w,y} = 0$). Nếu bị lệch một góc nhỏ, **phần dư góc hướng** (đơn vị rad) chính là:

$$r_\psi = \operatorname{atan2}(-m_{w,y},\ m_{w,x}) \in [-\pi, \pi)$$

Chú ý rằng $r_\psi$ **tự động loại bỏ hoàn toàn thành phần thẳng đứng $m_{w,z}$** và không phụ thuộc vào biên độ từ trường. Ma trận Jacobian kích thước $1\times 6$ của $r_\psi$ theo $\delta\mathbf{x}$ là:

$$\mathbf{H}_\psi = \begin{bmatrix} \big(\mathbf{e}_3^T - \tan\delta_0\,\mathbf{e}_1^T\big)\,\mathbf{R}_B^N(\hat{\mathbf{q}}) & \mathbf{0}_{1\times 3} \end{bmatrix}$$

*(với $\mathbf{e}_1 = [1, 0, 0]^T$, $\mathbf{e}_3 = [0, 0, 1]^T$; ở đây phép đo vô hướng nên $\mathbf{S}_\psi = \mathbf{H}_\psi\mathbf{P}\mathbf{H}_\psi^T + \alpha_k R_{\psi,0}$ chỉ là **1 con số thực** — không cần nghịch đảo ma trận!)*

**Tầng 2 — Khóa cứng hướng nạp sai số chỉ quanh trục $Z_N$ (tường lửa chống lan truyền chéo):**
Tính độ lợi Kalman $\mathbf{K}_\psi = \mathbf{P}\mathbf{H}_\psi^T / S_\psi \in \mathbb{R}^{6\times 1}$. Trước khi nhân với $r_\psi$, ta chiếu khối góc sang trục $Z_N$ và khối bias sang phương thẳng đứng $\hat{\mathbf{u}}_d = \mathbf{R}_N^B\mathbf{e}_3$:

$$\mathbf{P}_z^{(B)} = \mathbf{R}_N^B(\hat{\mathbf{q}})\,\operatorname{diag}(0, 0, 1)\,\mathbf{R}_B^N(\hat{\mathbf{q}}) = \hat{\mathbf{u}}_d\,\hat{\mathbf{u}}_d^T$$

$$\mathbf{K}_{\psi,\theta} \leftarrow \mathbf{P}_z^{(B)}\,\mathbf{K}_{\psi,\theta}, \qquad \mathbf{K}_{\psi,b} \leftarrow (\hat{\mathbf{u}}_d\,\hat{\mathbf{u}}_d^T)\,\mathbf{K}_{\psi,b}$$

Khi quy đổi vector sai số quay nạp vào $\delta\boldsymbol{\theta}_m = \mathbf{K}_{\psi,\theta}\,r_\psi$ sang hệ NED:

$$\delta\boldsymbol{\theta}_m^{(N)} = \mathbf{R}_B^N(\hat{\mathbf{q}})\,\delta\boldsymbol{\theta}_m = \begin{bmatrix} 0 \\ 0 \\ \delta\theta_{z,m}^{(N)} \end{bmatrix}$$

Khớp chính xác $100\%$ với phương trình tách nhánh trong `docs/DE_CUONG_CHI_TIET.md`! Do $\delta\theta_{x,m}^{(N)} = \delta\theta_{y,m}^{(N)} = 0$, phép quay $\delta\mathbf{q}(\delta\boldsymbol{\theta}_m)$ chỉ xoay quanh trục trọng lực $Z_N$: **về mặt toán học, Roll và Pitch hoàn toàn bất biến trước mọi nhiễu từ kế**.

> [!TIP]
> **Chi tiết rất tinh tế khi cập nhật $\mathbf{P}$:** Sau khi chiếu $\mathbf{K}_\psi$, luôn dùng công thức **dạng Joseph** $\mathbf{P} \leftarrow (\mathbf{I}_6 - \mathbf{K}_\psi\mathbf{H}_\psi)\mathbf{P}(\mathbf{I}_6 - \mathbf{K}_\psi\mathbf{H}_\psi)^T + \mathbf{K}_\psi R_{\psi,\text{eff}}\mathbf{K}_\psi^T$. Công thức rút gọn $(\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}$ chỉ đúng khi $\mathbf{K}$ là độ lợi tối ưu chưa chiếu; với $\mathbf{K}$ đã chiếu, công thức rút gọn sẽ làm hỏng tính đối xứng và tính xác định dương của $\mathbf{P}$!

---

### Đơn vị 4.7: Luồng thuật toán hoàn chỉnh Khối 1 $\to$ Khối 4 ở $100\text{ Hz}$

Bảng dưới đây gom toàn bộ 4 khối thành đúng thứ tự thực thi trong một chu kỳ $\Delta t = 0.01\text{ s}$ (dùng trực tiếp để lập trình ở Giai đoạn 2 của Lộ trình thực hiện và chuyển sang C/C++ ở Giai đoạn 5):

| Bước | Khối | Đầu vào | Phép tính chính | Đầu ra |
| :---: | :---: | :--- | :--- | :--- |
| 1 | **Khối 1** | Số đếm LSB | Đổi sang đơn vị SI, trừ $\mathbf{b}_{g,0}$, nhân ma trận đồng bộ trục về FRD | $\boldsymbol{\omega}_{\text{FRD}}, \mathbf{a}_{\text{FRD}}, \mathbf{m}_{\text{raw}}$ |
| 2 | **Khối 2** | $\mathbf{m}_{\text{raw}}, \mathbf{b}, \mathbf{A}^{-1}$ | $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ | $\mathbf{m}_{\text{cal}}$ ($\mu\text{T}$) |
| 3 | **Khối 4 (Predict)** | $\boldsymbol{\omega}_{\text{FRD}}, \mathbf{q}, \mathbf{b}_g, \mathbf{P}$ | $\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_{\text{FRD}} - \mathbf{b}_g$; tích phân $\mathbf{q}$; $\mathbf{P} \leftarrow \mathbf{F}_k\mathbf{P}\mathbf{F}_k^T + \mathbf{Q}_k$ | $\mathbf{q}_{k|k-1}, \mathbf{P}_{k|k-1}$ |
| 4 | **Khối 4 (Nhánh Accel)** | $\mathbf{a}_{\text{FRD}}$ | Nếu $\big|\,\|\mathbf{a}_{\text{FRD}}\|_2 - g\,\big| < \epsilon_a$: cập nhật Roll/Pitch (chiếu $\boldsymbol{\Pi}_{xy}^{(B)}$), nạp sai số, Joseph $\mathbf{P}$ | $\mathbf{q}, \mathbf{b}_g, \mathbf{P}$ (Roll/Pitch chuẩn) |
| 5 | **Khối 3 (Giám sát)** | $\mathbf{m}_{\text{cal}}, \mathbf{q}, \mathbf{P}$ | Tính $e_B, e_\delta, d_M^2$ (với $\mathbf{R}_{m,0}$); cập nhật $\lambda_k \le \alpha_{\text{cap}}$ và $\alpha_k$ suy giảm mũ | $\alpha_k, \mathbf{R}_{\text{eff},k}$ |
| 6 | **Khối 4 (Nhánh Mag)** | $\mathbf{m}_{\text{cal}}, \alpha_k$ | Nếu $\alpha_k \le \alpha_{\max}$: tính $r_\psi, \mathbf{H}_\psi, \mathbf{K}_\psi$, chiếu lên $\hat{\mathbf{u}}_d\hat{\mathbf{u}}_d^T$, nạp sai số, Joseph $\mathbf{P}$ | $\mathbf{q}, \mathbf{b}_g, \mathbf{P}$ (Yaw chuẩn) |
| 7 | **Xuất kết quả** | $\mathbf{q}$ | Đổi $\mathbf{q}$ sang góc Euler $(\phi, \theta, \psi)$ để lưu log / gửi UART | Roll, Pitch, Yaw ($^\circ$) |

> **Tại sao Bước 4 (Accel) nên chạy trước Bước 5 (Khối 3) và Bước 6 (Mag)?**
> Vì Khối 3 tính góc nghiêng từ $\hat{\delta}$ và Nhánh Mag chiếu $\mathbf{m}_{\text{cal}}$ lên mặt phẳng ngang đều dựa vào ước lượng Roll/Pitch. Cập nhật gia tốc kế trước giúp Roll/Pitch chính xác nhất tại bước $k$ trước khi đánh giá và dùng từ kế.

---

### Đơn vị 4.8: Thí nghiệm tách thành phần (Ablation Study) trên mô phỏng

Để chứng minh với hội đồng rằng **mỗi khối thiết kế đều có đóng góp thực sự** chứ không lắp ghép thừa, ta chạy so sánh **4 biến thể** trên cùng dữ liệu 4 kịch bản của `python_sim/data_generator.py` ($100\text{ Hz}$, $40\text{ s}$, sau hiệu chuẩn Ellipsoid):

- **Biến thể A:** ESKF gộp chuẩn, $\mathbf{R}$ cố định (baseline Giai đoạn 3).
- **Biến thể B:** Chỉ Tách nhánh (Khối 4), **không** có Khối 3 ($\alpha_k \equiv 1$).
- **Biến thể C:** ESKF gộp + Khối 3, **không** tách nhánh.
- **Biến thể D (Đề xuất):** Tách nhánh + Khối 3 đầy đủ ($\gamma_B = 2\ \mu\text{T}$, $\gamma_\delta = 2^\circ$, $\gamma_M = 11.34$, $\tau = 2.0\text{ s}$, $\alpha_{\max} = 10^3$, $\alpha_{\text{cap}} = 10^4$).

#### Bảng kết quả mô phỏng tham khảo (RMSE / Sai số cực đại theo độ)

| Kịch bản | Biến thể | RMSE Roll / Pitch / Yaw | Max Roll / Pitch / Yaw | Tỉ lệ tạm ngắt Mag |
| :--- | :--- | :---: | :---: | :---: |
| **`static_clean`** | A, C (gộp) | $0.03^\circ / 0.03^\circ / 0.04^\circ$ | $0.18^\circ / 0.13^\circ / 0.49^\circ$ | $0.0\%$ |
| | B, **D (đề xuất)** | **$0.03^\circ / 0.03^\circ / 0.05^\circ$** | **$0.21^\circ / 0.19^\circ / 0.55^\circ$** | **$0.0\%$** |
| **`rotation_0_360`** | A, C (gộp) | $0.03^\circ / 0.03^\circ / 0.05^\circ$ | $0.18^\circ / 0.13^\circ / 0.49^\circ$ | $0.0\%$ |
| | B, **D (đề xuất)** | **$0.03^\circ / 0.03^\circ / 0.05^\circ$** | **$0.21^\circ / 0.19^\circ / 0.55^\circ$** | **$0.0\%$** |
| **`transient_disturbance`** | A (gộp, $\mathbf{R}$ cố định) | $4.73^\circ / 2.01^\circ / 26.14^\circ$ | $8.85^\circ / 3.93^\circ / 60.29^\circ$ | $0.0\%$ |
| (nhiễu từ $12\text{–}22\text{ s}$) | B (chỉ tách nhánh) | $0.03^\circ / 0.03^\circ / 28.62^\circ$ | **$0.21^\circ / 0.19^\circ$** $/ 62.94^\circ$ | $0.0\%$ |
| | C (gộp + Khối 3) | $0.03^\circ / 0.03^\circ / 0.16^\circ$ | $0.18^\circ / 0.13^\circ / 0.48^\circ$ | $36.5\%$ |
| | **D (đề xuất)** | **$0.03^\circ / 0.03^\circ / 0.13^\circ$** | **$0.21^\circ / 0.19^\circ / 0.54^\circ$** | **$36.5\%$** |
| **`prolonged_disturbance`** | A (gộp, $\mathbf{R}$ cố định) | $1.84^\circ / 1.69^\circ / 26.50^\circ$ | $3.07^\circ / 2.90^\circ / 34.03^\circ$ | $0.0\%$ |
| (nhiễu từ $8\text{–}36\text{ s}$ + quay $90^\circ$) | B (chỉ tách nhánh) | $0.03^\circ / 0.03^\circ / 27.16^\circ$ | **$0.21^\circ / 0.19^\circ$** $/ 35.82^\circ$ | $0.0\%$ |
| | C (gộp + Khối 3) | $0.03^\circ / 0.03^\circ / 0.07^\circ$ | $0.18^\circ / 0.13^\circ / 0.49^\circ$ | $80.0\%$ |
| | **D (đề xuất)** | **$0.03^\circ / 0.03^\circ / 0.06^\circ$** | **$0.21^\circ / 0.19^\circ / 0.55^\circ$** | **$80.0\%$** |

**Đọc ý nghĩa từ bảng Ablation Study:**

1. **So sánh A vs B:** Chỉ thêm Tách nhánh đã hạ sai số cực đại Roll/Pitch trong nhiễu mạnh từ **$8.85^\circ / 3.93^\circ$ xuống $0.21^\circ / 0.19^\circ$** (y hệt lúc không có nhiễu!), dù Yaw vẫn hỏng vì chưa có Khối 3.
2. **So sánh B vs D:** Thêm Khối 3 giúp hạ RMSE Yaw từ **$28.62^\circ$ xuống $0.13^\circ$** (kịch bản 3) và từ **$27.16^\circ$ xuống $0.06^\circ$** (kịch bản 4), đồng thời **không gây bất kỳ báo động giả nào ($0.0\%$)** ở 2 kịch bản sạch nhiễu.
3. **So sánh C vs D:** Trong kịch bản nhiễu mạnh nhảy bậc ở mô phỏng, C và D đều cắt được nhiễu ngay; nhưng trong thực tế khi cảm biến tiến dần vào rìa vùng nhiễu (mức nhiễu nằm dưới ngưỡng $\gamma$) hoặc còn dư lệch trục từ kế, **chỉ có D bảo đảm tuyệt đối không lan truyền sang Roll/Pitch**.

---

### Đơn vị 4.9: Chỉnh tham số, giới hạn vật lý và chuẩn bị trả lời hội đồng

#### a) Nguyên tắc chọn bộ tham số Khối 3 trên phần cứng thật

| Tham số | Cách chọn có cơ sở | Giá trị gợi ý ban đầu |
| :--- | :--- | :---: |
| $\gamma_B$ | Lấy khoảng $3\text{–}4$ lần sai số hình cầu sau hiệu chuẩn $\sigma_B$ | $2.0\text{–}3.0\ \mu\text{T}$ |
| $\gamma_\delta$ | Lấy khoảng $3\text{–}4$ lần độ lệch chuẩn của $\hat{\delta}$ khi quay sạch nhiễu trên bàn xoay | $2.0^\circ\text{–}4.0^\circ$ |
| $\gamma_M$ | Phân vị $99\%$ (hoặc $99.9\%$) của phân phối $\chi^2_3$ | $11.34$ (hoặc $16.27$) |
| $c_B, c_\delta, c_M$ | Chọn sao cho khi vượt ngưỡng gấp đôi thì $\exp(s_k)$ đã vượt $\alpha_{\max}$ | $1.0\ \mu\text{T}^{-1}$, $1.0\ (^\circ)^{-1}$, $0.5$ |
| $\alpha_{\max}, \alpha_{\text{cap}}$ | Chọn tỉ số $\alpha_{\text{cap}}/\alpha_{\max} \approx 5\text{–}10$ để thời gian chờ mở khóa $t_{\text{mở}} = \tau\ln(\alpha_{\text{cap}}/\alpha_{\max}) \approx 3\text{–}5\text{ s}$ | $\alpha_{\max} = 10^3$, $\alpha_{\text{cap}} = 10^4$ |
| $\tau$ | Cân bằng giữa tốc độ hồi phục và độ mượt góc Yaw | $1.5\text{–}2.5\text{ s}$ |

#### b) Giới hạn vật lý cần nói trung thực trong báo cáo

Không có thuật toán nào phá vỡ được giới hạn vật lý của cảm biến. Nêu rõ các giới hạn sau sẽ giúp bài báo cáo mang tính khoa học cao và ghi điểm với hội đồng:

1. **Nhiễu từ kéo dài vô hạn (hàng chục phút):** Khi từ kế bị khóa mềm liên tục, góc Yaw duy trì hoàn toàn bằng tích phân con quay. Dù bias tĩnh đã được ước lượng trước đó, phần **trôi ngẫu nhiên của bias theo nhiệt độ** vẫn làm Yaw trôi dần theo thời gian — bộ lọc chỉ kéo dài đáng kể thời gian chịu nhiễu, không thể thay thế tham chiếu tuyệt đối mãi mãi.
2. **Khởi động ngay giữa vùng nhiễu từ:** Nếu lúc bật nguồn cảm biến đã nằm cạnh nam châm, góc Yaw khởi tạo $\psi_0$ sẽ sai; chỉ số $e_B$ và $e_\delta$ vẫn phát hiện được trạng thái nhiễu để cảnh báo người dùng.
3. **Gia tốc tuyến tính kéo dài cường độ cao:** Vì phạm vi đề tài là bàn xoay chuẩn, nhánh gia tốc kế chỉ lọc gia tốc ngoại lai bằng ngưỡng độ lớn $\big|\,\|\mathbf{a}_{\text{FRD}}\|_2 - g\,\big| < \epsilon_a$ (chưa ước lượng vận tốc tuyến tính như hệ INS/GNSS đầy đủ).

#### c) 4 câu hỏi phản biện hội đồng hay gặp và hướng trả lời

1. *"Tách nhánh từ kế chỉ sửa Yaw có làm mất thông tin hữu ích cho Roll và Pitch không?"*
   - Trong môi trường trong nhà / công nghiệp, gia tốc kế kết hợp con quay đã xác định Roll/Pitch rất chính xác và ổn định, còn từ trường lại là nguồn dễ nhiễu nhất. Đánh đổi một lượng thông tin dư thừa rất nhỏ ở môi trường sạch để đổi lấy **sự miễn nhiễm tuyệt đối** cho Roll/Pitch khi có nhiễu từ là hoàn toàn có lợi.
2. *"Tại sao cần tới 3 chỉ số $e_B, e_\delta, d_M^2$ thay vì chỉ kiểm tra độ lớn từ trường $\|\mathbf{m}\|_2$?"*
   - Trích dẫn trực tiếp thí nghiệm nhiễu xoay ngang ở Đơn vị 4.3 ($e_B = 0.33\ \mu\text{T}, e_\delta = 0.23^\circ$ đều lọt ngưỡng nhưng $d_M^2 = 315.9$ bắt gọn) và giải thích vai trò bất biến tuyệt đối của $e_B, e_\delta$ chống tự khóa khi nhiễu biến thiên chậm.
3. *"Cơ chế suy giảm mũ $\tau$ có ưu điểm gì hơn so với bật/tắt bằng ngưỡng cứng?"*
   - Trích dẫn thí nghiệm phục hồi ở Đơn vị 4.4: khi Yaw đã trôi nhẹ trong vùng nhiễu, bật/tắt cứng gây bước nhảy góc ($20.34\ ^\circ/\text{s}$), còn suy giảm mũ kéo góc hội tụ liên tục ($1.51\ ^\circ/\text{s}$, giảm hơn 13 lần), tránh làm giật bộ điều khiển hoặc đồ thị đo phía sau.
4. *"Tại sao kết quả mô phỏng của nhóm có RMSE $0.1^\circ$ rất nhỏ, nhưng chỉ tiêu đề cương lại đặt $< 2.5^\circ$?"*
   - Trên mô phỏng chưa có sai số đọc vạch chia độ của bàn xoay, sai số lệch trục cơ khí giữa từ kế và gia tốc kế, trôi bias theo nhiệt độ và độ trễ đồng bộ mẫu. Đặt ngưỡng thực nghiệm $< 2.5^\circ$ (Yaw) và $< 0.5^\circ$ (Roll/Pitch) là mức thực tế, có cơ sở cho phần cứng MEMS phổ thông.

---

## 5. Thực hành gắn với mã nguồn dự án

Chạy các bài tập sau từ thư mục gốc dự án `NCKH/`.

**Bài thực hành 1: Kiểm chứng công thức Jacobian phần dư góc hướng $\mathbf{H}_\psi$ bằng sai phân hữu hạn.**

```python
import numpy as np
from python_sim.math_utils import euler_zyx_to_quaternion, normalize_quaternion, quaternion_to_rotmat

def qmul(p, q):
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw*qw - px*qx - py*qy - pz*qz, pw*qx + px*qw + py*qz - pz*qy,
        pw*qy - px*qz + py*qw + pz*qx, pw*qz + px*qy - py*qx + pz*qw,
    ])

def dq(t):
    return normalize_quaternion(np.array([1.0, 0.5*t[0], 0.5*t[1], 0.5*t[2]]))

dip = np.deg2rad(28.0)
m_ned = 45.0 * np.array([np.cos(dip), 0.0, np.sin(dip)])
q_est = euler_zyx_to_quaternion(0.2, -0.3, 1.0)
R_bn = quaternion_to_rotmat(q_est)

def r_psi(dtheta):
    q_t = qmul(q_est, dq(dtheta))
    m_cal = quaternion_to_rotmat(q_t).T @ m_ned
    m_w = R_bn @ m_cal
    return np.arctan2(-m_w[1], m_w[0])

eps = 1e-7
H_num = np.array([(r_psi(e) - r_psi(-e)) / (2 * eps) for e in eps * np.eye(3)])
H_ana = (np.array([0.0, 0.0, 1.0]) - np.tan(dip) * np.array([1.0, 0.0, 0.0])) @ R_bn
print("H_psi sai phân số:", np.round(H_num, 6))
print("H_psi giải tích:  ", np.round(H_ana, 6))
print("Sai khác cực đại: ", np.max(np.abs(H_num - H_ana)))
```

**Bài thực hành 2: Kiểm chứng bất biến của Roll/Pitch khi cập nhật nhánh từ kế tách nhánh.**

```python
import numpy as np
from python_sim.math_utils import euler_zyx_to_quaternion, normalize_quaternion, quaternion_to_rotmat

def qmul(p, q):
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw*qw - px*qx - py*qy - pz*qz, pw*qx + px*qw + py*qz - pz*qy,
        pw*qy - px*qz + py*qw + pz*qx, pw*qz + px*qy - py*qx + pz*qw,
    ])

def q_to_euler(q):
    qw, qx, qy, qz = normalize_quaternion(q)
    return np.rad2deg([
        np.arctan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy)),
        np.arcsin(np.clip(2*(qw*qy - qx*qz), -1.0, 1.0)),
        np.arctan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz)),
    ])

q = euler_zyx_to_quaternion(*np.deg2rad([15.0, -20.0, 40.0]))
R_bn = quaternion_to_rotmat(q)
u_d = R_bn.T @ np.array([0.0, 0.0, 1.0])             # phương thẳng đứng trong FRD

# Giả sử từ kế nhiễu cực mạnh tạo ra sai số quay tùy ý dtheta_raw trong FRD
dtheta_raw = np.deg2rad([12.0, -9.0, 25.0])
dtheta_decoupled = np.outer(u_d, u_d) @ dtheta_raw   # chiếu lên trục Z_N

ang = np.linalg.norm(dtheta_decoupled)
dq_dec = np.concatenate([[np.cos(0.5*ang)], (dtheta_decoupled / ang) * np.sin(0.5*ang)])
q_after = normalize_quaternion(qmul(q, dq_dec))

print("Trước cập nhật Mag (R, P, Y deg):", np.round(q_to_euler(q), 4))
print("Sau cập nhật tách nhánh:         ", np.round(q_to_euler(q_after), 4))
```

Kỳ vọng: Roll ($15.0^\circ$) và Pitch ($-20.0^\circ$) giữ nguyên tới $0.0000^\circ$, chỉ duy nhất góc Yaw thay đổi!

**Bài thực hành 3: Khảo sát suy giảm mũ và bẫy không đặt trần $\alpha_{\text{cap}}$.**
Viết một vòng lặp $4000$ bước ($\Delta t = 0.01\text{ s}$) khởi đầu với $\alpha = 10^4$ (sau đó đổi thành $\alpha = 10^{20}$), cập nhật $\alpha_k = 1 + (\alpha_{k-1} - 1)e^{-\Delta t/\tau}$ với $\tau = 2.0\text{ s}$ và đếm xem sau bao nhiêu giây thì $\alpha_k \le 1000$. Đối chiếu với công thức $t_{\text{mở}} = \tau\ln(\alpha_{\text{cap}}/\alpha_{\max})$.

**Bài thực hành 4: Tự dựng kịch bản Ablation Study.**
Nâng cấp bộ lọc ESKF bạn viết ở Bài thực hành 4 (Giai đoạn 3) bằng cách lắp thêm Khối 3 (Đơn vị 4.2–4.4) và Tách nhánh (Đơn vị 4.6). Chạy đủ 4 biến thể A, B, C, D trên 4 kịch bản của `data_generator.py` rồi đối chiếu với bảng ở Đơn vị 4.8.

---

## 6. Câu hỏi tự kiểm tra

1. Tại sao chỉ số góc nghiêng từ $e_\delta$ không bị sai ngay cả khi góc Yaw ước lượng đang bị trôi $30^\circ$?
2. Tại sao khi tính khoảng cách Mahalanobis $d_M^2 = \mathbf{r}_m^T\mathbf{S}_m^{-1}\mathbf{r}_m$, ta **bắt buộc** dùng $\mathbf{R}_{m,0}$ trong $\mathbf{S}_m$ thay vì $\mathbf{R}_{\text{eff}, k}$?
3. Nêu một kịch bản nhiễu từ cụ thể đánh lừa được cả $e_B$ và $e_\delta$, nhưng bị $d_M^2$ phát hiện ngay lập tức.
4. Nếu bỏ trần $\alpha_{\text{cap}}$ trong biểu thức $\lambda_k = \exp(s_k)$, sự cố thực tế nào sẽ xảy ra ngay sau khi cảm biến rời khỏi vùng nhiễu từ mạnh?
5. Với $\tau = 2.0\text{ s}$, $\alpha_{\max} = 10^3$ và $\alpha_{\text{cap}} = 10^4$, sau khi rút nam châm ra thì khoảng bao lâu từ kế bắt đầu được cập nhật trở lại?
6. Trong ESKF chuẩn (gộp), vì sao một nhiễu từ nằm dọc trục $Y$ của cảm biến lại làm lệch góc Roll khi cảm biến đặt phẳng hướng Bắc?
7. Sau khi chiếu ma trận độ lợi Kalman $\mathbf{K}_\psi$ lên trục $Z_N$, vì sao bắt buộc phải cập nhật hiệp phương sai $\mathbf{P}$ bằng **dạng Joseph** thay vì công thức rút gọn $(\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}$?
8. Nếu cảm biến nằm yên trong vùng nhiễu từ mạnh liên tục $30$ phút, góc Roll/Pitch có bị trôi không? Góc Yaw có bị trôi không? Vì sao?

<details>
<summary>Đáp án gợi ý</summary>

1. Vì $\hat{\delta}$ tính từ tích vô hướng $\mathbf{m}_{\text{cal}}^T\hat{\mathbf{u}}_d$, mà vector phương thẳng đứng $\hat{\mathbf{u}}_d = [-\sin\hat{\theta},\ \cos\hat{\theta}\sin\hat{\phi},\ \cos\hat{\theta}\cos\hat{\phi}]^T$ chỉ phụ thuộc vào Roll và Pitch, hoàn toàn không phụ thuộc vào Yaw.
2. Nếu dùng $\mathbf{R}_{\text{eff}} = \alpha_k\mathbf{R}_{m,0}$ khi $\alpha_k$ đang rất lớn, $\mathbf{S}_m^{-1}$ sẽ nhỏ đi khoảng $\alpha_k$ lần làm $d_M^2 \approx 0$ dù nhiễu vẫn còn, khiến bộ giám sát tự tắt quá sớm ngay trong vùng nhiễu.
3. Nhiễu từ xoay vector từ trường trong mặt phẳng ngang (ví dụ lệch $40^\circ$) trong khi giữ gần như nguyên độ lớn $B_0$ và thành phần thẳng đứng $B_v$ (do đó $e_B \approx 0$ và $e_\delta \approx 0$, nhưng phần dư $\mathbf{r}_m$ lớn làm $d_M^2 \gg \gamma_M$).
4. $\exp(s_k)$ vọt lên giá trị khổng lồ (như $10^{20}$ hoặc tràn `float`), khiến quy luật suy giảm mũ mất hàng chục đến hàng trăm giây mới giảm xuống dưới $\alpha_{\max}$, làm từ kế bị khóa chết rất lâu dù môi trường đã sạch nhiễu.
5. $t_{\text{mở}} \approx \tau\ln(\alpha_{\text{cap}}/\alpha_{\max}) = 2.0 \times \ln(10) \approx 4.6\text{ s}$.
6. Vì từ trường Trái Đất có thành phần thẳng đứng $B_v = B_0\sin\delta_0 \ne 0$, nên phần tử $(2, 1)$ của $[\hat{\mathbf{m}}_B]_\times$ bằng $B_v \ne 0$. Phần dư theo trục $Y$ nhân qua cột 1 của $\mathbf{H}_m^T$ tạo thành phần hiệu chỉnh khác $0$ cho $\delta\theta_x$ (Roll).
7. Công thức rút gọn $(\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}$ chỉ đúng khi $\mathbf{K} = \mathbf{P}\mathbf{H}^T\mathbf{S}^{-1}$ tối ưu nguyên bản. Khi đã chiếu $\mathbf{K}_\psi$ để tách nhánh, $\mathbf{K}_\psi$ là độ lợi cận tối ưu có ràng buộc; chỉ dạng Joseph mới giữ đúng giá trị hiệp phương sai và đảm bảo $\mathbf{P}$ luôn đối xứng xác định dương.
8. **Roll và Pitch không bị trôi** (nhánh gia tốc kế vẫn hoạt động bình thường và đã tách rời khỏi từ kế). **Yaw sẽ trôi dần** vì từ kế bị ngắt $30$ phút, phần trôi ngẫu nhiên của bias con quay theo nhiệt độ sẽ tích lũy dần theo thời gian.

</details>

---

## 7. Tóm lược nội dung

**Những điều cốt lõi cần nhớ:**

1. **Ba chỉ số Khối 3 bổ trợ cho nhau:** $e_B$ và $e_\delta$ là bất biến vật lý tuyệt đối (không phụ thuộc Yaw ước lượng, chống tự khóa); $d_M^2$ là kiểm định thống kê động bắt được cả nhiễu xoay ngang giữ nguyên $B_0, \delta_0$.
2. **Luôn tính $d_M^2$ bằng $\mathbf{R}_{m,0}$ danh định** (không dùng $\mathbf{R}_{\text{eff}}$), với ngưỡng chuẩn tra theo phân phối $\chi^2_3$ (ví dụ $\gamma_M = 11.34$ ở mức $99\%$).
3. **Suy giảm mũ mượt + trần $\alpha_{\text{cap}}$:** Phóng đại tức thì $\lambda_k = \min(\exp(s_k), \alpha_{\text{cap}})$ để cô lập nhiễu ngay lập tức; giảm mượt theo $e^{-\Delta t/\tau}$ để phục hồi Yaw êm (giảm tốc độ giật hơn $13$ lần so với bật/tắt cứng); đặt trần $\alpha_{\text{cap}}$ để kiểm soát thời gian mở khóa $t_{\text{mở}} = \tau\ln(\alpha_{\text{cap}}/\alpha_{\max})$.
4. **Nguyên nhân gốc của lan truyền chéo:** Do góc nghiêng từ $\delta_0 \ne 0$ tạo thành phần đứng $B_v \ne 0$, Jacobian $\mathbf{H}_m = \big[[\hat{\mathbf{m}}_B]_\times, \mathbf{0}\big]$ ghép sai số từ kế trực tiếp vào Roll, Pitch và bias $X, Y$.
5. **Tách nhánh ở Khối 4 tạo tường lửa cứng:**
   - Nhánh gia tốc kế: chiếu $\mathbf{K}_{a,\theta}$ lên mặt phẳng ngang $\boldsymbol{\Pi}_{xy}^{(B)}$ (không sửa Yaw).
   - Nhánh từ kế: dùng phần dư góc hướng vô hướng $r_\psi = \operatorname{atan2}(-m_{w,y}, m_{w,x})$ và chiếu $\mathbf{K}_{\psi,\theta}, \mathbf{K}_{\psi,b}$ lên trục thẳng đứng $\hat{\mathbf{u}}_d\hat{\mathbf{u}}_d^T$ sao cho $\delta\boldsymbol{\theta}_m^{(N)} = [0, 0, \delta\theta_{z,m}^{(N)}]^T$ — **Roll và Pitch bất biến tuyệt đối trước nhiễu từ**.
6. **Cập nhật $\mathbf{P}$ bằng dạng Joseph** là bắt buộc sau khi chiếu $\mathbf{K}$ để giữ tính đối xứng xác định dương.
7. **Thứ tự chuẩn trong chu kỳ $100\text{ Hz}$:** Khối 1 $\to$ Khối 2 $\to$ Predict $\to$ Nhánh Accel $\to$ Khối 3 $\to$ Nhánh Mag $\to$ Euler.
8. **Chứng minh bằng Ablation Study:** Trên mô phỏng 4 kịch bản, hệ đề xuất (D) đạt RMSE Roll/Pitch/Yaw ở mức $0.03^\circ/0.03^\circ/0.06^\circ\text{–}0.13^\circ$ (Max Roll/Pitch $\le 0.21^\circ < 0.5^\circ$, không có báo động giả khi sạch nhiễu), vượt trội hoàn toàn so với ESKF gộp (Max Yaw $60.29^\circ$, Max Roll $8.85^\circ$).

**Bảng công thức tra nhanh (Khối 3 & Khối 4 tách nhánh):**

| Thành phần | Công thức |
| :--- | :--- |
| Độ lệch biên độ $e_B$ | $e_B = \big|\,\|\mathbf{m}_{\text{cal}}\|_2 - B_0\,\big|$ |
| Độ lệch góc nghiêng từ $e_\delta$ | $\hat{\mathbf{u}}_d = \mathbf{R}_N^B(\hat{\mathbf{q}})\mathbf{e}_3, \quad \hat{\delta} = \arcsin\!\left(\frac{\mathbf{m}_{\text{cal}}^T\hat{\mathbf{u}}_d}{\|\mathbf{m}_{\text{cal}}\|_2}\right), \quad e_\delta = |\hat{\delta} - \delta_0|$ |
| Khoảng cách Mahalanobis $d_M^2$ | $\mathbf{r}_m = \mathbf{m}_{\text{cal}} - \mathbf{R}_N^B\mathbf{m}_N, \quad \mathbf{S}_m = \mathbf{H}_m\mathbf{P}\mathbf{H}_m^T + \mathbf{R}_{m,0}, \quad d_M^2 = \mathbf{r}_m^T\mathbf{S}_m^{-1}\mathbf{r}_m$ |
| Hệ số thích nghi & $\mathbf{R}_{\text{eff}}$ | $\lambda_k = \min(\exp(s_k), \alpha_{\text{cap}}), \quad \alpha_k = \max\!\big(\lambda_k,\ 1 + (\alpha_{k-1} - 1)e^{-\Delta t/\tau}\big), \quad \mathbf{R}_{\text{eff},k} = \alpha_k\mathbf{R}_{m,0}$ |
| Thời gian mở khóa từ kế | $t_{\text{mở}} \approx \tau\ln(\alpha_{\text{cap}} / \alpha_{\max})$ |
| Phần dư & Jacobian nhánh Yaw | $\mathbf{m}_w = \mathbf{R}_B^N\mathbf{m}_{\text{cal}}, \quad r_\psi = \operatorname{atan2}(-m_{w,y}, m_{w,x}), \quad \mathbf{H}_\psi = \big[(\mathbf{e}_3^T - \tan\delta_0\mathbf{e}_1^T)\mathbf{R}_B^N,\ \mathbf{0}_{1\times 3}\big]$ |
| Phép chiếu tách nhánh | Accel: $\boldsymbol{\Pi}_{xy}^{(B)} = \mathbf{R}_N^B\operatorname{diag}(1,1,0)\mathbf{R}_B^N$; $\quad$ Mag: $\mathbf{P}_z^{(B)} = \hat{\mathbf{u}}_d\hat{\mathbf{u}}_d^T \implies \delta\boldsymbol{\theta}_m^{(N)} = [0, 0, \delta\theta_{z,m}^{(N)}]^T$ |

**Tài liệu tham khảo cho giai đoạn này:**

- Joan Solà, *Quaternion kinematics for the error-state Kalman filter*, `arXiv:1711.02508` (2017) — cơ sở đổi hệ trục cho vector sai số quay giữa hệ thân và hệ tham chiếu.
- Dan Simon, *Optimal State Estimation*, John Wiley & Sons (2006) — chương về bộ lọc Kalman thích nghi, kiểm định thống kê $\chi^2$ trên phần dư và dạng Joseph cho độ lợi cận tối ưu.
- Paul D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems* (2nd ed., 2013) — xử lý nhiễu từ và đo lường la bàn từ tính.
- Từ khóa tra cứu thêm trên IEEE Xplore / MDPI Sensors: *decoupled attitude estimation IMU magnetic disturbance*, *adaptive ESKF magnetometer dip angle Mahalanobis gating*, *preventing magnetic interference propagation to roll and pitch*.

**Chuẩn bị cho Giai đoạn 5:** Toàn bộ thuật toán 4 khối đã hoàn chỉnh về mặt toán học và được kiểm chứng định lượng trên Python. Nhiệm vụ của Giai đoạn 5 là **đưa đúng luồng 7 bước ở Đơn vị 4.7 xuống chạy thật ở $100\text{ Hz}$ trên vi điều khiển bằng C/C++**: đọc thanh ghi thô I2C/SPI, đồng bộ trục FRD thực tế, viết phép toán ma trận nhỏ bằng `float`, định thời cứng $10\text{ ms}$, kiểm chứng chéo Python $\leftrightarrow$ C và truyền gói log qua UART về PC.
