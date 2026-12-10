# GIAI ĐOẠN 2: HIỆU CHUẨN TĨNH TỪ KẾ BẰNG KHỚP MẶT ELLIPSOID

> Thuộc lộ trình tự học: [`docs/LO_TRINH_HOC.md`](../LO_TRINH_HOC.md) (Giai đoạn 2).
> Thời lượng gợi ý: 4–6 ngày.
> Giai đoạn trước: [Giai đoạn 1, Vật lý cảm biến IMU 9 trục và hình học 3D](GIAI_DOAN_1_CAM_BIEN_VA_HINH_HOC_3D.md).
> Giai đoạn tiếp theo: Giai đoạn 3, Từ bộ lọc đơn giản đến bộ lọc Kalman (EKF/ESKF).

---

## 1. Sơ lược mục tiêu của tài liệu

Học xong tài liệu này, bạn cần làm được những việc sau:

1. **Giải thích nguồn gốc vật lý** của các sai số từ kế: Hard-iron, Soft-iron, sai lệch hệ số thang đo, nhiễu trắng. Phân biệt được **sai số hiệu chuẩn được** và **nhiễu từ môi trường không hiệu chuẩn được**.
2. **Hiểu bằng hình học** vì sao dữ liệu từ kế thật vẽ ra một **mặt Ellipsoid lệch tâm** thay vì mặt cầu, và vì sao công thức $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ nắn nó về lại mặt cầu.
3. **Nắm vững phần đại số tuyến tính** cần dùng: dạng toàn phương, ma trận đối xứng xác định dương, phân rã trị riêng, căn bậc hai ma trận.
4. **Theo dõi được toàn bộ thuật toán khớp Ellipsoid có ràng buộc**: từ dữ liệu điểm, qua bài toán bình phương tối thiểu và bài toán trị riêng, đến vector $\mathbf{b}$ và ma trận $\mathbf{A}^{-1}$.
5. **Đọc hiểu từng dòng** của [`python_sim/ellipsoid_calibration.py`](../../python_sim/ellipsoid_calibration.py), biết **đánh giá chất lượng hiệu chuẩn** và **thu dữ liệu hiệu chuẩn đúng cách** trên phần cứng thật.

---

## 2. Kiến thức cần nắm trước khi vào nội dung chính

### 2.1. Từ Giai đoạn 1 (bắt buộc)

| Kiến thức | Vì sao cần ở Giai đoạn 2 | Xem lại |
| :--- | :--- | :--- |
| Từ trường Trái Đất có độ lớn $B_0$ không đổi tại một địa điểm | Là "chuẩn" để nắn dữ liệu về mặt cầu bán kính $B_0$ | Giai đoạn 1, Đơn vị 1.5 |
| Phép quay giữ nguyên độ dài vector: $\|\mathbf{R}\mathbf{v}\|_2 = \|\mathbf{v}\|_2$ | Giải thích vì sao từ kế lý tưởng xoay mọi hướng sẽ vẽ ra mặt cầu | Giai đoạn 1, Đơn vị 1.7 |
| Hệ FRD, đơn vị $\mu\text{T}$ | Hiệu chuẩn thực hiện **sau** khi đã đổi đơn vị và đồng bộ trục (Khối 1) | Giai đoạn 1, Đơn vị 1.2 và 1.9 |
| Ma trận chuyển vị, phép nhân ma trận không giao hoán | Dùng liên tục trong các phép biến đổi | Giai đoạn 1, Mục 2 |

### 2.2. Kiến thức toán bổ sung

| Kiến thức | Mức độ cần biết | Tự kiểm tra nhanh |
| :--- | :--- | :--- |
| **Ma trận nghịch đảo** | $\mathbf{A}\mathbf{A}^{-1} = \mathbf{I}$; ma trận đường chéo nghịch đảo bằng cách lấy nghịch đảo từng phần tử | Nghịch đảo của $\operatorname{diag}(2, 4, 5)$ là gì? |
| **Phương trình đường tròn và elip** | $x^2 + y^2 = r^2$ và $\frac{x^2}{a^2} + \frac{y^2}{b^2} = 1$ | Elip $\frac{x^2}{4} + y^2 = 1$ có bán trục bằng bao nhiêu? |
| **Trị riêng, vector riêng** (ý nghĩa) | $\mathbf{M}\mathbf{v} = \lambda\mathbf{v}$: ma trận chỉ kéo giãn $\mathbf{v}$ mà không đổi phương | Trị riêng của $\operatorname{diag}(3, 1)$ là gì? |
| **Bình phương tối thiểu** (ý tưởng) | Tìm tham số sao cho tổng bình phương sai số nhỏ nhất, như khớp đường thẳng qua các điểm đo | Vì sao lấy **bình phương** sai số mà không cộng thẳng sai số? |
| **Nhân tử Lagrange** (ý tưởng) | Tìm cực trị của $f$ khi có điều kiện $g = c$: tại nghiệm, $\nabla f = \lambda\nabla g$ | Không cần tính, chỉ cần hiểu ý tưởng |

<details>
<summary>Đáp án tự kiểm tra</summary>

- $\operatorname{diag}(1/2,\ 1/4,\ 1/5)$.
- Bán trục theo $x$ bằng 2, theo $y$ bằng 1.
- $\lambda_1 = 3$ (vector riêng $[1, 0]^T$), $\lambda_2 = 1$ (vector riêng $[0, 1]^T$).
- Để sai số âm và dương không triệt tiêu nhau, đồng thời bình phương dễ lấy đạo hàm.

</details>

**Tài liệu ôn tập gợi ý:** trong chuỗi *Essence of Linear Algebra* của 3Blue1Brown, xem các tập về ma trận nghịch đảo, định thức, và trị riêng / vector riêng.

---

## 3. Vai trò của Giai đoạn 2 trong toàn bộ dự án

Hiệu chuẩn tĩnh là **Giai đoạn 1 của kiến trúc hệ thống** (ngoại tuyến, trên PC) và **Khối 2** của Giai đoạn 2 (thời gian thực, trên vi điều khiển):

```mermaid
flowchart LR
    COLLECT["Thu đám mây điểm 3D ở vùng sạch nhiễu"]
    FIT["Khớp Ellipsoid có ràng buộc (Python, ngoại tuyến)"]
    PARAM["Tham số b và A^-1"]
    K1["Khối 1: m_raw (uT, FRD)"]
    K2["Khối 2: m_cal = A^-1 (m_raw - b)"]
    K3["Khối 3: Giám sát nhiễu từ"]
    K4["Khối 4: Cập nhật Yaw trong ESKF"]
    COLLECT --> FIT --> PARAM --> K2
    K1 --> K2 --> K3 --> K4
```

| Thành phần dự án | Phụ thuộc vào Giai đoạn 2 như thế nào |
| :--- | :--- |
| **Khối 3: Giám sát nhiễu từ** | Chỉ số $e_B = \big|\,\|\mathbf{m}_{\text{cal}}\|_2 - B_0\,\big|$ chỉ có ý nghĩa khi dữ liệu đã nằm trên mặt cầu bán kính $B_0$. Nếu chưa hiệu chuẩn, $\|\mathbf{m}_{\text{raw}}\|$ thay đổi theo hướng xoay dù không có nhiễu, khiến Khối 3 báo động giả liên tục |
| **Khối 4: Cập nhật Yaw** | Yaw tính từ từ kế chưa hiệu chuẩn bị sai lệch theo dạng hình sin khi quay một vòng. Mọi bộ lọc phía sau đều không tự sửa được lỗi hệ thống này |
| **Chỉ tiêu đề cương** | Sai số hình cầu sau hiệu chuẩn $< 2\%$ (Mục 3.3 của đề cương) |
| **Firmware** | Chỉ cần lưu 12 con số ($\mathbf{b}$ có 3 số, $\mathbf{A}^{-1}$ có 9 số) và thực hiện 1 phép trừ vector cùng 1 phép nhân ma trận $3\times 3$ mỗi chu kỳ |

> [!IMPORTANT]
> Hiệu chuẩn là **nền móng** của toàn bộ phần xử lý từ kế. Thuật toán kháng nhiễu ở Giai đoạn 4 dù tốt đến đâu cũng không cứu được dữ liệu hiệu chuẩn sai.

---

## 4. Nội dung chính

Phần này gồm **9 đơn vị kiến thức**:

| Đơn vị | Tên | Câu hỏi trả lời |
| :---: | :--- | :--- |
| 2.1 | Nguồn gốc sai số từ kế | Từ kế sai vì đâu? Sai số nào hiệu chuẩn được? |
| 2.2 | Hình học: từ mặt cầu đến Ellipsoid | Sai số làm biến dạng dữ liệu như thế nào? |
| 2.3 | Dạng toàn phương và ma trận xác định dương | Làm sao mô tả một Ellipsoid bằng ma trận? |
| 2.4 | Phương trình mặt bậc hai tổng quát | Viết phương trình Ellipsoid ở dạng giải được thế nào? |
| 2.5 | Bình phương tối thiểu đại số | Khớp mặt bậc hai qua hàng nghìn điểm thế nào? Vì sao cần ràng buộc? |
| 2.6 | Ràng buộc Ellipsoid và bài toán trị riêng | Làm sao bảo đảm kết quả là Ellipsoid chứ không phải mặt khác? |
| 2.7 | Trích xuất $\mathbf{b}$ và $\mathbf{A}^{-1}$ | Từ phương trình mặt, lấy ra tham số hiệu chuẩn thế nào? |
| 2.8 | Từ công thức đến mã nguồn | Code Python thực hiện các bước trên ra sao? |
| 2.9 | Đánh giá chất lượng và thu dữ liệu thực tế | Thế nào là hiệu chuẩn tốt? Thu dữ liệu thật thế nào cho đúng? |

---

### Đơn vị 2.1: Nguồn gốc sai số từ kế

**Ý chính:** Ngoài nhiễu trắng, từ kế MEMS chịu hai nhóm sai số rất khác nhau:

1. **Sai số gắn liền với cảm biến:** quay cùng cảm biến, cố định theo thời gian. Nhóm này **hiệu chuẩn được**.
2. **Nhiễu từ môi trường:** cố định trong phòng hoặc thay đổi theo thời gian, không quay cùng cảm biến. Nhóm này **không hiệu chuẩn được** và là việc của Khối 3.

| Loại sai số | Nguồn gốc vật lý | Ảnh hưởng lên phép đo | Ký hiệu |
| :--- | :--- | :--- | :---: |
| **Hard-iron** | Vật liệu đã nhiễm từ vĩnh cửu gắn trên mạch hoặc khung: nam châm loa, ốc vít thép nhiễm từ, đường mạch mang dòng điện ổn định | **Cộng thêm một vector không đổi**, không phụ thuộc hướng xoay | $\mathbf{b}$ |
| **Soft-iron** | Vật liệu sắt từ mềm gần cảm biến (thép, niken) bị từ trường Trái Đất "từ hóa tạm thời", sinh ra từ trường phụ phụ thuộc hướng của từ trường bên ngoài | **Biến đổi tuyến tính** vector từ trường: kéo giãn hoặc nén theo một số phương | một phần của $\mathbf{A}$ |
| **Sai lệch thang đo và lệch trục của cảm biến** | Ba trục cảm biến có độ nhạy hơi khác nhau và không hoàn toàn vuông góc do chế tạo | Cũng là **biến đổi tuyến tính** nên gộp chung vào $\mathbf{A}$ | một phần của $\mathbf{A}$ |
| **Nhiễu trắng** | Nhiễu điện tử, nhiễu lượng tử hóa | Dao động ngẫu nhiên quanh giá trị đúng | $\boldsymbol{\eta}_m$ |
| **Nhiễu từ môi trường (cục bộ)** | Bàn ghế sắt, động cơ, nam châm, dây điện **không gắn với cảm biến** | Phụ thuộc vị trí và thời gian, không theo quy luật cố định | Khối 3 xử lý |

**Mô hình đo tổng hợp** (dùng trong [`data_generator.py`](../../python_sim/data_generator.py)):

$$\mathbf{m}_{\text{raw}} = \mathbf{A}\,\mathbf{m}_{\text{true}} + \mathbf{b} + \boldsymbol{\eta}_m$$

trong đó $\mathbf{m}_{\text{true}} = \mathbf{R}_N^B\,\mathbf{m}_N$ là từ trường Trái Đất thật biểu diễn trong hệ FRD (Giai đoạn 1, Đơn vị 1.5).

**Đảo ngược mô hình** (bỏ qua nhiễu) chính là công thức hiệu chuẩn của **Khối 2**:

$$\boxed{\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})}$$

> [!WARNING]
> Tham số $\mathbf{b}$ và $\mathbf{A}$ chỉ đúng **với cấu hình lắp đặt lúc hiệu chuẩn**. Nếu thay pin, gắn thêm ốc vít, đổi dây hoặc di chuyển cảm biến trên mạch thì phải **hiệu chuẩn lại**.

---

### Đơn vị 2.2: Hình học, từ mặt cầu đến Ellipsoid

**Ý chính:** Ba trường hợp sau cho ba hình khác nhau:

| Trường hợp | Đám mây điểm khi xoay cảm biến đủ mọi hướng | Phương trình |
| :--- | :--- | :--- |
| **Lý tưởng** ($\mathbf{A} = \mathbf{I}$, $\mathbf{b} = \mathbf{0}$) | Mặt cầu tâm $(0, 0, 0)$, bán kính $B_0$ | $\|\mathbf{m}\|_2 = B_0$ |
| **Chỉ có Hard-iron** | Mặt cầu **bị dời tâm** đến điểm $\mathbf{b}$ | $\|\mathbf{m} - \mathbf{b}\|_2 = B_0$ |
| **Có cả Hard-iron và Soft-iron** | Mặt **Ellipsoid** (hình quả trứng), tâm tại $\mathbf{b}$, có thể bị xoay nghiêng | $\|\mathbf{A}^{-1}(\mathbf{m} - \mathbf{b})\|_2 = B_0$ |

**Trực giác 2D trước khi lên 3D:** Đặt cảm biến phẳng trên bàn xoay rồi quay một vòng. Khi đó, hai thành phần $(m_x, m_y)$ vẽ ra:

- Một **đường tròn tâm gốc** nếu lý tưởng.
- Một **đường tròn lệch tâm** nếu có Hard-iron.
- Một **elip lệch tâm, có thể nghiêng** nếu có thêm Soft-iron.

**Phương pháp đơn giản nhất (min–max, chỉ để khởi động):** Với mỗi trục $i \in \{x, y, z\}$:

$$b_i = \frac{\max_i + \min_i}{2}, \qquad s_i = \frac{\bar{r}}{(\max_i - \min_i)/2}, \qquad m_{\text{cal},i} = s_i\,(m_{\text{raw},i} - b_i)$$

với $\bar{r}$ là trung bình của ba bán trục $(\max_i - \min_i)/2$.

| Ưu điểm của min–max | Nhược điểm của min–max |
| :--- | :--- |
| Dễ hiểu, vài dòng code | Chỉ dùng 2 điểm cực trị mỗi trục nên **rất nhạy với điểm ngoại lai và nhiễu** |
| Bù được Hard-iron và thang đo từng trục | Không bù được **phần méo chéo** (Ellipsoid bị xoay nghiêng) vì chỉ có ma trận đường chéo |
| | Cần xoay đúng tới các điểm cực trị của từng trục |

Vì vậy dự án dùng **khớp Ellipsoid bằng bình phương tối thiểu**: tận dụng **tất cả** các điểm đo và ước lượng **đầy đủ** ma trận $\mathbf{A}^{-1}$ (gồm cả các phần tử ngoài đường chéo).

---

### Đơn vị 2.3: Dạng toàn phương và ma trận đối xứng xác định dương

**Ý chính:** Mọi Ellipsoid tâm gốc đều viết được dưới dạng:

$$\mathbf{x}^T\mathbf{M}\,\mathbf{x} = 1$$

với $\mathbf{M}$ là ma trận $3\times 3$ **đối xứng** ($\mathbf{M} = \mathbf{M}^T$) và **xác định dương** (mọi trị riêng đều dương). Biểu thức $\mathbf{x}^T\mathbf{M}\mathbf{x}$ gọi là **dạng toàn phương**.

**Ví dụ 2D:** $\mathbf{M} = \operatorname{diag}(1/a^2,\ 1/b^2)$ cho $\frac{x^2}{a^2} + \frac{y^2}{b^2} = 1$, chính là phương trình elip quen thuộc.

**Phân rã trị riêng của ma trận đối xứng:**

$$\mathbf{M} = \mathbf{V}\boldsymbol{\Lambda}\mathbf{V}^T, \qquad \boldsymbol{\Lambda} = \operatorname{diag}(\lambda_1, \lambda_2, \lambda_3), \qquad \mathbf{V}^T\mathbf{V} = \mathbf{I}$$

**Ý nghĩa hình học:**

- Các cột của $\mathbf{V}$ là **phương của ba trục chính** của Ellipsoid ($\mathbf{V}$ là một ma trận quay).
- Độ dài bán trục thứ $i$ bằng $1/\sqrt{\lambda_i}$.
- $\mathbf{M}$ xác định dương thì mọi $\lambda_i > 0$, nên các bán trục là số thực dương. Nếu có $\lambda_i \le 0$ thì mặt đó **không phải** Ellipsoid (có thể là Hyperboloid hoặc mặt trụ).

**Căn bậc hai đối xứng của ma trận:** Ma trận $\mathbf{M}^{1/2}$ thỏa $\mathbf{M}^{1/2}\mathbf{M}^{1/2} = \mathbf{M}$ và cũng đối xứng xác định dương:

$$\mathbf{M}^{1/2} = \mathbf{V}\,\operatorname{diag}\big(\sqrt{\lambda_1}, \sqrt{\lambda_2}, \sqrt{\lambda_3}\big)\,\mathbf{V}^T$$

**Vì sao cần căn bậc hai ma trận?** Đặt $\mathbf{u} = \mathbf{M}^{1/2}\mathbf{x}$. Khi đó:

$$\mathbf{x}^T\mathbf{M}\mathbf{x} = \mathbf{x}^T\mathbf{M}^{1/2}\mathbf{M}^{1/2}\mathbf{x} = (\mathbf{M}^{1/2}\mathbf{x})^T(\mathbf{M}^{1/2}\mathbf{x}) = \|\mathbf{u}\|_2^2 = 1$$

Tức là phép nhân với $\mathbf{M}^{1/2}$ **biến Ellipsoid thành mặt cầu đơn vị**. Đây chính là vai trò của $\mathbf{A}^{-1}$ trong hiệu chuẩn.

---

### Đơn vị 2.4: Phương trình mặt bậc hai tổng quát

**Ý chính:** Ellipsoid **có tâm lệch** (do Hard-iron) và **xoay nghiêng** (do Soft-iron) là một trường hợp riêng của **mặt bậc hai** (quadric) tổng quát. Mặt này có 10 hệ số:

$$a x^2 + b y^2 + c z^2 + 2f\,yz + 2g\,xz + 2h\,xy + 2p\,x + 2q\,y + 2r\,z + d = 0$$

**Viết gọn dưới dạng ma trận** (đúng như trong `docs/PROJECT_SPEC.md`):

$$\mathbf{m}^T\mathbf{M}\,\mathbf{m} + \mathbf{n}^T\mathbf{m} + d = 0, \qquad \mathbf{M} = \begin{bmatrix} a & h & g \\ h & b & f \\ g & f & c \end{bmatrix}, \qquad \mathbf{n} = \begin{bmatrix} 2p \\ 2q \\ 2r \end{bmatrix}$$

| Thành phần | Số hệ số | Mô tả |
| :--- | :---: | :--- |
| $\mathbf{M}$ (phần bậc hai) | 6 | Hình dạng và hướng xoay của Ellipsoid (Soft-iron) |
| $\mathbf{n}$ (phần bậc nhất) | 3 | Kết hợp với $\mathbf{M}$ cho biết vị trí tâm (Hard-iron) |
| $d$ (hằng số) | 1 | Kết hợp với các phần trên cho biết kích thước |

> [!NOTE]
> Nhân cả phương trình với một số khác 0 thì mặt không đổi. Vì vậy 10 hệ số chỉ có **9 bậc tự do thật sự**: 3 cho tâm, 3 cho độ dài bán trục, 3 cho hướng xoay. Ta cần **thêm một điều kiện** để cố định tỉ lệ này (Đơn vị 2.6).

**Gom các hệ số thành vector tham số và lập "vector dữ liệu" cho mỗi điểm đo** $\mathbf{m}_i = [x_i, y_i, z_i]^T$:

$$\mathbf{v} = \begin{bmatrix} \mathbf{v}_1 \\ \mathbf{v}_2 \end{bmatrix}, \quad \mathbf{v}_1 = [a, b, c, f, g, h]^T, \quad \mathbf{v}_2 = [p, q, r, d]^T$$

$$\mathbf{D}_{1,i} = [x_i^2,\ y_i^2,\ z_i^2,\ 2y_iz_i,\ 2x_iz_i,\ 2x_iy_i]^T, \qquad \mathbf{D}_{2,i} = [2x_i,\ 2y_i,\ 2z_i,\ 1]^T$$

Phương trình mặt bậc hai tại điểm $i$ trở thành một **phương trình tuyến tính theo $\mathbf{v}$**:

$$\mathbf{D}_{1,i}^T\mathbf{v}_1 + \mathbf{D}_{2,i}^T\mathbf{v}_2 = 0$$

Đây là mấu chốt: mặt bậc hai **phi tuyến theo tọa độ điểm**, nhưng **tuyến tính theo các hệ số cần tìm**. Nhờ vậy có thể giải bằng đại số tuyến tính, không cần lặp.

---

### Đơn vị 2.5: Bình phương tối thiểu đại số và vì sao cần ràng buộc

**Ý chính:** Với $N$ điểm đo có nhiễu, không có mặt nào đi qua **chính xác** mọi điểm. Ta tìm $\mathbf{v}$ sao cho **tổng bình phương phần dư** nhỏ nhất. Phần dư ở đây là giá trị vế trái của phương trình mặt tại mỗi điểm:

$$\min_{\mathbf{v}}\ \sum_{i=1}^{N}\big(\mathbf{D}_i^T\mathbf{v}\big)^2 = \min_{\mathbf{v}}\ \mathbf{v}^T\mathbf{S}\,\mathbf{v}, \qquad \mathbf{S} = \mathbf{D}\mathbf{D}^T = \begin{bmatrix} \mathbf{S}_{11} & \mathbf{S}_{12} \\ \mathbf{S}_{12}^T & \mathbf{S}_{22} \end{bmatrix}$$

trong đó $\mathbf{D} = [\mathbf{D}_1, \dots, \mathbf{D}_N]$ là **ma trận thiết kế** kích thước $10 \times N$, và $\mathbf{S}$ là **ma trận tán xạ** kích thước $10\times 10$, chia thành các khối $\mathbf{S}_{11} = \mathbf{D}_1\mathbf{D}_1^T$ ($6\times 6$), $\mathbf{S}_{12} = \mathbf{D}_1\mathbf{D}_2^T$ ($6\times 4$), $\mathbf{S}_{22} = \mathbf{D}_2\mathbf{D}_2^T$ ($4\times 4$).

**Hai vấn đề nếu chỉ tối thiểu hóa như trên:**

1. **Nghiệm tầm thường:** $\mathbf{v} = \mathbf{0}$ luôn cho tổng bằng 0 nhưng vô nghĩa.
2. **Sai loại mặt:** Kể cả khi tránh được $\mathbf{v} = \mathbf{0}$ (ví dụ bằng điều kiện $\|\mathbf{v}\| = 1$), dữ liệu nhiễu hoặc chỉ phủ một phần có thể cho ra **Hyperboloid** hay **mặt trụ** thay vì Ellipsoid. Khi đó không lấy được $\mathbf{A}^{-1}$.

**Lời giải:** Thêm một **ràng buộc** vừa loại nghiệm tầm thường, vừa **ép kết quả phải là Ellipsoid**. Bài toán trở thành tối ưu có điều kiện, giải bằng **nhân tử Lagrange**: tại nghiệm tối ưu, gradient của hàm mục tiêu song song với gradient của ràng buộc.

> [!NOTE]
> "Đại số" nghĩa là ta tối thiểu hóa giá trị của **phương trình mặt** tại mỗi điểm, không phải **khoảng cách hình học** thật từ điểm đến mặt. Hai đại lượng này không giống nhau, nhưng cách đại số cho nghiệm **trực tiếp, không cần lặp, không cần giá trị khởi đầu**, rất phù hợp với dự án. Kết quả trên mô phỏng (Đơn vị 2.9) cho thấy độ chính xác đủ tốt so với chỉ tiêu.

---

### Đơn vị 2.6: Ràng buộc Ellipsoid và bài toán trị riêng

**Ý chính:** Dự án dùng ràng buộc của phương pháp **khớp riêng cho Ellipsoid (ellipsoid-specific fitting)** do Q. Li và J. G. Griffiths đề xuất (2004). Phương pháp này mở rộng từ ý tưởng khớp riêng cho elip 2D của Fitzgibbon, Pilu và Fisher (1999).

**Ràng buộc:** Đặt $I = a + b + c$ và $J = ab + bc + ac - f^2 - g^2 - h^2$. Ràng buộc là:

$$4J - I^2 = 1$$

Khi ràng buộc này thỏa mãn, mặt bậc hai **bảo đảm là Ellipsoid**. Viết dưới dạng ma trận:

$$4J - I^2 = \mathbf{v}_1^T\mathbf{C}_1\mathbf{v}_1, \qquad \mathbf{C}_1 = \begin{bmatrix} -1 & 1 & 1 & 0 & 0 & 0 \\ 1 & -1 & 1 & 0 & 0 & 0 \\ 1 & 1 & -1 & 0 & 0 & 0 \\ 0 & 0 & 0 & -4 & 0 & 0 \\ 0 & 0 & 0 & 0 & -4 & 0 \\ 0 & 0 & 0 & 0 & 0 & -4 \end{bmatrix}$$

<details>
<summary>Kiểm tra: khai triển cả hai vế</summary>

- Vế phải: $\mathbf{v}_1^T\mathbf{C}_1\mathbf{v}_1 = -a^2 - b^2 - c^2 + 2ab + 2ac + 2bc - 4f^2 - 4g^2 - 4h^2$.
- Vế trái: $4J - I^2 = 4ab + 4bc + 4ac - 4(f^2 + g^2 + h^2) - (a^2 + b^2 + c^2 + 2ab + 2bc + 2ac)$, rút gọn ra đúng biểu thức trên.

</details>

**Bài toán tối ưu có ràng buộc:**

$$\min_{\mathbf{v}}\ \mathbf{v}^T\mathbf{S}\,\mathbf{v} \quad \text{với điều kiện} \quad \mathbf{v}_1^T\mathbf{C}_1\mathbf{v}_1 = 1$$

**Các bước giải bằng nhân tử Lagrange:**

1. Điều kiện tối ưu cho ra hai phương trình:

$$\mathbf{S}_{11}\mathbf{v}_1 + \mathbf{S}_{12}\mathbf{v}_2 = \lambda\,\mathbf{C}_1\mathbf{v}_1, \qquad \mathbf{S}_{12}^T\mathbf{v}_1 + \mathbf{S}_{22}\mathbf{v}_2 = \mathbf{0}$$

2. Từ phương trình thứ hai, biểu diễn phần bậc nhất theo phần bậc hai:

$$\mathbf{v}_2 = -\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T\,\mathbf{v}_1$$

3. Thay vào phương trình thứ nhất, được **bài toán trị riêng thu gọn** kích thước $6\times 6$:

$$\mathbf{C}_1^{-1}\big(\mathbf{S}_{11} - \mathbf{S}_{12}\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T\big)\,\mathbf{v}_1 = \lambda\,\mathbf{v}_1$$

4. **Chọn đúng nghiệm:** Nhân trái phương trình ở bước 1 với $\mathbf{v}^T$ rồi dùng ràng buộc, được $\lambda = \mathbf{v}^T\mathbf{S}\mathbf{v} \ge 0$. Nghĩa là **trị riêng $\lambda$ chính là giá trị hàm mục tiêu**. Theo Li và Griffiths, với hệ số 4 trong ràng buộc, bài toán có **đúng một trị riêng dương**. Vector riêng tương ứng là nghiệm cần tìm.

5. Tính $\mathbf{v}_2$ theo bước 2, ghép lại được đầy đủ 10 hệ số $(\mathbf{M}, \mathbf{n}, d)$.

> [!NOTE]
> Ràng buộc $4J - I^2 > 0$ là điều kiện **đủ** để mặt là Ellipsoid, nhưng chưa phải điều kiện cần. Một số Ellipsoid quá dẹt (tỉ lệ giữa bán trục lớn nhất và nhỏ nhất lớn hơn khoảng 2) không thỏa ràng buộc này. Với từ kế MEMS thông thường, mức méo Soft-iron nhỏ hơn nhiều so với giới hạn đó, nên ràng buộc phù hợp với dự án.

---

### Đơn vị 2.7: Trích xuất $\mathbf{b}$ và $\mathbf{A}^{-1}$ từ phương trình mặt

**Ý chính:** So sánh phương trình mặt vừa khớp được với phương trình mà ta **mong muốn** (mặt cầu bán kính $B_0$ sau hiệu chuẩn).

**Phương trình mong muốn:** Sau hiệu chuẩn, $\|\mathbf{A}^{-1}(\mathbf{m} - \mathbf{b})\|_2^2 = B_0^2$. Đặt $\mathbf{Q} = \mathbf{A}^{-T}\mathbf{A}^{-1}$, khai triển được:

$$\mathbf{m}^T\mathbf{Q}\,\mathbf{m} - 2\mathbf{b}^T\mathbf{Q}\,\mathbf{m} + \mathbf{b}^T\mathbf{Q}\,\mathbf{b} - B_0^2 = 0$$

**Đối chiếu** với $\mathbf{m}^T\mathbf{M}\mathbf{m} + \mathbf{n}^T\mathbf{m} + d = 0$. Hai phương trình mô tả cùng một mặt, nên các hệ số tỉ lệ với nhau theo một hằng số $\kappa > 0$:

| So khớp | Kết quả |
| :--- | :--- |
| Phần bậc hai: $\mathbf{Q} = \kappa\,\mathbf{M}$ | |
| Phần bậc nhất: $-2\mathbf{Q}\mathbf{b} = \kappa\,\mathbf{n}$ | $\boxed{\mathbf{b} = -\tfrac{1}{2}\mathbf{M}^{-1}\mathbf{n}}$ (tâm Ellipsoid) |
| Hằng số: $\mathbf{b}^T\mathbf{Q}\mathbf{b} - B_0^2 = \kappa\,d$ | $\kappa = \dfrac{B_0^2}{s}$ với $s = \mathbf{b}^T\mathbf{M}\mathbf{b} - d > 0$ |

**Từ $\mathbf{Q}$ suy ra $\mathbf{A}^{-1}$:** Cần một ma trận thỏa $\mathbf{A}^{-T}\mathbf{A}^{-1} = \mathbf{Q} = \frac{B_0^2}{s}\mathbf{M}$. Dự án chọn **nghiệm đối xứng** bằng căn bậc hai ma trận (Đơn vị 2.3):

$$\boxed{\mathbf{A}^{-1} = \frac{B_0}{\sqrt{s}}\,\mathbf{M}^{1/2}}$$

**Hai lưu ý quan trọng khi dùng kết quả:**

> [!WARNING]
> **1. Không xác định được thành phần xoay.** Nếu $\mathbf{A}^{-1}$ là một nghiệm thì $\mathbf{R}\mathbf{A}^{-1}$ (với $\mathbf{R}$ là một ma trận quay bất kỳ) cũng biến Ellipsoid thành mặt cầu, vì phép quay giữ nguyên độ dài. Nói cách khác, **khớp Ellipsoid chỉ đưa dữ liệu về mặt cầu, không biết mặt cầu đó có bị xoay so với hệ FRD hay không**.
>
> - Trên mô phỏng, ma trận $\mathbf{A}$ được chọn đối xứng nên nghiệm đối xứng trùng khớp hoàn toàn với giá trị gốc.
> - Trên phần cứng thật, nếu trục từ kế lệch một góc nhỏ so với trục gia tốc kế (do chế tạo hoặc lắp đặt), sau hiệu chuẩn vẫn còn một **phép xoay cố định** $\mathbf{m}_{\text{cal}} \approx \mathbf{R}_{\text{lệch}}\,\mathbf{m}_{\text{true}}$. Phép xoay này gây sai số Yaw và làm sai chỉ số góc nghiêng từ $e_\delta$ ở Khối 3.
> - Hướng mở rộng: căn chỉnh thêm trục từ kế với trục gia tốc kế, dựa trên tính chất **góc giữa trọng trường và từ trường không đổi** khi cảm biến đứng yên ở nhiều tư thế khác nhau. Nhóm nên trao đổi với giảng viên xem có đưa bước này vào phạm vi đề tài hay không.

> [!NOTE]
> **2. Giá trị $B_0$ chỉ quyết định tỉ lệ.** Nếu dùng sai $B_0$ (ví dụ lệch 10%), dữ liệu vẫn được nắn về mặt cầu nhưng bán kính sai 10%. **Hướng** của vector, và do đó góc Yaw, **không bị ảnh hưởng**, vì công thức Yaw chỉ dùng tỉ số giữa các thành phần. Tuy nhiên chỉ số $e_B$ ở Khối 3 sẽ bị lệch, nên phải dùng **cùng một giá trị $B_0$** cho cả hiệu chuẩn và Khối 3. Tốt nhất là giá trị tra từ WMM/IGRF tại phòng thí nghiệm.

---

### Đơn vị 2.8: Từ công thức đến mã nguồn

**Ý chính:** Hàm `fit_ellipsoid_constrained()` trong [`ellipsoid_calibration.py`](../../python_sim/ellipsoid_calibration.py) thực hiện đúng các bước ở Đơn vị 2.4–2.7, kèm thêm một bước **chuẩn hóa số học** để tính toán ổn định.

**Vì sao cần chuẩn hóa số học?** Dữ liệu từ kế cỡ $50\ \mu\text{T}$, nên các phần tử $x^2$ trong $\mathbf{D}_1$ cỡ $2500$, còn phần tử hằng số trong $\mathbf{D}_2$ bằng $1$. Trong ma trận $\mathbf{S}$, các phần tử chênh nhau tới hàng triệu lần, làm phép nghịch đảo $\mathbf{S}_{22}^{-1}$ kém chính xác. Cách khắc phục: dời tâm và co giãn dữ liệu về cỡ 1 trước khi tính, sau đó biến đổi ngược kết quả.

$$\mathbf{u}_i = \frac{\mathbf{m}_i - \bar{\mathbf{m}}}{\sigma}, \qquad \bar{\mathbf{m}} = \frac{1}{N}\sum_i \mathbf{m}_i, \qquad \sigma = \frac{1}{N}\sum_i \|\mathbf{m}_i - \bar{\mathbf{m}}\|_2$$

**Bảng đối chiếu các bước:**

| Bước | Công thức | Biến trong code |
| :---: | :--- | :--- |
| 1 | Kiểm tra đầu vào: kích thước $(N, 3)$, $N \ge 10$, $B_0 > 0$ | `data`, `reference_field_uT` |
| 2 | Chuẩn hóa: $\mathbf{u}_i = (\mathbf{m}_i - \bar{\mathbf{m}})/\sigma$ | `shift`, `scale`, `pts` |
| 3 | Lập ma trận thiết kế $\mathbf{D}_1$, $\mathbf{D}_2$ | `D1`, `D2` |
| 4 | Ma trận tán xạ $\mathbf{S}_{11}$, $\mathbf{S}_{12}$, $\mathbf{S}_{22}$ | `S11`, `S12`, `S22` |
| 5 | Ma trận ràng buộc $\mathbf{C}_1$ | `C1` |
| 6 | Bài toán trị riêng thu gọn $\mathbf{C}_1^{-1}(\mathbf{S}_{11} - \mathbf{S}_{12}\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T)$ | `S22_inv_S12T`, `M_schur`, `M_eig` |
| 7 | Chọn vector riêng thực ứng với trị riêng dương | `eigvals`, `eigvecs`, `best_idx`, `v1` |
| 8 | Tính phần bậc nhất $\mathbf{v}_2 = -\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T\mathbf{v}_1$ | `v2` |
| 9 | Ghép $\mathbf{M}$, $\mathbf{n}$, $d$ trong hệ đã chuẩn hóa; đổi dấu nếu vết của $\mathbf{M}$ âm | `M_norm`, `n_norm`, `d_norm` |
| 10 | Biến đổi ngược về đơn vị $\mu\text{T}$ | `M`, `n`, `d` |
| 11 | Kiểm tra $\mathbf{M}$ xác định dương; tính $\mathbf{b} = -\frac{1}{2}\mathbf{M}^{-1}\mathbf{n}$ và kiểm tra $s > 0$ | `evals`, `hard_iron_b`, `s_scalar` |
| 12 | Tính $\mathbf{M}^{1/2}$ và $\mathbf{A}^{-1} = \frac{B_0}{\sqrt{s}}\mathbf{M}^{1/2}$ | `M_sqrt`, `soft_iron_A_inv` |

**Công thức biến đổi ngược ở bước 10:** Thay $\mathbf{u} = (\mathbf{m} - \bar{\mathbf{m}})/\sigma$ vào $\mathbf{u}^T\mathbf{M}_u\mathbf{u} + \mathbf{n}_u^T\mathbf{u} + d_u = 0$, được:

$$\mathbf{M} = \frac{\mathbf{M}_u}{\sigma^2}, \qquad \mathbf{n} = \frac{\mathbf{n}_u}{\sigma} - 2\mathbf{M}\bar{\mathbf{m}}, \qquad d = \bar{\mathbf{m}}^T\mathbf{M}\bar{\mathbf{m}} - \frac{\mathbf{n}_u^T\bar{\mathbf{m}}}{\sigma} + d_u$$

**Khối 2 thời gian thực** là hàm `apply_static_mag_calibration()`, chỉ gồm một phép trừ và một phép nhân ma trận. Trên vi điều khiển, phần này chỉ cần vài chục phép nhân–cộng mỗi chu kỳ:

```c
/* Khối 2: m_cal = A^-1 * (m_raw - b), đơn vị uT, hệ FRD */
for (int i = 0; i < 3; ++i) {
    m_cal[i] = 0.0f;
    for (int j = 0; j < 3; ++j) {
        m_cal[i] += MAG_SOFT_IRON_A_INV[i][j] * (m_raw[j] - MAG_HARD_IRON_B_UT[j]);
    }
}
```

> [!TIP]
> **Lưu ý về giới hạn của thư viện:** Dự án được phép dùng các hàm đại số tuyến tính cơ bản của NumPy như `np.linalg.solve`, `np.linalg.eig`, `np.linalg.eigh`, vì chúng là công cụ tính toán, không phải thuật toán hiệu chuẩn đóng gói sẵn. Toàn bộ **mô hình, ràng buộc và cách trích xuất tham số** do nhóm tự cài đặt, đúng yêu cầu của `docs/PROJECT_SPEC.md`.

---

### Đơn vị 2.9: Đánh giá chất lượng và thu dữ liệu thực tế

#### a) Chỉ số đánh giá

Hàm `compute_sphere_metrics()` tính các chỉ số sau trên tập điểm đã hiệu chuẩn, với $r_i = \|\mathbf{m}_{\text{cal},i}\|_2$:

| Chỉ số | Công thức | Ý nghĩa |
| :--- | :--- | :--- |
| Bán kính trung bình | $\bar{r} = \frac{1}{N}\sum r_i$ | Phải xấp xỉ $B_0$ |
| Độ lệch chuẩn bán kính | $\operatorname{std}(r_i)$ | Mức độ "tròn" của mặt cầu |
| Sai số so với $B_0$ | $\sigma_B = \sqrt{\frac{1}{N}\sum (r_i - B_0)^2}$ | Chỉ số chính |
| Sai số tương đối | $\sigma_B / B_0 \times 100\%$ | **Chỉ tiêu đề cương: $< 2\%$** |

**Ba điều cần hiểu đúng khi đọc chỉ số:**

1. **Có một "mức sàn" do nhiễu.** Kể cả khi hiệu chuẩn hoàn hảo, nhiễu trắng vẫn làm bán kính dao động. Với nhiễu $0.35\ \mu\text{T}$ mỗi trục và $B_0 = 45\ \mu\text{T}$, mức sàn vào khoảng $0.35 / 45 \approx 0.78\%$. Không thể có kết quả tốt hơn mức này.
2. **Đánh giá trên chính dữ liệu dùng để khớp thì kết quả lạc quan.** Nên thu thêm **một bộ dữ liệu khác** để kiểm tra (giống chia tập huấn luyện và tập kiểm tra).
3. **Mặt cầu đẹp chưa chắc Yaw đúng.** Chỉ số hình cầu không phát hiện được thành phần xoay còn sót (Đơn vị 2.7). Phép kiểm tra cuối cùng là **đo Yaw trên bàn xoay** tại các vạch chia độ chuẩn.

#### b) Kết quả mô phỏng tham khảo

Các kết quả dưới đây do nhóm tự chạy lại được bằng mô phỏng: méo $\mathbf{A}$, $\mathbf{b}$ theo `SensorNoiseConfig` mặc định, sai số hình cầu đo trên một **bộ kiểm tra riêng** gồm 2000 điểm phủ kín mặt cầu, có nhiễu $0.35\ \mu\text{T}$. Số liệu thay đổi nhẹ nếu đổi seed ngẫu nhiên.

| Thí nghiệm | Sai số tâm $\|\hat{\mathbf{b}} - \mathbf{b}\|$ | Sai số tương đối $\mathbf{A}^{-1}$ | Sai số hình cầu (bộ kiểm tra) | Nhận xét |
| :--- | :---: | :---: | :---: | :--- |
| Phủ kín mặt cầu, $N = 100$ | $0.085\ \mu\text{T}$ | $0.22\%$ | $0.78\%$ | Đã chạm mức sàn nhiễu |
| Phủ kín mặt cầu, $N = 1000$ | $0.037\ \mu\text{T}$ | $0.09\%$ | $0.79\%$ | Tham số chính xác hơn khi tăng $N$ |
| Nhiễu tăng lên $4\ \mu\text{T}$, $N = 1000$ | $0.544\ \mu\text{T}$ | $2.84\%$ | $1.86\%$ | Nhiễu lớn làm giảm độ chính xác rõ rệt |
| Chỉ phủ **nửa mặt cầu** ($z > 0$) | $0.368\ \mu\text{T}$ | $0.49\%$ | $0.99\%$ | Vẫn dùng được |
| Chỉ phủ **chỏm cầu nhỏ** ($z > 0.5$) | $6.13\ \mu\text{T}$ | $8.91\%$ | $12.85\%$ | **Không đạt** |
| **Chỉ quay phẳng trên bàn xoay** (một vòng tròn) | $22.9\ \mu\text{T}$ | $42.5\%$ | $74.1\%$ | **Hỏng hoàn toàn** |
| Phủ kín, nhưng có **2% điểm ngoại lai** | $1.24\ \mu\text{T}$ | $6.22\%$ | $3.92\%$ | **Không đạt** vì vài điểm xấu |

**Kết luận rút ra:**

- **Độ phủ hướng quan trọng hơn số lượng điểm.** Vài trăm điểm phủ đều tốt hơn nhiều so với hàng nghìn điểm dồn vào một vùng.
- **Không thể hiệu chuẩn 3D chỉ bằng cách quay bàn xoay.** Chỉ quay quanh một trục thì dữ liệu nằm trên một vòng tròn, không đủ thông tin để xác định Ellipsoid 3D. Phải cầm cảm biến xoay tự do theo mọi hướng.
- **Phải loại điểm ngoại lai** trước khi khớp, vì phương pháp bình phương tối thiểu rất nhạy với điểm xấu.

#### c) Quy trình thu dữ liệu hiệu chuẩn trên phần cứng thật

1. **Chọn vị trí sạch nhiễu:** cách xa bàn ghế sắt, máy tính, nguồn điện, điện thoại ít nhất khoảng 1 m. Tháo đồng hồ, nhẫn kim loại trên tay người thao tác.
2. **Lắp đặt đúng cấu hình cuối cùng:** cảm biến đã gắn lên mạch, dây và pin đúng như lúc chạy thực nghiệm.
3. **Ghi dữ liệu sau Khối 1** (đã đổi sang $\mu\text{T}$ và đưa về hệ FRD) ở $100\text{ Hz}$.
4. **Xoay cảm biến chậm theo mọi hướng** trong khoảng 1–2 phút: quay quanh cả ba trục, vẽ hình số 8 trong không khí, lật ngửa và úp sấp. Mục tiêu là đầu vector phủ kín mặt Ellipsoid.
5. **Kiểm tra độ phủ** bằng cách vẽ đám mây điểm 3D và ba hình chiếu XY, XZ, YZ, giống ảnh do `run_calibration_demo.py` tạo ra. Nếu thấy vùng trống lớn thì thu lại.
6. **Loại điểm ngoại lai:** ví dụ loại các điểm có khoảng cách tới tâm lệch quá xa so với phần đông các điểm còn lại, rồi khớp lại.
7. **Khớp Ellipsoid**, kiểm tra sai số hình cầu trên **một lần thu khác**.
8. **Xuất tham số** ra tệp header C cho firmware, ghi rõ ngày hiệu chuẩn và cấu hình phần cứng:

```c
/* Sinh tự động từ python_sim, ngày ..., cấu hình phần cứng ... */
static const float MAG_HARD_IRON_B_UT[3]     = { bx, by, bz };   /* uT */
static const float MAG_SOFT_IRON_A_INV[3][3] = { { ... }, { ... }, { ... } }; /* không thứ nguyên */
```

9. **Kiểm chứng trên bàn xoay:** đặt cảm biến phẳng, đọc Yaw tại các vạch $0^\circ, 30^\circ, \dots, 330^\circ$. Sai số Yaw có dạng hình sin theo góc quay là dấu hiệu hiệu chuẩn còn sai.

---

## 5. Thực hành gắn với mã nguồn dự án

Chạy các lệnh sau từ thư mục gốc dự án `NCKH/`.

**Bài thực hành 1: Chạy và quan sát.**

```bash
python python_sim/run_calibration_demo.py
python -m pytest -v python_sim/tests/test_calibration.py
```

Mở ảnh `python_sim/outputs/calibration_verification.png`, chỉ ra trên ảnh tâm lệch (Hard-iron) và độ méo (Soft-iron) của đám mây màu đỏ.

**Bài thực hành 2: Hiểu dạng toàn phương bằng số.**

```python
import numpy as np
from python_sim.data_generator import SensorNoiseConfig, generate_calibration_cloud
from python_sim.ellipsoid_calibration import fit_ellipsoid_constrained

ds = generate_calibration_cloud(num_samples=1000, config=SensorNoiseConfig(mag_noise_std_uT=0.0), seed=0)
res = fit_ellipsoid_constrained(ds.m_raw_uT, reference_field_uT=45.0)

evals, V = np.linalg.eigh(res.M)
s = res.hard_iron_b @ res.M @ res.hard_iron_b - res.d
print("Bán trục Ellipsoid (uT):", np.sqrt(s / evals))         # độ dài 3 bán trục
print("Trị riêng của A gốc x B0:", 45.0 * np.linalg.eigvalsh(ds.true_soft_iron_A))  # so sánh
```

Câu hỏi: vì sao hai dòng in ra có cùng các giá trị (có thể khác thứ tự)?

**Bài thực hành 3: Tự viết phương pháp min–max** theo Đơn vị 2.2, chạy trên `ds.m_raw_uT`, rồi so sánh sai số hình cầu với phương pháp khớp Ellipsoid. Giải thích vì sao min–max kém hơn khi $\mathbf{A}$ có các phần tử ngoài đường chéo.

**Bài thực hành 4: Thí nghiệm độ phủ.** Lọc dữ liệu chỉ giữ các điểm có $m_{\text{true},z} > 0$ (nửa mặt cầu), sau đó chỉ giữ chỏm $m_{\text{true},z} > 0.5 B_0$. Khớp lại và so sánh với bảng ở Đơn vị 2.9.

**Bài thực hành 5: Kiểm chứng tính không duy nhất của $\mathbf{A}^{-1}$.** Lấy `res.soft_iron_A_inv`, nhân trái với một ma trận quay bất kỳ (dùng `euler_zyx_to_rotmat` trong [`math_utils.py`](../../python_sim/math_utils.py)), rồi tính lại sai số hình cầu. Kết quả có thay đổi không? Điều đó nói lên gì về giới hạn của khớp Ellipsoid?

---

## 6. Câu hỏi tự kiểm tra

1. Hard-iron và Soft-iron khác nhau thế nào về nguồn gốc và về ảnh hưởng hình học?
2. Vì sao một tủ sắt cố định trong phòng **không** hiệu chuẩn được bằng phương pháp này?
3. Phương trình mặt bậc hai có 10 hệ số, nhưng vì sao chỉ có 9 bậc tự do?
4. Nếu bỏ ràng buộc $4J - I^2 = 1$, hai vấn đề nào sẽ xảy ra?
5. Viết công thức tính tâm Ellipsoid $\mathbf{b}$ từ $\mathbf{M}$ và $\mathbf{n}$.
6. Dùng $B_0 = 40\ \mu\text{T}$ trong khi giá trị đúng là $45\ \mu\text{T}$. Góc Yaw có bị sai không? Chỉ số $e_B$ ở Khối 3 có bị ảnh hưởng không?
7. Vì sao không thể hiệu chuẩn 3D chỉ bằng cách quay cảm biến trên bàn xoay?
8. Sai số hình cầu sau hiệu chuẩn bằng $0.8\%$ khi nhiễu từ kế là $0.35\ \mu\text{T}$ và $B_0 = 45\ \mu\text{T}$. Có thể cải thiện con số này thêm nhiều không? Vì sao?

<details>
<summary>Đáp án gợi ý</summary>

1. Hard-iron do vật liệu nhiễm từ vĩnh cửu, **dời tâm** mặt cầu một vector $\mathbf{b}$ không đổi. Soft-iron do vật liệu sắt từ mềm bị từ hóa tạm thời, **biến đổi tuyến tính** làm mặt cầu thành Ellipsoid.
2. Tủ sắt không quay cùng cảm biến. Ảnh hưởng của nó phụ thuộc vào vị trí của cảm biến trong phòng chứ không phụ thuộc hướng xoay, nên không mô tả được bằng cặp $(\mathbf{A}, \mathbf{b})$ cố định. Đây là nhiễu từ cục bộ do Khối 3 xử lý.
3. Nhân cả phương trình với một số khác 0 thì mặt không đổi, nên mất một bậc tự do do tỉ lệ.
4. Có nghiệm tầm thường $\mathbf{v} = \mathbf{0}$, và kết quả có thể không phải Ellipsoid (Hyperboloid, mặt trụ).
5. $\mathbf{b} = -\tfrac{1}{2}\mathbf{M}^{-1}\mathbf{n}$.
6. Yaw không sai, vì chỉ phụ thuộc hướng của vector. Chỉ số $e_B$ bị lệch nếu Khối 3 dùng giá trị $B_0$ khác với lúc hiệu chuẩn.
7. Quay quanh một trục thì đầu vector chỉ vẽ một vòng tròn trên mặt Ellipsoid, không đủ thông tin để xác định 9 tham số. Mô phỏng cho sai số hình cầu khoảng $74\%$.
8. Không cải thiện thêm nhiều được, vì $0.35 / 45 \approx 0.78\%$ là mức sàn do nhiễu trắng. Kết quả $0.8\%$ đã gần chạm mức này.

</details>

---

## 7. Tóm lược nội dung

**Những điều cốt lõi cần nhớ:**

1. **Mô hình sai số:** $\mathbf{m}_{\text{raw}} = \mathbf{A}\,\mathbf{m}_{\text{true}} + \mathbf{b} + \boldsymbol{\eta}_m$. **Hard-iron** $\mathbf{b}$ dời tâm, **Soft-iron** cùng sai lệch thang đo và lệch trục gộp trong $\mathbf{A}$ làm méo hình.
2. **Chỉ hiệu chuẩn được sai số quay cùng cảm biến.** Nhiễu từ môi trường là việc của Khối 3. Thay đổi lắp đặt thì phải hiệu chuẩn lại.
3. **Hình học:** Mặt cầu bán kính $B_0$ bị biến thành Ellipsoid lệch tâm. Hiệu chuẩn là phép biến đổi ngược $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$.
4. **Đại số tuyến tính cốt lõi:** Ellipsoid là $\mathbf{x}^T\mathbf{M}\mathbf{x} = 1$ với $\mathbf{M}$ đối xứng xác định dương. Vector riêng cho phương các trục chính, $1/\sqrt{\lambda_i}$ cho độ dài bán trục, và $\mathbf{M}^{1/2}$ biến Ellipsoid thành mặt cầu.
5. **Mặt bậc hai tổng quát** $\mathbf{m}^T\mathbf{M}\mathbf{m} + \mathbf{n}^T\mathbf{m} + d = 0$ có 10 hệ số, 9 bậc tự do, và **tuyến tính theo hệ số** nên giải được trực tiếp.
6. **Bình phương tối thiểu đại số có ràng buộc** $4J - I^2 = 1$ (Li và Griffiths) vừa loại nghiệm tầm thường vừa bảo đảm kết quả là Ellipsoid. Bài toán quy về **trị riêng $6\times 6$**, chọn vector riêng ứng với trị riêng dương duy nhất.
7. **Trích xuất tham số:** $\mathbf{b} = -\tfrac{1}{2}\mathbf{M}^{-1}\mathbf{n}$, $s = \mathbf{b}^T\mathbf{M}\mathbf{b} - d$, $\mathbf{A}^{-1} = \frac{B_0}{\sqrt{s}}\mathbf{M}^{1/2}$.
8. **Giới hạn cần nhớ:** Không xác định được thành phần xoay của $\mathbf{A}^{-1}$, vì vậy có thể còn sót lệch trục giữa từ kế và gia tốc kế. $B_0$ chỉ quyết định tỉ lệ, không ảnh hưởng Yaw.
9. **Trong code:** chuẩn hóa dữ liệu trước khi tính, biến đổi ngược sau khi giải, và kiểm tra $\mathbf{M}$ xác định dương cùng $s > 0$. Khối 2 trên vi điều khiển chỉ là 1 phép trừ và 1 phép nhân ma trận $3\times 3$.
10. **Đánh giá và thu dữ liệu:** Chỉ tiêu $\sigma_B / B_0 < 2\%$, nhưng tồn tại mức sàn do nhiễu. **Độ phủ mọi hướng quan trọng hơn số lượng điểm.** Không hiệu chuẩn 3D bằng bàn xoay. Phải loại ngoại lai và kiểm tra trên một lần thu khác.

**Bảng công thức tra nhanh:**

| Nội dung | Công thức |
| :--- | :--- |
| Mô hình sai số | $\mathbf{m}_{\text{raw}} = \mathbf{A}\,\mathbf{m}_{\text{true}} + \mathbf{b} + \boldsymbol{\eta}_m$ |
| Hiệu chuẩn (Khối 2) | $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ |
| Mặt bậc hai tổng quát | $\mathbf{m}^T\mathbf{M}\mathbf{m} + \mathbf{n}^T\mathbf{m} + d = 0$ |
| Ràng buộc Ellipsoid | $4J - I^2 = \mathbf{v}_1^T\mathbf{C}_1\mathbf{v}_1 = 1$ |
| Bài toán trị riêng thu gọn | $\mathbf{C}_1^{-1}(\mathbf{S}_{11} - \mathbf{S}_{12}\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T)\mathbf{v}_1 = \lambda\mathbf{v}_1$ |
| Phần bậc nhất | $\mathbf{v}_2 = -\mathbf{S}_{22}^{-1}\mathbf{S}_{12}^T\mathbf{v}_1$ |
| Tâm Ellipsoid (Hard-iron) | $\mathbf{b} = -\tfrac{1}{2}\mathbf{M}^{-1}\mathbf{n}$ |
| Ma trận bù Soft-iron | $\mathbf{A}^{-1} = \frac{B_0}{\sqrt{\mathbf{b}^T\mathbf{M}\mathbf{b} - d}}\,\mathbf{M}^{1/2}$ |
| Căn bậc hai ma trận | $\mathbf{M}^{1/2} = \mathbf{V}\boldsymbol{\Lambda}^{1/2}\mathbf{V}^T$ |
| Sai số hình cầu | $\sigma_B / B_0 = \frac{1}{B_0}\sqrt{\frac{1}{N}\sum(\|\mathbf{m}_{\text{cal},i}\|_2 - B_0)^2} \times 100\%$ |

**Tài liệu tham khảo cho giai đoạn này:**

- Q. Li và J. G. Griffiths, *Least squares ellipsoid specific fitting*, Geometric Modeling and Processing, 2004. Đây là nguồn gốc của ràng buộc $4J - I^2 = 1$ dùng trong dự án.
- A. Fitzgibbon, M. Pilu và R. B. Fisher, *Direct least square fitting of ellipses*, IEEE Transactions on Pattern Analysis and Machine Intelligence, 1999. Đây là phiên bản 2D, nên đọc trước để hiểu ý tưởng.
- Từ khóa tra cứu thêm: *magnetometer calibration ellipsoid fitting*, *hard-iron soft-iron compensation*, *magnetometer accelerometer alignment*.

**Chuẩn bị cho Giai đoạn 3:** Đến đây bạn đã có từ kế sạch sai số tĩnh. Mỗi cảm biến riêng lẻ vẫn có điểm yếu: con quay trôi, gia tốc kế nhiễu và không đo được Yaw, từ kế dễ bị nhiễu môi trường. Giai đoạn 3 sẽ trả lời câu hỏi: *làm sao kết hợp cả ba cảm biến để vừa mượt trong ngắn hạn, vừa không trôi trong dài hạn?* Câu trả lời đi từ bộ lọc bù đơn giản đến bộ lọc Kalman và ESKF.
