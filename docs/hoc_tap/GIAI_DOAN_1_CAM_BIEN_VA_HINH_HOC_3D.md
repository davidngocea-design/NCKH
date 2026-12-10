# GIAI ĐOẠN 1: VẬT LÝ CẢM BIẾN IMU 9 TRỤC & HÌNH HỌC 3D

> Thuộc lộ trình tự học: [`docs/LO_TRINH_HOC.md`](../LO_TRINH_HOC.md) (Giai đoạn 1).
> Thời lượng gợi ý: 3–5 ngày.
> Giai đoạn tiếp theo: Giai đoạn 2, Hiệu chuẩn tĩnh từ kế bằng Ellipsoid Fitting.

---

## 1. Sơ lược mục tiêu của tài liệu

Học xong tài liệu này, bạn cần làm được những việc sau:

1. **Mô tả đúng ba cảm biến đo gì:** con quay hồi chuyển, gia tốc kế và từ kế đo đại lượng vật lý nào, theo đơn vị nào, mỗi loại có điểm mạnh, điểm yếu gì.
2. **Đọc và dùng thành thạo hai hệ tọa độ của dự án:** hệ thân máy **FRD** và hệ tham chiếu **NED**. Biết xác định chiều dương của các trục và chiều dương của góc quay.
3. **Hiểu ba cách biểu diễn hướng xoay trong không gian 3D:** góc Euler, ma trận quay và Quaternion. Biết khi nào dùng cách nào và chuyển đổi qua lại giữa chúng.
4. **Tự tính bằng tay** Roll, Pitch từ gia tốc kế và Yaw từ từ kế (khi cảm biến đứng yên, không có nhiễu), để có trực giác trước khi học bộ lọc Kalman.
5. **Đọc hiểu được** hai tệp mã nguồn [`python_sim/math_utils.py`](../../python_sim/math_utils.py) và [`python_sim/data_generator.py`](../../python_sim/data_generator.py).

---

## 2. Kiến thức cần nắm trước khi vào nội dung chính

Bạn không cần biết trước gì về cảm biến hay bộ lọc. Chỉ cần ôn lại các kiến thức nền dưới đây. Nếu mục nào chưa chắc, hãy ôn mục đó trước (mỗi mục chỉ mất khoảng 30–60 phút).

| Kiến thức nền | Mức độ cần biết | Tự kiểm tra nhanh |
| :--- | :--- | :--- |
| **Lượng giác** (sin, cos, tan) | Biết giá trị tại $0^\circ, 30^\circ, 45^\circ, 60^\circ, 90^\circ$; biết đổi độ sang radian | $\sin 30^\circ = ?$ và $90^\circ$ bằng bao nhiêu rad? |
| **Vector 3D** | Cộng, trừ, nhân với số; độ dài (chuẩn) của vector; tích vô hướng | Độ dài của $[3, 4, 0]^T$ bằng bao nhiêu? |
| **Ma trận** | Nhân ma trận $3\times 3$ với vector $3\times 1$; nhân hai ma trận; chuyển vị | Tích $\mathbf{A}\mathbf{B}$ có luôn bằng $\mathbf{B}\mathbf{A}$ không? |
| **Đạo hàm và tích phân** (ý nghĩa vật lý) | Đạo hàm là "tốc độ thay đổi"; tích phân là "cộng dồn theo thời gian" | Vận tốc không đổi 2 m/s trong 3 s thì đi được bao xa? |
| **Python và NumPy** cơ bản | Chạy được file `.py`; dùng `np.array`, phép nhân ma trận `@` | `np.array([1, 2, 3]) @ np.array([1, 0, 0])` cho kết quả gì? |

<details>
<summary>Đáp án tự kiểm tra</summary>

- $\sin 30^\circ = 0.5$; $90^\circ = \pi/2 \approx 1.5708$ rad.
- $\sqrt{3^2 + 4^2 + 0^2} = 5$.
- Không. Phép nhân ma trận nói chung **không giao hoán**. Tính chất này rất quan trọng khi ghép các phép quay.
- $2 \times 3 = 6$ m. Đây là tích phân của một hằng số theo thời gian.
- `1` (tích vô hướng $1\cdot 1 + 2\cdot 0 + 3\cdot 0$).

</details>

**Tài liệu ôn tập gợi ý:** chuỗi video *Essence of Linear Algebra* của kênh YouTube 3Blue1Brown, các tập về vector, phép biến đổi tuyến tính và nhân ma trận.

---

## 3. Vai trò của Giai đoạn 1 trong toàn bộ dự án

Giai đoạn 1 là **ngôn ngữ chung** của cả dự án. Mọi khối thuật toán phía sau đều dùng đến các khái niệm ở đây:

```mermaid
flowchart LR
    GD1["Giai đoạn 1: Cảm biến, hệ trục FRD/NED, Euler, ma trận quay, Quaternion"]
    K1["Khối 1: Tiền xử lý & đồng bộ trục"]
    K2["Khối 2: Hiệu chuẩn Ellipsoid"]
    K3["Khối 3: Giám sát nhiễu từ"]
    K4["Khối 4: Decoupled ESKF"]
    SIM["Bộ sinh dữ liệu giả lập"]
    GD1 --> K1
    GD1 --> K2
    GD1 --> K3
    GD1 --> K4
    GD1 --> SIM
```

| Thành phần dự án | Dùng kiến thức nào của Giai đoạn 1 |
| :--- | :--- |
| **Khối 1: Tiền xử lý & đồng bộ trục** | Đổi số đếm thô (LSB) sang đơn vị SI; đưa trục của từng cảm biến về đúng chuẩn FRD (Đơn vị 1.2, 1.3–1.5, 1.9) |
| **Khối 2: Hiệu chuẩn Ellipsoid** | Từ trường Trái Đất có độ lớn $B_0$ không đổi, nên khi xoay đủ hướng thì đầu vector vẽ thành một mặt cầu (Đơn vị 1.5) |
| **Khối 3: Giám sát nhiễu từ** | Độ lớn $B_0$, góc nghiêng từ $\delta_0$ và hướng trọng trường (Đơn vị 1.4, 1.5) |
| **Khối 4: Decoupled ESKF** | Tích phân Quaternion từ con quay; dùng gia tốc kế sửa Roll/Pitch; dùng từ kế sửa Yaw (Đơn vị 1.3–1.8) |
| **Bộ sinh dữ liệu giả lập** | Mô hình đo của cả ba cảm biến trong hệ FRD (Đơn vị 1.3–1.5, 1.7) |
| **Thực nghiệm trên bàn xoay** | Hiểu chiều dương của Yaw, căn trục $X_B$ trùng vạch $0^\circ$, kiểm tra dấu của từng trục (Đơn vị 1.2, 1.3) |

> [!WARNING]
> Lỗi hay gặp nhất trong các dự án IMU là **sai hướng hoặc sai dấu trục**, không phải sai thuật toán. Nếu nắm chắc Giai đoạn 1, bạn sẽ tránh được rất nhiều giờ dò lỗi ở Giai đoạn 3 và 4 của lộ trình thực hiện.

---

## 4. Nội dung chính

Phần này gồm **9 đơn vị kiến thức**. Mỗi đơn vị gồm: ý chính, công thức, ví dụ và phần liên hệ với mã nguồn dự án.

| Đơn vị | Tên | Câu hỏi trả lời |
| :---: | :--- | :--- |
| 1.1 | Vector, đơn vị SI và radian | Dự án đo những đại lượng gì, theo đơn vị nào? |
| 1.2 | Hệ tọa độ FRD và NED | "Trục X" là trục nào? Quay theo chiều nào là dương? |
| 1.3 | Con quay hồi chuyển | Gyro đo gì? Vì sao góc tính từ gyro bị trôi? |
| 1.4 | Gia tốc kế | Vì sao gia tốc kế đứng yên lại đo ra $-g$? Tính Roll/Pitch thế nào? |
| 1.5 | Từ kế | Từ trường Trái Đất trông như thế nào? Tính Yaw thế nào? |
| 1.6 | Góc Euler | Roll, Pitch, Yaw là gì? Gimbal Lock là gì? |
| 1.7 | Ma trận quay | Làm sao chuyển một vector từ hệ FRD sang hệ NED? |
| 1.8 | Quaternion | Vì sao bộ lọc dùng 4 con số để biểu diễn hướng? |
| 1.9 | Từ số đếm thô (LSB) đến đơn vị SI | Cảm biến trả về số nguyên, đổi sang đơn vị vật lý thế nào? |

---

### Đơn vị 1.1: Vector, đơn vị SI và radian

**Ý chính:** Mỗi cảm biến trong IMU 9 trục đo một **vector 3 chiều**, nghĩa là 3 con số ứng với 3 trục $X, Y, Z$. Dự án bắt buộc dùng thống nhất các đơn vị sau (theo `docs/PROJECT_SPEC.md`):

| Đại lượng | Ký hiệu | Đơn vị bắt buộc | Cảm biến đo |
| :--- | :--- | :--- | :--- |
| Vận tốc góc | $\boldsymbol{\omega} = [\omega_x, \omega_y, \omega_z]^T$ | $\text{rad/s}$ | Con quay hồi chuyển |
| Gia tốc | $\mathbf{a} = [a_x, a_y, a_z]^T$ | $\text{m/s}^2$ | Gia tốc kế |
| Từ trường | $\mathbf{m} = [m_x, m_y, m_z]^T$ | $\mu\text{T}$ (microtesla) | Từ kế |

**Ba phép toán vector dùng nhiều nhất:**

- **Độ dài (chuẩn Euclid):** $\|\mathbf{v}\|_2 = \sqrt{v_x^2 + v_y^2 + v_z^2}$. Ví dụ: độ lớn từ trường $\|\mathbf{m}\|_2$ dùng trong Khối 3.
- **Tích vô hướng:** $\mathbf{u}^T\mathbf{v} = u_x v_x + u_y v_y + u_z v_z = \|\mathbf{u}\|\,\|\mathbf{v}\|\cos\alpha$, với $\alpha$ là góc giữa hai vector. Phép này dùng để đo góc giữa hai vector.
- **Tích có hướng:** $\mathbf{u} \times \mathbf{v}$ cho ra vector vuông góc với cả $\mathbf{u}$ và $\mathbf{v}$, có chiều theo quy tắc bàn tay phải. Phép này xuất hiện trong phép nhân Quaternion (Đơn vị 1.8).

**Vì sao bắt buộc dùng radian thay vì độ?**

- Các hàm `np.sin`, `np.cos` trong Python và `sinf`, `cosf` trong C đều nhận đầu vào là **radian**.
- Các công thức động học như $\theta = \int \omega\,dt$ hay khai triển $\sin\theta \approx \theta$ khi $\theta$ nhỏ chỉ đúng khi dùng radian.
- Quy tắc của dự án: **tính toán bên trong luôn dùng radian**; chỉ đổi sang độ khi in kết quả hoặc vẽ đồ thị.

$$\theta_{\text{rad}} = \theta_{\text{độ}} \cdot \frac{\pi}{180}, \qquad \theta_{\text{độ}} = \theta_{\text{rad}} \cdot \frac{180}{\pi}$$

> [!NOTE]
> Datasheet của con quay thường ghi đơn vị là $^\circ/\text{s}$ (dps). Phải đổi sang $\text{rad/s}$ ngay ở Khối 1, trước khi đưa vào bộ lọc.

---

### Đơn vị 1.2: Hệ tọa độ FRD (thân máy) và NED (tham chiếu)

**Ý chính:** Cùng một vector (ví dụ trọng lực) sẽ có tọa độ khác nhau tùy theo hệ trục ta đứng để quan sát. Dự án dùng hai hệ trục, cả hai đều là **hệ thuận (quy tắc bàn tay phải)**:

| Hệ tọa độ | Ký hiệu | Trục X | Trục Y | Trục Z | Gắn với |
| :--- | :---: | :--- | :--- | :--- | :--- |
| **Thân máy (Body)** | $\{B\}$ – **FRD** | Forward: hướng mũi cảm biến, trùng vạch $0^\circ$ của bàn xoay | Right: bên phải | Down: hướng xuống | Cảm biến, quay theo cảm biến |
| **Tham chiếu (World)** | $\{N\}$ – **NED** | North: Bắc **từ trường** | East: Đông | Down: hướng xuống, theo trọng trường | Mặt đất, đứng yên |

**Quy tắc bàn tay phải:**

- Kiểm tra hệ thuận: duỗi ngón cái theo $X$, ngón trỏ theo $Y$, thì ngón giữa gập vuông góc chỉ chiều $Z$. Với FRD: ngón cái chỉ về trước, ngón trỏ chỉ sang phải, ngón giữa chỉ xuống dưới.
- Chiều dương của góc quay quanh một trục: nắm tay phải sao cho ngón cái chỉ theo chiều dương của trục, bốn ngón còn lại cong theo chiều quay dương.

**Hệ quả quan trọng cho bàn xoay:** Trục $Z$ hướng **xuống**, nên chiều quay dương quanh $Z$ là chiều **kim đồng hồ khi nhìn từ trên xuống**, tức là cảm biến **quay sang phải**. Chiều này khớp với cách đọc la bàn: Bắc $0^\circ$, Đông $90^\circ$, Nam $180^\circ$, Tây $270^\circ$.

| Chuyển động | Vận tốc góc trong FRD | Góc thay đổi |
| :--- | :--- | :--- |
| Nghiêng cánh phải xuống | $\omega_x > 0$ | Roll $\phi$ tăng |
| Ngóc mũi lên | $\omega_y > 0$ | Pitch $\theta$ tăng |
| Quay sang phải (kim đồng hồ nhìn từ trên) | $\omega_z > 0$ | Yaw $\psi$ tăng |

> [!CAUTION]
> Nhiều tài liệu và thư viện khác dùng hệ **ENU** (East–North–Up) hoặc **FLU** (Forward–Left–Up), ví dụ ROS và Android. Hình vẽ trục trên vỏ cảm biến cũng thường không phải FRD. **Không được trộn công thức từ các nguồn khác vào dự án mà chưa đổi về FRD/NED.**

---

### Đơn vị 1.3: Con quay hồi chuyển (Gyroscope)

**Ý chính:** Con quay đo **vận tốc góc** của cảm biến, biểu diễn trong hệ thân FRD, đơn vị $\text{rad/s}$. Muốn ra góc thì phải **tích phân** (cộng dồn) theo thời gian.

**Mô hình đo** (dùng trong [`data_generator.py`](../../python_sim/data_generator.py)):

$$\boldsymbol{\omega}_{\text{đo}} = \boldsymbol{\omega}_{\text{thật}} + \mathbf{b}_g + \boldsymbol{\eta}_g$$

- $\mathbf{b}_g$: **thiên vị (bias)**. Khi cảm biến đứng yên, con quay vẫn đọc ra một giá trị khác 0. Bias trôi chậm theo nhiệt độ và thời gian.
- $\boldsymbol{\eta}_g$: **nhiễu trắng**, dao động ngẫu nhiên quanh 0 ở mỗi mẫu đo.

**Vì sao góc tính từ con quay bị trôi?** Xét trường hợp đơn giản chỉ quay quanh trục $Z$. Tích phân rời rạc với chu kỳ $\Delta t = 0.01\text{ s}$ ($100\text{ Hz}$):

$$\hat{\psi}_k = \hat{\psi}_{k-1} + \omega_{z,k}\,\Delta t$$

Nếu bias là hằng số $b$, sai số góc tăng **tuyến tính** theo thời gian: $e_\psi(t) = b \cdot t$.

> **Ví dụ:** Bộ giả lập đang dùng bias trục $Z$ là $b_z = 0.015\text{ rad/s}$. Sau 60 s: $e_\psi = 0.015 \times 60 = 0.9\text{ rad} \approx 51.6^\circ$.
>
> So sánh với nhiễu trắng $\sigma_g = 0.004\text{ rad/s}$: sau $N = 6000$ mẫu, độ lệch chuẩn của góc chỉ khoảng $\sigma_g\,\Delta t\,\sqrt{N} = 0.004 \times 0.01 \times \sqrt{6000} \approx 0.0031\text{ rad} \approx 0.18^\circ$.
>
> **Kết luận:** Bias gây trôi góc nghiêm trọng hơn nhiều so với nhiễu trắng. Vì vậy bộ lọc ESKF ở Khối 4 đưa $\mathbf{b}_g$ vào vector trạng thái để **ước lượng và trừ bias liên tục**.

| Điểm mạnh | Điểm yếu |
| :--- | :--- |
| Phản ứng nhanh, mượt khi quay; không bị ảnh hưởng bởi từ trường hay gia tốc tuyến tính | Chỉ cho biết góc **thay đổi bao nhiêu**, không cho biết góc tuyệt đối; sai số tích lũy không giới hạn theo thời gian |

---

### Đơn vị 1.4: Gia tốc kế (Accelerometer)

**Ý chính:** Gia tốc kế **không** đo trực tiếp gia tốc chuyển động. Nó đo **lực riêng (specific force)**, tức là gia tốc chuyển động trừ đi gia tốc trọng trường, biểu diễn trong hệ FRD:

$$\mathbf{a}_{\text{đo}} = \mathbf{R}_N^B\,(\mathbf{a}_{\text{chuyển động}}^{N} - \mathbf{g}_N) + \boldsymbol{\eta}_a, \qquad \mathbf{g}_N = [0,\ 0,\ g]^T,\ g = 9.80665\text{ m/s}^2$$

Ma trận $\mathbf{R}_N^B$ đổi vector từ hệ NED sang hệ FRD (xem Đơn vị 1.7).

**Khi cảm biến đứng yên** ($\mathbf{a}_{\text{chuyển động}} = \mathbf{0}$): $\mathbf{a}_{\text{đo}} = -\mathbf{R}_N^B\,\mathbf{g}_N$.

- **Đặt phẳng trên bàn:** $\mathbf{R}_N^B = \mathbf{I}$, nên $\mathbf{a}_{\text{đo}} = [0, 0, -9.80665]^T$.
- **Giải thích trực quan:** Mặt bàn đẩy cảm biến **lên trên** để chống lại trọng lực. Trục $Z$ của FRD hướng xuống, nên lực đẩy lên mang dấu âm. Khi rơi tự do, gia tốc kế đọc ra $[0, 0, 0]^T$.

**Biểu thức đầy đủ khi đứng yên**, với góc Roll $\phi$ và Pitch $\theta$:

$$\mathbf{a}_{\text{đo}} = \begin{bmatrix} g\sin\theta \\ -g\cos\theta\sin\phi \\ -g\cos\theta\cos\phi \end{bmatrix}$$

**Tính ngược Roll và Pitch từ gia tốc kế:**

$$\phi = \operatorname{atan2}(-a_y,\ -a_z), \qquad \theta = \operatorname{atan2}\!\left(a_x,\ \sqrt{a_y^2 + a_z^2}\right)$$

> [!NOTE]
> Hàm $\operatorname{atan2}(y, x)$ trả về góc trong khoảng $(-\pi, \pi]$ và tự xác định đúng góc phần tư dựa vào dấu của $x$ và $y$. Hàm $\arctan(y/x)$ thông thường không làm được điều này và còn lỗi khi $x = 0$. Trong code dùng `np.arctan2(y, x)` hoặc `atan2f(y, x)`.

**Vì sao gia tốc kế không đo được Yaw?** Trong biểu thức trên **không có** $\psi$. Khi xoay cảm biến quanh trục thẳng đứng (chính là trục trọng lực), vector trọng lực nhìn từ cảm biến không đổi.

| Điểm mạnh | Điểm yếu |
| :--- | :--- |
| Cho Roll, Pitch tuyệt đối, không trôi theo thời gian | Không đo được Yaw; bị sai khi có gia tốc tuyến tính (rung, tăng tốc); nhiễu lớn ở tần số cao |

Vì điểm yếu thứ hai, bộ lọc chỉ tin gia tốc kế khi $\big|\,\|\mathbf{a}_{\text{đo}}\|_2 - g\,\big| < \epsilon_a$, tức là khi độ lớn đo được gần bằng $g$.

---

### Đơn vị 1.5: Từ kế (Magnetometer)

**Ý chính:** Từ kế đo **vector từ trường** tại vị trí cảm biến, biểu diễn trong hệ FRD, đơn vị $\mu\text{T}$. Ở vùng không có nhiễu, đó là từ trường Trái Đất. Vector này **không nằm ngang** mà chúc xuống (ở Bắc bán cầu) một góc gọi là **góc nghiêng từ $\delta_0$** (magnetic inclination / dip).

**Từ trường chuẩn trong hệ NED** (hàm `magnetic_reference_ned` trong [`data_generator.py`](../../python_sim/data_generator.py)):

$$\mathbf{m}_N = \begin{bmatrix} B_0\cos\delta_0 \\ 0 \\ B_0\sin\delta_0 \end{bmatrix} = \begin{bmatrix} B_h \\ 0 \\ B_v \end{bmatrix}$$

- $B_0$: độ lớn từ trường Trái Đất. Trên toàn cầu, giá trị này nằm trong khoảng xấp xỉ $25\text{–}65\ \mu\text{T}$. Bộ giả lập đang dùng $45\ \mu\text{T}$.
- $\delta_0$: góc nghiêng từ, thay đổi theo vĩ độ. Bộ giả lập đang dùng $28^\circ$ làm giá trị minh họa.
- Thành phần Đông bằng 0 vì dự án quy ước trục $X_N$ là **Bắc từ trường**, không phải Bắc địa lý. Nhờ vậy không cần hiệu chỉnh độ lệch từ (declination).

> [!IMPORTANT]
> Khi làm thực nghiệm, phải **tra $B_0$ và $\delta_0$ đúng tại vị trí phòng thí nghiệm** bằng mô hình từ trường chuẩn **WMM** hoặc **IGRF**. NOAA có công cụ tính trực tuyến miễn phí. Không dùng các giá trị minh họa của bộ giả lập cho phép đo thật.

**Mô hình đo:**

$$\mathbf{m}_{\text{đo}} = \mathbf{R}_N^B\,\mathbf{m}_N + \text{(các sai số)}$$

Các sai số gồm méo Hard-iron/Soft-iron, sẽ học ở **Giai đoạn 2**, và nhiễu từ cục bộ, sẽ học ở **Giai đoạn 4**.

**Tính Yaw từ từ kế (la bàn có bù nghiêng):**

1. Dùng Roll $\phi$ và Pitch $\theta$ để "đặt phẳng" vector đo được, tức là chiếu nó về mặt phẳng ngang:

$$m_{hx} = m_x\cos\theta + m_y\sin\theta\sin\phi + m_z\sin\theta\cos\phi, \qquad m_{hy} = m_y\cos\phi - m_z\sin\phi$$

2. Tính góc hướng:

$$\psi = \operatorname{atan2}(-m_{hy},\ m_{hx})$$

**Kiểm tra với cảm biến đặt phẳng** ($\phi = \theta = 0$):

- Mũi hướng Bắc: $\mathbf{m}_{\text{đo}} = [B_h, 0, B_v]^T$, nên $\psi = \operatorname{atan2}(0, B_h) = 0^\circ$.
- Mũi hướng Đông: $\mathbf{m}_{\text{đo}} = [0, -B_h, B_v]^T$, nên $\psi = \operatorname{atan2}(B_h, 0) = 90^\circ$.

| Điểm mạnh | Điểm yếu |
| :--- | :--- |
| Cho Yaw tuyệt đối, không trôi theo thời gian | Rất dễ nhiễu bởi sắt thép, nam châm, động cơ, dây dẫn có dòng điện; cần hiệu chuẩn; cần biết Roll/Pitch chính xác mới tính được Yaw |

**Tổng hợp ba cảm biến**, cũng là lý do phải hợp nhất cảm biến:

| | Roll / Pitch | Yaw | Ngắn hạn | Dài hạn |
| :--- | :---: | :---: | :---: | :---: |
| Con quay | ✓ (tương đối) | ✓ (tương đối) | **Tốt** | Trôi |
| Gia tốc kế | ✓ (tuyệt đối) | ✗ | Nhiễu | **Tốt** |
| Từ kế | ✗ | ✓ (tuyệt đối) | Nhiễu | **Tốt** nếu không có nhiễu từ |

---

### Đơn vị 1.6: Góc Euler (Roll, Pitch, Yaw)

**Ý chính:** Mọi hướng xoay 3D có thể mô tả bằng **3 phép quay liên tiếp quanh 3 trục**. Dự án dùng thứ tự **Z–Y–X** (quay quanh trục của chính vật thể):

1. Quay quanh $Z$ một góc **Yaw $\psi$**: góc hướng, tức là mũi chỉ về đâu.
2. Quay quanh $Y$ mới một góc **Pitch $\theta$**: góc ngóc/chúc mũi.
3. Quay quanh $X$ mới một góc **Roll $\phi$**: góc nghiêng cánh.

**Thứ tự quay rất quan trọng.** Hãy thử với một cuốn sách: quay $90^\circ$ quanh $Z$ rồi $90^\circ$ quanh $Y$ sẽ cho kết quả khác với quay quanh $Y$ trước rồi mới quay quanh $Z$. Đây chính là tính không giao hoán của phép nhân ma trận.

**Liên hệ giữa tốc độ thay đổi góc Euler và vận tốc góc con quay đo được** (hàm `euler_rates_to_body_omega` trong [`math_utils.py`](../../python_sim/math_utils.py)):

$$\begin{bmatrix} \omega_x \\ \omega_y \\ \omega_z \end{bmatrix} = \begin{bmatrix} 1 & 0 & -\sin\theta \\ 0 & \cos\phi & \sin\phi\cos\theta \\ 0 & -\sin\phi & \cos\phi\cos\theta \end{bmatrix} \begin{bmatrix} \dot\phi \\ \dot\theta \\ \dot\psi \end{bmatrix}$$

**Chiều ngược lại**, tính tốc độ thay đổi góc Euler từ con quay:

$$\dot\phi = \omega_x + \tan\theta\,(\sin\phi\,\omega_y + \cos\phi\,\omega_z), \qquad \dot\theta = \cos\phi\,\omega_y - \sin\phi\,\omega_z, \qquad \dot\psi = \frac{\sin\phi\,\omega_y + \cos\phi\,\omega_z}{\cos\theta}$$

**Gimbal Lock (khóa khớp):** Khi $\theta = \pm 90^\circ$ thì $\cos\theta = 0$, nên $\tan\theta$ và $1/\cos\theta$ tiến ra vô cùng. Lúc này Roll và Yaw trở thành cùng một phép quay; ta mất một bậc tự do và công thức tích phân bị lỗi.

| Điểm mạnh | Điểm yếu |
| :--- | :--- |
| Trực quan, dễ hiểu, dễ hiển thị; dùng để **báo cáo kết quả** và so với vạch chia độ | Bị Gimbal Lock; Yaw bị nhảy từ $+180^\circ$ sang $-180^\circ$; không phù hợp để tích phân bên trong bộ lọc |

> [!NOTE]
> Khi so sánh Yaw ước lượng với Ground Truth, phải đưa hiệu số về khoảng $[-\pi, \pi)$. Nếu không, sai số giữa $179^\circ$ và $-179^\circ$ sẽ bị tính là $358^\circ$ thay vì $2^\circ$. Hàm `wrap_angle_rad` trong [`math_utils.py`](../../python_sim/math_utils.py) làm việc này.

---

### Đơn vị 1.7: Ma trận quay (Rotation Matrix)

**Ý chính:** Ma trận quay $\mathbf{R}_B^N$ kích thước $3\times 3$ đổi tọa độ của một vector từ hệ FRD sang hệ NED:

$$\mathbf{v}_N = \mathbf{R}_B^N\,\mathbf{v}_B, \qquad \mathbf{v}_B = \mathbf{R}_N^B\,\mathbf{v}_N, \qquad \mathbf{R}_N^B = (\mathbf{R}_B^N)^{-1} = (\mathbf{R}_B^N)^T$$

**Tạo ma trận từ góc Euler Z–Y–X** (hàm `euler_zyx_to_rotmat`):

$$\mathbf{R}_B^N = \mathbf{R}_z(\psi)\,\mathbf{R}_y(\theta)\,\mathbf{R}_x(\phi)$$

với các ma trận quay cơ bản:

$$\mathbf{R}_x(\phi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi & \cos\phi \end{bmatrix}, \quad \mathbf{R}_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}, \quad \mathbf{R}_z(\psi) = \begin{bmatrix} \cos\psi & -\sin\psi & 0 \\ \sin\psi & \cos\psi & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

**Các tính chất của ma trận quay** (tập hợp các ma trận này gọi là $SO(3)$):

- $\mathbf{R}^T\mathbf{R} = \mathbf{I}$, tức là nghịch đảo chỉ cần chuyển vị. Phép tính này rất rẻ trên vi điều khiển.
- $\det(\mathbf{R}) = +1$.
- Phép quay giữ nguyên độ dài vector: $\|\mathbf{R}\mathbf{v}\|_2 = \|\mathbf{v}\|_2$. Đây là lý do độ lớn từ trường đo được không đổi khi xoay cảm biến (cơ sở của Khối 2 và Khối 3).
- Cột thứ $i$ của $\mathbf{R}_B^N$ chính là trục thứ $i$ của hệ FRD, biểu diễn trong hệ NED.

**Lấy lại góc Euler từ ma trận** (với $R_{ij}$ là phần tử hàng $i$, cột $j$ của $\mathbf{R}_B^N$):

$$\theta = -\arcsin(R_{31}), \qquad \phi = \operatorname{atan2}(R_{32},\ R_{33}), \qquad \psi = \operatorname{atan2}(R_{21},\ R_{11})$$

| Điểm mạnh | Điểm yếu |
| :--- | :--- |
| Xoay vector bằng một phép nhân ma trận; không bị Gimbal Lock | Dùng 9 số để biểu diễn 3 bậc tự do; sau nhiều phép tính, sai số làm tròn làm ma trận mất tính trực giao |

---

### Đơn vị 1.8: Quaternion

**Ý chính:** Quaternion đơn vị dùng **4 con số** để biểu diễn hướng xoay. Đây là cách biểu diễn **chính bên trong bộ lọc ESKF** của dự án.

$$\mathbf{q} = \begin{bmatrix} q_w \\ q_x \\ q_y \\ q_z \end{bmatrix} = \begin{bmatrix} \cos(\alpha/2) \\ \mathbf{u}\,\sin(\alpha/2) \end{bmatrix}, \qquad \|\mathbf{q}\|_2 = 1$$

**Ý nghĩa hình học:** Mọi hướng xoay đều tương đương với **một phép quay duy nhất** một góc $\alpha$ quanh một trục $\mathbf{u}$ (vector đơn vị). Quaternion chỉ là cách "đóng gói" cặp (trục, góc) này.

**Phép nhân Quaternion (tích Hamilton)**, viết $\mathbf{p} = [p_w, \mathbf{p}_v]$ với $\mathbf{p}_v$ là phần vector 3 chiều:

$$\mathbf{p} \otimes \mathbf{q} = \begin{bmatrix} p_w q_w - \mathbf{p}_v^T\mathbf{q}_v \\ p_w\,\mathbf{q}_v + q_w\,\mathbf{p}_v + \mathbf{p}_v \times \mathbf{q}_v \end{bmatrix}$$

Phép nhân này cũng **không giao hoán**: $\mathbf{p}\otimes\mathbf{q} \ne \mathbf{q}\otimes\mathbf{p}$. Ghép hai phép quay liên tiếp bằng cách nhân hai Quaternion.

**Các phép dùng thường xuyên:**

- **Liên hợp (nghịch đảo của Quaternion đơn vị):** $\mathbf{q}^* = [q_w, -q_x, -q_y, -q_z]^T$, tương ứng với phép quay ngược lại.
- **Xoay một vector:** $[0, \mathbf{v}_N] = \mathbf{q} \otimes [0, \mathbf{v}_B] \otimes \mathbf{q}^*$. Kết quả tương đương $\mathbf{v}_N = \mathbf{R}_B^N(\mathbf{q})\,\mathbf{v}_B$.
- **Đổi sang ma trận quay:** hàm `quaternion_to_rotmat` trong [`math_utils.py`](../../python_sim/math_utils.py).
- **Đổi sang góc Euler:**

$$\phi = \operatorname{atan2}\big(2(q_w q_x + q_y q_z),\ 1 - 2(q_x^2 + q_y^2)\big), \quad \theta = \arcsin\big(2(q_w q_y - q_x q_z)\big), \quad \psi = \operatorname{atan2}\big(2(q_w q_z + q_x q_y),\ 1 - 2(q_y^2 + q_z^2)\big)$$

- **Tính kép:** $\mathbf{q}$ và $-\mathbf{q}$ biểu diễn **cùng một** hướng, vì quay $\alpha$ quanh $\mathbf{u}$ giống quay $2\pi - \alpha$ quanh $-\mathbf{u}$. Hàm `normalize_quaternion` trong dự án luôn chọn nghiệm có $q_w \ge 0$ cho thống nhất.

**Động học Quaternion**, là phương trình mà Khối 4 dùng ở bước dự đoán:

$$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix} 0 \\ \boldsymbol{\omega}_B \end{bmatrix}$$

**Dạng rời rạc ở $100\text{ Hz}$**, giả sử $\boldsymbol{\omega}$ không đổi trong một chu kỳ $\Delta t$:

$$\mathbf{q}_{k} = \mathbf{q}_{k-1} \otimes \begin{bmatrix} \cos\left(\frac{\|\boldsymbol{\omega}\|\Delta t}{2}\right) \\ \frac{\boldsymbol{\omega}}{\|\boldsymbol{\omega}\|}\sin\left(\frac{\|\boldsymbol{\omega}\|\Delta t}{2}\right) \end{bmatrix}, \quad \text{sau đó chuẩn hóa lại } \mathbf{q}_k \leftarrow \frac{\mathbf{q}_k}{\|\mathbf{q}_k\|_2}$$

Khi $\|\boldsymbol{\omega}\| \approx 0$, dùng xấp xỉ $[1,\ \tfrac{1}{2}\boldsymbol{\omega}\Delta t]^T$ rồi chuẩn hóa, để tránh chia cho 0.

**So sánh ba cách biểu diễn:**

| Tiêu chí | Góc Euler | Ma trận quay | Quaternion |
| :--- | :---: | :---: | :---: |
| Số tham số | 3 | 9 | 4 |
| Gimbal Lock | **Có** | Không | Không |
| Trực quan với con người | **Rất tốt** | Trung bình | Kém |
| Giữ đúng sau nhiều bước tính | Không áp dụng | Khó (phải trực giao hóa lại) | **Dễ** (chỉ cần chuẩn hóa) |
| Vai trò trong dự án | Báo cáo kết quả, so với Ground Truth | Xoay vector, tính Jacobian | **Trạng thái bên trong bộ lọc** |

---

### Đơn vị 1.9: Từ số đếm thô (LSB) đến đơn vị SI

**Ý chính:** Thanh ghi của cảm biến chỉ chứa **số nguyên có dấu** (thường 16 bit, từ $-32768$ đến $32767$), gọi là số đếm thô hay LSB. Khối 1 phải đổi các số này sang đơn vị SI và đưa về đúng hệ FRD.

**Công thức chung:**

$$\text{giá trị SI} = \frac{\text{số đếm thô}}{\text{độ nhạy (LSB / đơn vị)}} \times \text{hệ số đổi đơn vị}$$

> **Ví dụ** với con quay của MPU-9250 ở thang đo $\pm 2000\ ^\circ/\text{s}$, độ nhạy theo datasheet là $16.4\ \text{LSB}/(^\circ/\text{s})$. Số đếm thô bằng $164$ ứng với:
>
> $$\omega = \frac{164}{16.4} \times \frac{\pi}{180} = 10\ ^\circ/\text{s} \approx 0.1745\ \text{rad/s}$$

> [!IMPORTANT]
> Độ nhạy phụ thuộc vào **dòng cảm biến** và **thang đo** đã cấu hình. Luôn lấy giá trị từ **datasheet của đúng linh kiện nhóm mua**. Gia tốc kế thường cho kết quả theo đơn vị $g$, phải nhân thêm $9.80665$ để ra $\text{m/s}^2$.

**Đồng bộ trục về FRD:** Sau khi đổi đơn vị, nhân với ma trận hoán đổi/đảo dấu $\mathbf{P}$. Đây là ma trận có mỗi hàng và mỗi cột chỉ có đúng một phần tử bằng $\pm 1$, còn lại bằng 0:

$$\mathbf{v}_{\text{FRD}} = \mathbf{P}\,\mathbf{v}_{\text{cảm biến}}, \qquad \text{ví dụ: } \mathbf{P} = \begin{bmatrix} 0 & 1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix}$$

Ma trận ví dụ trên có nghĩa: trục $X$ mới lấy trục $Y$ cũ, trục $Y$ mới lấy trục $X$ cũ, trục $Z$ đổi dấu. Trên một số cảm biến (ví dụ MPU-9250), từ kế là một chip riêng nằm bên trong, có hướng trục **khác** với gia tốc kế và con quay. Vì vậy mỗi cảm biến cần một ma trận $\mathbf{P}$ riêng, được xác định bằng datasheet **và kiểm tra lại bằng thực nghiệm** (xem Giai đoạn 3 trong `docs/LO_TRINH_THUC_HIEN.md`).

---

## 5. Thực hành gắn với mã nguồn dự án

Chạy các lệnh sau từ thư mục gốc dự án `NCKH/`.

**Bài thực hành 1: Kiểm tra gia tốc kế khi ngóc mũi lên $30^\circ$.**

```python
import numpy as np
from python_sim.math_utils import euler_zyx_to_rotmat

g_ned = np.array([0.0, 0.0, 9.80665])          # trọng trường trong NED (m/s^2)
R_b2n = euler_zyx_to_rotmat(0.0, np.deg2rad(30.0), 0.0)
a_meas = -R_b2n.T @ g_ned                       # a_đo = -R_N^B * g_N
print(a_meas)                                   # kỳ vọng ≈ [4.903, 0, -8.493]

roll = np.arctan2(-a_meas[1], -a_meas[2])
pitch = np.arctan2(a_meas[0], np.hypot(a_meas[1], a_meas[2]))
print(np.rad2deg([roll, pitch]))                # kỳ vọng ≈ [0, 30]
```

**Bài thực hành 2: Kiểm tra Euler, ma trận quay và Quaternion cho cùng một kết quả.**

```python
import numpy as np
from python_sim.math_utils import euler_zyx_to_rotmat, euler_zyx_to_quaternion, quaternion_to_rotmat

r, p, y = np.deg2rad([10.0, -20.0, 135.0])
R1 = euler_zyx_to_rotmat(r, p, y)
R2 = quaternion_to_rotmat(euler_zyx_to_quaternion(r, p, y))
print(np.max(np.abs(R1 - R2)))                  # kỳ vọng ≈ 0 (cỡ 1e-16)
print(np.round(R1.T @ R1, 12))                  # kỳ vọng: ma trận đơn vị
```

**Bài thực hành 3: Tự viết hàm tính Yaw từ từ kế.** Viết hàm `yaw_from_mag(m, roll, pitch)` theo công thức ở Đơn vị 1.5. Sau đó tạo $\mathbf{m}_{\text{đo}} = \mathbf{R}_N^B\,\mathbf{m}_N$ với một bộ góc $(\phi, \theta, \psi)$ tùy chọn (dùng `magnetic_reference_ned` trong [`data_generator.py`](../../python_sim/data_generator.py)) và kiểm tra xem hàm có trả lại đúng $\psi$ hay không.

**Bài thực hành 4: Đọc code.** Đọc [`test_turntable_frd_ned_convention`](../../python_sim/tests/test_calibration.py) và giải thích bằng lời vì sao giá trị kỳ vọng là `[0, 0, -9.80665]`.

---

## 6. Câu hỏi tự kiểm tra

1. Cảm biến đặt phẳng, mũi hướng **Đông**, không nhiễu. Gia tốc kế và từ kế lý tưởng đọc ra bao nhiêu (theo $g$, $B_h$, $B_v$)?
2. Đặt cảm biến lên bàn xoay rồi quay theo chiều kim đồng hồ (nhìn từ trên xuống). Dấu của $\omega_z$ là gì? Yaw tăng hay giảm?
3. Con quay có bias trục $Z$ là $0.01\text{ rad/s}$ và không được bù. Sau 2 phút, Yaw tính từ con quay sai khoảng bao nhiêu độ?
4. Vì sao gia tốc kế không thể dùng để tính Yaw?
5. Vì sao bộ lọc dùng Quaternion bên trong nhưng vẫn báo cáo kết quả bằng góc Euler?
6. $\mathbf{q}$ và $-\mathbf{q}$ khác nhau như thế nào về mặt hướng xoay?
7. Yaw ước lượng là $178^\circ$, Ground Truth là $-179^\circ$. Sai số đúng là bao nhiêu?

<details>
<summary>Đáp án gợi ý</summary>

1. Gia tốc kế: $[0, 0, -g]^T$. Từ kế: $[0, -B_h, B_v]^T$.
2. $\omega_z > 0$, Yaw tăng (cảm biến đang quay sang phải).
3. $0.01 \times 120 = 1.2\text{ rad} \approx 68.8^\circ$.
4. Khi xoay quanh trục thẳng đứng, vector trọng lực nhìn từ cảm biến không thay đổi. Biểu thức của $\mathbf{a}_{\text{đo}}$ không chứa $\psi$.
5. Quaternion không bị Gimbal Lock và dễ giữ đúng khi tích phân (chỉ cần chuẩn hóa). Góc Euler trực quan hơn và so sánh trực tiếp được với vạch chia độ của bàn xoay.
6. Không khác nhau. Cả hai biểu diễn cùng một hướng xoay.
7. Hiệu số $178^\circ - (-179^\circ) = 357^\circ$. Đưa về khoảng $[-180^\circ, 180^\circ)$ được $-3^\circ$, tức là sai số có độ lớn $3^\circ$.

</details>

---

## 7. Tóm lược nội dung

**Những điều cốt lõi cần nhớ:**

1. **Đơn vị:** Bên trong dự án luôn dùng $\text{rad/s}$, $\text{m/s}^2$, $\mu\text{T}$ và radian. Chỉ đổi sang độ khi hiển thị.
2. **Hệ trục:** Thân máy là **FRD** (trước, phải, xuống), tham chiếu là **NED** (Bắc từ trường, Đông, xuống). Cả hai đều là hệ thuận. Yaw dương nghĩa là quay sang phải, khớp với la bàn.
3. **Con quay** đo vận tốc góc: nhanh và mượt trong ngắn hạn, nhưng **bias làm góc trôi tuyến tính theo thời gian**. Vì vậy ESKF phải ước lượng $\mathbf{b}_g$.
4. **Gia tốc kế** đo lực riêng: khi đứng yên đo $-\mathbf{R}_N^B\mathbf{g}_N$ (đặt phẳng là $[0, 0, -g]^T$). Cho **Roll/Pitch tuyệt đối**, nhưng không đo được Yaw và bị sai khi có gia tốc tuyến tính.
5. **Từ kế** đo vector từ trường $\mathbf{m}_N = [B_0\cos\delta_0, 0, B_0\sin\delta_0]^T$. Cho **Yaw tuyệt đối** sau khi bù nghiêng, nhưng rất dễ nhiễu. Phải tra $B_0$, $\delta_0$ thật bằng WMM/IGRF.
6. **Không cảm biến nào tự đủ.** Đó là lý do phải hợp nhất cảm biến (Giai đoạn 3) và kháng nhiễu từ (Giai đoạn 4).
7. **Góc Euler** (Z–Y–X) trực quan nhưng bị Gimbal Lock tại $\theta = \pm 90^\circ$. Dùng để **báo cáo kết quả**; nhớ đưa sai số Yaw về khoảng $[-\pi, \pi)$.
8. **Ma trận quay** đổi vector giữa hai hệ trục, có $\mathbf{R}^{-1} = \mathbf{R}^T$ và giữ nguyên độ dài vector.
9. **Quaternion** dùng 4 số, không bị Gimbal Lock, dễ chuẩn hóa. Đây là **trạng thái bên trong bộ lọc**, được cập nhật bằng $\dot{\mathbf{q}} = \tfrac{1}{2}\mathbf{q}\otimes[0, \boldsymbol{\omega}]^T$.
10. **Khối 1** đổi số đếm thô sang đơn vị SI theo độ nhạy trong datasheet, rồi đưa trục về FRD bằng ma trận $\mathbf{P}$ riêng cho từng cảm biến, phải **kiểm tra lại bằng thực nghiệm**.

**Bảng công thức tra nhanh:**

| Nội dung | Công thức |
| :--- | :--- |
| Gia tốc kế khi đứng yên | $\mathbf{a}_{\text{đo}} = -\mathbf{R}_N^B\,[0, 0, g]^T = [g\sin\theta,\ -g\cos\theta\sin\phi,\ -g\cos\theta\cos\phi]^T$ |
| Roll, Pitch từ gia tốc kế | $\phi = \operatorname{atan2}(-a_y, -a_z)$, $\theta = \operatorname{atan2}(a_x, \sqrt{a_y^2 + a_z^2})$ |
| Từ trường chuẩn trong NED | $\mathbf{m}_N = [B_0\cos\delta_0,\ 0,\ B_0\sin\delta_0]^T$ |
| Yaw từ từ kế (có bù nghiêng) | $\psi = \operatorname{atan2}(m_z\sin\phi - m_y\cos\phi,\ m_x\cos\theta + m_y\sin\theta\sin\phi + m_z\sin\theta\cos\phi)$ |
| Ma trận quay từ Euler | $\mathbf{R}_B^N = \mathbf{R}_z(\psi)\mathbf{R}_y(\theta)\mathbf{R}_x(\phi)$, $\mathbf{R}_N^B = (\mathbf{R}_B^N)^T$ |
| Quaternion theo trục và góc | $\mathbf{q} = [\cos(\alpha/2),\ \mathbf{u}\sin(\alpha/2)]^T$ |
| Động học Quaternion | $\dot{\mathbf{q}} = \tfrac{1}{2}\,\mathbf{q}\otimes[0,\ \boldsymbol{\omega}_B]^T$ |
| Trôi góc do bias | $e(t) = b \cdot t$ |

**Chuẩn bị cho Giai đoạn 2:** Bạn đã biết từ trường Trái Đất có độ lớn $B_0$ không đổi và phép quay giữ nguyên độ dài vector. Vì vậy, khi xoay một từ kế lý tưởng theo mọi hướng, đầu vector đo được sẽ vẽ thành **một mặt cầu bán kính $B_0$**. Giai đoạn 2 sẽ trả lời câu hỏi: *vì sao từ kế thật lại vẽ ra một hình quả trứng lệch tâm, và làm thế nào để nắn nó về lại mặt cầu?*
