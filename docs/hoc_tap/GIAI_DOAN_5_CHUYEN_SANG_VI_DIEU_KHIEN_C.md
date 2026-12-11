# GIAI ĐOẠN 5: CHUYỂN THUẬT TOÁN TỪ PYTHON SANG VI ĐIỀU KHIỂN C/C++

> Thuộc lộ trình tự học: [`docs/LO_TRINH_HOC.md`](../LO_TRINH_HOC.md) (Giai đoạn 5).
> Thời lượng gợi ý: 1–2 tuần.
> Giai đoạn trước: [Giai đoạn 4, Kháng nhiễu từ cục bộ và bộ lọc tách nhánh](GIAI_DOAN_4_KHANG_NHIEU_TU_VA_TACH_NHANH.md).
> Bước tiếp theo sau khi học xong 5 giai đoạn: Triển khai thực tế và đo đạc theo [`docs/LO_TRINH_THUC_HIEN.md`](../LO_TRINH_THUC_HIEN.md).

---

## 1. Sơ lược mục tiêu của tài liệu

Học xong tài liệu này, bạn cần làm được những việc sau:

1. **Tổ chức mã nguồn firmware tách lớp:** tách riêng phần thuật toán C thuần (biên dịch chạy được trên cả PC lẫn MCU) khỏi phần giao tiếp phần cứng (I2C/SPI, Timer, UART).
2. **Viết driver đọc dữ liệu thô (LSB) từ cảm biến IMU 9 trục** qua I2C/SPI (không bật DMP), ghép đúng byte `int16_t`, quy đổi sang đơn vị SI và **kiểm chứng bằng tay đúng hệ trục FRD** (Khối 1).
3. **Tự cài đặt các phép toán ma trận nhỏ ($3\times 3$, $6\times 6$) bằng C dùng `float` 32-bit**, không cấp phát động, có đầy đủ bảo vệ chống lỗi số học (`NaN`, chia cho $0$, mất đối xứng $\mathbf{P}$).
4. **Thực hiện kiểm chứng chéo Python $\leftrightarrow$ C trên PC** trước khi nạp mạch, bảo đảm mã C khớp với mô phỏng Python trong phạm vi sai số làm tròn `float`.
5. **Thiết lập vòng lặp định thời cứng $100\text{ Hz}$**, đo thời gian thực thi $T_{\text{exec}} < 5\text{ ms}$, tính đúng băng thông UART để ghi log không làm chậm vòng lọc và gỡ lỗi được trên bàn xoay phi từ tính.

---

## 2. Kiến thức cần nắm trước khi vào nội dung chính

### 2.1. Từ Giai đoạn 1–4 (bắt buộc)

| Kiến thức | Vì sao cần ở Giai đoạn 5 | Xem lại |
| :--- | :--- | :--- |
| Đổi LSB sang SI và ma trận đồng bộ trục FRD $\mathbf{P}$ | Cài đặt Khối 1 trên vi điều khiển | Giai đoạn 1, Đơn vị 1.2 và 1.9 |
| Tham số hiệu chuẩn tĩnh $\mathbf{b}$, $\mathbf{A}^{-1}$ và Khối 2 | Xuất tệp header C và chạy $\mathbf{m}_{\text{cal}} = \mathbf{A}^{-1}(\mathbf{m}_{\text{raw}} - \mathbf{b})$ | Giai đoạn 2, Đơn vị 2.8–2.9 |
| Toàn bộ luồng 7 bước của Khối 1 $\to$ Khối 4 ở $100\text{ Hz}$ | Chuyển thẳng từng phương trình sang hàm C tương ứng | Giai đoạn 3 & Giai đoạn 4, Đơn vị 4.7 |

### 2.2. Kiến thức lập trình C và vi điều khiển bổ sung

| Kiến thức | Mức độ cần biết | Tự kiểm tra nhanh |
| :--- | :--- | :--- |
| **Kiểu số nguyên cố định kích thước** (`<stdint.h>`) | `uint8_t`, `int16_t`, `uint32_t` và biểu diễn số âm bù 2 | Giá trị `int16_t` nằm trong khoảng nào? |
| **Phép toán bit** (`<<`, `\|`, `&`) | Ghép 2 byte cao/thấp từ thanh ghi cảm biến thành 1 số 16-bit | Ghép `hi = 0xFF`, `lo = 0x9C` thành `int16_t` ra bao nhiêu? |
| **Số thực `float` vs `double`** | `float` là 32-bit (~7 chữ số có nghĩa); hằng số không có hậu tố `f` trong C là `double` | Trong C, `0.5` thuộc kiểu gì? `0.5f` thuộc kiểu gì? |
| **Ngắt phần cứng (ISR) & từ khóa `volatile`** | Biến chia sẻ giữa ISR và `main()` phải khai báo `volatile` để trình biên dịch không tối ưu hóa mất | Nếu quên `volatile` ở cờ ngắt Timer, lỗi gì có thể xảy ra khi bật tối ưu `-O2`? |
| **Giao tiếp I2C / SPI / UART cơ bản** | Khái niệm địa chỉ thiết bị/thanh ghi, tốc độ baud 8N1 (10 bit/byte) | Một khung UART 8N1 gồm những bit nào? |

<details>
<summary>Đáp án tự kiểm tra</summary>

- Từ $-32768$ đến $+32767$.
- `0xFF9C` trong bù 2 là $-100$ (vì $65536 - 65436 = 100$).
- `0.5` là `double` (64-bit); `0.5f` là `float` (32-bit).
- Trình biên dịch thấy biến không đổi bên trong vòng `while (!tick_flag)` nên đọc thanh ghi đúng 1 lần rồi lặp vô hạn dù ISR đã gán `tick_flag = 1`.
- 1 bit Start + 8 bit dữ liệu + 1 bit Stop = **10 bit** cho mỗi byte truyền đi.

</details>

---

## 3. Vai trò của Giai đoạn 5 trong toàn bộ dự án

Giai đoạn 5 là **chặng cuối biến thuật toán trên giấy/Python thành hệ thống nhúng chạy thời gian thực thật sự** trong thư mục `firmware/` — điều kiện để tiến hành đo đạc 4 kịch bản trên bàn xoay phi từ tính và hoàn thành chỉ tiêu $f_s = 100\text{ Hz}$, $T_{\text{exec}} < 5\text{ ms}$.

```mermaid
flowchart TB
    subgraph CORE["Lớp lõi thuật toán C thuần (chạy được trên cả PC và MCU)"]
        M["mat_math.c / .h: ma trận 3x3, 6x6, Quaternion"]
        C["mag_cal_params.h: b và A^-1 xuất từ Python"]
        E["eskf.c / .h: Khối 2 + Khối 3 + Khối 4"]
        M --> E
        C --> E
    end
    subgraph PC["Kiểm chứng trên PC (gcc)"]
        CSV["File log / dữ liệu giả lập"]
        CMP["So sánh C vs Python (< 0.01 độ)"]
        CSV --> E --> CMP
    end
    subgraph MCU["Lớp phần cứng MCU (HAL)"]
        DRV["imu_driver.c: I2C/SPI đọc LSB + Khối 1 FRD"]
        TIM["timer_100hz.c: ngắt 10 ms + đo T_exec"]
        UART["uart_logger.c: gửi CSV qua DMA"]
        TIM --> DRV --> E --> UART
    end
```

| Thành phần dự án | Dùng kiến thức nào của Giai đoạn 5 |
| :--- | :--- |
| **Giai đoạn 3 của Lộ trình thực hiện** | Viết driver đọc dữ liệu thô, kiểm chứng dấu trục FRD, ghi log thu đám mây hiệu chuẩn thật (Đơn vị 5.2–5.3) |
| **Giai đoạn 4 của Lộ trình thực hiện** | Tự viết thư viện ma trận C, chuyển Khối 2–4, kiểm chứng chéo Python $\leftrightarrow$ C, định thời cứng $100\text{ Hz}$ và đo $T_{\text{exec}}$ (Đơn vị 5.4–5.8) |
| **Giai đoạn 5 của Lộ trình thực hiện** | Ghi log UART ổn định cho 4 kịch bản trên bàn xoay phi từ tính và gỡ lỗi nhanh tại phòng thí nghiệm (Đơn vị 5.8–5.9) |
| **Ràng buộc `docs/PROJECT_SPEC.md`** | Tuyệt đối không bật DMP tích hợp và không dùng thư viện lọc đóng gói sẵn (Madgwick/Mahony); mọi hàm C đều gắn chú thích phương trình và đơn vị |

---

## 4. Nội dung chính

Phần này gồm **9 đơn vị kiến thức**:

| Đơn vị | Tên | Câu hỏi trả lời |
| :---: | :--- | :--- |
| 5.1 | Kiến trúc firmware tách lớp và lựa chọn phần cứng | Nên chọn MCU, IMU nào và tổ chức thư mục `firmware/` ra sao? |
| 5.2 | Giao tiếp I2C/SPI và đọc dữ liệu thô (LSB) từ IMU 9 trục | Cấu hình thanh ghi, đọc liền khối và ghép `int16_t` thế nào? |
| 5.3 | Quy đổi sang SI và quy trình kiểm chứng trục FRD (Khối 1) | Làm sao chắc chắn 100% không bị ngược dấu trục cảm biến? |
| 5.4 | Số thực `float` 32-bit, FPU và 5 lớp bảo vệ số học | Vì sao quên chữ `f` lại làm chậm MCU tới 20 lần? Tránh `NaN` ra sao? |
| 5.5 | Tự cài đặt thư viện ma trận nhỏ ($3\times 3$, $6\times 6$) bằng C | Viết nhân ma trận và nghịch đảo $3\times 3$ tường minh không dùng `malloc` thế nào? |
| 5.6 | Chuyển Khối 2–4 sang C và kiểm chứng chéo Python $\leftrightarrow$ C | Làm sao phát hiện sai sót chuyển code ngay trên PC trước khi nạp mạch? |
| 5.7 | Định thời cứng $100\text{ Hz}$ và đo thời gian thực thi $T_{\text{exec}}$ | Tổ chức ngắt Timer $10\text{ ms}$ sao cho đúng chuẩn thời gian thực? |
| 5.8 | Truyền log UART và tính toán băng thông | Chọn tốc độ baud và định dạng gói thế nào để UART không làm nghẽn vòng lọc? |
| 5.9 | Ghép bàn xoay phi từ tính và chẩn đoán nhanh lỗi thực nghiệm | 6 sự cố thực tế hay gặp nhất trên phần cứng và cách xử lý? |

---

### Đơn vị 5.1: Kiến trúc firmware tách lớp và lựa chọn phần cứng

**Ý chính:** Đừng viết toàn bộ code I2C, bộ lọc ESKF và UART dồn chung vào một tệp `main.c`. Hãy tách firmware thành **2 lớp độc lập**:

```text
firmware/
├── core/                      # C chuẩn (C99), KHÔNG #include thư viện MCU
│   ├── mat_math.h / .c        # Phép toán vector, ma trận 3x3, 6x6, Quaternion
│   ├── mag_cal_params.h       # Hằng số b, A^-1, B0, delta0 (xuất từ Python)
│   └── eskf.h / .c            # Khối 2 + Khối 3 + Khối 4 (Decoupled ESKF)
├── hal/                       # Phụ thuộc dòng MCU cụ thể (STM32 / ESP32)
│   ├── imu_driver.h / .c      # Đọc thanh ghi I2C/SPI + Khối 1 (đổi SI, FRD)
│   └── uart_logger.h / .c     # Đóng gói CSV và truyền UART không chặn
├── host_test/                 # Biên dịch core/ ngay trên PC bằng gcc để đối chiếu Python
│   └── test_eskf_host.c
└── main.c                     # Khởi tạo, vòng lặp 100 Hz, đo T_exec
```

**Lợi ích lớn nhất của kiến trúc này:** Bạn có thể kiểm tra và sửa $99\%$ lỗi thuật toán C ngay trên PC (nơi có trình gỡ lỗi và so sánh trực tiếp với Python), chỉ dùng mạch thật để kiểm tra phần đọc cảm biến và định thời.

**Tiêu chí chọn linh kiện phù hợp đề tài:**

| Linh kiện | Yêu cầu bắt buộc | Gợi ý phổ thông |
| :--- | :--- | :--- |
| **Vi điều khiển (MCU)** | Có **FPU phần cứng** (tính `float` 1 chu kỳ), RAM $\ge 32\text{ KB}$, có Timer phần cứng và UART DMA | STM32F4 (như STM32F401/F411/F407) hoặc ESP32 |
| **IMU 9 trục** | Cho phép đọc dữ liệu thô cả Accel, Gyro, Mag ở tốc độ $\ge 100\text{ Hz}$ | ICM-20948, MPU-9250, hoặc cặp IMU 6 trục + từ kế rời (như LSM6DSO + LIS3MDL) |
| **Cơ khí** | Hoàn toàn **phi từ tính** quanh vùng cảm biến | Tấm mica/nhựa/nhôm, ốc nhựa hoặc đồng/inox không nhiễm từ, ống thủy |

> [!WARNING]
> **Tránh vi điều khiển 8-bit không có FPU** (như Arduino Uno / ATmega328P): bộ nhớ RAM chỉ $2\text{ KB}$ và mỗi phép `float` chạy phần mềm rất chậm, khó đáp ứng $100\text{ Hz}$ ổn định với ma trận $6\times 6$ dạng Joseph.

---

### Đơn vị 5.2: Giao tiếp I2C/SPI và đọc dữ liệu thô (LSB) từ IMU 9 trục

**Ý chính:** Theo ràng buộc của dự án, ta **tắt hoàn toàn DMP** (nếu chip có) và đọc trực tiếp thanh ghi dữ liệu thô 16-bit của từng cảm biến.

#### 1. Cấu hình cảm biến trước khi đọc
- **Tốc độ xuất mẫu (ODR):** Đặt gia tốc kế và con quay $\ge 100\text{ Hz}$ (ví dụ $200\text{ Hz}$ hoặc $100\text{ Hz}$ đồng bộ), từ kế ở chế độ đo liên tục $100\text{ Hz}$.
- **Bộ lọc thông thấp phần cứng (DLPF):** Bật DLPF khoảng $20\text{–}42\text{ Hz}$ (nhỏ hơn tần số Nyquist $f_s / 2 = 50\text{ Hz}$) để lọc rung cơ khí tần số cao và chống hiện tượng *aliasing*.
- **Thang đo (Full-Scale Range):** Trên bàn xoay chuẩn, cảm biến không quay quá nhanh hay chịu va đập lớn — không nên đặt thang đo quá rộng làm mất độ phân giải LSB. Mức hợp lý là gia tốc kế $\pm 4\,g$ (hoặc $\pm 2\,g$) và con quay $\pm 250$ hoặc $\pm 500\ ^\circ/\text{s}$.

#### 2. Đọc liền khối (Burst Read) và ghép số nguyên có dấu `int16_t`
Luôn đọc cả 6 byte của 3 trục (`X, Y, Z`) trong **một phiên giao tiếp I2C/SPI liên tục** (không tách thành 6 lệnh đọc từng byte). Đọc liền khối giúp thanh ghi chốt đồng bộ của cảm biến giữ 3 trục thuộc **cùng một thời điểm đo** và tránh trộn byte cao của mẫu mới với byte thấp của mẫu cũ.

```c
/* Ghép 2 byte Big-Endian (byte cao trước — thường gặp ở Accel/Gyro) */
static inline int16_t unpack_be16(uint8_t hi, uint8_t lo) {
    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

/* Ghép 2 byte Little-Endian (byte thấp trước — thường gặp ở từ kế tích hợp) */
static inline int16_t unpack_le16(uint8_t lo, uint8_t hi) {
    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}
```

> [!CAUTION]
> **Ba bẫy phần cứng cực hay gặp với IMU 9 trục (như MPU-9250, ICM-20948):**
> 1. **Ngược thứ tự byte (Endianness):** Trên cùng một module IMU, gia tốc kế/con quay thường trả **Big-Endian**, nhưng chip từ kế bên trong (dòng AK8963 / AK09916) lại trả **Little-Endian**! Ghép nhầm sẽ tạo tín hiệu rác nhảy loạn xạ.
> 2. **Quên đọc thanh ghi trạng thái cuối của từ kế (ST2):** Một số từ kế (như AK8963, AK09916) **khóa không cập nhật mẫu mới** cho đến khi MCU đọc thanh ghi `ST2` ở cuối khung burst read (tức phải đọc 7 hoặc 8 byte thay vì 6 byte), đồng thời kiểm tra bit tràn từ trường (*magnetic overflow*).
> 3. **Tốc độ bus I2C quá chậm:** Ở I2C chuẩn $100\text{ kHz}$, đọc 20 byte mất khoảng $2\text{ ms}$; nên cấu hình I2C **Fast Mode $400\text{ kHz}$** (hoặc dùng **SPI $\ge 1\text{ MHz}$**) để rút thời gian đọc cảm biến xuống dưới $0.5\text{ ms}$.

---

### Đơn vị 5.3: Quy đổi sang đơn vị SI và quy trình kiểm chứng trục FRD (Khối 1)

**Ý chính:** Ngay sau khi giải mã 9 số nguyên `int16_t`, **Khối 1** thực hiện tuần tự 3 việc:

1. **Đổi sang đơn vị SI** (dùng đúng hệ số độ nhạy trong datasheet ứng với thang đo đã cấu hình):
   - Gia tốc kế: $a_{\text{SI}} = \text{raw}_a \cdot \dfrac{9.80665\text{f}}{\text{LSB\_per\_g}}$ ($\text{m/s}^2$).
   - Con quay: $\omega_{\text{SI}} = \text{raw}_g \cdot \dfrac{\pi / 180\text{f}}{\text{LSB\_per\_dps}}$ ($\text{rad/s}$).
   - Từ kế: $m_{\text{SI}} = \text{raw}_m \cdot \text{uT\_per\_LSB}$ ($\mu\text{T}$). *(Một số từ kế như AK8963 có thêm thanh ghi hiệu chỉnh độ nhạy xuất xưởng `ASA` cần nhân vào ở bước này.)*
2. **Ánh xạ và đảo dấu trục về chuẩn FRD** bằng ma trận hoán đổi riêng cho từng cảm biến ($\mathbf{P}_a, \mathbf{P}_g, \mathbf{P}_m$ — xem Giai đoạn 1, Đơn vị 1.9).
3. **Trừ bias tĩnh khởi tạo của con quay $\mathbf{b}_{g,0}$** (lấy trung bình $200\text{–}500$ mẫu trong $2\text{–}5\text{ s}$ đầu khi đặt cảm biến hoàn toàn đứng yên trên bàn).

#### Bảng kiểm chứng thực nghiệm dấu trục FRD (BẮT BUỘC làm trước khi chạy bộ lọc)

In 9 số sau Khối 1 ra màn hình UART và thực hiện lần lượt **6 thao tác bằng tay** để xác nhận dấu:

| Thao tác vật lý với cảm biến (trục $X_B$ là mũi cảm biến) | Kết quả BẮT BUỘC quan sát được trong hệ FRD |
| :--- | :--- |
| 1. Đặt phẳng hoàn toàn trên mặt bàn | $\mathbf{a} \approx [0,\ 0,\ -9.81]\ \text{m/s}^2$ |
| 2. Ngóc mũi lên $+30^\circ$ (Pitch dương) | $a_x \approx +4.90\ \text{m/s}^2$ (**dương**), $a_z \approx -8.49\ \text{m/s}^2$ |
| 3. Nghiêng cánh phải xuống $+30^\circ$ (Roll dương) | $a_y \approx -4.90\ \text{m/s}^2$ (**âm**), $a_z \approx -8.49\ \text{m/s}^2$ |
| 4. Lần lượt nghiêng phải, ngóc mũi, xoay sang phải (kim đồng hồ nhìn từ trên) | Lần lượt $\omega_x > 0$, $\omega_y > 0$, $\omega_z > 0$ |
| 5. Đặt phẳng, hướng mũi $X_B$ về **Bắc từ trường** (tại Bắc bán cầu) | $m_x > 0$ (cực đại), $m_y \approx 0$, $m_z > 0$ (chúi xuống) |
| 6. Xoay cảm biến từ Bắc sang **Đông** (quay phải $90^\circ$) | $m_x \approx 0$, **$m_y < 0$** (âm cực đại), $m_z > 0$ |

> [!IMPORTANT]
> Chỉ cần **1 trục bị ngược dấu** (rất hay gặp ở trục $Z$ của từ kế tích hợp trên MPU-9250/ICM-20948!), góc Yaw và chỉ số góc nghiêng từ $e_\delta$ sẽ sai hoàn toàn. Đừng bao giờ chuyển sang bước chạy bộ lọc nếu chưa qua hết 6 mục trong bảng này!

---

### Đơn vị 5.4: Số thực `float` 32-bit trên MCU có FPU và 5 lớp bảo vệ số học

**Ý chính:** Trên Python (PC), mặc định mọi số là `float64` (`double`). Trên vi điều khiển ARM Cortex-M4F (như STM32F4) hoặc ESP32, **FPU phần cứng chỉ hỗ trợ `float` 32-bit**.

#### Quy tắc bắt buộc khi viết phép toán `float` trong C:
1. **Luôn thêm hậu tố `f` cho hằng số thực:** viết `0.5f`, `1.0f`, `9.80665f` thay vì `0.5`, `1.0`. Nếu viết `0.5 * x`, chuẩn C tự nâng `x` lên `double`, tính bằng phần mềm chậm gấp 10–30 lần rồi ép ngược lại `float`!
2. **Luôn dùng phiên bản `f` của hàm `<math.h>`:** `sinf`, `cosf`, `sqrtf`, `atan2f`, `asinf`, `expf`, `fabsf`, `fmaxf`, `fminf` (không dùng `sin`, `sqrt`, `atan2`).
3. **Bật cờ FPU phần cứng trong trình biên dịch** (ví dụ trên GCC cho STM32F4: `-mfloat-abi=hard -mfpu=fpv4-sp-d16 -Wdouble-promotion` — cờ `-Wdouble-promotion` sẽ tự động cảnh báo mọi chỗ bạn lỡ dùng nhầm `double`!).

#### 5 lớp bảo vệ số học bắt buộc trong firmware:

| Rủi ro số học trên MCU | Nguyên nhân | Cách phòng ngừa bắt buộc |
| :--- | :--- | :--- |
| 1. `asinf(x)` trả về `NaN` | Sai số làm tròn khiến đối số bằng `1.0000002f` hoặc `-1.0000001f` | Luôn kẹp `x = clampf(x, -1.0f, 1.0f)` trước mọi lệnh `asinf` |
| 2. Chia cho $0$ khi chuẩn hóa | Vector $\mathbf{m}_{\text{cal}}$, $\mathbf{q}$ hoặc góc quay $\|\delta\boldsymbol{\theta}\|$ quá nhỏ | Kiểm tra `norm > 1e-6f`; với góc nhỏ dùng xấp xỉ $\delta\mathbf{q} \approx [1, \frac{1}{2}\delta\boldsymbol{\theta}]^T$ |
| 3. `expf(s)` tràn ra `INF` | Chỉ số $d_M^2$ nhảy rất cao khi đặt sát nam châm mạnh | Kẹp `s` (ví dụ `s = fminf(s, 20.0f)`) và đặt trần `alpha_cap` (Đơn vị 4.4) |
| 4. Ma trận $\mathbf{P}$ mất đối xứng / âm phương sai | Tích lũy làm tròn `float` 7 chữ số qua hàng chục nghìn chu kỳ | Dùng **dạng Joseph** và ép đối xứng tường minh `P[i][j] = P[j][i] = 0.5f*(P[i][j] + P[j][i])` sau mỗi bước cập nhật |
| 5. Một mẫu lỗi lan `NaN` làm chết bộ lọc vĩnh viễn | Lỗi bus I2C hoặc nhiễu điện đột biến | Kiểm tra `isfinite(q[0])` sau cập nhật; nếu sai thì hủy bước cập nhật đó (hoặc khởi tạo lại $\mathbf{q}, \mathbf{P}$) và tăng bộ đếm lỗi |

---

### Đơn vị 5.5: Tự cài đặt thư viện ma trận nhỏ ($3\times 3$, $6\times 6$) bằng C thuần

**Ý chính:** Đề tài chỉ cần các ma trận kích thước cố định rất nhỏ ($3\times 3$, $3\times 6$, $6\times 3$, $6\times 6$) nên **tuyệt đối không dùng cấp phát động (`malloc`/`free`)** để tránh phân mảnh bộ nhớ và rò rỉ RAM trên hệ thống nhúng.

#### 1. Cấu trúc dữ liệu trạng thái `eskf_t` (tổng bộ nhớ rất nhỏ!)

```c
/* Toàn bộ trạng thái bộ lọc ESKF tách nhánh — chiếm khoảng ~300 byte RAM */
typedef struct {
    float q[4];         /* Quaternion đơn vị [qw, qx, qy, qz], FRD -> NED */
    float bg[3];        /* Bias con quay ước lượng [bx, by, bz] (rad/s) */
    float P[6][6];      /* Ma trận hiệp phương sai sai số (rad^2, (rad/s)^2) */
    float alpha;        /* Hệ số thích nghi R_eff hiện tại (>= 1.0f) */
    /* Chẩn đoán Khối 3 xuất ra UART */
    float e_B;          /* Độ lệch biên độ từ trường (uT) */
    float e_delta;      /* Độ lệch góc nghiêng từ (rad) */
    float d_M2;         /* Khoảng cách Mahalanobis bình phương */
} eskf_state_t;
```

#### 2. Nghịch đảo ma trận $3\times 3$ tường minh (dùng công thức phần bù đại số)

Trong toàn bộ luồng 7 bước ở Đơn vị 4.7, ta **chỉ cần nghịch đảo ma trận $3\times 3$** đúng 2 chỗ: ma trận $\mathbf{S}_a$ (nhánh gia tốc kế) và ma trận $\mathbf{S}_m$ (tính $d_M^2$ trong Khối 3). Nhánh từ kế tách nhánh dùng phép đo vô hướng $r_\psi$ nên chỉ cần chia cho một số thực `1.0f / S_psi`!

```c
/* Nghịch đảo ma trận 3x3 tường minh: A_inv = adj(A) / det(A). Trả về 1 nếu thành công, 0 nếu suy biến. */
int mat3_inv(const float A[3][3], float A_inv[3][3]) {
    float c00 =  (A[1][1] * A[2][2] - A[1][2] * A[2][1]);
    float c01 = -(A[1][0] * A[2][2] - A[1][2] * A[2][0]);
    float c02 =  (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    float c10 = -(A[0][1] * A[2][2] - A[0][2] * A[2][1]);
    float c11 =  (A[0][0] * A[2][2] - A[0][2] * A[2][0]);
    float c12 = -(A[0][0] * A[2][1] - A[0][1] * A[2][0]);
    float c20 =  (A[0][1] * A[1][2] - A[0][2] * A[1][1]);
    float c21 = -(A[0][0] * A[1][2] - A[0][2] * A[1][0]);
    float c22 =  (A[0][0] * A[1][1] - A[0][1] * A[1][0]);

    float det = A[0][0] * c00 + A[0][1] * c01 + A[0][2] * c02;
    if (fabsf(det) < 1e-12f) {
        return 0;
    }
    float inv_det = 1.0f / det;
    A_inv[0][0] = c00 * inv_det; A_inv[0][1] = c10 * inv_det; A_inv[0][2] = c20 * inv_det;
    A_inv[1][0] = c01 * inv_det; A_inv[1][1] = c11 * inv_det; A_inv[1][2] = c21 * inv_det;
    A_inv[2][0] = c02 * inv_det; A_inv[2][1] = c12 * inv_det; A_inv[2][2] = c22 * inv_det;
    return 1;
}
```

#### 3. Các phép toán ma trận còn lại cần viết trong `mat_math.c`
Chỉ cần đúng **6 hàm nhỏ** (~120 dòng C tổng cộng, có chú thích rõ phương trình):
- `mat_mul(A, B, C, m, k, n)`: nhân tổng quát $\mathbf{C}_{m\times n} = \mathbf{A}_{m\times k}\mathbf{B}_{k\times n}$ (lưu ý: `C` không được trùng vùng nhớ với `A` hay `B`).
- `mat_mul_transB(A, B, C, m, k, n)`: tính $\mathbf{C} = \mathbf{A}\mathbf{B}^T$ trực tiếp mà không cần tạo mảng chuyển vị trung gian (rất tiện cho $\mathbf{F}\mathbf{P}\mathbf{F}^T$, $\mathbf{H}\mathbf{P}\mathbf{H}^T$ và dạng Joseph!).
- `mat3_inv(A, A_inv)`: nghịch đảo $3\times 3$ như trên.
- `mat6_symmetrize(P)`: ép $\mathbf{P} \leftarrow \frac{1}{2}(\mathbf{P} + \mathbf{P}^T)$.
- `quat_mul(p, q, out)` và `quat_normalize(q)`: phép nhân Hamilton và chuẩn hóa $q_w \ge 0$.
- `quat_to_rotmat(q, R)` và `quat_to_euler_zyx(q, euler_rad)`: đổi sang $\mathbf{R}_B^N$ và góc Euler.

---

### Đơn vị 5.6: Chuyển Khối 2–4 sang C và kiểm chứng chéo Python $\leftrightarrow$ C trên PC

**Ý chính:** Trước khi nạp firmware lên vi điều khiển, bạn **phải chứng minh bản C tính ra kết quả khớp với bản Python** trên cùng một bộ dữ liệu.

#### 1. Xuất tham số hiệu chuẩn tĩnh từ Python sang C
Sau khi chạy Giai đoạn 1 (Ellipsoid Fitting) trên dữ liệu thu thật, viết một hàm nhỏ trong Python tự sinh tệp `firmware/core/mag_cal_params.h` (không gõ tay từng con số để tránh nhầm dấu âm hoặc đảo hàng/cột!):

```c
/* Sinh tự động từ python_sim — KHÔNG sửa tay */
#define MAG_REF_FIELD_UT   45.000000f   /* Cường độ từ trường địa phương B0 (uT) */
#define MAG_REF_DIP_RAD     0.488692f   /* Góc nghiêng từ delta_0 (rad) */

static const float MAG_HARD_IRON_B_UT[3] = { 18.519700f, -12.295000f, 9.713400f };
static const float MAG_SOFT_IRON_A_INV[3][3] = {
    {  0.851600f, -0.060300f,  0.033900f },
    { -0.060300f,  1.156100f, -0.055400f },
    {  0.033900f, -0.055400f,  0.921200f }
};
```

#### 2. Quy trình kiểm chứng chéo trên PC (Host-in-the-Loop)
1. Từ Python, xuất chuỗi đầu vào 4000 mẫu của kịch bản `transient_disturbance` (gồm `gyro_x..z, accel_x..z, mag_raw_x..z`) và đầu ra tham chiếu `roll_py, pitch_py, yaw_py, alpha_py` ra tệp CSV.
2. Biên dịch trực tiếp `firmware/core/*.c` cùng `host_test/test_eskf_host.c` trên PC bằng `gcc -Wall -Wextra -Werror -O2 ... -lm`.
3. Chạy tệp thực thi đọc CSV đầu vào, xuất `roll_c, pitch_c, yaw_c, alpha_c`.
4. So sánh sai khác cực đại trên toàn chuỗi 4000 mẫu:
   - Nếu $|\text{góc}_C - \text{góc}_{\text{Python}}| < 0.01^\circ$ $\to$ **Chuyển đổi chính xác** (chênh lệch nhỏ chỉ do `float` 32-bit so với `float64`).
   - Nếu lệch lớn hơn $\to$ dò từng khối riêng biệt (in $\mathbf{m}_{\text{cal}}$, rồi $\mathbf{q}$ sau Predict, rồi sau Accel, rồi $e_B, e_\delta, d_M^2, \alpha$, rồi sau Mag) tại mẫu đầu tiên có sai khác — tìm ra bug trong vài phút!

#### 3. Ước lượng chi phí tính toán
Mỗi chu kỳ $100\text{ Hz}$ của Decoupled ESKF (gồm Predict $6\times 6$, Joseph Accel $6\times 6$, Khối 3 $3\times 3$, Joseph Mag vô hướng $6\times 1$) tiêu tốn tổng cộng khoảng **2,500–4,000 phép nhân–cộng dấu phẩy động (FLOPs)**. Trên vi điều khiển có FPU chạy ở $84\text{–}168\text{ MHz}$ (STM32F4) hoặc $240\text{ MHz}$ (ESP32), thời gian tính toán thuần túy chỉ vào khoảng **$0.1\text{–}0.5\text{ ms}$**, nhỏ hơn rất nhiều so với ngân sách $T_{\text{exec}} < 5\text{ ms}$ và chu kỳ $10\text{ ms}$.

---

### Đơn vị 5.7: Định thời cứng $100\text{ Hz}$ và đo thời gian thực thi $T_{\text{exec}}$

**Ý chính:** Bộ lọc ESKF giả định bước thời gian $\Delta t = 0.01\text{ s}$ **không đổi**. Nếu dùng `delay(10)` trong `while(1)`, chu kỳ thật sẽ thành $10\text{ ms} + T_{\text{exec}}$ (ví dụ $12\text{ ms}$ thay vì $10\text{ ms}$), làm sai tích phân con quay tới $20\%$!

#### Kiến trúc vòng lặp định thời chuẩn (Timer Flag Pattern)

```c
static volatile uint8_t  g_tick_100hz = 0;   /* Cờ dựng bởi ngắt Timer mỗi 10 ms */
static volatile uint32_t g_overrun_cnt = 0;  /* Đếm số lần chu kỳ trước chưa chạy xong */

/* Trình phục vụ ngắt Timer (ISR) — NGẮN GỌN TUYỆT ĐỐI, chỉ dựng cờ */
void TIM_100Hz_IRQHandler(void) {
    if (g_tick_100hz) {
        g_overrun_cnt++;                     /* Cảnh báo tràn thời gian thực! */
    }
    g_tick_100hz = 1;
}

/* Trong vòng lặp chính main() */
while (1) {
    if (!g_tick_100hz) {
        continue;
    }
    g_tick_100hz = 0;

    uint32_t t_start_us = timer_now_us();    /* Bắt đầu đo T_exec */
    imu_read_si_frd(&gyro, &accel, &mag);    /* Khối 1 */
    eskf_step(&filter, gyro, accel, mag);    /* Khối 2 + 3 + 4 */
    uint32_t t_exec_us = timer_now_us() - t_start_us;

    uart_send_telemetry_dma(t_ms, &filter, t_exec_us, g_overrun_cnt);
}
```

> [!CAUTION]
> **Không bao giờ đặt hàm đọc I2C, tính ESKF hay `printf` UART vào bên trong ngắt Timer ISR!** I2C và UART có thể chờ cờ phần cứng hoặc dùng ngắt con; đặt chúng trong ISR sẽ làm treo hệ thống hoặc khóa các ngắt khác.

#### Cách đo chính xác $T_{\text{exec}}$ tới micro giây (để đưa vào bảng kết quả báo cáo)
- **Trên STM32 (Cortex-M4):** Bật thanh ghi đếm chu kỳ CPU phần cứng **DWT `CYCCNT`**:
  $$T_{\text{exec}}\ (\mu\text{s}) = \frac{\Delta\text{CYCCNT}}{f_{\text{CPU, MHz}}}$$
  (chính xác tới hàng chục nano giây, không tốn thêm Timer).
- **Trên ESP32:** Dùng `int64_t t0 = esp_timer_get_time();` (độ phân giải $1\ \mu\text{s}$).
- **Tiêu chí đạt:** Ghi lại giá trị trung bình và **giá trị cực đại** của $T_{\text{exec}}$ suốt 4000 chu kỳ: phải thỏa $\max(T_{\text{exec}}) < 5\text{ ms}$ và `g_overrun_cnt == 0`.

---

### Đơn vị 5.8: Truyền log thời gian thực qua UART và tính toán băng thông

**Ý chính:** Một lỗi rất phổ biến khiến vòng lặp $100\text{ Hz}$ bị trễ không phải do bộ lọc ESKF chậm, mà do **hàm gửi UART kiểu chờ (blocking)** chiếm mất gần hết $10\text{ ms}$!

#### 1. Định dạng gói dữ liệu CSV đề xuất (1 dòng = 1 mẫu ở $100\text{ Hz}$)

```text
t_ms,roll_deg,pitch_deg,yaw_deg,eB_uT,ed_deg,dM2,alpha,t_exec_us
15000,0.04,-0.02,90.12,3.12,20.19,548.2,10000.0,420
```

Gói CSV gồm đủ mọi chỉ số cần cho bảng đánh giá ở Mục 6.3 của `docs/DE_CUONG_CHI_TIET.md`, dễ mở bằng Excel hoặc đọc trực tiếp bằng Python (`pandas`/`numpy`) để vẽ đồ thị.

#### 2. Tính toán băng thông UART (khung 8N1 = 10 bit/byte)

Giả sử mỗi dòng CSV dài tối đa $95\text{ byte}$ ở tần số $100\text{ Hz}$:

$$\text{Tốc độ bit cần thiết} = 95\ \text{byte} \times 100\ \text{Hz} \times 10\ \text{bit/byte} = 95{,}000\ \text{bit/s}$$

| Tốc độ Baud | Băng thông tối đa | Mức chiếm dụng (95 B @ 100 Hz) | Thời gian truyền 1 dòng (nếu blocking) | Khuyến nghị |
| :---: | :---: | :---: | :---: | :--- |
| `115200` | $115{,}200\ \text{bps}$ | **$82.5\%$** | **$8.25\text{ ms}$** (gần hết chu kỳ $10\text{ ms}$!) | **Không nên** nếu gửi blocking |
| **`230400`** | $230{,}400\ \text{bps}$ | **$41.2\%$** | $4.12\text{ ms}$ | Tốt (nên bật DMA) |
| **`460800`** | $460{,}800\ \text{bps}$ | **$20.6\%$** | $2.06\text{ ms}$ | **Rất dư dả**, an toàn cho log dài |

#### 3. Hai lưu ý thực chiến với UART trên MCU
- **Dùng UART TX DMA (truyền nền không chặn):** MCU chỉ mất vài micro giây để ghi chuỗi vào bộ đệm và kích hoạt DMA; phần cứng DMA tự đẩy từng byte ra chân TX trong khi CPU rảnh để chờ chu kỳ $10\text{ ms}$ tiếp theo.
- **Bẫy `snprintf("%f")` trên STM32 (newlib-nano):** Mặc định bộ thư viện thu gọn trên STM32CubeIDE **tắt in số thực `%f`** (in ra chuỗi rỗng!) và nếu bật lên (`-u _printf_float`) thì `snprintf` tốn khá nhiều thời gian CPU và Flash. Giải pháp gọn nhẹ nhất: nhân số thực với $100$ rồi in kiểu số nguyên (`int32_t`), ví dụ `90.12` in thành `9012` hoặc tự tách phần nguyên/thập phân `val / 100`, `abs(val % 100)`.

---

### Đơn vị 5.9: Ghép bàn xoay phi từ tính và chẩn đoán nhanh lỗi thực nghiệm

#### 1. Danh sách kiểm tra trước mỗi buổi đo trên bàn xoay (4 kịch bản)
1. **Cân bằng mặt bàn xoay** bằng ống thủy để góc Roll/Pitch tham chiếu thực tế xấp xỉ $0^\circ$.
2. **Dò nhiễu nền xung quanh bàn xoay** bằng chính từ kế đã hiệu chuẩn: quay 1 vòng không có nam châm thử, xác nhận $e_B < \gamma_B$, $e_\delta < \gamma_\delta$ và $\alpha_k = 1.0$ liên tục.
3. **Căn chỉnh vạch $0^\circ$:** Đặt trục $X_B$ trùng vạch $0^\circ$, ghi lại giá trị góc Yaw ban đầu $\psi_0$ (độ lệch giữa vạch $0^\circ$ của bàn xoay và hướng Bắc từ trường — khi tính sai số so với vạch chia độ, trừ đi góc lệch cố định $\psi_0$ này bằng `wrap_angle_rad`).
4. **Kiểm tra sức khỏe log UART:** Xác nhận bước thời gian `t_ms` tăng đều đúng `10 ms` (không rớt dòng), `overrun_cnt == 0` và `t_exec_us < 5000`.
5. **Lưu log thô song song (khuyến nghị):** Trong 1 chế độ ghi đặc biệt, ghi thêm 9 kênh thô sau Khối 1 (`gyro, accel, mag_raw`) để về sau chạy **chính bộ lọc ESKF chuẩn (baseline)** trên **cùng dữ liệu thật** nhằm vẽ đồ thị so sánh công bằng trên báo cáo!

#### 2. Bảng chẩn đoán nhanh 6 sự cố thực tế hay gặp nhất

| Hiện tượng quan sát được | Nguyên nhân khả dĩ nhất | Cách kiểm tra & khắc phục |
| :--- | :--- | :--- |
| Góc xoay **ngược chiều** hoặc nhảy $180^\circ$ khi nghiêng nhẹ | Sai dấu hoặc hoán đổi trục trong ma trận $\mathbf{P}$ (Khối 1) | Làm lại đủ 6 bước bảng kiểm chứng FRD (Đơn vị 5.3) |
| Từ kế ra giá trị rác nhảy lớn hoặc đứng im không đổi | Ghép nhầm Big/Little-Endian hoặc quên đọc thanh ghi `ST2` | Kiểm tra datasheet từ kế và hàm `unpack_le16` (Đơn vị 5.2) |
| Góc Yaw sai dạng **hình sin** khi quay đủ $0^\circ\text{--}360^\circ$ sạch nhiễu | Hiệu chuẩn Ellipsoid chưa phủ đủ hướng hoặc lắp lại ốc/pin sau khi hiệu chuẩn | Vẽ lại đám mây điểm 3D và hiệu chuẩn lại (Giai đoạn 2, Đơn vị 2.9) |
| $\alpha_k > 1$ liên tục dù không đưa nam châm lại gần | Sai $B_0$ hoặc $\delta_0$ địa phương, hoặc còn lệch trục từ kế/gia tốc kế làm $e_\delta$ lớn | Kiểm tra giá trị $e_B, e_\delta, d_M^2$ riêng lẻ trong log CSV; tra lại $B_0, \delta_0$ theo WMM/IGRF |
| `overrun_cnt` tăng dần hoặc chu kỳ log là $12\text{–}15\text{ ms}$ | Gửi UART `printf` blocking ở `115200` baud hoặc dùng nhầm `double` không có FPU | Tăng baud lên `230400/460800`, bật DMA và thêm cờ `-Wdouble-promotion` |
| Đầu ra bỗng xuất hiện `nan` | Đối số `asinf` vượt $\pm 1.0$, chia cho $0$, hoặc `P` mất xác định dương | Kiểm tra đủ 5 lớp bảo vệ số học ở Đơn vị 5.4 và dạng Joseph |

---

## 5. Thực hành gắn với mã nguồn dự án

Tất cả các bài thực hành dưới đây chạy được ngay trên PC (dùng `python` và trình biên dịch `gcc` — chưa cần chờ mua phần cứng).

**Bài thực hành 1: Biên dịch và kiểm tra hàm ghép byte `int16_t` và nghịch đảo `mat3_inv` bằng `gcc`.**
Lưu hai hàm `unpack_be16`, `unpack_le16` (Đơn vị 5.2) và `mat3_inv` (Đơn vị 5.5) vào một tệp `test_mat3.c`, viết hàm `main()` kiểm tra:
- `unpack_be16(0xFF, 0x9C) == -100` và `unpack_le16(0x9C, 0xFF) == -100`.
- Nhân $\mathbf{S}\cdot\mathbf{S}^{-1}$ với một ma trận $3\times 3$ đối xứng xác định dương và xác nhận sai khác cực đại so với $\mathbf{I}_3$ nhỏ hơn $10^{-6}$.
Biên dịch bằng lệnh bắt lỗi nghiêm ngặt:

```bash
gcc -Wall -Wextra -Werror -Wdouble-promotion -O2 test_mat3.c -lm -o test_mat3 && ./test_mat3
```

**Bài thực hành 2: Viết hàm Python tự động sinh tệp `mag_cal_params.h`.**
Từ kết quả `res = fit_ellipsoid_constrained(...)` của [`python_sim/ellipsoid_calibration.py`](../../python_sim/ellipsoid_calibration.py), viết hàm `export_c_header(res, dip_deg, out_path)` xuất đúng định dạng ở Đơn vị 5.6 (có hậu tố `f` cho mọi hằng số thực và ghi rõ đơn vị).

**Bài thực hành 3: Kiểm chứng chéo Python $\leftrightarrow$ C cho Khối 2.**
Viết hàm `apply_static_mag_cal_c()` trong C, dùng `mag_cal_params.h` vừa sinh ở Bài 2, đọc 100 mẫu `m_raw` xuất từ `python_sim/data_generator.py` và so sánh `m_cal` tính bằng C (`float`) với Python (`float64`). Xác nhận sai khác cực đại $< 10^{-4}\ \mu\text{T}$.

**Bài thực hành 4: Kiểm tra ảnh hưởng của `float` 32-bit trong Python trước khi chuyển C.**
Chạy bộ lọc Decoupled ESKF của bạn (từ Bài thực hành 4, Giai đoạn 4) với toàn bộ biến ép về `np.float32` thay vì `np.float64` trên kịch bản `transient_disturbance` (4000 mẫu). So sánh RMSE và kiểm tra xem ma trận $\mathbf{P}$ có còn đối xứng xác định dương (mọi trị riêng $> 0$) ở cuối chuỗi hay không.

---

## 6. Câu hỏi tự kiểm tra

1. Tại sao kiến trúc firmware nên tách lõi thuật toán `core/` (C thuần) ra khỏi phần giao tiếp phần cứng `hal/`?
2. Tại sao phải dùng **đọc liền khối (burst read)** 6 byte thay vì đọc rời từng thanh ghi 1 byte khi lấy dữ liệu cảm biến?
3. Cảm biến đặt phẳng hoàn toàn trên mặt bàn, mũi $X_B$ hướng về hướng **Đông**. Nếu Khối 1 đồng bộ trục FRD đúng, dấu của $(a_z,\ m_y,\ m_z)$ phải là gì?
4. Trên STM32F4 có FPU, dòng code `float y = 0.5 * sin(x);` mắc **hai lỗi hiệu năng** nào? Sửa lại cho đúng.
5. Tại sao trong hệ thống nhúng thời gian thực $100\text{ Hz}$, ta không được chạy I2C và bộ lọc ESKF trực tiếp bên trong hàm ngắt Timer ISR?
6. Một gói log CSV dài $120\text{ byte}$ gửi ở tần số $100\text{ Hz}$ qua UART khung 8N1. Có chạy ổn định ở tốc độ `115200` baud được không? Tại sao?
7. Vì sao ở Đơn vị 5.9 khuyến nghị nên có chế độ ghi song song dữ liệu thô 9 kênh (`gyro, accel, mag_raw`) ngoài góc Euler đầu ra?
8. Khi kiểm chứng chéo Python $\leftrightarrow$ C trên cùng 1 tập dữ liệu, bản C cho kết quả lệch bản Python $0.0008^\circ$. Độ lệch này là lỗi thuật toán hay bình thường? Nếu lệch $5^\circ$ thì nên dò lỗi theo thứ tự nào?

<details>
<summary>Đáp án gợi ý</summary>

1. Để biên dịch và kiểm chứng chéo chính xác lõi thuật toán C ngay trên PC (bằng `gcc`) với dữ liệu giả lập của Python trước khi nạp xuống vi điều khiển, đồng thời dễ đổi dòng MCU (STM32 $\leftrightarrow$ ESP32) mà không phải viết lại thuật toán.
2. Để chốt cùng một thời điểm lấy mẫu cho cả 3 trục $X, Y, Z$ và tránh lỗi trộn byte cao của mẫu mới với byte thấp của mẫu cũ (data tearing), đồng thời giảm overhead địa chỉ I2C/SPI.
3. $a_z < 0$ ($\approx -9.81\ \text{m/s}^2$), $m_y < 0$ (Bắc từ trường ở bên trái thân máy, ngược chiều trục $+Y$ bên phải), $m_z > 0$ (ở Bắc bán cầu vector từ trường chúi xuống theo chiều $+Z$).
4. Hằng số `0.5` là `double` và hàm `sin()` là phiên bản `double` — cả hai ép CPU chạy tính toán 64-bit bằng phần mềm thay vì FPU 32-bit. Sửa đúng: `float y = 0.5f * sinf(x);`.
5. Vì đọc I2C và tính ESKF tốn thời gian dài (có thể chờ cờ phần cứng/ngắt khác), đặt trong ISR sẽ chặn các ngắt khác, gây mất xung Timer hoặc treo cứng hệ thống. ISR chỉ nên dựng cờ `volatile` và thoát ngay.
6. **Không ổn định.** Tốc độ bit cần là $120 \times 100 \times 10 = 120{,}000\ \text{bit/s} > 115{,}200\ \text{bit/s}$, chắc chắn bị tràn bộ đệm và rớt mẫu. Cần tăng baud lên ít nhất `230400` (hoặc `460800`) và rút gọn gói / bật DMA.
7. Vì từ cùng một tệp log thô thật trên bàn xoay, ta có thể chạy lại nhiều phiên bản bộ lọc (ESKF chuẩn đối chứng, bản tách nhánh, bản chỉnh tham số $\tau, \gamma$) trên **cùng dữ liệu đo vật lý** để so sánh công bằng tuyệt đối trong báo cáo.
8. Lệch $0.0008^\circ$ là **hoàn toàn bình thường** do sai số làm tròn giữa `float` 32-bit và `float64`. Nếu lệch $5^\circ$, phải dò theo đúng luồng xử lý tại mẫu đầu tiên bắt đầu lệch: Khối 2 ($\mathbf{m}_{\text{cal}}$) $\to$ Predict ($\mathbf{q}, \mathbf{P}$) $\to$ Nhánh Accel $\to$ Khối 3 ($e_B, e_\delta, d_M^2, \alpha$) $\to$ Nhánh Mag.

</details>

---

## 7. Tóm lược nội dung

**Những điều cốt lõi cần nhớ:**

1. **Tách lớp firmware (`core/` vs `hal/`):** Toàn bộ thuật toán Khối 2–4 viết bằng C99 thuần, không dùng `malloc`, không dính thư viện MCU để kiểm chứng được trực tiếp trên PC.
2. **Chọn MCU có FPU phần cứng** (STM32F4 / ESP32) và **tắt hoàn toàn DMP** trên IMU 9 trục; đọc dữ liệu thô bằng **burst read**, chú ý thứ tự byte Big/Little-Endian và thanh ghi `ST2` của từ kế.
3. **Kiểm chứng trục FRD bằng tay (6 thao tác)** ở Khối 1 là bước bắt buộc trước khi chạy bất kỳ bộ lọc nào.
4. **Quy tắc `float` 32-bit:** Luôn dùng hậu tố `f`, hàm `sinf/sqrtf/atan2f/expf`, bật `-Wdouble-promotion`, và cài đủ **5 lớp bảo vệ số học** (`clampf`, kiểm tra mẫu số, trần `alpha_cap`, dạng Joseph + ép đối xứng $\mathbf{P}$, kiểm tra `isfinite`).
5. **Thư viện ma trận tự cài đặt rất gọn:** Chỉ cần nghịch đảo $3\times 3$ tường minh (`mat3_inv` với bảo vệ $|\det| < 10^{-12}$), phép nhân ma trận tổng quát/chuyển vị và các phép Quaternion; toàn bộ trạng thái `eskf_state_t` chỉ chiếm khoảng $\sim 300\text{ byte}$ RAM.
6. **Xuất tự động `mag_cal_params.h`** từ Python và **kiểm chứng chéo Python $\leftrightarrow$ C** trên PC trước khi nạp mạch.
7. **Định thời cứng $100\text{ Hz}$:** Ngắt Timer $10\text{ ms}$ chỉ dựng cờ `volatile` và đếm `overrun_cnt`; vòng lặp chính chạy Khối 1–4 và đo $T_{\text{exec}}$ bằng DWT `CYCCNT` / `esp_timer_get_time()` bảo đảm $T_{\text{exec}} < 5\text{ ms}$.
8. **Tính băng thông UART trước khi chọn baud:** Với gói CSV $\sim 95\text{ byte}$ ở $100\text{ Hz}$ ($95{,}000\ \text{bps}$), dùng baud `230400` hoặc `460800` kèm truyền DMA không chặn để không bao giờ cản trở chu kỳ $10\text{ ms}$.

**Bảng checklist chuyển giao từ Python sang vi điều khiển:**

| Hạng mục | Tiêu chí đạt |
| :--- | :--- |
| Biên dịch `core/` với `-Wall -Wextra -Werror -Wdouble-promotion` | $0$ lỗi, $0$ cảnh báo |
| Kiểm chứng chéo Python (`float64`) $\leftrightarrow$ C (`float32`) trên PC | Sai khác Roll, Pitch, Yaw $< 0.01^\circ$ |
| Kiểm chứng 6 thao tác trục FRD trên cảm biến thật | Đúng dấu cả 9 kênh $\mathbf{a}, \boldsymbol{\omega}, \mathbf{m}$ |
| Định thời $100\text{ Hz}$ trên MCU | $\max(T_{\text{exec}}) < 5\text{ ms}$, `overrun_cnt == 0` |
| Truyền log UART liên tục $300\text{ s}$ | $0$ gói lỗi/rớt dòng, chu kỳ `t_ms` đều $10\text{ ms}$ |
| Đánh giá 4 kịch bản trên bàn xoay phi từ tính | Đối chiếu trực tiếp với bảng chỉ tiêu ở Mục 3.3 đề cương |

**Tài liệu tham khảo cho giai đoạn này:**

- Datasheet và Reference Manual của đúng dòng **IMU 9 trục** và **vi điều khiển** nhóm lựa chọn (nguồn chuẩn duy nhất cho địa chỉ thanh ghi, Endianness, độ nhạy LSB và cấu hình Timer/DWT/UART DMA).
- ARM, *Cortex-M4 Technical Reference Manual* — tài liệu về FPU đơn chính xác (`FPv4-SP`) và bộ đếm chu kỳ `DWT->CYCCNT`.
- Elecia White, *Making Embedded Systems: Design Patterns for Great Software* (O'Reilly) — nền tảng thực hành thiết kế firmware tách lớp, quản lý ngắt và lập lịch thời gian thực.

---

### Lời kết cho toàn bộ lộ trình 5 giai đoạn

Đến đây bạn đã đi trọn chuỗi kiến thức từ con số 0 đến một hệ thống nhúng hoàn chỉnh: **Vật lý cảm biến & Hình học 3D (GĐ 1)** $\to$ **Hiệu chuẩn tĩnh Ellipsoid (GĐ 2)** $\to$ **Bộ lọc Kalman & ESKF (GĐ 3)** $\to$ **Kháng nhiễu từ cục bộ & Tách nhánh (GĐ 4)** $\to$ **Triển khai thời gian thực $100\text{ Hz}$ trên vi điều khiển (GĐ 5)**. Bước tiếp theo là quay về [`docs/LO_TRINH_THUC_HIEN.md`](../LO_TRINH_THUC_HIEN.md) để bắt tay vào lập trình Giai đoạn 2 (`python_sim/`) và triển khai thực nghiệm trên bàn xoay phi từ tính!
