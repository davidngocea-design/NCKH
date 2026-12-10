# LỘ TRÌNH THỰC HIỆN DỰ ÁN NCKH (12 TUẦN)

Tài liệu này liệt kê **cụ thể những việc nhóm cần làm** từ lúc nộp đề cương đến lúc bảo vệ, bám theo kế hoạch 12 tuần trong `docs/DE_CUONG_CHI_TIET.md` (Mục 7.1).

- Song song với lộ trình này, các thành viên tự học theo `docs/LO_TRINH_HOC.md`. Mỗi giai đoạn dưới đây ghi rõ cần học xong phần nào trước khi bắt tay vào làm.
- Cột "Tuần" là tuần tương đối. Nhóm điền ngày thực tế sau khi giảng viên duyệt đề cương.

> [!IMPORTANT]
> **Nguyên tắc trung thực khoa học:** Mọi số liệu đưa vào báo cáo phải lấy từ mô phỏng hoặc đo đạc thật mà nhóm tự chạy và lưu log được. Mỗi thành viên phải hiểu và tự giải thích được phần code mình phụ trách (kể cả phần có AI hỗ trợ), vì hội đồng sẽ hỏi trực tiếp.

---

## 0. Hiện trạng dự án

| Hạng mục | Trạng thái | Vị trí |
| :--- | :---: | :--- |
| Đặc tả kỹ thuật (hệ trục, đơn vị, ràng buộc) | ✅ Xong | `docs/PROJECT_SPEC.md` |
| Đề cương chi tiết | ✅ Đã soạn, **chờ giảng viên duyệt** | `docs/DE_CUONG_CHI_TIET.md` |
| Lộ trình tự học | ✅ Xong | `docs/LO_TRINH_HOC.md` |
| Bộ sinh dữ liệu giả lập (4 kịch bản, 100 Hz) | ✅ Xong | `python_sim/data_generator.py` |
| Khối 2: Hiệu chuẩn Ellipsoid (mô phỏng) | ✅ Xong, 4/4 test đạt | `python_sim/ellipsoid_calibration.py` |
| EKF chuẩn để đối chứng (baseline) | ⬜ Chưa làm | — |
| Khối 3: Giám sát nhiễu từ + R_eff thích nghi | ⬜ Chưa làm | — |
| Khối 4: Decoupled ESKF | ⬜ Chưa làm | — |
| Phần cứng (MCU, IMU, bàn xoay) | ⬜ Chưa chốt linh kiện | — |
| Firmware C/C++ | ⬜ Chưa làm | `firmware/` |
| Thực nghiệm, báo cáo, slide | ⬜ Chưa làm | — |

---

## Giai đoạn 0: Khởi động và thủ tục (Tuần 1–2)

**Cần học trước:** `LO_TRINH_HOC.md`, Giai đoạn 1.

- [ ] Nộp `DE_CUONG_CHI_TIET.md` cho giảng viên hướng dẫn, ghi lại góp ý và cập nhật đề cương (đặc biệt là các ngưỡng chỉ tiêu ở Mục 3.3).
- [ ] Phân công vai trò trong nhóm (xem Mục "Phân công gợi ý" ở cuối tài liệu).
- [ ] Thống nhất cách làm việc với Git: mỗi người làm trên nhánh riêng, merge vào `main` khi test đã chạy đạt, commit message ghi rõ nội dung.
- [ ] Chốt và đặt mua linh kiện ngay từ tuần này, vì thời gian giao hàng dễ làm trễ Giai đoạn 3:
  - [ ] Vi điều khiển **có FPU** (ví dụ dòng STM32F4 hoặc ESP32) để chạy số thực `float` ở 100 Hz.
  - [ ] Cảm biến IMU 9 trục cho phép đọc dữ liệu thô của cả 3 cảm biến (ví dụ ICM-20948 hoặc MPU-9250). **Không dùng DMP.**
  - [ ] Bộ chuyển USB–UART, dây nối, nguồn.
  - [ ] Vật liệu làm bàn xoay phi từ tính (mica/nhựa/nhôm), thước đo độ 0°–360°, ốc vít bằng nhựa hoặc inox không nhiễm từ, ống thủy (bọt nước) để cân bằng mặt bàn.
  - [ ] Nguồn nhiễu từ dùng cho thí nghiệm (nam châm, khối sắt) để tái lập kịch bản 3 và 4.
- [ ] Mở sổ nhật ký dự án (file chung hoặc `docs/NHAT_KY.md`): mỗi tuần ghi việc đã làm, vướng mắc, quyết định kỹ thuật.

**Kết quả cần có:** Đề cương được duyệt, bảng phân công, đơn đặt linh kiện.

---

## Giai đoạn 1: Mô phỏng hiệu chuẩn tĩnh (Tuần 3–4)

**Cần học trước:** `LO_TRINH_HOC.md`, Giai đoạn 2.

Phần code chính đã có sẵn. Việc của nhóm là **hiểu, kiểm chứng và mở rộng đánh giá**:

- [ ] Mỗi thành viên tự chạy `python python_sim/run_calibration_demo.py` và `python -m pytest -v python_sim/tests/` trên máy mình.
- [ ] Đọc hiểu từng bước của `fit_ellipsoid_constrained()` và tự trình bày lại quy trình tính b, A⁻¹ trên giấy.
- [ ] Làm thêm các thí nghiệm độ nhạy (đưa vào báo cáo):
  - [ ] Số mẫu N thay đổi (100, 300, 1000, ...) ảnh hưởng thế nào đến sai số.
  - [ ] Mức nhiễu từ kế σ_m thay đổi.
  - [ ] **Dữ liệu chỉ phủ một phần mặt cầu** (người xoay cảm biến chưa đủ hướng), một tình huống rất hay gặp khi đo thật.
- [ ] Viết nháp phần báo cáo: "Mô hình sai số từ kế và phương pháp hiệu chuẩn Ellipsoid".

**Kết quả cần có:** Biểu đồ và bảng sai số hiệu chuẩn trên mô phỏng, nháp chương hiệu chuẩn.

---

## Giai đoạn 2: Mô phỏng bộ lọc kháng nhiễu từ (Tuần 5–6)

**Cần học trước:** `LO_TRINH_HOC.md`, Giai đoạn 3 và 4.

Đây là phần khối lượng lớn nhất và quan trọng nhất của đề tài.

- [ ] **Baseline:** Cài đặt EKF chuẩn (gộp chung gia tốc kế và từ kế, ma trận R cố định) để làm đối chứng.
- [ ] **Khối 4:** Cài đặt Decoupled ESKF (trạng thái q, b_g; nhánh Accel chỉ sửa Roll/Pitch, nhánh Mag chỉ sửa Yaw).
- [ ] **Khối 3:** Cài đặt 3 chỉ số e_B, e_δ, d_M², hệ số α_k và R_eff suy giảm mũ.
- [ ] Viết module tính chỉ số đánh giá: RMSE, sai số cực đại của Yaw, độ lệch Roll/Pitch, tốc độ biến thiên Yaw khi thoát nhiễu.
- [ ] Chạy đủ **4 kịch bản** trên cả 2 bộ lọc và lập bảng so sánh.
- [ ] **Thí nghiệm tách thành phần (ablation)** để chứng minh từng khối có đóng góp thật:
  - [ ] ESKF tách nhánh nhưng không có Khối 3.
  - [ ] Khối 3 chỉ dùng e_B, sau đó thêm e_δ, rồi thêm d_M².
  - [ ] Có và không có suy giảm mũ khi thoát nhiễu.
- [ ] Khảo sát các tham số chỉnh: ngưỡng γ, hằng số thời gian τ, α_max. Ghi lại bộ tham số được chọn và lý do chọn.
- [ ] Viết unit test cho từng khối, ví dụ: không có nhiễu thì Khối 3 không được kích hoạt; nhánh Mag không được làm thay đổi Roll/Pitch.

**Kết quả cần có:** Bảng RMSE mô phỏng của bộ lọc đề xuất so với EKF chuẩn trên 4 kịch bản, kèm đồ thị.

> [!TIP]
> Mốc kiểm tra với giảng viên: báo cáo kết quả mô phỏng xong Giai đoạn 2 **trước khi** chuyển sang phần cứng. Nếu mô phỏng chưa đạt chỉ tiêu thì sửa thuật toán ở Python, vì sửa ở Python rẻ hơn nhiều so với sửa trên firmware.

---

## Giai đoạn 3: Chuẩn bị phần cứng và thu dữ liệu thô (Tuần 7–8)

**Cần học trước:** `LO_TRINH_HOC.md`, Giai đoạn 5 (phần I2C/SPI, đổi đơn vị).

- [ ] Chế tạo bàn xoay: cân bằng mặt bàn bằng ống thủy, gắn cảm biến ở tâm, căn trục X_B trùng vạch 0°. Kiểm tra quanh bàn không có vật nhiễm từ (dùng chính từ kế để dò).
- [ ] Viết driver đọc dữ liệu thô của gia tốc kế, con quay và từ kế ở 100 Hz, rồi đổi sang đơn vị SI (Khối 1).
- [ ] **Kiểm tra đồng bộ trục về FRD** (bước dễ sai nhất):
  - [ ] Đặt phẳng: gia tốc kế phải đo ≈ [0, 0, −9.81] m/s².
  - [ ] Chúc mũi xuống, nghiêng phải: dấu của a_x, a_y phải đúng theo FRD.
  - [ ] Xoay quanh từng trục theo chiều dương: dấu ω tương ứng phải dương.
  - [ ] Từ kế thường có trục khác với gia tốc kế (ví dụ trên ICM-20948, MPU-9250), nên phải xác định ma trận hoán đổi P_m bằng thực nghiệm.
- [ ] Ước lượng bias tĩnh của con quay khi cảm biến đứng yên.
- [ ] Thu đám mây điểm từ kế thật (xoay cảm biến đủ mọi hướng ở vùng sạch nhiễu), chạy hiệu chuẩn bằng Python, rồi xuất b, A⁻¹ ra file header C để nạp vào firmware.
- [ ] Ghi log thô qua UART ra file và **lưu lại toàn bộ dữ liệu thật** (xem lưu ý về `.gitignore` ở mục Rủi ro).

**Kết quả cần có:** Bàn xoay hoàn chỉnh, firmware đọc dữ liệu thô 100 Hz đúng chuẩn FRD, bộ tham số hiệu chuẩn thật.

---

## Giai đoạn 4: Triển khai thuật toán trên vi điều khiển (Tuần 9–10)

- [ ] Viết thư viện ma trận nhỏ bằng C (cộng, nhân, chuyển vị, nghịch đảo 3×3; các phép 6×6 cho ESKF).
- [ ] Chuyển Khối 2, 3, 4 từ Python sang C/C++, giữ nguyên tên biến, chú thích phương trình và đơn vị.
- [ ] **Kiểm chứng chéo Python ↔ C:** chạy cùng một file log thật qua cả bản Python và bản C, rồi so sánh góc đầu ra (chênh lệch phải rất nhỏ, chỉ do sai số làm tròn `float`).
- [ ] Đặt vòng lặp bằng ngắt Timer 10 ms, đo thời gian thực thi T_exec mỗi chu kỳ (mục tiêu < 5 ms).
- [ ] Định nghĩa gói dữ liệu UART: thời gian, Roll/Pitch/Yaw, e_B, e_δ, d_M², α_k, T_exec.

**Kết quả cần có:** Firmware chạy ổn định thời gian thực 100 Hz, kết quả khớp với bản Python.

---

## Giai đoạn 5: Thực nghiệm trên bàn xoay (Tuần 11)

- [ ] Viết sẵn quy trình đo cho từng kịch bản (các bước thao tác, thời lượng, vị trí đặt nguồn nhiễu, khoảng cách) để mỗi lần đo đều như nhau.
- [ ] Đo đủ **4 kịch bản**, mỗi kịch bản **lặp lại nhiều lần** (ít nhất 3–5 lần) để báo cáo được giá trị trung bình và độ phân tán.
- [ ] Ghi biên bản cho mỗi lần đo: ngày giờ, vị trí, nguồn nhiễu, khoảng cách, tên file log.
- [ ] Viết script Python phân tích log: tính RMSE, sai số cực đại, độ lệch Roll/Pitch, vẽ đồ thị so sánh với Ground Truth.
- [ ] Nếu có thời gian, chạy song song EKF chuẩn trên cùng dữ liệu log để đối chứng ngay trên dữ liệu thật.
- [ ] Đối chiếu kết quả với chỉ tiêu ở Mục 3.3 của đề cương. **Ghi trung thực cả các chỉ tiêu chưa đạt** và phân tích nguyên nhân.

**Kết quả cần có:** Bộ dữ liệu thực nghiệm, bảng kết quả và đồ thị đối chứng.

---

## Giai đoạn 6: Tổng kết và bảo vệ (Tuần 12)

- [ ] Hoàn thiện báo cáo NCKH: tổng quan, cơ sở lý thuyết, phương pháp, mô phỏng, thực nghiệm, kết luận và hướng phát triển.
- [ ] Làm slide bảo vệ và quay video demo (bàn xoay + đồ thị góc thời gian thực khi đưa nam châm lại gần).
- [ ] Dọn mã nguồn: chú thích đầy đủ, viết `README.md` hướng dẫn chạy lại toàn bộ kết quả.
- [ ] Tập dượt trả lời các câu hỏi dự kiến của hội đồng:
  - Tại sao không dùng thẳng Madgwick hoặc Mahony?
  - Tách nhánh có làm mất thông tin hữu ích không?
  - Chọn ngưỡng γ và τ bằng cách nào?
  - Ground Truth của bàn xoay chính xác đến đâu?
  - Hạn chế của phương pháp là gì? (ví dụ: gia tốc tuyến tính lớn, nhiễu từ kéo dài rất lâu thì Yaw vẫn trôi theo con quay)

**Kết quả cần có:** Báo cáo, slide, video demo, kho mã nguồn sạch.

---

## Phân công gợi ý (nhóm 3–4 người)

| Vai trò | Phụ trách chính | Giai đoạn trọng tâm |
| :--- | :--- | :--- |
| **Thuật toán** | Khối 3, Khối 4, EKF baseline, chỉ số đánh giá | 1, 2, 4 |
| **Phần cứng / Firmware** | Linh kiện, driver, đồng bộ trục, port C/C++, timing | 0, 3, 4 |
| **Thực nghiệm / Dữ liệu** | Bàn xoay, quy trình đo, log, script phân tích, đồ thị | 3, 5 |
| **Báo cáo / Điều phối** | Đề cương, nhật ký, liên hệ giảng viên, báo cáo, slide | 0, 6 (và xuyên suốt) |

Nhóm 2 người có thể gộp "Thuật toán + Báo cáo" và "Phần cứng + Thực nghiệm". Dù phân công thế nào, **mọi thành viên đều phải hiểu toàn bộ luồng 4 khối** để trả lời hội đồng.

---

## Rủi ro thường gặp và cách phòng tránh

| Rủi ro | Hậu quả | Cách phòng tránh |
| :--- | :--- | :--- |
| Linh kiện giao chậm | Trễ Giai đoạn 3–4 | Đặt mua ngay ở Giai đoạn 0. Trong lúc chờ, làm tiếp mô phỏng Giai đoạn 2 |
| Sai hướng hoặc dấu trục từ kế | Yaw sai hoàn toàn, rất khó dò lỗi | Làm đủ checklist kiểm tra FRD ở Giai đoạn 3 trước khi chạy bộ lọc |
| **Độ chính xác Ground Truth của bàn xoay không đủ tốt** | Không chứng minh được RMSE < 2.5° nếu chính vạch chia độ đọc sai khoảng 1° | Dùng thước đo độ có vạch mịn, có chốt định vị tại các mốc góc chuẩn. Ghi rõ sai số đọc vạch trong báo cáo. Kiểm tra mặt bàn bằng ống thủy để Roll/Pitch tham chiếu ≈ 0° |
| Ốc vít, động cơ, bàn sắt gần bàn xoay | Nhiễu từ nền làm sai cả hiệu chuẩn lẫn kịch bản "sạch" | Dùng vật liệu phi từ tính. Dò nhiễu nền bằng từ kế trước mỗi buổi đo |
| MCU không có FPU hoặc thiếu RAM | Không chạy kịp 100 Hz | Chọn MCU có FPU từ đầu. Đo T_exec sớm ở Giai đoạn 4 |
| `.gitignore` hiện đang bỏ qua mọi file `*.csv` | **Log thực nghiệm dạng CSV sẽ không được đưa lên GitHub**, dễ mất dữ liệu | Thống nhất thư mục lưu dữ liệu (ví dụ `data/`) và chỉnh `.gitignore`, hoặc sao lưu dữ liệu lên Google Drive chung |
| Chỉ một người hiểu code | Rủi ro khi bảo vệ | Review code chéo, mỗi người tự trình bày lại một khối không phải của mình |
