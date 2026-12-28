# Hướng Dẫn Sử Dụng Hệ Thống Tự Động Đo Road Runner v1.0 (FTC 28785)

Tài liệu này hướng dẫn chi tiết cách vận hành **Road Runner Auto-Tuning Suite** cho khung gầm Mecanum sử dụng `DriveLocalizer` (4 encoder motor bánh + IMU Control Hub) trong kho mã nguồn `FTCBIOBUZZSRC-28785TTRoadrunner-`.

---

## 1. Tổng Quan 7 Giai Đoạn Tự Động Đo

Hệ thống nằm trong nhóm OpMode riêng **`AutoTuning`** trên Driver Station (không ảnh hưởng các OpMode `quickstart` cũ):

| OpMode trên Driver Station | Thông số đo được (`MecanumDrive.PARAMS`) | Mức độ tự động | Không gian cần |
| :--- | :--- | :--- | :--- |
| **`00 - AutoTuning Wizard (All Stages)`** | Chạy trọn gói từ `01` → `07` hoặc chọn nhảy vào bất kỳ bước nào, tích hợp lái tay đưa robot về vạch | Điều phối tổng | 60–72 inch |
| **`01 - Auto Hardware Check`** | Chiều 4 motor, 4 encoder, phát hiện đứt dây / cắm chéo, hướng IMU (`logoFacingDirection`/`usbFacingDirection`), điện áp pin | **Tự động 100%** | ~20 inch quanh xe |
| **`02 - Auto Scale (inPerTick)`** | `inPerTick`, `lateralInPerTick` | **Bán tự động** (robot tự chạy dừng, bạn nhập số inch đo thước) | 55" tiến & 45" trái |
| **`03 - Auto TrackWidth`** | `trackWidthTicks` | **Tự động 100%** (xoay 2 chiều CCW/CW + hồi quy OLS với IMU) | ~24 inch quanh xe |
| **`04 - Auto Feedforward (kS kV kA)`** | `kS`, `kV`, `kA` | **Tự động 100%** (ramp tiến/lùi OLS + profile `AccelerationFit`) | 60–72 inch thẳng |
| **`05 - Auto Velocity & Accel Limits`** | `maxWheelVel`, `minProfileAccel`, `maxProfileAccel`, `maxAngVel`, `maxAngAccel` | **Tự động 100%** (đo vận tốc/gia tốc không trượt + trừ hao pin `12.0V`) | 60–72 inch thẳng |
| **`06 - Auto Feedback & Validation`** | `axialGain`, `lateralGain`, `headingGain`, `*VelGain` (khi cần), `reverseLateralGain`, `reverseHeadingGain` + bài kiểm chứng Spline | **Tự động 100%** (tối ưu theo RMS + phạt dao động + chấm điểm PASS/WARN/FAIL) | ~60×60 inch |
| **`07 - Auto Straight-Line Fix`** | `leftFrontTrim..rightFrontTrim`, `forward/reverse/strafeYawTrim`, `headingIGain`, `forward/reverseLateralDriftRatio` + tinh chỉnh `inPerTick` | **Tự động + Vòng lặp ILC ngoài sân** (xử lý triệt để trường hợp *đồ thị đẹp nhưng ngoài sân vẫn lệch*) | 58" thẳng theo vạch |

> **Lưu ý thứ tự phụ thuộc**: Nên chạy đúng thứ tự `01 → 02 → 03 → 04 → 05 → 06 → 07` ở lần đo đầu tiên. Nếu đồ thị đã đẹp nhưng xe đi thẳng ngoài sân vẫn hơi kéo lệch, bạn có thể nhảy thẳng vào **`07 - Auto Straight-Line Fix`** bất cứ lúc nào!

---

## 2. Checklist Chuẩn Bị Trước Khi Đo

1. **Pin**: Sạc đầy pin robot (**≥ 12.5V** trước khi bắt đầu; hệ thống sẽ cảnh báo nếu dưới `11.5V` và tự ngắt nếu dưới `8.0V`).
2. **Bánh Mecanum**: Nhìn từ trên xuống, các con lăn (rollers) ở mặt trên 4 bánh phải tạo thành **hình chữ X**.
3. **Không gian sân**: Dọn trống khoảng **60–72 inch** (~2.5–3 ô gạch FTC) phía trước và ít nhất ~45 inch bên trái robot.
   - *Nếu không gian hẹp hơn (36–48 inch)*: mở FTC Dashboard → `AutoTuneConfig` → giảm `FORWARD_DISTANCE_IN`, `KA_PROFILE_DISTANCE_IN`, `FEEDBACK_FORWARD_DIST_IN` xuống `36.0` hoặc `42.0` trước khi bấm `A`.
4. **FTC Dashboard (khuyến nghị)**:
   - Kết nối laptop/điện thoại vào Wi-Fi của Control Hub.
   - Mở trình duyệt tới `http://192.168.43.1:8080/dash`.
   - Bạn sẽ thấy đồ thị vị trí robot trực tiếp trên **Field Overlay** ở bước 06 và chỉnh nhanh mọi tham số trong mục **`AutoTuneConfig`**.
5. **Thước dây & băng dính giấy** (chỉ cần cho Bước 02): Dán 1 vạch mốc trên sàn làm vạch xuất phát và chuẩn bị thước đo inch (hoặc dùng đúng ô gạch FTC = `24.0 inch` / ô).

---

## 3. Bảng Điều Khiển Tay Cầm (Gamepad 1)

### Trong `00 - AutoTuning Wizard (All Stages)`
| Nút trên Gamepad 1 | Chức năng |
| :--- | :--- |
| **D-pad Trái / Phải** | Chọn chế độ: `[ALL] Chay tron goi 01 -> 06` hoặc từng bước lẻ `01`..`06` |
| **A** | Bắt đầu / Xác nhận an toàn chạy bước đang chọn |
| **X** | Mở chế độ **lái tay** đưa robot về vạch xuất phát |
| **Y** | Lưu ngay file báo cáo xuống Control Hub & xem đoạn code Java copy-paste |
| **B (khi đang chạy)** | **DỪNG KHẨN CẤP (E-STOP)** — cắt điện toàn bộ 4 motor ngay lập tức |

### Trong Màn Hình Chuẩn Bị (trước mỗi bước)
| Nút trên Gamepad 1 | Chức năng |
| :--- | :--- |
| **Left Stick** | Lái tiến/lùi/ngang (tốc độ êm 55%) để căn robot vào vạch |
| **Right Stick X** | Xoay nhẹ căn thẳng đầu robot |
| **A** | Xác nhận an toàn và bắt đầu đo tự động |
| **Y** | Bỏ qua bước hiện tại (khi chạy Wizard chuỗi) |
| **B** | Hủy và quay lại menu |

### Trong Bước 02 (Nhập Số Đo Thước Thực Tế)
| Nút trên Gamepad 1 | Chức năng |
| :--- | :--- |
| **D-pad Lên / Xuống** | Tăng / giảm `±1.0 inch` |
| **D-pad Phải / Trái** | Tăng / giảm `±0.1 inch` |
| **A** | Xác nhận & lưu giá trị |
| **B** | Hủy lượt đo hiện tại |

---

## 4. Hướng Dẫn Chi Tiết Từng Bước & Cách Đọc Kết Quả

### Bước 01 — `01 - Auto Hardware Check`
- Robot kích xung nhẹ (`0.25` power trong `0.35s`) lần lượt 4 bánh `leftFront`, `leftBack`, `rightBack`, `rightFront`, sau đó xoay nhẹ sang trái (CCW) để kiểm tra IMU.
- **Đạt chuẩn (`PASS`)**: Cả 4 bánh đều tăng tick dương (`>= 15 ticks`), không bánh nào bị cắm chéo, IMU tăng góc yaw dương (`>= 8°`), pin `>= 11.5V`.
- **Nếu `FAIL`**: Không đo tiếp! Đọc thông báo lỗi trên Telemetry để sửa dây encoder, đảo `Direction` trong `MecanumDrive.java` hoặc sửa `logoFacingDirection` / `usbFacingDirection`.

### Bước 02 — `02 - Auto Scale (inPerTick)`
- **02A (Tiến thẳng)**: Đặt đầu robot sát vạch mốc → bấm `A`. Robot tự chạy mượt khoảng 48 inch rồi phanh dừng. Dùng thước đo khoảng cách thực tế (tính từ vạch mốc tới đầu robot), chỉnh bằng D-pad rồi bấm `A`.
- **02B (Strafe trái)**: Dùng cần analog đưa robot về chỗ trống bên trái (`>= 45 in`) → bấm `A` (hoặc `Y` để giữ nguyên `lateralInPerTick` cũ). Robot tự strafe trái ~36 inch → đo thước và nhập số inch → bấm `A`.
- *Mẹo*: Nếu đội đã đo `inPerTick` và `lateralInPerTick` rất chuẩn trước đó và không thay bánh/hộp số, có thể bấm `Y` ở Wizard để bỏ qua Bước 02.

### Bước 03 — `03 - Auto TrackWidth`
- Đặt robot ở chỗ trống tối thiểu 24 inch xung quanh → bấm `A`.
- Robot tự xoay mượt `1.5` vòng sang trái (CCW), nghỉ ngắn, rồi xoay `1.5` vòng sang phải (CW).
- **Đạt chuẩn (`PASS`)**: Hệ số tương quan tuyến tính $R^2 \ge 0.98$, độ lệch giữa chiều CCW và CW $\le 15\%$. Hệ thống tự cập nhật `trackWidthTicks` ngay trên robot mà **không cần tải file log lên web**.

### Bước 04 — `04 - Auto Feedforward (kS, kV, kA)`
- Đặt robot đầu hành lang trống `>= 66 inch` → bấm `A`.
- **Pha 4A (`kS`, `kV`)**: Robot tự tăng dần điện áp êm tiến tới tối đa `60 in` rồi tự dừng và chạy ramp lùi về gần chỗ cũ. Hồi quy OLS tự động loại mẫu bão hòa và mẫu trượt bánh.
  - **Đạt chuẩn**: $R^2 \ge 0.95$, chênh lệch `kV` tiến/lùi $\le 20\%$.
- **Pha 4B (`kA`)**: Ngay sau khi lưu `kS`/`kV`, robot tự chạy 1 lượt profile hình thang tiến và 1 lượt lùi (`60 in`) qua `AccelerationFit`.
  - **Đạt chuẩn**: Có ít nhất `2` cửa sổ gia tốc mỗi chiều và độ lệch `kA` tiến/lùi $\le 30\%$.

### Bước 05 — `05 - Auto Velocity & Accel Limits`
- Đặt robot đầu hành lang trống `>= 66 inch` → bấm `A`.
- Robot tự tăng tốc/phanh 1 lượt tiến + 1 lượt lùi và 1 lượt xoay nhanh ngắn để đo tốc độ ổn định thực tế không trượt bánh.
- Hệ thống lấy giá trị an toàn nhỏ hơn giữa **thực đo** và **trần lý thuyết ở mức pin cuối trận `12.0V`**, nhân thêm hệ số an toàn (`0.85` cho vận tốc, `0.78` cho gia tốc) để cuối trận không bao giờ bị hụt điện áp.

### Bước 06 — `06 - Auto Feedback & Validation`
- **6A (Heading)**: Tự xoay qua lại `±90°` tại chỗ với các mức `headingGain` tăng dần (`0, 2, 4, 6...`), tự dừng ngay nếu phát hiện rung/vọt lố, rồi tinh chỉnh cục bộ. Chỉ tự bật `headingVelGain` nếu overshoot `> 4°` hoặc còn dao động.
- **6B (Axial)**: Tự chạy tiến/lùi `48 inch` tối ưu `axialGain` (+ `axialVelGain` nếu cần).
- **6C (Lateral)**: Hỏi xác nhận khoảng trống bên trái `>= 44 inch` rồi tự strafe trái/phải `36 inch` tối ưu `lateralGain` (+ `lateralVelGain` nếu cần).
- **6D (Bù đi lùi)**: Tự so sánh sai số ngang & góc giữa lượt tiến và lượt lùi; nếu lượt lùi kém hơn lượt tiến > 25% sẽ tự tìm `reverseLateralGain` và `reverseHeadingGain`.
- **6E (Kiểm chứng tổng hợp — Validation)**: Robot chạy quỹ đạo chữ S (`48×24 inch`) + xoay `±90°` + quay về vạch xuất phát và chấm điểm:
  - **`PASS`**: `RMS X/Y <= 1.5 in` và `RMS Heading <= 3.5°`
  - **`WARN`**: `RMS X/Y <= 3.0 in` và `RMS Heading <= 7.0°`
  - **`FAIL`**: Vượt ngưỡng `WARN` hoặc bị ngắt an toàn giữa chừng.

### Bước 07 — `07 - Auto Straight-Line Fix` *(Khi đồ thị đẹp nhưng ngoài sân vẫn lệch!)*
Dùng ngay khi đồ thị trên FTC Dashboard báo `y ≈ 0`, `heading ≈ 0`, nhưng nhìn thực tế ngoài sân xe vẫn hơi kéo sang trái/phải hoặc xoay nhẹ đầu:

1. **Pha 7A (100% Tự động từ cảm biến)**:
   - Robot tự chạy tiến & lùi thẳng `48 in` (và tùy chọn strafe `36 in`) để đo chênh lệch tốc độ giữa 4 bánh (`LF`, `LB`, `RB`, `RF`) và độ kéo góc từ IMU.
   - Hệ thống **tự động tính**:
     - `leftFrontTrim`, `leftBackTrim`, `rightBackTrim`, `rightFrontTrim`: cân bằng 4 bánh kéo đều tắp (nếu 1 bánh hụt > 20% sẽ hiện cảnh báo kẹt cơ khí!).
     - `forwardYawTrim`, `reverseYawTrim`, `strafeYawTrim`: bù lực kéo xoay tỷ lệ theo vận tốc.
     - `headingIGain`: bật khâu tích phân chống windup bám thẳng IMU để triệt tiêu sai số góc tĩnh 1–3°.
2. **Pha 7B & 7C (Vòng lặp học lặp ILC — Khử lệch ngang thực tế mà đồ thị không nhìn thấy)**:
   - Dán 1 đường băng dính thẳng dài `48 inch` trên sàn, đặt robot thẳng theo vạch rồi bấm `A`.
   - Robot tự chạy thẳng `48 inch` rồi **dừng hẳn tại đích** để bạn quan sát thực tế:
     - **D-pad Trái / Phải**: nhập robot thực tế bị lệch sang **Trái (+)** hay **Phải (-)** bao nhiêu inch (`±0.2 in`)
     - **D-pad Lên / Xuống**: nhập robot đi **Lố (+)** hay **Thiếu (-)** bao nhiêu inch (`±0.2 in`)
     - **L1 / R1**: nhập đầu xe bị xoay sang **Trái (+)** hay **Phải (-)** bao nhiêu độ (`±0.5°`)
     - Bấm **`A`**: hệ thống **tự cập nhật `forwardLateralDriftRatio` (đồng bộ cả `DriveLocalizer` lẫn `FollowTrajectoryAction` để bộ điều khiển không đánh nhau với lệnh bù!)**, tinh chỉnh `inPerTick` và lưu ngay → chạy thử lại lượt tiếp theo!
     - Khi xe đã đi thẳng sát vạch (sai số `≤ 0.5 inch`), bấm **`Y`** để hoàn tất (tương tự cho Pha 7C nếu muốn căn thêm chiều đi lùi).

---

## 5. Lấy Kết Quả & Áp Dụng Vào Code Chính Thức

Sau mỗi bước đạt chuẩn, hệ thống tự lưu nguyên tử 2 file trên Control Hub:
- `/sdcard/FIRST/roadrunner_autotune/autotune_params.json` *(dùng để các bước AutoTuning tự nối tiếp nhau)*
- `/sdcard/FIRST/roadrunner_autotune/autotune_report.txt` *(báo cáo tiếng Việt + sẵn đoạn code Java `MecanumDrive.Params`)*

### Cách 1 (Khuyến nghị khi thi đấu): Copy-paste vào `MecanumDrive.java`
1. Lấy file báo cáo từ Control Hub bằng 1 trong 2 cách:
   - **Qua ADB** (cắm cáp USB-C hoặc kết nối Wi-Fi tới Control Hub):
     ```powershell
     adb pull /sdcard/FIRST/roadrunner_autotune/autotune_report.txt .
     ```
   - **Hoặc** bấm nút **`Y`** trong `00 - AutoTuning Wizard` để xem trực tiếp trên FTC Dashboard Telemetry.
2. Mở `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java`, dán các dòng `public double ...;` vào bên trong lớp `MecanumDrive.Params`.
3. Nạp lại code lên Control Hub và chạy thử `SplineTest` + `LocalizationTest` trong nhóm `quickstart` để xác nhận lần cuối.

### Cách 2 (Chạy thử nhanh tại pit không cần build lại): Bật cờ opt-in
Trong `MecanumDrive.Params` (hoặc chỉnh trực tiếp trong mục `MecanumDrive` trên FTC Dashboard):
```java
public boolean useSavedAutoTuneParams = true;
```
Khi cờ này là `true`, `MecanumDrive` sẽ tự đọc file `autotune_params.json` mới nhất trên Control Hub mỗi lần khởi tạo. Mặc định cờ này là `false` để tránh rủi ro một lần đo thử hỏng ở pit làm ảnh hưởng chương trình Autonomous khi vào trận.

---

## 6. Xây Dựng & Chạy Bộ Test Mô Phỏng Trên Máy Tính (Local)

Dự án yêu cầu **JDK 25** (có sẵn bên trong Android Studio tại `C:\Program Files\Android\Android Studio\jbr`) và **Android SDK** khai báo trong `local.properties`.

Chạy toàn bộ bộ JUnit test mô phỏng toán học/vật lý (8 bộ test) và biên dịch Android Debug APK từ PowerShell:

```powershell
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

---

## 7. Xử Lý Sự Cố Thường Gặp

| Hiện tượng / Thông báo lỗi | Nguyên nhân thường gặp | Cách xử lý |
| :--- | :--- | :--- |
| `01 FAIL: ... khong doi du tick` | Đứt dây encoder, lỏng giắc hoặc khai báo nhầm tên motor | Kiểm tra dây 4 lõi encoder trên Control Hub/Expansion Hub và chạy lại `01` |
| `01 FAIL: nghi ngo cam cheo day` | Cắm nhầm cổng encoder giữa 2 bánh | Đổi lại giắc encoder hoặc tên motor trong Robot Configuration |
| `01 FAIL: IMU bi nguoc dau` hoặc `03 FAIL: trackWidthTicks bi am` | Khai báo `logoFacingDirection` / `usbFacingDirection` không khớp cách gắn vật lý Control Hub | Kiểm tra lại hướng logo & cổng USB trên Hub, cập nhật trong `MecanumDrive.Params` |
| `03 FAIL` hoặc `04 FAIL`: $R^2$ thấp / lệch 2 chiều > 15–20% | Mặt sân trơn/bụi gây trượt bánh, dây điện cạ bánh hoặc pin yếu dưới 11.5V | Sạc đầy pin, lau bánh/sân, giảm `RAMP_MAX_POWER` xuống `0.55` hoặc `TRACK_WIDTH_POWER` xuống `0.30` trên FTC Dashboard |
| `04 WARN: kA bi tu choi` | Quãng đường chạy quá ngắn nên ít cửa sổ gia tốc, hoặc pin tụt mạnh | Tăng `KA_PROFILE_DISTANCE_IN` lên `60`–`64` in (nếu đủ sân) hoặc tăng nhẹ `maxProfileAccel` tạm thời lên `40` trước khi đo `kA` |
| `06` bị rung lắc khi thử gain cao | Trễ cơ khí / rơ bánh răng ở gain lớn | Hệ thống sẽ tự dừng mở rộng và chọn mức gain an toàn thấp hơn; bạn cũng có thể giảm `MAX_POSITION_GAIN` trên FTC Dashboard |
| `07 WARN: 1 banh bi ket/ma sat cao >20%` | Bánh bị cọ khung, ốc trục siết quá chặt hoặc hộp số motor bị rít | Kiểm tra cơ khí bánh bị lệch trước (quay tay thử 4 bánh), sau đó chạy lại `07` |
| Đồ thị trên Dashboard đẹp (`y ≈ 0`) nhưng ngoài sân xe vẫn kéo lệch trái/phải | Con lăn Mecanum trượt chéo, trọng tâm lệch hoặc 4 bánh ma sát không đều | Chạy **`07 - Auto Straight-Line Fix`** (Pha 7A tự cân 4 bánh + IMU, Pha 7B nhập độ lệch thực tế ngoài sân 1–2 lượt là xe sẽ đi thẳng tắp!) |
| Không gian test chật hơn 60 inch | Sân tập nhỏ (~40–48 inch) | Mở FTC Dashboard → `AutoTuneConfig`, hạ `FORWARD_DISTANCE_IN = 42`, `KA_PROFILE_DISTANCE_IN = 42`, `FEEDBACK_FORWARD_DIST_IN = 36`, `FEEDBACK_LATERAL_DIST_IN = 24`, `VALIDATION_SPLINE_X_IN = 18` |
