# FTC 28785 BIOBUZZ — Road Runner Quickstart & Auto-Tuning Suite

Kho mã nguồn điều khiển robot FTC Team **28785 (BIOBUZZ SRC)** sử dụng **FTC SDK 12.0**, **Road Runner v1.0** và **FTC Dashboard**.

## Hệ thống tự động đo Road Runner (`AutoTuning`)

Repo đã tích hợp bộ **Road Runner Auto-Tuning Suite** (7 giai đoạn: kiểm tra phần cứng → `inPerTick` → `trackWidthTicks` → `kS/kV/kA` → giới hạn vận tốc/gia tốc → tự tối ưu Feedback Gains & kiểm chứng Spline → tự sửa lệch đường thẳng & căn chỉnh thực tế ngoài sân) dành riêng cho `MecanumDrive.DriveLocalizer`.

- Xem hướng dẫn sử dụng tiếng Việt đầy đủ tại: **[docs/ROADRUNNER_AUTO_TUNING_GUIDE.md](docs/ROADRUNNER_AUTO_TUNING_GUIDE.md)**
- Tài liệu gốc Road Runner v1.0: [rr.brott.dev/docs/v1-0/tuning](https://rr.brott.dev/docs/v1-0/tuning/)

## Build & Chạy JUnit Tests (Windows / Android Studio)

Dự án dùng Gradle 9.6 + JDK 25 (đi kèm Android Studio JBR):

```powershell
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
.\gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```
