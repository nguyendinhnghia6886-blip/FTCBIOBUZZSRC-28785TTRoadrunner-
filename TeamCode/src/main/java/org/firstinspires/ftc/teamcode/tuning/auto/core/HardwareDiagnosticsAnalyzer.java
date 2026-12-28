package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Bộ phân tích thuần Java cho Giai đoạn 01: Kiểm tra phần cứng 4 motor/encoder, IMU và pin.
 */
public final class HardwareDiagnosticsAnalyzer {
    public static final String[] WHEEL_NAMES = {"leftFront", "leftBack", "rightBack", "rightFront"};

    public static final class WheelPulseObservation {
        public final int wheelIndex;
        /** Độ lệch tick của cả 4 bánh [LF, LB, RB, RF] trong xung kích bánh wheelIndex. */
        public final int[] allWheelDeltas;

        public WheelPulseObservation(int wheelIndex, int[] allWheelDeltas) {
            if (allWheelDeltas == null || allWheelDeltas.length != 4) {
                throw new IllegalArgumentException("Can dung 4 gia tri delta encoder");
            }
            this.wheelIndex = wheelIndex;
            this.allWheelDeltas = allWheelDeltas.clone();
        }
    }

    public static final class Report {
        public final AutoTuneProfile.StageStatus status;
        public final List<String> errors;
        public final List<String> warnings;
        public final double batteryVoltage;
        public final double imuCcwDeltaDeg;

        public Report(
                AutoTuneProfile.StageStatus status,
                List<String> errors,
                List<String> warnings,
                double batteryVoltage,
                double imuCcwDeltaDeg
        ) {
            this.status = status;
            this.errors = Collections.unmodifiableList(errors);
            this.warnings = Collections.unmodifiableList(warnings);
            this.batteryVoltage = batteryVoltage;
            this.imuCcwDeltaDeg = imuCcwDeltaDeg;
        }

        public boolean passed() {
            return status == AutoTuneProfile.StageStatus.PASS || status == AutoTuneProfile.StageStatus.WARN;
        }
    }

    private final int minTicks;
    private final double minImuYawDeg;
    private final double minBatteryVoltage;

    public HardwareDiagnosticsAnalyzer(int minTicks, double minImuYawDeg, double minBatteryVoltage) {
        this.minTicks = minTicks;
        this.minImuYawDeg = minImuYawDeg;
        this.minBatteryVoltage = minBatteryVoltage;
    }

    public Report analyze(List<WheelPulseObservation> pulses, double imuCcwDeltaDeg, double batteryVoltage) {
        List<String> errors = new ArrayList<>();
        List<String> warnings = new ArrayList<>();

        if (!Double.isFinite(batteryVoltage) || batteryVoltage < AutoTuneConfig.HARD_MIN_VOLTAGE) {
            errors.add(String.format(Locale.US, "Dien ap pin khong hop le (%.2f V). Kiem tra cam bien/pin.", batteryVoltage));
        } else if (batteryVoltage < minBatteryVoltage) {
            warnings.add(String.format(Locale.US, "Pin yeu (%.2f V < %.2f V). Nen sac day truoc khi do kS/kV/kA.",
                    batteryVoltage, minBatteryVoltage));
        }

        if (pulses == null || pulses.size() != 4) {
            errors.add("Thieu du lieu xung kiem tra 4 banh.");
        } else {
            for (WheelPulseObservation obs : pulses) {
                int idx = obs.wheelIndex;
                String name = WHEEL_NAMES[idx];
                int selfDelta = obs.allWheelDeltas[idx];

                // Kiểm tra xem có bánh khác lại đổi tick mạnh hơn nhiều so với bánh đang kích (cắm chéo dây)
                int strongestIdx = idx;
                int strongestAbs = Math.abs(selfDelta);
                for (int j = 0; j < 4; j++) {
                    int absOther = Math.abs(obs.allWheelDeltas[j]);
                    if (absOther > strongestAbs) {
                        strongestAbs = absOther;
                        strongestIdx = j;
                    }
                }

                if (Math.abs(selfDelta) < minTicks) {
                    if (strongestIdx != idx && strongestAbs >= minTicks) {
                        errors.add(String.format(Locale.US,
                                "%s khong doi tick (%d) nhung %s lai doi %d -> nghi ngo cam cheo day motor/encoder!",
                                name, selfDelta, WHEEL_NAMES[strongestIdx], obs.allWheelDeltas[strongestIdx]));
                    } else {
                        errors.add(String.format(Locale.US,
                                "%s khong doi du tick (%d < %d) -> kiem tra day encoder/cong cam motor.",
                                name, selfDelta, minTicks));
                    }
                } else if (selfDelta < 0) {
                    errors.add(String.format(Locale.US,
                            "%s bi nguoc chieu encoder (ticks=%d khi cap cong suat duong) -> dao Direction trong DriveLocalizer.",
                            name, selfDelta));
                }
            }
        }

        if (!Double.isFinite(imuCcwDeltaDeg)) {
            errors.add("Khong doc duoc goc Yaw tu IMU.");
        } else if (imuCcwDeltaDeg <= -minImuYawDeg) {
            errors.add(String.format(Locale.US,
                    "IMU bi nguoc dau khi quay trai CCW (delta=%.1f deg) -> kiem tra logoFacingDirection/usbFacingDirection.",
                    imuCcwDeltaDeg));
        } else if (Math.abs(imuCcwDeltaDeg) < minImuYawDeg) {
            errors.add(String.format(Locale.US,
                    "IMU thay doi goc qua nho khi xoay (%.1f deg < %.1f deg) -> kiem tra cau hinh ten 'imu' hoac banh truot.",
                    imuCcwDeltaDeg, minImuYawDeg));
        }

        AutoTuneProfile.StageStatus status;
        if (!errors.isEmpty()) {
            status = AutoTuneProfile.StageStatus.FAIL;
        } else if (!warnings.isEmpty()) {
            status = AutoTuneProfile.StageStatus.WARN;
        } else {
            status = AutoTuneProfile.StageStatus.PASS;
        }
        return new Report(status, errors, warnings, batteryVoltage, imuCcwDeltaDeg);
    }
}
