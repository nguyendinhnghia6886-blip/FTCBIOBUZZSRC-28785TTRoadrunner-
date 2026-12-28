package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Bộ tính toán thuần Java cho Giai đoạn 02: Hiệu chuẩn inPerTick & lateralInPerTick
 * từ 1 hoặc nhiều lượt chạy tiến/lùi và strafe trái/phải.
 */
public final class ScaleCalibrationCalculator {
    public static final class LegMeasurement {
        public final double ticks;
        public final double actualInches;

        public LegMeasurement(double ticks, double actualInches) {
            this.ticks = ticks;
            this.actualInches = actualInches;
        }
    }

    public static final class Result {
        public final double inchesPerTick;
        public final double maxLegDiffRatio;
        public final String rejectionReason;

        private Result(double inchesPerTick, double maxLegDiffRatio, String rejectionReason) {
            this.inchesPerTick = inchesPerTick;
            this.maxLegDiffRatio = maxLegDiffRatio;
            this.rejectionReason = rejectionReason;
        }

        public boolean isValid() {
            return rejectionReason == null && Double.isFinite(inchesPerTick) && inchesPerTick > 0.0;
        }
    }

    private static final double MIN_TICKS = 50.0;
    private static final double MIN_INCHES = 3.0;

    private final double maxLegDiffRatio;

    public ScaleCalibrationCalculator(double maxLegDiffRatio) {
        this.maxLegDiffRatio = maxLegDiffRatio;
    }

    /** Công thức trung bình tiến của Road Runner DriveLocalizer. */
    public static double forwardTicks(double lf, double lb, double rb, double rf) {
        return 0.25 * (lf + lb + rb + rf);
    }

    /** Công thức trung bình đi ngang (strafe trái +y) của Road Runner DriveLocalizer. */
    public static double lateralTicks(double lf, double lb, double rb, double rf) {
        return 0.25 * (-lf + lb - rb + rf);
    }

    public Result compute(List<LegMeasurement> legs) {
        if (legs == null || legs.isEmpty()) {
            return new Result(Double.NaN, Double.NaN, "Chua co luot do nao.");
        }
        List<Double> perLeg = new ArrayList<>();
        double totalInches = 0.0;
        double totalTicks = 0.0;
        for (int i = 0; i < legs.size(); i++) {
            LegMeasurement leg = legs.get(i);
            if (!Double.isFinite(leg.actualInches) || leg.actualInches < MIN_INCHES) {
                return new Result(Double.NaN, Double.NaN,
                        String.format(Locale.US, "Quang duong thuc te luot %d qua nho (%.2f in < %.1f in).",
                                i + 1, leg.actualInches, MIN_INCHES));
            }
            double absTicks = Math.abs(leg.ticks);
            if (!Double.isFinite(absTicks) || absTicks < MIN_TICKS) {
                return new Result(Double.NaN, Double.NaN,
                        String.format(Locale.US, "So tick luot %d qua nho (%.1f < %.1f). Kiem tra encoder.",
                                i + 1, absTicks, MIN_TICKS));
            }
            perLeg.add(leg.actualInches / absTicks);
            totalInches += leg.actualInches;
            totalTicks += absTicks;
        }

        double minVal = Double.POSITIVE_INFINITY;
        double maxVal = Double.NEGATIVE_INFINITY;
        for (double v : perLeg) {
            minVal = Math.min(minVal, v);
            maxVal = Math.max(maxVal, v);
        }
        double mean = totalInches / totalTicks;
        double diffRatio = perLeg.size() >= 2 ? (maxVal - minVal) / mean : 0.0;
        if (diffRatio > maxLegDiffRatio) {
            return new Result(Double.NaN, diffRatio,
                    String.format(Locale.US,
                            "Do lech giua cac luot do qua lon (%.1f%% > %.1f%%) - co the bi truot banh hoac nhap nham thuoc.",
                            diffRatio * 100.0, maxLegDiffRatio * 100.0));
        }
        return new Result(mean, diffRatio, null);
    }
}
