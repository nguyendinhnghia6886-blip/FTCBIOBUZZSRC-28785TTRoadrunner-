package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.Locale;

/**
 * Thu thập các chỉ số chất lượng bám quỹ đạo theo thời gian thực để chấm điểm
 * từng lượt thử Feedback Gain và bài kiểm chứng tổng hợp (Validation).
 */
public final class TrackingMetrics {
    public static final class Snapshot {
        public final double rmsError;
        public final double maxAbsError;
        public final double finalAbsError;
        public final double overshoot;
        public final double oscillationScore;
        public final double saturationRatio;
        public final int sampleCount;
        public final boolean aborted;
        public final String abortReason;

        public Snapshot(
                double rmsError,
                double maxAbsError,
                double finalAbsError,
                double overshoot,
                double oscillationScore,
                double saturationRatio,
                int sampleCount,
                boolean aborted,
                String abortReason
        ) {
            this.rmsError = rmsError;
            this.maxAbsError = maxAbsError;
            this.finalAbsError = finalAbsError;
            this.overshoot = overshoot;
            this.oscillationScore = oscillationScore;
            this.saturationRatio = saturationRatio;
            this.sampleCount = sampleCount;
            this.aborted = aborted;
            this.abortReason = abortReason;
        }

        /**
         * Hàm mất mát tổng hợp J (càng nhỏ càng tốt). Phạt nặng dao động, vọt lố và abort.
         */
        public double loss() {
            if (aborted || sampleCount == 0 || !Double.isFinite(rmsError)) {
                return 1e6;
            }
            double satPenalty = saturationRatio > 0.25 ? (saturationRatio - 0.25) * 4.0 : 0.0;
            return rmsError
                    + 0.50 * finalAbsError
                    + 0.35 * maxAbsError
                    + 1.50 * overshoot
                    + 2.00 * oscillationScore
                    + satPenalty;
        }

        public String summary(String unit) {
            if (aborted) {
                return "ABORT (" + abortReason + ")";
            }
            return String.format(Locale.US,
                    "RMS=%.2f%s max=%.2f%s end=%.2f%s over=%.2f%s osc=%.2f sat=%.0f%%",
                    rmsError, unit, maxAbsError, unit, finalAbsError, unit,
                    overshoot, unit, oscillationScore, saturationRatio * 100.0);
        }
    }

    private final double deadbandForSignChange;
    private double totalTime = 0.0;
    private double weightedSqErr = 0.0;
    private double maxAbsError = 0.0;
    private double lastError = 0.0;
    private double maxOvershoot = 0.0;
    private int significantSignFlips = 0;
    private double lastSignificantSign = 0.0;
    private int saturatedSamples = 0;
    private int sampleCount = 0;
    private boolean aborted = false;
    private String abortReason = "";

    public TrackingMetrics(double deadbandForSignChange) {
        this.deadbandForSignChange = Math.max(1e-4, deadbandForSignChange);
    }

    /**
     * Nạp 1 mẫu sai số trên trục đang đánh giá.
     *
     * @param dt              bước thời gian (giây)
     * @param signedError     sai số (target - actual) theo đơn vị trục (inch hoặc độ)
     * @param overshootAmount độ vọt lố vượt qua đích (>= 0, 0 nếu chưa vượt đích)
     * @param maxAbsPower     |power| lớn nhất gửi tới 4 motor
     */
    public void addSample(double dt, double signedError, double overshootAmount, double maxAbsPower) {
        if (!Double.isFinite(dt) || dt <= 0.0 || !Double.isFinite(signedError)) {
            return;
        }
        double clampedDt = Math.min(dt, 0.15);
        double absErr = Math.abs(signedError);

        totalTime += clampedDt;
        weightedSqErr += signedError * signedError * clampedDt;
        maxAbsError = Math.max(maxAbsError, absErr);
        lastError = signedError;
        if (Double.isFinite(overshootAmount) && overshootAmount > 0.0) {
            maxOvershoot = Math.max(maxOvershoot, overshootAmount);
        }

        if (absErr >= deadbandForSignChange) {
            double sign = Math.signum(signedError);
            if (lastSignificantSign != 0.0 && sign != lastSignificantSign) {
                significantSignFlips++;
            }
            lastSignificantSign = sign;
        }

        if (Double.isFinite(maxAbsPower) && maxAbsPower >= 0.98) {
            saturatedSamples++;
        }
        sampleCount++;
    }

    public void markAborted(String reason) {
        this.aborted = true;
        this.abortReason = reason == null ? "Aborted" : reason;
    }

    public Snapshot finish() {
        if (sampleCount == 0 || totalTime <= 0.0) {
            return new Snapshot(Double.NaN, Double.NaN, Double.NaN, 0.0, 0.0, 0.0, 0, aborted, abortReason);
        }
        double rms = Math.sqrt(weightedSqErr / totalTime);
        double satRatio = (double) saturatedSamples / sampleCount;
        // Điểm dao động kết hợp số lần đổi dấu vượt deadband và biên độ RMS
        double oscScore = Math.max(0, significantSignFlips - 1) * (0.25 + 0.35 * rms);
        return new Snapshot(
                rms,
                maxAbsError,
                Math.abs(lastError),
                maxOvershoot,
                oscScore,
                satRatio,
                sampleCount,
                aborted,
                abortReason
        );
    }
}
