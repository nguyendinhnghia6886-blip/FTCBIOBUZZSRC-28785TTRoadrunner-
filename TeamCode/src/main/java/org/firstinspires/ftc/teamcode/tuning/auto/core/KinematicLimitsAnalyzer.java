package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Phân tích giới hạn vận tốc & gia tốc thực tế an toàn cho MecanumDrive:
 *   maxWheelVel, maxProfileAccel, minProfileAccel, maxAngVel, maxAngAccel.
 *
 * Kết hợp dữ liệu đo thực tế (loại trừ đoạn trượt bánh dựa trên chênh lệch tốc độ 4 bánh)
 * với trần lý thuyết tại mức pin dự phòng cuối trận (NOMINAL_PLANNING_VOLTAGE = 12.0V).
 */
public final class KinematicLimitsAnalyzer {
    public static final class Result {
        public final double maxWheelVel;
        public final double maxProfileAccel;
        public final double minProfileAccel;
        public final double maxAngVel;
        public final double maxAngAccel;
        public final double measuredCruiseVelInPerSec;
        public final double theoreticalMaxVelInPerSec;
        public final int rejectedSlipSamples;
        public final String rejectionReason;

        private Result(
                double maxWheelVel,
                double maxProfileAccel,
                double minProfileAccel,
                double maxAngVel,
                double maxAngAccel,
                double measuredCruiseVelInPerSec,
                double theoreticalMaxVelInPerSec,
                int rejectedSlipSamples,
                String rejectionReason
        ) {
            this.maxWheelVel = maxWheelVel;
            this.maxProfileAccel = maxProfileAccel;
            this.minProfileAccel = minProfileAccel;
            this.maxAngVel = maxAngVel;
            this.maxAngAccel = maxAngAccel;
            this.measuredCruiseVelInPerSec = measuredCruiseVelInPerSec;
            this.theoreticalMaxVelInPerSec = theoreticalMaxVelInPerSec;
            this.rejectedSlipSamples = rejectedSlipSamples;
            this.rejectionReason = rejectionReason;
        }

        public boolean isValid() {
            return rejectionReason == null
                    && Double.isFinite(maxWheelVel) && maxWheelVel > 0.0
                    && Double.isFinite(maxProfileAccel) && maxProfileAccel > 0.0
                    && Double.isFinite(minProfileAccel) && minProfileAccel < 0.0
                    && Double.isFinite(maxAngVel) && maxAngVel > 0.0
                    && Double.isFinite(maxAngAccel) && maxAngAccel > 0.0;
        }
    }

    private final double inPerTick;
    private final double trackWidthTicks;
    private final double kS;
    private final double kV;
    private final double kA;
    private final double nominalVoltage;
    private final double velSafety;
    private final double accelSafety;
    private final double angVelSafety;
    private final double angAccelSafety;
    private final double maxSlipSpreadRatio;

    private final List<Double> linearSpeedsInPerSec = new ArrayList<>();
    private final List<Double> linearPosAccels = new ArrayList<>();
    private final List<Double> linearDecelMags = new ArrayList<>();
    private final List<Double> angularSpeedsRadPerSec = new ArrayList<>();
    private final List<Double> angularAccelsRadPerSec2 = new ArrayList<>();

    private double lastLinearVel = Double.NaN;
    private double lastAngVel = Double.NaN;
    private int rejectedSlipSamples = 0;

    public KinematicLimitsAnalyzer(
            double inPerTick,
            double trackWidthTicks,
            double kS,
            double kV,
            double kA,
            double nominalVoltage,
            double velSafety,
            double accelSafety,
            double angVelSafety,
            double angAccelSafety,
            double maxSlipSpreadRatio
    ) {
        this.inPerTick = inPerTick;
        this.trackWidthTicks = trackWidthTicks;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.nominalVoltage = nominalVoltage;
        this.velSafety = velSafety;
        this.accelSafety = accelSafety;
        this.angVelSafety = angVelSafety;
        this.angAccelSafety = angAccelSafety;
        this.maxSlipSpreadRatio = maxSlipSpreadRatio;
    }

    public void resetLinearContinuity() {
        lastLinearVel = Double.NaN;
    }

    public void resetAngularContinuity() {
        lastAngVel = Double.NaN;
    }

    /**
     * Nạp mẫu vận tốc 4 bánh (ticks/s) khi chạy thẳng kiểm tra tốc độ & gia tốc.
     */
    public void addLinearSample(double dt, double lfVelTicks, double lbVelTicks, double rbVelTicks, double rfVelTicks) {
        if (!Double.isFinite(dt) || dt <= 0.0 || dt > 0.15) {
            resetLinearContinuity();
            return;
        }
        double v1 = lfVelTicks * inPerTick;
        double v2 = lbVelTicks * inPerTick;
        double v3 = rbVelTicks * inPerTick;
        double v4 = rfVelTicks * inPerTick;
        if (!Double.isFinite(v1) || !Double.isFinite(v2) || !Double.isFinite(v3) || !Double.isFinite(v4)) {
            resetLinearContinuity();
            return;
        }
        double avg = 0.25 * (v1 + v2 + v3 + v4);
        double absAvg = Math.abs(avg);
        double minW = Math.min(Math.min(v1, v2), Math.min(v3, v4));
        double maxW = Math.max(Math.max(v1, v2), Math.max(v3, v4));

        // Kiểm tra trượt bánh: khi tốc độ đáng kể mà 4 bánh chênh nhau quá lớn
        if (absAvg > 6.0 && (maxW - minW) / absAvg > maxSlipSpreadRatio) {
            rejectedSlipSamples++;
            resetLinearContinuity();
            return;
        }

        if (absAvg > 1.0) {
            linearSpeedsInPerSec.add(absAvg);
        }

        if (Double.isFinite(lastLinearVel)) {
            double accel = (avg - lastLinearVel) / dt;
            // Tách rõ tăng tốc cùng chiều chuyển động và phanh giảm tốc
            if (Math.abs(accel) > 2.0 && Math.abs(accel) < 400.0) {
                boolean accelerating = (avg * accel > 0.0) || Math.abs(avg) > Math.abs(lastLinearVel);
                if (accelerating) {
                    linearPosAccels.add(Math.abs(accel));
                } else {
                    linearDecelMags.add(Math.abs(accel));
                }
            }
        }
        lastLinearVel = avg;
    }

    /**
     * Nạp mẫu tốc độ góc từ IMU (rad/s) khi xoay kiểm tra giới hạn quay.
     */
    public void addAngularSample(double dt, double omegaRadPerSec) {
        if (!Double.isFinite(dt) || dt <= 0.0 || dt > 0.15 || !Double.isFinite(omegaRadPerSec)) {
            resetAngularContinuity();
            return;
        }
        double absOmega = Math.abs(omegaRadPerSec);
        if (absOmega > 0.15) {
            angularSpeedsRadPerSec.add(absOmega);
        }
        if (Double.isFinite(lastAngVel)) {
            double alpha = Math.abs((omegaRadPerSec - lastAngVel) / dt);
            if (alpha > 0.2 && alpha < 50.0) {
                angularAccelsRadPerSec2.add(alpha);
            }
        }
        lastAngVel = omegaRadPerSec;
    }

    public Result analyze() {
        if (inPerTick <= 0.0 || trackWidthTicks <= 0.0 || kV <= 0.0 || nominalVoltage <= kS + 1.0) {
            return invalid("Thong so Feedforward/Scale chua hop le de tinh gioi han dong hoc.");
        }
        if (linearSpeedsInPerSec.size() < 8) {
            return invalid("Thieu du lieu van toc thang (can toi thieu 8 mau khong truot).");
        }

        double theoMaxVel = ((nominalVoltage - kS) / kV) * inPerTick;
        double measCruiseVel = percentile(linearSpeedsInPerSec, 0.90);
        double safeWheelVel = Math.min(theoMaxVel, measCruiseVel) * velSafety;
        safeWheelVel = clamp(safeWheelVel, 8.0, 90.0);

        double theoAccelBudget = (kA > 1e-6)
                ? ((nominalVoltage - kS) / kA) * inPerTick * 0.70
                : 80.0;
        double measPosAccel = linearPosAccels.isEmpty() ? theoAccelBudget : percentile(linearPosAccels, 0.85);
        double measDecel = linearDecelMags.isEmpty() ? measPosAccel : percentile(linearDecelMags, 0.85);

        double safeMaxAccel = Math.min(theoAccelBudget, measPosAccel) * accelSafety;
        double safeDecelMag = Math.min(theoAccelBudget, measDecel) * accelSafety;
        safeMaxAccel = clamp(safeMaxAccel, 10.0, 90.0);
        safeDecelMag = clamp(safeDecelMag, 10.0, 90.0);

        double trackWidthIn = trackWidthTicks * inPerTick;
        // Road Runner 1.0 MecanumKinematics: wheelVel = +/- omega * trackWidthIn
        double geoMaxAngVel = safeWheelVel / trackWidthIn;
        double measAngVel = angularSpeedsRadPerSec.isEmpty() ? geoMaxAngVel : percentile(angularSpeedsRadPerSec, 0.90);
        double safeAngVel = Math.min(geoMaxAngVel, measAngVel * angVelSafety);
        safeAngVel = clamp(safeAngVel, 0.75, 2.5 * Math.PI);

        double geoMaxAngAccel = safeMaxAccel / trackWidthIn;
        double measAngAccel = angularAccelsRadPerSec2.isEmpty() ? geoMaxAngAccel : percentile(angularAccelsRadPerSec2, 0.85);
        double safeAngAccel = Math.min(geoMaxAngAccel, measAngAccel * angAccelSafety);
        safeAngAccel = clamp(safeAngAccel, 0.75, 3.0 * Math.PI);

        return new Result(
                safeWheelVel,
                safeMaxAccel,
                -safeDecelMag,
                safeAngVel,
                safeAngAccel,
                measCruiseVel,
                theoMaxVel,
                rejectedSlipSamples,
                null
        );
    }

    private Result invalid(String reason) {
        return new Result(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, rejectedSlipSamples, reason);
    }

    private static double percentile(List<Double> values, double q) {
        List<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int idx = (int) Math.round(q * (sorted.size() - 1));
        idx = Math.max(0, Math.min(sorted.size() - 1, idx));
        return sorted.get(idx);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    public static String formatSummary(Result r) {
        if (!r.isValid()) return "LOI: " + r.rejectionReason;
        return String.format(Locale.US,
                "maxVel=%.1f in/s | accel=[%.1f, %.1f] | angVel=%.2f rad/s | angAccel=%.2f",
                r.maxWheelVel, r.minProfileAccel, r.maxProfileAccel, r.maxAngVel, r.maxAngAccel);
    }
}
