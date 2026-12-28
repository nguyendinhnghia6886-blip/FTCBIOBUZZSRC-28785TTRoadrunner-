package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Lõi toán học cho Giai đoạn 07: Tự động sửa lệch đường thẳng khi "đồ thị đẹp nhưng ngoài sân vẫn lệch".
 *
 * Gồm 2 phần phối hợp chặt chẽ:
 *  - Phần A (100% Tự động từ cảm biến):
 *      + Tính hệ số cân bằng tốc độ 4 bánh (leftFrontTrim..rightFrontTrim)
 *      + Tính bù kéo xoay góc theo vận tốc (forwardYawTrim, reverseYawTrim, strafeYawTrim)
 *      + Tính khâu tích phân giữ góc chống windup (headingIGain) triệt tiêu sai số góc tĩnh.
 *  - Phần B (Học lặp vòng kín - Iterative Learning Control từ sai số đo thực tế ngoài sân):
 *      + Cập nhật forwardLateralDriftRatio / reverseLateralDriftRatio (đồng bộ cả DriveLocalizer
 *        và FollowTrajectoryAction để không bị HolonomicController đánh ngược lại)
 *      + Tinh chỉnh vi mô inPerTick nếu đi lố/thiếu khoảng cách thực tế
 *      + Bổ sung bù góc nếu đầu xe vẫn xoay nhẹ ngoài thực tế.
 */
public final class StraightLineDriftCalibrator {
    public static final class SensorRunSummary {
        public final double[] wheelTrims; // [LF, LB, RB, RF]
        public final double maxWheelImbalanceRatio;
        public final double forwardYawTrim;
        public final double reverseYawTrim;
        public final double strafeYawTrim;
        public final double suggestedHeadingIGain;
        public final double measuredFwdHeadingDriftDeg;
        public final double measuredRevHeadingDriftDeg;
        public final boolean mechanicalBindWarning;
        public final String summary;

        public SensorRunSummary(
                double[] wheelTrims,
                double maxWheelImbalanceRatio,
                double forwardYawTrim,
                double reverseYawTrim,
                double strafeYawTrim,
                double suggestedHeadingIGain,
                double measuredFwdHeadingDriftDeg,
                double measuredRevHeadingDriftDeg,
                boolean mechanicalBindWarning,
                String summary
        ) {
            this.wheelTrims = wheelTrims.clone();
            this.maxWheelImbalanceRatio = maxWheelImbalanceRatio;
            this.forwardYawTrim = forwardYawTrim;
            this.reverseYawTrim = reverseYawTrim;
            this.strafeYawTrim = strafeYawTrim;
            this.suggestedHeadingIGain = suggestedHeadingIGain;
            this.measuredFwdHeadingDriftDeg = measuredFwdHeadingDriftDeg;
            this.measuredRevHeadingDriftDeg = measuredRevHeadingDriftDeg;
            this.mechanicalBindWarning = mechanicalBindWarning;
            this.summary = summary;
        }
    }

    public static final class FieldCorrectionUpdate {
        public final double updatedForwardLatDriftRatio;
        public final double updatedReverseLatDriftRatio;
        public final double updatedInPerTick;
        public final double updatedForwardYawTrim;
        public final double updatedReverseYawTrim;
        public final boolean converged;
        public final String summary;

        public FieldCorrectionUpdate(
                double updatedForwardLatDriftRatio,
                double updatedReverseLatDriftRatio,
                double updatedInPerTick,
                double updatedForwardYawTrim,
                double updatedReverseYawTrim,
                boolean converged,
                String summary
        ) {
            this.updatedForwardLatDriftRatio = updatedForwardLatDriftRatio;
            this.updatedReverseLatDriftRatio = updatedReverseLatDriftRatio;
            this.updatedInPerTick = updatedInPerTick;
            this.updatedForwardYawTrim = updatedForwardYawTrim;
            this.updatedReverseYawTrim = updatedReverseYawTrim;
            this.converged = converged;
            this.summary = summary;
        }
    }

    private final List<Double>[] wheelSpeeds;
    private double fwdTotalDistIn = 0.0;
    private double fwdTotalYawRad = 0.0;
    private double revTotalDistIn = 0.0;
    private double revTotalYawRad = 0.0;
    private double strafeTotalDistIn = 0.0;
    private double strafeTotalYawRad = 0.0;

    @SuppressWarnings("unchecked")
    public StraightLineDriftCalibrator() {
        wheelSpeeds = new List[4];
        for (int i = 0; i < 4; i++) {
            wheelSpeeds[i] = new ArrayList<>();
        }
    }

    /** Nạp mẫu tốc độ 4 bánh [LF, LB, RB, RF] (ticks/s, có dấu) ở pha hành trình thẳng ổn định. */
    public void addStraightCruiseWheelSpeeds(double lfVel, double lbVel, double rbVel, double rfVel, boolean forwards) {
        double sign = forwards ? 1.0 : -1.0;
        double[] v = {sign * lfVel, sign * lbVel, sign * rbVel, sign * rfVel};
        double avg = 0.25 * (v[0] + v[1] + v[2] + v[3]);
        if (!Double.isFinite(avg) || avg < 150.0) {
            return;
        }
        for (int i = 0; i < 4; i++) {
            if (Double.isFinite(v[i]) && v[i] > 50.0) {
                wheelSpeeds[i].add(v[i]);
            }
        }
    }

    /** Ghi nhận tổng quãng đường & góc trôi IMU đo được ở lượt chạy thẳng (tiến hoặc lùi). */
    public void recordStraightDrift(boolean forwards, double distanceIn, double imuDeltaYawRad) {
        if (!Double.isFinite(distanceIn) || distanceIn < 6.0 || !Double.isFinite(imuDeltaYawRad)) {
            return;
        }
        if (forwards) {
            fwdTotalDistIn += distanceIn;
            fwdTotalYawRad += imuDeltaYawRad;
        } else {
            revTotalDistIn += distanceIn;
            revTotalYawRad += imuDeltaYawRad;
        }
    }

    /** Ghi nhận tổng quãng đường strafe (+ = trái, - = phải) & góc trôi IMU. */
    public void recordStrafeDrift(double signedStrafeIn, double imuDeltaYawRad) {
        if (!Double.isFinite(signedStrafeIn) || Math.abs(signedStrafeIn) < 6.0 || !Double.isFinite(imuDeltaYawRad)) {
            return;
        }
        strafeTotalDistIn += Math.abs(signedStrafeIn);
        // Chuẩn hóa theo dấu strafe để yawTrim * vy bù đúng cả khi strafe trái lẫn phải
        strafeTotalYawRad += Math.signum(signedStrafeIn) * imuDeltaYawRad;
    }

    /**
     * Tính bộ bù tự động từ dữ liệu cảm biến (cập nhật dần trên hệ số hiện tại với hệ số giảm chấn 0.75).
     */
    public SensorRunSummary computeSensorCorrections(
            double[] currentTrims,
            double currentFwdYawTrim,
            double currentRevYawTrim,
            double currentStrafeYawTrim,
            double currentHeadingIGain,
            double residualClosedLoopHeadingDeg
    ) {
        double[] trims = currentTrims != null && currentTrims.length == 4
                ? currentTrims.clone() : new double[]{1.0, 1.0, 1.0, 1.0};

        double[] medians = new double[4];
        boolean haveAllWheels = true;
        double meanMedian = 0.0;
        for (int i = 0; i < 4; i++) {
            if (wheelSpeeds[i].size() < 5) {
                haveAllWheels = false;
                break;
            }
            medians[i] = median(wheelSpeeds[i]);
            meanMedian += medians[i];
        }

        double maxImbalance = 0.0;
        boolean bindWarning = false;
        if (haveAllWheels && meanMedian > 100.0) {
            meanMedian *= 0.25;
            for (int i = 0; i < 4; i++) {
                double ratio = meanMedian / medians[i];
                maxImbalance = Math.max(maxImbalance, Math.abs(1.0 - medians[i] / meanMedian));
                if (Math.abs(1.0 - medians[i] / meanMedian) > 0.20) {
                    bindWarning = true;
                }
                // Cập nhật mượt (damping 0.75) để tránh dao động qua lại giữa các lần đo
                double updated = trims[i] * (1.0 + 0.75 * (ratio - 1.0));
                trims[i] = clamp(updated, AutoTuneConfig.WHEEL_TRIM_MIN, AutoTuneConfig.WHEEL_TRIM_MAX);
            }
            // Chuẩn hóa trung bình 4 trim về đúng 1.0 để không làm đổi tổng kV
            double avgTrim = 0.25 * (trims[0] + trims[1] + trims[2] + trims[3]);
            for (int i = 0; i < 4; i++) {
                trims[i] = clamp(trims[i] / avgTrim, AutoTuneConfig.WHEEL_TRIM_MIN, AutoTuneConfig.WHEEL_TRIM_MAX);
            }
        }

        // Bù kéo xoay: nếu đi tiến bị xoay sang trái (+yaw), cần cộng yawTrim âm (-yaw / dist)
        double newFwdYaw = currentFwdYawTrim;
        if (fwdTotalDistIn >= 6.0) {
            double delta = -0.80 * (fwdTotalYawRad / fwdTotalDistIn);
            newFwdYaw = clamp(currentFwdYawTrim + delta,
                    -AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN, AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN);
        }

        double newRevYaw = currentRevYawTrim;
        if (revTotalDistIn >= 6.0) {
            double delta = -0.80 * (revTotalYawRad / revTotalDistIn);
            newRevYaw = clamp(currentRevYawTrim + delta,
                    -AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN, AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN);
        }

        double newStrafeYaw = currentStrafeYawTrim;
        if (strafeTotalDistIn >= 6.0) {
            double delta = -0.80 * (strafeTotalYawRad / strafeTotalDistIn);
            newStrafeYaw = clamp(currentStrafeYawTrim + delta,
                    -AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN, AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN);
        }

        // Tự kích hoạt / điều chỉnh headingIGain nếu vẫn còn sai số góc tĩnh > 0.5 deg
        double newHeadingI = currentHeadingIGain;
        double absResHead = Double.isFinite(residualClosedLoopHeadingDeg) ? Math.abs(residualClosedLoopHeadingDeg) : 0.0;
        if (absResHead > 0.5) {
            double bump = clamp(absResHead * 0.25, 0.4, 1.2);
            newHeadingI = clamp(Math.max(currentHeadingIGain, 0.0) + bump, 0.0, AutoTuneConfig.MAX_HEADING_I_GAIN);
        } else if (newHeadingI == 0.0 && (Math.abs(Math.toDegrees(fwdTotalYawRad)) > 2.0
                || Math.abs(Math.toDegrees(revTotalYawRad)) > 2.0)) {
            newHeadingI = 0.8;
        }

        String summary = String.format(Locale.US,
                "Trim[LF=%.3f LB=%.3f RB=%.3f RF=%.3f] (lech=%.1f%%) | yawTrim(F=%.4f R=%.4f S=%.4f) | hI=%.2f%s",
                trims[0], trims[1], trims[2], trims[3], maxImbalance * 100.0,
                newFwdYaw, newRevYaw, newStrafeYaw, newHeadingI,
                bindWarning ? " [CANH BAO: 1 banh bi ket/ma sat cao >20%!]" : "");

        return new SensorRunSummary(
                trims,
                maxImbalance,
                newFwdYaw,
                newRevYaw,
                newStrafeYaw,
                newHeadingI,
                Math.toDegrees(fwdTotalYawRad),
                Math.toDegrees(revTotalYawRad),
                bindWarning,
                summary
        );
    }

    /**
     * Học lặp vòng kín (ILC) từ sai số thực tế ngoài sân sau 1 lượt chạy thẳng testDistanceIn.
     *
     * @param forwards               true nếu là lượt chạy tiến (+X), false nếu chạy lùi (-X)
     * @param testDistanceIn         quãng đường lệnh chạy thẳng (dương, ví dụ 48.0 inch)
     * @param measuredLateralErrIn   độ lệch ngang thực tế trên sàn (+ = lệch sang TRÁI, - = lệch sang PHẢI)
     * @param measuredDistErrIn      sai số quãng đường (+ = đi LỐ quá vạch đích, - = dừng THIẾU)
     * @param measuredHeadingErrDeg  sai số góc đầu xe thực tế (+ = đầu quay sang TRÁI, - = sang PHẢI)
     */
    public static FieldCorrectionUpdate updateFromMeasuredFieldDrift(
            boolean forwards,
            double testDistanceIn,
            double measuredLateralErrIn,
            double measuredDistErrIn,
            double measuredHeadingErrDeg,
            double currentFwdLatDriftRatio,
            double currentRevLatDriftRatio,
            double currentInPerTick,
            double currentFwdYawTrim,
            double currentRevYawTrim,
            double learningRate
    ) {
        if (!Double.isFinite(testDistanceIn) || testDistanceIn < 12.0) {
            throw new IllegalArgumentException("testDistanceIn phai >= 12 inch");
        }
        double alpha = clamp(learningRate, 0.2, 1.0);

        boolean converged = Math.abs(measuredLateralErrIn) <= AutoTuneConfig.STRAIGHT_CONVERGE_TOL_IN
                && Math.abs(measuredDistErrIn) <= AutoTuneConfig.STRAIGHT_CONVERGE_TOL_IN
                && Math.abs(measuredHeadingErrDeg) <= AutoTuneConfig.STRAIGHT_CONVERGE_HEADING_DEG;

        double newFwdLat = currentFwdLatDriftRatio;
        double newRevLat = currentRevLatDriftRatio;
        double newInPerTick = currentInPerTick;
        double newFwdYaw = currentFwdYawTrim;
        double newRevYaw = currentRevYawTrim;

        if (Math.abs(measuredLateralErrIn) >= 0.1) {
            // 1. Bù kéo ngang thực tế: dx > 0 khi tiến, dx < 0 khi lùi.
            // Mô hình: dy_real = dy_enc + ratio * dx_enc -> nếu tiến (dx > 0) mà lệch trái (+latErr), ratio tăng dương!
            // Nếu lùi (dx < 0) mà lệch trái (+latErr), ratio giảm âm để ratio * (-dist) = +latErr!
            double signedDx = forwards ? testDistanceIn : -testDistanceIn;
            double deltaLatRatio = alpha * (measuredLateralErrIn / signedDx);
            if (forwards) {
                newFwdLat = clamp(currentFwdLatDriftRatio + deltaLatRatio,
                        -AutoTuneConfig.MAX_LATERAL_DRIFT_RATIO, AutoTuneConfig.MAX_LATERAL_DRIFT_RATIO);
            } else {
                newRevLat = clamp(currentRevLatDriftRatio + deltaLatRatio,
                        -AutoTuneConfig.MAX_LATERAL_DRIFT_RATIO, AutoTuneConfig.MAX_LATERAL_DRIFT_RATIO);
            }
        }

        // 2. Tinh chỉnh vi mô inPerTick nếu đi lố/thiếu rõ rệt (>= 0.2 in)
        if (Math.abs(measuredDistErrIn) >= 0.2 && currentInPerTick > 0.0) {
            double scaleFactor = (testDistanceIn + alpha * measuredDistErrIn) / testDistanceIn;
            scaleFactor = clamp(scaleFactor, 0.85, 1.15);
            newInPerTick = currentInPerTick * scaleFactor;
        }

        // 3. Bù góc thực tế nếu đầu xe vẫn xoay nhẹ ngoài sàn (>= 0.5 deg)
        if (Math.abs(measuredHeadingErrDeg) >= 0.5) {
            double deltaYaw = -alpha * (Math.toRadians(measuredHeadingErrDeg) / testDistanceIn);
            if (forwards) {
                newFwdYaw = clamp(currentFwdYawTrim + deltaYaw,
                        -AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN, AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN);
            } else {
                newRevYaw = clamp(currentRevYawTrim + deltaYaw,
                        -AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN, AutoTuneConfig.MAX_YAW_TRIM_RAD_PER_IN);
            }
        }

        String summary = converged
                ? String.format(Locale.US, "DA THANG CHUAN! (lech ngang=%.2fin, quang duong=%.2fin, goc=%.1fdeg)",
                measuredLateralErrIn, measuredDistErrIn, measuredHeadingErrDeg)
                : String.format(Locale.US,
                "Da cap nhat bu (%s): latRatio=%.4f | in/tick=%.6f | yawTrim=%.4f -> chay lai de kiem chung!",
                forwards ? "TIEN" : "LUI",
                forwards ? newFwdLat : newRevLat,
                newInPerTick,
                forwards ? newFwdYaw : newRevYaw);

        return new FieldCorrectionUpdate(
                newFwdLat, newRevLat, newInPerTick, newFwdYaw, newRevYaw, converged, summary);
    }

    private static double median(List<Double> values) {
        List<Double> copy = new ArrayList<>(values);
        Collections.sort(copy);
        int mid = copy.size() / 2;
        if (copy.size() % 2 == 1) {
            return copy.get(mid);
        }
        return 0.5 * (copy.get(mid - 1) + copy.get(mid));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
