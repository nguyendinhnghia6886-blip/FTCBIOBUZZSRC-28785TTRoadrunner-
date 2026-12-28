package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Hồi quy OLS giải mô hình Feedforward vận tốc trực tiếp trên robot:
 *   V = kS * sign(v) + kV * v    (v tính bằng encoder ticks/giây)
 *
 * Tự động lọc:
 *  - vùng tốc độ quá thấp (ma sát nghỉ chưa ổn định)
 *  - mẫu có gia tốc lớn (tránh thành phần kA * a làm sai lệch kV)
 *  - mẫu bão hòa công suất (|power| >= 0.95)
 *  - 1 lượt lọc ngoại lai residual (> 2.5 sigma) chống nhiễu trượt bánh tức thời.
 */
public final class VelocityFeedforwardFit {
    public static final class Result {
        public final double kS;
        public final double kV;
        public final double forwardKS;
        public final double forwardKV;
        public final double reverseKS;
        public final double reverseKV;
        public final double minR2;
        public final double kvSymmetryDiffRatio;
        public final int forwardSamples;
        public final int reverseSamples;
        public final String rejectionReason;

        private Result(
                double kS, double kV,
                double forwardKS, double forwardKV,
                double reverseKS, double reverseKV,
                double minR2, double kvSymmetryDiffRatio,
                int forwardSamples, int reverseSamples,
                String rejectionReason
        ) {
            this.kS = kS;
            this.kV = kV;
            this.forwardKS = forwardKS;
            this.forwardKV = forwardKV;
            this.reverseKS = reverseKS;
            this.reverseKV = reverseKV;
            this.minR2 = minR2;
            this.kvSymmetryDiffRatio = kvSymmetryDiffRatio;
            this.forwardSamples = forwardSamples;
            this.reverseSamples = reverseSamples;
            this.rejectionReason = rejectionReason;
        }

        public boolean isValid() {
            return rejectionReason == null
                    && Double.isFinite(kS) && kS > 0.0
                    && Double.isFinite(kV) && kV > 0.0;
        }
    }

    private static final class Sample {
        final double speedTicksPerSec; // dương (> 0)
        final double absVoltage;       // dương (> 0)

        Sample(double speedTicksPerSec, double absVoltage) {
            this.speedTicksPerSec = speedTicksPerSec;
            this.absVoltage = absVoltage;
        }
    }

    private static final class LineFit {
        final double intercept; // kS
        final double slope;     // kV
        final double r2;
        final int count;

        LineFit(double intercept, double slope, double r2, int count) {
            this.intercept = intercept;
            this.slope = slope;
            this.r2 = r2;
            this.count = count;
        }
    }

    private static final int MIN_SAMPLES_PER_DIR = 15;
    private static final double MAX_POWER_UNSATURATED = 0.95;

    private final double inPerTick;
    private final double minVelInPerSec;
    private final double maxAccelInPerSec2;
    private final double minR2;
    private final double maxSymmetryDiffRatio;

    private final List<Sample> forward = new ArrayList<>();
    private final List<Sample> reverse = new ArrayList<>();

    private double lastVelTicks = Double.NaN;
    private boolean lastDirForwards = true;
    private boolean hasLast = false;

    public VelocityFeedforwardFit(
            double inPerTick,
            double minVelInPerSec,
            double maxAccelInPerSec2,
            double minR2,
            double maxSymmetryDiffRatio
    ) {
        this.inPerTick = inPerTick;
        this.minVelInPerSec = minVelInPerSec;
        this.maxAccelInPerSec2 = maxAccelInPerSec2;
        this.minR2 = minR2;
        this.maxSymmetryDiffRatio = maxSymmetryDiffRatio;
    }

    public void resetContinuity() {
        hasLast = false;
        lastVelTicks = Double.NaN;
    }

    /**
     * Nạp 1 mẫu từ vòng ramp điện áp.
     *
     * @param dt              thời gian giữa 2 mẫu (giây)
     * @param velTicksPerSec  vận tốc trung bình 4 bánh (ticks/s, có dấu)
     * @param commandedPower  công suất thô đã gửi motor [-1, 1]
     * @param batteryVoltage  điện áp pin đo được (V)
     * @param forwards        true nếu đang chạy lượt tiến, false nếu lượt lùi
     */
    public void addSample(double dt, double velTicksPerSec, double commandedPower, double batteryVoltage, boolean forwards) {
        if (!Double.isFinite(dt) || dt <= 0.0 || dt > 0.15
                || !Double.isFinite(velTicksPerSec)
                || !Double.isFinite(commandedPower)
                || !Double.isFinite(batteryVoltage) || batteryVoltage < AutoTuneConfig.HARD_MIN_VOLTAGE) {
            resetContinuity();
            return;
        }

        if (hasLast && lastDirForwards != forwards) {
            resetContinuity();
        }

        int sign = forwards ? 1 : -1;
        double signedSpeedIn = sign * velTicksPerSec * inPerTick;
        double signedPower = sign * commandedPower;

        if (Math.abs(commandedPower) >= MAX_POWER_UNSATURATED || signedPower <= 0.0) {
            lastVelTicks = velTicksPerSec;
            lastDirForwards = forwards;
            hasLast = true;
            return;
        }

        if (hasLast) {
            double accelInPerSec2 = Math.abs((velTicksPerSec - lastVelTicks) / dt) * inPerTick;
            if (signedSpeedIn >= minVelInPerSec && accelInPerSec2 <= maxAccelInPerSec2) {
                double volts = signedPower * batteryVoltage;
                Sample s = new Sample(sign * velTicksPerSec, volts);
                if (forwards) {
                    forward.add(s);
                } else {
                    reverse.add(s);
                }
            }
        }

        lastVelTicks = velTicksPerSec;
        lastDirForwards = forwards;
        hasLast = true;
    }

    public int getForwardSampleCount() {
        return forward.size();
    }

    public int getReverseSampleCount() {
        return reverse.size();
    }

    public Result fit() {
        if (forward.size() < MIN_SAMPLES_PER_DIR || reverse.size() < MIN_SAMPLES_PER_DIR) {
            return new Result(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, forward.size(), reverse.size(),
                    String.format(Locale.US, "Thieu mau ramp kS/kV (tien=%d, lui=%d, toi thieu %d).",
                            forward.size(), reverse.size(), MIN_SAMPLES_PER_DIR));
        }

        LineFit fwdFit = robustOls(forward);
        LineFit revFit = robustOls(reverse);

        if (!Double.isFinite(fwdFit.intercept) || !Double.isFinite(fwdFit.slope)
                || !Double.isFinite(revFit.intercept) || !Double.isFinite(revFit.slope)) {
            return new Result(Double.NaN, Double.NaN, fwdFit.intercept, fwdFit.slope,
                    revFit.intercept, revFit.slope, Double.NaN, Double.NaN,
                    fwdFit.count, revFit.count, "Du lieu ramp bi suy bien, khong hoi quy duoc.");
        }

        double worstR2 = Math.min(fwdFit.r2, revFit.r2);
        if (fwdFit.intercept <= 0.0 || revFit.intercept <= 0.0 || fwdFit.slope <= 0.0 || revFit.slope <= 0.0) {
            return new Result(Double.NaN, Double.NaN, fwdFit.intercept, fwdFit.slope,
                    revFit.intercept, revFit.slope, worstR2, Double.NaN,
                    fwdFit.count, revFit.count,
                    String.format(Locale.US,
                            "kS hoac kV khong duong (tien: kS=%.3f kV=%.5f | lui: kS=%.3f kV=%.5f). Kiem tra encoder/chieu motor.",
                            fwdFit.intercept, fwdFit.slope, revFit.intercept, revFit.slope));
        }

        if (worstR2 < minR2) {
            return new Result(Double.NaN, Double.NaN, fwdFit.intercept, fwdFit.slope,
                    revFit.intercept, revFit.slope, worstR2, Double.NaN,
                    fwdFit.count, revFit.count,
                    String.format(Locale.US, "Do tuyen tinh ramp thap (R^2=%.4f < %.4f) -> kiem tra truot banh/pin.",
                            worstR2, minR2));
        }

        double avgKS = 0.5 * (fwdFit.intercept + revFit.intercept);
        double avgKV = 0.5 * (fwdFit.slope + revFit.slope);
        double kvDiff = Math.abs(fwdFit.slope - revFit.slope) / avgKV;
        if (kvDiff > maxSymmetryDiffRatio) {
            return new Result(Double.NaN, Double.NaN, fwdFit.intercept, fwdFit.slope,
                    revFit.intercept, revFit.slope, worstR2, kvDiff,
                    fwdFit.count, revFit.count,
                    String.format(Locale.US, "kV tien (%.5f) va lui (%.5f) lech %.1f%% > %.1f%%.",
                            fwdFit.slope, revFit.slope, kvDiff * 100.0, maxSymmetryDiffRatio * 100.0));
        }

        return new Result(avgKS, avgKV, fwdFit.intercept, fwdFit.slope,
                revFit.intercept, revFit.slope, worstR2, kvDiff,
                fwdFit.count, revFit.count, null);
    }

    private static LineFit robustOls(List<Sample> samples) {
        LineFit pass1 = ols(samples);
        if (!Double.isFinite(pass1.slope) || samples.size() < MIN_SAMPLES_PER_DIR + 4) {
            return pass1;
        }
        double sumSq = 0.0;
        for (Sample s : samples) {
            double r = s.absVoltage - (pass1.intercept + pass1.slope * s.speedTicksPerSec);
            sumSq += r * r;
        }
        double sigma = Math.sqrt(sumSq / samples.size());
        if (sigma < 1e-6) {
            return pass1;
        }
        double cutoff = 2.5 * sigma;
        List<Sample> inliers = new ArrayList<>(samples.size());
        for (Sample s : samples) {
            double r = Math.abs(s.absVoltage - (pass1.intercept + pass1.slope * s.speedTicksPerSec));
            if (r <= cutoff) {
                inliers.add(s);
            }
        }
        if (inliers.size() < MIN_SAMPLES_PER_DIR) {
            return pass1;
        }
        return ols(inliers);
    }

    private static LineFit ols(List<Sample> samples) {
        int n = samples.size();
        if (n < 2) {
            return new LineFit(Double.NaN, Double.NaN, Double.NaN, n);
        }
        double sumX = 0.0, sumY = 0.0;
        for (Sample s : samples) {
            sumX += s.speedTicksPerSec;
            sumY += s.absVoltage;
        }
        double meanX = sumX / n;
        double meanY = sumY / n;

        double sxx = 0.0, sxy = 0.0, syy = 0.0;
        for (Sample s : samples) {
            double dx = s.speedTicksPerSec - meanX;
            double dy = s.absVoltage - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx <= 1e-12 || syy <= 1e-12) {
            return new LineFit(Double.NaN, Double.NaN, Double.NaN, n);
        }
        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;
        double ssRes = 0.0;
        for (Sample s : samples) {
            double pred = intercept + slope * s.speedTicksPerSec;
            double err = s.absVoltage - pred;
            ssRes += err * err;
        }
        double r2 = 1.0 - (ssRes / syy);
        return new LineFit(intercept, slope, r2, n);
    }
}
