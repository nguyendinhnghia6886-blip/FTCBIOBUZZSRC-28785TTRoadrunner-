package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Hồi quy tuyến tính OLS đo trackWidthTicks trực tiếp trên robot từ 4 encoder bánh
 * và góc Yaw IMU (đã unwrap liên tục qua biên +/-PI).
 *
 * Công thức động học Road Runner v1.0 MecanumKinematics:
 *   angTicks = 0.25 * (-LF - LB + RB + RF) = trackWidthTicks * deltaHeadingRad
 */
public final class TrackWidthFit {
    public static final class Result {
        public final double trackWidthTicks;
        public final double ccwEstimate;
        public final double cwEstimate;
        public final double minR2;
        public final double symmetryDiffRatio;
        public final String rejectionReason;

        private Result(
                double trackWidthTicks,
                double ccwEstimate,
                double cwEstimate,
                double minR2,
                double symmetryDiffRatio,
                String rejectionReason
        ) {
            this.trackWidthTicks = trackWidthTicks;
            this.ccwEstimate = ccwEstimate;
            this.cwEstimate = cwEstimate;
            this.minR2 = minR2;
            this.symmetryDiffRatio = symmetryDiffRatio;
            this.rejectionReason = rejectionReason;
        }

        public boolean isValid() {
            return rejectionReason == null && Double.isFinite(trackWidthTicks) && trackWidthTicks > 0.0;
        }
    }

    private static final class LegAccumulator {
        final List<Double> xs = new ArrayList<>(); // unwrapped delta yaw (rad)
        final List<Double> ys = new ArrayList<>(); // angular wheel ticks

        boolean initialized = false;
        double lastRawYawRad = 0.0;
        double unwrappedYawRad = 0.0;
        double initAngTicks = 0.0;

        void reset() {
            xs.clear();
            ys.clear();
            initialized = false;
            lastRawYawRad = 0.0;
            unwrappedYawRad = 0.0;
            initAngTicks = 0.0;
        }

        void addSample(double rawYawRad, double lf, double lb, double rb, double rf) {
            if (!Double.isFinite(rawYawRad) || !Double.isFinite(lf) || !Double.isFinite(lb)
                    || !Double.isFinite(rb) || !Double.isFinite(rf)) {
                return;
            }
            double angTicks = angularWheelTicks(lf, lb, rb, rf);
            if (!initialized) {
                initialized = true;
                lastRawYawRad = rawYawRad;
                unwrappedYawRad = 0.0;
                initAngTicks = angTicks;
            } else {
                double deltaYaw = wrapRad(rawYawRad - lastRawYawRad);
                unwrappedYawRad += deltaYaw;
                lastRawYawRad = rawYawRad;
            }
            xs.add(unwrappedYawRad);
            ys.add(angTicks - initAngTicks);
        }

        double totalYawRad() {
            return unwrappedYawRad;
        }
    }

    private static final class LinearFit {
        final double slope;
        final double r2;

        LinearFit(double slope, double r2) {
            this.slope = slope;
            this.r2 = r2;
        }
    }

    private static final int MIN_SAMPLES_PER_LEG = 12;
    private static final double MIN_TURN_RAD = Math.toRadians(90.0);

    private final double minR2;
    private final double maxDiffRatio;
    private final LegAccumulator ccw = new LegAccumulator();
    private final LegAccumulator cw = new LegAccumulator();

    public TrackWidthFit(double minR2, double maxDiffRatio) {
        this.minR2 = minR2;
        this.maxDiffRatio = maxDiffRatio;
    }

    /**
     * Tổng tick góc chuẩn theo MecanumKinematics Road Runner v1.0:
     * khi quay trái CCW (+yaw), bánh phải tiến (+RB, +RF) và bánh trái lùi (-LF, -LB).
     */
    public static double angularWheelTicks(double lf, double lb, double rb, double rf) {
        return 0.25 * (-lf - lb + rb + rf);
    }

    public static double wrapRad(double rad) {
        double r = rad;
        while (r > Math.PI) r -= 2.0 * Math.PI;
        while (r <= -Math.PI) r += 2.0 * Math.PI;
        return r;
    }

    public void startLeg(boolean ccwDirection) {
        if (ccwDirection) {
            ccw.reset();
        } else {
            cw.reset();
        }
    }

    public void addSample(boolean ccwDirection, double rawYawRad, double lf, double lb, double rb, double rf) {
        if (ccwDirection) {
            ccw.addSample(rawYawRad, lf, lb, rb, rf);
        } else {
            cw.addSample(rawYawRad, lf, lb, rb, rf);
        }
    }

    public double getUnwrappedYawRad(boolean ccwDirection) {
        return ccwDirection ? ccw.totalYawRad() : cw.totalYawRad();
    }

    public Result fit() {
        if (ccw.xs.size() < MIN_SAMPLES_PER_LEG || cw.xs.size() < MIN_SAMPLES_PER_LEG) {
            return new Result(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    String.format(Locale.US, "Thieu mau xoay (CCW=%d, CW=%d, toi thieu %d).",
                            ccw.xs.size(), cw.xs.size(), MIN_SAMPLES_PER_LEG));
        }
        if (Math.abs(ccw.totalYawRad()) < MIN_TURN_RAD || Math.abs(cw.totalYawRad()) < MIN_TURN_RAD) {
            return new Result(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    String.format(Locale.US, "Goc xoay qua nho (CCW=%.1f deg, CW=%.1f deg).",
                            Math.toDegrees(ccw.totalYawRad()), Math.toDegrees(cw.totalYawRad())));
        }

        LinearFit ccwFit = ols(ccw.xs, ccw.ys);
        LinearFit cwFit = ols(cw.xs, cw.ys);

        if (!Double.isFinite(ccwFit.slope) || !Double.isFinite(cwFit.slope)) {
            return new Result(Double.NaN, ccwFit.slope, cwFit.slope, Double.NaN, Double.NaN,
                    "Khong the hoi quy trackWidthTicks (du lieu suy bien).");
        }
        if (ccwFit.slope <= 0.0 || cwFit.slope <= 0.0) {
            return new Result(Double.NaN, ccwFit.slope, cwFit.slope, Math.min(ccwFit.r2, cwFit.r2), Double.NaN,
                    String.format(Locale.US,
                            "trackWidthTicks bi am (CCW=%.1f, CW=%.1f) -> IMU hoac encoder trai/phai bi nguoc dau!",
                            ccwFit.slope, cwFit.slope));
        }

        double worstR2 = Math.min(ccwFit.r2, cwFit.r2);
        if (worstR2 < minR2) {
            return new Result(Double.NaN, ccwFit.slope, cwFit.slope, worstR2, Double.NaN,
                    String.format(Locale.US,
                            "Do tuyen tinh thap (R^2=%.4f < %.4f) -> nghi ngo truot banh hoac nhieu IMU.",
                            worstR2, minR2));
        }

        double avg = 0.5 * (ccwFit.slope + cwFit.slope);
        double diffRatio = Math.abs(ccwFit.slope - cwFit.slope) / avg;
        if (diffRatio > maxDiffRatio) {
            return new Result(Double.NaN, ccwFit.slope, cwFit.slope, worstR2, diffRatio,
                    String.format(Locale.US,
                            "trackWidth CCW (%.1f) va CW (%.1f) lech %.1f%% > %.1f%% -> kiem tra do can bang banh/truot.",
                            ccwFit.slope, cwFit.slope, diffRatio * 100.0, maxDiffRatio * 100.0));
        }

        return new Result(avg, ccwFit.slope, cwFit.slope, worstR2, diffRatio, null);
    }

    private static LinearFit ols(List<Double> xs, List<Double> ys) {
        int n = xs.size();
        double sumX = 0.0, sumY = 0.0;
        for (int i = 0; i < n; i++) {
            sumX += xs.get(i);
            sumY += ys.get(i);
        }
        double meanX = sumX / n;
        double meanY = sumY / n;

        double sxx = 0.0, sxy = 0.0, syy = 0.0;
        for (int i = 0; i < n; i++) {
            double dx = xs.get(i) - meanX;
            double dy = ys.get(i) - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx <= 1e-12 || syy <= 1e-12) {
            return new LinearFit(Double.NaN, Double.NaN);
        }
        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;
        double ssRes = 0.0;
        for (int i = 0; i < n; i++) {
            double pred = intercept + slope * xs.get(i);
            double err = ys.get(i) - pred;
            ssRes += err * err;
        }
        double r2 = 1.0 - (ssRes / syy);
        return new LinearFit(slope, r2);
    }
}
