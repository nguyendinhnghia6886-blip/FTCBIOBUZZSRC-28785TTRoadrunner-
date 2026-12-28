package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.FeedbackGainOptimizer;
import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackingMetrics;

import java.util.Locale;

/**
 * Giai đoạn 06: Tự động tối ưu Feedback Gains (headingGain -> axialGain -> lateralGain,
 * tự kích hoạt *VelGain chỉ khi còn vọt lố/rung, đo riêng reverseLateralGain & reverseHeadingGain)
 * và chạy bài Kiểm chứng tổng hợp (Validation Spline) chấm điểm PASS/WARN/FAIL.
 */
public final class Stage06FeedbackAndValidationTuner implements AutoTuneStage {
    private static final double[] HEADING_COARSE_GRID = {0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0};
    private static final double[] LINEAR_COARSE_GRID = {0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0};
    private static final double[] VEL_GAIN_CANDIDATES = {0.15, 0.35, 0.60};
    private static final double[] REVERSE_BONUS_CANDIDATES = {0.5, 1.0, 1.5, 2.0};

    private enum Axis {
        AXIAL,
        LATERAL,
        HEADING
    }

    @Override
    public int stageNumber() {
        return 6;
    }

    @Override
    public String shortTitle() {
        return "06 - Tu dong tune Feedback Gains & Kiem chung";
    }

    @Override
    public String preparationHint() {
        return String.format(Locale.US,
                "Can khoang trong ~60x60 inch (tien %.0f in, strafe trai %.0f in, xoay 90 deg, spline chu S). Bam B bat cu luc nao de E-STOP.",
                AutoTuneConfig.FEEDBACK_FORWARD_DIST_IN, AutoTuneConfig.FEEDBACK_LATERAL_DIST_IN);
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        try {
            // === 6A: Heading Gain (+ conditional headingVelGain) ===
            double turnRad = Math.toRadians(AutoTuneConfig.FEEDBACK_TURN_DEG);
            FeedbackGainOptimizer.AxisOptimizationResult headingRes = FeedbackGainOptimizer.optimizeAxis(
                    HEADING_COARSE_GRID,
                    AutoTuneConfig.MAX_POSITION_GAIN,
                    AutoTuneConfig.OVERSHOOT_VEL_TRIGGER_DEG,
                    AutoTuneConfig.OSCILLATION_VEL_TRIGGER,
                    VEL_GAIN_CANDIDATES,
                    AutoTuneConfig.MAX_VEL_GAIN,
                    g -> runHeadingTrial(ctx, g, 0.0, turnRad),
                    (bestG, kd) -> runHeadingTrial(ctx, bestG, kd, turnRad)
            );
            if (ctx.safety.isEmergencyStopPressed()) {
                return StageOutcome.fail("Da dung khan cap o buoc 6A (Heading)", ctx.safety.getLastTripReason());
            }
            ctx.profile.headingGain = headingRes.positionGain;
            ctx.profile.headingVelGain = headingRes.velocityGain;
            ctx.applyAndSaveProfile("Stage 06A Heading xong");

            // === 6B: Axial Gain (+ conditional axialVelGain) ===
            double fwdDist = AutoTuneConfig.FEEDBACK_FORWARD_DIST_IN;
            FeedbackGainOptimizer.AxisOptimizationResult axialRes = FeedbackGainOptimizer.optimizeAxis(
                    LINEAR_COARSE_GRID,
                    AutoTuneConfig.MAX_POSITION_GAIN,
                    AutoTuneConfig.OVERSHOOT_VEL_TRIGGER_IN,
                    AutoTuneConfig.OSCILLATION_VEL_TRIGGER,
                    VEL_GAIN_CANDIDATES,
                    AutoTuneConfig.MAX_VEL_GAIN,
                    g -> runAxialTrial(ctx, g, 0.0, fwdDist),
                    (bestG, kd) -> runAxialTrial(ctx, bestG, kd, fwdDist)
            );
            if (ctx.safety.isEmergencyStopPressed()) {
                return StageOutcome.fail("Da dung khan cap o buoc 6B (Axial)", ctx.safety.getLastTripReason());
            }
            ctx.profile.axialGain = axialRes.positionGain;
            ctx.profile.axialVelGain = axialRes.velocityGain;
            ctx.applyAndSaveProfile("Stage 06B Axial xong");

            // === 6C: Lateral Gain (+ conditional lateralVelGain) ===
            AutoTuneContext.PromptChoice latPrompt = ctx.awaitReadyWithManualDrive(
                    "Buoc 06C - Tune Lateral Gain (Strafe)",
                    String.format(Locale.US, "Da xong Heading=%.2f & Axial=%.2f. Dam bao ben TRAI trong >= %.0f in roi bam A.",
                            ctx.profile.headingGain, ctx.profile.axialGain, AutoTuneConfig.FEEDBACK_LATERAL_DIST_IN + 8.0),
                    true
            );
            if (latPrompt == AutoTuneContext.PromptChoice.ABORT) {
                return StageOutcome.warn("Da luu Heading/Axial, dung truoc Lateral", "Nguoi dung huy.");
            }
            if (latPrompt == AutoTuneContext.PromptChoice.CONFIRM) {
                double latDist = AutoTuneConfig.FEEDBACK_LATERAL_DIST_IN;
                FeedbackGainOptimizer.AxisOptimizationResult lateralRes = FeedbackGainOptimizer.optimizeAxis(
                        LINEAR_COARSE_GRID,
                        AutoTuneConfig.MAX_POSITION_GAIN,
                        AutoTuneConfig.OVERSHOOT_VEL_TRIGGER_IN,
                        AutoTuneConfig.OSCILLATION_VEL_TRIGGER,
                        VEL_GAIN_CANDIDATES,
                        AutoTuneConfig.MAX_VEL_GAIN,
                        g -> runLateralTrial(ctx, g, 0.0, latDist),
                        (bestG, kd) -> runLateralTrial(ctx, bestG, kd, latDist)
                );
                if (ctx.safety.isEmergencyStopPressed()) {
                    return StageOutcome.fail("Da dung khan cap o buoc 6C (Lateral)", ctx.safety.getLastTripReason());
                }
                ctx.profile.lateralGain = lateralRes.positionGain;
                ctx.profile.lateralVelGain = lateralRes.velocityGain;
                ctx.applyAndSaveProfile("Stage 06C Lateral xong");
            }

            // === 6D: Kiểm tra & bù độ lệch khi đi lùi (reverseLateralGain & reverseHeadingGain) ===
            double[] revBaseline = measureForwardVsReverseSplit(ctx, fwdDist, 0.0, 0.0);
            if (ctx.safety.isEmergencyStopPressed()) {
                return StageOutcome.warn("Da luu 3 gains chinh, dung truoc bu di lui", ctx.safety.getLastTripReason());
            }
            double revLat = FeedbackGainOptimizer.optimizeReverseBonus(
                    revBaseline[0], revBaseline[1],
                    AutoTuneConfig.REVERSE_BIAS_TRIGGER_RATIO,
                    REVERSE_BONUS_CANDIDATES,
                    AutoTuneConfig.MAX_REVERSE_GAIN,
                    g -> runReverseOnlyMetrics(ctx, fwdDist, g, 0.0, Axis.LATERAL)
            );
            double revHead = FeedbackGainOptimizer.optimizeReverseBonus(
                    revBaseline[2], revBaseline[3],
                    AutoTuneConfig.REVERSE_BIAS_TRIGGER_RATIO,
                    REVERSE_BONUS_CANDIDATES,
                    AutoTuneConfig.MAX_REVERSE_GAIN,
                    g -> runReverseOnlyMetrics(ctx, fwdDist, revLat, g, Axis.HEADING)
            );
            ctx.profile.reverseLateralGain = revLat;
            ctx.profile.reverseHeadingGain = revHead;
            ctx.applyAndSaveProfile("Stage 06D Reverse compensation xong");

            // === 6E: Kiểm chứng tổng hợp (Validation Spline chữ S gọn trong 60x60 in) ===
            AutoTuneContext.PromptChoice valPrompt = ctx.awaitReadyWithManualDrive(
                    "Buoc 06E - Kiem chung tong hop (Validation Spline)",
                    String.format(Locale.US, "Dat robot tai vach xuat phat (trong %.0f in phia truoc, %.0f in ben trai). Bam A de cham diem!",
                            2.0 * AutoTuneConfig.VALIDATION_SPLINE_X_IN + 8.0, AutoTuneConfig.VALIDATION_SPLINE_Y_IN + 8.0),
                    false
            );
            if (valPrompt != AutoTuneContext.PromptChoice.CONFIRM) {
                ctx.profile.stage06Feedback = AutoTuneProfile.StageStatus.WARN;
                ctx.applyAndSaveProfile("Stage 06 WARN: bo qua validation");
                return StageOutcome.warn("Da luu Feedback Gains nhung chua chay kiem chung",
                        formatGainsSummary(ctx.profile));
            }

            ValidationReport val = runValidationSuite(ctx);
            ctx.profile.validationAxialRmsIn = val.axialRmsIn;
            ctx.profile.validationLateralRmsIn = val.lateralRmsIn;
            ctx.profile.validationHeadingRmsDeg = val.headingRmsDeg;
            ctx.profile.stage06Feedback = val.status;

            String detail = formatGainsSummary(ctx.profile) + "\n" + val.summary();
            ctx.applyAndSaveProfile("Stage 06 " + val.status + ": " + val.summary());

            if (val.status == AutoTuneProfile.StageStatus.PASS) {
                return StageOutcome.pass("Hoan tat Feedback Gains & Kiem chung PASS!", detail);
            } else if (val.status == AutoTuneProfile.StageStatus.WARN) {
                return StageOutcome.warn("Hoan tat Feedback Gains (Kiem chung WARN)", detail);
            } else {
                return StageOutcome.fail("Kiem chung FAIL - can xem lai thong so", detail);
            }
        } finally {
            ctx.stopMotors();
        }
    }

    private TrackingMetrics.Snapshot runHeadingTrial(
            AutoTuneContext ctx, double headingGain, double headingVelGain, double turnRad) {
        MecanumDrive.PARAMS.headingGain = headingGain;
        MecanumDrive.PARAMS.headingVelGain = headingVelGain;
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .turn(turnRad)
                .turn(-turnRad)
                .build();

        return executeTrial(ctx, action, Axis.HEADING,
                String.format(Locale.US, "6A Heading: kP=%.2f kV=%.2f", headingGain, headingVelGain));
    }

    private TrackingMetrics.Snapshot runAxialTrial(
            AutoTuneContext ctx, double axialGain, double axialVelGain, double distIn) {
        MecanumDrive.PARAMS.axialGain = axialGain;
        MecanumDrive.PARAMS.axialVelGain = axialVelGain;
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .lineToX(distIn)
                .lineToX(0.0)
                .build();

        return executeTrial(ctx, action, Axis.AXIAL,
                String.format(Locale.US, "6B Axial: kP=%.2f kV=%.2f", axialGain, axialVelGain));
    }

    private TrackingMetrics.Snapshot runLateralTrial(
            AutoTuneContext ctx, double lateralGain, double lateralVelGain, double distIn) {
        MecanumDrive.PARAMS.lateralGain = lateralGain;
        MecanumDrive.PARAMS.lateralVelGain = lateralVelGain;
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .strafeTo(new Vector2d(0.0, distIn))
                .strafeTo(new Vector2d(0.0, 0.0))
                .build();

        return executeTrial(ctx, action, Axis.LATERAL,
                String.format(Locale.US, "6C Lateral: kP=%.2f kV=%.2f", lateralGain, lateralVelGain));
    }

    /**
     * Trả về [fwdLatRms, revLatRms, fwdHeadRmsDeg, revHeadRmsDeg].
     */
    private double[] measureForwardVsReverseSplit(
            AutoTuneContext ctx, double distIn, double revLatGain, double revHeadGain) {
        MecanumDrive.PARAMS.reverseLateralGain = revLatGain;
        MecanumDrive.PARAMS.reverseHeadingGain = revHeadGain;
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        TrackingMetrics fwdLat = new TrackingMetrics(0.25);
        TrackingMetrics revLat = new TrackingMetrics(0.25);
        TrackingMetrics fwdHead = new TrackingMetrics(1.0);
        TrackingMetrics revHead = new TrackingMetrics(1.0);

        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .lineToX(distIn)
                .lineToX(0.0)
                .build();

        ctx.runObservableAction(action, AutoTuneConfig.STAGE_TIMEOUT_SEC, (dt, sample) -> {
            double latErr = sample.poseError.position.y;
            double headErrDeg = Math.toDegrees(sample.poseError.heading.toDouble());
            if (sample.reverseLeg) {
                revLat.addSample(dt, latErr, 0.0, sample.maxAbsPower);
                revHead.addSample(dt, headErrDeg, 0.0, sample.maxAbsPower);
            } else {
                fwdLat.addSample(dt, latErr, 0.0, sample.maxAbsPower);
                fwdHead.addSample(dt, headErrDeg, 0.0, sample.maxAbsPower);
            }
            ctx.telemetry.addData("6D Reverse Check", "revLat=%.2f revHead=%.2f", revLatGain, revHeadGain);
            ctx.telemetry.update();
            return checkTrackingSafety(sample);
        });
        ctx.sleepSafe(0.35);

        return new double[]{
                fwdLat.finish().rmsError,
                revLat.finish().rmsError,
                fwdHead.finish().rmsError,
                revHead.finish().rmsError
        };
    }

    private TrackingMetrics.Snapshot runReverseOnlyMetrics(
            AutoTuneContext ctx, double distIn, double revLatGain, double revHeadGain, Axis axis) {
        MecanumDrive.PARAMS.reverseLateralGain = revLatGain;
        MecanumDrive.PARAMS.reverseHeadingGain = revHeadGain;
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        TrackingMetrics metrics = new TrackingMetrics(axis == Axis.HEADING ? 1.0 : 0.25);
        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .lineToX(distIn)
                .lineToX(0.0)
                .build();

        String abort = ctx.runObservableAction(action, AutoTuneConfig.STAGE_TIMEOUT_SEC, (dt, sample) -> {
            if (sample.reverseLeg) {
                double err = axis == Axis.HEADING
                        ? Math.toDegrees(sample.poseError.heading.toDouble())
                        : sample.poseError.position.y;
                metrics.addSample(dt, err, 0.0, sample.maxAbsPower);
            }
            ctx.telemetry.addData("6D Reverse Tune", "revLat=%.2f revHead=%.2f", revLatGain, revHeadGain);
            ctx.telemetry.update();
            return checkTrackingSafety(sample);
        });
        if (abort != null) {
            metrics.markAborted(abort);
        }
        ctx.sleepSafe(0.35);
        return metrics.finish();
    }

    private TrackingMetrics.Snapshot executeTrial(
            AutoTuneContext ctx, Action action, Axis axis, String label) {
        TrackingMetrics metrics = new TrackingMetrics(axis == Axis.HEADING ? 1.0 : 0.25);
        String abort = ctx.runObservableAction(action, AutoTuneConfig.STAGE_TIMEOUT_SEC, (dt, sample) -> {
            double err;
            if (axis == Axis.AXIAL) {
                err = sample.poseError.position.x;
            } else if (axis == Axis.LATERAL) {
                err = sample.poseError.position.y;
            } else {
                err = Math.toDegrees(sample.poseError.heading.toDouble());
            }
            // Overshoot xấp xỉ: độ lệch ngược dấu khi đã gần cuối quỹ đạo hoặc vượt mục tiêu
            double overshoot = err < 0.0 ? -err : 0.0;
            metrics.addSample(dt, err, overshoot, sample.maxAbsPower);

            ctx.telemetry.addData("Buoc 06", label);
            ctx.telemetry.addData("Sai so hien tai", "%.2f", err);
            ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
            ctx.telemetry.update();

            return checkTrackingSafety(sample);
        });
        if (abort != null) {
            metrics.markAborted(abort);
        }
        ctx.sleepSafe(0.40);
        return metrics.finish();
    }

    private String checkTrackingSafety(MecanumDrive.LastControlSample sample) {
        double posErr = Math.hypot(sample.poseError.position.x, sample.poseError.position.y);
        double headErrDeg = Math.abs(Math.toDegrees(sample.poseError.heading.toDouble()));
        if (posErr > AutoTuneConfig.MAX_TRACKING_ERROR_ABORT_IN) {
            return String.format(Locale.US, "Sai so vi tri qua lon (%.1f in > %.1f in)",
                    posErr, AutoTuneConfig.MAX_TRACKING_ERROR_ABORT_IN);
        }
        if (headErrDeg > AutoTuneConfig.MAX_HEADING_ERROR_ABORT_DEG) {
            return String.format(Locale.US, "Sai so goc qua lon (%.1f deg > %.1f deg)",
                    headErrDeg, AutoTuneConfig.MAX_HEADING_ERROR_ABORT_DEG);
        }
        return null;
    }

    private static final class ValidationReport {
        final double axialRmsIn;
        final double lateralRmsIn;
        final double headingRmsDeg;
        final double maxPosErrIn;
        final double maxHeadErrDeg;
        final boolean aborted;
        final String abortReason;
        final AutoTuneProfile.StageStatus status;

        ValidationReport(
                double axialRmsIn, double lateralRmsIn, double headingRmsDeg,
                double maxPosErrIn, double maxHeadErrDeg,
                boolean aborted, String abortReason, AutoTuneProfile.StageStatus status
        ) {
            this.axialRmsIn = axialRmsIn;
            this.lateralRmsIn = lateralRmsIn;
            this.headingRmsDeg = headingRmsDeg;
            this.maxPosErrIn = maxPosErrIn;
            this.maxHeadErrDeg = maxHeadErrDeg;
            this.aborted = aborted;
            this.abortReason = abortReason;
            this.status = status;
        }

        String summary() {
            if (aborted) {
                return "Validation ABORT: " + abortReason;
            }
            return String.format(Locale.US,
                    "Validation %s | RMS(X=%.2fin, Y=%.2fin, H=%.2fdeg) | Max(Pos=%.2fin, H=%.1fdeg)",
                    status, axialRmsIn, lateralRmsIn, headingRmsDeg, maxPosErrIn, maxHeadErrDeg);
        }
    }

    private ValidationReport runValidationSuite(AutoTuneContext ctx) {
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        double sx = AutoTuneConfig.VALIDATION_SPLINE_X_IN;
        double sy = AutoTuneConfig.VALIDATION_SPLINE_Y_IN;

        // Quỹ đạo kiểm chứng hình chữ S gọn trong khoảng trống 48x24 inch + xoay kiểm chứng
        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .splineTo(new Vector2d(sx, sy), 0.0)
                .splineTo(new Vector2d(2.0 * sx, 0.0), 0.0)
                .turn(Math.PI / 2.0)
                .turn(-Math.PI / 2.0)
                .lineToX(0.0)
                .build();

        TrackingMetrics ax = new TrackingMetrics(0.25);
        TrackingMetrics lat = new TrackingMetrics(0.25);
        TrackingMetrics head = new TrackingMetrics(1.0);
        final double[] maxPos = {0.0};
        final double[] maxHead = {0.0};

        String abort = ctx.runObservableAction(action, AutoTuneConfig.STAGE_TIMEOUT_SEC * 1.5, (dt, sample) -> {
            double ex = sample.poseError.position.x;
            double ey = sample.poseError.position.y;
            double ehDeg = Math.toDegrees(sample.poseError.heading.toDouble());

            ax.addSample(dt, ex, 0.0, sample.maxAbsPower);
            lat.addSample(dt, ey, 0.0, sample.maxAbsPower);
            head.addSample(dt, ehDeg, 0.0, sample.maxAbsPower);
            maxPos[0] = Math.max(maxPos[0], Math.hypot(ex, ey));
            maxHead[0] = Math.max(maxHead[0], Math.abs(ehDeg));

            ctx.telemetry.addData("Buoc 06E", "Dang chay quy dao kiem chung (Spline + Turn + Return)...");
            ctx.telemetry.addData("Sai so (X/Y/H)", "%.2fin / %.2fin / %.1fdeg", ex, ey, ehDeg);
            ctx.telemetry.update();
            return checkTrackingSafety(sample);
        });

        TrackingMetrics.Snapshot axS = ax.finish();
        TrackingMetrics.Snapshot latS = lat.finish();
        TrackingMetrics.Snapshot headS = head.finish();

        if (abort != null || !Double.isFinite(axS.rmsError)) {
            return new ValidationReport(axS.rmsError, latS.rmsError, headS.rmsError,
                    maxPos[0], maxHead[0], true, abort == null ? "Thieu mau" : abort,
                    AutoTuneProfile.StageStatus.FAIL);
        }

        double worstLinRms = Math.max(axS.rmsError, latS.rmsError);
        AutoTuneProfile.StageStatus status;
        if (worstLinRms <= AutoTuneConfig.VALIDATION_PASS_RMS_IN
                && headS.rmsError <= AutoTuneConfig.VALIDATION_PASS_HEADING_DEG) {
            status = AutoTuneProfile.StageStatus.PASS;
        } else if (worstLinRms <= AutoTuneConfig.VALIDATION_WARN_RMS_IN
                && headS.rmsError <= AutoTuneConfig.VALIDATION_WARN_HEADING_DEG) {
            status = AutoTuneProfile.StageStatus.WARN;
        } else {
            status = AutoTuneProfile.StageStatus.FAIL;
        }
        return new ValidationReport(axS.rmsError, latS.rmsError, headS.rmsError,
                maxPos[0], maxHead[0], false, "", status);
    }

    private static String formatGainsSummary(AutoTuneProfile p) {
        return String.format(Locale.US,
                "axial=%.2f (v=%.2f) | lateral=%.2f (v=%.2f) | heading=%.2f (v=%.2f) | revLat=%.2f revHead=%.2f",
                p.axialGain, p.axialVelGain, p.lateralGain, p.lateralVelGain,
                p.headingGain, p.headingVelGain, p.reverseLateralGain, p.reverseHeadingGain);
    }
}
