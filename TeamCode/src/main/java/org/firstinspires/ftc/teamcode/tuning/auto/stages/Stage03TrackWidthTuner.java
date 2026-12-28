package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackWidthFit;

import java.util.Locale;

/**
 * Giai đoạn 03: Tự động đo trackWidthTicks 100% trên robot bằng cách xoay mượt
 * 2 chiều CCW và CW rồi hồi quy OLS theo góc IMU đã unwrap liên tục.
 */
public final class Stage03TrackWidthTuner implements AutoTuneStage {
    @Override
    public int stageNumber() {
        return 3;
    }

    @Override
    public String shortTitle() {
        return "03 - Tu dong do trackWidthTicks";
    }

    @Override
    public String preparationHint() {
        return "Dat robot o vi tri trong xung quanh >= 24 inch de xoay tai cho 2 chieu (CCW va CW).";
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        TrackWidthFit fit = new TrackWidthFit(
                AutoTuneConfig.TRACK_WIDTH_MIN_R2,
                AutoTuneConfig.TRACK_WIDTH_MAX_DIFF_RATIO
        );
        double targetRad = Math.max(Math.PI, AutoTuneConfig.TRACK_WIDTH_TARGET_TURNS * 2.0 * Math.PI);

        try {
            if (!runSpinLeg(ctx, fit, true, targetRad)) {
                return StageOutcome.fail("Da dung giua luot xoay trai (CCW)", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.60)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }
            if (!runSpinLeg(ctx, fit, false, targetRad)) {
                return StageOutcome.fail("Da dung giua luot xoay phai (CW)", ctx.safety.getLastTripReason());
            }

            TrackWidthFit.Result res = fit.fit();
            ctx.profile.trackWidthR2 = res.minR2;
            if (!res.isValid()) {
                ctx.profile.stage03TrackWidth = AutoTuneProfile.StageStatus.FAIL;
                ctx.applyAndSaveProfile("Stage 03 FAIL: " + res.rejectionReason);
                return StageOutcome.fail("Khong dat chuan trackWidthTicks", res.rejectionReason);
            }

            ctx.profile.trackWidthTicks = res.trackWidthTicks;
            ctx.profile.stage03TrackWidth = AutoTuneProfile.StageStatus.PASS;
            String detail = String.format(Locale.US,
                    "trackWidthTicks=%.4f (%.2f in) | CCW=%.1f CW=%.1f | R^2=%.4f | lech=%.1f%%",
                    res.trackWidthTicks,
                    res.trackWidthTicks * ctx.profile.inPerTick,
                    res.ccwEstimate, res.cwEstimate, res.minR2, res.symmetryDiffRatio * 100.0);
            ctx.applyAndSaveProfile("Stage 03 PASS: " + detail);
            return StageOutcome.pass("Tu dong do trackWidthTicks THANH CONG", detail);
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runSpinLeg(AutoTuneContext ctx, TrackWidthFit fit, boolean ccw, double targetRad) {
        fit.startLeg(ccw);
        double start = ctx.nowSec();
        double sign = ccw ? 1.0 : -1.0;

        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                double elapsed = ctx.nowSec() - start;
                String trip = ctx.safety.check(elapsed, AutoTuneConfig.STAGE_TIMEOUT_SEC, ctx.readVoltage());
                if (trip != null) {
                    return false;
                }

                int[] pos = ctx.readWheelPositions();
                double yawRad = ctx.readYawRad();
                fit.addSample(ccw, yawRad, pos[0], pos[1], pos[2], pos[3]);

                double turnedRad = Math.abs(fit.getUnwrappedYawRad(ccw));
                if (turnedRad >= targetRad) {
                    break;
                }

                // Ramp lên trong 0.5s đầu và giảm nhẹ ở 20% cuối để tránh giật trượt bánh
                double rampUp = Math.min(1.0, elapsed / 0.5);
                double remaining = targetRad - turnedRad;
                double rampDown = Math.min(1.0, Math.max(0.55, remaining / (0.20 * targetRad)));
                double cmd = sign * AutoTuneConfig.TRACK_WIDTH_POWER * Math.min(rampUp, rampDown);
                ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), cmd));

                ctx.telemetry.addData("Buoc 03", ccw ? "Dang xoay trai (CCW)..." : "Dang xoay phai (CW)...");
                ctx.telemetry.addData("Goc da xoay", "%.1f / %.1f deg",
                        Math.toDegrees(turnedRad), Math.toDegrees(targetRad));
                ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
                ctx.telemetry.update();
                ctx.opMode.sleep(15);
            }
            ctx.stopMotors();
            return true;
        } finally {
            ctx.stopMotors();
        }
    }
}
