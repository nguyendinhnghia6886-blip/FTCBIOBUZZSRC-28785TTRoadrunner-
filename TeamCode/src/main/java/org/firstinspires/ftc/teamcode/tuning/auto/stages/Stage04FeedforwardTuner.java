package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Profiles;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;

import org.firstinspires.ftc.teamcode.tuning.AccelerationFit;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator;
import org.firstinspires.ftc.teamcode.tuning.auto.core.VelocityFeedforwardFit;

import java.util.Locale;

/**
 * Giai đoạn 04: Tự động đo trọn bộ Feedforward (kS, kV, kA) 100% trực tiếp trên robot.
 *  - Pha 4A: Ramp điện áp tiến & lùi mượt trong phạm vi FORWARD_DISTANCE_IN -> OLS tính kS, kV.
 *  - Pha 4B: Chạy profile hình thang tiến & lùi với kS/kV vừa đo -> AccelerationFit tính kA.
 */
public final class Stage04FeedforwardTuner implements AutoTuneStage {
    @Override
    public int stageNumber() {
        return 4;
    }

    @Override
    public String shortTitle() {
        return "04 - Tu dong do Feedforward (kS, kV, kA)";
    }

    @Override
    public String preparationHint() {
        return String.format(Locale.US,
                "Can hanh lang trong phia truoc >= %.0f inch (~60-72 in). Robot se tu chay ramp tien-lui do kS/kV roi chay profile do kA.",
                AutoTuneConfig.FORWARD_DISTANCE_IN + 6.0);
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        double inPerTick = ctx.profile.inPerTick;
        if (!(Double.isFinite(inPerTick) && inPerTick > 0.0)) {
            return StageOutcome.fail("inPerTick chua hop le", "Hay chay Buoc 02 truoc.");
        }

        VelocityFeedforwardFit velFit = new VelocityFeedforwardFit(
                inPerTick,
                AutoTuneConfig.RAMP_MIN_VEL_IN_PER_SEC,
                AutoTuneConfig.RAMP_MAX_ACCEL_IN_PER_SEC2,
                AutoTuneConfig.RAMP_MIN_R2,
                AutoTuneConfig.RAMP_MAX_SYMMETRY_DIFF_RATIO
        );

        try {
            // === PHA 4A: Ramp điện áp tiến & lùi đo kS, kV ===
            double maxDistIn = Math.max(30.0, AutoTuneConfig.FORWARD_DISTANCE_IN);
            if (!runRampLeg(ctx, velFit, true, maxDistIn, inPerTick)) {
                return StageOutcome.fail("Da dung giua luot ramp tien", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.70)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }
            if (!runRampLeg(ctx, velFit, false, maxDistIn, inPerTick)) {
                return StageOutcome.fail("Da dung giua luot ramp lui", ctx.safety.getLastTripReason());
            }

            VelocityFeedforwardFit.Result velRes = velFit.fit();
            ctx.profile.feedforwardR2 = velRes.minR2;
            if (!velRes.isValid()) {
                ctx.profile.stage04Feedforward = AutoTuneProfile.StageStatus.FAIL;
                ctx.applyAndSaveProfile("Stage 04A FAIL: " + velRes.rejectionReason);
                return StageOutcome.fail("Khong dat chuan kS/kV", velRes.rejectionReason);
            }

            // Áp dụng tạm kS, kV mới ngay lập tức cho pha 4B (đo kA)
            ctx.profile.kS = velRes.kS;
            ctx.profile.kV = velRes.kV;
            ctx.applyAndSaveProfile("Stage 04A PASS -> dang do kA");

            if (!ctx.sleepSafe(0.80)) {
                return StageOutcome.warn("Da luu kS/kV nhung huy truoc pha kA", ctx.safety.getLastTripReason());
            }

            // === PHA 4B: Chạy profile tiến & lùi đo kA bằng AccelerationFit ===
            AccelerationFit accFit = new AccelerationFit(velRes.kS, velRes.kV, inPerTick);
            if (!runKaProfile(ctx, accFit, velRes.kS, velRes.kV, inPerTick)) {
                ctx.profile.stage04Feedforward = AutoTuneProfile.StageStatus.WARN;
                ctx.applyAndSaveProfile("Stage 04 WARN: da luu kS/kV, dung khi do kA");
                return StageOutcome.warn("Da luu kS/kV nhung dung o pha kA", ctx.safety.getLastTripReason());
            }

            String kaRejection = accFit.rejection();
            if (kaRejection != null) {
                ctx.profile.stage04Feedforward = AutoTuneProfile.StageStatus.WARN;
                String detail = String.format(Locale.US,
                        "kS=%.5f | kV=%.6f (R^2=%.4f) | kA bi tu choi: %s (giu kA cu=%.6f)",
                        velRes.kS, velRes.kV, velRes.minR2, kaRejection, ctx.profile.kA);
                ctx.applyAndSaveProfile("Stage 04 WARN: " + detail);
                return StageOutcome.warn("Da do kS/kV thanh cong, can do lai kA", detail);
            }

            ctx.profile.kA = accFit.estimate();
            ctx.profile.stage04Feedforward = AutoTuneProfile.StageStatus.PASS;
            String detail = String.format(Locale.US,
                    "kS=%.6f | kV=%.6f | kA=%.6f | R^2=%.4f | kV lech=%.1f%% | kA win=%d/%d",
                    ctx.profile.kS, ctx.profile.kV, ctx.profile.kA,
                    velRes.minR2, velRes.kvSymmetryDiffRatio * 100.0,
                    accFit.getForwardWindows(), accFit.getReverseWindows());
            ctx.applyAndSaveProfile("Stage 04 PASS: " + detail);
            return StageOutcome.pass("Tu dong do kS, kV, kA THANH CONG", detail);
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runRampLeg(
            AutoTuneContext ctx,
            VelocityFeedforwardFit fit,
            boolean forwards,
            double maxDistIn,
            double inPerTick
    ) {
        fit.resetContinuity();
        PositionVelocityPair[] initPv = ctx.readWheelPosVels();
        int[] initPos = {initPv[0].position, initPv[1].position, initPv[2].position, initPv[3].position};
        int[] lastPos = initPos.clone();

        double sign = forwards ? 1.0 : -1.0;
        double start = ctx.nowSec();
        double lastTime = start;
        double lastCommandedPower = 0.0;

        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                double now = ctx.nowSec();
                double elapsed = now - start;
                double dt = now - lastTime;
                double voltage = ctx.readVoltage();

                String trip = ctx.safety.check(elapsed, AutoTuneConfig.STAGE_TIMEOUT_SEC, voltage);
                if (trip != null) {
                    return false;
                }

                PositionVelocityPair[] pvs = ctx.readWheelPosVels();
                double avgVelTicks = 0.0;
                for (int i = 0; i < 4; i++) {
                    avgVelTicks += AutoTuneContext.wheelVelocityTicks(pvs[i], lastPos[i], dt);
                    lastPos[i] = pvs[i].position;
                }
                avgVelTicks *= 0.25;

                double traveledTicks = ScaleCalibrationCalculator.forwardTicks(
                        pvs[0].position - initPos[0],
                        pvs[1].position - initPos[1],
                        pvs[2].position - initPos[2],
                        pvs[3].position - initPos[3]
                );
                double traveledIn = Math.abs(traveledTicks) * inPerTick;

                if (dt > 0.0) {
                    fit.addSample(dt, avgVelTicks, lastCommandedPower, voltage, forwards);
                }

                double targetPowerMag = Math.min(AutoTuneConfig.RAMP_MAX_POWER,
                        0.08 + elapsed * AutoTuneConfig.RAMP_RATE_PER_SEC);
                if (traveledIn >= maxDistIn || targetPowerMag >= AutoTuneConfig.RAMP_MAX_POWER) {
                    break;
                }

                double cmd = sign * targetPowerMag;
                ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(cmd, 0.0), 0.0));
                lastCommandedPower = cmd;
                lastTime = now;

                ctx.telemetry.addData("Buoc 04A (kS/kV)", forwards ? "Ramp TIEN..." : "Ramp LUI...");
                ctx.telemetry.addData("Quang duong", "%.1f / %.1f in", traveledIn, maxDistIn);
                ctx.telemetry.addData("Cong suat / Pin", "%.2f / %.2f V", cmd, voltage);
                ctx.telemetry.addData("Mau hop le (T/L)", "%d / %d",
                        fit.getForwardSampleCount(), fit.getReverseSampleCount());
                ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
                ctx.telemetry.update();
                ctx.opMode.sleep(10);
            }
            ctx.stopMotors();
            return true;
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runKaProfile(
            AutoTuneContext ctx,
            AccelerationFit accFit,
            double kS,
            double kV,
            double inPerTick
    ) {
        double dist = Math.max(30.0, AutoTuneConfig.KA_PROFILE_DISTANCE_IN);
        double maxVel = Math.max(18.0, Math.min(45.0, ctx.profile.maxWheelVel));
        double minAccel = Math.min(-20.0, ctx.profile.minProfileAccel);
        double maxAccel = Math.max(25.0, ctx.profile.maxProfileAccel);

        TimeProfile profile = new TimeProfile(
                Profiles.constantProfile(dist, 0.0, maxVel, minAccel, maxAccel).baseProfile);
        MotorFeedforward ff = new MotorFeedforward(kS, kV / inPerTick, ctx.profile.kA / inPerTick);

        for (int leg = 0; leg < 2; leg++) {
            boolean forwards = (leg == 0);
            accFit.resetWindow();

            PositionVelocityPair[] initPv = ctx.readWheelPosVels();
            int[] lastPos = {initPv[0].position, initPv[1].position, initPv[2].position, initPv[3].position};
            double legStart = ctx.nowSec();
            double lastTime = Double.NaN;
            double prevVelTicks = Double.NaN;
            double appliedVolts = Double.NaN;

            try {
                while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                    double now = ctx.nowSec();
                    double elapsed = now - legStart;
                    double voltage = ctx.readVoltage();

                    String trip = ctx.safety.check(elapsed, profile.duration + 4.0, voltage);
                    if (trip != null) {
                        return false;
                    }

                    double dt = Double.isFinite(lastTime) ? (now - lastTime) : 0.0;
                    PositionVelocityPair[] pvs = ctx.readWheelPosVels();
                    double avgVelTicks = 0.0;
                    for (int i = 0; i < 4; i++) {
                        avgVelTicks += AutoTuneContext.wheelVelocityTicks(pvs[i], lastPos[i], dt);
                        lastPos[i] = pvs[i].position;
                    }
                    avgVelTicks *= 0.25;

                    if (Double.isFinite(lastTime)) {
                        accFit.add(dt, prevVelTicks, avgVelTicks, appliedVolts, forwards);
                    }

                    if (elapsed >= profile.duration) {
                        break;
                    }

                    DualNum<Time> target = profile.get(elapsed).drop(1);
                    if (!forwards) {
                        target = target.unaryMinus();
                    }

                    double rawPower = ff.compute(target) / voltage;
                    if (!Double.isFinite(rawPower)) {
                        return false;
                    }
                    double clippedPower = Math.max(-1.0, Math.min(1.0, rawPower));
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(clippedPower, 0.0), 0.0));
                    appliedVolts = Math.abs(rawPower) < 0.98 ? clippedPower * voltage : Double.NaN;

                    lastTime = now;
                    prevVelTicks = avgVelTicks;

                    ctx.telemetry.addData("Buoc 04B (kA)", forwards ? "Profile TIEN..." : "Profile LUI...");
                    ctx.telemetry.addData("Thoi gian", "%.2f / %.2f s", elapsed, profile.duration);
                    ctx.telemetry.addData("Cua so gia toc (T/L)", "%d / %d",
                            accFit.getForwardWindows(), accFit.getReverseWindows());
                    ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
                    ctx.telemetry.update();
                    ctx.opMode.sleep(10);
                }
            } finally {
                ctx.stopMotors();
            }

            if (leg == 0 && !ctx.sleepSafe(0.60)) {
                return false;
            }
        }
        return true;
    }
}
