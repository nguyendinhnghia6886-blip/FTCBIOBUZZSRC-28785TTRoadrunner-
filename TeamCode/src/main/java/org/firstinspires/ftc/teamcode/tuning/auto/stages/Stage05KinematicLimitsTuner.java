package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.KinematicLimitsAnalyzer;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator;

import java.util.Locale;

/**
 * Giai đoạn 05: Tự động đo giới hạn vận tốc & gia tốc an toàn thực tế
 * (maxWheelVel, maxProfileAccel, minProfileAccel, maxAngVel, maxAngAccel),
 * có trừ hao sụt áp pin cuối trận (12.0V) và loại bỏ đoạn trượt bánh.
 */
public final class Stage05KinematicLimitsTuner implements AutoTuneStage {
    @Override
    public int stageNumber() {
        return 5;
    }

    @Override
    public String shortTitle() {
        return "05 - Tu dong do gioi han van toc & gia toc";
    }

    @Override
    public String preparationHint() {
        return String.format(Locale.US,
                "Can hanh lang trong >= %.0f inch phia truoc. Robot se tang toc/phanh tien-lui va xoay nhanh 1 vong de do gioi han an toan.",
                AutoTuneConfig.FORWARD_DISTANCE_IN + 6.0);
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        KinematicLimitsAnalyzer analyzer = new KinematicLimitsAnalyzer(
                ctx.profile.inPerTick,
                ctx.profile.trackWidthTicks,
                ctx.profile.kS,
                ctx.profile.kV,
                ctx.profile.kA,
                AutoTuneConfig.NOMINAL_PLANNING_VOLTAGE,
                AutoTuneConfig.VEL_SAFETY_FACTOR,
                AutoTuneConfig.ACCEL_SAFETY_FACTOR,
                AutoTuneConfig.ANG_VEL_SAFETY_FACTOR,
                AutoTuneConfig.ANG_ACCEL_SAFETY_FACTOR,
                AutoTuneConfig.MAX_WHEEL_SLIP_SPREAD_RATIO
        );

        double maxDist = Math.max(36.0, AutoTuneConfig.FORWARD_DISTANCE_IN - 6.0);
        try {
            // 1. Tăng tốc + hành trình + phanh (Tiến)
            if (!runLinearBurst(ctx, analyzer, true, maxDist)) {
                return StageOutcome.fail("Da dung o luot do toc do tien", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.50)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }
            // 2. Tăng tốc + hành trình + phanh (Lùi về chỗ cũ)
            if (!runLinearBurst(ctx, analyzer, false, maxDist)) {
                return StageOutcome.fail("Da dung o luot do toc do lui", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.50)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }
            // 3. Xoay nhanh ngắn đo maxAngVel & maxAngAccel
            if (!runAngularBurst(ctx, analyzer)) {
                return StageOutcome.fail("Da dung o luot do toc do xoay", ctx.safety.getLastTripReason());
            }

            KinematicLimitsAnalyzer.Result res = analyzer.analyze();
            if (!res.isValid()) {
                ctx.profile.stage05Limits = AutoTuneProfile.StageStatus.FAIL;
                ctx.applyAndSaveProfile("Stage 05 FAIL: " + res.rejectionReason);
                return StageOutcome.fail("Khong tinh duoc gioi han dong hoc", res.rejectionReason);
            }

            ctx.profile.maxWheelVel = res.maxWheelVel;
            ctx.profile.maxProfileAccel = res.maxProfileAccel;
            ctx.profile.minProfileAccel = res.minProfileAccel;
            ctx.profile.maxAngVel = res.maxAngVel;
            ctx.profile.maxAngAccel = res.maxAngAccel;
            ctx.profile.stage05Limits = AutoTuneProfile.StageStatus.PASS;

            String detail = KinematicLimitsAnalyzer.formatSummary(res)
                    + String.format(Locale.US, " (do=%.1f | lyThuyet12V=%.1f | boTruot=%d)",
                    res.measuredCruiseVelInPerSec, res.theoreticalMaxVelInPerSec, res.rejectedSlipSamples);
            ctx.applyAndSaveProfile("Stage 05 PASS: " + detail);
            return StageOutcome.pass("Tu dong do gioi han dong hoc THANH CONG", detail);
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runLinearBurst(
            AutoTuneContext ctx,
            KinematicLimitsAnalyzer analyzer,
            boolean forwards,
            double maxDistIn
    ) {
        analyzer.resetLinearContinuity();
        PositionVelocityPair[] initPv = ctx.readWheelPosVels();
        int[] initPos = {initPv[0].position, initPv[1].position, initPv[2].position, initPv[3].position};
        int[] lastPos = initPos.clone();

        double sign = forwards ? 1.0 : -1.0;
        double start = ctx.nowSec();
        double lastTime = start;
        boolean braking = false;
        double brakeStart = 0.0;

        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                double now = ctx.nowSec();
                double elapsed = now - start;
                double dt = now - lastTime;
                String trip = ctx.safety.check(elapsed, 6.0, ctx.readVoltage());
                if (trip != null) {
                    return false;
                }

                PositionVelocityPair[] pvs = ctx.readWheelPosVels();
                double[] vels = new double[4];
                for (int i = 0; i < 4; i++) {
                    vels[i] = AutoTuneContext.wheelVelocityTicks(pvs[i], lastPos[i], dt);
                    lastPos[i] = pvs[i].position;
                }
                if (dt > 0.0) {
                    analyzer.addLinearSample(dt, vels[0], vels[1], vels[2], vels[3]);
                }

                double traveledIn = Math.abs(ScaleCalibrationCalculator.forwardTicks(
                        pvs[0].position - initPos[0],
                        pvs[1].position - initPos[1],
                        pvs[2].position - initPos[2],
                        pvs[3].position - initPos[3]
                )) * ctx.profile.inPerTick;

                if (!braking && (traveledIn >= maxDistIn * 0.72 || elapsed >= 1.8)) {
                    braking = true;
                    brakeStart = now;
                    ctx.stopMotors();
                } else if (!braking) {
                    double ramp = Math.min(1.0, elapsed / 0.25);
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(
                            new Vector2d(sign * AutoTuneConfig.LIMITS_TEST_POWER * ramp, 0.0), 0.0));
                } else if (now - brakeStart >= 0.45) {
                    break;
                }

                lastTime = now;
                ctx.telemetry.addData("Buoc 05", forwards ? "Do toc do/gia toc TIEN..." : "Do toc do/gia toc LUI...");
                ctx.telemetry.addData("Quang duong", "%.1f / %.1f in (%s)", traveledIn, maxDistIn,
                        braking ? "DANG PHANH" : "TANG TOC");
                ctx.telemetry.update();
                ctx.opMode.sleep(10);
            }
            ctx.stopMotors();
            return true;
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runAngularBurst(AutoTuneContext ctx, KinematicLimitsAnalyzer analyzer) {
        analyzer.resetAngularContinuity();
        double start = ctx.nowSec();
        double lastTime = start;
        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                double now = ctx.nowSec();
                double elapsed = now - start;
                double dt = now - lastTime;
                String trip = ctx.safety.check(elapsed, 4.0, ctx.readVoltage());
                if (trip != null) {
                    return false;
                }
                double omega = ctx.readYawRateRadPerSec();
                if (dt > 0.0) {
                    analyzer.addAngularSample(dt, omega);
                }

                if (elapsed < 1.1) {
                    double ramp = Math.min(1.0, elapsed / 0.25);
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(
                            new Vector2d(0.0, 0.0), AutoTuneConfig.LIMITS_ANG_TEST_POWER * ramp));
                } else if (elapsed < 1.55) {
                    ctx.stopMotors();
                } else {
                    break;
                }
                lastTime = now;
                ctx.telemetry.addData("Buoc 05", "Do toc do/gia toc XOAY...");
                ctx.telemetry.addData("Omega IMU", "%.2f rad/s", omega);
                ctx.telemetry.update();
                ctx.opMode.sleep(10);
            }
            ctx.stopMotors();
            return true;
        } finally {
            ctx.stopMotors();
        }
    }
}
