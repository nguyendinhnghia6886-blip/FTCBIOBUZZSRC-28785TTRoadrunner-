package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator;
import org.firstinspires.ftc.teamcode.tuning.auto.core.StraightLineDriftCalibrator;
import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackWidthFit;

import java.util.Locale;

/**
 * Giai đoạn 07: Tự động sửa lệch đường thẳng khi "đồ thị đẹp nhưng ngoài sân vẫn lệch".
 *
 *  - Pha 7A (100% Tự động từ cảm biến):
 *      Chạy thẳng tiến-lùi (và tùy chọn strafe) để tự cân bằng tốc độ 4 bánh
 *      (leftFrontTrim..rightFrontTrim), tự bù kéo xoay góc (forward/reverse/strafeYawTrim)
 *      và tự kích hoạt khâu tích phân chống lệch góc tĩnh (headingIGain).
 *  - Pha 7B (Vòng lặp học lặp ILC từ sai số thực tế ngoài sân):
 *      Robot tự chạy thẳng tới vạch đích 48 inch rồi dừng. Nếu ngoài sân vẫn bị lệch trái/phải
 *      hoặc lố/thiếu khoảng cách dù đồ thị đẹp, người dùng chỉ nhập độ lệch bằng D-pad ->
 *      hệ thống tự cập nhật forwardLateralDriftRatio/reverseLateralDriftRatio + inPerTick,
 *      đồng bộ cả DriveLocalizer lẫn FollowTrajectoryAction rồi chạy kiểm chứng lại ngay!
 */
public final class Stage07StraightLineAlignment implements AutoTuneStage {
    private static final int MAX_FIELD_ITERATIONS = 5;

    private static final class FieldMeasurementInput {
        final double lateralErrIn; // + = lệch sang TRÁI, - = lệch sang PHẢI
        final double distErrIn;    // + = đi LỐ, - = đi THIẾU
        final double headingErrDeg; // + = đầu quay sang TRÁI, - = PHẢI
        final boolean donePerfect;
        final boolean cancelled;

        FieldMeasurementInput(double lateralErrIn, double distErrIn, double headingErrDeg,
                              boolean donePerfect, boolean cancelled) {
            this.lateralErrIn = lateralErrIn;
            this.distErrIn = distErrIn;
            this.headingErrDeg = headingErrDeg;
            this.donePerfect = donePerfect;
            this.cancelled = cancelled;
        }
    }

    @Override
    public int stageNumber() {
        return 7;
    }

    @Override
    public String shortTitle() {
        return "07 - Tu dong sua lech duong thang (Straight-Line Fix)";
    }

    @Override
    public String preparationHint() {
        return String.format(Locale.US,
                "Dat robot sat vach bang dinh thang (trong >= %.0f in phia truoc). Pha 7A tu can bang 4 banh & IMU; Pha 7B sua lech thuc te ngoai san.",
                AutoTuneConfig.STRAIGHT_TEST_DISTANCE_IN + 10.0);
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        double distIn = Math.max(24.0, AutoTuneConfig.STRAIGHT_TEST_DISTANCE_IN);
        StraightLineDriftCalibrator calibrator = new StraightLineDriftCalibrator();

        try {
            // === PHA 7A: 100% Tự động cân bằng 4 bánh & bù kéo xoay IMU ===
            if (!runOpenLoopStraightLeg(ctx, calibrator, true, distIn)) {
                return StageOutcome.fail("Da dung giua Pha 7A (luot tien)", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.50)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }
            if (!runOpenLoopStraightLeg(ctx, calibrator, false, distIn)) {
                return StageOutcome.fail("Da dung giua Pha 7A (luot lui)", ctx.safety.getLastTripReason());
            }
            if (!ctx.sleepSafe(0.50)) {
                return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
            }

            // Đo sai số góc tĩnh còn lại khi chạy closed-loop
            double residualHeadingDeg = measureClosedLoopHeadingBiasDeg(ctx, distIn);
            if (ctx.safety.isEmergencyStopPressed()) {
                return StageOutcome.fail("Da dung giua Pha 7A (closed-loop check)", ctx.safety.getLastTripReason());
            }

            // Tùy chọn chạy thêm lượt strafe để đo strafeYawTrim
            AutoTuneContext.PromptChoice strafeChoice = ctx.awaitReadyWithManualDrive(
                    "Buoc 7A-Strafe: Bu xoay goc khi di ngang",
                    String.format(Locale.US, "Dam bao ben TRAI trong >= %.0f in. Bam A de tu do strafeYawTrim, hoac Y de bo qua.",
                            AutoTuneConfig.STRAIGHT_STRAFE_DISTANCE_IN + 8.0),
                    true
            );
            if (strafeChoice == AutoTuneContext.PromptChoice.ABORT) {
                return StageOutcome.fail("Da huy o Buoc 07", "Nguoi dung huy.");
            }
            if (strafeChoice == AutoTuneContext.PromptChoice.CONFIRM) {
                if (!runOpenLoopStrafeLeg(ctx, calibrator, AutoTuneConfig.STRAIGHT_STRAFE_DISTANCE_IN)) {
                    return StageOutcome.fail("Da dung giua luot strafe 7A", ctx.safety.getLastTripReason());
                }
            }

            double[] curTrims = {
                    ctx.profile.leftFrontTrim,
                    ctx.profile.leftBackTrim,
                    ctx.profile.rightBackTrim,
                    ctx.profile.rightFrontTrim
            };
            StraightLineDriftCalibrator.SensorRunSummary sensorSummary = calibrator.computeSensorCorrections(
                    curTrims,
                    ctx.profile.forwardYawTrim,
                    ctx.profile.reverseYawTrim,
                    ctx.profile.strafeYawTrim,
                    ctx.profile.headingIGain,
                    residualHeadingDeg
            );

            ctx.profile.leftFrontTrim = sensorSummary.wheelTrims[0];
            ctx.profile.leftBackTrim = sensorSummary.wheelTrims[1];
            ctx.profile.rightBackTrim = sensorSummary.wheelTrims[2];
            ctx.profile.rightFrontTrim = sensorSummary.wheelTrims[3];
            ctx.profile.forwardYawTrim = sensorSummary.forwardYawTrim;
            ctx.profile.reverseYawTrim = sensorSummary.reverseYawTrim;
            ctx.profile.strafeYawTrim = sensorSummary.strafeYawTrim;
            ctx.profile.headingIGain = sensorSummary.suggestedHeadingIGain;
            ctx.applyAndSaveProfile("Stage 07A xong: " + sensorSummary.summary);

            // === PHA 7B: Vòng lặp tự sửa lệch thực tế ngoài sân (Tiến thẳng) ===
            String fwdLoopNote = runFieldAlignmentLoop(ctx, true, distIn);
            if (fwdLoopNote == null) {
                ctx.profile.stage07StraightAlign = AutoTuneProfile.StageStatus.WARN;
                ctx.applyAndSaveProfile("Stage 07 WARN: da xong 7A, dung o 7B");
                return StageOutcome.warn("Da luu can bang 4 banh & IMU (7A), dung truoc khi xong 7B",
                        sensorSummary.summary);
            }

            // === PHA 7C: Tùy chọn căn chỉnh thêm lượt đi lùi ===
            AutoTuneContext.PromptChoice revChoice = ctx.awaitReadyWithManualDrive(
                    "Buoc 7C (Tuy chon): Sua lech thuc te khi DI LUI",
                    String.format(Locale.US, "Dat duoi robot huong ve khoang trong >= %.0f in. Bam A de can chinh di lui, hoac Y de hoan tat ngay.",
                            distIn + 10.0),
                    true
            );
            String revLoopNote = "Bo qua can chinh di lui (giu nguyen).";
            if (revChoice == AutoTuneContext.PromptChoice.CONFIRM) {
                String res = runFieldAlignmentLoop(ctx, false, distIn);
                if (res != null) {
                    revLoopNote = res;
                }
            }

            ctx.profile.stage07StraightAlign = sensorSummary.mechanicalBindWarning
                    ? AutoTuneProfile.StageStatus.WARN
                    : AutoTuneProfile.StageStatus.PASS;
            String details = sensorSummary.summary + "\nTien (7B): " + fwdLoopNote + "\nLui (7C): " + revLoopNote;
            ctx.applyAndSaveProfile("Stage 07 " + ctx.profile.stage07StraightAlign + ": " + fwdLoopNote);

            if (sensorSummary.mechanicalBindWarning) {
                return StageOutcome.warn("Da can thang nhung canh bao co khi 1 banh ma sat cao", details);
            }
            return StageOutcome.pass("Da tu dong sua lech & can duong thang CHUAN!", details);
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runOpenLoopStraightLeg(
            AutoTuneContext ctx,
            StraightLineDriftCalibrator calibrator,
            boolean forwards,
            double targetDistIn
    ) {
        PositionVelocityPair[] initPv = ctx.readWheelPosVels();
        int[] initPos = {initPv[0].position, initPv[1].position, initPv[2].position, initPv[3].position};
        int[] lastPos = initPos.clone();

        double sign = forwards ? 1.0 : -1.0;
        double start = ctx.nowSec();
        double lastTime = start;
        double lastYaw = ctx.readYawRad();
        double totalYawRad = 0.0;
        double traveledIn = 0.0;

        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                double now = ctx.nowSec();
                double elapsed = now - start;
                double dt = now - lastTime;
                String trip = ctx.safety.check(elapsed, AutoTuneConfig.STAGE_TIMEOUT_SEC, ctx.readVoltage());
                if (trip != null) {
                    return false;
                }

                PositionVelocityPair[] pvs = ctx.readWheelPosVels();
                double[] vels = new double[4];
                for (int i = 0; i < 4; i++) {
                    vels[i] = AutoTuneContext.wheelVelocityTicks(pvs[i], lastPos[i], dt);
                    lastPos[i] = pvs[i].position;
                }

                double curYaw = ctx.readYawRad();
                totalYawRad += TrackWidthFit.wrapRad(curYaw - lastYaw);
                lastYaw = curYaw;

                traveledIn = Math.abs(ScaleCalibrationCalculator.forwardTicks(
                        pvs[0].position - initPos[0],
                        pvs[1].position - initPos[1],
                        pvs[2].position - initPos[2],
                        pvs[3].position - initPos[3]
                )) * ctx.profile.inPerTick;

                if (traveledIn >= targetDistIn) {
                    break;
                }

                // Bỏ qua 0.35s tăng tốc đầu để chỉ lấy tốc độ ổn định từng bánh
                if (elapsed > 0.35 && traveledIn < targetDistIn * 0.85) {
                    calibrator.addStraightCruiseWheelSpeeds(vels[0], vels[1], vels[2], vels[3], forwards);
                }

                double ramp = Math.min(1.0, elapsed / 0.25);
                double basePwr = sign * AutoTuneConfig.STRAIGHT_OPEN_LOOP_POWER * ramp;
                ctx.drive.setRawWheelPowers(
                        basePwr * ctx.profile.leftFrontTrim,
                        basePwr * ctx.profile.leftBackTrim,
                        basePwr * ctx.profile.rightBackTrim,
                        basePwr * ctx.profile.rightFrontTrim
                );

                lastTime = now;
                ctx.telemetry.addData("Buoc 7A", forwards ? "Do can bang 4 banh & IMU (TIEN)..." : "Do can bang 4 banh & IMU (LUI)...");
                ctx.telemetry.addData("Quang duong / Yaw IMU", "%.1f/%.0f in | %.2f deg",
                        traveledIn, targetDistIn, Math.toDegrees(totalYawRad));
                ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
                ctx.telemetry.update();
                ctx.opMode.sleep(15);
            }
            ctx.stopMotors();
            ctx.sleepSafe(0.25);
            double endYaw = ctx.readYawRad();
            totalYawRad += TrackWidthFit.wrapRad(endYaw - lastYaw);
            calibrator.recordStraightDrift(forwards, traveledIn, totalYawRad);
            return true;
        } finally {
            ctx.stopMotors();
        }
    }

    private boolean runOpenLoopStrafeLeg(
            AutoTuneContext ctx,
            StraightLineDriftCalibrator calibrator,
            double targetDistIn
    ) {
        for (int dir = 0; dir < 2; dir++) {
            double sign = (dir == 0) ? 1.0 : -1.0; // trái rồi về phải
            int[] initPos = ctx.readWheelPositions();
            double start = ctx.nowSec();
            double lastYaw = ctx.readYawRad();
            double totalYawRad = 0.0;
            double traveledIn = 0.0;

            try {
                while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                    double elapsed = ctx.nowSec() - start;
                    String trip = ctx.safety.check(elapsed, AutoTuneConfig.STAGE_TIMEOUT_SEC, ctx.readVoltage());
                    if (trip != null) {
                        return false;
                    }
                    int[] pos = ctx.readWheelPositions();
                    double curYaw = ctx.readYawRad();
                    totalYawRad += TrackWidthFit.wrapRad(curYaw - lastYaw);
                    lastYaw = curYaw;

                    traveledIn = Math.abs(ScaleCalibrationCalculator.lateralTicks(
                            pos[0] - initPos[0], pos[1] - initPos[1], pos[2] - initPos[2], pos[3] - initPos[3]
                    )) * ctx.profile.lateralInPerTick;

                    if (traveledIn >= targetDistIn) {
                        break;
                    }
                    double pwr = sign * AutoTuneConfig.STRAIGHT_OPEN_LOOP_POWER * Math.min(1.0, elapsed / 0.25);
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(0.0, pwr), 0.0));

                    ctx.telemetry.addData("Buoc 7A-Strafe", dir == 0 ? "Strafe TRAI..." : "Strafe PHAI ve cho cu...");
                    ctx.telemetry.addData("Quang duong / Yaw", "%.1f/%.0f in | %.2f deg",
                            traveledIn, targetDistIn, Math.toDegrees(totalYawRad));
                    ctx.telemetry.update();
                    ctx.opMode.sleep(15);
                }
                ctx.stopMotors();
                ctx.sleepSafe(0.30);
                totalYawRad += TrackWidthFit.wrapRad(ctx.readYawRad() - lastYaw);
                calibrator.recordStrafeDrift(sign * traveledIn, totalYawRad);
            } finally {
                ctx.stopMotors();
            }
        }
        return true;
    }

    private double measureClosedLoopHeadingBiasDeg(AutoTuneContext ctx, double distIn) {
        ctx.drive.refreshFromParams();
        ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));

        final double[] sumHeadingErr = {0.0};
        final int[] count = {0};

        Action action = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                .lineToX(distIn)
                .lineToX(0.0)
                .build();

        ctx.runObservableAction(action, AutoTuneConfig.STAGE_TIMEOUT_SEC, (dt, sample) -> {
            sumHeadingErr[0] += Math.abs(Math.toDegrees(sample.poseError.heading.toDouble()));
            count[0]++;
            ctx.telemetry.addData("Buoc 7A", "Kiem tra sai so goc tinh closed-loop...");
            ctx.telemetry.addData("Heading Err", "%.2f deg", Math.toDegrees(sample.poseError.heading.toDouble()));
            ctx.telemetry.update();
            return null;
        });
        return count[0] > 0 ? sumHeadingErr[0] / count[0] : 0.0;
    }

    /**
     * Vòng lặp đo-bù-chạy lại ngoài sân thực tế. Trả về chuỗi tóm tắt hoặc null nếu bị hủy.
     */
    private String runFieldAlignmentLoop(AutoTuneContext ctx, boolean forwards, double distIn) {
        String dirLabel = forwards ? "TIEN" : "LUI";
        String lastNote = "";

        for (int iter = 1; iter <= MAX_FIELD_ITERATIONS; iter++) {
            AutoTuneContext.PromptChoice ready = ctx.awaitReadyWithManualDrive(
                    String.format(Locale.US, "Buoc 7B (%s) - Luot %d/%d", dirLabel, iter, MAX_FIELD_ITERATIONS),
                    String.format(Locale.US, "Can thang robot trung vach bang dinh (%s %.0f in). Bam A de robot tu chay toi vach dich!",
                            dirLabel, distIn),
                    true
            );
            if (ready == AutoTuneContext.PromptChoice.ABORT) {
                return null;
            }
            if (ready == AutoTuneContext.PromptChoice.SKIP) {
                return lastNote.isEmpty() ? "Nguoi dung bo qua." : lastNote;
            }

            // Chạy đúng 1 lượt thẳng từ 0 -> +/-distIn rồi DỪNG HẲN tại đích để quan sát ngoài sân
            ctx.drive.refreshFromParams();
            ctx.drive.localizer.setPose(new Pose2d(0, 0, 0));
            double targetX = forwards ? distIn : -distIn;
            Action straightAction = ctx.drive.actionBuilder(new Pose2d(0, 0, 0))
                    .lineToX(targetX)
                    .build();

            final int currentIter = iter;
            String abort = ctx.runObservableAction(straightAction, AutoTuneConfig.STAGE_TIMEOUT_SEC, (dt, sample) -> {
                ctx.telemetry.addData("Buoc 7B", "Dang chay thang %s %.0f in (Luot %d)...", dirLabel, distIn, currentIter);
                ctx.telemetry.addData("Do thi bao", "x=%.1f y=%.2f h=%.1fdeg",
                        sample.actualPose.position.x,
                        sample.actualPose.position.y,
                        Math.toDegrees(sample.actualPose.heading.toDouble()));
                ctx.telemetry.update();
                return null;
            });
            if (abort != null) {
                return null;
            }

            Pose2d endPose = ctx.drive.localizer.getPose();
            FieldMeasurementInput input = promptFieldDriftInput(ctx, dirLabel, iter, distIn, endPose);
            if (input.cancelled) {
                return null;
            }
            if (input.donePerfect) {
                return String.format(Locale.US, "Da xac nhan thang chuan o luot %d (latRatio=%.4f)",
                        iter, forwards ? ctx.profile.forwardLateralDriftRatio : ctx.profile.reverseLateralDriftRatio);
            }

            StraightLineDriftCalibrator.FieldCorrectionUpdate update =
                    StraightLineDriftCalibrator.updateFromMeasuredFieldDrift(
                            forwards,
                            distIn,
                            input.lateralErrIn,
                            input.distErrIn,
                            input.headingErrDeg,
                            ctx.profile.forwardLateralDriftRatio,
                            ctx.profile.reverseLateralDriftRatio,
                            ctx.profile.inPerTick,
                            ctx.profile.forwardYawTrim,
                            ctx.profile.reverseYawTrim,
                            AutoTuneConfig.STRAIGHT_ILC_LEARNING_RATE
                    );

            ctx.profile.forwardLateralDriftRatio = update.updatedForwardLatDriftRatio;
            ctx.profile.reverseLateralDriftRatio = update.updatedReverseLatDriftRatio;
            ctx.profile.inPerTick = update.updatedInPerTick;
            ctx.profile.forwardYawTrim = update.updatedForwardYawTrim;
            ctx.profile.reverseYawTrim = update.updatedReverseYawTrim;
            ctx.applyAndSaveProfile(update.summary);
            lastNote = update.summary;

            if (update.converged) {
                return update.summary;
            }
        }
        return lastNote;
    }

    private FieldMeasurementInput promptFieldDriftInput(
            AutoTuneContext ctx, String dirLabel, int iter, double targetDistIn, Pose2d reportedPose) {
        ctx.waitForButtonsReleased();
        double latErrIn = 0.0;   // + = lệch TRÁI, - = lệch PHẢI
        double distErrIn = 0.0;  // + = đi LỐ, - = đi THIẾU
        double headErrDeg = 0.0; // + = xoay TRÁI, - = xoay PHẢI

        boolean pLeft = false, pRight = false, pUp = false, pDown = false;
        boolean pLb = false, pRb = false, pA = false, pY = false, pB = false;

        while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
            boolean left = ctx.opMode.gamepad1.dpad_left;
            boolean right = ctx.opMode.gamepad1.dpad_right;
            boolean up = ctx.opMode.gamepad1.dpad_up;
            boolean down = ctx.opMode.gamepad1.dpad_down;
            boolean lb = ctx.opMode.gamepad1.left_bumper;
            boolean rb = ctx.opMode.gamepad1.right_bumper;
            boolean a = ctx.opMode.gamepad1.a;
            boolean y = ctx.opMode.gamepad1.y;
            boolean b = ctx.opMode.gamepad1.b;

            if (left && !pLeft) latErrIn += 0.2;   // lệch sang TRÁI (+y)
            if (right && !pRight) latErrIn -= 0.2; // lệch sang PHẢI (-y)
            if (up && !pUp) distErrIn += 0.2;      // đi LỐ (+in)
            if (down && !pDown) distErrIn -= 0.2;  // đi THIẾU (-in)
            if (lb && !pLb) headErrDeg += 0.5;     // đầu xoay TRÁI (+)
            if (rb && !pRb) headErrDeg -= 0.5;     // đầu xoay PHẢI (-)

            latErrIn = Math.round(latErrIn * 10.0) / 10.0;
            distErrIn = Math.round(distErrIn * 10.0) / 10.0;
            headErrDeg = Math.round(headErrDeg * 10.0) / 10.0;

            if (y && !pY) {
                ctx.waitForButtonsReleased();
                return new FieldMeasurementInput(0.0, 0.0, 0.0, true, false);
            }
            if (a && !pA) {
                ctx.waitForButtonsReleased();
                return new FieldMeasurementInput(latErrIn, distErrIn, headErrDeg, false, false);
            }
            if (b && !pB) {
                ctx.waitForButtonsReleased();
                return new FieldMeasurementInput(0.0, 0.0, 0.0, false, true);
            }

            pLeft = left; pRight = right; pUp = up; pDown = down;
            pLb = lb; pRb = rb; pA = a; pY = y; pB = b;

            String latSide = latErrIn > 0.05 ? "TRAI" : (latErrIn < -0.05 ? "PHAI" : "THANG");
            String distDir = distErrIn > 0.05 ? "LO" : (distErrIn < -0.05 ? "THIEU" : "DUNG");

            ctx.telemetry.addData("=== NHAP DO LECH THUC TE NGOAI SAN ===", "%s %.0fin (Luot %d)", dirLabel, targetDistIn, iter);
            ctx.telemetry.addData("Do thi / Localizer bao", "x=%.2fin | y=%.2fin | h=%.1fdeg",
                    reportedPose.position.x, reportedPose.position.y, Math.toDegrees(reportedPose.heading.toDouble()));
            ctx.telemetry.addData("1. Lech ngang (D-pad Trai/Phai)", "%+.1f in (%s)", latErrIn, latSide);
            ctx.telemetry.addData("2. Lo/Thieu (D-pad Len/Xuong)", "%+.1f in (%s)", distErrIn, distDir);
            ctx.telemetry.addData("3. Xoay dau xe (L1/R1)", "%+.1f deg", headErrDeg);
            ctx.telemetry.addLine("----------------------------------------");
            ctx.telemetry.addLine("A: Tu tinh bu & chay kiem tra lai | Y: Da thang chuan, HOAN TAT | B: Huy");
            ctx.telemetry.update();
            ctx.opMode.sleep(15);
        }
        return new FieldMeasurementInput(0.0, 0.0, 0.0, false, true);
    }
}
