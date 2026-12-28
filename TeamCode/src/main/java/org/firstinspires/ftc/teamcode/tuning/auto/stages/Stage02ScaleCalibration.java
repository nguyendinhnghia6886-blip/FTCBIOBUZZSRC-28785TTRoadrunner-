package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator;

import java.util.Collections;
import java.util.Locale;

/**
 * Giai đoạn 02: Hiệu chuẩn bán tự động inPerTick & lateralInPerTick.
 * Robot tự chạy êm tiến một quãng đích rồi dừng -> người dùng đo thước thực tế và chỉnh
 * số inch bằng D-pad (Lên/Xuống ±1.0 in, Trái/Phải ±0.1 in) rồi bấm A xác nhận.
 * Tương tự cho lượt đi ngang (strafe trái) để tính lateralInPerTick.
 */
public final class Stage02ScaleCalibration implements AutoTuneStage {
    @Override
    public int stageNumber() {
        return 2;
    }

    @Override
    public String shortTitle() {
        return "02 - Hieu chuan inPerTick & lateralInPerTick";
    }

    @Override
    public String preparationHint() {
        return String.format(Locale.US,
                "Dat dau robot trung vach thuoc (trong >= %.0f in phia truoc & >= %.0f in ben trai). Bam Y de bo qua neu da do chuan.",
                AutoTuneConfig.SCALE_FORWARD_TARGET_IN + 10, AutoTuneConfig.SCALE_LATERAL_TARGET_IN + 10);
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        ScaleCalibrationCalculator calc = new ScaleCalibrationCalculator(AutoTuneConfig.SCALE_MAX_LEG_DIFF_RATIO);

        try {
            // === Pha A: Tiến thẳng đo inPerTick ===
            double targetFwdIn = AutoTuneConfig.SCALE_FORWARD_TARGET_IN;
            double estInPerTick = ctx.profile.inPerTick > 1e-6 ? ctx.profile.inPerTick : 0.03;
            double targetFwdTicks = targetFwdIn / estInPerTick;

            double measuredFwdTicks = driveUntilTicks(ctx, true, targetFwdTicks, AutoTuneConfig.SCALE_DRIVE_POWER);
            if (!Double.isFinite(measuredFwdTicks)) {
                return StageOutcome.fail("Da dung khi chay tien", ctx.safety.getLastTripReason());
            }

            double defaultGuessFwd = Math.abs(measuredFwdTicks) * estInPerTick;
            double actualFwdIn = promptActualInches(ctx, "Do quang duong TIEN thuc te",
                    measuredFwdTicks, defaultGuessFwd);
            if (!Double.isFinite(actualFwdIn)) {
                return StageOutcome.fail("Da huy nhap quang duong tien", "Nguoi dung bam B/STOP.");
            }

            ScaleCalibrationCalculator.Result fwdRes = calc.compute(
                    Collections.singletonList(new ScaleCalibrationCalculator.LegMeasurement(measuredFwdTicks, actualFwdIn)));
            if (!fwdRes.isValid()) {
                ctx.profile.stage02Scale = AutoTuneProfile.StageStatus.FAIL;
                return StageOutcome.fail("inPerTick khong hop le", fwdRes.rejectionReason);
            }

            // Cho người dùng lái tay về vị trí thoáng bên trái trước khi strafe
            AutoTuneContext.PromptChoice latChoice = ctx.awaitReadyWithManualDrive(
                    "Buoc 02B - Do di ngang (lateralInPerTick)",
                    String.format(Locale.US, "Da tinh inPerTick=%.6f. Dat robot trong ben TRAI >= %.0f in, bam A de strafe.",
                            fwdRes.inchesPerTick, AutoTuneConfig.SCALE_LATERAL_TARGET_IN + 10),
                    true
            );
            if (latChoice == AutoTuneContext.PromptChoice.ABORT) {
                return StageOutcome.fail("Da huy giua buoc 02", "Nguoi dung huy truoc luot strafe.");
            }

            double newLatInPerTick = ctx.profile.lateralInPerTick;
            if (latChoice == AutoTuneContext.PromptChoice.CONFIRM) {
                double targetLatIn = AutoTuneConfig.SCALE_LATERAL_TARGET_IN;
                double estLatPerTick = ctx.profile.lateralInPerTick > 1e-6
                        ? ctx.profile.lateralInPerTick : fwdRes.inchesPerTick;
                double targetLatTicks = targetLatIn / estLatPerTick;

                double measuredLatTicks = driveUntilTicks(ctx, false, targetLatTicks, AutoTuneConfig.SCALE_STRAFE_POWER);
                if (!Double.isFinite(measuredLatTicks)) {
                    return StageOutcome.fail("Da dung khi chay ngang", ctx.safety.getLastTripReason());
                }

                double defaultGuessLat = Math.abs(measuredLatTicks) * estLatPerTick;
                double actualLatIn = promptActualInches(ctx, "Do quang duong NGANG (strafe) thuc te",
                        measuredLatTicks, defaultGuessLat);
                if (!Double.isFinite(actualLatIn)) {
                    return StageOutcome.fail("Da huy nhap quang duong ngang", "Nguoi dung bam B/STOP.");
                }

                ScaleCalibrationCalculator.Result latRes = calc.compute(
                        Collections.singletonList(new ScaleCalibrationCalculator.LegMeasurement(measuredLatTicks, actualLatIn)));
                if (!latRes.isValid()) {
                    ctx.profile.stage02Scale = AutoTuneProfile.StageStatus.FAIL;
                    return StageOutcome.fail("lateralInPerTick khong hop le", latRes.rejectionReason);
                }
                newLatInPerTick = latRes.inchesPerTick;
            }

            ctx.profile.inPerTick = fwdRes.inchesPerTick;
            ctx.profile.lateralInPerTick = newLatInPerTick;
            ctx.profile.stage02Scale = AutoTuneProfile.StageStatus.PASS;
            ctx.applyAndSaveProfile(String.format(Locale.US,
                    "Stage 02 PASS: inPerTick=%.6f, lateralInPerTick=%.6f",
                    ctx.profile.inPerTick, ctx.profile.lateralInPerTick));

            return StageOutcome.pass(
                    "Da hieu chuan inPerTick & lateralInPerTick",
                    String.format(Locale.US, "inPerTick=%.8f | lateralInPerTick=%.8f",
                            ctx.profile.inPerTick, ctx.profile.lateralInPerTick)
            );
        } finally {
            ctx.stopMotors();
        }
    }

    private double driveUntilTicks(AutoTuneContext ctx, boolean forward, double targetTicks, double cruisePower) {
        int[] init = ctx.readWheelPositions();
        double start = ctx.nowSec();
        double traveled = 0.0;

        try {
            while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
                String trip = ctx.safety.check(ctx.nowSec() - start, AutoTuneConfig.STAGE_TIMEOUT_SEC, ctx.readVoltage());
                if (trip != null) {
                    return Double.NaN;
                }
                int[] cur = ctx.readWheelPositions();
                double dlf = cur[0] - init[0];
                double dlb = cur[1] - init[1];
                double drb = cur[2] - init[2];
                double drf = cur[3] - init[3];
                traveled = forward
                        ? ScaleCalibrationCalculator.forwardTicks(dlf, dlb, drb, drf)
                        : ScaleCalibrationCalculator.lateralTicks(dlf, dlb, drb, drf);

                double remaining = targetTicks - Math.abs(traveled);
                if (remaining <= 0.0) {
                    break;
                }
                // Giảm tốc mượt trong 25% quãng đường cuối để hạn chế trượt bánh khi phanh
                double rampDown = Math.min(1.0, Math.max(0.45, remaining / (0.25 * targetTicks)));
                double pwr = cruisePower * rampDown;
                if (forward) {
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(pwr, 0.0), 0.0));
                } else {
                    ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(0.0, pwr), 0.0));
                }

                ctx.telemetry.addData("Buoc 02", forward ? "Dang chay tien tu dong..." : "Dang strafe trai tu dong...");
                ctx.telemetry.addData("Ticks da di", "%.1f / %.1f", traveled, targetTicks);
                ctx.telemetry.addData("E-STOP", "Bam B de dung khan cap");
                ctx.telemetry.update();
                ctx.opMode.sleep(15);
            }
            ctx.stopMotors();
            if (!ctx.sleepSafe(0.40)) {
                return Double.NaN;
            }
            int[] finalPos = ctx.readWheelPositions();
            double dlf = finalPos[0] - init[0];
            double dlb = finalPos[1] - init[1];
            double drb = finalPos[2] - init[2];
            double drf = finalPos[3] - init[3];
            return forward
                    ? ScaleCalibrationCalculator.forwardTicks(dlf, dlb, drb, drf)
                    : ScaleCalibrationCalculator.lateralTicks(dlf, dlb, drb, drf);
        } finally {
            ctx.stopMotors();
        }
    }

    private double promptActualInches(AutoTuneContext ctx, String header, double ticks, double initialInches) {
        ctx.waitForButtonsReleased();
        double inches = Math.round(initialInches * 10.0) / 10.0;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false, prevA = false, prevB = false;

        while (ctx.opMode.opModeIsActive() && !ctx.opMode.isStopRequested()) {
            boolean up = ctx.opMode.gamepad1.dpad_up;
            boolean down = ctx.opMode.gamepad1.dpad_down;
            boolean left = ctx.opMode.gamepad1.dpad_left;
            boolean right = ctx.opMode.gamepad1.dpad_right;
            boolean a = ctx.opMode.gamepad1.a;
            boolean b = ctx.opMode.gamepad1.b;

            if (up && !prevUp) inches += 1.0;
            if (down && !prevDown) inches = Math.max(1.0, inches - 1.0);
            if (right && !prevRight) inches += 0.1;
            if (left && !prevLeft) inches = Math.max(1.0, inches - 0.1);
            inches = Math.round(inches * 10.0) / 10.0;

            if (a && !prevA) {
                ctx.waitForButtonsReleased();
                return inches;
            }
            if (b && !prevB) {
                ctx.waitForButtonsReleased();
                return Double.NaN;
            }
            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;
            prevA = a;
            prevB = b;

            double previewScale = Math.abs(ticks) > 1.0 ? inches / Math.abs(ticks) : 0.0;
            ctx.telemetry.addData("=== NHAP THUOC DO ===", header);
            ctx.telemetry.addData("Ticks ghi nhan", "%.1f", ticks);
            ctx.telemetry.addData("Quang duong thuc (in)", "%.1f in (%.1f cm)", inches, inches * 2.54);
            ctx.telemetry.addData("Tam tinh inPerTick", "%.8f", previewScale);
            ctx.telemetry.addData("Chinh so", "D-pad Len/Xuong: +-1.0 in | Trai/Phai: +-0.1 in");
            ctx.telemetry.addData("Xac nhan", "Bam A: Luu gia tri | Bam B: Huy");
            ctx.telemetry.update();
            ctx.opMode.sleep(15);
        }
        return Double.NaN;
    }
}
