package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.HardwareDiagnosticsAnalyzer;
import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackWidthFit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Giai đoạn 01: Kiểm tra tự động 4 motor/encoder, phát hiện đứt dây/ngược chiều/cắm chéo,
 * kiểm tra chiều quay IMU và điện áp pin.
 */
public final class Stage01HardwareCheck implements AutoTuneStage {
    @Override
    public int stageNumber() {
        return 1;
    }

    @Override
    public String shortTitle() {
        return "01 - Kiem tra phan cung (Motor/Encoder/IMU)";
    }

    @Override
    public String preparationHint() {
        return "Dat robot tren san phang (trong ~20 inch xung quanh). Robot se kich xung nhe tung banh va xoay nhe trai kiem tra IMU.";
    }

    @Override
    public StageOutcome run(AutoTuneContext ctx) {
        double voltage = ctx.readVoltage();
        List<HardwareDiagnosticsAnalyzer.WheelPulseObservation> pulses = new ArrayList<>();

        try {
            // 1. Xung kiểm tra lần lượt 4 bánh: LF(0), LB(1), RB(2), RF(3)
            for (int w = 0; w < 4; w++) {
                String wheelName = HardwareDiagnosticsAnalyzer.WHEEL_NAMES[w];
                int[] before = ctx.readWheelPositions();
                double start = ctx.nowSec();

                double lf = w == 0 ? AutoTuneConfig.HARDWARE_PULSE_POWER : 0.0;
                double lb = w == 1 ? AutoTuneConfig.HARDWARE_PULSE_POWER : 0.0;
                double rb = w == 2 ? AutoTuneConfig.HARDWARE_PULSE_POWER : 0.0;
                double rf = w == 3 ? AutoTuneConfig.HARDWARE_PULSE_POWER : 0.0;

                ctx.drive.setRawWheelPowers(lf, lb, rb, rf);
                while (ctx.nowSec() - start < AutoTuneConfig.HARDWARE_PULSE_SEC) {
                    String trip = ctx.safety.check(ctx.nowSec() - start, 3.0, ctx.readVoltage());
                    if (trip != null) {
                        ctx.stopMotors();
                        return StageOutcome.fail("Da dung giua chung", trip);
                    }
                    ctx.telemetry.addData("Buoc 01", "Dang kiem tra banh %s (%d/4)...", wheelName, w + 1);
                    ctx.telemetry.addData("E-STOP", "Bam nut B de dung khan cap");
                    ctx.telemetry.update();
                    ctx.opMode.sleep(15);
                }
                ctx.stopMotors();
                if (!ctx.sleepSafe(0.25)) {
                    return StageOutcome.fail("Da dung khan cap", ctx.safety.getLastTripReason());
                }

                int[] after = ctx.readWheelPositions();
                int[] deltas = new int[4];
                for (int j = 0; j < 4; j++) {
                    deltas[j] = after[j] - before[j];
                }
                pulses.add(new HardwareDiagnosticsAnalyzer.WheelPulseObservation(w, deltas));
            }

            // 2. Xoay nhẹ CCW kiểm tra chiều yaw IMU (+yaw khi quay trái)
            double lastYaw = ctx.readYawRad();
            double totalYawRad = 0.0;
            double turnStart = ctx.nowSec();
            ctx.drive.setRawDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), AutoTuneConfig.HARDWARE_IMU_TURN_POWER));
            while (ctx.nowSec() - turnStart < AutoTuneConfig.HARDWARE_IMU_TURN_SEC) {
                String trip = ctx.safety.check(ctx.nowSec() - turnStart, 3.0, ctx.readVoltage());
                if (trip != null) {
                    ctx.stopMotors();
                    return StageOutcome.fail("Da dung giua chung", trip);
                }
                double curYaw = ctx.readYawRad();
                totalYawRad += TrackWidthFit.wrapRad(curYaw - lastYaw);
                lastYaw = curYaw;
                ctx.telemetry.addData("Buoc 01", "Dang xoay nhe trai kiem tra IMU (%.1f deg)...",
                        Math.toDegrees(totalYawRad));
                ctx.telemetry.update();
                ctx.opMode.sleep(15);
            }
            ctx.stopMotors();
            ctx.sleepSafe(0.20);
            double endYaw = ctx.readYawRad();
            totalYawRad += TrackWidthFit.wrapRad(endYaw - lastYaw);
            double imuDeltaDeg = Math.toDegrees(totalYawRad);

            // 3. Phân tích & lưu trạng thái
            HardwareDiagnosticsAnalyzer analyzer = new HardwareDiagnosticsAnalyzer(
                    AutoTuneConfig.HARDWARE_MIN_TICKS,
                    AutoTuneConfig.HARDWARE_IMU_MIN_YAW_DEG,
                    AutoTuneConfig.MIN_BATTERY_VOLTAGE
            );
            HardwareDiagnosticsAnalyzer.Report report = analyzer.analyze(pulses, imuDeltaDeg, voltage);
            ctx.profile.stage01Hardware = report.status;

            StringBuilder detail = new StringBuilder();
            detail.append(String.format(Locale.US, "Pin=%.2fV | IMU CCW=%.1f deg", voltage, imuDeltaDeg));
            for (HardwareDiagnosticsAnalyzer.WheelPulseObservation obs : pulses) {
                detail.append(String.format(Locale.US, " | %s=%d",
                        HardwareDiagnosticsAnalyzer.WHEEL_NAMES[obs.wheelIndex],
                        obs.allWheelDeltas[obs.wheelIndex]));
            }
            for (String w : report.warnings) {
                detail.append("\nCANH BAO: ").append(w);
            }
            for (String err : report.errors) {
                detail.append("\nLOI: ").append(err);
            }

            ctx.applyAndSaveProfile("Stage 01: " + report.status);
            if (report.status == AutoTuneProfile.StageStatus.PASS) {
                return StageOutcome.pass("Phan cung 4 banh & IMU DAT CHUAN", detail.toString());
            } else if (report.status == AutoTuneProfile.StageStatus.WARN) {
                return StageOutcome.warn("Phan cung OK nhung co canh bao", detail.toString());
            } else {
                return StageOutcome.fail("Phat hien loi phan cung - can sua truoc khi do tiep", detail.toString());
            }
        } finally {
            ctx.stopMotors();
        }
    }
}
