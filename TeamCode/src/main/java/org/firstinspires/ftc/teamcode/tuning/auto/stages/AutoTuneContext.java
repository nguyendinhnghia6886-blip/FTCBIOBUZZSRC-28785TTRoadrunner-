package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneStorage;

import java.util.Locale;

/**
 * Ngữ cảnh dùng chung cho cả AutoTuningWizard và 6 OpMode chạy lẻ:
 * quản lý MecanumDrive, DriveLocalizer, Telemetry/FTC Dashboard, SafetyMonitor,
 * chế độ lái tay đưa robot về vạch xuất phát và lưu trữ tiến độ JSON.
 */
public final class AutoTuneContext {
    public enum PromptChoice {
        CONFIRM,
        SKIP,
        ABORT
    }

    public interface ControlSampleListener {
        /**
         * Nhận từng mẫu điều khiển; trả về chuỗi lý do nếu muốn ngắt sớm hành động, ngược lại null.
         */
        String onSample(double dtSec, MecanumDrive.LastControlSample sample);
    }

    public final LinearOpMode opMode;
    public final MecanumDrive drive;
    public final MecanumDrive.DriveLocalizer localizer;
    public final FtcDashboard dashboard;
    public final Telemetry telemetry;
    public final AutoTuneStorage storage;
    public final AutoTuneProfile profile;
    public final SafetyMonitor safety;

    public AutoTuneContext(LinearOpMode opMode) {
        this.opMode = opMode;
        this.dashboard = FtcDashboard.getInstance();
        this.telemetry = new MultipleTelemetry(opMode.telemetry, dashboard.getTelemetry());
        this.storage = AutoTuneStorage.defaultStorage();

        // Nạp tiến độ đã đo trước đó (nếu có) để các bước chạy nối tiếp nhau mượt mà
        AutoTuneProfile loaded = storage.loadIfPresent();
        if (loaded != null) {
            this.profile = loaded;
            this.profile.applyTo(MecanumDrive.PARAMS);
        } else {
            this.profile = AutoTuneProfile.fromParams(MecanumDrive.PARAMS);
        }

        this.drive = new MecanumDrive(opMode.hardwareMap, new Pose2d(0, 0, 0));
        this.drive.refreshFromParams();

        if (!(drive.localizer instanceof MecanumDrive.DriveLocalizer)) {
            throw new IllegalStateException(
                    "AutoTuning Suite hien duoc cau hinh cho MecanumDrive.DriveLocalizer (4 encoder + IMU).");
        }
        this.localizer = (MecanumDrive.DriveLocalizer) drive.localizer;
        this.safety = new SafetyMonitor(opMode);
    }

    public double nowSec() {
        return System.nanoTime() * 1e-9;
    }

    public double readVoltage() {
        try {
            return drive.voltageSensor.getVoltage();
        } catch (Throwable e) {
            return Double.NaN;
        }
    }

    public double readYawRad() {
        return localizer.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public double readYawRateRadPerSec() {
        // Dùng DEGREES rồi đổi sang RADIANS để tránh bug SDK #1070
        AngularVelocity avDeg = localizer.imu.getRobotAngularVelocity(AngleUnit.DEGREES);
        return Math.toRadians(avDeg.zRotationRate);
    }

    /** Trả về vị trí encoder 4 bánh theo thứ tự [LF, LB, RB, RF]. */
    public int[] readWheelPositions() {
        return new int[]{
                localizer.leftFront.getPositionAndVelocity().position,
                localizer.leftBack.getPositionAndVelocity().position,
                localizer.rightBack.getPositionAndVelocity().position,
                localizer.rightFront.getPositionAndVelocity().position
        };
    }

    /** Trả về cặp vị trí & vận tốc 4 bánh theo thứ tự [LF, LB, RB, RF]. */
    public PositionVelocityPair[] readWheelPosVels() {
        return new PositionVelocityPair[]{
                localizer.leftFront.getPositionAndVelocity(),
                localizer.leftBack.getPositionAndVelocity(),
                localizer.rightBack.getPositionAndVelocity(),
                localizer.rightFront.getPositionAndVelocity()
        };
    }

    /** Trả về vận tốc trung bình tiến (ticks/s) với fallback hiệu phân nếu velocity null. */
    public static double wheelVelocityTicks(PositionVelocityPair pv, int lastPos, double dtSec) {
        if (pv.velocity != null) {
            return pv.velocity.doubleValue();
        }
        return dtSec > 1e-4 ? (pv.position - lastPos) / dtSec : 0.0;
    }

    public void stopMotors() {
        drive.stopMotors();
    }

    /**
     * Nghỉ an toàn trong durationSec giây; tự thoát ngay nếu nhấn E-STOP (B) hoặc STOP.
     * Trả về false nếu bị ngắt sớm.
     */
    public boolean sleepSafe(double durationSec) {
        double start = nowSec();
        while (opMode.opModeIsActive() && !opMode.isStopRequested() && (nowSec() - start) < durationSec) {
            if (safety.isEmergencyStopPressed()) {
                stopMotors();
                return false;
            }
            opMode.sleep(10);
        }
        return opMode.opModeIsActive() && !opMode.isStopRequested();
    }

    /** Chờ thả toàn bộ nút A/B/X/Y để tránh nhấn dính giữa 2 màn hình. */
    public void waitForButtonsReleased() {
        while (opMode.opModeIsActive() && !opMode.isStopRequested()
                && (opMode.gamepad1.a || opMode.gamepad1.b || opMode.gamepad1.x || opMode.gamepad1.y)) {
            opMode.sleep(15);
        }
    }

    /**
     * Chế độ chuẩn bị trước khi chạy bước: cho phép lái tay bằng cần analog để đưa robot
     * về đúng vạch xuất phát, sau đó bấm A để bắt đầu, Y để bỏ qua, hoặc B để hủy.
     */
    public PromptChoice awaitReadyWithManualDrive(String title, String hint, boolean allowSkip) {
        stopMotors();
        waitForButtonsReleased();
        boolean prevA = false, prevY = false, prevB = false;

        try {
            while (opMode.opModeIsActive() && !opMode.isStopRequested()) {
                double axial = applyDeadband(-opMode.gamepad1.left_stick_y, 0.06) * 0.55;
                double lateral = applyDeadband(-opMode.gamepad1.left_stick_x, 0.06) * 0.55;
                double yaw = applyDeadband(-opMode.gamepad1.right_stick_x, 0.06) * 0.50;
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(axial, lateral), yaw));

                boolean a = opMode.gamepad1.a;
                boolean y = opMode.gamepad1.y;
                boolean b = opMode.gamepad1.b;

                if (a && !prevA) {
                    stopMotors();
                    waitForButtonsReleased();
                    return PromptChoice.CONFIRM;
                }
                if (allowSkip && y && !prevY) {
                    stopMotors();
                    waitForButtonsReleased();
                    return PromptChoice.SKIP;
                }
                if (b && !prevB) {
                    stopMotors();
                    waitForButtonsReleased();
                    return PromptChoice.ABORT;
                }
                prevA = a;
                prevY = y;
                prevB = b;

                double v = readVoltage();
                telemetry.addData("=== CHUAN BI ===", title);
                telemetry.addData("Huong dan", hint);
                telemetry.addData("Pin hien tai", "%.2f V%s", v,
                        v < AutoTuneConfig.MIN_BATTERY_VOLTAGE ? " [CANH BAO PIN YEU]" : " [OK]");
                telemetry.addData("Lai tay ve vach", "Left Stick (di chuyen) + Right Stick X (xoay)");
                telemetry.addData("Dieu khien", allowSkip
                        ? "A: Bat dau do | Y: Bo qua buoc | B: Huy"
                        : "A: Bat dau do | B: Huy");
                telemetry.update();
                opMode.sleep(15);
            }
            return PromptChoice.ABORT;
        } finally {
            stopMotors();
        }
    }

    /**
     * Chạy một Road Runner Action từng tick (thay cho Actions.runBlocking) để:
     *  - Vẽ Field Overlay lên FTC Dashboard
     *  - Thu thập LastControlSample (error, power, voltage)
     *  - Cắt động cơ ngay lập tức nếu bấm B (E-STOP), quá giờ hoặc lỗi vượt ngưỡng.
     *
     * Trả về null nếu hoàn thành an toàn, hoặc chuỗi lý do nếu bị ngắt.
     */
    public String runObservableAction(Action action, double timeoutSec, ControlSampleListener listener) {
        drive.clearLastControlSample();
        safety.reset();
        double start = nowSec();
        double lastTime = start;

        try {
            while (opMode.opModeIsActive() && !opMode.isStopRequested()) {
                double now = nowSec();
                double dt = now - lastTime;
                lastTime = now;

                String trip = safety.check(now - start, timeoutSec, readVoltage());
                if (trip != null) {
                    return trip;
                }

                TelemetryPacket packet = new TelemetryPacket();
                boolean running = action.run(packet);
                dashboard.sendTelemetryPacket(packet);

                MecanumDrive.LastControlSample sample = drive.getLastControlSample();
                if (sample != null && listener != null) {
                    String customAbort = listener.onSample(dt, sample);
                    if (customAbort != null) {
                        return customAbort;
                    }
                }
                if (!running) {
                    return null;
                }
            }
            return "OpMode da dung.";
        } finally {
            stopMotors();
        }
    }

    /**
     * Áp dụng profile mới vào MecanumDrive.PARAMS, làm mới kinematics/constraints
     * và lưu nguyên tử xuống Control Hub.
     */
    public boolean applyAndSaveProfile(String summaryNote) {
        profile.batteryVoltageAtSave = readVoltage();
        if (summaryNote != null && !summaryNote.isEmpty()) {
            profile.lastSummary = summaryNote;
        }
        profile.applyTo(MecanumDrive.PARAMS);
        drive.refreshFromParams();
        return storage.save(profile);
    }

    private static double applyDeadband(double v, double deadband) {
        return Math.abs(v) < deadband ? 0.0 : v;
    }

    public String formatStoragePathHint() {
        return String.format(Locale.US, "%s (%s)",
                storage.getReportFile().getAbsolutePath(),
                storage.getLastError().isEmpty() ? "DA LUU" : storage.getLastError());
    }
}
