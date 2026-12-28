package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;

import java.util.Locale;

/**
 * Bộ giám sát an toàn dùng chung cho mọi giai đoạn đo tự động:
 *  - Dừng khẩn cấp (E-STOP) khi nhấn nút B trên Gamepad 1 hoặc STOP trên Driver Station
 *  - Chặn quá thời gian (timeout)
 *  - Chặn lỗi điện áp pin (<= 0, NaN hoặc < HARD_MIN_VOLTAGE)
 */
public final class SafetyMonitor {
    private final LinearOpMode opMode;
    private String lastTripReason = "";

    public SafetyMonitor(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    public String getLastTripReason() {
        return lastTripReason;
    }

    public void reset() {
        lastTripReason = "";
    }

    /**
     * Trả về chuỗi lý do nếu cần dừng ngay lập tức, hoặc null nếu vẫn an toàn.
     */
    public String check(double elapsedSec, double timeoutSec, double voltage) {
        if (!opMode.opModeIsActive() || opMode.isStopRequested()) {
            lastTripReason = "OpMode da dung theo yeu cau.";
            return lastTripReason;
        }
        if (opMode.gamepad1 != null && opMode.gamepad1.b) {
            lastTripReason = "Dung khan cap (E-STOP nut B).";
            return lastTripReason;
        }
        if (timeoutSec > 0.0 && elapsedSec > timeoutSec) {
            lastTripReason = String.format(Locale.US, "Qua thoi gian cho phep (%.1fs > %.1fs).", elapsedSec, timeoutSec);
            return lastTripReason;
        }
        if (Double.isFinite(voltage) && voltage < AutoTuneConfig.HARD_MIN_VOLTAGE) {
            lastTripReason = String.format(Locale.US, "Dien ap pin qua thap (%.2f V < %.1f V).",
                    voltage, AutoTuneConfig.HARD_MIN_VOLTAGE);
            return lastTripReason;
        }
        if (!Double.isFinite(voltage)) {
            lastTripReason = "Cam bien dien ap tra ve gia tri khong hop le.";
            return lastTripReason;
        }
        return null;
    }

    public boolean isEmergencyStopPressed() {
        return !opMode.opModeIsActive() || opMode.isStopRequested()
                || (opMode.gamepad1 != null && opMode.gamepad1.b);
    }
}
