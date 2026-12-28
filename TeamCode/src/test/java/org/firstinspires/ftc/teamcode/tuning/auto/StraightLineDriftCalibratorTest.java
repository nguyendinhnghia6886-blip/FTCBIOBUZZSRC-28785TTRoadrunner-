package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.StraightLineDriftCalibrator;
import org.firstinspires.ftc.teamcode.tuning.auto.core.StraightLineDriftCalibrator.FieldCorrectionUpdate;
import org.firstinspires.ftc.teamcode.tuning.auto.core.StraightLineDriftCalibrator.SensorRunSummary;
import org.junit.Test;

import static org.junit.Assert.*;

public class StraightLineDriftCalibratorTest {

    @Test
    public void equalizesAsymmetricWheelsAndComputesYawTrimAndHeadingI() {
        StraightLineDriftCalibrator cal = new StraightLineDriftCalibrator();

        // Giả lập bánh LF yếu hơn 10% (900 ticks/s) và RB khỏe hơn 6% (1060 ticks/s)
        for (int i = 0; i < 20; i++) {
            cal.addStraightCruiseWheelSpeeds(900.0, 1010.0, 1060.0, 1030.0, true);
            cal.addStraightCruiseWheelSpeeds(-905.0, -1005.0, -1055.0, -1035.0, false);
        }
        // Khi tiến 48 in bị kéo xoay sang trái +4.5 độ; khi lùi 48 in xoay sang phải -3.0 độ
        cal.recordStraightDrift(true, 48.0, Math.toRadians(4.5));
        cal.recordStraightDrift(false, 48.0, Math.toRadians(-3.0));
        cal.recordStrafeDrift(36.0, Math.toRadians(3.6));

        SensorRunSummary s = cal.computeSensorCorrections(
                new double[]{1.0, 1.0, 1.0, 1.0}, 0.0, 0.0, 0.0, 0.0, 1.8);

        assertFalse(s.mechanicalBindWarning);
        // Bánh yếu (LF) phải được tăng trim > 1.0, bánh khỏe (RB) phải giảm trim < 1.0
        assertTrue("LF trim phai > 1.0", s.wheelTrims[0] > 1.05);
        assertTrue("RB trim phai < 1.0", s.wheelTrims[2] < 0.97);
        double avg = 0.25 * (s.wheelTrims[0] + s.wheelTrims[1] + s.wheelTrims[2] + s.wheelTrims[3]);
        assertEquals(1.0, avg, 1e-3);

        // Bị xoay trái (+) khi tiến -> forwardYawTrim phải âm để kéo lại phải
        assertTrue(s.forwardYawTrim < 0.0);
        // Bị xoay phải (-) khi lùi -> reverseYawTrim phải dương
        assertTrue(s.reverseYawTrim > 0.0);
        assertTrue(s.strafeYawTrim < 0.0);
        // Có sai số góc tĩnh 1.8 deg -> headingIGain được bật dương
        assertTrue(s.suggestedHeadingIGain >= 0.4);
    }

    @Test
    public void flagsMechanicalBindWhenOneWheelLagsOver20Percent() {
        StraightLineDriftCalibrator cal = new StraightLineDriftCalibrator();
        for (int i = 0; i < 15; i++) {
            cal.addStraightCruiseWheelSpeeds(700.0, 1000.0, 1000.0, 1000.0, true);
        }
        SensorRunSummary s = cal.computeSensorCorrections(
                new double[]{1.0, 1.0, 1.0, 1.0}, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertTrue(s.mechanicalBindWarning);
    }

    @Test
    public void eliminatesUnobservableFieldLateralDriftWithoutFightingLocalizer() {
        // Vật lý thực tế trên sàn: bánh con lăn Mecanum kéo lệch sang TRÁI +0.075 inch mỗi inch tiến
        // (đi 48 inch bị lệch +3.6 inch sang trái dù đồ thị encoder báo y = 0.0!)
        final double truePhysicalSkew = 0.075;
        final double dist = 48.0;

        double estFwdRatio = 0.0;
        double estRevRatio = 0.0;
        double inPerTick = 0.0317;
        double fwdYaw = 0.0;
        double revYaw = 0.0;

        for (int iter = 0; iter < 3; iter++) {
            // Mô phỏng FollowTrajectoryAction: lệnh bánh dy_enc = -estFwdRatio * dist
            double dyEnc = -estFwdRatio * dist;
            // Vị trí thực tế trên sàn: dy_real = dy_enc + truePhysicalSkew * dist
            double realLatErr = dyEnc + truePhysicalSkew * dist;
            // DriveLocalizer đã đồng bộ mô hình: dy_localizer = dy_enc + estFwdRatio * dist == 0.0!
            double localizerY = dyEnc + estFwdRatio * dist;
            assertEquals("Localizer khong duoc danh nhau voi lenh bu", 0.0, localizerY, 1e-9);

            FieldCorrectionUpdate upd = StraightLineDriftCalibrator.updateFromMeasuredFieldDrift(
                    true, dist, realLatErr, 0.0, 0.0,
                    estFwdRatio, estRevRatio, inPerTick, fwdYaw, revYaw, 0.85);
            estFwdRatio = upd.updatedForwardLatDriftRatio;
            if (upd.converged) {
                break;
            }
        }

        double finalRealLatErr = (-estFwdRatio * dist) + (truePhysicalSkew * dist);
        assertTrue("Sau 2-3 luot ILC sai so thuc te phai < 0.2 in, hien tai=" + finalRealLatErr,
                Math.abs(finalRealLatErr) < 0.2);
    }

    @Test
    public void correctsReverseLateralDriftAndDistanceOvershootSignCorrectly() {
        // 1. Lượt lùi (dx = -48 in) bị lệch sang TRÁI +2.4 in
        final double trueRevSkew = -0.05; // dy_real = dy_enc + (-0.05)*(-48) = +2.4 in
        double estRevRatio = 0.0;
        for (int iter = 0; iter < 3; iter++) {
            double signedDx = -48.0;
            double dyEnc = -estRevRatio * signedDx;
            double realLatErr = dyEnc + trueRevSkew * signedDx;
            FieldCorrectionUpdate upd = StraightLineDriftCalibrator.updateFromMeasuredFieldDrift(
                    false, 48.0, realLatErr, 0.0, 0.0,
                    0.0, estRevRatio, 0.0317, 0.0, 0.0, 0.85);
            estRevRatio = upd.updatedReverseLatDriftRatio;
        }
        assertEquals(trueRevSkew, estRevRatio, 0.005);

        // 2. Chạy lệnh 48 in nhưng thực tế đi LỐ +2.4 in (tức đi thật 50.4 in)
        // -> inPerTick thực tế phải LỚN HƠN để lần sau đi ít tick hơn và dừng đúng 48 in
        double oldInPerTick = 0.0300;
        FieldCorrectionUpdate distUpd = StraightLineDriftCalibrator.updateFromMeasuredFieldDrift(
                true, 48.0, 0.0, 2.4, 0.0,
                0.0, 0.0, oldInPerTick, 0.0, 0.0, 1.0);
        assertEquals(oldInPerTick * (50.4 / 48.0), distUpd.updatedInPerTick, 1e-6);
    }
}
