package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.KinematicLimitsAnalyzer;
import org.junit.Test;

import static org.junit.Assert.*;

public class KinematicLimitsAnalyzerTest {

    @Test
    public void computesConservativeLimitsAndRejectsWheelSlip() {
        double inPerTick = 0.03173;
        double trackWidthTicks = 820.9;
        double kS = 2.1;
        double kV = 0.00348;
        double kA = 0.00075;

        KinematicLimitsAnalyzer analyzer = new KinematicLimitsAnalyzer(
                inPerTick, trackWidthTicks, kS, kV, kA,
                12.0, 0.85, 0.78, 0.80, 0.75, 0.25
        );

        double dt = 0.02;
        // Pha tăng tốc mượt lên ~55 in/s (không trượt)
        for (int i = 0; i <= 40; i++) {
            double vIn = Math.min(55.0, i * 1.6);
            double vTicks = vIn / inPerTick;
            analyzer.addLinearSample(dt, vTicks, vTicks * 0.99, vTicks * 1.01, vTicks);
        }
        // Tiêm 3 mẫu trượt bánh nặng (1 bánh quay nhanh gấp đôi) -> phải bị loại bỏ
        for (int i = 0; i < 3; i++) {
            double vTicks = 50.0 / inPerTick;
            analyzer.addLinearSample(dt, vTicks * 1.8, vTicks * 0.7, vTicks, vTicks);
        }
        // Pha phanh giảm tốc mượt
        analyzer.resetLinearContinuity();
        for (int i = 0; i <= 25; i++) {
            double vIn = Math.max(0.0, 50.0 - i * 2.0);
            double vTicks = vIn / inPerTick;
            analyzer.addLinearSample(dt, vTicks, vTicks, vTicks, vTicks);
        }
        // Pha xoay
        for (int i = 0; i <= 30; i++) {
            double omega = Math.min(4.2, i * 0.22);
            analyzer.addAngularSample(dt, omega);
        }

        KinematicLimitsAnalyzer.Result res = analyzer.analyze();
        assertTrue("Expected valid limits, got: " + res.rejectionReason, res.isValid());
        assertEquals(3, res.rejectedSlipSamples);
        assertTrue(res.maxWheelVel > 20.0 && res.maxWheelVel <= 55.0 * 0.85 + 0.5);
        assertTrue(res.maxProfileAccel > 15.0);
        assertTrue(res.minProfileAccel < -15.0);
        assertTrue(res.maxAngVel > 1.5 && res.maxAngVel < 6.0);
        assertTrue(res.maxAngAccel > 1.0);
    }

    @Test
    public void failsWhenInsufficientLinearSamples() {
        KinematicLimitsAnalyzer analyzer = new KinematicLimitsAnalyzer(
                0.0317, 820.0, 2.1, 0.0035, 0.00075,
                12.0, 0.85, 0.78, 0.80, 0.75, 0.25
        );
        assertFalse(analyzer.analyze().isValid());
    }
}
