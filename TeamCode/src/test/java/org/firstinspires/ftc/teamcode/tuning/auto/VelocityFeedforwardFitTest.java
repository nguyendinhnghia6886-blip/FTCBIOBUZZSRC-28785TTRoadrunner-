package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.VelocityFeedforwardFit;
import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.*;

public class VelocityFeedforwardFitTest {

    @Test
    public void recoversKsAndKvUnderVoltageSagAndNoiseAndOutliers() {
        double trueKS = 2.05;
        double trueKV = 0.0035;
        double inPerTick = 0.0317;
        VelocityFeedforwardFit fit = new VelocityFeedforwardFit(inPerTick, 2.0, 45.0, 0.95, 0.20);
        Random rng = new Random(123);

        // Chạy mô phỏng ramp tiến và lùi với điện áp pin tụt nhẹ từ 12.8V -> 12.1V
        for (int dir = 0; dir < 2; dir++) {
            boolean forwards = (dir == 0);
            int sign = forwards ? 1 : -1;
            fit.resetContinuity();
            double dt = 0.02;
            for (int step = 0; step < 120; step++) {
                double t = step * dt;
                double powerMag = 0.16 + 0.22 * t; // từ 0.16 lên ~0.68
                double voltage = 12.8 - 0.5 * (step / 120.0);
                double appliedVolts = powerMag * voltage;
                double trueSpeedTicks = Math.max(0.0, (appliedVolts - trueKS) / trueKV);

                // Tiêm nhiễu đo + 2 điểm outlier trượt bánh đột ngột
                double measVel = sign * (trueSpeedTicks + rng.nextGaussian() * 8.0);
                if (step == 50 || step == 85) {
                    measVel = sign * (trueSpeedTicks * 1.45);
                }
                fit.addSample(dt, measVel, sign * powerMag, voltage, forwards);
            }
        }

        VelocityFeedforwardFit.Result res = fit.fit();
        assertTrue("Expected valid fit, got: " + res.rejectionReason, res.isValid());
        assertEquals(trueKS, res.kS, 0.08);
        assertEquals(trueKV, res.kV, 0.00012);
        assertTrue(res.minR2 > 0.99);
        assertTrue(res.kvSymmetryDiffRatio < 0.05);
    }

    @Test
    public void filtersOutSaturatedCommands() {
        VelocityFeedforwardFit fit = new VelocityFeedforwardFit(0.0317, 2.0, 45.0, 0.95, 0.20);
        for (int i = 0; i < 40; i++) {
            // Công suất bão hòa 1.0 -> bị lọc hoàn toàn
            fit.addSample(0.02, 1500.0 + i * 2.0, 1.0, 12.5, true);
            fit.addSample(0.02, -1500.0 - i * 2.0, -1.0, 12.5, false);
        }
        assertEquals(0, fit.getForwardSampleCount());
        assertEquals(0, fit.getReverseSampleCount());
        assertFalse(fit.fit().isValid());
    }
}
