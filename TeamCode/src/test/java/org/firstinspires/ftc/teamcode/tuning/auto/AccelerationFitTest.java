package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.AccelerationFit;
import org.junit.Test;

import static org.junit.Assert.*;

public class AccelerationFitTest {

    @Test
    public void recoversKaFromSyntheticTrapezoidalProfile() {
        double kS = 2.1;
        double kV = 0.00348;
        double trueKA = 0.00082;
        double inPerTick = 0.03173;

        AccelerationFit fit = new AccelerationFit(kS, kV, inPerTick);
        double dt = 0.02;

        // Mô phỏng lượt tiến (tăng tốc -> hành trình -> giảm tốc) và lượt lùi
        for (int leg = 0; leg < 2; leg++) {
            boolean forwards = (leg == 0);
            int sign = forwards ? 1 : -1;
            fit.resetWindow();

            double v = sign * 80.0; // ticks/s
            for (int step = 0; step < 90; step++) {
                double accel;
                if (step < 30) {
                    accel = sign * 900.0; // tăng tốc
                } else if (step < 60) {
                    accel = 0.0;          // cruise
                } else {
                    accel = -sign * 900.0; // giảm tốc
                }
                double vNext = v + accel * dt;
                double vMid = 0.5 * (v + vNext);
                double volts = sign * kS + kV * vMid + trueKA * accel;
                fit.add(dt, v, vNext, volts, forwards);
                v = vNext;
            }
        }

        assertNull("Expected no rejection, got: " + fit.rejection(), fit.rejection());
        assertTrue(fit.getForwardWindows() >= 2);
        assertTrue(fit.getReverseWindows() >= 2);
        assertEquals(trueKA, fit.estimate(), 1e-5);
    }

    @Test
    public void rejectsInsufficientReverseData() {
        AccelerationFit fit = new AccelerationFit(2.0, 0.0035, 0.0317);
        double dt = 0.02;
        double v = 100.0;
        for (int i = 0; i < 30; i++) {
            double vNext = v + 800.0 * dt;
            double volts = 2.0 + 0.0035 * (0.5 * (v + vNext)) + 0.0008 * 800.0;
            fit.add(dt, v, vNext, volts, true);
            v = vNext;
        }
        assertNotNull(fit.rejection());
    }
}
