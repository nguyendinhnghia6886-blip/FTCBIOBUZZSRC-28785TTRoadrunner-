package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator.LegMeasurement;
import org.firstinspires.ftc.teamcode.tuning.auto.core.ScaleCalibrationCalculator.Result;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

import static org.junit.Assert.*;

public class ScaleCalibrationCalculatorTest {
    private final ScaleCalibrationCalculator calc = new ScaleCalibrationCalculator(0.15);

    @Test
    public void forwardAndLateralTickFormulasMatchRoadRunner() {
        assertEquals(1000.0, ScaleCalibrationCalculator.forwardTicks(1000, 1000, 1000, 1000), 1e-9);
        assertEquals(1000.0, ScaleCalibrationCalculator.lateralTicks(-1000, 1000, -1000, 1000), 1e-9);
        assertEquals(0.0, ScaleCalibrationCalculator.lateralTicks(1000, 1000, 1000, 1000), 1e-9);
    }

    @Test
    public void averagesTwoConsistentLegs() {
        Result r = calc.compute(Arrays.asList(
                new LegMeasurement(1510.0, 48.0),
                new LegMeasurement(-1516.0, 48.0)
        ));
        assertTrue(r.isValid());
        assertEquals(96.0 / 3026.0, r.inchesPerTick, 1e-9);
        assertTrue(r.maxLegDiffRatio < 0.01);
    }

    @Test
    public void rejectsExcessiveAsymmetryBetweenLegs() {
        Result r = calc.compute(Arrays.asList(
                new LegMeasurement(1500.0, 48.0),
                new LegMeasurement(-1900.0, 48.0)
        ));
        assertFalse(r.isValid());
        assertNotNull(r.rejectionReason);
    }

    @Test
    public void rejectsInvalidInchesOrTinyTicks() {
        assertFalse(calc.compute(Collections.singletonList(new LegMeasurement(1500.0, 0.0))).isValid());
        assertFalse(calc.compute(Collections.singletonList(new LegMeasurement(10.0, 48.0))).isValid());
        assertFalse(calc.compute(Collections.emptyList()).isValid());
    }
}
