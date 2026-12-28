package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.HardwareDiagnosticsAnalyzer;
import org.firstinspires.ftc.teamcode.tuning.auto.core.HardwareDiagnosticsAnalyzer.Report;
import org.firstinspires.ftc.teamcode.tuning.auto.core.HardwareDiagnosticsAnalyzer.WheelPulseObservation;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.Assert.*;

public class HardwareDiagnosticsAnalyzerTest {
    private final HardwareDiagnosticsAnalyzer analyzer =
            new HardwareDiagnosticsAnalyzer(15, 8.0, 11.5);

    private static List<WheelPulseObservation> healthyPulses() {
        return Arrays.asList(
                new WheelPulseObservation(0, new int[]{120, 2, -1, 0}),
                new WheelPulseObservation(1, new int[]{1, 115, 0, -2}),
                new WheelPulseObservation(2, new int[]{0, -1, 118, 2}),
                new WheelPulseObservation(3, new int[]{-1, 0, 1, 122})
        );
    }

    @Test
    public void healthyRobotPasses() {
        Report r = analyzer.analyze(healthyPulses(), 22.5, 12.8);
        assertEquals(AutoTuneProfile.StageStatus.PASS, r.status);
        assertTrue(r.errors.isEmpty());
        assertTrue(r.warnings.isEmpty());
        assertTrue(r.passed());
    }

    @Test
    public void lowBatteryProducesWarningNotFailure() {
        Report r = analyzer.analyze(healthyPulses(), 20.0, 11.1);
        assertEquals(AutoTuneProfile.StageStatus.WARN, r.status);
        assertTrue(r.errors.isEmpty());
        assertEquals(1, r.warnings.size());
        assertTrue(r.passed());
    }

    @Test
    public void unpluggedEncoderFailsWithActionableHint() {
        List<WheelPulseObservation> pulses = Arrays.asList(
                new WheelPulseObservation(0, new int[]{120, 0, 0, 0}),
                new WheelPulseObservation(1, new int[]{0, 2, 0, 0}), // leftBack chết encoder
                new WheelPulseObservation(2, new int[]{0, 0, 115, 0}),
                new WheelPulseObservation(3, new int[]{0, 0, 0, 118})
        );
        Report r = analyzer.analyze(pulses, 19.0, 12.7);
        assertEquals(AutoTuneProfile.StageStatus.FAIL, r.status);
        assertFalse(r.passed());
        assertTrue(r.errors.get(0).contains("leftBack"));
    }

    @Test
    public void crossWiredEncoderIsDetected() {
        List<WheelPulseObservation> pulses = Arrays.asList(
                new WheelPulseObservation(0, new int[]{0, 130, 0, 0}), // kích LF nhưng LB quay
                new WheelPulseObservation(1, new int[]{125, 0, 0, 0}),
                new WheelPulseObservation(2, new int[]{0, 0, 118, 0}),
                new WheelPulseObservation(3, new int[]{0, 0, 0, 120})
        );
        Report r = analyzer.analyze(pulses, 18.0, 12.6);
        assertEquals(AutoTuneProfile.StageStatus.FAIL, r.status);
        assertTrue(r.errors.get(0).contains("cam cheo"));
    }

    @Test
    public void reversedEncoderAndInvertedImuBothFail() {
        List<WheelPulseObservation> pulses = Arrays.asList(
                new WheelPulseObservation(0, new int[]{-110, 0, 0, 0}),
                new WheelPulseObservation(1, new int[]{0, 115, 0, 0}),
                new WheelPulseObservation(2, new int[]{0, 0, 112, 0}),
                new WheelPulseObservation(3, new int[]{0, 0, 0, 120})
        );
        Report r = analyzer.analyze(pulses, -24.0, 12.5);
        assertEquals(AutoTuneProfile.StageStatus.FAIL, r.status);
        assertEquals(2, r.errors.size());
        assertTrue(r.errors.get(0).contains("nguoc chieu"));
        assertTrue(r.errors.get(1).contains("IMU bi nguoc dau"));
    }
}
