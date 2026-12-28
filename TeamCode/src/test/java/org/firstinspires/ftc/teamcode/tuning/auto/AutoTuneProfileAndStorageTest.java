package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneStorage;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;

import static org.junit.Assert.*;

public class AutoTuneProfileAndStorageTest {
    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    @Test
    public void roundTripJsonAndAtomicStorageAndJavaSnippet() throws Exception {
        File dir = tmp.newFolder("rr_autotune");
        AutoTuneStorage storage = new AutoTuneStorage(dir);

        AutoTuneProfile original = new AutoTuneProfile();
        original.inPerTick = 0.031912345678901;
        original.lateralInPerTick = 0.030812345678901;
        original.trackWidthTicks = 815.42;
        original.kS = 2.045;
        original.kV = 0.00351;
        original.kA = 0.00079;
        original.maxWheelVel = 42.5;
        original.minProfileAccel = -38.0;
        original.maxProfileAccel = 44.0;
        original.maxAngVel = 3.2;
        original.maxAngAccel = 3.5;
        original.axialGain = 6.5;
        original.lateralGain = 7.0;
        original.headingGain = 5.5;
        original.axialVelGain = 0.25;
        original.reverseLateralGain = 0.5;
        original.reverseHeadingGain = 1.0;
        original.leftFrontTrim = 1.04;
        original.leftBackTrim = 0.99;
        original.rightBackTrim = 0.97;
        original.rightFrontTrim = 1.00;
        original.forwardLateralDriftRatio = 0.042;
        original.reverseLateralDriftRatio = -0.018;
        original.forwardYawTrim = -0.0025;
        original.reverseYawTrim = 0.0015;
        original.strafeYawTrim = -0.0030;
        original.headingIGain = 1.1;
        original.stage01Hardware = AutoTuneProfile.StageStatus.PASS;
        original.stage06Feedback = AutoTuneProfile.StageStatus.PASS;
        original.stage07StraightAlign = AutoTuneProfile.StageStatus.PASS;
        original.trackWidthR2 = 0.9985;
        original.feedforwardR2 = 0.9961;
        original.validationAxialRmsIn = 0.72;
        original.lastSummary = "Test \"quoted\" \\ summary";

        assertTrue(storage.save(original));
        assertTrue(storage.getParamsFile().exists());
        assertTrue(storage.getReportFile().exists());

        AutoTuneProfile loaded = storage.loadIfPresent();
        assertNotNull(loaded);
        assertEquals(original.inPerTick, loaded.inPerTick, 1e-12);
        assertEquals(original.trackWidthTicks, loaded.trackWidthTicks, 1e-6);
        assertEquals(original.kS, loaded.kS, 1e-6);
        assertEquals(original.kV, loaded.kV, 1e-8);
        assertEquals(original.kA, loaded.kA, 1e-8);
        assertEquals(original.axialGain, loaded.axialGain, 1e-6);
        assertEquals(original.reverseHeadingGain, loaded.reverseHeadingGain, 1e-6);
        assertEquals(original.leftFrontTrim, loaded.leftFrontTrim, 1e-6);
        assertEquals(original.forwardLateralDriftRatio, loaded.forwardLateralDriftRatio, 1e-6);
        assertEquals(original.headingIGain, loaded.headingIGain, 1e-6);
        assertEquals(AutoTuneProfile.StageStatus.PASS, loaded.stage06Feedback);
        assertEquals(AutoTuneProfile.StageStatus.PASS, loaded.stage07StraightAlign);
        assertEquals(original.lastSummary, loaded.lastSummary);

        // Kiểm tra áp dụng sang MecanumDrive.Params
        MecanumDrive.Params params = new MecanumDrive.Params();
        assertTrue(storage.loadIntoParamsIfPresent(params));
        assertEquals(original.axialGain, params.axialGain, 1e-6);
        assertEquals(original.minProfileAccel, params.minProfileAccel, 1e-6);

        // Kiểm tra đoạn code Java copy-paste
        String snippet = loaded.toJavaParamsSnippet();
        assertTrue(snippet.contains("public double inPerTick = "));
        assertTrue(snippet.contains("public double axialGain = 6.5000;"));
        assertTrue(snippet.contains("public double reverseHeadingGain = 1.0000;"));
        assertTrue(snippet.contains("public double leftFrontTrim = 1.0400;"));
        assertTrue(snippet.contains("public double forwardLateralDriftRatio = 0.042000;"));
        assertTrue(snippet.contains("public double headingIGain = 1.1000;"));
    }

    @Test
    public void corruptedJsonFallsBackSafelyWithoutThrowing() throws Exception {
        File dir = tmp.newFolder("rr_corrupt");
        AutoTuneStorage storage = new AutoTuneStorage(dir);
        try (FileOutputStream fos = new FileOutputStream(storage.getParamsFile())) {
            fos.write("{ broken json ::: ".getBytes(StandardCharsets.UTF_8));
        }

        assertNull(storage.loadIfPresent());
        assertFalse(storage.getLastError().isEmpty());

        MecanumDrive.Params params = new MecanumDrive.Params();
        double beforeKs = params.kS;
        assertFalse(storage.loadIntoParamsIfPresent(params));
        assertEquals(beforeKs, params.kS, 1e-12);
    }
}
