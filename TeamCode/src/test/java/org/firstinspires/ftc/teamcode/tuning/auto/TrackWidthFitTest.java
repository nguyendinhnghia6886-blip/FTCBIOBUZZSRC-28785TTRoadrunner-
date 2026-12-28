package org.firstinspires.ftc.teamcode.tuning.auto;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.Twist2dDual;

import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackWidthFit;
import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.*;

public class TrackWidthFitTest {

    @Test
    public void matchesRoadRunnerMecanumKinematicsExactly() {
        double inPerTick = 0.03173214634875743;
        double trueTrackWidthTicks = 820.9124534858705;
        MecanumKinematics kin = new MecanumKinematics(inPerTick * trueTrackWidthTicks, 1.025);

        // Xoay thuần +0.5 rad theo MecanumKinematics Road Runner 1.0: wheelDelta = +/- trackWidth * dTheta
        double dTheta = 0.5;
        double wheelDeltaTicks = trueTrackWidthTicks * dTheta;
        double lf = -wheelDeltaTicks;
        double lb = -wheelDeltaTicks;
        double rb = wheelDeltaTicks;
        double rf = wheelDeltaTicks;

        Twist2dDual<Time> twist = kin.forward(new MecanumKinematics.WheelIncrements<>(
                new DualNum<Time>(new double[]{lf * inPerTick, 0.0}),
                new DualNum<Time>(new double[]{lb * inPerTick, 0.0}),
                new DualNum<Time>(new double[]{rb * inPerTick, 0.0}),
                new DualNum<Time>(new double[]{rf * inPerTick, 0.0})
        ));

        assertEquals(dTheta, twist.angle.value(), 1e-9);
        assertEquals(trueTrackWidthTicks, TrackWidthFit.angularWheelTicks(lf, lb, rb, rf) / dTheta, 1e-9);
    }

    @Test
    public void recoversTrackWidthAcrossWraparoundWithNoise() {
        double trueTw = 820.5;
        TrackWidthFit fit = new TrackWidthFit(0.98, 0.15);
        Random rng = new Random(42);

        // Xoay CCW 1.5 vòng (540 deg -> nhiều lần đi qua biên +/-PI)
        fit.startLeg(true);
        double yaw = 0.0;
        for (int i = 0; i <= 150; i++) {
            double rawYaw = TrackWidthFit.wrapRad(yaw);
            double w = trueTw * yaw;
            double noise = rng.nextGaussian() * 2.0;
            fit.addSample(true, rawYaw, -w + noise, -w - noise, w + noise, w - noise);
            yaw += Math.toRadians(3.6);
        }

        // Xoay CW 1.5 vòng
        fit.startLeg(false);
        yaw = 0.0;
        for (int i = 0; i <= 150; i++) {
            double rawYaw = TrackWidthFit.wrapRad(yaw);
            double w = trueTw * yaw;
            double noise = rng.nextGaussian() * 2.0;
            fit.addSample(false, rawYaw, -w + noise, -w - noise, w + noise, w - noise);
            yaw -= Math.toRadians(3.6);
        }

        TrackWidthFit.Result res = fit.fit();
        assertTrue("Expected valid fit, got: " + res.rejectionReason, res.isValid());
        assertEquals(trueTw, res.trackWidthTicks, 3.0);
        assertTrue(res.minR2 > 0.999);
        assertTrue(res.symmetryDiffRatio < 0.01);
    }

    @Test
    public void rejectsInvertedImu() {
        TrackWidthFit fit = new TrackWidthFit(0.98, 0.15);
        double trueTw = 800.0;

        fit.startLeg(true);
        for (int i = 0; i <= 60; i++) {
            double yaw = i * Math.toRadians(5.0);
            double w = 0.5 * trueTw * yaw;
            // IMU đảo dấu (-yaw)
            fit.addSample(true, TrackWidthFit.wrapRad(-yaw), -w, -w, w, w);
        }
        fit.startLeg(false);
        for (int i = 0; i <= 60; i++) {
            double yaw = -i * Math.toRadians(5.0);
            double w = 0.5 * trueTw * yaw;
            fit.addSample(false, TrackWidthFit.wrapRad(-yaw), -w, -w, w, w);
        }

        TrackWidthFit.Result res = fit.fit();
        assertFalse(res.isValid());
        assertTrue(res.rejectionReason.contains("bi am"));
    }
}
