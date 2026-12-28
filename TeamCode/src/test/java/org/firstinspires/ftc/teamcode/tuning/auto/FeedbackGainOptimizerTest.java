package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.teamcode.tuning.auto.core.FeedbackGainOptimizer;
import org.firstinspires.ftc.teamcode.tuning.auto.core.FeedbackGainOptimizer.AxisOptimizationResult;
import org.firstinspires.ftc.teamcode.tuning.auto.core.TrackingMetrics;
import org.junit.Test;

import static org.junit.Assert.*;

public class FeedbackGainOptimizerTest {

    /**
     * Mô phỏng hệ truyền động bậc 2 có trễ điều khiển & nhiễu tải liên tục:
     *   x'' = -damping * x' + actuatorGain * (u_ff + kP * e + kD * e_dot) - disturbance
     * Kiểm chứng bộ tối ưu tự tìm được kP tốt, lùi khỏi vùng dao động và tự bật kD khi cần.
     */
    private static TrackingMetrics.Snapshot simulateClosedLoop(
            double kP, double kD, double damping, double disturbance) {
        TrackingMetrics metrics = new TrackingMetrics(0.15);
        double dt = 0.02;
        double x = 0.0;
        double v = 0.0;
        double targetDist = 48.0;
        double duration = 2.2;
        double delayedU = 0.0;

        for (int step = 0; step <= (int) (duration / dt); step++) {
            double t = step * dt;
            double s = Math.min(1.0, t / 1.6);
            // Smoothstep profile
            double targetX = targetDist * (3 * s * s - 2 * s * s * s);
            double targetV = s < 1.0 ? targetDist * (6 * s - 6 * s * s) / 1.6 : 0.0;

            double err = targetX - x;
            double errVel = targetV - v;
            double cmdVel = targetV + kP * err + kD * errVel;
            double accel = damping * (cmdVel - v) - disturbance;
            // Mô phỏng trễ actuator 1 chu kỳ (gây dao động nếu kP quá lớn!)
            double appliedAccel = 0.45 * accel + 0.55 * delayedU;
            delayedU = accel;

            v += appliedAccel * dt;
            x += v * dt;

            double overshoot = Math.max(0.0, x - targetDist);
            double pseudoPower = Math.min(1.2, Math.abs(cmdVel) / 60.0);
            if (Math.abs(err) > 18.0) {
                metrics.markAborted("Diverged");
                break;
            }
            metrics.addSample(dt, err, overshoot, pseudoPower);
        }
        return metrics.finish();
    }

    @Test
    public void convergesToLowErrorGainAndAvoidsInstability() {
        double[] grid = {0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0};
        AxisOptimizationResult res = FeedbackGainOptimizer.optimizeAxis(
                grid, 14.0, 1.5, 2.5,
                new double[]{0.15, 0.35, 0.60}, 2.0,
                g -> simulateClosedLoop(g, 0.0, 6.0, 12.0),
                (bestG, kd) -> simulateClosedLoop(bestG, kd, 6.0, 12.0)
        );

        TrackingMetrics.Snapshot openLoop = simulateClosedLoop(0.0, 0.0, 6.0, 12.0);
        assertTrue("kP phai > 0 khi co nhieu tai", res.positionGain >= 2.0);
        assertTrue("Mất mát phải giảm mạnh so với open-loop", res.bestMetrics.loss() < openLoop.loss() * 0.5);
        assertFalse(res.bestMetrics.aborted);
    }

    @Test
    public void activatesVelocityGainOnlyWhenOvershootExceedsThreshold() {
        double[] grid = {0.0, 2.0, 4.0, 6.0, 8.0};

        // 1. Trường hợp hệ có vọt lố & dao động ở kD=0, kD dương giảm mạnh mất mát -> bật VelGain
        AxisOptimizationResult underdamped = FeedbackGainOptimizer.optimizeAxis(
                grid, 10.0, 1.0, 2.0,
                new double[]{0.15, 0.35, 0.60}, 2.0,
                g -> {
                    double rms = 0.8 + 0.3 * Math.abs(g - 4.0);
                    double over = 2.2; // vượt ngưỡng 1.0
                    double osc = 2.5;
                    return new TrackingMetrics.Snapshot(rms, rms + over, 0.4, over, osc, 0.0, 100, false, "");
                },
                (bestG, kd) -> {
                    // kD = 0.35 làm hết overshoot và giảm sâu oscillation
                    double dampFactor = Math.abs(kd - 0.35);
                    double rms = 0.7 + 0.5 * dampFactor;
                    double over = 0.2 + 2.0 * dampFactor;
                    double osc = 0.2 + 1.5 * dampFactor;
                    return new TrackingMetrics.Snapshot(rms, rms + over, 0.2, over, osc, 0.0, 100, false, "");
                }
        );
        assertTrue("He co overshoot vuot nguong phai kich hoat VelGain", underdamped.velocityGainEnabled);
        assertEquals(0.35, underdamped.velocityGain, 1e-6);

        // 2. Trường hợp hệ vốn đã êm (ngưỡng trigger cao) -> không bật VelGain
        AxisOptimizationResult overdamped = FeedbackGainOptimizer.optimizeAxis(
                grid, 10.0, 5.0, 10.0,
                new double[]{0.15, 0.35, 0.60}, 2.0,
                g -> simulateClosedLoop(g, 0.0, 7.0, 8.0),
                (bestG, kd) -> simulateClosedLoop(bestG, kd, 7.0, 8.0)
        );
        assertFalse(overdamped.velocityGainEnabled);
        assertEquals(0.0, overdamped.velocityGain, 1e-9);
    }

    @Test
    public void tunesReverseBonusOnlyWhenReverseIsWorseThanForward() {
        // Không lệch -> giữ 0.0
        double noBias = FeedbackGainOptimizer.optimizeReverseBonus(
                0.8, 0.9, 1.25, new double[]{0.5, 1.0, 1.5}, 3.0,
                g -> new TrackingMetrics.Snapshot(0.5, 0.6, 0.2, 0.0, 0.0, 0.0, 50, false, "")
        );
        assertEquals(0.0, noBias, 1e-9);

        // Lùi lệch gấp đôi tiến -> tìm hệ số bù tốt nhất (1.0)
        double withBias = FeedbackGainOptimizer.optimizeReverseBonus(
                0.8, 1.8, 1.25, new double[]{0.5, 1.0, 1.5}, 3.0,
                g -> {
                    double rms = 0.7 + 0.8 * Math.abs(g - 1.0);
                    return new TrackingMetrics.Snapshot(rms, rms * 1.2, 0.2, 0.0, 0.0, 0.0, 50, false, "");
                }
        );
        assertEquals(1.0, withBias, 1e-9);
    }
}
