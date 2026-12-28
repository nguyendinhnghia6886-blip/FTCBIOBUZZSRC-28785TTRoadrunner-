package org.firstinspires.ftc.teamcode.tuning.auto.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Bộ tối ưu hóa Feedback Gains an toàn (Coordinate-wise Safe Bracket Search + Refinement)
 * cho Road Runner v1.0:
 *  1. Tìm Position Gain tối ưu (axialGain / lateralGain / headingGain) bằng mở rộng an toàn
 *     và dừng ngay khi phát hiện dao động/vọt lố/abort, sau đó tinh chỉnh cục bộ quanh điểm tốt nhất.
 *  2. Chỉ kích hoạt tìm Velocity Damping Gain (*VelGain) khi Position Gain tốt nhất vẫn còn
 *     overshoot hoặc oscillation vượt ngưỡng, và chỉ giữ VelGain nếu cải thiện mất mát >= 10%.
 *  3. Tìm hệ số bù đi lùi (reverseLateralGain / reverseHeadingGain) khi lượt lùi kém hơn lượt tiến.
 */
public final class FeedbackGainOptimizer {
    public interface TrialEvaluator {
        TrackingMetrics.Snapshot evaluate(double gain);
    }

    public interface GainPairEvaluator {
        TrackingMetrics.Snapshot evaluate(double positionGain, double velocityGain);
    }

    public static final class TrialRecord {
        public final double gain;
        public final TrackingMetrics.Snapshot metrics;

        public TrialRecord(double gain, TrackingMetrics.Snapshot metrics) {
            this.gain = gain;
            this.metrics = metrics;
        }
    }

    public static final class AxisOptimizationResult {
        public final double positionGain;
        public final double velocityGain;
        public final boolean velocityGainEnabled;
        public final TrackingMetrics.Snapshot bestMetrics;
        public final List<TrialRecord> positionHistory;
        public final List<TrialRecord> velocityHistory;

        public AxisOptimizationResult(
                double positionGain,
                double velocityGain,
                boolean velocityGainEnabled,
                TrackingMetrics.Snapshot bestMetrics,
                List<TrialRecord> positionHistory,
                List<TrialRecord> velocityHistory
        ) {
            this.positionGain = positionGain;
            this.velocityGain = velocityGain;
            this.velocityGainEnabled = velocityGainEnabled;
            this.bestMetrics = bestMetrics;
            this.positionHistory = Collections.unmodifiableList(positionHistory);
            this.velocityHistory = Collections.unmodifiableList(velocityHistory);
        }
    }

    private FeedbackGainOptimizer() {}

    /**
     * Tối ưu 1 trục Position Gain trong khoảng an toàn [0, maxGain].
     *
     * @param coarseGrid danh sách ứng viên tăng dần an toàn (ví dụ {0, 2, 4, 6, 8, 10, 12})
     * @param maxGain    trần trên tuyệt đối
     * @param evaluator  hàm chạy thử nghiệm (trên robot thật hoặc mô phỏng JUnit)
     */
    public static List<TrialRecord> search1D(
            double[] coarseGrid,
            double maxGain,
            TrialEvaluator evaluator
    ) {
        List<TrialRecord> history = new ArrayList<>();
        double bestLoss = Double.POSITIVE_INFINITY;
        int bestIdx = -1;
        int consecutiveWorse = 0;

        for (double rawG : coarseGrid) {
            double g = Math.max(0.0, Math.min(maxGain, rawG));
            if (containsGain(history, g)) {
                continue;
            }
            TrackingMetrics.Snapshot snap = evaluator.evaluate(g);
            history.add(new TrialRecord(g, snap));
            double loss = snap.loss();

            if (snap.aborted) {
                // Dừng mở rộng ngay lập tức khi gain cao gây mất ổn định hoặc vượt ngưỡng an toàn
                break;
            }
            if (loss < bestLoss) {
                bestLoss = loss;
                bestIdx = history.size() - 1;
                consecutiveWorse = 0;
            } else {
                consecutiveWorse++;
                // Dừng sớm khi dao động tăng mạnh hoặc xấu đi 2 bước liên tiếp sau khi đã qua đáy
                if (snap.oscillationScore >= AutoTuneConfig.OSCILLATION_VEL_TRIGGER * 1.5 || consecutiveWorse >= 2) {
                    break;
                }
            }
        }

        if (bestIdx < 0) {
            return history;
        }

        // Pha tinh chỉnh cục bộ (thử trung điểm bên trái và bên phải ứng viên tốt nhất)
        double bestG = history.get(bestIdx).gain;
        double leftNeighbor = bestIdx > 0 ? history.get(bestIdx - 1).gain : -1.0;
        double rightNeighbor = bestIdx + 1 < history.size() ? history.get(bestIdx + 1).gain : -1.0;

        if (leftNeighbor >= 0.0 && Math.abs(bestG - leftNeighbor) >= 0.4) {
            double midLeft = round2(0.5 * (leftNeighbor + bestG));
            if (!containsGain(history, midLeft)) {
                history.add(new TrialRecord(midLeft, evaluator.evaluate(midLeft)));
            }
        }
        if (rightNeighbor >= 0.0 && Math.abs(rightNeighbor - bestG) >= 0.4) {
            double midRight = round2(0.5 * (bestG + rightNeighbor));
            if (midRight <= maxGain && !containsGain(history, midRight)) {
                history.add(new TrialRecord(midRight, evaluator.evaluate(midRight)));
            }
        }

        return history;
    }

    /**
     * Tối ưu trọn vẹn 1 trục: Position Gain + kích hoạt Velocity Gain có điều kiện khi cần.
     */
    public static AxisOptimizationResult optimizeAxis(
            double[] coarsePositionGrid,
            double maxPositionGain,
            double overshootTrigger,
            double oscillationTrigger,
            double[] velGainCandidates,
            double maxVelGain,
            TrialEvaluator positionEvaluator,
            GainPairEvaluator velocityEvaluator
    ) {
        List<TrialRecord> posHistory = search1D(coarsePositionGrid, maxPositionGain, positionEvaluator);
        TrialRecord bestPos = bestOf(posHistory);
        if (bestPos == null || bestPos.metrics.aborted) {
            TrackingMetrics.Snapshot fallback = bestPos == null
                    ? new TrackingMetrics(0.1).finish()
                    : bestPos.metrics;
            return new AxisOptimizationResult(0.0, 0.0, false, fallback, posHistory, Collections.emptyList());
        }

        boolean needsDamping = bestPos.metrics.overshoot > overshootTrigger
                || bestPos.metrics.oscillationScore > oscillationTrigger;

        if (!needsDamping || velocityEvaluator == null || velGainCandidates == null || velGainCandidates.length == 0) {
            return new AxisOptimizationResult(
                    bestPos.gain, 0.0, false, bestPos.metrics, posHistory, Collections.emptyList());
        }

        List<TrialRecord> velHistory = new ArrayList<>();
        velHistory.add(new TrialRecord(0.0, bestPos.metrics));
        double baseLoss = bestPos.metrics.loss();
        TrialRecord bestVel = velHistory.get(0);

        for (double rawKd : velGainCandidates) {
            double kd = Math.max(0.0, Math.min(maxVelGain, rawKd));
            if (kd <= 0.0 || containsGain(velHistory, kd)) continue;
            TrackingMetrics.Snapshot snap = velocityEvaluator.evaluate(bestPos.gain, kd);
            TrialRecord rec = new TrialRecord(kd, snap);
            velHistory.add(rec);
            if (snap.aborted) {
                break;
            }
            if (snap.loss() < bestVel.metrics.loss()) {
                bestVel = rec;
            }
        }

        // Chỉ giữ VelGain nếu thực sự giảm mất mát ít nhất 10% (tránh thêm nhiễu đạo hàm không cần thiết)
        boolean acceptVel = bestVel.gain > 0.0 && bestVel.metrics.loss() <= baseLoss * 0.90;
        if (acceptVel) {
            return new AxisOptimizationResult(
                    bestPos.gain, bestVel.gain, true, bestVel.metrics, posHistory, velHistory);
        }
        return new AxisOptimizationResult(
                bestPos.gain, 0.0, false, bestPos.metrics, posHistory, velHistory);
    }

    /**
     * Tối ưu hệ số bù khi đi lùi (reverseLateralGain / reverseHeadingGain) chỉ khi lượt lùi
     * sai số lớn hơn lượt tiến vượt ngưỡng reverseBiasTriggerRatio.
     */
    public static double optimizeReverseBonus(
            double forwardRms,
            double reverseRmsAtZero,
            double triggerRatio,
            double[] candidateBonuses,
            double maxReverseGain,
            TrialEvaluator reverseEvaluator
    ) {
        if (!Double.isFinite(forwardRms) || !Double.isFinite(reverseRmsAtZero)
                || reverseRmsAtZero <= Math.max(0.35, forwardRms * triggerRatio)) {
            return 0.0;
        }
        double bestGain = 0.0;
        double bestRms = reverseRmsAtZero;
        for (double rawG : candidateBonuses) {
            double g = Math.max(0.0, Math.min(maxReverseGain, rawG));
            if (g <= 0.0) continue;
            TrackingMetrics.Snapshot snap = reverseEvaluator.evaluate(g);
            if (snap.aborted) break;
            if (Double.isFinite(snap.rmsError) && snap.rmsError < bestRms * 0.95
                    && snap.oscillationScore < AutoTuneConfig.OSCILLATION_VEL_TRIGGER) {
                bestRms = snap.rmsError;
                bestGain = g;
            }
        }
        return bestGain;
    }

    public static TrialRecord bestOf(List<TrialRecord> records) {
        if (records == null || records.isEmpty()) {
            return null;
        }
        TrialRecord best = records.get(0);
        for (int i = 1; i < records.size(); i++) {
            TrialRecord r = records.get(i);
            if (r.metrics.loss() < best.metrics.loss()) {
                best = r;
            }
        }
        return best;
    }

    private static boolean containsGain(List<TrialRecord> history, double g) {
        for (TrialRecord r : history) {
            if (Math.abs(r.gain - g) < 1e-4) {
                return true;
            }
        }
        return false;
    }

    private static double round2(double v) {
        return Math.round(v * 100.0) / 100.0;
    }
}
