package org.firstinspires.ftc.teamcode.tuning.auto.stages;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;

/**
 * Giao diện chuẩn cho từng giai đoạn tự động đo Road Runner (01 -> 06).
 */
public interface AutoTuneStage {
    final class StageOutcome {
        public final AutoTuneProfile.StageStatus status;
        public final String headline;
        public final String details;

        public StageOutcome(AutoTuneProfile.StageStatus status, String headline, String details) {
            this.status = status;
            this.headline = headline;
            this.details = details;
        }

        public static StageOutcome pass(String headline, String details) {
            return new StageOutcome(AutoTuneProfile.StageStatus.PASS, headline, details);
        }

        public static StageOutcome warn(String headline, String details) {
            return new StageOutcome(AutoTuneProfile.StageStatus.WARN, headline, details);
        }

        public static StageOutcome fail(String headline, String details) {
            return new StageOutcome(AutoTuneProfile.StageStatus.FAIL, headline, details);
        }

        public static StageOutcome skipped(String headline) {
            return new StageOutcome(AutoTuneProfile.StageStatus.NOT_RUN, headline, "Nguoi dung bo qua buoc nay.");
        }
    }

    int stageNumber();

    String shortTitle();

    String preparationHint();

    StageOutcome run(AutoTuneContext ctx);
}
