package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneProfile;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.AutoTuneContext;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.AutoTuneStage;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage01HardwareCheck;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage02ScaleCalibration;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage03TrackWidthTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage04FeedforwardTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage05KinematicLimitsTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage06FeedbackAndValidationTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage07StraightLineAlignment;

import java.util.Arrays;
import java.util.List;

/**
 * OpMode trung tâm cho hệ thống Road Runner Auto-Tuning Suite.
 * Cho phép chạy trọn gói cả 6 giai đoạn liên tiếp (có dừng xác nhận & lái tay về vạch giữa các bước)
 * hoặc chọn nhảy trực tiếp tới bất kỳ bước nào từ 01 đến 06.
 */
@TeleOp(name = "00 - AutoTuning Wizard (All Stages)", group = "AutoTuning")
public final class AutoTuningWizardOpMode extends LinearOpMode {
    private static final List<AutoTuneStage> STAGES = Arrays.asList(
            new Stage01HardwareCheck(),
            new Stage02ScaleCalibration(),
            new Stage03TrackWidthTuner(),
            new Stage04FeedforwardTuner(),
            new Stage05KinematicLimitsTuner(),
            new Stage06FeedbackAndValidationTuner(),
            new Stage07StraightLineAlignment()
    );

    @Override
    public void runOpMode() {
        AutoTuneContext ctx = new AutoTuneContext(this);

        ctx.telemetry.addData(">>", "Road Runner Auto-Tuning Wizard da san sang!");
        ctx.telemetry.addData("File luu", ctx.storage.getReportFile().getAbsolutePath());
        ctx.telemetry.addData("Pin", "%.2f V", ctx.readVoltage());
        ctx.telemetry.addLine("Bam START de mo menu chon buoc.");
        ctx.telemetry.update();

        waitForStart();

        // Index 0 = Chay tron goi 01 -> 06; Index 1..6 = Chay rieng tung buoc
        int selectedIndex = 0;
        boolean prevLeft = false, prevRight = false, prevA = false, prevX = false, prevY = false;
        String lastMessage = "Chon che do bang D-pad Trai/Phai roi bam A.";

        try {
            while (opModeIsActive() && !isStopRequested()) {
                boolean left = gamepad1.dpad_left;
                boolean right = gamepad1.dpad_right;
                boolean a = gamepad1.a;
                boolean x = gamepad1.x;
                boolean y = gamepad1.y;

                if (right && !prevRight) {
                    selectedIndex = (selectedIndex + 1) % (STAGES.size() + 1);
                }
                if (left && !prevLeft) {
                    selectedIndex = (selectedIndex + STAGES.size()) % (STAGES.size() + 1);
                }

                if (x && !prevX) {
                    ctx.awaitReadyWithManualDrive(
                            "Che do lai tay ve vach xuat phat",
                            "Lai robot ve vi tri mong muon, bam A hoac B de quay lai menu.",
                            false
                    );
                    lastMessage = "Da quay lai menu tu che do lai tay.";
                } else if (y && !prevY) {
                    boolean saved = ctx.applyAndSaveProfile("Xuat bao cao thu cong tu Wizard");
                    lastMessage = saved
                            ? "Da luu file bao cao: " + ctx.storage.getReportFile().getAbsolutePath()
                            : "Loi luu file: " + ctx.storage.getLastError();
                    showJavaSnippetScreen(ctx);
                } else if (a && !prevA) {
                    ctx.waitForButtonsReleased();
                    if (selectedIndex == 0) {
                        lastMessage = runAllStagesSequentially(ctx);
                    } else {
                        AutoTuneStage stage = STAGES.get(selectedIndex - 1);
                        lastMessage = runSingleStageWithConfirm(ctx, stage, false);
                    }
                }

                prevLeft = left;
                prevRight = right;
                prevA = a;
                prevX = x;
                prevY = y;

                String modeLabel = selectedIndex == 0
                        ? "[ALL] Chay tron goi 01 -> 07"
                        : STAGES.get(selectedIndex - 1).shortTitle();

                ctx.telemetry.addData("=== ROAD RUNNER AUTO-TUNING WIZARD ===", "");
                ctx.telemetry.addData("Dang chon", modeLabel);
                ctx.telemetry.addData("Pin", "%.2f V", ctx.readVoltage());
                ctx.telemetry.addData("Tien do",
                        "01:%s | 02:%s | 03:%s | 04:%s | 05:%s | 06:%s | 07:%s",
                        ctx.profile.stage01Hardware,
                        ctx.profile.stage02Scale,
                        ctx.profile.stage03TrackWidth,
                        ctx.profile.stage04Feedforward,
                        ctx.profile.stage05Limits,
                        ctx.profile.stage06Feedback,
                        ctx.profile.stage07StraightAlign);
                ctx.telemetry.addData("Thong so chinh",
                        "in/t=%.5f | tw=%.1f | kS=%.2f kV=%.5f kA=%.5f",
                        ctx.profile.inPerTick, ctx.profile.trackWidthTicks,
                        ctx.profile.kS, ctx.profile.kV, ctx.profile.kA);
                ctx.telemetry.addData("Feedback Gains",
                        "ax=%.2f lat=%.2f head=%.2f | revLat=%.2f revHead=%.2f",
                        ctx.profile.axialGain, ctx.profile.lateralGain, ctx.profile.headingGain,
                        ctx.profile.reverseLateralGain, ctx.profile.reverseHeadingGain);
                ctx.telemetry.addData("Ket qua gan nhat", lastMessage);
                ctx.telemetry.addLine("----------------------------------------");
                ctx.telemetry.addLine("D-pad Trai/Phai: Chon buoc | A: Bat dau");
                ctx.telemetry.addLine("X: Lai tay ve vach | Y: Luu & xem code Java | B (trong luc chay): E-STOP");
                ctx.telemetry.update();
                sleep(20);
            }
        } finally {
            ctx.stopMotors();
        }
    }

    private String runAllStagesSequentially(AutoTuneContext ctx) {
        for (AutoTuneStage stage : STAGES) {
            if (!opModeIsActive() || isStopRequested()) {
                return "Da dung chuoi Wizard.";
            }
            AutoTuneContext.PromptChoice choice = ctx.awaitReadyWithManualDrive(
                    stage.shortTitle(), stage.preparationHint(), true);
            if (choice == AutoTuneContext.PromptChoice.ABORT) {
                return "Da dung chuoi truoc " + stage.shortTitle();
            }
            if (choice == AutoTuneContext.PromptChoice.SKIP) {
                continue;
            }
            AutoTuneStage.StageOutcome outcome = stage.run(ctx);
            showOutcomeScreen(ctx, stage.shortTitle(), outcome);
            if (outcome.status == AutoTuneProfile.StageStatus.FAIL && stage.stageNumber() == 1) {
                return "Dung chuoi vi Buoc 01 (Phan cung) FAIL: " + outcome.headline;
            }
        }
        ctx.applyAndSaveProfile("Hoan tat chuoi AutoTuning Wizard");
        showJavaSnippetScreen(ctx);
        return "Da hoan tat chuoi 01 -> 07! Xem file " + ctx.storage.getReportFile().getName();
    }

    private String runSingleStageWithConfirm(AutoTuneContext ctx, AutoTuneStage stage, boolean allowSkip) {
        AutoTuneContext.PromptChoice choice = ctx.awaitReadyWithManualDrive(
                stage.shortTitle(), stage.preparationHint(), allowSkip);
        if (choice != AutoTuneContext.PromptChoice.CONFIRM) {
            return "Da huy " + stage.shortTitle();
        }
        AutoTuneStage.StageOutcome outcome = stage.run(ctx);
        showOutcomeScreen(ctx, stage.shortTitle(), outcome);
        return stage.shortTitle() + " -> " + outcome.status + ": " + outcome.headline;
    }

    private void showOutcomeScreen(AutoTuneContext ctx, String title, AutoTuneStage.StageOutcome outcome) {
        ctx.waitForButtonsReleased();
        while (opModeIsActive() && !isStopRequested()) {
            if (gamepad1.a || gamepad1.b) {
                ctx.waitForButtonsReleased();
                return;
            }
            ctx.telemetry.addData("=== KET QUA ===", title);
            ctx.telemetry.addData("Trang thai", outcome.status);
            ctx.telemetry.addData("Tom tat", outcome.headline);
            ctx.telemetry.addLine(outcome.details);
            ctx.telemetry.addData("Bao cao", ctx.formatStoragePathHint());
            ctx.telemetry.addLine("Bam A hoac B de tiep tuc...");
            ctx.telemetry.update();
            sleep(20);
        }
    }

    private void showJavaSnippetScreen(AutoTuneContext ctx) {
        ctx.waitForButtonsReleased();
        String snippet = ctx.profile.toJavaParamsSnippet();
        while (opModeIsActive() && !isStopRequested()) {
            if (gamepad1.a || gamepad1.b) {
                ctx.waitForButtonsReleased();
                return;
            }
            ctx.telemetry.addData("=== CODE JAVA COPY-PASTE ===", ctx.formatStoragePathHint());
            for (String line : snippet.split("\n")) {
                ctx.telemetry.addLine(line);
            }
            ctx.telemetry.addLine("Bam A hoac B de quay lai menu...");
            ctx.telemetry.update();
            sleep(25);
        }
    }
}
