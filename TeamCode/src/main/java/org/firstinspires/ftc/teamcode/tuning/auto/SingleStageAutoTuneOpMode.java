package org.firstinspires.ftc.teamcode.tuning.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.tuning.auto.stages.AutoTuneContext;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.AutoTuneStage;

/**
 * OpMode khung dùng chung cho 6 OpMode đo lẻ (01..06) trong nhóm "AutoTuning".
 * Tự nạp tiến độ từ autotune_params.json, cho phép lái tay về vạch trước khi chạy,
 * chạy đúng 1 giai đoạn rồi hiển thị kết quả & lưu báo cáo Java copy-paste.
 */
public final class SingleStageAutoTuneOpMode extends LinearOpMode {
    private final AutoTuneStage stage;

    public SingleStageAutoTuneOpMode(AutoTuneStage stage) {
        this.stage = stage;
    }

    @Override
    public void runOpMode() {
        AutoTuneContext ctx = new AutoTuneContext(this);

        ctx.telemetry.addData(">>", stage.shortTitle());
        ctx.telemetry.addData("Huong dan", stage.preparationHint());
        ctx.telemetry.addData("Pin", "%.2f V", ctx.readVoltage());
        ctx.telemetry.addLine("Nhan START de vao buoc chuan bi & lai tay ve vach.");
        ctx.telemetry.update();

        waitForStart();

        try {
            AutoTuneContext.PromptChoice choice = ctx.awaitReadyWithManualDrive(
                    stage.shortTitle(), stage.preparationHint(), false);
            if (choice != AutoTuneContext.PromptChoice.CONFIRM) {
                return;
            }

            AutoTuneStage.StageOutcome outcome = stage.run(ctx);
            ctx.waitForButtonsReleased();

            String snippet = ctx.profile.toJavaParamsSnippet();
            while (opModeIsActive() && !isStopRequested()) {
                if (gamepad1.a) {
                    // Cho phép đo lại ngay nếu muốn
                    choice = ctx.awaitReadyWithManualDrive(
                            stage.shortTitle() + " (Do lai)", stage.preparationHint(), false);
                    if (choice == AutoTuneContext.PromptChoice.CONFIRM) {
                        outcome = stage.run(ctx);
                        snippet = ctx.profile.toJavaParamsSnippet();
                        ctx.waitForButtonsReleased();
                    }
                }
                ctx.telemetry.addData("=== KET QUA ===", stage.shortTitle());
                ctx.telemetry.addData("Trang thai", outcome.status);
                ctx.telemetry.addData("Tom tat", outcome.headline);
                ctx.telemetry.addLine(outcome.details);
                ctx.telemetry.addData("File bao cao", ctx.formatStoragePathHint());
                ctx.telemetry.addLine("Bam A de do lai | Bam STOP de thoat");
                ctx.telemetry.addLine("----------------------------------------");
                for (String line : snippet.split("\n")) {
                    ctx.telemetry.addLine(line);
                }
                ctx.telemetry.update();
                sleep(25);
            }
        } finally {
            ctx.stopMotors();
        }
    }
}
