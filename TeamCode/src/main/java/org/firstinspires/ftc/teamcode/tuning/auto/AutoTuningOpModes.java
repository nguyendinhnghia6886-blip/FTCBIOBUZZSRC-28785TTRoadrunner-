package org.firstinspires.ftc.teamcode.tuning.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneConfig;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.AutoTuneStage;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage01HardwareCheck;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage02ScaleCalibration;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage03TrackWidthTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage04FeedforwardTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage05KinematicLimitsTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage06FeedbackAndValidationTuner;
import org.firstinspires.ftc.teamcode.tuning.auto.stages.Stage07StraightLineAlignment;

/**
 * Đăng ký 6 OpMode đo lẻ (01..06) vào nhóm riêng "AutoTuning" trên Driver Station
 * và đưa AutoTuneConfig lên FTC Dashboard mà không ảnh hưởng các OpMode quickstart cũ.
 */
public final class AutoTuningOpModes {
    public static final String GROUP = "AutoTuning";
    public static final boolean DISABLED = false;

    private AutoTuningOpModes() {}

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder()
                .setName(name)
                .setGroup(GROUP)
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .build();
    }

    private static void registerStage(OpModeManager manager, String opModeName, AutoTuneStage stage) {
        manager.register(meta(opModeName), new SingleStageAutoTuneOpMode(stage));
    }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        if (DISABLED) return;

        registerStage(manager, "01 - Auto Hardware Check", new Stage01HardwareCheck());
        registerStage(manager, "02 - Auto Scale (inPerTick)", new Stage02ScaleCalibration());
        registerStage(manager, "03 - Auto TrackWidth", new Stage03TrackWidthTuner());
        registerStage(manager, "04 - Auto Feedforward (kS kV kA)", new Stage04FeedforwardTuner());
        registerStage(manager, "05 - Auto Velocity & Accel Limits", new Stage05KinematicLimitsTuner());
        registerStage(manager, "06 - Auto Feedback & Validation", new Stage06FeedbackAndValidationTuner());
        registerStage(manager, "07 - Auto Straight-Line Fix", new Stage07StraightLineAlignment());

        FtcDashboard.getInstance().withConfigRoot(configRoot ->
                configRoot.putVariable(
                        AutoTuneConfig.class.getSimpleName(),
                        ReflectionConfig.createVariableFromClass(AutoTuneConfig.class)
                )
        );
    }
}
