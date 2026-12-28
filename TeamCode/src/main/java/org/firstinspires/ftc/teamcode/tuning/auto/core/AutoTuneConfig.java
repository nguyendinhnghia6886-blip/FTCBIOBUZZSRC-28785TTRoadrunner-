package org.firstinspires.ftc.teamcode.tuning.auto.core;

import com.acmerobotics.dashboard.config.Config;

/**
 * Cấu hình tập trung cho toàn bộ hệ thống Road Runner Auto-Tuning.
 * Mọi trường đều có thể chỉnh trực tiếp theo thời gian thực trên FTC Dashboard.
 */
@Config
public final class AutoTuneConfig {
    private AutoTuneConfig() {}

    // === Không gian sân mặc định (60–72 inch ~ 2.5–3 ô gạch FTC) ===
    public static double FORWARD_DISTANCE_IN = 60.0;
    public static double SCALE_FORWARD_TARGET_IN = 48.0;
    public static double SCALE_LATERAL_TARGET_IN = 36.0;
    public static double FEEDBACK_FORWARD_DIST_IN = 48.0;
    public static double FEEDBACK_LATERAL_DIST_IN = 36.0;
    public static double FEEDBACK_TURN_DEG = 90.0;
    public static double VALIDATION_SPLINE_X_IN = 24.0;
    public static double VALIDATION_SPLINE_Y_IN = 24.0;

    // === Điện áp & An toàn ===
    public static double MIN_BATTERY_VOLTAGE = 11.5;
    public static double HARD_MIN_VOLTAGE = 8.0;
    public static double NOMINAL_PLANNING_VOLTAGE = 12.0;
    public static double STAGE_TIMEOUT_SEC = 18.0;
    public static double MAX_TRACKING_ERROR_ABORT_IN = 18.0;
    public static double MAX_HEADING_ERROR_ABORT_DEG = 55.0;

    // === Stage 01: Kiểm tra phần cứng ===
    public static double HARDWARE_PULSE_POWER = 0.25;
    public static double HARDWARE_PULSE_SEC = 0.35;
    public static int HARDWARE_MIN_TICKS = 15;
    public static double HARDWARE_IMU_TURN_POWER = 0.30;
    public static double HARDWARE_IMU_TURN_SEC = 0.55;
    public static double HARDWARE_IMU_MIN_YAW_DEG = 8.0;

    // === Stage 02: Hiệu chuẩn inPerTick & lateralInPerTick ===
    public static double SCALE_DRIVE_POWER = 0.30;
    public static double SCALE_STRAFE_POWER = 0.35;
    public static double SCALE_MAX_LEG_DIFF_RATIO = 0.15;

    // === Stage 03: Tự đo trackWidthTicks ===
    public static double TRACK_WIDTH_POWER = 0.38;
    public static double TRACK_WIDTH_TARGET_TURNS = 1.5;
    public static double TRACK_WIDTH_MIN_R2 = 0.98;
    public static double TRACK_WIDTH_MAX_DIFF_RATIO = 0.15;

    // === Stage 04: Tự đo Feedforward (kS, kV, kA) ===
    public static double RAMP_MAX_POWER = 0.70;
    public static double RAMP_RATE_PER_SEC = 0.25;
    public static double RAMP_MIN_VEL_IN_PER_SEC = 2.0;
    public static double RAMP_MAX_ACCEL_IN_PER_SEC2 = 45.0;
    public static double RAMP_MIN_R2 = 0.95;
    public static double RAMP_MAX_SYMMETRY_DIFF_RATIO = 0.20;
    public static double KA_PROFILE_DISTANCE_IN = 60.0;

    // === Stage 05: Tự đo giới hạn vận tốc & gia tốc ===
    public static double LIMITS_TEST_POWER = 0.78;
    public static double LIMITS_ANG_TEST_POWER = 0.65;
    public static double VEL_SAFETY_FACTOR = 0.85;
    public static double ACCEL_SAFETY_FACTOR = 0.78;
    public static double ANG_VEL_SAFETY_FACTOR = 0.80;
    public static double ANG_ACCEL_SAFETY_FACTOR = 0.75;
    public static double MAX_WHEEL_SLIP_SPREAD_RATIO = 0.25;

    // === Stage 06: Tự tối ưu Feedback Gains & Kiểm chứng ===
    public static double MAX_POSITION_GAIN = 14.0;
    public static double MAX_VEL_GAIN = 2.0;
    public static double MAX_REVERSE_GAIN = 3.0;
    public static double OVERSHOOT_VEL_TRIGGER_IN = 1.5;
    public static double OVERSHOOT_VEL_TRIGGER_DEG = 4.0;
    public static double OSCILLATION_VEL_TRIGGER = 2.5;
    public static double REVERSE_BIAS_TRIGGER_RATIO = 1.25;

    public static double VALIDATION_PASS_RMS_IN = 1.5;
    public static double VALIDATION_WARN_RMS_IN = 3.0;
    public static double VALIDATION_PASS_HEADING_DEG = 3.5;
    public static double VALIDATION_WARN_HEADING_DEG = 7.0;

    // === Stage 07: Tự sửa lệch đường thẳng & căn chỉnh thực tế ngoài sân ===
    public static double STRAIGHT_TEST_DISTANCE_IN = 48.0;
    public static double STRAIGHT_STRAFE_DISTANCE_IN = 36.0;
    public static double STRAIGHT_OPEN_LOOP_POWER = 0.45;
    public static double STRAIGHT_ILC_LEARNING_RATE = 0.85;
    public static double STRAIGHT_CONVERGE_TOL_IN = 0.5;
    public static double STRAIGHT_CONVERGE_HEADING_DEG = 1.0;
    public static double WHEEL_TRIM_MIN = 0.88;
    public static double WHEEL_TRIM_MAX = 1.12;
    public static double MAX_LATERAL_DRIFT_RATIO = 0.25;
    public static double MAX_YAW_TRIM_RAD_PER_IN = 0.04;
    public static double MAX_HEADING_I_GAIN = 2.5;
}
