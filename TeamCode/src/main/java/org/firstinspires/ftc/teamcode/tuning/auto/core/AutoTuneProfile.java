package org.firstinspires.ftc.teamcode.tuning.auto.core;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Ảnh chụp đầy đủ các thông số Road Runner v1.0 đã đo, trạng thái từng giai đoạn
 * và các chỉ số chất lượng. Hỗ trợ serialize/deserialize JSON thuần Java (không phụ thuộc
 * Android stub) và sinh sẵn đoạn code Java MecanumDrive.Params để copy-paste.
 */
public final class AutoTuneProfile {
    public enum StageStatus {
        NOT_RUN,
        PASS,
        WARN,
        FAIL
    }

    public static final int SCHEMA_VERSION = 1;

    // Road Runner MecanumDrive.Params
    public double inPerTick = 0.03173214634875743;
    public double lateralInPerTick = 0.030950732446876034;
    public double trackWidthTicks = 820.9124534858705;

    public double kS = 2.116581578224718;
    public double kV = 0.00348;
    public double kA = 0.00075;

    public double maxWheelVel = 24.0;
    public double minProfileAccel = -30.0;
    public double maxProfileAccel = 50.0;
    public double maxAngVel = Math.PI;
    public double maxAngAccel = Math.PI;

    public double axialGain = 0.0;
    public double lateralGain = 0.0;
    public double headingGain = 0.0;

    public double axialVelGain = 0.0;
    public double lateralVelGain = 0.0;
    public double headingVelGain = 0.0;

    public double reverseLateralGain = 0.0;
    public double reverseHeadingGain = 0.0;

    // Straight-line drift & asymmetry compensation (Stage 07)
    public double leftFrontTrim = 1.0;
    public double leftBackTrim = 1.0;
    public double rightBackTrim = 1.0;
    public double rightFrontTrim = 1.0;
    public double forwardLateralDriftRatio = 0.0;
    public double reverseLateralDriftRatio = 0.0;
    public double forwardYawTrim = 0.0;
    public double reverseYawTrim = 0.0;
    public double strafeYawTrim = 0.0;
    public double headingIGain = 0.0;

    // Trạng thái 7 giai đoạn
    public StageStatus stage01Hardware = StageStatus.NOT_RUN;
    public StageStatus stage02Scale = StageStatus.NOT_RUN;
    public StageStatus stage03TrackWidth = StageStatus.NOT_RUN;
    public StageStatus stage04Feedforward = StageStatus.NOT_RUN;
    public StageStatus stage05Limits = StageStatus.NOT_RUN;
    public StageStatus stage06Feedback = StageStatus.NOT_RUN;
    public StageStatus stage07StraightAlign = StageStatus.NOT_RUN;

    // Chỉ số chất lượng & metadata
    public double trackWidthR2 = Double.NaN;
    public double feedforwardR2 = Double.NaN;
    public double validationAxialRmsIn = Double.NaN;
    public double validationLateralRmsIn = Double.NaN;
    public double validationHeadingRmsDeg = Double.NaN;
    public double batteryVoltageAtSave = Double.NaN;
    public String updatedAt = "";
    public String lastSummary = "";

    public static AutoTuneProfile fromParams(MecanumDrive.Params p) {
        AutoTuneProfile profile = new AutoTuneProfile();
        if (p == null) {
            return profile;
        }
        profile.inPerTick = p.inPerTick;
        profile.lateralInPerTick = p.lateralInPerTick;
        profile.trackWidthTicks = p.trackWidthTicks;
        profile.kS = p.kS;
        profile.kV = p.kV;
        profile.kA = p.kA;
        profile.maxWheelVel = p.maxWheelVel;
        profile.minProfileAccel = p.minProfileAccel;
        profile.maxProfileAccel = p.maxProfileAccel;
        profile.maxAngVel = p.maxAngVel;
        profile.maxAngAccel = p.maxAngAccel;
        profile.axialGain = p.axialGain;
        profile.lateralGain = p.lateralGain;
        profile.headingGain = p.headingGain;
        profile.axialVelGain = p.axialVelGain;
        profile.lateralVelGain = p.lateralVelGain;
        profile.headingVelGain = p.headingVelGain;
        profile.reverseLateralGain = p.reverseLateralGain;
        profile.reverseHeadingGain = p.reverseHeadingGain;
        profile.leftFrontTrim = p.leftFrontTrim;
        profile.leftBackTrim = p.leftBackTrim;
        profile.rightBackTrim = p.rightBackTrim;
        profile.rightFrontTrim = p.rightFrontTrim;
        profile.forwardLateralDriftRatio = p.forwardLateralDriftRatio;
        profile.reverseLateralDriftRatio = p.reverseLateralDriftRatio;
        profile.forwardYawTrim = p.forwardYawTrim;
        profile.reverseYawTrim = p.reverseYawTrim;
        profile.strafeYawTrim = p.strafeYawTrim;
        profile.headingIGain = p.headingIGain;
        return profile;
    }

    public void applyTo(MecanumDrive.Params target) {
        if (target == null) {
            return;
        }
        if (isPositiveFinite(inPerTick)) target.inPerTick = inPerTick;
        if (isPositiveFinite(lateralInPerTick)) target.lateralInPerTick = lateralInPerTick;
        if (isPositiveFinite(trackWidthTicks)) target.trackWidthTicks = trackWidthTicks;

        if (isNonNegativeFinite(kS)) target.kS = kS;
        if (isPositiveFinite(kV)) target.kV = kV;
        if (isNonNegativeFinite(kA)) target.kA = kA;

        if (isPositiveFinite(maxWheelVel)) target.maxWheelVel = maxWheelVel;
        if (Double.isFinite(minProfileAccel) && minProfileAccel < 0.0) target.minProfileAccel = minProfileAccel;
        if (isPositiveFinite(maxProfileAccel)) target.maxProfileAccel = maxProfileAccel;
        if (isPositiveFinite(maxAngVel)) target.maxAngVel = maxAngVel;
        if (isPositiveFinite(maxAngAccel)) target.maxAngAccel = maxAngAccel;

        if (isNonNegativeFinite(axialGain)) target.axialGain = axialGain;
        if (isNonNegativeFinite(lateralGain)) target.lateralGain = lateralGain;
        if (isNonNegativeFinite(headingGain)) target.headingGain = headingGain;

        if (isNonNegativeFinite(axialVelGain)) target.axialVelGain = axialVelGain;
        if (isNonNegativeFinite(lateralVelGain)) target.lateralVelGain = lateralVelGain;
        if (isNonNegativeFinite(headingVelGain)) target.headingVelGain = headingVelGain;

        if (isNonNegativeFinite(reverseLateralGain)) target.reverseLateralGain = reverseLateralGain;
        if (isNonNegativeFinite(reverseHeadingGain)) target.reverseHeadingGain = reverseHeadingGain;

        if (isPositiveFinite(leftFrontTrim)) target.leftFrontTrim = leftFrontTrim;
        if (isPositiveFinite(leftBackTrim)) target.leftBackTrim = leftBackTrim;
        if (isPositiveFinite(rightBackTrim)) target.rightBackTrim = rightBackTrim;
        if (isPositiveFinite(rightFrontTrim)) target.rightFrontTrim = rightFrontTrim;
        if (Double.isFinite(forwardLateralDriftRatio)) target.forwardLateralDriftRatio = forwardLateralDriftRatio;
        if (Double.isFinite(reverseLateralDriftRatio)) target.reverseLateralDriftRatio = reverseLateralDriftRatio;
        if (Double.isFinite(forwardYawTrim)) target.forwardYawTrim = forwardYawTrim;
        if (Double.isFinite(reverseYawTrim)) target.reverseYawTrim = reverseYawTrim;
        if (Double.isFinite(strafeYawTrim)) target.strafeYawTrim = strafeYawTrim;
        if (isNonNegativeFinite(headingIGain)) target.headingIGain = headingIGain;
    }

    public void touchTimestamp() {
        updatedAt = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
    }

    public String toJavaParamsSnippet() {
        StringBuilder sb = new StringBuilder();
        sb.append("// === Copy-paste vao MecanumDrive.Params ===\n");
        sb.append(String.format(Locale.US, "public double inPerTick = %.15f;\n", inPerTick));
        sb.append(String.format(Locale.US, "public double lateralInPerTick = %.15f;\n", lateralInPerTick));
        sb.append(String.format(Locale.US, "public double trackWidthTicks = %.10f;\n\n", trackWidthTicks));

        sb.append(String.format(Locale.US, "public double kS = %.10f;\n", kS));
        sb.append(String.format(Locale.US, "public double kV = %.10f;\n", kV));
        sb.append(String.format(Locale.US, "public double kA = %.10f;\n\n", kA));

        sb.append(String.format(Locale.US, "public double maxWheelVel = %.4f;\n", maxWheelVel));
        sb.append(String.format(Locale.US, "public double minProfileAccel = %.4f;\n", minProfileAccel));
        sb.append(String.format(Locale.US, "public double maxProfileAccel = %.4f;\n\n", maxProfileAccel));

        sb.append(String.format(Locale.US, "public double maxAngVel = %.6f;\n", maxAngVel));
        sb.append(String.format(Locale.US, "public double maxAngAccel = %.6f;\n\n", maxAngAccel));

        sb.append(String.format(Locale.US, "public double axialGain = %.4f;\n", axialGain));
        sb.append(String.format(Locale.US, "public double lateralGain = %.4f;\n", lateralGain));
        sb.append(String.format(Locale.US, "public double headingGain = %.4f;\n\n", headingGain));

        sb.append(String.format(Locale.US, "public double axialVelGain = %.4f;\n", axialVelGain));
        sb.append(String.format(Locale.US, "public double lateralVelGain = %.4f;\n", lateralVelGain));
        sb.append(String.format(Locale.US, "public double headingVelGain = %.4f;\n\n", headingVelGain));

        sb.append(String.format(Locale.US, "public double reverseLateralGain = %.4f;\n", reverseLateralGain));
        sb.append(String.format(Locale.US, "public double reverseHeadingGain = %.4f;\n\n", reverseHeadingGain));

        sb.append(String.format(Locale.US, "public double leftFrontTrim = %.4f;\n", leftFrontTrim));
        sb.append(String.format(Locale.US, "public double leftBackTrim = %.4f;\n", leftBackTrim));
        sb.append(String.format(Locale.US, "public double rightBackTrim = %.4f;\n", rightBackTrim));
        sb.append(String.format(Locale.US, "public double rightFrontTrim = %.4f;\n", rightFrontTrim));
        sb.append(String.format(Locale.US, "public double forwardLateralDriftRatio = %.6f;\n", forwardLateralDriftRatio));
        sb.append(String.format(Locale.US, "public double reverseLateralDriftRatio = %.6f;\n", reverseLateralDriftRatio));
        sb.append(String.format(Locale.US, "public double forwardYawTrim = %.6f;\n", forwardYawTrim));
        sb.append(String.format(Locale.US, "public double reverseYawTrim = %.6f;\n", reverseYawTrim));
        sb.append(String.format(Locale.US, "public double strafeYawTrim = %.6f;\n", strafeYawTrim));
        sb.append(String.format(Locale.US, "public double headingIGain = %.4f;\n", headingIGain));
        return sb.toString();
    }

    public String toVietnameseReport() {
        StringBuilder sb = new StringBuilder();
        sb.append("==========================================================\n");
        sb.append("  BAO CAO TU DONG DO ROAD RUNNER (FTC 28785 BIOBUZZ)\n");
        sb.append("==========================================================\n");
        sb.append("Thoi gian luu      : ").append(updatedAt == null || updatedAt.isEmpty() ? "N/A" : updatedAt).append('\n');
        sb.append("Dien ap pin luc luu: ").append(fmtOpt(batteryVoltageAtSave, "%.2f V")).append('\n');
        sb.append('\n');
        sb.append("Trang thai cac giai doan:\n");
        sb.append("  01. Kiem tra phan cung  : ").append(stage01Hardware).append('\n');
        sb.append("  02. Ty le inPerTick     : ").append(stage02Scale).append('\n');
        sb.append("  03. TrackWidthTicks     : ").append(stage03TrackWidth)
                .append(" (R^2=").append(fmtOpt(trackWidthR2, "%.4f")).append(")\n");
        sb.append("  04. Feedforward kS/kV/kA: ").append(stage04Feedforward)
                .append(" (R^2=").append(fmtOpt(feedforwardR2, "%.4f")).append(")\n");
        sb.append("  05. Gioi han dong hoc   : ").append(stage05Limits).append('\n');
        sb.append("  06. Feedback & Kiem tra : ").append(stage06Feedback).append('\n');
        sb.append("  07. Can thang thuc te   : ").append(stage07StraightAlign).append('\n');
        sb.append('\n');
        sb.append("Chi so kiem chung cuoi (Validation RMS):\n");
        sb.append("  Axial RMS   : ").append(fmtOpt(validationAxialRmsIn, "%.2f in")).append('\n');
        sb.append("  Lateral RMS : ").append(fmtOpt(validationLateralRmsIn, "%.2f in")).append('\n');
        sb.append("  Heading RMS : ").append(fmtOpt(validationHeadingRmsDeg, "%.2f deg")).append('\n');
        if (lastSummary != null && !lastSummary.isEmpty()) {
            sb.append("Ghi chu: ").append(lastSummary).append('\n');
        }
        sb.append('\n');
        sb.append(toJavaParamsSnippet());
        return sb.toString();
    }

    public String toJson() {
        StringBuilder sb = new StringBuilder(1024);
        sb.append("{\n");
        appendInt(sb, "schemaVersion", SCHEMA_VERSION, true);
        appendDouble(sb, "inPerTick", inPerTick, true);
        appendDouble(sb, "lateralInPerTick", lateralInPerTick, true);
        appendDouble(sb, "trackWidthTicks", trackWidthTicks, true);
        appendDouble(sb, "kS", kS, true);
        appendDouble(sb, "kV", kV, true);
        appendDouble(sb, "kA", kA, true);
        appendDouble(sb, "maxWheelVel", maxWheelVel, true);
        appendDouble(sb, "minProfileAccel", minProfileAccel, true);
        appendDouble(sb, "maxProfileAccel", maxProfileAccel, true);
        appendDouble(sb, "maxAngVel", maxAngVel, true);
        appendDouble(sb, "maxAngAccel", maxAngAccel, true);
        appendDouble(sb, "axialGain", axialGain, true);
        appendDouble(sb, "lateralGain", lateralGain, true);
        appendDouble(sb, "headingGain", headingGain, true);
        appendDouble(sb, "axialVelGain", axialVelGain, true);
        appendDouble(sb, "lateralVelGain", lateralVelGain, true);
        appendDouble(sb, "headingVelGain", headingVelGain, true);
        appendDouble(sb, "reverseLateralGain", reverseLateralGain, true);
        appendDouble(sb, "reverseHeadingGain", reverseHeadingGain, true);
        appendDouble(sb, "leftFrontTrim", leftFrontTrim, true);
        appendDouble(sb, "leftBackTrim", leftBackTrim, true);
        appendDouble(sb, "rightBackTrim", rightBackTrim, true);
        appendDouble(sb, "rightFrontTrim", rightFrontTrim, true);
        appendDouble(sb, "forwardLateralDriftRatio", forwardLateralDriftRatio, true);
        appendDouble(sb, "reverseLateralDriftRatio", reverseLateralDriftRatio, true);
        appendDouble(sb, "forwardYawTrim", forwardYawTrim, true);
        appendDouble(sb, "reverseYawTrim", reverseYawTrim, true);
        appendDouble(sb, "strafeYawTrim", strafeYawTrim, true);
        appendDouble(sb, "headingIGain", headingIGain, true);
        appendString(sb, "stage01Hardware", stage01Hardware.name(), true);
        appendString(sb, "stage02Scale", stage02Scale.name(), true);
        appendString(sb, "stage03TrackWidth", stage03TrackWidth.name(), true);
        appendString(sb, "stage04Feedforward", stage04Feedforward.name(), true);
        appendString(sb, "stage05Limits", stage05Limits.name(), true);
        appendString(sb, "stage06Feedback", stage06Feedback.name(), true);
        appendString(sb, "stage07StraightAlign", stage07StraightAlign.name(), true);
        appendDouble(sb, "trackWidthR2", trackWidthR2, true);
        appendDouble(sb, "feedforwardR2", feedforwardR2, true);
        appendDouble(sb, "validationAxialRmsIn", validationAxialRmsIn, true);
        appendDouble(sb, "validationLateralRmsIn", validationLateralRmsIn, true);
        appendDouble(sb, "validationHeadingRmsDeg", validationHeadingRmsDeg, true);
        appendDouble(sb, "batteryVoltageAtSave", batteryVoltageAtSave, true);
        appendString(sb, "updatedAt", updatedAt == null ? "" : updatedAt, true);
        appendString(sb, "lastSummary", lastSummary == null ? "" : lastSummary, false);
        sb.append("}\n");
        return sb.toString();
    }

    public static AutoTuneProfile fromJson(String json) {
        if (json == null || json.trim().isEmpty()) {
            throw new IllegalArgumentException("JSON rong");
        }
        Map<String, String> fields = parseFlatJsonObject(json);
        if (!fields.containsKey("inPerTick") || !fields.containsKey("kS")) {
            throw new IllegalArgumentException("JSON thieu cac truong thong so Road Runner co ban");
        }
        AutoTuneProfile p = new AutoTuneProfile();
        p.inPerTick = readDouble(fields, "inPerTick", p.inPerTick);
        p.lateralInPerTick = readDouble(fields, "lateralInPerTick", p.lateralInPerTick);
        p.trackWidthTicks = readDouble(fields, "trackWidthTicks", p.trackWidthTicks);
        p.kS = readDouble(fields, "kS", p.kS);
        p.kV = readDouble(fields, "kV", p.kV);
        p.kA = readDouble(fields, "kA", p.kA);
        p.maxWheelVel = readDouble(fields, "maxWheelVel", p.maxWheelVel);
        p.minProfileAccel = readDouble(fields, "minProfileAccel", p.minProfileAccel);
        p.maxProfileAccel = readDouble(fields, "maxProfileAccel", p.maxProfileAccel);
        p.maxAngVel = readDouble(fields, "maxAngVel", p.maxAngVel);
        p.maxAngAccel = readDouble(fields, "maxAngAccel", p.maxAngAccel);
        p.axialGain = readDouble(fields, "axialGain", p.axialGain);
        p.lateralGain = readDouble(fields, "lateralGain", p.lateralGain);
        p.headingGain = readDouble(fields, "headingGain", p.headingGain);
        p.axialVelGain = readDouble(fields, "axialVelGain", p.axialVelGain);
        p.lateralVelGain = readDouble(fields, "lateralVelGain", p.lateralVelGain);
        p.headingVelGain = readDouble(fields, "headingVelGain", p.headingVelGain);
        p.reverseLateralGain = readDouble(fields, "reverseLateralGain", p.reverseLateralGain);
        p.reverseHeadingGain = readDouble(fields, "reverseHeadingGain", p.reverseHeadingGain);
        p.leftFrontTrim = readDouble(fields, "leftFrontTrim", p.leftFrontTrim);
        p.leftBackTrim = readDouble(fields, "leftBackTrim", p.leftBackTrim);
        p.rightBackTrim = readDouble(fields, "rightBackTrim", p.rightBackTrim);
        p.rightFrontTrim = readDouble(fields, "rightFrontTrim", p.rightFrontTrim);
        p.forwardLateralDriftRatio = readDouble(fields, "forwardLateralDriftRatio", p.forwardLateralDriftRatio);
        p.reverseLateralDriftRatio = readDouble(fields, "reverseLateralDriftRatio", p.reverseLateralDriftRatio);
        p.forwardYawTrim = readDouble(fields, "forwardYawTrim", p.forwardYawTrim);
        p.reverseYawTrim = readDouble(fields, "reverseYawTrim", p.reverseYawTrim);
        p.strafeYawTrim = readDouble(fields, "strafeYawTrim", p.strafeYawTrim);
        p.headingIGain = readDouble(fields, "headingIGain", p.headingIGain);

        p.stage01Hardware = readStatus(fields, "stage01Hardware", p.stage01Hardware);
        p.stage02Scale = readStatus(fields, "stage02Scale", p.stage02Scale);
        p.stage03TrackWidth = readStatus(fields, "stage03TrackWidth", p.stage03TrackWidth);
        p.stage04Feedforward = readStatus(fields, "stage04Feedforward", p.stage04Feedforward);
        p.stage05Limits = readStatus(fields, "stage05Limits", p.stage05Limits);
        p.stage06Feedback = readStatus(fields, "stage06Feedback", p.stage06Feedback);
        p.stage07StraightAlign = readStatus(fields, "stage07StraightAlign", p.stage07StraightAlign);

        p.trackWidthR2 = readDouble(fields, "trackWidthR2", Double.NaN);
        p.feedforwardR2 = readDouble(fields, "feedforwardR2", Double.NaN);
        p.validationAxialRmsIn = readDouble(fields, "validationAxialRmsIn", Double.NaN);
        p.validationLateralRmsIn = readDouble(fields, "validationLateralRmsIn", Double.NaN);
        p.validationHeadingRmsDeg = readDouble(fields, "validationHeadingRmsDeg", Double.NaN);
        p.batteryVoltageAtSave = readDouble(fields, "batteryVoltageAtSave", Double.NaN);
        p.updatedAt = readString(fields, "updatedAt", "");
        p.lastSummary = readString(fields, "lastSummary", "");
        return p;
    }

    private static boolean isPositiveFinite(double v) {
        return Double.isFinite(v) && v > 0.0;
    }

    private static boolean isNonNegativeFinite(double v) {
        return Double.isFinite(v) && v >= 0.0;
    }

    private static String fmtOpt(double v, String fmt) {
        return Double.isFinite(v) ? String.format(Locale.US, fmt, v) : "N/A";
    }

    private static void appendInt(StringBuilder sb, String key, int value, boolean comma) {
        sb.append("  \"").append(key).append("\": ").append(value);
        sb.append(comma ? ",\n" : "\n");
    }

    private static void appendDouble(StringBuilder sb, String key, double value, boolean comma) {
        sb.append("  \"").append(key).append("\": ");
        if (Double.isFinite(value)) {
            sb.append(value);
        } else {
            sb.append("null");
        }
        sb.append(comma ? ",\n" : "\n");
    }

    private static void appendString(StringBuilder sb, String key, String value, boolean comma) {
        sb.append("  \"").append(key).append("\": \"").append(escapeJson(value)).append('"');
        sb.append(comma ? ",\n" : "\n");
    }

    private static String escapeJson(String s) {
        if (s == null) return "";
        StringBuilder out = new StringBuilder(s.length() + 8);
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"': out.append("\\\""); break;
                case '\\': out.append("\\\\"); break;
                case '\n': out.append("\\n"); break;
                case '\r': out.append("\\r"); break;
                case '\t': out.append("\\t"); break;
                default:
                    if (c < 0x20) {
                        out.append(String.format(Locale.US, "\\u%04x", (int) c));
                    } else {
                        out.append(c);
                    }
            }
        }
        return out.toString();
    }

    private static double readDouble(Map<String, String> map, String key, double fallback) {
        String raw = map.get(key);
        if (raw == null || raw.equals("null")) {
            return fallback;
        }
        try {
            return Double.parseDouble(raw);
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private static String readString(Map<String, String> map, String key, String fallback) {
        String raw = map.get(key);
        if (raw == null || raw.equals("null")) {
            return fallback;
        }
        return raw;
    }

    private static StageStatus readStatus(Map<String, String> map, String key, StageStatus fallback) {
        String raw = map.get(key);
        if (raw == null) return fallback;
        try {
            return StageStatus.valueOf(raw);
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }

    /** Parser tối giản cho flat JSON object sinh bởi toJson(). */
    private static Map<String, String> parseFlatJsonObject(String json) {
        Map<String, String> out = new LinkedHashMap<>();
        int n = json.length();
        int i = skipWs(json, 0);
        if (i >= n || json.charAt(i) != '{') {
            throw new IllegalArgumentException("JSON khong bat dau bang '{'");
        }
        i = skipWs(json, i + 1);
        while (i < n) {
            if (json.charAt(i) == '}') {
                return out;
            }
            if (json.charAt(i) != '"') {
                throw new IllegalArgumentException("Mong doi ten khoa JSON tai vi tri " + i);
            }
            int[] next = new int[1];
            String key = parseJsonString(json, i, next);
            i = skipWs(json, next[0]);
            if (i >= n || json.charAt(i) != ':') {
                throw new IllegalArgumentException("Thieu dau ':' sau khoa " + key);
            }
            i = skipWs(json, i + 1);
            if (i >= n) {
                throw new IllegalArgumentException("Thieu gia tri cho khoa " + key);
            }
            String value;
            if (json.charAt(i) == '"') {
                value = parseJsonString(json, i, next);
                i = next[0];
            } else {
                int start = i;
                while (i < n && json.charAt(i) != ',' && json.charAt(i) != '}' && !Character.isWhitespace(json.charAt(i))) {
                    i++;
                }
                value = json.substring(start, i);
                if (value.isEmpty()) {
                    throw new IllegalArgumentException("Gia tri rong cho khoa " + key);
                }
            }
            out.put(key, value);
            i = skipWs(json, i);
            if (i < n && json.charAt(i) == ',') {
                i = skipWs(json, i + 1);
            } else if (i < n && json.charAt(i) == '}') {
                return out;
            } else {
                throw new IllegalArgumentException("Ky tu khong hop le trong JSON tai vi tri " + i);
            }
        }
        throw new IllegalArgumentException("JSON thieu dau '}' ket thuc");
    }

    private static int skipWs(String s, int idx) {
        while (idx < s.length() && Character.isWhitespace(s.charAt(idx))) {
            idx++;
        }
        return idx;
    }

    private static String parseJsonString(String s, int openQuoteIdx, int[] nextOut) {
        StringBuilder sb = new StringBuilder();
        int i = openQuoteIdx + 1;
        while (i < s.length()) {
            char c = s.charAt(i++);
            if (c == '"') {
                nextOut[0] = i;
                return sb.toString();
            }
            if (c == '\\') {
                if (i >= s.length()) {
                    throw new IllegalArgumentException("Chuoi JSON bi cat giua chung");
                }
                char esc = s.charAt(i++);
                switch (esc) {
                    case '"': sb.append('"'); break;
                    case '\\': sb.append('\\'); break;
                    case '/': sb.append('/'); break;
                    case 'n': sb.append('\n'); break;
                    case 'r': sb.append('\r'); break;
                    case 't': sb.append('\t'); break;
                    case 'u':
                        if (i + 4 > s.length()) {
                            throw new IllegalArgumentException("Ma unicode JSON khong hop le");
                        }
                        sb.append((char) Integer.parseInt(s.substring(i, i + 4), 16));
                        i += 4;
                        break;
                    default:
                        sb.append(esc);
                }
            } else {
                sb.append(c);
            }
        }
        throw new IllegalArgumentException("Chuoi JSON thieu dau nhay kep dong");
    }
}
