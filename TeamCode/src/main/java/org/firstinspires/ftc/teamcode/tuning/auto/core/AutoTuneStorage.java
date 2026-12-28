package org.firstinspires.ftc.teamcode.tuning.auto.core;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;

/**
 * Lưu và nạp nguyên tử (atomic write) kết quả đo Road Runner trên Control Hub
 * tại /sdcard/FIRST/roadrunner_autotune/ (hoặc thư mục tùy chỉnh khi test JUnit).
 */
public final class AutoTuneStorage {
    public static final String DEFAULT_DIR_PATH = "/sdcard/FIRST/roadrunner_autotune";
    public static final String PARAMS_FILE_NAME = "autotune_params.json";
    public static final String REPORT_FILE_NAME = "autotune_report.txt";

    private final File baseDir;
    private volatile String lastError = "";

    public AutoTuneStorage(File baseDir) {
        this.baseDir = baseDir;
    }

    public static AutoTuneStorage defaultStorage() {
        return new AutoTuneStorage(new File(DEFAULT_DIR_PATH));
    }

    public File getParamsFile() {
        return new File(baseDir, PARAMS_FILE_NAME);
    }

    public File getReportFile() {
        return new File(baseDir, REPORT_FILE_NAME);
    }

    public String getLastError() {
        return lastError;
    }

    /**
     * Nạp file JSON nếu tồn tại và hợp lệ; trả về null nếu chưa có file hoặc file bị hỏng.
     */
    public AutoTuneProfile loadIfPresent() {
        File file = getParamsFile();
        if (!file.exists() || !file.isFile()) {
            return null;
        }
        try {
            String raw = readUtf8(file);
            AutoTuneProfile profile = AutoTuneProfile.fromJson(raw);
            lastError = "";
            return profile;
        } catch (Exception e) {
            lastError = "Khong doc duoc " + file.getName() + ": " + e.getMessage();
            return null;
        }
    }

    /**
     * Nạp trực tiếp vào MecanumDrive.Params nếu file JSON tồn tại và hợp lệ.
     * Không bao giờ ném ngoại lệ ra ngoài để đảm bảo an toàn khi khởi tạo robot.
     */
    public boolean loadIntoParamsIfPresent(MecanumDrive.Params params) {
        if (params == null) {
            return false;
        }
        AutoTuneProfile profile = loadIfPresent();
        if (profile == null) {
            return false;
        }
        profile.applyTo(params);
        return true;
    }

    /**
     * Ghi nguyên tử cả file JSON (để nạp tiếp giữa các bước) và file báo cáo Java copy-paste.
     */
    public boolean save(AutoTuneProfile profile) {
        if (profile == null) {
            lastError = "Profile null";
            return false;
        }
        try {
            if (!baseDir.exists() && !baseDir.mkdirs()) {
                lastError = "Khong tao duoc thu muc " + baseDir.getAbsolutePath();
                return false;
            }
            profile.touchTimestamp();
            writeUtf8Atomic(getParamsFile(), profile.toJson());
            writeUtf8Atomic(getReportFile(), profile.toVietnameseReport());
            lastError = "";
            return true;
        } catch (IOException e) {
            lastError = "Loi luu file: " + e.getMessage();
            return false;
        }
    }

    private static void writeUtf8Atomic(File target, String content) throws IOException {
        File tmp = new File(target.getParentFile(), target.getName() + ".tmp");
        try (FileOutputStream fos = new FileOutputStream(tmp)) {
            fos.write(content.getBytes(StandardCharsets.UTF_8));
            fos.flush();
            fos.getFD().sync();
        }
        if (target.exists() && !target.delete()) {
            // Trên một số filesystem renameTo có thể ghi đè trực tiếp; nếu không được sẽ kiểm tra bên dưới.
        }
        if (!tmp.renameTo(target)) {
            // Fallback ghi trực tiếp nếu rename bị từ chối trên Windows/FAT
            try (FileOutputStream fos = new FileOutputStream(target)) {
                fos.write(content.getBytes(StandardCharsets.UTF_8));
                fos.flush();
            }
            //noinspection ResultOfMethodCallIgnored
            tmp.delete();
        }
    }

    private static String readUtf8(File file) throws IOException {
        try (FileInputStream fis = new FileInputStream(file);
             ByteArrayOutputStream bos = new ByteArrayOutputStream()) {
            byte[] buf = new byte[4096];
            int len;
            while ((len = fis.read(buf)) != -1) {
                bos.write(buf, 0, len);
            }
            return new String(bos.toByteArray(), StandardCharsets.UTF_8);
        }
    }
}
