package org.firstinspires.ftc.teamcode.logging;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;

final class RunLogFiles {
    private RunLogFiles() { }

    // 每批关闭文件，突然掉电时保留已写入的 .part。正常 STOP 完成后才发布 .csv。
    static void append(File dir, String name, String csv, boolean first, boolean finish) throws IOException {
        if (name == null || !name.matches("[0-9]+-(RED|BLUE)(_TUNING)?-[a-f0-9]+") || csv == null) {
            throw new IOException("Invalid log name or data");
        }
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create RunLogs");
        File partial = new File(dir, name + ".part");
        File complete = new File(dir, name + ".csv");
        if (complete.exists() || (first ? !partial.createNewFile() : !partial.isFile())) {
            throw new IOException("Unexpected log state");
        }
        try (FileOutputStream out = new FileOutputStream(partial, true)) {
            out.write(csv.getBytes(StandardCharsets.UTF_8));
            if (finish) out.getFD().sync();
        }
        if (finish && !partial.renameTo(complete)) throw new IOException("Cannot finalize log");
    }
}
