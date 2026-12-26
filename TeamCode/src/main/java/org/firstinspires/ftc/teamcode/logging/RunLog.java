package org.firstinspires.ftc.teamcode.logging;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

import java.util.function.Consumer;

/** 每局一个日志。START 后每次调度结束记一帧，STOP 时先停机构再异步收尾。 */
public final class RunLog {
    private final String mode;
    private final RunSensors sensors;
    private final AsyncCsv writer;
    private final Consumer<LogRow> capture;
    private final long start = System.nanoTime();
    private long previous;
    private int sequence;
    private String failure;

    RunLog(HardwareMap map, Shooter shooter, String mode, Consumer<LogRow> capture, AsyncCsv.Sink sink) {
        this.mode = mode;
        this.capture = capture;
        sensors = new RunSensors(map, shooter);
        writer = new AsyncCsv(sink);
        sensors.start();
    }

    public static RunLog start(HardwareMap map, Shooter shooter, String mode, Consumer<LogRow> capture) {
        try {
            return new RunLog(map, shooter, mode, capture,
                    new AndroidLogSink(map.appContext.getApplicationContext(), mode));
        } catch (RuntimeException unavailable) {
            System.err.println("RunLog start: " + unavailable);
            return null;
        }
    }

    private LogRow snapshot(boolean stop) {
        if (failure != null || writer.failed()) return null;
        try {
            long now = System.nanoTime();
            LogRow row = new LogRow(sequence == 0);
            row.put("seq", sequence);
            row.put("time_ms", (now - start) / 1e6);
            row.put("unix_ms", System.currentTimeMillis());
            row.put("dt_ms", sequence == 0 ? Double.NaN : (now - previous) / 1e6);
            row.put("mode", mode);
            row.put("phase", stop ? "STOP" : sequence == 0 ? "START" : "RUN");
            row.put("dropped", writer.dropped());
            sensors.addLogData(row);
            capture.accept(row);
            previous = now;
            sequence++;
            return row;
        } catch (RuntimeException error) {
            failure = error.toString();
            sensors.stop();
            return null;
        }
    }

    public void record() {
        LogRow row = snapshot(false);
        if (row != null) writer.submit(row);
        else sensors.stop();
    }

    public void stop() {
        sensors.stop();
        writer.finish(snapshot(true));
    }

    public String status() {
        return failure == null ? writer.status() : "采样失败 " + failure;
    }

    public static void gamepad(LogRow row, String prefix, Gamepad gp) {
        row.put(prefix + "lt", gp.left_trigger);
        row.put(prefix + "rt", gp.right_trigger);
        row.put(prefix + "lb", gp.left_bumper);
        row.put(prefix + "rb", gp.right_bumper);
        row.put(prefix + "a", gp.a);
        row.put(prefix + "b", gp.b);
        row.put(prefix + "x", gp.x);
        row.put(prefix + "y", gp.y);
        row.put(prefix + "up", gp.dpad_up);
        row.put(prefix + "down", gp.dpad_down);
        row.put(prefix + "left", gp.dpad_left);
        row.put(prefix + "right", gp.dpad_right);
        row.put(prefix + "l3", gp.left_stick_button);
        row.put(prefix + "r3", gp.right_stick_button);
        row.put(prefix + "lx", gp.left_stick_x);
        row.put(prefix + "ly", gp.left_stick_y);
        row.put(prefix + "rx", gp.right_stick_x);
        row.put(prefix + "ry", gp.right_stick_y);
        row.put(prefix + "start", gp.start);
        row.put(prefix + "back", gp.back);
    }
}
