package org.firstinspires.ftc.teamcode.logging;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.opmodes.teleops.*;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.Pinpoint;
import java.io.*;
import java.lang.reflect.*;
import java.nio.file.Files;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicInteger;

/** Host-side integration test. Uses production OpModes, snapshots, queues and files without ADB. */
public final class RunLogCheck {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    static final class Disk implements AsyncCsv.Sink {
        final File dir;
        final String name;
        final CountDownLatch saved = new CountDownLatch(1);
        final CountDownLatch ready = new CountDownLatch(1);
        final CountDownLatch release = new CountDownLatch(1);
        Disk(File dir, String name) { this.dir = dir; this.name = name; }
        public void open() throws Exception {
            ready.countDown();
            check(release.await(5, TimeUnit.SECONDS), "producer blocked on disk");
        }
        public void write(String data, boolean first, boolean finish) throws Exception {
            RunLogFiles.append(dir, name, data, first, finish);
        }
        public void close() { saved.countDown(); }
    }

    static <T> T mock(Class<T> type, InvocationHandler handler) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class[]{type}, handler));
    }

    static Object field(KillerKingTeleOp op, String name) throws Exception {
        Field f = KillerKingTeleOp.class.getDeclaredField(name);
        f.setAccessible(true);
        return f.get(op);
    }

    static void checkMode(KillerKingTeleOp op, String mode, File dir) throws Exception {
        Map<String,Object> devices = new HashMap<>();
        AtomicInteger unexpected = new AtomicInteger();
        CountDownLatch sampled = new CountDownLatch(1);
        for (String name : "00 01 02 03 0 1 2 3".split(" ")) {
            devices.put(name, mock(DcMotorEx.class, (o,m,a) -> {
                if (m.getName().equals("getCurrent")) {
                    if (!Thread.currentThread().getName().equals("RunLog-sensors")) unexpected.incrementAndGet();
                    if (name.equals("02")) sampled.countDown();
                    return name.equals("03") ? 1.25 : 2.5;
                }
                if (m.getName().equals("getVelocity")) {
                    if (name.equals("02") || name.equals("03")) unexpected.incrementAndGet();
                    return 1575.0;
                }
                return null;
            }));
        }
        for (String name : "s0 s00 s1 s2 s01 s3 s03".split(" ")) {
            devices.put(name, mock(Servo.class, (o,m,a) -> null));
        }
        devices.put("battery", mock(VoltageSensor.class, (o,m,a) -> 12.36));
        devices.put("imu", mock(IMU.class, (o,m,a) -> m.getName().equals("initialize") ? true : null));
        op.hardwareMap = new HardwareMap(devices);
        op.gamepad1 = new Gamepad();
        op.gamepad2 = new Gamepad();
        op.telemetry = mock(Telemetry.class, (o,m,a) -> m.getReturnType() == boolean.class ? false : null);
        op.initialize();
        Shooter shooter = (Shooter) field(op, "shooter");
        shooter.startControl(0);
        shooter.updateControl(.02, Double.NaN);
        Pinpoint pinpoint = (Pinpoint) field(op, "pinpoint");
        Method set = Pinpoint.class.getDeclaredMethod("updatePose", Pose2D.class);
        set.setAccessible(true);
        set.invoke(pinpoint, new Pose2D(DistanceUnit.INCH, 22, 35, AngleUnit.DEGREES, 45));
        Method capture = KillerKingTeleOp.class.getDeclaredMethod("captureLog", LogRow.class);
        capture.setAccessible(true);
        Disk disk = new Disk(dir, "1234567890000-" + mode + "-ab1");
        disk.release.countDown();
        RunLog log = new RunLog(op.hardwareMap, shooter, mode, row -> {
            try { capture.invoke(op, row); }
            catch (Exception e) { throw new AssertionError(e); }
        }, disk);
        check(sampled.await(2, TimeUnit.SECONDS), "current not sampled");
        for (int i=0; i<15; i++) { log.record(); Thread.sleep(3); }
        shooter.stop();
        log.stop();
        check(disk.saved.await(3, TimeUnit.SECONDS), "STOP drain timeout");
        List<String> lines = Files.readAllLines(new File(dir, disk.name + ".csv").toPath());
        check(lines.size() == 17, "lost samples");
        List<String> keys = Arrays.asList(lines.get(0).split(","));
        check(keys.size() == new HashSet<>(keys).size(), "duplicate CSV keys");
        for (String line : lines) check(line.split(",", -1).length == keys.size(), "schema mismatch");
        String[] values = lines.get(15).split(",", -1);
        check(values[keys.indexOf("assist_elapsed_ms")].isEmpty(), "idle assist clock must be blank");
        for (String key : "intake_rpm transit_rpm intake_ticks_s transit_ticks_s".split(" ")) {
            check(values[keys.indexOf(key)].isEmpty(), "fabricated speed");
        }
        check(unexpected.get() == 0, "hardware access on wrong thread or missing encoder");
        for (String pair : "battery_v=12.36 intake_a=1.25 transit_a=2.5 shooter_rpm=3375 od_x_in=22 od_y_in=35 od_heading_deg=45".split(" ")) {
            String[] p = pair.split("=");
            check(Math.abs(Double.parseDouble(values[keys.indexOf(p[0])])-Double.parseDouble(p[1])) < 1e-6, pair);
        }
        check(lines.get(16).contains("\"STOP\""), "no STOP");
        System.out.println(mode + " OK: " + keys.size() + " fields, 16 frames");
        op.reset();
    }

    public static void main(String[] args) throws Exception {
        File dir = new File(args[0]);
        Disk blocked = new Disk(dir, "123-RED-ab");
        AsyncCsv csv = new AsyncCsv(blocked);
        check(blocked.ready.await(2, TimeUnit.SECONDS), "writer startup");
        for (int i=0; i<300; i++) {
            LogRow row = new LogRow(i==0);
            row.put("n", i);
            row.put("status", "hello,\"world\"");
            csv.submit(row);
        }
        LogRow stop = new LogRow(false);
        stop.put("n", 300);
        stop.put("status", "STOP");
        csv.finish(stop);
        check(csv.dropped() == 44, "queue did not bound memory");
        blocked.release.countDown();
        check(blocked.saved.await(3, TimeUnit.SECONDS), "delayed disk");
        List<String> lines = Files.readAllLines(new File(dir, blocked.name + ".csv").toPath());
        check(lines.size()==258 && lines.get(257).equals("300,\"STOP\""), "saturated STOP");
        check(lines.get(1).equals("0,\"hello,\"\"world\"\"\""), "CSV escaping");
        RunLogFiles.append(dir, "789-BLUE-123", "partial", true, false);
        check(new File(dir, "789-BLUE-123.part").isFile() && !new File(dir, "789-BLUE-123.csv").exists(), "unfinished run");
        try { RunLogFiles.append(dir, "../unsafe", "bad", true, false); throw new AssertionError(); }
        catch (IOException expected) { }
        System.out.println("Slow disk, saturation, partial run and CSV escaping OK");
        checkMode(new KillerKingRedTeleOp(), "RED", dir);
        checkMode(new KillerKingBlueTeleOp(), "BLUE", dir);
        checkMode(new KillerKingRedTuningTeleOp(), "RED_TUNING", dir);
        checkMode(new KillerKingBlueTuningTeleOp(), "BLUE_TUNING", dir);
    }
}
