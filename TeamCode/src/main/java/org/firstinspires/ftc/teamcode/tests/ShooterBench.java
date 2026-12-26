package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/** 每次 START 只允许一个动作。装球、空转、四球测试必须分别启动，禁止自动衔接。 */
@Disabled // 实车测试结束，比赛包不开放台架入口。
@Config
@TeleOp(name = "Shooter Bench", group = "Quest")
public final class ShooterBench extends LinearOpMode {
    public static volatile int ACTION, HEARTBEAT;
    public static volatile double P = .0023, F = .000184;
    public static volatile double TRANSIT = IntakeConstants.FIRE_FEED_MOTOR_POWER;
    public static volatile double ASSIST = 0, BEGIN_MS = 50, END_MS = 300;
    private static final int LOAD = 1, DRY = 2, FOUR = 3;
    private static final double TARGET = 3375;
    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private final StringBuilder samples = new StringBuilder(50000);
    private String status = "IDLE";
    private double nextShow;

    @Override public void runOpMode() throws InterruptedException {
        ACTION = HEARTBEAT = 0;
        try {
            shooter = new Shooter(hardwareMap);
            shooter.stop();
            intake = new Intake(hardwareMap);
            intake.stop();
            gate = new Gate(hardwareMap);
            telemetry.addLine("单次台架测试 | STOP 或 B 取消 | 不控制底盘和云台");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            ACTION = HEARTBEAT = 0;
            double start = getRuntime();
            while (opModeIsActive() && !gamepad1.b && !gamepad2.b && getRuntime()-start < 5) {
                if (ACTION != 0 && HEARTBEAT > 0) {
                    runOnce(ACTION);
                    return;
                }
                show("WAIT", "");
                sleep(10);
            }
        } finally {
            ACTION = HEARTBEAT = 0;
            if (intake != null) intake.stop();
            if (shooter != null) shooter.stop();
            if (gate != null) gate.setOpen(false);
            if (samples.length() > 0) save();
            show(status, samples.toString());
            CommandScheduler.getInstance().reset();
        }
    }

    private void runOnce(int action) throws InterruptedException {
        double p = P, f = F, assist = ASSIST, begin = BEGIN_MS, end = END_MS;
        double transit = TRANSIT;
        if (action < LOAD || action > FOUR || !(transit >= .65 && transit <= .90
                && p >= .001 && p <= .0035 && f >= .00016 && f <= .000205
                && assist >= 0 && assist <= .25 && begin >= 0 && end > begin && end <= 400)) {
            status = "INVALID";
            return;
        }
        double t0 = getRuntime(), last = t0, beatTime = t0, ready = Double.NaN;
        double opened = Double.NaN, feedStart = Double.NaN;
        int beat = HEARTBEAT;
        shooter.setTargetRpm(TARGET);
        shooter.setGains(p, 0, 0, f);
        shooter.startControl(t0);
        status = "CANCELLED";
        while (opModeIsActive() && !gamepad1.b && !gamepad2.b) {
            double now = getRuntime(), elapsed = now - t0;
            if (HEARTBEAT != beat) {
                beat = HEARTBEAT;
                beatTime = now;
            }
            if (ACTION != action || beat <= 0 || now-beatTime > .55 || now-last > .12) {
                status = "TIMEOUT";
                return;
            }
            last = now;
            if (action == LOAD) {
                if (elapsed >= 8) { status = "LOADED"; return; }
                intake.setPowers(IntakeConstants.INTAKE_MOTOR_POWER, IntakeConstants.FEED_MOTOR_POWER);
                show("INTAKE", "");
                sleep(10);
                continue;
            }
            if (elapsed >= 5 || (action == DRY && elapsed >= 3.0)) {
                status = action == DRY ? "DRY_DONE" : "TIME_LIMIT";
                return;
            }

            // 送料起始时间以通道实际启动为准。只在第一个时间窗补功率。
            double ms = 1000 * (now - feedStart);
            double extra = ms >= begin && ms < end ? assist : 0;
            shooter.setGains(p, 0, 0, f + extra / TARGET);
            shooter.updateControl(now, Double.NaN);
            double raw = shooter.getLastRawRpm(), rpm = shooter.getFilteredRpm();
            if (!Double.isFinite(raw) || raw < -100 || raw > 3650
                    || (elapsed > .5 && raw < 100) || (!Double.isNaN(opened) && raw < 2700)) {
                status = "RPM_FAULT";
                return;
            }
            if (action == FOUR && Double.isNaN(opened)) {
                if (Math.abs(rpm - TARGET) > 45) ready = Double.NaN;
                else if (Double.isNaN(ready)) ready = now;
                if (elapsed > 3.3) { status = "NOT_READY"; return; }
                if (now - ready >= .20) {
                    gate.setOpen(true);
                    opened = now;
                }
            }
            if (now-opened >= GateConstants.PRE_OPEN_SECONDS && Double.isNaN(feedStart)) {
                if (Math.abs(rpm - TARGET) > 65 || isStopRequested()) { status = "NOT_READY"; return; }
                intake.setPowers(IntakeConstants.FIRE_INTAKE_MOTOR_POWER, transit);
                feedStart = now;
            }
            if (now-feedStart >= 1.2 && gate.isOpen()) {
                intake.stop();
                gate.setOpen(false);
            }
            samples.append(Math.round(elapsed*1000)).append(',').append(Math.round(raw)).append(',')
                    .append(Math.round(rpm)).append(',').append(Math.round(10000*shooter.getPower()))
                    .append(',').append(Double.isNaN(feedStart) ? -1 : Math.round((now-feedStart)*1000))
                    .append(',').append(extra).append(',').append(intake.getFeedPower()).append('\n');
            if (now-feedStart >= 1.65) { status = "DONE"; return; }
            show(Double.isNaN(feedStart) ? "SPIN" : "TEST", "");
            sleep(8);
        }
    }

    private void show(String phase, String data) {
        if (data.isEmpty() && getRuntime() < nextShow && ACTION != 0) return;
        nextShow = getRuntime() + .15;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Bench", phase);
        if (!data.isEmpty()) packet.put("Trace", data);
        if (shooter != null) packet.put("RPM", shooter.getFilteredRpm());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.addData("Shooter Bench", phase);
        telemetry.update();
    }

    private void save() {
        File dir = new File(android.os.Environment.getExternalStorageDirectory(), "ShooterSysId");
        if (!dir.isDirectory() && !dir.mkdirs()) return;
        try (FileWriter out = new FileWriter(new File(dir, "bench-" + System.currentTimeMillis() + ".csv"))) {
            out.write("ms,raw,filtered,power_10000,feed_ms,extra,transit\n");
            out.write(samples.toString());
        } catch (IOException ignored) { /* Dashboard 同步回传一份 */ }
    }
}
