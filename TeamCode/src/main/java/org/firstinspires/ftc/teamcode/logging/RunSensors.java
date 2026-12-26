package org.firstinspires.ftc.teamcode.logging;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

/** 只有这个后台线程为日志额外查询 Hub。每次发布一份完整读数，控制线程只读快照。 */
final class RunSensors {
    private static final long PERIOD_MS = 100;
    private final Shooter shooter;
    private final DcMotorEx intake, transit;
    private final double intakeTicks, transitTicks;
    private volatile Sample latest = new Sample();
    private volatile boolean stopped;

    private static final class Sample {
        long timeNs;
        double battery = Double.NaN, intakeA = Double.NaN, transitA = Double.NaN;
        double intakeTps = Double.NaN, transitTps = Double.NaN;
    }

    RunSensors(HardwareMap map, Shooter shooter) {
        this.shooter = shooter;
        intake = map.get(DcMotorEx.class, IntakeConstants.INTAKE_MOTOR_NAME);
        transit = map.get(DcMotorEx.class, IntakeConstants.FEED_MOTOR_NAME);
        intakeTicks = ticksPerRev(intake, IntakeConstants.INTAKE_ENCODER_CONNECTED);
        transitTicks = ticksPerRev(transit, IntakeConstants.FEED_ENCODER_CONNECTED);
        shooter.useLogVoltage(() -> latest.battery);
    }

    private static double ticksPerRev(DcMotorEx motor, boolean connected) {
        if (!connected) return Double.NaN;
        MotorConfigurationType type = motor.getMotorType();
        // FTC 的 Unspecified Motor 默认填 1440，不能拿它换算。
        if (type == null || "Motor".equals(type.getXmlTag())) return Double.NaN;
        return type.getTicksPerRev() > 0 ? type.getTicksPerRev() : Double.NaN;
    }

    void start() {
        Thread reader = new Thread(this::poll, "RunLog-sensors");
        reader.setDaemon(true);
        reader.start();
    }

    private void poll() {
        while (!stopped) {
            long start = System.nanoTime();
            Sample sample = new Sample();
            sample.battery = shooter.readBatteryVoltage();
            if (stopped) return;
            sample.intakeA = current(intake);
            if (stopped) return;
            sample.transitA = current(transit);
            if (IntakeConstants.INTAKE_ENCODER_CONNECTED && !stopped) sample.intakeTps = speed(intake);
            if (IntakeConstants.FEED_ENCODER_CONNECTED && !stopped) sample.transitTps = speed(transit);
            sample.timeNs = start + (System.nanoTime() - start) / 2;
            latest = sample;
            try {
                Thread.sleep(Math.max(1, PERIOD_MS - (System.nanoTime() - start) / 1_000_000));
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    private static double current(DcMotorEx motor) {
        try { return motor.getCurrent(CurrentUnit.AMPS); }
        catch (RuntimeException unavailable) { return Double.NaN; }
    }

    private static double speed(DcMotorEx motor) {
        try { return motor.getVelocity(); }
        catch (RuntimeException unavailable) { return Double.NaN; }
    }

    void addLogData(LogRow row) {
        Sample sample = latest;
        double ageMs = sample.timeNs == 0 ? Double.NaN : (System.nanoTime() - sample.timeNs) / 1e6;
        boolean fresh = ageMs <= 3 * PERIOD_MS;
        row.put("battery_v", fresh ? sample.battery : Double.NaN);
        row.put("electrical_age_ms", ageMs);
        row.put("intake_a", fresh ? sample.intakeA : Double.NaN);
        row.put("transit_a", fresh ? sample.transitA : Double.NaN);
        row.put("intake_encoder", IntakeConstants.INTAKE_ENCODER_CONNECTED);
        row.put("transit_encoder", IntakeConstants.FEED_ENCODER_CONNECTED);
        row.put("intake_ticks_rev", intakeTicks);
        row.put("transit_ticks_rev", transitTicks);
        row.put("intake_ticks_s", fresh ? sample.intakeTps : Double.NaN);
        row.put("transit_ticks_s", fresh ? sample.transitTps : Double.NaN);
        row.put("intake_rpm", fresh ? sample.intakeTps * 60 / intakeTicks : Double.NaN);
        row.put("transit_rpm", fresh ? sample.transitTps * 60 / transitTicks : Double.NaN);
    }

    void stop() { stopped = true; }
}
