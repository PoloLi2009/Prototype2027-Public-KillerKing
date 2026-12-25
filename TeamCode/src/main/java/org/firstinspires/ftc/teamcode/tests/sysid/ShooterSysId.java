package org.firstinspires.ftc.teamcode.tests.sysid;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;

@TeleOp(name = "Shooter SysId", group = "Quest")
public final class ShooterSysId extends LinearOpMode {
    private BufferedWriter log;
    private String logStatus = "未开始";

    @Override public void runOpMode() throws InterruptedException {
        Shooter shooter = null;
        Intake intake = null;
        Gate gate = null;
        try {
            shooter = new Shooter(hardwareMap);
            shooter.stop();
            intake = new Intake(hardwareMap);
            intake.stop();
            gate = new Gate(hardwareMap);
            Turret turret = new Turret(hardwareMap);
            List<VoltageSensor> sensors = hardwareMap.getAll(VoltageSensor.class);
            while (opModeInInit()) {
                telemetry.addLine("Shooter SysId | 清空通道，固定车身，START 后云台回中");
                telemetry.addData("电池", "%.2f V", battery(sensors));
                telemetry.addData("ShooterLiveTuningConstants", "%.0f RPM，每组 %d 轮",
                        ShooterLiveTuningConstants.TARGET_RPM, ShooterLiveTuningConstants.MIN_VOLLEYS_PER_CANDIDATE);
                telemetry.addLine("按住 A 空载采集，松开中止 | X 计算 | Y 四球验证 | B 取消");
                telemetry.update();
                sleep(100);
            }
            if (isStopRequested()) return;
            SysIdSession s;
            try {
                s = new SysIdSession(ShooterTuningSession.Settings.capture());
            } catch (IllegalArgumentException e) {
                while (opModeIsActive()) {
                    telemetry.addData("配置错误", e.getMessage());
                    telemetry.update();
                    sleep(100);
                }
                return;
            }
            turret.setOffsetDegrees(0);
            openLog();
            double next = 0;
            while (opModeIsActive()) {
                double rpm = shooter.readRawRpm();
                double volts = battery(sensors);
                double now = getRuntime();
                SysIdSession.Phase previous = s.phase;
                s.tick(now, rpm, volts, gamepad1.a, gamepad1.x, gamepad1.y, gamepad1.b,
                        gamepad1.left_trigger > IntakeConstants.TRIGGER_DEADZONE, gamepad1.left_bumper);
                if (isStopRequested()) break;
                shooter.setOpenLoopPower(s.power);
                if (gate.isOpen() != s.gate) gate.setOpen(s.gate);
                if (s.phase == SysIdSession.Phase.FEED)
                    intake.setPowers(IntakeConstants.FIRE_INTAKE_MOTOR_POWER, IntakeConstants.FIRE_FEED_MOTOR_POWER);
                else if (s.intake != 0)
                    intake.setPowers(s.intake * IntakeConstants.INTAKE_MOTOR_POWER, s.intake * IntakeConstants.FEED_MOTOR_POWER);
                else intake.stop();
                boolean changed = previous != s.phase;
                if (changed || s.emptyRun() || s.loadedRun()) writeSample(s, now, rpm, volts);
                if (now >= next || changed) {
                    show(s, rpm, volts);
                    next = now + .20;
                }
                sleep(10);
            }
        } finally {
            if (shooter != null) shooter.stop();
            if (intake != null) intake.stop();
            if (gate != null) gate.setOpen(false);
            closeLog();
            CommandScheduler.getInstance().reset();
        }
    }

    private static double battery(List<VoltageSensor> sensors) {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : sensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) lowest = Math.min(lowest, voltage);
        }
        return Double.isFinite(lowest) ? lowest : Double.NaN;
    }

    private void show(SysIdSession s, double rpm, double volts) {
        telemetry.addData("阶段", "%s | %.0f RPM", s.phase, s.settings.target);
        telemetry.addLine(s.status);
        telemetry.addData("实测 / 电池 / 功率", "%.0f RPM | %.2f V | %.3f", rpm, volts, s.power);
        if (s.model == null) {
            telemetry.addLine("清空通道 | 按住 A 采集 | 松开 A 后 X 计算 | B 取消");
            if (s.capture != null) telemetry.addData("有效采样窗口", s.capture.size());
        } else {
            FlywheelModel m = s.model;
            telemetry.addData("kS / kV / kA", "%.5f / %.8f / %.8f", m.kS, m.kV, m.kA);
            telemetry.addData("拟合 RMS / 周期 / 最高转速", "%.3f V / %.1f ms / %.0f RPM", m.rmsVolts, 1000*m.period, m.maxRpm);
            if (s.phase == SysIdSession.Phase.DONE) {
                if (s.winner < 0) telemetry.addLine("无合格组，未写入参数");
                else telemetry.addData("推荐 kP (V/RPM)，未写入", "第 %d 组 %.8f", s.winner+1, s.gains[s.winner]);
                for (int k = 0; k < s.gains.length; k++) {
                    if (s.rejected[k]) telemetry.addData("组 " + (k+1), "排除");
                    else telemetry.addData("组 " + (k+1), "%.8f | 均分 %.1f", s.gains[k], s.scores[k]/s.counts[k]);
                }
            } else {
                telemetry.addLine("LT 装球 | LB 反转 | 每轮四球按 Y | B 取消");
                telemetry.addData("轮次 / 组 / kP (V/RPM)", "%d/%d | %d/3 | %.8f",
                        s.pass+1, s.settings.minimumVolleys, s.index+1, s.gains[s.index]);
            }
            if (s.last != null && s.last.valid) {
                telemetry.addData("送料绝对误差 / 最低 / 过冲 RPM", "%.1f / %.0f / %.0f",
                        s.last.feedError, s.last.lowest, s.last.overshoot);
                if (s.last.recoveryTime > s.settings.recoverySeconds) telemetry.addLine("采样结束时未检测到稳定回速");
                else telemetry.addData("送料结束后回速", "%.0f ms", 1000*s.last.recoveryTime);
                telemetry.addData("最低电压 / 送料及恢复满功率", "%.2f V / %.0f ms", s.minBattery, 1000*s.fullSeconds);
            }
        }
        telemetry.addData("CSV", logStatus);
        telemetry.update();
    }

    private void openLog() {
        try {
            File dir = new File(AppUtil.ROOT_FOLDER, "ShooterSysId");
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("无法创建目录");
            File file = new File(dir, "run-" + System.currentTimeMillis() + ".csv");
            log = new BufferedWriter(new FileWriter(file), 65536);
            logStatus = file.getAbsolutePath();
            log.write("seconds,phase,rpm,battery_V,new_power,target_rpm,group,kP,kS,kV,kA,gate,intake\n");
        } catch (IOException e) {
            closeLog();
            logStatus = "无法建日志 " + e.getMessage();
        }
    }

    private void writeSample(SysIdSession s, double time, double rpm, double voltage) {
        if (log == null) return;
        try {
            FlywheelModel m = s.model;
            log.write(time + "," + s.phase + "," + rpm + "," + voltage + "," + s.power + ","
                    + s.settings.target + "," + (s.index+1) + "," + s.gains[s.index] + ","
                    + (m == null ? ",," : m.kS + "," + m.kV + "," + m.kA) + "," + s.gate + "," + s.intake + "\n");
            if (!s.loadedRun() && !s.emptyRun()) log.flush();
        } catch (IOException e) {
            closeLog();
            logStatus = "日志中断 " + e.getMessage();
        }
    }

    private void closeLog() {
        if (log == null) return;
        try { log.close(); } catch (IOException ignored) { }
        log = null;
    }
}
