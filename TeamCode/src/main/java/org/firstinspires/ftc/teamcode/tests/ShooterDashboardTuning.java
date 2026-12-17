package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterDashboardCommand;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "Shooter Dashboard Tuning", group = "Quest")
public final class ShooterDashboardTuning extends CommandOpMode {
    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private ShooterDashboardCommand shooterCommand;
    private FeedCommand feedCommand;
    private double nextTelemetry;

    @Override
    public void initialize() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        new Turret(hardwareMap); // Center the launcher; aim by positioning the robot for this bench test.
        shooterCommand = new ShooterDashboardCommand(shooter, this::getRuntime);
        feedCommand = new FeedCommand(intake, gate, gamepad1, this::getRuntime,
                () -> false);
        new Trigger(() -> isStarted() && gamepad1.a).whenActive(shooter::toggleFlywheel);
        telemetry.addLine("Dashboard: http://192.168.43.1:8080/dash");
        telemetry.addLine("配置 ShooterDashboardConstants：P / I / D / F / TARGET_RPM");
        telemetry.addLine("START 后飞轮默认开启；手柄 1 A/叉 开关飞轮、LT 吸球、RT 射球、LB 反转");
        telemetry.addLine("云台固定中位 0.50，请手动摆车瞄准");
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        reset();
        try {
            initialize();
            waitForStart();
            if (isStopRequested()) return;
            nextTelemetry = 0;
            schedule(shooterCommand, feedCommand);
            while (opModeIsActive()) {
                run();
            }
        } finally {
            if (shooterCommand != null) shooterCommand.cancel();
            if (feedCommand != null) feedCommand.cancel();
            if (shooter != null) shooter.stop();
            if (intake != null) intake.stop();
            if (gate != null) gate.setOpen(false);
            reset();
        }
    }

    @Override
    public void run() {
        super.run();
        double now = getRuntime();
        if (now < nextTelemetry) return;
        nextTelemetry = now + ShooterDashboardConstants.TELEMETRY_INTERVAL_SECONDS;
        telemetry.addData("TargetRPM", shooter.getTargetRpm());
        telemetry.addData("RPM", shooter.getFilteredRpm());
        telemetry.addData("RawRPM", shooter.getLastRawRpm());
        double port01TicksPerSecond = shooter.readPort01EncoderVelocity();
        telemetry.addData(ShooterConstants.PORT01_ENCODER_KEY, port01TicksPerSecond);
        telemetry.addData(ShooterConstants.PORT01_ENCODER_KEY + " RPM",
                port01TicksPerSecond * 60.0 / ShooterConstants.PORT01_ENCODER_TICKS_PER_REVOLUTION);
        telemetry.addData("ErrorRPM", shooter.getTargetRpm() - shooter.getFilteredRpm());
        telemetry.addData("Output", shooter.getPower());
        telemetry.addData("飞轮开关 (A/叉)", shooter.isFlywheelEnabled() ? "开启" : "关闭");
        telemetry.addData("P", ShooterDashboardConstants.P);
        telemetry.addData("I", ShooterDashboardConstants.I);
        telemetry.addData("D", ShooterDashboardConstants.D);
        telemetry.addData("F", ShooterDashboardConstants.F);
        telemetry.addData("参数", shooterCommand.isConfigurationValid() ? "已应用" : "参数无效，保留有效设定");
        telemetry.addData("飞轮到速（仅显示）", shooter.isReadyToFeed());
        telemetry.addData("球挡", gate.isOpen() ? "开" : "关");
        telemetry.addData("Intake 高度", intake.getLiftPosition());
        telemetry.addData(ShooterConstants.GRAPH_AXIS_MIN_KEY, ShooterConstants.GRAPH_AXIS_MIN_RPM);
        telemetry.addData(ShooterConstants.GRAPH_AXIS_MAX_KEY, ShooterConstants.GRAPH_AXIS_MAX_RPM);
        telemetry.update();
    }
}
