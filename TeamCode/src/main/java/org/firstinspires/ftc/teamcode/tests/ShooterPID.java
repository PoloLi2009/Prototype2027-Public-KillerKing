package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterTelemetryCommand;
import org.firstinspires.ftc.teamcode.commands.VisionUpdateCommand;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.Pinpoint;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.CellCluster;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/** Public's manual shooting test adapted to KillerKing hardware, RPM and feeding policy. */
@TeleOp(name = "Shooter PID", group = "Quest")
public class ShooterPID extends OpMode {
    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private Drive drive;
    private DriveCommand driving;
    private FeedCommand feeding;
    private Pinpoint pinpoint;
    private Vision vision;
    private VisionUpdateCommand localization;
    private CellCluster targetCell;
    private double hiveDistanceCm = Double.NaN;
    private boolean stopLatched;
    private boolean upWasPressed, downWasPressed, bumperWasPressed, stickWasPressed;

    @Override public void init() {
        CommandScheduler.getInstance().reset();
        shooter = new Shooter(hardwareMap);
        shooter.toggleFlywheel(); // Remain disabled until RT is held after START.
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        drive = new Drive(hardwareMap);
        driving = new DriveCommand(drive, gamepad1);
        feeding = new FeedCommand(intake, gate, gamepad1, this::getRuntime, () -> stopLatched);
        pinpoint = new Pinpoint(hardwareMap);
        vision = new Vision(hardwareMap, Alliance.BLUE);
        Turret turret = new Turret(hardwareMap); // Read camera angle without commanding turret motion.
        localization = new VisionUpdateCommand(vision, pinpoint, turret, () -> {},
                () -> gamepad1.right_trigger > IntakeConstants.TRIGGER_DEADZONE, feeding::isFeedingShot);
        targetCell = null;
        hiveDistanceCm = Double.NaN;
        stopLatched = false;
        upWasPressed = downWasPressed = bumperWasPressed = stickWasPressed = false;
        shooter.setTargetRpm(ShooterDashboardConstants.TARGET_RPM);
        stopMotors();
    }

    @Override public void init_loop() {
        updateDistance(true);
        telemetry.addLine("Manual RPM test with blue HIVE distance; aim the launcher manually.");
        telemetry.addLine("Dashboard: ShooterDashboardConstants P / I / D / F / TARGET_RPM.");
        telemetry.addLine("RT: shoot | LT: intake | LB: reverse | B: stop until RT release.");
        telemetry.addLine("D-pad up/down: +/-25 RPM | RB: gate toggle with RT released | left stick: reset driving heading.");
        telemetry.addData("TargetRPM", ShooterDashboardConstants.TARGET_RPM);
        addDistanceTelemetry();
        telemetry.update();
    }

    @Override public void start() {
        vision.finishPipelineSetup();
        drive.resetYaw();
        shooter.startControl(getRuntime());
        feeding.initialize();
    }

    @Override public void loop() {
        boolean rt = gamepad1.right_trigger > IntakeConstants.TRIGGER_DEADZONE;
        if (gamepad1.b) stopLatched = true;
        else if (!rt) stopLatched = false;
        updateDistance(false);

        if (gamepad1.left_stick_button && !stickWasPressed) drive.resetYaw();
        stickWasPressed = gamepad1.left_stick_button;
        double rpm = ShooterDashboardConstants.TARGET_RPM;
        boolean valid = Double.isFinite(rpm) && rpm >= 0;
        for (double gain : new double[]{ShooterDashboardConstants.P, ShooterDashboardConstants.I,
                ShooterDashboardConstants.D, ShooterDashboardConstants.F}) {
            valid &= Double.isFinite(gain) && gain >= 0;
        }
        boolean spin = valid && rt && !stopLatched;
        if (shooter.isFlywheelEnabled() != spin) shooter.toggleFlywheel();
        if (Double.isFinite(rpm) && rpm >= 0) {
            shooter.setTargetRpm(rpm);
            if (gamepad1.dpad_up && !upWasPressed) shooter.adjustRpm(1);
            if (gamepad1.dpad_down && !downWasPressed) shooter.adjustRpm(-1);
        }
        // Disabled control still samples RPM, but never pulses the motors while RT is released.
        shooter.updateControl(getRuntime(), Double.NaN);
        if (Double.isFinite(rpm) && rpm >= 0) {
            ShooterDashboardConstants.TARGET_RPM = shooter.getTargetRpm();
            if ((gamepad1.dpad_up && !upWasPressed) || (gamepad1.dpad_down && !downWasPressed)) {
                FtcDashboard.getInstance().updateConfig();
            }
        }
        upWasPressed = gamepad1.dpad_up;
        downWasPressed = gamepad1.dpad_down;
        if (stopLatched || !valid) {
            stopMotors();
            feeding.initialize();
        } else {
            driving.execute();
            feeding.execute();
            if (!rt) shooter.stop();
            if (!rt && gamepad1.right_bumper && !bumperWasPressed) gate.setOpen(!gate.isOpen());
        }
        bumperWasPressed = gamepad1.right_bumper;

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("TargetRPM", shooter.getTargetRpm());
        packet.put("RPM", shooter.getFilteredRpm());
        packet.put("RawRPM", shooter.getLastRawRpm());
        packet.put("Output", shooter.getPower());
        packet.put("StopLatched", stopLatched);
        packet.put("FeedPower", intake.getFeedPower());
        packet.put("IntakePower", intake.getIntakePower());
        packet.put("HiveDistanceCm", Double.isFinite(hiveDistanceCm) ? hiveDistanceCm : 0);
        packet.put("HiveDistanceValid", Double.isFinite(hiveDistanceCm) ? 1 : 0);
        ShooterTelemetryCommand.addPort01Encoder(packet, shooter);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.addData("TargetRPM / RPM", "%.0f / %.0f", shooter.getTargetRpm(), shooter.getFilteredRpm());
        telemetry.addData("Intake / Feed", "%.2f / %.2f", intake.getIntakePower(), intake.getFeedPower());
        telemetry.addData("Configuration", valid ? "Valid" : "Invalid: stopped");
        telemetry.addData("Stop latched", stopLatched);
        addDistanceTelemetry();
        telemetry.update();
    }

    @Override public void stop() {
        stopMotors();
        if (vision != null) vision.stop();
        CommandScheduler.getInstance().reset();
    }

    private void updateDistance(boolean initializing) {
        pinpoint.periodic();
        if (initializing) vision.preparePipeline();
        else vision.periodic();
        localization.execute();
        hiveDistanceCm = Double.NaN;
        Pose2D pose = pinpoint.getPose();
        // Do not present the practice start preset as a measured calibration distance.
        if (pose == null || pinpoint.getRewriteCount() == 0) return;
        CellCluster raised = vision.getLastRaisedCell();
        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        if (raised != null) targetCell = raised;
        else if (targetCell == null) targetCell = CellCluster.forSide(Alliance.BLUE,
                y < TurretConstants.SWITCH_Y_INCHES);
        hiveDistanceCm = Math.hypot(targetCell.getTargetXInches() - x,
                targetCell.getTargetYInches() - y) * 2.54;
    }

    private void addDistanceTelemetry() {
        telemetry.addData("到目标 Hive", Double.isFinite(hiveDistanceCm)
                ? String.format(java.util.Locale.US, "%.1f cm", hiveDistanceCm) : "等待有效视觉定位");
        telemetry.addData("Hive target", targetCell == null ? "Blue: waiting for localization" : targetCell);
        telemetry.addData("Limelight", vision.getStatus());
        pinpoint.addTelemetry(telemetry);
    }

    private void stopMotors() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (gate != null) gate.setOpen(false);
        if (drive != null) drive.stop();
    }
}
