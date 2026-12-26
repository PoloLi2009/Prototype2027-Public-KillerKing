package org.firstinspires.ftc.teamcode.opmodes.teleops;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.LowerFlowerScoopCommand;
import org.firstinspires.ftc.teamcode.commands.RaiseFlowerScoopCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterTelemetryCommand;
import org.firstinspires.ftc.teamcode.commands.TurretAimCommand;
import org.firstinspires.ftc.teamcode.commands.VisionUpdateCommand;
import org.firstinspires.ftc.teamcode.logging.LogRow;
import org.firstinspires.ftc.teamcode.logging.RunLog;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveConstants;
import org.firstinspires.ftc.teamcode.subsystems.flowerscoop.FlowerScoop;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.hivelights.HiveLights;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.Pinpoint;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterComparison;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionConstants;

import java.util.function.BooleanSupplier;

public abstract class KillerKingTeleOp extends CommandOpMode {
    private final Alliance alliance;
    private final boolean tuneShooter;
    private Drive drive;
    private Shooter shooter;
    private ShooterComparison shooterComparison;
    private ShooterTelemetryCommand shooterTelemetry;
    private Intake intake;
    private Gate gate;
    private FlowerScoop flowerScoop;
    private HiveLights hiveLights;
    private Vision vision;
    private FeedCommand feedCommand;
    private RunLog runLog;
    private static final double[] GATE_TEST_SECONDS = {GateConstants.PRE_OPEN_SECONDS, 0.40, 0.10};
    private int gateTestIndex;
    private VisionUpdateCommand visionUpdateCommand;
    private TurretAimCommand turretAimCommand;
    private double shotLockStartedAt = Double.NaN;
    private boolean deadZoneRumbling;
    private Pose2D startPose;
    private Pinpoint pinpoint;
    private String startPoseSource;
    // Loop time telemetry, for the Shooter Auto Tuner loop period: a running average, and the longest
    // loop of the last LOOP_PEAK_WINDOW_NS.
    private static final long LOOP_PEAK_WINDOW_NS = 2_000_000_000L;
    private long lastLoopNs;
    private long loopWindowStartNs;
    private double loopMsAverage = Double.NaN;
    private double loopMsWindowMax;
    private double loopMsShownMax = Double.NaN;

    protected KillerKingTeleOp(Alliance alliance, boolean tuneShooter) {
        this.alliance = alliance;
        this.tuneShooter = tuneShooter;
    }

    @Override
    public void initialize() {
        drive = new Drive(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooterTelemetry = new ShooterTelemetryCommand(shooter, this::getRuntime);
        if (!tuneShooter) {
            shooter.toggleDistanceRpm();
        }
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        flowerScoop = new FlowerScoop(hardwareMap);
        hiveLights = new HiveLights(hardwareMap);
        startPose = tuneShooter ? PinpointConstants.START_POSE
                : alliance == Alliance.RED ? PinpointConstants.RED_TELEOP_START_POSE
                : PinpointConstants.BLUE_TELEOP_START_POSE;
        startPoseSource = "调参场地中心";
        if (!tuneShooter) {
            AutoEndPose.Result inherited = AutoEndPose.consume(alliance);
            if (inherited.pose != null) {
                startPose = inherited.pose;
                startPoseSource = inherited.source + " 实测";
            } else {
                startPoseSource = "未继承坐标：" + inherited.source + "；练习预设，请确认摆位";
            }
        }
        pinpoint = new Pinpoint(hardwareMap, startPose);
        shotLockStartedAt = Double.NaN;
        hiveLights.setDefaultCommand(new RunCommand(() -> {
            if (isShotLocked()) {
                hiveLights.showShotLock(getRuntime() - shotLockStartedAt);
            } else {
                hiveLights.showDistance(pinpoint.getRawOdometry(), turretAimCommand.getTargetCell(),
                        turretAimCommand.isInDeadZone(), turretAimCommand.isTurretOnTarget());
            }
        }, hiveLights));
        Turret turret = new Turret(hardwareMap);
        feedCommand = new FeedCommand(intake, gate, gamepad1, this::getRuntime,
                () -> isShotLocked() || shooter.hasFeedbackFault());
        bindGateTiming();
        shooter.useFourBallControl(feedCommand::isFeedingShot);
        intake.setDefaultCommand(feedCommand);
        vision = new Vision(hardwareMap, alliance);
        visionUpdateCommand = new VisionUpdateCommand(vision, pinpoint, turret,
                hiveLights::flashAlignmentComplete,
                () -> gamepad1.right_trigger > IntakeConstants.TRIGGER_DEADZONE,
                () -> !tuneShooter && feedCommand.isFeedingShot());
        vision.setDefaultCommand(visionUpdateCommand);

        drive.setDefaultCommand(new DriveCommand(drive, gamepad1));
        turretAimCommand = new TurretAimCommand(visionUpdateCommand::getAimPose, alliance,
                vision::getLastRaisedCell, turret);
        turret.setDefaultCommand(turretAimCommand);
        shooter.setDefaultCommand(new ShooterCommand(shooter, this::getRuntime,
                turretAimCommand::getTargetDistanceCm, turretAimCommand::getTargetDeltaXInches,
                turretAimCommand::getRobotYInches));

        onPress(() -> gamepad1.dpad_left, () -> shooter.adjustRpm(-1));
        onPress(() -> gamepad1.dpad_right, () -> shooter.adjustRpm(1));
        if (!tuneShooter) {
            // Both match TeleOps use gamepad 2 for RPM trim; tuning uses it to select a gain.
            onPress(() -> gamepad2.dpad_left, () -> shooter.adjustRpm(-1));
            onPress(() -> gamepad2.dpad_right, () -> shooter.adjustRpm(1));
        }
        onPress(() -> gamepad1.dpad_up, intake::raiseLift);
        onPress(() -> gamepad1.dpad_down, intake::lowerLift);
        onPress(() -> gamepad1.b, visionUpdateCommand::forceVisionAlignment);
        // The co-driver can force the same Limelight alignment (gamepad 2 circle / B is otherwise unused).
        onPress(() -> gamepad2.b, visionUpdateCommand::forceVisionAlignment);
        onPress(() -> gamepad2.y, this::toggleShotLock);
        onPress(() -> gamepad2.left_stick_button, () -> {
            if (canSwitchShooter()) shooter.toggleFourBall();
        });
        onPress(() -> gamepad1.y, turretAimCommand::toggleAim);
        onPress(() -> gamepad1.a, shooter::toggleFlywheel);
        onPress(() -> gamepad1.x, drive::resetYaw);
        scheduleOnPress(() -> gamepad1.right_stick_button, new ConditionalCommand(
                new LowerFlowerScoopCommand(flowerScoop),
                new RaiseFlowerScoopCommand(flowerScoop),
                flowerScoop::isRaised));

        telemetry.addLine("Killer King 初始化完成");
        addStartPoseTelemetry();
        telemetry.addLine(tuneShooter
                ? "←/→ 调 RPM  LT 吸球  RT 射球  LB 反转  圆圈/B 强制 Limelight 校准（手柄 1、2 都可以）"
                : "←/→ 调 RPM、圆圈/B 强制 Limelight 校准（手柄 1、2 都可以）  LT 吸球  RT 射球  LB 反转");
        telemetry.addLine("手柄 1 ↑/↓ 抬升  三角/Y 切换自瞄（默认开）  叉/A 开关飞轮  方块/X 重置驾驶朝向");
        telemetry.addLine("手柄 2 三角/Y 切换射球锁（默认可射球），锁定时双灯橙色双闪");
        telemetry.addLine("松开主操 RT，按副操左摇杆 L3 切换四球补偿 / 原 PIDF");
        telemetry.addLine("按下右摇杆 抬起/放下 Flower 铲（默认抬起）");
        addGateTelemetry();
        if (tuneShooter) {
            shooterComparison = new ShooterComparison();
            bindShooterTuning();
            addShooterTuningTelemetry();
        } else {
            visionUpdateCommand.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        reset();
        runLog = null;
        try {
            initialize();
            while (opModeInInit()) {
                vision.preparePipeline();
                addGateTelemetry();
                if (tuneShooter) {
                    addShooterTuningTelemetry();
                } else {
                    // Seed as soon as the reset has finished while the robot is still stationary.
                    pinpoint.periodic();
                    addStartPoseTelemetry();
                    pinpoint.addTelemetry(telemetry, "Pinpoint 当前位姿");
                    telemetry.addData("Limelight INIT", "P%d / %s",
                            vision.getExpectedPipeline(), vision.getStatus());
                }
                telemetry.update();
                sleep(VisionConstants.pipelineInitPollMs);
            }
            vision.finishPipelineSetup();
            if (isStopRequested()) {
                return;
            }

            // Driver forward relative to the robot = the alliance's field direction minus the start
            // heading (the robot starts at the Pinpoint start pose, e.g. where AUTO parked).
            drive.resetYaw((alliance == Alliance.RED
                    ? DriveConstants.RED_DRIVER_FORWARD_FIELD_DEGREES
                    : DriveConstants.BLUE_DRIVER_FORWARD_FIELD_DEGREES)
                    - startPose.getHeading(AngleUnit.DEGREES));
            schedule(drive.getDefaultCommand(), feedCommand, visionUpdateCommand,
                    turretAimCommand, shooter.getDefaultCommand(),
                    hiveLights.getDefaultCommand(), shooterTelemetry);
            runLog = RunLog.start(hardwareMap, shooter, alliance.name() + (tuneShooter ? "_TUNING" : ""),
                    this::captureLog);
            while (opModeIsActive()) {
                run();
            }
        } finally {
            try {
                reset();
                if (drive != null) drive.stop();
                if (shooter != null) shooter.stop();
                if (intake != null) intake.stop();
                if (gate != null && gate.isOpen()) gate.setOpen(false);
                if (vision != null) vision.stop();
                if (hiveLights != null) hiveLights.turnOff();
                if (deadZoneRumbling) gamepad1.stopRumble();
            } finally {
                if (runLog != null) runLog.stop();
            }
        }
    }

    @Override
    public void run() {
        updateLoopTime();
        super.run();
        updateDeadZoneRumble();
        if (runLog != null) runLog.record();
        telemetry.addData("射球", shooter.hasFeedbackFault() ? "测速故障锁定" : isShotLocked() ? "已锁定" : "已启用");
        telemetry.addData("CSV 日志", runLog == null ? "启动失败" : runLog.status());
        telemetry.addData("循环时间", "平均 %.1f ms，最近 2 s 最长 %.1f ms", loopMsAverage,
                Double.isNaN(loopMsShownMax) ? loopMsWindowMax : loopMsShownMax);
        addGateTelemetry();

        if (tuneShooter) {
            shooterComparison.update(feedCommand.isFeedingShot(), shooter);
            addShooterTuningTelemetry();
            telemetry.update();
            return;
        }

        drive.addTelemetry(telemetry);
        visionUpdateCommand.addTelemetry(telemetry);
        telemetry.addData("飞轮控制 (副操 L3)", shooter.isFourBallEnabled() ? "四球 PIDF" : "原 PIDF");
        shooter.addTelemetry(telemetry);
        telemetry.addData("Intake 抬升", "%.2f", intake.getLiftPosition());
        turretAimCommand.addTelemetry(telemetry);
        telemetry.addData("Flower 铲", "%s (%.2f)",
                flowerScoop.isRaised() ? "抬起" : "放下", flowerScoop.getPosition());
        telemetry.update();
    }

    // 只取缓存和指令，不为日志再读一次 IMU、OD、相机或 Shooter 编码器。
    private void captureLog(LogRow row) {
        shooter.addLogData(row);
        row.put("shot_locked", isShotLocked());
        row.put("gate_open", gate.isOpen());
        row.put("gate_cmd", gate.getPosition());
        row.put("gate_delay_set_ms", GATE_TEST_SECONDS[gateTestIndex] * 1000);
        row.put("gate_delay_last_ms", feedCommand.getLastGateDelaySeconds() * 1000);
        row.put("feeding", feedCommand.isFeedingShot() && intake.getFeedPower() > 0);
        row.put("feed_elapsed_ms", intake.getFeedPower() > 0 ? feedCommand.getFeedElapsedMs() : Double.NaN);
        row.put("intake_power", intake.getIntakePower());
        row.put("transit_power", intake.getFeedPower());
        row.put("intake_lift_cmd", intake.getLiftPosition());
        row.put("scoop_raised", flowerScoop.isRaised());
        row.put("scoop_cmd", flowerScoop.getPosition());
        row.put("lights_cmd", hiveLights.getPosition());
        row.put("pose_source", startPoseSource);
        visionUpdateCommand.addLogData(row);
        turretAimCommand.addLogData(row);
        drive.addLogData(row);
        RunLog.gamepad(row, "g1_", gamepad1);
        RunLog.gamepad(row, "g2_", gamepad2);
    }

    private void addStartPoseTelemetry() {
        telemetry.addData("位姿来源", startPoseSource);
        telemetry.addData("Pinpoint 初始位姿", "(%.1f, %.1f) in, %.1f°",
                startPose.getX(DistanceUnit.INCH), startPose.getY(DistanceUnit.INCH),
                startPose.getHeading(AngleUnit.DEGREES));
    }

    private boolean isShotLocked() {
        return !Double.isNaN(shotLockStartedAt);
    }

    private void toggleShotLock() {
        shotLockStartedAt = isShotLocked() ? Double.NaN : getRuntime();
    }

    private boolean canSwitchShooter() {
        return gamepad1.right_trigger <= IntakeConstants.TRIGGER_DEADZONE
                && !feedCommand.isFeedingShot() && !shooter.isManualPower();
    }

    private void bindGateTiming() {
        gateTestIndex = 0;
        feedCommand.enableGateTimingTest(() -> GATE_TEST_SECONDS[gateTestIndex]);
        onPress(() -> gamepad1.right_bumper, () -> {
            if (gamepad1.right_trigger <= IntakeConstants.TRIGGER_DEADZONE) {
                gateTestIndex = (gateTestIndex + 1) % GATE_TEST_SECONDS.length;
            }
        });
    }

    private void bindShooterTuning() {
        // 按下时检查 RT。一直按着 R3 松开 RT 不会触发切换。
        onPress(() -> gamepad2.right_stick_button, () -> {
            if (canSwitchShooter()) shooter.toggleSysId();
        });
        onPress(() -> gamepad2.dpad_left, () -> shooter.selectGain(-1));
        onPress(() -> gamepad2.dpad_right, () -> shooter.selectGain(1));
        onPress(() -> gamepad2.dpad_up, () -> shooter.adjustSelectedGain(1));
        onPress(() -> gamepad2.dpad_down, () -> shooter.adjustSelectedGain(-1));
        onPress(() -> gamepad2.a, () -> {
            if (gamepad1.right_trigger <= IntakeConstants.TRIGGER_DEADZONE && !feedCommand.isFeedingShot()) {
                shooter.toggleManualPower();
            }
        });
        onPress(() -> gamepad2.x, shooter::toggleDistanceRpm);
        onPress(() -> gamepad2.left_bumper, () -> shooter.adjustManualPower(-1));
        onPress(() -> gamepad2.right_bumper, () -> shooter.adjustManualPower(1));
    }

    private void addGateTelemetry() {
        telemetry.addData("球挡提前量 (主操 RB)", "%.0f ms", GATE_TEST_SECONDS[gateTestIndex] * 1000);
        double delay = feedCommand.getLastGateDelaySeconds();
        if (Double.isFinite(delay)) {
            telemetry.addData("上次开挡到送料指令", "%.0f ms", delay * 1000);
        }
        telemetry.addData("球挡指令", "%s (%.2f)", gate.isOpen() ? "开" : "关", gate.getPosition());
        telemetry.addData("Intake / 通道 实际功率", "%.2f / %.2f", intake.getIntakePower(), intake.getFeedPower());
    }

    private void addShooterTuningTelemetry() {
        shooter.addTuningTelemetry(telemetry);
        shooterComparison.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        double hiveDistanceCm = turretAimCommand.getTargetDistanceCm();
        if (Double.isFinite(hiveDistanceCm)) {
            telemetry.addData("到目标 Hive", "%.1f cm", hiveDistanceCm);
        } else {
            telemetry.addData("到目标 Hive", "等待位姿");
        }
        telemetry.addLine("松 RT，副操 L3 切四球 / 原 PIDF，R3 切 SysId 2 / 原 PIDF");
        if (!shooter.isSysIdEnabled()) {
            telemetry.addLine("副操 A 切手动功率，LB/RB 调功率，原 PIDF 下方向键调增益");
        }
        telemetry.addLine("手柄 2 X 切换固定 RPM / 射击表");
    }

    private void updateLoopTime() {
        long now = System.nanoTime();
        if (lastLoopNs == 0) {
            loopWindowStartNs = now;
        } else {
            double ms = (now - lastLoopNs) / 1e6;
            loopMsAverage = Double.isNaN(loopMsAverage) ? ms : loopMsAverage + 0.05 * (ms - loopMsAverage);
            loopMsWindowMax = Math.max(loopMsWindowMax, ms);
            if (now - loopWindowStartNs >= LOOP_PEAK_WINDOW_NS) {
                loopMsShownMax = loopMsWindowMax;
                loopMsWindowMax = 0;
                loopWindowStartNs = now;
            }
        }
        lastLoopNs = now;
    }

    /**
     * Gamepad 1 rumbles continuously while the turret target is in its dead zone.
     * Only the change is sent, so the Driver Station is not sent a rumble every loop.
     */
    private void updateDeadZoneRumble() {
        boolean inDeadZone = turretAimCommand.isInDeadZone();
        if (inDeadZone && !deadZoneRumbling) {
            gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
        } else if (!inDeadZone && deadZoneRumbling) {
            gamepad1.stopRumble();
        }
        deadZoneRumbling = inDeadZone;
    }

    private void onPress(BooleanSupplier pressed, Runnable action) {
        new Trigger(() -> isStarted() && pressed.getAsBoolean()).whenActive(action);
    }

    private void scheduleOnPress(BooleanSupplier pressed, Command command) {
        new Trigger(() -> isStarted() && pressed.getAsBoolean()).whenActive(command);
    }
}
