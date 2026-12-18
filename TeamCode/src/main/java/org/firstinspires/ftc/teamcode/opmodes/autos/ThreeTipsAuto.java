package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.commands.TurretAimCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.flowerscoop.FlowerScoop;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.hivelights.HiveLights;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

/** Five volleys with partner pickup, then line up and push to park. */
public abstract class ThreeTipsAuto extends CommandOpMode {
    @Autonomous(name = Red3Tips.NAME, group = "Auto", preselectTeleOp = "Red")
    public static final class Red3Tips extends ThreeTipsAuto {
        static final String NAME = "Red3Tips";
        public Red3Tips() { super(Alliance.RED, NAME); }
    }

    @Autonomous(name = Blue3Tips.NAME, group = "Auto", preselectTeleOp = "Blue")
    public static final class Blue3Tips extends ThreeTipsAuto {
        static final String NAME = "Blue3Tips";
        public Blue3Tips() { super(Alliance.BLUE, NAME); }
    }

    private static final double PRELOAD_SHOT_RPM = 3275;
    private static final double GARDEN_SHOT_RPM = 3175;
    private static final double FAR_FLOWER_SHOT_RPM = 3225;
    private static final double NEAR_FLOWER_SHOT_RPM = 3175;
    private static final long VOLLEY_MS = 1000;
    private static final double FAR_SCOOP_BACKOFF_TIMEOUT_SECONDS = 2.0;
    private static final double FAR_SCOOP_LOWER_SECONDS = 0.10;
    private static final double FLOWER_TIMEOUT_SECONDS = 2.6;
    private static final double SHOT_LOG_INTERVAL_SECONDS = 0.20;

    private final Alliance alliance;
    private final String name;
    private final AutoRoute.ThreeTips route;
    private AutoEndPose.Run poseHandoff;
    private GoBildaPinpointDriver pinpoint;

    private ThreeTipsAuto(Alliance alliance, String name) {
        this.alliance = alliance;
        this.name = name;
        this.route = new AutoRoute.ThreeTips(alliance == Alliance.BLUE);
    }

    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private Intake intake;
    private Gate gate;
    private FlowerScoop flowerScoop;
    private Shooter shooter;
    private Turret turret;
    private TurretAimCommand turretAim;
    private ShooterCommand shooterCommand;
    private String lastTimeout;
    private String step;


    @Override
    public void initialize() {
        new HiveLights(hardwareMap); // Keep both automatic-period lamps off.
        Constants.foresightConfig.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PinpointConstants.DEVICE_NAME);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        flowerScoop = new FlowerScoop(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        turretAim = new TurretAimCommand(() -> fieldPose(follower.pose()), () -> alliance == Alliance.BLUE, turret);
        shooterCommand = new ShooterCommand(shooter, this::getRuntime, turretAim::getTargetDistanceCm);
        follower.setPose(route.start);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        poseHandoff = AutoEndPose.begin(alliance, name);
        reset();
        Command routine = null;
        try {
            if (Constants.foresightConfig == null) {
                telemetry.addLine("Pedro Foresight calibration required.");
                telemetry.update();
                waitForStart();
                return;
            }
            initialize();
            Pose start = route.start;
            telemetry.addData(name, "%s | Start (%.2f, %.2f) in, %.0f deg", alliance, start.x(), start.y(), Math.IEEEremainder(Math.toDegrees(start.heading()), 360));
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            clock.reset();
            routine = autoRoutine();
            schedule(shooterCommand, turretAim, routine);
            while (opModeIsActive() && routine.isScheduled()) {
                follower.update();
                poseHandoff.observe(follower.pose(), pinpoint.getDeviceStatus());
                run();
                telemetry.addData(name, "%s | %.2f s", step, clock.seconds());
                if (lastTimeout != null) telemetry.addData("Stopped", lastTimeout);
                telemetry.update();
            }
        } finally {
            poseHandoff.finish();
            if (routine != null) routine.cancel();
            if (shooterCommand != null) shooterCommand.cancel();
            if (turretAim != null) turretAim.cancel();
            if (intake != null) intake.stop();
            if (gate != null) gate.setOpen(false);
            if (shooter != null) shooter.stop();
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
            reset();
        }
    }

    private static boolean validPose(Pose p) {
        return p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
    }

    private static Pose2D fieldPose(Pose p) {
        if (!validPose(p)) return null;
        return AutoEndPose.fromPedro(p);
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    private static double angleError(Pose a, Pose b) {
        return Math.abs(Math.toDegrees(Math.IEEEremainder(a.heading() - b.heading(), 2 * Math.PI)));
    }

    private enum Stage {
        PRELOAD, GARDEN, BACK_OFF, RETURN, GARDEN_SHOT, FAR_SCOOP_CLEARANCE, FAR_SCOOP_LOWER, FAR_FLOWER, FAR_SHOT,
        PARTNER, PARTNER_SHOT, SIDE_FLOWER, SIDE_SHOT, LINE_UP, PUSH, DONE, FAILED;

        boolean isShot() {
            return this == PRELOAD || this == GARDEN_SHOT || this == FAR_SHOT
                    || this == PARTNER_SHOT || this == SIDE_SHOT;
        }
    }

    private static Stage after(Stage stage) {
        return Stage.values()[stage.ordinal() + 1];
    }

    private Command autoRoutine() {
        return new Routine();
    }

    private final class Routine extends CommandBase {
        private Stage stage;
        private Pose goal, pickupSpot, flowerContact, stillFrom;
        private final ThreeTipsShotGuard shotGuard = new ThreeTipsShotGuard();
        private double entered, stillSince, contactSince, prefeedSince;
        private double nextShotLog;
        private double gateOpened, feedStarted, invalidSince;
        private boolean pickupHeight, retreatTried, raiseScoopWhenClear;
        private Pose exitOrigin, retreatTarget;
        private double retreatStart;
        private int volleys;

        @Override
        public void initialize() {
            prefeedSince = -1;
            invalidSince = -1;
            raiseScoopWhenClear = false;
            lastTimeout = null;
            turretAim.setAimEnabled(true);
            begin(Stage.PRELOAD);
        }

        private void begin(Stage next) {
            stage = next;
            step = next.name();
            entered = clock.seconds();
            stillFrom = null;
            exitOrigin = retreatTarget = null;
            retreatTried = false;
            shotGuard.reset();
            nextShotLog = entered;
            contactSince = gateOpened = feedStarted = -1;
            RobotLog.ii(name, "%.2f s %s", entered, step);
            Pose p = follower.pose();
            switch (next) {
                case PRELOAD:
                    travelHeight();
                    shooter.setTargetRpm(PRELOAD_SHOT_RPM);
                    goal = route.start;
                    prefeed();
                    break;
                case GARDEN:
                    travelHeight();
                    shooter.setTargetRpm(GARDEN_SHOT_RPM);
                    follow(route.gardenPickup());
                    break;
                case BACK_OFF:
                    Pose back = new Pose(p.x() - Math.cos(p.heading()) * 5 / 2.54,
                            p.y() - Math.sin(p.heading()) * 5 / 2.54, p.heading());
                    follow(Paths.line(p, back).constant(back));
                    break;
                case RETURN:
                    follow(Paths.line(p, pickupSpot).constant(pickupSpot));
                    break;
                case GARDEN_SHOT:
                    travelHeight();
                    follow(route.gardenToShot(p));
                    break;
                case FAR_SCOOP_CLEARANCE:
                    stopFeed();
                    flowerScoop.raise();
                    shooter.setTargetRpm(FAR_FLOWER_SHOT_RPM);
                    follow(route.farScoopClearance(p));
                    break;
                case FAR_SCOOP_LOWER:
                    follower.stop();
                    follower.drivetrain.stop();
                    flowerScoop.lower();
                    break;
                case FAR_FLOWER:
                    shooter.setTargetRpm(FAR_FLOWER_SHOT_RPM);
                    flowerScoop.lower();
                    follow(route.farPickup(p));
                    break;
                case FAR_SHOT:
                    travelHeight();
                    exitOrigin = p;
                    follow(route.farExit(p));
                    break;
                case PARTNER:
                    travelHeight();
                    shooter.setTargetRpm(NEAR_FLOWER_SHOT_RPM);
                    follow(route.partnerPickup(p));
                    break;
                case PARTNER_SHOT:
                    travelHeight();
                    exitOrigin = p;
                    follow(route.partnerExit(p));
                    break;
                case SIDE_FLOWER:
                    shooter.setTargetRpm(NEAR_FLOWER_SHOT_RPM);
                    flowerScoop.lower();
                    follow(route.sidePickup(p));
                    break;
                case SIDE_SHOT:
                    travelHeight();
                    exitOrigin = p;
                    follow(route.sideExit(p));
                    break;
                case LINE_UP:
                    stopShooting();
                    follow(route.lineUp(p));
                    break;
                case PUSH:
                    follow(route.push());
                    break;
                case DONE:
                case FAILED:
                    follower.stop();
                    follower.drivetrain.stop();
                    break;
            }
        }

        private void stopShooting() {
            stopFeed();
            shooterCommand.cancel();
            shooter.stop();
            turretAim.setAimEnabled(false);
        }

        private void follow(Path path) {
            goal = path.endPose();
            follower.follow(path);
        }

        private void travelHeight() {
            intake.setLiftPosition(0.50);
            pickupHeight = false;
        }

        private void prefeed() {
            if (prefeedSince >= 0 || shotGuard.paused()) return;
            gate.setOpen(false);
            intake.setPowers(IntakeConstants.INTAKE_MOTOR_POWER, IntakeConstants.FEED_MOTOR_POWER);
            prefeedSince = clock.seconds();
        }

        private void stopFeed() {
            intake.stop();
            gate.setOpen(false);
            prefeedSince = -1;
        }

        @Override
        public void execute() {
            double now = clock.seconds();
            if (now >= 29.7) {
                fail("29.7 s deadline");
                return;
            }
            Pose p = follower.pose();
            boolean expired = stage.isShot() && gateOpened < 0
                    && ThreeTipsShotGuard.expired(now - entered, stage == Stage.PRELOAD);
            if (!validPose(p)) {
                follower.drivetrain.stop();
                stillFrom = null;
                shotGuard.resetSamples();
                contactSince = -1;
                if (invalidSince < 0) invalidSince = now;
                if (expired || gateOpened >= 0 || now - invalidSince >= 0.25) fail("lost pose");
                return;
            }
            invalidSince = -1;
            if (stillFrom == null || distance(p, stillFrom) > 0.2 || angleError(p, stillFrom) > 1) {
                stillFrom = p;
                stillSince = now;
            }
            if (raiseScoopWhenClear && scoopClear(p)) raiseScoop();
            double off = distance(p, goal);
            if (stage.isShot()) {
                // Never start a retreat or restart prefeed at the shot deadline.
                if (gateOpened < 0 && !expired) {
                    if (handleBlockedExit(now, p)) {
                        shotGuard.resetSamples();
                        return;
                    }
                    if (off < 40) prefeed();
                }
                shoot(now, p, off);
                return;
            }
            switch (stage) {
                case GARDEN:
                case RETURN:
                case PARTNER:
                case FAR_FLOWER:
                case SIDE_FLOWER:
                    collect(now, p, off);
                    break;
                case FAR_SCOOP_CLEARANCE:
                    if (off <= 0.50 && angleError(p, goal) <= 5 && now - stillSince >= 0.10) begin(Stage.FAR_SCOOP_LOWER);
                    else if (now - entered > FAR_SCOOP_BACKOFF_TIMEOUT_SECONDS) fail("Far flower scoop clearance blocked");
                    break;
                case FAR_SCOOP_LOWER:
                    if (now - entered >= FAR_SCOOP_LOWER_SECONDS) begin(Stage.FAR_FLOWER);
                    break;
                case BACK_OFF:
                    if (off <= 0.30) begin(Stage.RETURN);
                    else if (now - entered > 0.85) fail("Garden back-off blocked");
                    break;
                case LINE_UP:
                    if (off <= 0.75 && angleError(p, goal) <= 3 && now - stillSince >= 0.06) begin(Stage.PUSH);
                    else if (now - entered > 3.8) fail("rear face did not align");
                    break;
                case PUSH:
                    if (Math.abs(p.x() - goal.x()) > 1.5 || angleError(p, goal) > 6) {
                        fail("push lost alignment");
                    } else if (off <= 0.65 && angleError(p, goal) <= 3) {
                        RobotLog.ii(name, "Park endpoint verified, %d commanded volleys at %.2f s", volleys, now);
                        begin(Stage.DONE);
                    } else if (now - entered > 2.8) fail("push blocked");
                    break;
                default: break;
            }
        }

        private void collect(double now, Pose p, double off) {
            boolean flower = stage == Stage.FAR_FLOWER || stage == Stage.SIDE_FLOWER;
            Pose canonical = route.asRed(p), canonicalGoal = route.asRed(goal);
            if (!pickupHeight && off <= (flower ? 18 : 13)) {
                intake.setLiftPosition(IntakeConstants.LIFT_POSITION);
                pickupHeight = true;
                prefeed();
            }
            boolean atPickup = off <= (flower ? 5.0 : 0.35);
            if (now - stillSince >= 0.17 && angleError(p, goal) <= 8) {
                if (stage == Stage.FAR_FLOWER) atPickup |= Math.abs(canonical.x() - canonicalGoal.x()) < 2 && canonical.y() >= 123.0 && off <= 13;
                else if (stage == Stage.SIDE_FLOWER) atPickup |= Math.abs(canonical.y() - canonicalGoal.y()) < 2 && canonical.x() <= 18 && off <= 10;
                else atPickup |= off <= (stage == Stage.RETURN ? 0.35 : 2.5);
            }
            if (!atPickup) contactSince = -1;
            else if (contactSince < 0) contactSince = now;
            double dwell = flower ? 0.65 : stage == Stage.PARTNER ? 0.45 : 0.35;
            if (contactSince >= 0 && now - contactSince >= dwell) {
                if (flower) flowerContact = p;
                if (stage == Stage.GARDEN) pickupSpot = p;
                begin(after(stage));
            } else if (now - entered > (flower ? FLOWER_TIMEOUT_SECONDS : stage == Stage.RETURN ? 1.25 : 4.0)) {
                fail("pickup timeout");
            }
        }

        private void shoot(double now, Pose p, double off) {
            if (gateOpened >= 0) {
                if (feedStarted < 0 && now - gateOpened >= GateConstants.PRE_OPEN_SECONDS) {
                    intake.setPowers(IntakeConstants.INTAKE_MOTOR_POWER, IntakeConstants.AUTO_FIRE_FEED_MOTOR_POWER);
                    feedStarted = now;
                }
                if (feedStarted >= 0 && now - feedStarted >= VOLLEY_MS / 1000.0) {
                    stopFeed();
                    volleys++;
                    begin(after(stage));
                }
                return;
            }
            double target = shooter.getTargetRpm();
            double rpm = shooter.getFilteredRpm();
            double heading = angleError(p, goal);
            boolean aimed = !turretAim.isInDeadZone() && Double.isFinite(turretAim.getTargetDistanceCm())
                    && Math.abs(turret.getEstimatedOffsetDegrees(System.nanoTime() / 1e9) - turret.getOffsetDegrees()) <= 2;
            ThreeTipsShotGuard.Action action = shotGuard.update(now, now - entered, stage == Stage.PRELOAD,
                    prefeedSince, target, rpm, off, heading, now - stillSince, aimed);
            if (action == ThreeTipsShotGuard.Action.PAUSE_FEED) {
                // Keep prefeedSince: this volley has already completed its minimum feed.
                // stopFeed() would erase it and invalidate the completed prefeed.
                intake.stop();
                gate.setOpen(false);
                step = stage.name() + " / FEED PAUSED";
            }
            if (action == ThreeTipsShotGuard.Action.TIMEOUT) {
                fail(String.format("shot not ready: error %.1f in, heading error %.1f deg, RPM %.0f, "
                                + "target %.0f raw %.0f output %.3f still %.2f s aimed %b paused %b",
                        off, heading, rpm, target, shooter.getLastRawRpm(), shooter.getPower(),
                        now - stillSince, aimed, shotGuard.paused()));
                return;
            }
            if (now >= nextShotLog || action != ThreeTipsShotGuard.Action.WAIT) {
                RobotLog.ii(name, "%.2f s %s %s target %.0f RPM %.0f raw %.0f output %.3f "
                                + "intake %.2f feed %.2f off %.2f heading %.1f still %.2f aimed %b",
                        now, stage.name(), action.name(), target, rpm, shooter.getLastRawRpm(), shooter.getPower(),
                        intake.getIntakePower(), intake.getFeedPower(), off, heading, now - stillSince, aimed);
                nextShotLog = now + SHOT_LOG_INTERVAL_SECONDS;
            }
            if (action == ThreeTipsShotGuard.Action.OPEN) {
                step = stage.name();
                RobotLog.ii(name, "%s gate open at %.2f s, %.2f in off, %.1f cm, %.0f RPM", step, now, off,
                        turretAim.getTargetDistanceCm(), rpm);
                intake.stop();
                gate.setOpen(true);
                // The scoop goes up with the volley, or on the way to the next stop if it is still over the FLOWER.
                if (scoopClear(p)) raiseScoop();
                else raiseScoopWhenClear = true;
                gateOpened = now;
            }
        }

        private boolean scoopClear(Pose p) {
            return flowerContact == null || distance(p, flowerContact) >= 10;
        }

        private void raiseScoop() {
            if (flowerContact != null) flowerScoop.raise();
            flowerContact = null;
            raiseScoopWhenClear = false;
        }

        // A scoop or intake pinned against the field element may prevent the curved departure.
        // Make one straight retreat along the intake axis, then rejoin from the measured pose.
        private boolean handleBlockedExit(double now, Pose p) {
            if (exitOrigin == null) return false;
            if (retreatTarget != null) {
                if (distance(p, retreatTarget) <= 0.5) {
                    retreatTarget = null;
                    if (stage == Stage.FAR_SHOT) follow(route.farExit(p));
                    else if (stage == Stage.SIDE_SHOT) follow(route.sideExit(p));
                    else follow(route.partnerExit(p));
                } else if (now - retreatStart >= 0.9) {
                    fail("straight retreat blocked");
                }
                return true;
            }
            if (!retreatTried && now - entered > 0.42 && now - stillSince > 0.24 && distance(p, exitOrigin) < 2) {
                retreatTried = true;
                retreatStart = now;
                retreatTarget = new Pose(p.x() - 4 * Math.cos(p.heading()), p.y() - 4 * Math.sin(p.heading()), p.heading());
                // Keep the shooting goal unchanged while temporarily following the retreat.
                follower.follow(Paths.line(p, retreatTarget).constant(retreatTarget));
                RobotLog.ww(name, "%s blocked on exit; backing off 4 in at %.2f s", step, now);
                return true;
            }
            return false;
        }

        private void fail(String reason) {
            lastTimeout = stage.name() + " / " + reason;
            RobotLog.ww(name, "%.2f s %s, %d completed volleys", clock.seconds(), lastTimeout, volleys);
            stopFeed();
            begin(Stage.FAILED);
        }

        @Override
        public boolean isFinished() {
            return stage == Stage.DONE || stage == Stage.FAILED;
        }

        @Override
        public void end(boolean interrupted) {
            stopFeed();
            travelHeight();
            // If stopped against a FLOWER, leave the stationary scoop where it is.
            // A normal volley raised it after the chassis cleared the fixture.
            shooter.stop();
            follower.stop();
            follower.drivetrain.stop();
        }
    }
}
