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
import org.firstinspires.ftc.teamcode.subsystems.hivelights.HiveLights;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.AutoVisionCorrection;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/** Five volleys with partner pickup, then drive directly to park. */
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

    private static final double PRELOAD_RPM_TOLERANCE = 100;
    private static final double PRELOAD_RPM_STABLE_SECONDS = 0.10;
    private static final double PRE_SHOT_SECONDS = 0.3;
    private static final double VOLLEY_SECONDS = 1.3;
    private static final double PARK_RESERVE_SECONDS = 4.0;
    private static final double GARDEN_PICKUP_SECONDS = 0.16;
    private static final double PARTNER_PICKUP_SECONDS = 0.22;
    private static final double FLOWER_PICKUP_SECONDS = 0.38;
    private static final double CONTACT_STILL_SECONDS = 0.17;
    private static final double DEADLINE_SECONDS = 29.7;
    private static final double FAR_SCOOP_BACKOFF_TIMEOUT_SECONDS = 2.0;
    private static final double FLOWER_TIMEOUT_SECONDS = 2.6;
    private static final double SHOT_TIMEOUT_SECONDS = 4.8;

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
    private Vision vision;
    private AutoVisionCorrection correction;
    private TurretAimCommand turretAim;
    private ShooterCommand shooterCommand;
    private String lastTimeout;
    private String step;
    private String shotStatus;
    private String parkReason;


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
        shooter.toggleDistanceRpm();
        turret = new Turret(hardwareMap);
        vision = new Vision(hardwareMap, alliance);
        correction = new AutoVisionCorrection();
        turretAim = new TurretAimCommand(() -> fieldPose(follower.pose()), alliance,
                vision::getLastRaisedCell, turret);
        shooterCommand = new ShooterCommand(shooter, this::getRuntime,
                turretAim::getTargetDistanceCm, turretAim::getTargetDeltaXInches,
                turretAim::getRobotYInches);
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
            while (opModeInInit()) {
                vision.preparePipeline();
                correction.update(follower, pinpoint, vision, turret, true, false);
                correction.show(telemetry);
                telemetry.addData(name, "%s | Start (%.2f, %.2f) in, %.0f deg",
                        alliance, start.x(), start.y(), Math.IEEEremainder(Math.toDegrees(start.heading()), 360));
                telemetry.addData("Limelight", vision.getStatus());
                telemetry.update();
                sleep(50);
            }
            if (isStopRequested()) return;
            vision.finishPipelineSetup();
            if (correction.count() == 0) follower.setPose(route.start);
            clock.reset();
            routine = autoRoutine();
            schedule(turretAim, shooterCommand, routine);
            while (opModeIsActive() && routine.isScheduled()) {
                follower.update();
                correction.update(follower, pinpoint, vision, turret, false, gate.isOpen());
                poseHandoff.observe(follower.pose(), pinpoint.getDeviceStatus());
                run();
                correction.show(telemetry);
                telemetry.addData("Limelight", vision.getStatus());
                telemetry.addData(name, "%s | %.2f s", step, clock.seconds());
                telemetry.addData("剩余时间", "%.2f s", Math.max(0, DEADLINE_SECONDS - clock.seconds()));
                if (shotStatus != null) telemetry.addData("射击", shotStatus);
                if (parkReason != null) telemetry.addData("转入停靠", parkReason);
                if (lastTimeout != null) telemetry.addData("Stopped", lastTimeout);
                telemetry.update();
            }
        } finally {
            if (vision != null) vision.stop();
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
        PRELOAD, GARDEN, GARDEN_SHOT, FAR_SCOOP_CLEARANCE, FAR_FLOWER, FAR_SHOT,
        PARTNER, PARTNER_SHOT, SIDE_FLOWER, SIDE_SHOT, PARK, DONE, FAILED
    }

    private static Stage after(Stage stage) {
        return Stage.values()[stage.ordinal() + 1];
    }

    private Command autoRoutine() {
        return new Routine();
    }

    private final class Routine extends CommandBase {
        private Stage stage;
        private Pose goal, flowerContact, stillFrom;
        private double entered, stillSince, contactSince;
        private boolean prefeeding, parkRetried;
        private double shotReadySince, preloadRpmSince, gateOpened, feedStarted, invalidSince;
        private boolean pickupHeight, retreatTried, raiseScoopWhenClear;
        private Pose exitOrigin, retreatTarget;
        private double retreatStart;
        private int volleys;

        @Override
        public void initialize() {
            parkReason = null;
            invalidSince = -1;
            raiseScoopWhenClear = false;
            lastTimeout = null;
            turretAim.setAimEnabled(true);
            begin(Stage.PRELOAD);
        }

        private void begin(Stage next) {
            double now = clock.seconds();
            if (stage != null) RobotLog.ii(name, "%s took %.2f s", step, now - entered);
            stage = next;
            step = next.name();
            entered = now;
            stillFrom = null;
            exitOrigin = retreatTarget = null;
            retreatTried = false;
            contactSince = shotReadySince = preloadRpmSince = gateOpened = feedStarted = -1;
            shotStatus = null;
            RobotLog.ii(name, "%.2f s %s", entered, step);
            Pose p = follower.pose();
            switch (next) {
                case PRELOAD:
                    travelHeight();
                    // Preload fires in place, including when INIT corrected the start pose.
                    goal = validPose(p) ? p : route.start;
                    prefeed();
                    break;
                case GARDEN:
                    travelHeight();
                    follow(route.gardenPickup());
                    break;
                case GARDEN_SHOT:
                    travelHeight();
                    follow(route.gardenToShot(p));
                    break;
                case FAR_SCOOP_CLEARANCE:
                    stopFeed();
                    flowerScoop.lower();
                    follow(route.farScoopClearance(p));
                    break;
                case FAR_FLOWER:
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
                    follow(route.partnerPickup(p));
                    break;
                case PARTNER_SHOT:
                    travelHeight();
                    exitOrigin = p;
                    follow(route.partnerExit(p));
                    break;
                case SIDE_FLOWER:
                    flowerScoop.lower();
                    follow(route.sidePickup(p));
                    break;
                case SIDE_SHOT:
                    travelHeight();
                    exitOrigin = p;
                    follow(route.sideExit(p));
                    break;
                case PARK:
                    stopShooting();
                    if (scoopClear(p)) raiseScoop();
                    exitOrigin = p;
                    follow(route.park(p));
                    break;
                case DONE:
                case FAILED:
                    stopDrive();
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
            if (prefeeding) return;
            gate.setOpen(false);
            intake.setPowers(IntakeConstants.INTAKE_MOTOR_POWER, IntakeConstants.AUTO_FEED_MOTOR_POWER);
            prefeeding = true;
        }

        private void stopFeed() {
            intake.stop();
            gate.setOpen(false);
            prefeeding = false;
        }

        @Override
        public void execute() {
            double now = clock.seconds();
            if (now >= DEADLINE_SECONDS) {
                fail(DEADLINE_SECONDS + " s deadline");
                return;
            }
            Pose p = follower.pose();
            if (!validPose(p)) {
                follower.drivetrain.stop();
                stillFrom = null;
                contactSince = -1;
                if (invalidSince < 0) invalidSince = now;
                if (gateOpened >= 0 || now - invalidSince >= 0.25) fail("lost pose");
                return;
            }
            invalidSince = -1;
            if (stillFrom == null || distance(p, stillFrom) > 0.2 || angleError(p, stillFrom) > 1) {
                stillFrom = p;
                stillSince = now;
            }
            if (raiseScoopWhenClear && scoopClear(p)) raiseScoop();
            double off = distance(p, goal);
            switch (stage) {
                case PRELOAD:
                case GARDEN_SHOT:
                case FAR_SHOT:
                case PARTNER_SHOT:
                case SIDE_SHOT:
                    shoot(now, p, off);
                    break;
                case GARDEN:
                case PARTNER:
                case FAR_FLOWER:
                case SIDE_FLOWER:
                    collect(now, p, off);
                    break;
                case FAR_SCOOP_CLEARANCE:
                    if (off <= 0.50 && angleError(p, goal) <= 5) begin(Stage.FAR_FLOWER);
                    else if (now - entered > FAR_SCOOP_BACKOFF_TIMEOUT_SECONDS) fail("Far flower scoop clearance blocked");
                    break;
                case PARK:
                    if (off <= 0.75 && angleError(p, goal) <= 5 && now - stillSince >= 0.06) {
                        RobotLog.ii(name, "Park endpoint verified, %d commanded volleys at %.2f s", volleys, now);
                        begin(Stage.DONE);
                    } else if (now - entered > 4.8) {
                        fail("direct park timeout");
                    } else if (!parkRetried && now - entered >= 0.40 && now - stillSince >= 0.20
                            && distance(p, exitOrigin) < 1) {
                        parkRetried = true;
                        stopDrive();
                        follow(route.park(p));
                        RobotLog.ww(name, "PARK stalled at launch, retry at %.2f s", now);
                    }
                    break;
                default: break;
            }
        }

        private void collect(double now, Pose p, double off) {
            boolean flower = stage == Stage.FAR_FLOWER || stage == Stage.SIDE_FLOWER;
            if (!pickupHeight && off <= (flower ? 18 : 13)) {
                intake.setLiftPosition(IntakeConstants.LIFT_POSITION);
                pickupHeight = true;
                prefeed();
            }
            // At a wall the chassis may stop short. Confirm contact and collect at the same time.
            // Never count time moving through the wider contact zone or outside it.
            boolean atEnd = off <= 0.35;
            boolean close = atEnd || (flower && off <= 5.0);
            if (!close && !inContactZone(p, off)) {
                contactSince = -1;
            } else {
                if (contactSince < 0) contactSince = now;
                if (!close) contactSince = Math.max(contactSince, stillSince);
            }

            double dwell = flower ? FLOWER_PICKUP_SECONDS
                    : stage == Stage.PARTNER ? PARTNER_PICKUP_SECONDS : GARDEN_PICKUP_SECONDS;
            // A slow approach through the last five inches is not by itself a Flower pickup.
            boolean arrived = atEnd || now - stillSince >= CONTACT_STILL_SECONDS;
            if (arrived && contactSince >= 0 && now - contactSince >= dwell) {
                if (flower) flowerContact = p;
                // Continue pulling balls in with the gate closed throughout the return trip.
                begin(after(stage));
            } else if (now - entered > (flower ? FLOWER_TIMEOUT_SECONDS : 4.0)) {
                fail("pickup timeout");
            }
        }

        private boolean inContactZone(Pose p, double off) {
            if (angleError(p, goal) > 8) return false;
            if (stage == Stage.GARDEN || stage == Stage.PARTNER) return off <= 2.5;
            Pose canonical = route.asRed(p), canonicalGoal = route.asRed(goal);
            if (stage == Stage.FAR_FLOWER) {
                return Math.abs(canonical.x() - canonicalGoal.x()) < 2 && canonical.y() >= 123.0 && off <= 13;
            }
            return Math.abs(canonical.y() - canonicalGoal.y()) < 2 && canonical.x() <= 18 && off <= 10;
        }

        private void shoot(double now, Pose p, double off) {
            if (gateOpened >= 0) {
                feedVolley(now);
                return;
            }
            if (shotReadySince >= 0) {
                double wait = now - shotReadySince;
                if (stage == Stage.PRELOAD) {
                    double rpm = shooter.getFilteredRpm();
                    boolean atSpeed = Double.isFinite(rpm) && rpm > 0
                            && Math.abs(shooter.getTargetRpm() - rpm) <= PRELOAD_RPM_TOLERANCE;
                    if (!atSpeed) preloadRpmSince = -1;
                    else if (preloadRpmSince < 0) preloadRpmSince = now;
                    if (preloadRpmSince < 0 || now - preloadRpmSince < PRELOAD_RPM_STABLE_SECONDS) {
                        shotStatus = String.format("首轮等达速 %.0f / %.0f RPM", rpm, shooter.getTargetRpm());
                        return;
                    }
                }
                if (wait < PRE_SHOT_SECONDS || correction.settling()) {
                    shotStatus = String.format("射前等待 %.2f / %.2f s", wait, PRE_SHOT_SECONDS);
                    return;
                }
                gate.setOpen(true);
                intake.setPowers(IntakeConstants.FIRE_INTAKE_MOTOR_POWER, IntakeConstants.AUTO_FIRE_FEED_MOTOR_POWER);
                gateOpened = feedStarted = clock.seconds();
                shotStatus = String.format("定时送料 0.00 / %.2f s", VOLLEY_SECONDS);
                RobotLog.ii(name, "%s feeding at %.2f s after %.2f s wait, target %.0f RPM, measured %.0f RPM", step,
                        feedStarted, wait, shooter.getTargetRpm(), shooter.getFilteredRpm());
                if (scoopClear(p)) raiseScoop();
                else raiseScoopWhenClear = true;
                return;
            }
            if (handleBlockedExit(now, p)) return;
            if (off < 40) prefeed();

            double heading = angleError(p, goal);
            boolean side = stage == Stage.SIDE_SHOT;
            boolean parkApproach = side && off <= 4 && heading <= 10 && scoopClear(p);
            boolean atGoal = side ? parkApproach && off <= 2.5 && heading <= 8
                    : off <= 1.25 && heading <= 5;
            if (atGoal) {
                stopDrive();
                shotReadySince = clock.seconds();
                shotStatus = String.format("射前等待 0.00 / %.2f s", PRE_SHOT_SECONDS);
                RobotLog.ii(name, "%s arrived at %.2f s, %.2f in off; wait %.2f s", step,
                        shotReadySince, off, PRE_SHOT_SECONDS);
                return;
            }
            shotStatus = "前往射击点";

            boolean late = now - stillSince >= 0.06 && now >= DEADLINE_SECONDS - PARK_RESERVE_SECONDS;
            if (parkApproach && (late || now - entered >= SHOT_TIMEOUT_SECONDS)) {
                parkReason = shotStatus;
                RobotLog.ww(name, "%s skipped at %.2f s: %.2f in, %.1f deg", step, now, off, heading);
                begin(Stage.PARK);
            } else if (now - entered > (stage == Stage.PRELOAD ? 3.0 : SHOT_TIMEOUT_SECONDS)) {
                fail(String.format("%s: %.1f in, %.1f deg", shotStatus, off, heading));
            }
        }

        private void feedVolley(double now) {
            double duration = now - feedStarted;
            if (duration < VOLLEY_SECONDS) {
                shotStatus = String.format("定时送料 %.2f / %.2f s", duration, VOLLEY_SECONDS);
                return;
            }
            stopFeed();
            volleys++;
            RobotLog.ii(name, "%s timed feed complete in %.2f s", step, duration);
            // The next path starts immediately, with no post-shot dwell or requalification.
            begin(after(stage));
        }

        private void stopDrive() {
            follower.stop();
            follower.drivetrain.stop();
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
            lastTimeout = step + " / " + reason;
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
            stopDrive();
        }
    }
}
