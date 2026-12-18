package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.hivelights.HiveLights;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

/** Wait after START, then follow the straight parking line. */
public abstract class ParkOnlyAuto extends LinearOpMode {
    @Autonomous(name = RedParkOnly.NAME, group = "Auto", preselectTeleOp = "Red")
    public static final class RedParkOnly extends ParkOnlyAuto {
        static final String NAME = "RedParkOnly";
        public RedParkOnly() { super(Alliance.RED, NAME); }
    }

    @Autonomous(name = BlueParkOnly.NAME, group = "Auto", preselectTeleOp = "Blue")
    public static final class BlueParkOnly extends ParkOnlyAuto {
        static final String NAME = "BlueParkOnly";
        public BlueParkOnly() { super(Alliance.BLUE, NAME); }
    }

    static final double START_DELAY_SECONDS = 25;
    static final long PATH_TIMEOUT_MS = 4000;
    static final long BAD_POSE_ABORT_MS = 250;

    private final String name;
    private final Alliance alliance;
    private final AutoRoute.ParkOnly route;

    private ParkOnlyAuto(Alliance alliance, String name) {
        this.name = name;
        this.alliance = alliance;
        this.route = new AutoRoute.ParkOnly(alliance == Alliance.BLUE);
    }

    @Override
    public void runOpMode() {
        Pose start = route.start, park = route.end;
        AutoEndPose.Run poseHandoff = AutoEndPose.begin(alliance, name);
        if (Constants.foresightConfig == null) {
            telemetry.addLine("Pedro is not tuned for Killer King yet.");
            telemetry.update();
            waitForStart();
            return;
        }
        // The Foresight config is static; clear a speed cap left by a cut FLOWER approach in another auto.
        Constants.foresightConfig.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
        Follower follower = Constants.create(hardwareMap);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,
                Constants.localizerConfig.name.get());
        follower.setPose(start);

        while (opModeInInit()) {
            telemetry.addData(name, "Ready. Place the robot at (%.2f, %.2f) in, %.0f deg.",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("Park", "(%.2f, %.2f) in, %.0f deg, %.0f s after START",
                    park.x(), park.y(), Math.toDegrees(park.heading()), START_DELAY_SECONDS);
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        follower.setPose(start);
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime pathTimer = new ElapsedTime();
        String step = "waiting";
        boolean started = false;
        boolean finished = false;
        double badPoseSinceMs = -1;
        HiveLights lights = new HiveLights(hardwareMap);
        try {
            while (opModeIsActive()) {
                follower.update();
                Pose pose = follower.pose();
                poseHandoff.observe(pose, pinpoint.getDeviceStatus());
                boolean valid = poseValid(pose);

                if (!started && clock.seconds() >= START_DELAY_SECONDS) {
                    follower.follow(route.park());
                    pathTimer.reset();
                    started = true;
                    step = "driving";
                    RobotLog.ii(name, "park: start at %.1f s", clock.seconds());
                }

                if (!valid) {
                    follower.drivetrain.stop();
                    if (badPoseSinceMs < 0) badPoseSinceMs = clock.milliseconds();
                    if (clock.milliseconds() - badPoseSinceMs > BAD_POSE_ABORT_MS) {
                        RobotLog.ww(name, "Stopped on %s: Pinpoint pose invalid", step);
                        break;
                    }
                } else {
                    badPoseSinceMs = -1;
                }

                if (started && !finished) {
                    if (!follower.isBusy()) {
                        finished = true;
                        step = "parked";
                        RobotLog.ii(name, "park: arrived at %.1f s, %.2f in from the end", clock.seconds(),
                                valid ? Math.hypot(pose.x() - park.x(), pose.y() - park.y()) : Double.NaN);
                    } else if (pathTimer.milliseconds() >= PATH_TIMEOUT_MS) {
                        finished = true;
                        step = "park timed out";
                        follower.stop();
                        follower.drivetrain.stop();
                        RobotLog.ww(name, "park: path timed out, %.2f in from the end",
                                valid ? Math.hypot(pose.x() - park.x(), pose.y() - park.y()) : Double.NaN);
                    }
                }

                telemetry.addData("Step", step);
                telemetry.addData("Time", "%.1f s", clock.seconds());
                if (!started) telemetry.addData("Park starts in", "%.1f s", START_DELAY_SECONDS - clock.seconds());
                if (valid) {
                    telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                }
                telemetry.update();
            }
        } finally {
            poseHandoff.finish();
            lights.turnOff();
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    private static boolean poseValid(Pose pose) {
        return pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }
}
