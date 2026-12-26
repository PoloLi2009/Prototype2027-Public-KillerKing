package org.firstinspires.ftc.teamcode.subsystems.pinpoint;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

import java.util.concurrent.TimeUnit;

/** One in-memory handoff between Auto and TeleOp in the same Robot Controller process. */
public final class AutoEndPose {
    private static final long MAX_SAMPLE_AGE_NS = TimeUnit.MILLISECONDS.toNanos(250);
    private static final long MAX_HANDOFF_AGE_NS = TimeUnit.MINUTES.toNanos(2);
    private static Run pending;

    private AutoEndPose() {}

    /** Starting an Auto (even one canceled during INIT) supersedes the previous run. */
    public static synchronized Run begin(Alliance alliance, String source) {
        pending = new Run(alliance, source);
        return pending;
    }

    /** Consume even on mismatch, so an old pose cannot be applied by a later INIT. */
    public static synchronized Result consume(Alliance alliance) {
        Run run = pending;
        pending = null;
        if (run == null) return new Result(null, "没有上一段 Auto");
        if (run.alliance != alliance) return new Result(null, run.source + " 联盟不符");
        if (!run.finished || run.lastPose == null) {
            return new Result(null, run.source + " 没有有效结束位姿");
        }
        if (System.nanoTime() - run.finishedAtNs > MAX_HANDOFF_AGE_NS) {
            return new Result(null, run.source + " 位姿已过期");
        }
        return new Result(run.lastPose, run.source);
    }

    /** Pedro uses a 70.75 in field center; TeleOp's Pinpoint frame uses 72 in. */
    private static final double FRAME_OFFSET_INCHES = 72.0 - 70.75;

    public static Pose2D fromPedro(Pose pose) {
        return new Pose2D(DistanceUnit.INCH, pose.x() + FRAME_OFFSET_INCHES, pose.y() + FRAME_OFFSET_INCHES,
                AngleUnit.RADIANS, pose.heading());
    }

    public static Pose toPedro(Pose2D field) {
        return new Pose(field.getX(DistanceUnit.INCH) - FRAME_OFFSET_INCHES,
                field.getY(DistanceUnit.INCH) - FRAME_OFFSET_INCHES, field.getHeading(AngleUnit.RADIANS));
    }

    public static final class Result {
        public final Pose2D pose;
        public final String source;

        private Result(Pose2D pose, String source) {
            this.pose = pose;
            this.source = source;
        }
    }

    public static final class Run {
        private final Alliance alliance;
        private final String source;
        private Pose2D lastPose;
        private long lastSampleAtNs;
        private boolean finished;
        private long finishedAtNs;

        private Run(Alliance alliance, String source) {
            this.alliance = alliance;
            this.source = source;
        }

        /** Call after follower.update(), only after Auto START. Pedro may report finite values even
         * when the GoBilda driver isn't READY, so check the very same driver's cached status. */
        public void observe(Pose pose, GoBildaPinpointDriver.DeviceStatus status) {
            if (status != GoBildaPinpointDriver.DeviceStatus.READY || pose == null
                    || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                    || !Double.isFinite(pose.heading())) return;
            synchronized (AutoEndPose.class) {
                if (pending != this || finished) return;
                lastPose = fromPedro(pose);
                lastSampleAtNs = System.nanoTime();
            }
        }

        public void finish() {
            synchronized (AutoEndPose.class) {
                if (pending != this || finished) return;
                finishedAtNs = System.nanoTime();
                if (lastPose != null && finishedAtNs - lastSampleAtNs > MAX_SAMPLE_AGE_NS) {
                    lastPose = null;
                }
                finished = true;
            }
        }
    }
}
