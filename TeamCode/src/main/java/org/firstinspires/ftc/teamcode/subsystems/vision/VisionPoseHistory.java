package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;

/** KillerKing mounting adapter: sample the rotating camera at exposure, then transport the pose to now. */
public final class VisionPoseHistory {
    private static final class Sample {
        final Pose2D odometry;
        final double turret, error;
        Sample(Pose2D pose, double turret, double error) { odometry = pose; this.turret = turret; this.error = error; }
    }
    private final NavigableMap<Long, Sample> samples = new TreeMap<>();
    private long firstSample = Long.MIN_VALUE;

    public void record(long now, Pose2D odometry, double turretDegrees, double trackingError) {
        if (!samples.isEmpty() && now - samples.lastKey() > VisionConstants.maxHistoryGapSeconds * 1e9) {
            samples.clear(); firstSample = Long.MIN_VALUE;
        }
        if (firstSample == Long.MIN_VALUE) firstSample = now;
        samples.put(now, new Sample(odometry, turretDegrees, trackingError));
        samples.headMap(now - (long) (VisionConstants.historySeconds * 1e9), false).clear();
    }
    private Sample at(long time) {
        Map.Entry<Long, Sample> lo = samples.floorEntry(time), hi = samples.ceilingEntry(time);
        if (lo == null || hi == null) return null;
        if (lo.getKey().equals(hi.getKey())) return lo.getValue();
        if (hi.getKey() - lo.getKey() > VisionConstants.maxHistoryGapSeconds * 1e9) return null;
        double t = (double) (time - lo.getKey()) / (hi.getKey() - lo.getKey());
        Sample a = lo.getValue(), b = hi.getValue();
        Pose2D pose = a.odometry == null || b.odometry == null ? null : pose(
                x(a.odometry) + t * (x(b.odometry) - x(a.odometry)),
                y(a.odometry) + t * (y(b.odometry) - y(a.odometry)),
                heading(a.odometry) + t * wrap(heading(b.odometry) - heading(a.odometry)));
        return new Sample(pose, a.turret + t * (b.turret - a.turret), Math.max(a.error, b.error));
    }
    public Pose2D chassisAtCapture(Vision.Observation observation) {
        if (observation == null || observation.mapPose == null) return null;
        long time = observation.captureNanos;
        if (firstSample == Long.MIN_VALUE || time - firstSample < VisionConstants.turretInitialSettleSeconds * 1e9) return null;
        Sample sample = at(time), previous = at(time - (long) (VisionConstants.turretSampleSeconds * 1e9));
        if (sample == null || previous == null
                || sample.error > VisionConstants.maxTurretTrackingErrorDegrees
                || Math.abs(sample.turret - previous.turret) / VisionConstants.turretSampleSeconds
                        > VisionConstants.maxTurretSpeedDegreesPerSecond) return null;
        Pose2D map = observation.mapPose;
        double rotation = Math.toRadians(VisionConstants.mapToPinpointYawDegrees);
        double h = wrap(heading(map) + VisionConstants.mapToPinpointYawDegrees
                - sample.turret - VisionConstants.turretCenterCameraYawDegrees);
        double hr = Math.toRadians(h);
        return pose(VisionConstants.fieldCenterInches + x(map) * Math.cos(rotation) - y(map) * Math.sin(rotation)
                        - VisionConstants.turretPivotForwardInches * Math.cos(hr)
                        + VisionConstants.turretPivotLeftInches * Math.sin(hr),
                VisionConstants.fieldCenterInches + x(map) * Math.sin(rotation) + y(map) * Math.cos(rotation)
                        - VisionConstants.turretPivotForwardInches * Math.sin(hr)
                        - VisionConstants.turretPivotLeftInches * Math.cos(hr), h);
    }
    public Pose2D odometryAt(long time) { Sample sample = at(time); return sample == null ? null : sample.odometry; }

    public Pose2D transportToNow(long capture, Pose2D visual, Pose2D current) {
        if (visual == null || current == null) return null;
        Pose2D past = odometryAt(capture);
        if (past == null) return null;
        return transform(current, past, visual);
    }
    /** Keep old exposure samples in the frame now reported by the rewritten Pinpoint. */
    public void rebase(Pose2D before, Pose2D after) {
        for (Map.Entry<Long, Sample> entry : samples.entrySet()) {
            Sample s = entry.getValue();
            entry.setValue(new Sample(s.odometry == null ? null : transform(s.odometry, before, after), s.turret, s.error));
        }
    }
    private static Pose2D transform(Pose2D value, Pose2D from, Pose2D to) {
        double angle = Math.toRadians(wrap(heading(to) - heading(from)));
        double dx = x(value) - x(from), dy = y(value) - y(from);
        return pose(x(to) + dx * Math.cos(angle) - dy * Math.sin(angle),
                y(to) + dx * Math.sin(angle) + dy * Math.cos(angle), heading(value) + Math.toDegrees(angle));
    }
    public static double x(Pose2D p) { return p.getX(DistanceUnit.INCH); }
    public static double y(Pose2D p) { return p.getY(DistanceUnit.INCH); }
    public static double heading(Pose2D p) { return p.getHeading(AngleUnit.DEGREES); }
    public static double wrap(double degrees) { return Math.IEEEremainder(degrees, 360); }
    public static Pose2D pose(double x, double y, double heading) {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, wrap(heading));
    }
}
